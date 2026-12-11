"""Independent geometric exploration -> confirmed static-object approach.

Only this opt-in task generates search goals. Collision/flight state belongs to
the existing planner/Offboard. Detection does not steer frontier selection.
"""
import json
import math
import time
import copy

from action_msgs.msg import GoalStatus
from std_msgs.msg import String
from trajectory_msgs.msg import MultiDOFJointTrajectory

from .node import ObjectApproach
from .policy import lock_target
from .search_policy import ViewMemory, image_view
from .geometry_input import SearchGeometry
from ego_planner.action import Navigate


def compute_view_candidates(memory, anchor, yaw, now, hint, local_only):
    started=time.perf_counter()
    poses=memory.candidates(anchor,yaw,now,hint,local_only=local_only)
    return poses,memory.predictions,memory.relocation,(time.perf_counter()-started)*1000.


def select_search_pose(memory, poses, response, now, hint=None):
    """Keep explicit local denial separate from native far-goal admission."""
    extra = dict(outside_local_window=response.outside_local_window,
                 evaluated=response.evaluated) if getattr(memory,'accepts_far_goals',False) else {}
    return memory.select(poses,response.ready,response.reachable,response.estimated_time_s,
                         now,hint,response.endpoint_clearance_cost,**extra)


class ObjectSearch(ObjectApproach):
    TERMINAL = ObjectApproach.TERMINAL | {'EXHAUSTED'}

    def __init__(self, category='box', *, namespace=None, field_scope_required=False, memory=None):
        super().__init__(category, namespace=namespace, node_name='object_search',
                         field_scope_required=field_scope_required,shared_geometry=True)
        self.memory = memory if memory is not None else ViewMemory(
            observation_s=self.declare_parameter('observation_s', .6).value)
        self.geometry = SearchGeometry(self,self.memory.map) if memory is None else None
        self.approach_map=self.memory.map
        self.approach_input=self.geometry
        self.budget = self.declare_parameter('search_budget_s', 180.).value
        self.max_goals = self.declare_parameter('search_max_goals', 24).value
        if not math.isfinite(self.budget) or self.budget <= 0 or self.max_goals < 1:
            raise ValueError('Positive search budget/goal limit required')
        self.started = None
        self.producer_epoch = None
        self.observation_since = 0
        self.vision_received = 0.
        self.query_source = self.active_source = None
        self.active_search_pose = None
        self.anchor = None
        self.search_goals = 0
        self.approach_started = False
        self.manual_requested = False
        self.after_stop = None
        self.remaining_candidates = []
        self.search_incomplete = False
        self.search_evaluations = []
        self.search_local_only = False
        self.search_dispatch = None
        self.active_search_stamp_ns=0
        self.decision_ready_ns=None
        self.last_decision_ms=None
        self.candidate_compute_ms=None
        # This task shares an executor with the MAVROS sender in production.
        # Process an immutable snapshot off-thread; never stall its 50 Hz timer.
        self.candidate_worker=self.policy_worker
        self.candidate_future=None
        self.timer.cancel();self.timer=self.create_timer(.05,self.tick)
        self.create_subscription(String, 'perception/objects', self.images, 1)
        self.create_subscription(MultiDOFJointTrajectory, 'offboard/reference', self.reference, 1)

    def request_candidates(self, now, *, local_only=False):
        self.search_local_only=local_only
        if not local_only:
            self.search_incomplete=False
            self.search_evaluations=[]
        if self.candidate_future is not None:self.candidate_future.cancel()
        snapshot=copy.deepcopy(self.memory)
        self.candidate_future=self.candidate_worker.submit(compute_view_candidates,snapshot,
            self.anchor,self.body_yaw,now,None,local_only)
        self.transition('SELECTING','按距离与前沿大小选择探索位置；检测独立运行')

    def poll_candidates(self):
        if not self.candidate_future.done():return
        future=self.candidate_future;self.candidate_future=None
        try:poses,predictions,relocation,elapsed=future.result()
        except Exception as error:
            self.stop_search('EXHAUSTED','前沿候选计算失败：'+str(error))
            return
        self.candidate_compute_ms=elapsed
        # Keep new RGB/scan evidence gathered while scoring; adopt only the
        # decision, and let the live native query admit or reject each goal.
        self.memory.predictions=predictions;self.memory.relocation=relocation
        if not poses:self.transition('EXHAUSTED','当前没有可用前沿或未尝试的补观察朝向')
        else:
            self.remaining_candidates=poses[9:]
            self.query_poses(poses[:9],'QUERY_SEARCH')

    def seed(self, msg):
        first = self.epoch is None
        super().seed(msg)
        if first and self.epoch is not None:
            p = msg.points[0].transforms[0].translation
            self.anchor = (p.x, p.y, self.height)

    def reference(self, msg):
        epoch = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        if epoch != self.epoch or msg.header.frame_id != self.frame or len(msg.points) != 1:
            return
        point = msg.points[0]
        if len(point.transforms) != 1:
            return
        # Search candidates are generated only at hover/arrival; preserve the
        # actual position reference for in-place looks, not drifting LIO XY.
        p = point.transforms[0].translation
        if all(math.isfinite(v) for v in (p.x,p.y,p.z)):
            self.anchor = (p.x,p.y,self.height)

    def preflight_ready(self):
        return self.geometry is None or self.geometry.fresh()

    def targets(self, msg):
        super().targets(msg)
        if self.epoch is None or self.stage in self.TERMINAL or self.snapshot is None:
            return
        epoch = self.snapshot.get('tracking_epoch_ns')
        # A detector restart does not reset geometric exploration. After a
        # target lock, the parent's same_world guard still revokes that lock.
        if isinstance(epoch, int) and epoch > 0:
            self.producer_epoch = epoch

    def images(self, msg):
        if self.epoch is None or self.stage in self.TERMINAL:
            return
        try:
            data = json.loads(msg.data)
            view = image_view(data, self.get_clock().now().nanoseconds, self.frame)
            if view is None or not self.memory.observe(*view,data['view_odom']):
                return
            self.vision_received = time.monotonic()
        except (ValueError, TypeError, KeyError):
            self.get_logger().warning('忽略无有效图像时刻位姿的观察消息')

    def manual(self, msg):
        self.manual_requested = True
        if self.goal_handle is None and self.send_future is None:
            self.transition('MANUAL', '已收到人工给点，停止后续自动搜索/接近')

    def extra_state(self):
        return dict(mode='search_then_approach', active_goal_kind=self.goal_kind,
                    pending_goal_kind=self.pending_kind if self.send_future else None,
                    search_goals=self.search_goals, recent_detection_frames=self.memory.qualified_count(),
                    search_elapsed_s=0. if self.started is None else time.monotonic()-self.started,
                    search_budget_s=self.budget, search_max_goals=self.max_goals,
                    local_candidate_reach_m=self.memory.step, observation_s=self.memory.observation_s,
                    search_strategy=getattr(self.memory,'strategy','geometric_frontier'),
                    search_station_clearance_m=getattr(self.memory,'station_margin',0.),
                    search_dispatch=self.search_dispatch,
                    search_incomplete=self.search_incomplete,
                    search_evaluations=self.search_evaluations,
                    geometry=self.memory.map.summary(),
                    perception_fresh=time.monotonic()-self.vision_received<=.75,
                    decision_ms=self.last_decision_ms,candidate_compute_ms=self.candidate_compute_ms,
                    selected_frontier=self.memory.predictions.get(tuple(self.pose)) if self.pose else None)

    def observe_at_arrival(self, reuse_settled_images=False):
        now=self.get_clock().now().nanoseconds
        self.observation_since = (self.memory.completed_view_since(self.active_search_pose,now,self.active_search_stamp_ns)
            if reuse_settled_images else now)
        self.decision_ready_ns=None
        self.transition('OBSERVING', '已停稳，短暂刷新几何；检测持续独立运行')

    def send(self, pose, kind='approach'):
        if kind=='search' and self.decision_ready_ns is not None:
            self.last_decision_ms=(self.get_clock().now().nanoseconds-self.decision_ready_ns)*1e-6
        if kind=='search':
            index=self.poses.index(pose)
            self.search_dispatch=('native_far_goal' if self.query_accumulated.outside_local_window[index]
                                  else 'local_query')
        super().send(pose,kind)
        if kind=='search' and self.search_dispatch=='native_far_goal':
            self.transition('SUBMITTING','远处观察目标通过场地准入；由同一 Navigate 逐段检查和执行')

    def stop_clearance(self, kind):
        return getattr(self.memory,'station_margin',0.) if kind=='search' else super().stop_clearance(kind)

    def accepted(self):
        if self.goal_kind == 'search':
            self.search_goals += 1
            self.active_search_stamp_ns=self.get_clock().now().nanoseconds
            self.active_search_pose, self.active_source = self.pose, self.query_source
            self.transition('NAVIGATING', '执行当前探索目标；可靠定位确认后才切换接近')
        else:
            super().accepted()

    def submission_rejected(self):
        if self.manual_requested:
            self.transition('MANUAL','人工给点优先；不重试自动搜索')
        elif self.after_stop and self.goal_handle is None:
            self.complete_stop()
        elif self.lock is not None and not self.approach_started:
            self.approach_started = True
            self.begin_approach(self.lock)
        elif self.goal_handle is not None:
            self.stop_search('BLOCKED' if self.lock else 'EXHAUSTED', '替换目标未被接纳')
        elif self.lock:
            super().submission_rejected()
        elif self.search_dispatch=='native_far_goal' and not self.search_local_only:
            self.memory.blocked(self.query_source,self.pose,time.monotonic())
            self.request_candidates(time.monotonic(),local_only=True)
        else:
            self.transition('EXHAUSTED', '规划器未接纳观察目标，结束本轮搜索')

    def complete_stop(self):
        stage, detail = self.after_stop
        self.after_stop = None
        self.cancel_reason = ''
        self.cancel_future = None
        self.transition(stage, detail)

    def stop_search(self, stage, detail):
        self.after_stop = (stage, detail)
        if stage in ('EXHAUSTED', 'BLOCKED', 'FAILED'):
            self.landing_reason = detail
        if self.goal_handle is None and self.send_future is None:
            self.complete_stop()
        else:
            super().cancel(detail, preserve_landing_intent=True)

    def task_error(self, detail):
        self.stop_search('FAILED',detail)

    def cancel(self, reason='用户取消目标任务'):
        # An external stop/reset overrides an internal resumable vision pause.
        self.after_stop = None
        super().cancel(reason)

    def poll_cancel(self):
        if self.after_stop and self.send_future is None and self.goal_handle is None:
            self.complete_stop()
        else:
            super().poll_cancel()
            if self.stage=='FAILED' and self.after_stop is not None:
                # An automatic vision/geometry pause must not terminate task
                # supervision while leaving its incumbent route unmanaged.
                self.after_stop=None
                self.landing_reason=self.landing_reason or '自动搜索停车请求未被接纳；请求 PX4 Land'
                self.transition('FAILED',self.landing_reason)

    def navigation_result(self, wrapped):
        result = wrapped.result
        if self.manual_requested:
            self.transition('MANUAL', '人工给点优先，不再自动下发目标')
        elif self.after_stop and (result.code in (Navigate.Result.CANCELED, Navigate.Result.BLOCKED) or
                                  (result.code == Navigate.Result.REACHED and wrapped.status == GoalStatus.STATUS_SUCCEEDED)):
            self.complete_stop()
        elif self.goal_kind == 'search' and result.code in (Navigate.Result.REACHED, Navigate.Result.BLOCKED):
            if result.code == Navigate.Result.REACHED and wrapped.status != GoalStatus.STATUS_SUCCEEDED:
                super().navigation_result(wrapped)
            elif self.lock is not None:
                # Confirmed target query is already in progress. The previous
                # search completing must not reset it or mark the object reached.
                return
            else:
                if result.code == Navigate.Result.REACHED:
                    self.memory.arrived(self.active_search_pose)
                else:
                    self.memory.blocked(self.active_source,self.active_search_pose,time.monotonic())
                self.observe_at_arrival(reuse_settled_images=result.code==Navigate.Result.REACHED)
        else:
            super().navigation_result(wrapped)

    def approach_unavailable(self, detail):
        # We may still be executing the incumbent search goal: do not simply
        # report BLOCKED and leave it running after finding the object.
        self.stop_search('BLOCKED', detail)

    def advance(self):
        if not self.permission_ok():
            return
        if self.started is None:
            self.started = time.monotonic()
        self.poll_navigation()
        if self.stage in self.TERMINAL:
            return
        if self.stage == 'CANCELING':
            self.poll_cancel()
            return
        if self.manual_requested:
            return  # allow current planner result, never submit another automatic goal
        if not self.approach_budget_ok():return
        if self.planner_phase in ('ERROR', 'STOPPED') and time.monotonic()-self.planner_received <= .5:
            self.transition('RELEASED', '规划器执行已结束，不再发送搜索目标')
            return
        if not self.ready():
            return
        # Confirmation has priority even during the incumbent TURN/MOVE or its
        # query. Replace through the same planner action; no mandatory stop.
        if self.lock is None and self.snapshot is not None:
            lock = lock_target(self.snapshot,self.category,self.body,self.get_clock().now().nanoseconds,
                               self.frame,require_scope=self.field_scope_required)
            if lock is not None:
                self.lock = lock
        if self.lock is not None:
            if self.stage == 'RESELECT_APPROACH':
                self.begin_approach(self.lock)
            elif not self.approach_started and self.send_future is None:
                self.approach_started = True
                self.begin_approach(self.lock)
            if self.stage == 'PLAN_APPROACH':
                self.poll_approach_plan()
            if self.stage == 'QUERYING':
                self.poll_approach()
            return
        now = time.monotonic()
        if now-self.started >= self.budget or (self.search_goals >= self.max_goals and self.goal_handle is None and self.send_future is None):
            self.stop_search('EXHAUSTED', '本轮搜索预算用尽，未确认目标')
            return
        if not self.preflight_ready():
            if self.stage!='WAIT_GEOMETRY':
                self.stop_search('WAIT_GEOMETRY','搜索几何停更，检查停车后等待恢复')
            return
        if self.stage in ('WAIT_PERMISSION', 'WAIT_GEOMETRY'):
            self.observe_at_arrival()
        if self.stage in ('SUBMITTING', 'NAVIGATING'):
            return
        if self.stage == 'OBSERVING' and self.memory.observed(self.observation_since,self.get_clock().now().nanoseconds):
            self.decision_ready_ns=self.get_clock().now().nanoseconds
            self.query_source = self.anchor
            self.request_candidates(now)
        if self.stage=='SELECTING':
            self.poll_candidates()
        if self.stage == 'QUERY_SEARCH':
            if now-self.query_started > .75:
                self.transition('EXHAUSTED', '观察候选查询超时')
                return
            if self.query_future.done():
                response = self.query_result()
                if response is None:return
                self.search_evaluations.append(self.evaluation)
                self.search_incomplete |= not all(response.evaluated)
                pose = select_search_pose(self.memory,self.poses,response,now)
                if pose is None:
                    # Only explicit completed denials enter failure memory.
                    # An uncomputed candidate is not a blocked station.
                    if response.ready:
                        for p,done,ok,far in zip(self.poses,response.evaluated,
                                response.reachable,response.outside_local_window):
                            if done and not ok and not far:self.memory.blocked(self.query_source,p,now)
                    if response.ready and self.remaining_candidates:
                        poses=self.remaining_candidates[:9]
                        self.remaining_candidates=self.remaining_candidates[9:]
                        self.query_poses(poses,'QUERY_SEARCH')
                    elif (response.ready and not self.search_local_only and
                          any(p.get('mode')=='frontier' for p in self.memory.predictions.values())):
                        # The ranked list may contain mainly regional goals.
                        # Check nearby candidates once rather than declaring the
                        # whole field unreachable; do not relax native denial.
                        self.request_candidates(now,local_only=True)
                    else:
                        self.transition('EXHAUSTED', '探索几何查询未就绪：'+response.detail if not response.ready else
                                        '部分探索候选未完成计算，已检查其他候选但未获得可提交目标'
                                        if self.search_incomplete else '当前局部范围无可用观察路线')
                else:
                    self.send(pose,'search')
