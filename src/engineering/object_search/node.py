"""Confirmed object -> checked approach -> face target and hold.

No arming, takeoff, Land, MAVROS or reference publisher. One locked object;
bounded stop-pose reselection after a checked stop. Instantiate AFTER the
existing planner/Offboard mission starts.
"""
import json
import math
import signal
import time
import copy
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped
from std_msgs.msg import String
from visualization_msgs.msg import Marker
from trajectory_msgs.msg import MultiDOFJointTrajectory
from ego_planner.action import Navigate
from ego_planner.msg import ExecutionState
from ego_planner.srv import EvaluateGoals

from .policy import lock_target, same_world, select_approach
from .approach import plan_approach, stop_margin, STOP_MARGIN
from .visibility import VisibilityMap, project_config
from .geometry_input import SearchGeometry


class ObjectApproach(Node):
    TERMINAL = {'REACHED', 'BLOCKED', 'FAILED', 'MANUAL', 'RELEASED', 'CANCELED'}
    MAX_APPROACH_RETRIES = 3

    def __init__(self, category='box', *, namespace=None, node_name='object_approach', field_scope_required=False,
                 shared_geometry=False):
        super().__init__(node_name, namespace=namespace)
        self.category = category
        self.field_scope_required = field_scope_required
        self.stage, self.detail = 'WAIT_PERMISSION', '等待起飞悬停后的规划执行许可'
        self.epoch = self.frame = self.height = None
        self.seed_received = self.body_received = self.planner_received = 0.
        self.body = self.snapshot = self.lock = self.pose = None
        self.planner_phase = ''
        self.query_future = self.send_future = self.goal_handle = self.result_future = None
        self.cancel_future = None
        self.cancel_reason = ''
        self.feedback = None
        self.query_started = 0.
        self.query_indices = []
        self.query_attempts = []
        self.query_accumulated = None
        self.poses = []
        self.goal_kind = self.pending_kind = "approach"
        self.generation = self.pending_generation = 0
        self.last_goal_id = None
        self.evaluation = None
        self.approach_dispatch = None
        self.body_yaw = 0.
        self.manual_requested = False
        self.landing_reason = ''
        self.standoff = self.declare_parameter('surface_standoff_m', 1.2).value
        if not math.isfinite(self.standoff) or self.standoff <= 0:
            raise ValueError('surface_standoff_m must be positive')
        self.approach_remaining = []
        self.approach_far = []
        self.approach_evaluations = []
        self.approach_incomplete = False
        self.approach_retries = 0
        self.approach_failed_stops = []
        self.approach_retry_reason = ''
        self.approach_transits = []
        self.approach_kind = 'approach'
        self.approach_plan = None
        self.approach_future = None
        self.approach_started_at = None
        self.policy_worker = ThreadPoolExecutor(max_workers=1,thread_name_prefix='object_policy')
        self.approach_map = None if shared_geometry else VisibilityMap(
            project_config(Path(__file__).resolve().parents[3]))
        self.approach_input = None if shared_geometry else SearchGeometry(self,self.approach_map)
        self.navigate = ActionClient(self, Navigate, 'planning/navigate')
        self.query = self.create_client(EvaluateGoals, 'planning/evaluate_goals')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(String, 'object_search/state', qos)
        self.target_publisher = self.create_publisher(Marker, 'object_search/target_marker', qos)
        self.create_subscription(MultiDOFJointTrajectory, 'offboard/tracking_seed', self.seed, qos)
        self.create_subscription(ExecutionState, 'planning/execution_state', self.planner_state, 1)
        self.create_subscription(PoseStamped, 'localization/pose', self.position, qos_profile_sensor_data)
        self.create_subscription(String, 'perception/targets', self.targets, 1)
        self.create_subscription(PoseStamped, '/move_base_simple/goal', self.manual, 1)
        self.timer = self.create_timer(.1, self.tick)

    def destroy_node(self):
        self.policy_worker.shutdown(wait=True,cancel_futures=True)
        return super().destroy_node()

    def transition(self, stage, detail):
        if (self.stage, self.detail) != (stage, detail):
            self.get_logger().info(f'{stage}: {detail}')
        self.stage, self.detail = stage, detail
        if stage in ('EXHAUSTED', 'BLOCKED'):
            self.landing_reason = detail
        elif stage in ('MANUAL', 'RELEASED', 'CANCELED'):
            self.landing_reason = ''

    def seed(self, msg):
        if self.stage in self.TERMINAL:
            return
        epoch = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        if not msg.points:
            if self.epoch is not None:
                self.transition('RELEASED', '执行许可结束；本次目标任务不自动恢复')
            return
        if self.epoch is not None and epoch != self.epoch:
            self.transition('RELEASED', '执行期改变；不复用旧世界目标')
            return
        if len(msg.points) != 1 or len(msg.points[0].transforms) != 1 or epoch <= 0:
            return
        self.epoch, self.frame = epoch, msg.header.frame_id
        self.height = msg.points[0].transforms[0].translation.z
        self.seed_received = time.monotonic()

    def position(self, msg):
        p = msg.pose.position
        age = (self.get_clock().now().nanoseconds-
               msg.header.stamp.sec*1_000_000_000-msg.header.stamp.nanosec)*1e-9
        if msg.header.frame_id == self.frame and -.05 <= age <= .5 and all(
                math.isfinite(v) for v in (p.x, p.y, p.z)):
            self.body = (p.x, p.y, p.z)
            q = msg.pose.orientation
            self.body_yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            self.body_received = time.monotonic()

    def planner_state(self, msg):
        epoch = msg.execution_epoch.sec*1_000_000_000+msg.execution_epoch.nanosec
        if epoch == self.epoch:
            self.planner_phase = msg.phase
            self.planner_received = time.monotonic()

    def targets(self, msg):
        try:
            snapshot = json.loads(msg.data)
            if not isinstance(snapshot, dict):
                return
            self.snapshot = snapshot
            if self.lock and not same_world(self.lock, snapshot) and self.stage not in self.TERMINAL:
                self.cancel('感知记录坐标系或生产期改变；撤销本次接近')
        except (ValueError, TypeError):
            self.get_logger().warning('忽略格式错误的感知目标消息')

    def manual(self, msg):
        self.manual_requested = True
        # Planner decides validity; only its PREEMPTED result cancels an active
        # action. Before an action exists, any manual intent disables auto-send.
        if self.stage not in self.TERMINAL and self.send_future is None and self.goal_handle is None:
            self.transition('MANUAL', '已收到人工给点；不再自动下发纸箱目标')

    def cancel(self, reason='用户取消目标任务', *, preserve_landing_intent=False):
        if not preserve_landing_intent:
            self.landing_reason = ''
        if self.stage in self.TERMINAL:
            return
        self.cancel_reason = reason
        if self.goal_handle is not None and self.cancel_future is None:
            self.cancel_future = self.goal_handle.cancel_goal_async()
        self.transition('CANCELING', reason)

    def stop_clearance(self, kind):
        # Stop/face-target reserve, not an expansion of the passage map.
        return STOP_MARGIN

    def send(self, pose, kind='approach'):
        goal = Navigate.Goal()
        goal.header.frame_id = self.frame
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.execution_epoch.sec, goal.execution_epoch.nanosec = divmod(self.epoch, 1_000_000_000)
        goal.target = Point(x=float(pose[0]), y=float(pose[1]), z=float(pose[2]))
        goal.use_yaw, goal.yaw = True, float(pose[3])
        goal.stop_clearance_m = float(self.stop_clearance(kind))
        self.pose, self.pending_kind = pose, kind
        self.pending_generation = self.generation+1
        generation = self.pending_generation
        # Keep the incumbent handle until the replacement is ACCEPTED. If
        # admission fails, search can still request its checked cancellation.
        self.send_future = self.navigate.send_goal_async(goal, feedback_callback=
            lambda m: self.on_feedback(m) if self.generation == generation else None)
        detail = ('最终接近点在局部窗口外；提交全局合法目标，由 EGO 逐段检查和重规划'
                  if kind == 'approach' and self.approach_dispatch == 'native_far_goal' else
                  '候选位置已通过局部几何查询；等待规划器接纳')
        self.transition('SUBMITTING', detail)

    def on_feedback(self, message):
        f = message.feedback
        self.feedback = dict(phase=f.phase, position_error_m=f.position_error_m,
                             yaw_error_rad=f.yaw_error_rad, map_fresh=f.map_fresh)

    def extra_state(self):
        return {}

    def target_marker(self):
        marker = Marker()
        marker.header.frame_id = self.lock.frame_id if self.lock else (self.frame or 'odom')
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns, marker.id = 'locked_target', 0
        marker.action = Marker.DELETE
        if self.lock is None or self.stage in ('MANUAL','RELEASED','CANCELED','FAILED'):
            return marker
        marker.type, marker.action = Marker.SPHERE, Marker.ADD
        marker.pose.orientation.w = 1.
        marker.pose.position.x,marker.pose.position.y,marker.pose.position.z = self.lock.point_m
        marker.scale.x = marker.scale.y = marker.scale.z = .16
        marker.color.r,marker.color.g,marker.color.b,marker.color.a = .2,1.,.55,1.
        return marker

    def tick(self):
        try:
            self.advance()
        except (ValueError, TypeError, KeyError, RuntimeError) as error:
            self.task_error('任务端错误：'+str(error))
        self.publisher.publish(String(data=json.dumps(dict(
            stage=self.stage, detail=self.detail, category=self.category,
            execution_epoch_ns=self.epoch, target=self.lock.record() if self.lock else None,
            surface_standoff_m=self.standoff, goal_pose=self.pose,
            approach_pose=self.pose if self.pending_kind == 'approach' else None,
            action_goal_id=self.last_goal_id, feedback=self.feedback,
            landing_reason=self.landing_reason,
            approach_dispatch=self.approach_dispatch,
            approach_evaluations=self.approach_evaluations,
            approach_incomplete=self.approach_incomplete,
            approach_retries=self.approach_retries,
            approach_failed_stops=self.approach_failed_stops,
            approach_retry_reason=self.approach_retry_reason,
            approach_kind=self.approach_kind,
            approach_transits=self.approach_transits,
            approach_plan=self.approach_plan,
            approach_elapsed_s=0. if self.approach_started_at is None else time.monotonic()-self.approach_started_at,
            evaluation=self.evaluation,
            **self.extra_state()), ensure_ascii=False, allow_nan=False)))
        self.target_publisher.publish(self.target_marker())

    def task_error(self, detail):
        # Internal failure is NOT an operator cancel. Preserve automatic Land
        # intent while the existing planner checks cancellation/braking.
        self.landing_reason=detail
        self.cancel(detail,preserve_landing_intent=True)

    def permission_ok(self):
        if self.stage in self.TERMINAL or self.epoch is None:
            return False
        if time.monotonic()-self.seed_received > .6:
            self.transition('RELEASED', '执行许可停更；不再发送目标')
            return False
        return True

    def poll_navigation(self):
        if self.send_future is not None and self.send_future.done():
            handle = self.send_future.result()
            self.send_future = None
            if not handle.accepted:
                self.submission_rejected()
                return
            self.goal_handle = handle
            self.result_future = handle.get_result_async()
            self.cancel_future = None
            self.goal_kind, self.generation = self.pending_kind, self.pending_generation
            self.last_goal_id = [int(v) for v in handle.goal_id.uuid]
            if self.cancel_reason:
                self.cancel_future = handle.cancel_goal_async()
                self.transition('CANCELING', self.cancel_reason)
            else:
                self.accepted()
        if self.result_future is not None and self.result_future.done():
            wrapped = self.result_future.result()
            self.result_future = self.goal_handle = None
            # An incumbent finishing while its replacement RPC is pending must
            # not terminate or overwrite the replacement task's state.
            if self.send_future is None:
                self.navigation_result(wrapped)

    def accepted(self):
        self.transition('NAVIGATING', '沿已测连接绕开遮挡，到位后选择停靠区域'
                        if self.goal_kind=='approach_transit' else
                        '已锁定同一纸箱；暂时漏检不会取消接近')

    def submission_rejected(self):
        self.transition('BLOCKED', '规划器未接纳接近目标；结束本次接近并请求 Land')

    def navigation_result(self, wrapped):
        result = wrapped.result
        if (self.goal_kind=='approach_transit' and result.code==Navigate.Result.REACHED and
                wrapped.status==GoalStatus.STATUS_SUCCEEDED and not self.manual_requested and
                not self.cancel_reason and not self.landing_reason):
            self.approach_transits.append(tuple(self.pose))
            self.transition('RESELECT_APPROACH','已绕到接近位置；保留同一纸箱，重算最终停靠区域')
            return
        if (result.code == Navigate.Result.BLOCKED and
                wrapped.status == GoalStatus.STATUS_ABORTED and self.retry_approach(result.detail)):
            return
        stage = {Navigate.Result.REACHED: 'REACHED', Navigate.Result.BLOCKED: 'BLOCKED',
                 Navigate.Result.CANCELED: 'CANCELED', Navigate.Result.PREEMPTED: 'MANUAL',
                 Navigate.Result.PERMISSION_LOST: 'RELEASED'}.get(result.code, 'FAILED')
        if result.code == Navigate.Result.REACHED and wrapped.status != GoalStatus.STATUS_SUCCEEDED:
            stage = 'FAILED'
        if stage in ('CANCELED','REACHED') and self.landing_reason:
            stage='FAILED'
        self.transition(stage, self.landing_reason if stage=='FAILED' and self.landing_reason else result.detail)

    def retry_approach(self, detail):
        # Native BLOCKED is returned only after its collision-checked stop has
        # actually settled. Never retry from feedback saying BRAKE/BLOCKED, an
        # unaccepted replacement, a canceled goal or an input/permission loss.
        if (self.goal_kind not in ('approach','approach_transit') or self.lock is None or self.pose is None or
                self.stage != 'NAVIGATING' or self.manual_requested or self.cancel_reason or
                self.landing_reason or self.goal_handle is not None or self.send_future is not None):
            return False
        self.approach_failed_stops.append(tuple(self.pose))
        self.approach_retry_reason = detail
        if self.approach_retries >= self.MAX_APPROACH_RETRIES:
            return False
        self.approach_retries += 1
        self.transition('RESELECT_APPROACH',
            f'接近受阻且已检查停车；保留同一纸箱，重选停靠点 {self.approach_retries}/{self.MAX_APPROACH_RETRIES}')
        return True

    def poll_cancel(self):
        if self.send_future is None and self.goal_handle is None:
            self.transition('FAILED' if self.landing_reason else 'CANCELED', self.cancel_reason)
        elif self.cancel_future is not None and self.cancel_future.done() and not self.cancel_future.result().goals_canceling:
            if (self.goal_handle is not None and self.result_future is not None and
                    self.goal_handle.status in (GoalStatus.STATUS_SUCCEEDED,
                        GoalStatus.STATUS_ABORTED,GoalStatus.STATUS_CANCELED)):
                # Status and result use separate ROS channels. An already
                # finished goal cannot be canceled; consume its final result
                # rather than mistaking the empty cancel ACK for an active
                # route refusing to stop.
                return
            self.transition('FAILED', '取消未被接纳；现有目标可能仍在执行，请检查规划状态或人工接管')

    def ready(self):
        now = time.monotonic()
        return (self.body is not None and now-self.body_received <= .5 and now-self.planner_received <= .5 and
                self.navigate.server_is_ready() and self.query.service_is_ready())

    def query_poses(self, poses, stage):
        self.poses = poses
        self.evaluation = dict(kind=stage,stamp_ns=self.get_clock().now().nanoseconds,
                               poses=poses,response=None,
                               stop_clearance_m=self.stop_clearance('search' if stage=='QUERY_SEARCH' else 'approach'))
        self.query_started = time.monotonic()
        self.query_attempts = [0]*len(poses)
        self.query_accumulated = SimpleNamespace(ready=True,detail='',
            evaluated=[False]*len(poses),reachable=[False]*len(poses),outside_local_window=[False]*len(poses),
            path_length_m=[math.inf]*len(poses),estimated_time_s=[math.inf]*len(poses),
            endpoint_clearance_cost=[math.inf]*len(poses))
        self.submit_query(list(range(len(poses))))
        self.transition(stage, '使用当前地图/围栏比较候选位置与转向代价')

    def submit_query(self, indices):
        self.query_indices = indices
        request = EvaluateGoals.Request()
        request.header.frame_id = self.frame
        request.execution_epoch.sec, request.execution_epoch.nanosec = divmod(self.epoch, 1_000_000_000)
        request.targets = [Point(x=float(self.poses[i][0]), y=float(self.poses[i][1]), z=float(self.poses[i][2])) for i in indices]
        request.terminal_yaws = [self.poses[i][3] for i in indices]
        request.stop_clearance_m = float(self.evaluation['stop_clearance_m'])
        self.query_future = self.query.call_async(request)

    def query_result(self):
        r = self.query_future.result()
        fields = ('evaluated','reachable','outside_local_window','path_length_m',
                  'estimated_time_s','endpoint_clearance_cost')
        if any(len(getattr(r,k)) != len(self.query_indices) for k in fields):
            raise ValueError('候选查询回复数量不匹配')
        merged = self.query_accumulated
        for j,i in enumerate(self.query_indices):
            self.query_attempts[i] += 1
            if r.evaluated[j]:
                for key in fields:getattr(merged,key)[i] = getattr(r,key)[j]
        pending = [i for i,done in enumerate(merged.evaluated) if not done]
        # Only budget-uncomputed candidates are retried, least-attempted first.
        # One shared 0.75 s wall budget and at most two attempts per candidate;
        # never confuse missing computation with negative geometric evidence.
        if r.ready and pending and time.monotonic()-self.query_started < .65:
            remaining = sorted((i for i in pending if self.query_attempts[i]<2),key=lambda i:self.query_attempts[i])
            if remaining:
                # Isolate follow-ups: a hard first A* must not repeatedly use
                # the budget intended for the later, easy alternatives.
                self.submit_query(remaining[:1])
                return None
        merged.ready = r.ready
        merged.detail = r.detail
        if pending:
            merged.detail = '部分候选几何查询未完成；仅使用已完成的可达结果' if r.ready else r.detail
        r = merged
        # Preserve why a candidate was selected/rejected in the flight bag;
        # invalid/uncomputed costs are null, not nonstandard JSON Infinity.
        self.evaluation['response'] = dict(ready=bool(r.ready),detail=r.detail,
            evaluated=[bool(v) for v in r.evaluated],
            query_attempts=list(self.query_attempts),
            reachable=[bool(v) for v in r.reachable],
            outside_local_window=[bool(v) for v in r.outside_local_window],
            path_length_m=[float(v) if math.isfinite(v) else None for v in r.path_length_m],
            estimated_time_s=[float(v) if math.isfinite(v) else None for v in r.estimated_time_s])
        self.evaluation['response']['endpoint_clearance_cost'] = [float(v) if math.isfinite(v) else None
                                                                  for v in r.endpoint_clearance_cost]
        return r

    def begin_approach(self, lock):
        self.lock = lock
        if self.approach_started_at is None:self.approach_started_at=time.monotonic()
        age=(self.get_clock().now().nanoseconds-self.approach_map.stamp_ns)*1e-9
        if not -.05<=age<=.5:
            self.approach_unavailable('接近几何未就绪；不使用过期几何生成停靠点')
            return
        snapshot=copy.deepcopy(self.approach_map)
        self.approach_future=self.policy_worker.submit(plan_approach,snapshot,lock,
            tuple(self.body),self.height,self.standoff,tuple(self.approach_failed_stops),tuple(self.approach_transits))
        self.transition('PLAN_APPROACH','根据已观测障碍、停靠余量和绕行连接选择接近区域')

    def approach_budget_ok(self):
        if (not self.manual_requested and self.approach_started_at is not None and
                time.monotonic()-self.approach_started_at>=180.):
            self.task_error('接近任务超过 180 秒；检查停车后请求 Land')
            return False
        return True

    def poll_approach_plan(self):
        if not self.approach_future.done():return
        plan=self.approach_future.result();self.approach_future=None
        self.approach_kind=plan['kind']
        self.approach_plan={k:v for k,v in plan.items()if k!='poses'}
        poses=plan['poses']
        self.approach_remaining, self.approach_far, self.approach_evaluations = poses[9:], [], []
        self.approach_incomplete = False
        if not poses:
            self.approach_unavailable(plan['detail'])
            return
        self.query_poses(poses[:9], 'QUERYING')

    def approach_unavailable(self, detail):
        self.transition('BLOCKED', detail)

    def poll_approach(self):
        # A completed RPC is not necessarily a timely RPC. Do not submit a
        # result held beyond the existing wall budget by a delayed callback.
        if time.monotonic()-self.query_started > .75:
            self.approach_unavailable('候选查询超时；未发送接近目标')
            return
        if self.query_future.done():
            response = self.query_result()
            if response is None:return
            self.approach_evaluations.append(self.evaluation)
            self.approach_incomplete |= not all(response.evaluated)
            # Native local queries can legitimately forget past observations.
            # Recheck latest static task evidence too, including FAR endpoints.
            admissible=stop_margin(self.approach_map,[p[:2]for p in self.poses])>=STOP_MARGIN-1e-9
            reachable=[ok and bool(safe)for ok,safe in zip(response.reachable,admissible)]
            pose = select_approach(self.poses, response.ready, reachable, response.estimated_time_s,
                                   response.endpoint_clearance_cost)
            if self.approach_kind=='approach_transit':
                # Progress to the approach region was ranked by the coarse
                # route policy; don't replace it by the shortest tiny move.
                pose=next((p for p,ok,done,far in zip(self.poses,reachable,
                    response.evaluated,response.outside_local_window)if response.ready and ok and done and not far),None)
            self.approach_dispatch = 'local_query' if pose is not None else None
            if pose is None and response.ready:
                # OUTSIDE is not BLOCKED. Navigate already accepts a global
                # destination and EGO checks each local trajectory against the
                # current window. Do not turn a temporary task relay into a
                # fixed final stop near an obstacle, or claim the far route is
                # observed/clear. Prefer a locally checked approach if present.
                if self.approach_kind=='approach':
                    self.approach_far.extend(p for p, outside, done, safe in
                        zip(self.poses,response.outside_local_window,response.evaluated,admissible) if outside and done and safe)
                if self.approach_remaining:
                    poses, self.approach_remaining = self.approach_remaining[:9], self.approach_remaining[9:]
                    self.query_poses(poses, 'QUERYING')
                    return
                if self.approach_far:
                    valid=[p for p,m in zip(self.approach_far,stop_margin(self.approach_map,
                           [p[:2]for p in self.approach_far]))if m>=STOP_MARGIN-1e-9]
                    pose = min(valid,key=lambda p:(
                        round(math.dist(p[:2],self.lock.point_m[:2])-self.standoff,6),
                        math.dist(self.body[:2],p[:2]))) if valid else None
                    if pose is not None:self.approach_dispatch = 'native_far_goal'
            if pose is None:
                detail = ('接近几何查询未就绪：'+response.detail if not response.ready else
                          '部分接近候选未完成计算，已检查其他批次但未得到可提交目标' if self.approach_incomplete else
                          '无合法可用接近位置；不自动换箱或穿越占据')
                self.approach_unavailable(detail)
            else:
                self.send(pose,self.approach_kind)

    def advance(self):
        if not self.permission_ok():
            return
        self.poll_navigation()
        if self.stage in self.TERMINAL:
            return
        if self.stage == 'CANCELING':
            self.poll_cancel()
            return
        if not self.approach_budget_ok():return
        if self.stage in ('SUBMITTING', 'NAVIGATING'):
            return
        if self.planner_phase in ('ERROR', 'STOPPED') and time.monotonic()-self.planner_received <= .5:
            self.transition('RELEASED', '规划器执行已结束')
            return
        if not self.ready():
            return
        if self.stage == 'RESELECT_APPROACH':
            self.begin_approach(self.lock)
        if self.stage == 'PLAN_APPROACH':
            self.poll_approach_plan()
        if self.stage == 'WAIT_PERMISSION':
            self.transition('WAIT_TARGET', '等待同一纸箱的多帧可靠定位；此阶段保持悬停')
        if self.stage == 'WAIT_TARGET' and self.snapshot is not None:
            lock = lock_target(self.snapshot, self.category, self.body, self.get_clock().now().nanoseconds,
                               self.frame,require_scope=self.field_scope_required)
            if lock is not None:
                self.begin_approach(lock)
        if self.stage == 'QUERYING':
            self.poll_approach()


def main():
    stopping = False
    def stop(_signal, _frame):
        nonlocal stopping
        stopping = True
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ObjectApproach()
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=.05)
        node.cancel()
        end = time.monotonic()+10.
        while rclpy.ok() and node.stage not in node.TERMINAL and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
    finally:
        if node.stage not in node.TERMINAL:
            node.get_logger().warning('取消未确认完成；现有规划仍可能执行，请人工接管并检查状态')
        node.navigate.destroy()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
