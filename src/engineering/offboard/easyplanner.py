"""Shared flight mission: takeoff, navigation or object search/approach."""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import Trigger
from mavros_msgs.msg import State, ExtendedState

from recording import FlightRecording


class EasyPlannerTask(Node):
    NAVIGATION_READY_TEXT = '已接入轨迹执行，可在 RViz 给点；到达后保持悬停，等待下一点或遥控器接管'
    def __init__(self, *, namespace=None, obstacles=False, perception=False):
        super().__init__('easyplanner_task', namespace=namespace)
        self.state = None
        self.received = 0.
        self.sampler_received = 0.
        self.stage = 'ready'
        self.obstacles = obstacles
        self.with_perception = perception
        self.perception_state = None
        self.perception_received = 0.
        self.map_state = None
        self.map_received = 0.
        self.check_future = None
        self.check_started = self.check_after = 0.
        self.check_detail = '规划器场地检查未完成'
        self.expected_session = None
        self.future = None
        self.requested = self.started = time.monotonic()
        self.done = False
        self.error = ''
        self.execution_started = False
        self.owns_session = False
        self.requested_action = None
        self.fcu = self.landed_feedback = None
        self.fcu_received = self.landed_received = 0.
        self.saw_armed = False
        self.object_task = self.object_landing = None
        self.arrival_position_m = .04
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'offboard/state', self.status, qos)
        self.create_subscription(String, 'planning/sampler_state', self.sampler_status, qos)
        self.create_subscription(State, 'mavros/state', self.fcu_status, qos_profile_sensor_data)
        self.create_subscription(ExtendedState, 'mavros/extended_state', self.landed_status, qos_profile_sensor_data)
        self.actions = {name: self.create_client(Trigger, 'offboard/' + name)
                        for name in ('takeoff', 'track', 'land', 'hold')}
        self.planner_stop = self.create_client(Trigger, 'planning/stop')
        self.planner_check = self.create_client(Trigger, 'planning/check_takeoff')
        if obstacles:
            self.create_subscription(String, 'planning/map_state', self.map_status, 1)
        if perception:
            self.create_subscription(String, '/perception/status', self.perception_status, 1)
        self.timer = self.create_timer(.05, self.step)

    def status(self, msg):
        self.state = json.loads(msg.data)
        self.received = time.monotonic()

    def sampler_status(self, msg):
        self.sampler_received = time.monotonic()

    def map_status(self, msg):
        self.map_state = json.loads(msg.data)
        self.map_received = time.monotonic()

    def perception_status(self, msg):
        self.perception_state = json.loads(msg.data)
        self.perception_received = time.monotonic()

    def perception_ready(self, now):
        # Only a prerequisite of this new diagnostic mission, not of existing flights.
        return (not self.with_perception or
                (self.perception_state is not None and now - self.perception_received < 4.5 and
                 self.perception_state.get('status') == 'running' and
                 self.perception_state.get('world_transform_status') == 'ready_at_image_stamp' and
                 (not getattr(self.object_task, 'field_scope_required', False) or
                  self.perception_state.get('field_scope_enabled') is True) and
                 (not hasattr(self.object_task,'preflight_ready') or self.object_task.preflight_ready()) and
                 self.count_publishers('/perception/objects') == 1 and
                 self.count_publishers('/perception/targets') == 1))

    def map_ready(self, now):
        return (not self.obstacles or
                (self.map_state is not None and now - self.map_received <= .5 and
                 bool(self.map_state.get('fresh'))))

    def planner_ready(self, now):
        if self.check_future is not None:
            if not self.check_future.done():
                if now - self.check_started > 3.:
                    self.finish('规划器起飞检查回复超时，未请求起飞', error=True)
                return False
            try:
                result = self.check_future.result()
                self.check_detail = result.message
            except Exception as error:
                self.finish('规划器起飞检查失败：' + str(error), error=True)
                return False
            self.check_future = None
            if result.success:
                return True
            self.check_after = now + .2
        if now >= self.check_after and self.planner_check.service_is_ready():
            self.check_started = now
            self.check_future = self.planner_check.call_async(Trigger.Request())
        return False

    def fcu_status(self, msg):
        self.fcu, self.fcu_received = msg, time.monotonic()
        if self.owns_session and msg.armed:
            self.saw_armed = True

    def landed_status(self, msg):
        self.landed_feedback, self.landed_received = msg, time.monotonic()

    def flight_feedback_fresh(self):
        now = time.monotonic()
        return (self.fcu is not None and self.landed_feedback is not None and self.fcu.connected and
                now - self.fcu_received <= 2.5 and now - self.landed_received <= 2.5)

    def landed_locked(self):
        return (self.saw_armed and self.flight_feedback_fresh() and not self.fcu.armed and
                self.landed_feedback.landed_state == ExtendedState.LANDED_STATE_ON_GROUND)

    def finish(self, detail, error=False):
        self.done, self.error = True, detail if error else ''
        (self.get_logger().error if error else self.get_logger().info)(detail)

    def request(self, name):
        if not self.actions[name].service_is_ready():
            self.finish(name + ' 服务不可用', error=True)
            return
        self.requested = time.monotonic()
        self.requested_action = name
        self.future = self.actions[name].call_async(Trigger.Request())
        self.get_logger().info('请求 ' + name)

    def finish_object_task(self, now):
        obj = self.object_task
        if obj is None or self.object_landing is None:
            return
        s = self.state
        owned = (self.owns_session and s['session'] == self.expected_session and
                 s['phase'] == 'TRACK' and s['mode'] == 'OFFBOARD' and s['armed'])
        at_goal = (obj.body is not None and obj.pose is not None and
                   now-obj.body_received <= .5 and math.dist(obj.body, obj.pose[:3]) <= self.arrival_position_m)
        reason = self.object_landing.decide(now, owned=owned, manual=obj.manual_requested,
            outcome=obj.stage, landing_reason=obj.landing_reason,
            settled=bool(s.get('settled')), at_goal=at_goal)
        if reason:
            self.get_logger().info(reason + '；请求 PX4 Land')
            self.stage = 'landing'
            self.request('land')

    def step(self):
        if self.done:
            return
        now = time.monotonic()
        if self.future is not None:
            if not self.future.done():
                if now - self.requested > 3.:
                    self.finish('操作回复超时；不重复发送，请查看执行节点或人工接管', error=True)
                return
            try:
                result = self.future.result()
                if not result.success:
                    self.finish('操作未接受：' + result.message, error=True)
                    return
                if self.requested_action == 'takeoff':
                    self.owns_session = True
            except Exception as error:
                self.finish('操作失败：' + str(error), error=True)
                return
            self.future = None
        if self.state is None or now - self.received > 1.:
            if self.stage != 'ready' or now - self.started > 20.:
                self.finish('执行节点状态未收到或停更', error=True)
            return
        s = self.state
        if self.stage == 'ready':
            if s['phase'] not in ('IDLE', 'RELEASED') or s['armed']:
                self.finish('任务只从已上锁地面状态开始，不接管已有飞行', error=True)
                return
            source_ready = (now - self.sampler_received < .5 and self.planner_stop.service_is_ready() and
                self.count_publishers('offboard/reference') == 1 and
                self.count_publishers('planning/bspline') == 1 and
                self.count_publishers('planning/trajectory') == 1 and
                self.count_subscribers('offboard/frame_alignment') >= 1 and
                self.count_subscribers('offboard/tracking_seed') >= 2)
            # The readiness service can succeed before the first 5 Hz map
            # status arrives. Require that status BEFORE owning a flight session,
            # rather than immediately cancelling a newly accepted takeoff.
            if not self.map_ready(now):
                source_ready = False
                self.check_detail = '等待首条新鲜地图状态'
            if not self.perception_ready(now):
                source_ready = False
                self.check_detail = '等待感知推理及图像时刻的世界坐标变换就绪，不要求起飞前看见箱子'
            if s['ready'] and source_ready and self.planner_ready(now):
                self.expected_session = s['session'] + 1
                self.stage = 'takeoff'
                self.request('takeoff')
            elif now - self.started > 20.:
                self.finish('起飞未就绪：' + (s['readiness'] or self.check_detail or '规划器/采样器未就绪或存在重复实例'), error=True)
            return
        if s['session'] != self.expected_session:
            if now - self.requested > 1.:
                self.finish('任务编号改变；退出，不重新起飞', error=True)
            return
        if s['phase'] == 'RELEASED':
            self.finish('人工或飞控已接管；本次规划结束，不自动恢复')
            return
        if s['phase'] == 'LANDING':
            self.finish('执行节点已请求 PX4 Land：' + s['detail'], error=bool(s['error']))
            return
        if self.obstacles and self.owns_session and not self.map_ready(now):
            self.finish('点云地图停更或失效；结束任务并请求 PX4 Land', error=True)
            return
        if s['error']:
            self.finish('执行节点报告：' + s['error'], error=True)
            return
        if self.stage == 'takeoff':
            if s['phase'] == 'HOLD' and s['settled']:
                self.stage = 'enabling'
                self.request('track')
            elif s['phase'] not in ('STARTING', 'TAKEOFF', 'HOLD'):
                self.finish('起飞阶段被其他操作改变', error=True)
        elif self.stage == 'enabling':
            if s['phase'] == 'TRACK':
                self.stage = 'navigation'
                self.execution_started = True
                self.get_logger().info(self.NAVIGATION_READY_TEXT)
            elif now - self.requested > 1.:
                self.finish('轨迹执行未进入 TRACK', error=True)
        elif s['phase'] != 'TRACK':
            self.finish('轨迹执行已被其他操作停止；不自动恢复')
        elif self.stage == 'navigation':
            self.finish_object_task(now)


def stop_child(process):
    if process is None or process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        process.wait(timeout=8.)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=5.)


def start_rgb_window(log_path):
    """Display-only child; failure must not change an in-progress flight."""
    log = None
    try:
        log = Path(log_path).open('w')
        viewer = Path(__file__).resolve().parents[2] / 'platform/camera/preview.py'
        process = subprocess.Popen(['/usr/bin/python3', str(viewer)],
            stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        return process, log
    except OSError as error:
        if log is not None:
            log.close()
        print(f'RGB 窗口未启动：{error}；不改变飞行任务，日志：{log_path}', flush=True)
        return None, None


def start_rviz_window():
    from ament_index_python.packages import get_package_share_directory
    config_path = (Path(get_package_share_directory('ego_planner')) / 'config/visualization.rviz').resolve()
    return subprocess.Popen(['ros2', 'run', 'ego_planner', 'planner_rviz', '-d', str(config_path)],
                            start_new_session=True)


def main():
    parser = argparse.ArgumentParser(description='实机任务：自动起飞悬停，执行 RViz 给点或纸箱搜索/接近')
    parser.add_argument('--obstacles', action='store_true', help='启用点云占据查询与避障，起飞前等待地图就绪')
    parser.add_argument('--no-rviz', action='store_true', help='不打开 RViz/RGB 窗口，供独立目标发布端或隔离联调使用')
    parser.add_argument('--no-camera', action='store_true', help='仅供不使用相机的隔离联调；正常规划默认启动相机')
    parser.add_argument('--perception', action='store_true', help='并行启用棕黄色纸箱识别定位，不修改规划目标')
    parser.add_argument('--object-target', choices=['box'], help='确认纸箱后接近，实际到位后稳定保持 2 秒 Land；需 --obstacles')
    parser.add_argument('--search-object', action='store_true', help='普通前沿探索，独立检测可靠确认后接近；需 --object-target')
    parser.add_argument('--vlm-task', help=argparse.SUPPRESS)
    parser.add_argument('--record-root', type=Path,
                        default=Path(__file__).with_name('log'),
                        help='自动精简录包的保存目录')
    args, ros_args = parser.parse_known_args()
    if args.vlm_task is not None:
        parser.error('科研导航已回退至共同设计阶段，--vlm-task 暂不启用')
    if args.search_object and not args.object_target:
        parser.error('--search-object 需要 --object-target')
    if args.object_target:
        if not args.obstacles:
            parser.error('--object-target 需要点云占据与避障入口')
        args.perception = True
    if args.perception and args.no_camera:
        parser.error('--perception 需要相机，不能与 --no-camera 同用')
    stopping = False

    def stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    executor = SingleThreadedExecutor()
    server = task = planner = rviz = mission_lock = recording = perception = perception_log = object_task = None
    rgb = rgb_log = None
    rgb_exit_reported = False
    perception_failed = False
    result = 1
    try:
        # A second invocation must not add another sampler to an ongoing flight.
        mission_lock = open(f'/tmp/uav_point_task_{os.getuid()}_{os.environ.get("ROS_DOMAIN_ID", "0")}.lock', 'a')
        try:
            fcntl.flock(mission_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise ValueError('已有给点任务正在运行，不重复启动规划或采样器')
        from node import ExecutionAlreadyRunning, OffboardNode, load_config
        config, settings = load_config(Path(__file__).with_name('config.yaml'))
        try:
            server = OffboardNode(config, settings)
        except ExecutionAlreadyRunning:
            pass
        if server is not None:
            executor.add_node(server)
        task = EasyPlannerTask(obstacles=args.obstacles, perception=args.perception)
        task.timer.cancel()
        executor.add_node(task)
        # Inspect existing control before creating any additional reference writer.
        deadline = time.monotonic() + 3.
        while task.state is None and time.monotonic() < deadline and not stopping:
            executor.spin_once(timeout_sec=.02)
        if task.state is None:
            raise ValueError('未收到执行节点状态；没有启动规划或起飞')
        if task.state['armed'] or task.state['phase'] not in ('IDLE', 'RELEASED'):
            raise ValueError('已有飞行正在进行；不会启动第二个参考源或接管现有任务')
        recording = FlightRecording(args.record_root, task, with_map=args.obstacles,
                                    with_perception=args.perception)
        if args.object_target:
            sys.path.append(str(Path(__file__).resolve().parents[1]))
            from object_search.node import ObjectApproach
            if args.search_object:
                from object_search.search import ObjectSearch
                object_task = ObjectSearch(args.object_target, namespace=task.get_namespace())
            else:
                object_task = ObjectApproach(args.object_target, namespace=task.get_namespace())
            executor.add_node(object_task)
            from object_search.landing import CompletionLanding
            task.object_task, task.object_landing = object_task, CompletionLanding()
            task.arrival_position_m = settings.position_tolerance
            task.NAVIGATION_READY_TEXT = '已接入纸箱接近任务；实际到位后稳定保持 2 秒自动 Land，人工给点/接管优先'
            if args.search_object:
                task.NAVIGATION_READY_TEXT = '已接入目标搜索；无可用候选/预算用尽自动 Land，接近后稳定保持 2 秒 Land；人工接管优先'
        if args.perception:
            project = Path(__file__).resolve().parents[3]
            perception_root = project / 'src/engineering/perception'
            perception_log = (recording.directory / 'perception_process.log').open('w')
            perception_command = [str(perception_root / '.venv/bin/python'), '-u', str(perception_root / 'run.py'),
                                  '找棕黄色箱子', '--output-dir', str(recording.directory / 'perception')]
            perception = subprocess.Popen(perception_command,
                stdout=perception_log, stderr=subprocess.STDOUT, start_new_session=True)
            if not args.no_rviz:
                rgb, rgb_log = start_rgb_window(recording.directory / 'rgb_preview.log')
        task.get_logger().info('精简录包目录：' + str(recording.directory))
        deadline = time.monotonic() + (20. if args.perception else 8.)
        while not stopping and not recording.ready(task) and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.02)
            if perception is not None and perception.poll() is not None:
                raise ValueError('感知启动失败，未请求起飞；查看 perception_process.log')
        if stopping:
            return 0
        if not recording.ready(task):
            raise ValueError('录包存储或订阅未就绪，未请求起飞；查看 recorder.log')
        task.started = time.monotonic()
        launch = (['obstacles.launch.py', 'execution:=true', 'rviz:=false'] if args.obstacles
                  else ['execution.launch.py'])
        if args.no_camera or args.perception:
            # The perception sidecar owns or reuses ONE camera. No second USB claimant.
            launch.append('camera:=false')
        planner = subprocess.Popen(['ros2', 'launch', 'ego_planner', *launch], start_new_session=True)
        # Displays follow their data producers, not the flight phase. Open
        # them on the ground while the takeoff readiness checks are pending.
        if not args.no_rviz:
            rviz = start_rviz_window()
            if not args.no_camera and not args.perception:
                rgb, rgb_log = start_rgb_window(recording.directory / 'rgb_preview.log')
        task.timer.reset()
        while rclpy.ok() and not stopping and not task.done:
            executor.spin_once(timeout_sec=.02)
            recording.check(task)
            if perception is not None and perception.poll() is not None and not perception_failed:
                perception_failed = True
                if not task.owns_session:
                    task.finish('感知进程在起飞前退出；取消本次测试', error=True)
                else:
                    task.get_logger().error('感知进程已退出；不改变当前规划控制，未锁定时可能无法完成搜索；可人工接管，请保留录包')
            if recording.process.poll() is not None and not task.owns_session:
                task.finish('录包在飞行任务开始前退出；取消本次任务', error=True)
            if not task.done and task.owns_session and task.landed_locked():
                task.finish('已确认落地并上锁，任务与录包结束')
            if planner.poll() is not None:
                task.finish('规划进程退出；执行层按参考失效处理', error=True)
            if rgb is not None and not rgb_exit_reported and rgb.poll() is not None:
                rgb_exit_reported = True
                if rgb.returncode:
                    task.get_logger().warning('RGB 窗口异常退出；不改变飞行任务，查看 rgb_preview.log')
        result = 1 if task.error else 0
    except (OSError, ValueError) as error:
        print('给点任务失败：' + str(error), flush=True)
    finally:
        if object_task is not None:
            # Freeze automatic goal submission before shutdown spins the shared
            # executor for the existing Position/Land handover.
            object_task.cancel('本次飞行任务退出，不再自动发送目标')
        if task is not None:
            task.timer.cancel()
        if server is not None:
            # Preserve the existing shutdown handover, including pending Land.
            if result and server.flight.phase.value == 'TRACK':
                server.flight.source_failed(time.monotonic(), '给点任务失败；请求 PX4 Land')
            if (result and task is not None and task.obstacles and task.error and
                    server.flight.phase.value in ('TAKEOFF', 'HOLD', 'BRAKE')):
                server.flight.land(time.monotonic())
            server.request_shutdown()
            while rclpy.ok() and not server.can_exit():
                executor.spin_once(timeout_sec=.02)
        elif (task is not None and task.owns_session and task.state and
              task.state['session'] == task.expected_session and
              (task.state['phase'] == 'TRACK' or
               (task.obstacles and task.error and task.state['phase'] in ('STARTING', 'TAKEOFF', 'HOLD')))):
            # A reused controller outlives this mission. Ask Land before removing its source.
            client = task.actions['hold' if task.state['phase'] == 'STARTING' else 'land']
            if client.service_is_ready():
                future = client.call_async(Trigger.Request())
                deadline = time.monotonic() + 3.
                while not future.done() and time.monotonic() < deadline:
                    executor.spin_once(timeout_sec=.02)
        # Normal Land is not a touchdown indication. After control handover,
        # observe only; keep the descent until fresh ground + disarm feedback.
        if (recording is not None and task is not None and task.owns_session and
                not stopping and task.flight_feedback_fresh() and
                task.fcu.mode == 'AUTO.LAND' and not task.landed_locked()):
            task.get_logger().info('PX4 已接管 Land；继续录包，等待确认落地上锁')
            while rclpy.ok() and not stopping and task.flight_feedback_fresh() and task.fcu.mode == 'AUTO.LAND':
                if task.landed_locked() or recording.process.poll() is not None:
                    break
                executor.spin_once(timeout_sec=.02)
        try:
            try:
                try:
                    stop_child(rgb)
                finally:
                    stop_child(rviz)
            finally:
                try:
                    stop_child(planner)
                finally:
                    stop_child(perception)
        finally:
            if rgb_log is not None:
                rgb_log.close()
            if perception_log is not None:
                perception_log.close()
            if args.perception and recording is not None:
                summary_path = recording.directory / 'perception/summary.json'
                observer_result = dict(process_exit_code=perception.returncode if perception else None,
                                       exited_during_mission=perception_failed,
                                       summary_saved=summary_path.is_file(),
                                       modifies_flight_goals=bool(args.object_target),
                                       search_enabled=args.search_object)
                (recording.directory / 'perception_result.json').write_text(
                    json.dumps(observer_result, ensure_ascii=False, indent=2) + '\n')
            if recording is not None:
                reason = '任务退出'
                if stopping:
                    reason = '用户中止'
                elif task is not None and task.landed_locked():
                    reason = '确认落地上锁'
                elif task is not None:
                    reason = task.error or (task.state['detail'] if task.state else reason)
                complete = recording.stop(reason)
                if not complete:
                    result = 1
                print(('录包已保存：' if complete else '录包未完整收尾，请保留目录检查：') +
                      str(recording.directory), flush=True)
        if object_task is not None:
            executor.remove_node(object_task)
            object_task.navigate.destroy()
            object_task.destroy_node()
        if task is not None:
            executor.remove_node(task)
            task.destroy_node()
        if server is not None:
            executor.remove_node(server)
            server.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
        if mission_lock is not None:
            mission_lock.close()
    return result


if __name__ == '__main__':
    raise SystemExit(main())
