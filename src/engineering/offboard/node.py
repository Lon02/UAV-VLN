"""One setpoint writer and one flight owner on the existing MAVROS connection."""
import argparse
from dataclasses import fields
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import time

import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from mavros_msgs.msg import State, ExtendedState, PositionTarget
from mavros_msgs.srv import CommandBool, SetMode
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint
from geometry_msgs.msg import Transform, TransformStamped, Twist

from core import Flight, Phase, Settings, Telemetry, Reference


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def vector(v):
    return np.array([v.x, v.y, v.z], dtype=float)


def reference_data(ref):
    if ref is None:
        return None
    return dict(position=ref.p.tolist(), velocity=ref.v.tolist(),
                acceleration=ref.a.tolist(), yaw=float(ref.yaw), yaw_rate=float(ref.yaw_rate))


def attitude(q):
    values = np.array([q.x, q.y, q.z, q.w], dtype=float)
    norm = np.linalg.norm(values)
    if not np.isfinite(values).all() or abs(norm - 1.) > .05:
        raise ValueError('姿态四元数不是有限的单位四元数')
    x, y, z, w = values / norm
    r = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                  [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                  [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    return r, math.atan2(r[1, 0], r[0, 0])


def load_config(path):
    path = Path(path).resolve()
    data = yaml.safe_load(path.read_text())
    if set(data) != {'planning_frame', 'fcu_frame', 'flight'}:
        raise ValueError('config.yaml 顶层字段不匹配')
    allowed = {f.name for f in fields(Settings)}
    if set(data['flight']) - allowed:
        raise ValueError('未知 flight 配置字段')
    cfg = Settings(**data['flight'])
    if any(isinstance(getattr(cfg, key), bool) or not math.isfinite(getattr(cfg, key)) or
           getattr(cfg, key) <= 0 for key in allowed):
        raise ValueError('flight 数值必须为有限正数')
    if cfg.prestream_s <= 1.0:
        raise ValueError('Offboard 预发送必须超过 1 秒')
    return data, cfg


class ExecutionAlreadyRunning(ValueError):
    """The existing controller owns this MAVROS output; do not start another."""


class OffboardNode(Node):
    def __init__(self, config, settings, *, namespace=None):
        super().__init__('offboard', namespace=namespace)
        self.config = config
        self.flight = Flight(settings)
        self.sensors = {}
        self.received = {}
        self.sensor_errors = {}
        self.shutdown_requested = False
        self.last_status = -math.inf
        self.last_event = None
        self.last_step = None
        self.last_readiness = None
        self.operation_services = []
        self.tracking_seed = MultiDOFJointTrajectory()
        self.frame_alignment = None
        self.reference_stamp = -math.inf
        self.reference_writer = None
        # The lock follows the output resource, including ROS domain + namespace.
        resource = self.resolve_topic_name('mavros/setpoint_raw/local').replace('/', '_')
        self.lock_file = open(f'/tmp/uav_offboard_{os.getuid()}_{os.environ.get("ROS_DOMAIN_ID", "0")}{resource}.lock', 'a')
        try:
            fcntl.flock(self.lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            self.lock_file.close()
            self.destroy_node()
            raise ExecutionAlreadyRunning('该 MAVROS 输出已有 Offboard 执行节点')

        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        status_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.target_pub = self.create_publisher(PositionTarget, 'mavros/setpoint_raw/local', sensor_qos)
        self.status_pub = self.create_publisher(String, 'offboard/state', status_qos)
        self.alignment_pub = self.create_publisher(TransformStamped, 'offboard/frame_alignment', status_qos)
        self.seed_pub = self.create_publisher(MultiDOFJointTrajectory, 'offboard/tracking_seed', status_qos)
        self.create_subscription(MultiDOFJointTrajectory, 'offboard/reference', self.tracking_reference, 1)
        for key, msg_type, topic in [('lio', PoseStamped, 'localization/pose'),
                                     ('odom', Odometry, 'mavros/local_position/odom'),
                                     ('state', State, 'mavros/state'),
                                     ('landed', ExtendedState, 'mavros/extended_state')]:
            self.create_subscription(msg_type, topic, lambda msg, key=key: self.store(key, msg), sensor_qos)
        self.mode_client = self.create_client(SetMode, 'mavros/set_mode')
        self.arm_client = self.create_client(CommandBool, 'mavros/cmd/arming')
        for name in ('takeoff', 'hold', 'land', 'track'):
            self.operation_services.append(self.create_service(Trigger, f'offboard/{name}',
                                 lambda req, res, name=name: self.operation(name, res)))
        self.timer = self.create_timer(1 / settings.publish_hz, self.step)

    def store(self, key, msg):
        try:
            if key in ('lio', 'odom'):
                stamp = stamp_s(msg.header.stamp)
                previous = self.sensors.get(key)
                if previous is not None and 0 < stamp <= stamp_s(previous.header.stamp):
                    return  # Old feedback neither refreshes liveness nor clears errors.
                if stamp <= 0:
                    raise ValueError(f'{key} 测量时间必须大于零')
                expected = self.config['planning_frame' if key == 'lio' else 'fcu_frame']
                if msg.header.frame_id != expected:
                    raise ValueError(f'{key} 坐标系应为 {expected}')
                if key == 'odom' and msg.child_frame_id != 'base_link':
                    raise ValueError('PX4 里程计 child_frame_id 应为 base_link')
                pose = msg.pose if key == 'lio' else msg.pose.pose
                attitude(pose.orientation)
                if not np.isfinite(vector(pose.position)).all():
                    raise ValueError(f'{key} 位置非有限')
                if key == 'odom' and not np.isfinite(vector(msg.twist.twist.linear)).all():
                    raise ValueError('PX4 里程计速度非有限')
            self.sensors[key] = msg
            self.received[key] = time.monotonic()
            self.sensor_errors.pop(key, None)
        except ValueError as error:
            self.sensor_errors[key] = str(error)

    def telemetry(self, now=None):
        now = time.monotonic() if now is None else now
        ros_now = self.get_clock().now().nanoseconds * 1e-9
        state = self.sensors.get('state')
        t = Telemetry()
        if state is not None:
            t.connected = state.connected and now - self.received['state'] <= 2.5
            t.armed, t.mode = state.armed, state.mode
        landed = self.sensors.get('landed')
        t.on_ground = (landed is not None and now - self.received['landed'] <= 2.5 and
                       landed.landed_state == ExtendedState.LANDED_STATE_ON_GROUND)
        if not t.connected:
            t.reason = '等待新鲜的 MAVROS 飞控连接状态'
            return t
        if self.sensor_errors:
            t.reason = next(iter(self.sensor_errors.values()))
            return t
        for key in ('lio', 'odom'):
            msg = self.sensors.get(key)
            if msg is None:
                t.reason = f'等待 {key} 位姿'
                return t
            age = ros_now - stamp_s(msg.header.stamp)
            if (stamp_s(msg.header.stamp) <= 0 or now - self.received[key] > self.flight.cfg.telemetry_timeout or
                    age > self.flight.cfg.telemetry_timeout or age < -self.flight.cfg.future_tolerance):
                t.reason = f'{key} 位姿停更或测量时间无效'
                return t
        lio, odom = self.sensors['lio'], self.sensors['odom']
        _, t.planning_yaw = attitude(lio.pose.orientation)
        r, t.fcu_yaw = attitude(odom.pose.pose.orientation)
        t.planning_p = vector(lio.pose.position)
        t.fcu_p = vector(odom.pose.pose.position)
        # MAVROS Odometry.twist is body-frame velocity, NOT a world-frame vector.
        t.fcu_v = r @ vector(odom.twist.twist.linear)
        t.healthy, t.reason = True, ''
        return t

    def operation(self, name, response):
        try:
            if name not in ('takeoff', 'hold', 'land', 'track'):
                raise ValueError('未知操作')
            if self.shutdown_requested:
                raise ValueError('节点正在交接退出，不接受新任务')
            now = time.monotonic()
            t = self.telemetry(now)
            if name == 'takeoff':
                reason = self.takeoff_readiness(t)
                if reason:
                    raise ValueError(reason)
                self.flight.takeoff(now, t)
            else:
                cancelling_start = name == 'hold' and self.flight.phase == Phase.STARTING
                if not t.healthy or (not cancelling_start and (t.mode != 'OFFBOARD' or not t.armed)):
                    raise ValueError('当前已不拥有健康的 Offboard 飞行；不会重新抢占')
                writer = None
                if name == 'track':
                    sources = self.reference_sources()
                    if len(sources) != 1:
                        raise ValueError('开启跟踪前必须有且只有一个轨迹参考源')
                    writer = sources[0]
                getattr(self.flight, name)(now)
                if name == 'track':
                    self.begin_tracking(writer)
            response.success, response.message = True, '已接受；完成结果见 offboard/state'
        except ValueError as error:
            response.success, response.message = False, str(error)
        return response

    def begin_tracking(self, writer):
        """A new reference-time epoch also fences out samples from older runs."""
        seed = MultiDOFJointTrajectory()
        seed.header.frame_id = self.config['planning_frame']
        seed.header.stamp = self.get_clock().now().to_msg()
        seed.joint_names = ['base_link']
        point = MultiDOFJointTrajectoryPoint()
        transform, velocity, acceleration = Transform(), Twist(), Twist()
        transform.translation.x, transform.translation.y, transform.translation.z = map(float, self.flight.current.p)
        transform.rotation.z = math.sin(self.flight.current.yaw / 2)
        transform.rotation.w = math.cos(self.flight.current.yaw / 2)
        point.transforms, point.velocities, point.accelerations = [transform], [velocity], [acceleration]
        seed.points = [point]
        self.tracking_seed = seed
        # Exactly the same fixed transform used to send references, bound to this epoch.
        alignment = TransformStamped()
        alignment.header.frame_id = self.config['fcu_frame']
        alignment.header.stamp = seed.header.stamp
        alignment.child_frame_id = self.config['planning_frame']
        alignment.transform.translation.x, alignment.transform.translation.y, alignment.transform.translation.z = map(float, self.flight.alignment.t)
        alignment.transform.rotation.z = math.sin(self.flight.alignment.yaw / 2)
        alignment.transform.rotation.w = math.cos(self.flight.alignment.yaw / 2)
        self.frame_alignment = alignment
        self.alignment_pub.publish(alignment)
        self.reference_stamp = -math.inf
        self.reference_writer = writer
        self.seed_pub.publish(seed)

    def reference_sources(self):
        return [bytes(source.endpoint_gid) for source in
                self.get_publishers_info_by_topic('offboard/reference')]

    def tracking_reference(self, msg):
        if self.flight.phase != Phase.TRACK:
            return
        # An old execution epoch cannot advance or fail a newer flight task.
        if msg.header.stamp != self.tracking_seed.header.stamp:
            return
        now = time.monotonic()
        try:
            # Humble rclpy callbacks do not expose MessageInfo. The graph's
            # unique endpoint GID identifies the current source instance.
            sources = self.reference_sources()
            if len(sources) != 1:
                raise ValueError('轨迹参考源离线或存在多个实例')
            if sources[0] != self.reference_writer:
                raise ValueError('轨迹参考发送实例改变；禁止重启后从旧种子恢复执行')
            if msg.header.frame_id != self.config['planning_frame'] or msg.joint_names != ['base_link']:
                raise ValueError('轨迹参考坐标系或机体名称错误')
            if len(msg.points) != 1:
                raise ValueError('轨迹源报告失败或没有提供一个当前参考点')
            point = msg.points[0]
            if any(len(items) != 1 for items in (point.transforms, point.velocities, point.accelerations)):
                raise ValueError('轨迹参考必须包含单个 PVA')
            stamp = stamp_s(msg.header.stamp) + stamp_s(point.time_from_start)
            if stamp <= self.reference_stamp:
                return
            age = self.get_clock().now().nanoseconds * 1e-9 - stamp
            if age > self.flight.cfg.reference_timeout or age < -self.flight.cfg.future_tolerance:
                raise ValueError('轨迹采样时间过期或超前')
            transform = point.transforms[0]
            _, yaw = attitude(transform.rotation)
            if (not np.isfinite(vector(point.velocities[0].angular)).all() or
                    not np.isfinite(vector(point.accelerations[0].angular)).all()):
                raise ValueError('轨迹角运动数值无效')
            self.flight.receive_reference(Reference(vector(transform.translation),
                vector(point.velocities[0].linear), vector(point.accelerations[0].linear), yaw,
                float(point.velocities[0].angular.z)), now)
            self.reference_stamp = stamp
        except ValueError as error:
            self.flight.source_failed(now, str(error))

    def takeoff_readiness(self, t):
        if not t.healthy:
            return t.reason
        if self.flight.phase not in (Phase.IDLE, Phase.RELEASED):
            return '已有飞行任务'
        if t.armed or not t.on_ground:
            return '等待已上锁、确认在地面的飞机'
        if np.linalg.norm(t.fcu_v) > self.flight.cfg.speed_tolerance:
            return '等待静止放置'
        if self.count_publishers('mavros/setpoint_raw/local') > 1:
            return '检测到其他最终设定值发送者'
        if any(not client.service_is_ready() for client in (self.mode_client, self.arm_client)):
            return '等待 MAVROS 模式和解锁服务'
        if abs(stamp_s(self.sensors['lio'].header.stamp) -
               stamp_s(self.sensors['odom'].header.stamp)) > self.flight.cfg.pose_pair_tolerance:
            return '定位与 PX4 位姿采样时间相差过大，不能建立静止对齐'
        return ''

    def send_command(self, command):
        client = self.mode_client if command.kind == 'mode' else self.arm_client
        if not client.service_is_ready():
            self.flight.command_result(command, False, time.monotonic())
            return
        request = SetMode.Request(custom_mode=command.value) if command.kind == 'mode' else CommandBool.Request(value=command.value)
        future = client.call_async(request)

        def completed(result):
            try:
                answer = result.result()
                accepted = answer.mode_sent if command.kind == 'mode' else answer.success
            except Exception as error:
                self.get_logger().error(f'MAVROS 请求失败：{error}')
                accepted = False
            self.flight.command_result(command, accepted, time.monotonic())
        future.add_done_callback(completed)

    def publish_reference(self, reference, feedforward=False):
        msg = PositionTarget()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.config['fcu_frame']
        msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        # MAVROS accepts ROS local axes and converts to NED itself. FORCE stays clear.
        msg.type_mask = (PositionTarget.IGNORE_VX | PositionTarget.IGNORE_VY | PositionTarget.IGNORE_VZ |
                         PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ |
                         PositionTarget.IGNORE_YAW_RATE)
        if feedforward:
            msg.type_mask = 0
        for field, value in [('position', reference.p), ('velocity', reference.v),
                             ('acceleration_or_force', reference.a)]:
            target = getattr(msg, field)
            target.x, target.y, target.z = map(float, value)
        msg.yaw = float(reference.yaw)
        msg.yaw_rate = float(reference.yaw_rate) if feedforward else 0.
        self.target_pub.publish(msg)

    def step(self):
        now = time.monotonic()
        t = self.telemetry(now)
        active = self.flight.phase not in (Phase.IDLE, Phase.RELEASED)
        if active and self.count_publishers('mavros/setpoint_raw/local') > 1:
            self.flight._release('检测到其他最终设定值发送者；释放当前控制')
        if active and self.last_step is not None and now - self.last_step > self.flight.cfg.execution_timeout:
            self.flight._release('执行定时器停顿；禁止跳过参考曲线后继续发送')
        if self.flight.phase == Phase.TRACK and len(self.reference_sources()) > 1:
            self.flight.source_failed(now, '检测到多个轨迹参考源；请求 PX4 Land')
        self.last_step = now
        output = self.flight.tick(now, t)
        if output.reference is not None:
            self.publish_reference(output.reference, output.feedforward)
        if output.command is not None:
            self.send_command(output.command)
        event = (self.flight.phase, self.flight.detail, self.flight.error)
        if event != self.last_event:
            if self.flight.phase != Phase.TRACK and self.tracking_seed.points:
                self.tracking_seed = MultiDOFJointTrajectory()
                self.seed_pub.publish(self.tracking_seed)
            message = f'{self.flight.phase.value}: {self.flight.detail}'
            if self.flight.error:
                self.get_logger().error(message)
            else:
                self.get_logger().info(message)
            self.last_event = event
        if now - self.last_status >= .2:
            self.publish_status(now, t)
            self.last_status = now

    def publish_status(self, now, t):
        f = self.flight
        if f.phase != Phase.TRACK:
            self.tracking_seed = MultiDOFJointTrajectory()
        self.seed_pub.publish(self.tracking_seed)
        if f.phase == Phase.TRACK and self.frame_alignment is not None:
            self.alignment_pub.publish(self.frame_alignment)
        readiness = self.takeoff_readiness(t)
        ready = not readiness and not self.shutdown_requested
        actual = f.alignment.from_fcu(t.fcu_p, t.fcu_v, t.fcu_yaw) if f.alignment is not None else None
        data = dict(stamp=self.get_clock().now().nanoseconds * 1e-9,
                    phase=f.phase.value, detail=f.detail, error=f.error, ready=bool(ready),
                    readiness=readiness, session=f.session,
                    armed=bool(t.armed), mode=t.mode, settled=bool(f.settled),
                    position=None if not t.healthy else (actual.p if actual else t.planning_p).tolist(),
                    velocity=None if not t.healthy or actual is None else actual.v.tolist(),
                    actual_yaw=None if not t.healthy else (actual.yaw if actual else t.planning_yaw),
                    target=None if f.current is None else f.current.p.tolist(),
                    reference=reference_data(f.current),
                    reference_mode='pva' if f.uses_feedforward else 'position')
        self.status_pub.publish(String(data=json.dumps(data, ensure_ascii=False, allow_nan=False)))
        if f.phase in (Phase.IDLE, Phase.RELEASED) and readiness != self.last_readiness:
            self.get_logger().info('起飞就绪，等待明确命令' if ready else readiness)
            self.last_readiness = readiness

    def request_shutdown(self):
        if self.shutdown_requested:
            return
        self.shutdown_requested = True
        if self.flight.phase == Phase.LANDING:
            return  # Do not cancel either a pending or a confirmed Land with Position.
        self.flight.release(time.monotonic())

    def can_exit(self):
        return (self.flight.phase in (Phase.IDLE, Phase.RELEASED) or
                (self.flight.phase == Phase.LANDING and self.flight.landing_confirmed))

    def destroy_node(self):
        result = super().destroy_node()
        if hasattr(self, 'lock_file') and not self.lock_file.closed:
            self.lock_file.close()
        return result


def main():
    parser = argparse.ArgumentParser(description='通用 Offboard 执行节点；启动只待命，不解锁')
    parser.add_argument('--config', type=Path, default=Path(__file__).with_name('config.yaml'))
    args, ros_args = parser.parse_known_args()
    config, settings = load_config(args.config)
    stopping = False

    def stop(_signum, _frame):
        nonlocal stopping
        stopping = True
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = OffboardNode(config, settings)
        while rclpy.ok():
            if stopping:
                node.request_shutdown()
                if node.can_exit():
                    break
            rclpy.spin_once(node, timeout_sec=.02)
    except (OSError, ValueError) as error:
        print(f'Offboard 启动失败：{error}', flush=True)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
