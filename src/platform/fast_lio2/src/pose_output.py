"""Convert FAST-LIO pose to gravity-aligned base_link and relay it via MAVROS."""
from pathlib import Path
import signal
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from mavros_msgs.msg import State, TimesyncStatus
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.srv import GetParameters
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from tf2_ros import StaticTransformBroadcaster


class FrameAlignment:
    """T_A_B maps coordinates in B into A. C=camera_init, I=internal IMU."""

    def __init__(self, r_b_l, p_b_l, r_i_l, p_i_l):
        self.r_b_i = r_b_l @ r_i_l.T
        self.p_b_i = np.asarray(p_b_l) - self.r_b_i @ p_i_l
        self.r_o_c = None
        self.p_o_c = None

    def body_pose(self, p_c_i, r_c_i):
        r_c_b = r_c_i @ self.r_b_i.T
        return np.asarray(p_c_i) - r_c_b @ self.p_b_i, r_c_b

    def initialize(self, p_c_i, r_c_i, mean_acc_i):
        p_c_b, r_c_b = self.body_pose(p_c_i, r_c_i)
        up = r_c_i @ mean_acc_i
        up /= np.linalg.norm(up)
        forward = r_c_b[:, 0] - up * np.dot(up, r_c_b[:, 0])
        if np.linalg.norm(forward) < .1:
            raise ValueError('初始化时机体 X 轴接近竖直，请按正常起飞姿态放置。')
        forward /= np.linalg.norm(forward)
        self.r_o_c = np.vstack((forward, np.cross(up, forward), up))
        self.p_o_c = -self.r_o_c @ p_c_b

    def convert(self, p_c_i, r_c_i):
        p_c_b, r_c_b = self.body_pose(p_c_i, r_c_i)
        return self.r_o_c @ p_c_b + self.p_o_c, self.r_o_c @ r_c_b


def transform(parent, child, position, rotation, stamp):
    msg = TransformStamped()
    msg.header.frame_id, msg.child_frame_id = parent, child
    msg.header.stamp = stamp
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = map(float, position)
    q = Rotation.from_matrix(rotation).as_quat()
    msg.transform.rotation.x, msg.transform.rotation.y, msg.transform.rotation.z, msg.transform.rotation.w = map(float, q)
    return msg


class PoseOutput:
    def __init__(self, node, config_path):
        self.node = node
        self.config = yaml.safe_load(Path(config_path).read_text())
        self.r_b_l = Rotation.from_euler('ZX', self.config['lidar_rotation_zx_deg'], degrees=True).as_matrix()
        self.p_b_l = np.asarray(self.config['lidar_position_m'], dtype=float)
        self.alignment = None
        self.stamps = {}
        self.acc_sum = np.zeros(3)
        self.acc_count = 0
        self.imu_start = None
        self.gravity_ready = False
        self.ready = False
        self.startup_backlog_reported = False
        self.publisher = node.create_publisher(PoseStamped, '/localization/pose', 10)
        self.vision_publisher = node.create_publisher(PoseStamped, '/mavros/vision_pose/pose', 10)
        self.fcu_connected = False
        self.timesync_received = False
        self.tf = StaticTransformBroadcaster(node)
        self.client = node.create_client(GetParameters, '/laser_mapping/get_parameters')
        self.parameter_timer = node.create_timer(.2, self.request_extrinsics)
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(Imu, '/livox/imu', self.imu, qos)
        node.create_subscription(Odometry, '/Odometry', self.odometry, qos)
        node.create_subscription(State, '/mavros/state', self.fcu_state, qos)
        node.create_subscription(TimesyncStatus, '/mavros/timesync_status', self.timesync, qos)
        print(f'机体坐标初始化：请保持雷达静止至少 {self.config["gravity_initialization_s"]:g} 秒；'
              '安装参数见 config/body.yaml。', flush=True)

    def request_extrinsics(self):
        if not self.client.service_is_ready():
            return
        self.parameter_timer.cancel()
        request = GetParameters.Request()
        request.names = ['mapping.extrinsic_R', 'mapping.extrinsic_T', 'mapping.extrinsic_est_en']
        self.client.call_async(request).add_done_callback(self.set_extrinsics)

    def set_extrinsics(self, future):
        values = future.result().values
        if [value.type for value in values] != [8, 8, 1] or values[2].bool_value:
            raise ValueError('机体输出需要 FAST-LIO 的已知固定外参，关闭在线外参估计后再启动。')
        r_i_l = np.asarray(values[0].double_array_value).reshape(3, 3)
        p_i_l = np.asarray(values[1].double_array_value)
        self.alignment = FrameAlignment(self.r_b_l, self.p_b_l, r_i_l, p_i_l)
        print('已读取 FAST-LIO 固定外参。', flush=True)

    def fcu_state(self, message):
        self.fcu_connected = message.connected

    def timesync(self, _message):
        self.timesync_received = True

    def checked_stamp(self, topic, stamp, max_age, initializing=False):
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        previous = self.stamps.get(topic, 0)
        if ns <= previous:
            raise ValueError(f'{topic} 时间戳为零、重复或倒退，停止机体输出。')
        age = (self.node.get_clock().now().nanoseconds - ns) / 1e9
        if initializing and age > max_age:
            if not self.startup_backlog_reported:
                print('跳过驱动启动缓存的过期数据，等待实时数据后初始化。', flush=True)
                self.startup_backlog_reported = True
            return None
        if age < -.05 or age > max_age:
            raise ValueError(f'{topic} 时间与主机不一致或数据过期（{age:+.3f} s），停止机体输出。')
        self.stamps[topic] = ns
        return ns

    def imu(self, message):
        if self.gravity_ready:
            return
        stamp = self.checked_stamp('/livox/imu', message.header.stamp,
                                   self.config['max_pose_age_s'], initializing=True)
        if stamp is None:
            return
        if self.imu_start is None:
            self.imu_start = stamp
        a = message.linear_acceleration
        self.acc_sum += [a.x, a.y, a.z]
        self.acc_count += 1
        self.gravity_ready = (stamp - self.imu_start) / 1e9 >= self.config['gravity_initialization_s']
        if self.gravity_ready:
            print(f'重力初始化完成（{self.acc_count} 条实时 IMU）。', flush=True)

    def odometry(self, message):
        if self.checked_stamp('/Odometry', message.header.stamp,
                              self.config['max_pose_age_s'], initializing=not self.ready) is None:
            return
        if message.header.frame_id != 'camera_init' or message.child_frame_id != 'body':
            raise ValueError('FAST-LIO 原始坐标应为 camera_init → body。')
        if self.alignment is None or not self.gravity_ready:
            return
        p = message.pose.pose.position
        q = message.pose.pose.orientation
        position = np.array([p.x, p.y, p.z])
        rotation = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        if not np.isfinite(position).all():
            raise ValueError('FAST-LIO 输出非有限位置。')
        if self.alignment.r_o_c is None:
            acc = self.acc_sum / self.acc_count
            if not np.isfinite(acc).all() or np.linalg.norm(acc) < .1:
                raise ValueError('无法从静止 IMU 确定重力方向。')
            self.alignment.initialize(position, rotation, acc)
            a = self.alignment
            self.tf.sendTransform([
                transform('odom', 'camera_init', a.p_o_c, a.r_o_c, message.header.stamp),
                transform('body', 'base_link', -a.r_b_i.T @ a.p_b_i, a.r_b_i.T, message.header.stamp),
                transform('base_link', 'livox_frame', self.p_b_l, self.r_b_l, message.header.stamp),
            ])
            self.ready = True
            print('机体输出就绪：odom 原点为初始机体参考点，Z 向上，X 为初始机头的水平投影。', flush=True)
        p, r = self.alignment.convert(position, rotation)
        output = PoseStamped()
        output.header.frame_id = 'odom'
        # Preserve the scan-end measurement time, never replace it with send time.
        output.header.stamp = message.header.stamp
        output.pose.position.x, output.pose.position.y, output.pose.position.z = map(float, p)
        q = Rotation.from_matrix(r).as_quat()
        output.pose.orientation.x, output.pose.orientation.y, output.pose.orientation.z, output.pose.orientation.w = map(float, q)
        self.publisher.publish(output)
        if self.fcu_connected and self.timesync_received:
            # MAVROS performs the ROS FLU/ENU -> PX4 FRD/NED conversion.
            # Send pose only; no fabricated zero velocity or algorithm covariance.
            self.vision_publisher.publish(output)


def main():
    stopping = False

    def request_stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('body_transform')
    try:
        output = PoseOutput(node, Path(__file__).resolve().parents[1] / 'config/body.yaml')
        deadline = time.monotonic() + 30
        while not stopping:
            rclpy.spin_once(node, timeout_sec=.05)
            if not output.ready and time.monotonic() >= deadline:
                raise ValueError(f'30 秒内未能完成机体坐标初始化：IMU={output.acc_count}，'
                                 f'固定外参={output.alignment is not None}，'
                                 f'原始里程计={"/Odometry" in output.stamps}。')
        return 0
    except (OSError, ValueError) as error:
        print(f'机体变换失败：{error}', file=sys.stderr, flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
