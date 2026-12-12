"""Start LiDAR, FAST-LIO, MAVROS and body transform; show two live pose rows."""
import fcntl
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped
from livox_ros_driver2.msg import CustomMsg
from nav_msgs.msg import Odometry
from mavros_msgs.msg import EstimatorStatus, State, TimesyncStatus
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu

ROOT = Path(__file__).resolve().parents[1]
STARTUP_TIMEOUT = 30.0
DATA_TIMEOUT_S = .5
INPUT_TIMEOUTS = {'/livox/lidar': DATA_TIMEOUT_S, '/livox/imu': DATA_TIMEOUT_S}


def existing_nodes():
    names = {'livox_ros_driver2_node', 'fastlio_mapping', 'mavros_node', 'pose_output.py'}
    for path in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            arguments = path.read_bytes().split(b'\0')
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        for argument in arguments:
            name = Path(os.fsdecode(argument)).name
            if name in names:
                return f'{name} (PID {path.parent.name})'
    return None


def group_alive(process):
    process.poll()
    try:
        os.killpg(process.pid, 0)
        return True
    except ProcessLookupError:
        return False


def stop(name, process):
    if group_alive(process):
        print(f'停止 {name}…', flush=True)
    for sig, timeout in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 3)):
        if not group_alive(process):
            break
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        deadline = time.monotonic() + timeout
        while group_alive(process) and time.monotonic() < deadline:
            time.sleep(.05)
    if group_alive(process):
        raise RuntimeError(f'{name} 进程组未退出 (PGID {process.pid})')
    process.wait()


def format_pose(pose):
    p = pose.position
    q = pose.orientation
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1., min(1., 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return (f'XYZ {p.x:+.3f} {p.y:+.3f} {p.z:+.3f} | '
            f'RPY {math.degrees(roll):+.1f} {math.degrees(pitch):+.1f} '
            f'{math.degrees(yaw):+.1f}')


class PosePanel:
    def __init__(self, stream):
        self.stream = stream
        self.tty = stream.isatty()
        self.open = False
        self.last_render = 0.
        self.messages = {'body': None, 'ekf': None}
        self.connected = False
        self.position_valid = False

    def update(self, key, message):
        self.messages[key] = (message, time.monotonic())

    def row(self, key, now):
        label = '机体里程计' if key == 'body' else 'EKF融合位姿'
        entry = self.messages[key]
        if entry is None:
            return f'{label} | 等待数据'
        message, received = entry
        if now - received > DATA_TIMEOUT_S:
            return f'{label} | 数据停更 {now - received:.1f} s'
        status = '' if key == 'body' or self.position_valid else ' [未定位]'
        if key == 'ekf' and not self.connected:
            return f'{label} | 飞控未连接'
        return f'{label}{status} | {format_pose(message.pose)}'

    def render(self, now):
        if now - self.last_render < (.2 if self.tty else 5.):
            return
        rows = [self.row(key, now) for key in ('body', 'ekf')]
        if self.tty:
            if not self.open:
                self.stream.write('\x1b[?25l\n\n')
                self.open = True
            self.stream.write('\x1b[2F' + ''.join('\x1b[2K' + row + '\n' for row in rows))
        else:
            self.stream.write('\n'.join(rows) + '\n')
        self.stream.flush()
        self.last_render = now

    def close(self):
        if self.open:
            self.stream.write('\x1b[?25h')
            self.stream.flush()
            self.open = False


def main():
    fastlio = ['ros2', 'launch', 'fast_lio', 'mapping.launch.py', 'rviz:=false', *sys.argv[1:]]
    if any(arg in ('-h', '--help', '-s', '--show-args', '-p', '--print-description')
           for arg in sys.argv[1:]):
        if any(arg in ('-h', '--help') for arg in sys.argv[1:]):
            print('默认启动雷达、FAST-LIO、MAVROS 和机体变换，无需额外选项。\n'
                  '其余参数传给官方 FAST-LIO launch。', flush=True)
        os.execvp(fastlio[0], fastlio)

    (ROOT / 'log').mkdir(parents=True, exist_ok=True)
    with (ROOT / 'log/localization.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print('拒绝启动：定位脚本已经在运行。', file=sys.stderr)
            return 1
        existing = existing_nodes()
        if existing:
            print(f'拒绝启动：检测到已有 {existing}，请先正常退出原进程。', file=sys.stderr)
            return 1

        driver = ROOT.parent / 'livox_driver2'
        runtime = driver / 'log/runtime'
        runtime.mkdir(parents=True, exist_ok=True)
        executable = Path(get_package_prefix('livox_ros_driver2')) / 'lib/livox_ros_driver2/livox_ros_driver2_node'
        parameters = {
            'xfer_format': 1, 'multi_topic': 0, 'data_src': 0,
            'publish_freq': 10.0, 'output_data_type': 0,
            'frame_id': 'livox_frame',
            'user_config_path': str(driver / 'config/MID360S_config.json'),
            'cmdline_input_bd_code': 'livox0000000001',
        }
        command = [str(executable), '--ros-args', '-r', '__node:=livox_lidar_publisher']
        for key, value in parameters.items():
            command.extend(['-p', f'{key}:={value}'])
        mavros_cmd = ['ros2', 'run', 'mavros', 'mavros_node', '--ros-args',
                      '--params-file', str(ROOT / 'config/mavros.yaml')]
        qgc_url = os.environ.get('QGC_URL')
        if qgc_url is None and os.environ.get('QGC_IP'):
            qgc_url = f"udp://@{os.environ['QGC_IP']}:14550"
        if qgc_url is not None:
            mavros_cmd.extend(['-p', f'gcs_url:={qgc_url}'])
        commands = [
            ('雷达驱动', command, runtime),
            ('FAST-LIO2', fastlio, ROOT),
            ('MAVROS', mavros_cmd, ROOT),
            ('机体变换与外部位姿输入', [sys.executable, '-u', str(ROOT / 'src/pose_output.py')], ROOT),
        ]

        processes = []
        monitor = None
        stopping = False
        panel = PosePanel(sys.stdout)

        def request_stop(_signum, _frame):
            # Raising inside ROS's C-to-Python message conversion can mask Ctrl+C
            # as a pybind11 conversion error. Leave cleanup to the main loop.
            nonlocal stopping
            stopping = True

        signal.signal(signal.SIGINT, request_stop)
        signal.signal(signal.SIGTERM, request_stop)
        node_log = (ROOT / 'log/localization.log').open('a')
        try:
            node_log.write(f'\n=== {time.strftime("%Y-%m-%d %H:%M:%S %z")} ===\n')
            node_log.flush()
            print(f'节点日志：{node_log.name}', flush=True)
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
            monitor = Node('localization_monitor')
            last_received = {topic: None for topic in INPUT_TIMEOUTS}
            sensor_stamps = {topic: None for topic in INPUT_TIMEOUTS}
            raw_odometry_stamp = None
            inputs_ready = False
            timesync_received = False

            def timesync(_message):
                nonlocal timesync_received
                timesync_received = True

            def received(topic, data):
                last_received[topic] = time.monotonic()
                if not inputs_ready:
                    # Only decode during driver warm-up. Starting FAST-LIO after
                    # the SDK backlog has drained prevents stale-scan catch-up.
                    message = deserialize_message(data, CustomMsg if topic == '/livox/lidar' else Imu)
                    stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
                    if topic == '/livox/lidar':
                        stamp += max((point.offset_time for point in message.points), default=0)
                    sensor_stamps[topic] = stamp

            def fresh(stamp):
                if stamp is None:
                    return False
                age = (monitor.get_clock().now().nanoseconds - stamp) / 1e9
                return -.05 <= age <= DATA_TIMEOUT_S

            def raw_odometry(message):
                nonlocal raw_odometry_stamp
                raw_odometry_stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec

            # After warm-up, observe serialized arrivals only; the watchdog does
            # not decode point clouds or delay high-rate IMU callbacks.
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            for topic, message_type in (('/livox/lidar', CustomMsg), ('/livox/imu', Imu)):
                monitor.create_subscription(message_type, topic,
                                            lambda message, t=topic: received(t, message),
                                            qos, raw=True)

            def state(message):
                panel.connected = message.connected

            def estimator(message):
                panel.position_valid = message.pos_horiz_rel_status_flag and message.pos_vert_abs_status_flag

            monitor.create_subscription(TimesyncStatus, '/mavros/timesync_status', timesync, qos)
            monitor.create_subscription(State, '/mavros/state', state, qos)
            monitor.create_subscription(EstimatorStatus, '/mavros/estimator_status', estimator, qos)
            monitor.create_subscription(Odometry, '/Odometry', raw_odometry, qos)
            monitor.create_subscription(PoseStamped, '/localization/pose', lambda m: panel.update('body', m), qos)
            monitor.create_subscription(PoseStamped, '/mavros/local_position/pose', lambda m: panel.update('ekf', m), qos)
            conditions = [
                lambda: all(fresh(stamp) for stamp in sensor_stamps.values()),
                lambda: fresh(raw_odometry_stamp),
                lambda: timesync_received and panel.connected,
                lambda: panel.messages['body'] is not None,
            ]

            def check_processes_and_inputs():
                for name, process in processes:
                    if process.poll() is not None:
                        raise ValueError(f'{name} 已退出 ({process.returncode})，结束定位；详情见节点日志。')
                if inputs_ready:
                    for topic, timeout in INPUT_TIMEOUTS.items():
                        if time.monotonic() - last_received[topic] > timeout:
                            raise ValueError(f'{topic} 超过 {timeout:g} 秒未收到数据，结束定位。')

            print('请保持雷达静止，正在按顺序初始化定位与飞控连接。', flush=True)
            for index, ((name, arguments, directory), ready) in enumerate(zip(commands, conditions)):
                if stopping:
                    break
                process = subprocess.Popen(arguments, cwd=directory, start_new_session=True,
                                           env={**os.environ, 'PYTHONUNBUFFERED': '1'},
                                           stdout=node_log, stderr=subprocess.STDOUT)
                processes.append((name, process))
                print(f'启动 {name} (PID {process.pid})', flush=True)
                deadline = time.monotonic() + STARTUP_TIMEOUT
                while not stopping and not ready():
                    rclpy.spin_once(monitor, timeout_sec=.05)
                    check_processes_and_inputs()
                    if time.monotonic() >= deadline:
                        raise ValueError(f'{name} 30 秒内未就绪；详情见节点日志。')
                if index == 0:
                    inputs_ready = True
            print('机体输出已就绪。机体参考系 odom；EKF 参考系 px4_odom。\n'
                  '位置 XYZ 单位 m；姿态 RPY 单位 °。Ctrl+C 逆序退出。', flush=True)
            while not stopping:
                rclpy.spin_once(monitor, timeout_sec=.05)
                if stopping:
                    break
                check_processes_and_inputs()
                now = time.monotonic()
                panel.render(now)
            panel.close()
            print('\n正在逆序退出定位…', flush=True)
            return 0
        except (OSError, ValueError) as error:
            panel.close()
            print(f'定位运行失败：{error}', file=sys.stderr)
            return 1
        finally:
            panel.close()
            signal.signal(signal.SIGINT, signal.SIG_IGN)
            signal.signal(signal.SIGTERM, signal.SIG_IGN)
            errors = []
            for name, process in reversed(processes):
                try:
                    stop(name, process)
                except (OSError, RuntimeError) as error:
                    errors.append(str(error))
            if monitor is not None:
                monitor.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            node_log.close()
            if errors:
                print('退出未完成：' + '；'.join(errors), file=sys.stderr)
                return 1


if __name__ == '__main__':
    sys.exit(main())
