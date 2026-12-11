"""Latest completed bag: rebuilt map + historical planning/RGB, no hardware."""
import fcntl
import json
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import tempfile
import termios
import time
import tty
import yaml

import rclpy
from rclpy.serialization import deserialize_message
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped, PoseStamped
from nav_msgs.msg import Odometry, Path as RosPath
from rosbag2_interfaces.srv import Resume, TogglePaused
import rosbag2_py
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker

from map_record import stop

HERE = Path(__file__).resolve().parent
RECORDING_ROOTS = (HERE / 'log', HERE.parent / 'offboard/log',
                   HERE.parent / 'offboard/log/point_navigation',
                   HERE.parent / 'perception/log/double_box', HERE.parent / 'object_search/log')


def visual_sources(counts):
    """Use recorded displays directly; recover only legacy omitted displays."""
    rgb = next((t for t in ('/perception/image/compressed',
        '/camera/camera/color/image_raw/compressed') if counts.get(t, 0)), None)
    path = next((t for t in ('/planning/path', '/planning/trajectory', '/planning/bspline')
                 if counts.get(t, 0)), None)
    goal = next((t for t in ('/goal_point', '/move_base_simple/goal') if counts.get(t, 0)), None)
    return dict(rgb=rgb, path=path, goal=goal)


def rgb_preview_command(counts):
    """Reuse the live viewer; recorded annotated pixels must not be drawn twice."""
    topic=visual_sources(counts)['rgb']
    if not topic:
        return None
    command=['/usr/bin/python3',str(HERE.parents[1]/'platform/camera/preview.py'),
             '--topic',topic,'--use-sim-time']
    if topic=='/perception/image/compressed' or not counts.get('/perception/objects',0):
        command.append('--no-detections')
    return command


def spline_path(msg, behavior='MOVE'):
    """Sample the recorded accepted spline, never rerun trajectory optimization."""
    import numpy as np
    from scipy.interpolate import BSpline
    points = np.asarray([(p.x,p.y,p.z) for p in msg.pos_pts])
    knots = np.asarray(msg.knots)
    degree = msg.order
    if (degree != 3 or len(points)<degree+1 or len(knots)!=len(points)+degree+1 or
            not np.isfinite(points).all() or not np.isfinite(knots).all() or (np.diff(knots)<0).any()):
        raise ValueError('录包中的 B 样条控制点/节点无效')
    lower, upper = knots[degree], knots[len(points)]
    if upper <= lower:
        raise ValueError('录包中的 B 样条时长无效')
    count = max(2, int(np.ceil((upper-lower)/.05)))
    samples = [lower] if behavior == 'TURN' else np.linspace(lower, upper, count+1)
    values = BSpline(knots,points,degree,extrapolate=False)(samples)
    path = RosPath();path.header = msg.header
    start = msg.start_time.sec*1_000_000_000+msg.start_time.nanosec
    for t,p in zip(samples,values):
        pose = PoseStamped();pose.header.frame_id = msg.header.frame_id
        pose.header.stamp.sec,pose.header.stamp.nanosec = divmod(start+round((t-lower)*1e9),1_000_000_000)
        pose.pose.position.x,pose.pose.position.y,pose.pose.position.z = map(float,p)
        pose.pose.orientation.w = 1.
        path.poses.append(pose)
    return path


def goal_marker(pose):
    marker = Marker();marker.header = pose.header
    marker.ns = 'recorded_goal';marker.id = 0;marker.type = Marker.SPHERE
    marker.action = Marker.ADD;marker.pose.position = pose.pose.position;marker.pose.orientation.w = 1.
    marker.scale.x = marker.scale.y = marker.scale.z = .1
    marker.color.r = 1.;marker.color.g = .5;marker.color.a = 1.
    return marker


def recorded_body_transform(odometry):
    """Recover FAST-LIO's exact dynamic TF from its original recorded pose."""
    if odometry.header.frame_id != 'camera_init' or odometry.child_frame_id != 'body':
        raise ValueError('原始里程计坐标系不是 camera_init → body，不能恢复动态 TF。')
    transform = TransformStamped()
    transform.header = odometry.header
    transform.child_frame_id = odometry.child_frame_id
    transform.transform.translation.x = odometry.pose.pose.position.x
    transform.transform.translation.y = odometry.pose.pose.position.y
    transform.transform.translation.z = odometry.pose.pose.position.z
    transform.transform.rotation = odometry.pose.pose.orientation
    return transform


def latest_recording(roots=RECORDING_ROOTS):
    """Choose by recorded start time, excluding unfinished/incomplete sessions.

    Only direct field/flight sessions are candidates, not nested offline fixtures.
    Existing flight log paths intentionally survive the mission entry rename.
    """
    candidates = []
    for root in roots:
        for metadata in root.glob('*/rosbag2/metadata.yaml'):
            bag = metadata.parent
            result_path = bag.parent / 'result.json'
            if not result_path.is_file():
                continue  # Recorder still running or no successful finalization.
            try:
                result = json.loads(result_path.read_text())
                if not (result.get('complete') or result.get('usable_for_analysis')):
                    continue
                info = yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']
                counts = {t['topic_metadata']['name']: t['message_count']
                          for t in info['topics_with_message_count']}
                if not all(counts.get(t, 0) > 0 for t in
                           ('/cloud_registered', '/localization/pose', '/tf_static')):
                    continue
                paths = info['relative_file_paths']
                if info['storage_identifier'] != 'sqlite3' or not paths or not all(
                        (bag / p).is_file() for p in paths):
                    continue
                candidates.append((int(info['starting_time']['nanoseconds_since_epoch']), bag))
            except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError):
                continue  # Partial metadata must not displace a usable session.
    if not candidates:
        raise RuntimeError('没有已完整保存且含点云、机体位姿和静态 TF 的场地/飞行录包。')
    return max(candidates)[1]


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '228':
        print('请使用 scripts/map_replay.sh，回放与实机使用不同 ROS 域。')
        return 1
    try:
        bag = latest_recording()
    except RuntimeError as error:
        print(str(error))
        return 1
    lock = Path('/tmp/uav-map-replay.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print('回放已在运行，请回到原终端。')
        return 1
    work = Path(tempfile.mkdtemp(prefix='uav-map-replay-'))
    processes, logs = [], []
    stopping = False
    terminal = None
    rgb_window = None
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('map_replay_monitor')
    health = {}

    def request_stop(_sig, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGHUP, request_stop)

    def state(message):
        health.clear()
        health.update(json.loads(message.data))

    subscription = node.create_subscription(String, '/planning/map_state', state, 1)

    def start(name, command):
        log = (work / (name + '.log')).open('w')
        logs.append(log)
        process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(process)
        return process

    def wait_until(condition, timeout):
        end = time.monotonic() + timeout
        while not stopping and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
            if any(p.poll() is not None for p in processes if p is not rgb_window):
                raise RuntimeError(f'回放进程提前退出，日志：{work}')
            if condition():
                return
        raise RuntimeError('回放启动已取消。' if stopping else f'回放启动超时，日志：{work}')

    def check_sources():
        for topic in ('/planning/map_state', '/cloud_registered'):
            if node.count_publishers(topic) > 1:
                raise RuntimeError(f'{topic} 有多个发布者，停止本次回放，避免两份地图交替显示；请关闭旧回放/地图。')

    try:
        # The file lock excludes healthy wrappers; ROS discovery also catches
        # children left behind by a previously killed wrapper. Never kill an
        # unknown process or silently join its sensor/map output.
        end = time.monotonic() + .8
        while not stopping and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
        if stopping:
            return 0
        if node.count_publishers('/planning/map_state') or node.count_publishers('/cloud_registered'):
            raise RuntimeError('回放域已有地图或点云发布者，未启动新的回放；请先关闭旧回放/地图。')
        # Restore recorded static transforms before seeking into the recording.
        # Only this node owns /tf_static; the player publishes sensor/dynamic TF.
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
                    rosbag2_py.ConverterOptions('', ''))
        reader.set_filter(rosbag2_py.StorageFilter(topics=['/tf_static']))
        transforms = {}
        while reader.has_next():
            _, data, _ = reader.read_next()
            for transform in deserialize_message(data, TFMessage).transforms:
                transforms[transform.child_frame_id] = transform
        if not transforms:
            raise RuntimeError('录包缺少静态 TF，无法重建原坐标变换。')
        broadcaster = StaticTransformBroadcaster(node)
        broadcaster.sendTransform(list(transforms.values()))
        del reader
        info = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
        counts = {t['topic_metadata']['name']: t['message_count'] for t in info['topics_with_message_count']}
        sources = visual_sources(counts)
        rgb_command=rgb_preview_command(counts)
        playback_topics = ['/cloud_registered', '/localization/pose', '/tf']
        remaps = []
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        if sources['rgb']:
            playback_topics.append(sources['rgb'])
            if '--no-detections' not in rgb_command:
                playback_topics.append('/perception/objects')
        if counts.get('/object_search/target_marker', 0):
            playback_topics.append('/object_search/target_marker')
        if sources['path']:
            playback_topics.append(sources['path'])
            if sources['path'] != '/planning/path':
                from ego_planner.msg import Bspline, MotionTrajectory
                path_pub = node.create_publisher(RosPath, '/planning/path', qos)
                def motion_path(msg):
                    path_pub.publish(spline_path(msg.position,msg.behavior))
                topic = '/replay/recorded_spline'
                remaps.append(sources['path']+':='+topic)
                node.create_subscription(MotionTrajectory if sources['path']=='/planning/trajectory' else Bspline,
                    topic, motion_path if sources['path']=='/planning/trajectory' else
                    lambda m:path_pub.publish(spline_path(m)), 10)
        if sources['goal']:
            playback_topics.append(sources['goal'])
            if sources['goal'] != '/goal_point':
                goal_pub = node.create_publisher(Marker, '/goal_point', qos)
                remaps.append(sources['goal']+':=/replay/recorded_goal')
                node.create_subscription(PoseStamped, '/replay/recorded_goal',
                    lambda m:goal_pub.publish(goal_marker(m)), 10)
        # Early flight recordings omitted /tf but retained the original LIO
        # odometry. Restore that exact camera_init -> body transform, keeping
        # the recorded static body -> base_link chain (no second TF parent).
        if not counts.get('/tf'):
            if not counts.get('/Odometry'):
                raise RuntimeError('录包缺少动态 TF 和原始 /Odometry，无法恢复机体跟随视角。')
            dynamic_tf = TransformBroadcaster(node)
            node.create_subscription(Odometry, '/Odometry',
                lambda m: dynamic_tf.sendTransform(recorded_body_transform(m)), qos_profile_sensor_data)
            playback_topics.append('/Odometry')
        command = ['ros2', 'bag', 'play', str(bag), '--clock', '100',
            '--start-paused', '--disable-keyboard-controls',
            '--topics', *playback_topics]
        if remaps:
            command += ['--remap', *remaps]
        player = start('player', command)
        preview = start('map', ['bash', str(HERE / 'run.sh'), '--obstacles',
                               'rviz:=false', 'use_sim_time:=true', 'camera:=false',
                               'goal_topic:=/replay/unused_goal_input'])
        command = ['ros2', 'run', 'ego_planner', 'planner_rviz', '-d', str((HERE / 'config/visualization.rviz').resolve()),
                   '--ros-args', '-p', 'use_sim_time:=true']
        rviz = start('rviz', command)
        rgb_window=start('rgb',rgb_command) if rgb_command else None
        resume = node.create_client(Resume, '/rosbag2_player/resume')
        toggle = node.create_client(TogglePaused, '/rosbag2_player/toggle_paused')
        wait_until(lambda: resume.service_is_ready() and toggle.service_is_ready()
                   and bool(node.get_subscriptions_info_by_topic('/cloud_registered')), 15.)
        future = resume.call_async(Resume.Request())
        wait_until(future.done, 5.)
        future.result()
        wait_until(lambda: health.get('fresh', False), 10.)
        check_sources()
        print(f'正在从头回放最新完整录包：{bag}\n使用当前地图配置重算。\n'
              '默认显示按高度着色的实心膨胀体素；原始占据可自行勾选。\n'
              f'历史 RGB：{sources["rgb"] or "本包未记录，不开图像窗口"}；有图像时自动打开独立窗口，不启动实体相机或模型。\n'
              f'历史规划：{sources["path"] or "本包未记录"}；实际轨迹由历史位姿重建。\n'
              f'共同配置：{(HERE / "config/visualization.rviz").resolve()}（Ctrl+S 保存）。\n'
              '空格暂停/继续，Ctrl+C 退出；不会启动定位、Offboard 或飞控连接。', flush=True)
        if sys.stdin.isatty():
            terminal = termios.tcgetattr(sys.stdin.fileno())
            tty.setcbreak(sys.stdin.fileno())
        pending = None
        paused = False
        finished = False
        while not stopping:
            rclpy.spin_once(node, timeout_sec=.05)
            check_sources()
            if preview.poll() is not None or rviz.poll() is not None:
                break
            if rgb_window is not None and rgb_window.poll() is not None:
                if rgb_window.returncode:
                    print(f'RGB 窗口异常退出，RViz 继续；日志：{work / "rgb.log"}',flush=True)
                rgb_window=None
            if player.poll() is not None and not finished:
                if player.returncode != 0:
                    raise RuntimeError(f'录包回放失败，日志：{work}')
                finished = True
                print('回放结束，保留最后画面；Ctrl+C 退出。', flush=True)
            if terminal is not None and select.select([sys.stdin], [], [], 0)[0]:
                if os.read(sys.stdin.fileno(), 1) == b' ' and pending is None and not finished:
                    pending = toggle.call_async(TogglePaused.Request())
            if pending is not None and pending.done():
                pending.result()
                pending = None
                paused = not paused
                print('已暂停。' if paused else '继续回放。', flush=True)
        return 0
    except (OSError, RuntimeError) as error:
        print(str(error), flush=True)
        return 1
    finally:
        if terminal is not None:
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, terminal)
        for process in reversed(processes):
            stop(process)
        for log in logs:
            log.close()
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()
        lock.close()


if __name__ == '__main__':
    raise SystemExit(main())
