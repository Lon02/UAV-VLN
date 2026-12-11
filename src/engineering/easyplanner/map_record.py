"""Handheld field survey: local map, RViz and recording; no camera or flight."""
from datetime import datetime
import fcntl
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
from zoneinfo import ZoneInfo

import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
import yaml

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[2]
LOG_ROOT = HERE / 'log'
TOPICS = (
    '/cloud_registered', '/localization/pose', '/fast_lio/state', '/Odometry', '/livox/imu',
    '/tf', '/tf_static', '/planning/map/occupied', '/planning/map_state',
    '/planning/map/bounds', '/planning/workspace', '/planning/actual_path',
)


def stop(process):
    """Stop only a process group created by this script; let rosbag flush first."""
    for sig, timeout in ((signal.SIGINT, 10.), (signal.SIGTERM, 3.), (signal.SIGKILL, 2.)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            process.poll()
            try:
                os.killpg(process.pid, 0)
            except ProcessLookupError:
                return
            time.sleep(.05)
    process.wait()


def main():
    logs = LOG_ROOT
    logs.mkdir(parents=True, exist_ok=True)
    lock = (logs / 'map_test.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print('地图录包脚本已在运行，请回到原终端。', flush=True)
        return 1
    directory = logs / datetime.now(ZoneInfo('Asia/Shanghai')).strftime('boundary_%Y%m%d_%H%M%S')
    directory.mkdir()
    for source in (HERE / 'config/scene.yaml', HERE / 'config/obstacles.yaml',
                   HERE / 'config/planner.yaml', HERE / 'config/recording_qos.yaml',
                   HERE / 'config/visualization.rviz',
                   PROJECT / 'src/platform/fast_lio2/config/body.yaml',
                   PROJECT / 'src/platform/fast_lio2/config/mid360.yaml',
                   PROJECT / 'src/platform/fast_lio2/msg/FilterState.msg'):
        shutil.copy2(source, directory / source.name)
    (directory / 'session.json').write_text(json.dumps(dict(
        purpose='handheld field survey: ground, obstacles and local occupancy', topics=TOPICS,
        note='Walk through the field to inspect its layout. A perimeter walk may also support '
             'boundary fitting from measured body pose/orientation and body envelope; '
             'the configured field is a reference, not a new measurement.'), indent=2) + '\n')
    processes = []
    files = []
    stopping = False
    reason = 'interrupted'
    exit_code = 0

    def request_stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGHUP, request_stop)
    node = rclpy.create_node('map_record_monitor')
    health = {}

    def map_state(message):
        try:
            health.update(value=json.loads(message.data), received=time.monotonic())
        except (ValueError, TypeError):
            health.clear()

    subscription = node.create_subscription(String, '/planning/map_state', map_state, 1)
    try:
        # Catch an existing preview/flight planner before starting another owner.
        deadline = time.monotonic() + 1.
        while not stopping and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if stopping:
            raise RuntimeError('已取消地图录包启动。')
        if any(name in node.get_node_names() for name in ('easyplanner', 'ego_planner')):
            raise RuntimeError('已有 easyplanner 规划实例，请先正常退出原预览/任务，再启动此脚本。')
        recorder_log = (directory / 'recorder.log').open('w')
        files.append(recorder_log)
        recorder = subprocess.Popen([
            'bash', '-c', 'source "$1" || exit; shift; exec "$@"', 'recorder-environment',
            str(PROJECT / 'src/platform/fast_lio2/install/local_setup.bash'),
            'ros2', 'bag', 'record', '-s', 'sqlite3', '--max-cache-size', '33554432',
            '--polling-interval', '100', '--qos-profile-overrides-path',
            str(directory / 'recording_qos.yaml'), '-o', str(directory / 'rosbag2'), *TOPICS],
            stdin=subprocess.DEVNULL, stdout=recorder_log, stderr=subprocess.STDOUT,
            start_new_session=True)
        processes.append(('录包', recorder))
        preview_log = (directory / 'preview.log').open('w')
        files.append(preview_log)
        preview = subprocess.Popen(['bash', str(HERE / 'run.sh'), '--obstacles', 'camera:=false'],
                                   stdin=subprocess.DEVNULL, stdout=preview_log,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(('地图/RViz', preview))
        print(f'正在打开地图和 RViz，等待定位、点云及录包就绪。\n保存目录：{directory}', flush=True)
        ready = False
        last_wait = time.monotonic()
        while not stopping:
            rclpy.spin_once(node, timeout_sec=.1)
            for name, process in processes:
                if process.poll() is not None:
                    raise RuntimeError(f'{name}进程结束，退出码 {process.returncode}；查看保存目录内日志。')
            if not ready:
                subscribed = all(any(i.node_name == 'rosbag2_recorder' for i in
                    node.get_subscriptions_info_by_topic(topic)) for topic in
                    ('/cloud_registered', '/localization/pose', '/tf_static'))
                ready = (subscribed and any((directory / 'rosbag2').glob('*.db3'))
                         and health.get('value', {}).get('fresh', False)
                         and time.monotonic() - health.get('received', 0.) < 1.)
                if ready:
                    print('录包与地图已就绪，可以开始手持移动。走完回到起点静止片刻，再按 Ctrl+C 保存。', flush=True)
                elif time.monotonic() - last_wait > 10.:
                    print('仍在等待定位/点云和地图；请保持定位脚本运行。', flush=True)
                    last_wait = time.monotonic()
        reason = 'operator stopped handheld recording'
    except (OSError, RuntimeError) as error:
        reason = str(error)
        print(reason, flush=True)
        exit_code = 1
    finally:
        # Stop the owned preview first, then finalize the bag. Never stop localization.
        for _, process in reversed(processes):
            stop(process)
        for stream in files:
            stream.close()
        counts = {}
        metadata = directory / 'rosbag2/metadata.yaml'
        if metadata.is_file():
            data = yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']
            counts = {t['topic_metadata']['name']: t['message_count']
                      for t in data['topics_with_message_count']}
        required = ('/cloud_registered', '/localization/pose', '/tf_static', '/planning/map_state')
        usable = metadata.is_file() and all(counts.get(t, 0) > 0 for t in required)
        (directory / 'result.json').write_text(json.dumps(dict(
            reason=reason, usable_for_analysis=usable, topic_message_counts=counts,
            process_exit_codes={name: p.returncode for name, p in processes}),
            ensure_ascii=False, indent=2) + '\n')
        print(f'录包已保存：{directory}' if usable else f'录包缺少必要数据，请查看：{directory}/result.json', flush=True)
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()
        lock.close()
    return exit_code if usable else 1


if __name__ == '__main__':
    raise SystemExit(main())
