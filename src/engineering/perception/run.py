"""Standalone perception entrypoint: reuses the camera or owns acquisition only."""
import argparse
from datetime import datetime
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from zoneinfo import ZoneInfo

import rclpy
from rclpy.signals import SignalHandlerOptions
import yaml

from node import PerceptionNode
from target import extract_demo_category
from scope import load_field_scope

ROOT = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('instruction', nargs='?', default='', help='Demo text, e.g. 找箱子')
    parser.add_argument('--config', type=Path, default=ROOT/'config.yaml')
    parser.add_argument('--duration', type=float, help='Bounded no-flight verification, seconds')
    parser.add_argument('--device', choices=['CPU', 'GPU'])
    parser.add_argument('--no-camera', action='store_true', help='Require an existing camera publisher')
    parser.add_argument('--view', action='store_true', help='Open the shared native-size RGB/detection window')
    parser.add_argument('--output-dir', type=Path, help='New session directory, e.g. inside the flight recording')
    parser.add_argument('--field-scene', type=Path, help='Shared physical field for floor-standing carton tasks')
    args = parser.parse_args()
    lock_path = ROOT / 'cache' / f'perception_{os.environ.get("ROS_DOMAIN_ID", "0")}.lock'
    lock = lock_path.open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise SystemExit('Perception is already running in this ROS domain; use that instance.')
    def terminate(_signal, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminate)
    config = yaml.safe_load(args.config.read_text())
    try:
        target = extract_demo_category(args.instruction, config['classes'], config.get('target_aliases', {}))
    except ValueError as error:
        parser.error(str(error))
    if args.device:
        config['device'] = args.device
    if args.field_scene:
        if target is None or target['category'] != 'box':
            parser.error('--field-scene currently supports the floor-standing carton demo')
        config['field_scope'] = load_field_scope(args.field_scene,config['field_scope'])
    output = args.output_dir or ROOT / 'log' / datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S_%f')
    output.mkdir(parents=True, exist_ok=False)
    os.environ['ROS_LOG_DIR'] = str(output / 'ros')
    (output / 'config.yaml').write_text(yaml.safe_dump(config, allow_unicode=True))
    (output / 'model_manifest.json').write_text(
        (ROOT / config['model']).with_name('manifest.json').read_text())
    (output / 'target.json').write_text(json.dumps(target, ensure_ascii=False, indent=2)+'\n')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    camera = None
    camera_log = None
    viewer = None
    try:
        node = PerceptionNode(config, output, target=target)
        # Discover before starting to avoid a second process claiming the USB camera.
        discovery_end = time.monotonic() + 1.5
        while time.monotonic() < discovery_end:
            rclpy.spin_once(node, timeout_sec=.05)
        if node.count_publishers(config['rgb_topic']) == 0:
            if args.no_camera:
                raise RuntimeError('No RGB publisher; start the existing camera entrypoint')
            camera_log = open(output / 'camera.log', 'w')
            camera = subprocess.Popen(['ros2', 'launch', str(ROOT.parents[1]/'platform/camera/launch/camera.launch.py')],
                                      stdout=camera_log, stderr=subprocess.STDOUT, start_new_session=True)
        print(f'Perception output: {output}', flush=True)
        if args.view:
            # Qt/C++ viewer uses the system ROS interpreter, not the ML venv.
            viewer = subprocess.Popen(['/usr/bin/python3', str(ROOT.parents[1]/'platform/camera/preview.py')],
                                      start_new_session=True)
        begin = time.monotonic()
        while rclpy.ok() and (args.duration is None or time.monotonic() - begin < args.duration):
            rclpy.spin_once(node, timeout_sec=.05)
            if node.fatal:
                raise RuntimeError('Inference failed') from node.fatal
            if viewer is not None and viewer.poll() is not None:
                if viewer.returncode != 0:
                    raise RuntimeError(f'RGB viewer exited with code {viewer.returncode}')
                break
            if camera and camera.poll() is not None:
                raise RuntimeError(f'Owned camera exited: {camera.returncode}; see camera.log')
            if time.monotonic() - begin > 15 and node.count == 0:
                raise RuntimeError(f'No usable RGB/CameraInfo input: {node.status}; see camera.log and topics')
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if viewer is not None and viewer.poll() is None:
                os.killpg(viewer.pid, signal.SIGINT)
                try:
                    viewer.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(viewer.pid, signal.SIGTERM)
                    viewer.wait(timeout=5)
            if node:
                node.close()
                node.destroy_node()
        finally:
            if camera:
                if camera.poll() is None:
                    os.killpg(camera.pid, signal.SIGINT)
                try:
                    camera.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(camera.pid, signal.SIGTERM)
                    camera.wait(timeout=5)
            if camera_log:
                camera_log.close()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
