"""Owned rosbag2 worker for easyplanner missions; no flight commands."""
from datetime import datetime
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import yaml
from zoneinfo import ZoneInfo


TOPICS = (
    '/move_base_simple/goal',
    '/goal_point', 'planning/path',
    'planning/trajectory', 'planning/state', 'planning/diagnostics',
    'planning/execution_feedback', 'planning/execution_state', 'planning/sampler_state',
    'offboard/tracking_seed', 'offboard/frame_alignment', 'offboard/reference', 'offboard/state',
    'localization/pose', '/fast_lio/state', '/livox/imu', '/Odometry', '/tf', '/tf_static',
    'mavros/imu/data', 'mavros/local_position/odom', 'mavros/setpoint_raw/local',
    'mavros/setpoint_raw/target_local', 'mavros/rc/in',
    'mavros/state', 'mavros/extended_state', 'mavros/timesync_status', '/rosout',
)


PERCEPTION_TOPICS = ('/perception/objects', '/perception/targets', '/perception/status',
                     '/perception/image/compressed',
                     '/perception/target_markers', '/perception/target_class',
                     '/camera/camera/color/camera_info',
                     'planning/navigate/_action/feedback', 'planning/navigate/_action/status',
                     'object_search/state', 'object_search/target_marker')


def recording_topics(*, with_map=False, with_perception=False):
    """Common planning evidence, plus only the enabled map/perception inputs."""
    topics = TOPICS
    if with_map:
        topics += ('/cloud_registered', 'planning/map_state', 'planning/map/occupied')
    if with_perception:
        topics += PERCEPTION_TOPICS
    else:
        # Reuse the camera's compressed transport; no raw RGB bag duplication.
        topics += ('/camera/camera/color/image_raw/compressed',)
    return topics


class FlightRecording:
    def __init__(self, root, node, *, with_map=False, with_perception=False):
        self.directory = Path(root).expanduser().resolve() / datetime.now(
            ZoneInfo('Asia/Shanghai')).strftime('easyplanner_%Y%m%d_%H%M%S')
        self.directory.mkdir(parents=True, exist_ok=False)
        self.uri = self.directory / 'rosbag2'
        self.required_topics = ['offboard/state']
        if with_map:
            self.required_topics += ['/cloud_registered', 'localization/pose',
                                     'mavros/local_position/odom', 'mavros/timesync_status']
        if with_perception:
            self.required_topics += ['/perception/objects', '/perception/targets', '/perception/status',
                                     '/perception/image/compressed']
        self.required_topics = [node.resolve_topic_name(t) for t in self.required_topics]
        self.previous_subscriptions = {
            topic: {bytes(i.endpoint_gid) for i in node.get_subscriptions_info_by_topic(topic)}
            for topic in self.required_topics}
        topics = recording_topics(with_map=with_map, with_perception=with_perception)
        self.topics = [node.resolve_topic_name(topic) for topic in topics]
        project = Path(__file__).resolve().parents[3]
        for source, name in ((project / 'src/engineering/offboard/config.yaml', 'offboard_config.yaml'),
                             (project / 'src/engineering/easyplanner/config/planner.yaml', 'planner_config.yaml'),
                             (project / 'src/engineering/easyplanner/config/scene.yaml', 'scene.yaml'),
                             (project / 'src/engineering/easyplanner/config/visualization.rviz', 'visualization.rviz'),
                             (project / 'src/platform/camera/config/camera.yaml', 'camera.yaml'),
                             (project / 'src/platform/camera/config/preview.yaml', 'rgb_preview.yaml'),
                             (project / 'src/platform/camera/config/mount.yaml', 'camera_mount.yaml'),
                             (project / 'src/platform/fast_lio2/config/body.yaml', 'body_config.yaml'),
                             (project / 'src/platform/fast_lio2/config/mid360.yaml', 'mid360.yaml'),
                             (project / 'src/platform/fast_lio2/config/mavros.yaml', 'mavros_config.yaml'),
                             (project / 'src/platform/fast_lio2/msg/FilterState.msg', 'FilterState.msg'),
                             (project / 'src/platform/fast_lio2/src/pose_output.py', 'pose_output.py')):
            shutil.copy2(source, self.directory / name)
        if with_map:
            shutil.copy2(project / 'src/engineering/easyplanner/config/obstacles.yaml', self.directory / 'obstacles.yaml')
        if with_perception:
            shutil.copy2(project / 'src/engineering/perception/config.yaml', self.directory / 'perception_config.yaml')
            shutil.copy2(project / 'src/engineering/perception/scope.py', self.directory / 'perception_scope.py')
            shutil.copy2(project / 'src/engineering/object_search/policy.py', self.directory / 'object_policy.py')
            shutil.copy2(project / 'src/engineering/object_search/approach.py', self.directory / 'object_approach.py')
            shutil.copy2(project / 'src/engineering/object_search/node.py', self.directory / 'object_task.py')
            shutil.copy2(project / 'src/engineering/object_search/landing.py', self.directory / 'object_landing.py')
            shutil.copy2(project / 'src/engineering/object_search/search_policy.py', self.directory / 'search_policy.py')
            shutil.copy2(project / 'src/engineering/object_search/frontiers.py', self.directory / 'search_frontiers.py')
            shutil.copy2(project / 'src/engineering/object_search/SOURCE', self.directory / 'search_SOURCE')
            shutil.copy2(project / 'src/engineering/object_search/LICENSE.ApexNav', self.directory / 'search_LICENSE.ApexNav')
            shutil.copy2(project / 'src/engineering/object_search/visibility.py', self.directory / 'search_visibility.py')
            shutil.copy2(project / 'src/engineering/object_search/geometry_input.py', self.directory / 'search_geometry_input.py')
            shutil.copy2(project / 'src/engineering/object_search/search.py', self.directory / 'search_task.py')
            shutil.copy2(project / 'src/engineering/easyplanner/srv/EvaluateGoals.srv', self.directory / 'EvaluateGoals.srv')
            shutil.copy2(project / 'src/engineering/easyplanner/action/Navigate.action', self.directory / 'Navigate.action')
        self.log = (self.directory / 'recorder.log').open('w')
        try:
            self.process = subprocess.Popen(
                ['bash', '-c', 'source "$1" || exit; shift; exec "$@"', 'recorder-environment',
                 str(project / 'src/platform/fast_lio2/install/local_setup.bash'),
                 'ros2', 'bag', 'record', '-s', 'sqlite3', '--max-cache-size', '4194304',
                 '--include-hidden-topics',
                 '--polling-interval', '100', '-o', str(self.uri), *self.topics],
                stdin=subprocess.DEVNULL, stdout=self.log, stderr=subprocess.STDOUT,
                start_new_session=True)
        except OSError:
            self.log.close()
            raise
        self.reported_failure = False

    def ready(self, node):
        if self.process.poll() is not None:
            raise ValueError(f'录包启动失败，未请求起飞；查看 {self.directory / "recorder.log"}')
        # Storage must be open and a new recorder subscription must exist.
        # Humble's transport does not apply RecordOptions.node_prefix to its node.
        return (any(self.uri.glob('*.db3')) and all(any(
            info.node_name == 'rosbag2_recorder' and
            bytes(info.endpoint_gid) not in self.previous_subscriptions[topic]
            for info in node.get_subscriptions_info_by_topic(topic))
            for topic in self.required_topics))

    def check(self, node):
        if self.process.poll() is not None and not self.reported_failure:
            self.reported_failure = True
            node.get_logger().error(
                f'录包进程意外结束；不改变现有飞行控制，请保留 ULog。日志：{self.directory / "recorder.log"}')

    def stop(self, reason):
        expected_stop = self.process.poll() is None and not self.reported_failure
        if self.process.poll() is None:
            try:
                os.killpg(self.process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                self.process.wait(timeout=10.)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGTERM)
                try:
                    self.process.wait(timeout=3.)
                except subprocess.TimeoutExpired:
                    os.killpg(self.process.pid, signal.SIGKILL)
                    self.process.wait()
        self.log.close()
        complete = self.process.returncode == 0 and (self.uri / 'metadata.yaml').is_file()
        counts = {}
        if complete:
            try:
                metadata = yaml.safe_load((self.uri / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
                counts = {entry['topic_metadata']['name']: entry['message_count']
                          for entry in metadata['topics_with_message_count']}
                complete = metadata['message_count'] > 0
            except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError):
                complete = False
        finalized = complete
        complete = finalized and expected_stop
        result = dict(reason=reason, recorder_exit_code=self.process.returncode,
                      complete=complete, finalized=finalized,
                      required_topics=self.required_topics,
                      missing_required_topics=[t for t in self.required_topics
                                               if counts.get(t, 0) == 0],
                      bag=str(self.uri), topic_message_counts=counts)
        (self.directory / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
        return complete

