"""Check moved entrypoints and shared-camera/recording dependencies; no hardware."""
import importlib.util
from pathlib import Path
import re
import sys
import tempfile
import unittest
from unittest.mock import MagicMock, patch

ROOT = Path(__file__).resolve().parents[4]
SRC = ROOT / 'src'
sys.path.insert(0, str(SRC / 'engineering/offboard'))
from recording import FlightRecording


class RepositoryLayoutTests(unittest.TestCase):
    def test_existing_shell_entries_use_the_moved_sources(self):
        for name in ('localization', 'easyplanner', 'object_search', 'map_record', 'map_replay'):
            with self.subTest(entry=name):
                source = (ROOT / 'scripts' / (name + '.sh')).read_text()
                self.assertNotRegex(source, r'src/(?:easyplanner|offboard|object_search|perception|fast_lio2)/')
                for relative in re.findall(r'\$ROOT/(src/[^"\s$]+)', source):
                    # Log directories are created by the entry, not inputs.
                    if not {'install', '.venv', 'log'}.intersection(Path(relative).parts):
                        self.assertTrue((ROOT / relative).exists(), relative)

    def test_all_engineering_launches_reuse_the_platform_camera(self):
        expected = SRC / 'platform/camera/launch/camera.launch.py'
        for path in (SRC / 'engineering/easyplanner/launch').glob('*.launch.py'):
            with self.subTest(launch=path.name):
                spec = importlib.util.spec_from_file_location('layout_launch', path)
                module = importlib.util.module_from_spec(spec)
                spec.loader.exec_module(module)
                with patch.object(module, 'PythonLaunchDescriptionSource',
                                  wraps=module.PythonLaunchDescriptionSource) as source:
                    module.generate_launch_description()
                    source.assert_called_once_with(str(expected))

    def test_recording_copies_current_configs_from_all_three_groups(self):
        node = MagicMock()
        node.resolve_topic_name.side_effect = lambda name: '/' + name.lstrip('/')
        node.get_subscriptions_info_by_topic.return_value = []
        for perception in (False, True):
            with self.subTest(perception=perception), tempfile.TemporaryDirectory() as directory, \
                    patch('recording.subprocess.Popen') as start:
                recording = FlightRecording(directory, node, with_map=True, with_perception=perception)
                try:
                    pairs = {'offboard_config.yaml': 'engineering/offboard/config.yaml',
                             'scene.yaml': 'engineering/easyplanner/config/scene.yaml',
                             'body_config.yaml': 'platform/fast_lio2/config/body.yaml',
                             'camera.yaml': 'platform/camera/config/camera.yaml',
                             'camera_mount.yaml': 'platform/camera/config/mount.yaml',
                             'rgb_preview.yaml': 'platform/camera/config/preview.yaml'}
                    if perception:
                        pairs['perception_config.yaml'] = 'engineering/perception/config.yaml'
                    for snapshot, source in pairs.items():
                        self.assertEqual((recording.directory / snapshot).read_text(),
                                         (SRC / source).read_text())
                    command = start.call_args.args[0]
                    self.assertIn(str(SRC / 'platform/fast_lio2/install/local_setup.bash'), command)
                finally:
                    recording.log.close()


if __name__ == '__main__':
    unittest.main()
