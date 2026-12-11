"""Exercise shared mission startup/cleanup with no ROS graph or processes."""
from contextlib import ExitStack
import importlib.util
import io
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / 'src/engineering'))
sys.path.insert(0, str(ROOT / 'src/engineering/offboard'))
spec = importlib.util.spec_from_file_location('flight_window_mission', ROOT / 'src/engineering/offboard/easyplanner.py')
mission = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mission)


class MissionWindowTests(unittest.TestCase):
    def run_mission(self, arguments, *, recorder_failure=False):
        events, children, stopped = [], {}, []
        task = MagicMock()
        task.state = dict(phase='IDLE', armed=False, detail='ground preparation')
        task.error = ''; task.owns_session = False; task.done = False
        task.execution_started = False
        task.get_namespace.return_value = '/'
        task.landed_locked.return_value = False
        task.timer.reset.side_effect = lambda: events.append('enable_takeoff')
        server = MagicMock()
        server.flight.phase.value = 'IDLE'
        server.can_exit.return_value = True
        control = SimpleNamespace(ExecutionAlreadyRunning=RuntimeError,
            OffboardNode=lambda *args: server,
            load_config=lambda path: ({}, SimpleNamespace(position_tolerance=.04)))

        def popen(command, **kwargs):
            if command[:2] == ['ros2', 'launch']: name = 'planner'
            elif 'planner_rviz' in command: name = 'rviz'
            elif command[1].endswith('/preview.py'): name = 'rgb'
            elif any(part.endswith('/perception/run.py') for part in command): name = 'perception'
            else: raise AssertionError(command)
            self.assertNotIn(name, children, 'Display/producer launched twice')
            child = MagicMock(); child.kind = name; child.returncode = None
            child.poll.return_value = None
            children[name] = child; events.append(name)
            return child

        def ready(_):
            events.append('recorder_ready')
            if recorder_failure: raise ValueError('synthetic recorder failure before takeoff')
            return True

        with tempfile.TemporaryDirectory() as directory, ExitStack() as stack:
            recording = MagicMock(); recording.directory = Path(directory)
            recording.ready.side_effect = ready; recording.stop.return_value = True
            stack.enter_context(patch.object(sys, 'argv', ['easyplanner.py', *arguments]))
            stack.enter_context(patch.dict(sys.modules, node=control))
            stack.enter_context(patch.object(mission, 'open', return_value=io.StringIO(), create=True))
            stack.enter_context(patch.object(mission.fcntl, 'flock'))
            stack.enter_context(patch.object(mission.signal, 'signal'))
            stack.enter_context(patch.object(mission.rclpy, 'init'))
            stack.enter_context(patch.object(mission.rclpy, 'shutdown'))
            stack.enter_context(patch.object(mission.rclpy, 'ok', return_value=False))
            stack.enter_context(patch.object(mission, 'SingleThreadedExecutor'))
            stack.enter_context(patch.object(mission, 'EasyPlannerTask', return_value=task))
            stack.enter_context(patch.object(mission, 'FlightRecording', return_value=recording))
            stack.enter_context(patch.object(mission.subprocess, 'Popen', side_effect=popen))
            stack.enter_context(patch.object(mission, 'stop_child',
                side_effect=lambda p: stopped.append(p.kind) if p is not None else None))
            stack.enter_context(patch('ament_index_python.packages.get_package_share_directory',
                                     return_value=str(ROOT / 'src/engineering/easyplanner')))
            stack.enter_context(patch('object_search.search.ObjectSearch'))
            code = mission.main()
            self.assertFalse(task.execution_started)
            self.assertFalse(task.actions.called)
            self.assertCountEqual(stopped, children)
            recording.stop.assert_called_once()
        return code, events

    def test_all_flight_entries_open_windows_before_takeoff_is_enabled(self):
        modes = [[], ['--perception'], ['--object-target', 'box', '--search-object']]
        for mode in modes:
            with self.subTest(mode=mode):
                code, events = self.run_mission(['--obstacles', *mode])
                self.assertEqual(code, 0)
                self.assertLess(events.index('planner'), events.index('rviz'))
                for name in ('rgb', 'rviz'):
                    self.assertLess(events.index(name), events.index('enable_takeoff'))
                if mode:
                    self.assertLess(events.index('perception'), events.index('rgb'))
                    self.assertLess(events.index('rgb'), events.index('recorder_ready'))

    def test_explicit_headless_flags_are_preserved(self):
        for flag, expected in [('--no-rviz', []), ('--no-camera', ['rviz'])]:
            with self.subTest(flag=flag):
                code, events = self.run_mission(['--obstacles', flag])
                self.assertEqual(code, 0)
                self.assertEqual([name for name in events if name in ('rgb', 'rviz')], expected)

    def test_preflight_failure_closes_early_rgb_without_enabling_takeoff(self):
        code, events = self.run_mission(['--obstacles', '--object-target', 'box',
            '--search-object'], recorder_failure=True)
        self.assertEqual(code, 1)
        self.assertIn('rgb', events)
        self.assertNotIn('planner', events)
        self.assertNotIn('enable_takeoff', events)

    def test_research_entry_refuses_before_starting_ros_or_flight(self):
        for text in ('找纸箱',''):
            with self.subTest(text=text), \
                    patch.object(sys,'argv',['easyplanner.py','--vlm-task',text]), \
                    patch.object(mission.rclpy,'init') as init, \
                    patch.object(mission,'EasyPlannerTask') as task:
                with self.assertRaises(SystemExit) as exit:mission.main()
                self.assertEqual(exit.exception.code,2)
                init.assert_not_called();task.assert_not_called()


if __name__ == '__main__': unittest.main()
