"""Shared RViz and legacy display recovery; no ROS graph or hardware started."""
from pathlib import Path
import sys
import unittest

import numpy as np
import yaml
from geometry_msgs.msg import Point, PoseStamped
from ego_planner.msg import Bspline

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from map_replay import visual_sources, rgb_preview_command, spline_path, goal_marker, latest_recording


def line():
    m=Bspline();m.order=3;m.header.frame_id='odom';m.header.stamp.sec=99;m.start_time.sec=100
    m.knots=[float(i) for i in range(-3,7)]
    m.pos_pts=[Point(x=float(i),y=0.,z=.2) for i in range(6)]
    return m


class ReplayVisualizationTests(unittest.TestCase):
    def test_replay_opens_both_windows_before_waiting_for_data(self):
        import ast
        from types import SimpleNamespace
        import map_replay
        tree=ast.parse((ROOT/'map_replay.py').read_text())
        main=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='main')
        # Execute the actual startup block, replacing processes/ROS clients.
        # Stop at the first wait so no playback or hardware can be started.
        for block in (n.body for n in main.body if isinstance(n,ast.Try)):
            begin=next((i for i,n in enumerate(block) if isinstance(n,ast.Assign) and
                        any(isinstance(t,ast.Name) and t.id=='player' for t in n.targets)),None)
            if begin is not None:break
        else:self.fail('Replay startup block missing')
        end=next(i for i in range(begin,len(block)) if isinstance(block[i],ast.Expr) and
                 isinstance(block[i].value,ast.Call) and
                 isinstance(block[i].value.func,ast.Name) and block[i].value.func.id=='wait_until')
        events=[]
        context=dict(vars(map_replay),command=['ros2','bag','play'],rgb_command=['rgb-preview'],
            start=lambda name,command:events.append(name),
            node=SimpleNamespace(create_client=lambda *args:None),
            wait_until=lambda *args:events.append('wait'))
        exec(compile(ast.Module(body=block[begin:end+1],type_ignores=[]),'replay_startup','exec'),context)
        self.assertEqual(events,['player','map','rviz','rgb','wait'])

    def test_shared_3d_layout_has_no_camera_panel(self):
        d=yaml.safe_load((ROOT/'config/visualization.rviz').read_text())
        displays=d['Visualization Manager']['Displays']
        self.assertFalse(any(x['Class']=='rviz_default_plugins/Image' for x in displays))
        self.assertTrue(any(x['Topic']['Value']=='/object_search/target_marker' for x in displays if 'Topic' in x))
        self.assertFalse(any(x['Topic']['Value']=='/perception/target_markers' for x in displays if 'Topic' in x))
        planning=next(x for x in displays if x['Name']=='Planning')['Displays']
        self.assertEqual({x['Topic']['Value'] for x in planning},{'/goal_point','/planning/path','/planning/actual_path'})
        self.assertNotIn('QMainWindow State',d['Window Geometry'])
        self.assertTrue(d['Window Geometry']['Hide Left Dock'])
        self.assertTrue(d['Window Geometry']['Hide Right Dock'])
        self.assertEqual(d['Panels'],[])
        field=next(x for x in displays if x.get('Topic',{}).get('Value')=='/planning/workspace')
        self.assertTrue(field['Namespaces']['workspace'])
        self.assertFalse(field['Namespaces']['reference_fence'])
        goal=next(x for x in d['Visualization Manager']['Tools']
                  if x['Class']=='rviz_default_plugins/SetGoal')
        self.assertEqual(goal['Topic'],'/move_base_simple/goal')
        window=next(x for x in displays if x['Name']=='Local query window')
        self.assertFalse(window['Enabled']);self.assertFalse(window['Value'])
        view=d['Visualization Manager']['Views']['Current']
        self.assertEqual(view['Distance'],7.)
        self.assertEqual(view['Target Frame'],'base_link')
        self.assertEqual(d['Window Geometry']['Width'],978)
        self.assertEqual(d['Window Geometry']['Height'],1000)
        self.assertEqual(d['Window Geometry']['X'],78)
        self.assertEqual(d['Window Geometry']['Y'],35)
        body=next(x for x in displays if x['Name']=='Body pose (live)')
        self.assertEqual(body['Axes Length'],.375);self.assertEqual(body['Axes Radius'],.03)
        inflated=next(x for x in displays if x['Name']=='Inflated obstacles (XY)')
        self.assertEqual(inflated['Style'],'Boxes');self.assertEqual(inflated['Alpha'],1)
        self.assertEqual(inflated['Max Intensity'],.65)

    def test_recorded_annotation_and_path_take_precedence(self):
        counts={t:1 for t in ('/perception/image/compressed','/camera/camera/color/image_raw/compressed',
                              '/planning/path','/planning/trajectory','/planning/bspline',
                              '/goal_point','/move_base_simple/goal')}
        self.assertEqual(visual_sources(counts),dict(rgb='/perception/image/compressed',
                                                   path='/planning/path',goal='/goal_point'))

    def test_legacy_and_missing_data_are_explicit(self):
        self.assertEqual(visual_sources({'/planning/trajectory':50,'/move_base_simple/goal':2}),
                         dict(rgb=None,path='/planning/trajectory',goal='/move_base_simple/goal'))
        self.assertEqual(visual_sources({}),dict(rgb=None,path=None,goal=None))

    def test_rgb_window_uses_recorded_pixels_without_duplicate_boxes(self):
        self.assertIsNone(rgb_preview_command({}))
        annotated=rgb_preview_command({'/perception/image/compressed':10,'/perception/objects':10})
        self.assertIn('--no-detections',annotated)
        self.assertIn('--use-sim-time',annotated)
        self.assertEqual(annotated[0],'/usr/bin/python3')
        self.assertTrue(annotated[1].endswith('/platform/camera/preview.py'))
        self.assertEqual(annotated[annotated.index('--topic')+1],'/perception/image/compressed')
        raw={'/camera/camera/color/image_raw/compressed':30}
        self.assertIn('--no-detections',rgb_preview_command(raw))
        self.assertNotIn('--no-detections',rgb_preview_command(dict(raw,**{'/perception/objects':5})))

    def test_rgb_live_defaults_survive_replay_overrides(self):
        import importlib.util
        spec=importlib.util.spec_from_file_location('rgb_preview',ROOT.parents[1]/'platform/camera/preview.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        live=module.settings_from_args([])
        replay=module.settings_from_args(['--topic','/perception/image/compressed',
                                          '--use-sim-time','--no-detections'])
        self.assertEqual(live['topic'],'/camera/camera/color/image_raw/compressed')
        self.assertTrue(live['detections']['enabled'])
        self.assertFalse(live['detections'].get('use_sim_time',False))
        self.assertEqual(replay['topic'],'/perception/image/compressed')
        self.assertFalse(replay['detections']['enabled'])
        self.assertTrue(replay['detections']['use_sim_time'])
        self.assertEqual(replay['width'],live['width'])
        self.assertEqual(replay['height'],live['height'])
        self.assertEqual((live['x'],live['y']),(1064,35))
        self.assertEqual((replay['x'],replay['y']),(live['x'],live['y']))

    def test_legacy_spline_uses_native_interval_and_measurement_frame(self):
        path=spline_path(line());self.assertEqual(len(path.poses),61)
        self.assertEqual(path.header.frame_id,'odom');self.assertEqual(path.header.stamp.sec,99)
        self.assertEqual(path.poses[0].header.stamp.sec,100)
        self.assertEqual(path.poses[-1].header.stamp.sec,103)
        np.testing.assert_allclose([p.pose.position.x for p in path.poses],np.linspace(1.,4.,61))
        np.testing.assert_allclose([p.pose.position.z for p in path.poses],.2)

    def test_turn_is_a_stationary_display_not_an_invented_route(self):
        m=line();m.pos_pts=[Point(x=1.,y=2.,z=.2) for _ in m.pos_pts]
        p=spline_path(m,'TURN');self.assertEqual(len(p.poses),1)
        self.assertAlmostEqual(p.poses[0].pose.position.x,1.)

    def test_invalid_spline_is_not_rendered_as_a_valid_route(self):
        for change in ('knots','points'):
            m=line()
            if change=='knots':m.knots[4]=-4.
            else:m.pos_pts[2].x=float('nan')
            with self.assertRaises(ValueError):spline_path(m)

    def test_recorded_goal_becomes_only_a_display_marker(self):
        m=PoseStamped();m.header.frame_id='odom';m.header.stamp.sec=42;m.pose.position=Point(x=1.,y=2.,z=.2)
        display=goal_marker(m)
        self.assertEqual(display.header,m.header);self.assertEqual(display.pose.position,m.pose.position)
        self.assertEqual(display.type,display.SPHERE)


if __name__=='__main__':unittest.main()
