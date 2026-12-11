"""Search policy and task admission regression; never creates a flight node."""
import copy
import math
from pathlib import Path
import sys
import time
import unittest
from types import SimpleNamespace as NS

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from object_search.frontiers import FrontierRegions, MeasuredRoutes
from object_search.search_policy import ViewMemory
from object_search.policy import TargetLock, approach_poses
from object_search.node import ObjectApproach
from object_search.landing import CompletionLanding
from object_search.geometry_input import SearchGeometry
from ego_planner.action import Navigate
from action_msgs.msg import GoalStatus
from object_search.visibility import project_config, VisibilityMap
from object_search.search import ObjectSearch, compute_view_candidates, select_search_pose

ROOT=Path(__file__).resolve().parents[4]


def memory():
    m=ViewMemory(project_config(ROOT));g=m.map
    g.intrinsics(848,480,[607.,0.,424.,0.,606.,240.,0.,0.,1.])
    g.known[:]=True
    g.exposure.ravel()[g.centers[:,0]<1.]=3
    return m


def task():
    # Exercise actual task methods with typed messages but no Node, DDS,
    # aircraft, timer, arming or MAVROS publisher.
    node=ObjectSearch.__new__(ObjectSearch)
    node.memory=NS(station_margin=.15)
    node.approach_incomplete=False;node.search_incomplete=False
    node.approach_retries=0;node.approach_failed_stops=[];node.approach_retry_reason=''
    node.approach_kind='approach';node.approach_transits=[];node.approach_plan=None
    node.approach_started_at=None
    node.approach_map=VisibilityMap(project_config(Path(__file__).resolve().parents[4]))
    node.search_evaluations=[];node.evaluation=None
    node.transition=lambda stage,detail:setattr(node,'stage',stage)
    node.get_clock=lambda:NS(now=lambda:NS(nanoseconds=2_000_000_000,to_msg=lambda:__import__('builtin_interfaces.msg',fromlist=['Time']).Time(sec=2)))
    return node


class PolicyTests(unittest.TestCase):
    def test_regions_and_principal_axis_split(self):
        m=memory();g=m.map;g.known[g.centers[:,0].reshape(g.shape)>2.]=False
        f=FrontierRegions();regions=f.extract(g,include_visual=False)
        self.assertTrue(any(r.kind=='geometry'for r in regions))
        self.assertFalse(any(r.kind=='visual'for r in regions))
        for region in regions:
            self.assertLessEqual(np.linalg.norm(region.cells-region.center,axis=1).max(),.65+1e-9)
            self.assertGreaterEqual(len(region.cells),3)
            self.assertFalse(g.occupied[tuple(g.indices(region.cells).T)].any())

    def test_measured_routes_cannot_cross_unmeasured_gap(self):
        m=memory();g=m.map
        g.known[:]=False;g.known.ravel()[(g.centers[:,0]<1.)|(g.centers[:,0]>2.)]=True
        routes=MeasuredRoutes(g,(0.,0.,.2))
        self.assertIsNone(routes.route((3.,1.)))
        self.assertIsNotNone(routes.route((.6,.5)))
        path=routes.route((.6,.5))
        self.assertIs(path,routes.route((.6,.5)))
        self.assertTrue(all(routes.clear(a,b) for a,b in zip(path,path[1:])))

    def test_soft_clearance_does_not_become_a_second_wall(self):
        m=memory();g=m.map;cell=tuple(g.indices([2.,1.]))
        g.occupied[cell]=True;g.obstacle_low[cell]=[2.,1.];g.obstacle_high[cell]=[2.,1.]
        close=(1.39,1.);far=(1.1,1.)
        self.assertTrue(g.segment_clear(close,close))
        self.assertGreater(g.endpoint_cost([close])[0],0.)
        self.assertEqual(g.endpoint_cost([far])[0],0.)

    def test_observation_station_margin_does_not_expand_passage_mask(self):
        m=memory();g=m.map;cell=tuple(g.indices([2.,1.]))
        g.occupied[cell]=True;g.obstacle_low[cell]=[2.,1.];g.obstacle_high[cell]=[2.,1.]
        close=(1.39,1.);wide=(1.1,1.)
        self.assertTrue(g.segment_clear(close,close))
        self.assertLess(m.station_clearance([close])[0],m.station_margin)
        self.assertGreaterEqual(m.station_clearance([wide])[0],m.station_margin)
        self.assertEqual(m._backup_look((*close,.2),0.,10.),[])

    def test_stations_keep_reserve_from_obstacles_and_reference_fence(self):
        m=memory();g=m.map;g.known[g.centers[:,0].reshape(g.shape)>2.]=False
        poses=m.candidates((0.,0.,.2),0.,10.)
        self.assertTrue(poses)
        for p in poses:
            self.assertGreaterEqual(m.station_clearance([p[:2]])[0],m.station_margin-1e-9)

    def test_previous_station_does_not_produce_tiny_relocation(self):
        m=memory();g=m.map;g.known[g.centers[:,0].reshape(g.shape)>2.]=False
        p=m.candidates((0.,0.,.2),0.,10.)[0];m.arrived(p)
        poses=m.candidates(p[:3],p[3],12.)
        self.assertTrue(poses)
        for q in poses:
            if m.predictions[q]['mode']=='frontier':
                self.assertGreaterEqual(math.dist(q[:2],p[:2]),.45-1e-9)

    def test_candidates_keep_real_memory_and_height(self):
        m=memory();g=m.map
        before={k:getattr(g,k).copy()for k in ['known','occupied','exposure','obstacle_low','obstacle_high']}
        settings=copy.deepcopy(g.settings)
        poses=m.candidates((0.,0.,.2),0.,10.)
        self.assertTrue(poses);self.assertLessEqual(len(poses),27)
        for k,v in before.items():np.testing.assert_array_equal(v,getattr(g,k))
        self.assertEqual(settings,g.settings)
        for p in poses:
            self.assertEqual(p[2],.2)
            self.assertTrue(g.segment_clear(p[:2],p[:2]))
            self.assertTrue(np.all(np.asarray(p[:2])>=g.low+g.settings['inset']))
            self.assertTrue(np.all(np.asarray(p[:2])<=g.high-g.settings['inset']))
        keys=[m.key(p) for p in poses];self.assertEqual(len(keys),len(set(keys)))

    def test_frontier_selection_ignores_image_hints_and_camera_coverage(self):
        m=memory();g=m.map;g.known[g.centers[:,0].reshape(g.shape)>2.]=False
        g.visible=lambda *a,**kw:self.fail('frontier selection must not predict camera views')
        g.gain=lambda *a,**kw:self.fail('frontier selection must not score camera gain')
        first=m.candidates((0.,0.,.2),0.,10.)
        g.exposure[:]=1000
        second=m.candidates((0.,0.,.2),0.,10.,hint_yaw=math.pi/2)
        self.assertEqual(first,second)
        self.assertTrue(all(m.predictions[p]['mode']=='frontier'for p in first))

    def test_arrival_does_not_erase_unresolved_frontier(self):
        m=memory();g=m.map;g.known[g.centers[:,0].reshape(g.shape)>2.]=False
        p=m.candidates((0.,0.,.2),0.,10.)[0]
        info=m.predictions[p];key=info['frontier_key'];ids=info['frontier_indices']
        self.assertTrue((~g.known).ravel()[ids].all())
        m.arrived(p);g.stamp_ns=12_000_000_000
        next_poses=m.candidates(p[:3],p[3],12.)
        self.assertTrue(any(m.predictions[q].get('frontier_key')==key for q in next_poses))
        self.assertNotIn(m.key(p),[m.key(q)for q in next_poses])
        self.assertTrue((~g.known).ravel()[ids].all())

    def test_edge_strip_is_not_a_moving_exploration_goal(self):
        m=memory();g=m.map
        g.known[g.centers[:,0].reshape(g.shape)<-.5]=False
        self.assertTrue(m.frontiers.extract(g,include_visual=False))
        self.assertEqual(m.frontiers.extract(g,include_visual=False,navigable_only=True),[])
        poses=m.candidates((0.,0.,.2),0.,10.)
        self.assertTrue(poses)
        for p in poses:
            self.assertEqual(p[:3],(0.,0.,.2));self.assertEqual(m.predictions[p]['mode'],'look')

    def test_moving_frontiers_remain_inside_reference_range(self):
        m=memory();g=m.map;g.known[g.centers[:,0].reshape(g.shape)>2.]=False
        regions=m.frontiers.extract(g,include_visual=False,navigable_only=True)
        self.assertTrue(regions)
        for r in regions:
            self.assertTrue(np.all(r.cells>=g.low+g.settings['inset']))
            self.assertTrue(np.all(r.cells<=g.high-g.settings['inset']))

    def test_existing_endpoint_soft_margin_selects_same_frontier_station(self):
        m=memory();a=(1.,1.,.2,0.);b=(1.,2.,.2,0.)
        m.predictions={a:dict(mode='frontier',frontier_rank=0),b:dict(mode='frontier',frontier_rank=0)}
        self.assertEqual(m.select([a,b],True,[True,True],[1.,1.5],10.,endpoint_clearance=[.8,0.]),b)
        self.assertEqual(m.select([a],True,[True],[1.],10.,endpoint_clearance=[.8]),a)

    def test_geometry_dwell_does_not_wait_for_detection(self):
        m=memory();m.map.stamp_ns=1_900_000_000
        self.assertTrue(m.observed(1_000_000_000,2_000_000_000))
        self.assertEqual(len(m.recent),0)
        m.map.stamp_ns=900_000_000
        self.assertFalse(m.observed(1_000_000_000,2_000_000_000))

    def test_admitted_clock_lead_does_not_pause_fresh_geometry(self):
        geo=SearchGeometry.__new__(SearchGeometry)
        geo.node=NS(get_clock=lambda:NS(now=lambda:NS(nanoseconds=2_000_000_000)))
        geo.body=(0.,0.,.2);geo.model=NS(stamp_ns=2_025_000_000)
        self.assertTrue(geo.fresh())
        m=memory();m.map.stamp_ns=geo.model.stamp_ns
        self.assertTrue(m.observed(1_000_000_000,2_000_000_000))
        geo.model.stamp_ns=2_051_000_000;self.assertFalse(geo.fresh())
        geo.model.stamp_ns=1_499_000_000;self.assertFalse(geo.fresh())

    def test_far_classification_and_denial(self):
        m=memory();p=(3.,3.,.2,0.)
        m.predictions[p]=dict(mode='frontier',frontier_rank=0,estimated_time_s=20.,coarse_endpoint_clearance_cost=.1)
        response=NS(ready=True,reachable=[False],estimated_time_s=[math.inf],endpoint_clearance_cost=[math.inf],outside_local_window=[False],evaluated=[True])
        self.assertIsNone(select_search_pose(m,[p],response,10.))
        response.outside_local_window=[True];response.evaluated=[False]
        self.assertIsNone(select_search_pose(m,[p],response,10.))
        response.evaluated=[True]
        self.assertEqual(select_search_pose(m,[p],response,10.),p)
        response.ready=False
        self.assertIsNone(select_search_pose(m,[p],response,10.))
        response.ready=True;m.predictions[p]['mode']='look'
        self.assertIsNone(select_search_pose(m,[p],response,10.))

    def test_rejected_view_cools_down_and_observation_identity(self):
        m=memory();anchor=(0.,0.,.2);p=m.candidates(anchor,0.,10.)[0]
        m.blocked(anchor,p,10.)
        self.assertNotIn(m.key(p),[m.key(q)for q in m.candidates(anchor,0.,11.)])
        self.assertIn(m.key(p),[m.key(q)for q in m.candidates(anchor,0.,41.)])
        self.assertTrue(m.observe(100,(*anchor,0.)))
        self.assertFalse(m.observe(100,(*anchor,0.)))
        self.assertEqual(len(m.recent),1)

    def test_legacy_injected_memory_signature(self):
        class Legacy:
            def select(self,poses,ready,reachable,times,now,hint,clearance):return poses[0]
        p=(1.,1.,.2,0.)
        response=NS(ready=True,reachable=[True],estimated_time_s=[1.],endpoint_clearance_cost=[0.])
        self.assertEqual(select_search_pose(Legacy(),[p],response,0.),p)


class TaskTests(unittest.TestCase):
    def test_observation_and_approach_stops_keep_reserve_on_query_retries(self):
        n=task();n.memory=memory();n.frame='odom';n.epoch=1
        requests=[];n.query=NS(call_async=lambda r:requests.append(r)or NS())
        n.query_poses([(1.,1.,.2,0.)],'QUERY_SEARCH')
        n.submit_query([0])
        self.assertEqual([r.stop_clearance_m for r in requests],[.15,.15])
        n.query_poses([(1.,1.,.2,0.)],'QUERYING')
        self.assertEqual(requests[-1].stop_clearance_m,.15)
        self.assertEqual(ObjectApproach.stop_clearance(n,'approach'),.15)

    def test_internal_search_error_preserves_automatic_landing(self):
        import json
        n=task();n.stage='QUERYING';n.detail='';n.after_stop=None;n.cancel_reason='';n.landing_reason=''
        n.send_future=n.goal_handle=n.cancel_future=None
        n.transition=lambda s,d:(setattr(n,'stage',s),setattr(n,'detail',d))
        n.advance=lambda:(_ for _ in ()).throw(RuntimeError('query failure'))
        messages=[];n.publisher=NS(publish=lambda m:messages.append(json.loads(m.data)))
        n.target_publisher=NS(publish=lambda m:None);n.target_marker=lambda:None
        n.epoch=1;n.lock=n.pose=None;n.category='box';n.pending_kind='approach'
        n.last_goal_id=n.feedback=n.approach_dispatch=n.evaluation=None;n.standoff=1.2
        n.approach_evaluations=[];n.extra_state=lambda:{}
        n.tick();self.assertEqual(n.stage,'FAILED');self.assertIn('query failure',n.landing_reason)
        self.assertEqual(messages[-1]['stage'],'FAILED')
        self.assertIsNotNone(CompletionLanding().decide(0.,owned=True,manual=False,
            outcome=n.stage,landing_reason=n.landing_reason,settled=False,at_goal=False))

    def test_internal_approach_error_remains_failure_after_checked_cancel(self):
        for code,status in ((Navigate.Result.CANCELED,GoalStatus.STATUS_CANCELED),
                            (Navigate.Result.REACHED,GoalStatus.STATUS_SUCCEEDED)):
            n=ObjectApproach.__new__(ObjectApproach)
            n.stage='QUERYING';n.landing_reason='';n.cancel_reason='';n.send_future=n.cancel_future=None
            n.goal_kind='approach'
            n.TERMINAL=ObjectApproach.TERMINAL;n.transition=lambda s,d:setattr(n,'stage',s)
            calls=[];n.goal_handle=NS(cancel_goal_async=lambda:calls.append('cancel') or NS())
            n.task_error('internal failure');self.assertEqual(calls,['cancel']);self.assertEqual(n.stage,'CANCELING')
            n.navigation_result(NS(status=status,result=NS(code=code,detail='finished')))
            self.assertEqual(n.stage,'FAILED');self.assertEqual(n.landing_reason,'internal failure')

    def test_operator_cancel_does_not_become_internal_error_land(self):
        n=task();n.stage='QUERYING';n.after_stop=None;n.landing_reason='';n.cancel_reason=''
        n.send_future=n.goal_handle=n.cancel_future=None
        n.cancel('用户取消');n.poll_cancel();self.assertEqual(n.stage,'CANCELED')
        self.assertIsNone(CompletionLanding().decide(0.,owned=True,manual=False,
            outcome=n.stage,landing_reason=n.landing_reason,settled=True,at_goal=False))

    def test_approach_is_near_side_region_and_never_selects_too_close_current_pose(self):
        lock=TargetLock(1,1,'odom',(4.,3.,0.),1)
        close=(3.5,3.,.2)
        poses=approach_poses(lock,close,.2)
        self.assertEqual(len(poses),39)
        self.assertNotIn((*close,0.),poses)
        for p in poses:
            self.assertGreaterEqual(math.dist(p[:2],lock.point_m[:2]),1.2-1e-9)
            self.assertLessEqual(math.dist(p[:2],lock.point_m[:2]),1.6+1e-9)
            self.assertEqual(p[2],.2)
            self.assertLessEqual(p[0],4.+1e-9)

    def test_approach_checks_later_batches_before_using_unchecked_far_route(self):
        n=task();n.body=(0.,0.,.2);n.query_started=time.monotonic();n.evaluation={}
        n.poses=[(3.,3.,.2,0.)];n.approach_evaluations=[];n.approach_far=[]
        n.approach_remaining=[(2.,2.,.2,0.)];n.query_future=NS(done=lambda:True)
        n.query_result=lambda:NS(ready=True,reachable=[False],estimated_time_s=[math.inf],
            endpoint_clearance_cost=[math.inf],outside_local_window=[True],evaluated=[True])
        calls=[];n.query_poses=lambda p,s:calls.append((p,s))
        n.send=lambda *a:self.fail('must first check remaining local alternatives')
        n.poll_approach();self.assertEqual(calls,[([(2.,2.,.2,0.)],'QUERYING')])

    def test_actual_partial_query_continues_later_approach_batch(self):
        from ego_planner.srv import EvaluateGoals
        n=task();n.query_started=time.monotonic()-.66;n.poses=[(2.,2.,.2,0.)]
        n.query_indices=[0];n.query_attempts=[1]
        n.query_accumulated=NS(ready=True,detail='',evaluated=[False],reachable=[False],
            outside_local_window=[False],path_length_m=[math.inf],estimated_time_s=[math.inf],
            endpoint_clearance_cost=[math.inf])
        r=EvaluateGoals.Response();r.ready=True;r.evaluated=[False];r.reachable=[False]
        r.outside_local_window=[False];r.path_length_m=r.estimated_time_s=r.endpoint_clearance_cost=[math.inf]
        n.query_future=NS(done=lambda:True,result=lambda:r)
        n.evaluation={};n.approach_evaluations=[];n.approach_far=[]
        n.approach_remaining=[(1.,1.,.2,0.)]
        calls=[];n.query_poses=lambda p,s:calls.append((p,s))
        n.approach_unavailable=lambda d:self.fail('uncomputed is not denial of the entire approach region')
        n.poll_approach()
        self.assertEqual(calls,[([(1.,1.,.2,0.)],'QUERYING')]);self.assertTrue(n.approach_incomplete)

    def test_last_approach_batch_reports_uncomputed_not_no_route(self):
        n=task();n.query_started=time.monotonic();n.poses=[(2.,2.,.2,0.)]
        n.query_future=NS(done=lambda:True);n.query_result=lambda:NS(ready=True,evaluated=[True],
            reachable=[False],outside_local_window=[False],estimated_time_s=[math.inf],endpoint_clearance_cost=[math.inf])
        n.evaluation={};n.approach_evaluations=[];n.approach_far=[];n.approach_remaining=[]
        n.approach_incomplete=True;notes=[];n.approach_unavailable=notes.append
        n.poll_approach();self.assertIn('未完成计算',notes[0])

    def test_detector_restart_without_target_does_not_cancel_exploration(self):
        n=task();n.epoch=1;n.stage='NAVIGATING';n.lock=None;n.producer_epoch=7
        n.cancel=lambda *a:self.fail('detector restart cannot cancel geometric exploration')
        n.targets(NS(data='{"tracking_epoch_ns":8,"frame_id":"odom","tracks":[]}'))
        self.assertEqual(n.producer_epoch,8);self.assertEqual(n.stage,'NAVIGATING')

    def test_actual_goal_message_keeps_epoch_height_and_terminal_view(self):
        n=task();p=(3.,2.,.2,1.)
        n.frame='odom';n.epoch=123;n.generation=2;n.poses=[p]
        n.query_accumulated=NS(outside_local_window=[True]);n.decision_ready_ns=None
        goals=[];n.navigate=NS(send_goal_async=lambda goal,**kw:goals.append(goal) or NS())
        n.send(p,'search')
        self.assertEqual(n.search_dispatch,'native_far_goal')
        self.assertEqual(n.stage,'SUBMITTING');self.assertEqual(len(goals),1)
        g=goals[0];self.assertEqual(g.header.frame_id,'odom')
        self.assertEqual(g.execution_epoch.nanosec,123)
        self.assertEqual(g.target.z,.2);self.assertTrue(g.use_yaw);self.assertEqual(g.yaw,1.)
        self.assertEqual(g.stop_clearance_m,.15)

    def test_snapshot_result_does_not_overwrite_new_measurements(self):
        n=task();n.memory=memory();parent=n.memory
        snapshot=copy.deepcopy(parent)
        result=compute_view_candidates(snapshot,(0.,0.,.2),0.,10.,None,False)
        parent.map.exposure[:]=9;parent.arrivals.append((9,9,1));parent.looked.add((9,9,1))
        n.candidate_future=NS(done=lambda:True,result=lambda:result)
        calls=[];n.query_poses=lambda poses,stage:calls.append((poses,stage))
        n.poll_candidates()
        self.assertTrue(calls);self.assertTrue((parent.map.exposure==9).all())
        self.assertIn((9,9,1),parent.arrivals);self.assertIn((9,9,1),parent.looked)

    def test_partial_search_batch_continues_and_does_not_blacklist_uncomputed(self):
        n=task();p=(3.,3.,.2,0.);later=(1.,1.,.2,0.);n.memory=memory()
        n.permission_ok=lambda:True;n.poll_navigation=lambda:None;n.ready=lambda:True;n.preflight_ready=lambda:True
        n.started=time.monotonic();n.stage='QUERY_SEARCH';n.manual_requested=False
        n.planner_phase='READY';n.planner_received=time.monotonic();n.lock=None;n.snapshot=None
        n.budget=180.;n.search_goals=0;n.max_goals=24;n.query_started=time.monotonic()
        n.query_source=(0.,0.,.2);n.search_local_only=False;n.remaining_candidates=[later];n.poses=[p]
        n.query_future=NS(done=lambda:True);n.query_result=lambda:NS(ready=True,evaluated=[False],
            reachable=[False],outside_local_window=[False],estimated_time_s=[math.inf],endpoint_clearance_cost=[math.inf])
        calls=[];n.query_poses=lambda p,s:calls.append((p,s))
        n.advance();self.assertEqual(calls,[([later],'QUERY_SEARCH')]);self.assertTrue(n.search_incomplete)
        self.assertEqual(n.memory.failed,{})

    def test_manual_rejection_never_restarts_auto_search(self):
        n=task();n.manual_requested=True
        n.request_candidates=lambda *a,**kw:self.fail('manual must not restart search')
        n.submission_rejected();self.assertEqual(n.stage,'MANUAL')

    def test_rejected_approach_cancels_incumbent_search_instead_of_leaving_it_running(self):
        n=task();n.stage='SUBMITTING';n.manual_requested=False;n.after_stop=None
        n.lock=NS();n.approach_started=True;n.cancel_reason='';n.cancel_future=None;n.landing_reason=''
        calls=[];n.goal_handle=NS(cancel_goal_async=lambda:calls.append('checked_cancel')or NS())
        n.submission_rejected()
        self.assertEqual(calls,['checked_cancel']);self.assertEqual(n.stage,'CANCELING')
        self.assertTrue(n.landing_reason)
        n.navigation_result(NS(status=GoalStatus.STATUS_CANCELED,
            result=NS(code=Navigate.Result.CANCELED,detail='checked stop')))
        self.assertEqual(n.stage,'BLOCKED')

    def test_rejected_far_goal_checks_local_views_once(self):
        n=task();n.manual_requested=False;n.after_stop=None;n.lock=None;n.goal_handle=None
        n.search_dispatch='native_far_goal';n.search_local_only=False
        n.query_source=(0.,0.,.2);n.pose=(3.,3.,.2,0.);n.memory=memory()
        calls=[];n.request_candidates=lambda *a,**kw:calls.append(kw)
        n.submission_rejected();self.assertEqual(calls,[dict(local_only=True)])
        n.search_local_only=True;n.submission_rejected();self.assertEqual(n.stage,'EXHAUSTED')

    def test_missing_detection_does_not_interrupt_exploration(self):
        n=task();n.permission_ok=lambda:True;n.poll_navigation=lambda:None;n.ready=lambda:True
        n.started=time.monotonic();n.stage='NAVIGATING';n.manual_requested=False
        n.planner_phase='MOVE';n.planner_received=time.monotonic();n.vision_received=0.
        n.lock=None;n.snapshot=None;n.budget=180.;n.search_goals=1;n.max_goals=24
        n.goal_handle=NS();n.preflight_ready=lambda:True
        n.stop_search=lambda *a,**kw:self.fail('detection must not interrupt geometric navigation')
        n.advance();self.assertEqual(n.stage,'NAVIGATING')

    def test_all_region_queries_denied_only_retry_local_once(self):
        for local_only in (False,True):
            n=task();p=(3.,3.,.2,0.);n.memory=memory()
            n.memory.predictions[p]=dict(mode='frontier',frontier_rank=0,estimated_time_s=20.,coarse_endpoint_clearance_cost=0.)
            n.permission_ok=lambda:True;n.poll_navigation=lambda:None;n.ready=lambda:True;n.preflight_ready=lambda:True
            n.started=time.monotonic();n.stage='QUERY_SEARCH';n.manual_requested=False
            n.planner_phase='READY';n.planner_received=n.vision_received=time.monotonic()
            n.lock=None;n.snapshot=None;n.budget=180.;n.search_goals=0;n.max_goals=24
            n.query_started=time.monotonic();n.query_source=(0.,0.,.2)
            n.search_local_only=local_only;n.remaining_candidates=[];n.poses=[p]
            response=NS(ready=True,reachable=[False],estimated_time_s=[math.inf],endpoint_clearance_cost=[math.inf],outside_local_window=[False],evaluated=[True])
            n.query_future=NS(done=lambda:True);n.query_result=lambda:response
            calls=[];n.request_candidates=lambda *a,**kw:calls.append(kw)
            n.send=lambda *a,**kw:self.fail('denied candidate must not be submitted')
            n.advance()
            if local_only:self.assertEqual(n.stage,'EXHAUSTED');self.assertFalse(calls)
            else:self.assertEqual(calls,[dict(local_only=True)])

    def test_target_confirmation_preempts_search_selection(self):
        n=task();n.permission_ok=lambda:True;n.poll_navigation=lambda:None;n.ready=lambda:True
        n.started=time.monotonic();n.stage='SELECTING';n.manual_requested=False
        n.planner_phase='READY';n.planner_received=time.monotonic()
        n.lock=None;n.approach_started=False;n.send_future=None
        n.frame='odom';n.category='box';n.body=(0.,0.,.2)
        n.snapshot=dict(frame_id='odom',tracking_epoch_ns=1,stamp_ns=2_000_000_000,tracks=[dict(
            category='box',source='lidar',object_confirmed=True,position_confirmed=True,
            position_usable=True,last_scan_ns=2_000_000_000,point_m=[2.,2.,.04],track_id=1)])
        n.field_scope_required=False;calls=[]
        n.begin_approach=lambda lock:calls.append(lock)
        n.poll_candidates=lambda:self.fail('confirmed target must not submit another search view')
        n.advance();self.assertEqual(len(calls),1);self.assertTrue(n.approach_started)


if __name__=='__main__':unittest.main()
