"""Geometry-aware approach admission and staging; no ROS nodes or flight IO."""
import copy
import math
from pathlib import Path
import sys
import time
import unittest
from types import SimpleNamespace as NS
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from object_search.approach import plan_approach,stop_margin,STOP_MARGIN,MAX_TRANSITS
from object_search.policy import TargetLock
from object_search.visibility import VisibilityMap,project_config
from object_search.node import ObjectApproach
from object_search.landing import CompletionLanding
from ego_planner.action import Navigate
from action_msgs.msg import GoalStatus
from test_approach_recovery import task,result


def scene(obstacle=True):
    m=VisibilityMap(project_config(Path(__file__).resolve().parents[4]));m.known[:]=True;m.stamp_ns=2_000_000_000
    if obstacle:
        for x in np.arange(2.,2.51,.1):
            for y in np.arange(.0,.71,.1):
                i=tuple(m.indices([x,y]));m.occupied[i]=True
                m.obstacle_low[i]=np.minimum(m.obstacle_low[i],[x,y]);m.obstacle_high[i]=np.maximum(m.obstacle_high[i],[x,y])
    return m


class ApproachRegionTests(unittest.TestCase):
    def test_visible_but_occluded_target_uses_checked_staging_not_bad_ring(self):
        m=scene();lock=TargetLock(1,1,'odom',(3.85,.07,-.18),1)
        plan=plan_approach(m,lock,(0.,0.,.2),.2,1.2)
        self.assertEqual(plan['kind'],'approach_transit');self.assertTrue(plan['poses'])
        for p in plan['poses']:
            self.assertGreaterEqual(stop_margin(m,[p[:2]])[0],STOP_MARGIN-1e-9)
            self.assertTrue(m.known[tuple(m.indices(p[:2]))]);self.assertEqual(p[2],.2)
            self.assertGreaterEqual(math.dist(p[:2],(0.,0.)),.6)
            self.assertLessEqual(max(abs(p[0]),abs(p[1])),2.+1e-9)
        self.assertTrue(all(p[1]>1. for p in plan['poses']))

    def test_unobstructed_far_goals_keep_original_behavior(self):
        m=scene(False);lock=TargetLock(1,1,'odom',(3.75,.14,-.18),1)
        m.known[:]=False # far-goal route is not claimed observed
        plan=plan_approach(m,lock,(0.,0.,.2),.2,1.2)
        self.assertEqual(plan['kind'],'approach');self.assertTrue(plan['poses'])
        self.assertGreater(plan['poses'][0][0],2.)

    def test_observed_occluder_rejects_stop_even_outside_live_window(self):
        m=scene();lock=TargetLock(1,1,'odom',(3.85,.07,-.18),1)
        plan=plan_approach(m,lock,(0.,0.,.2),.2,1.2)
        self.assertNotIn((2.65,.07,.2,0.),plan['poses'])
        self.assertGreater(plan['screened'],0)
        for p in plan['poses']:self.assertTrue(m.segment_clear(p[:2],p[:2]))

    def test_native_reachable_cannot_override_retained_obstacle_evidence(self):
        n=task();n.approach_map=scene();p=(2.65,.1,.2,0.)
        n.poses=[p];n.query_started=time.monotonic();n.query_future=NS(done=lambda:True)
        n.query_result=lambda:NS(ready=True,evaluated=[True],reachable=[True],outside_local_window=[False],estimated_time_s=[2.],endpoint_clearance_cost=[0.])
        n.evaluation={};n.approach_remaining=n.approach_far=[]
        n.send=lambda *a:self.fail('retained occupied stop cannot be submitted')
        n.poll_approach();self.assertEqual(n.stage,'BLOCKED')

    def test_far_classification_cannot_override_retained_obstacle_evidence(self):
        n=task();n.approach_map=scene();p=(2.65,.1,.2,0.)
        n.poses=[p];n.query_started=time.monotonic();n.query_future=NS(done=lambda:True)
        n.query_result=lambda:NS(ready=True,evaluated=[True],reachable=[False],outside_local_window=[True],estimated_time_s=[math.inf],endpoint_clearance_cost=[math.inf])
        n.evaluation={};n.approach_remaining=n.approach_far=[]
        n.send=lambda *a:self.fail('FAR does not erase known obstruction')
        n.poll_approach();self.assertEqual(n.stage,'BLOCKED')

    def test_staging_arrival_does_not_land_or_count_as_final_arrival(self):
        n=task();n.goal_kind='approach_transit';p=n.pose
        n.navigation_result(result(Navigate.Result.REACHED,GoalStatus.STATUS_SUCCEEDED))
        self.assertEqual(n.stage,'RESELECT_APPROACH');self.assertEqual(n.approach_transits,[p])
        self.assertEqual(n.landing_reason,'')
        self.assertIsNone(CompletionLanding().decide(10.,owned=True,manual=False,outcome=n.stage,
            landing_reason=n.landing_reason,settled=True,at_goal=True))

    def test_staging_progress_ranking_not_replaced_by_cheapest_short_move(self):
        n=task();n.approach_map=scene(False);n.approach_kind='approach_transit'
        first=(1.6,1.9,.2,0.);short=(.8,1.5,.2,0.);n.poses=[first,short]
        n.query_started=time.monotonic();n.query_future=NS(done=lambda:True)
        n.query_result=lambda:NS(ready=True,evaluated=[True,True],reachable=[True,True],outside_local_window=[False,False],estimated_time_s=[15.,8.],endpoint_clearance_cost=[0.,0.])
        n.evaluation={};n.approach_remaining=n.approach_far=[];sent=[];n.send=lambda p,k:sent.append((p,k))
        n.poll_approach();self.assertEqual(sent,[(first,'approach_transit')])

    def test_staging_cannot_use_native_unchecked_far_fallback(self):
        n=task();n.approach_kind='approach_transit';n.approach_map=scene(False)
        n.poses=[(3.,2.,.2,0.)];n.query_started=time.monotonic();n.query_future=NS(done=lambda:True)
        n.query_result=lambda:NS(ready=True,evaluated=[True],reachable=[False],outside_local_window=[True],estimated_time_s=[math.inf],endpoint_clearance_cost=[math.inf])
        n.evaluation={};n.approach_remaining=n.approach_far=[];n.send=lambda *a:self.fail('staging must be locally checked')
        n.poll_approach();self.assertEqual(n.stage,'BLOCKED')

    def test_map_and_exploration_knowledge_are_not_modified(self):
        m=scene();before=copy.deepcopy(m);lock=TargetLock(1,1,'odom',(3.85,.07,-.18),1)
        plan_approach(m,lock,(0.,0.,.2),.2,1.2)
        for k in ['known','occupied','obstacle_low','obstacle_high','exposure']:np.testing.assert_array_equal(getattr(m,k),getattr(before,k))
        self.assertEqual(m.stamp_ns,before.stamp_ns)

    def test_staging_is_bounded_and_completed_stations_not_repeated(self):
        m=scene();lock=TargetLock(1,1,'odom',(3.85,.07,-.18),1)
        p=plan_approach(m,lock,(0.,0.,.2),.2,1.2,transits=[(1.,1.,.2,0.)]*MAX_TRANSITS)
        self.assertEqual(p['poses'],[])
        p=plan_approach(m,lock,(0.,0.,.2),.2,1.2,transits=[(1.6,1.9,.2,0.)])
        self.assertTrue(all(math.dist(q[:2],(1.6,1.9))>.45 for q in p['poses']))

    def test_parking_reserve_does_not_expand_route_passage_mask(self):
        m=scene();p=(1.35,.3)
        self.assertTrue(m.segment_clear(p,p));self.assertLess(stop_margin(m,[p])[0],STOP_MARGIN)
        self.assertEqual(m.settings['inflation'],.6)

    def test_worker_result_cannot_dispatch_after_manual_or_permission_loss(self):
        for manual in (False,True):
            n=task();n.stage='PLAN_APPROACH';n.approach_future=NS(done=lambda:True,result=lambda:dict(kind='approach',poses=[n.pose],detail='ready'))
            n.query_poses=lambda *a:self.fail('obsolete asynchronous plan cannot submit')
            if manual:n.manual(NS())
            else:n.permission_ok=lambda:False
            n.advance()

if __name__=='__main__':unittest.main()
