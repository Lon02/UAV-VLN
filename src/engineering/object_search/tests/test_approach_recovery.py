"""Actual task callbacks without ROS nodes, publishers, MAVROS or flight IO."""
import math
from pathlib import Path
import sys
import time
import unittest
from types import SimpleNamespace as NS

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from action_msgs.msg import GoalStatus
from ego_planner.action import Navigate
from object_search.node import ObjectApproach
from object_search.search import ObjectSearch
from object_search.policy import TargetLock, approach_poses
from object_search.landing import CompletionLanding
from object_search.visibility import VisibilityMap,project_config
from object_search.approach import plan_approach


def task(cls=ObjectSearch):
    n=cls.__new__(cls)
    n.get_logger=lambda:NS(info=lambda _:None)
    n.stage='NAVIGATING';n.detail='';n.goal_kind=n.pending_kind='approach'
    n.lock=TargetLock(1,1,'odom',(3.902263,-.047872,-.148203),1)
    n.pose=(2.841312,.512826,.204378,-.486176)
    n.body=(1.003065,1.735688,.205372);n.height=.204378;n.standoff=1.2
    n.approach_retries=0;n.approach_failed_stops=[];n.approach_retry_reason=''
    n.approach_evaluations=[];n.approach_incomplete=False
    n.approach_kind='approach';n.approach_transits=[];n.approach_plan=None
    n.approach_started_at=None
    n.approach_map=VisibilityMap(project_config(Path(__file__).resolve().parents[4]))
    n.approach_map.known[:]=True;n.approach_map.stamp_ns=2_000_000_000
    n.get_clock=lambda:NS(now=lambda:NS(nanoseconds=2_000_000_000))
    n.policy_worker=NS(submit=lambda f,*args:NS(done=lambda:True,result=lambda:f(*args)))
    n.manual_requested=False;n.landing_reason=n.cancel_reason='';n.after_stop=None
    n.goal_handle=n.send_future=n.result_future=n.cancel_future=None
    n.approach_started=True;n.started=time.monotonic()
    n.planner_phase='BLOCKED';n.planner_received=time.monotonic()
    n.query_started=time.monotonic();n.query_future=NS(done=lambda:False)
    n.permission_ok=lambda:True;n.poll_navigation=lambda:None;n.ready=lambda:True
    return n


def result(code=Navigate.Result.BLOCKED,status=GoalStatus.STATUS_ABORTED):
    return NS(status=status,result=NS(code=code,detail='Observed final goal intersects an obstacle; checked stop and wait for a new goal'))


class RecoveryTests(unittest.TestCase):
    def test_blocked_result_schedules_reselection_without_land_for_both_entries(self):
        for cls in (ObjectApproach,ObjectSearch):
            n=task(cls);lock=n.lock;failed=n.pose
            n.navigation_result(result())
            self.assertEqual(n.stage,'RESELECT_APPROACH');self.assertIs(n.lock,lock)
            self.assertEqual(n.approach_retries,1);self.assertEqual(n.approach_failed_stops,[failed])
            self.assertEqual(n.landing_reason,'')
            self.assertIsNone(CompletionLanding().decide(10.,owned=True,manual=False,
                outcome=n.stage,landing_reason=n.landing_reason,settled=True,at_goal=False))

    def test_reselection_uses_current_body_and_excludes_failed_neighborhood(self):
        for cls in (ObjectApproach,ObjectSearch):
            n=task(cls);failed=n.pose;n.navigation_result(result())
            n.body=(1.1,1.8,n.height);calls=[]
            n.query_poses=lambda p,s:calls.append((p,s))or n.transition(s,'query')
            n.advance()
            self.assertEqual(n.stage,'QUERYING');self.assertTrue(calls)
            poses=calls[0][0]+n.approach_remaining
            self.assertTrue(poses)
            for p in poses:
                self.assertGreater(math.dist(p[:2],failed[:2]),.25)
                self.assertEqual(p[2],n.height)
                self.assertGreaterEqual(math.dist(p[:2],n.lock.point_m[:2]),1.2-1e-8)
                self.assertLessEqual(math.dist(p[:2],n.lock.point_m[:2]),1.6+1e-8)

    def test_no_resend_while_braking_before_action_result(self):
        n=task();n.planner_phase='BRAKE';n.feedback=dict(phase='BRAKE')
        n.query_poses=lambda *a:self.fail('must await checked-stop action result')
        n.advance();self.assertEqual(n.stage,'NAVIGATING');self.assertEqual(n.approach_retries,0)

    def test_real_result_poll_releases_old_handle_before_reselection(self):
        n=task();n.goal_handle=NS();n.result_future=NS(done=lambda:True,result=result)
        ObjectApproach.poll_navigation(n)
        self.assertIsNone(n.goal_handle);self.assertIsNone(n.result_future)
        self.assertEqual(n.stage,'RESELECT_APPROACH');self.assertEqual(n.approach_retries,1)

    def test_pending_replacement_suppresses_old_blocked_result(self):
        n=task();n.stage='SUBMITTING';n.send_future=NS(done=lambda:False)
        n.goal_handle=NS();n.result_future=NS(done=lambda:True,result=result)
        ObjectApproach.poll_navigation(n)
        self.assertEqual(n.stage,'SUBMITTING');self.assertEqual(n.approach_retries,0)

    def test_retry_limit_finishes_blocked_and_preserves_land(self):
        n=task()
        for i in range(3):
            n.stage='NAVIGATING';n.pose=(2.8,.5+i*.4,n.height,0.)
            n.navigation_result(result());self.assertEqual(n.stage,'RESELECT_APPROACH')
            self.assertEqual(n.approach_retries,i+1)
        n.stage='NAVIGATING';n.navigation_result(result())
        self.assertEqual(n.stage,'BLOCKED');self.assertTrue(n.landing_reason)
        self.assertEqual(n.approach_retries,3)

    def test_failures_remain_excluded_when_viewing_origin_changes(self):
        n=task();failed=[n.pose,(2.9,1.2,n.height,0.)]
        for body in [(1.,1.7,n.height),(2.,1.5,n.height)]:
            poses=approach_poses(n.lock,body,n.height,excluded=failed)
            self.assertTrue(poses)
            self.assertTrue(all(math.dist(p[:2],q[:2])>.25 for p in poses for q in failed))

    def test_success_does_not_retry_and_still_waits_two_seconds_to_land(self):
        n=task();n.navigation_result(result(Navigate.Result.REACHED,GoalStatus.STATUS_SUCCEEDED))
        self.assertEqual(n.stage,'REACHED');self.assertEqual(n.approach_retries,0)
        land=CompletionLanding();args=dict(owned=True,manual=False,outcome=n.stage,
            landing_reason=n.landing_reason,settled=True,at_goal=True)
        self.assertIsNone(land.decide(10.,**args));self.assertIsNone(land.decide(11.99,**args))
        self.assertIsNotNone(land.decide(12.,**args))

    def test_nonblocked_results_cannot_resume_approach(self):
        for code,status,stage in [(Navigate.Result.INPUT_LOST,GoalStatus.STATUS_ABORTED,'FAILED'),
                (Navigate.Result.PERMISSION_LOST,GoalStatus.STATUS_ABORTED,'RELEASED'),
                (Navigate.Result.PREEMPTED,GoalStatus.STATUS_ABORTED,'MANUAL'),
                (Navigate.Result.CANCELED,GoalStatus.STATUS_CANCELED,'CANCELED')]:
            n=task();n.navigation_result(result(code,status))
            self.assertEqual(n.stage,stage);self.assertEqual(n.approach_retries,0)

    def test_internal_cancel_cannot_become_retry(self):
        n=task();n.stage='CANCELING';n.cancel_reason='internal failure';n.landing_reason='internal failure'
        n.after_stop=('FAILED','internal failure');n.navigation_result(result())
        self.assertEqual(n.stage,'FAILED');self.assertEqual(n.approach_retries,0)
        self.assertTrue(n.landing_reason)

    def test_manual_during_block_result_or_reselection_never_submits_again(self):
        n=task();n.manual_requested=True;n.navigation_result(result())
        self.assertEqual(n.stage,'MANUAL');self.assertEqual(n.approach_retries,0)
        n=task();n.navigation_result(result());n.manual(NS())
        self.assertEqual(n.stage,'MANUAL')
        n.query_poses=lambda *a:self.fail('manual overrides retry')
        n.advance()

    def test_permission_revoked_during_reselection_does_not_send(self):
        n=task();n.navigation_result(result());n.permission_ok=lambda:False
        n.query_poses=lambda *a:self.fail('no permission')
        n.advance();self.assertEqual(n.approach_retries,1)

    def test_reselection_waits_for_fresh_body_and_planner(self):
        n=task();n.navigation_result(result());n.ready=lambda:False
        n.query_poses=lambda *a:self.fail('must use fresh state for new query')
        n.advance();self.assertEqual(n.stage,'RESELECT_APPROACH')

    def test_unavailable_candidates_still_land(self):
        n=task();n.navigation_result(result());n.approach_unavailable('no candidate')
        self.assertEqual(n.stage,'BLOCKED');self.assertEqual(n.landing_reason,'no candidate')

    def test_timeout_after_retry_still_lands(self):
        n=task();n.navigation_result(result());n.stage='QUERYING';n.query_started=time.monotonic()-1.
        n.poll_approach();self.assertEqual(n.stage,'BLOCKED');self.assertTrue(n.landing_reason)

    def test_out_of_order_old_result_cannot_reselect_during_replacement(self):
        n=task();n.stage='SUBMITTING';n.send_future=NS()
        self.assertFalse(n.retry_approach('old blocked result'))
        self.assertEqual(n.approach_retries,0)

if __name__=='__main__':unittest.main()
