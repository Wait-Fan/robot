from types import SimpleNamespace
import time
import unittest
from unittest.mock import patch
import numpy as np

from ananno_phase2 import robot_transfer as transfer


def pose(x=0,y=0,z=0):
    result=np.eye(4);result[:3,3]=[x,y,z];return result

def robot():
    def fk(q):return pose(*np.asarray(q)[:3])
    def ik(target,seed,**kwargs):
        q=np.asarray(seed).copy();q[:3]=target[:3,3];return q
    return SimpleNamespace(fk=fk,ik=ik,lower=-np.ones(6)*10,upper=np.ones(6)*10,velocity=np.ones(6))


class ShortMotionTests(unittest.TestCase):
    def test_fk_cost_evaluation_obeys_optimization_deadline(self):
        r=robot();original=r.fk;clock=[0.];calls=[0]
        def fk(q):calls[0]+=1;clock[0]+=.05;return original(q)
        r.fk=fk;raw=[[0.]*6,[.1]*6,[.2]*6]
        with patch('ananno_phase2.robot_transfer.time.monotonic',side_effect=lambda:clock[0]):
            result=transfer.improve_path(raw,r,lambda q:True,resolution=.02,deadline=.08)
        self.assertEqual(result,raw);self.assertLessEqual(calls[0],2)

    def test_equivalent_turn_is_near_seed_and_stays_inside_joint_limits(self):
        q=np.array([0.,0.,0.,2*np.pi-.1,0.,-2*np.pi+.2]);seed=np.zeros(6)
        nearest=transfer.nearest_equivalent(q,seed,-np.ones(6)*2*np.pi,np.ones(6)*2*np.pi)
        np.testing.assert_allclose(nearest,[0,0,0,-.1,0,.2],atol=1e-12)
        restricted=transfer.nearest_equivalent([6.2],[0.],[6.],[6.3])
        np.testing.assert_allclose(restricted,[6.2])

    def test_cartesian_direct_keeps_tcp_on_line(self):
        r=robot();path,reason=transfer.cartesian_transit(r,np.zeros(6),pose(1.,.5,.2),lambda q:True,
            deadline=time.monotonic()+1.,resolution=.035)
        self.assertIsNotNone(path,reason)
        for q in path:
            self.assertAlmostEqual(q[1],q[0]*.5);self.assertAlmostEqual(q[2],q[0]*.2)

    def test_joint_branch_jump_is_rejected_even_if_endpoints_are_clear(self):
        r=robot();r.ik=lambda target,seed,**kw:np.array([0,0,0,5.,0,0])
        path,reason=transfer.cartesian_transit(r,np.zeros(6),pose(.2),lambda q:True,deadline=time.monotonic()+1.,resolution=.035)
        self.assertIsNone(path);self.assertEqual(reason,'cartesian_joint_jump')

    def test_blocked_straight_line_can_use_small_clearance_via(self):
        r=robot();valid=lambda q:not(.4<q[0]<.6 and q[2]<.08)
        path,reason=transfer.cartesian_transit(r,np.zeros(6),pose(1),valid,deadline=time.monotonic()+1.,resolution=.02)
        self.assertIsNone(path)
        path,reason=transfer.via_transit(r,np.zeros(6),pose(1),valid,clearance=.12,deadline=time.monotonic()+1.,resolution=.02)
        self.assertIsNotNone(path,reason);self.assertLessEqual(max(q[2] for q in path),.12+1e-9)
        self.assertTrue(all(valid(q) for q in path))

    def test_cancel_is_not_converted_into_no_route(self):
        with self.assertRaises(InterruptedError):transfer.cartesian_transit(robot(),np.zeros(6),pose(1),lambda q:True,
            deadline=time.monotonic()+1.,resolution=.02,cancelled=lambda:True)

    def test_bounded_shortcuts_never_cross_obstacle_or_worsen_cost(self):
        r=robot();raw=[[0.,0.,0.,0,0,0],[0.,1.,0.,0,0,0],[1.,1.,0.,0,0,0],[1.,0.,0.,0,0,0]]
        valid=lambda q:not(.3<q[0]<.7 and q[1]<.4)
        improved=transfer.improve_path(raw,r,valid,resolution=.02,deadline=time.monotonic()+.2)
        self.assertLessEqual(transfer.path_cost(improved,r),transfer.path_cost(raw,r)+1e-9)
        for a,b in zip(improved,improved[1:]):
            for t in np.linspace(0,1,100):self.assertTrue(valid(np.asarray(a)*(1-t)+np.asarray(b)*t))

    def test_expired_improvement_budget_returns_original_feasible_path(self):
        path=[[0.]*6,[.1]*6]
        self.assertEqual(transfer.improve_path(path,robot(),lambda q:True,resolution=.02,deadline=time.monotonic()-1),path)

    def test_smoothing_shortcut_respects_cost_guard(self):
        from ananno_phase2.joint_trajectory import smooth_trajectory
        points=smooth_trajectory([[0.,0.],[0.,1.],[1.,1.]],np.ones(2),np.ones(2),lambda q:True,
            lower=-np.ones(2),upper=np.ones(2)*2,edge_cost=lambda path:100. if len(path)==2 else 3.)
        self.assertEqual(len(points),3)

if __name__=='__main__':unittest.main()


class ShortMotionIntegrationTests(unittest.TestCase):
    def test_cached_ik_selects_nearest_legal_equivalent(self):
        from collections import OrderedDict
        from ananno_phase2.ec66_model import EC66Model
        model=EC66Model.__new__(EC66Model);target=np.eye(4)
        model.lower=-np.ones(6)*2*np.pi;model.upper=np.ones(6)*2*np.pi;model.velocity=np.ones(6)
        a=np.zeros(6);a[3]=2*np.pi-.1;b=np.zeros(6);b[3]=.02
        model._ik_cache=OrderedDict({target.tobytes():[a,b]});model.ik_cache_hits=0;model.valid=lambda q:True
        result=model.ik(target,np.zeros(6),prefer_near=True)
        np.testing.assert_allclose(result,b);self.assertEqual(model.ik_cache_hits,1)

    def verifier(self):
        from tests.test_multiple_open_sides import fake_verifier
        v=fake_verifier();r=robot();r.valid=lambda q:True
        r.attachment=None;r.set_obstacles=lambda obstacles:None
        v.robot=r;v.prefer_short_motion=True;v.path_seconds=1.;v.config['local_motion_retries']=2
        return v

    def test_free_transit_uses_cartesian_before_rrt(self):
        v=self.verifier()
        with patch('ananno_phase2.robot_offline.rrt_connect',side_effect=AssertionError('RRT must not run')):
            path,timing,reason,details=v._plan_stage(np.zeros(6),pose(.2))
        self.assertIsNotNone(timing,reason)
        self.assertEqual(details['attempts'][-1]['planning']['path_kind'],'cartesian_direct')

    def test_blocked_direct_uses_safe_via_before_rrt(self):
        v=self.verifier();v.robot.valid=lambda q:not(.08<q[0]<.12 and q[2]<.05)
        with patch('ananno_phase2.robot_offline.rrt_connect',side_effect=AssertionError('RRT must not run')):
            path,timing,reason,details=v._plan_stage(np.zeros(6),pose(.2))
        self.assertIsNotNone(timing,reason)
        self.assertEqual(details['attempts'][-1]['planning']['path_kind'],'cartesian_via')

    def test_top_transfer_can_clear_a_stack_higher_than_the_default_via(self):
        v=self.verifier()
        v._top_transfer_height=.33
        v.robot.valid=lambda q:not(.08<q[0]<.12 and q[2]<.3)
        with patch('ananno_phase2.robot_offline.rrt_connect',side_effect=AssertionError('Clear overhead route should be tested first')):
            path,timing,reason,details=v._plan_stage(np.zeros(6),pose(.2))
        self.assertIsNotNone(timing,reason)
        self.assertEqual(details['attempts'][-1]['planning']['path_kind'],'cartesian_via')
        self.assertTrue(all(v.robot.valid(q) for q in path))

    def test_draft_mode_tries_enabled_top_route_before_nearer_side(self):
        from ananno_phase2.models import Pallet
        from ananno_phase2.robot_approach import ApproachConfig
        from tests.test_multiple_open_sides import fake_verifier
        from tests.test_side_direct_approach import pose_robot
        from tests.test_robot_2025 import item
        for policy in ('preplace_optimized','first_feasible','side_direct_first'):
            with self.subTest(policy=policy):
                v=fake_verifier()
                v.base_pallet[0,3]=.5
                pose_robot(v)
                v.prefer_top_placement=True
                v.stop_after_first_feasible=True
                report=v.verify([item('A')],Pallet(2,2,2),ApproachConfig(open_directions=('-X','+Z'),direction_policy=policy))
                self.assertTrue(report['passed'])
                self.assertEqual(report['directions_by_box'][0]['attempts'][0]['open_direction'],'+Z')
                self.assertNotIn('_top_transfer_height',v.__dict__)

    def test_smoothing_failed_cartesian_route_is_not_repeated_forever(self):
        v=self.verifier();original=v._timed;count=[0]
        def timed(*a,**kw):
            count[0]+=1
            if count[0]==1:raise ValueError('test_cartesian_curve_collision')
            return original(*a,**kw)
        v._timed=timed
        path,timing,reason,details=v._plan_stage(np.zeros(6),pose(.2))
        self.assertIsNotNone(timing,reason)
        self.assertEqual([a['planning']['path_kind'] for a in details['attempts']],['cartesian_direct','cartesian_via'])

    def test_rrt_is_used_when_both_cartesian_probes_are_blocked(self):
        v=self.verifier();seen=[];original=v.robot.ik
        def ik(*a,**kw):seen.append(kw);return original(*a,**kw)
        v.robot.ik=ik
        with patch('ananno_phase2.robot_transfer.cartesian_transit',return_value=(None,'blocked')), \
             patch('ananno_phase2.robot_transfer.via_transit',return_value=(None,'blocked')), \
             patch('ananno_phase2.robot_offline.rrt_connect',side_effect=lambda start,goal,*a,**kw:[list(start),list(goal)]) as rrt:
            path,timing,reason,details=v._plan_stage(np.zeros(6),pose(.2))
        self.assertIsNotNone(timing,reason);rrt.assert_called_once()
        self.assertTrue(seen[0]['prefer_near'])
        self.assertEqual(details['attempts'][-1]['planning']['path_kind'],'joint_rrt_shortened')

    def test_zero_random_retries_still_allows_route_family_fallback(self):
        v=self.verifier();v.config['local_motion_retries']=0;original=v._timed;count=[0]
        def timed(*a,**kw):
            count[0]+=1
            if count[0]<=2:raise ValueError('cartesian curve blocked')
            return original(*a,**kw)
        v._timed=timed
        with patch('ananno_phase2.robot_offline.rrt_connect',side_effect=lambda start,goal,*a,**kw:[list(start),list(goal)]):
            path,timing,reason,details=v._plan_stage(np.zeros(6),pose(.2))
        self.assertIsNotNone(timing,reason)
        self.assertEqual([a['planning']['path_kind'] for a in details['attempts']],['cartesian_direct','cartesian_via','joint_rrt_shortened'])
