import unittest
import numpy as np
from types import SimpleNamespace
from ananno_phase2.models import Box,Pallet,Placement,Point3D
from ananno_phase2.robot_approach import ApproachConfig


class CandidateScreenTests(unittest.TestCase):
    def verifier(self,solve=True):
        class Robot:
            def __init__(self):
                self.obstacles=[{'id':'old_scene'}];self.attachment=('original',);self.calls=[]
            def set_obstacles(self,value):self.obstacles=list(value)
            def ik(self,target,seed,**kwargs):
                self.calls.append((target.copy(),self.obstacles[:],self.attachment,kwargs))
                return np.zeros(6) if solve else None
        return SimpleNamespace(robot=Robot(),config={'pallet_thickness_m':.02,'pick_surface':{'pose':np.eye(4).tolist()}},
            scale=1.,base_pallet=np.eye(4),pick=np.eye(4),initial=np.zeros(6),obstacles=[],
            grasp_rotation=np.diag([1.,-1.,-1.]),tcp_offset=np.zeros(3))

    def test_only_new_candidate_endpoints_are_checked_and_scene_is_restored(self):
        from ananno_phase2.robot_candidate_screen import screen_candidate
        v=self.verifier();p=Placement(Box('B',1,1,1),0,Point3D(1,0,0),Box('B',1,1,1).orientations()[0],2)
        before=Placement(Box('A',1,1,1),0,Point3D(0,0,0),Box('A',1,1,1).orientations()[0],1)
        result=screen_candidate(v,[before],p,Pallet(3,2,2),ApproachConfig('+Z'))
        self.assertEqual(result['status'],'endpoint_clear')
        self.assertTrue(result['requires_full_validation'])
        self.assertFalse(result['joint_path_verified'])
        self.assertLessEqual(len(v.robot.calls),4)
        self.assertEqual(v.robot.obstacles,[{'id':'old_scene'}]);self.assertEqual(v.robot.attachment,('original',))
        self.assertTrue(any(any(o.get('id')=='placed_A' for o in obstacles) for _,obstacles,_,_ in v.robot.calls))

    def test_short_ik_search_failure_is_unknown(self):
        from ananno_phase2.robot_candidate_screen import screen_candidate
        v=self.verifier(False);b=Box('A',1,1,1);p=Placement(b,0,Point3D(0,0,0),b.orientations()[0],1)
        self.assertEqual(screen_candidate(v,[],p,Pallet(2,2,2),ApproachConfig('+Z'))['status'],'unknown')

    def test_cancellation_restores_attachment_and_scene(self):
        from ananno_phase2.robot_candidate_screen import screen_candidate
        from ananno_phase2.packer import PackingCancelled
        v=self.verifier();b=Box('A',1,1,1);p=Placement(b,0,Point3D(0,0,0),b.orientations()[0],1)
        with self.assertRaises(PackingCancelled):screen_candidate(v,[],p,Pallet(2,2,2),ApproachConfig('+Z'),cancelled=lambda:True)
        self.assertEqual(v.robot.obstacles,[{'id':'old_scene'}]);self.assertEqual(v.robot.attachment,('original',))

    def test_conservative_reach_bound_rejects_before_any_ik(self):
        from ananno_phase2.robot_candidate_screen import screen_candidate
        v=self.verifier();v.robot.kinematic_reach_bound_m=.1
        b=Box('A',1,1,1);p=Placement(b,0,Point3D(0,0,0),b.orientations()[0],1)
        result=screen_candidate(v,[],p,Pallet(2,2,2),ApproachConfig('+Z'))
        self.assertEqual(result['status'],'rejected');self.assertEqual(v.robot.calls,[])

    def test_quick_preplacement_matches_selected_final_approach_policy(self):
        from ananno_phase2.robot_candidate_screen import screen_candidate
        for policy,direction,want in (('first_feasible','+Z',[0.,0.,.05]),('side_direct_first','+X',[2.05,0.,0.])):
            with self.subTest(policy=policy):
                v=self.verifier();v.distance=.05;b=Box('A',1,1,1)
                p=Placement(b,0,Point3D(0,0,0),b.orientations()[0],1)
                screen_candidate(v,[],p,Pallet(2,2,2),ApproachConfig(open_direction=direction,direction_policy=policy))
                target=v.robot.calls[1][0];pre=v.robot.calls[2][0]
                np.testing.assert_allclose(pre[:3,3]-target[:3,3],want,atol=1e-10)


if __name__=='__main__':unittest.main()
