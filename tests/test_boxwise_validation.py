from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import json
import unittest
from unittest.mock import patch

from ananno_phase2.models import Box,Pallet
from ananno_phase2.paper_config import PaperConfig
from ananno_phase2.robot_approach import ApproachConfig
from ananno_phase2.robot_pipeline import RobotTwoPhasePacker
from ananno_phase2.run_control import PackingTimedOut
from tests.test_progressive_results import motion

class BoxwiseValidationTests(unittest.TestCase):
    def owner(self,verify,pallet=None):
        return RobotTwoPhasePacker(pallet or Pallet(4,2,1),replace(PaperConfig(),com_deviation_fraction=.5,max_pallets=10),
            ApproachConfig('+Z',outside_side='-Y'),robot_verifier=SimpleNamespace(config={},verify=verify),progressive=True)

    def test_each_candidate_adds_one_box_and_no_whole_layer_is_constructed(self):
        calls=[];progress=[]
        def verify(items,*a,**kw):calls.append(items[:]);return motion(items)
        owner=self.owner(verify)
        with patch('ananno_phase2.paper_layers.PaperLayerBuilder.build',side_effect=AssertionError('whole-layer generation forbidden')):
            result=owner.pack([Box(x,1,1,1) for x in 'ABCD'],progress=lambda n,t:progress.append(n))
        self.assertEqual([len(c) for c in calls],[1,2,3,4])
        self.assertEqual([p.box.id for p in result.placements],['A','B','C','D'])
        self.assertTrue(all(n in progress for n in (1,2,3,4)))
        for before,after in zip(calls,calls[1:]):
            self.assertEqual([(p.box.id,p.point,p.orientation,p.order) for p in before],
                [(p.box.id,p.point,p.orientation,p.order) for p in after[:-1]])

    def test_failed_position_tries_another_without_moving_committed_box(self):
        calls=[]
        def verify(items,*a,**kw):
            calls.append(items[:])
            if len(calls)==2:return motion(items,False,items[-1].box.id)
            return motion(items)
        owner=self.owner(verify);result=owner.pack([Box('A',1,1,1),Box('B',1,1,1)])
        self.assertEqual(result.unplaced,[]);self.assertEqual(result.pallet_count,1)
        self.assertGreaterEqual(len(calls),3)
        self.assertNotEqual(calls[1][-1].point,calls[2][-1].point)
        self.assertEqual(calls[0][0].point,calls[2][0].point)

    def test_allowed_alternative_orientation_is_tried_before_abandoning_box(self):
        def verify(items,*a,**kw):
            return motion(items,False,items[-1].box.id) if items[-1].orientation.code=='Z0' else motion(items)
        owner=self.owner(verify,Pallet(3,2,1));result=owner.pack([Box('A',2,1,1)])
        self.assertEqual(result.unplaced,[]);self.assertEqual(result.placements[0].orientation.code,'Z90')

    def test_user_stop_after_first_commit_preserves_exactly_that_box(self):
        stopped=[False];owner=self.owner(lambda items,*a,**kw:motion(items))
        def progress(done,total):
            if done==1:stopped[0]=True
        result=owner.pack([Box(x,1,1,1) for x in 'ABC'],cancelled=lambda:stopped[0],progress=progress)
        self.assertEqual([p.box.id for p in result.placements],['A']);self.assertEqual(len(result.unplaced),2)
        self.assertEqual(owner.completion_status,'cancelled')

    def test_timeout_after_commits_returns_them_without_double_counting_prefix(self):
        count=[0]
        def verify(items,*a,**kw):
            count[0]+=1
            if count[0]==3:
                exc=PackingTimedOut('deadline');exc.placements=items;exc.motion_report=motion(items,False,items[-1].box.id);raise exc
            return motion(items)
        owner=self.owner(verify);result=owner.pack([Box(x,1,1,1) for x in 'ABCD'])
        self.assertEqual([p.box.id for p in result.placements],['A','B'])
        self.assertEqual([u.box.id for u in result.unplaced],['C','D'])
        self.assertEqual(owner.completion_status,'timed_out')

    def test_missing_complete_motion_stages_cannot_commit(self):
        def verify(items,*a,**kw):
            report=motion(items);report['stages']=report['stages'][:-1];return report
        owner=self.owner(verify);result=owner.pack([Box('A',1,1,1)])
        self.assertFalse(result.placements);self.assertEqual(len(result.unplaced),1)
        self.assertNotEqual(owner.completion_status,'completed')

    def test_journal_persists_each_success_and_never_failed_candidate(self):
        with TemporaryDirectory() as td:
            def verify(items,*a,**kw):return motion(items,False,'B') if items[-1].box.id=='B' else motion(items)
            owner=self.owner(verify);owner.robot_verifier.diagnostics_dir=Path(td)
            result=owner.pack([Box('A',1,1,1),Box('B',1,1,1)])
            records=[json.loads(line) for line in (Path(td)/'verified_boxes.jsonl').read_text(encoding='utf-8').splitlines()]
            self.assertEqual([r['box']['id'] for r in records],['A'])
            self.assertEqual([p.box.id for p in result.placements],['A'])
            self.assertTrue((Path(td)/'current_partial_plan.json').exists())

    def test_reusing_output_directory_archives_previous_journal_instead_of_mixing_runs(self):
        with TemporaryDirectory() as td:
            owner=self.owner(lambda items,*a,**kw:motion(items));owner.robot_verifier.diagnostics_dir=Path(td)
            owner.pack([Box('A',1,1,1)]);owner.pack([Box('B',1,1,1)])
            records=[json.loads(line) for line in (Path(td)/'verified_boxes.jsonl').read_text(encoding='utf-8').splitlines()]
            self.assertEqual([r['box']['id'] for r in records],['B'])
            archive=list(Path(td).glob('verified_boxes_previous_*.jsonl'))
            self.assertEqual(len(archive),1)
            self.assertEqual(json.loads(archive[0].read_text(encoding='utf-8'))['box']['id'],'A')

    def test_position_trials_share_one_deadline_and_are_bounded(self):
        deadlines=[]
        def verify(items,*a,**kw):
            deadlines.append(owner.robot_verifier.incremental_box_deadline)
            return motion(items,False,items[-1].box.id)
        owner=self.owner(verify,Pallet(4,3,1))
        result=owner.pack([Box('A',2,1,1)])
        self.assertEqual(len(deadlines),4);self.assertEqual(len(set(deadlines)),1)
        self.assertEqual(len(result.unplaced),1)

    def test_existing_trajectory_cannot_change_when_committing_an_extension(self):
        def verify(items,*a,**kw):
            report=motion(items)
            if len(items)>1:report['stages'][0]['trajectory'][0]['positions'][0]=123.
            return report
        owner=self.owner(verify);result=owner.pack([Box('A',1,1,1),Box('B',1,1,1)])
        self.assertEqual(result.pallet_count,2)
        stages=owner.robot_diagnostics['motion_verification']['stages']
        self.assertEqual(next(s for s in stages if s['box_id']=='A')['trajectory'][0]['positions'][0],0.)

    def test_multiple_pallets_keep_global_order_and_correct_stage_labels(self):
        owner=self.owner(lambda items,*a,**kw:motion(items),Pallet(2,1,1))
        result=owner.pack([Box(x,1,1,1) for x in 'ABCDE'])
        self.assertEqual(result.pallet_count,3);self.assertEqual([p.order for p in result.placements],[1,2,3,4,5])
        labels={p.box.id:p.pallet_index+1 for p in result.placements}
        self.assertTrue(all(s['pallet']==labels[s['box_id']] for s in owner.robot_diagnostics['motion_verification']['stages']))

    def test_native_prefix_extension_plans_only_new_six_operations(self):
        from tests.test_multiple_open_sides import fake_verifier
        from tests.test_side_direct_approach import pose_robot,config
        from tests.test_robot_2025 import item
        verifier=fake_verifier();calls,_=pose_robot(verifier)
        verifier.incremental_mode=True;verifier.stop_after_first_feasible=True
        pallet=Pallet(1000,1000,10);approach=config(('+Z',))
        first=item('A');second=item('B',x=2,order=2)
        self.assertTrue(verifier.verify([first],pallet,approach)['passed'])
        calls.clear();report=verifier.verify([first,second],pallet,approach)
        self.assertTrue(report['passed']);self.assertEqual(len(calls),6)
        self.assertEqual(report['reused_prefix_boxes'],1)
        self.assertEqual(verifier.cache,{})
        self.assertFalse(getattr(verifier,'pallet_cache',{}))

    def test_engine_and_native_cache_together_plan_each_box_once(self):
        from tests.test_multiple_open_sides import fake_verifier
        from tests.test_side_direct_approach import pose_robot
        verifier=fake_verifier();calls,_=pose_robot(verifier)
        owner=RobotTwoPhasePacker(Pallet(4,2,1),replace(PaperConfig(),com_deviation_fraction=.5),
            ApproachConfig('+Z',outside_side='-Y'),robot_verifier=verifier,progressive=True)
        result=owner.pack([Box(x,1,1,1) for x in 'ABC'])
        self.assertEqual(result.pallet_count,1);self.assertEqual(len(result.placements),3)
        self.assertEqual(len(calls),18)

if __name__=='__main__':unittest.main()
