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
from tests.test_progressive_results import motion


class ReportGuidedPlanningTests(unittest.TestCase):
    def owner(self,verify,screen=None,**options):
        self.events=[]
        def quick(current,candidate,*args,**kwargs):
            self.events.append(('screen',candidate.box.id,candidate.point))
            return screen(current,candidate) if screen else {'status':'endpoint_clear','score':1.,'requires_full_validation':True}
        def full(items,*args,**kwargs):
            self.events.append(('full',items[-1].box.id,items[-1].point))
            return verify(items,*args,**kwargs)
        verifier=SimpleNamespace(report_guided=True,config={'full_validation_batch_size':2,'lookahead_depth':1,
            'local_backtrack_limit':0,'sequence_optimization_trials':0,**options},screen_candidate=quick,verify=full)
        return RobotTwoPhasePacker(Pallet(4,2,1),replace(PaperConfig(),com_deviation_fraction=.5,max_pallets=10),
            ApproachConfig('+Z',outside_side='-Y'),robot_verifier=verifier,progressive=True)

    def test_real_entry_screens_before_full_validation_and_records_report_strategy(self):
        owner=self.owner(lambda items,*a,**k:motion(items))
        result=owner.pack([Box('A',1,1,1),Box('B',1,1,1)])
        self.assertEqual(len(result.placements),2)
        self.assertEqual(self.events[0][0],'screen')
        self.assertEqual(owner.robot_diagnostics['validation_strategy'],'report_guided_tiered_incremental')
        self.assertGreater(owner.robot_diagnostics['tiered_search']['screened_candidates'],0)

    def test_hundreds_of_equivalent_unknown_boxes_do_not_each_trigger_motion_planning(self):
        owner=self.owner(lambda items,*a,**k:motion(items,False,items[-1].box.id))
        boxes=[Box(str(n),1,1,1,metadata={'source_row':n}) for n in range(100)]
        result=owner.pack(boxes)
        self.assertEqual(len(result.unplaced),100)
        self.assertLessEqual(sum(e[0]=='full' for e in self.events),2)
        self.assertTrue(all('未验证' in item.reason for item in result.unplaced))

    def test_unknown_quick_ik_is_not_treated_as_unreachable_or_as_verified_motion(self):
        owner=self.owner(lambda items,*a,**k:motion(items),screen=lambda *a:{'status':'unknown','score':0.})
        result=owner.pack([Box('A',1,1,1)])
        self.assertEqual(len(result.placements),1)
        self.assertTrue(any(e[0]=='full' for e in self.events))

    def test_proven_static_rejection_never_enters_motion_planning(self):
        owner=self.owner(lambda *a,**k:self.fail('rejected geometry reached motion'),
                         screen=lambda *a:{'status':'rejected','reason':'outside_conservative_workspace','score':0.})
        result=owner.pack([Box('A',1,1,1)])
        self.assertEqual(len(result.unplaced),1)
        self.assertFalse(any(e[0]=='full' for e in self.events))

    def test_equivalence_does_not_merge_different_weights_or_task_constraints(self):
        from ananno_phase2.report_search import box_class
        self.assertEqual(box_class(Box('A',1,1,1,metadata={'source_row':2})),box_class(Box('B',1,1,1,metadata={'source_row':3})))
        self.assertNotEqual(box_class(Box('A',1,1,1,1)),box_class(Box('B',1,1,1,2)))
        self.assertNotEqual(box_class(Box('A',1,1,1,metadata={'fragile':True})),box_class(Box('B',1,1,1)))

    def test_each_accepted_box_is_still_fully_checked_and_conserved_over_pallets(self):
        owner=self.owner(lambda items,*a,**k:motion(items));owner.pallet=Pallet(2,1,1)
        from ananno_phase2.robot_execution_constraints import RobotExecutionConstraintSet
        owner.constraints=RobotExecutionConstraintSet(owner.pallet,owner.config)
        result=owner.pack([Box(str(n),1,1,1) for n in range(5)])
        self.assertEqual(len(result.placements),5);self.assertEqual(result.pallet_count,3)
        self.assertEqual(len({p.box.id for p in result.placements}),5)
        stages=owner.robot_diagnostics['motion_verification']['stages']
        self.assertEqual(len(stages),30)

    def test_layer_draft_keeps_full_layers_and_verifies_one_new_box_at_a_time(self):
        from ananno_phase2.robot_execution_constraints import RobotExecutionConstraintSet
        owner=self.owner(lambda items,*a,**k:motion(items))
        owner.pallet=Pallet(4,2,3)
        owner.constraints=RobotExecutionConstraintSet(owner.pallet,owner.config)
        boxes=[Box(f'T{i}',2,1,2,3) for i in range(4)]+[Box(f'S{i}',1,1,1,1) for i in range(8)]
        result=owner.pack(boxes)
        self.assertEqual(result.pallet_count,1)
        self.assertAlmostEqual(result.utilization,1.)
        self.assertEqual([p.point.z for p in result.placements],[0]*4+[2]*8)
        self.assertEqual(sum(e[0]=='full' for e in self.events),12)
        self.assertEqual(owner.robot_diagnostics['tiered_search']['draft_box_commits'],12)

    def test_rejected_draft_pose_feeds_back_to_offline_position_search(self):
        from ananno_phase2.robot_execution_constraints import RobotExecutionConstraintSet
        def verify(items,*a,**k):
            if len(items)==1 and items[0].point.x==0:
                return motion(items,False,items[0].box.id)
            return motion(items)
        owner=self.owner(verify,full_validation_batch_size=3)
        owner.pallet=Pallet(2,2,1)
        owner.constraints=RobotExecutionConstraintSet(owner.pallet,owner.config)
        result=owner.pack([Box(str(n),1,1,1) for n in range(4)])
        self.assertEqual(len(result.placements),4)
        attempts=[point.x for stage,_,point in self.events if stage=='full']
        self.assertEqual(attempts[:2],[0,1])
        self.assertEqual(result.placements[0].point.x,0)
        audit=owner.robot_diagnostics['tiered_search']
        self.assertGreater(audit['draft_feedback_rounds'],0)
        self.assertEqual(len(owner.robot_diagnostics['motion_verification']['stages']),24)

    def test_draft_keeps_inside_out_order_even_if_a_later_slot_connects_the_pattern(self):
        from ananno_phase2.models import Placement,Point3D
        from ananno_phase2.paper_layers import LayerBuildResult
        from ananno_phase2.robot_execution_constraints import RobotExecutionConstraintSet,pattern_connected
        owner=self.owner(lambda items,*a,**k:motion(items))
        owner.pallet=Pallet(4,3,1)
        owner.approach=ApproachConfig('+Z',outside_side='+Y')
        owner.constraints=RobotExecutionConstraintSet(owner.pallet,owner.config)
        boxes=[Box('A',1,1,1),Box('B',1,1,1),Box('C',2,1,1)]
        points=[Point3D(0,0,0),Point3D(2,1,0),Point3D(2,2,0)]
        draft=LayerBuildResult([Placement(box,0,p,box.orientations()[0],n)
                                for n,(box,p) in enumerate(zip(boxes,points),1)],[],1,{})
        with patch('ananno_phase2.robot_report_planner.PaperLayerBuilder.build',return_value=draft):
            result=owner.pack(boxes)
        self.assertEqual(result.pallet_count,1)
        self.assertEqual([p.box.id for p in result.placements],['A','B','C'])
        self.assertEqual({p.box.id:p.point for p in result.placements},dict(zip('ABC',points)))
        stopped=False
        def progress(done,total):
            nonlocal stopped
            stopped=done>=2
        with patch('ananno_phase2.robot_report_planner.PaperLayerBuilder.build',return_value=draft):
            partial=owner.pack(boxes,progress=progress,cancelled=lambda:stopped)
        self.assertEqual(owner.completion_status,'cancelled')
        self.assertEqual([p.box.id for p in partial.placements],['A','B'])
        self.assertFalse(pattern_connected(partial.placements,owner.pallet))
        self.assertTrue(owner.constraints.validate_pallet(partial.placements,require_pattern=False).feasible)
        self.assertEqual(owner.robot_diagnostics['unconnected_result_pallets'],[1])
        self.assertFalse(owner.diagnostics['all_hard_constraints_pass'])

    def test_draft_failure_can_try_the_next_ready_slot_without_an_ep_candidate(self):
        from ananno_phase2.robot_execution_constraints import RobotExecutionConstraintSet
        def verify(items,*args,**kwargs):
            if len(items)==1 and items[0].point.x==0:
                return motion(items,False,items[0].box.id)
            return motion(items)
        owner=self.owner(verify,full_validation_batch_size=3)
        owner.pallet=Pallet(2,2,1)
        owner.constraints=RobotExecutionConstraintSet(owner.pallet,owner.config)
        with patch('ananno_phase2.robot_report_planner.ReportGuidedPacking.pool',return_value=[]):
            result=owner.pack([Box(str(n),1,1,1) for n in range(4)])
        self.assertEqual(len(result.placements),4)
        attempts=[point.x for stage,_,point in self.events if stage=='full']
        self.assertEqual(attempts[:2],[0,1])
        self.assertEqual(result.placements[0].point.x,0)

    def test_draft_slot_that_failed_at_the_end_can_be_retried_earlier(self):
        from ananno_phase2.models import Placement,Point3D
        from ananno_phase2.robot_execution_constraints import RobotExecutionConstraintSet
        from ananno_phase2.robot_report_planner import ReportGuidedPacking
        from ananno_phase2.report_search import pose_key
        owner=self.owner(lambda items,*a,**k:motion(items))
        owner.pallet=Pallet(1,3,1)
        owner.constraints=RobotExecutionConstraintSet(owner.pallet,owner.config)
        a,b=Box('A',1,1,1),Box('B',1,1,1)
        outer=Placement(a,0,Point3D(0,0,0),a.orientations()[0],1)
        inner=Placement(b,0,Point3D(0,2,0),b.orientations()[0],2)
        engine=ReportGuidedPacking(owner,[a,b])
        with patch.object(engine,'pool',return_value=[outer]):
            self.assertTrue(engine.decide([a]))
        engine.draft=[inner]
        engine.tried.add((engine.state_key(),pose_key(inner)))
        with patch.object(engine,'candidates',return_value=iter(())):
            self.assertTrue(engine.repair_before_sealing([b]))
        self.assertEqual([p.box.id for p in engine.kept],['B','A'])

    def test_uniform_boxes_follow_x_rows_before_stacking(self):
        from ananno_phase2.robot_execution_constraints import RobotExecutionConstraintSet
        owner=self.owner(lambda items,*a,**k:motion(items))
        owner.pallet=Pallet(3,2,2)
        owner.constraints=RobotExecutionConstraintSet(owner.pallet,owner.config)
        result=owner.pack([Box(f'{n:02}',1,1,1) for n in range(12)])
        self.assertEqual(result.pallet_count,1)
        self.assertEqual([(p.point.x,p.point.y,p.point.z) for p in result.placements],
                         [(x,y,z) for z in range(2) for y in (1,0) for x in range(3)])

    def test_tall_floor_box_can_precede_an_inner_upper_box_with_top_access(self):
        from ananno_phase2.models import Placement,Point3D
        from ananno_phase2.robot_approach import executable_sequence
        pallet=Pallet(2,2,2)
        boxes=[Box('inner_base',1,1,1),Box('inner_top',1,1,1),Box('outer_tall',1,1,2)]
        points=[Point3D(0,0,0),Point3D(0,0,1),Point3D(0,1,0)]
        items=[Placement(box,0,point,box.orientations()[0],i)
               for i,(box,point) in enumerate(zip(boxes,points),1)]
        ordered,_=executable_sequence(items,pallet,replace(PaperConfig(),com_deviation_fraction=.5),
                                      ApproachConfig('+Z',outside_side='+Y'),layer_rows=True)
        self.assertEqual([p.box.id for p in ordered],['inner_base','outer_tall','inner_top'])

    def test_low_fill_retries_inner_gap_by_certifying_the_changed_sequence(self):
        from ananno_phase2.robot_execution_constraints import RobotExecutionConstraintSet
        from ananno_phase2.constraints import Feasibility
        class PositionDependentToolConstraints(RobotExecutionConstraintSet):
            def validate(self,candidate,placed,check_pattern=True):
                if candidate.box.id=='B' and any(p.box.id=='A' for p in placed):
                    return Feasibility(False,'装上外侧箱 A 后，吸盘不能到达内侧箱 B。')
                return super().validate(candidate,placed,check_pattern=check_pattern)
        def verify(items,*args,**kwargs):
            if len(items)==1 and (items[0].box.id=='B' or items[0].point.y!=0):
                return motion(items,False,items[-1].box.id)
            return motion(items)
        owner=self.owner(verify,full_validation_batch_size=4,lookahead_depth=0)
        owner.pallet=Pallet(1,3,1)
        owner.constraints=PositionDependentToolConstraints(owner.pallet,owner.config)
        # Weight distinguishes the two representative box classes.
        result=owner.pack([Box('A',1,1,1,1),Box('B',1,1,1,2)])
        self.assertEqual(result.pallet_count,1)
        self.assertEqual([p.box.id for p in result.placements],['B','A'])
        self.assertEqual(owner.robot_diagnostics['tiered_search']['pallet_repairs_accepted'],1)
        self.assertEqual([s['box_id'] for s in owner.robot_diagnostics['motion_verification']['stages']],
                         ['B']*6+['A']*6)

    def test_failed_inner_gap_repair_keeps_the_original_verified_pallet(self):
        from ananno_phase2.robot_execution_constraints import RobotExecutionConstraintSet
        def verify(items,*args,**kwargs):
            if len(items)==1 and items[0].box.id=='A' and items[0].point.y==0:
                return motion(items)
            return motion(items,False,items[0].box.id)
        owner=self.owner(verify,full_validation_batch_size=4,lookahead_depth=0)
        owner.pallet=Pallet(1,3,1)
        owner.constraints=RobotExecutionConstraintSet(owner.pallet,owner.config)
        result=owner.pack([Box('A',1,1,1,1),Box('B',1,1,1,2)])
        self.assertEqual([p.box.id for p in result.placements],['A'])
        self.assertEqual([item.box.id for item in result.unplaced],['B'])
        self.assertGreater(owner.robot_diagnostics['tiered_search']['pallet_repair_trials'],0)
        self.assertTrue(all(s['box_id']=='A' for s in owner.robot_diagnostics['motion_verification']['stages']))

    def test_known_failed_position_does_not_use_the_repair_candidate_slot(self):
        from ananno_phase2.robot_report_planner import ReportGuidedPacking
        from ananno_phase2.report_search import pose_key
        owner=self.owner(lambda items,*a,**k:motion(items),candidate_pool_limit=1)
        a,b=Box('A',1,1,1),Box('B',1,1,1)
        engine=ReportGuidedPacking(owner,[a,b])
        self.assertTrue(engine.decide([a]))
        first,second,*_=engine.candidates(b)
        engine.tried.add((engine.state_key(),pose_key(first)))
        with patch.object(engine,'candidates',return_value=iter((first,second))):
            self.assertTrue(engine.repair_before_sealing([b]))
        self.assertIn(second.point,[p.point for p in engine.current])

    def test_bounded_backtrack_rewrites_journal_and_does_not_repeat_rejected_branch(self):
        from ananno_phase2.robot_report_planner import ReportGuidedPacking
        owner=self.owner(lambda items,*a,**k:motion(items),local_backtrack_limit=2,local_backtrack_depth=2)
        with TemporaryDirectory() as td:
            owner.robot_verifier.diagnostics_dir=Path(td)
            engine=ReportGuidedPacking(owner,[Box('A',1,1,1),Box('B',1,1,1)])
            self.assertTrue(engine.decide(engine.boxes))
            first=engine.current[-1]
            self.assertTrue(engine.backtrack())
            self.assertEqual(engine.kept,[])
            self.assertEqual((Path(td)/'verified_boxes.jsonl').read_text(encoding='utf-8'),'')
            self.assertTrue(engine.decide(engine.boxes))
            self.assertNotEqual((engine.current[-1].box.id,engine.current[-1].point),(first.box.id,first.point))
            records=[json.loads(s) for s in (Path(td)/'verified_boxes.jsonl').read_text(encoding='utf-8').splitlines()]
            self.assertEqual(len(records),1)
            self.assertEqual(records[0]['box']['id'],engine.kept[0].box.id)

    def test_lookahead_explores_successors_without_calling_robot_paths(self):
        from ananno_phase2.robot_report_planner import ReportGuidedPacking
        owner=self.owner(lambda items,*a,**k:motion(items),lookahead_depth=2)
        engine=ReportGuidedPacking(owner,[Box('A',1,1,1),Box('B',1,1,1)])
        candidate=next(engine.candidates(engine.boxes[0]))
        score=engine.future_score(candidate,engine.boxes)
        self.assertGreater(score[0],0)
        self.assertEqual(self.events,[])
        self.assertEqual(engine.current,[])

    def test_incomplete_six_operation_report_is_never_committed(self):
        def bad(items,*a,**k):
            result=motion(items);result['stages']=result['stages'][:-1];return result
        owner=self.owner(bad)
        self.assertFalse(owner.pack([Box('A',1,1,1)]).placements)

    def test_failed_backtracking_restores_best_verified_branch_before_sealing(self):
        from ananno_phase2.robot_report_planner import ReportGuidedPacking
        owner=self.owner(lambda items,*a,**k:motion(items),local_backtrack_limit=1)
        with TemporaryDirectory() as td:
            owner.robot_verifier.diagnostics_dir=Path(td)
            engine=ReportGuidedPacking(owner,[Box('A',1,1,1)])
            self.assertTrue(engine.decide(engine.boxes))
            expected=engine.kept[:]
            self.assertTrue(engine.backtrack())
            engine.restore_best()
            self.assertEqual(engine.kept,expected)
            records=[json.loads(s) for s in (Path(td)/'verified_boxes.jsonl').read_text(encoding='utf-8').splitlines()]
            self.assertEqual([r['box']['id'] for r in records],['A'])

    def test_order_cost_improvement_cannot_reverse_the_row(self):
        from ananno_phase2.robot_report_planner import ReportGuidedPacking
        def verify(items,*a,**k):
            result=motion(items)
            for stage in result['stages']:stage['trajectory'][-1]['time_from_start']=1. if items[0].box.id=='B' else 10.
            return result
        owner=self.owner(verify,sequence_optimization_trials=1,lookahead_depth=0)
        engine=ReportGuidedPacking(owner,[Box('A',1,1,1),Box('B',1,1,1)])
        self.assertTrue(engine.decide(engine.boxes))
        self.assertTrue(engine.decide([engine.boxes[1]]))
        before={p.box.id:(p.point,p.orientation) for p in engine.current}
        engine.optimize_order()
        self.assertEqual([p.box.id for p in engine.current],['A','B'])
        self.assertEqual({p.box.id:(p.point,p.orientation) for p in engine.current},before)
        self.assertEqual([p.box.id for p in engine.kept],['A','B'])
        self.assertEqual(engine.search_counts['sequence_improvements'],0)

    def test_service_exports_report_mode_partial_result_and_all_boxes_are_accounted_for(self):
        from ananno_phase2.workbench_service import run_packing_job,load_result
        owner=self.owner(lambda items,*a,**k:motion(items,False,'B') if items[-1].box.id=='B' else motion(items))
        with TemporaryDirectory() as td:
            root=Path(td);source=root/'boxes.csv';source.write_text('id,length,width,height\nA,1,1,1\nB,1,1,1\n',encoding='utf-8')
            owner.robot_verifier.diagnostics_dir=root/'out'
            with patch('ananno_phase2.workcell_runtime.create_scene_verifier',return_value=(owner.robot_verifier,Path('snapshot.json'),'fake')):
                result=run_packing_job(source,'test',4,2,1,1.,root/'out',algorithm='robot2025',robot_scene_path=root/'fake.json',
                    paper_config=owner.config,approach_config=owner.approach)
            doc=load_result(result['paths']['json'])
            self.assertEqual(doc['robot_diagnostics']['validation_strategy'],'report_guided_tiered_incremental')
            self.assertEqual(doc['summary']['packed_box_count'],1)
            self.assertEqual(doc['summary']['unplaced_box_count'],1)
            self.assertTrue(result['paths']['pallet_report'].exists())

    def test_service_can_skip_layout_draft_and_still_verify_each_box(self):
        from ananno_phase2.workbench_service import run_packing_job
        owner=self.owner(lambda items,*a,**k:motion(items))
        with TemporaryDirectory() as td:
            root=Path(td)
            source=root/'boxes.csv'
            source.write_text('id,length,width,height\n'+''.join(f'{n},1,1,1\n' for n in range(8)),encoding='utf-8')
            with patch('ananno_phase2.workcell_runtime.create_scene_verifier',
                       return_value=(owner.robot_verifier,Path('snapshot.json'),'fake')):
                result=run_packing_job(source,'test',4,2,1,1.,root/'out',algorithm='robot2025',
                    robot_scene_path=root/'fake.json',paper_config=owner.config,approach_config=owner.approach,
                    robot_use_layout_draft=False)
            audit=result['document']['robot_diagnostics']
            self.assertFalse(audit['use_layout_draft'])
            self.assertEqual(audit['tiered_search'].get('draft_pallets',0),0)
            self.assertEqual(result['packed_box_count'],8)
            self.assertEqual(len(audit['motion_verification']['stages']),48)

    def test_nonfinite_input_is_rejected_before_any_screen_or_path(self):
        owner=self.owner(lambda *a,**k:self.fail('invalid input reached planning'))
        with self.assertRaises(ValueError):owner.pack([Box('A',float('inf'),1,1)])
        self.assertEqual(self.events,[])

    def test_timeout_comparing_backup_candidate_retains_first_complete_candidate(self):
        from ananno_phase2.run_control import PackingTimedOut
        from ananno_phase2.packer import PackingCancelled
        for exception,status in ((PackingTimedOut,'timed_out'),(PackingCancelled,'cancelled')):
            with self.subTest(status=status):
                calls=[]
                def verify(items,*a,**k):
                    calls.append(items[:])
                    if len(calls)==2:raise exception('comparison interrupted')
                    return motion(items)
                owner=self.owner(verify)
                result=owner.pack([Box('A',1,1,1)])
                self.assertEqual(len(calls),2)
                self.assertEqual([p.box.id for p in result.placements],['A'])
                self.assertEqual(result.placements[0].point,calls[0][-1].point)
                self.assertEqual(owner.completion_status,status)


if __name__=='__main__':unittest.main()
