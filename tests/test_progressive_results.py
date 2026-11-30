from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import json
import unittest
from unittest.mock import patch

from ananno_phase2.models import Box,Pallet
from ananno_phase2.paper_config import PaperConfig
from ananno_phase2.paper_layers import LayerBuildResult
from ananno_phase2.robot_approach import ApproachConfig
from ananno_phase2.robot_pipeline import RobotTwoPhasePacker
from ananno_phase2.run_control import PackingTimedOut

OPS=('approach_pick','pick','lift','transfer','place','retreat')
def motion(items,passed=True,failed=None):
    prefix=items if passed else items[:next((i for i,p in enumerate(items) if p.box.id==failed),0)]
    stages=[{'box_id':p.box.id,'pallet':p.pallet_index+1,'operation':op,
             'trajectory':[{'time_from_start':0.,'positions':[0.]*6}]} for p in prefix for op in OPS]
    return dict(passed=passed,status='verified' if passed else 'unverified',reason='' if passed else 'path_budget_exhausted',
        box_id=failed,failed_operation='transfer',directions_by_box=[{'box_id':p.box.id,'pallet':p.pallet_index+1} for p in prefix],
        stages=stages,verified_prefix_stages=stages,verified_prefix_boxes=len(prefix),estimated_motion_seconds=0.,assumptions=[])

class ProgressiveResultTests(unittest.TestCase):
    def test_native_timeout_preserves_active_verified_snapshot_without_replanning(self):
        import importlib.util,sys
        # Exercise wrapper control flow without native DLLs or a robot model.
        path=Path(__file__).resolve().parents[1]/'src/ananno_phase2/robot_offline.py'
        spec=importlib.util.spec_from_file_location('ananno_phase2._snapshot_unit_test',path)
        module=importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules,{'ananno_phase2.ec66_model':SimpleNamespace(EC66Model=object,pose_matrix=None,_rotvec=None)}):
            spec.loader.exec_module(module)
        OfflineRobotVerifier=module.OfflineRobotVerifier
        verifier=OfflineRobotVerifier.__new__(OfflineRobotVerifier);items=[object()];report={'status':'unverified'}
        def interrupt(*args,**kwargs):
            verifier._live_snapshot=lambda:(report,items);raise PackingTimedOut('deadline')
        with patch('ananno_phase2.robot_verification_cache.verify_pallets',side_effect=interrupt):
            with self.assertRaises(PackingTimedOut) as caught:verifier.verify(items,None,None)
        self.assertIs(caught.exception.motion_report,report);self.assertIs(caught.exception.placements,items)
        self.assertIsNone(verifier._live_snapshot)

    def setup_packer(self,verify):
        cfg=replace(PaperConfig(),com_deviation_fraction=.5,max_pallets=10)
        v=SimpleNamespace(config={},verify=verify)
        return RobotTwoPhasePacker(Pallet(3,1,1),cfg,ApproachConfig('+Z',outside_side='-Y'),robot_verifier=v,progressive=True,incremental=False)

    def run_empty_phase1(self,packer,boxes):
        with patch('ananno_phase2.robot_pipeline.RobotLayerBuilder.build',return_value=LayerBuildResult([],boxes,0,{})):
            return packer.pack(boxes)

    def test_successful_pallet_is_never_planned_again_after_later_failure(self):
        calls=[]
        def verify(items,*a,**kw):
            calls.append([p.box.id for p in items])
            if 'D' in calls[-1]:return motion(items,False,'D')
            return motion(items)
        packer=self.setup_packer(verify);boxes=[Box(x,1,1,1) for x in 'ABCDEF']
        result=self.run_empty_phase1(packer,boxes)
        self.assertEqual(sum('A' in c for c in calls),1)
        self.assertEqual({p.box.id for p in result.placements},{'A','B','C','E','F'})
        self.assertEqual([u.box.id for u in result.unplaced],['D'])
        self.assertEqual(packer.completion_status,'partial')
        self.assertLessEqual(sum('D' in c for c in calls),2)

    def test_successful_prefix_is_kept_and_underfilled_pallet_is_allowed(self):
        def verify(items,*a,**kw):return motion(items,False,'C') if any(p.box.id=='C' for p in items) else motion(items)
        packer=self.setup_packer(verify)
        result=self.run_empty_phase1(packer,[Box(x,1,1,1) for x in 'ABCD'])
        self.assertEqual({p.box.id for p in result.placements},{'A','B','D'})
        self.assertTrue(packer.robot_diagnostics['verified_subset_only'])
        self.assertEqual(len(result.placements)+len(result.unplaced),4)

    def test_definite_rejection_also_retains_safe_prefix_and_reassigns_tail(self):
        def verify(items,*a,**kw):
            report=motion(items,False,'C') if any(p.box.id=='C' for p in items) else motion(items)
            if not report['passed']:report.update(status='rejected',reason='all_allowed_open_sides_blocked')
            return report
        packer=self.setup_packer(verify)
        result=self.run_empty_phase1(packer,[Box(x,1,1,1) for x in 'ABCD'])
        self.assertEqual({p.box.id for p in result.placements},{'A','B','D'})
        self.assertEqual([u.box.id for u in result.unplaced],['C'])

    def test_rejected_prefix_uses_execution_order_when_geometry_order_differs(self):
        calls=[]
        def verify(items,*a,**kw):
            calls.append([p.box.id for p in items])
            report=motion(items,False,'A') if any(p.box.id=='A' for p in items) else motion(items)
            if not report['passed']:report.update(status='rejected',reason='all_allowed_open_sides_blocked')
            return report
        cfg=replace(PaperConfig(),com_deviation_fraction=.5,max_pallets=10)
        owner=RobotTwoPhasePacker(Pallet(4,3,3),cfg,ApproachConfig('+Z',outside_side='-Y'),
            robot_verifier=SimpleNamespace(config={},verify=verify),progressive=True,incremental=False)
        boxes=[Box('A',2,2,1),Box('B',2,1,1),Box('C',2,1,1)]
        result=self.run_empty_phase1(owner,boxes)
        self.assertEqual(calls[0],['C','A','B'])
        self.assertEqual(sum('C' in c for c in calls),1)
        self.assertIn('C',{p.box.id for p in result.placements})

    def test_timeout_retains_completed_pallet_and_conserves_all_boxes(self):
        count=[0]
        def verify(items,*a,**kw):
            count[0]+=1
            if count[0]>1:raise PackingTimedOut('deadline')
            return motion(items)
        packer=self.setup_packer(verify)
        result=self.run_empty_phase1(packer,[Box(x,1,1,1) for x in 'ABCD'])
        self.assertEqual(len(result.placements),3);self.assertEqual(len(result.unplaced),1)
        self.assertEqual(packer.completion_status,'timed_out')
        self.assertFalse(packer.robot_diagnostics['packing_completed'])

    def test_timeout_can_retain_only_complete_operations_of_active_pallet(self):
        def verify(items,*a,**kw):
            exc=PackingTimedOut('deadline');exc.motion_report=motion(items,False,'C');exc.placements=items;raise exc
        packer=self.setup_packer(verify)
        result=self.run_empty_phase1(packer,[Box(x,1,1,1) for x in 'ABC'])
        self.assertEqual([p.box.id for p in result.placements],['A','B'])
        self.assertEqual([u.box.id for u in result.unplaced],['C'])

    def test_failed_layout_is_separate_from_verified_plan_and_loadable(self):
        from ananno_phase2.workbench_service import load_result
        with TemporaryDirectory() as td:
            def verify(items,*a,**kw):return motion(items,False,items[0].box.id)
            packer=self.setup_packer(verify);packer.robot_verifier.diagnostics_dir=Path(td)
            result=self.run_empty_phase1(packer,[Box('A',1,1,1)])
            self.assertFalse(result.placements)
            record=packer.robot_diagnostics['failure_layouts'][-1]
            doc=load_result(Path(td)/record['file'])
            self.assertTrue(doc['diagnostic_only']);self.assertFalse(doc['packing_completed'])
            self.assertEqual(doc['pallets'][0]['packed_items'][0]['id'],'A')
            self.assertEqual(doc['pallets'][0]['packed_items'][0]['validation_status'],'failed')

    def test_complete_result_still_requires_all_boxes_and_verified_pallets(self):
        packer=self.setup_packer(lambda items,*a,**kw:motion(items))
        result=self.run_empty_phase1(packer,[Box(x,1,1,1) for x in 'ABCD'])
        self.assertEqual(packer.completion_status,'completed');self.assertEqual(len(result.placements),4)
        self.assertEqual(result.unplaced,[]);self.assertTrue(packer.robot_diagnostics['packing_completed'])

    def test_invalid_prefix_with_missing_retreat_is_never_kept(self):
        def verify(items,*a,**kw):
            report=motion(items,False,'B');report['verified_prefix_stages']=report['stages'][:-1];return report
        packer=self.setup_packer(verify)
        result=self.run_empty_phase1(packer,[Box(x,1,1,1) for x in 'AB'])
        self.assertEqual(len(result.placements),0)
        self.assertEqual(len(result.unplaced),2)

    def test_phase1_verified_prefix_survives_deadline_before_residual_planning(self):
        from ananno_phase2.models import Placement,Point3D
        boxes=[Box(x,1,1,1) for x in 'ABC']
        source=[Placement(b,0,Point3D(i,0,0),b.orientations()[0],i+1) for i,b in enumerate(boxes)]
        calls=[0]
        def verify(items,*a,**kw):
            calls[0]+=1
            if calls[0]==1:return motion(items,False,'C')
            raise PackingTimedOut('deadline')
        packer=self.setup_packer(verify)
        raw=LayerBuildResult(source,[],1,{'layer_placements':[]})
        with patch('ananno_phase2.paper_layers.PaperLayerBuilder.build',return_value=raw):result=packer.pack(boxes)
        self.assertEqual({p.box.id for p in result.placements},{'A','B'})
        self.assertEqual([u.box.id for u in result.unplaced],['C'])
        self.assertEqual(packer.completion_status,'timed_out')

if __name__=='__main__':unittest.main()


class PartialPublishingTests(unittest.TestCase):
    def test_diagnostic_card_opens_at_failed_box_not_occluding_unverified_tail(self):
        from PyQt5 import QtWidgets as W
        from ananno_phase2.qt_widgets import PalletCard
        from ananno_phase2.io import write_packing_plan_json
        from ananno_phase2.models import Placement,Point3D,PackingResult
        app=W.QApplication.instance() or W.QApplication([])
        boxes=[Box(x,1,1,1) for x in 'ABC']
        items=[Placement(b,0,Point3D(i,0,0),b.orientations()[0],i+1) for i,b in enumerate(boxes)]
        pallet=write_packing_plan_json(None,PackingResult(items,[],Pallet(3,1,1)))['pallets'][0]
        pallet.update(diagnostic_only=True,diagnostic_step=2)
        card=PalletCard(pallet)
        self.assertEqual(card.step,2);card.close()

    def test_service_exports_timed_out_subset_json_csv_png(self):
        from ananno_phase2.workbench_service import run_packing_job,load_result
        with TemporaryDirectory() as td:
            root=Path(td);source=root/'boxes.csv';out=root/'out'
            source.write_text('id,length,width,height\nA,1,1,1\nB,1,1,1\nC,1,1,1\nD,1,1,1\n',encoding='utf-8')
            count=[0]
            def verify(items,*a,**kw):
                count[0]+=1
                if count[0]>1:raise PackingTimedOut('test deadline')
                return motion(items)
            verifier=SimpleNamespace(config={},verify=verify,diagnostics_dir=out)
            with patch('ananno_phase2.workcell_runtime.create_scene_verifier',return_value=(verifier,Path('snapshot.json'),'abc')), \
                 patch('ananno_phase2.robot_pipeline.RobotLayerBuilder.build',side_effect=lambda boxes:LayerBuildResult([],boxes,0,{})):
                result=run_packing_job(source,'test',3,1,1,1.,out,algorithm='robot2025',robot_scene_path=root/'scene.json',
                    paper_config=replace(PaperConfig(),com_deviation_fraction=.5),approach_config=ApproachConfig('+Z',outside_side='-Y'))
            for path in result['paths'].values():self.assertTrue(Path(path).is_file())
            doc=load_result(result['paths']['json'])
            self.assertEqual(doc['summary']['packed_box_count'],1);self.assertEqual(doc['summary']['unplaced_box_count'],3)
            self.assertEqual(doc['completion_status'],'timed_out');self.assertFalse(doc['packing_completed'])
            status=json.loads((out/'run_status.json').read_text(encoding='utf-8'))
            self.assertEqual(status['status'],'timed_out');self.assertFalse(status['completed'])

    def test_monitor_does_not_report_partial_as_completed(self):
        from ananno_phase2.run_control import monitored_job
        @monitored_job
        def job(dataset,output_dir,*,max_seconds=1.,log=None,progress=None,cancelled=None):
            log('test');return {'completion_status':'partial'}
        with TemporaryDirectory() as td:
            result=job('fake.csv',td)
            status=json.loads((Path(td)/'run_status.json').read_text(encoding='utf-8'))
            self.assertEqual(status['status'],'partial');self.assertFalse(status['completed'])

    def test_gui_partial_result_has_partial_status_and_failure_preview(self):
        from PyQt5 import QtWidgets as W
        from ananno_phase2.qt_workbench import PackingWorkbench
        from ananno_phase2.io import write_packing_plan_json
        from ananno_phase2.models import PackingResult,UnplacedItem
        app=W.QApplication.instance() or W.QApplication([])
        with TemporaryDirectory() as td:
            path=Path(td)/'result.json'
            doc=write_packing_plan_json(path,PackingResult([],[UnplacedItem(Box('A',1,1,1),'failed')],Pallet(3,1,1)))
            doc.update(packing_completed=False,completion_status='partial',robot_diagnostics={'failure_layouts':[{'file':'failed_layout_001.json'}]})
            path.write_text(json.dumps(doc),encoding='utf-8')
            window=PackingWorkbench();window._job_start_view_revision=window._view_revision
            window._on_result({**doc['summary'],'paths':{'json':path},'document':doc,'algorithm_seconds':1.,'elapsed_seconds':1.,'completion_status':'partial'})
            self.assertIn('部分',window.progress_text.text());self.assertNotEqual(window.progress_bar.value(),100)
            self.assertFalse(window.failure_layout_button.isHidden());window.close()

