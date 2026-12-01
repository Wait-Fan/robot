from pathlib import Path
from tempfile import TemporaryDirectory
from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from ananno_phase2 import pallet_report
from ananno_phase2.paper_config import PaperConfig
from ananno_phase2.robot_approach import ApproachConfig
from tests.test_progressive_results import motion

class FinalPalletReportTests(unittest.TestCase):
    def run_job(self,root,fail_last=True,**options):
        from ananno_phase2.workbench_service import run_packing_job
        source=root/'boxes.csv';source.write_text('id,length,width,height\nA,1,1,1\nB,1,1,1\nC,1,1,1\n',encoding='utf-8')
        out=root/'out'
        def verify(items,*a,**kw):return motion(items,False,'C') if fail_last and items[-1].box.id=='C' else motion(items)
        verifier=SimpleNamespace(config={},verify=verify,diagnostics_dir=out)
        with patch('ananno_phase2.workcell_runtime.create_scene_verifier',return_value=(verifier,Path('snapshot.json'),'fake')):
            return run_packing_job(source,'test',2,1,1,1,out,algorithm='robot2025',robot_scene_path=root/'scene.json',
                paper_config=replace(PaperConfig(),com_deviation_fraction=.5),approach_config=ApproachConfig('+Z',outside_side='-Y'),**options)

    def test_late_cancellation_is_not_labeled_normal_completion(self):
        from ananno_phase2.robot_boxwise import BoxwisePacking
        stopped=[False];original=BoxwisePacking.finish
        def finish(*args,**kwargs):
            result=original(*args,**kwargs);stopped[0]=True;return result
        with TemporaryDirectory() as td,patch.object(BoxwisePacking,'finish',finish):
            result=self.run_job(Path(td),fail_last=False,cancelled=lambda:stopped[0])
            self.assertEqual(result['completion_status'],'cancelled')
            self.assertFalse(result['document']['computation_finished'])

    def test_normal_end_exports_success_and_failed_last_pallet_without_stop(self):
        with TemporaryDirectory() as td:
            result=self.run_job(Path(td));doc=result['document']
            self.assertEqual(result['completion_status'],'partial');self.assertTrue(doc['computation_finished'])
            outcomes=doc['pallet_outcomes'];self.assertEqual([r['status'] for r in outcomes],['verified','failed'])
            self.assertEqual(outcomes[1]['box_id'],'C');self.assertTrue(outcomes[1]['file'])
            self.assertTrue(result['paths']['pallet_report'].exists())
            self.assertEqual(doc['summary']['packed_box_count'],2);self.assertEqual(doc['summary']['unplaced_box_count'],1)

    def test_failed_attempt_for_box_that_later_succeeded_is_not_final_failed_pallet(self):
        doc={'pallets':[{'pallet_index':1,'box_count':1,'volume_utilization':.2}], 'unplaced_items':[],
             'robot_diagnostics':{'joint_trajectory_verified':True,'failure_layouts':[{'source_pallet':1,'box_id':'A','file':'failed.json'}]}}
        rows=pallet_report.pallet_outcomes(doc)
        self.assertEqual([r['status'] for r in rows],['verified'])

    def test_gui_lists_failed_pallet_and_preview_keeps_success_view(self):
        from PyQt5 import QtWidgets as W
        from ananno_phase2.qt_workbench import PackingWorkbench
        app=W.QApplication.instance() or W.QApplication([])
        with TemporaryDirectory() as td:
            result=self.run_job(Path(td));window=PackingWorkbench()
            try:
                window.load_result_file(result['paths']['json']);original=window.document
                self.assertEqual(window.pallet_outcomes_table.rowCount(),2)
                window.show_pallet_outcome(1,0)
                self.assertIs(window.document,original);self.assertEqual(window.document['summary']['packed_box_count'],2)
                self.assertTrue(window._failure_preview.isVisible());window._failure_preview.close()
            finally:window.close()
