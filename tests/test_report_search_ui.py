import unittest
from tempfile import TemporaryDirectory
from pathlib import Path
from PyQt5 import QtWidgets as W


class ReportSearchUiTests(unittest.TestCase):
    def test_report_search_controls_preserve_values_and_edit_only_selected_setting(self):
        from ananno_phase2.workcell_editor import WorkcellEditor
        app=W.QApplication.instance() or W.QApplication([])
        editor=WorkcellEditor(Path(__file__).resolve().parents[1])
        try:
            depth=editor.findChild(W.QSpinBox,'reportLookaheadDepth')
            self.assertIsNotNone(depth)
            depth.setValue(3)
            editor.findChild(W.QSpinBox,'reportBacktrackLimit').setValue(1)
            with TemporaryDirectory() as td:
                path=Path(td)/'scene.json';editor.save_scene(path)
                other=WorkcellEditor(Path(__file__).resolve().parents[1],scene_path=path)
                try:
                    self.assertEqual(other.findChild(W.QSpinBox,'reportLookaheadDepth').value(),3)
                    self.assertEqual(other.findChild(W.QSpinBox,'reportBacktrackLimit').value(),1)
                    self.assertEqual(other.box_budget.value(),30)
                finally:other.close();other.deleteLater();app.processEvents()
        finally:editor.close();editor.deleteLater();app.processEvents()


if __name__=='__main__':unittest.main()
