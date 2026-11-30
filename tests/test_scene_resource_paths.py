from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from ananno_phase2 import robot_profiles


class SceneResourcePathTests(unittest.TestCase):
    def test_copied_recovery_snapshot_resolves_same_model_without_editing_snapshot(self):
        with TemporaryDirectory() as td:
            root=Path(td);model=root/'robot_models/fanuc_r2000ic_support/urdf/r2000ic210l.urdf'
            model.parent.mkdir(parents=True);model.write_text('same model',encoding='utf-8')
            scene=root/'output/results/run/recovered_preview/robot_scene_snapshot.json'
            scene.parent.mkdir(parents=True);raw=b'{"urdf":"../../../robot_models/fanuc_r2000ic_support/urdf/r2000ic210l.urdf"}'
            scene.write_bytes(raw)
            found=robot_profiles.resolve_scene_resource(scene,'../../../robot_models/fanuc_r2000ic_support/urdf/r2000ic210l.urdf')
            self.assertEqual(found,model.resolve());self.assertEqual(scene.read_bytes(),raw)

    def test_valid_explicit_relative_reference_is_not_replaced_by_project_model(self):
        with TemporaryDirectory() as td:
            root=Path(td);local=root/'custom/model.urdf';local.parent.mkdir();local.write_text('custom')
            scene=root/'scene.json';scene.write_text('{}')
            self.assertEqual(robot_profiles.resolve_scene_resource(scene,'custom/model.urdf',root),local.resolve())

    def test_missing_absolute_reference_stays_an_error(self):
        with TemporaryDirectory() as td:
            root=Path(td);model=root/'robot_models/pkg/model.urdf';model.parent.mkdir(parents=True);model.write_text('other')
            with self.assertRaises(FileNotFoundError):robot_profiles.resolve_scene_resource(root/'scene.json',root/'absent/model.urdf',root)

    def test_unknown_reference_is_not_guessed_by_filename(self):
        with TemporaryDirectory() as td:
            root=Path(td);(root/'model.urdf').write_text('model')
            with self.assertRaises(FileNotFoundError):robot_profiles.resolve_scene_resource(root/'scene.json','missing/model.urdf',root)

    def test_traversal_after_model_marker_is_not_relocated(self):
        with TemporaryDirectory() as td:
            root=Path(td);(root/'secret.urdf').write_text('model')
            with self.assertRaises(FileNotFoundError):robot_profiles.resolve_scene_resource(root/'output/a/scene.json','robot_models/../secret.urdf',root)

if __name__=='__main__':unittest.main()
