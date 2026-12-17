"""Offline regression tests. No simulator or external service required."""
import json
from pathlib import Path
import shutil
import tempfile
import unittest

from experiments.head_camera.handoff import canvas, freeze
from tools.verify_native import ARCHIVE, verify_native


class NativeHead(unittest.TestCase):
    def test_capture_to_contact(self):
        self.assertEqual(verify_native(), {"g1_color_a": "24|3|1", "g1_color_b": "34|2|1"})

    def test_rebuild_cloud_inputs(self):
        with tempfile.TemporaryDirectory() as folder:
            records = freeze(ARCHIVE / "run03", Path(folder) / "requests")
            self.assertEqual(len(records), 2)
            for target, _ in records:
                original = ARCHIVE / "native_live" / target.name / "precommit.json"
                self.assertEqual(original.read_bytes(), (target / "precommit.json").read_bytes())

    def test_clock_drift_stops_handoff(self):
        with tempfile.TemporaryDirectory() as folder:
            scene = Path(folder) / "scene"
            shutil.copytree(ARCHIVE / "run03", scene)
            meta = json.loads((scene / "summary.json").read_bytes())
            meta["captures"][-1]["after"]["physics_steps"] += 1
            (scene / "summary.json").write_text(json.dumps(meta))
            with self.assertRaisesRegex(ValueError, "clock advanced"):
                canvas(scene)

    def test_cannot_exchange_physics_results(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder) / "test"
            shutil.copytree(ARCHIVE, root)
            runs = root / "native_physics"
            shutil.copyfile(runs / "g1_color_a/episode/summary.json",
                            runs / "g1_color_b/episode/summary.json")
            with self.assertRaisesRegex(ValueError, "plan binding"):
                verify_native(root)
