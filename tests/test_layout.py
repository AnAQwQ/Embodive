"""Smoke tests for a checkout, including the offline CLI and lab export."""
import json
from pathlib import Path
import re
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from urllib.parse import unquote, urlsplit

from tools.prepare_lab import prepare


ROOT = Path(__file__).resolve().parents[1]


class Layout(unittest.TestCase):
    def test_root_stays_navigable(self):
        misplaced = sorted(p.name for p in ROOT.iterdir() if p.is_file() and
                           p.suffix.lower() in {".py", ".ipynb", ".html", ".mp4", ".log", ".jsonl",
                                                ".mov", ".zip", ".npy", ".npz", ".pt", ".usdc"})
        self.assertEqual(misplaced, [], "Move scripts, demos and raw runs to their project directories")

    def test_docs_point_to_files_in_checkout(self):
        docs = [*ROOT.glob("README*.md"), *(ROOT / "docs").glob("*.md"),
                *(ROOT / "experiments").rglob("README*.md")]
        for doc in docs:
            body = doc.read_text(encoding="utf8")
            for ref in re.findall(r'\]\(([^)]+)\)|(?:src|href|srcset)="([^"]+)"', body):
                url = urlsplit(ref[0] or ref[1])
                if url.scheme or url.netloc or not url.path:
                    continue
                path = (doc.parent / unquote(url.path)).resolve()
                with self.subTest(doc=doc.name, target=path.name):
                    self.assertTrue(path.is_relative_to(ROOT) and path.exists(), path)

    def test_entry_points(self):
        cmd = [sys.executable, "-B", "-m", "embodive"]
        replay = json.loads(subprocess.check_output(cmd + ["replay"], cwd=ROOT))
        self.assertEqual(replay["recorded_handoffs"]["g1_color_b"], "34|2|1")
        cmd.insert(1, "-S")  # timing stays independent of third-party packages
        report = json.loads(subprocess.check_output(cmd + ["timing", "--json"], cwd=ROOT))
        self.assertEqual(len(report["g1_repeats"]["rows"]), 4)

    def test_lab_export_preserves_frozen_sources(self):
        with TemporaryDirectory() as tmp:
            dest = prepare(Path(tmp) / "simulation")
            for group in ["g1", "x5", "cloud", "scheduling"]:
                for src in (ROOT / "experiments" / group).glob("*.py"):
                    if src.name != "__init__.py":
                        self.assertEqual(src.read_bytes(), (dest / src.name).read_bytes())
            subprocess.run([sys.executable, "-B", "g1_timed.py"], cwd=dest,
                           check=True, stdout=subprocess.PIPE)
            subprocess.run([sys.executable, "-B", "-c",
                            "import real_batch, cloud_campaign, run_cloud, g1_bins, x5_suite, "
                            "embodive.bridge, trace_chunks; real_batch.prepare('g1_color_a')"],
                           cwd=dest, check=True)
            self.assertFalse((dest / "experiment").exists())
            demo = json.loads(subprocess.check_output(
                [sys.executable, "-B", "-S", "-m", "embodive.temporal"], cwd=dest))
            self.assertEqual(demo["visible_swap"]["KEEP"]["decision"], "middle")
            self.assertEqual(demo["covered_swap"]["KEEP"]["decision"], "hold")
            self.assertEqual(demo["covered_swap"]["RETRY"]["decision"], "left")
            self.assertEqual(demo["covered_swap"]["OTHER"]["allowed"], ["right"])
            self.assertFalse(demo["covered_swap"]["FIRST_OTHER"]["allowed"])
            for task in ("g1_color_a", "g1_color_b"):
                run = dest / "head_camera" / task
                episode = run / "results/episode"
                self.assertFalse((episode / "started.json").exists())
                for name in ("plan.json", "request.json"):
                    source = ROOT / "evidence/g1_head01/native_physics" / task / "episode" / name
                    self.assertEqual(source.read_bytes(), (episode / name).read_bytes())
                subprocess.run([sys.executable, "-B", "-c",
                                "from pathlib import Path; import g1_bins; "
                                "g1_bins.bind(Path('source'))"], cwd=run, check=True)
            with self.assertRaises(FileExistsError):
                prepare(dest)
