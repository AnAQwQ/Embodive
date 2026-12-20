"""Stage a fresh simulator workspace with the filenames used at collection."""
from pathlib import Path
import hashlib
import json
import shutil

ROOT = Path(__file__).resolve().parents[1]


def copy_verified(source, dest):
    if source.is_symlink() or not source.is_file():
        raise ValueError(f"Expected a regular file at {source}")
    dest.parent.mkdir(parents=True, exist_ok=True)
    if dest.exists():
        raise FileExistsError(dest)
    shutil.copy2(source, dest)
    with source.open("rb") as original, dest.open("rb") as staged:
        if hashlib.file_digest(original, "sha256").digest() != hashlib.file_digest(staged, "sha256").digest():
            raise OSError(f"Copy verification failed for {dest.name}")


def stage_head_replays(work):
    """Rebuild the exact native-camera executors with relative, private lab paths."""
    from experiments.head_camera.execute_native import adapt
    from .verify_native import verify_native

    records = work / "evidence" / "g1_head01"
    planner = (work / "g1_bins.py").read_text(encoding="utf8")
    if planner.count("source_dir=str(source)") != 1:
        raise ValueError("Review the G1 planner before exporting")
    scripts = {
        "g1_bins.py": planner.replace("source_dir=str(source)", 'source_dir="source"'),
        "g1_bins_sim.py": adapt((work / "g1_bins_sim.py").read_text(encoding="utf8")),
    }
    for task in verify_native(records):
        trial = records / "native_physics" / task
        score = json.loads((trial / "physics.json").read_bytes())
        root = work / "head_camera" / task
        root.mkdir(parents=True)
        for filename, source in scripts.items():
            raw = source.encode("utf8")
            key = "planner_sha256" if filename == "g1_bins.py" else "executor_sha256"
            if hashlib.sha256(raw).hexdigest() != score[key]:
                raise ValueError(f"{filename} changed since the archived run")
            (root / filename).write_bytes(raw)
        for filename in ("summary.json", "precommit.json"):
            copy_verified(records / "native_live" / task / filename, root / "source" / filename)
        for filename in ("request.json", "plan.json"):
            relative = Path("results/episode") / filename
            copy_verified(trial / "episode" / filename, root / relative)


def prepare(directory):
    """Preserve the sibling imports and relative data paths of the lab scripts."""
    work = directory.resolve()
    if work.is_relative_to(ROOT):
        raise ValueError("Place the lab workspace outside the source checkout")
    work.mkdir(mode=0o700, parents=True, exist_ok=False)
    for group in ("cloud", "g1", "x5", "scheduling"):
        for script in (ROOT / "experiments" / group).glob("*.py"):
            if script.name != "__init__.py":
                copy_verified(script, work / script.name)
    for name in ("__init__.py", "bridge.py", "motion.py", "draw.py", "table.py"):
        copy_verified(ROOT / "embodive" / name, work / "embodive" / name)
    for name in ("__init__.py", "__main__.py", "association.py", "session.py"):
        path = Path("embodive", "temporal", name)
        copy_verified(ROOT / path, work / path)
    for name in ("g1_input.jpg", "end_a.jpg", "end_b.jpg", "end_open.jpg"):
        copy_verified(ROOT / "media" / name, work / "media" / name)
    for file in (ROOT / "evidence").rglob("*"):
        if file.is_file():
            copy_verified(file, work / file.relative_to(ROOT))
    stage_head_replays(work)
    return work
