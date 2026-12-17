"""Stage a fresh simulator workspace with the filenames used at collection."""
from pathlib import Path
import hashlib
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
    for name in ("g1_input.jpg", "end_a.jpg", "end_b.jpg", "end_open.jpg"):
        copy_verified(ROOT / "media" / name, work / "media" / name)
    for file in (ROOT / "evidence").rglob("*"):
        if file.is_file():
            copy_verified(file, work / file.relative_to(ROOT))
    return work
