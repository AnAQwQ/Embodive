"""Collection-time scripts. Their byte digests are part of the evidence."""
from pathlib import Path
import sys


def enable_x5_scripts():
    """Resolve sibling imports made by the original standalone RoboDojo scripts.

    Limit this compatibility path to the offline verifier and test processes.
    """
    directory = str(Path(__file__).resolve().parent / "x5")
    if directory not in sys.path:
        sys.path.insert(0, directory)
