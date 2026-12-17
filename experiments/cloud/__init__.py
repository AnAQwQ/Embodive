"""Read the original answer formats without starting a transport or login."""
import sys
from pathlib import Path

# The recorded scripts use top-level sibling imports. Keep their bytes intact
# and expose just the offline interface in a normal checkout.
_directory = Path(__file__).resolve().parent
sys.path.insert(0, str(_directory))
try:
    from channel import FirstText
    from real_batch import contract as _contract, parse_partition, parse_point
    from run_cloud import batch, trial_list, workspace
finally:
    sys.path.remove(str(_directory))


def contract(name):
    """Return the G1 example image and the original simulation instruction."""
    path, instruction = _contract(name)
    return _directory.parents[1] / path.relative_to(_directory), instruction
