"""LunaSIM: a GPU simulator of the Lunabotics arena for LANCE."""

from pathlib import Path

__version__ = '0.6.0'

PACKAGE_DIR = Path(__file__).resolve().parent
# The checkout root. Its parent is the LANCE workspace `src/` when LunaSIM is
# used as the lance-2026 submodule, where csm-sim sits next to it.
REPO_DIR = PACKAGE_DIR.parent
SCENARIO_DIR = PACKAGE_DIR / 'scenarios'
