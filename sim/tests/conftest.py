import pathlib
import sys

SIM_DIR = pathlib.Path(__file__).resolve().parents[1]
REPO_DIR = SIM_DIR.parent
sys.path.insert(0, str(SIM_DIR))
