"""Isolated G2.2 imports. Importing does not initialize ROS or serial."""
import sys
from pathlib import Path

STAGE = Path(__file__).resolve().parent
ROOT = STAGE.parents[3]
sys.path.insert(0, str(STAGE.parent / "stage_g21"))
sys.path.insert(0, str(STAGE.parent / "stage_g2"))
sys.path.insert(0, str(STAGE.parent / "stage_g"))
sys.path.insert(0, str(STAGE.parent / "stage_e1"))
sys.path.insert(0, str(STAGE.parent / "stage_e"))
sys.path.insert(0, str(STAGE.parent / "stage_d"))
sys.path.insert(0, str(STAGE.parent / "stage_c"))
import bootstrap21
from bootstrap21 import *

