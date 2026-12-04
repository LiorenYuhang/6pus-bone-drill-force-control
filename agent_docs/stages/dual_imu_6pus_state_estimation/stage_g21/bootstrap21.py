"""Isolated G2.1 imports. Importing does not initialize ROS or serial."""
import sys
from pathlib import Path
STAGE=Path(__file__).resolve().parent
ROOT=STAGE.parents[3]
sys.path.insert(0,str(STAGE.parent/'stage_g2'))
import g2_bootstrap

