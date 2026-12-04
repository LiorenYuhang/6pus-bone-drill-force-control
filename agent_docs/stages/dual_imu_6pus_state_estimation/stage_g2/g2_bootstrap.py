"""Stage G2 local imports; importing this file does not start nodes or ports."""
import sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[4]
STAGE_G2=Path(__file__).resolve().parent
sys.path.insert(0,str(STAGE_G2.parent/'stage_g'))
import bootstrap

