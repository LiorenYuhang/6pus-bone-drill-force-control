"""Reuse frozen Stage E/D data replay with E1's bounded governor and cache."""
from adapter import *
import importlib.util
spec=importlib.util.spec_from_file_location('stage_e_reference_replay',Path(__file__).resolve().parent.parent/'stage_e/replay.py')
retained=importlib.util.module_from_spec(spec);spec.loader.exec_module(retained)
retained.CoordinatedReference=TimedCoordinatedReference
retained.ActuatorHistory=CachedActuatorHistory
if __name__=='__main__':retained.main()
