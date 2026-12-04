"""Retained G2 calibrated dual-IMU estimator wrapper for stage_g22."""
import bootstrap22
import runpy
if __name__ == '__main__':
    runpy.run_path(str(bootstrap22.STAGE.parent / 'stage_g2/estimator.py'), run_name='__main__')
