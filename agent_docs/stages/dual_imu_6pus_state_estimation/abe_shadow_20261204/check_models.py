"""Verify estimator parity against frozen study entry points."""
from argparse import ArgumentParser
from pathlib import Path

import numpy as np

from benchmark import QUIET
from evaluate_velocity import acquisition, replay
from extended import CASES, shadow_replay
from final_validation import FINAL
from scenarios import calibration

from pus6_abe_shadow.core import make_models
from pus6_abe_shadow.record import write_json


def run(out):
    cal,geo=calibration()
    algorithms=make_models(cal,geo)
    for m in algorithms.values():
        default=m.geometry.baseline.kin
        cfg=geo['geometry']
        np.testing.assert_allclose(default.base_anchors,cfg['base_anchors_m'],atol=1e-14,rtol=0.)
        np.testing.assert_allclose(default.platform_anchors_body,cfg['platform_anchors_body_m'],atol=1e-14,rtol=0.)
        np.testing.assert_allclose(default.strut_length,cfg['strut_length_m'],atol=1e-14,rtol=0.)
    max_difference={}
    for key in ('sweep_with_scan_and_clock','reversal_with_play'):
        imu,joints,t,q,qb0,*_=acquisition(CASES[key],cal)
        q=q[t<12]
        choices=dict(A=None,B=None,E=FINAL)
        before=replay(imu,joints,q,qb0,cal,geo,choices,QUIET)
        installed=shadow_replay(imu,joints,q,qb0,cal,geo,choices,QUIET)
        result={}
        for name in choices:
            largest=0.
            for a,b in zip(before[name],installed[name]):
                assert a['valid']==b['valid']
                if not a['valid']:
                    continue
                assert a['anchor_cycle']==b['anchor_cycle']
                for key2 in ('r_wp','r_bp','p_bp_m','v_bp_m_s'):
                    diff=np.max(abs(np.asarray(a[key2])-b[key2]))
                    np.testing.assert_allclose(a[key2],b[key2],atol=1e-13,rtol=1e-10)
                    largest=max(largest,float(diff))
            result[name]=largest
        max_difference[key]=dict(queries=len(q),max_output_coordinate_difference=result)
    write_json(out,dict(hardware_write_count=0,geometry_agrees=True,checks=max_difference))


if __name__=='__main__':
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('--out',type=Path,required=True)
    args=cli.parse_args()
    if args.out.exists():
        cli.error('output already exists')
    run(args.out)
