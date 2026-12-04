"""Compose fixed Stage A with measured Stage B; never optimize the A anchor."""
import argparse,json
from pathlib import Path
import numpy as np
from common import save


def build(a,b,a_path,b_path):
    if not b.get('optimizer_success') or b.get('T_B_IB') is None:
        raise ValueError('Stage B has no identified Base transform')
    required=['gyro_bias_B','accel_bias_B','gyro_bias_P','accel_bias_P']
    if any(b.get(k) is None for k in required):raise ValueError('missing individual calibrated bias')
    T=np.asarray(b['T_B_IB'],float)
    bundle=dict(status='measured',C_B_IB=T[:3,:3],l_B_m=T[:3,3],C_P_IP=a['C_P_IP'],l_P_m=a['l_P_m'],
        biases={k:b[k] for k in required},
        time_offsets_s=dict(platform_to_fk=a['effective_host_offset_P_to_FK_s'],
            platform_to_base=b['effective_host_offset_P_to_B_s'],base_to_fk=b['base_composition']['effective_host_offset_B_to_FK_s']),
        provenance=dict(stage_A=str(a_path),stage_B=str(b_path),stage_A_acceptance='user confirms independent metrology; fixed known anchor, not optimized in B',
            stage_B_method='rigid-pair gyro/accel calibration and measured fixed FK composition',
            coordinate_convention='T_A_C maps C coordinates into A',device_clock_offsets='unavailable; effective host offsets only'),
        validation=b['metrics'],base_uncertainty=b['base_composition'],calibration_complete=True)
    return bundle


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--stage-a',required=True,type=Path);p.add_argument('--stage-b',required=True,type=Path);p.add_argument('--out',required=True,type=Path);x=p.parse_args()
    if x.out.exists():raise FileExistsError(x.out)
    a=json.loads(x.stage_a.read_text());b=json.loads(x.stage_b.read_text());save(x.out,build(a,b,x.stage_a.resolve(),x.stage_b.resolve()))
