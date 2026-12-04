"""Round-trip the saved Stage C contract into the existing UnifiedState type."""
from reuse_c import *

def from_archive(archive,index):
    C=archive['covariance'][index]
    return UnifiedState(state_stamp=int(archive['stamp_ns'][index]),
        publish_stamp=int(archive['publish_stamp_ns'][index]),r_BP_m=archive['p'][index],
        R_BP=Rotation.from_quat(archive['q_xyzw'][index]).as_matrix(),
        rdot_BP_m_s=archive['v'][index],omega_rel_B_rad_s=archive['omega'][index],
        covariance=C if np.isfinite(C).all() else None,quality=str(archive['quality'][index]),
        data_age={k:None if not np.isfinite(v) else float(v) for k,v in zip(['gB','gP','aB','aP','fk_ms'],archive['data_age_ms'][index])},
        measurement_validity=dict(zip(['kinematic','inertial','world_translation'],map(bool,archive['measurement_validity'][index]))),
        source='Stage_C_causal_mechanical_complementary_observer')
