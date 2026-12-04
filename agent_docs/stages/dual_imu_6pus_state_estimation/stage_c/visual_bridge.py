"""Consume existing VALID mechanical visual reference, never opens a camera."""
from reuse_c import *
from control import BaseReference

def base_from_visual(current,previous=None):
    if not current.validity:return None
    if current.T_CB is None or current.T_CP is None:raise ValueError('mechanical transforms required')
    T=np.array(current.T_CB);R=T[:3,:3];p=T[:3,3]
    # W is explicitly the fixed camera frame; no invented marker-to-mechanical transform.
    v=omega=None
    if previous is not None and previous.validity:
        dt=(current.host_monotonic_ns-previous.host_monotonic_ns)*1e-9
        if not 0<dt<=.15:raise ValueError('missing/nonmonotonic visual interval')
        v=(p-previous.T_CB[:3,3])/dt
        omega=R.T@log(R@previous.T_CB[:3,:3].T)/dt
    return BaseReference(current.host_monotonic_ns,R,p,v,omega,'external_reference')

def inventory():
    root=HERE.parent/'visual_reference/data/static_20261126_173648_662547';valid=0;frames=0
    for line in (root/'frames.jsonl').open():
        r=json.loads(line);frames+=1;valid+=bool(r.get('validity',False))
    return dict(path=str(root),frames=frames,mechanical_valid_frames=valid,
        usable_as_independent_world_reference=valid>0,role='independent reference; never fitted to E0/M1 or assumed present')
