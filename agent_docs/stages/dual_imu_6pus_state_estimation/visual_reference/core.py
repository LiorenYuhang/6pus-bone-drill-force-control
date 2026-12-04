"""RGB-only AprilTag board reference. T_AB maps coordinates B into A; SI units."""
import json
from pathlib import Path
import cv2
import numpy as np
import yaml

DICTIONARY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)

def load_config(path):
    c=yaml.safe_load(Path(path).read_text())
    ids=[]
    for name in ('base','platform'):
        b=c['boards'][name]
        if len(b['tags'])<4: raise ValueError('each board configuration must support >=4 tags')
        if b['tag_size_m']<=0: raise ValueError('positive tag size required')
        rect=[]
        for t in b['tags']:
            i=t['id']; ids.append(i)
            if not 0<=i<len(DICTIONARY.bytesList): raise ValueError('invalid tag ID')
            pts=object_corners(b,t)
            if np.any(pts[:,:2]<0) or np.any(pts[:,0]>b['width_m']) or np.any(pts[:,1]>b['height_m']):
                raise ValueError('tag outside board')
            box=(pts[:,:2].min(0),pts[:,:2].max(0))
            if any(np.all(box[1]>r[0]) and np.all(r[1]>box[0]) for r in rect): raise ValueError('overlapping tags')
            rect.append(box)
    if len(ids)!=len(set(ids)): raise ValueError('IDs must be unique across both boards')
    for name,T in c['mechanical_extrinsics'].items():
        if T is not None: validate_transform(T)
    return c

def object_corners(board,tag):
    s=board['tag_size_m']/2
    xy=np.array([[-s,-s],[s,-s],[s,s],[-s,s]])
    a=float(tag.get('yaw_rad',0));R=np.array([[np.cos(a),-np.sin(a)],[np.sin(a),np.cos(a)]])
    return np.column_stack((xy@R.T+tag['center_m'],np.zeros(4))).astype(np.float64)

def validate_transform(T):
    T=np.asarray(T,float)
    if T.shape!=(4,4) or not np.isfinite(T).all() or not np.allclose(T[3],[0,0,0,1]) or not np.allclose(T[:3,:3].T@T[:3,:3],np.eye(3),atol=1e-6) or not np.isclose(np.linalg.det(T[:3,:3]),1): raise ValueError('invalid SE(3)')
    return T

def transform(r,t):
    T=np.eye(4);T[:3,:3]=cv2.Rodrigues(r)[0];T[:3,3]=np.ravel(t);return T

def camera_matrix(intr):
    return np.array([[intr['fx'],0,intr['ppx']],[0,intr['fy'],intr['ppy']],[0,0,1]],float)

def normalize_pixels(uv,intr):
    K=camera_matrix(intr);d=np.array(intr['coeffs'],float);model=intr['model'].lower()
    uv=np.asarray(uv,float).reshape(-1,2)
    if not np.any(d): return (uv-K[:2,2])/np.array([intr['fx'],intr['fy']])
    if model in ('brown_conrady','distortion.brown_conrady'):
        return cv2.undistortPoints(uv[:,None,:],K,d).reshape(-1,2)
    # Fail explicitly rather than apply the wrong OpenCV distortion law.
    raise ValueError('nonzero distortion model unsupported: '+model)

def project(points,r,t,intr):
    d=np.array(intr['coeffs'],float)
    if np.any(d) and intr['model'].lower() not in ('brown_conrady','distortion.brown_conrady'): raise ValueError('unsupported nonzero distortion')
    return cv2.projectPoints(points,r,t,camera_matrix(intr),d)[0].reshape(-1,2)

def detect(image):
    params=cv2.aruco.DetectorParameters_create();params.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
    corners,ids,rejected=cv2.aruco.detectMarkers(image,DICTIONARY,parameters=params)
    return [dict(id=int(i),corners=p.reshape(4,2).tolist()) for i,p in zip([] if ids is None else ids.ravel(),corners)],len(rejected)

def solve_board(detections,board,intr,limits):
    tags={t['id']:t for t in board['tags']}; selected=[];seen=set()
    for d in detections:
        if d['id'] not in tags or d['id'] in seen: continue
        uv=np.asarray(d['corners'],float)
        if uv.shape!=(4,2) or not np.isfinite(uv).all(): continue
        seen.add(d['id']);selected.append((d['id'],object_corners(board,tags[d['id']]),uv))
    result=dict(T=None,validity=False,tag_ids=[x[0] for x in selected],reprojection_error=None,quality={'reason':'insufficient_tags','observed_tags':len(selected)})
    if len(selected)<limits['min_tags']: return result
    obj=np.concatenate([x[1] for x in selected]);uv=np.concatenate([x[2] for x in selected]);norm=normalize_pixels(uv,intr)
    ok,r,t,idx=cv2.solvePnPRansac(obj,norm,np.eye(3),None,iterationsCount=200,reprojectionError=limits['ransac_px']/max(intr['fx'],intr['fy']),confidence=.999,flags=cv2.SOLVEPNP_EPNP)
    if not ok or idx is None or len(idx)<6:
        result['quality']['reason']='pnp_failed';return result
    idx=idx.ravel()
    # A tag is accepted only if all its corners passed RANSAC: one bad corner cannot distort its square.
    good=[k for k in range(len(selected)) if all(4*k+j in idx for j in range(4))]
    if len(good)<limits['min_tags']:
        result['quality']['reason']='insufficient_inlier_tags';return result
    idx=np.array([4*k+j for k in good for j in range(4)])
    count,rs,ts,_=cv2.solvePnPGeneric(obj[idx],norm[idx],np.eye(3),None,flags=cv2.SOLVEPNP_IPPE)
    solutions=[]
    for rr,tt in zip(rs,ts):
        if np.any((obj@cv2.Rodrigues(rr)[0].T+tt.ravel())[:,2]<=0):continue
        err=float(np.sqrt(np.mean(np.sum((project(obj[idx],rr,tt,intr)-uv[idx])**2,axis=1))))
        solutions.append((err,rr,tt))
    if not solutions:result['quality']['reason']='cheirality';return result
    solutions.sort(key=lambda x:x[0]);err,r,t=solutions[0]
    ratio=None if len(solutions)<2 else solutions[1][0]/max(err,1e-9)
    r,t=cv2.solvePnPRefineLM(obj[idx],norm[idx],np.eye(3),None,r,t)
    err=float(np.sqrt(np.mean(np.sum((project(obj[idx],r,t,intr)-uv[idx])**2,axis=1))))
    valid=err<=limits['max_rms_px'] and (ratio is None or ratio>=limits['min_ambiguity_ratio'])
    result.update(T=transform(r,t).tolist() if valid else None,validity=bool(valid),reprojection_error=err)
    result['quality']=dict(reason='ok' if valid else 'reprojection_or_planar_ambiguity',observed_tags=len(selected),inlier_tag_ids=[selected[k][0] for k in good],inlier_corners=len(idx),total_corners=len(obj),planar_ambiguity_ratio=ratio,geometry_measured=board['geometry_measured'])
    return result

def process(image,intr,config):
    detections,rejected=detect(image)
    boards={n:solve_board(detections,b,intr,config['quality']) for n,b in config['boards'].items()}
    valid=all(b['validity'] for b in boards.values())
    rel=(np.linalg.inv(boards['base']['T'])@np.array(boards['platform']['T'])).tolist() if valid else None
    extr=config['mechanical_extrinsics']; measured=all(b['geometry_measured'] for b in config['boards'].values())
    mechanical=bool(valid and measured and all(extr[k] is not None for k in ('T_base_marker_B','T_platform_marker_P')))
    TB=TP=BP=None
    if mechanical:
        TB=np.array(boards['base']['T'])@validate_transform(extr['T_base_marker_B']);TP=np.array(boards['platform']['T'])@validate_transform(extr['T_platform_marker_P']);BP=np.linalg.inv(TB)@TP
    return dict(rgb_detections=detections,rejected_candidates=rejected,boards=boards,T_C_base_marker=boards['base']['T'],T_C_platform_marker=boards['platform']['T'],T_base_marker_platform_marker=rel,marker_validity=valid,marker_metric_calibrated=measured,T_CB=None if TB is None else TB.tolist(),T_CP=None if TP is None else TP.tolist(),T_BP=None if BP is None else BP.tolist(),reprojection_error={n:b['reprojection_error'] for n,b in boards.items()},detection_quality={n:b['quality'] for n,b in boards.items()},validity=mechanical,reference_role='independent_evaluation_only')

def to_baseline(record):
    """Import the existing contract without modifying the offline baseline."""
    import importlib.util,sys
    path=Path(__file__).resolve().parent.parent/'offline_kinematic_baseline/interfaces.py'
    spec=importlib.util.spec_from_file_location('visual_baseline_interfaces',path);mod=importlib.util.module_from_spec(spec);sys.modules[spec.name]=mod;spec.loader.exec_module(mod)
    return mod.VisualReference(camera_timestamp=record['camera_timestamp'],host_monotonic_ns=record['host_monotonic_ns'],T_CB=record['T_CB'],T_CP=record['T_CP'],T_BP=record['T_BP'],validity=record['validity'],reprojection_error=record['reprojection_error'],detection_quality=record['detection_quality'],calibration_id=record.get('calibration_id','unavailable'),camera_clock=record['timestamp_domain'])
