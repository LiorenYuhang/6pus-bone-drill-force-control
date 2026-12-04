"""Deterministic synthetic corner evidence; never represents hardware performance."""
import csv,json,argparse
from datetime import datetime
from pathlib import Path
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from core import load_config,object_corners,project,solve_board,transform,detect,DICTIONARY

def main():
    root=Path(__file__).parent;p=argparse.ArgumentParser();p.add_argument('--out');a=p.parse_args();out=Path(a.out) if a.out else root/'data'/datetime.now().strftime('synthetic_%Y%m%d_%H%M%S_%f');out.mkdir(parents=True,exist_ok=False)
    cfg=load_config(root/'config/boards_template.yaml');intr=dict(width=640,height=480,fx=600.,fy=600.,ppx=320.,ppy=240.,coeffs=[0]*5,model='none');rng=np.random.default_rng(27);rows=[]
    for i in range(120):
        truth={};est={}
        for name,offset in [('base',0),('platform',.15)]:
            b=cfg['boards'][name];r=np.array([.2,-.15,.03]);t=np.array([-.12+offset,-.06,.7]);truth[name]=transform(r,t);ds=[]
            for tag in b['tags']:
                uv=project(object_corners(b,tag),r,t,intr)+rng.normal(0,.15,(4,2));ds.append(dict(id=tag['id'],corners=uv.tolist()))
            if 30<=i<45:ds=ds[:2] # partial occlusion
            if 60<=i<70:ds=[] # full loss
            if 80<=i<90:ds[0]['corners'][0][0]+=60 # bad corner
            est[name]=solve_board(ds,b,intr,cfg['quality'])
        valid=all(x['validity'] for x in est.values());row=dict(frame=i,validity=valid,position_error_m=None,rotation_error_rad=None)
        if valid:
            actual=np.linalg.inv(truth['base'])@truth['platform'];pred=np.linalg.inv(est['base']['T'])@np.asarray(est['platform']['T']);row.update(position_error_m=float(np.linalg.norm(actual[:3,3]-pred[:3,3])),rotation_error_rad=float(Rotation.from_matrix(actual[:3,:3].T@pred[:3,:3]).magnitude()))
        rows.append(row)
    with (out/'metrics.csv').open('x',newline='') as f:
        w=csv.DictWriter(f,rows[0].keys());w.writeheader();w.writerows(rows)
    valid=[r for r in rows if r['validity']];flags=np.array([r['validity'] for r in rows]);summary=dict(evidence='synthetic_corner_projection_only',frames=len(rows),valid_frames=len(valid),position_error_m_median=float(np.median([r['position_error_m'] for r in valid])),rotation_error_rad_median=float(np.median([r['rotation_error_rad'] for r in valid])),loss_transitions=int(np.sum(flags[:-1]&~flags[1:])),recovery_transitions=int(np.sum(~flags[:-1]&flags[1:])))
    (out/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
    image=np.full((700,1300,3),255,np.uint8)
    for n,b in enumerate(cfg['boards'].values()):
        for tag in b['tags']:
            x=int(tag['center_m'][0]*4000)+n*620;y=int(tag['center_m'][1]*4000)+40;s=int(b['tag_size_m']*4000);image[y-s//2:y+s//2,x-s//2:x+s//2]=cv2.aruco.drawMarker(DICTIONARY,tag['id'],s)[:,:,None]
    cv2.imwrite(str(out/'dual_board_render.png'),image);detections,_=detect(image);(out/'render_detections.json').write_text(json.dumps(detections,indent=2));assert len(detections)==8
if __name__=='__main__':main()
