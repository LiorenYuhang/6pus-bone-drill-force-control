"""Render the five synchronized simulated plants and live truth-error traces."""
from argparse import ArgumentParser
from pathlib import Path
import json
import math

import cv2
import numpy as np

from profiles import HELD, START, STOP
from scenarios import actual_kinematics
from simulate import METHODS, latent_case

COLORS=((236,150,81),(226,197,81),(91,220,225),(115,228,137),(231,179,227))
PANEL_NAMES=('Native','M attitude','M 6-DoF pose','M 6-DoF pose + rates','Ideal 6-DoF feedback')


def text(frame, s, location, scale=.48, color=(221,231,239), weight=1):
    cv2.putText(frame,s,location,cv2.FONT_HERSHEY_SIMPLEX,scale,color,weight,cv2.LINE_AA)


def render_plant(frame, row, i, kin, corner, color):
    bx,by=corner
    def projector(x):
        x=np.asarray(x)
        u=.86*x[...,0]-.51*x[...,1]
        v=.25*x[...,0]+.35*x[...,1]+.94*x[...,2]
        return np.rint(np.stack((bx+195+930*u,by+218-930*v),axis=-1)).astype(np.int32)
    base_origin=row['base_xyz'][i]
    r_b=row['base_R'][i]
    r_p=row['platform_R'][i]
    fixed=kin.base_anchors@r_b.T+base_origin
    sliders=np.column_stack((kin.base_anchors[:,:2],row['slider'][i]))@r_b.T+base_origin
    platform=kin.platform_anchors_body@r_p.T+row['platform_xyz'][i]
    bp,sp,pp=map(projector,(fixed,sliders,platform))
    order=list(np.argsort(np.arctan2(kin.platform_anchors_body[:,1],kin.platform_anchors_body[:,0])))
    base_order=list(np.argsort(np.arctan2(kin.base_anchors[:,1],kin.base_anchors[:,0])))
    cv2.polylines(frame,[bp[base_order]],True,(92,109,130),2,cv2.LINE_AA)
    cv2.polylines(frame,[pp[order]],True,color,2,cv2.LINE_AA)
    for n in range(6):
        cv2.line(frame,tuple(bp[n]),tuple(sp[n]),(87,128,167),3,cv2.LINE_AA)
        cv2.line(frame,tuple(sp[n]),tuple(pp[n]),color,2,cv2.LINE_AA)
        cv2.circle(frame,tuple(pp[n]),4,color,-1,cv2.LINE_AA)
    text(frame,'actual slider position / simulated rigid platform',(bx+15,by+244),.40,(153,172,190))


def plot_history(frame, trajectories, index, corner):
    bx,by=corner
    for j,(field,title,scale) in enumerate((('r_error','Rotation error (deg)',180/np.pi),('p_error','Task translation error (mm)',1000))):
        x0,y0,w,h=bx+17,by+29+j*108,358,69
        arrays=[np.linalg.norm(x[field],axis=1)*scale for x in trajectories]
        mx=max(1.,max(np.max(r) for r in arrays))
        cv2.rectangle(frame,(x0,y0),(x0+w,y0+h),(78,98,121),1)
        for color,r in zip(COLORS,arrays):
            s=np.arange(0,index+1,3)
            series=np.column_stack((x0+np.rint(w*s/(len(r)-1)),
                                   y0+h-np.rint(h*r[s]/mx))).astype(np.int32)
            if len(series)>=2:
                cv2.polylines(frame,[series],False,color,1,cv2.LINE_AA)
        text(frame,title+f'  max scale {mx:.1f}',(x0,y0-7),.40)
        text(frame,'0 s                                                             17 s',(x0,y0+h+12),.34)


def run(root,key,out):
    measures=json.loads((root/'comparison.json').read_text())['fixed'][key]['scores']
    rows=[]
    for method in METHODS:
        if measures[method]['failure']:
            raise ValueError(method+' did not complete this video case')
        with np.load(root/'traces'/f'{key}_{method}.npz') as raw:
            rows.append({name:raw[name] for name in raw.files})
    kin=actual_kinematics(latent_case(HELD[key]))
    fps=25
    size=(1260,710)
    if out.exists():
        raise FileExistsError(out)
    writer=cv2.VideoWriter(str(out),cv2.VideoWriter_fourcc(*'VP80'),fps,size)
    if not writer.isOpened():
        raise RuntimeError('could not open VP8 WebM output')
    corners=[(18,87),(432,87),(846,87),(18,385),(432,385),(846,385)]
    try:
        for i in range(0,len(rows[0]['t']),2):
            frame=np.full((size[1],size[0],3),(28,22,19),dtype=np.uint8)
            t=rows[0]['t'][i]
            state='DISTURBANCE' if START<=t<STOP else 'RECOVERY' if t>=STOP else 'INITIAL'
            text(frame,'6PUS | Task-space Force simulation',(20,37),.93,(238,245,248),2)
            text(frame,f'{key}    t={t:5.2f}s    {state}    |    simulated truth, no hardware',(22,66),.55)
            for (x,y) in corners:
                cv2.rectangle(frame,(x,y),(x+392,y+272),(44,34,30),-1)
                cv2.rectangle(frame,(x,y),(x+392,y+272),(88,75,65),1)
            for j,(x,y) in enumerate(corners[:5]):
                row=rows[j];color=COLORS[j]
                text(frame,PANEL_NAMES[j],(x+13,y+24),.63,color,2)
                render_plant(frame,row,i,kin,(x,y),color)
                pos=np.linalg.norm(row['p_error'][i])*1000
                rot=np.rad2deg(np.linalg.norm(row['r_error'][i]))
                force=np.max(abs(row['force'][i]))
                text(frame,f'{rot:5.2f} deg   {pos:5.2f} mm   {force:5.1f} N peak axis',(x+13,y+266),.45,color)
            plot_history(frame,rows,i,corners[5])
            text(frame,'Identical Base disturbance and noise seeds across the five plant trajectories.',
                 (22,688),.48,(164,183,200))
            writer.write(frame)
    finally:
        writer.release()
    quality=cv2.VideoCapture(str(out))
    ok,frame=quality.read()
    count=int(quality.get(cv2.CAP_PROP_FRAME_COUNT))
    fps_saved=quality.get(cv2.CAP_PROP_FPS)
    quality.release()
    if not ok or count<350 or not math.isclose(fps_saved,fps,abs_tol=.2):
        raise RuntimeError(f'decode verification failed, frames={count}, fps={fps_saved}')
    print(f'{count} frames at {fps_saved:.2f} fps, {size[0]}x{size[1]} verified')


if __name__=='__main__':
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('results',type=Path)
    cli.add_argument('--case',default='combined',choices=sorted(HELD))
    cli.add_argument('--out',required=True,type=Path)
    args=cli.parse_args()
    run(args.results,args.case,args.out)
