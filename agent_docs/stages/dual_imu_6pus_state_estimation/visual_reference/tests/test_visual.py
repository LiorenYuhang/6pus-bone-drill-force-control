import copy,json,sys,time
from pathlib import Path
import cv2
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from core import *
from capture import Writer
from replay import replay
from generate_boards import generate
ROOT=Path(__file__).resolve().parents[1]
@pytest.fixture
def cfg():return load_config(ROOT/'config/boards_template.yaml')
@pytest.fixture
def intr():return dict(width=640,height=480,fx=600.,fy=600.,ppx=320.,ppy=240.,coeffs=[0]*5,model='distortion.inverse_brown_conrady')
def observations(board,intr,r=np.array([.2,-.15,.03]),t=np.array([-.06,-.06,.6])):
    return [dict(id=x['id'],corners=project(object_corners(board,x),r,t,intr).tolist()) for x in board['tags']]
def test_known_pose(cfg,intr):
    b=cfg['boards']['base'];ds=observations(b,intr);r=solve_board(ds,b,intr,cfg['quality']);assert r['validity'];np.testing.assert_allclose(r['T'],transform(np.array([.2,-.15,.03]),np.array([-.06,-.06,.6])),atol=1e-5)
def test_partial_and_outlier(cfg,intr):
    b=cfg['boards']['base'];ds=observations(b,intr)
    assert solve_board(ds[:2],b,intr,cfg['quality'])['validity']
    ds[0]['corners'][0][0]+=80
    result=solve_board(ds,b,intr,cfg['quality']);assert result['validity'];assert 0 not in result['quality']['inlier_tag_ids']
    assert not solve_board(ds[:1],b,intr,cfg['quality'])['validity']
def test_distortion(cfg,intr):
    intr['model']='distortion.brown_conrady';intr['coeffs']=[.1,-.04,.001,.002,.01]
    r=solve_board(observations(cfg['boards']['base'],intr),cfg['boards']['base'],intr,cfg['quality']);assert r['validity'];assert r['reprojection_error']<1e-4
    intr['model']='distortion.inverse_brown_conrady'
    with pytest.raises(ValueError):normalize_pixels([[100,100]],intr)
def rendered(cfg):
    image=np.full((700,1300,3),255,np.uint8)
    for n,b in enumerate(cfg['boards'].values()):
        for t in b['tags']:
            x=int(t['center_m'][0]*4000)+n*620;y=int(t['center_m'][1]*4000)+40;s=int(b['tag_size_m']*4000)
            marker=cv2.aruco.drawMarker(DICTIONARY,t['id'],s);image[y-s//2:y+s//2,x-s//2:x+s//2]=marker[:,:,None]
    return image
def test_render_corner_order_and_dual_board(cfg):
    image=rendered(cfg);ds,_=detect(image);assert len(ds)==8
    # Actual decoder corner order is top-left, top-right, bottom-right, bottom-left.
    d=next(x for x in ds if x['id']==0);np.testing.assert_allclose(d['corners'],[[40,80],[199,80],[199,239],[40,239]],atol=1)
    intr=dict(width=1300,height=700,fx=1000,fy=1000,ppx=650,ppy=350,model='none',coeffs=[0]*5)
    result=process(image,intr,cfg);assert result['marker_validity'];assert not result['validity'];assert result['T_BP'] is None
    np.testing.assert_allclose(np.array(result['T_base_marker_platform_marker'])[:3,3],[.155,0,0],atol=.001)
    cfg['boards']['base']['geometry_measured']=True;cfg['boards']['platform']['geometry_measured']=True
    cfg['mechanical_extrinsics']['T_base_marker_B']=np.eye(4).tolist();P=np.eye(4);P[0,3]=.02;cfg['mechanical_extrinsics']['T_platform_marker_P']=P.tolist()
    result=process(image,intr,cfg);assert result['validity'];np.testing.assert_allclose(np.array(result['T_BP'])[:3,3],[.175,0,0],atol=.001)
    result.update(camera_timestamp=3.,host_monotonic_ns=100,timestamp_domain='hardware_clock');assert to_baseline(result).validity
    blank=process(np.full_like(image,255),intr,cfg);assert not blank['marker_validity'];assert blank['T_BP'] is None
    assert process(image,intr,cfg)['validity'] # recovery without stale pose fill

def test_config_svg(cfg,tmp_path):
    generate(cfg,tmp_path);assert 'width="120.0mm"' in (tmp_path/'base_template.svg').read_text()
    cfg['boards']['platform']['tags'][0]['id']=0;p=tmp_path/'bad.yaml';p.write_text(yaml.safe_dump(cfg))
    with pytest.raises(ValueError):load_config(p)
def test_save_replay(cfg,intr,tmp_path):
    image=np.full((480,640,3),128,np.uint8)
    w=Writer(tmp_path,intr,cfg,30,capacity=10)
    for i in range(4):w.put((image.copy(),dict(frame_id=i,camera_timestamp=i/30,timestamp_domain='synthetic',host_monotonic_ns=i*33333333,host_wall_time=100+i/30),None))
    w.close();assert w.saved==4;assert not w.errors;assert w.dropped==0
    (tmp_path/'config.yaml').write_text(yaml.safe_dump(cfg));(tmp_path/'metadata.json').write_text(json.dumps(dict(intrinsics=intr)))
    assert replay(tmp_path,tmp_path/'replay')==4
    src=[json.loads(x) for x in (tmp_path/'frames.jsonl').read_text().splitlines()];dst=[json.loads(x) for x in (tmp_path/'replay/frames.jsonl').read_text().splitlines()];assert src==dst
    v=cv2.VideoCapture(str(tmp_path/'rgb_lossless.avi'));assert np.array_equal(v.read()[1],image);v.release()
def test_queue_overflow_count(cfg,intr,tmp_path):
    # Block actual processing to exercise bounded dropping deterministically.
    import capture,threading
    original=capture.process;gate=threading.Event();entered=threading.Event()
    def slow(*a):entered.set();gate.wait(3);return original(*a)
    capture.process=slow
    try:
        w=Writer(tmp_path,intr,cfg,30,capacity=1);item=(np.zeros((480,640,3),np.uint8),dict(frame_id=1,camera_timestamp=1,timestamp_domain='synthetic',host_monotonic_ns=1,host_wall_time=1),None)
        w.put((item[0],item[1].copy(),None));assert entered.wait(3)
        w.put((item[0],item[1].copy(),None));w.put((item[0],item[1].copy(),None));assert w.dropped==1
        gate.set();w.close();assert w.saved==2
    finally:capture.process=original;gate.set()
def test_invalid_transforms():
    with pytest.raises(ValueError):validate_transform(np.zeros((4,4)))
