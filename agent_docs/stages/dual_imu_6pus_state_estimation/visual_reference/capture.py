"""Camera-only recording; no ROS, IMU, UART or actuator interfaces are imported."""
import argparse,csv,json,queue,threading,time,traceback,subprocess
from datetime import datetime
from pathlib import Path
import cv2
import numpy as np
import yaml
from core import load_config,process

FIELDS=['frame_id','camera_timestamp','timestamp_domain','host_monotonic_ns','host_wall_time','raw_video_index','base_ids','platform_ids','marker_validity','marker_metric_calibrated','validity','base_reprojection_px','platform_reprojection_px','relative_x_m','relative_y_m','relative_z_m']
def csv_row(r):
    row={k:r.get(k) for k in FIELDS};row['base_ids']=json.dumps(r['boards']['base']['tag_ids']);row['platform_ids']=json.dumps(r['boards']['platform']['tag_ids'])
    for n in ('base','platform'):row[n+'_reprojection_px']=r['reprojection_error'][n]
    T=r['T_base_marker_platform_marker']
    for j,axis in enumerate('xyz'):row['relative_'+axis+'_m']=None if T is None else T[j][3]
    return row

class Writer:
    def __init__(self,directory,intr,config,fps,capacity=90):
        self.path=Path(directory);self.intr=intr;self.config=config;self.fps=fps;self.q=queue.Queue(capacity);self.dropped=0;self.saved=0;self.errors=[];self.thread=threading.Thread(target=self.run,name='visual-disk-processing',daemon=False);self.thread.start()
    def put(self,item):
        if self.errors:raise RuntimeError(self.errors[0])
        try:self.q.put_nowait(item)
        except queue.Full:self.dropped+=1
    def close(self):
        while self.thread.is_alive():
            try:self.q.put(None,timeout=.1);break
            except queue.Full:continue
        self.thread.join()
        if self.errors:raise RuntimeError(self.errors[0])
    def run(self):
        video=None
        try:
            video=cv2.VideoWriter(str(self.path/'rgb_lossless.avi'),cv2.VideoWriter_fourcc(*'FFV1'),self.fps,(self.intr['width'],self.intr['height']))
            if not video.isOpened():raise RuntimeError('FFV1 writer unavailable; no silent lossy fallback')
            with (self.path/'frames.jsonl').open('x') as j,(self.path/'frames.csv').open('x',newline='') as f:
                csvout=csv.DictWriter(f,FIELDS);csvout.writeheader()
                while True:
                    item=self.q.get()
                    if item is None:break
                    rgb,r,depth=item
                    video.write(rgb);r['raw_video_index']=self.saved
                    r.update(process(rgb,self.intr,self.config));r['calibration_id']=self.config['calibration_id']
                    if depth is not None:
                        rel=f'depth/{self.saved:06d}.png';(self.path/'depth').mkdir(exist_ok=True)
                        if not cv2.imwrite(str(self.path/rel),depth):raise IOError('depth save failed')
                        r['depth_file']=rel;r['depth_role']='auxiliary_only_not_used_in_pnp'
                    j.write(json.dumps(r,allow_nan=False)+'\n');csvout.writerow(csv_row(r));self.saved+=1
        except Exception:self.errors.append(traceback.format_exc())
        finally:
            if video is not None:video.release()

def inventory(rs):
    devices=[]
    for d in rs.context().query_devices():
        info={str(k):d.get_info(k) for k in rs.camera_info.__members__.values() if d.supports(k)};profiles=[]
        for s in d.query_sensors():
            for p in s.get_stream_profiles():
                if p.stream_type() in (rs.stream.color,rs.stream.depth):
                    v=p.as_video_stream_profile();profiles.append(dict(stream=str(p.stream_type()),format=str(p.format()),fps=p.fps(),width=v.width(),height=v.height()))
        devices.append(dict(info=info,profiles=profiles))
    return devices

def main():
    import pyrealsense2 as rs
    p=argparse.ArgumentParser();p.add_argument('--config',default=str(Path(__file__).parent/'config/boards_template.yaml'));p.add_argument('--out',default=str(Path(__file__).parent/'data'));p.add_argument('--seconds',type=float,default=60);p.add_argument('--width',type=int,default=640);p.add_argument('--height',type=int,default=480);p.add_argument('--fps',type=int,default=30);p.add_argument('--serial');p.add_argument('--depth',action='store_true');a=p.parse_args()
    if a.seconds<=0:raise ValueError('positive duration required')
    config=load_config(a.config);devices=inventory(rs)
    if not devices:raise RuntimeError('No RealSense device detected')
    if len(devices)>1 and not a.serial:raise ValueError('multiple devices: specify --serial')
    serial=a.serial or devices[0]['info']['camera_info.serial_number']
    run=Path(a.out)/datetime.now().strftime('static_%Y%m%d_%H%M%S_%f');run.mkdir(parents=True,exist_ok=False)
    (run/'config.yaml').write_text(yaml.safe_dump(config,sort_keys=False));(run/'device_inventory.json').write_text(json.dumps(devices,indent=2))
    pipe=rs.pipeline();c=rs.config();c.enable_device(serial);c.enable_stream(rs.stream.color,a.width,a.height,rs.format.bgr8,a.fps)
    if a.depth:c.enable_stream(rs.stream.depth,640,480,rs.format.z16,30)
    writer=None;started=False;received=0;gaps=0;resets=0;prev=None;timeouts=0;error=None;metadata={}
    try:
        profile=pipe.start(c);started=True;v=profile.get_stream(rs.stream.color).as_video_stream_profile();i=v.get_intrinsics()
        intr=dict(width=i.width,height=i.height,fx=i.fx,fy=i.fy,ppx=i.ppx,ppy=i.ppy,coeffs=list(i.coeffs),model=str(i.model))
        depth_scale=profile.get_device().first_depth_sensor().get_depth_scale() if a.depth else None
        metadata=dict(intrinsics=intr,serial=serial,requested_fps=a.fps,config_path=str(Path(a.config).resolve()),commit=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),opencv=cv2.__version__,sdk=rs.__version__ if hasattr(rs,'__version__') else '2.59.2',depth_scale_m=depth_scale,frame_convention='T_AB maps B to A; optical C: x right, y down, z forward; marker x right y down z into print',motor_register_write_count=0)
        (run/'metadata.json').write_text(json.dumps(metadata,indent=2));writer=Writer(run,intr,config,a.fps);t0=time.monotonic();align=rs.align(rs.stream.color) if a.depth else None
        while time.monotonic()-t0<a.seconds:
            try:frames=pipe.wait_for_frames(2000)
            except RuntimeError:timeouts+=1;continue
            if align is not None:frames=align.process(frames)
            frame=frames.get_color_frame()
            if not frame:continue
            mono=time.monotonic_ns();wall=time.time();fid=frame.get_frame_number()
            if prev is not None:
                if fid>prev:gaps+=max(0,fid-prev-1)
                else:resets+=1
            prev=fid;received+=1
            r=dict(frame_id=fid,camera_timestamp=frame.get_timestamp()/1000,timestamp_domain=str(frame.get_frame_timestamp_domain()),host_monotonic_ns=mono,host_wall_time=wall)
            depth=np.asanyarray(frames.get_depth_frame().get_data()).copy() if a.depth and frames.get_depth_frame() else None
            writer.put((np.asanyarray(frame.get_data()).copy(),r,depth))
    except BaseException:
        error=traceback.format_exc()
    finally:
        if started:pipe.stop()
        if writer:
            try:writer.close()
            except Exception:error=(error or '')+traceback.format_exc()
        summary=dict(received_frames=received,camera_frame_number_gaps=gaps,counter_resets=resets,timeouts=timeouts,saved_frames=0 if writer is None else writer.saved,queue_drops=0 if writer is None else writer.dropped,errors=error,motor_register_write_count=0)
        (run/'capture_summary.json').write_text(json.dumps(summary,indent=2));print(str(run.resolve()));print(json.dumps(summary,indent=2))
    if error:raise RuntimeError(error)
if __name__=='__main__':main()
