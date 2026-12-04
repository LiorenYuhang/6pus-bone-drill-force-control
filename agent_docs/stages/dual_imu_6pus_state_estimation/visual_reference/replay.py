"""Reprocess preserved original RGB; timestamps remain those of the recording."""
import argparse,json,csv
from pathlib import Path
import cv2
from core import load_config,process
from capture import csv_row,FIELDS

def replay(run,out,config_path=None):
    run=Path(run);out=Path(out);out.mkdir(parents=True,exist_ok=False)
    intr=json.loads((run/'metadata.json').read_text())['intrinsics'];cfg=load_config(config_path or run/'config.yaml');video=cv2.VideoCapture(str(run/'rgb_lossless.avi'));count=0
    try:
        with (run/'frames.jsonl').open() as src,(out/'frames.jsonl').open('x') as dst,(out/'frames.csv').open('x',newline='') as c:
            w=csv.DictWriter(c,FIELDS);w.writeheader()
            for line in src:
                r=json.loads(line);ok,image=video.read()
                if not ok or r['raw_video_index']!=count:raise ValueError('video/record mismatch')
                r.update(process(image,intr,cfg));r['calibration_id']=cfg['calibration_id'];dst.write(json.dumps(r,allow_nan=False)+'\n');w.writerow(csv_row(r));count+=1
            if video.read()[0]:raise ValueError('extra video frames')
    finally:video.release()
    (out/'replay_metadata.json').write_text(json.dumps(dict(source=str(run.resolve()),config_path=str(config_path or run/'config.yaml'),frames=count),indent=2))
    return count
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('run');p.add_argument('out');p.add_argument('--config');a=p.parse_args();print(replay(a.run,a.out,a.config))
