"""Record historical A/B raw inputs through the deployed Shadow core."""
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from benchmark import write_json
from evaluate_formal_disturbance import read_json
from historical import archive_inputs, references
from scenarios import CAPTURE
from v4_replay import bias_window

from pus6_abe_shadow.core import STATE_ORDER, Shadow
from pus6_abe_shadow.record import Recording


def process(folder,window,out):
    both,joints,query,cal,geo,cap,init,source,_=archive_inputs(folder)
    epoch=int(query[0])
    time=(query-epoch)*1e-9
    _,gyro,_,_,_=references(both,epoch,time,cap,init,cal)
    quiet_mask=(time>=2)&(time<4)
    quiet_ok=all(np.nanpercentile(np.linalg.norm(x[quiet_mask],axis=1),95)<.05 for x in gyro.values())
    imu=[p for side in both.values() for p in side]
    events=[(r['receipt_ns'],0,'imu',r) for r in imu]+[(r['now_ns'],1,'joint',r) for r in joints]
    if quiet_ok:
        t1,t2=epoch+2_000_000_000,epoch+4_000_000_000
        events.append((t2,2,'gyro_bias',dict(receipt_ns=t2,values=bias_window(imu,t1,t2))))
    events.sort(key=lambda x:x[:2])
    engine=Shadow(cal,geo,cap['base_q_xyzw'],cap['platform_q_xyzw'])
    recorder=Recording(out,dict(source='historical',recording=str(folder),epoch_ns=epoch,disturbance_window_s=window,
        encoder_source=source, quiet_bias_update=quiet_ok,
        initialization_rotation_bp=init.as_matrix(), calibration=cal,geometry=geo,state_order=STATE_ORDER,
        hardware_write_count=0))
    cursor=0
    count=0
    try:
        for q in query:
            while cursor<len(events) and events[cursor][0]<=q:
                _,_,kind,r=events[cursor]
                engine.event(kind,r)
                recorder.event(kind,r)
                cursor+=1
            result=engine.snapshot(int(q),record_covariance=True)
            count+=result['common_valid']
            recorder.state(result)
        # Keep the trailing raw input for future-encoder evaluation. It is
        # written to the log only, and never delivered to an earlier state.
        for _,_,kind,r in events[cursor:]:
            recorder.event(kind,r)
    finally:
        recorder.close()
    health=dict(queries=len(query),common_valid=count,counts=dict(engine.counts),
                hardware_write_count=0,quiet_bias_update=quiet_ok)
    write_json(out/'health.json',health)
    print(folder.name,health,flush=True)
    return health


def run(out,workers):
    prior=read_json(CAPTURE.parent/'manual_disturbance_v2/metrics.json')['trials']
    windows={Path(v['directory']).name:v['disturbance_s'] for v in prior.values()}
    paths=[p for p in sorted(CAPTURE.parent.iterdir()) if (p/'raw_imu.jsonl').is_file()]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        futures={p.name:pool.submit(process,p,windows.get(p.name),out/p.name) for p in paths}
        all_runs={k:f.result() for k,f in futures.items()}
    write_json(out/'replay.json',dict(hardware_write_count=0,sessions=all_runs))


if __name__=='__main__':
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('--out',required=True,type=Path)
    cli.add_argument('--workers',type=int,default=4)
    args=cli.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    run(args.out,args.workers)
