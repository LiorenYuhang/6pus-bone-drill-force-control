"""Check longer saturation recovery on the same three demanding disturbance profiles."""
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import json

import matplotlib.pyplot as plt
import numpy as np

from benchmark import write_json
from metrics import evaluate
from profiles import HELD, STOP
from simulate import METHODS, simulate
from task_control import Gains

PROFILES=('chirp_delayed','low_damping','stroke_force_stress')


def branch(case,method,gain):
    return simulate(case,method,gain,end=32.)


def run(out,initial,selection,workers):
    chosen=json.loads(selection.read_text())
    pose,rate=Gains(**chosen['selected_pose']),Gains(**chosen['selected_rate'])
    methods=dict(zip(METHODS,(None,None,pose,rate,rate)))
    with ProcessPoolExecutor(max_workers=workers) as pool:
        jobs={(k,m):pool.submit(branch,HELD[k],m,g) for k in PROFILES for m,g in methods.items()}
        data={key:f.result() for key,f in jobs.items()}
    fig,axes=plt.subplots(3,2,figsize=(12,9),sharex=True,layout='constrained')
    got={}
    for row_index,key in enumerate(PROFILES):
        got[key]={}
        for method in METHODS:
            trace,failure=data[key,method]
            metrics=evaluate(trace,failure)
            if not failure:
                with np.load(initial/'traces'/f'{key}_{method}.npz') as short:
                    for field in ('t','force','r_error','p_error','task_velocity'):
                        np.testing.assert_array_equal(trace[field][:len(short[field])],short[field])
                tail=trace['t']>=STOP
                late=trace['t']>=trace['t'][-1]-2
                metrics['force_clipped_after_disturbance']=int(trace['force_clipped'][tail].any(1).sum())
                metrics['force_clipped_last_2s']=int(trace['force_clipped'][late].any(1).sum())
                # Plot each complete 22 s disturbance-free tail.
                axes[row_index,0].plot(trace['t'][tail]-STOP,np.rad2deg(np.linalg.norm(trace['r_error'][tail],axis=1)),label=method)
                axes[row_index,1].plot(trace['t'][tail]-STOP,np.max(abs(trace['force'][tail]),axis=1),label=method)
                np.savez_compressed(out/f'{key}_{method}_tail.npz',
                    **{f:trace[f][tail] for f in ('t','r_error','p_error','task_velocity','force','min_stroke')})
            got[key][method]=metrics
    for ax_pair,title in zip(axes,PROFILES):
        ax_pair[0].set_ylabel('Attitude error (deg)')
        ax_pair[0].set_title(title)
        ax_pair[1].set_ylabel('Peak axis force (N)')
        ax_pair[1].axhline(50,color='gray',linestyle=':')
        for a in ax_pair:
            a.grid(alpha=.22)
    axes[0,0].legend(ncols=2,fontsize=7)
    for ax in axes[-1]:
        ax.set_xlabel('Seconds after disturbance')
    fig.savefig(out/'extended_recovery.png',dpi=155)
    plt.close(fig)
    write_json(out/'extended_recovery.json',dict(cases=got,same_full_initial_trace=True,hardware_write_count=0))


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('results',type=Path)
    parser.add_argument('--selection',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--workers',type=int,default=8)
    args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    run(args.out,args.results,args.selection,args.workers)
