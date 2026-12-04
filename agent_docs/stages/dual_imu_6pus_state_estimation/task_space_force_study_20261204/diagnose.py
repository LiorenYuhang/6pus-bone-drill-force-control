"""Common-bin frequency comparisons and independent checks against saved truth."""
from argparse import ArgumentParser
from pathlib import Path
import csv
import json

import matplotlib.pyplot as plt
import numpy as np

from benchmark import write_json
from metrics import FIELDS, evaluate, spectra
from profiles import START, STOP
from simulate import METHODS


def common_frequency(rows,key):
    groups={m:rows[m][key] for m in METHODS if not rows[m]['failure']}
    if len(groups)!=len(METHODS):
        return []
    records=[]
    for axis in range(3):
        frequency=sorted(set.intersection(*(set(v[axis]['freq_hz']) for v in groups.values())))
        for f in frequency:
            for m,bands in groups.items():
                row=bands[axis]
                i=row['freq_hz'].index(f)
                records.append([axis,f,m,*[row[x][i] for x in ('gain','phase_deg','phase_delay_ms','coherence')]])
    return records


def run(root,out):
    summary=json.loads((root/'comparison.json').read_text())
    checks={}
    output=[]
    frame_counts={}
    for name,case in summary['fixed'].items():
        methods=case['scores']
        frame_counts[name]={k:v['frames'] for k,v in methods.items()}
        for key in ('h1_base_to_platform_angular','h1_base_to_platform_absolute_linear'):
            output.extend([name,key,*row] for row in common_frequency(methods,key))
        checks[name]={}
        for m,score in methods.items():
            if score['failure']:
                continue
            with np.load(root/'traces'/f'{name}_{m}.npz') as x:
                independent=evaluate(x,None)
                for field in (*FIELDS,'position_abs_mm','peak_force_n','minimum_actual_stroke_margin_mm'):
                    np.testing.assert_allclose(independent[field],score[field],atol=1.e-12,rtol=1.e-12)
                assert score['recovery_s']==independent['recovery_s']
                if m.startswith('M_'):
                    active=(x['t']>=START)&(x['t']<STOP)
                    measured=np.isfinite(x['sense_rate'][active]).all()
                    assert measured
                    checks[name][m]=dict(
                      relative_velocity_estimator=spectra(x['relative_v'][active],
                               (x['relative_v']+x['sense_rate'][:,:3])[active]),
                      world_angular_velocity_estimator=spectra(x['world_omega'][active],
                               (x['world_omega']+x['sense_rate'][:,3:])[active]))
    with (out/'common_h1.csv').open('x',newline='') as stream:
        writer=csv.writer(stream)
        writer.writerow(('case','channel','axis','hz','method','gain','phase_deg','wrapped_phase_delay_ms','coherence'))
        writer.writerows(output)
    write_json(out/'diagnostics.json',dict(estimator_phase=checks,common_h1_rows=len(output),frame_counts=frame_counts,
                                          recomputed_all_completed_fixed=True,hardware_write_count=0))
    fig,axes=plt.subplots(2,2,figsize=(13,7.5),layout='constrained',sharex=True)
    for m in METHODS:
        path=root/'traces'/f'stroke_force_stress_{m}.npz'
        if not path.exists():
            continue
        with np.load(path) as x:
            t=x['t']
            axes[0,0].plot(t,np.rad2deg(np.linalg.norm(x['r_error'],axis=1)),label=m)
            axes[0,1].plot(t,1000*np.linalg.norm(x['p_error'],axis=1))
            axes[1,0].plot(t,np.max(abs(x['force']),axis=1))
            axes[1,1].plot(t,1000*x['min_stroke'])
    for ax,title in zip(axes.flat,('True attitude error (deg)','True task displacement (mm)',
                                   'Peak absolute per-cycle axis force (N)','Minimum physical stroke margin (mm)')):
        ax.axvspan(START,STOP,color='#9499a5',alpha=.12)
        ax.set_title(title);ax.set_xlabel('Time (s)');ax.grid(alpha=.22)
    axes[1,0].axhline(50.,color='gray',linestyle=':')
    axes[0,0].legend(ncols=2,fontsize=8)
    fig.savefig(out/'stress_limits_and_recovery.png',dpi=155)
    plt.close(fig)
    print(f'recomputed fixed metrics and {len(output)} common H1 rows')


if __name__=='__main__':
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('results',type=Path)
    cli.add_argument('--out',required=True,type=Path)
    args=cli.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    run(args.results,args.out)
