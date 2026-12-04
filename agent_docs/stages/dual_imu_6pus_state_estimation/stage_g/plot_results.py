"""Scientific plots/tables from saved Stage G computations; no hardware access."""
from bootstrap import *
from reuse_c import *
from evaluate_references import rows,csv_save
from replay_g import SESSIONS
import argparse
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main(out):
    plots=out/'plots';plots.mkdir(exist_ok=False)
    freq=np.geomspace(.015,2,500);s=2j*np.pi*freq
    H=dict(E1=s**3/((s+2*np.pi*.08)*(s+2*np.pi*.15)**2),G_008=(s/(s+2*np.pi*.08))**3,G_006=(s/(s+2*np.pi*.06))**3)
    fig,ax=plt.subplots(2,1,figsize=(9,7))
    table=[]
    for label,h in H.items():
        ax[0].semilogx(freq,abs(h),label=label);ax[1].semilogx(freq,np.rad2deg(np.unwrap(np.angle(h))+2*np.pi),label=label)
        for f in [.05,.1,.15,.25,.5,1.]:
            z=2j*np.pi*f;v=z**3/((z+2*np.pi*.08)*(z+2*np.pi*.15)**2) if label=='E1' else (z/(z+2*np.pi*(.08 if label=='G_008' else .06)))**3
            table.append(dict(method=label,frequency_hz=f,amplitude=abs(v),phase_deg=float(np.rad2deg(np.angle(v))),real_part=float(v.real),independent_XYZ_truth=False))
    for a in ax:a.grid();a.legend();a.set_xlabel('frequency Hz (model response, no prescribed manual frequency)')
    ax[0].set_ylabel('ideal position transfer magnitude');ax[1].set_ylabel('phase deg, positive = estimate leads')
    fig.tight_layout();fig.savefig(plots/'translation_filter_response.png',dpi=160);plt.close(fig);csv_save(out/'filter_response.csv',table)
    chains=[]
    for name in ['force_20261122','e1','f3_01','f3_02','translation']:
        old=name.startswith('force')
        session=Path('/home/lyapunov/6pus_bone_drill_force_control/results/mode3_dual_imu/run_20261122_174652_921311') if old else ROOT/'results/dual_imu_6pus_state_estimation'/SESSIONS[name]
        control=session if old else session/'control';track=rows(control/'tracking.jsonl');by={} if old else {r['command_seq']:r for r in rows(control/'parent_reference_details.jsonl')}
        native=[r for r in track if r['phase']=='stabilize' and (old or by[r['command_seq']]['attitude'].get('stage_e_mode')=='six_dof')]
        t=(np.array([r['ns'] for r in native])-native[0]['ns'])*1e-9
        req=np.array([r['target_pose_m_rad'] if old else by[r['command_seq']]['target_request']['requested_pose_m_rad'] for r in native]);ref=np.array([r['target_pose_m_rad'] for r in native]);fk=np.array([r['actual_pose_m_rad'] for r in native])
        rr=Rotation.from_euler('xyz',req[:,3:]).as_matrix();rf=Rotation.from_euler('xyz',ref[:,3:]).as_matrix();ra=Rotation.from_euler('xyz',fk[:,3:]).as_matrix()
        shape=Rotation.from_matrix(rf@rr.transpose(0,2,1)).as_rotvec();tracking=Rotation.from_matrix(ra@rf.transpose(0,2,1)).as_rotvec()
        chains.append(dict(dataset=name,reference_shaping_SO3_RMS_deg=np.rad2deg(rms(shape)).tolist(),execution_tracking_SO3_RMS_deg=np.rad2deg(rms(tracking)).tolist(),
            FK_vs_reference_XYZ_RMS_mm=(rms((fk-ref)[:,:3])*1000).tolist(),motor_tracking_RMS_steps=rms([r['position_error_steps'] for r in native]).tolist(),unshifted=True))
        fig,ax=plt.subplots(2,3,figsize=(14,7))
        for i in range(3):
            ax[0,i].plot(t,np.rad2deg(req[:,i+3]),label='raw requested');ax[0,i].plot(t,np.rad2deg(ref[:,i+3]),label='accepted IK reference');ax[0,i].plot(t,np.rad2deg(fk[:,i+3]),label='measured FK')
            ax[0,i].set_title(['Roll','Pitch','Yaw'][i]+' relative deg')
            ax[1,i].plot(t,1000*(req[:,i]-req[0,i]),label='raw requested');ax[1,i].plot(t,1000*(ref[:,i]-req[0,i]),label='reference');ax[1,i].plot(t,1000*(fk[:,i]-req[0,i]),label='measured FK');ax[1,i].set_title('XYZ'[i]+' relative increment mm')
        for a in ax.flat:a.legend(fontsize=7);a.grid();a.set_xlabel('s; original timestamps, no error-reducing shift')
        fig.tight_layout();fig.savefig(plots/(name+'_recorded_chain.png'),dpi=140);plt.close(fig)
    save(out/'recorded_chain_metrics.json',chains)
    csv_save(out/'recorded_chain_metrics.csv',[{k:json.dumps(v) if isinstance(v,list) else v for k,v in r.items()} for r in chains])
    replay=out/'validated_replay';replay_metrics=[];index=[]
    for name in SESSIONS:
        path=replay/name
        if not (path/'metrics.json').exists():continue
        meta=json.loads((path/'metrics.json').read_text());replay_metrics+=meta['metrics'];a=np.load(path/'G_008.npz');b=np.load(path/'E1.npz');inputs=np.load(path/'mechanical_inputs.npz')['values']
        missing=np.sum(np.isnan(inputs[:,1:7]),axis=0).tolist()
        index.append(dict(dataset=name,source=meta['source'],raw_source=meta['raw_source'],samples=meta['outputs'],Hz=meta['output_rate_hz'],future_uses=meta['future_uses'],input_gaps=meta['input_gaps'],missing_component_predictions=missing,
            stationary_first8s='UNVERIFIED for Stage B' if name=='stage_b' else 'assumed pre-motion/static interval; inspect recorded phases for interpretation'))
        fig,ax=plt.subplots(2,3,figsize=(13,6));t=(a['stamp_ns']-a['stamp_ns'][0])*1e-9
        for i in range(3):
            ax[0,i].plot(t,1000*b['p_base_m'][:,i],label='E1');ax[0,i].plot(t,1000*a['p_base_m'][:,i],label='G .08Hz');ax[0,i].set_title('XYZ'[i]+' inferred Base increment mm')
            ax[1,i].plot(t,1000*b['v_base_m_s'][:,i],label='E1');ax[1,i].plot(t,1000*a['v_base_m_s'][:,i],label='G .08Hz');ax[1,i].set_title('XYZ'[i]+' inferred Base velocity mm/s')
        for axis in ax.flat:axis.legend();axis.grid();axis.set_xlabel('s from activation; NOT independent truth')
        fig.tight_layout();fig.savefig(plots/(name+'_translation_replay.png'),dpi=140);plt.close(fig)
    csv_save(out/'replay_metrics.csv',[{k:json.dumps(v) if isinstance(v,list) else v for k,v in r.items()} for r in replay_metrics]);save(out/'data_index.json',index)
    csv_save(out/'data_index.csv',[{k:json.dumps(v) if isinstance(v,(list,dict)) else v for k,v in r.items()} for r in index])
    for name in ['e1','f3_01','f3_02','translation']:
        if not (out/'references'/(name+'_G.npz')).exists():continue
        fig,axes=plt.subplots(2,3,figsize=(13,7))
        for label in ['E1','G','G_attitude_only']:
            a=np.load(out/'references'/(name+'_'+label+'.npz'));x=a['values'];req=a['requested']
            for i in range(3):
                if label=='E1':axes[0,i].plot(x[:,0],np.rad2deg(req[:len(x),i+3]),'k--',alpha=.5,label='identical raw request')
                axes[0,i].plot(x[:,0],np.rad2deg(x[:,i+4]),label=label);axes[1,i].plot(x[:,0],x[:,i+7],label=label)
        for i in range(3):axes[0,i].set_title(['Roll','Pitch','Yaw'][i]+' accepted reference deg');axes[1,i].set_title('SO3 request error component deg')
        for axis in axes.flat:axis.grid();axis.legend(fontsize=7);axis.set_xlabel('s')
        fig.suptitle(name+' counterfactual reference only; NOT new hardware response');fig.tight_layout();fig.savefig(plots/(name+'_reference_detail.png'),dpi=150);plt.close(fig)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);main(p.parse_args().out)
