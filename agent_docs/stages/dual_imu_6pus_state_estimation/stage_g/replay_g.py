"""Causal 200Hz replay of immutable E0/M1/A/B/E1/F3 raw messages."""
from g_adapter import *
from control_adapter import IncrementalTranslation
from data import load
import argparse,csv

SESSIONS={
 'e0':'e0_20261126_140308_600495',
 'm1':'M1_regression_20261127_123150',
 'stage_a':'extrinsic_calibration/A_rx_batch_real_20261127_223300',
 'stage_b':'extrinsic_calibration/B_rigid_real_20261128_01',
 'e1':'Stage_E1_real_20261128_02',
 'f3_01':'Stage_F_20261128_193337/F3_random_20261128_195801',
 'f3_02':'Stage_F_20261128_193337/F3_random_20261128_202306',
 'translation':'Stage_F_20261128_193337/F3_random_translation_20261128_220000_14808'}


def replay(name,out):
    source=ROOT/'results/dual_imu_6pus_state_estimation'/SESSIONS[name];data=load(source,name);core=StageGCore(bundle(),data.metadata['geometry'])
    events=sorted([(r['monotonic_ns'],0,r) for r in data.base]+[(r['monotonic_ns'],1,r) for r in data.platform]+[(r['monotonic_ns'],2,r) for r in data.joints],key=lambda x:(x[0],x[1]))
    start=min(data.base[0]['monotonic_ns'],data.platform[0]['monotonic_ns']);static=[];origin={};models={k:DualTranslation(f) for k,f in [('G_004',.04),('G_006',.06),('G_008',.08)]}
    arrays={k:[] for k in [*models,'E1']};stamps=[];rel=[];inputs=[];future=0;last=0;before=__import__('time').perf_counter()
    for stamp,kind,row in events:
        if kind==2:core.joint(row);continue
        core.imu('B' if kind==0 else 'P',row)
        if kind!=0:continue
        packet=core.step(stamp)
        if packet is None or packet['base'].get('stage_g_translation') is None:continue
        g=packet['base']['stage_g_translation'];inputs.append([stamp,*(g['a_B_W'] if g['a_B_W'] is not None else [np.nan]*3),*(g['a_P_W'] if g['a_P_W'] is not None else [np.nan]*3),*g['d_W'],*g['d_dot_W']]);t=(stamp-start)*1e-9
        future+=int(any(v is not None and v>stamp for v in g['input_source_ns'].values()))
        current={k:f.step(stamp,g['a_B_W'],g['a_P_W'],g['d_W'],g['d_dot_W']) for k,f in models.items()}
        if t<8.:
            
            if all(g['current_acceleration_valid']):static.append([*g['a_B_W'],*g['a_P_W']])
            continue
        if not origin:
            if len(static)<20:raise ValueError('insufficient pre-motion samples')
            s=np.array(static);B=s[:,:3];P=s[:,3:]
            for k,gg in current.items():origin[k]=TranslationOrigin(dict(packet['base'],stage_g_translation=gg),B.mean(0),P.mean(0),B.var(0),P.var(0),len(s),allow_missing_propagation=True)
            origin['E1']=IncrementalTranslation(packet['base'],B.mean(0));activation=stamp
        for k,gg in current.items():
            b=origin[k].get(dict(packet['base'],stage_g_translation=gg));arrays[k].append(np.r_[b.p_WB,b.v_WB])
        b=origin['E1'].get(packet['base']);arrays['E1'].append(np.r_[b.p_WB,b.v_WB])
        stamps.append(stamp);rel.append(np.r_[packet['p'],packet['v'],Rotation.from_matrix(packet['R']).as_quat()])
    out.mkdir(parents=True,exist_ok=False);np.savez_compressed(out/'mechanical_inputs.npz',values=np.array(inputs));stamps=np.array(stamps,np.int64);time=(stamps-activation)*1e-9;metrics=[]
    for k,values in arrays.items():
        x=np.array(values);np.savez_compressed(out/(k+'.npz'),stamp_ns=stamps,p_base_m=x[:,:3],v_base_m_s=x[:,3:],relative=np.array(rel))
        window=time<=25.;ind=np.flatnonzero(window)
        metrics.append(dict(dataset=name,method=k,samples=len(x),early25_p_RMS_mm=(rms(x[window,:3])*1000).tolist(),early25_v_RMS_mm_s=(rms(x[window,3:])*1000).tolist(),
            at25_p_mm=(x[ind[-1],:3]*1000).tolist(),full_p_max_abs_mm=(1000*np.max(abs(x[:,:3]),axis=0)).tolist(),
            fixed_Base_condition=name in ['e0','m1','stage_a'],absolute_position_truth_available=False))
    save(out/'metrics.json',dict(source=str(source),raw_source=data.source,issues=data.issues,outputs=len(stamps),output_rate_hz=(len(stamps)-1)*1e9/(stamps[-1]-stamps[0]),future_uses=future,
        input_gaps=core.translation.gaps,missing_prediction_counts=core.translation.missing_counts,activation='first 8s assumed stationary baseline; no reset after activation',metrics=metrics,hardware_write_count=0,runtime_s=__import__('time').perf_counter()-before))
    print(name,'outputs',len(stamps),'runtime_s',round(__import__('time').perf_counter()-before,2),'early25',metrics,flush=True)
    return metrics


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);p.add_argument('--only',nargs='+',choices=SESSIONS);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False)
    for name in a.only or SESSIONS:replay(name,a.out/name)
