"""Metrics on physical plant truth. Failed runs remain in the denominator."""
import numpy as np
from scipy.signal import coherence, csd, welch

from profiles import START, STOP


def rms_norm(x):
    return float(np.sqrt(np.mean(np.sum(x*x, axis=1))))


def spectra(source, observed):
    bands = []
    for axis in range(3):
        a,b=source[:,axis],observed[:,axis]
        if np.ptp(a) < 1.e-12 or np.ptp(b) < 1.e-12:
            bands.append(dict(freq_hz=[],gain=[],phase_deg=[],coherence=[],phase_delay_ms=[],weighted_gain=None))
            continue
        f,sxx=welch(a,fs=50,nperseg=128,noverlap=64)
        _,sxy=csd(a,b,fs=50,nperseg=128,noverlap=64)
        _,coh=coherence(a,b,fs=50,nperseg=128,noverlap=64)
        use=(f>=.35)&(f<=5.)&(sxx>max(1.e-12,.025*sxx.max()))&(coh>=.6)
        H=sxy[use]/sxx[use]
        phase=np.angle(H,deg=True)
        bands.append(dict(freq_hz=f[use],gain=abs(H),phase_deg=phase,coherence=coh[use],
                          phase_delay_ms=-1000*phase/(360*f[use]),
                          weighted_gain=float(np.sqrt(np.average(abs(H)**2,weights=sxx[use]))) if use.any() else None))
    return bands


def recover(t,a,p,v):
    ok=(np.linalg.norm(a,axis=1)<=.5)&(np.linalg.norm(p,axis=1)<=.85)&(np.linalg.norm(v,axis=1)<=3.)
    start=None
    for stamp,good in zip(t,ok):
        if not good:
            start=None
        elif start is None:
            start=stamp
        elif stamp-start>=1.-1.e-10:
            return float(start-STOP)
    return None


FIELDS=('attitude_deg','position_mm','speed_mm_s','angular_rate_deg_s')


def evaluate(trace, failure, with_spectra=False):
    if failure or not trace:
        return dict(failure=failure or 'no samples', frames=len(trace.get('t',[])))
    t=trace['t']
    active=(t>=START)&(t<STOP)
    tail=t>=STOP
    late=t>=t[-1]-2.
    a=np.rad2deg(trace['r_error']);p=1000*trace['p_error'];v=1000*trace['task_velocity']
    absolute=1000*trace['p_absolute_error'];absolute_v=1000*trace['absolute_velocity']
    w=np.rad2deg(trace['world_omega'])
    baser=np.rad2deg(trace['base_omega']);basev=1000*trace['base_velocity']
    control=trace['force']
    a_rms,p_rms,v_rms,w_rms=(rms_norm(z[active]) for z in (a,p,v,w))
    ratio_w=w_rms/rms_norm(baser[active]) if rms_norm(baser[active])>1.e-6 else None
    ratio_x=rms_norm(absolute_v[active])/rms_norm(basev[active]) if rms_norm(basev[active])>1.e-6 else None
    sense_pose=trace['sense_pose'][active]
    sense_rate=trace['sense_rate'][active]
    measured=np.isfinite(sense_pose).all(1)
    data=dict(failure=None,frames=len(t),active_frames=int(active.sum()),
              attitude_deg=a_rms,position_mm=p_rms,speed_mm_s=v_rms,angular_rate_deg_s=w_rms,
              position_abs_mm=rms_norm(absolute[active]),speed_abs_mm_s=rms_norm(absolute_v[active]),
              axes_attitude_deg=np.sqrt(np.mean(a[active]**2,axis=0)),
              axes_position_mm=np.sqrt(np.mean(p[active]**2,axis=0)),
              angular_transmission=ratio_w,absolute_linear_transmission=ratio_x,
              angular_suppression_db=-20*np.log10(ratio_w) if ratio_w else None,
              absolute_linear_suppression_db=-20*np.log10(ratio_x) if ratio_x else None,
              recovery_s=recover(t[tail],a[tail],p[tail],v[tail]),
              late_attitude_deg=rms_norm(a[late]),late_position_mm=rms_norm(p[late]),late_speed_mm_s=rms_norm(v[late]),
              late_abs_position_mm=rms_norm(absolute[late]),
              tail_integral_deg_s=float(np.trapz(np.linalg.norm(a[tail],axis=1),t[tail])),
              peak_attitude_deg=float(np.max(np.linalg.norm(a,axis=1))),
              peak_position_mm=float(np.max(np.linalg.norm(p,axis=1))),
              minimum_actual_stroke_margin_mm=float(np.min(trace['min_stroke'])*1000),
              slider_min_mm=1000*np.min(trace['slider'],axis=0),slider_max_mm=1000*np.max(trace['slider'],axis=0),
              target_slider_min_mm=1000*np.min(trace['target_slider'],axis=0),
              target_slider_max_mm=1000*np.max(trace['target_slider'],axis=0),
              stroke_limited_frames=int(np.sum(trace['stroke_scale']<1.)),
              force_limited_frames=int(trace['force_clipped'].any(axis=1).sum()),
              ladrc_limited_frames=int(trace['ladrc_clipped'].any(axis=1).sum()),
              force_limited_axes=trace['force_clipped'].sum(0),
              peak_force_n=float(abs(control).max()),force_rms_n=float(np.sqrt(np.mean(control[active]**2))),
              incremental_force_rms_n=float(np.sqrt(np.mean((control[active]-np.mean(control[t<START],axis=0))**2))),
              force_step_peak_n=float(abs(np.diff(control,axis=0)).max()),
              feedback_age_ms_p50_p95_p99=np.percentile(1000*trace['feedback_age'],[50,95,99]))
    if measured.any():
        p_e, rate_e=sense_pose[measured],sense_rate[measured]
        data['estimator_rmse']={'position_mm':1000*rms_norm(p_e[:,:3]),
                               'attitude_deg':np.rad2deg(rms_norm(p_e[:,3:])),
                               'speed_mm_s':1000*rms_norm(rate_e[:,:3]),
                               'angular_deg_s':np.rad2deg(rms_norm(rate_e[:,3:]))}
    if with_spectra:
        data['h1_base_to_platform_angular']=spectra(baser[active],w[active])
        data['h1_base_to_platform_absolute_linear']=spectra(basev[active],absolute_v[active])
    return data
