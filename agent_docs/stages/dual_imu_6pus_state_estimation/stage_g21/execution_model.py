"""Small positive-gain first-order *closed-loop* position model.

Fit actual feedback increments against held reference error. This is not a
communication delay. Training and validation are disjoint contiguous segments.
"""
import json
import numpy as np
from scipy.optimize import least_squares


def predict(q, reference, dt, rates):
    return reference+(np.asarray(q)-reference)*np.exp(-np.asarray(rates)*dt)


def fit(rows, split_ns):
    train=[r for r in rows if r['ns']<split_ns]
    q=np.array([r['actual_positions_steps'] for r in train])*25e-6+.025
    u=np.array([r['target_positions_steps'] for r in train])*25e-6+.025
    dt=np.diff([r['ns'] for r in train])*1e-9
    rates=[];metrics=[]
    for j in range(6):
        # Two adjacent actual states are observed before training cut. No
        # centered derivative, xcorr-derived delay, or future reference input.
        def residual(logk):return (predict(q[:-1,j],u[:-1,j],dt,np.exp(logk[0]))-q[1:,j])/25e-6
        opt=least_squares(residual,[np.log(5.)],bounds=([np.log(.05)],[np.log(100.)]),loss='soft_l1',f_scale=1.)
        k=float(np.exp(opt.x[0]));rates.append(k)
        metrics.append(dict(axis=j+1,rate_per_s=k,time_constant_s=1/k,train_increment_rmse_steps=float(np.sqrt(np.mean(residual([np.log(k)])**2)))))
    return dict(kind='positive first-order closed-loop position, ZOH reference',rates_per_s=rates,
                training_end_exclusive_ns=int(split_ns),training_rows=len(train),axes=metrics,
                assumptions='local nominal model; load, friction, coupling and nonlinear native force PID omitted',hardware_write_count=0)


def validate(rows, model):
    rr=[r for r in rows if r['ns']>=model['training_end_exclusive_ns']]
    q=np.array([r['actual_positions_steps'] for r in rr])*25e-6+.025
    u=np.array([r['target_positions_steps'] for r in rr])*25e-6+.025
    dt=np.diff([r['ns'] for r in rr])*1e-9;k=np.array(model['rates_per_s'])
    one=predict(q[:-1],u[:-1],dt[:,None],k)
    free=[q[0].copy()]
    for i,t in enumerate(dt):free.append(predict(free[-1],u[i],t,k))
    return dict(validation_rows=len(rr),one_step_RMSE_steps=np.sqrt(np.mean(((one-q[1:])/25e-6)**2,axis=0)).tolist(),
                free_run_RMSE_steps=np.sqrt(np.mean(((free-q)/25e-6)**2,axis=0)).tolist(),
                validation_start_ns=rr[0]['ns'],model_error_not_measurement_noise=True)


def load(path):
    data=json.loads(path.read_text())
    rates=np.array(data['rates_per_s'],float)
    if rates.shape!=(6,) or not np.isfinite(rates).all() or np.any(rates<=0):raise ValueError('invalid identified rates')
    return data

