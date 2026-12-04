"""Equivalent Stage E mathematics with bounded optimization work; no hardware."""
import sys,time
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'stage_e'))
from core import *
from control_adapter import IncrementalTranslation,BaseReference
from scipy.optimize import minimize

class ExactIncrementalTranslation(IncrementalTranslation):
    def get(self,base):
        t=float(base['filter_clock_s'])-self.clock0
        if t<0:raise ValueError('incremental filter clock rollback')
        a=self.wl-self.wh;ew=np.exp(-self.wl*t);eh=np.exp(-self.wh*t)
        if abs(a)<1e-8:L=t*ew;M=.5*t*t*ew
        else:L=(eh-ew)/a;M=(eh-ew-a*t*ew)/(a*a)
        x=self.x0-self.equilibrium
        reference=self.equilibrium+np.vstack([eh*x[0],ew*x[1]-L*x[0],ew*(x[2]+t*x[1])-M*x[0]])
        delta=np.asarray(base['filter_state'])-reference
        return BaseReference(int(base['stamp_ns']),np.asarray(base['R_WB']),delta[2],delta[1]-self.wl*delta[2],np.asarray(base['omega_B']),'band_limited')

class CachedActuatorHistory(ActuatorHistory):
    """Same 0.12s quadratic fit; fit once per new RX set, age on every query."""
    def __init__(self,g):super().__init__(g);self.key=None;self.cached=None;self.fit_count=0
    def at(self,now):
        selected=[[(t,q) for t,q in h if t<=now] for h in self.axes]
        if any(len(h)<5 or now-h[-1][0]>150_000_000 for h in selected):return None
        key=tuple((h[0][0],h[-1][0],len(h)) for h in selected)
        if key!=self.key:
            q=[];v=[];a=[];rx=[];span=[]
            for h in selected:
                times=(np.array([x[0] for x in h],np.int64)-h[-1][0])*1e-9
                X=np.column_stack([np.ones(len(h)),times,.5*times*times]);coef=np.linalg.lstsq(X,np.array([x[1] for x in h]),rcond=None)[0]
                q.append(h[-1][1]);v.append(coef[1]);a.append(coef[2]);rx.append(h[-1][0]);span.append(-times[0])
            self.cached=dict(q_m=q,qd_m_s=v,qdd_m_s2=a,axis_rx_ns=rx,fit_span_s=span,
                method='cached causal quadratic fit, last raw q, 0.12s window; no future observations')
            self.key=key;self.fit_count+=1
        return dict(self.cached,age_s=((now-np.asarray(self.cached['axis_rx_ns'],np.int64))*1e-9).tolist())

class SolverBudgetReached(Exception):pass

class TimedCoordinatedReference(CoordinatedReference):
    budget_ns=8_000_000
    def update(self,*args,**kwargs):
        self.solve_start=time.perf_counter_ns();self.deadline=self.solve_start+self.budget_ns;self.budget_exits=0
        d=super().update(*args,**kwargs);d.update(solver_budget_exits=self.budget_exits,solver_work_ns=time.perf_counter_ns()-self.solve_start)
        return d
    def optimize(self,fun,x0,**kwargs):
        c=kwargs['constraints'];best=None;best_cost=np.inf;calls=0
        def checked(x):
            nonlocal best,best_cost,calls
            if best is not None and time.perf_counter_ns()>=self.deadline:raise SolverBudgetReached()
            value=c['fun'](x);calls+=1
            if min(value)>=-1e-7 and np.all(np.asarray(x)>=0) and np.all(np.asarray(x)<=1):
                score=fun(x)
                if score<best_cost:best=np.asarray(x).copy();best_cost=score
            if time.perf_counter_ns()>=self.deadline or calls>=128:raise SolverBudgetReached()
            return value
        options=dict(kwargs);options['constraints']=dict(c,fun=checked)
        try:return minimize(fun,x0,**options)
        except SolverBudgetReached:
            self.budget_exits+=1
            if best is None:raise RuntimeError('coordinated solver budget exhausted without a feasible current task pose')
            # A current-step exact-IK feasible candidate, never a re-dated old
            # control reference. The base governor still checks all limits.
            return SimpleNamespace(x=best,nit=0,message='bounded current-step feasible candidate')
