"""Stage E1 preserves the controller and coordinate governor policy."""
from optimizations import *
from plan import StageEPlan

class StageE1Core(StageECore):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs);self.actuators=CachedActuatorHistory(self.geometry.baseline.kin.geometry_config)

class StageE1Plan(StageEPlan):
    translation_origin_factory=ExactIncrementalTranslation
    use_coordinated_pose=True
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs);old=self.governor
        self.governor=TimedCoordinatedReference(self.initial_q,self.kinematics,old.vmax,old.amax)
        self.governor.low=old.low.copy();self.governor.high=old.high.copy()
    def target(self,phase,elapsed_s):
        pose,q=super().target(phase,elapsed_s)
        # Latest monitor input is separate from the unchanged causal input
        # stored under attitude.imu. Fresh data cannot redeem a stale target.
        self.control_diagnostics['latest_imu']=self.source.snapshot(self.clock())
        if phase not in ('initial_hold','final_hold','runout'):
            self.control_diagnostics.update(coordinate_solver_budget_exits=self.governor.last_result['solver_budget_exits'],
                coordinate_solver_work_ns=self.governor.last_result['solver_work_ns'])
        return pose,q
    def summary(self):
        d=super().summary();d.update(trajectory='stage_e1_coordinated_six_dof',reference_compute_budget_ms=8.,
            imu_monitor='latest_imu separate from original reference-derived imu; both keep 100ms validation')
        return d
