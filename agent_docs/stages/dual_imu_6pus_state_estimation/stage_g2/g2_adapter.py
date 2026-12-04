"""Additive G2 outer reference adapter; native attitude/PID/UART unchanged."""
import g2_bootstrap
from g2_bootstrap import STAGE_G2
from g_adapter import *
from g2_reference import ResourceReference
from g2_stop import CommonPathStop as FastStop

PARAMETERS=json.loads((STAGE_G2/'parameters.json').read_text())

class StageG2Plan(StageGPlan):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs);old=self.governor
        self.governor=ResourceReference(self.initial_q,self.kinematics,old.vmax,old.amax,
             condition=PARAMETERS['condition_request'],allocate=PARAMETERS['allocate_cartesian_axes'],band_hz=PARAMETERS['translation_design_band_hz'])
        self.governor.low=old.low.copy();self.governor.high=old.high.copy()
    def target(self,phase,elapsed_s):
        packet=getattr(self.source,'latest',None) or getattr(self.source,'packet',None)
        self.governor.attitude_p=None
        if phase=='stabilize' and elapsed_s>=self.baseline_s and packet is not None:
            self.governor.attitude_p=np.asarray(packet['base']['R_WB']).T@self.world_target_p
        pose,q=super().target(phase,elapsed_s)
        if phase=='stabilize':self.control_diagnostics['stage_g2_reference']=self.governor.extra
        self.control_diagnostics['stage_g2_mode']=self.control_diagnostics.get('stage_e_mode')
        return pose,q
    def runout_target(self,phase,elapsed_s,packet):
        if self.g_stop is None:
            self.g_stop=FastStop(self.governor)
            self.runout_metadata=serializable(dict(incoming_pose=self.last_pose,incoming_reference_velocity_m_s=self.governor.v,
                endpoint_semantics='retained G1 common incoming task-twist path; fast verified interval search; no HOME'))
        return super().runout_target(phase,elapsed_s,packet)
    def summary(self):
        d=super().summary();d.update(trajectory='stage_g2_resource_aware_XYZ',stage_g2_parameters=PARAMETERS,
          translation_filter='G1 retained after static drift/phase candidate comparison',runout='G1 nonmonotone feasibility with fast analytic queries and native exact IK acceptance')
        return d
    def console_plan(self):return super().console_plan().replace('STAGE_G','STAGE_G2')+'\nStage G2: attitude preserved; conditioned XYZ and Cartesian allocation; original limits'

