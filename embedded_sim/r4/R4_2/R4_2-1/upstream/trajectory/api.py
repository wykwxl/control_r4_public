"""Small handoff API around verbatim extracted V1.1-C mathematics. No actuator I/O."""
from pathlib import Path
import copy,json,math
from ._source_v1_1 import _V1_1Trajectory
ROOT=Path(__file__).resolve().parents[1]
JOINT_NAMES=tuple(json.loads((ROOT/'config/joint_map.json').read_text(encoding='utf8'))['joint_order'])

class PositionTrajectory:
    """q_model in radians; these values are NOT calibrated motor/encoder angles."""
    def __init__(self):
        self._parameters=json.loads((ROOT/'config/parameters.json').read_text(encoding='utf8'))
        self._impl=_V1_1Trajectory(copy.deepcopy(self._parameters['authoritative_C_config']))
    def parameters(self):return copy.deepcopy(self._parameters)
    def reference(self,time_s):
        """Absolute logical time since HOME starts. No clock or transport is created."""
        time_s=float(time_s)
        if not math.isfinite(time_s) or time_s<0:raise ValueError('time_s must be finite and nonnegative')
        return self._impl.sample(time_s).copy()
    def reference_at_phase(self,phase_s,*,startup=False):
        """0<=phase_s<=8; startup maps to t=3+, steady maps to t=11+."""
        phase_s=float(phase_s)
        if not math.isfinite(phase_s) or not 0<=phase_s<=8:raise ValueError('phase_s must lie in [0,8] seconds')
        return self.reference((3 if startup else 11)+phase_s)
    def phase(self,time_s):
        time_s=float(time_s)
        self.reference(time_s)  # Validate input exactly as the position API.
        p=self._impl.phase(float(time_s));home=time_s<3
        return dict(p,stage='HOME' if home else ('PRELOAD' if p['prep'] else 'LIFT_SWING_LOWER'),swing_legs=[('FL','FR','RL','RR')[i] for i in p['swing']],support_legs=[('FL','FR','RL','RR')[i] for i in p['support']],active_local_s=max(0.,p['local']-self._impl.prep),is_startup=p['cycle']==1,contact_confirmed='UNAVAILABLE: trajectory has no contact feedback')
    def samples_100hz(self,cycles=8,*,include_endpoint=True):
        """HOME plus N cycles. Endpoint is for checks; do not send it twice when joining."""
        if not isinstance(cycles,int) or isinstance(cycles,bool) or cycles<1:raise ValueError('cycles must be a positive integer')
        end_tick=(3+8*cycles)*100
        for k in range(end_tick+int(include_endpoint)):
            t=k/100.;yield t,self.reference(t)
