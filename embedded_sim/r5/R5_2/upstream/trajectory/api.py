"""V0_1-R4_1: frozen AntiFold mathematics with support compensation disabled."""
from pathlib import Path
import copy,json,math
from ._source_v1_1 import _V1_1Trajectory
ROOT=Path(__file__).resolve().parents[1]
JOINT_NAMES=tuple(json.loads((ROOT/'config/joint_map.json').read_text(encoding='utf8'))['joint_order'])

class PositionTrajectory:
    def __init__(self):
        self._parameters=json.loads((ROOT/'config/parameters.json').read_text(encoding='utf8'))
        config=copy.deepcopy(self._parameters['trajectory_config'])
        if config.get('support_deg')!=0 or config.get('support_rise_extra_s')!=0:
            raise ValueError('V0_1-R4_1 requires disabled support compensation')
        self._impl=_V1_1Trajectory(config)
        self._impl.meta={'version':'V0_1-R4_1','status':'SIM_ONLY / NOT HARDWARE VALIDATED'}
        self.home=self._impl.home;self.period=self._impl.period;self.prep=self._impl.prep
        self.config=copy.deepcopy(self._impl.config)
    def parameters(self):return copy.deepcopy(self._parameters)
    def reference(self,time_s):
        time_s=float(time_s)
        if not math.isfinite(time_s) or time_s<0:raise ValueError('time_s must be finite and nonnegative')
        return self._impl.sample(time_s).copy()
    def sample(self,time_s):return self.reference(time_s)
    def valid(self,q):return self._impl.valid(q)
    def reference_at_phase(self,phase_s,*,startup=False):
        phase_s=float(phase_s)
        if not math.isfinite(phase_s) or not 0<=phase_s<=8:raise ValueError('phase_s must lie in [0,8]')
        return self.reference((3 if startup else 11)+phase_s)
    def phase(self,time_s):
        self.reference(time_s)
        p=self._impl.phase(float(time_s));home=time_s<3
        return dict(p,stage='HOME' if home else ('PREPARE' if p['prep'] else 'LIFT_SWING_LOWER'),
            active_local_s=max(0.,p['local']-self.prep),support_compensation_deg=0,
            load_pretransfer='NOT IMPLEMENTED',startup=p['cycle']==1)
    def samples_100hz(self,cycles=2,*,include_endpoint=True):
        if not isinstance(cycles,int) or isinstance(cycles,bool) or cycles<1:raise ValueError('cycles must be a positive integer')
        end_tick=(3+8*cycles)*100
        for k in range(end_tick+int(include_endpoint)):
            t=k/100.;yield t,self.reference(t)
    def preflight(self):return self._impl.preflight()
