from pathlib import Path
import sys,json
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import numpy as np
from trajectory import PositionTrajectory,JOINT_NAMES
import test_trajectory
def main():
    test_trajectory.main();lib=PositionTrajectory()
    expected=tuple(f'{leg}_j{j}' for leg in ('front_left','front_right','rear_left','rear_right') for j in range(1,5))
    assert JOINT_NAMES==expected
    fixture=np.load(ROOT/'tests/data/authoritative_reference.npz',allow_pickle=False)
    error=0.
    for t,q in zip(fixture['t'],fixture['q']):error=max(error,float(np.max(abs(lib.reference(float(t))-q))))
    assert error<1e-12,('AUTHORITY_MISMATCH',error)
    mapping=json.loads((ROOT/'config/joint_map.json').read_text(encoding='utf8'))
    assert mapping['qpos_indices']==list(range(7,23)) and mapping['qvel_indices']==list(range(6,22)) and mapping['actuator_indices']==list(range(16))
    limits=json.loads((ROOT/'config/model_runtime.json').read_text(encoding='utf8'))['joint_range_deg']
    limits=np.deg2rad(limits);assert np.all(fixture['q']>=limits[:,0]) and np.all(fixture['q']<=limits[:,1])
    out=ROOT/'runtime/tests/authority_comparison.json';out.parent.mkdir(parents=True,exist_ok=True)
    out.write_text(json.dumps(dict(passed=True,points=len(fixture['t']),max_error_rad=error,axis_order=True,model_limits=True,hardware_validated=False),indent=2)+'\n',encoding='utf8')
    print('DELIVERY_TESTS_PASS authority points',len(fixture['t']),'max_error_rad',error)
if __name__=='__main__':main()
