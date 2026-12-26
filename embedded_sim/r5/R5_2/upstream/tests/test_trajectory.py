"""Only necessary single-version trajectory tests; no candidate search."""
from pathlib import Path
import sys,json,hashlib,ast
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
import numpy as np
from trajectory import PositionTrajectory,JOINT_NAMES
from trajectory._source_v1_1 import _V1_1Trajectory
DEG=180/np.pi

def main():
    lib=PositionTrajectory();impl=lib._impl
    old=_V1_1Trajectory(json.loads((ROOT/'docs/evidence/original_C_config.json').read_text(encoding='utf8')))
    assert impl.config['support_deg']==0 and impl.config['support_rise_extra_s']==0
    assert lib.period==8 and lib.prep==.5 and impl.config['level_begin']==1.2 and impl.config['level_end']==2.9
    preflight=lib.preflight();times=np.arange(0,19.0001,.01);refs=[]
    j13_error=0.;j2_raw_error=0.;support_j4_raw_error=0.;swing_j4_error=0.
    for t in times:
        q=lib.reference(float(t));refs.append(q);before=q.copy();oldq=old.sample(float(t));raw=old.uncompensated(float(t))
        j13_error=max(j13_error,float(np.max(abs(q[::2]-oldq[::2]))))
        j2_raw_error=max(j2_raw_error,float(np.max(abs(q[1::4]-raw[1::4]))))
        p=impl.phase(float(t))
        if t>=3:
            for l in p['support']:support_j4_raw_error=max(support_j4_raw_error,abs(q[4*l+3]-raw[4*l+3]))
            if not p['prep']:
                for l in p['swing']:swing_j4_error=max(swing_j4_error,abs(q[4*l+3]-oldq[4*l+3]))
        assert np.array_equal(q,before)
        assert abs(q[1]+q[13])<1e-12 and abs(q[5]+q[9])<1e-12,'J2_DIAGONAL_MIRROR'
        assert abs(q[3]+q[15])<1e-12 and abs(q[7]+q[11])<1e-12,'J4_DIAGONAL_MIRROR'
    refs=np.array(refs)
    assert max(j13_error,j2_raw_error,support_j4_raw_error,swing_j4_error)<1e-12
    assert abs(np.max(abs(refs[:,::4]))*DEG-40)<1e-5
    assert abs(np.max(abs(refs[:,1::4]))*DEG-35)<1e-5
    assert np.max(abs(refs[:,2::4]+.9*refs[:,::4]))<1e-12
    assert np.max(abs(lib.reference(3)-lib.reference(11)))>.1
    assert max(np.max(abs(lib.reference(11+t)-lib.reference(19+t))) for t in np.arange(0,8,.01))<1e-12
    q=lib.reference(5);q[0]=100;assert lib.reference(5)[0]!=100
    for x in (-1,float('nan'),float('inf')):
        try:lib.reference(x)
        except ValueError:pass
        else:raise AssertionError('Invalid input accepted')
    for file in (ROOT/'trajectory').rglob('*.py'):
        tree=ast.parse(file.read_text(encoding='utf8'))
        assert not any(isinstance(n,(ast.Import,ast.ImportFrom)) and any(k in ast.get_source_segment(file.read_text(encoding='utf8'),n) for k in ('mujoco','serial','socket','canopen')) for n in ast.walk(tree))
    evidence=dict(passed=True,reference_samples=len(times),preflight=preflight,J1_J3_unchanged_error_rad=j13_error,
        J2_matches_uncompensated_original_error_rad=j2_raw_error,support_J4_matches_original_hold_error_rad=support_j4_raw_error,
        active_swing_J4_matches_authoritative_C_error_rad=swing_j4_error,zero_support_compensation=True,
        normal_J2_35deg_lift_preserved=True,mirror_passed=True,startup_not_loopable=True,steady_start_11s=True,
        numeric_reference_sha256=hashlib.sha256(refs.tobytes()).hexdigest(),API_has_no_dynamics_or_transport_imports=True)
    out=ROOT/'runtime/tests/trajectory_tests.json';out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(evidence,ensure_ascii=False,indent=2)+'\n',encoding='utf8')
    print('V0_1_R4_1_TRAJECTORY_TESTS_PASS',len(times),'samples; support J2/J4 extra = 0',flush=True)

if __name__=='__main__':main()
