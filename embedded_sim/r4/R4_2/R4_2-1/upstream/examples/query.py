"""Print references only; no hardware or MuJoCo dependency."""
from pathlib import Path
import sys,argparse,json
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from trajectory import PositionTrajectory,JOINT_NAMES
def main():
    p=argparse.ArgumentParser();g=p.add_mutually_exclusive_group();g.add_argument('--time',type=float);g.add_argument('--phase',type=float);p.add_argument('--startup',action='store_true');a=p.parse_args()
    if a.startup and a.phase is None:p.error('--startup requires --phase')
    lib=PositionTrajectory();t=(3 if a.startup else 11)+a.phase if a.phase is not None else (a.time if a.time is not None else 4.)
    q=lib.reference_at_phase(a.phase,startup=a.startup) if a.phase is not None else lib.reference(t)
    print(json.dumps(dict(status='SIM_ONLY / NOT HARDWARE VALIDATED',time_s=t,unit='rad',phase=lib.phase(t),q_model={j:float(x) for j,x in zip(JOINT_NAMES,q)}),ensure_ascii=False,indent=2))
if __name__=='__main__':main()
