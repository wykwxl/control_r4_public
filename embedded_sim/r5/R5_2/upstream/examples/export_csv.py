from pathlib import Path
import sys,csv
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from trajectory import PositionTrajectory,JOINT_NAMES
path=ROOT/'runtime/exports/reference_100hz_HOME_startup_steady.csv';path.parent.mkdir(parents=True,exist_ok=True)
with path.open('w',encoding='utf8',newline='') as f:
    w=csv.writer(f);w.writerow(['time_s',*JOINT_NAMES])
    for t,q in PositionTrajectory().samples_100hz(cycles=2):w.writerow([format(t,'.2f'),*[format(v,'.17g') for v in q]])
print(path)
