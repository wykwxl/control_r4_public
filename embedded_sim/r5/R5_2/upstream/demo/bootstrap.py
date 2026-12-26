"""Delivery bootstrap: installed external Python libraries only."""
from pathlib import Path
import sys,os,json
sys.dont_write_bytecode=True
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
import numpy as np
import mujoco
from trajectory import PositionTrajectory,JOINT_NAMES
LEGS=('front_left','front_right','rear_left','rear_right');DEG=180/np.pi
def write(path,value):
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf8')
