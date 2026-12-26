"""Run from any current directory using Python with NumPy installed."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from trajectory import PositionTrajectory,JOINT_NAMES
trajectory=PositionTrajectory()
print(trajectory.parameters()['status'])
print(trajectory.phase(5.3))
for name,q in zip(JOINT_NAMES,trajectory.reference(5.3)):print(f'{name}: {q:.12f} rad')
