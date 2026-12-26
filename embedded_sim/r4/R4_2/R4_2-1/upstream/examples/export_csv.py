"""Export offline 100Hz logical positions; never transmits them."""
from pathlib import Path
import sys,csv,argparse
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from trajectory import PositionTrajectory,JOINT_NAMES
def main():
    p=argparse.ArgumentParser();p.add_argument('--cycles',type=int,default=8);p.add_argument('--output',type=Path,required=True);p.add_argument('--exclude-endpoint',action='store_true');a=p.parse_args()
    with a.output.open('x',encoding='utf8',newline='') as f:
        w=csv.writer(f,lineterminator='\n');w.writerow(['time_s']+[j+'_rad' for j in JOINT_NAMES])
        count=0
        for t,q in PositionTrajectory().samples_100hz(a.cycles,include_endpoint=not a.exclude_endpoint):w.writerow([format(float(x),'.17g') for x in (t,*q)]);count+=1
    print(f'EXPORTED {count} rows, 16 axes in rad; OFFLINE ONLY')
if __name__=='__main__':main()
