# 功能与用途：分发R4_2模型检查、冻结参考预览和有限轨迹导出，仅调用显式构建的离线程序。
"""Uploaded J140_A090/J4-HOME-held reference entry. No hardware access."""
import argparse
from pathlib import Path
import subprocess
import sys

SOURCE=Path(__file__).resolve().parent
ROOT=SOURCE.parents[2]

def main():
    parser=argparse.ArgumentParser(description='R4_2 uploaded 7s position profile; reference preview/check, no motor commands')
    parser.add_argument('action',choices=['model','static','gait','view','export','verify'])
    parser.add_argument('--build-dir',type=Path,default=ROOT/'build/R4_2')
    parser.add_argument('--cycles',type=int,choices=[2,4,8],default=8)
    parser.add_argument('--hardware-trajectory',type=Path)
    parser.add_argument('--start-paused',action='store_true')
    parser.add_argument('--exit-on-complete',action='store_true')
    parser.add_argument('--continuous',action='store_true')
    args=parser.parse_args();build=args.build_dir.resolve()
    def call(command):
        print('R4_2 uploaded reference: '+' '.join(map(str,command)),flush=True)
        subprocess.run(list(map(str,command)),cwd=ROOT,check=True)
    if args.hardware_trajectory and args.action!='export':raise RuntimeError('--hardware-trajectory requires export')
    if args.action=='model':
        call([build/'r4_2_export','--check-model']);return
    if args.action=='view':
        command=[build/'r4_2_sim','--cycles',str(args.cycles)]
        if args.start_paused:command+=['--start-paused']
        if args.exit_on_complete:command+=['--exit-on-complete']
        if args.continuous:command+=['--continuous']
        call(command);return
    if args.action=='static':
        call([build/'r4_2_export','--check-model']);return
    command=[build/'r4_2_export','--check-gait','--cycles',str(args.cycles)]
    if args.action=='export':
        command+=['--hardware-trajectory',args.hardware_trajectory or ROOT/'trajectories/R4_2/gait.csv']
    call(command)
    if args.action=='verify':call([build/'r4_2_sim','--headless','--cycles',str(args.cycles)])

if __name__=='__main__':
    try:main()
    except (RuntimeError,OSError,subprocess.CalledProcessError) as error:
        print('R4_2 reference: '+str(error),file=sys.stderr);sys.exit(1)
