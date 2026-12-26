# 功能与用途：提供R4_2-1抗内折参考的离线模型、预览、准备及导出入口，不自动编译或运动。
"""Offline R4_2-1 entry. No serial/backend imports or implicit compiler."""
import argparse
import json
import sys
from adapter import ROOT, HERE, identity, payload, prepared, prepare_all


def main():
    parser=argparse.ArgumentParser(description='R4_2-1 AntiFold C offline preparation; motor motion requires explicit hw run')
    parser.add_argument('action',choices=('help','model','preview','gait','prepare','export'))
    parser.add_argument('--cycles',type=int,default=2)
    args=parser.parse_args()
    if args.action=='help':
        print('R4_2-1: independent 8s anti-fold profile under '+str(HERE))
        print('Hardware: bash sim.sh R4_2-1 hw deploy|prepare-gaits|run --cycles N; common HOME/support via R4.')
        print('Offline only: bash sim.sh R4_2-1 model|preview|gait|prepare|export --cycles N; no motors or compiler.')
        return 0
    if args.action=='model':print(json.dumps(identity(ROOT),indent=2));return 0
    if args.action in ('preview','gait'):
        data,info=payload(args.cycles);print(json.dumps(info,ensure_ascii=False,indent=2));return 0
    path=prepared(args.cycles,generate=True)
    print('已离线准备：'+str(path)+'；未启停后台或发送电机命令。')
    return 0


if __name__=='__main__':
    try:sys.exit(main())
    except (OSError,RuntimeError,ValueError) as error:print('R4_2-1：'+str(error),file=sys.stderr);sys.exit(1)
