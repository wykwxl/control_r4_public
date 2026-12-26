"""TQ3588 only. Compare pre-transfer trajectories, checkpoint undo and live-format exports."""
from concurrent.futures import ThreadPoolExecutor
import math
from pathlib import Path
import sys

from stick_checkpoint_test import exporter, segment, issue

PROFILE='v4-30-standard'
CASES=(('wwwwssss',('RL',)),('ddddaaaa',('RL',)),('sssswwww',('RR','FR','RL')))


def discard(proc,keys):
    child,path=proc
    issue(child,f'discard {len(keys)} {keys[-1]}')
    reply=child.stdout.readline().strip()
    if reply!=f'@restored {len(keys)-1} {keys[-2]}' or path.exists():
        raise RuntimeError(f'undo {keys}: {reply}')


def take(proc,keys,previous,expected=None):
    observed,payload=segment(proc,keys)
    row=observed[1].split()
    leg=observed[0].split()[1]
    if expected is not None and leg!=expected:
        raise RuntimeError(f'{keys} leg {leg} expected {expected}')
    lines=payload.splitlines()
    if len(lines)-1!=int(lines[0].split()[-1]):
        raise RuntimeError(f'{keys} incomplete step')
    pose=tuple(map(float,row[3:6]))
    if not all(map(math.isfinite,pose+tuple(map(float,row[7:9])))) or abs(float(row[7])-previous[3])>.002:
        raise RuntimeError(f'{keys} invalid seam')
    angle=math.radians(previous[2])
    mm=1000*((pose[0]-previous[0])*math.cos(angle)+(pose[1]-previous[1])*math.sin(angle))
    turn=math.remainder(pose[2]-previous[2],360)
    if keys[-1] in 'ws':
        correct=(mm if keys[-1]=='w' else -mm)>0
    else:
        correct=(turn if keys[-1]=='a' else -turn)>0
    if not correct or abs(math.remainder(pose[2]-7.5*(keys.count('a')-keys.count('d')),360))>3:
        raise RuntimeError(f'{keys} unexpected travel mm={mm:.2f} yaw={pose[2]}')
    return (*pose,float(row[8])),(observed,payload),f'{leg} along_mm={mm:.2f} yaw={pose[2]:.2f}'


def reverse_exits(proc,history,pose,preview):
    # The last preview was S, then discarded. Re-select it from the same
    # landing, and compare the entire exported step including its timing.
    keys=history+'s'
    back=take(proc,keys,pose,'FL')
    if back!=preview:
        raise RuntimeError('reverse changed after rollback '+keys)
    targets={'a':('FL',16.70),'w':('FL',8.45),'s':('RR',8.56),'d':('RR',1.30)}
    for k,(leg,yaw) in targets.items():
        result=take(proc,keys+k,back[0],leg)
        if abs(result[0][2]-yaw)>.05:
            raise RuntimeError('return yaw differs from fixed model '+keys+k)
        if k=='a':
            left=result
        discard(proc,keys+k)
        print('RETURN_EXIT',keys+k,result[2],flush=True)
    if take(proc,keys+'a',back[0],'FL')!=left:
        raise RuntimeError('left changed after rollback '+keys)
    print('RETURN_ROLLBACK identical',flush=True)


def run(case):
    prefix,legs=case
    ref,test=map(lambda p:Path(p).resolve(),sys.argv[1:3])
    if ref.samefile(test):
        raise RuntimeError('need independent exporters')
    with exporter(test,PROFILE) as p:
        with exporter(ref,PROFILE) as baseline:
            for n in range(len(prefix)+1):
                old=segment(baseline,prefix[:n])
                if segment(p,prefix[:n])!=old:
                    raise RuntimeError('prefix mismatch '+prefix[:n])
            row=old[0][1].split()
            pose=tuple(map(float,row[3:6]+[row[8]]))
        history=prefix
        for leg in legs:
            history+='a'
            first=take(p,history,pose,leg)
            discard(p,history)
            again=take(p,history,pose,leg)
            if first!=again:
                raise RuntimeError('non-identical replay '+history)
            pose=again[0]
            print('LAND',history,again[2],'rollback identical',flush=True)
        bad=[]
        for k in 'awds':
            keys=history+k
            try:
                expected='FL' if prefix=='sssswwww' and k!='d' else None
                result=take(p,keys,pose,expected)
            except RuntimeError as e:
                print('EXIT_FAIL',keys,str(e)[:220],flush=True)
                bad.append(k)
                # A fatal model error closes this process. It must not be used
                # for a subsequent direction, even in a regression test.
                if '@fault' in str(e):
                    break
            else:
                if k=='a':
                    first_exit=result
                if k=='s':
                    reverse=result
                print('EXIT_OK',keys,result[2],flush=True)
            discard(p,keys)
        if bad:
            return False
        # The final check uses the same fresh branch as the first, after
        # exercising all possible rollbacks.
        if take(p,history+'a',pose)!=first_exit:
            raise RuntimeError('alternative changed after rollback '+history)
        if prefix=='ddddaaaa':
            discard(p,history+'a')
            reverse_exits(p,history,pose,reverse)
        return True


def checked(case):
    try:
        return run(case)
    except Exception as exc:
        print('CASE_ERROR',case[0],type(exc).__name__,str(exc)[:220],flush=True)
        return False


if __name__=='__main__':
    if not __debug__ or len(sys.argv)!=3 or sys.platform!='linux':
        raise SystemExit('expected two offline exporters on Linux')
    with ThreadPoolExecutor(2) as pool:
        results=list(pool.map(checked,CASES))
    print('TRANSFER',sum(results),'/',len(results),'blocked',[c[0] for c,ok in zip(CASES,results) if not ok])
    raise SystemExit(0 if all(results) else 1)
