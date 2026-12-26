"""Offline MuJoCo checks. No board services, motion exports or hardware access."""
import argparse
import itertools
import math
from pathlib import Path
import subprocess
import sys


def run(binary, profile, keys, wait):
    commands = ('\nwait %d\n' % wait if wait else '\n').join(keys)
    p = subprocess.run([str(binary), profile], input=commands+'\n', text=True,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=450)
    rows = [s.split() for s in p.stdout.splitlines() if s.startswith('@landed ')]
    legs = [s.split()[1] for s in p.stdout.splitlines() if s.startswith('@swing ')]
    if p.returncode or len(rows)!=len(keys) or len(legs)!=len(keys):
        raise ValueError(f'incomplete after {len(rows)} landings, swings={legs}: '+
                         p.stdout.strip().split('\n')[-1][:240])
    if wait:
        holds = [s.split() for s in p.stdout.splitlines() if s.startswith('DWELL ')]
        if (len(holds)!=len(keys)-1 or
                any(len(h)!=4 or int(h[1])!=i or int(h[2])!=wait or
                    not math.isfinite(float(h[3])) for i,h in enumerate(holds,1)) or
                any(int(b[2])-int(a[2]) <= 10*wait for a,b in zip(rows,rows[1:]))):
            raise ValueError('loaded wait missing from simulation clock')
        print('hold_min_N_100Hz', [round(float(h[3]),3) for h in holds], flush=True)
    if keys=='wwdddd' and profile.startswith('v4-30-') and legs!=['FL','RR','RR','FR','RL','FL']:
        raise ValueError('unexpected W2D transfer order')
    prior = 0.
    delta = []
    low = 0
    j5 = 0.
    for i, (key, row) in enumerate(zip(keys, rows)):
        angles = list(map(float, row[9].split(',')))
        if (len(angles)!=16 or int(row[1])!=i+1 or
                not all(map(math.isfinite, angles + list(map(float, row[2:9]+row[10:])))) or
                abs(max(map(abs, angles))*180/math.pi-float(row[8]))>.002 or
                (i and abs(float(rows[i-1][8])-float(row[7]))>.002)):
            raise ValueError('invalid boundary at '+str(i+1))
        yaw = float(row[5])
        delta.append(math.remainder(yaw-prior, 360))
        prior = yaw
        low = max(low, int(row[10]))
        j5 = max(j5, float(row[11]))
    print(profile, keys, wait, ','.join(legs), 'yaw', round(prior,2),
          'Xmm', [round(float(r[3])*1000,1) for r in rows],
          'low_ms', low if profile=='pair-v3' else 'n/a',
          'J5_deg', round(j5,2) if 'FR' in legs else 'n/a', flush=True)
    if profile=='pair-v3':
        for i, (key, turn) in enumerate(zip(keys, delta)):
            if key in 'ad' and (turn if key=='a' else -turn)<=0:
                raise ValueError('wrong turn direction')
            if key in 'ws':
                prev = rows[i-1] if i else None
                x,y,h = map(float,prev[3:6]) if prev else (0.,0.,0.)
                along = ((float(rows[i][3])-x)*math.cos(math.radians(h))+
                         (float(rows[i][4])-y)*math.sin(math.radians(h)))
                if (along if key=='w' else -along)<=0:
                    raise ValueError('wrong translation direction')
        if low>3:
            raise ValueError('low load exceeded the supplied short-wait simulation baseline')
    elif keys=='ws' and legs!=['FL','RR']:
        raise ValueError('expected left front then right rear')
    elif profile.startswith('v4-'):
        scale = int(profile.split('-')[1])/4
        target = (keys.count('a')-keys.count('d'))*scale
        if abs(math.remainder(prior-target,360))>3:
            raise ValueError('turn tracking outside 3 degrees')


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('binary',type=Path)
    parser.add_argument('--matrix',action='store_true')
    parser.add_argument('--wait',type=int,choices=[0,200,790],default=0)
    parser.add_argument('--pair',action='store_true')
    args=parser.parse_args()
    if not sys.platform.startswith('linux'):
        parser.error('Linux model only')
    cases=[]
    if not args.pair and not args.wait:
        if args.matrix:
            cases.extend(('v4-30-optimized',a*i+b*4)
                         for a,b in itertools.permutations('wsad',2) for i in range(1,5))
        else:
            cases.extend(('v4-'+p,'ws') for p in ('30-standard','30-optimized','15-standard','15-optimized'))
            cases.extend(('v4-30-optimized',k) for k in ('daaaa','wwdddd','wwsad'))
        # Standard and optimized approach the same right turn from different stances.
        cases.append(('v4-30-standard','wwdddd'))
    pairs = (map(''.join,itertools.product('wsad',repeat=3)) if args.matrix else
             (('wss','wsa') if args.wait else ('wwsad','wda','aadd','awsw','wss')))
    cases.extend(('pair-v3',keys) for keys in pairs)
    failed=[]
    for p,k in cases:
        try:
            run(args.binary.resolve(),p,k,args.wait)
        except (ValueError,RuntimeError,subprocess.TimeoutExpired) as e:
            failed.append((p,k))
            print('FAIL',p,k,e,flush=True)
    print('STICK_03',len(cases)-len(failed),'/',len(cases),'failed',failed)
    return int(bool(failed))


if __name__=='__main__':
    sys.exit(main())
