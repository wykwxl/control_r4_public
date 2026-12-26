"""Run from a clean Linux B4 build with the existing model test helpers."""
from concurrent.futures import ThreadPoolExecutor
from itertools import permutations, product
import math
from pathlib import Path
import subprocess
import sys

from stick_checkpoint_test import compare
from stick_model_test import run


BIN=Path('build/R5_free').resolve()
MODEL=BIN/'r5_stick_model'
PLAN=BIN/'r5_stick_plan'
OLD=Path('/root/control_r4/build/R5_free')
FR='v4-30-optimized'
STD='v4-30-standard'
PAIR='pair-v3'
EXITS=('wwdwwww','wwdws','wwdwaaaa','wwdwdddd')
DRIFT=('ssssssss','sssaw','ssssaw','ssssds')


def matrix():
    jobs=[(FR,a*i+b*4,0) for a,b in permutations('wsad',2) for i in range(1,5)]
    jobs+=[(STD,k,0) for k in ('aadddd','wwdddd')]
    jobs+=[('v4-15-'+s,'ws',0) for s in ('standard','optimized')]
    jobs+=[(PAIR,''.join(c),0) for c in product('wsad',repeat=3)]
    jobs+=[(PAIR,k,n) for k,n in product(('wsa','wss','wwws','sssw'),(200,790))]
    jobs+=[(FR,k,0) for k in EXITS]
    jobs+=[(PAIR,k,0) for k in (*DRIFT,'wwwwwwww','wwwwssss','sssswwww','wwsad','wsdd','aadd')]
    jobs+=[(STD,k,0) for k in ('wwwwssssa','sssswwwwaaa','ddddaaaaas')]
    jobs+=[(STD,'ddddaaaaas'+k,0) for k in 'awsd']
    assert len(set(jobs))==len(jobs)==145
    def one(job):
        try:
            run(MODEL,*job)
        except Exception as exc:
            print('FAIL',*job,exc,flush=True)
            return job
    with ThreadPoolExecutor(2) as pool:
        bad=[job for job in pool.map(one,jobs) if job]
    print('MATRIX',len(jobs)-len(bad),'/',len(jobs),bad,flush=True)
    if bad:
        raise RuntimeError('rejected model cases')


def drift():
    def read(binary,keys):
        p=subprocess.run([binary,PAIR],input='\n'.join(keys)+'\n',text=True,
                         stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=450,check=True)
        rows=[list(map(float,line.split()[3:6])) for line in p.stdout.splitlines()
              if line.startswith('@landed ')]
        assert len(rows)==len(keys) and all(math.isfinite(x) for row in rows for x in row)
        x,y,yaw=rows[-1]
        if keys=='ssssssss':
            return yaw,1000*y
        a,b,h=rows[-2]
        length=math.hypot(a-rows[-3][0],b-rows[-3][1])
        cross=(y-b)*math.cos(math.radians(h))-(x-a)*math.sin(math.radians(h))
        return 1000*length,1000*cross
    # Match the previously reviewed candidate including its regressions,
    # allowing only the rounding in the reported end poses.
    expected=[(-2.67,20.2),(55.14,-9.5),(7.41,-9.0),(58.34,12.2)]
    with ThreadPoolExecutor(2) as pool:
        for k,ref in zip(DRIFT,expected):
            old,new=pool.map(lambda exe:read(exe,k),(OLD/MODEL.name,MODEL))
            print('DRIFT',k,'yaw_deg/y_mm' if k=='ssssssss' else 'turn_mm/exit_lateral_mm',
                  'B3',*[round(x,3) for x in old],'B4',*[round(x,3) for x in new],flush=True)
            assert all(abs(x-y)<.15 for x,y in zip(new,ref)),(k,new,ref)
            assert old==new,(k,old,new)


def undo():
    old=OLD/PLAN.name
    assert not old.samefile(PLAN)
    cases=[(PLAN,PLAN,p,'wwdddd',{'wwd':'w'}) for p in (STD,FR)]
    cases.extend([(PLAN,PLAN,PAIR,'wwwwssss',{'ww':'s','www':'d','wwwwss':'w'}),
                  (PLAN,PLAN,FR,'wwdwdddd',{'wwdw':'a','wwdwddd':'d'}),
                  (PLAN,PLAN,FR,'wwdwaaaa',{'wwdw':'d'})])
    cases.extend((old,PLAN,p,k,{}) for p,k in
                 [(FR,'wwdddd'),(STD,'wwdddd'),(STD,'wwdw'),('v4-15-optimized','ws'),
                  ('v4-15-standard','ws'),(PAIR,'wwsad')])
    with ThreadPoolExecutor(2) as pool:
        list(pool.map(compare,cases))
    print('RESTORE_AND_MATCH',len(cases),'/',len(cases),flush=True)


def coordinator():
    """Exercise the command format used by G20 without creating a live session."""
    from tempfile import TemporaryDirectory
    from coordination import stick
    from stick_checkpoint_test import exporter, segment
    assert stick.PLANNER.samefile(PLAN)
    def check(history):
        with TemporaryDirectory() as work, exporter(PLAN,STD) as proc:
            p=stick.Planner(Path(work),STD)
            def prepare(prefix,key):
                leg=p.prepare(prefix,key)
                path=Path(work)/'step.part'
                payload=path.read_bytes()
                path.unlink()
                assert payload and p.history==prefix+('' if key=='-' else key)
                return leg,payload
            try:
                for n in range(len(history)+1):
                    h=history[:n]
                    obs,data=segment(proc,h)
                    leg,payload=prepare(h[:-1],h[-1:] or '-')
                    assert payload==data and (not h or obs[0]=='@swing '+leg),h
                # Replacing four speculative exports must never change the
                # committed stance or the first repeated left candidate.
                options={k:prepare(history,k) for k in 'awsd'}
                assert prepare(history,'a')==options['a']
                assert segment(proc,history+'a')[1]==options['a'][1]
                print('IPC_OK',history,'awsd',flush=True)
            finally:
                p.reset()
    with ThreadPoolExecutor(2) as pool:
        list(pool.map(check,('wwwwssssa','ddddaaaaas','sssswwwwaaa')))
    print('COORDINATOR 3 / 3',flush=True)


if __name__=='__main__':
    if not __debug__ or sys.platform!='linux' or Path.cwd().parent!=Path('/root') or \
            not Path.cwd().name.startswith('stick-b4-final.'):
        raise SystemExit('isolated B4 only')
    {'coordinator':coordinator,'matrix':matrix,'undo':undo,'drift':drift}[sys.argv[1]]()
