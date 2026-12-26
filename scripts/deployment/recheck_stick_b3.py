"""Resume the isolated Verify build. No install command or service changes."""
from hashlib import sha256
import json
import os
from pathlib import Path
import sys
import tempfile
from zipfile import ZipFile

from stick_batch_check import idle, verify, run, PTY, ROOT, TESTS, MODEL


TARGET = Path('/root/stick-b3.io777wrn/fixed')
SRC = 'embedded_sim/r5/free_planner'
PATCH = (SRC+'/src/stick_model.cpp', SRC+'/tests/stick_checkpoint_test.py')

UNDO = r'''
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from stick_checkpoint_test import compare
old=Path('/root/control_r4/build/R5_free/r5_stick_plan')
plan=Path('build/R5_free/r5_stick_plan').resolve()
if old.samefile(plan): raise RuntimeError('shared planner')
profiles=('v4-30-standard','v4-30-optimized')
def check(job):
    label,a,b,p,k,changes=job
    try:
        compare((a,b,p,k,changes))
    except Exception as ex:
        print('PRIOR' if label=='B2' else 'FAIL',label,p,k,str(ex),flush=True)
        return False
    print('PASS_CASE',label,p,k,flush=True)
    return True
with ThreadPoolExecutor(2) as pool:
    # Reproduce on the installed offline exporter only. Its undo result is
    # diagnostic. The direct B2 trajectory must still match the new one.
    list(pool.map(check,[('B2',old,old,p,'wwdd',{'wwd':'w'}) for p in profiles]))
    jobs=[('UNDO',plan,plan,p,'wwdddd',{'wwd':'w'}) for p in profiles]
    jobs.append(('UNDO',plan,plan,'pair-v3','wwwwssss',{'ww':'s','www':'d','wwwwss':'w'}))
    jobs.extend(('B2_MATCH',old,plan,p,'wwdddd',{}) for p in profiles)
    jobs.extend(('B2_MATCH',old,plan,p,k,{k[0]:k[0]}) for p,k in
                [('v4-15-standard','ws'),('v4-15-optimized','ws'),('pair-v3','wwsad')])
    results=list(pool.map(check,jobs))
print('RESTORE',sum(results),'/',len(jobs),flush=True)
raise SystemExit(not all(results))
'''


def digest(data):
    return sha256(data).hexdigest()


def local(name):
    p = TARGET/name
    if p.resolve()!=p or not p.is_relative_to(TARGET):
        raise RuntimeError('unexpected path '+str(p))
    return p


def prior():
    for name,marker in (
        ('R5','0 tests failed out of 4'),('R5_free','0 tests failed out of 3'),
        ('unit-stick','Ran 13 tests'),('unit-free_control','Ran 16 tests'),
        ('monitor','Ran 66 tests'),('baseline','9/9 原自由参考'),('cycles','40 组多周期参考核验通过'),
        ('matrix','MATRIX 124 / 124 []'),('undo','wwdd @fault insufficient support before lift')):
        log = local(name+'.log').read_text(errors='replace')
        if marker not in log or (name!='undo' and ('FAILED' in log or '***Skipped' in log)):
            raise RuntimeError('unexpected prior result '+name)
        if marker.startswith('Ran ') and 'OK' not in log.splitlines():
            raise RuntimeError('incomplete '+name)
    cache = local('build/R5_free/CMakeCache.txt').read_text().splitlines()
    if 'CMAKE_HOME_DIRECTORY:INTERNAL='+str(local(SRC)) not in cache:
        raise RuntimeError('wrong build directory')
    for name in ('build/R5/r5ctl','build/R5/r4_pty_motors','build/R5_free/r5_stick_plan',MODEL):
        if not local(name).is_file():
            raise RuntimeError('missing '+name)
    print('PRIOR_OK native 4+3 unit 13+16 monitor 66 references 9+40 matrix 124',flush=True)


def check():
    if (sys.platform!='linux' or os.geteuid()!=0 or sys.argv[1:]!=['check'] or
            ROOT.resolve()!=ROOT or TARGET.resolve()!=TARGET or not TARGET.is_dir()):
        raise SystemExit('需要原板端临时目录，使用 python3 -B R5-Stick-B3-Recheck.zip check')
    idle(report=True)
    with ZipFile(sys.argv[0]) as z:
        info=json.loads(z.read('batch.json'))
        patch={name:z.read(name) for name in PATCH}
    base=info['before']
    after=info['after']
    verify(ROOT,base)
    os.chdir(TARGET)
    if local('batch-ok.json').exists():
        raise RuntimeError('receipt already exists')
    prior()
    expected={**base,**after}
    for name,data in patch.items():
        if digest(data)!=after[name]:
            raise RuntimeError('payload mismatch '+name)
        if digest(local(name).read_bytes())==base[name]:
            expected[name]=base[name]
    verify(TARGET,expected)
    evidence=Path(tempfile.mkdtemp(prefix='recheck-',dir=TARGET))
    print('RECHECK_DIR',evidence,flush=True)
    for name,data in patch.items():
        dest=local(name)
        (evidence/(dest.name+'.before')).write_bytes(dest.read_bytes())
        temp=evidence/dest.name
        temp.write_bytes(data)
        temp.replace(dest)
    verify(TARGET,{**base,**after})
    env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',IM6014_JOBS='2',
             PYTHONPATH=f'{TARGET}/suction/src:{TARGET}:{TARGET}/{TESTS}:{TARGET}/{SRC}/tests')
    env.pop('PYTHONOPTIMIZE',None)
    run(str(evidence/'build'),['cmake','--build','build/R5_free','--target',
                               'r5_stick_plan','--parallel','2'],env)
    failed=[]
    for label,args,marker in [('undo',[UNDO],'RESTORE 8 / 8'),
                               ('pty',[PTY,'pinned','build/R5/r5ctl',MODEL],'Ran 22 tests')]:
        idle()
        log=evidence/(label+'.log')
        try:
            run(str(evidence/label),['python3','-u','-c',*args],env,timeout=1200)
            if marker not in log.read_text(errors='replace'):
                raise RuntimeError('incomplete '+label)
        except RuntimeError as ex:
            print('BLOCKED',label,ex,flush=True)
            failed.append(label)
        if label=='undo' and log.exists():
            for line in log.read_text(errors='replace').splitlines():
                if line.startswith(('MATCH','PRIOR','PASS_CASE','RESTORE','FAIL')):
                    print(line[:320],flush=True)
    idle(report=True)
    verify(ROOT,base)
    verify(TARGET,{**base,**after})
    if failed:
        raise SystemExit('B3_BLOCKED '+','.join(failed)+' '+str(evidence))
    receipt=local('batch-ok.json')
    with receipt.open('x') as f:
        f.write(json.dumps(info,sort_keys=True,indent=2)+'\n')
    print('B3_OFFLINE_OK',TARGET,digest(receipt.read_bytes()),flush=True)


if __name__=='__main__':
    check()
