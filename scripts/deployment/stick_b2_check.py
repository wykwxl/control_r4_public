"""B2 zip entry. Build and test a private copy with the installed B1 as baseline."""
import json
import os
from pathlib import Path
import re
import shutil
import subprocess as sp
import sys
import tempfile
from zipfile import ZipFile

from stick_batch_check import ROOT, TESTS, MODEL, PTY, idle, run, verify


def check():
    if sys.platform!='linux' or os.geteuid()!=0 or sys.argv[1:]!=['check'] or ROOT.resolve()!=ROOT:
        raise SystemExit('仅限板端 python3 /root/R5-Stick-B2.zip check')
    idle(report=True)
    with ZipFile(sys.argv[0]) as package:
        manifest=json.loads(package.read('batch.json'))
        verify(ROOT,manifest['before'])
        tmp=Path(tempfile.mkdtemp(prefix='stick-b2.',dir='/root'))
        print('CHECK_DIR',tmp,flush=True)
        with sp.Popen(['tar','-C',ROOT,'--exclude=./build','--exclude=./logs','--exclude=./suction/log',
                       '--exclude=./.git','--exclude=__pycache__','-cf','-','.'],stdout=sp.PIPE) as src:
            sp.run(['tar','-C',tmp,'-xf','-'],stdin=src.stdout,check=True)
            src.stdout.close()
            if src.wait():
                raise RuntimeError('工程复制失败')
        verify(tmp,manifest['before'])
        for name in manifest['after']:
            (tmp/name).write_bytes(package.read(name))
        verify(tmp,manifest['after'])
    os.chdir(tmp)
    env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',IM6014_JOBS='2',
             PYTHONPATH=f'{tmp}/suction/src:{tmp}:{tmp}/{TESTS}')
    env.pop('PYTHONOPTIMIZE',None)
    # Same B1 binaries and safety checks in both PTY comparisons.
    (tmp/'build/R5').mkdir(parents=True)
    for name in ('r5ctl','r4_pty_motors'):
        path=ROOT/'build/R5'/name
        if path.resolve()!=path or not path.is_file():
            raise RuntimeError('B1 文件不符 '+name)
        shutil.copy2(path,tmp/'build/R5'/name)
    caps=json.loads(sp.check_output(['build/R5/r5ctl','capabilities'],env=env))
    if not all(caps.get(k)==1 for k in ('stick_status_revision','motor_estop_revision','stick_step_revision')):
        raise RuntimeError('能力检查失败')
    run('unit',['python3','-m','unittest','discover','-s','coordination/tests','-p','test_stick.py','-v'],env)
    if 'Ran 13 tests' not in Path('unit.log').read_text():
        raise RuntimeError('会话测试数量不符')
    src='embedded_sim/r5/free_planner'
    build='build/R5_free'
    run('configure',['cmake','-S',src,'-B',build,'-DCMAKE_BUILD_TYPE=Release','-DBUILD_TESTING=ON'],env)
    run('planner',['cmake','--build',build,'--parallel','2','--target','r5_stick_plan','r5_stick_model',
                   'r5_1_free_sim','r5_free_swing_clock_test','r5_1_free_online_segment_test'],env)
    run('native',['ctest','--test-dir',build,'-R','^r5_free_(online_segment|clock|entry)$',
                  '--no-tests=error','--output-on-failure'],env)
    if '0 tests failed out of 3' not in Path('native.log').read_text():
        raise RuntimeError('原生测试数量不符')
    run('monitor',['bash','sim.sh','monitor','test'],env)
    run('baseline',['bash','sim.sh','combined-free','check-baseline'],env)
    run('cycles',['bash','sim.sh','motor-only','check-cycles'],env)
    plan=Path(build)/'r5_stick_plan'
    run('equivalence',['python3','-u',src+'/tests/stick_checkpoint_test.py',ROOT/plan,tmp/plan],env)
    matches=[l for l in Path('equivalence.log').read_text().splitlines() if l.startswith('MATCH ')]
    print(*matches,sep='\n',flush=True)
    if len(matches)!=5:
        raise RuntimeError('五档对照不完整')
    failures=[]
    for mode in ('default','pinned'):
        label='pty-'+mode
        try:
            run(label,['python3','-u','-c',PTY,mode,'build/R5/r5ctl',MODEL],env)
            log=Path(label+'.log').read_text()
            for line in log.splitlines():
                if line.startswith('RESUME ') or ('STICK_PLAN ' in line and 'gate 2 ' in line):
                    print(line,flush=True)
            hits=re.findall(r'STICK_PLAN (\S+) gate 2 key s hit plan_ms \d+ overlap_ms (\d+)',log)
            if {p for p,ms in hits if int(ms)>0}!={'pair-v3','v4-30-optimized'}:
                raise RuntimeError(label+' 未验证两档预规划重叠')
            if mode=='pinned':
                if ('STICK_PLAN pair-v3 gate 2 key s redirect' not in log or
                        'STICK_PLAN v4-30-standard gate 2 key w hit' not in log or 'Ran 19 tests' not in log):
                    raise RuntimeError(label+' 未验证回中、改向和同向续步')
                for profile in ('v4-30-optimized','pair-v3'):
                    readings=dict(re.findall(r'RESUME '+profile+r' ws mode (early|center) request_to_go_ms (\d+)',log))
                    if set(readings)!={'early','center'}:
                        raise RuntimeError(profile+' 缺少前进转后退耗时')
                    saved=int(readings['center'])-int(readings['early'])
                    print('TIMING',profile,'center_ms',readings['center'],'early_ms',readings['early'],
                          'saved_ms',saved,flush=True)
                    if saved<=0:
                        raise RuntimeError(profile+' 本次未观察到步间提速')
        except RuntimeError as exc:
            failures.append(str(exc))
    if failures:
        raise RuntimeError(' | '.join(failures))
    idle(report=True)
    verify(ROOT,manifest['before'])
    verify(tmp,manifest['after'])
    (tmp/'batch-ok.json').write_text(json.dumps(manifest,sort_keys=True))
    print('B2_OFFLINE_OK',tmp)


if __name__=='__main__':
    check()
