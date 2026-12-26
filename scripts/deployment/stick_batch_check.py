"""Entry point of the board validation zip. Offline only, no installation."""
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import subprocess as sp
import sys
import tempfile
from zipfile import ZipFile


ROOT = Path('/root/control_r4')
TESTS = 'embedded_sim/r5/R5_1/tests'
MODEL = 'embedded_sim/r5/models/climb_robot_r4_1_torque20.xml'


def idle(report=False):
    blocked = []
    for unit in ('r4-servo', 'r5-servo', 'suction'):
        result = sp.run(['systemctl', 'show', 'im6014-'+unit+'.service',
                         '-p', 'ActiveState', '-p', 'MainPID', '-p', 'LoadState'],
                        stdout=sp.PIPE, text=True, timeout=10)
        fields = set(result.stdout.splitlines())
        stopped = {'ActiveState=inactive', 'MainPID=0'}
        allowed = [stopped | {'LoadState=loaded'}]
        if unit == 'r4-servo':
            allowed.extend(stopped | {'LoadState='+s} for s in ('not-found', 'masked'))
        if report or result.returncode or fields not in allowed:
            print('SERVICE',unit,'rc='+str(result.returncode),*sorted(fields),flush=True)
        if result.returncode or fields not in allowed:
            blocked.append(unit)
    if blocked:
        raise RuntimeError(', '.join(blocked)+' 未确认停服')
    for name in ('R4_1','R4','R5','suction'):
        path = Path('/run/im6014-'+name+'.sock')
        if path.exists() or path.is_symlink():
            raise RuntimeError('存在硬件套接字 '+str(path))


def verify(root, table):
    for name, expected in table.items():
        path = root/name
        if not path.is_relative_to(root) or path.resolve() != path:
            raise RuntimeError('路径异常 '+name)
        actual = sha256(path.read_bytes()).hexdigest() if path.exists() else None
        if actual != expected:
            raise RuntimeError(f'文件版本不符 {name} {actual}')


def run(label, args, env, timeout=900):
    idle()
    log = Path(label+'.log')
    print('RUN', label, flush=True)
    with log.open('w') as output:
        result = sp.run(args, env=env, stdout=output, stderr=sp.STDOUT, timeout=timeout)
    lines = log.read_text(errors='replace').splitlines()
    for line in lines:
        if re.search(r'^(Ran |OK$|CYCLES |STICK_STREAM exit |[0-9]+% tests passed|9/9 |40 组|FAIL|ERROR|AssertionError|FAULT_HOLD:)|: error:',line):
            print(line[:215],flush=True)
    if result.returncode or any('***Skipped' in line or line.startswith('OK (skipped=') for line in lines):
        print('\n'.join(line[:210] for line in lines[-7:]))
        raise RuntimeError('未通过 '+str(log.resolve()))
    print('PASS', label, flush=True)


# Pin only children of the designated comparison. Every invocation starting
# a servo loop must point at four distinct PTYs, including negative tests.
PTY = r"""
import os, re, runpy, subprocess as sp, sys, unittest
from pathlib import Path
original = sp.Popen
cpus = sorted(os.sched_getaffinity(0))
mode = sys.argv.pop(1)
pin = {}
if mode != 'default':
    if len(cpus)<4: raise RuntimeError('need four test CPUs')
    pin = dict(r4_pty_motors=cpus[-1],r5ctl=cpus[-2],r5_stick_plan=cpus[-3])
print('PTY',mode,pin,flush=True)
def spawn(args,*a,**kw):
    name = Path(args[0]).name
    if name == 'r5ctl' and args[1] != 'capabilities':
        conf = Path(args[args.index('--config')+1])
        ports = [line.split('=',1)[1] for line in conf.read_text().splitlines() if line.startswith('port_')]
        if len(ports)!=4 or len(set(ports))!=4 or not all(re.fullmatch('/dev/pts/[0-9]+',p) for p in ports):
            raise RuntimeError('refuse non-PTY config')
    if name in pin:
        args = ['taskset','-c',str(pin[name]),*args]
    return original(args,*a,**kw)
sp.Popen = spawn
if mode=='legacy':
    runpy.run_path('embedded_sim/r5/R5_1/tests/turn30_pty_test.py',run_name='__main__')
else:
    import stick_pty_test
    cls=stick_pty_test.Stick
    suite=(unittest.defaultTestLoader.loadTestsFromTestCase(cls) if mode=='pinned' else
           unittest.TestSuite(cls(name) for name in ('test_stream_single','test_stream_pair')))
    result=unittest.TextTestRunner(verbosity=2).run(suite)
    sys.exit(0 if result.wasSuccessful() and not result.skipped and result.testsRun>=2 else 1)
"""


def check():
    if sys.platform != 'linux' or os.geteuid()!=0 or sys.argv[1:]!=['check'] or ROOT.resolve()!=ROOT:
        raise SystemExit('仅限板端 python3 /root/R5-Stick-B1r1.zip check')
    idle(report=True)
    with ZipFile(sys.argv[0]) as package:
        manifest = json.loads(package.read('batch.json'))
        verify(ROOT,manifest['before'])
        tmp = Path(tempfile.mkdtemp(prefix='stick-b1.', dir='/root'))
        print('CHECK_DIR',tmp,flush=True)
        with sp.Popen(['tar','-C',ROOT,'--exclude=./build','--exclude=./logs','--exclude=./suction/log',
                       '--exclude=./.git','--exclude=__pycache__','-cf','-','.'],stdout=sp.PIPE) as src:
            sp.run(['tar','-C',tmp,'-xf','-'],stdin=src.stdout,check=True)
            src.stdout.close()
            if src.wait(): raise RuntimeError('工程复制失败')
        verify(tmp,manifest['before'])
        for name in manifest['after']:
            (tmp/name).write_bytes(package.read(name))
        verify(tmp,manifest['after'])
    os.chdir(tmp)
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1', IM6014_JOBS='2',
               PYTHONPATH=f'{tmp}/suction/src:{tmp}:{tmp}/{TESTS}')
    env.pop('PYTHONOPTIMIZE',None)
    run('configure',['cmake','-S','embedded_sim/r5','-B','build/R5',
                     '-DCMAKE_BUILD_TYPE=Release','-DBUILD_TESTING=ON'], env)
    run('servo',['cmake','--build','build/R5','--parallel','2','--target','r5ctl',
                 'r5_stage_pty_motors','r5_2_1_export','r5_1_stage_control_test','r5_biped_stage_control_test',
                 'r5_reply_buffer_test','r5_cycle_timing_test','r5_scheduler_trial_test','r5_async_csv_test'],env)
    run('planner',['bash','r5_sim.sh','build'],env)
    run('stick',['cmake','--build','build/R5_free','--parallel','2','--target','r5_stick_plan','r5_stick_model'],env)
    caps = json.loads(sp.check_output(['build/R5/r5ctl','capabilities'],env=env))
    if not all(caps.get(k)==1 for k in ('stick_status_revision','motor_estop_revision','stick_step_revision')):
        raise RuntimeError('能力检查失败')
    for folder,tests in [('R5','reply_buffer|cycle_timing|scheduler_trial|async_csv|1_stage_control|biped_stage_control'),
                         ('R5_free','free_online_segment|free_clock|free_entry')]:
        run(folder,['ctest','--test-dir','build/'+folder,'-R',f'^r5_({tests})$',
                    '--no-tests=error','--output-on-failure'],env)
        expected = len(tests.split('|'))
        if not re.search(r'^100% tests passed, 0 tests failed out of '+str(expected)+r'\s*$',
                         Path(folder+'.log').read_text(),re.M):
            raise RuntimeError('CTest 用例数不符')
    for name in ('stick','free_control'):
        run('unit-'+name,['python3','-m','unittest','discover','-s','coordination/tests','-p','test_'+name+'.py'],env)
    run('monitor',['bash','sim.sh','monitor','test'],env)
    run('baseline',['bash','sim.sh','combined-free','check-baseline'],env)
    run('cycles',['bash','sim.sh','motor-only','check-cycles'],env)
    failures=[]
    for mode in ('default','pinned','legacy'):
        try:
            run('pty-'+mode,['python3','-u','-c',PTY,mode,'build/R5/r5ctl',MODEL],env)
        except RuntimeError as exc:
            failures.append(str(exc))
    if failures: raise RuntimeError(' | '.join(failures))
    idle()
    verify(ROOT,manifest['before'])
    verify(tmp,manifest['after'])
    (tmp/'batch-ok.json').write_text(json.dumps(manifest,sort_keys=True))
    print('B1_OFFLINE_OK',tmp)


if __name__=='__main__':
    check()
