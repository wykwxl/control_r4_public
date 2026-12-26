"""Isolated TQ3588 follow-up for WWD -> W and the late diagonal reversal."""
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import shutil
import subprocess as sp
import sys
import tempfile
from zipfile import ZipFile

from stick_batch_check import ROOT, TESTS, MODEL, PTY, idle, verify, run
from recheck_stick_b3 import TARGET, SRC, PATCH, prior, local, digest


PREVIOUS = 'recheck-74rqsapd'
PROFILE = 'v4-30-optimized'
OLD = (.08,1.)
ENTRY = '''    // A single RR right-turn placement after the split forward stance
    // leaves an asymmetric support triangle. Ease only the first W out
    // of this arc. Keep the selected foot, anchors and all support gates.
    const bool exitRight = key=='w' && c.forwardPairToRightTurn() &&
        c.tele.step==1 && c.options.speed==ForwardSpeed::Optimized;
    const double normalSaving=c.options.forwardSwingSaving, normalStep=c.options.step;
    if(exitRight) {
      c.options.forwardSwingSaving=EXIT_SAVING;
      c.options.step=normalStep*EXIT_SCALE;
    }
'''
LEAVE = '''    c.options.forwardSwingSaving=normalSaving;
    c.options.step=normalStep;
'''
TRACE = '''    if(exitRight) {
      std::ostringstream line;
      line<<"EXIT_CONTACT "<<std::setprecision(12)<<c.minimumContactMargin
          <<" "<<c.maximumSupportLossTime<<" "<<stageName(c.minimumContactStage)
          <<" "<<c.minimumContactTime<<" "<<c.maximumLandingTransitionAcceleration
          <<" "<<c.maximumYawTrackingError/kDeg;
      std::cout<<line.str()<<std::endl;
    }
'''


def need(ok,why):
    if not ok:
        raise RuntimeError(why)


def replace(s,mark,new):
    need(s.count(mark)==1,'unexpected source '+mark[:60])
    return s.replace(mark,new)


def source(original,choice=None):
    probe=choice is None
    save,scale=(('std::stod(std::getenv("EXIT_RATE"))','std::stod(std::getenv("EXIT_STRIDE"))')
                if probe else map(str,choice))
    start=ENTRY.replace('EXIT_SAVING',save).replace('EXIT_SCALE',scale)
    mark='    int leg;\n    if (c.options.footTeleop) {'
    s=replace(original,mark,start+mark)
    mark='    checkModelStep(c.minimumContactMargin>0'
    s=replace(s,mark,LEAVE+(TRACE if probe else '')+mark)
    if probe:
        s=replace(s,'#include <limits>','#include <limits>\n#include <cstdlib>')
    else:
        need('EXIT_' not in s and 'std::getenv' not in s,'diagnostic settings leaked')
    return s


def check_previous():
    prior()
    undo=local(PREVIOUS+'/undo.log').read_text(errors='replace')
    pty=local(PREVIOUS+'/pty.log').read_text(errors='replace')
    need('RESTORE 7 / 8' in undo and undo.count('PASS_CASE UNDO ')==2 and
         undo.count('PASS_CASE B2_MATCH ')==5 and
         'FAIL UNDO v4-30-optimized wwdddd v4-30-optimized preview wwdw @fault three-foot support polygon' in undo,
         'different checkpoint failure')
    need('Ran 22 tests in ' in pty and 'FAIL: test_late_reverse_pair ' in pty and
         pty.rstrip().endswith('FAILED (failures=1)') and
         'rx_bytes=0 crc_bad=0 pending=4 late_us=55' in pty,'different PTY failure')
    print('PRIOR recheck 7/8 PTY 21/22',flush=True)


# Keep the PTY-only port checks and the three original child bindings.
# Restrict the driver and HTTP threads to other available cores.
DRIVER = '''
os.sched_setaffinity(0,cpus[:-3])
print('DRIVER',sorted(os.sched_getaffinity(0)),flush=True)
'''
TESTS_ONLY = '''
    previous=cls.tearDown
    def observe(self):
        try:
            channels=self.motors.stats()['channels']
            counts=[x['frames'] for x in channels]
            print('PTY_STATS',self._testMethodName,counts,'peak_us',
                  [x['max_native_service_us'] for x in channels],flush=True)
            self.assertEqual(len(counts),4)
            self.assertGreater(min(counts),0)
        finally:
            previous(self)
    cls.tearDown=observe
    if os.environ.get('EXIT_PLAN'):
        def exit_test(self):
            self.exercise('v4-30-optimized','wwdw')
        cls.test_exit_right=exit_test
        cases=[cls('test_exit_right'),cls('test_right_optimized')]
        if os.environ.get('EXIT_TURNS')=='1':
            def left(self):
                self.exercise('v4-30-optimized','wwdwa')
            def right(self):
                self.exercise('v4-30-optimized','wwdwd')
            cls.test_exit_left_follow=left
            cls.test_exit_right_follow=right
            cases.extend([cls('test_exit_left_follow'),cls('test_exit_right_follow')])
        suite=unittest.TestSuite(cases)
    else:
        suite=unittest.TestSuite(cls('test_late_reverse_pair') for i in range(3))
'''


def pty(out,env,plan=None,turns=False):
    env=dict(env,EXIT_TURNS='1' if turns else '0')
    program=replace(PTY,'def spawn(',DRIVER+'def spawn(')
    program=replace(program,'    if name in pin:', '''    if name=='r5_stick_plan' and os.environ.get('EXIT_PLAN'):
        args=[os.environ['EXIT_PLAN'],*args[1:]]
    if name in pin:''')
    program=program[:program.index('    suite=(')]+TESTS_ONLY+program[program.index('    result=unittest.'):]
    expected=(4 if turns else 2) if plan else 3
    label=out/('exit-pty' if plan else 'pair-pty')
    args=['python3','-u','-c',program,'pinned','build/R5/r5ctl',MODEL]
    log=label.with_suffix('.log')
    try:
        run(str(label),args,dict(env,EXIT_PLAN=str(plan)) if plan else env)
    finally:
        if log.is_file():
            data=log.read_text(errors='replace')
            for line in data.splitlines():
                if 'PTY_STATS' in line or line.startswith(('DRIVER','RESUME ','R5 stage evidence:')):
                    print(line[:215],flush=True)
    need(f'Ran {expected} test' in data and data.count('PTY_STATS ')==expected and
         data.rstrip().endswith('\nOK'),'incomplete virtual execution')
    print('PTY_OK',label.name,expected,flush=True)


def simulate(binary,out,env,choice,keys):
    idle()
    rate,scale=choice
    p=sp.run([binary,PROFILE],input='\n'.join(keys)+'\n',text=True,timeout=450,
             env=dict(env,EXIT_RATE=str(rate),EXIT_STRIDE=str(scale)),
             stdout=sp.PIPE,stderr=sp.STDOUT)
    (out/f'{keys}-{rate}-{scale}.log').write_text(p.stdout)
    lines=p.stdout.splitlines()
    contacts=[l.split() for l in lines if l.startswith('EXIT_CONTACT ')]
    landed=[l for l in lines if l.startswith('@landed ')]
    swings=[l for l in lines if l.startswith('@swing ')]
    faults=[l for l in lines if l.startswith('@fault ')]
    need(len(contacts)==1 and len(swings)>=4 and len(landed)>=3,
         'missing exit diagnostics '+str(lines[-3:])[:300])
    _,margin,loss,phase,t,acc,yaw=contacts[0]
    margin,loss,acc,yaw=map(float,(margin,loss,acc,yaw))
    need(all(map(math.isfinite,(margin,loss,acc,yaw))),'nonfinite diagnostics')
    print('TRIAL',keys,rate,scale,swings[3].split()[1],'min_mm',round(margin*1000,2),
          'loss_ms',round(loss*1000,2),phase,t,'acc',round(acc,4),'yaw_err',round(yaw,3),
          faults[-1] if faults else p.returncode,flush=True)
    need(p.returncode==0 or (p.returncode==1 and faults),'unexpected simulator failure')
    # Enforce additional margin for selection. Never override a failed rollout.
    ok=(p.returncode==0 and not faults and len(landed)==len(swings)==len(keys)
        and margin>=.010 and loss<=.010 and acc<3 and yaw<3)
    if ok:
        a,b=[list(map(float,l.split()[3:6])) for l in landed[2:4]]
        h=math.radians(a[2])
        along=(b[0]-a[0])*math.cos(h)+(b[1]-a[1])*math.sin(h)
        ok=along>0 and abs(math.remainder(b[2]+7.5,360))<=3
    return ok,margin,swings[:4],landed,faults


def select(model,out,env):
    def trial(choice):
        return simulate(model,out,env,choice,'wwdw')
    _,_,legs,first,faults=trial(OLD)
    need(len(first)==3 and faults==['@fault three-foot support polygon'],'baseline did not reproduce')
    # Preserve stride if possible. Change only the first post-turn transfer.
    with ThreadPoolExecutor(2) as pool:
        for scale in (1.,.95,.90,.80):
            rates=(.06,.04,.02,0.) if scale==1. else (.08,.04,.02,0.)
            choices=[(rate,scale) for rate in rates]
            rows=list(pool.map(trial,choices))
            valid=[]
            for choice,(ok,margin,swings,landed,_) in zip(choices,rows):
                need(swings==legs and landed[:3]==first,'changed entry or leg order')
                if ok:
                    valid.append((margin,choice))
            for _,choice in sorted(valid,reverse=True):
                ok,_,_,landed,_=simulate(model,out,env,choice,'wwdwwww')
                if ok:
                    return choice,landed
    raise RuntimeError('no validated exit setting')


CHECKS = r'''
import os
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
from stick_checkpoint_test import compare
from stick_model_test import run
plan=Path(os.environ['EXIT_PLAN'])
model=plan.with_name('r5_stick_model')
old=Path('build/R5_free/r5_stick_plan').resolve()
profile='v4-30-optimized'
def one(job):
    kind,p,k=job
    try:
        if kind=='undo':
            compare((plan,plan,p,k,{'wwd':'w'}))
        elif kind=='same':
            compare((old,plan,p,k,{}))
        else:
            run(model,p,k,0)
        print('CASE_OK',*job,flush=True)
        return True
    except Exception as e:
        print('FAIL',*job,e,flush=True)
        return False
jobs=[('undo',profile,'wwdddd'),('same',profile,'wwdddd'),('same','v4-30-standard','wwdw')]
jobs.extend(('exit',profile,k) for k in ('wwdw','wwdwwww','wwdws','wwdwa','wwdwd'))
with ThreadPoolExecutor(2) as pool:
    results=list(pool.map(one,jobs))
print('EXIT_CASES',sum(results),'/',len(results),flush=True)
raise SystemExit(not all(results))
'''


def investigate(out,env,src):
    original=local(PATCH[0]).read_text()
    shutil.copytree(local(SRC),src,dirs_exist_ok=True)
    code=src/'src/stick_model.cpp'
    code.write_text(source(original))
    build=src/'build'
    run(str(out/'configure'),['cmake','-S',src,'-B',build,'-DCMAKE_BUILD_TYPE=Release',
                               '-DBUILD_TESTING=OFF'],env)
    compile_cmd=['cmake','--build',build,'--parallel','2','--target','r5_stick_model']
    run(str(out/'probe-build'),compile_cmd,env)
    model=build/'r5_stick_model'
    choice,expected=select(model,out,env)
    fixed=source(original,choice)
    print('SELECT',choice,'candidate only',flush=True)
    code.write_text(fixed)
    (out/'stick_model.cpp').write_text(fixed)
    run(str(out/'fixed-build'),[*compile_cmd,'r5_stick_plan'],env)
    idle()
    reply=sp.run([model,PROFILE],input='\n'.join('wwdwwww')+'\n',text=True,timeout=450,
                 env=env,stdout=sp.PIPE,stderr=sp.STDOUT)
    need(reply.returncode==0 and [l for l in reply.stdout.splitlines() if l.startswith('@landed ')]
         ==expected and 'EXIT_CONTACT' not in reply.stdout,'fixed vs probe mismatch')
    plan=build/'r5_stick_plan'
    try:
        run(str(out/'cases'),['python3','-u','-c',CHECKS],dict(env,EXIT_PLAN=str(plan)),timeout=1200)
    finally:
        if (out/'cases.log').exists():
            for line in (out/'cases.log').read_text(errors='replace').splitlines():
                if line.startswith(('MATCH','CASE_OK','EXIT_CASES','FAIL')):
                    print(line[:300],flush=True)
    need('EXIT_CASES 8 / 8' in (out/'cases.log').read_text(),'missing cases')
    pty(out,env,plan)
    return choice,digest(code.read_bytes())


def check():
    need(sys.platform=='linux' and os.geteuid()==0 and __debug__ and sys.argv[1:]==['check']
         and ROOT.resolve()==ROOT and TARGET.resolve()==TARGET,'TQ3588 check only')
    idle(report=True)
    with ZipFile(sys.argv[0]) as z:
        manifest=json.loads(z.read('batch.json'))
    def verify_sources():
        verify(ROOT,manifest['before'])
        verify(TARGET,{**manifest['before'],**manifest['after']})
    verify_sources()
    os.chdir(TARGET)
    check_previous()
    out=Path(tempfile.mkdtemp(prefix='exit-',dir=TARGET))
    print('EXIT_DIR',out,flush=True)
    env=dict(os.environ,PYTHONPATH=f'{TARGET}/suction/src:{TARGET}:{TARGET}/{TESTS}:{TARGET}/{SRC}/tests',
             PYTHONDONTWRITEBYTECODE='1',IM6014_JOBS='2')
    env.pop('PYTHONOPTIMIZE',None)
    env.pop('EXIT_PLAN',None)
    failed=[]
    try:
        pty(out,env)
    except RuntimeError as e:
        failed.append('pair')
        print('BLOCKED pair',e,flush=True)
    idle()
    with tempfile.TemporaryDirectory(prefix='exit-src-',dir=local(SRC).parent) as d:
        try:
            choice,sha=investigate(out,env,Path(d))
        except RuntimeError as e:
            failed.append('exit')
            print('BLOCKED exit',e,flush=True)
    verify_sources()
    idle(report=True)
    if failed:
        raise SystemExit('B3_EXIT_BLOCKED '+','.join(failed)+' '+str(out))
    print('B3_EXIT_OK',choice,sha,out,'offline only',flush=True)


if __name__=='__main__':
    check()
