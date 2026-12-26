"""TQ3588 B4 offline candidate only. No installation or service changes."""
from pathlib import Path
from zipfile import ZipFile
from hashlib import sha256
import json
import os
import shutil
import subprocess as sp
import sys
import tempfile

from stick_batch_check import ROOT, TESTS, MODEL, PTY, idle, verify, run

SRC = Path('embedded_sim/r5/free_planner')


def substitute(path, old, new):
    s=path.read_text()
    if s.count(old)!=1:
        raise RuntimeError('unexpected probe source '+str(path))
    path.write_text(s.replace(old,new))


def probe():
    # This timing/preview search exists only in the extra temporary build.
    dst=SRC.with_name('probe')
    shutil.copytree(SRC,dst)
    main=dst/'src/main.cpp'
    stick=dst/'src/stick_model.cpp'
    substitute(main,'  double minimumContactTime = 0;',
               '  double trialTime=1, trialPreview=1;\n  double minimumContactTime = 0;')
    substitute(main,'return {period, options.swingSaving(completedCycles, legIndex)};',
               'return {period*trialTime, options.swingSaving(completedCycles, legIndex)};')
    substitute(main,'advancePose(target, newArc ? .5 :\n        (turning ? options.handover.preview : preview))',
               'advancePose(target, trialPreview*(newArc ? .5 :\n        (turning ? options.handover.preview : preview)))')
    substitute(stick,'        model.step(line[0]);','''        if(trial) {
          auto& c=model.stream->planner.controller;
          std::ifstream in("probe.in");
          if(in) checkModelStep(bool(in>>c.trialTime>>c.trialPreview),"invalid offline parameters");
        }
        model.step(line[0]);''')
    substitute(stick,'      model.publish(argv[1],line[0]);','''      if(trial) {
        const auto& c=model.stream->planner.controller;
        std::ofstream metrics("probe.result");
        metrics<<c.minimumContactMargin<<" "<<c.maximumSupportLossTime<<" "
               <<c.maximumYawTrackingError/kDeg<<" "<<c.maximumLandingTransitionAcceleration
               <<" "<<model.sim.maximumTorque<<"\\n";
      }
      model.publish(argv[1],line[0]);''')
    return dst


def check():
    pkg=Path('/root/R5-Stick-B4-Check.zip')
    if not (__debug__ and sys.platform=='linux' and os.geteuid()==0 and sys.argv[1:]==['check']
            and Path(sys.argv[0]).absolute()==pkg and pkg.resolve()==pkg and ROOT.resolve()==ROOT):
        raise SystemExit('isolated Linux check only')
    idle(report=True)
    # Passive evidence only. The current settings cannot prove a prior reset.
    for dev in Path('/sys/bus/usb/devices').glob('*'):
        try:
            if (dev/'serial').read_text().strip()!='FTBWMGXF':
                continue
            print('FTDI',dev.name,*(name+'='+(dev/name).read_text().strip()
                  for name in ('speed','power/control','power/runtime_status') if (dev/name).is_file()),flush=True)
        except OSError:
            continue
    with ZipFile(pkg) as z:
        m=json.loads(z.read('batch.json'))
        verify(ROOT,m['before'])
        src={k:z.read(k) for k in m['after']}
        replay=z.read('stick_b4_replay.py')
    tmp=Path(tempfile.mkdtemp(prefix='stick-b4.',dir='/root'))
    print('CHECK_DIR',tmp,flush=True)
    with sp.Popen(['tar','-C',ROOT,'--exclude=./build','--exclude=./logs','--exclude=./suction/log',
                   '--exclude=./.git','--exclude=__pycache__','-cf','-','.'],stdout=sp.PIPE) as tar:
        sp.run(['tar','-C',tmp,'-xf','-'],stdin=tar.stdout,check=True)
        tar.stdout.close()
        if tar.wait():
            raise RuntimeError('copy failed')
    tmp.chmod(0o700)
    os.chdir(tmp)
    for name in ('build','runtime','coordination','monitoring','controllers','scripts','suction',SRC):
        if (tmp/name).resolve()!=tmp/name:
            raise RuntimeError('external link '+str(name))
    verify(tmp,m['before'])
    for k,v in src.items():
        if k not in m['before'] or sha256(v).hexdigest()!=m['after'][k]:
            raise RuntimeError(k)
        Path(k).write_bytes(v)
    verify(tmp,m['after'])
    with open('replay_b4.py','xb') as stream:
        stream.write(replay)
    env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',
             PYTHONPATH=f'{tmp}/suction/src:{tmp}:{tmp}/{TESTS}:{tmp}/{SRC}/tests')
    env.pop('PYTHONOPTIMIZE',None)
    run('unit',['python3','-m','unittest','discover','-s','coordination/tests','-p','test_stick.py','-v'],env)
    if 'Ran 20 tests' not in Path('unit.log').read_text():
        raise RuntimeError('unit count')
    def build(label,source,targets):
        b='build/'+label
        run(label+'-configure',['cmake','-S',str(source),'-B',b,'-DCMAKE_BUILD_TYPE=Release',
                              '-DBUILD_TESTING=ON'],env)
        run(label+'-build',['cmake','--build',b,'--parallel','2','--target',*targets],env)
    build('R5_free',SRC,['r5_stick_plan'])
    def report(mode):
        try:
            run(mode,['python3','-u','replay_b4.py',mode],env,timeout=2400)
        finally:
            for line in Path(mode+'.log').read_text(errors='replace').splitlines():
                if line.startswith(('BRANCH','RESTORE','REPLAY_OK','SWEEP_DONE','TRIAL_OK','TRIAL_STOP')):
                    print(line,flush=True)
    report('replay')
    branches=json.loads(Path('branches.json').read_text())
    if any(keys for _,keys,_ in branches):
        build('probe',probe(),['r5_stick_plan'])
        report('sweep')
    build('R5','embedded_sim/r5',['r5ctl','r5_stage_pty_motors'])
    for label,cmd,expected in [('monitor',['bash','sim.sh','monitor','test'],'Ran 66 tests'),
                               ('baseline',['bash','sim.sh','combined-free','check-baseline'],'9/9 原自由参考'),
                               ('cycles',['bash','sim.sh','motor-only','check-cycles'],'40 组多周期参考')]:
        run(label,cmd,env)
        if expected not in Path(label+'.log').read_text():
            raise RuntimeError('missing regression '+label)
    tests=('test_live_status_and_loss_evidence','test_right_standard','test_stream_single','test_stream_pair')
    code=PTY.replace('def spawn(', 'os.sched_setaffinity(0,cpus[:-3])\ndef spawn(')
    code=code.replace("('test_stream_single','test_stream_pair')",repr(tests))
    if 'refuse non-PTY config' not in code or repr(tests) not in code:
        raise RuntimeError('PTY guard')
    run('pty',['python3','-u','-c',code,'field','build/R5/r5ctl',MODEL],env)
    if 'Ran 4 tests' not in Path('pty.log').read_text():
        raise RuntimeError('pty count')
    verify(ROOT,m['before'])
    verify(tmp,m['after'])
    idle(report=True)
    if any(blocked or not rejected for _,rejected,blocked in branches):
        raise RuntimeError('B4_REVIEW unexpected protection or missing reproduction, see replay.log')
    print('B4_CHECK_OK model and PTY only',tmp,flush=True)


if __name__=='__main__':
    check()
