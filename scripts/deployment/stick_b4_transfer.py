"""Run B4 automatic left-transfer candidates in a new Linux-only tree."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess as sp
import sys
import tempfile
from zipfile import ZipFile

from stick_batch_check import ROOT, TESTS, MODEL, PTY, idle, verify, run
from stick_b4_follow import SRC, BRANCH
from stick_b4_window import OBSERVE

CASES=SRC/'tests/stick_transfer_test.py'
PLAN=Path('build/R5_free/r5_stick_plan')
H2='ddddaaaaa'


def extras(env,blocked):
    # Only when the new reverse exit failed. Isolate all variants from
    # both the candidate executable and the normal PTY path.
    dst=SRC.with_name('reverse_probe')
    shutil.copytree(SRC,dst,symlinks=True)
    def sub(file,old,new):
        f=dst/'src'/file
        assert f.resolve()==Path.cwd()/f
        t=f.read_text()
        assert t.count(old)==1,old
        f.write_text(t.replace(old,new))
    sub('main.cpp','  double minimumContactTime = 0;',
        '  int probeLeg=0; bool probeHeight=false; double probeTime=1;\n  double minimumContactTime = 0;')
    sub('main.cpp','transferLeg = nextTeleopLeg(); // Complete the RL to FL weight transfer.',
        'transferLeg = probeLeg;')
    sub('main.cpp','      if (transferLeg >= 0) options.handover.firstLeg = transferLeg;',
        '''      if (transferLeg >= 0) options.handover.firstLeg = transferLeg;
      if(probeHeight && requested==M::Backward) options.handover.keepHeight=true;''')
    sub('main.cpp','return {easeReverseExit ? 1.1 * period : period,',
        'return {easeReverseExit ? 1.1 * period : period*probeTime,')
    sub('stick_model.cpp','#include <sys/resource.h>',
        '#include <sys/resource.h>\n#include <sys/wait.h>\n#include <unistd.h>')
    block=BRANCH.replace('double tempo,preview,stride,reserve,heading;',
                         'double tempo,preview,stride; int leg,height;')
    block=block.replace('>>stride>>reserve>>heading','>>stride>>leg>>height')
    block=block.replace('reserve>=0 && reserve<=10','leg>=0 && leg<4')
    block=block.replace('heading>=0 && heading<=2.1','height>=0 && height<=1')
    block=block.replace('c.trialTempo=tempo; c.trialPreview=preview;',
                        'c.probeTime=tempo; c.probeLeg=leg;')
    block=block.replace('c.trialReserve=reserve*kDeg; c.arcHeadingGain=heading;',
                        'c.probeHeight=height;')
    block=block.replace('c.trialTempo=c.trialPreview=1.;','c.probeTime=1.;')
    block=block.replace('c.trialReserve=0.;','c.probeHeight=false;')
    assert 'trialTempo' not in block and 'trialReserve' not in block
    anchor='      const bool trial=line.rfind("try ",0)==0;'
    sub('stick_model.cpp',anchor,block+anchor)
    run('reverse-config',['cmake','-S',dst,'-B','build/reverse','-DCMAKE_BUILD_TYPE=Release',
                          '-DBUILD_TESTING=OFF'],env)
    run('reverse-build',['cmake','--build','build/reverse','--target','r5_stick_plan','--parallel','2'],env)
    run('reverse',['python3','-u','reverse.py'],env,timeout=900)
    for s in Path('reverse.log').read_text().splitlines():
        if s.startswith('REVERSE'):
            print(s[:245],flush=True)
    # Probes never turn a failed acceptance test into a pass.
    assert 'transfer' in blocked


def check():
    pkg=Path('/root/R5-Stick-B4-Transfer.zip')
    if not (__debug__ and sys.platform=='linux' and os.geteuid()==0 and sys.argv[1:]==['check']
            and Path(sys.argv[0]).absolute()==pkg and pkg.resolve()==pkg and ROOT.resolve()==ROOT):
        raise SystemExit('board offline check only')
    idle(report=True)
    with ZipFile(pkg) as z:
        m=json.loads(z.read('batch.json'))
        verify(ROOT,m['before'])
        payload={name:z.read(name) for name in m['after']}
        support={name:z.read(name) for name in ['reverse.py','stick_b4_search.py']}
    t=Path(tempfile.mkdtemp(prefix='stick-transfer.',dir='/root'))
    print('CHECK_DIR',t,flush=True)
    with sp.Popen(['tar','-C',ROOT,'--exclude=./build','--exclude=./logs','--exclude=./suction/log',
                   '--exclude=./.git','--exclude=__pycache__','-cf','-','.'],stdout=sp.PIPE) as tar:
        sp.run(['tar','-C',t,'-xf','-'],stdin=tar.stdout,check=True)
        tar.stdout.close()
        if tar.wait():
            raise RuntimeError('copy failed')
    t.chmod(0o700)
    os.chdir(t)
    verify(t,m['before'])
    for name in ('build','runtime','coordination','monitoring','controllers','scripts','suction',SRC,TESTS):
        assert (t/name).resolve()==t/name,name
    for name,body in payload.items():
        assert name in m['before'] and hashlib.sha256(body).hexdigest()==m['after'][name]
        Path(name).write_bytes(body)
    for name,body in support.items():
        with open(name,'xb') as dst:
            dst.write(body)
    verify(t,m['after'])
    env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',B4_CLOCK='0',
             PYTHONPATH=f'{t}/suction/src:{t}:{t}/{TESTS}:{t}/{SRC}/tests')
    env.pop('PYTHONOPTIMIZE',None)
    for group,src,targets in [('R5','embedded_sim/r5',['r5ctl','r5_stage_pty_motors']),
                              ('R5_free',SRC,['r5_stick_plan','r5_1_free_sim',
                                             'r5_1_free_online_segment_test','r5_free_swing_clock_test'])]:
        b='build/'+group
        run(group+'-config',['cmake','-S',src,'-B',b,'-DCMAKE_BUILD_TYPE=Release','-DBUILD_TESTING=ON'],env)
        run(group+'-build',['cmake','--build',b,'--parallel','2','--target',*targets],env)
    blocked=[]
    def regression(label,args,expected,timeout=900):
        idle()
        try:
            run(label,args,env,timeout=timeout)
        except RuntimeError:
            blocked.append(label)
        text=Path(label+'.log').read_text(errors='replace')
        if expected not in text and label not in blocked:
            blocked.append(label)
        for line in text.splitlines():
            if line.startswith(('LAND ','EXIT_','TRANSFER ','CASE_ERROR')) or 'FRAME_STATS test_' in line:
                print(line[:245],flush=True)
        print('RESULT',label,'BLOCKED' if label in blocked else 'OK',flush=True)
        return text
    regression('native',['ctest','--test-dir','build/R5_free','-R','^r5_free_(online_segment|clock|entry)$',
                         '--no-tests=error','--output-on-failure'],'0 tests failed out of 3')
    for suite,n in [('free_control',18),('stick',20)]:
        regression(suite,['python3','-m','unittest','discover','-s','coordination/tests',
                          '-p','test_'+suite+'.py','-v'],f'Ran {n} tests')
    regression('baseline',['bash','sim.sh','combined-free','check-baseline'],'9/9 ')
    regression('cycles',['bash','sim.sh','motor-only','check-cycles'],'40 组多周期参考')
    # Same native responder and exact deadlines. A single shared CPU avoids
    # remote wakeups between the two PTY peers. Only these child processes.
    tests=('test_right_standard','test_stream_pair','test_live_status_and_loss_evidence','test_stream_single')
    pin="os.sched_setaffinity(0,cpus[:-3])\npin['r4_pty_motors']=pin['r5ctl']\n"
    code=PTY.replace('def spawn(',pin+'def spawn(').replace('    suite=(',OBSERVE+'    suite=(')
    code=code.replace("('test_stream_single','test_stream_pair')",repr(tests))
    assert 'refuse non-PTY config' in code and repr(tests) in code and pin in code and OBSERVE in code
    regression('pty',['python3','-u','-c',code,'field','build/R5/r5ctl',MODEL],'Ran 4 tests')
    result=regression('transfer',['python3','-u',CASES,ROOT/PLAN,t/PLAN],'TRANSFER 3 / 3 blocked []',1500)
    if 'EXIT_FAIL '+H2+'s ' in result:
        extras(env,blocked)
    verify(ROOT,m['before'])
    verify(t,{**m['before'],**m['after']})
    idle(report=True)
    print('B4_TRANSFER_DONE',t,'blocked',blocked,'offline only',flush=True)
    if blocked:
        raise SystemExit(1)


if __name__=='__main__':
    check()
