"""Offline Linux follow-up to Exit. Select a single W valid for all next inputs."""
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

import stick_b3_exit as prev
from stick_b3_exit import (ROOT, SRC, TESTS, TARGET, PROFILE, PATCH, local, digest,
                           idle, verify, run, need, replace)


LAST='exit-a40r5lki'
BASE=(0.,.95,False,-1)
TURN=('wwdwaaaa','wwdwdddd')
STRAIGHT=('wwdwwww','wwdws')


def check_logs(original):
    prev.check_previous()
    logs=local(LAST+'/pair-pty.log').read_text(errors='replace')
    need(logs.count('PTY_STATS test_late_reverse_pair ')==3 and 'Ran 3 tests in ' in logs
         and logs.rstrip().endswith('\nOK'),'missing three diagonal reversals')
    cases=local(LAST+'/cases.log').read_text(errors='replace')
    need('EXIT_CASES 6 / 8' in cases and cases.count('CASE_OK ')==6 and
         all('FAIL exit '+PROFILE+' '+k+' incomplete after 4 landings' in cases
             for k in ('wwdwa','wwdwd')),'unexpected exit results')
    need(prev.source(original,BASE[:2]).encode()==local(LAST+'/stick_model.cpp').read_bytes(),
         'exit candidate mismatch')
    print('PRIOR_EXIT pair 3/3, single 6/8',flush=True)


# Only request a permitted FORWARD starting leg. Leave both turn selectors,
# the pre-lift polygon check and the controller's landing guards intact.
REQUEST='''    const int priorRequest=c.tele.requestedLeg;
    if(exitRight && START_LEG>=0) {
      const int start=START_LEG;
      checkModelStep(priorRequest<0 && start<4 && c.options.admitsStart(mode,start)
                     && c.liftMargin(start)>=.01,"exit forward leg not ready");
      c.tele.requestedLeg=start;
    }
'''
RESTORE='''    if(exitRight) {
      c.tele.requestedLeg=priorRequest;
      // Use the existing wide-turn support height priority through this
      // transfer round. enterMode replaces the handover on the next switch.
      if(HEIGHT_PRIORITY) c.options.handover.keepHeight=true;
    }
'''
TRACE='''    if(steps>=3) {
      std::ostringstream msg;
      msg<<"CONTACT "<<steps+1<<" "<<shortLegName(leg)<<" "<<std::setprecision(12)
         <<c.minimumContactMargin<<" "<<c.maximumSupportLossTime<<" "
         <<stageName(c.minimumContactStage)<<" "<<c.minimumContactTime;
      std::cout<<msg.str()<<std::endl;
    }
'''
LOSS='''            if(margin<=0.) {
              std::ostringstream detail;
              detail<<"LOSS "<<stageName(stage)<<" "<<time<<" "<<shortLegName(legIndex)
                    <<" loaded=";
              for(bool loaded:supported) detail<<loaded;
              detail<<" N=";
              for(int foot=0;foot<4;++foot)
                detail<<(foot?"/":"")<<robot.footContactForce(foot);
              std::cout<<detail.str()<<std::endl;
            }
'''


def code(original,choice=None):
    s=prev.source(original,None if choice is None else choice[:2])
    if choice is None:
        leg='std::stoi(std::getenv("FOLLOW_LEG"))'
        high='std::stoi(std::getenv("FOLLOW_HEIGHT"))!=0'
        s=replace(s,prev.TRACE,TRACE)
    else:
        leg=str(choice[3])
        high='true' if choice[2] else 'false'
    mark='    int leg;\n    if (c.options.footTeleop) {'
    before=REQUEST.replace('START_LEG',leg)
    after=RESTORE.replace('HEIGHT_PRIORITY',high)
    if choice is not None:
        if choice[3]<0:
            before=''
            after=after.replace('      c.tele.requestedLeg=priorRequest;\n','')
        if not choice[2]:
            after='    if(exitRight) c.tele.requestedLeg=priorRequest;\n' if before else ''
    s=replace(s,mark,before+mark)
    hold='    c.segmentHold(Stage::SegmentReady);'
    s=replace(s,hold,after+hold)
    if choice is not None:
        need('std::getenv' not in s and 'FOLLOW_' not in s and 'CONTACT ' not in s,
             'probe residue')
    return s


def trial(exe,env,out,choice,keys,probe=True):
    idle()
    rate,scale,high,leg=choice
    child=dict(env)
    if probe:
        child.update(EXIT_RATE=str(rate),EXIT_STRIDE=str(scale),FOLLOW_HEIGHT=str(int(high)),
                     FOLLOW_LEG=str(leg))
    p=sp.run([exe,PROFILE],input='\n'.join(keys)+'\n',text=True,timeout=450,
             stdout=sp.PIPE,stderr=sp.STDOUT,env=child)
    log=f'{keys}-{rate}-{scale}-{int(high)}-{leg}' if probe else 'fixed-'+keys
    (out/(log+'.log')).write_text(p.stdout)
    lines=p.stdout.splitlines()
    feet=[x.split()[1] for x in lines if x.startswith('@swing ')]
    rows=[x for x in lines if x.startswith('@landed ')]
    traces=[x.split() for x in lines if x.startswith('CONTACT ')]
    errors=[x for x in lines if x.startswith('@fault ')]
    need(p.returncode==0 or (p.returncode==1 and errors),'unexpected simulator exit '+log)
    need(len(rows)>=3 and feet[:3]==['FL','RR','RR'],'bad approach '+log)
    valid=p.returncode==0 and not errors and len(feet)==len(rows)==len(keys)
    reason=errors[-1] if errors else ''
    if probe and valid:
        need([int(x[1]) for x in traces]==list(range(4,len(keys)+1)),'missing contact rows')
        if not (float(traces[0][3])>=.010 and float(traces[0][4])<=.010):
            valid=False
            reason='exit contact buffer'
    if not probe:
        need(not traces,'diagnostic output on fixed build')
    for i in range(3,len(rows)):
        a,b=[list(map(float,x.split()[3:6])) for x in rows[i-1:i+1]]
        need(all(map(math.isfinite,a+b)),'nonfinite landing')
        h=math.radians(a[2])
        along=(b[0]-a[0])*math.cos(h)+(b[1]-a[1])*math.sin(h)
        delta=math.remainder(b[2]-a[2],360)
        change={'w':along,'s':-along,'a':delta,'d':-delta}[keys[i]]
        target=7.5*(keys[:i+1].count('a')-keys[:i+1].count('d'))
        if valid and (change<=0 or abs(math.remainder(b[2]-target,360))>3):
            valid=False
            reason='wrong direction or yaw at '+str(i+1)
    limits=[round(float(x[3])*1000,2) for x in traces]
    loss=[round(float(x[4])*1000,2) for x in traces]
    detail=f'{keys} {".".join(feet[3:])} landed={len(rows)} mm={limits} loss_ms={loss} {reason or "ok"}'
    lost=[l for l in lines if l.startswith('LOSS ')]
    if lost:
        detail+=' '+lost[-1]
    return valid,rows,detail


def select(model,env,out):
    # Full turns cover the fifth landing and the following three. Reject a
    # setting if either side fails. No subsequent input influences step four.
    choices=[BASE,(.02,.95,False,-1),(0.,.95,True,-1),(0.,.90,False,-1),
             (0.,.85,False,-1),(0.,.80,False,-1),(0.,.75,True,-1),(0.,.65,False,-1)]
    choices.extend((0.,scale,high,leg) for scale,high in
                   ((.95,False),(.85,False),(.95,True),(.75,True)) for leg in (1,2,3))
    first=None
    with ThreadPoolExecutor(2) as pool:
        for choice in choices:
            expected={}
            for keys in (TURN,STRAIGHT):
                results=list(pool.map(lambda k:trial(model,env,out,choice,k),keys))
                if first is None:
                    first=results[0][1][:3]
                    need(all(len(r)==4 and 'three-foot support polygon' in msg
                             for _,r,msg in results),'could not reproduce both rejections')
                for k,(_,rows,msg) in zip(keys,results):
                    need(rows[:3]==first,'approach changed')
                    expected[k]=rows
                    with (out/'trials.txt').open('a') as f:
                        print(choice,msg,file=f)
                print('TRY',choice,' | '.join(msg for _,_,msg in results),flush=True)
                if not all(ok for ok,_,_ in results):
                    break
            else:
                need(all(rows[:4]==expected[TURN[0]][:4] for rows in expected.values()),
                     'different W landing for different future commands')
                return choice,expected
    raise RuntimeError('no common four-direction exit; inspect trials.txt')


def build(out,env,src,original):
    shutil.copytree(local(SRC),src,dirs_exist_ok=True)
    cpp=src/'src/stick_model.cpp'
    main=src/'src/main.cpp'
    clean=main.read_text()
    mark='            minimumContactMargin = margin;'
    main.write_text(replace(clean,mark,LOSS+mark))
    cpp.write_text(code(original))
    build=src/'build'
    model=build/'r5_stick_model'
    plan=build/'r5_stick_plan'
    run(str(out/'configure'),['cmake','-S',src,'-B',build,'-DCMAKE_BUILD_TYPE=Release',
                               '-DBUILD_TESTING=OFF'],env)
    cmd=['cmake','--build',build,'--parallel','2','--target','r5_stick_model']
    run(str(out/'probe'),cmd,env)
    choice,expected=select(model,env,out)
    fixed=code(original,choice)
    main.write_text(clean)
    need(main.read_bytes()==local(SRC+'/src/main.cpp').read_bytes(),'probe cleanup mismatch')
    cpp.write_text(fixed)
    (out/'stick_model.cpp').write_text(fixed)
    print('SELECT rate stride height leg',choice,digest(cpp.read_bytes()),flush=True)
    run(str(out/'fixed'),[*cmd,'r5_stick_plan'],env)
    with ThreadPoolExecutor(2) as pool:
        rows=pool.map(lambda k:trial(model,env,out,choice,k,False),expected)
        for k,(ok,actual,msg) in zip(expected,rows):
            need(ok and actual==expected[k],'fixed mismatch '+msg)
            print('FIXED_MATCH',k,flush=True)
    try:
        run(str(out/'cases'),['python3','-u','-c',prev.CHECKS],dict(env,EXIT_PLAN=str(plan)),timeout=1200)
    finally:
        if (out/'cases.log').is_file():
            for line in (out/'cases.log').read_text(errors='replace').splitlines():
                if line.startswith(('EXIT_CASES','MATCH','FAIL')):
                    print(line[:300],flush=True)
    need('EXIT_CASES 8 / 8' in (out/'cases.log').read_text(),'missing exit checks')
    prev.pty(out,env,plan,turns=True)
    return choice,digest(cpp.read_bytes())


def check():
    need(sys.platform=='linux' and os.geteuid()==0 and __debug__ and sys.argv[1:]==['check']
         and ROOT.resolve()==ROOT and TARGET.resolve()==TARGET,'TQ3588 check only')
    idle(report=True)
    with ZipFile(sys.argv[0]) as archive:
        info=json.loads(archive.read('batch.json'))
    def validate():
        verify(ROOT,info['before'])
        verify(TARGET,{**info['before'],**info['after']})
    validate()
    os.chdir(TARGET)
    original=local(PATCH[0]).read_text()
    check_logs(original)
    out=Path(tempfile.mkdtemp(prefix='follow-',dir=TARGET))
    print('FOLLOW_DIR',out,flush=True)
    env=dict(os.environ,PYTHONPATH=f'{TARGET}/suction/src:{TARGET}:{TARGET}/{TESTS}:{TARGET}/{SRC}/tests',
             PYTHONDONTWRITEBYTECODE='1',IM6014_JOBS='2')
    for key in ('PYTHONOPTIMIZE','EXIT_PLAN','EXIT_TURNS','EXIT_RATE','EXIT_STRIDE','FOLLOW_HEIGHT','FOLLOW_LEG'):
        env.pop(key,None)
    try:
        with tempfile.TemporaryDirectory(prefix='follow-src-',dir=local(SRC).parent) as d:
            choice,sha=build(out,env,Path(d),original)
    except (RuntimeError,sp.TimeoutExpired) as e:
        raise SystemExit(f'B3_FOLLOW_BLOCKED {e} {out}') from e
    finally:
        validate()
        idle(report=True)
    print('B3_FOLLOW_OK',choice,sha,out,'offline only',flush=True)


if __name__=='__main__':
    check()
