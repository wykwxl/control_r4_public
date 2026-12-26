"""Linux only. Test the same FR transfer in four continuations, without installing."""
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from zipfile import ZipFile

import stick_b3_follow as follow
import stick_b3_exit as prev
from stick_b3_exit import (ROOT, SRC, TESTS, TARGET, PATCH, local, digest,
                           idle, verify, run, need, replace)


LAST='follow-qrye511u'
LEFT,RIGHT=follow.TURN
ALL=follow.STRAIGHT+follow.TURN
NOMINAL=(2.95,0.)
SLEW='''    for (int i = 0; i < targetAngles.size(); ++i)
      targetAngles[i] += std::clamp(candidate[i] - targetAngles[i],
                                    -maximumDelta, maximumDelta);'''
RESERVED='''    for (int i = 0; i < targetAngles.size(); ++i) {
      // Reserve J1 velocity for the subsequent wide-turn yaw correction.
      // Never raise the raw rate, including during the segment restart ramp.
      const double bound = i%4 == 0 && arcReserve > 0.
          ? std::min(maximumDelta, (options.speedLimit()-arcReserve)*dt) : maximumDelta;
      targetAngles[i] += std::clamp(candidate[i] - targetAngles[i], -bound, bound);
    }'''
ARC='''    // A right arc immediately after FR transferred out of a single RR turn.
    // Only committed landings count. Discard restores the counter with the pose.
    const int phaseAfter = exitRight && leg==1 ? 0 :
        (key=='d' && arcPhase>=0 && arcPhase<4 ? arcPhase+1 : -1);
    const bool arcTail = phaseAfter==4 && c.tele.step==3 && leg==2;
'''
RATE='''      for(int axis=0;axis<16;++axis) {
        const double dq=stream->sample.dq[axis];
        if(!std::isfinite(dq) || std::abs(dq)>v0_r4::servo_reference_speed+1e-7) {
          const double raw=(c.targetAngles[axis]-beforeTarget[axis])/.01;
          std::ostringstream msg;
          msg<<"OVER step="<<steps+1<<" frame="<<i+1<<" swing="<<shortLegName(leg)
             <<" axis=J"<<axis+1<<" stage="<<stageName(c.stage)<<" tail="<<arcTail
             <<std::setprecision(10)<<" raw="<<raw/kDeg<<" final="<<dq/kDeg
             <<" limit="<<v0_r4::servo_reference_speed/kDeg<<" deg/s";
          std::cout<<msg.str()<<std::endl;
        }
      }
'''


def generate(original,clean,choice=None,timing=None):
    """Return the instrumented sweep or a fixed pair without probe switches."""
    probe=choice is None
    s=follow.code(original,choice)
    main=clean
    if probe:
        mark='            minimumContactMargin = margin;'
        main=replace(main,mark,follow.LOSS+mark)
        mark='      stream->advance();\n      validateNativeReference(stream->sample);'
        s=replace(s,mark,'      const Vec beforeTarget=c.targetAngles;\n      stream->advance();\n'
                  +RATE+'      validateNativeReference(stream->sample);')
    if probe or timing!=NOMINAL:
        s=replace(s,'  bool turnMidpoint=false;','  bool turnMidpoint=false;\n  int arcPhase=-1;')
        s=replace(s,'m.pairLoss,m.turnMidpoint);','m.pairLoss,m.turnMidpoint,m.arcPhase);')
        enter=ARC
        leave='    arcPhase=phaseAfter;\n'
        fields=''
        if probe or timing[0]>NOMINAL[0]:
            fields+='  double arcPeriod = 0.;\n'
            value='std::stod(std::getenv("ARC_PERIOD"))' if probe else str(timing[0])
            enter+=f'    if(arcTail) c.arcPeriod={value};\n'
            leave+='    c.arcPeriod=0.;\n'
            main=replace(main,'return {period, options.swingSaving(completedCycles, legIndex)};',
                         'return {std::max(period,arcPeriod), options.swingSaving(completedCycles, legIndex)};')
        if probe or timing[1]>0:
            fields+='  double arcReserve = 0.;\n'
            value='std::stod(std::getenv("ARC_RESERVE"))' if probe else str(timing[1])
            enter+=f'    if(arcTail) c.arcReserve=({value})*kDeg;\n'
            leave+='    c.arcReserve=0.;\n'
            main=replace(main,SLEW,RESERVED)
        mark='  double turnExitRemaining = 0;'
        main=replace(main,mark,fields+mark)
        mark='    c.segmentHold(Stage::SegmentReady);'
        s=replace(s,mark,enter+mark)
        s=replace(s,'    lastLeg=leg;',leave+'    lastLeg=leg;')
    need(s.count('validateNativeReference(stream->sample);')==1,'reference validation')
    if not probe:
        need(not any(x in s for x in ('std::getenv','OVER step=','CONTACT ','FOLLOW_','EXIT_'))
             and 'LOSS ' not in main,'probe leaked into candidate')
    return s,main


def select(model,env,out):
    choices=[(0.,scale,height,1) for scale,height in
             ((.95,False),(.85,False),(.95,True),(.75,True),(.90,False),(.80,True))]
    first=None
    with ThreadPoolExecutor(2) as pool:
        for index,choice in enumerate(choices):
            def attempt(key,timing=NOMINAL):
                period,reserve=timing
                folder=out/f'try-{index}-{period}-{reserve}-{key}'
                folder.mkdir()
                cfg=dict(env,ARC_PERIOD=str(period),ARC_RESERVE=str(reserve))
                ok,rows,detail=follow.trial(model,cfg,folder,choice,key)
                log=next(folder.glob('*.log')).read_text()
                over=[x for x in log.splitlines() if x.startswith('OVER ')]
                need(not over or (not ok and 'reference speed limit' in detail),'missed speed fault')
                if ok:
                    need(detail.startswith(key+' FR.'),'unexpected transfer foot')
                return ok,rows,detail,over

            def report(k,timing,res):
                ok,rows,detail,over=res
                need(rows[:3]==first,'approach changed')
                with (out/'trials.txt').open('a') as fp:
                    print(choice,timing,detail,*over,file=fp)
                print('ARC',index,k,*timing,len(rows),detail.split('] ')[-1][:132],flush=True)
                if over:
                    print(over[0],flush=True)

            results=dict(zip(ALL,pool.map(attempt,ALL)))
            if first is None:
                first=results[RIGHT][1][:3]
                need(len(results[RIGHT][1])==7 and results[RIGHT][3] and results[LEFT][0],
                     'could not reproduce previous FR turn result')
            for k,res in results.items():
                report(k,NOMINAL,res)
            if any(not results[k][0] for k in ALL if k!=RIGHT):
                continue
            ref=results[RIGHT][1]
            chosen=NOMINAL
            if not results[RIGHT][0]:
                over=results[RIGHT][3]
                if len(ref)!=7 or not over or 'tail=1' not in over[0]:
                    continue
                # Only test pre-trim rate budgeting for an observed J1 violation.
                budget=all(int(line.split('axis=J')[1].split()[0]) in (1,5,9,13) for line in over)
                timings=[(3.25,0.),(3.8,0.)]
                if budget:
                    timings.extend([(2.95,5.),(3.25,5.),(3.8,5.),(4.2,5.)])
                timings.append((4.2,0.))
                for i in range(0,len(timings),2):
                    block=timings[i:i+2]
                    for timing,res in zip(block,list(pool.map(lambda t:attempt(RIGHT,t),block))):
                        report(RIGHT,timing,res)
                        need(res[1][:7]==ref,'earlier landings changed by tail setting')
                        if res[0] and chosen==NOMINAL:
                            chosen=timing
                            results[RIGHT]=res
                    if chosen!=NOMINAL:
                        break
            if all(r[0] for r in results.values()):
                expected={k:v[1] for k,v in results.items()}
                need(all(r[:4]==expected[LEFT][:4] for r in expected.values()),'future input changed W')
                return choice,chosen,expected
    raise RuntimeError('no common exit; see trials.txt')


def regression(out,env,plan):
    checks=replace(prev.CHECKS,"        elif kind=='same':","""        elif kind=='arc':
            compare((plan,plan,p,k,{'wwdw':'a'}))
        elif kind=='same':""")
    mark='with ThreadPoolExecutor(2) as pool:'
    checks=replace(checks,mark,"jobs.append(('arc',profile,'wwdwdddd'))\n"+mark)
    try:
        run(str(out/'cases'),['python3','-u','-c',checks],dict(env,EXIT_PLAN=str(plan)),timeout=1500)
    finally:
        if (out/'cases.log').is_file():
            for line in (out/'cases.log').read_text(errors='replace').splitlines():
                if line.startswith(('EXIT_CASES','MATCH','FAIL')):
                    print(line[:300],flush=True)
    need('EXIT_CASES 9 / 9' in (out/'cases.log').read_text(),'missing arc checks')
    # Exercise both full turns, including the formerly rejected eighth gate.
    old=prev.TESTS_ONLY
    try:
        prev.TESTS_ONLY=replace(replace(old,"'wwdwd'","'wwdwdddd'"),"'wwdwa'","'wwdwaaaa'")
        prev.pty(out,env,plan,turns=True)
    finally:
        prev.TESTS_ONLY=old


def build(out,env,src,original):
    shutil.copytree(local(SRC),src,dirs_exist_ok=True)
    cpp=src/'src/stick_model.cpp'
    main=src/'src/main.cpp'
    clean=main.read_text()
    probe,instrumented=generate(original,clean)
    cpp.write_text(probe)
    main.write_text(instrumented)
    b=src/'build'
    model=b/'r5_stick_model'
    run(str(out/'configure'),['cmake','-S',src,'-B',b,'-DCMAKE_BUILD_TYPE=Release',
                               '-DBUILD_TESTING=OFF'],env)
    cmd=['cmake','--build',b,'--parallel','2','--target','r5_stick_model']
    run(str(out/'probe'),cmd,env)
    choice,timing,expected=select(model,env,out)
    fixed,controller=generate(original,clean,choice,timing)
    cpp.write_text(fixed)
    main.write_text(controller)
    print('SELECT rate stride height leg period reserve',*choice,*timing,flush=True)
    for file in (cpp,main):
        shutil.copyfile(file,out/file.name)
        print('SOURCE',file.name,digest(file.read_bytes()),flush=True)
    run(str(out/'fixed'),[*cmd,'r5_stick_plan'],env)
    with ThreadPoolExecutor(2) as pool:
        rows=pool.map(lambda k:follow.trial(model,env,out,choice,k,False),ALL)
        for k,(ok,actual,msg) in zip(ALL,rows):
            need(ok and actual==expected[k],'fixed mismatch '+msg)
            print('FIXED_MATCH',k,flush=True)
    regression(out,env,b/'r5_stick_plan')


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
    follow.check_logs(original)
    lines=local(LAST+'/trials.txt').read_text().splitlines()
    need(len(lines)==40 and sum(RIGHT in x and 'replay resampling exceeded' in x for x in lines)==4,
         'unexpected Follow results')
    out=Path(tempfile.mkdtemp(prefix='arc-',dir=TARGET))
    print('ARC_DIR',out,flush=True)
    env=dict(os.environ,PYTHONPATH=f'{TARGET}/suction/src:{TARGET}:{TARGET}/{TESTS}:{TARGET}/{SRC}/tests',
             PYTHONDONTWRITEBYTECODE='1',IM6014_JOBS='2')
    for key in ('PYTHONOPTIMIZE','EXIT_PLAN','EXIT_TURNS','EXIT_RATE','EXIT_STRIDE','FOLLOW_HEIGHT',
                'FOLLOW_LEG','ARC_PERIOD','ARC_RESERVE'):
        env.pop(key,None)
    try:
        with tempfile.TemporaryDirectory(prefix='arc-src-',dir=local(SRC).parent) as d:
            build(out,env,Path(d),original)
    except (RuntimeError,subprocess.TimeoutExpired) as e:
        raise SystemExit(f'B3_ARC_BLOCKED {e} {out}') from e
    finally:
        validate()
        idle(report=True)
    print('B3_ARC_OK',out,'offline only',flush=True)


if __name__=='__main__':
    check()
