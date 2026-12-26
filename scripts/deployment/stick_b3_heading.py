"""Isolated TQ3588 comparison of the return-to-right transfer. No installation."""
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from zipfile import ZipFile

import stick_b3_arc as arc
import stick_b3_follow as follow
from stick_b3_exit import (ROOT, SRC, TESTS, TARGET, PATCH, local, digest, idle,
                           verify, run, need, replace)


LAST='arc-pefn6__l'
NORMAL=(4,1.5,.5)
TIMING=(2.95,5.)
GAIN='(forwardPairToRightTurn() ? 1.7 : v0_r4::turn_heading_correction)'
PEAK='''    const double signedYaw = angleDifference(robot.desiredBaseYaw,yaw);
    if(std::abs(signedYaw)>std::abs(diagYaw)) {
      diagYaw=signedYaw;
      diagStage=stageName(stage);
      diagTime=time;
      diagFeedback=robot.attitudeFeedback[2];
    }
'''
REPORT='''    if(steps>=3) {
      std::ostringstream msg;
      msg<<"HEADING "<<steps+1<<" "<<std::setprecision(12)<<c.diagYaw/kDeg
         <<" "<<c.maximumYawTrackingError/kDeg<<" "<<c.diagStage<<" "<<c.diagTime
         <<" "<<c.diagFeedback/kDeg<<" "<<j9Peak/kDeg<<" "<<c.minimumContactMargin*1000
         <<" "<<c.maximumLandingTransitionAcceleration;
      std::cout<<msg.str()<<std::endl;
    }
'''


def sources(original,clean,choice=None,params=None):
    probe=choice is None
    s,m=arc.generate(original,clean,choice,None if probe else TIMING)
    # Only RL/J1 showed velocity addition from yaw trim. Leave every other
    # axis, the 100 Hz output validation and the swing duration unchanged.
    m=replace(m,'i%4 == 0 && arcReserve > 0.', 'i == 8 && arcReserve > 0.')
    if probe:
        start='std::stoi(std::getenv("HD_FIRST"))'
        gain='std::stod(std::getenv("HD_GAIN"))'
        preview='std::stod(std::getenv("HD_PREVIEW"))'
    else:
        start,gain,preview=map(str,params)
    enter=''
    leave=''
    if probe or params[1]!=NORMAL[1]:
        mark='  double arcReserve = 0.;'
        m=replace(m,mark,mark+'\n  double arcHeadingGain = 0.;')
        m=replace(m,GAIN,'(arcHeadingGain>0. ? arcHeadingGain : '+GAIN+')')
        enter+=f'    if(phaseAfter>={start} && phaseAfter<=4) c.arcHeadingGain={gain};\n'
        leave+='    c.arcHeadingGain=0.;\n'
    if probe or params[2]!=NORMAL[2]:
        # Only the airborne endpoint of the earlier three placements can
        # change. Never move a planted foot or alter the requested body yaw.
        enter+='    const double savedPreview=c.options.handover.preview;\n'
        enter+=f'    if(phaseAfter>0 && phaseAfter<4) c.options.handover.preview={preview};\n'
        leave+='    c.options.handover.preview=savedPreview;\n'
    if probe:
        mark='  double maximumYawTrackingError = 0.0;'
        m=replace(m,mark,mark+'''
  double diagYaw=0.,diagTime=0.,diagFeedback=0.;
  std::string diagStage="none";''')
        mark='    maximumYawTrackingError = std::max('
        m=replace(m,mark,PEAK+mark)
        enter+='    c.diagYaw=c.diagTime=c.diagFeedback=0.; c.diagStage="none";\n'
        enter+='    double j9Peak=0.;\n'
        mark='      validateNativeReference(stream->sample);'
        s=replace(s,mark,mark+'\n      j9Peak=std::max(j9Peak,std::abs(stream->sample.dq[8]));')
        s=replace(s,follow.TRACE,REPORT+follow.TRACE)
    hold='    c.segmentHold(Stage::SegmentReady);'
    s=replace(s,hold,enter+hold)
    mark='    arcPhase=phaseAfter;'
    s=replace(s,mark,leave+mark)
    if not probe:
        need(not any(x in s+m for x in ('std::getenv','HD_','diagYaw','HEADING ','OVER step=')),
             'diagnostic setting in candidate')
    return s,m


def check_history(original):
    follow.check_logs(original)
    lines=local(LAST+'/trials.txt').read_text().splitlines()
    need(len(lines)==66 and sum('axis=J9 stage=lift tail=1' in x for x in lines)==18
         and sum('yaw_error_deg=' in x for x in lines)==30
         and sum(x.endswith(' ok') for x in lines)==18,'unexpected Arc trials')
    print('PRIOR_ARC 18 translations/left passed, 18 J9 and 30 heading rejections',flush=True)


def select(model,env,out):
    # Prefer changing only the final swing. If needed, start the feedback
    # earlier or change the footprint preview of the preceding support feet.
    groups=[[(4,1.9,.5),(4,2.1,.5)],[(3,1.9,.5),(1,1.9,.5)],
            [(3,2.15,.5),(1,2.15,.5)],[(4,2.05,.25),(4,2.05,.75)],
            [(1,1.9,.25),(1,1.9,.75)],[(3,2.,0.),(3,2.,1.)],
            [(1,2.2,0.),(1,2.2,1.2)]]
    first=None
    with ThreadPoolExecutor(2) as pool:
        for scale in (.95,.85):
            choice=(0.,scale,False,1)
            def trial(keys,params):
                start,gain,preview=params
                folder=out/f'{keys}-{scale}-{start}-{gain}-{preview}'
                folder.mkdir()
                child=dict(env,HD_FIRST=str(start),HD_GAIN=str(gain),HD_PREVIEW=str(preview),
                           ARC_PERIOD=str(TIMING[0]),ARC_RESERVE=str(TIMING[1]))
                ok,rows,msg=follow.trial(model,child,folder,choice,keys)
                text=next(folder.glob('*.log')).read_text()
                stats=[x.split() for x in text.splitlines() if x.startswith('HEADING ')]
                over=[x for x in text.splitlines() if x.startswith('OVER ')]
                need(not over or not ok,'speed violation accepted')
                if ok:
                    need(msg.startswith(keys+' FR.') and
                         [int(x[1]) for x in stats]==list(range(4,len(keys)+1)),'transfer trace')
                    for x in stats:
                        values=[float(x[i]) for i in (2,3,5,6,7,8,9)]
                        need(all(map(math.isfinite,values)) and float(x[3])<=3.000001
                             and float(x[7])<=88.00001 and float(x[8])>0.,'invalid trace')
                peak=float(stats[-1][3]) if stats else float('inf')
                extra=''
                if stats:
                    worst=max(stats,key=lambda x:abs(float(x[2])))
                    extra=(f'peak={peak:.4f} step={worst[1]} {worst[4]} t={worst[5]} '
                           f'feedback={float(worst[6]):.3f} J9={float(stats[-1][7]):.3f}')
                if over:
                    extra+=' '+over[0]
                return ok,rows,peak,extra,msg

            def report(key,param,result):
                ok,rows,peak,extra,msg=result
                with (out/'trials.txt').open('a') as fp:
                    print(scale,param,msg,extra,file=fp)
                print('HD',scale,key,*param,len(rows),extra,
                      'ok' if ok else msg.split('] ')[-1][:105],flush=True)

            plain=dict(zip(arc.ALL,pool.map(lambda k:trial(k,NORMAL),arc.ALL)))
            if first is None:
                first=plain[arc.RIGHT][1][:3]
            for key,res in plain.items():
                report(key,NORMAL,res)
                need(res[1][:3]==first,'approach mismatch')
            baseline=plain[arc.RIGHT]
            need(len(baseline[1])==7 and 'yaw_error_deg=' in baseline[-1]
                 and 3.<baseline[2]<3.7,'did not reproduce heading rejection')
            expected={k:r[1] for k,r in plain.items() if k!=arc.RIGHT}
            need(all(plain[k][0] and rows[:4]==baseline[1][:4] for k,rows in expected.items()),
                 'lost an accepted continuation')
            for group in groups:
                eligible=[]
                results=list(pool.map(lambda p:trial(arc.RIGHT,p),group))
                for param,res in zip(group,results):
                    report(arc.RIGHT,param,res)
                    ok,rows,peak,_,_=res
                    common=3+param[0] if param[2]==.5 else 4
                    need(rows[:common]==baseline[1][:common],'prefix changed before correction')
                    if ok and peak<=2.95:
                        eligible.append((peak,param,rows))
                if eligible:
                    peak,param,rows=min(eligible)
                    expected[arc.RIGHT]=rows
                    print('SELECT',choice,param,'peak_deg',peak,'yaw_end',rows[-1].split()[5],flush=True)
                    return choice,param,expected
    raise RuntimeError('no common heading candidate; see trials.txt')


def build(out,env,src,original):
    shutil.copytree(local(SRC),src,dirs_exist_ok=True)
    cpp=src/'src/stick_model.cpp'
    main=src/'src/main.cpp'
    clean=main.read_text()
    probe,instrumented=sources(original,clean)
    cpp.write_text(probe)
    main.write_text(instrumented)
    b=src/'build'
    model=b/'r5_stick_model'
    run(str(out/'configure'),['cmake','-S',src,'-B',b,'-DCMAKE_BUILD_TYPE=Release',
                               '-DBUILD_TESTING=OFF'],env)
    cmd=['cmake','--build',b,'--parallel','2','--target','r5_stick_model']
    run(str(out/'probe'),cmd,env)
    choice,params,expected=select(model,env,out)
    fixed,controller=sources(original,clean,choice,params)
    cpp.write_text(fixed)
    main.write_text(controller)
    (out/'selection.json').write_text(json.dumps(dict(choice=choice,heading=params,timing=TIMING)))
    for file in (cpp,main):
        shutil.copyfile(file,out/file.name)
        print('SOURCE',file.name,digest(file.read_bytes()),flush=True)
    run(str(out/'fixed'),[*cmd,'r5_stick_plan'],env)
    with ThreadPoolExecutor(2) as pool:
        rows=pool.map(lambda k:follow.trial(model,env,out,choice,k,False),arc.ALL)
        for k,(ok,actual,msg) in zip(arc.ALL,rows):
            need(ok and actual==expected[k],'fixed mismatch '+msg)
            print('FIXED_MATCH',k,'yaw',actual[-1].split()[5],flush=True)
    arc.regression(out,env,b/'r5_stick_plan')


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
    check_history(original)
    out=Path(tempfile.mkdtemp(prefix='heading-',dir=TARGET))
    print('HEADING_DIR',out,flush=True)
    env=dict(os.environ,PYTHONPATH=f'{TARGET}/suction/src:{TARGET}:{TARGET}/{TESTS}:{TARGET}/{SRC}/tests',
             PYTHONDONTWRITEBYTECODE='1',IM6014_JOBS='2')
    for key in ('PYTHONOPTIMIZE','EXIT_PLAN','EXIT_TURNS','EXIT_RATE','EXIT_STRIDE','FOLLOW_HEIGHT',
                'FOLLOW_LEG','ARC_PERIOD','ARC_RESERVE','HD_FIRST','HD_GAIN','HD_PREVIEW'):
        env.pop(key,None)
    try:
        with tempfile.TemporaryDirectory(prefix='heading-src-',dir=local(SRC).parent) as d:
            build(out,env,Path(d),original)
    except (RuntimeError,subprocess.TimeoutExpired) as e:
        raise SystemExit(f'B3_HEADING_BLOCKED {e} {out}') from e
    finally:
        validate()
        idle(report=True)
    print('B3_HEADING_OK',out,'offline only',flush=True)


if __name__=='__main__':
    check()
