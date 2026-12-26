"""Offline follow-up to B4-Check. Reuse only its isolated working tree."""
from pathlib import Path
from zipfile import ZipFile
import json
import os
import re
import shutil
import sys
import tempfile

from stick_batch_check import ROOT, TESTS, MODEL, PTY, idle, verify, run

TMP = Path('/root/stick-b4.b1yggnxx')
SRC = Path('embedded_sim/r5/free_planner')

# The private exporter is single threaded. Each branch runs in a separate
# short-lived process. It never writes step.part or re-enters the parent loop.
BRANCH = r'''
      if(line.rfind("probe ",0)==0){
        checkModelStep(v4 && model.steps>0 && model.rows.empty(),"bad probe state");
        std::istringstream in(line.substr(6));
        std::string keys;
        double tempo,preview,stride,reserve,heading;
        checkModelStep(bool(in>>keys>>tempo>>preview>>stride>>reserve>>heading)
          && keys.size()>=1 && keys.size()<=4 && keys.find_first_not_of("wsad")==std::string::npos
          && tempo>=1 && tempo<=1.4 && preview>=.5 && preview<=1.35
          && stride>=.5 && stride<=1 && reserve>=0 && reserve<=10
          && heading>=0 && heading<=2.1,"bad probe");
        std::cout.flush(); std::cerr.flush();
        const auto pid=::fork();
        checkModelStep(pid>=0,"probe fork");
        if(pid==0){
          auto& c=model.stream->planner.controller;
          auto report=[&](){
            std::ostringstream lineOut;
            lineOut<<std::setprecision(10)<<"@metrics "<<c.minimumContactMargin<<" "
                   <<c.maximumSupportLossTime<<" "<<c.maximumYawTrackingError/kDeg<<" "
                   <<c.maximumLandingTransitionAcceleration<<" "<<model.sim.maximumTorque
                   <<" "<<stageName(c.minimumContactStage)<<" "<<c.minimumContactTime;
            for(int j=0;j<4;++j) lineOut<<" "<<c.robot.footContactForce(j);
            std::cout<<lineOut.str()<<std::endl;
          };
          try {
            c.trialTempo=tempo; c.trialPreview=preview;
            c.trialReserve=reserve*kDeg; c.arcHeadingGain=heading;
            const double step=c.options.step;
            c.options.step=step*stride;
            for(char key:keys){
              model.step(key);
              checkModelStep(!model.rows.empty() && model.rows.size()<=1500,"invalid step size");
              report();
              model.rows.clear();
              c.trialTempo=c.trialPreview=1.;
              c.trialReserve=0.; c.options.step=step;
            }
            std::cout<<"@pass"<<std::endl;
          }catch(const std::runtime_error& e){
            report();
            std::cout<<"@stop "<<e.what()<<std::endl;
          }catch(...){ ::_exit(2); }
          ::_exit(0);
        }
        int status=0;
        pid_t waited;
        do { waited=::waitpid(pid,&status,0); } while(waited<0 && errno==EINTR);
        checkModelStep(waited==pid && WIFEXITED(status) && WEXITSTATUS(status)==0,"probe child died");
        std::cout<<"@done"<<std::endl;
        continue;
      }
'''

OBSERVE = '''
    original_teardown=cls.tearDown
    def observe(self):
        try:
            channels=self.motors.stats()['channels']
            print('PTY_STATS',self._testMethodName,[x['frames'] for x in channels],
                  'peak_us',[x['max_native_service_us'] for x in channels],flush=True)
        finally:
            original_teardown(self)
    cls.tearDown=observe
'''


def instrument(dst):
    shutil.copytree(SRC,dst,symlinks=True)
    def edit(name,old,new):
        f=dst/'src'/name
        assert f.resolve()==TMP/f
        data=f.read_text()
        assert data.count(old)==1, (name,old)
        f.write_text(data.replace(old,new))
    edit('main.cpp','  double minimumContactTime = 0;',
         '  double trialTempo=1,trialPreview=1,trialReserve=0;\n  double minimumContactTime = 0;')
    edit('main.cpp','return {period, options.swingSaving(completedCycles, legIndex)};',
         'return {period*trialTempo, options.swingSaving(completedCycles, legIndex)};')
    edit('main.cpp','advancePose(target, newArc ? .5 :\n        (turning ? options.handover.preview : preview))',
         'advancePose(target, trialPreview*(newArc ? .5 :\n        (turning ? options.handover.preview : preview)))')
    edit('main.cpp','const double maximumDelta = options.speedLimit() * dt *',
         'const double maximumDelta = (options.speedLimit()-trialReserve) * dt *')
    edit('servo_sim.hpp','    if (!std::isfinite(speed) || std::abs(speed) > v0_r4::servo_reference_speed + 1e-7)',
         '''    if (!std::isfinite(speed) || std::abs(speed) > v0_r4::servo_reference_speed + 1e-7) {
      int joint=0;
      for (double v:ref.dq) { ++joint; if(!std::isfinite(v) || std::abs(v)>v0_r4::servo_reference_speed+1e-7) {
        std::cerr<<"@rate J"<<joint<<" "<<v/kDeg<<std::endl; break;
      }}''')
    edit('servo_sim.hpp','throw std::runtime_error("replay resampling exceeded the unchanged reference speed limit");',
         'throw std::runtime_error("replay resampling exceeded the unchanged reference speed limit");\n    }')
    edit('stick_model.cpp','#include <sys/resource.h>',
         '#include <sys/resource.h>\n#include <sys/wait.h>\n#include <unistd.h>')
    anchor='      const bool trial=line.rfind("try ",0)==0;'
    edit('stick_model.cpp',anchor,BRANCH+anchor)


def evidence(path):
    log=path.read_text(errors='replace')
    for folder in dict.fromkeys(re.findall(r'R5 stage evidence: (\S+)',log)):
        p=Path(folder)/'stdout.txt'
        if not p.is_absolute():
            p=TMP/p
        if p.parent.parent!=TMP/'build/R5/Testing' or p.resolve()!=p or not p.is_file():
            continue
        lines=p.read_text(errors='replace').splitlines()
        faults=[s for s in lines if 'FAULT_HOLD:' in s]
        gates=[s for s in lines if 'STICK run=' in s]
        print('EVIDENCE',p.parent.name,(gates or ['no gate'])[-1][:100],len(faults),
              (faults or ['no FAULT_HOLD detail'])[0][:190],flush=True)
    for line in log.splitlines():
        if 'PTY_STATS ' in line:
            print(line[line.index('PTY_STATS '):][:200],flush=True)


def check():
    pkg=Path('/root/R5-Stick-B4-Follow.zip')
    if not (__debug__ and sys.platform=='linux' and os.geteuid()==0 and sys.argv[1:]==['check']
            and Path(sys.argv[0]).absolute()==pkg and pkg.resolve()==pkg and ROOT.resolve()==ROOT
            and TMP.resolve()==TMP and TMP.is_dir() and TMP.stat().st_uid==0 and not TMP.stat().st_mode&0o022):
        raise SystemExit('isolated B4-Check directory required')
    idle(report=True)
    with ZipFile(pkg) as z:
        m=json.loads(z.read('batch.json'))
        search=z.read('stick_b4_search.py')
    verify(ROOT,m['before'])
    verify(TMP,{**m['before'],**m['after']})
    os.chdir(TMP)
    for name in (SRC,'build/R5/r5ctl','build/R5/r4_pty_motors','build/R5_free/r5_stick_plan',
                 'pty.log','replay.log','branches.json','coordination','monitoring','suction'):
        assert (TMP/name).exists() and (TMP/name).resolve()==TMP/name,name
    assert (TMP/'build/R5/Testing').resolve()==TMP/'build/R5/Testing'
    assert json.loads(Path('branches.json').read_text())==[
        ['wwwwssss',['a'],[]],['ddddaaaa',['a'],[]],['sssswwwwaaa',['a'],['w','s']]]
    assert 'REPLAY_OK ' in Path('replay.log').read_text()
    out=Path(tempfile.mkdtemp(prefix='follow-',dir=TMP))
    print('CHECK_DIR',out,flush=True)
    evidence(Path('pty.log'))
    env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',
             PYTHONPATH=f'{TMP}/suction/src:{TMP}:{TMP}/{TESTS}:{TMP}/{SRC}/tests')
    env.pop('PYTHONOPTIMIZE',None)
    tests=('test_right_standard','test_stream_pair','test_live_status_and_loss_evidence','test_stream_single')
    code=PTY.replace('def spawn(', 'os.sched_setaffinity(0,cpus[:-3])\ndef spawn(')
    code=code.replace('    suite=(',OBSERVE+'    suite=(').replace("('test_stream_single','test_stream_pair')",repr(tests))
    assert 'refuse non-PTY config' in code and repr(tests) in code and OBSERVE in code
    blocked=[]
    try:
        run(str(out/'pty'),['python3','-u','-c',code,'field','build/R5/r5ctl',MODEL],env)
        assert 'Ran 4 tests' in (out/'pty.log').read_text()
    except RuntimeError as exc:
        blocked.append('pty')
        print('BLOCKED',exc,flush=True)
    finally:
        if (out/'pty.log').is_file():
            evidence(out/'pty.log')
    idle()
    dst=SRC.with_name(out.name)
    instrument(dst)
    build=out/'build'
    run(str(out/'configure'),['cmake','-S',dst,'-B',build,'-DCMAKE_BUILD_TYPE=Release',
                              '-DBUILD_TESTING=OFF'],env)
    run(str(out/'compile'),['cmake','--build',build,'--parallel','2','--target','r5_stick_plan'],env)
    script=out/'search.py'
    script.write_bytes(search)
    try:
        run(str(out/'search'),['python3','-u',script],env,timeout=2700)
    finally:
        for line in (out/'search.log').read_text(errors='replace').splitlines():
            if line.startswith(('BASE ','PICK ','FOLLOW ','UNSOLVED ','PRIOR_STEP ','SEARCH_DONE ','CHECKED ')):
                print(line,flush=True)
    result=json.loads((out/'result.json').read_text())
    if result['unresolved']:
        blocked.append('motion')
    verify(ROOT,m['before'])
    verify(TMP,{**m['before'],**m['after']})
    idle(report=True)
    print('B4_FOLLOW_DONE','blocked',blocked,'simulation and PTY only',out,flush=True)
    if blocked:
        raise SystemExit(1)


if __name__=='__main__':
    check()
