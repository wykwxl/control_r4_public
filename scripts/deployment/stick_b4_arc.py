"""B4 arc experiment. No installation, real ports, service changes or exported trial steps."""
from pathlib import Path
from zipfile import ZipFile
import json
import os
import sys
import tempfile

from stick_batch_check import ROOT, idle, run, verify, TESTS
from stick_b4_follow import TMP, SRC, instrument
from stick_b4_window import exercise

# One immutable starting point per history. Evaluate each possible next command
# in its own child; a failed branch cannot feed any other trial.
TREE=r'''
      if(line.rfind("arc ",0)==0){
        std::istringstream scan(line.substr(4));
        int count,entry,renew,carry;
        double preview,tempo,finalPreview,finalTempo;
        checkModelStep(v4 && model.steps>0 && model.rows.empty()
          && bool(scan>>count>>entry>>preview>>tempo>>renew>>finalPreview>>finalTempo>>carry)
          && (count==1 || count==3 || count==5) && entry>=-1 && entry<4 && renew>=-1 && renew<4
          && preview>=.3 && preview<=1.6 && finalPreview>=.3 && finalPreview<=1.6
          && tempo>=1 && tempo<=1.35 && finalTempo>=1 && finalTempo<=1.35
          && (carry==0 || carry==1),"bad arc");
        auto isolated=[](auto fn){
          std::cerr.flush(); std::cout.flush();
          auto pid=::fork();
          checkModelStep(pid>=0,"arc fork");
          if(pid==0) {
            try { fn(); std::cout.flush(); std::cerr.flush(); ::_exit(0); }
            catch(...){ ::_exit(2); }
          }
          int stat=0; pid_t got;
          do { got=::waitpid(pid,&stat,0); } while(got<0 && errno==EINTR);
          checkModelStep(got==pid && WIFEXITED(stat) && WEXITSTATUS(stat)==0,"arc child failed");
        };
        isolated([&](){
          auto& c=model.stream->planner.controller;
          auto one=[&](char key,int leg,double mult,double duration,const std::string& tag){
            trialFirst=leg;
            c.trialPreview=mult; c.trialTempo=duration;
            std::string error;
            try {
              model.step(key);
              checkModelStep(!model.rows.empty() && model.rows.size()<=1500,"bad row count");
              model.rows.clear();
            } catch(const std::runtime_error& e){error=e.what();}
            trialFirst=-1; c.trialPreview=1.; c.trialTempo=1.;
            std::ostringstream row;
            row<<"@node "<<tag<<" "<<(error.empty()?"ok":"stop")<<" "<<std::setprecision(9)
               <<c.minimumContactMargin*1000<<" "<<c.maximumSupportLossTime*1000<<" "
               <<c.maximumYawTrackingError/kDeg<<" "<<c.maximumLandingTransitionAcceleration
               <<" "<<model.sim.maximumTorque<<" "<<c.minimumContactTime<<" "
               <<stageName(c.minimumContactStage)<<" "<<error;
            std::cout<<row.str()<<std::endl;
            return error.empty();
          };
          for(int i=0;i<count;++i){
            const bool restart=(count==1 || i==4);
            const int leg=restart?renew:(i==0?entry:-1);
            if(!one('a',leg,restart?finalPreview:preview,restart?finalTempo:tempo,
                    std::to_string(i+1))) return;
          }
          for(char key:std::string("awsd")){
            isolated([&](){
              const int oldest=carry && count==3 && (key=='w'||key=='s') ? c.nextTeleopLeg() : -1;
              one(key,oldest,1.,1.,std::string(1,key));
            });
          }
        });
        std::cout<<"@arc_done"<<std::endl;
        continue;
      }
'''


def edit(path,old,new):
    assert path.resolve()==TMP/path
    text=path.read_text()
    assert text.count(old)==1,old
    path.write_text(text.replace(old,new))


def build(out,env):
    dst=SRC.with_name(out.name)
    instrument(dst)
    main=dst/'src/main.cpp'
    # Only change the automatic transfer order at a simulated direction
    # boundary. Keep the start-leg constraints, liftMargin and all servo tests.
    edit(main,'struct WideHandover {','static int trialFirst=-1;\nstruct WideHandover {')
    edit(main,'  if (from == to) return plan;',
         '''  if (from == to) {
    if(trialFirst>=0 && !phase && to==M::Left) plan.firstLeg=trialFirst;
    return plan;
  }''')
    edit(main,'  return plan;\n}', '''  if(trialFirst>=0 && ((!phase && to==M::Left) ||
      (phase==3 && from==M::Left && translationMode(to)))) plan.firstLeg=trialFirst;
  return plan;
}''')
    anchor='      const bool trial=line.rfind("try ",0)==0;'
    edit(dst/'src/stick_model.cpp',anchor,TREE+anchor)
    run(str(out/'configure'),['cmake','-S',dst,'-B',out/'build','-DCMAKE_BUILD_TYPE=Release',
                              '-DBUILD_TESTING=OFF'],env)
    run(str(out/'compile'),['cmake','--build',out/'build','--target','r5_stick_plan','--parallel','2'],env)


def check():
    pkg=Path('/root/R5-Stick-B4-Arc.zip')
    if not (__debug__ and sys.platform=='linux' and os.geteuid()==0 and sys.argv[1:]==['check']
            and Path(sys.argv[0]).absolute()==pkg and pkg.resolve()==pkg and ROOT.resolve()==ROOT
            and TMP.resolve()==TMP and TMP.is_dir() and TMP.stat().st_uid==0 and not TMP.stat().st_mode&0o022):
        raise SystemExit('isolated B4 working tree required')
    idle(report=True)
    with ZipFile(pkg) as z:
        data=json.loads(z.read('batch.json'))
        search=z.read('arc_search.py')
    verify(ROOT,data['before'])
    files={**data['before'],**data['after']}
    verify(TMP,files)
    os.chdir(TMP)
    for name in (SRC,'controllers/r4','build/R5/r5ctl','build/R5/r4_pty_motors',
                 'build/R5_free/r5_stick_plan','coordination','monitoring','suction'):
        assert (TMP/name).exists() and (TMP/name).resolve()==TMP/name,name
    assert (TMP/'build/R5/Testing').resolve()==TMP/'build/R5/Testing'
    out=Path(tempfile.mkdtemp(prefix='arc-',dir=TMP))
    print('CHECK_DIR',out,flush=True)
    env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',
             PYTHONPATH=f'{TMP}/suction/src:{TMP}:{TMP}/{TESTS}:{TMP}/{SRC}/tests')
    env.pop('PYTHONOPTIMIZE',None)
    blocked=[]
    for diag in (True,False):
        tag='trace' if diag else 'shared'
        try:
            passed=exercise(out,env,diag)
        except RuntimeError as e:
            print('PTY_ERROR',tag,e,flush=True)
            passed=False
        print('PTY_RESULT',tag,passed,flush=True)
        if not passed:
            blocked.append(tag)
    idle()
    build(out,env)
    script=out/'arc_search.py'
    script.write_bytes(search)
    try:
        run(str(out/'search'),['python3','-u',script],env,timeout=3600)
    finally:
        for line in (out/'search.log').read_text(errors='replace').splitlines():
            if line.startswith(('ARC ','BEST ','ARC_DONE ','PREFIX ','VERIFY ')):
                print(line,flush=True)
    if json.loads((out/'result.json').read_text())['unresolved']:
        blocked.append('motion')
    verify(ROOT,data['before'])
    verify(TMP,files)
    idle(report=True)
    print('B4_ARC_DONE','blocked',blocked,'offline only',out,flush=True)
    if blocked:
        raise SystemExit(1)


if __name__=='__main__':
    check()
