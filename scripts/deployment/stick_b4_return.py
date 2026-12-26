"""Offline only. Recheck the reverse exit in the verified Transfer tree."""
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile
from zipfile import ZipFile

from stick_batch_check import ROOT, idle, verify, run
from stick_b4_follow import SRC, BRANCH

TMP=Path('/root/stick-transfer.5ce48amd')
PKG=Path('/root/R5-Stick-B4-Return.zip')
PLAN=Path('build/R5_free/r5_stick_plan')

# Both builds use identical entry logic. Only the forked simulator is allowed
# to change the tuning. The second build has no probe or mutable parameters.
TYPE="""struct ReturnTuning {
  int backLeg;
  double stride, backTime;
  int height, turnLeg;
  double preview, turnTime;
};
"""
READ="""        ReturnTuning spec{};
        checkModelStep(bool(in>>keys>>spec.backLeg>>spec.stride>>spec.backTime
                            >>spec.height>>spec.turnLeg>>spec.preview>>spec.turnTime)
          && keys.size()>=1 && keys.size()<=2 && keys.front()=='s'
          && keys.find_first_not_of("wsad")==std::string::npos
          && spec.backLeg>=0 && spec.backLeg<4 && spec.turnLeg>=0 && spec.turnLeg<4
          && spec.height>=0 && spec.height<=1 && spec.stride>=.5 && spec.stride<=1
          && spec.backTime>=1 && spec.backTime<=1.4 && spec.turnTime>=1 && spec.turnTime<=1.4
          && spec.preview>=.35 && spec.preview<=1.25,"bad return trial");
"""


def tune(dst,values,trial):
    def edit(name,old,new):
        path=dst/'src'/name
        assert path.resolve()==path
        text=path.read_text()
        assert text.count(old)==1,old
        path.write_text(text.replace(old,new))
    def main(old,new):
        edit('main.cpp',old,new)
    assert len(values)==7 and all(type(v) in (int,float) for v in values)
    definition=TYPE+('' if trial else 'constexpr ')+'ReturnTuning returnTuning{'+','.join(map(str,values))+'};\n\n'
    main('struct WideHandover {',definition+'struct WideHandover {')
    main('ContinuingRightReversal };','ContinuingRightReversal, ReverseBridge, LeftReturn };')
    main('        transferLeg = nextTeleopLeg(); // Complete the RL to FL weight transfer.',
         """      {
        entry = Entry::ReverseBridge;
        transferLeg = returnTuning.backLeg;
      }""")
    # previousFullRound is false on the second transition. The checkpointed
    # bridge tag carries the exact provenance, even after discard.
    main('    const int next = renew ? nextTeleopLeg() : (transferLeg >= 0 ? transferLeg : chooseFirstLeg());',
         """    if (!renew && tele.requestedLeg < 0 && tele.leftEntry == Entry::ReverseBridge &&
        tele.step == 1 && options.mode == M::Backward && requested == M::Left) {
      entry = Entry::LeftReturn;
      transferLeg = returnTuning.turnLeg;
    }
    const int next = renew ? nextTeleopLeg() : (transferLeg >= 0 ? transferLeg : chooseFirstLeg());""")
    main('      if (transferLeg >= 0) options.handover.firstLeg = transferLeg;',
         """      if (transferLeg >= 0) options.handover.firstLeg = transferLeg;
      if (entry == Entry::ReverseBridge && returnTuning.height) options.handover.keepHeight = true;""")
    main('    return {easeReverseExit ? 1.1 * period : period, options.swingSaving(completedCycles, legIndex)};',
         """    double factor = easeReverseExit ? 1.1 : 1.;
    if (tele.step == 0 && tele.leftEntry == FootTeleop::LeftEntry::ReverseBridge)
      factor = returnTuning.backTime;
    if (tele.step == 0 && tele.leftEntry == FootTeleop::LeftEntry::LeftReturn)
      factor = returnTuning.turnTime;
    return {factor * period, options.swingSaving(completedCycles, legIndex)};""")
    edit('stick_model.cpp','    if(exitRight) c.tele.requestedLeg=priorRequest;',
         """    if(exitRight) c.tele.requestedLeg=priorRequest;
    if(c.tele.step==0 && c.tele.leftEntry==Controller::FootTeleop::LeftEntry::ReverseBridge)
      c.options.step=normalStep*returnTuning.stride;""")
    edit('stick_model.cpp','    const double savedPreview=c.options.handover.preview;',
         """    const double savedPreview=c.options.handover.preview;
    if(c.tele.step==0 && c.tele.leftEntry==Controller::FootTeleop::LeftEntry::LeftReturn)
      c.options.handover.preview=returnTuning.preview;""")
    if trial:
        edit('stick_model.cpp','#include <sys/resource.h>',
             '#include <sys/resource.h>\n#include <sys/wait.h>\n#include <unistd.h>')
        block=(BRANCH[:BRANCH.index('        double tempo,preview')]+READ+
               BRANCH[BRANCH.index('        std::cout.flush();'):BRANCH.index('            c.trialTempo=tempo;')]+
               '            returnTuning=spec;\n'+BRANCH[BRANCH.index('            for(char key:keys){'):])
        block=block.replace('              c.trialTempo=c.trialPreview=1.;\n','')
        block=block.replace('              c.trialReserve=0.; c.options.step=step;\n','')
        assert 'trial' not in block.replace('bad return trial','') and 'step=step' not in block
        anchor='      const bool trial=line.rfind("try ",0)==0;'
        edit('stick_model.cpp',anchor,block+anchor)


def check():
    if not (__debug__ and sys.platform=='linux' and os.geteuid()==0 and sys.argv[1:]==['check']
            and Path(sys.argv[0]).absolute()==PKG and PKG.resolve()==PKG and TMP.resolve()==TMP
            and ROOT.resolve()==ROOT and TMP.is_dir()):
        raise SystemExit('TQ3588 offline only, keep '+str(TMP))
    idle(report=True)
    os.chdir(TMP)
    with ZipFile(PKG) as z:
        m=json.loads(z.read('batch.json'))
        helpers={k:z.read(k) for k in ('return_check.py','stick_b4_search.py')}
    def integrity():
        verify(ROOT,m['before'])
        verify(TMP,{**m['before'],**m['after']})
        for p in [TMP/SRC,TMP/PLAN,TMP/'transfer.log',ROOT/PLAN]:
            assert p.resolve()==p and p.exists(),p
    integrity()
    assert 'EXIT_FAIL ddddaaaaas ' in Path('transfer.log').read_text(errors='replace')
    out=Path(tempfile.mkdtemp(prefix='return-',dir=TMP))
    print('CHECK_DIR',out,flush=True)
    for name,body in helpers.items():
        (out/name).write_bytes(body)
    env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',PYTHONPATH=f'{TMP}/{SRC}/tests:{TMP}/suction/src:{TMP}')
    env.pop('PYTHONOPTIMIZE',None)
    def build(tag,values):
        idle()
        dst=(TMP/SRC).with_name(out.name+'-'+tag)
        shutil.copytree(SRC,dst,symlinks=True)
        tune(dst,values,tag=='trial')
        b=out/tag
        run(str(out/(tag+'-config')),['cmake','-S',dst,'-B',b,'-DCMAKE_BUILD_TYPE=Release','-DBUILD_TESTING=OFF'],env)
        run(str(out/(tag+'-build')),['cmake','--build',b,'--target','r5_stick_plan','--parallel','2'],env)
        return b/'r5_stick_plan'
    def test(tag,binary):
        log=out/(tag+'.log')
        try:
            run(str(out/tag),['python3','-u',out/'return_check.py',tag,binary,TMP/PLAN,ROOT/PLAN],env,timeout=1800)
        finally:
            if log.is_file():
                for line in log.read_text(errors='replace').splitlines():
                    if line.startswith(('RETURN_', 'PREFIX_', 'EXIT_', 'TRANSFER ', 'CASE_ERROR')):
                        print(line[:245],flush=True)
    try:
        test('search',build('trial',[0,.85,1.1,1,1,.9,1]))
        chosen=json.loads((out/'pick.json').read_text())
        test('export',build('fixed',chosen))
        assert 'RETURN_EXPORT_OK' in (out/'export.log').read_text()
    finally:
        integrity()
        idle(report=True)
    print('B4_RETURN_OK',out,chosen,'offline only')


if __name__=='__main__':
    check()
