"""B3 isolated selection and verification on the TQ3588. No install entry."""
import ast
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from itertools import product
import json
import os
from pathlib import Path
import subprocess as sp

import stick_b3_candidate as trial
import stick_b3_compare as compare
import stick_b3_probe as probe
from stick_b3_path import TRACE, brief
from stick_b3_probe import replace, ROOT, SRC, MODEL
from stick_batch_check import idle, run, verify, PTY, TESTS, MODEL as XML

DEFAULT = (2.95,0.,.06,0.,0.,0.,0.)
NAMES = ('B3_PERIOD','FR_COUNTER','FR_BEGIN','W_TRIM','W_ANGLE','S_TRIM','S_ANGLE')
POSES = '''TurnR, ExitW, ExitS,
    W1A, W1B, W2A, W2B, LongWA, LongWB,
    S1A, S1B, S2A, S2B, LongSA, LongSB, Count'''

# Encode history in the held pose. The servo reconstructs the same branch
# from its own committed pose. A discarded prediction cannot advance it.
MOVES = '''
inline Pose nominal(Pose p) {
    if(p<W1A || p>=Count)return p;
    return (p-W1A)%2 ? FrontB : FrontA;
}
inline Move plan(Pose p,char key){
    auto m=ordinary(nominal(p),key);
    m.from=p;
    if((key=='W'||key=='S') && (m.to==FrontA || m.to==FrontB)){
        const int first=key=='W'?W1A:S1A;
        const int stage=(p>=first && p<first+6)?std::min(2,1+(p-first)/2):0;
        m.to=static_cast<Pose>(first+2*stage+(m.to==FrontB));
    }
    return m;
}
inline Axes makeEndpoint(Pose pose){
    const bool forward=pose==LongWA || pose==LongWB;
    const bool backward=pose==LongSA || pose==LongSB;
    pose=nominal(pose);
'''
PAIR_TARGET = '''const double trim=forward?W_TRIM_VALUE:backward?S_TRIM_VALUE:0.;
            const double angle=forward?W_ANGLE_VALUE:backward?S_ANGLE_VALUE:0.;
            q[j]=(-side*((pose==FrontA)==a?25.+side*trim:-3.)+(pose==FrontB?angle:0.))*unit;'''
PERIOD = '''    if(forwardPairToRightTurn() && tele.step==1 && legIndex==1)
      return {FR_PERIOD_VALUE, options.swingSaving(completedCycles, legIndex)};
'''
J7 = '''    if(c.forwardPairToRightTurn() && c.tele.step==1) {
      FR_TRACE
      const double counter=FR_OFFSET_VALUE, begin=FR_BEGIN_VALUE;
      if(counter!=0. && elapsed<=1.96) {
        const double bump=smooth((elapsed-begin)/.58)*(1.-smooth((elapsed-1.05)/.89));
        next.q[rotation+2]+=counter*kDeg*bump;
        next.dq[rotation+2]=(next.q[rotation+2]-sample.q[rotation+2])/.01;
      }
    }
'''
PERIOD_MARK = '    const double period = forwardPairToRightTurn() && tele.step == 3 && legIndex == 0'
J7_MARK = '    // At the rejoin sample the previous position was still blended.'


def tune(src, profiles=None, pair_settings=None):
    """Share trajectory formulas between the sweep and the fixed private build."""
    diagnostic = profiles is None
    main,servo,pair = (src/name for name in ('main.cpp','servo_sim.hpp','pair_v3.hpp'))
    if diagnostic:
        compare.diagnostics(src)
        model = src/'stick_model.cpp'
        replace(model,'#include <iomanip>', '#include <map>\n#include <iomanip>')
        replace(model,'const double carry=setting("B3_CARRY",0.);','''
const double counter=setting("FR_COUNTER",0.), beginTime=setting("FR_BEGIN",.06);
const double foreTrim=setting("W_TRIM",0.),foreAngle=setting("W_ANGLE",0.);
const double backTrim=setting("S_TRIM",0.),backAngle=setting("S_ANGLE",0.);''')
        replace(servo,'  void physicsStep(std::size_t index) {',
                TRACE+'\n  void physicsStep(std::size_t index) {\n    traceFR();')
        replace(servo,'j%4<2 && ref.load[j/4]<.999',
                '(j%4<2 || (ref.swing==1 && j/4==1)) && ref.load[j/4]<.999')
        period,counter,start = ['compare_b3::'+k for k in ('period','counter','beginTime')]
        values = ['compare_b3::'+k for k in ('foreTrim','foreAngle','backTrim','backAngle')]
        mark = 'if(frontRightSamples==1)std::cout<<"B3_BLEND FR"<<std::endl;'
    else:
        def select(index,prefix):
            opt,std = [str(profiles[p][index]) for p in compare.SINGLE]
            return '('+prefix+'options.speed==ForwardSpeed::Optimized?'+opt+':'+std+')'
        period,counter,start = select(0,''),select(1,'c.'),select(2,'c.')
        values = list(map(str,pair_settings[3:]))
        mark = '// Return J7 to the nominal path before touchdown.'
    if diagnostic or any(v!=DEFAULT for v in profiles.values()):
        replace(main,PERIOD_MARK,PERIOD.replace('FR_PERIOD_VALUE',period)+PERIOD_MARK)
        body = J7.replace('FR_TRACE',mark).replace('FR_OFFSET_VALUE',counter).replace('FR_BEGIN_VALUE',start)
        replace(servo,J7_MARK,body+J7_MARK)
    if diagnostic or pair_settings!=DEFAULT:
        replace(pair,'TurnR, ExitW, ExitS, Count',POSES)
        replace(pair,'inline Move plan(Pose p,char key)','inline Move ordinary(Pose p,char key)')
        replace(pair,'inline Axes endpoint(Pose pose){',MOVES)
        body = PAIR_TARGET
        for name,value in zip(NAMES[3:],values,strict=True):
            body = body.replace(name+'_VALUE',value)
        replace(pair,'q[j]=-side*((pose==FrontA)==a?25.:-3.)*unit;',body)
        replace(pair,'struct Curve{double q,d;};',trial.TABLE)
        replace(pair,'const auto start=endpoint(m.from),end=endpoint(m.to);',
                'const auto& start=endpoint(m.from); const auto& end=endpoint(m.to);')
        replace(pair,'r.q[j]=travel.q==1.?end[j]:start[j]+delta*travel.q;',
                'r.q[j]=travel.q==0.?start[j]:travel.q==1.?end[j]:start[j]+delta*travel.q;')


def note(*items):
    with (workspace/'summary.txt').open('a') as f:
        print(*items,file=f)
    print(*items,flush=True)


def solve(job):
    r = probe.measure(job,default=DEFAULT,detail=trial.detail,single_axes=(*probe.AXES,7,8))
    if r and job[0]!='pair-v3' and len({r['axes'][j]['n'] for j in trial.FR})!=1:
        raise RuntimeError('incomplete FR grid')
    return r


def select(pool):
    results = {}

    def batch(jobs):
        missing = list(dict.fromkeys(j for j in jobs if j not in results))
        results.update(zip(missing,pool.map(solve,missing),strict=True))
        return [results[j] for j in jobs]

    def pair(keys,params=DEFAULT,n=0):
        return ('pair-v3',keys,n,params)

    def single(p,args):
        return p,'wwdddd',0,(*args,*DEFAULT[3:])

    profiles = dict.fromkeys(compare.SINGLE,DEFAULT)
    for p in compare.SINGLE:
        b, = batch([single(p,DEFAULT[:3])])
        if not b:
            raise RuntimeError('missing FR baseline')
        note('FR_BASE',p,trial.single_line(b))
        # Compare each speed to its own baseline. No changes to J8 or gains.
        grid = [(3.7,-6.,.06),(3.7,-4.,.06)]
        if p.endswith('optimized'):
            grid += [(t,a,d) for t in (3.7,3.5) for a,d in
                     ((-6.,.24),(-4.,.36),(-4.,.48),(-6.,.46))]
        jobs = [single(p,x) for x in grid]
        scores = []
        for j,r in zip(jobs,batch(jobs)):
            score = trial.single_score(r,b)
            note('FR',p,j[3][:3],trial.single_line(r))
            if score is not None:
                scores.append((score,j[3]))
        if scores:
            choice = min(scores)[1]
            exits = [(p,'wwdd'+k,0,choice) for k in 'wsa']
            bad = [e for e in pool.map(trial.turn_exit,exits) if e]
            note('FR_EXIT',p,choice[:3],3-len(bad),'/ 3',bad)
            if not bad:
                profiles[p] = choice
        note('FR_USE',p,profiles[p][:3] if profiles[p]!=DEFAULT else 'B2')

    base = batch([pair(k) for k in trial.STRAIGHT])
    if not all(base):
        raise RuntimeError('missing W8/S8 baseline')
    options = [[],[]]
    for wt,wa,st,sa in ((-.5,6.,1.5,5.),(-.5,5.,1.,5.),(-.5,4.,1.,4.),
                        (0.,5.,.5,5.),(0.,3.,1.5,4.),(-.25,5.,1.5,6.)):
        params = (*DEFAULT[:3],wt,wa,st,sa)
        rows = batch([pair(k,params) for k in trial.STRAIGHT])
        note('LINE',params[3:],*map(brief,rows))
        for i,(r,b) in enumerate(zip(rows,base)):
            score = trial.straight_score(r,b)
            if score is not None:
                options[i].append((score,params[3+2*i:5+2*i]))
    w,s = (min(group)[1] if group else (0.,0.) for group in options)
    settings = (*DEFAULT[:3],*w,*s)
    note('PAIR_TRIAL',w,s)
    if settings!=DEFAULT:
        # Short inputs and both loaded waits must exactly reproduce B2.
        same = [(k,0) for k in ('wwsad','wsdd','wwsaw','wsdw','wwsas','wsds','wwsaa','wsda')]
        same += [(k,n) for k in ('wss','wsa') for n in (200,790)]
        for k,n in same:
            b,r = batch([pair(k,DEFAULT,n),pair(k,settings,n)])
            if not b or not r or {**r,'label':b['label']}!=b:
                raise RuntimeError('short sequence changed '+k+' '+str(n))
        note('B2_SHORT_MATCH',len(same))
        # Exercise the first corrected endpoint on both diagonals, including
        # a switch to the opposite translation and a loaded dwell.
        changed = [(k,0) for k in (*trial.STRAIGHT,'wwwwssss','sssswwww')]
        changed += [(a*i+k,0) for a,i,k in product('ws',(3,4),('aw','ds'))]
        changed += [('wwws',790),('sssw',790)]
        bad = []
        drift = []
        for k,n in changed:
            b,r = batch([pair(k,DEFAULT,n),pair(k,settings,n)])
            note('CHECK',k,n,brief(b),'|',brief(r))
            if not b or not r or r['legs']!=b['legs'] or (n and r['hold_min_N']<=.1):
                bad.append((k,n))
            elif b['turn_xy_mm']:
                if (max(r['turn_xy_mm'])>max(b['turn_xy_mm']) or
                        sum(r['turn_xy_mm'])>sum(b['turn_xy_mm']) or
                        abs(r['exit_mm'][1])>abs(b['exit_mm'][1])):
                    drift.append(k)
            elif k in trial.STRAIGHT:
                i = trial.STRAIGHT.index(k)
                if options[i] and trial.straight_score(r,b) is None:
                    bad.append((k,n))
        note('LONG_TURN_REVIEW','increased drift',drift)
        if bad:
            note('PAIR_DROP',bad)
            settings = DEFAULT
    note('PAIR_USE',settings[3:] if settings!=DEFAULT else 'B2')
    (workspace/'results.json').write_text(json.dumps([dict(job=j,result=r) for j,r in results.items()],
                                                    indent=2,allow_nan=False))
    return profiles,settings


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def identity():
    result = {}
    for stmt in ast.parse((SRC/'run.py').read_bytes()).body:
        if isinstance(stmt,ast.Assign) and isinstance(stmt.targets[0],ast.Name):
            key = stmt.targets[0].id
            if key in ('SOURCE_FILES','SERVO_FILES'):
                lines = ''.join(f'{name}:{digest(SRC/name)}\n' for name in ast.literal_eval(stmt.value))
                result[key.split('_')[0].lower()+'_sha256'] = sha256(lines.encode()).hexdigest()
    if len(result)!=2:
        raise RuntimeError('missing planner file list')
    return dict(result,adapter_sha256=digest(Path('coordination/free_plan.py')))


def tests():
    path = Path(TESTS)/'stick_pty_test.py'
    src = path.read_text()
    for old,new,count in [('def exercise(self, profile):',"def exercise(self, profile, keys='ws'):",1),
                          ("enumerate('-ws')","enumerate('-'+keys)",1),
                          ('gate==2','gate==len(keys)',2)]:
        if src.count(old)!=count:
            raise RuntimeError('unexpected PTY fixture '+old)
        src = src.replace(old,new)
    mark = '    def test_pair(self):'
    if src.count(mark)!=1:
        raise RuntimeError('missing test insertion point')
    path.write_text(src.replace(mark,'''    def test_cruise_pair(self):
        self.exercise('pair-v3','wwwwssss')

    def test_right_standard(self):
        self.exercise('v4-30-standard','wwdddd')

    def test_right_optimized(self):
        self.exercise('v4-30-optimized','wwdddd')

'''+mark))


def private_build(profiles,settings,hashes):
    # The probe tree contains links. Always start the fixed build from a
    # separate full copy, including real controller and cache directories.
    idle()
    verify(ROOT,hashes)
    target = workspace/'fixed'
    target.mkdir()
    with sp.Popen(['tar','-C',ROOT,'--exclude=./build','--exclude=./logs','--exclude=./suction/log',
                   '--exclude=./.git','--exclude=__pycache__','-cf','-','.'],stdout=sp.PIPE) as src:
        sp.run(['tar','-C',target,'-xf','-'],stdin=src.stdout,check=True)
        src.stdout.close()
        if src.wait():
            raise RuntimeError('private copy failed')
    os.chdir(target)
    verify(target,hashes)
    for name in ('build','runtime','controllers','coordination','monitoring','suction',str(SRC),
                 str(SRC/'run.py')):
        if (target/name).resolve()!=target/name:
            raise RuntimeError('unexpected link '+name)
    provenance = SRC/'SOURCE_PROVENANCE.json'
    record = json.loads(provenance.read_bytes())
    old = record['free_cache_baseline']['reader']
    if old!=identity():
        raise RuntimeError('B2 identity mismatch')
    tune(target/SRC/'src',profiles,settings)
    for name in ('main.cpp','servo_sim.hpp','pair_v3.hpp'):
        data = (SRC/'src'/name).read_text()
        if any(x in data for x in ('compare_b3::','FR_TRACE','_VALUE','B3_BLEND','traceFR(')):
            raise RuntimeError('diagnostic residue '+name)
    if identity()!=old:
        record['free_cache_baseline']['previous_reader_b2'] = old
        record['free_cache_baseline']['reader'] = identity()
        provenance.write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n')
    tests()
    after = {name:digest(Path(name)) for name in hashes if digest(Path(name))!=hashes[name]}
    note('FIXED',target,'files',len(after))
    env = dict(os.environ,PYTHONDONTWRITEBYTECODE='1',IM6014_JOBS='2',
               PYTHONPATH=f'{target}/suction/src:{target}:{target}/{TESTS}:{target}/{SRC}/tests')
    env.pop('PYTHONOPTIMIZE',None)
    for name,source,targets in (
        ('R5','embedded_sim/r5',['r5ctl','r5_stage_pty_motors','r5_1_stage_control_test',
                                 'r5_biped_stage_control_test','r5_reply_buffer_test','r5_cycle_timing_test']),
        ('R5_free',SRC,['r5_stick_model','r5_stick_plan','r5_1_free_sim','r5_free_swing_clock_test',
                        'r5_1_free_online_segment_test'])):
        build = Path('build')/name
        run(name+'-configure',['cmake','-S',source,'-B',build,'-DCMAKE_BUILD_TYPE=Release',
                               '-DBUILD_TESTING=ON'],env)
        run(name+'-build',['cmake','--build',build,'--parallel','2','--target',*targets],env)
        cases = ('reply_buffer|cycle_timing|1_stage_control|biped_stage_control' if name=='R5'
                 else 'free_online_segment|free_clock|free_entry')
        run(name,['ctest','--test-dir',build,'-R','^r5_('+cases+')$','--no-tests=error',
                  '--output-on-failure'],env)
        if '0 tests failed out of '+str(len(cases.split('|'))) not in Path(name+'.log').read_text():
            raise RuntimeError('incomplete '+name)
    for name in ('stick','free_control'):
        run('unit-'+name,['python3','-m','unittest','discover','-s','coordination/tests',
                          '-p','test_'+name+'.py'],env)
    run('monitor',['bash','sim.sh','monitor','test'],env)
    run('baseline',['bash','sim.sh','combined-free','check-baseline'],env)
    run('cycles',['bash','sim.sh','motor-only','check-cycles'],env)
    jobs = [(p,'wwdddd',0,profiles[p]) for p in compare.SINGLE]
    jobs.extend(('pair-v3',k,0,settings) for k in trial.STRAIGHT)
    for p,k,n,args in jobs:
        folder = workspace/(p+'-'+k+'-0-'+'-'.join(map(str,args)))
        if not folder.exists():
            folder.mkdir()
            probe.simulate(workspace/MODEL,folder,p,k,n,args)
        check = target/(p+'-'+k)
        check.mkdir()
        lines = probe.simulate(target/MODEL,check,p,k,n,args)
        expected = [line for line in (folder/'trial.log').read_text().splitlines()
                    if line.startswith(('@','DWELL '))]
        if lines!=expected:
            raise RuntimeError('fixed vs diagnostic mismatch '+p+' '+k)
        note('MATCH',p,k)
    run('matrix',['python3','-u','-c',MATRIX],env,timeout=2400)
    note(Path('matrix.log').read_text().splitlines()[-1])
    run('undo',['python3','-u','-c',UNDO],env)
    run('pty',['python3','-u','-c',PTY,'pinned','build/R5/r5ctl',XML],env,timeout=1200)
    if 'Ran 22 tests' not in Path('pty.log').read_text():
        raise RuntimeError('incomplete PTY regression')
    idle(report=True)
    verify(ROOT,hashes)
    verify(target,{**hashes,**after})
    status = dict(before=hashes,after=after,profiles=profiles,pair=settings)
    receipt = target/'batch-ok.json'
    receipt.write_text(json.dumps(status,sort_keys=True,indent=2)+'\n')
    note('B3_OFFLINE_OK',target,digest(receipt))


MATRIX = r'''
from concurrent.futures import ThreadPoolExecutor
from itertools import permutations,product
from pathlib import Path
from stick_model_test import run
jobs=[('v4-30-optimized',a*i+b*4,0) for a,b in permutations('wsad',2) for i in range(1,5)]
jobs+=[('v4-30-standard',k,0) for k in ('aadddd','wwdddd')]
jobs+= [('v4-15-'+s,'ws',0) for s in ('standard','optimized')]
jobs+= [('pair-v3',''.join(c),0) for c in product('wsad',repeat=3)]
jobs+= [('pair-v3',k,n) for k,n in product(('wsa','wss','wwws','sssw'),(200,790))]
def check(job):
    try:run(Path('build/R5_free/r5_stick_model'),*job)
    except Exception as e:
        print('FAIL',job,str(e),flush=True)
        return job
with ThreadPoolExecutor(2) as pool:
    bad=[e for e in pool.map(check,jobs) if e]
print('MATRIX',len(jobs)-len(bad),'/',len(jobs),bad)
raise SystemExit(bool(bad))
'''


UNDO = r'''
from pathlib import Path
from stick_checkpoint_test import compare
from concurrent.futures import ThreadPoolExecutor
plan=Path('build/R5_free/r5_stick_plan').resolve()
cases=[('v4-30-standard','wwdddd',{'wwd':'w'}),('v4-30-optimized','wwdddd',{'wwd':'w'}),
       ('pair-v3','wwwwssss',{'ww':'s','www':'d','wwwwss':'w'})]
# Two independent fixed exporters. Only the second sees discarded inputs.
with ThreadPoolExecutor(2) as pool:
    list(pool.map(compare,[(plan,plan,*c) for c in cases]))
'''


if __name__=='__main__':
    probe.PARAMETERS = NAMES
    workspace, hashes = probe.prepare(tune)
    note('REPORT',workspace/'summary.txt')
    with ThreadPoolExecutor(2) as pool:
        profiles,settings = select(pool)
    verify(ROOT,hashes)
    idle()
    if settings==DEFAULT and all(v==DEFAULT for v in profiles.values()):
        raise SystemExit('NO_CHANGE B2 retained')
    private_build(profiles,settings,hashes)
