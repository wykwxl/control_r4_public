"""TQ3588 only. Compare B3 candidates in a private model, without step export."""
import json
import math
from concurrent.futures import ThreadPoolExecutor
from itertools import product
from pathlib import Path

import stick_b3_compare as compare
import stick_b3_probe as probe
from stick_b3_path import TRACE, detail, brief
from stick_b3_probe import replace


BASE = (2.95, 0., 0., 0., 0., 0.)
FR = (5, 6, 7, 8)
STRAIGHT = (compare.FWD, compare.REV)

# Retain the B2 swing group on every edge. Distinguish W and S endpoints
# without inferring the previous direction from the newly requested key.
MOVES = '''
inline Move plan(Pose p,char key){
    const auto from=p==ReverseA?FrontA:p==ReverseB?FrontB:p;
    auto m=ordinary(from,key);
    m.from=p;
    if(key=='S' && (compare_b3::backTrim!=0. || compare_b3::backAngle!=0.)){
        if(m.to==FrontA)m.to=ReverseA;
        else if(m.to==FrontB)m.to=ReverseB;
    }
    return m;
}
inline Axes makeEndpoint(Pose pose){
    const bool back=pose==ReverseA || pose==ReverseB;
    if(back)pose=pose==ReverseA?FrontA:FrontB;
'''

TABLE = '''
inline const Axes& endpoint(Pose pose){
    static const auto table=[] {
        std::array<Axes,Count> q{};
        for(int i=0;i<Count;++i)q[i]=makeEndpoint(static_cast<Pose>(i));
        return q;
    }();
    return table.at(static_cast<std::size_t>(pose));
}
struct Curve{double q,d;};'''


def instrument(src):
    compare.diagnostics(src)
    model, main = src/'stick_model.cpp', src/'main.cpp'
    servo, pair = src/'servo_sim.hpp', src/'pair_v3.hpp'
    replace(model, '#include <iomanip>', '#include <map>\n#include <iomanip>')
    replace(model, 'const double carry=setting("B3_CARRY",0.);', '''
const double counter=setting("FR_COUNTER",0.);
const double foreTrim=setting("W_TRIM",0.), foreAngle=setting("W_ANGLE",0.);
const double backTrim=setting("S_TRIM",0.), backAngle=setting("S_ANGLE",0.);''')
    replace(servo, '  void physicsStep(std::size_t index) {',
            TRACE+'\n  void physicsStep(std::size_t index) {\n    traceFR();')
    replace(servo, 'j%4<2 && ref.load[j/4]<.999',
            '(j%4<2 || (ref.swing==1 && j/4==1)) && ref.load[j/4]<.999')
    replace(main, '    const double period = forwardPairToRightTurn() && tele.step == 3 && legIndex == 0',
            '''    if(forwardPairToRightTurn() && tele.step==1 && legIndex==1)
      return {compare_b3::period, options.swingSaving(completedCycles, legIndex)};
    const double period = forwardPairToRightTurn() && tele.step == 3 && legIndex == 0''')
    replace(servo, '    // At the rejoin sample the previous position was still blended.', '''
    if(c.forwardPairToRightTurn() && c.tele.step==1) {
      if(frontRightSamples==1)std::cout<<"B3_BLEND FR"<<std::endl;
      if(compare_b3::counter!=0. && elapsed<=1.96) {
        const double bump=smooth((elapsed-.06)/.58)*(1.-smooth((elapsed-1.05)/.89));
        next.q[rotation+2]+=compare_b3::counter*kDeg*bump;
        next.dq[rotation+2]=(next.q[rotation+2]-sample.q[rotation+2])/.01;
      }
    }
    // At the rejoin sample the previous position was still blended.''')
    replace(pair, 'TurnR, ExitW, ExitS, Count', 'TurnR, ExitW, ExitS, ReverseA, ReverseB, Count')
    replace(pair, 'inline Move plan(Pose p,char key)', 'inline Move ordinary(Pose p,char key)')
    replace(pair, 'inline Axes endpoint(Pose pose){', MOVES)
    replace(pair, 'q[j]=-side*((pose==FrontA)==a?25.:-3.)*unit;', '''
            const double trim=back?compare_b3::backTrim:compare_b3::foreTrim;
            const double angle=back?compare_b3::backAngle:compare_b3::foreAngle;
            q[j]=(-side*((pose==FrontA)==a?25.+side*trim:-3.)+(pose==FrontB?angle:0.))*unit;''')
    replace(pair, 'struct Curve{double q,d;};', TABLE)
    replace(pair, 'const auto start=endpoint(m.from),end=endpoint(m.to);',
            'const auto& start=endpoint(m.from); const auto& end=endpoint(m.to);')
    replace(pair, 'r.q[j]=travel.q==1.?end[j]:start[j]+delta*travel.q;',
            'r.q[j]=travel.q==0.?start[j]:travel.q==1.?end[j]:start[j]+delta*travel.q;')
    # Preserve the exact endpoint, speed and support predicates.
    replace(pair, 'throw std::runtime_error("pair endpoint");', '''
                {
                    std::ostringstream why;
                    why<<"pair endpoint pose="<<p<<" key="<<m.key<<std::setprecision(17);
                    for(int i:{0,348,349})for(int j=0;j<16;++j){
                        const auto& v=b.rows[i];
                        const double want=(i?last:first)[j];
                        if(v.q[j]!=want || std::abs(v.dq[j])>1e-10)
                            why<<" row="<<i<<" J"<<j+1<<" "<<v.q[j]<<"/"<<want<<" dq="<<v.dq[j];
                    }
                    throw std::runtime_error(why.str());
                }''')


def solve(job):
    r = probe.measure(job, default=BASE, detail=detail, single_axes=(*probe.AXES,7,8))
    if r and job[0]!='pair-v3' and len({r['axes'][j]['n'] for j in FR})!=1:
        raise RuntimeError('incomplete FR sample grid')
    return r


def single_line(r):
    if not r:
        return 'reject'
    a = r['axes']
    return ('/'.join('%.2f'%a[j]['peak'] for j in FR) +
            ' rms5 %.2f Nm %.2f sole %.0f yaw %.2f ms %d' %
            (a[5]['rms'],r['torque_nm'],r['fr_clear_mm'],r['yaw'],r['end_ms']))


def single_score(r, b):
    if not r:
        return None
    a, ref = r['axes'], b['axes']
    if (any(a[j]['peak']>ref[j]['peak'] for j in FR) or a[5]['rms']>=ref[5]['rms']
            or r['torque_nm']>b['torque_nm'] or r['fr_clear_mm']<b['fr_clear_mm']
            or abs(r['yaw']+30)>1.):
        return None
    return sum(a[j]['peak']/ref[j]['peak'] for j in (5,6))+a[5]['rms']/ref[5]['rms']


def straight_score(r, b):
    if (r and r['legs']==b['legs'] and abs(r['yaw'])<abs(b['yaw'])
            and max(map(abs,r['yaw_steps']))<=max(map(abs,b['yaw_steps']))
            and abs(r['y_mm'])<=abs(b['y_mm']) and abs(r['x_mm']/b['x_mm']-1)<.05
            and r['low_ms']<=b['low_ms']):
        return abs(r['yaw'])
    return None


def turn_exit(job):
    """Check a new direction immediately after the modified FR swing."""
    profile,keys,_,_ = job
    folder = Path.cwd()/('exit-'+profile+'-'+keys)
    folder.mkdir()
    try:
        lines = probe.simulate(Path.cwd()/probe.MODEL, folder, *job)
        legs = [l.split()[1] for l in lines if l.startswith('@swing ')]
        rows = [l.split() for l in lines if l.startswith('@landed ')]
        if (len(rows)!=len(keys) or len(legs)!=len(keys) or legs[:4]!=['FL','RR','RR','FR']
                or lines.count('B3_BLEND FR')!=1):
            raise ValueError('missing transition')
        previous = 0.
        for i,row in enumerate(rows,1):
            q = list(map(float,row[9].split(',')))
            fields = list(map(float,row[2:9]+row[10:]))
            if (int(row[1])!=i or len(q)!=16 or not all(map(math.isfinite,q+fields))
                    or abs(math.degrees(max(map(abs,q)))-float(row[8]))>.002
                    or (i>1 and abs(float(row[7])-previous)>.002)):
                raise ValueError('invalid landing')
            previous = float(row[8])
        yaw = float(rows[-1][5])
        target = (keys.count('a')-keys.count('d'))*7.5
        if abs(math.remainder(yaw-target,360))>3:
            raise ValueError('exit yaw '+str(yaw))
        return None
    except ValueError as exc:
        return (profile,keys,str(exc))


def check():
    probe.PARAMETERS = ('B3_PERIOD','FR_COUNTER','W_TRIM','W_ANGLE','S_TRIM','S_ANGLE')
    tmp, hashes = probe.prepare(instrument)
    results = {}

    def note(*items):
        with (tmp/'summary.txt').open('a') as f:
            print(*items,file=f)
        print(*items,flush=True)

    def batch(jobs):
        new = list(dict.fromkeys(j for j in jobs if j not in results))
        results.update(zip(new, pool.map(solve,new),strict=True))
        if any(j[3]==BASE and not results[j] for j in jobs):
            raise RuntimeError('incomplete B2 comparison '+str(tmp))
        return [results[j] for j in jobs]

    def pair(k, settings=BASE, wait=0):
        return 'pair-v3', k, wait, settings

    def single(period, offset):
        rows = batch([(p,'wwdddd',0,(period,offset,*BASE[2:])) for p in compare.SINGLE])
        note('FR',period,offset,' | '.join(map(single_line,rows)))
        return rows

    with ThreadPoolExecutor(2) as pool:
        note('FR J5/J6/J7/J8 peak_deg opt | std')
        original = single(*BASE[:2])
        singles = []
        for period,offset in product((3.3,3.7),(0.,-4.,-6.,-8.)):
            rows = single(period,offset)
            scores = [single_score(r,b) for r,b in zip(rows,original)]
            if None not in scores:
                singles.append((max(scores),period,offset))
        singles.sort()
        note('FR_SHORTLIST', [s[1:] for s in singles])
        exit_failures = []
        if singles:
            _,period,offset = singles[0]
            winner = (period,offset,*BASE[2:])
            jobs = [(p,'wwdd'+k,0,winner) for p in compare.SINGLE for k in 'wsa']
            exit_failures = [e for e in pool.map(turn_exit,jobs) if e]
            note('FR_EXIT',period,offset,len(jobs)-len(exit_failures),'/',len(jobs),exit_failures)

        line = batch([pair(k) for k in STRAIGHT])
        note('LINE W8 | S8 base',' | '.join(map(brief,line)))
        best = [[],[]]
        for trim,angle in ((1.,3.),(.5,5.),(1.5,5.),(1.,5.),(.5,4.),(.5,6.),(0.,3.)):
            settings = (*BASE[:2],-trim,angle,trim,angle)
            runs = batch([pair(k,settings) for k in STRAIGHT])
            note('LINE',trim,angle,' | '.join(map(brief,runs)))
            for i,(r,b) in enumerate(zip(runs,line)):
                score = straight_score(r,b)
                if score is not None:
                    best[i].append((score, settings[2+2*i:4+2*i]))
        w,s = (min(options)[1] if options else (0.,0.) for options in best)
        settings = (*BASE[:2],*w,*s)
        note('PAIR_TRIAL W/S',w,s)
        checks = [(k,0) for k in (*STRAIGHT,'wwwwssss','sssswwww','wwsad','wsdd',
                                  'wwsaw','wsdw','wwsas','wsds','wwsaa','wsda')]
        checks += [(k,n) for k in ('wss','wsa') for n in (200,790)]
        bad = []
        drift = []
        if settings!=BASE:
            for k,n in checks:
                b,r = batch([pair(k,BASE,n),pair(k,settings,n)])
                note('CHECK',k,n,brief(b),'|',brief(r))
                if (not r or r['legs']!=b['legs'] or (n and r['hold_min_N']<=.1)
                        or (k in STRAIGHT and best[STRAIGHT.index(k)] and straight_score(r,b) is None)):
                    bad.append((k,n))
                if r and b['turn_xy_mm']:
                    if (max(r['turn_xy_mm'])>max(b['turn_xy_mm'])
                            or sum(r['turn_xy_mm'])>sum(b['turn_xy_mm'])
                            or ('exit_mm' in b and abs(r['exit_mm'][1])>abs(b['exit_mm'][1]))):
                        drift.append((k,n))
            if not bad:
                keys = list(map(''.join, product('wsad',repeat=3)))
                matrix = batch([pair(k,settings) for k in keys])
                bad.extend((k,0) for k,r in zip(keys,matrix) if not r)
                note('MATRIX',len(keys)-len(bad),'/',len(keys))
        note('PAIR_REVIEW','tested' if settings!=BASE else 'no candidate',
             'failed',bad,'increased drift',drift)
    probe.verify(probe.ROOT, hashes)
    probe.idle()
    (tmp/'results.json').write_text(json.dumps([dict(job=j,result=r) for j,r in results.items()],
                                               indent=2,allow_nan=False))
    failures = [j for j,r in results.items() if not r]
    for p in sorted(tmp.glob('*/summary.txt')):
        msg = p.read_text().strip()
        if msg.startswith('REJECT'):
            note(msg[:210])
    note('REPORT',tmp/'summary.txt')
    note('B3_CANDIDATE_DONE','comparisons',len(results),'rejected',len(failures),
         'exit_failures',len(exit_failures),'matrix_or_check_failures',len(bad),'model only',tmp)
    if bad or exit_failures:
        raise SystemExit(1)


if __name__=='__main__':
    check()
