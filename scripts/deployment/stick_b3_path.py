"""Private TQ3588 MuJoCo experiment. Never link this code to the step exporter."""
import csv
import json
import math
from concurrent.futures import ThreadPoolExecutor

import stick_b3_compare as compare
import stick_b3_probe as probe
from stick_b3_probe import replace

DEFAULT = (0., 0., 0., 0., 0., 0., 0.)

# Attribute the existing qfrc_constraint at the very same state used by the
# servo log. J times a unit velocity gives one column for dense and sparse J.
# Do not advance time, recompute contacts, or change the solver state.
TRACE = r'''
  void traceFR() {
    if(ref.swing!=1 || !log.is_open()) return;
    const auto* m=world.model.get();
    const auto* d=world.data.get();
    static std::ofstream out("fr.jsonl");
    if(!out) throw std::runtime_error("FR trace unavailable");
    for(int axis=0;axis<2;++axis) {
      const int dof=world.robot.leg[1].dof[axis];
      const double total=d->qfrc_constraint[dof];
      if(tick%10!=0 && std::abs(total)<1.e-7) continue;
      std::vector<mjtNum> v(m->nv,0.), col(d->nefc,0.);
      v[dof]=1.;
      if(d->nefc) mj_mulJacVec(m,d,col.data(),v.data());
      std::map<std::string,double> parts;
      double sum=0.;
      for(int row=0;row<d->nefc;++row) {
        const double torque=col[row]*d->efc_force[row];
        sum+=torque;
        if(std::abs(torque)<1.e-10) continue;
        const int kind=d->efc_type[row], id=d->efc_id[row];
        std::string source;
        if(kind==mjCNSTR_CONTACT_FRICTIONLESS || kind==mjCNSTR_CONTACT_PYRAMIDAL ||
           kind==mjCNSTR_CONTACT_ELLIPTIC) {
          if(id<0 || id>=d->ncon) throw std::runtime_error("unexpected contact id");
          auto name=[&](int g)->std::string {
            const char* n=g<0?nullptr:mj_id2name(m,mjOBJ_GEOM,g);
            return n?std::string(n):"geom"+std::to_string(g);
          };
          const auto& c=d->contact[id];
          source=name(c.geom1)+"+"+name(c.geom2);
        } else {
          source=(kind==mjCNSTR_LIMIT_JOINT?"joint-limit":"constraint-"+std::to_string(kind))+
            std::string("#")+std::to_string(id);
        }
        parts[source]+=torque;
      }
      if(!std::isfinite(sum) || !std::isfinite(total) || std::abs(sum-total)>1.e-6)
        throw std::runtime_error("constraint attribution mismatch");
      out<<std::setprecision(12)<<"["<<tick<<","<<axis+5<<","<<total<<",{";
      bool comma=false;
      for(const auto& p:parts){
        if(comma)out<<",";
        out<<std::quoted(p.first)<<":"<<p.second;
        comma=true;
      }
      out<<"}]\n";
    }
  }
'''

# Retain the exact diagonal at the endpoint, so an arbitrary next key
# (including a reverse turn) always starts at the previous held reference.
MOVES = '''
inline bool flipped(Pose p) {return p>=MirrorL && p<=MirrorS;}
inline Pose mirror(Pose p) {
    switch(p) {
        case Home:return Home;
        case FrontA:return FrontB;
        case FrontB:return FrontA;
        case TurnL:return MirrorL;
        case TurnR:return MirrorR;
        case ExitW:return MirrorW;
        case ExitS:return MirrorS;
        case MirrorL:return TurnL;
        case MirrorR:return TurnR;
        case MirrorW:return ExitW;
        case MirrorS:return ExitS;
        default:throw std::runtime_error("no mirror pose");
    }
}
inline Move plan(Pose p,char key){
    const Pose base=p==ReverseA?FrontA:p==ReverseB?FrontB:p;
    const bool reverse=flipped(base) || (compare_b3::flip &&
        ((base==FrontA && key=='A') || (base==FrontB && key=='D')));
    const auto move=ordinary(reverse?mirror(base):base,key);
    Pose to=reverse?mirror(move.to):move.to;
    if(key=='S' && (compare_b3::backTrim!=0. || compare_b3::backAngle!=0.)){
        if(to==FrontA)to=ReverseA;
        else if(to==FrontB)to=ReverseB;
    }
    return {p,to,key,reverse?!move.groupA:move.groupA};
}
inline Axes endpoint(Pose pose){
    const bool swapDiagonal=flipped(pose);
    if(swapDiagonal)pose=mirror(pose);
    const bool back=pose==ReverseA || pose==ReverseB;
    if(back)pose=pose==ReverseA?FrontA:FrontB;
'''


def instrument(src):
    compare.diagnostics(src)
    model = src/'stick_model.cpp'
    servo = src/'servo_sim.hpp'
    pair = src/'pair_v3.hpp'
    replace(model, '#include <iomanip>', '#include <map>\n#include <iomanip>')
    replace(model, 'const double period=setting("B3_PERIOD",2.95);', '''
const double arc=setting("FR_ARC",0.);
const double counter=setting("FR_COUNTER",0.);
const bool flip=setting("PAIR_FLIP",0.)!=0.;
const double foreTrim=setting("W_TRIM",0.), foreAngle=setting("W_ANGLE",0.);
const double backTrim=setting("S_TRIM",0.), backAngle=setting("S_ANGLE",0.);''')
    replace(servo, '  void physicsStep(std::size_t index) {',
            TRACE+'\n  void physicsStep(std::size_t index) {\n    traceFR();')
    # In addition to the B2 blend, try a smooth fore-aft detour on the unloaded
    # FR limb. Return to the original reference well before touchdown.
    replace(servo, '    // At the rejoin sample the previous position was still blended.', '''
    if(c.forwardPairToRightTurn() && c.tele.step==1) {
      if(frontRightSamples==1)std::cout<<"B3_BLEND FR"<<std::endl;
      const double bump=smooth((elapsed-.06)/.58)*(1.-smooth((elapsed-1.05)/.89));
      next.q[rotation]+=compare_b3::arc*kDeg*bump;
      if(compare_b3::counter!=0. && elapsed<=1.96) {
        next.q[rotation+2]+=compare_b3::counter*kDeg*bump;
        next.dq[rotation+2]=(next.q[rotation+2]-sample.q[rotation+2])/.01;
      }
    }
    // At the rejoin sample the previous position was still blended.''')
    replace(pair,'TurnR, ExitW, ExitS, Count',
            'TurnR, ExitW, ExitS, MirrorL, MirrorR, MirrorW, MirrorS, ReverseA, ReverseB, Count')
    replace(pair,'inline Move plan(Pose p,char key)', 'inline Move ordinary(Pose p,char key)')
    replace(pair,'inline Axes endpoint(Pose pose){', MOVES)
    replace(pair,'const bool a=l==0||l==3;', 'const bool a=(l==0||l==3)!=swapDiagonal;')
    replace(pair,'q[j]=-side*((pose==FrontA)==a?25.:-3.)*unit;', '''
            const double trim=back?compare_b3::backTrim:compare_b3::foreTrim;
            const double angle=back?compare_b3::backAngle:compare_b3::foreAngle;
            q[j]=-side*((pose==FrontA)==a?25.+side*trim:-3.)*unit;
            if(pose==FrontB)q[j]+=angle*unit;''')
    replace(pair,'const bool cross=m.from==ExitW', 'const bool cross=flipped(m.from)||m.from==ExitW')
    replace(pair,'const bool cross=p==pairv3::ExitW',
            'const bool cross=pairv3::flipped(m.from)||p==pairv3::ExitW')


def match_trace(trace, samples):
    """Require the exact 100 Hz grid on both axes, including zero torque."""
    ticks = {}
    for t,j,q,parts in trace:
        if t%10:
            continue
        if j not in (5,6) or (t,j) in ticks or not math.isfinite(q):
            raise RuntimeError(f'invalid trace J{j} t={t}ms')
        ticks[t,j] = (q,parts)
    seen = set()
    for r in samples:
        j = int(r['joint'])
        if j not in (5,6):
            continue
        t = round(float(r['time'])*1000)
        value = float(r['constraint_nm'])
        if (t,j) in seen or (t,j) not in ticks:
            raise RuntimeError(f'unmatched trace J{j} t={t}ms')
        seen.add((t,j))
        q = ticks[t,j][0]
        if not math.isfinite(value) or abs(q-value)>=1e-6:
            raise RuntimeError(f'constraint mismatch J{j} t={t}ms CSV={value} trace={q}')
    if seen != ticks.keys() or {j for t,j in seen}!={5,6}:
        raise RuntimeError(f'FR coverage mismatch CSV={len(seen)} trace={len(ticks)}')
    return ticks


def detail(folder, rows, legs, result):
    compare.detail(folder, rows, legs, result)
    if legs[0] in ('A','B'):
        return
    trace = [json.loads(l) for l in (folder/'fr.jsonl').read_text().splitlines()]
    with (folder/'angles.csv').open() as f:
        ticks = match_trace(trace, csv.DictReader(f))
    result['matched_samples'] = len(ticks)
    for j in (5, 6):
        a = result['axes'][j]
        ms = round(a['time_s']*1000)
        series = [(t,q,parts) for t,axis,q,parts in trace if axis==j]
        a['sources'] = ticks[ms,j][1]
        a['max_constraint'] = max(abs(q) for t,q,p in series)
        a['impulse'] = .001*sum(abs(q) for t,q,p in series)
        a['peak_by_source'] = {}
        for _,_,parts in series:
            for name,x in parts.items():
                a['peak_by_source'][name] = max(abs(x),a['peak_by_source'].get(name,0.))


def solve(job):
    result = probe.measure(job,default=DEFAULT,detail=detail)
    if result and job[0]=='pair-v3':
        for prefix, expected in (('wwsa','A'),('wsd','B')):
            if job[1].startswith(prefix):
                if not job[3][2]:
                    expected = 'B' if expected=='A' else 'A'
                if result['legs'][len(prefix)-1]!=expected:
                    raise RuntimeError('unexpected diagonal at turn entry')
    return result


def describe(r):
    if not r:
        return 'reject'
    if r['legs'][0] in ('A','B'):
        return ''.join(r['legs'])+' '+compare.line(r)
    a,b = r['axes'][5],r['axes'][6]
    return ('err %.2f/%.2f rms %.2f constraint %.2f/%.2f impulse %.3f sole %.0f yaw %.2f' %
            (a['peak'],b['peak'],a['rms'],a['max_constraint'],b['max_constraint'],
             a['impulse'],r['fr_clear_mm'],r['yaw']))


def brief(r):
    if not r:
        return 'reject'
    if r['legs'][0] == 'FL':
        a,b = r['axes'][5],r['axes'][6]
        return '%.2f/%.2f %.2f %.3f %.0f' % (
            a['peak'],b['peak'],a['rms'],a['impulse'],r['fr_clear_mm'])
    return ('%.2f %.1f/%.1f %d' % (r['yaw'],r['x_mm'],r['y_mm'],r['low_ms'])
            + (' '+str(r['turn_xy_mm']) if r['turn_xy_mm'] else '')
            + (' exit'+str(r['exit_mm']) if 'exit_mm' in r else '')
            + (' hold%.2f'%r['hold_min_N'] if r['hold_min_N'] is not None else ''))


def check():
    probe.PARAMETERS = ('FR_ARC','FR_COUNTER','PAIR_FLIP','W_TRIM','W_ANGLE','S_TRIM','S_ANGLE')
    tmp, hashes = probe.prepare(instrument)
    results = {}
    report = []

    def note(*items):
        report.append(' '.join(map(str,items)))
        with (tmp/'summary.txt').open('a') as f:
            print(report[-1],file=f)
        print(report[-1],flush=True)

    def group(label, jobs):
        missing = list(dict.fromkeys(job for job in jobs if job not in results))
        results.update(zip(missing, pool.map(solve,missing),strict=True))
        rows = [results[j] for j in jobs]
        with (tmp/'detail.txt').open('a') as f:
            print(label,' | '.join(map(describe,rows)),file=f)
        note(label,' | '.join(map(brief,rows)))
        return rows

    def fr(x=0.,y=0.):
        return [(p,'wwdddd',0,(x,y,*DEFAULT[2:])) for p in compare.SINGLE]

    def pair(keys,flip=0.,w=(0.,0.),s=(0.,0.)):
        return [('pair-v3',k,790 if k=='wsa' else 0,(0.,0.,flip,*w,*s)) for k in keys]

    with ThreadPoolExecutor(2) as pool:
        note('FR J5/J6_deg J5rms_deg J5_abs_constraint_Nms sole_peak_mm')
        singles = group('FR opt | std',fr())
        if not all(singles):
            raise RuntimeError('FR baseline failed, see '+str(tmp))
        note('DOF_OK 16 axes, matched J5+J6 samples',*[r['matched_samples'] for r in singles])
        for r in singles:
            if r:
                for j in (5,6):
                    a = r['axes'][j]
                    note('SOURCE',r['label'].split()[0],j,'peak_err_at_ms',round(1000*a['time_s']),
                          'constraint_Nm',round(a['constraint_nm'],4),
                          {k:round(v,3) for k,v in a['sources'].items() if abs(v)>.001},
                          'swing_max',{k:round(v,3) for k,v in a['peak_by_source'].items()
                                       if v>.01})
        for x,y in [(4.,0.),(8.,0.),(12.,0.),(4.,-4.),(8.,-8.),(12.,-12.),(0.,-8.)]:
            group('FR %g %g'%(x,y),fr(x,y))
        arcs = ['wwsad','wsdd','wwsaa','wsda','wwsaw','wsdw','wwsas','wsds']
        note('PAIR yaw_deg X/Y_mm low_ms [turn_mm] exit[forward,lateral]_mm')
        for k in arcs:
            group('ARC '+k+' base | mirror', pair([k])+pair([k],1.))
        straight = [compare.FWD,compare.REV]
        base = group('LINE W8 | S8', pair(straight))
        best = [(),()]
        for trim,angle in [(.5,3.),(1.,3.),(.5,5.),(1.,5.),(1.5,5.),(1.,6.)]:
            w,s = (-trim,angle),(trim,angle)
            runs = group('LINE %.1f %g'%(trim,angle),pair(straight,w=w,s=s))
            for i,(r,b) in enumerate(zip(runs,base)):
                if not r or not b:
                    continue
                # Only select a cross-check trial if both final and worst
                # heading improve, with no increase in absolute lateral drift.
                score = abs(r['yaw'])
                if (score < abs(b['yaw']) and abs(r['y_mm']) <= abs(b['y_mm'])
                        and max(map(abs,r['yaw_steps'])) <= max(map(abs,b['yaw_steps']))
                        and abs(r['x_mm']/b['x_mm']-1) < .05 and r['low_ms'] <= b['low_ms']
                        and (not best[i] or score < best[i][0])):
                    best[i] = (score, (w,s)[i])
        note('LINE cross-check only',best)
        w,s = (b[1] if b else (0.,0.) for b in best)
        for k in ['wwwwssss','sssswwww','wsa','wwsad','wsdd','wwsaw','wsdw']:
            group('CHECK '+k+' base | combined',pair([k])+pair([k],1.,w,s))
    probe.verify(probe.ROOT, hashes)
    probe.idle()
    (tmp/'results.json').write_text(json.dumps([dict(job=j,result=r) for j,r in results.items()],
                                                indent=2,allow_nan=False))
    failures = [j for j,r in results.items() if not r]
    for p in sorted(tmp.glob('*/summary.txt')):
        msg = p.read_text().strip()
        if msg.startswith('REJECT'):
            note(msg[:175])
    (tmp/'summary.txt').write_text('\n'.join(report)+'\n')
    print('REPORT',tmp/'summary.txt',flush=True)
    if any(j[-1]==DEFAULT for j in failures):
        raise RuntimeError('incomplete baseline '+str(tmp))
    print('B3_PATH_DONE',len(results),'rejected',len(failures),'model only',tmp)


if __name__=='__main__':
    check()
