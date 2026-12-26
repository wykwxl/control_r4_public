"""B3 model-only follow-up. No install, endpoint export, service or hardware I/O."""
import csv
import json
import math
from concurrent.futures import ThreadPoolExecutor

import stick_b3_probe as probe
from stick_b3_probe import replace


DEFAULT = (2.95, .10, 0., 0.)
SINGLE = ('v4-30-optimized', 'v4-30-standard')
FWD, REV = 'w'*8, 's'*8
LEFT, RIGHT = 'wwsad', 'wsdd'


def diagnostics(src):
    model = src/'stick_model.cpp'
    servo = src/'servo_sim.hpp'
    replace(model, '#define main r5_free_program_main', '''
#ifdef R5_STEP_EXPORT
#error "The B3 comparison is never an exporter"
#endif
#include <cstdlib>
#include <iomanip>
#include <string>
namespace compare_b3 {
inline double setting(const char* name, double fallback) {
    const auto* s=std::getenv(name);
    return s ? std::stod(s) : fallback;
}
const double period=setting("B3_PERIOD",2.95);
const double retract=setting("B3_RETRACT",.10);
const double yaw=setting("B3_YAW",0.);
const double carry=setting("B3_CARRY",0.);
}
#define main r5_free_program_main''')
    replace(model, 'sim(o,cfg,"")', 'sim(o,cfg,"angles.csv")')
    # CSV j is a flat 0..15 index. Each leg has only four local DOFs.
    # Validate the complete mapping against named model joints before logging.
    replace(servo, '      log.open(logPath);', '''
      std::array<bool,22> seen{};
      for(int j=0;j<16;++j){
        const int dof=logDof(j);
        const auto name=kLegs.at(j/4)+"_j"+std::to_string(j%4+1);
        const int id=world.robot.id(mjOBJ_JOINT,name);
        if(dof<0 || dof>=world.model->nv || seen.at(dof) ||
           world.model->jnt_dofadr[id]!=dof || world.model->dof_jntid[dof]!=id)
          throw std::runtime_error("diagnostic DOF mismatch "+name);
        seen.at(dof)=true;
      }
      log.open(logPath);''')
    replace(servo, '  int lastSwing = -1;', '''  int lastSwing = -1;
  int logDof(int j) const {
    return world.robot.leg.at(j/4).dof.at(j%4);
  }''')
    replace(servo, 'if(log.is_open()&&tick%10==0)log<<time',
            'if(log.is_open()&&tick%10==0 && j%4<2 && ref.load[j/4]<.999)'
            'log<<std::setprecision(12)<<time')
    replace(servo, 'applied_nm,gate_hold', 'applied_nm,gate_hold,sole_mm,foot_N,wire_nm,constraint_nm')
    replace(servo, r"<<torque<<','<<gate<<'\n';", r"""<<torque<<','<<gate
        <<','<<1000.*world.soleHeight(j/4)<<','<<world.robot.footContactForce(j/4)
        <<','<<servo.wireTorque[j]<<','<<world.data->qfrc_constraint[logDof(j)]<<'\n';""")


def instrument(src):
    diagnostics(src)
    main = src/'main.cpp'
    servo = src/'servo_sim.hpp'
    pair = src/'pair_v3.hpp'
    # Preserve B2's actual J5 interpolation and last FL clock. Vary only FR's
    # swing duration or lateral path in the wide forward-to-right transition.
    replace(main, '    const double period = forwardPairToRightTurn() && tele.step == 3 && legIndex == 0',
            '''    if(forwardPairToRightTurn() && tele.step==1 && legIndex==1)
      return {compare_b3::period, options.swingSaving(completedCycles, legIndex)};
    const double period = forwardPairToRightTurn() && tele.step == 3 && legIndex == 0''')
    replace(main, 'v0_r4::swing_lateral_retraction * height *',
            '''(forwardPairToRightTurn() && tele.step==1 && legIndex==1 ?
           compare_b3::retract : v0_r4::swing_lateral_retraction) * height *''')
    replace(servo, '      frontRightSamples = 0;', '''      frontRightSamples = 0;
      if(c.forwardPairToRightTurn() && c.tele.step==1)
        std::cout<<"B3_BLEND "<<c.swingClock().cycle<<" "<<compare_b3::retract<<std::endl;''')

    # Shift the heading of the even endpoint, leaving the odd endpoint alone.
    # Independently test carrying the advanced supporting diagonal into a
    # turn. New named poses preserve exact start/end equality on the next key.
    replace(pair, 'TurnR, ExitW, ExitS, Count', 'TurnR, ExitW, ExitS, CarryL, CarryR, Count')
    replace(pair, '    if(p< Home || p>=Count)', '''    if(p==CarryL || p==CarryR){
        auto next=plan(p==CarryL?TurnL:TurnR,key);
        next.from=p;
        return next;
    }
    if(compare_b3::carry!=0.){
        if(p==FrontA && key=='A')return {p,CarryL,key,false};
        if(p==FrontB && key=='D')return {p,CarryR,key,true};
    }
    if(p< Home || p>=Count)''')
    replace(pair, 'q[j]=-side*((pose==FrontA)==a?25.:-3.)*unit;',
            '''q[j]=-side*((pose==FrontA)==a?25.:-3.)*unit;
            if(pose==FrontB) q[j]+=compare_b3::yaw*unit;''')
    replace(pair, '''}else if(pose==TurnL||pose==TurnR){
            const bool left=pose==TurnL;''', '''}else if(pose==TurnL||pose==TurnR||pose==CarryL||pose==CarryR){
            const bool left=pose==TurnL||pose==CarryL;''')
    replace(pair, 'q[j+2]=(left?-.58:-.60)*q[j];', '''q[j+2]=(left?-.58:-.60)*q[j];
            if((pose==CarryL && a)||(pose==CarryR && !a)){
                const double shift=-side*25.*unit*compare_b3::carry;
                q[j]+=shift;
                q[j+2]-=.9*shift;
            }''')
    replace(pair, 'p==pairv3::TurnL||p==pairv3::TurnR;',
            'p==pairv3::TurnL||p==pairv3::TurnR||p==pairv3::CarryL||p==pairv3::CarryR;')
    replace(pair, '(!turn&&(m.from==TurnL||m.from==TurnR));',
            '(!turn&&(m.from==TurnL||m.from==TurnR||m.from==CarryL||m.from==CarryR));')


def detail(folder, rows, legs, result):
    result['legs'] = legs
    result['yaw_steps'] = [float(r[5]) for r in rows]
    result['xy_mm'] = [[float(v)*1000 for v in r[3:5]] for r in rows]
    result['end_ms'] = int(rows[-1][2])
    if legs[0] in ('A', 'B'):
        if result['turn_xy_mm'] and result['label'].split()[1].endswith(('w','s')):
            a, b = result['xy_mm'][-2:]
            h = math.radians(result['yaw_steps'][-2])
            dx, dy = b[0]-a[0], b[1]-a[1]
            result['exit_mm'] = [round(dx*math.cos(h)+dy*math.sin(h),1),
                                 round(dy*math.cos(h)-dx*math.sin(h),1)]
        return
    with (folder/'angles.csv').open() as f:
        data = [r for r in csv.DictReader(f) if r['joint'] in ('5','6')]
    for j in (5,6):
        axis = result['axes'][j]
        peak = next(r for r in data if int(r['joint'])==j and float(r['time'])==axis['time_s'])
        for name in ('dq_ref_deg_s','dq_deg_s','bias_nm','wire_nm','applied_nm',
                     'sole_mm','foot_N','constraint_nm'):
            axis[name] = float(peak[name])
    result['fr_clear_mm'] = max(float(r['sole_mm']) for r in data)


def solve(job):
    return probe.measure(job, default=DEFAULT, detail=detail)


def line(r):
    if r is None:
        return 'reject'
    if r['legs'][0] == 'FL':
        a, b = r['axes'][5], r['axes'][6]
        return ('J5 %.2f/%.2f J6 %.2f yaw %.2f sole %.0fmm %.2fNm %dms' %
                (a['peak'], a['rms'], b['peak'], r['yaw'], r['fr_clear_mm'],
                 r['torque_nm'], r['end_ms']))
    return ('yaw %.2f XY %.1f/%.1f low %d' % (r['yaw'], r['x_mm'], r['y_mm'], r['low_ms']) +
            (' steps '+str(r['turn_xy_mm']) if r['turn_xy_mm'] else
             ' peak %.2f' % max(map(abs,r['yaw_steps']))) +
            (' exit '+str(r['exit_mm']) if 'exit_mm' in r else '') +
            (' hold_N %.2f'%r['hold_min_N'] if r['hold_min_N'] is not None else ''))


def check():
    probe.PARAMETERS = ('B3_PERIOD','B3_RETRACT','B3_YAW','B3_CARRY')
    tmp, hashes = probe.prepare(instrument, extended=True)
    results = {}
    def group(title, jobs):
        missing = [j for j in jobs if j not in results]
        results.update(zip(missing, pool.map(solve, missing), strict=True))
        runs = [results[j] for j in jobs]
        print(title, ' | '.join(map(line, runs)), flush=True)
        return runs

    def single(period=2.95, retract=.1):
        return [(p,'wwdddd',0,(period,retract,0.,0.)) for p in SINGLE]

    def pair(keys, yaw=0., carry=0.):
        return [('pair-v3',k,790 if k=='wsa' else 0,(2.95,.1,yaw,carry)) for k in keys]

    with ThreadPoolExecutor(2) as pool:
        singles = group('FR base opt | std', single())
        for j in (5,6):
            if singles[0]:
                a = singles[0]['axes'][j]
                print('PEAK J%d ref/actual %.2f/%.2f deg speed %.2f/%.2f deg_s wire %.2f Nm'
                      ' constraint %.2f Nm foot %.1f N sole %.1f mm' %
                      (j,a['target_deg'],a['measured_deg'],a['dq_ref_deg_s'],a['dq_deg_s'],
                       a['wire_nm'],a['constraint_nm'],a['foot_N'],a['sole_mm']),flush=True)
        base = group('STRAIGHT base W8 | S8', pair([FWD, REV]))
        for r in base:
            if r:
                print('YAW',r['label'],[round(v,2) for v in r['yaw_steps']],flush=True)
        group('TURN base WWSAD | WSDD', pair([LEFT, RIGHT]))
        group('EXIT base WWSAW | WWSAA | WSDW | WSA+790',pair(['wwsaw','wwsaa','wsdw','wsa']))
        for period,retract in [(3.3,.10),(3.7,.10),(2.95,.04),(2.95,.16),(2.95,.22)]:
            group('FR %.2f %.2f'%(period,retract),single(period,retract))
        straight = {}
        for yaw in (-3.,3.,-6.,6.):
            runs = group('STRAIGHT %g'%yaw,pair([FWD,REV],yaw=yaw))
            if all(runs+base) and all(abs(x['yaw'])<abs(b['yaw']) and
                                      max(map(abs,x['yaw_steps']))<=max(map(abs,b['yaw_steps']))+.01
                                      for x,b in zip(runs,base)):
                straight[yaw] = sum(abs(x['yaw']) for x in runs)
        turns = {}
        for carry in (.4,.7,1.):
            runs = group('TURN %g'%carry,pair([LEFT, RIGHT],carry=carry))
            if all(runs):
                turns[carry] = max(sum(x['turn_xy_mm']) for x in runs)
        if turns:
            c = min(turns, key=turns.get)
            group('EXIT %g WWSAW | WWSAA | WSDW'%c,pair(['wwsaw','wwsaa','wsdw'],carry=c))
        if straight:
            y = min(straight, key=straight.get)
            c = min(turns, key=turns.get) if turns else 0.
            group('CROSS %g %g WWSAD | WSDD | WSA+790'%(y,c),pair([LEFT,RIGHT,'wsa'],y,c))
    probe.verify(probe.ROOT, hashes)
    probe.idle()
    (tmp/'summary.txt').write_text(''.join(p.read_text() for p in sorted(tmp.glob('*/summary.txt'))))
    (tmp/'results.json').write_text(json.dumps(
        [dict(job=k,result=v) for k,v in results.items()], indent=2, allow_nan=False))
    failed = [j for j,r in results.items() if r is None]
    reasons = [p.read_text().strip() for p in sorted(tmp.glob('*/summary.txt'))
               if p.read_text().startswith('REJECT')]
    for reason in reasons[:4]:
        print(reason[:180])
    if any(j[-1]==DEFAULT for j in failed):
        raise RuntimeError('B3 comparison missing baseline, see '+str(tmp))
    print('B3_COMPARE_DONE',len(results),'rejected',len(failed),'model only',tmp)


if __name__ == '__main__':
    check()
