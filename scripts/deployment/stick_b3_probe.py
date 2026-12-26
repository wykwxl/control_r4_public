"""TQ3588 B3. Compare model-only trials to the installed B2, never export steps."""
import csv
import json
import math
import os
import shutil
import subprocess as sp
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from zipfile import ZipFile

from stick_batch_check import ROOT, idle, run, verify


SRC = Path('embedded_sim/r5/free_planner')
BUILD = Path('build/R5_free')
MODEL = BUILD/'r5_stick_model'
AXES = (1, 2, 5, 6, 9, 10, 13, 14)
DEFAULT = (.40, 1.25, 0., 0.)
PARAMETERS = ('B3_START', 'B3_END', 'B3_TRIM', 'B3_SHIFT')


def replace(path, old, new):
    if path.resolve() != path or not path.is_relative_to(Path.cwd()/SRC/'src'):
        raise RuntimeError('unexpected path '+str(path))
    text = path.read_text()
    if text.count(old) != 1:
        raise RuntimeError('unexpected source '+old)
    path.write_text(text.replace(old, new))


def instrument(src):
    # Read the same 100 Hz samples as j5SwingPeak, with the applied gains.
    # Only the private model build has these diagnostics and tuning variables.
    servo = src/'servo_sim.hpp'
    replace(src/'stick_model.cpp', 'sim(o,cfg,"")', 'sim(o,cfg,"angles.csv")')
    replace(servo, 'if(log.is_open()&&tick%10==0)log<<time',
            'if(log.is_open()&&tick%10==0 && j%4<2 && ref.load[j/4]<.999)'
            'log<<std::setprecision(12)<<time')
    replace(servo, 'constexpr double start = .40, end = 1.25;', '''
    const bool probe=c.forwardPairToRightTurn();
    const double start=probe && std::getenv("B3_START")?std::stod(std::getenv("B3_START")):.40;
    const double end=probe && std::getenv("B3_END")?std::stod(std::getenv("B3_END")):1.25;
    if(probe && frontRightSamples==1) std::cout<<"B3_BLEND "<<start<<" "<<end<<std::endl;''')
    replace(src/'pair_v3.hpp', 'q[j]=-side*((pose==FrontA)==a?25.:-3.)*unit;',
            '''const double trim=std::getenv("B3_TRIM")?std::stod(std::getenv("B3_TRIM")):0.;
            q[j]=-side*((pose==FrontA)==a?25.+side*trim:-3.)*unit;''')
    # Separate experiment: shift only the stance diagonal during translation
    # to turn entry. Keep both endpoints, duration and lift windows intact.
    replace(src/'pair_v3.hpp', 'double delta=end[j]-start[j];', '''
            const double shift=std::getenv("B3_SHIFT")?std::stod(std::getenv("B3_SHIFT")):0.;
            if(shift!=0. && turn && (m.from==FrontA || m.from==FrontB) &&
               (l==0 || l==3)!=m.groupA) {
                const auto stance=ramp(t-.96-shift,1.43,true);
                const double delta=end[j]-start[j];
                r.q[j]=stance.q==1.?end[j]:start[j]+delta*stance.q;
                r.dq[j]=delta*stance.d;
                continue;
            }
            double delta=end[j]-start[j];''')
    replace(src/'stick_model.cpp', '#define main r5_free_program_main',
            '#include <cstdlib>\n#include <iomanip>\n#define main r5_free_program_main')


def sample(stats, joint, t, goal, actual, kp, kd, phase):
    if not all(math.isfinite(x) for x in (t, goal, actual, kp, kd)):
        raise ValueError('nonfinite joint sample')
    a = stats.setdefault(joint, dict(n=0, squared=0., peak=-1., kp_min=kp, kp_max=kp,
                                     kd_min=kd, kd_max=kd))
    e = abs(goal-actual)
    a['n'] += 1
    a['squared'] += e*e
    for k, v in [('kp', kp), ('kd', kd)]:
        a[k+'_min'] = min(a[k+'_min'], v)
        a[k+'_max'] = max(a[k+'_max'], v)
    if e > a['peak']:
        a.update(peak=e, time_s=t, target_deg=goal, measured_deg=actual,
                 phase=phase, kp=kp, kd=kd)


def finish(stats):
    for a in stats.values():
        a['rms'] = math.sqrt(a.pop('squared')/a['n'])
    return stats


def history(extended=False):
    # At most the last 64 MiB per file. Never pool sessions or startup gates.
    directory = ROOT/'logs/hardware/R5_2-1'
    if directory.resolve() != directory or not directory.is_dir():
        print('HISTORY no directory')
        return
    paths = sorted((p for p in directory.glob('run_*.csv') if not p.is_symlink() and p.is_file()),
                   key=lambda p: p.stat().st_mtime_ns, reverse=True)[:24 if extended else 6]
    report = []
    budget = 1024**3
    seen = moving = 0
    for path in paths:
        if budget <= 0:
            break
        seen += 1
        groups = {}
        with path.open('rb') as f:
            header = f.readline(8192).decode('ascii', 'replace').strip().split(',')
            offset = max(f.tell(), path.stat().st_size-(budget if extended else 64*1024**2))
            if offset > f.tell():
                f.seek(offset)
                f.readline()
            while budget > 0:
                line = f.readline(min(8192, budget))
                if not line:
                    break
                budget -= len(line)
                if b',STICK_MOVE,' not in line or not line.endswith(b'\n'):
                    continue
                moving += 1
                row = line.decode('ascii', 'replace').rstrip().split(',')
                if len(row) != len(header):
                    continue
                r = dict(zip(header, row))
                try:
                    j = int(r['joint'])
                    if (j not in AXES or r['state'] != 'STICK_MOVE' or int(r['stage_gate']) < 1
                            or r['runtime_fault_hold'] != '0' or r['channel_available'] != '1'
                            or r['feedback_fresh'] != '1' or float(r['planned_support']) >= .999):
                        continue
                    key = (int(r['stage_run']), int(r['stage_gate']))
                    sample(groups.setdefault(key, {}), j, float(r['t_s']),
                           math.degrees(float(r['q_ref_rad'])), math.degrees(float(r['model_q_rad'])),
                           float(r['kp']), float(r['kd']), r['phase'])
                except (KeyError, ValueError):
                    continue
        for (session, gate), stats in groups.items():
            if stats:
                report.append(dict(file=path.name, run=session, gate=gate, axes=finish(stats)))
    Path('history.json').write_text(json.dumps(report, indent=2, allow_nan=False))
    peaks = {j: max((r['axes'][j]['peak'] for r in report if j in r['axes']), default=None)
             for j in AXES}
    print('HISTORY files', seen, 'moving_rows', moving, 'sampled_gates', len(report), 'peak_deg',
          {j: round(x, 2) for j, x in peaks.items() if x is not None}, flush=True)


def simulate(binary, folder, profile, keys, wait, params):
    idle()
    env = dict(os.environ, **dict(zip(PARAMETERS, map(str, params), strict=True)))
    sep = '\nwait %d\n' % wait if wait else '\n'
    p = sp.run([binary, profile], input=sep.join(keys)+'\n', cwd=folder, env=env,
               text=True, stdout=sp.PIPE, stderr=sp.STDOUT, timeout=450)
    (folder/('base.log' if binary == ROOT/MODEL else 'trial.log')).write_text(p.stdout)
    if p.returncode:
        raise ValueError('exit %d '%p.returncode + p.stdout.strip().split('\n')[-1][:200])
    return [s for s in p.stdout.splitlines() if s.startswith(('@', 'DWELL ', 'B3_BLEND '))]


def measure(job, *, default=DEFAULT, detail=None, single_axes=AXES):
    profile, keys, wait, params = job
    pair = profile == 'pair-v3'
    folder = Path.cwd()/(profile+'-'+keys+'-'+str(wait)+'-'+'-'.join(map(str, params)))
    folder.mkdir()
    label = ' '.join((profile, keys, str(wait), str(params[2:] if pair else params[:2])))
    try:
        lines = simulate(Path.cwd()/MODEL, folder, *job)
        if params == default:
            base = simulate(ROOT/MODEL, folder, *job)
            if [s for s in lines if not s.startswith('B3_BLEND ')] != base:
                raise RuntimeError('B2 reference mismatch '+label)
        rows = [l.split() for l in lines if l.startswith('@landed ')]
        legs = [l.split()[1] for l in lines if l.startswith('@swing ')]
        holds = [l.split() for l in lines if l.startswith('DWELL ')]
        if (len(rows) != len(keys) or len(legs) != len(keys) or len(holds) != (len(keys)-1 if wait else 0)
                or any(len(h)!=4 or int(h[1])!=i or int(h[2])!=wait or not math.isfinite(float(h[3]))
                       for i,h in enumerate(holds, 1))
                or any(int(b[2])-int(a[2])<=10*wait for a,b in zip(rows, rows[1:]))):
            raise ValueError('incomplete sequence')
        if not pair and (legs != ['FL','RR','RR','FR','RL','FL'] or
                         not any(l.startswith('B3_BLEND ') for l in lines)):
            raise ValueError('unexpected swing or blend path')
        stats = {}
        with (folder/'angles.csv').open() as f:
            for r in csv.DictReader(f):
                sample(stats, int(r['joint']), float(r['time']), float(r['q_ref_deg']),
                       float(r['q_deg']), float(r['kp']), float(r['kd']), r['phase'])
        expected = set(single_axes)
        if pair:
            by_group = {'A': (1,2,13,14), 'B': (5,6,9,10)}
            expected = {j for leg in legs for j in by_group[leg]}
        if set(stats) != expected:
            raise ValueError('incomplete rotation/lift coverage')
        finish(stats)
        low = max(int(r[10]) for r in rows)
        if not pair and abs(stats[5]['peak']-max(float(r[11]) for r in rows)) > .002:
            raise ValueError('J5 sampling disagreement')
        x = y = yaw = 0.
        turns = []
        for i, (key, r) in enumerate(zip(keys, rows), 1):
            angles = [float(v) for v in r[9].split(',')]
            if (len(angles) != 16 or int(r[1]) != i or
                    not all(map(math.isfinite, angles+list(map(float, r[2:9]+r[10:])))) or
                    abs(math.degrees(max(map(abs, angles)))-float(r[8])) > .002 or
                    (i > 1 and abs(float(rows[i-2][8])-float(r[7])) > .002)):
                raise ValueError('invalid landing')
            nx, ny, h = map(float, r[3:6])
            if key in 'ad':
                turns.append(round(math.hypot(nx-x, ny-y)*1000, 2))
                if pair and math.remainder(h-yaw, 360)*(1 if key=='a' else -1) <= 0:
                    raise ValueError('wrong turn')
            elif pair:
                along = (nx-x)*math.cos(math.radians(yaw))+(ny-y)*math.sin(math.radians(yaw))
                if along*(1 if key=='w' else -1) <= 0:
                    raise ValueError('wrong translation')
            x, y, yaw = nx, ny, h
        if (pair and low > 3) or (not pair and abs(yaw+30) > 3):
            raise ValueError('low_ms=%d yaw=%g' % (low, yaw))
        result = dict(label=label, yaw=yaw, x_mm=x*1000, y_mm=y*1000, turn_xy_mm=turns,
                      low_ms=low, torque_nm=float(rows[-1][6]), axes=stats,
                      hold_min_N=min((float(h[3]) for h in holds), default=None))
        if detail:
            detail(folder, rows, legs, result)
        (folder/'metrics.json').write_text(json.dumps(result, indent=2, allow_nan=False))
        summary = ' '.join(('BASE' if params==default else 'TRY', label,
              'yaw %.2f xy %.1f %.1f Nm %.2f' % (yaw,x*1000,y*1000,result['torque_nm']),
              'low_ms '+str(low)+' turns '+str(turns)+(' hold_N '+str(result['hold_min_N']) if wait else '')
              if pair else 'J5 peak/rms %.2f/%.2f J6 %.2f at %.2fs %s Kp/Kd %g/%g' %
              (stats[5]['peak'],stats[5]['rms'],stats[6]['peak'],stats[5]['time_s'],
               stats[5]['phase'],stats[5]['kp'],stats[5]['kd'])))
        (folder/'summary.txt').write_text(summary+'\n')
        if not detail:
            print(summary, flush=True)
        return result
    except ValueError as exc:
        message = ' '.join(('FAIL' if params==default else 'REJECT', label, str(exc)))
        (folder/'summary.txt').write_text(message+'\n')
        if not detail or params==default:
            print(message, flush=True)
        return None


def prepare(instrument_model, *, extended=False):
    if sys.platform != 'linux' or os.geteuid() or sys.argv[1:] != ['check'] or ROOT.resolve()!=ROOT:
        raise SystemExit('仅限 TQ3588 离线 check')
    idle(report=True)
    with ZipFile(sys.argv[0]) as package:
        hashes = json.loads(package.read('baseline.json'))
    verify(ROOT, hashes)
    if (ROOT/MODEL).resolve()!=ROOT/MODEL or not (ROOT/MODEL).is_file():
        raise RuntimeError('B2 model unavailable')
    tmp = Path(tempfile.mkdtemp(prefix='stick-b3.', dir='/root'))
    print('CHECK_DIR', tmp, flush=True)
    os.chdir(tmp)
    for rel in ['controllers','trajectories','embedded_sim/r4/vendor','embedded_sim/r5/models',
                'embedded_sim/r5/R5_2-1']:
        (tmp/rel).parent.mkdir(parents=True, exist_ok=True)
        (tmp/rel).symlink_to(ROOT/rel, target_is_directory=True)
    shutil.copytree(ROOT/SRC, tmp/SRC, ignore=shutil.ignore_patterns('__pycache__','build'))
    instrument_model(tmp/SRC/'src')
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1')
    run('configure', ['cmake','-S',SRC,'-B',BUILD,'-DCMAKE_BUILD_TYPE=Release','-DBUILD_TESTING=OFF'],env)
    run('model', ['cmake','--build',BUILD,'--target','r5_stick_model','--parallel','2'],env)
    history(extended)
    return tmp, hashes


def check():
    tmp, hashes = prepare(instrument)
    singles = ['v4-30-standard','v4-30-optimized']
    straight = 'wwwwwwww'
    extra = [('ssssssss',0),('wwsad',0),('wsa',790)]
    with ThreadPoolExecutor(2) as pool:
        baseline = list(pool.map(measure, [(p,'wwdddd',0,DEFAULT) for p in singles]+
                                  [('pair-v3',k,w,DEFAULT) for k,w in [(straight,0)]+extra]))
        # Screen a small grid. Cross-check the most promising straight-line
        # setting in reverse and across turns. No automatic parameter selection.
        windows = [(.30,1.35),(.40,1.45),(.50,1.55),(.45,1.70)]
        jobs = [(p,'wwdddd',0,(a,b,0.,0.)) for a,b in windows for p in singles]
        trials = list(pool.map(measure, jobs))
        trims = [(.40,1.25,v,0.) for v in (-1.,-.5,.5,1.)]
        pairs = list(pool.map(measure, [('pair-v3',straight,0,t) for t in trims]))
        better = [(abs(r['yaw']),t) for r,t in zip(pairs,trims)
                  if r and baseline[2] and abs(r['yaw']) < abs(baseline[2]['yaw'])]
        if better:
            best = min(better)[1]
            trials.extend(pool.map(measure, [('pair-v3',k,w,best) for k,w in extra]))
        trials.extend(pool.map(measure, [('pair-v3',k,w,(.40,1.25,0.,shift))
                                         for shift in (-.10,.10) for k,w in extra[1:]]))
    verify(ROOT, hashes)
    idle()
    (tmp/'summary.txt').write_text(''.join(p.read_text() for p in sorted(tmp.glob('*/summary.txt'))))
    if None in baseline:
        raise RuntimeError('B3 baseline failed, see '+str(tmp))
    print('B3_PROBE_DONE baseline_matches',len(baseline),'rejected',
          (trials+pairs).count(None),'model only', tmp)


if __name__ == '__main__':
    check()
