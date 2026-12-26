# 功能与用途：以已校验的60°/25°双足端点生成独立G2时序缓存。
import csv
import hashlib
import json
import math
from pathlib import Path
import tempfile

from . import staged_adapter as legacy

TIMING = 'g2'
REVISION = 3
HOME = legacy.HOME
HALF = 450
ADVANCE, LIFT, LOWER, ADVANCE_END, CONTACT = 150, 200, 250, 300, 430
# FL, FR, RL, RR: peak and hold in degrees, then start, peak and hold frame.
# Keep these knots in sync with the native G2 reference validation.
J4_PROFILE = (
    (-6.5, -3.6, 236, 301, 331),
    (8., 4., 234, 298, 329),
    (-7.5, -4., 236, 299, 330),
    (3., 1.5, 236, 300, 330),
)


def angles(lift, swing, timing):
    if timing is None:
        return legacy.reference_angles(lift, swing)
    lift, swing = legacy.reference_angles(60 if lift is None else lift, 25 if swing is None else swing)
    legacy.require(timing == TIMING and (lift, swing) == (60, 25),
                   'G2仅支持J2 60°、J1 25°')
    return 60, 25


def phase_at(index):
    if index < HOME:
        return 'R5_BIPED_HOME_REFERENCE'
    half, local = divmod(index-HOME, HALF)
    group = 'B' if half % 2 else 'A'
    phase = ('LIFT' if local < ADVANCE else 'LIFT_ADVANCE' if local < LIFT else
             'PEAK_HOLD_ADVANCE' if local < LOWER else 'LOWER_ADVANCE' if local < ADVANCE_END else
             'LOWER' if local < CONTACT else 'CONTACT_HOLD')
    return f'R5_BIPED_G2_{group}_{phase}'


def _progress(sample, first, last, shape=0):
    # Match the frozen CoordinatedCurve polynomial and its analytic derivative.
    if sample <= first:
        return 0., 0.
    if sample >= last:
        return 1., 0.
    u = (sample-first)/(last-first)
    w = 1-u
    return (u**3*(10+u*(-15+6*u))+shape*u**3*w**3,
            u*u*w*w*(30+3*shape*(1-2*u))/((last-first)*.01))


def _j4_reference(half, sample, leg):
    peak_deg, hold_deg, first_frame, peak_frame, hold_frame = J4_PROFILE[leg]
    first_half = int(leg in (1, 2))
    hold = math.radians(hold_deg)
    previous = hold if half > first_half else 0.
    if half % 2 != first_half or sample < first_frame:
        return previous, 0.
    if sample >= hold_frame:
        return hold, 0.

    peak = math.radians(peak_deg)
    if sample < peak_frame:
        start, target = previous, peak
        first, last = first_frame, peak_frame
    else:
        start, target = peak, hold
        first, last = peak_frame, hold_frame
    progress, speed = _progress(sample, first, last)
    delta = target-start
    return start+delta*progress, delta*speed


def _write(path, base, cycles):
    with base.open(encoding='utf-8', newline='') as stream:
        stamp = stream.readline().strip()
        reader = csv.reader(stream)
        legacy.require(next(reader) == legacy.HEADER, 'G2源缓存列身份不符')
        ends = [tuple(map(float, row[3:19])) for i, row in enumerate(reader)
                if i >= HOME and (i+1-HOME) % legacy.HALF == 0]
    legacy.require(len(ends) == 2*cycles, 'G2源缓存缺少A/B组末端')
    zero = (0.,)*16
    start = zero
    with path.open('w', encoding='utf-8', newline='') as stream:
        stream.write(stamp+'\n')
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(legacy.HEADER)

        def append(index, q, dq, support):
            legacy.require(all(math.isfinite(x) and abs(x) <= math.radians(100)+1e-7 for x in dq),
                           'G2参考速度超出100°/s')
            writer.writerow((f'{index/100:.2f}', phase_at(index), -1, *q, *dq, *zero, *support))

        for index in range(HOME):
            append(index, zero, zero, (1,)*4)
        for half, end in enumerate(ends):
            active = legacy.GROUPS['B' if half % 2 else 'A']['legs']
            apex = tuple(math.radians(60 if leg % 2 == 0 else -60) if leg in active else 0.
                         for leg in range(4))
            delta = tuple(b-a for a, b in zip(start, end))
            for sample in range(HALF):
                turn, turn_speed = _progress(sample, ADVANCE, ADVANCE_END, shape=1)
                bend, bend_speed = _progress(sample, 0, LIFT)
                if sample >= LOWER:
                    fall, fall_speed = _progress(sample, LOWER, CONTACT)
                    bend, bend_speed = 1-fall, -fall_speed
                q = list(end if sample >= ADVANCE_END else (a+d*turn for a, d in zip(start, delta)))
                dq = [d*turn_speed for d in delta]
                for leg, lift in enumerate(apex):
                    q[4*leg+1], dq[4*leg+1] = lift*bend, lift*bend_speed
                    q[4*leg+3], dq[4*leg+3] = _j4_reference(half, sample, leg)
                support = tuple(int(sample >= CONTACT or leg not in active) for leg in range(4))
                append(HOME+half*HALF+sample, q, dq, support)
            start = end


def _boundaries(cycles):
    count = 2*cycles
    return [dict(after_index=HOME+HALF*i-1, next_source_index=HOME+HALF*i,
                 time_s=(HOME+HALF*i-1)/100,
                 kind='complete' if i == count else 'ready_for_group' if i == 0 else 'landed_before_group',
                 group='' if i == 0 else ('B' if i % 2 == 0 else 'A'),
                 next_group='' if i == count else ('B' if i % 2 else 'A'),
                 completed_groups=i, resume_step_deg=0., resume_speed_deg_s=0.)
            for i in range(count+1)]


def prepared(cycles=2, *, generate=False, lift_deg=None, swing_deg=None, timing=None):
    lift, swing = angles(lift_deg, swing_deg, timing)
    if timing is None:
        return legacy.prepared(cycles, generate=generate, lift_deg=lift, swing_deg=swing)
    base = legacy.prepared(cycles, generate=False, lift_deg=lift, swing_deg=swing)
    rows = HOME+2*HALF*cycles
    identity = dict(profile=legacy.PROFILE, timing=TIMING, cycles=cycles,
                    j2_lift_deg=lift, j1_swing_deg=swing, stage_revision=REVISION, sample_hz=100,
                    model_sha256=legacy.MODEL_SHA, generator_sha256=legacy.sha(Path(__file__)),
                    source_csv_sha256=legacy.sha(base), half_frames=HALF, rows=rows,
                    boundaries=_boundaries(cycles), source_period_s=9, duration_s=(rows-1)/100,
                    hardware_validated=False)
    key = hashlib.sha256(json.dumps(identity, sort_keys=True).encode()).hexdigest()[:20]
    path = base.parent/f'forward_g2_cycles_{cycles}_{key}.csv'
    manifest = path.with_suffix('.csv.manifest.json')
    try:
        saved = json.loads(manifest.read_text(encoding='utf-8'))
        if saved == dict(identity, csv_sha256=legacy.sha(path)):
            return path
    except (OSError, ValueError):
        pass
    legacy.require(generate, f'G2分段缓存未准备或过期；先执行 bash sim.sh R5 hw biped prepare --cycles {cycles} --timing g2')
    with tempfile.TemporaryDirectory(prefix='prepare_g2_', dir=base.parent) as folder:
        csv_output = Path(folder)/'stages.csv'
        metadata = Path(folder)/'manifest.json'
        _write(csv_output, base, cycles)
        legacy.require(legacy.sha(base) == identity['source_csv_sha256'], 'G2源缓存生成期间发生变化')
        metadata.write_text(json.dumps(dict(identity, csv_sha256=legacy.sha(csv_output)), indent=2)+'\n', encoding='utf-8')
        csv_output.replace(path)
        metadata.replace(manifest)
    return path
