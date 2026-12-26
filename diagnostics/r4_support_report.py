# 功能与用途：离线统计已保存电机CSV中的跟踪误差、支撑补偿和力矩余量，不发送电机命令。
"""Read saved R4 telemetry; report evidence, never import the hardware client."""
import argparse
from collections import Counter, deque
import csv
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
DEG = 180. / math.pi
LEGS = ('FL', 'FR', 'RL', 'RR')


class Moments:
    def __init__(self):
        self.n = 0
        self.total = self.square = self.peak = 0.

    def add(self, value):
        self.n += 1
        self.total += value
        self.square += value * value
        self.peak = max(self.peak, abs(value))

    def result(self):
        return dict(samples=self.n, mean_deg=self.total/self.n if self.n else None,
                    rms_deg=math.sqrt(self.square/self.n) if self.n else None,
                    peak_deg=self.peak if self.n else None)


class Joint:
    def __init__(self, number):
        self.number = number
        self.all = Moments()
        self.stable = Moments()
        self.transfer = Moments()
        self.integral_states = Counter()
        self.last_t = self.last_load = None
        self.last_transfer = -math.inf
        self.full_since = None
        self.persistent = 0.
        self.longest_persistent = 0.
        self.last_error_sign = 0
        self.osc_sign = 0
        self.crossings = deque()
        self.max_crossings = 0
        self.low_margin_samples = 0
        self.min_margin = math.inf
        self.max_bias = 0.
        self.quiet_samples = 0
        self.gaps = 0
        self.ref_min = math.inf
        self.ref_max = -math.inf
        self.max_speed = self.max_ref_speed = 0.

    def add(self, row):
        t, q, ref, velocity, ref_velocity, load, predicted, measured, bias = (
            float(row[key]) for key in ('t_s', 'model_q_rad', 'q_ref_rad', 'model_dq_rad_s',
                                      'dq_ref_rad_s', 'planned_support', 'predicted_nm', 'feedback_nm', 'tau_load_nm'))
        if not all(math.isfinite(x) for x in (t, q, ref, velocity, ref_velocity, load, predicted, measured, bias)):
            raise ValueError('non-finite telemetry')
        budget = float(row['budget_nm']) if row.get('budget_nm') else None
        if budget is not None and (not math.isfinite(budget) or budget <= 0):
            raise ValueError('invalid recorded torque budget')
        if self.last_t is not None and t <= self.last_t:
            raise ValueError('non-increasing joint timestamps')
        elapsed = t-self.last_t if self.last_t is not None else .01
        dt = min(elapsed, .03)
        if elapsed > .03:
            self.gaps += 1
            self.persistent = 0.
            self.crossings.clear()
            self.osc_sign = 0
        error = (ref-q)*DEG
        self.all.add(error)
        self.ref_min = min(self.ref_min, ref*DEG)
        self.ref_max = max(self.ref_max, ref*DEG)
        self.max_speed = max(self.max_speed, abs(velocity*DEG))
        self.max_ref_speed = max(self.max_ref_speed, abs(ref_velocity*DEG))
        if self.last_load is not None and abs(load-self.last_load) > .001:
            self.last_transfer = t
        if load >= .999:
            if self.full_since is None:
                self.full_since = t
        else:
            self.full_since = None
        transfer = t-self.last_transfer <= 1.
        support = load >= .999 and self.full_since is not None and t-self.full_since >= .3
        quiet = support and abs(ref_velocity*DEG) <= 1.
        if transfer:
            self.transfer.add(error)
        if quiet and not transfer:
            self.stable.add(error)
            sign = 1 if error > .25 else -1 if error < -.25 else 0
            self.persistent = self.persistent+dt if sign and sign == self.last_error_sign else dt if sign else 0.
            self.longest_persistent = max(self.longest_persistent, self.persistent)
            self.last_error_sign = sign
        else:
            self.persistent = 0.
            self.last_error_sign = 0
        if quiet:
            self.quiet_samples += 1
            # Hysteresis avoids counting small encoder noise as oscillation.
            oscillation_sign = 1 if error > .15 else -1 if error < -.15 else 0
            if oscillation_sign:
                if self.osc_sign and self.osc_sign != oscillation_sign:
                    self.crossings.append(t)
                self.osc_sign = oscillation_sign
            while self.crossings and self.crossings[0] < t-2.:
                self.crossings.popleft()
            self.max_crossings = max(self.max_crossings, len(self.crossings))
        else:
            self.osc_sign = 0
            self.crossings.clear()
        state = row.get('integral_state')
        if state:
            self.integral_states[state] += 1
        if budget is not None:
            margin = budget-max(abs(predicted), abs(measured))
            self.min_margin = min(self.min_margin, margin)
            if margin < .15*budget:
                self.low_margin_samples += 1
        self.max_bias = max(self.max_bias, abs(bias))
        self.last_t, self.last_load = t, load

    def result(self):
        stable, transfer = self.stable.result(), self.transfer.result()
        candidates = []
        if self.longest_persistent >= .5:
            candidates.append('persistent_joint_error')
        if (transfer['samples'] and transfer['peak_deg'] > max(.5, 1.5*(stable['rms_deg'] or 0.))):
            candidates.append('support_transition_error')
        if self.max_crossings >= 6:
            candidates.append('oscillatory_error')
        if self.low_margin_samples:
            candidates.append('low_torque_headroom')
        return dict(joint=self.number, leg=LEGS[(self.number-1)//4], local_joint=(self.number-1)%4+1,
                    all=self.all.result(), quiet_stable_support=stable, support_transition=transfer,
                    persistent_error_longest_s=self.longest_persistent,
                    max_hysteretic_zero_crossings_in_2s=self.max_crossings,
                    min_torque_margin_nm=self.min_margin if math.isfinite(self.min_margin) else None,
                    low_margin_samples=self.low_margin_samples, max_abs_load_bias_nm=self.max_bias,
                    integral_states=dict(self.integral_states), control_gaps_over_30ms=self.gaps,
                    quiet_support_samples=self.quiet_samples,
                    reference_span_deg=self.ref_max-self.ref_min if self.all.n else None,
                    max_abs_speed_deg_s=self.max_speed,max_abs_reference_speed_deg_s=self.max_ref_speed,
                    candidates=candidates)


def analyze(path, start=None, end=None, observed_motion=False):
    joints = [Joint(i+1) for i in range(16)]
    gates = []
    active_gate = None
    active_key = None
    states = Counter()
    first = last = None
    skipped = rows = 0
    required = {'t_s', 'joint', 'model_q_rad', 'q_ref_rad', 'model_dq_rad_s', 'dq_ref_rad_s',
                'planned_support', 'predicted_nm', 'feedback_nm', 'tau_load_nm', 'state', 'phase'}
    with path.open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.DictReader(stream)
        if not required.issubset(reader.fieldnames or ()):
            raise ValueError('文件不是R4硬件反馈日志；请使用logs/hardware下的run_*.csv')
        for row in reader:
            try:
                t = float(row['t_s'])
                if not math.isfinite(t):
                    raise ValueError('invalid time')
                if start is not None and t < start or end is not None and t > end:
                    continue
                index = int(row['joint'])-1
                if not 0 <= index < 16:
                    raise ValueError('invalid joint')
                joints[index].add(row)
            except (TypeError, ValueError, KeyError):
                skipped += 1
                continue
            first = t if first is None else min(first, t)
            last = t if last is None else max(last, t)
            rows += 1
            states[row['state']] += 1
            # One entry per physical control cycle, not sixteen copies.
            if index == 0 and row.get('support_gate') == '1':
                key = (row.get('gait'), row.get('support_gate_count'), row.get('source_index'), row.get('gate_kind'))
                if active_gate is None or active_key != key:
                    active_key = key
                    active_gate = dict(kind=row.get('gate_kind'), gait=row.get('gait'),
                                       source_index=row.get('source_index'), wait_s=0.,
                                       stable_s=0., blocked=False, reasons=Counter())
                    gates.append(active_gate)
                gate = active_gate
                gate['wait_s'] = max(gate['wait_s'], float(row.get('gate_elapsed_s') or 0.))
                gate['stable_s'] = max(gate['stable_s'], float(row.get('gate_stable_s') or 0.))
                gate['blocked'] |= row['state'] == 'SUPPORT_BLOCKED'
                gate['reasons'][row.get('gate_reason', 'unknown')] += 1
            elif index == 0:
                active_gate = active_key = None
    if not rows:
        raise ValueError('所选区间没有可用记录')
    results = [joint.result() for joint in joints]
    available = [result for result in results if result['quiet_support_samples']]
    encoder_quiet = len(available) == 16 and all(
        (result['all']['peak_deg'] or 0.) <= .25 and result['reference_span_deg'] <= .1
        and result['max_abs_reference_speed_deg_s'] <= 1. and result['max_abs_speed_deg_s'] <= 2.
        for result in results)
    external = 'not_observable_without_external_measurement'
    if observed_motion:
        external = 'external_motion_with_small_encoder_error_candidate' if encoder_quiet else 'user_observed_motion_requires_time_aligned_video_or_pose'
    session = {}
    session_path = Path(str(path)+'.session.txt')
    if session_path.is_file():
        for line in session_path.read_text(encoding='utf-8').splitlines():
            if '=' in line:
                key, value = line.split('=', 1)
                if key in ('outcome', 'abort_reason', 'state', 'motion_completed', 'controller', 'support_control_revision', 'trajectory', 'trajectory_timing'):
                    session[key] = value
    return dict(schema=1, log=str(path), from_s=first, to_s=last, valid_rows=rows, skipped_invalid_rows=skipped,
                complete_joint_coverage=all(joint.all.n for joint in joints), states=dict(states), session=session, joints=results,
                support_gates=[dict(item, reasons=dict(item['reasons'])) for item in gates],
                body_motion=dict(observable_from_motor_csv=False, user_observed=observed_motion, assessment=external),
                thresholds=dict(persistent_error_deg=.25, persistent_duration_s=.5, quiet_reference_speed_deg_s=1.,
                                transfer_window_s=1., oscillation_hysteresis_deg=.15, crossings_in_2s=6),
                limits=['候选分类不等于根因判定；关节位置稳定不证明触地、机身稳定或足底不滑。',
                        '运行中日志可能尚未全部落盘；报告只针对读取到的有效记录。',
                        '旧日志缺少预算或积分字段时，对应分析不可用；未推断驱动器硬限流。'])


def render(report):
    labels = {'persistent_joint_error': '持续偏差', 'support_transition_error': '承重切换偏差',
              'oscillatory_error': '振荡候选', 'low_torque_headroom': '力矩余量不足'}
    lines = [f"R4支撑诊断：{report['log']}",
             f"区间={report['from_s']:.2f}..{report['to_s']:.2f}s；有效行={report['valid_rows']}；无效/未完整行={report['skipped_invalid_rows']}"]
    if report['session'].get('abort_reason'):
        lines.append('会话故障='+report['session']['abort_reason'])
    for joint in report['joints']:
        peak = joint['all']['peak_deg']
        if peak is None:
            lines.append(f"J{joint['joint']}：无有效记录")
            continue
        candidates = '、'.join(labels[item] for item in joint['candidates']) or '所选指标未检出明显候选'
        lines.append(f"J{joint['joint']}({joint['leg']}/关节{joint['local_joint']}) 最大误差={peak:.3f}° "
                     f"持续偏差最长={joint['persistent_error_longest_s']:.2f}s；{candidates}")
        if joint['integral_states']:
            lines.append('  积分状态计数：'+', '.join(f'{key}={value}' for key, value in joint['integral_states'].items()))
    blocked = [gate for gate in report['support_gates'] if gate['blocked']]
    lines.append(f"承重等待记录={len(report['support_gates'])}处；其中超时保持={len(blocked)}处（报告结束仍在等待不能视为已通过）。")
    for gate in report['support_gates']:
        reasons = ','.join(f'{key}:{value}' for key, value in gate['reasons'].items())
        lines.append(f"  {gate['gait']} index={gate['source_index']} {gate['kind']} wait={gate['wait_s']:.2f}s "
                     f"blocked={gate['blocked']} reasons={reasons}")
    lines.append('机身倾斜、足底滑动和减速器/结构形变不能仅由电机日志自动区分，需同时间段视频或姿态测量。')
    lines.extend(report['limits'])
    return '\n'.join(lines)+'\n'


def main(arguments=None):
    parser = argparse.ArgumentParser(description='Read saved R4 logs only; no motor, service or compiler access')
    parser.add_argument('--log', type=Path, help='default: latest logs/hardware/**/run_*.csv')
    parser.add_argument('--from-s', type=float)
    parser.add_argument('--to-s', type=float)
    parser.add_argument('--observed-body-motion', action='store_true', help='user annotation, not a sensor measurement; requires a selected time interval')
    args = parser.parse_args(arguments)
    if any(value is not None and (not math.isfinite(value) or value < 0) for value in (args.from_s, args.to_s)):
        parser.error('时间范围须为非负有限数')
    if args.from_s is not None and args.to_s is not None and args.to_s <= args.from_s:
        parser.error('--to-s必须大于--from-s')
    if args.observed_body_motion and (args.from_s is None or args.to_s is None):
        parser.error('标注实物移动时请同时指定--from-s与--to-s，对应视频时间区间')
    path = args.log
    if path is None:
        candidates = list((ROOT/'logs/hardware').glob('**/run_*.csv'))
        if not candidates:
            raise ValueError('尚无硬件运行CSV；请用--log指定已有日志')
        path = max(candidates, key=lambda item: item.stat().st_mtime_ns)
    path = path.resolve()
    report = analyze(path, args.from_s, args.to_s, args.observed_body_motion)
    text = render(report)
    json_path = Path(str(path)+'.support_report.json')
    text_path = Path(str(path)+'.support_report.txt')
    json_path.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n', encoding='utf-8')
    text_path.write_text(text, encoding='utf-8')
    print(text, end='')
    print(f'报告={text_path}\n结构化记录={json_path}；未发送电机命令。')
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError, csv.Error) as error:
        print(f'R4支撑日志：{error}', file=sys.stderr)
        sys.exit(1)
