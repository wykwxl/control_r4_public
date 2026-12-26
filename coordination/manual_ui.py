# 功能与用途：提供前台键盘和状态显示客户端；退出显示不会自动停止后台任务。
"""Foreground keyboard client. It never drives hardware or owns the job lease."""
import os
import select
import sys
import time

from . import job
from .manual_control import MANUAL_MODES, request_advance
from .sequence import require


MOTOR_PHASE_NAMES = {
    'WAIT': '回零就绪',
    'PREPARE_RUN': '加载准备姿态',
    'BRIDGE': '准备姿态过渡',
    'VERIFY_START': '准备姿态核对',
    'R5_STAGE_READY': '准备姿态保持',
    'body_shift': '机身前移',
    'body_settle': '推身收敛',
    'R5_STAGE_BEFORE_LIFT': '抬腿前保持',
    'lift': '抬腿',
    'travel': '前摆',
    'lower': '下降',
    'touchdown': '落脚',
    'R5_STAGE_LANDING_SETTLE': '落脚收敛',
    'R5_STAGE_LANDED': '落脚后保持',
    'R5_STAGE_V3_READY': 'V3 自由选腿准备姿态保持',
    'R5_STAGE_V3_LANDED': 'V3 落脚后保持',
    'R5_STAGE_FREE_READY': '自由选腿准备姿态保持',
    'R5_STAGE_FREE_LANDED': '落脚后保持',
    'done': '末态保持',
    'STAGE_COMPLETE': '末态保持',
    'CURRENT_HOLD': '取消推进后保持',
    'FAULT_HOLD': '电机故障保持',
    'R5_BIPED_HOME_REFERENCE': '双足准备姿态保持',
    'R5_BIPED_A_LIFT': 'A组双足抬腿',
    'R5_BIPED_A_ADVANCE_AND_B_SUPPORT_PUSH': 'A组前摆及B组推身',
    'R5_BIPED_A_LOWER': 'A组下降',
    'R5_BIPED_A_CONTACT_HOLD': 'A组落脚保持',
    'R5_BIPED_B_LIFT': 'B组双足抬腿',
    'R5_BIPED_B_ADVANCE_AND_A_SUPPORT_PUSH': 'B组前摆及A组推身',
    'R5_BIPED_B_LOWER': 'B组下降',
    'R5_BIPED_FINAL_HOLD': 'B组落脚保持',
    **{f'R5_BIPED_G2_{group}_{phase}': f'{group}组{label}'
       for group in ('A', 'B') for phase, label in (
           ('LIFT', '双足抬腿'), ('LIFT_ADVANCE', '抬升并前摆'), ('PEAK_HOLD_ADVANCE', '保持抬升高度并前摆'),
           ('LOWER_ADVANCE', '下降并前摆'), ('LOWER', '下降'), ('CONTACT_HOLD', '落脚保持'))},
}


def require_terminal(entry='combined'):
    require(sys.stdin.isatty() and sys.stdout.isatty(),
            'Enter控制需要交互终端；可用manual-start --json提交，再用'+entry+' manual连接')


def control(expected_job=None, *, biped=False, free=False):
    import termios
    import tty
    require_terminal('combined-free' if free else 'combined-biped' if biped else 'combined')
    state = job.status()
    require(state.get('mode') in MANUAL_MODES, '当前不是人工联合任务')
    require((state.get('mode') == 'manual_biped') is biped and (state.get('mode') == 'manual_free') is free,
            '人工任务类型不同，请使用该任务的联合入口')
    token = expected_job or state.get('job')
    require(state.get('job') == token, '任务已变化，未连接另一任务')
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    previous_offer = None
    signature = None
    armed = False
    quiet_since = time.monotonic()
    shown = 0.
    scope='70°随腿推进（P003）' if state.get('mode') == 'manual_single_swing' else (
        ('自由选腿'+str(state.get('steps',0)//4)+'个子轮') if free else (
        ('双足对角'+str(state.get('cycles'))+'周期') if biped else '四腿接力' if state.get('steps')==4 else '左前闭环'))
    print('人工'+scope+'：Enter仅放行当前一段；q取消推进并保持；Ctrl+C只退出界面。', flush=True)
    if state.get('geometry_admission') == 'supported_manual_trial':
        print('工况：水平地面、机身独立承托；两脚脱附/落脚贴合需人工确认，压力和编码器不代表实测接触或承载。' if biped else
              '工况：水平地面、独立承托的人工试验；几何指标已记录，现场允许位移仍待实测。', flush=True)
    try:
        tty.setcbreak(fd)
        termios.tcflush(fd, termios.TCIFLUSH)
        while True:
            state = job.status()
            require(state.get('job') == token, '已切换任务，原控制界面退出；未向新任务发令')
            current = state.get('manual', {})
            now = time.monotonic()
            offer = (token, current.get('step'), current.get('offer')) if current.get('ready') else None
            if offer != previous_offer:
                # Discard keys typed in the preceding/busy stage. Require a
                # quiet interval before arming so held Enter cannot chain steps.
                termios.tcflush(fd, termios.TCIFLUSH)
                previous_offer, armed, quiet_since = offer, False, now
            motor = state.get('motor', {})
            step, total = current.get('step'), current.get('total_steps')
            step_label = (f'第{step+1}/{total}步' if type(step) is int and type(total) is int and
                          0 <= step < total else '步骤尚未开始')
            source_phase = motor.get('source_phase')
            motor_phase = MOTOR_PHASE_NAMES.get(source_phase, source_phase or '-')
            view = (state['phase'], step, current.get('state'), current.get('ready'), source_phase)
            if view != signature or now-shown >= 1.:
                print(f"\n{state['phase']} | {step_label}：{current.get('label','正在建立会话')} | "
                      f"当前={motor_phase}；电机{motor.get('state','-')} index={motor.get('index','-')} "
                      f"误差={motor.get('error_deg','-')}°", flush=True)
                if 'pressures' in state:
                    print('压力kPa：'+' '.join(f"ID{sid}={p['kpa']}" for sid,p in state['pressures'].items())+
                          '；泵阀='+str(state.get('coils')), flush=True)
                if current.get('block_reason'):
                    print(current['block_reason'], flush=True)
                signature, shown = view, now
            if not state['active']:
                print(state.get('reason','')+'\n日志：'+state.get('log','-'), flush=True)
                return 1 if state['phase'] in ('FAULT','INTERRUPTED') else 0
            if offer is not None and not armed and now-quiet_since >= .2:
                armed = True
                if current.get('human_confirmation'):
                    print('本次Enter同时声明：'+current['human_confirmation']+'。', flush=True)
                print('等待人工确认：按Enter执行【'+step_label+'：'+current['label']+'】。', flush=True)
            readable, _, _ = select.select([fd], [], [], .1)
            if not readable:
                continue
            keys = os.read(fd, 4096)
            require(bool(keys), '终端已关闭，后台保持独立运行')
            if b'q' in keys.lower():
                stopped = job.stop(expected_job=token)
                for key in ('phase','reason','motor_hold','suction_cancel'):
                    if stopped.get(key):print(str(stopped[key]), flush=True)
                return 1 if (stopped['phase'] in ('FAULT','INTERRUPTED') or
                             not stopped.get('hold_checked',True) or not stopped.get('suction_retired',True)) else 0
            if b'\r' in keys or b'\n' in keys:
                if armed and offer is not None:
                    armed, quiet_since = False, time.monotonic()
                    reply = request_advance(state)
                    print('本段已接受。' if reply['accepted'] else reply['reason'], flush=True)
                else:
                    quiet_since = time.monotonic()
                    print('当前未开放Enter，按键未排队。', flush=True)
            elif not armed:
                quiet_since = time.monotonic()
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
