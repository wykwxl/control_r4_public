# 功能与用途：定义网页和后续遥控接收端共用的R5任务档位和受限维护操作。
from dataclasses import dataclass

from embedded_sim.r5.free_planner.run import ONLINE_SAFE_STARTS, V3_KEYS


FREE_PROFILE = 'free_combined'
FREE_LABEL = '单足 · 自由选腿联合'
FREE_KEYS = tuple(f'{index}{key}' for key, direction in zip('wsad', ('forward','backward','left','right'))
                  for index, leg in enumerate(('FL','FR','RL','RR'), 1) if leg in ONLINE_SAFE_STARTS[direction])


@dataclass(frozen=True)
class Profile:
    label: str
    lift70: bool = False
    biped: bool = False
    timing: str = None
    lift: int = None
    swing: int = None
    auto_advance: bool = False
    pid_trial: bool = False
    swing_advance: bool = False


PROFILES = {
    'single_four': Profile('单足 · 四腿接力', auto_advance=True),
    'single_four70': Profile('单足 · 四腿 70°', lift70=True),
    'single_four70_pid': Profile('单足 · 四腿 70° PID 采集', lift70=True, pid_trial=True),
    'single_swing70': Profile('单足 · 70°随腿推进（P003）', swing_advance=True),
    'pair_default': Profile('双足 · 默认 35°/40°', biped=True),
    'pair_60_25': Profile('双足 · 3.5 秒 60°/25°', biped=True, lift=60, swing=25),
    'pair_g2': Profile('双足 · G2 4.5 秒 60°/25°', biped=True, timing='g2', lift=60, swing=25),
}

# Board-side argv only. No client-supplied executable, path or shell command.
MOTOR_TRIALS = {
    'single_4': ('R5_1 · 分段四腿', ('R5_1', 'hw', 'stage', 'start', '--steps', '4', '--no-watch')),
    'pair_default': ('双足仅电机 · 35°/40°', ('R5', 'hw', 'biped', 'start', '--cycles', '2', '--supported-test', '--no-watch')),
}

READ_COMMANDS = {'motor_validate', 'motor_logs', 'gas_status', 'gas_logs', 'scheduler_status'}
MOTOR_ONCE = {**V3_KEYS, 'pair-v2': ('w', 's', 'a', 'd')}
PHYSICAL_COMMANDS = {'motor_once', 'motor_start', 'motor_service_stop', 'gas_service_stop', 'motor_home', 'motor_hold',
                     'motor_check', 'motor_trial', 'motor_next',
                     'joint_release', 'joint_lock', 'gas_pump', 'gas_vent', 'gas_off', 'gas_cancel'}
DEVICE_COMMANDS = READ_COMMANDS | PHYSICAL_COMMANDS | {'gas_start'}


def display_catalog():
    return dict(profiles=[dict(id=key, label=p.label, biped=p.biped, auto_advance=p.auto_advance)
                          for key, p in PROFILES.items()],
                free_combined=dict(id=FREE_PROFILE, label=FREE_LABEL, keys=FREE_KEYS, variants=V3_KEYS),
                motor_once=MOTOR_ONCE, motor_cycles=[1, 2, 4], independent_stage_hold=True,
                motor_trials=[dict(id=key, label=trial[0]) for key, trial in MOTOR_TRIALS.items()])
