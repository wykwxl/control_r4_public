# 功能与用途：提供双足联合测试的虚拟分组电机和内存吸盘事务环境。
"""Virtual native gates plus the actual pair gas controller, board tests only."""
import copy

from fixture import Rig
from coordination.biped_board import BipedPlan, biped_initial
from coordination.biped_control import ManualBiped
from suction_app.biped_stage_control import BipedSuctionStageController, GROUPS


class BipedRig(Rig):
    def __init__(self, cycles=2, timing=None):
        super().__init__()
        half = 450 if timing else 350
        self.plan = BipedPlan('fixture-biped.csv', 'fixture-sha', tuple(299+half*i for i in range(2*cycles+1)),
                              300+2*half*cycles, .3, 5., 2., 10., {}, 'fixture-config',
                              cycles=cycles, budgets=(20.,)*16, timing=timing)
        self.stage = BipedSuctionStageController(self.engine, self.policy, self.clock, 'fixture-biped-gas')
        self.m.update(r5_biped_stages_supported=True, biped_stage_revision=3 if timing else 1, stage_profile='none',
                      stage_group='', stage_next_group='', completed_groups=0, torque_demand_nm=[0.]*16, torque_nm=[0.]*16)
        self.forced_invalid = set()
        self.on_gas = lambda command, group: None
        self.on_motor = lambda command: None
        self.sample()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        pass

    def sample(self):
        super().sample()
        for sid in getattr(self, 'forced_invalid', set()):
            self.readings[str(sid)]['valid'] = False

    def motor_status(self):
        m = self.m
        if m['stage_active'] and not m['stage_waiting'] and self.t-self.entered >= .65:
            number = m['stage_gate']+1
            complete = number == len(self.plan.indices)
            m.update(state='STAGE_COMPLETE' if complete else 'STAGE_WAIT', stage_gate=number,
                     stage_kind='complete' if complete else 'ready_for_group' if number == 1 else 'landed_before_group',
                     index=self.plan.indices[number-1], source_phase=self.plan.phase_at(self.plan.indices[number-1]),
                     stage_group='' if number == 1 else ('A', 'B')[(number-2) % 2],
                     stage_next_group='' if complete else ('A', 'B')[(number-1) % 2],
                     completed_groups=number-1, completed_steps=(number-1)//2,
                     stage_active=not complete, stage_waiting=not complete, stage_leg=-1, stage_next_leg=-1,
                     motion_completed=complete, source_samples_sent=self.plan.indices[number-1]+1)
            self.entered = self.t
        if m['stage_waiting']:
            m.update(gate_reason='stable_dwell', gate_stable_s=self.t-self.entered,
                     stage_ready=self.t-self.entered >= .5)
        return copy.deepcopy(m)

    def motor_action(self, command):
        m = self.m
        self.motion.append(command)
        start = 'biped-start-g2' if self.plan.timing else 'biped-start'
        if command == 'hold':
            m.update(state='CURRENT_HOLD', stage_active=False, stage_waiting=False, stage_ready=False, stage_cancelled=True)
        elif command == f'{start} {self.plan.cycles} {self.plan.path}' and m['state'] == 'WAIT':
            m.update(state='BRIDGE', ready=False, home_verified=False, version='R5_2-1', stage_profile='r5_biped',
                     trajectory_path=self.plan.path, stage_active=True, stage_mode=True,
                     stage_run=m['stage_run']+1, requested_steps=self.plan.cycles, samples=self.plan.rows,
                     biped_timing=self.plan.timing or 'legacy')
        elif command == f"biped-next {m['stage_session']} {m['stage_run']} {m['stage_gate']}" and m['stage_ready']:
            m.update(state='CSV', stage_waiting=False, stage_ready=False)
        else:
            raise RuntimeError('pair fixture rejected command '+command)
        self.entered = self.t
        self.on_motor(command)
        return 'OK pair fixture'

    def gas_status(self):
        gas = super().gas_status()
        gas.update(other_stage_active=False, biped_stage_control_revision=1)
        for sid in self.forced_invalid:
            gas['pressures'][str(sid)]['valid'] = False
        return gas

    def gas_action(self, command, ids, gas, request_id):
        group = next((name for name, cups in GROUPS.items() if ids == list(cups)), None)
        if command in ('prepare', 'cancel'):
            group = None
        self.on_gas(command, group)
        s = gas['stage']
        return self.gas_request(dict(stage_command=command, ids=ids, group=group, request_id=request_id,
                                     stage_session=s['session'], stage_run=s['run'], stage_state_revision=s['state_revision'],
                                     stage_policy_sha256=s['policy_sha256']))

    def anchor(self):
        return biped_initial(self.motor_status(), self.gas_status(), self.clock(), self.policy.values)

    def controller(self, operator, observe=None):
        return ManualBiped(self, self.plan, self.anchor(), self.policy.values, observe or self.observe,
                           lambda: None, clock=self.clock, sleep=self.sleep, operator=operator)


class AutoOperator:
    """Test driver only; production always uses the real one-use Enter socket."""
    def __init__(self):
        self.steps = []
        self.completed_steps = []
        self.done = False

    def wait(self, control, step, check):
        self.steps.append(step)
        for _ in range(2000):
            motor, gas = control.inspect('MANUAL_WAIT')
            if check(motor, gas):
                return motor, gas
            control.sleep(.075)
        raise RuntimeError('test operator timed out')

    def completed(self, control, motor, gas):
        self.completed_steps.append(self.steps[-1])

    def finished(self, control, motor, gas):
        self.done = True
        control.observe('COMPLETE', motor, gas, None)
