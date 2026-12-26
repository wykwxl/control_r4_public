# 功能与用途：提供单足联合测试的虚拟电机、内存继电器及真实吸盘状态机测试环境。
"""Board tests only. Virtual encoder boundaries, actual suction controller, memory relays."""
import copy
import hashlib
from dataclasses import replace
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT/'suction/src'))

from coordination import board
from coordination.sequence import IDS, OneLeg, Plan, initial
from suction_app.manual_config import CONFIG, KIND, PROJECT, TEMPLATE, load_settings
from suction_app.manual_engine import ManualEngine
from suction_app.stage_control import SuctionStageController, load_policy


class Relay:
    def __init__(self):
        self.coils = [False]*8
        self.writes = []

    def read_identity(self):
        return dict(address=1, baud=9600, version=300)

    def read_coils(self):
        return tuple(self.coils)

    def set_channel(self, channel, enabled):
        self.writes.append((channel,enabled))
        self.coils[channel-1] = enabled


class Rig:
    def __init__(self):
        self.t = 100.
        self.policy = load_policy()
        self.settings = replace(load_settings(TEMPLATE), path=CONFIG)
        self.relay = Relay()
        self.engine = ManualEngine(self.relay, self.settings, self.clock)
        self.engine.refresh()
        self.stage = SuctionStageController(self.engine, self.policy, self.clock, 'fixture-suction')
        self.plan = Plan('/tmp/fixture-r5.csv','fixture-sha',(10,20,40),41,.3,.5,2.,10.,
                         dict(measured_support_drift_m=.001,max_body_ik_residual_m=.002))
        self.m = dict(model_family='R5', model_sha256=board.motor.MODEL_SHA, config=str(board.motor.CONFIG),
                      support_control_revision=8, runtime_fault_hold_supported=True, stage_control_revision=1,
                      r5_single_leg_stages_supported=True, version='R5_2-1', state='WAIT', ready=True,
                      home_verified=True, foc_confirmed=True, foc_ready=16, channel_available=[1]*4,
                      feedback_fresh_channels=[1]*4, feedback_fresh_axes=[1]*16, support_gate_enabled=True,
                      fault_hold=False, fault_reason='', request_error='', manual_diagnostic_active=False,
                      manual_home_required=False, stage_session='fixture-motor', stage_run=4, stage_gate=0,
                      stage_kind='none', stage_active=False, stage_mode=False, stage_waiting=False,
                      stage_ready=False, stage_cancelled=False, stage_next_leg=-1, stage_leg=-1, index=0,
                      completed_steps=0, requested_steps=0, samples=0, source_samples_sent=0,
                      trajectory_path='', motion_completed=False, gate_reason='none',gate_stable_s=0.,source_phase='WAIT',
                      error_deg=0., q_deg=[0.]*16, target_deg=[0.]*16, log='fixture-motor-log')
        self.entered = self.t
        self.motion = []
        self.private_cache = None
        self.air = []
        self.phases = []
        self.injection = lambda: None
        self.pressure_override = {}
        self.sample()

    def clock(self):
        return self.t

    def sample(self):
        self.readings = {}
        for i, sid in enumerate(IDS):
            p = self.pressure_override.get(sid, -35. if self.relay.coils[i] else 0.)
            self.readings[str(sid)] = dict(valid=True,fresh=True,sample_at=self.t,pressure_kpa=p)
        self.last_sample = self.t
        self.engine.refresh()

    def sleep(self, seconds):
        self.t += seconds
        self.injection()
        if self.t-self.last_sample >= .3-1e-8:
            self.sample()
        self.stage.snapshot(self.readings)

    def motor_status(self):
        m = self.m
        if m['stage_active'] and not m['stage_waiting'] and self.t-self.entered >= .65:
            gate = m['stage_gate']+1
            complete = gate == 3
            m.update(state='STAGE_COMPLETE' if complete else 'STAGE_WAIT', stage_gate=gate,
                     stage_kind=('ready_for_body','body_done_before_lift','complete')[gate-1],
                     source_phase=('R5_STAGE_READY','R5_STAGE_BEFORE_LIFT','done')[gate-1],
                     index=self.plan.indices[gate-1], stage_next_leg=-1 if complete else 0,
                     stage_leg=0 if gate == 2 else -1, stage_active=not complete, stage_waiting=not complete,
                     motion_completed=complete, completed_steps=int(complete),
                     source_samples_sent=self.plan.indices[gate-1]+1)
            self.entered = self.t
        if m['stage_waiting']:
            m.update(gate_reason='stable_dwell', gate_stable_s=self.t-self.entered,
                     stage_ready=self.t-self.entered >= .5)
        return copy.deepcopy(m)

    def motor_action(self, command):
        m = self.m
        self.motion.append(command)
        if command == 'hold':
            m.update(state='CURRENT_HOLD',stage_active=False,stage_waiting=False,stage_ready=False,stage_cancelled=True)
        elif command.startswith('stage-start 1 ') and m['state'] == 'WAIT':
            path=command.split(' ',2)[2]
            if path != self.plan.path:
                assert Path(path).parent == self.private_cache
                assert hashlib.sha256(Path(path).read_bytes()).hexdigest() == self.plan.sha
            m.update(state='BRIDGE',ready=False,home_verified=False,version='R5_1',trajectory_path=path,
                     stage_active=True,stage_mode=True,stage_run=m['stage_run']+1,requested_steps=1,samples=self.plan.rows)
        elif command == f"stage-next {m['stage_session']} {m['stage_run']} {m['stage_gate']}" and m['stage_ready']:
            m.update(state='CSV',stage_waiting=False,stage_ready=False,
                     source_phase='body_shift' if m['stage_gate']==1 else 'lift',
                     stage_leg=-1 if m['stage_gate']==1 else 0)
        else:
            raise RuntimeError('fixture rejected stale or duplicate motor command '+command)
        self.entered = self.t
        return 'OK fixture'

    def gas_status(self):
        return dict(kind=KIND,project_root=str(PROJECT),config=str(CONFIG),config_sha256=self.settings.sha256,
                    stage_control_revision=1,stage=self.stage.snapshot(self.readings),pressures=copy.deepcopy(self.readings),
                    coils=list(self.relay.coils),relay_age_s=self.t-self.engine.observed_at,relay_error=self.engine.error,
                    pressure_monitor_error=None,pressure_log='fixture-pressure',event_log='fixture-events')

    def gas_request(self, request):
        result = self.stage.command(request, lambda:self.readings)
        self.air.append((request['stage_command'],request['ids']))
        return dict(ok=True,status=self.gas_status(),result=result)

    def gas_action(self, command, ids, g, request_id):
        s = g['stage']
        return self.gas_request(dict(stage_command=command,ids=ids,request_id=request_id,stage_session=s['session'],
                                     stage_run=s['run'],stage_state_revision=s['state_revision'],
                                     stage_policy_sha256=self.policy.sha256))

    def anchor(self):
        return initial(self.motor_status(),self.gas_status(),self.clock(),self.policy.values)

    def observe(self, phase, motor, gas, action):
        self.phases.append(phase)

    def controller(self, ports=None, checkpoint=lambda: None, observe=None):
        return OneLeg(ports or self,self.plan,self.anchor(),self.policy.values,observe or self.observe,
                      checkpoint,clock=self.clock,sleep=self.sleep)
