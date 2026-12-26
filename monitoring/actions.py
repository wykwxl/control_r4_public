# 功能与用途：核对网页操作的任务和步骤身份，执行受约束的单足联合请求并防止含糊重发。
"""Bound requests to task/offer identities; never replay an ambiguous command."""
from concurrent.futures import ThreadPoolExecutor
import json
import math
import re
import subprocess
import sys
import threading
import time

from .sources import ROOT
from . import g20_reset
from .catalog import DEVICE_COMMANDS, FREE_KEYS, FREE_PROFILE, V3_KEYS, MOTOR_ONCE, MOTOR_TRIALS, PHYSICAL_COMMANDS, PROFILES

HEX = re.compile(r'^[0-9a-f]{32}$')
SESSION = re.compile(r'^[0-9]+-[0-9]+$')
MANUAL_STEPS = {'manual_one_leg': 6, 'manual_four_legs': 18, 'manual_single_swing': 14,
                'manual_biped': 50, 'manual_free': 2+3*256}


def validate_device(request):
    command, args = request['command'], request['args']
    if not isinstance(command, str) or command not in DEVICE_COMMANDS or not isinstance(args, dict):
        raise ValueError('未知的设备操作')
    if command in PHYSICAL_COMMANDS and request['confirmed'] is not True:
        raise ValueError('请先确认该操作的现场条件')
    if type(request['confirmed']) is not bool:
        raise ValueError('现场确认字段无效')
    keys = {
        'motor_home': {'session'}, 'motor_hold': {'session'}, 'motor_trial': {'session', 'trial'},
        'motor_once': {'session', 'run', 'profile', 'keys', 'isolated'},
        'motor_next': {'session', 'run', 'gate', 'profile'},
        'joint_release': {'session', 'joint'}, 'joint_lock': {'session', 'joint'},
        'gas_cancel': {'profile'}, 'gas_pump': {'cup'}, 'gas_vent': {'cup'}, 'gas_off': {'cup'},
    }
    expected = keys.get(command, set())
    if command == 'motor_once' and 'cycles' in args:
        expected = expected | {'cycles'}
    if command == 'motor_hold' and 'run' in args:
        expected = expected | {'run'}
        if type(args['run']) is not int or args['run'] <= 0:
            raise ValueError('电机分段任务无效')
    if set(args) != expected:
        raise ValueError('设备操作参数不符')
    if 'session' in args and (not isinstance(args['session'], str) or not SESSION.fullmatch(args['session'])):
        raise ValueError('电机会话无效')
    if command == 'motor_once':
        profile = args['profile']
        cycles = args.get('cycles', 1)
        if (not isinstance(profile, str) or profile not in MOTOR_ONCE or
                not isinstance(args['keys'], str) or args['keys'] not in MOTOR_ONCE[profile] or
                type(cycles) is not int or cycles not in (1, 2, 4) or
                (cycles != 1 and args['keys'][-1] not in 'ws') or
                type(args['run']) is not int or args['run'] < 0 or type(args['isolated']) is not bool):
            raise ValueError('独立步态的会话、方向、档位或气路条件无效')
    if 'trial' in args and (not isinstance(args['trial'], str) or args['trial'] not in MOTOR_TRIALS):
        raise ValueError('未知的独立电机试验')
    if 'joint' in args and not (type(args['joint']) is int and 1 <= args['joint'] <= 16 or
                               command == 'joint_lock' and args['joint'] == 'all'):
        raise ValueError('关节只允许J1～J16，锁回可选全部')
    if 'cup' in args and not (args['cup'] == 'all' or type(args['cup']) is int and args['cup'] in (4, 8, 12, 16)):
        raise ValueError('吸盘只允许ID4/8/12/16或全部')
    if command == 'motor_next' and (args['profile'] not in ('r5_single_leg', 'r5_biped') or
                                    any(type(args[k]) is not int or args[k] <= 0 for k in ('run', 'gate'))):
        raise ValueError('电机分段任务或等待点无效')
    if command == 'gas_cancel' and args['profile'] not in ('single', 'biped'):
        raise ValueError('吸盘许可类型无效')


def validate(request):
    if not isinstance(request, dict) or not HEX.fullmatch(str(request.get('request_id', ''))):
        raise ValueError('请求标识无效')
    operation = request.get('op')
    common = {'request_id', 'op', 'boot_id'}
    fields = dict(start={'steps', 'expected_job'}, next={'job', 'step', 'offer'}, stop={'job'},
                  motor_estop=set(), motor_reset=g20_reset.FIELDS, preflight={'profile', 'cycles', 'expected_job'},
                  device={'command', 'args', 'confirmed', 'expected_job'})
    if isinstance(operation, str) and operation == 'start' and 'profile' in request:
        fields['start'] = {'profile', 'cycles', 'expected_job', 'confirmed'}
        if isinstance(request['profile'], str) and 'auto_advance' in request:
            profile = PROFILES.get(request['profile'])
            if profile and profile.auto_advance:
                if type(request['auto_advance']) is not bool:
                    raise ValueError('自动推进选择无效')
                fields['start'].add('auto_advance')
    if operation in ('start', 'preflight') and request.get('profile') == FREE_PROFILE:
        fields[operation].add('keys')
        if 'free_variant' in request:
            variant = request['free_variant']
            if not isinstance(variant, str) or variant not in V3_KEYS or request.get('keys') not in V3_KEYS[variant]:
                raise ValueError('V3 档位、方向或首腿不可用')
            fields[operation].add('free_variant')
    if isinstance(operation, str) and operation == 'next' and 'mode' in request:
        fields['next'].add('mode')
    if not isinstance(operation, str) or operation not in fields or set(request) != common | fields[operation]:
        raise ValueError('操作或参数不在允许范围')
    if operation == 'start' and 'steps' in request:
        if type(request['steps']) is not int or request['steps'] != 4:
            raise ValueError('单足联合任务只支持四腿一轮')
    if operation in ('start', 'preflight') and 'profile' in request:
        profile = request['profile']
        if not isinstance(profile, str) or (profile not in PROFILES and profile != FREE_PROFILE):
            raise ValueError('未知的联合试验档位')
        cycles = request['cycles']
        if profile == FREE_PROFILE:
            if cycles is not None or not isinstance(request['keys'], str) or request['keys'] not in FREE_KEYS:
                raise ValueError('该方向和首腿组合不可用；请选择一条完整自由选腿指令')
        elif not (type(cycles) is int and cycles in (2, 4, 8) if PROFILES[profile].biped else cycles is None):
            raise ValueError('联合试验的周期数不符')
        if operation == 'start' and request['confirmed'] is not True:
            raise ValueError('请确认独立承托、足端脱附及泵阀OFF')
    if 'expected_job' in request:
        if request['expected_job'] is not None and not HEX.fullmatch(str(request['expected_job'])):
            raise ValueError('旧任务标识无效')
    if operation == 'device':
        validate_device(request)
    if operation == 'motor_reset':
        if not isinstance(request['request_id'], str):
            raise ValueError('复位请求标识无效')
        g20_reset.validate(request)
    if operation in ('next', 'stop'):
        if not HEX.fullmatch(str(request.get('job', ''))):
            raise ValueError('任务标识无效')
        if operation == 'next':
            mode = request.get('mode', 'manual_four_legs')
            if (not isinstance(mode, str) or mode not in MANUAL_STEPS or type(request['step']) is not int or
                    not 0 <= request['step'] < MANUAL_STEPS[mode] or not isinstance(request['offer'], str) or
                    not 1 <= len(request['offer']) <= 128):
                raise ValueError('放行点无效')
    return dict(request)


def priority_stop(request):
    return request['op'] in ('stop', 'motor_estop') or (
        request['op'] == 'device' and request['command'] == 'motor_hold' and 'run' in request['args'])


def run_worker(request):
    if request['op'] == 'motor_estop':
        # Auth and schema are checked by the HTTP server and again by the
        # socket broker. No subprocess startup or ordinary worker queue.
        from controllers.r5 import emergency
        return emergency.engage()
    process = subprocess.Popen([sys.executable, '-m', 'monitoring.worker'], cwd=ROOT,
                               stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                               start_new_session=True)
    timeout = 8 if priority_stop(request) else {'start': 15, 'next': 3, 'preflight': 12, 'device': 32, 'motor_reset': 4}[request['op']]
    try:
        stdout, stderr = process.communicate(json.dumps(request).encode(), timeout=timeout)
    except subprocess.TimeoutExpired:
        # No retry or implicit kill: the command may already have been accepted.
        threading.Thread(target=process.communicate, name='monitor-reap', daemon=True).start()
        return dict(ok=False, unknown=True, message='请求结果尚未确认，未自动重发；请查看任务与实机状态')
    try:
        reply = json.loads(stdout)
        if not isinstance(reply, dict) or type(reply.get('ok')) is not bool:
            raise ValueError('invalid worker reply')
        return reply
    except (ValueError, UnicodeError):
        return dict(ok=False, unknown=True, message='操作回包无法核实，未重发；'+stderr.decode(errors='replace')[-400:])


class Actions:
    def __init__(self, boot_id, snapshot, runner=run_worker):
        self.boot_id, self.snapshot, self.runner = boot_id, snapshot, runner
        self.lock = threading.Lock()
        self.records = {}
        self.offers = {}
        self.reset_offers = g20_reset.Offers()
        self.stopping_jobs = {}
        self.pool = ThreadPoolExecutor(max_workers=2, thread_name_prefix='monitor-command')
        self.stop_pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='monitor-stop')

    def submit(self, raw):
        request = validate(raw)
        if request['boot_id'] != self.boot_id:
            raise ValueError('监控进程已更换，请重新连接当前地址')
        key = request['request_id']
        signature = json.dumps(request, sort_keys=True)
        priority = priority_stop(request)
        with self.lock:
            if key in self.records:
                record = self.records[key]
                if record['signature'] != signature:
                    raise ValueError('同一请求标识不能用于另一动作')
                return self.public(record)
            active = [r for r in self.records.values() if r['status'] == 'PENDING']
            if not priority and active:
                raise ValueError('上一条动作请求尚未确认，不排队下一条')
            if request['op'] == 'motor_estop':
                if any(r['op'] == 'motor_estop' for r in active):
                    raise ValueError('已有软急停请求，尚未确认锁定')
            elif priority and any(r['priority'] for r in active):
                raise ValueError('停止请求已经提交，请查看结果')
            if request['op'] == 'next':
                if request['job'] in self.stopping_jobs:
                    raise ValueError('本轮已请求停止，不再放行下一段')
                offer = (request['job'], request['step'], request['offer'])
                if offer in self.offers:
                    raise ValueError('这个放行点已经提交过，未重复发送')
            if not priority:
                sample = self.snapshot()
                age = sample.get('collector_age_s')
                if not isinstance(age, (float, int)) or not math.isfinite(age) or age > 2.:
                    raise ValueError('监控采样已过期，未下发新动作；停止推进仍可使用')
                if request['op'] == 'motor_reset':
                    if (type(age) not in (float, int) or age < 0 or sample.get('task_read_error') or
                            (sample.get('task') or {}).get('active') is not False):
                        raise ValueError('复位要求新鲜状态且联合任务已退出')
                    self.reset_offers.consume(request)
            while len(self.records) >= 256:
                old = next((k for k, v in self.records.items() if v['status'] != 'PENDING'), None)
                if old is None:
                    raise ValueError('操作记录忙，请稍后查看')
                del self.records[old]
            record = dict(request_id=key, op=request['op'], signature=signature, priority=priority, status='PENDING',
                          submitted_at=time.time(), result=None)
            self.records[key] = record
            if request['op'] == 'stop':
                self.stopping_jobs[request['job']] = time.monotonic()
                while len(self.stopping_jobs) > 256:
                    self.stopping_jobs.pop(next(iter(self.stopping_jobs)))
            if request['op'] == 'next':
                self.offers[offer] = key
                while len(self.offers) > 256:
                    self.offers.pop(next(iter(self.offers)))
        payload = dict(request, received_at=time.monotonic())
        payload.pop('boot_id')
        if request['op'] == 'motor_estop':
            # The HTTP server and broker are threaded. Do not wait behind
            # a blocked action, a pending PAUSE, or a stale telemetry read.
            self.perform(key, payload)
            return self.get(key)
        pool = self.stop_pool if priority else self.pool
        pool.submit(self.perform, key, payload)
        return self.get(key)

    def perform(self, key, payload):
        try:
            result = self.runner(payload)
        except Exception as error:
            result = dict(ok=False, unknown=True, message='请求结果未确认，未重发：'+str(error))
        with self.lock:
            self.records[key].update(status='UNKNOWN' if result.get('unknown') else 'DONE',
                                     result=result, completed_at=time.time())
            if payload['op'] == 'next' and result.get('dispatched') is False:
                offer = (payload['job'], payload['step'], payload['offer'])
                if self.offers.get(offer) == key:
                    del self.offers[offer]

    @staticmethod
    def public(record):
        return {k: v for k, v in record.items() if k not in ('signature', 'priority')}

    def get(self, key):
        with self.lock:
            if key not in self.records:
                raise KeyError('没有这个请求记录')
            return self.public(self.records[key])

    def close(self):
        self.pool.shutdown(wait=False)
        self.stop_pool.shutdown(wait=False)
