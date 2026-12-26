"""Single-owner G20 session. No startup, HOME, relay or reset commands."""
import argparse
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import secrets
import socket
import subprocess
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from threading import Event

from . import motor_only as finite
from .ownership import control_lock, run_dir
from .sequence import require, motor_health

PROFILES = ('v4-15-standard', 'v4-15-optimized', 'v4-30-standard', 'v4-30-optimized', 'pair-v3')
PLANNER = Path(__file__).resolve().parents[1]/'build/R5_free/r5_stick_plan'
LEASE = .65


class CandidateRejected(RuntimeError):
    """The private V4 model explicitly restored the previous landing."""


class PreviewWithdrawn(RuntimeError):
    """An unexported forward preview was stopped and its snapshot restored."""


class Planner:
    """Single worker. The only reversible step is the last unconsumed export."""
    def __init__(self, directory, profile):
        self.directory = directory
        self.profile = profile
        self.process = None
        self.path = None
        self.history = ''
        self.leg = ''
        self.checkpoint = False

    def reset(self):
        if self.process:
            self.process.kill()
            self.process.wait()
            self.process.stdout.close()
            self.process.stdin.close()
            self.process = None
        self.unlink()

    def unlink(self):
        if self.path:
            self.path.unlink(missing_ok=True)
            self.path = None

    def export(self, step, direction, withdraw=None):
        self.leg = ''
        trial = step > 0 and self.profile.startswith('v4-')
        polls = 0
        withdrawing = False
        if direction != '-':
            command = f'try {step} {direction}' if trial else direction
            if withdraw is not None:
                require(trial and self.checkpoint and step>1 and direction=='w' and
                        self.history.endswith('w'), '提前撤销仅限单足续前进预演')
                command = f'preview {step} w'
            self.process.stdin.write(command+'\n')
            self.process.stdin.flush()
        for line in self.process.stdout:
            if line.startswith('@fault'):
                raise RuntimeError(line.strip())
            if withdrawing or line.startswith('@withdrawn'):
                require(withdrawing and line.strip()==f'@withdrawn {step} w {polls} w' and
                        not (self.directory/'step.part').exists(), '预演撤销回执不符')
                raise PreviewWithdrawn(f'gate={step} frames={polls}')
            if line.startswith('@poll'):
                polls += 8
                stamp = f'{step} w {polls}'
                require(withdraw is not None and self.leg in ('FL','FR','RL','RR') and
                        polls<1500 and line.strip()=='@poll '+stamp, '预演进度回执不符')
                withdrawing = withdraw.is_set()
                self.process.stdin.write(('withdraw ' if withdrawing else 'keep ')+stamp+'\n')
                self.process.stdin.flush()
                continue
            if line.startswith('@rejected'):
                fields = line.split()
                require(trial and self.checkpoint and len(fields)==7 and
                        fields[:4]==['@rejected',str(step),direction,self.history[-1:] or '-'] and
                        fields[4] in ('support','touchdown') and
                        all(math.isfinite(float(x)) for x in fields[5:]) and
                        self.leg in ('FL','FR','RL','RR') and
                        not (self.directory/'step.part').exists(), '候选回退应答异常')
                raise CandidateRejected(f'gate={step} key={direction} leg={self.leg} '
                                        f'reason={fields[4]} margin_m={fields[5]} loss_s={fields[6]}')
            if line.strip() == '@checkpoint 1':
                require(step == 0 and not self.checkpoint, '规划器版本应答异常')
                self.checkpoint = True
            if line.startswith('@swing '):
                self.leg = line.split()[1]
            if line.startswith('@export '):
                require(self.checkpoint and line.strip() == f'@export {step} {direction}', '规划版本或顺序不符')
                return
        raise RuntimeError('规划进程退出')

    def prepare(self, committed, direction, *, withdraw=None):
        self.unlink()
        require(withdraw is None or (self.process and direction=='w' and committed.endswith('w')),
                '无效的续步预演')
        if not self.process:
            require(not committed and direction=='-', '禁止重建已开始的会话')
            self.process = subprocess.Popen([str(PLANNER), self.profile], cwd=self.directory,
                                            text=True, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                            stderr=subprocess.STDOUT)
            self.export(0, '-')
        else:
            require(direction in ('w','s','a','d'), '无效规划方向')
            if self.history != committed:
                require(self.history[:-1] == committed and len(self.history)==len(committed)+1,
                        '规划与已执行步序不符')
                self.process.stdin.write(f'discard {len(self.history)} {self.history[-1]}\n')
                self.process.stdin.flush()
                expected = f"@restored {len(committed)} {committed[-1:] or '-'}"
                require(self.process.stdout.readline().strip()==expected, '落脚模型恢复失败')
                # A missed preview was never renamed into the executor inbox.
                (self.directory/'step.part').unlink(missing_ok=True)
                self.history = committed
            self.export(len(committed)+1, direction, withdraw)
            self.history += direction
        return self.leg

    def publish(self, committed, direction):
        require(self.history==committed+('' if direction=='-' else direction) and self.path is None,
                '轨迹与待核验动作不符')
        nonce = secrets.token_hex(16)
        self.path = run_dir()/('stick-'+nonce)
        source = self.directory/'step.part'
        source.chmod(0o600)
        source.rename(self.path)
        return nonce


class Session:
    def __init__(self, profile, current, planner, executor, isolated):
        self.profile = profile
        self.session = current['stage_session']
        self.run = current['stage_run']
        self.planner, self.executor = planner, executor
        self.isolated = isolated
        self.owner = secrets.token_hex(16)
        self.seq = 0
        self.deadline = time.monotonic()+120
        self.phase = 'open'
        self.committed = ''
        self.key, self.leg = '-', ''
        self.token = ''
        self.future = None
        self.received = 0.
        self.ticket = ''
        self.centered = False
        self.closed = False
        self.gate = 0
        self.preview = None
        self.preview_replaced = False
        self.withdraw = None
        self.planned_key = '-'
        self.hint = '-'
        self.pause = ''
        self.landed_at = None
        self.source = 'direct'

    def inspect(self):
        finite.emergency.require_clear()
        if self.ticket:
            # The native servo assembles a new sample on each request.
            # No telemetry caching or fallback to an old executor.
            reply = finite.motor._call('stick-status')
            s = json.loads(reply.split('\n', 1)[1])
            require(s.get('stick_status_revision') == 1, '遥控状态版本不符')
        else:
            s = finite.motor.status()
        motor_health(s)
        require(s.get('stage_session') == self.session and s.get('stage_run') == self.run and
                s.get('stick_step_revision') == 1 and s.get('log_disabled') is False, '电机会话或日志异常')
        if self.ticket:
            require(s.get('stick_profile') == self.profile and s.get('stage_active') is True,
                    '动作已取消或被接管')
        return s

    def close(self):
        self.closed = True
        if self.ticket:
            ticket, self.ticket = self.ticket, ''
            finite.motor._call('stick-close '+ticket)

    def wait_park(self):
        # Keep exclusive ownership through the final swing even on link loss.
        if self.phase=='open':
            return
        while True:
            state = finite.motor.status()
            if (state.get('stage_session')!=self.session or state.get('stage_run')!=self.run or
                    not state.get('stage_active') or state.get('state') not in ('STICK_MOVE','STICK_SETTLE')):
                return
            time.sleep(.12)

    def compute(self, history, key, *, withdraw=None):
        leg = (self.planner.prepare(history,key) if withdraw is None else
               self.planner.prepare(history,key,withdraw=withdraw))
        return leg,time.monotonic()

    def anticipate(self, direction, preview_valid=False):
        # No load, gate change, authorization or queued command here. Two
        # consecutive hints reduce false predictions while crossing center.
        if not self.pause and self.key!='-' and direction!='-' and self.hint==direction:
            history = self.committed+self.key
            if self.withdraw is not None and not preview_valid and direction=='s':
                # Only the worker writes to the exporter's pipe. The G20
                # handler never waits for an acknowledgement or advances a gate.
                self.withdraw.set()
            # Replace at most one successful, unconsumed export per swing.
            # A worker completing after the validation above waits for the
            # next pulse so a rejection or exception cannot be skipped.
            replace = (self.preview is not None and preview_valid and
                       not self.preview_replaced and self.preview[1]!=direction)
            if replace:
                require(self.preview[0]==history, '预规划起点不符')
                self.preview_replaced = True
            if self.preview is None or replace:
                self.withdraw = None
                options = {}
                if (not self.preview_replaced and self.profile.startswith('v4-') and
                        self.key==direction=='w'):
                    self.withdraw = Event()
                    options['withdraw'] = self.withdraw
                self.preview = (history,direction,time.monotonic(),
                                self.executor.submit(self.compute,history,direction,**options))
        self.hint = direction

    def plan(self, key):
        self.key = key
        # The direction being computed can differ from the latest request
        # while a speculative export is finishing on the single worker.
        self.planned_key = key
        self.token = ''
        self.phase = 'planning'
        self.started = time.monotonic()
        self.leg = ''
        self.source = 'direct'
        if self.preview is not None:
            history,predicted,self.started,self.future = self.preview
            self.preview = None
            self.withdraw = None
            require(history==self.committed, '预规划起点不符')
            self.planned_key = predicted
            self.source = 'hit' if predicted==key else 'miss'
        else:
            self.future = self.executor.submit(self.compute,self.committed,key)

    def handle(self, request, *, neutral=None):
        now = time.monotonic()
        require(not self.closed and now < self.deadline, '摇杆会话已过期')
        if self.phase == 'open':
            require(request == dict(profile=self.profile, confirm='supported-detached', direction='-'),
                    '需匹配板端已选择的步态并回中确认')
            s = self.inspect()
            finite.ready(s, self.session, self.run, 'pair-v2' if self.profile=='pair-v3' else '15-standard')
            finite.check_outputs(self.isolated)
            finite.emergency.require_clear()
            require(time.monotonic()<self.deadline, '开启核对超时，未进入起始姿态')
            finite.motor._call(f'stick-open {self.session} {self.run} {self.profile}')
            self.run += 1
            self.ticket = f'{self.session} {self.run}'
            self.plan('-')
        else:
            require(isinstance(request, dict) and request.get('owner') == self.owner, '会话不匹配')
            if request == dict(owner=self.owner, close=True):
                self.close()
                return dict(closed=True)
            require(set(request) == {'owner','seq','direction','challenge'} and
                    type(request['seq']) is int and request['seq']==self.seq+1 and
                    request['challenge']==self.challenge and request['direction'] in ('-','w','s','a','d'),
                    '输入重复、过期或不完整')
            self.seq += 1
            self.advance(request['direction'], self.inspect(), neutral)
        self.received = time.monotonic()
        self.deadline = self.received + LEASE
        self.challenge = secrets.token_hex(16)
        return dict(stick_live=1, owner=self.owner, seq=self.seq, challenge=self.challenge,
                    phase=self.phase, direction=self.key, leg=self.leg, steps=len(self.committed),
                    centered=self.centered, pause=self.pause)

    def pause_candidate(self, reason):
        # Never cancel a swing that has already been accepted. Only its
        # successor was rejected. Require a new center AFTER landing.
        require(self.profile.startswith('v4-') and self.gate>0, '不可恢复的规划异常')
        print('STICK_STREAM reject',self.profile,self.phase,self.source,
              'history='+self.committed+(self.key if self.phase=='moving' else ''),
              reason,flush=True)
        self.preview = self.future = None
        self.withdraw = None
        self.pause = 'candidate'
        self.centered = False
        self.hint = '-'
        if self.phase!='moving':
            self.phase,self.key,self.leg,self.token = 'hold','-','',''

    def recheck_speed(self):
        require(self.profile.startswith('v4-') and self.gate>0 and self.token,
                '支撑检查已变化')
        print('STICK_STREAM stability', self.profile,'gate',self.gate,'key',self.key,flush=True)
        self.phase,self.pause,self.centered = 'checking','speed',False
        self.started = time.monotonic()

    def advance(self, direction, s, neutral=None):
        # A reply to each transition issues a new challenge. Never use a
        # pre-landing or pre-validation input to authorize a physical step.
        state = s['state']
        preview_valid = False
        if self.preview is not None:
            _,_,start,job = self.preview
            if job.done():
                try:
                    require(job.result()[1]-start<45, '预规划超时')
                    preview_valid = True
                except PreviewWithdrawn as exc:
                    history,predicted,_,_ = self.preview
                    expected = self.committed+(self.key if self.phase=='moving' else '')
                    require(self.profile.startswith('v4-') and self.phase in ('moving','hold') and
                            self.withdraw is not None and self.withdraw.is_set() and
                            history==expected and history.endswith('w') and predicted=='w' and
                            time.monotonic()-start<45, '预演撤销状态不符')
                    self.preview = self.withdraw = None
                    self.preview_replaced = self.phase=='moving'
                    print('STICK_PLAN withdrawn',self.profile,exc,flush=True)
                except CandidateRejected as exc:
                    require(time.monotonic()-start<45, '预规划超时')
                    if self.phase!='moving':
                        require(state=='STICK_IDLE' and s['stage_gate']==self.gate,'停稳边界变化')
                        self.pause_candidate(exc)
                        return
                    self.pause_candidate(exc)
            else:
                require(time.monotonic()-start<45, '预规划超时')
        if self.phase == 'moving':
            if state in ('STICK_MOVE','STICK_SETTLE'):
                require(s['stage_gate']==self.gate, '运动边界变化')
                self.anticipate(direction,preview_valid)
                return
            require(state=='STICK_IDLE' and s['stage_gate']==self.gate+1, '未确认落脚')
            self.gate += 1
            if self.key!='-':
                self.committed += self.key
            self.phase = 'hold'
            self.key = '-'
            self.landed_at = time.monotonic()
            self.hint = '-'
            self.preview_replaced = False
            return
        require(s['stage_gate']==self.gate, '停稳边界变化')
        if self.phase=='hold':
            if self.withdraw is not None and self.withdraw.is_set() and not preview_valid:
                require(state=='STICK_IDLE', '等待撤销时停稳状态变化')
                return
            if self.pause:
                require(state=='STICK_IDLE','未确认保持姿态')
                if direction=='-' and neutral is True:
                    self.pause,self.centered = '',True
                return
            if direction=='-':
                if neutral is not False:
                    self.centered = True
            elif self.centered:
                self.plan(direction)
            return
        if self.phase=='planning':
            if self.future.done():
                try:
                    leg, finished = self.future.result()
                except CandidateRejected as exc:
                    require(time.monotonic()-self.started<45, '单步规划超时')
                    require(state=='STICK_IDLE','未确认保持姿态')
                    self.pause_candidate(exc)
                    return
                require(finished-self.started<45, '单步规划超时')
                if self.gate and direction=='-':
                    # Even a direct or redirected export stays private while
                    # neutral. Cache the actual export, never the missed hint.
                    self.preview = (self.committed,self.planned_key,self.started,self.future)
                    self.future = None
                    self.phase,self.key,self.leg = 'hold','-',''
                    return
                if self.gate and direction!=self.planned_key:
                    self.plan(direction)
                    self.source = 'redirect'
                    return
                if self.key!=self.planned_key:
                    # The operator returned to the predicted direction. Keep
                    # the completed result and require another matching sample.
                    require(self.gate and self.source=='miss' and direction==self.planned_key,
                            '预规划方向不符')
                    self.key,self.source = self.planned_key,'hit'
                    return
                self.token = self.planner.publish(self.committed,self.key)
                self.leg = leg
                finite.motor._call(f'stick-load {self.ticket} {self.gate} {self.token} {self.key}')
                now = time.monotonic()
                print('STICK_PLAN',self.profile,'gate',self.gate,'key',self.key,self.source,
                      'plan_ms',round((finished-self.started)*1000),
                      'overlap_ms',round(max(0,min(finished,self.landed_at or 0)-self.started)*1000),
                      'land_to_load_ms',round((now-(self.landed_at or now))*1000),flush=True)
                self.phase = 'checking'
                self.started = now
            else:
                require(time.monotonic()-self.started<45, '单步规划超时')
            return
        if self.phase=='checking':
            require(time.monotonic()-self.started<12, '姿态尚未稳定或轨迹核验超时')
            if self.pause=='speed':
                require(state=='STICK_READY' and
                        (s['stick_ready'] or s.get('stick_speed_pending') is True),'支撑检查已变化')
                if not s['stick_ready']:
                    return
                # Advertise the existing G20 center prompt only after stable.
                self.phase='hold'
                require(finite.motor._call(f'stick-drop {self.ticket} {self.gate} {self.token}')=='OK unloaded',
                        '撤销待执行轨迹失败')
                self.key,self.leg,self.token = '-','',''
                return
            if state=='STICK_READY' and s['stick_ready']:
                self.planner.unlink()
                self.phase='ready'
            return
        require(self.phase=='ready' and state=='STICK_READY','支撑检查已变化')
        if not s['stick_ready'] and s.get('stick_speed_pending') is True:
            self.recheck_speed()
            return
        require(s['stick_ready'], '支撑检查已变化')
        if self.key=='-' and neutral is False:
            return
        if direction!=self.key:
            if self.gate and direction!='-':
                if self.profile.startswith('v4-'):
                    require(finite.motor._call(f'stick-drop {self.ticket} {self.gate} {self.token}')=='OK unloaded',
                            '撤销待执行轨迹失败')
                self.plan(direction)
            return
        # Only an explicitly confirmed, centered operator can enter initial
        # stance. All subsequent steps require fresh non-neutral intent.
        finite.check_outputs(self.isolated)
        finite.emergency.require_clear()
        require(0<=time.monotonic()-self.received<.40, '方向已过期，禁止重发')
        try:
            finite.motor._call(f'stick-go {self.ticket} {self.gate} {self.token} {self.received}')
        except RuntimeError as exc:
            if str(exc)!='ERR stick stability pending':
                raise
            self.recheck_speed()
            return
        self.phase='moving'


def serve(session, path):
    with socket.socket(socket.AF_UNIX,socket.SOCK_STREAM) as listener:
        path.unlink(missing_ok=True)
        listener.bind(str(path))
        listener.listen(1)
        listener.settimeout(.1)
        print('等待 G20 确认', session.profile, flush=True)
        while not session.closed:
            require(time.monotonic()<session.deadline, '未收到新采样，结束遥控，禁止自动恢复')
            try:
                stream,_ = listener.accept()
            except socket.timeout:
                continue
            with stream:
                stream.settimeout(.35)
                try:
                    with stream.makefile('rb') as reader:
                        data=reader.readline(1025)
                    require(data.endswith(b'\n') and len(data)<=1024,'请求格式错误')
                    reply=session.handle(json.loads(data))
                except Exception as exc:
                    stream.sendall(json.dumps(dict(error=str(exc))).encode()+b'\n')
                    raise
                stream.sendall(json.dumps(reply).encode()+b'\n')


@contextmanager
def control_session(profile, isolated=False, *, expected=None):
    """Keep the lock through the final accepted swing, including after EOF."""
    require(profile in PROFILES, '不支持该档位')
    finite.motor.ensure_other_stopped()
    finite.emergency.require_clear()
    with control_lock(exclusive=True):
        require(finite.job.read_state(run_dir()).get('active') is False, '联合任务活动或状态不明')
        current=finite.motor.status()
        session_id, run = expected if expected is not None else (current['stage_session'], current['stage_run'])
        finite.ready(current, session_id, run, 'pair-v2' if profile=='pair-v3' else '15-standard')
        require(current.get('stick_step_revision')==1 and current.get('stick_status_revision')==1
                and PLANNER.is_file(),'需要新版执行器与单步规划器')
        finite.check_outputs(isolated)
        with tempfile.TemporaryDirectory(dir=run_dir()) as tmp, ThreadPoolExecutor(1) as executor:
            planner=Planner(Path(tmp),profile)
            session=Session(profile,current,planner,executor,isolated)
            try:
                yield session
            finally:
                try:
                    if not session.closed:
                        session.close()
                finally:
                    if planner.process:
                        planner.process.kill()
                    executor.shutdown(wait=True)
                    planner.reset()
                    session.wait_park()
                    print('遥控结束。已受理的摆腿可能继续，请核对电机状态。未执行回零或撤力。')


def main():
    parser = argparse.ArgumentParser(description='G20 无吸盘逐步实机，须已独立承托、四足脱附，回零 WAIT')
    parser.add_argument('profile', choices=PROFILES)
    parser.add_argument('--isolated', action='store_true', help='仅限已确认气路硬件物理隔离并停服')
    parser.add_argument('--supported-test', action='store_true', required=True)
    args=parser.parse_args()
    with control_session(args.profile, args.isolated) as session:
        path = run_dir()/'stick.sock'
        try:
            serve(session, path)
        finally:
            path.unlink(missing_ok=True)


if __name__=='__main__':
    main()
