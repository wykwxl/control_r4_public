# 功能与用途：提供按吸盘ID选择的手动命令与独立后台服务管理，不直接控制电机关节。
"""Manual ID-selected CLI and independent service; no motor control imports."""
import argparse
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
import uuid

from .manual_config import CONFIG, IDS, KIND, LABELS, PROJECT, SOCKET, SUCTION, TEMPLATE, UNIT, initialize, load_settings, selected_ids
from .manual_gait import DEFAULT_AFTER_ZERO_SECONDS, GAIT_REVISION, after_zero_seconds
from .protocol import SensorError

if str(PROJECT) not in sys.path:
    sys.path.insert(0, str(PROJECT))
from coordination.ownership import control_lock


def call(action='status', ids=None, settings=None, fields=None):
    if ids is not None:
        with control_lock():
            return _call(action, ids, settings, fields)
    return _call(action, ids, settings, fields)


def _call(action, ids, settings, fields):
    request = dict(action=action, request_id=uuid.uuid4().hex)
    if ids is not None:
        # Check the resident identity before sending any output request.
        current = call()['status']
        if current.get('config_sha256') != settings.sha256:
            raise SensorError('配置文件与后台加载版本不同；未发动作。输出保持，显式重启后台读取新配置')
        if action == 'gait' and current.get('gait_revision') != GAIT_REVISION:
            raise SensorError('当前吸盘后台未加载逐腿换步版本；上传后执行suction service-stop再service-start，未发动作')
        request.update(ids=ids, config_sha256=settings.sha256, project_root=str(PROJECT), config=str(settings.path))
        if fields:
            request.update(fields)
    return exchange(request)


def exchange(request, timeout=None):
    """The optional combined-trial deadline covers the whole reply."""
    deadline = None if timeout is None else time.monotonic()+timeout
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
        client.settimeout(25 if timeout is None else timeout)
        try:
            client.connect(SOCKET)
        except OSError as error:
            raise SensorError('吸盘后台未就绪：先执行 bash sim.sh suction service-start；没有发送泵阀命令') from error
        try:
            client.sendall(json.dumps(request).encode()+b'\n')
            payload = bytearray()
            while b'\n' not in payload and len(payload) < 65536:
                if deadline is not None:
                    remaining = deadline-time.monotonic()
                    if remaining <= 0:
                        raise TimeoutError('吸盘IPC读取超时')
                    client.settimeout(remaining)
                chunk = client.recv(8192)
                if not chunk:
                    break
                payload.extend(chunk)
            if b'\n' not in payload:
                raise ValueError('回复不完整')
            reply = json.loads(payload.split(b'\n', 1)[0])
        except (OSError, ValueError) as error:
            raise SensorError('请求结果未知，未自动重发；先status核对。'+str(error)) from error
    current = reply.get('status', {})
    if (current.get('kind') != KIND or Path(current.get('project_root', '')).resolve() != PROJECT or
            Path(current.get('config', '')).resolve() != CONFIG.resolve()):
        raise SensorError('回复并非本目录的吸盘后台')
    if not reply.get('ok'):
        raise SensorError(reply.get('error', '吸盘请求失败'))
    return reply


def show(current):
    coils = current.get('coils')
    print('吸盘手动模式；电机关节独立控制。', flush=True)
    if current.get('relay_error'):
        print('继电器异常，以下线圈状态仅为历史读回：'+current['relay_error'], flush=True)
    for sid in IDS:
        pressure = current['pressures'][str(sid)]
        value = pressure.get('pressure_kpa')
        valid = pressure.get('valid') and pressure.get('fresh') and not current.get('pressure_monitor_error')
        if valid:
            reading = f'{value:+.1f}kPa（距有效采样{pressure["age_s"]:.2f}s）'
        else:
            reading = '读数无效／陈旧：'+str(pressure.get('error') or current.get('pressure_monitor_error') or '等待新采样')
            if value is not None:
                reading += f'；上次有效={value:+.1f}kPa'
        if coils is None:
            outputs = '泵／阀状态未知'
        else:
            pump, vent = coils[sid//4-1], coils[sid//4+3]
            mode = '冲突：泵阀均ON' if pump and vent else '抽气' if pump else '排气' if vent else '停泵关阀'
            outputs = f'泵CH{sid//4}={"ON" if pump else "OFF"} 阀CH{sid//4+4}={"ON" if vent else "OFF"} [{mode}]'
        print(f'ID{sid:<2} {LABELS[sid]} | {reading} | {outputs}', flush=True)
    if current.get('pressure_monitor_error'):
        print('压力监测线程异常；没有自动切换输出。', flush=True)
    gait = current.get('gait', {})
    target, phase = gait.get('target_id'), gait.get('phase')
    if target is not None:
        print(f'逐腿选择=ID{target} {LABELS[target]}持续排气；其他三泵持续抽气。', flush=True)
        if phase == 'ready':
            print(f'ID{target}近零压稳定且额外等待{gait["after_zero_s"]:g}秒完成；仅为排气就绪提示，移腿前核对其他支撑脚压力。阀继续通电。', flush=True)
        elif phase == 'settling':
            print(f'零压已稳定；额外等待{gait["after_zero_observed_s"]:.1f}/{gait["after_zero_s"]:g}秒，阀继续通电。', flush=True)
        elif phase == 'confirming_zero':
            print(f'已进入±{gait["zero_tolerance_kpa"]:g}kPa，稳定计时{gait["zero_observed_s"]:.1f}/{gait["zero_stable_seconds"]:g}秒。', flush=True)
        else:
            print('排气尚未就绪：'+str(gait.get('reason') or f'等待ID{target}进入±{gait["zero_tolerance_kpa"]:g}kPa'), flush=True)
    elif phase == 'all_pumping':
        print('四脚抽气保持：四泵持续抽气、四阀关闭；等待你明确下发下一条命令，实际吸力请看压力。', flush=True)
    elif phase in ('unconfirmed', 'manual_override'):
        print('逐腿提示：'+str(gait.get('reason')), flush=True)
    print('继电器读回年龄='+str(current.get('relay_age_s'))+'s；压力日志='+current['pressure_log'], flush=True)


def require_linux_root():
    if not sys.platform.startswith('linux') or os.geteuid() != 0:
        raise SensorError('服务操作须在Linux驱动板以root执行')


def service(action):
    require_linux_root()
    if action == 'service-install':
        root = str(PROJECT)
        if any(c in root or c in sys.executable for c in ('\n', '\r', '"', '\\', '%', '$')):
            raise SensorError('项目／Python路径包含不支持的字符')
        initialize()
        load_settings()
        template = (SUCTION/'im6014-suction.service.in').read_text(encoding='utf-8')
        content = template.replace('@ROOT@', root).replace('@PYTHON@', sys.executable)
        destination = Path('/etc/systemd/system')/UNIT
        temporary = destination.with_suffix('.tmp')
        temporary.write_text(content, encoding='utf-8')
        temporary.chmod(0o644)
        temporary.replace(destination)
        subprocess.run(['systemctl', 'daemon-reload'], check=True)
        print('吸盘服务已安装；没有启动、enable或切换泵阀。', flush=True)
        return 0
    if action == 'service-stop':
        subprocess.run(['systemctl', 'stop', UNIT], check=True)
        print('吸盘后台已停止；继电器输出未自动切换。停泵关阀用off，主动排气用vent；电机支撑未改变。', flush=True)
        return 0
    initialize()
    load_settings()
    subprocess.run(['systemctl', 'start', '--no-block', UNIT], check=True)
    deadline = time.monotonic()+25
    while True:
        try:
            show(call()['status'])
            return 0
        except SensorError:
            state = subprocess.run(['systemctl', 'is-active', UNIT], capture_output=True, text=True).stdout.strip()
            if state == 'failed' or time.monotonic() >= deadline:
                subprocess.run(['journalctl', '-u', UNIT, '-n', '35', '--no-pager'])
                raise SensorError('吸盘后台启动未确认；先service-install并查看logs，没有自动切换输出')
            time.sleep(0.3)


def run(arguments=None):
    arguments = sys.argv[1:] if arguments is None else arguments
    if arguments and arguments[0] == 'stage':
        from .stage_cli import run as stage_run
        return stage_run(arguments[1:])
    parser = argparse.ArgumentParser(description='四脚手动吸盘；ID4左前、8右后、12右前、16左后；不联动电机')
    parser.add_argument('action', nargs='?', default='help', choices=('help','doctor','service-install','service-start','service-stop','start','serve','status','watch','prepare','pump','off','vent','gait','logs'))
    parser.add_argument('ids', nargs='*', help='4／8／12／16；gait另接受finish／status／stop')
    parser.add_argument('--interval', type=float, help='watch显示间隔秒数，默认0.5')
    parser.add_argument('--after-zero-seconds', type=float, help='gait单ID近零压稳定后的提示等待，默认2秒；不会定时关闭阀')
    args = parser.parse_args(arguments)
    action = 'service-start' if args.action == 'start' else args.action
    if args.ids and action not in ('pump', 'off', 'vent', 'gait'):
        parser.error('只有gait／pump／off／vent接受传感器ID')
    if args.interval is not None and action != 'watch':
        parser.error('--interval只用于watch')
    if args.after_zero_seconds is not None and not (action == 'gait' and len(args.ids) == 1 and args.ids[0] in ('4', '8', '12', '16')):
        parser.error('--after-zero-seconds只用于gait单ID；不会改变持续通电策略')
    if action == 'help':
        print('bash sim.sh suction stage prepare/attach/release/status/watch/cancel   独立吸盘分段，不驱动电机')
        print('bash sim.sh suction service-install   安装独立后台，不自启、不切输出')
        print('bash sim.sh suction service-start     启动监测，读回当前状态，不切输出')
        print('bash sim.sh suction prepare           四阀关闭、四泵持续抽气；等你明确下发gait 4才切单腿')
        print('bash sim.sh suction gait 4            ID4持续排气、其他三泵持续抽气；可选择8／12／16')
        print('下一条gait 8连续下发4恢复抽气、8开始排气；不等待4抽气完成，阀持续至下条命令。')
        print('gait finish：四泵持续抽气；gait status：只读；gait stop：四泵四阀OFF。')
        print('gait立即返回；watch显示零压稳定0.6秒＋额外2秒提示，不自动移腿或关闭阀。')
        print('bash sim.sh suction pump 4 [8 12 16]  关闭所选阀，再启动所选泵；持续抽气')
        print('bash sim.sh suction off 4 [8 12 16]   停所选泵、关闭所选阀；压力可能仍为负')
        print('bash sim.sh suction vent 4 [8 12 16]  停所选泵，再开所选阀；持续排气')
        print('pump／off／vent可用all，只写所选吸盘；gait设置四脚配合状态。不按压力自动切换输出。')
        print('bash sim.sh suction status / watch / logs / doctor')
        print('bash sim.sh suction service-stop      只停止后台，继电器保持原输出，不等于off或vent')
        return 0
    if action == 'doctor':
        path = CONFIG if CONFIG.exists() else TEMPLATE
        settings = load_settings(path)
        print('配置='+str(path)+'；首次启动时只创建runtime/suction/hardware.json，不写电机零位。')
        print('传感器='+settings.sensor.port+f'/{settings.sensor.baud}；继电器='+settings.relay.port+f'/{settings.relay.baud}/ID{settings.relay.slave}')
        for sid in IDS:
            print(f'ID{sid} {LABELS[sid]}：泵CH{sid//4}、阀CH{sid//4+4}，COM+NO，通电排气')
        print('退出策略=preserve_outputs；未打开串口。')
        return 0
    if action == 'logs':
        return subprocess.call(['journalctl', '-u', UNIT, '-n', '100', '--no-pager'])
    if action.startswith('service-'):
        if action == 'service-stop':
            return service(action)
        with control_lock():
            return service(action)
    if action == 'serve':
        if not sys.platform.startswith('linux'):
            raise SensorError('后台须在Linux驱动板运行')
        initialize()
        from .manual_runtime import serve
        return serve(load_settings())
    if action == 'status':
        show(call()['status'])
        return 0
    if action == 'watch':
        interval = 0.5 if args.interval is None else args.interval
        if not math.isfinite(interval) or not 0.2 <= interval <= 10:
            parser.error('显示间隔须为0.2～10秒')
        print('Ctrl+C仅退出显示；泵阀和电机保持原状态。', flush=True)
        while True:
            show(call()['status'])
            time.sleep(interval)
    if action == 'prepare':
        reply = call('gait', [], load_settings(), dict(target='finish', after_zero_s=DEFAULT_AFTER_ZERO_SECONDS))
        print('吸盘准备输出已读回确认：四阀关闭、四泵持续抽气，不自动结束或换腿。', flush=True)
        print('人工确认压力后执行bash sim.sh suction gait 4开始单腿切换；本命令不操作电机关节。', flush=True)
        show(reply['status'])
        return 0
    if action == 'gait':
        if len(args.ids) != 1 or args.ids[0] not in ('4', '8', '12', '16', 'finish', 'status', 'stop'):
            parser.error('gait选择单个4／8／12／16，或finish／status／stop')
        step = args.ids[0]
        if step == 'status':
            show(call()['status'])
            return 0
        settings = load_settings()
        if step == 'stop':
            reply = call('off', list(IDS), settings)
            print('gait stop：四泵四阀OFF；这不等于压力已回零。', flush=True)
        else:
            target = 'finish' if step == 'finish' else int(step)
            wait_seconds = after_zero_seconds(DEFAULT_AFTER_ZERO_SECONDS if args.after_zero_seconds is None else args.after_zero_seconds)
            reply = call('gait', [] if target == 'finish' else [target], settings,
                         dict(target=target, after_zero_s=wait_seconds))
            print('逐腿输出切换已读回确认；未等待新支撑杯抽气完成，阀不按秒数自动关闭。', flush=True)
            print('命令已返回，使用bash sim.sh suction watch查看排气就绪和各支撑脚压力。', flush=True)
        show(reply['status'])
        return 0
    ids = selected_ids(args.ids)
    settings = load_settings()
    reply = call(action, ids, settings)
    print('继电器写后读回确认：'+action+' '+','.join(map(str, ids))+'；保持到下一条命令，压力响应请看反馈。', flush=True)
    show(reply['status'])
    return 0


def main(arguments=None):
    try:
        return run(arguments)
    except KeyboardInterrupt:
        print('已退出客户端；已提交动作可能已执行，未自动重发／撤销。用status核对，电机状态不变。', flush=True)
        return 130
    except (SensorError, OSError, ValueError, subprocess.CalledProcessError) as error:
        print('吸盘手动控制：'+str(error), file=sys.stderr, flush=True)
        return 1
