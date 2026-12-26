#!/usr/bin/env python3
# 功能与用途：提供R5公共电机命令及各步态入口，管理独立配置、服务和通信地址并复用共用执行器。
"""R5 family client. Separate config/service/socket; same native support core."""
import argparse
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import time

ROOT=Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0,str(ROOT))
from coordination.ownership import control_lock
from controllers.r5 import emergency
from controllers.r5.config_path import PERSISTENT_CONFIG, hardware_config
CONFIG=hardware_config(ROOT)
BINARY=ROOT/'build/R5/r5ctl'
UNIT='im6014-r5-servo.service'
R4_UNIT='im6014-r4-servo.service'
SOCKET='/run/im6014-R5.sock' if os.geteuid()==0 else f'/tmp/im6014-R5-{os.getuid()}.sock'
MODEL_SHA='e11302b42176e7435dc8ac38ef3e0ca4d3bd15c65b4b79d1d9c44b94d43b6321'
MODEL=ROOT/'embedded_sim/r5/models/climb_robot_r4_1_torque20.xml'
VERSION='R5_2-1'


def adapter(version=VERSION):
    if version not in ('R5_1','R5_2','R5_2-1'):raise RuntimeError('未知R5步态')
    spec=importlib.util.spec_from_file_location('r5_'+version.replace('-','_')+'_adapter',ROOT/'embedded_sim/r5'/version/'adapter.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module);return module


def initialize():
    if CONFIG==PERSISTENT_CONFIG:
        if CONFIG.parent.is_symlink() or CONFIG.is_symlink() or not CONFIG.is_file():
            raise RuntimeError('板端保护配置缺失或路径异常，请核对 '+str(CONFIG))
        return
    CONFIG.parent.mkdir(parents=True,exist_ok=True)
    if not CONFIG.exists():
        with CONFIG.open('x',encoding='utf-8') as stream:
            stream.write((ROOT/'config_templates/r5_hardware.conf.example').read_text(encoding='utf-8'))
        print('已创建R5独立待标定配置；端口未绑定、方向/零位未确认，没有复制R4标定。',flush=True)


def config_values():
    initialize()
    return dict(line.split('=',1) for line in CONFIG.read_text(encoding='utf-8').splitlines() if line and not line.startswith('#') and '=' in line)


def call(text):
    if text not in ('status','hold','stop','q'):
        emergency.require_clear()
        with control_lock():
            return _call(text)
    return _call(text)


def _call(text):
    with tempfile.TemporaryDirectory(prefix='r5-client-',dir='/tmp') as folder:
        with socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM) as client:
            client.bind(str(Path(folder)/'s'));client.settimeout(2);client.sendto(text.encode(),SOCKET)
            reply=client.recv(32768).decode()
    if not reply.startswith('OK'):raise RuntimeError(reply)
    return reply


def status():return json.loads(call('status').split('\n',1)[1])


def require_family(current):
    if current.get('model_family')!='R5' or current.get('model_sha256')!=MODEL_SHA or Path(current.get('config','')).resolve()!=CONFIG.resolve():
        raise RuntimeError('后台不是当前R5模型/独立配置；未发送动作')


def require_fault_policy(current):
    if current.get('support_control_revision',0)<8 or not current.get('runtime_fault_hold_supported'):
        raise RuntimeError('运行中的R5后台仍是旧版，尚未加载版本8运行异常保持策略；当前控制未更改。承托后显式service-stop、板端hw build并service-start')


def ensure_other_stopped():
    result=subprocess.run(['systemctl','is-active',R4_UNIT],capture_output=True,text=True)
    if result.stdout.strip() in ('active','activating','deactivating','reloading'):
        raise RuntimeError('R4服务仍在使用机器。承托并显式R4 hw service-stop后才能启动R5；不会自动停止R4')


def require_binary(require_fault_hold=True, *, require_startup_guard=False):
    if not BINARY.is_file():raise RuntimeError('缺少R5程序；请先在板端执行 bash sim.sh R5 hw build')
    caps=subprocess.run([str(BINARY),'capabilities'],capture_output=True,text=True,check=True,cwd=ROOT)
    values=json.loads(caps.stdout)
    if values.get('model_family')!='R5' or values.get('model_sha256')!=MODEL_SHA or hashlib.sha256(MODEL.read_bytes()).hexdigest()!=MODEL_SHA:
        raise RuntimeError('R5程序/当前XML身份不符，未打开串口')
    if not {'R5_1','R5_2','R5_2-1'}.issubset(values.get('supported_gaits',[])):
        raise RuntimeError('R5程序尚未包含三套步态（含R5_1）；先在板端明确R5 hw build，未打开串口')
    if require_fault_hold and (values.get('support_control_revision',0)<8 or not values.get('runtime_fault_hold_supported')):
        raise RuntimeError('R5程序尚未包含版本8运行异常保持策略；先承托并停止服务，在板端明确R5 hw build后再启动；未打开串口')
    if require_startup_guard and values.get('motor_estop_revision',0)<1:
        raise RuntimeError('R5程序缺少电机软急停保护，请在维护窗口重新构建r5ctl，未打开串口')
    if require_startup_guard and (values.get('r5_startup_turn_guard_revision',0)<3 or values.get('r5_startup_guard_axes')!=16):
        raise RuntimeError('R5程序缺少16轴启动保护（revision 3），请在维护窗口重新构建r5ctl，未打开串口')


def show(value):
    require_family(value)
    print(f"{value['version']} state={value['state']} 误差={value['error_deg']:.3f}deg 周期={value['dt_ms']:.2f}ms",flush=True)
    if value.get('fault_hold'):
        print('FAULT_HOLD：'+value.get('fault_reason','')+'；动作冻结，可通信通道继续控制，失联通道无法保证支撑。',flush=True)
        print('通道可用='+str(value.get('channel_available'))+'；反馈新鲜='+str(value.get('feedback_fresh_channels'))+'；失联轴以下角度为历史值。严重电机保护仍可全机STOP。',flush=True)
    for key in ('q_deg','target_deg','torque_nm','load_nm'):print(key+'='+', '.join(f'{x:.3f}' for x in value[key]),flush=True)
    if value.get('manual_diagnostic_active'):
        released=value.get('released_joints',[]);relocking=value.get('relocking_joints',[])
        print('  当前释放：'+(' '.join(f'J{j+1}' for j,x in enumerate(released) if x) or '无')+'；其余轴保留原支撑目标。',flush=True)
        if any(relocking):print('  当前角度锁回中：'+' '.join(f'J{j+1}' for j,x in enumerate(relocking) if x),flush=True)
        for j,x in enumerate(released):
            if x:print(f"  J{j+1} 相对本次释放={value['release_delta_deg'][j]:+.3f}deg；发送Kp/Kd/力矩=0。",flush=True)


def watch(finish=False,startup=False):
    print('Ctrl+C仅退出显示，后台继续保持；全机卸力使用 R5 hw service-stop。',flush=True)
    deadline=time.monotonic()+40
    try:
        while True:
            try:value=status()
            except OSError:
                if not startup or time.monotonic()>deadline:raise RuntimeError('R5后台未就绪；查看R5 hw logs')
                state=subprocess.run(['systemctl','is-active',UNIT],capture_output=True,text=True).stdout.strip()
                if state=='failed':
                    subprocess.run(['journalctl','-u',UNIT,'-n','40','--no-pager']);return 1
                time.sleep(.5);continue
            if startup:require_fault_policy(value)
            startup=False;show(value)
            if value.get('request_error'):raise RuntimeError('后台保持，动作请求未完成：'+value['request_error'])
            if finish and value.get('ready'):return 0
            time.sleep(.5)
    except KeyboardInterrupt:return 0


def build():
    # Explicit action only. Never compile from home/run/start/calibration.
    destination=ROOT/'build/R5'
    subprocess.run(['cmake','-S',str(ROOT/'embedded_sim/r5'),'-B',str(destination),'-DCMAKE_BUILD_TYPE=Release'],check=True)
    subprocess.run(['cmake','--build',str(destination),'-j',os.environ.get('IM6014_JOBS','4')],check=True)


def require_preparation_idle():
    ensure_other_stopped()
    try:status()
    except OSError:return
    raise RuntimeError('R5后台仍在控制机器；承托并显式service-stop后再编译/准备轨迹，避免占用实时控制资源')


def prepare_plans(direction=None,cycles=None,selector='R5',steps=None):
    for version in ('R5_1','R5_2','R5_2-1') if selector=='R5' else (selector,):
        api=adapter(version)
        if direction and direction not in api.DIRECTIONS:raise RuntimeError(version+'不支持所选方向')
        for action in (direction,) if direction else api.DIRECTIONS:
            requested=steps if version=='R5_1' else cycles
            for count in (requested,) if requested is not None else api.COUNTS:
                path=api.prepared(action,count,generate=True);print('已准备 '+str(path),flush=True)
                if action=='forward' and count==(4 if version=='R5_1' else 2):
                    default=ROOT/'trajectories'/version/'gait.csv';default.parent.mkdir(parents=True,exist_ok=True)
                    shutil.copy2(path,default);shutil.copy2(Path(str(path)+'.manifest.json'),Path(str(default)+'.manifest.json'))


def bind_ports(paths):
    try:status()
    except OSError:pass
    else:raise RuntimeError('后台运行时不能修改端口；先承托并R5 hw service-stop')
    prior=CONFIG.read_bytes();updated=prior
    for leg,path in zip(('front_left','front_right','rear_left','rear_right'),paths):
        if not path.startswith('/dev/serial/by-id/') or any(c.isspace() for c in path):raise RuntimeError('端口须为完整/dev/serial/by-id路径')
        pattern=rb'(?m)^port_'+leg.encode()+rb'=[^\r\n]*'
        if len(re.findall(pattern,updated))!=1:raise RuntimeError('端口配置键不唯一')
        updated=re.sub(pattern,lambda _:('port_'+leg+'='+path).encode(),updated)
    if len(set(str(Path(p).resolve()) for p in paths))!=4:raise RuntimeError('四路端口不得重复')
    backup=CONFIG.with_name('hardware.before_bind_'+str(time.time_ns())+'.conf');backup.write_bytes(prior)
    temporary=CONFIG.with_suffix('.tmp');temporary.write_bytes(updated);temporary.replace(CONFIG)
    print('已绑定R5端口；方向和零位仍需实测确认，未使能。',flush=True)


def require_installed_config():
    if CONFIG!=PERSISTENT_CONFIG:return
    installed=subprocess.check_output(['systemctl','show',UNIT,'-p','ExecStart','--value'],text=True)
    if not re.search(r'(?<!\S)--config\s+"?'+re.escape(str(CONFIG))+r'"?(?=\s|;|$)',installed):
        raise RuntimeError('已安装的R5服务尚未指向保护配置；停止服务后执行 R5 hw protect-config')


def protect_config():
    import fcntl
    global CONFIG
    if os.geteuid()!=0:raise RuntimeError('保护实机配置需要板端root')
    ensure_other_stopped()
    state=subprocess.check_output(['systemctl','show',UNIT,'-p','MainPID','-p','ActiveState'],text=True)
    values=dict(line.split('=',1) for line in state.splitlines() if '=' in line)
    if values.get('MainPID')!='0' or values.get('ActiveState') not in ('inactive','failed'):
        raise RuntimeError('请在承托后先停止R5服务')
    require_binary(require_startup_guard=True)
    with os.fdopen(os.open(SOCKET+'.lock',os.O_CREAT|os.O_WRONLY|os.O_NOFOLLOW,0o600),'wb') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if PERSISTENT_CONFIG.parent.is_symlink() or PERSISTENT_CONFIG.is_symlink():
            raise RuntimeError('保护配置位置存在符号链接')
        source=PERSISTENT_CONFIG if PERSISTENT_CONFIG.exists() else ROOT/'runtime/R5/hardware.conf'
        if not source.is_file():raise RuntimeError('找不到已标定的R5配置 '+str(source))
        if source!=PERSISTENT_CONFIG:
            payload=source.read_bytes()
            PERSISTENT_CONFIG.parent.mkdir(mode=0o755,parents=True,exist_ok=True)
            with tempfile.NamedTemporaryFile(prefix='.hardware-',dir=PERSISTENT_CONFIG.parent,delete=False) as stream:
                pending=Path(stream.name)
                stream.write(payload)
            try:
                pending.chmod(source.stat().st_mode & 0o777)
                subprocess.run([str(BINARY),'validate','--config',str(pending),'--gait',VERSION],cwd=ROOT,check=True)
                with pending.open('rb') as saved:
                    os.fsync(saved.fileno())
                os.link(pending,PERSISTENT_CONFIG)
                directory=os.open(PERSISTENT_CONFIG.parent,os.O_RDONLY|os.O_DIRECTORY)
                try:
                    os.fsync(directory)
                finally:
                    os.close(directory)
            finally:
                pending.unlink(missing_ok=True)
            if PERSISTENT_CONFIG.read_bytes()!=payload:raise RuntimeError('保护配置写入校验失败')
        else:
            subprocess.run([str(BINARY),'validate','--config',str(source),'--gait',VERSION],cwd=ROOT,check=True)
        CONFIG=PERSISTENT_CONFIG
        service('service-install')
        require_installed_config()
        print(f'R5板端保护配置 {CONFIG}\nSHA-256 {hashlib.sha256(CONFIG.read_bytes()).hexdigest()}',flush=True)


def service(action):
    if action=='logs':return subprocess.call(['journalctl','-u',UNIT,'-n','100','--no-pager'])
    if os.geteuid()!=0:raise RuntimeError('服务操作需要板端root')
    if action=='service-stop':
        subprocess.run(['systemctl','stop',UNIT],check=True);print('已停止R5服务并尝试STOP；失联轴是否撤力无法由软件确认。');return 0
    if action=='service-install':
        require_binary(require_startup_guard=True)
        if any(c in str(ROOT) for c in ('\n','\r','"','\\','%','$')):raise RuntimeError('不支持的项目路径')
        # Installation does not enable boot/start or require fabricated zeroes.
        text=(ROOT/'controllers/r5/im6014-r5-servo.service.in').read_text(encoding='utf-8')
        text=text.replace('@ROOT@',str(ROOT)).replace('@PYTHON@',sys.executable).replace('@CONFIG@',str(CONFIG))
        Path('/etc/systemd/system',UNIT).write_text(text,encoding='utf-8')
        subprocess.run(['systemctl','daemon-reload'],check=True)
        print('R5服务已安装；未启动，未设开机启动；启动前校验现有R5标定。');return 0
    if action=='service-start':
        ensure_other_stopped();require_binary(require_startup_guard=True);require_installed_config()
        subprocess.run([str(BINARY),'validate','--config',str(CONFIG),'--gait',VERSION],cwd=ROOT,check=True)
        subprocess.run(['systemctl','start','--no-block',UNIT],check=True)
        return watch(finish=True,startup=True) if sys.stdout.isatty() else 0
    raise RuntimeError('unknown R5 service action')


def main(arguments=None):
    parser=argparse.ArgumentParser(description='R5共用标定；R5_1单腿、R5_2直行抗内折、R5_2-1多方向动作')
    parser.add_argument('--selector',default='R5',choices=('R5','R5_1','R5_2','R5_2-1'))
    parser.add_argument('action',nargs='?',default='help')
    parser.add_argument('joints',nargs='*',help='release/lock指定J1..J16；lock all恢复全部释放轴')
    parser.add_argument('--cycles',type=int,choices=(1,2,4,6,8,12))
    parser.add_argument('--steps',type=int,help='仅R5_1：单腿摆动次数，默认4次一轮')
    parser.add_argument('--lift70',action='store_true',help='仅R5_1 hw stage prepare/start：70°单足试验档')
    parser.add_argument('--direction',choices=('forward','backward','left','right'))
    parser.add_argument('--ch1');parser.add_argument('--ch2');parser.add_argument('--ch3');parser.add_argument('--ch4')
    parser.add_argument('--no-watch',action='store_true')
    parser.add_argument('--confirm-supported',action='store_true',help='仅用于现场核对后复位电机软急停')
    parser.add_argument('--supported-test',action='store_true',help='仅双足分段：独立承托且吸盘已脱附/OFF')
    parser.add_argument('--lift-angle-deg',type=int,choices=(35,60),help='仅双足prepare/start：J2参考幅值，默认35°')
    parser.add_argument('--j1-swing-deg',type=int,choices=(25,40),help='仅双足prepare/start：J1摆动幅值，默认40°')
    parser.add_argument('--timing',choices=('g2',),help='仅双足prepare/start：G2半周期4.5秒，J2 60°/J1 25°')
    parser.add_argument('--json',action='store_true',help='仅双足分段status的完整JSON')
    args=parser.parse_args(arguments);action=args.action.lower()
    if args.lift70 and action!='stage':raise RuntimeError('--lift70仅用于R5_1 hw stage prepare/start')
    if args.confirm_supported and action!='emergency-reset':
        raise RuntimeError('--confirm-supported 仅用于 emergency-reset')
    if action in ('stage','biped') and args.joints and args.joints[0] in ('start','next','continue'):
        emergency.require_clear()
    if action=='biped':
        if args.selector not in ('R5','R5_2-1'):raise RuntimeError('双足使用R5 hw biped或R5_2-1 hw biped独立入口')
        if args.steps is not None or args.direction or any((args.ch1,args.ch2,args.ch3,args.ch4)):
            raise RuntimeError('双足分段不使用单足计数/方向/端口参数')
        command=[sys.executable,str(ROOT/'scripts/r5_biped_control.py'),*args.joints]
        if args.cycles is not None:command+=['--cycles',str(args.cycles)]
        if args.lift_angle_deg is not None:command+=['--lift-angle-deg',str(args.lift_angle_deg)]
        if args.j1_swing_deg is not None:command+=['--j1-swing-deg',str(args.j1_swing_deg)]
        if args.timing is not None:command+=['--timing',args.timing]
        if args.no_watch:command+=['--no-watch']
        if args.supported_test:command+=['--supported-test']
        if args.json:command+=['--json']
        os.execv(command[0],command)
        return 0
    if args.supported_test or args.json or any(value is not None for value in (args.lift_angle_deg,args.j1_swing_deg,args.timing)):
        raise RuntimeError('--supported-test/--json/--lift-angle-deg/--j1-swing-deg/--timing目前仅用于独立biped子命令')
    if action=='stage':
        if args.selector!='R5_1':raise RuntimeError('分段入口仅用于R5_1 hw stage')
        if args.cycles is not None or args.direction or any((args.ch1,args.ch2,args.ch3,args.ch4)):raise RuntimeError('分段前进只使用stage子命令及--steps，不使用方向/周期/端口参数')
        command=[sys.executable,str(ROOT/'scripts/r5_stage_control.py'),*args.joints]
        if args.steps is not None:command+=['--steps',str(args.steps)]
        if args.lift70:command+=['--lift70']
        if args.no_watch:command+=['--no-watch']
        os.execv(command[0],command)
        return 0
    action={'w':'run','s':'back','a':'left','d':'right','start':'home'}.get(action,action)
    allowed={'emergency-stop','emergency-status','emergency-reset','help','build','deploy','prepare-gaits','prepare','ports','bind','check','zero','validate','home','hold','stop','status','watch','run','back','left','right','release','lock','protect-config','service-install','service-start','service-stop','logs'}
    if action not in allowed:raise RuntimeError('未知R5指令')
    if args.joints and action not in ('release','lock'):raise RuntimeError('关节参数只用于release/lock')
    if args.cycles and action not in ('run','back','left','right','prepare-gaits'):raise RuntimeError('--cycles只用于动作或prepare-gaits')
    if args.steps is not None and (args.selector!='R5_1' or action not in ('run','left','right','prepare-gaits')):raise RuntimeError('--steps只用于R5_1 run/left/right/prepare-gaits')
    if args.steps is not None and not 1<=args.steps<=1000000:raise RuntimeError('--steps须为1～1000000次单腿摆动')
    if args.selector=='R5_1' and args.cycles is not None:raise RuntimeError('R5_1按单腿摆动次数使用--steps，不使用--cycles')
    if args.selector=='R5_1' and action=='back':raise RuntimeError('本R5_1包没有单腿后退规划；现有对角后退选择R5_2-1')
    if args.direction and action!='prepare-gaits':raise RuntimeError('--direction只用于prepare-gaits')
    if any((args.ch1,args.ch2,args.ch3,args.ch4)) and action!='bind':raise RuntimeError('--ch1..4只用于bind')
    if args.selector=='R5_2' and action in ('back','left','right'):raise RuntimeError('R5_2只有直行；后退/左右转选择R5_2-1')
    if args.selector=='R5_2-1' and args.cycles in (6,12):raise RuntimeError('R5_2-1周期数支持1/2/4/8；R5_2直行额外支持6/12')
    if args.selector=='R5' and action=='prepare-gaits' and (args.cycles or args.direction):raise RuntimeError('指定方向/计数时请选择具体步态；R5默认准备三套全部常用缓存')
    if action in ('release','lock'):
        emergency.require_clear()
        if args.selector!='R5':raise RuntimeError('逐关节释放使用公共入口：bash sim.sh R5 hw release J1 [J2]')
        path=ROOT/'diagnostics/r5_joint_diagnostic.py'
        os.execv(sys.executable,[sys.executable,str(path),action,*args.joints])
    if action=='help':
        print('电机软急停 emergency-stop，查锁 emergency-status；现场排险后 emergency-reset --confirm-supported 只复位')
        print('R5公共：hw build/deploy/ports/bind/check/zero/validate/service-install/service-start/home/hold/status/watch/stop/service-stop/logs')
        print('R5_1单腿：hw run/left/right [--steps N]，默认4次单腿摆动一轮；无后退，不联动吸盘。')
        print('R5_1分段前进：hw stage prepare/start [--steps N] [--lift70]；stage status/next/watch/hold。独立承托下验证电机，只在合法边界继续。')
        print('独立双足：R5 hw biped prepare/start --cycles 2|4|8 [--lift-angle-deg 35|60] [--j1-swing-deg 25|40] [--timing g2]；biped next/status/watch/hold。start/next须--supported-test；本入口仅电机，吸盘联动使用combined-biped。')
        print('R5_2-1动作：hw run/back/left/right [--cycles 1|2|4|8]；w/s/a/d为命令别名。每条独立执行，结束保持。')
        print('R5_2直行：hw run [--cycles 1|2|4|6|8|12]，默认2；8秒周期，J4抗内折/落脚调平，无后退转向。')
        print('hw prepare-gaits [--direction ...]：R5_1用--steps N，对角步态用--cycles N；运行从不编译或生成。')
        print(f'当前配置 {CONFIG}；服务 im6014-r5-servo.service。protect-config 将现有实机配置保护到板端项目目录外。')
        print('转向计数：R5_1用--steps，R5_2-1用--cycles；实机无航向闭环或固定90度保证。仿真PD/重力前馈及20Nm未复制到实机。')
        print('手动诊断：R5 hw release J1 [J2 J4]；只释放指定轴，其他轴保留原支撑目标，不生成角度动作。')
        print('当前角度锁回：R5 hw lock J1 [J2] 或 lock all；停稳后1秒恢复增益。lock all并home完成后再运行步态。')
        return 0
    os.chdir(ROOT)
    if action=='emergency-stop':
        result=emergency.engage()
        print(result['message'])
        return 0 if result['ok'] else 1
    if action=='emergency-status':
        result=emergency.status()
        print(json.dumps(result))
        return 1 if result['latched'] is None else 0
    if action=='emergency-reset':
        emergency.reset(args.confirm_supported)
        print('已解除电机软急停锁，未启动电机、未回零、未恢复任务。')
        return 0
    if action in ('service-stop','logs'):return service(action)
    if action in ('prepare','service-start','home','run','back','left','right'):
        emergency.require_clear()
    if action=='protect-config':
        with control_lock(exclusive=True):
            protect_config()
        return 0
    initialize()
    if action=='build':require_preparation_idle();build();return 0
    if action=='deploy':require_preparation_idle();build();prepare_plans(selector=args.selector);return 0
    if action=='prepare-gaits':require_preparation_idle();prepare_plans(args.direction,args.cycles,args.selector,args.steps);return 0
    if action=='ports':
        for p in sorted(Path('/dev/serial/by-id').glob('*')):print(str(p)+' -> '+str(p.resolve()))
        return 0
    if action=='bind':
        paths=[args.ch1,args.ch2,args.ch3,args.ch4]
        if not all(paths):raise RuntimeError('bind需要--ch1、--ch2、--ch3、--ch4')
        with control_lock():
            bind_ports(paths)
        return 0
    if action=='prepare':
        require_installed_config()
        require_binary(require_startup_guard=True)
        ensure_other_stopped()
        values=config_values()
        for leg in ('front_left','front_right','rear_left','rear_right'):
            port=Path(values['port_'+leg]);deadline=time.monotonic()+30
            while not port.exists():
                if time.monotonic()>deadline:raise RuntimeError('等待端口超时：'+str(port))
                time.sleep(.25)
            latency=Path('/sys/bus/usb-serial/devices')/port.resolve().name/'latency_timer'
            if latency.exists():latency.write_text('1')
        return 0
    if action.startswith('service-'):
        with control_lock():
            return service(action)
    if action in ('status','watch'):
        if action=='status':show(status());return 0
        return watch()
    try:current=status()
    except OSError:current=None
    if current is not None:
        require_family(current)
        if action not in ('stop','hold'):require_fault_policy(current)
    if action in ('run','back','left','right'):
        if args.selector not in ('R5_1','R5_2','R5_2-1'):raise RuntimeError('选择动作步态：R5_1、R5_2或R5_2-1 hw run')
        if current is None:raise RuntimeError('先标定并启动R5共用后台，运行指令不自动使能')
        if not current.get('ready'):raise RuntimeError('当前动作未结束；等待或显式hold')
        if args.selector not in current.get('supported_gaits',[]):raise RuntimeError('后台尚未支持所选R5步态；先承托、service-stop、R5 hw build并重启')
        direction={'run':'forward','back':'backward','left':'left','right':'right'}[action]
        count=(args.steps or 4) if args.selector=='R5_1' else args.cycles or (1 if action in ('left','right') else 2)
        path=adapter(args.selector).prepared(direction,count,generate=False)
        print(call(f'run-gait {args.selector} {count} {path}'),flush=True)
        return watch(finish=True) if sys.stdout.isatty() and not args.no_watch else 0
    if current is not None and action in ('home','hold','stop'):
        if action=='home':
            guard=current.get('startup_encoder_turn')
            if not isinstance(guard,dict) or guard.get('revision',0)<3 or guard.get('axis_count')!=16:
                raise RuntimeError('当前电机后台未加载16轴启动保护，拒绝回零。请在维护窗口更新后台')
        print(call(action),flush=True)
        return watch(finish=True) if action!='stop' and sys.stdout.isatty() and not args.no_watch else 0
    if current is not None and action in ('check','zero'):raise RuntimeError('后台正在保持；先承托并service-stop后采集')
    require_binary(require_fault_hold=action!='stop',require_startup_guard=action in ('check','home','hold'))
    if action in ('check','zero','home','hold','stop'):ensure_other_stopped()
    command=[str(BINARY),action,'--config',str(CONFIG),'--gait',VERSION]
    if action in ('home','hold'):command+=['--socket',SOCKET]
    if action=='stop':
        os.execv(command[0],command)
    with control_lock():
        os.execv(command[0],command)


if __name__=='__main__':
    try:sys.exit(main())
    except KeyboardInterrupt:print('已退出显示；后台状态不变。卸力用R5 hw service-stop。');sys.exit(130)
    except (OSError,ValueError,RuntimeError,subprocess.CalledProcessError) as error:
        print('R5硬件：'+str(error),file=sys.stderr);sys.exit(1)
