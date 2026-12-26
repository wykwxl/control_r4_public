# 功能与用途：提供R4电机命令、配置、编译准备和systemd服务管理，通过常驻执行器操作硬件。
"""R4 hardware client/service tools. No hardware is accessed by import or help."""
import argparse
import csv
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import platform
import re
import shutil
import signal
import socket
import stat
import subprocess
import sys
import tempfile
import time

ROOT=Path(__file__).resolve().parents[2]
SELECTOR=os.environ.get('IM6014_R4_VERSION','R4_1')
if SELECTOR not in ('R4','R4_1','R4_2','R4_2-1'):raise RuntimeError('Unknown R4 release: '+SELECTOR)
# R4 names the shared client. Reuse the existing backend
# build/startup default; common IPC commands never select or replace a gait.
VERSION='R4_1' if SELECTOR=='R4' else SELECTOR
UNIT='im6014-r4-servo.service'
BINARY=ROOT/'build'/('R4_1' if VERSION=='R4_2-1' else VERSION)/'r4ctl'
# One physical robot: every gait selector uses the existing calibrated file.
CONFIG=ROOT/'runtime/R4_1/hardware.conf'
SOCKET=os.environ.get('IM6014_R4_SOCKET','/run/im6014-R4_1.sock' if os.geteuid()==0 else f'/tmp/im6014-R4_1-{os.getuid()}.sock')
LEGS=('front_left','front_right','rear_left','rear_right')
MOTOR_IDS=(1,2,3,4,1,2,3,4,5,6,7,8,5,6,7,8)
SERIAL_BY_ID=Path('/dev/serial/by-id')
BACKWARD_PROFILE='BACKWARD_V1_J140_A090_J4_HOME_HOLD'
ACTION_PROFILE='V1_1_WSAD_J140_A090_J4_HOME_HOLD'
MOVEMENT_ACTIONS=('run','back','left','right')


def action_source_key():
    source=ROOT/'embedded_sim/r4/R4_2'
    profile=source/'action_profile'
    files=sorted([*profile.joinpath('src').rglob('*.cpp'),*profile.joinpath('src').rglob('*.hpp'),
                  *profile.joinpath('include').rglob('*.hpp'),source/'src/hardware_turn_export.cpp'])
    identities=''.join(path.relative_to(source).as_posix()+':'+hashlib.sha256(path.read_bytes()).hexdigest()+'\n' for path in files)
    return hashlib.sha256(identities.encode()).hexdigest()

def initialize():
    CONFIG.parent.mkdir(parents=True,exist_ok=True)
    if not CONFIG.exists():
        with CONFIG.open('x') as out:
            out.write((ROOT/'config_templates/r4_1_hardware.conf.example').read_text())
        print(f'已创建两步态共用的待标定配置={CONFIG}；没有复用旧双足零位。',flush=True)

def selected_versions():
    return ('R4_1','R4_2') if SELECTOR=='R4' else (VERSION,)

def build():
    # Only explicit build/deploy actions may invoke a compiler.
    for version in selected_versions():
        subprocess.run(['bash',str(ROOT/'sim.sh'),'R4_1' if version=='R4_2-1' else version,'build'],check=True)


def antifold_adapter():
    path=ROOT/'embedded_sim/r4/R4_2/R4_2-1/adapter.py'
    spec=importlib.util.spec_from_file_location('r4_2_1_adapter',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module

def require_binary(path,version=None):
    if not path.is_file() or not os.access(path,os.X_OK):
        selector=version or SELECTOR
        raise RuntimeError(f'缺少可执行程序：{path}；运行命令不会自动编译。请先执行 bash sim.sh {selector} hw deploy')
    return path


def require_support_binary(path):
    require_binary(path)
    result=subprocess.run([str(path),'capabilities'],cwd=ROOT,capture_output=True,text=True)
    try:
        capabilities=json.loads(result.stdout) if result.returncode==0 else {}
        revision=capabilities.get('support_control_revision',0)
    except (ValueError,TypeError,AttributeError):revision=0;capabilities={}
    if revision<8 or not capabilities.get('runtime_fault_hold_supported'):
        raise RuntimeError('原生程序尚未包含版本8的运行异常保持策略；先承托并停止服务，再在板端执行 bash sim.sh R4 hw build，随后重新启动。不会自动编译或使能')
    return capabilities


def require_support_status(current):
    if current.get('support_control_revision',0)<8 or not current.get('runtime_fault_hold_supported'):
        raise RuntimeError('当前运行的后台是旧版，尚未包含版本8运行异常保持策略；当前控制未更改。承托、service-stop、板端hw build后再service-start')

def call(text):
    with tempfile.TemporaryDirectory(prefix='r4-client-',dir='/tmp') as folder:
        with socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM) as client:
            client.bind(str(Path(folder)/'s'));client.settimeout(2)
            client.sendto(text.encode(),SOCKET)
            result=client.recv(32768).decode()
    if not result.startswith('OK'):raise RuntimeError(result)
    return result

def status():return json.loads(call('status').split('\n',1)[1])

def show(s):
    direction=''
    if s['version']=='R4_2':
        name=Path(s.get('trajectory_path','')).name
        if name.startswith('stationary_'):direction=' 原地抬腿诊断'
        else:direction=' 方向='+('左转（按周期）' if name.startswith('left_') else '右转（按周期）' if name.startswith('right_') else '后退' if name.startswith('backward') else '前进')
    motion=f" 推进={100*s['progress_scale']:.0f}%" if s['state']=='CSV' else ''
    if s.get('requested_steps') and s['state']=='CSV':
        unit='周期' if s.get('step_unit')=='diagonal_cycles' else '步数'
        motion+=f" {unit}={s.get('completed_steps',0)}/{s['requested_steps']}"
    print(f"{s['version']} state={s['state']} phase={s['phase']} 样本={s['index']+1}/{s['samples']} "
          f"误差={s['error_deg']:.2f}deg 指令+通信={s['work_ms']:.2f}ms 周期={s['dt_ms']:.2f}ms{motion}{direction}",flush=True)
    if s.get('fault_hold'):
        print('  FAULT_HOLD：'+s.get('fault_reason','')+'；动作冻结，可通信通道继续控制，失联通道无法保证支撑。',flush=True)
        print('  通道可用='+str(s.get('channel_available'))+'；反馈新鲜='+str(s.get('feedback_fresh_channels'))+'；失联轴显示为历史角度。严重电机保护仍可全机STOP。',flush=True)
    if s.get('home_angle_limits_disabled'):
        print('  回零角度限位已解除：从当前姿态返回标定零位；回零完成前不开放正式运动。',flush=True)
    if 'joint_angle_limits_enabled' in s:
        print('  16轴实机角度范围检查：'+('开启' if s['joint_angle_limits_enabled'] else '关闭'),flush=True)
    if s.get('manual_diagnostic_active'):
        released=s.get('released_joints',[]);relocking=s.get('relocking_joints',[])
        print('  手动诊断释放：'+(' '.join(f'J{j+1}' for j,x in enumerate(released) if x) or '无')+
              '；未释放轴保留原目标和电机端位置PD。',flush=True)
        if any(relocking):print('  当前角度重新锁定中：'+' '.join(f'J{j+1}' for j,x in enumerate(relocking) if x),flush=True)
        for j,x in enumerate(released):
            if x:print(f"  J{j+1} 相对本次释放角度={s['release_delta_deg'][j]:+.3f}deg；发送Kp/Kd/力矩=0，电机反馈不是外部手力。",flush=True)
    if s.get('support_gate_active'):
        print(f"  承重确认={s.get('gate_kind')} 原因={s.get('gate_reason')} 等待={s.get('gate_elapsed_s',0):.2f}s "
              f"连续稳定={s.get('gate_stable_s',0):.2f}s 最大关节速度={s.get('support_speed_deg_s',0):.2f}deg/s "
              f"最小力矩余量={s.get('support_margin_nm',0):.2f}Nm；仅关节反馈，不代表实测触地。",flush=True)
    for key,title in [('q_deg','实际角度deg'),('target_deg','目标角度deg'),('torque_nm','反馈力矩Nm'),('load_nm','负载补偿Nm')]:
        print(f"  {title}[FL4,FR4,RL4,RR4]=["+', '.join(f'{v:.2f}' for v in s[key])+']',flush=True)

def watch(finish=False,startup=False):
    print('每0.5秒显示16轴；Ctrl+C仅退出显示，后台仍支撑。hold暂停，stop/service-stop撤力。',flush=True)
    deadline=time.monotonic()+35
    try:
        while True:
            try:s=status()
            except (OSError,TimeoutError):
                if not startup or time.monotonic()>deadline:raise RuntimeError('R4控制器未就绪或已退出；查看 hw logs')
                state=subprocess.run(['systemctl','is-active',UNIT],capture_output=True,text=True).stdout.strip()
                print(f'等待四路串口和控制器；service={state}',flush=True)
                if state=='failed':
                    subprocess.run(['journalctl','-u',UNIT,'-n','25','--no-pager']);return 1
                time.sleep(.5);continue
            if startup:require_support_status(s)
            startup=False;show(s)
            if s.get('request_error'):raise RuntimeError('控制请求或承重确认未完成，后台仍带力保持：'+s['request_error'])
            if finish and s['ready']:
                print(('按当前释放/锁定清单持续控制' if any(s.get('released_joints',[])) else '持续带力保持')+f"；日志={s['log']}",flush=True);return 0
            time.sleep(.5)
    except KeyboardInterrupt:return 0

def positive_steps(text):
    n=int(text)
    if n<1 or n>1000000:raise argparse.ArgumentTypeError('steps须为1～1000000之间的整数')
    return n

def step_plan_key(steps,version=None,direction='forward'):
    version=version or VERSION
    if direction in ('left','right'):
        if version!='R4_2':raise RuntimeError('左/右转只用于R4_2')
        model=ROOT/'embedded_sim/r4/models/climb_robot_r4_torque20.xml'
        return hashlib.sha256((ACTION_PROFILE+direction+str(steps)+action_source_key()+hashlib.sha256(model.read_bytes()).hexdigest()).encode()).hexdigest()[:20]
    if version=='R4_1':files=[ROOT/'embedded_sim/r4/R4_1/src/main.cpp',ROOT/'embedded_sim/r4/R4_1/config/v0_r4.hpp']
    else:
        source=ROOT/'embedded_sim/r4/R4_2'
        profile=source/('backward_position_profile' if direction=='backward' else 'position_profile')
        files=[source/'src'/('hardware_back_export.cpp' if direction=='backward' else 'hardware_export.cpp'),
               *sorted((profile/'src').rglob('*.hpp')),profile/'src/trajectory.cpp',profile/'include/r4_position/trajectory.hpp']
    files+=[ROOT/'embedded_sim/r4/models/climb_robot_r4_torque20.xml']
    # Preserve all existing forward cache keys.
    tag=version+('backward' if direction=='backward' else '')
    return hashlib.sha256((tag+str(steps)+''.join(hashlib.sha256(p.read_bytes()).hexdigest() for p in files)).encode()).hexdigest()[:20]

def plan_has_steps(path,steps,version=None):
    version=version or VERSION
    try:
        with path.open() as stream:
            if not stream.readline().startswith(f'# im6014_r4_trajectory version={version} schema=1 rate_hz=100 '):return False
            previous=None;count=0;last=None
            for row in csv.DictReader(stream):
                last=row
                event=(row['phase'],row['swing_leg'])
                if event!=previous and event[0]=='lift':count+=1
                previous=event
        if version=='R4_2':return last is not None and last['phase']=='COMPLETE_HOLD' and abs(float(last['t_s'])-(3+7*steps))<1e-6
        return count==steps and previous is not None and previous[0]=='done'
    except (OSError,ValueError,KeyError,csv.Error):return False

def backward_plan_valid(path,steps):
    try:
        meta=json.loads(Path(str(path)+'.manifest.json').read_text(encoding='utf-8'))
        return (meta['version']=='R4_2' and meta['profile']==BACKWARD_PROFILE and meta['direction']=='backward'
                and meta['cycles']==steps and meta['csv_sha256'].lower()==hashlib.sha256(path.read_bytes()).hexdigest()
                and meta['model_sha256'].lower()==hashlib.sha256((ROOT/'embedded_sim/r4/models/climb_robot_r4_torque20.xml').read_bytes()).hexdigest()
                and plan_has_steps(path,steps,'R4_2'))
    except (OSError,ValueError,KeyError,TypeError,AttributeError):return False

def backward_trajectory():
    path=ROOT/'trajectories/R4_2/backward.csv'
    if not backward_plan_valid(path,8):raise RuntimeError('R4_2倒退默认轨迹或身份清单无效；请同步trajectories/R4_2/backward.csv及其.manifest.json，未发送运动请求')
    return path


def turn_plan_valid(path,steps,direction):
    try:
        meta=json.loads(Path(str(path)+'.manifest.json').read_text(encoding='utf-8'))
        return (direction in ('left','right') and meta['version']=='R4_2' and meta['profile']==ACTION_PROFILE
                and meta['direction']==direction and meta['cycles']==steps and meta['rate_hz']==100
                and meta['rows']==301+700*steps and meta['duration_s']==3+7*steps
                and meta['yaw_feedback'] is False and meta['target_yaw_degrees'] is None
                and meta['source_profile_sha256'].lower()==action_source_key()
                and meta['model_sha256'].lower()==hashlib.sha256((ROOT/'embedded_sim/r4/models/climb_robot_r4_torque20.xml').read_bytes()).hexdigest()
                and meta['csv_sha256'].lower()==hashlib.sha256(path.read_bytes()).hexdigest()
                and turn_csv_shape(path,steps))
    except (OSError,ValueError,KeyError,TypeError,AttributeError):return False


def turn_csv_shape(path,steps):
    expected=['t_s','phase','swing_leg']
    for suffix in ('_q_cmd_rad','_dq_cmd_rad_s','_tau_ff_nm'):
        expected += [f'{leg}_j{joint}{suffix}' for leg in LEGS for joint in range(1,5)]
    expected += [leg+'_support' for leg in LEGS]
    try:
        with path.open(newline='') as stream:
            model=hashlib.sha256((ROOT/'embedded_sim/r4/models/climb_robot_r4_torque20.xml').read_bytes()).hexdigest()
            if stream.readline().strip()!=f'# im6014_r4_trajectory version=R4_2 schema=1 rate_hz=100 model_sha256={model}':return False
            reader=csv.DictReader(stream)
            if reader.fieldnames!=expected:return False
            count=0;last=None
            for row in reader:
                t=float(row['t_s'])
                if len(row)!=55 or not abs(t-count*.01)<=1e-8:return False
                count+=1;last=row
            return count==301+700*steps and last is not None and last['phase']=='COMPLETE_HOLD'
    except (OSError,ValueError,TypeError,KeyError,csv.Error):return False

def prepare_steps(steps,*,generate=False,version=None,direction='forward'):
    version=version or VERSION
    if version=='R4_2-1':
        if direction!='forward':raise RuntimeError('R4_2-1仅包含新前进规划；后退/转向继续选择R4_2')
        return antifold_adapter().prepared(steps,generate=generate,root=ROOT)
    if direction not in ('forward','backward','left','right') or (direction!='forward' and version!='R4_2'):raise RuntimeError('后退/转向只适用于R4_2')
    turning=direction in ('left','right')
    if version=='R4_2' and steps not in ((1,2,4,8) if turning else (2,4,8)):raise RuntimeError('转向支持1/2/4/8周期；原前后退支持2/4/8周期')
    directory=ROOT/'runtime'/version/'trajectories'
    prefix=direction if turning or direction=='backward' else 'steps'
    destination=directory/f'{prefix}_{steps}_{step_plan_key(steps,version,direction)}.csv'
    if destination.is_file() and (turn_plan_valid(destination,steps,direction) if turning else backward_plan_valid(destination,steps) if direction=='backward' else plan_has_steps(destination,steps,version)):
        print(f'使用已生成{version}/{direction}轨迹：计数={steps}；{destination}',flush=True);return destination
    option='--steps' if version=='R4_1' else '--cycles'
    if not generate:
        flag=' --direction '+direction if turning else ' --backward' if direction=='backward' else ''
        raise RuntimeError(f'{version}/{direction}计数={steps}的轨迹尚未准备或缓存无效；未发送运动请求。请先执行 bash sim.sh {version} hw prepare-gaits{flag} {option} {steps}；缺少程序时先执行 bash sim.sh R4 hw deploy')
    exporter=ROOT/'build'/version/('r4_1_sim' if version=='R4_1' else 'r4_2_turn_export' if turning else 'r4_2_back_export' if direction=='backward' else 'r4_2_export')
    exporter=require_binary(exporter,version)
    directory.mkdir(parents=True,exist_ok=True)
    unit='次单腿摆动' if version=='R4_1' else '个完整对角周期'
    print(f'正在离线准备{version}的{steps}{unit}；不发送电机命令，不修改默认步态。',flush=True)
    with tempfile.TemporaryDirectory(prefix='steps_',dir=directory) as temp:
        output=Path(temp)/'gait.csv'
        command=[str(exporter),'--check-gait','--cycles',str(steps),'--hardware-trajectory',str(output)]
        if turning:command+=['--direction',direction]
        subprocess.run(command,cwd=ROOT,check=True)
        if not plan_has_steps(output,steps,version):raise RuntimeError('导出轨迹步数与请求不一致')
        if turning or direction=='backward':
            valid=turn_plan_valid(output,steps,direction) if turning else backward_plan_valid(output,steps)
            if not valid:raise RuntimeError('动作导出器身份/源码/文件校验失败；先执行R4_2 hw deploy更新导出程序；没有替换缓存')
            Path(str(output)+'.manifest.json').replace(Path(str(destination)+'.manifest.json'))
        output.replace(destination)
    return destination

def prepare_gaits(steps=None,backward_only=False,direction=None):
    if VERSION=='R4_2-1':
        if backward_only or direction:raise RuntimeError('R4_2-1仅准备独立前进规划')
        adapter=antifold_adapter()
        paths=[adapter.prepared(steps,generate=True,root=ROOT)] if steps is not None else adapter.prepare_all(ROOT)
        print('R4_2-1轨迹已准备；没有编译或启停后台。',flush=True)
        return paths
    paths=[]
    for version in selected_versions():
        if version=='R4_1':
            for count in ((steps,) if steps is not None else (4,8)):paths.append(prepare_steps(count,generate=True,version=version))
            continue
        directions=(direction,) if direction else ('backward',) if backward_only else ('forward','backward','left','right')
        for selected in directions:
            counts=(steps,) if steps is not None else (1,2,4,8) if selected in ('left','right') else (2,4,8)
            for count in counts:
                if selected=='forward':paths.append(prepare_steps(count,generate=True,version=version))
                else:paths.append(prepare_steps(count,generate=True,version=version,direction=selected))
    print('轨迹准备完成；没有启动或重启控制后台。',flush=True)
    return paths

def entries():
    return dict(line.strip().split('=',1) for line in CONFIG.read_text().splitlines()
                if line.strip() and not line.lstrip().startswith('#') and '=' in line)

def default_trajectory():
    values=entries()
    path=Path(values['trajectory']) if values['version']==VERSION else Path('trajectories')/VERSION/'gait.csv'
    return path if path.is_absolute() else ROOT/path

def port_inventory():
    values=entries()
    motor_ids=values['motor_ids'].split(',')
    if len(motor_ids)!=16:raise RuntimeError('电机映射需要16个ID')
    for index,leg in enumerate(LEGS,1):
        ids=','.join(value.strip() for value in motor_ids[4*(index-1):4*index])
        print(f'CH{index} {leg} J{4*index-3}..J{4*index} ID{ids}: {values["port_"+leg]}')
    candidates=sorted(SERIAL_BY_ID.iterdir()) if SERIAL_BY_ID.is_dir() else []
    if not candidates:
        print('尚无 /dev/serial/by-id 设备；可先完成 deploy，接入转换器后再执行 ports。')
    for candidate in candidates:
        print(f'{candidate} -> {candidate.resolve()}')
    print('按转换器实体CH1..CH4标签绑定；系统枚举顺序不作为腿编号。')
    return candidates

def bind_ports(arguments):
    parser=argparse.ArgumentParser(description='Bind physical CH1..CH4 to FL/FR/RL/RR; no motor commands')
    for index in range(1,5):parser.add_argument(f'--ch{index}',required=True)
    args=parser.parse_args(arguments)
    try:current=status()
    except (OSError,TimeoutError):current=None
    if current is not None:raise RuntimeError('控制器运行中不能改通道绑定；先明确stop后再绑定')
    ports=[str(Path(getattr(args,f'ch{i}')).absolute()) for i in range(1,5)]
    devices=[]
    for port in ports:
        device=Path(port).stat()
        if not stat.S_ISCHR(device.st_mode):raise RuntimeError(f'不是串口字符设备：{port}')
        devices.append(device.st_rdev)
    if len(set(devices))!=4:raise RuntimeError('CH1..CH4必须对应四个不同的实际串口，不能重复别名')
    values=entries()
    old=[]
    for leg in LEGS:
        try:old.append(Path(values['port_'+leg]).stat().st_rdev)
        except OSError:old.append(None)
    updates={'port_'+leg:port for leg,port in zip(LEGS,ports)}
    changed=old!=devices
    if changed:
        # Retain measured numbers, but do not silently reuse them for rewired
        # motors. Mechanical ranges are independent of serial device paths.
        updates.update(directions_valid='false',zero_valid='false')
    lines=CONFIG.read_text().splitlines();seen=set();output=[]
    for line in lines:
        stripped=line.strip()
        key=stripped.split('=',1)[0] if stripped and not stripped.startswith('#') and '=' in stripped else None
        if key in updates:
            if key in seen:raise RuntimeError('配置中重复绑定项：'+key)
            seen.add(key);line=key+'='+updates[key]
        output.append(line)
    output += [key+'='+value for key,value in updates.items() if key not in seen]
    temporary=CONFIG.with_suffix('.bind.tmp')
    with temporary.open('x') as out:out.write('\n'.join(output)+'\n')
    temporary.replace(CONFIG)
    if changed:print('已保存通道；保留原标定数值，方向/零位状态设为待复核。')
    else:print('通道指向同一组实际设备，已有标定状态保留。')
    port_inventory()

def update_motor_ids():
    """Apply the confirmed assembly map to this release's existing config.

    File changes only: do not rebind ports or program motor firmware IDs.
    """
    try:current=status()
    except (OSError,TimeoutError):current=None
    if current is not None:raise RuntimeError('控制器运行中不能改电机映射；先明确stop后再更新')
    values=entries();target=','.join(map(str,MOTOR_IDS))
    if values.get('motor_ids')==target:
        print(f'{VERSION}电机映射已匹配当前装配；配置与标定状态保持原值。',flush=True)
        return
    updates={'motor_ids':target,'directions_valid':'false','zero_valid':'false'}
    prior=CONFIG.read_bytes();lines=prior.decode('utf-8').splitlines();seen=set();output=[]
    for line in lines:
        stripped=line.strip()
        key=stripped.split('=',1)[0].strip() if stripped and not stripped.startswith('#') and '=' in stripped else None
        if key in updates:
            if key in seen:raise RuntimeError('配置中重复映射项：'+key)
            seen.add(key);line=key+'='+updates[key]
        output.append(line)
    output += [key+'='+value for key,value in updates.items() if key not in seen]
    backup=CONFIG.with_name(CONFIG.name+'.before_motor_ids_'+str(time.time_ns()))
    with backup.open('xb') as out:out.write(prior)
    temporary=CONFIG.with_suffix('.ids.tmp')
    with temporary.open('x') as out:out.write('\n'.join(output)+'\n')
    temporary.replace(CONFIG)
    print(f'{VERSION}电机映射已更新：左前/右前ID1～4，左后/右后ID5～8。',flush=True)
    print(f'备份={backup}；串口路径、零位数值和增益保留；方向/零位状态待实机复核。',flush=True)


def deploy():
    build()
    prepared=prepare_gaits()
    subprocess.run([str(BINARY),'preview','--config',str(CONFIG),'--gait',VERSION],cwd=ROOT,check=True)
    values=entries()
    report={'version':VERSION,'machine':platform.machine(),'binary':str(BINARY),
            'binary_sha256':hashlib.sha256(BINARY.read_bytes()).hexdigest(),
            'ports':{leg:values['port_'+leg] for leg in LEGS},
            'ports_configured':all(not values['port_'+leg].startswith('UNSET_') for leg in LEGS),
            'calibrated':all(values.get(key)=='true' for key in ('directions_valid','zero_valid','limits_valid')),
            'build_versions':['R4_1'] if VERSION=='R4_2-1' else list(selected_versions()),'prepared_trajectories':[str(path) for path in prepared],
            'service_started':False,'motor_commands_sent':False}
    path=CONFIG.parent/'deployment.json';temporary=path.with_suffix('.tmp')
    temporary.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n');temporary.replace(path)
    print(f'{VERSION}部署文件与本机编译完成；记录={path}',flush=True)
    print('已标定机器可直接使用 bash sim.sh R4 hw service-start；首次装配仍按ports/bind/latency/check完成配置。',flush=True)
    print('未启动开机服务，也未发送电机命令；装配后再采集方向和XML零位。',flush=True)

def latency(wait=False):
    values=entries();deadline=time.monotonic()+30
    while True:
        ports=[values[f'port_{leg}'] for leg in LEGS]
        if all(Path(p).exists() for p in ports):break
        if not wait or time.monotonic()>=deadline:raise RuntimeError('四路串口未配置或未出现：'+', '.join(ports))
        time.sleep(.5)
    actual=[Path(p).resolve() for p in ports]
    if len(set(actual))!=4:raise RuntimeError('四通道不能指向同一实际串口')
    for port,device in zip(ports,actual):
        timer=Path('/sys/bus/usb-serial/devices')/device.name/'latency_timer'
        if timer.exists():
            timer.write_text('1\n')
            if timer.read_text().strip()!='1':raise RuntimeError(f'{port}: latency_timer未接受1ms')
            print(f'{port}: latency_timer=1ms',flush=True)

def service(action):
    if action=='logs':return subprocess.call(['journalctl','-u',UNIT,'-f','-n','30'])
    if os.geteuid()!=0:raise RuntimeError('systemd服务操作需要板端root')
    if action=='service-install':
        require_binary(BINARY)
        startup_version='R4_1' if VERSION=='R4_2-1' else VERSION
        # Preview may show uncalibrated placeholders; do not enable boot motion
        # unless the strict live validator also accepts all commissioning data.
        subprocess.run([str(BINARY),'validate','--config',str(CONFIG),'--gait',startup_version],cwd=ROOT,check=True)
        if any(x in str(ROOT) for x in ('\n','\r','"','\\','%','$')):raise RuntimeError('service path contains unsupported characters')
        template=(ROOT/'controllers/r4/im6014-r4-servo.service.in').read_text()
        text=template.replace('@ROOT@',str(ROOT)).replace('@PYTHON@',sys.executable).replace('@VERSION@',startup_version)
        destination=Path('/etc/systemd/system')/UNIT
        temporary=destination.with_suffix('.tmp');temporary.write_text(text);temporary.chmod(0o644);temporary.replace(destination)
        subprocess.run(['systemctl','daemon-reload'],check=True)
        subprocess.run(['systemctl','enable',UNIT],check=True)
        print('R4开机回零/持续支撑已安装；本次没有自动使能。用 bash sim.sh R4 hw service-start 启动。');return 0
    if action=='service-start':
        require_support_binary(ROOT/'build/R4_1/r4ctl')
        try:current=status()
        except (OSError,TimeoutError):current=None
        if current is not None:require_support_status(current)
        print('启动既有R4服务；本指令不编译、不生成轨迹。',flush=True)
        subprocess.run(['systemctl','start','--no-block',UNIT],check=True)
        return watch(finish=True,startup=True) if sys.stdout.isatty() else 0
    if action=='service-stop':subprocess.run(['systemctl','stop',UNIT],check=True);print('已停止R4服务并尝试STOP；失联轴是否撤力无法由软件确认。');return 0
    if action=='service-disable':subprocess.run(['systemctl','disable',UNIT],check=True);print('已取消下次开机启动；当前控制保持。');return 0
    raise RuntimeError('unknown service action')

def torque_budget(arguments):
    parser=argparse.ArgumentParser(description='Change the shared predicted torque budget, files only; controller must be stopped')
    parser.add_argument('--nm',type=int,choices=(10,20),required=True)
    args=parser.parse_args(arguments)
    try:current=status()
    except (OSError,TimeoutError):current=None
    if current is not None:raise RuntimeError('后台运行中不改预算；先承托机器并执行 R4 hw service-stop，再修改并重新启动')
    prior=CONFIG.read_bytes()
    pattern=rb'(?m)^(torque_budget_nm[ \t]*=)[^\r\n]*'
    if len(re.findall(pattern,prior))!=1:raise RuntimeError('共用配置须有且仅有一行torque_budget_nm；未修改')
    updated=re.sub(pattern,lambda m:m[1]+(','.join([str(args.nm)]*16)).encode(),prior)
    if updated!=prior:
        directory=CONFIG.parent/'config_backups';directory.mkdir(exist_ok=True)
        backup=directory/('hardware.before_budget_'+str(time.time_ns())+'.conf')
        with backup.open('xb') as out:out.write(prior)
        with tempfile.NamedTemporaryFile(mode='wb',dir=CONFIG.parent,prefix='.budget_',delete=False) as out:
            out.write(updated);out.flush();os.fsync(out.fileno());temporary=Path(out.name)
        temporary.chmod(stat.S_IMODE(CONFIG.stat().st_mode));temporary.replace(CONFIG)
        print('原配置备份='+str(backup),flush=True)
    print(f'共用配置16轴预测力矩预算={args.nm} N·m；Kp/Kd/积分/零位/端口/限位保留。',flush=True)
    print('未编译、未使能；下次service-start读取。预算是预测值故障阈值，不是固定输出或驱动器硬限流。',flush=True)
    return 0


def main():
    if len(sys.argv)>1 and re.fullmatch(r'[Jj]\d+',sys.argv[1]):
        raise RuntimeError('角度驱动诊断已停用；改用 bash sim.sh R4 hw release J1，手动调整后 R4 hw lock J1')
    if len(sys.argv)>1 and sys.argv[1] in ('release','lock'):
        if SELECTOR!='R4':raise RuntimeError('逐关节释放使用公共入口：bash sim.sh R4 hw release J1 [J2]')
        path=ROOT/'diagnostics/r4_joint_diagnostic.py'
        os.execv(sys.executable,[sys.executable,str(path),*sys.argv[1:]])
        return 0
    if len(sys.argv)>1 and sys.argv[1]=='report':
        path=ROOT/'diagnostics/r4_support_report.py'
        os.execv(sys.executable,[sys.executable,str(path),*sys.argv[2:]])
    if len(sys.argv)>1 and sys.argv[1]=='diag':
        if SELECTOR=='R4_2-1':raise RuntimeError('R4_2-1为独立完整步态；原地抬腿诊断仍选择R4_1/R4_2，逐关节诊断使用R4')
        path=ROOT/'diagnostics/r4_stationary_diagnostic.py'
        arguments=sys.argv[2:]
        if SELECTOR!='R4':
            short=argparse.ArgumentParser(description='Short stationary lift: R4_1|R4_2 hw diag FL [RR]')
            short.add_argument('legs',nargs='+',type=str.upper,choices=('FL','FR','RL','RR'))
            short.add_argument('--no-watch',action='store_true')
            selected=short.parse_args(arguments)
            if len(selected.legs) not in (1,2) or len(set(selected.legs))!=len(selected.legs):
                raise RuntimeError('diag须选择一条或两条不同的腿，例如 R4_2 hw diag FL RR')
            arguments=['run','--gait',SELECTOR,'--legs',*selected.legs]
            if selected.no_watch:arguments.append('--no-watch')
        os.execv(sys.executable,[sys.executable,str(path),*arguments])
        return 0
    if len(sys.argv)>1 and sys.argv[1]=='torque-budget':return torque_budget(sys.argv[2:])
    parser=argparse.ArgumentParser(description=f'{SELECTOR} four-channel/16-axis shared hardware')
    parser.add_argument('action',nargs='?',default='help')
    parser.add_argument('--no-watch',action='store_true')
    parser.add_argument('--steps','--step',type=positive_steps)
    parser.add_argument('--cycles',type=positive_steps)
    parser.add_argument('--backward',action='store_true',help='prepare-gaits: prepare only the R4_2 backward profile')
    parser.add_argument('--direction',choices=('forward','backward','left','right'),help='prepare-gaits only: prepare one R4_2 action')
    args,extra=parser.parse_known_args()
    action=args.action.lower()
    if action in ('w','s','a','d'):
        if SELECTOR!='R4_2':raise RuntimeError('W/S/A/D动作别名请使用 bash sim.sh R4_2 hw w|s|a|d')
        action={'w':'run','s':'back','a':'left','d':'right'}[action]
    if SELECTOR=='R4' and action in MOVEMENT_ACTIONS:
        raise RuntimeError('R4为公共硬件入口；测试步态请用 bash sim.sh R4_1 hw run 或 bash sim.sh R4_2 hw run；后退/转向用 bash sim.sh R4_2 hw back|left|right')
    if action in ('back','left','right') and SELECTOR!='R4_2':raise RuntimeError('后退/转向请使用 bash sim.sh R4_2 hw back|left|right；公共操作仍使用R4')
    if args.backward and (action!='prepare-gaits' or SELECTOR!='R4_2'):raise RuntimeError('--backward只用于 R4_2 hw prepare-gaits；执行倒退请用 R4_2 hw back')
    if args.direction and (action!='prepare-gaits' or SELECTOR!='R4_2' or args.backward):raise RuntimeError('--direction仅用于R4_2 hw prepare-gaits，不能与--backward同时指定')
    if action in ('back','left','right') and extra:raise RuntimeError('back/left/right只接受--cycles/--steps和--no-watch；转向没有--degrees航向闭环')
    if args.cycles is not None:
        if VERSION not in ('R4_2','R4_2-1') or args.steps is not None:raise RuntimeError('--cycles用于R4_2/R4_2-1，不能与--steps同时指定')
        args.steps=args.cycles
    if args.steps is not None and action not in (*MOVEMENT_ACTIONS,'prepare-gaits'):raise RuntimeError('--steps/--step只用于动作或prepare-gaits')
    if SELECTOR=='R4' and args.steps is not None:raise RuntimeError('指定准备计数时请选择R4_1或R4_2；R4 hw prepare-gaits准备两套常用轨迹')
    turning=action in ('left','right') or action=='prepare-gaits' and args.direction in ('left','right')
    if args.steps is not None and VERSION=='R4_2' and args.steps not in ((1,2,4,8) if turning else (2,4,8)):raise RuntimeError('转向支持1/2/4/8周期；原前后退支持2/4/8周期')
    if args.steps is not None and VERSION=='R4_2-1' and not 1<=args.steps<=12:raise RuntimeError('R4_2-1支持1～12个完整8秒周期')
    if action=='help':
        print('board preparation: deploy (build/files only), ports (list), bind --ch1 PATH --ch2 PATH --ch3 PATH --ch4 PATH')
        print('bash sim.sh R4 hw build|test|preview|validate|update-ids|latency|check|zero|start|home|hold|status|watch|stop')
        print('bash sim.sh R4 hw deploy|ports|bind|prepare|service-install|service-start|service-stop|service-disable|logs')
        print(f'Compatibility entry: bash sim.sh {SELECTOR} hw help; legacy R4_1/R4_2 common commands still work.')
        print('service-install/start/stop/disable, logs: one shared R4 systemd service.')
        print('start/home: return to calibrated XML zero and keep support; run: bridge to exported first pose, execute, keep support.')
        print('bash sim.sh R4_1 hw run --steps N: single-leg swings; default 4.')
        print('bash sim.sh R4_2 hw run --cycles 2|4|8 (or --steps): full 7s cycles; default 8.')
        print('bash sim.sh R4_2 hw back [--cycles 2|4|8]: separate backward profile; default 8. run always selects forward. Neither chains to the other.')
        print('bash sim.sh R4_2 hw left|right [--cycles 1|2|4|8]: separate turn action; default 1. No real yaw feedback or fixed 90-degree guarantee.')
        print('R4_2 hw w/s/a/d are command aliases for run/back/left/right; each executes a finite plan, then holds. No implicit keyboard listener or chaining.')
        print('Run selects the requested gait in the same resident controller; HOME/hold/calibration/gains are shared.')
        print('Config: runtime/R4_1/hardware.conf. Motor address=(channel,ID); joint order=FL4,FR4,RL4,RR4.')
        print('R4 common tooling and R4_2-1 reuse build/R4_1 and the existing startup default; no duplicated hardware configuration.')
        print('bash sim.sh R4 hw deploy: explicitly build BOTH releases and prepare R4_1 4/8 + R4_2 forward/backward 2/4/8 + left/right 1/2/4/8; no motors.')
        print('bash sim.sh R4 hw build: explicitly build both releases. bash sim.sh R4 hw prepare-gaits: prepare common cached plans without compiling.')
        print('Selected preparation: bash sim.sh R4_1 hw prepare-gaits --steps N; bash sim.sh R4_2 hw prepare-gaits --cycles 2|4|8.')
        print('Backward-only preparation: bash sim.sh R4_2 hw prepare-gaits --backward [--cycles 2|4|8]. Runtime never compiles.')
        print('Turn-only preparation: bash sim.sh R4_2 hw prepare-gaits --direction left|right [--cycles 1|2|4|8]. Runtime never generates missing plans.')
        print('Shared budget (default 10 N·m): bash sim.sh R4 hw torque-budget --nm 10; stopped controller, file change only.')
        print('Support diagnostics: bash sim.sh R4 hw report [--log PATH] [--from-s S --to-s S]; saved CSV only, no motors or compiler.')
        print('Support optimization needs a one-time explicit on-board hw build and service restart. Kp/Kd and 10 N·m budget are unchanged.')
        print('Stationary lift: bash sim.sh R4 hw diag prepare|run --gait R4_1|R4_2 --legs FL [RR]; diag prepare --all prepares 20 cases. No compiler.')
        print('Short stationary lift: bash sim.sh R4_2 hw diag FL RR or FR RL; one leg: diag FL. R4_1 selects its own J2 lift reference. No complete walking gait.')
        print('Manual joint diagnostic: bash sim.sh R4 hw release J1 [J2 J4]; additive release, selected Kp/Kd/torque/load=0, other motor-side PD targets retained. No automatic angle motion.')
        print('Relock at current measured angles: bash sim.sh R4 hw lock J1 [J2] or lock all; selected joints must be still, gains restore over 1 second. Watch: R4 hw watch. Lock all then home before formal gait; hold preserves releases, home never silently relocks. Old J1 ANGLE entry is retired.')
        print('R4_2-1 independent anti-fold C: hw deploy / prepare-gaits / run --cycles 1..12 (default 2); 8s cycles, 0.5s PRELOAD, shared config/backend. Original R4_2 run/back/left/right unchanged.')
        print('Hardware runtime and hw test/service-install never compile. run only reads existing plans; missing binaries/plans report the preparation command.')
        return 0
    allowed={'deploy','prepare-gaits','ports','bind','update-ids','build','test','preview','latency','check','zero','start','home','hold','run','back','left','right','status','watch','stop','validate','prepare',
             'service-install','service-start','service-stop','service-disable','logs'}
    if action not in allowed:raise RuntimeError('unknown hardware action: '+action)
    os.chdir(ROOT)
    if action in ('status','watch'):
        if extra:raise RuntimeError('status/watch do not accept controller options')
        if action=='status':s=status();show(s);print('日志='+s['log']);return 0
        return watch()
    if action in ('start','home','hold',*MOVEMENT_ACTIONS,'stop'):
        try:current=status()
        except (OSError,TimeoutError):current=None
        if current is not None:
            if extra:raise RuntimeError('活动控制器使用启动时配置；参数不能在运行中静默忽略')
            if action not in ('stop','hold'):require_support_status(current)
            if action in MOVEMENT_ACTIONS and current.get('shared_r4_backend'):
                require_support_status(current)
                if not current.get('ready'):raise RuntimeError('控制器正在运动；先hold或等待当前动作结束')
                if VERSION=='R4_2-1':
                    if not current.get('antifold_c_supported'):raise RuntimeError('后台尚不支持R4_2-1；承托、service-stop、板端R4_1 hw build后再service-start')
                    path=prepare_steps(args.steps or 2)
                    print('R4_2-1独立抗内折/落脚调平参考；共用实机参数，源包仿真结果不代表实机抗倾覆保证。',flush=True)
                elif action in ('left','right'):
                    path=prepare_steps(args.steps or 1,direction=action)
                    print('R4_2 '+('左转' if action=='left' else '右转')+'按周期独立执行；没有真实航向闭环，完成后保持。',flush=True)
                elif action=='back':
                    path=prepare_steps(args.steps,direction='backward') if args.steps is not None else backward_trajectory()
                    print('R4_2 后退独立执行；完成后保持，不自动衔接前进。',flush=True)
                elif args.steps is not None:path=prepare_steps(args.steps)
                elif VERSION in current.get('default_trajectories',{}):
                    path=Path(current['default_trajectories'][VERSION])
                    if not path.is_absolute():path=ROOT/path
                else:path=default_trajectory()
                requested=args.steps or (2 if VERSION=='R4_2-1' else 1 if action in ('left','right') else 0)
                request=f'run-gait {VERSION} {requested} {path}'
                if len(request.encode())>256:raise RuntimeError('轨迹路径过长')
                print(call(request),flush=True)
                return watch(finish=True) if sys.stdout.isatty() and not args.no_watch else 0
            if action in ('back','left','right'):raise RuntimeError('后退/转向需要支持R4_2轨迹的共用后台；当前支撑保持')
            if action=='run' and current.get('version',VERSION)!=VERSION:
                raise RuntimeError('当前后台不支持两步态切换；请在完成本地更新部署后停启服务，当前支撑保持')
            if action=='run' and VERSION=='R4_2':
                raise RuntimeError('当前后台不是新的共用版本；更新后停启服务，当前支撑保持')
            if action=='run' and args.steps is not None:
                if not current.get('run_steps_supported'):raise RuntimeError('当前后台不支持可选步数；上传新版后停启服务一次')
                if not current.get('ready'):raise RuntimeError('控制器正在运动；先hold或等待当前动作结束')
                path=prepare_steps(args.steps)
                request=f'run-file {args.steps} {path}'
                if len(request.encode())>256:raise RuntimeError('轨迹路径过长')
                print(call(request),flush=True)
                return watch(finish=True) if sys.stdout.isatty() and not args.no_watch else 0
            request='home' if action=='start' else action
            if action=='start':print('R4控制器已运行，保持当前动作。');return 0
            print(call(request),flush=True)
            if action=='stop':return 0
            return watch(finish=True) if sys.stdout.isatty() and not args.no_watch else 0
    initialize()
    if action=='prepare-gaits':
        if extra:raise RuntimeError('prepare-gaits不接受其他参数')
        if args.direction:prepare_gaits(args.steps,direction=args.direction)
        elif args.backward:prepare_gaits(args.steps,backward_only=True)
        else:prepare_gaits(args.steps)
        return 0
    if action in ('deploy','ports'):
        if extra:raise RuntimeError(action+'不接受其他参数')
        if action=='deploy':deploy()
        else:port_inventory()
        return 0
    if action=='bind':bind_ports(extra);return 0
    if action=='update-ids':
        if extra:raise RuntimeError('update-ids不接受其他参数')
        update_motor_ids();return 0
    if action=='latency':latency();return 0
    if action=='prepare':latency(wait=True);return 0
    if action.startswith('service-') or action=='logs':return service(action)
    if action=='build':build();return 0
    # Every hardware runtime action uses a prebuilt executor, including STOP.
    # Never launch a compiler as a side effect of a motion or release request.
    require_binary(BINARY)
    if action=='test':
        test_version='R4_1' if VERSION=='R4_2-1' else VERSION
        return subprocess.call(['ctest','--test-dir',str(ROOT/'build'/test_version),'--output-on-failure','-R',f'^{test_version.lower()}_hardware_'])
    native='home' if action=='start' else ('run' if action in ('back','left','right') else action)
    if native in ('home','run','hold'):
        capabilities=require_support_binary(BINARY)
        if VERSION=='R4_2-1' and not capabilities.get('antifold_c_supported'):
            raise RuntimeError('原生程序尚不支持R4_2-1；先执行 R4_2-1 hw deploy，运行指令不会自动编译')
    command=[str(BINARY),native,'--config',str(CONFIG),'--gait',VERSION]
    if action=='run' and (args.steps is not None or VERSION=='R4_2-1'):
        count=args.steps or 2
        command+=['--trajectory',str(prepare_steps(count)),'--steps',str(count)]
    if action=='back':
        path=prepare_steps(args.steps,direction='backward') if args.steps is not None else backward_trajectory()
        command+=['--trajectory',str(path),'--steps',str(args.steps or 8)]
    if action in ('left','right'):
        path=prepare_steps(args.steps or 1,direction=action)
        command+=['--trajectory',str(path),'--steps',str(args.steps or 1)]
    if native in ('home','run','hold'):command+=['--socket',SOCKET]
    command+=extra
    os.execv(command[0],command)

if __name__=='__main__':
    try:sys.exit(main())
    except KeyboardInterrupt:print('已退出当前操作；后台控制不受此终端退出影响。',flush=True);sys.exit(130)
    except (RuntimeError,OSError,ValueError,subprocess.CalledProcessError) as error:
        print(f'R4硬件：{error}',file=sys.stderr);sys.exit(1)
