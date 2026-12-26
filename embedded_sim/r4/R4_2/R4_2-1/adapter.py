# 功能与用途：把登记的抗内折原始参考适配为独立R4_2-1缓存，保留原位置和稳定周期时序。
"""R4_2-1 hardware-reference adapter; standard library, no motor/NumPy imports.

Positions come from the supplied authoritative 100Hz table. Only steady
cycles may repeat; the unique startup cycle is never looped. Velocities are
five-point numerical derivatives, not claimed to be upstream analytic dq.
"""
import csv
import hashlib
import io
import json
import math
import os
from pathlib import Path
import shutil
import tempfile
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
VERSION = 'R4_2-1'
PROFILE = 'ANTIFOLD_SUPPORT_V1_1_C'
LEGS = ('front_left', 'front_right', 'rear_left', 'rear_right')
NAMES = [f'{leg}_j{j}' for leg in LEGS for j in range(1,5)]
COUNTS = (1,2,4,6,8,12)
HEADER = ['t_s','phase','swing_leg']+[name+suffix for suffix in
          ('_q_cmd_rad','_dq_cmd_rad_s','_tau_ff_nm') for name in NAMES]+[leg+'_support' for leg in LEGS]


def sha(data):return hashlib.sha256(data).hexdigest()


def require(ok, message):
    if not ok:raise RuntimeError(message)


def cycles_value(value):
    require(isinstance(value,int) and not isinstance(value,bool) and 1<=value<=12,'R4_2-1支持1～12个完整8秒周期')
    return value


def identity(root):
    upstream=HERE/'upstream'
    for line in (upstream/'SHA256SUMS.txt').read_text(encoding='utf-8-sig').splitlines():
        if not line.strip():continue
        expected,name=line.split(maxsplit=1);path=(upstream/name.lstrip('* ')).resolve()
        require(path.is_relative_to(upstream.resolve()),'非法来源清单路径')
        require(sha(path.read_bytes())==expected,'新步态原包内容与来源清单不符：'+name)
    model=sha((root/'embedded_sim/r4/models/climb_robot_r4_torque20.xml').read_bytes())
    provenance=json.loads((upstream/'docs/source_provenance.json').read_text(encoding='utf-8'))
    require(model==provenance['source_files']['models/r4/climb_robot_r4_torque20.xml'],'R4_2-1与当前共用XML身份不符')
    payload=(upstream/'samples/reference_100Hz_rad.csv').read_bytes()
    return dict(profile=PROFILE,version=VERSION,rate_hz=100,period_s=8,warmup_s=3,
                model_sha256=model,config_sha256=sha((root/'runtime/R4_1/hardware.conf').read_bytes()),
                oracle_sha256=sha(payload),adapter_sha256=sha(Path(__file__).read_bytes()),
                source_manifest_sha256=sha((upstream/'SHA256SUMS.txt').read_bytes()))


def oracle():
    stream=io.StringIO((HERE/'upstream/samples/reference_100Hz_rad.csv').read_text(encoding='utf-8-sig'))
    reader=csv.reader(stream)
    require(next(reader)==['time_s']+[n+'_rad' for n in NAMES],'权威样本轴顺序不符')
    rows=[]
    for tick,row in enumerate(reader):
        values=list(map(float,row))
        require(len(values)==17 and all(map(math.isfinite,values)) and abs(values[0]-tick*.01)<1e-9,'权威样本时标/数值无效')
        rows.append(values[1:])
    require(len(rows)==6701,'权威样本须为HOME+8周期，共6701帧')
    return rows


def position(rows, tick):
    if tick<0:return rows[0]
    if tick<len(rows):return rows[tick]
    # t>=67s uses the frozen steady cycle [11,19); never the startup [3,11).
    return rows[1100+(tick-1100)%800]


def stage(tick, end_tick):
    if tick==end_tick:return 'ANTIFOLD_C_COMPLETE_HOLD',[1,1,1,1]
    if tick<300:return 'ANTIFOLD_C_HOME',[1,1,1,1]
    half,local=divmod(tick-300,400);group='A' if half%2==0 else 'B'
    label='PRELOAD' if local<50 else 'SWING' if local<385 else 'LANDED'
    load=[1,1,1,1]
    if label=='SWING':
        for leg in ((0,3) if group=='A' else (1,2)):load[leg]=0
    return 'ANTIFOLD_C_'+label+'_'+group,load


def payload(cycles, root=ROOT):
    cycles_value(cycles);context=identity(root);rows=oracle()
    config=dict(line.strip().split('=',1) for line in (root/'runtime/R4_1/hardware.conf').read_text().splitlines()
                if line.strip() and not line.lstrip().startswith('#') and '=' in line)
    lower=[math.radians(float(x)) for x in config['lower_deg'].split(',')]
    upper=[math.radians(float(x)) for x in config['upper_deg'].split(',')]
    require(len(lower)==len(upper)==16,'共用16轴范围不完整')
    limit_setting=config.get('joint_angle_limits_enabled','false').strip()
    require(limit_setting in ('true','false'),'joint_angle_limits_enabled须为true/false')
    limits_enabled=limit_setting=='true'
    out=io.StringIO(newline='');out.write(f'# im6014_r4_trajectory version={VERSION} schema=1 rate_hz=100 model_sha256={context["model_sha256"]}\n')
    writer=csv.writer(out,lineterminator='\n');writer.writerow(HEADER)
    end=300+800*cycles
    for tick in range(end+1):
        q=position(rows,tick)
        require(all(map(math.isfinite,q)),'非有限位置参考')
        require(not limits_enabled or all(lower[j]<=q[j]<=upper[j] for j in range(16)),f'新步态样本{tick}超出当前硬件配置角度范围')
        phase,load=stage(tick,end)
        # Five-point central difference. The final hold has zero commanded dq.
        neighbors=[position(rows,tick+k) for k in (-2,-1,1,2)]
        dq=[(neighbors[0][j]-8*neighbors[1][j]+8*neighbors[2][j]-neighbors[3][j])/.12 for j in range(16)]
        if tick in (0,end):dq=[0.]*16
        require(all(map(math.isfinite,dq)),'非有限参考速度')
        writer.writerow([f'{tick*.01:.2f}',phase,-1]+[format(x,'.17g') for x in q+dq]+[0]*16+load)
    info=dict(context,cycles=cycles,rows=end+1,duration_s=end*.01,source_status='SIM_ONLY / NOT HARDWARE VALIDATED',
              velocity_source='5-point numerical derivative of authoritative 100Hz positions',
              contact_source='planned PRELOAD / SWING / LANDED, not measured',
              preload_s=.5,support_J2_logical_deg=-2,J4_mode='air anti-fold plus pre-landing leveling',
              added_support_wait='stationary all-support boundary BEFORE PRELOAD, not during moving preload',
              hardware_validated=False,joint_angle_limits_enabled=limits_enabled,shared_hardware_config='runtime/R4_1/hardware.conf')
    return out.getvalue().encode('utf-8'),info


def valid(path, cycles, context):
    try:
        data=path.read_bytes();meta=json.loads(Path(str(path)+'.manifest.json').read_text(encoding='utf-8'))
        if any(meta.get(k)!=v for k,v in context.items()) or meta.get('cycles')!=cycles or meta.get('csv_sha256')!=sha(data):return False
        stream=io.StringIO(data.decode('utf-8'));first=stream.readline().strip()
        if first!=f'# im6014_r4_trajectory version={VERSION} schema=1 rate_hz=100 model_sha256={context["model_sha256"]}':return False
        reader=csv.DictReader(stream)
        if reader.fieldnames!=HEADER:return False
        count=0;end=300+800*cycles
        for row in reader:
            if len(row)!=55 or abs(float(row['t_s'])-count*.01)>1e-8:return False
            phase,load=stage(count,end)
            if row['phase']!=phase or [float(row[leg+'_support']) for leg in LEGS]!=load:return False
            if not all(math.isfinite(float(row[name])) for name in HEADER[3:]):return False
            count+=1
        return count==end+1 and meta.get('rows')==count and meta.get('duration_s')==end*.01
    except (OSError,ValueError,TypeError,KeyError,csv.Error):return False


def publish(path, data):
    path.parent.mkdir(parents=True,exist_ok=True)
    fd,name=tempfile.mkstemp(prefix=path.name+'.',suffix='.tmp',dir=path.parent)
    temporary=Path(name)
    try:
        with os.fdopen(fd,'wb') as stream:stream.write(data);stream.flush();os.fsync(stream.fileno())
        require(temporary.read_bytes()==data,'轨迹落盘回读不一致')
        temporary.replace(path)
    finally:
        if temporary.exists():temporary.unlink()


def prepared(cycles=2, *, generate=False, root=ROOT):
    cycles_value(cycles);context=identity(root)
    key=sha(json.dumps(dict(context,cycles=cycles),sort_keys=True).encode())[:20]
    path=root/'runtime/R4_2-1/trajectories'/f'antifold_c_{cycles}_{key}.csv'
    if valid(path,cycles,context):
        if generate and cycles==2:
            default=root/'trajectories/R4_2-1/gait.csv'
            if not valid(default,cycles,context):
                publish(default,path.read_bytes())
                publish(Path(str(default)+'.manifest.json'),Path(str(path)+'.manifest.json').read_bytes())
        return path
    require(generate,f'R4_2-1的{cycles}周期缓存未准备或身份不符；先执行 bash sim.sh R4_2-1 hw prepare-gaits --cycles {cycles}；当前支撑保持')
    if path.exists() or Path(str(path)+'.manifest.json').exists():
        backup=path.parent/'cache_backups'/str(time.time_ns());backup.mkdir(parents=True)
        for old in (path,Path(str(path)+'.manifest.json')):
            if old.exists():shutil.copy2(old,backup/old.name)
    data,info=payload(cycles,root);info['csv_sha256']=sha(data)
    publish(path,data);publish(Path(str(path)+'.manifest.json'),(json.dumps(info,ensure_ascii=False,indent=2)+'\n').encode())
    require(valid(path,cycles,context),'新步态缓存写入校验失败')
    if cycles==2:
        default=root/'trajectories/R4_2-1/gait.csv'
        publish(default,data);publish(Path(str(default)+'.manifest.json'),(json.dumps(info,ensure_ascii=False,indent=2)+'\n').encode())
    return path


def prepare_all(root=ROOT):
    return [prepared(n,generate=True,root=root) for n in COUNTS]
