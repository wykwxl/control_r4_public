# 功能与用途：从登记的原始100Hz表生成R5_2直行抗内折参考，保留起步并只重复稳定周期。
"""R5 straight AntiFold adapter, stdlib only. No compiler, NumPy or serial.

Keep all provided 100Hz positions. Extend only the steady [11,19) cycle;
the unique startup [3,11) is never replayed. dq is a numerical derivative.
"""
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import os
import shutil
import tempfile
import time

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
VERSION='R5_2'
PROFILE='R5_STRAIGHT_ANTIFOLD_SUPPORT_BIAS_OFF'
MODEL=ROOT/'embedded_sim/r5/models/climb_robot_r4_1_torque20.xml'
MODEL_SHA='e11302b42176e7435dc8ac38ef3e0ca4d3bd15c65b4b79d1d9c44b94d43b6321'
LEGS=('front_left','front_right','rear_left','rear_right')
NAMES=[f'{leg}_j{j}' for leg in LEGS for j in range(1,5)]
HEADER=['t_s','phase','swing_leg']+[name+suffix for suffix in ('_q_cmd_rad','_dq_cmd_rad_s','_tau_ff_nm') for name in NAMES]+[leg+'_support' for leg in LEGS]
DIRECTIONS=('forward',)
COUNTS=(1,2,4,6,8,12)


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def require(ok,message):
    if not ok:raise RuntimeError(message)


def identity():
    upstream=HERE/'upstream'
    for line in (upstream/'SHA256SUMS.txt').read_text(encoding='utf-8-sig').splitlines():
        if not line.strip():continue
        expected,name=line.split(maxsplit=1);path=(upstream/name.lstrip('* ')).resolve()
        require(path.is_relative_to(upstream.resolve()),'非法上游清单路径')
        require(sha(path)==expected,'R5_2上游文件身份不符：'+name)
    params=json.loads((upstream/'config/parameters.json').read_text(encoding='utf-8-sig'))
    require(sha(MODEL)==params['model_sha256']==MODEL_SHA,'R5_2与R5共享XML身份不符')
    require(params['period_s']==8 and params['home_s']==3 and params['prepare_s']==.5 and params['output_hz']==100,
            'R5_2时序参数变化，需要重新整合')
    require(params['support_J2_compensation_deg']==0 and params['support_J4_compensation'] is False,
            '本直行版本要求关闭规划中的支撑J2/J4额外偏置')
    config=params['trajectory_config']
    require(config['antifold'] is True and config['air_gain']==.25 and config['level_begin']==1.2 and config['level_end']==2.9,
            'R5_2抗内折/落脚调平参数变化')
    joint_map=json.loads((upstream/'config/joint_map.json').read_text(encoding='utf-8-sig'))
    require(joint_map['joint_order']==NAMES,'R5_2轴顺序不符')
    return dict(version=VERSION,profile=PROFILE,model_sha256=MODEL_SHA,
                source_manifest_sha256=sha(upstream/'SHA256SUMS.txt'),
                reference_sha256=sha(upstream/'samples/reference_100hz_HOME_startup_steady.csv'),
                adapter_sha256=sha(Path(__file__)),direction='forward',rate_hz=100,period_s=8,warmup_s=3,
                prepare_s=.5,trajectory_support_J2_deg=0,trajectory_support_J4_compensation=False,
                yaw_feedback=False)


def cycles_value(cycles):
    require(isinstance(cycles,int) and not isinstance(cycles,bool) and cycles in COUNTS,'R5_2周期数支持1/2/4/6/8/12')
    return cycles


def oracle():
    with (HERE/'upstream/samples/reference_100hz_HOME_startup_steady.csv').open(encoding='utf-8-sig',newline='') as stream:
        reader=csv.reader(stream);require(next(reader)==['time_s']+NAMES,'R5_2权威参考表头不符')
        rows=[]
        for tick,row in enumerate(reader):
            values=list(map(float,row))
            require(len(values)==17 and all(map(math.isfinite,values)) and abs(values[0]-tick*.01)<1e-9,
                    'R5_2参考样本时标或维数不符')
            rows.append(values[1:])
    require(len(rows)==1901,'R5_2权威参考须为HOME＋起步＋稳态，共1901帧')
    require(max(abs(a-b) for a,b in zip(rows[1100],rows[1900]))<1e-10,'R5_2稳态周期端点不闭合')
    return rows


def position(rows,tick):
    if tick<0:return rows[0]
    if tick<len(rows):return rows[tick]
    return rows[1100+(tick-1100)%800]


def stage(tick,end):
    if tick==end:return 'R5_ANTIFOLD_COMPLETE_HOLD',[1,1,1,1]
    if tick<300:return 'R5_ANTIFOLD_HOME',[1,1,1,1]
    half,local=divmod(tick-300,400);group='A' if half%2==0 else 'B'
    name='PREPARE' if local<50 else 'SWING' if local<385 else 'LANDED'
    load=[1,1,1,1]
    if name=='SWING':
        for leg in ((0,3) if group=='A' else (1,2)):load[leg]=0
    return 'R5_ANTIFOLD_'+name+'_'+group,load


def payload(cycles):
    cycles_value(cycles);context=identity();rows=oracle();end=300+800*cycles
    stream=io.StringIO(newline='')
    stream.write(f'# im6014_r4_trajectory version={VERSION} schema=1 rate_hz=100 model_sha256={MODEL_SHA}\n')
    writer=csv.writer(stream,lineterminator='\n');writer.writerow(HEADER)
    for tick in range(end+1):
        q=position(rows,tick)
        neighbors=[position(rows,tick+k) for k in (-2,-1,1,2)]
        dq=[(neighbors[0][j]-8*neighbors[1][j]+8*neighbors[2][j]-neighbors[3][j])/.12 for j in range(16)]
        if tick in (0,end):dq=[0.]*16
        require(all(math.isfinite(v) for v in q+dq),'非有限参考')
        for j in range(16):
            limit=math.radians(70 if j%4==1 else 90)
            require(abs(q[j])<=limit+1e-12,'权威参考超出交付XML规划范围')
        phase,load=stage(tick,end)
        writer.writerow([f'{tick*.01:.2f}',phase,-1]+[format(v,'.17g') for v in q+dq]+[0]*16+load)
    info=dict(context,cycles=cycles,rows=end+1,duration_s=end*.01,
              dq_source='five-point numerical derivative of authoritative positions',
              startup_repeated=False,contact_source='planned phase, not measured',
              preparation_semantics='0.5s position hold, not active load pretransfer',
              hardware_validated=False,hardware_torque_budget_changed=False)
    return stream.getvalue().encode('utf-8'),info


def csv_valid(path,cycles):
    try:
        end=300+800*cycles
        with path.open(encoding='utf-8',newline='') as stream:
            if stream.readline().strip()!=f'# im6014_r4_trajectory version={VERSION} schema=1 rate_hz=100 model_sha256={MODEL_SHA}':return False
            reader=csv.DictReader(stream)
            if reader.fieldnames!=HEADER:return False
            count=0;previous=None
            for row in reader:
                if len(row)!=55 or abs(float(row['t_s'])-count*.01)>1e-8:return False
                phase,load=stage(count,end)
                values=[float(row[k]) for k in HEADER[3:]]
                if not all(map(math.isfinite,values)) or row['phase']!=phase or values[48:]!=load:return False
                q,dq=values[:16],values[16:32]
                if any(values[32:48]):return False
                if any(abs(q[j]+.9*q[j-2])>1e-8 for j in (2,6,10,14)):return False
                if previous and any(load[l]<1 and previous[2][l]==1 for l in range(4)):
                    if previous[2]!=[1]*4 or max(map(abs,previous[1]))>math.radians(1) or max(abs(q[j]-previous[0][j]) for j in range(16))>math.radians(.1):return False
                previous=(q,dq,load);count+=1
            return count==end+1 and max(map(abs,previous[1]))==0 and previous[2]==[1]*4
    except (OSError,ValueError,KeyError,TypeError,csv.Error):return False


def valid(path,cycles,context):
    try:
        meta=json.loads(Path(str(path)+'.manifest.json').read_text(encoding='utf-8'))
        return all(meta.get(k)==v for k,v in context.items()) and meta.get('cycles')==cycles and meta.get('csv_sha256')==sha(path) and csv_valid(path,cycles)
    except (OSError,ValueError,TypeError):return False


def publish(path,data):
    path.parent.mkdir(parents=True,exist_ok=True)
    fd,name=tempfile.mkstemp(prefix=path.name+'.',suffix='.tmp',dir=path.parent);temp=Path(name)
    try:
        with os.fdopen(fd,'wb') as stream:stream.write(data);stream.flush();os.fsync(stream.fileno())
        require(temp.read_bytes()==data,'R5_2轨迹落盘回读不符')
        temp.replace(path)
    finally:
        if temp.exists():temp.unlink()


def prepared(direction='forward',cycles=2,generate=False):
    require(direction=='forward','R5_2只有直行；后退/转向请选择R5_2-1')
    cycles_value(cycles);context=identity()
    key=hashlib.sha256(json.dumps(dict(context,cycles=cycles),sort_keys=True).encode()).hexdigest()[:20]
    path=ROOT/'runtime/R5_2/trajectories'/f'straight_antifold_{cycles}_{key}.csv'
    if valid(path,cycles,context):return path
    require(generate,f'R5_2的{cycles}周期缓存未准备或身份不符；先执行 bash sim.sh R5_2 hw prepare-gaits --cycles {cycles}；未发送运动请求')
    data,info=payload(cycles);info['csv_sha256']=hashlib.sha256(data).hexdigest()
    if path.exists() or Path(str(path)+'.manifest.json').exists():
        backup=path.parent/'cache_backups'/str(time.time_ns());backup.mkdir(parents=True)
        for prior in (path,Path(str(path)+'.manifest.json')):
            if prior.exists():shutil.copy2(prior,backup/prior.name)
    publish(path,data);publish(Path(str(path)+'.manifest.json'),(json.dumps(info,ensure_ascii=False,indent=2)+'\n').encode())
    require(valid(path,cycles,context),'R5_2发布后的缓存检查失败，未发送运动请求')
    return path
