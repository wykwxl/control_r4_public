# 功能与用途：校验R5_2-1上游与模型身份，准备前后左右有限对角步态的100Hz参考缓存。
"""Finite R5 WSAD preparation. No implicit compiler or serial access."""
import csv
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
import tempfile

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
MODEL=ROOT/'embedded_sim/r5/models/climb_robot_r4_1_torque20.xml'
CONFIG=ROOT/'runtime/R5/hardware.conf'
VERSION='R5_2-1'
MODEL_SHA='e11302b42176e7435dc8ac38ef3e0ca4d3bd15c65b4b79d1d9c44b94d43b6321'
LEGS=('front_left','front_right','rear_left','rear_right')
NAMES=[f'{leg}_j{j}' for leg in LEGS for j in range(1,5)]
HEADER=['t_s','phase','swing_leg']+[name+suffix for suffix in ('_q_cmd_rad','_dq_cmd_rad_s','_tau_ff_nm') for name in NAMES]+[leg+'_support' for leg in LEGS]
DIRECTIONS=('forward','backward','left','right')
COUNTS=(1,2,4,8)


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def source_identity():
    manifest=json.loads((HERE/'upstream/SHA256SUMS.json').read_text(encoding='utf-8'))
    for name,expected in manifest.items():
        path=(HERE/'upstream'/name).resolve()
        if not path.is_relative_to((HERE/'upstream').resolve()) or sha(path)!=expected:
            raise RuntimeError('R5上游源文件身份不符：'+name)
    if sha(MODEL)!=MODEL_SHA:raise RuntimeError('R5 XML与本步态要求的revision-4模型不符')
    paths=sorted([*(HERE/'upstream/src').rglob('*.cpp'),*(HERE/'upstream/src').rglob('*.hpp'),
                  *(HERE/'upstream/include').rglob('*.hpp'),HERE/'src/export.cpp'])
    payload=''.join(p.relative_to(HERE).as_posix()+':'+sha(p)+'\n' for p in paths)
    return hashlib.sha256(payload.encode()).hexdigest()


def context(direction,cycles):
    if direction not in DIRECTIONS or cycles not in COUNTS:raise RuntimeError('方向为forward/backward/left/right；周期数为1/2/4/8')
    return dict(version=VERSION,direction=direction,cycles=cycles,model_sha256=MODEL_SHA,
                source_sha256=source_identity(),adapter_sha256=sha(Path(__file__)),yaw_feedback=False)


def csv_valid(path,direction,cycles):
    try:
        with path.open(encoding='utf-8',newline='') as stream:
            if stream.readline().strip()!=f'# im6014_r4_trajectory version={VERSION} schema=1 rate_hz=100 model_sha256={MODEL_SHA}':return False
            reader=csv.DictReader(stream)
            if reader.fieldnames!=HEADER:return False
            count=0;last=None;previous=None
            for row in reader:
                if len(row)!=55 or abs(float(row['t_s'])-count*.01)>1e-7:return False
                values=[float(row[k]) for k in HEADER[3:]]
                if not all(map(math.isfinite,values)):return False
                q=values[:16];dq=values[16:32]
                if any(abs(q[j])>1e-11 or abs(dq[j])>1e-11 for j in (3,7,11,15)):return False
                if any(abs(q[j]+.9*q[j-2])>1e-9 for j in (2,6,10,14)):return False
                if any(v!=0 for v in values[32:48]):return False
                load=values[48:]
                if load not in ([1.,1.,1.,1.],[0.,1.,1.,0.],[1.,0.,0.,1.]):return False
                if count<300 and (row['phase']!='HOME_REFERENCE' or any(q) or any(dq)):return False
                if 300<=count<300+700*cycles and not row['phase'].startswith('TELEOP_'+direction+'/'):return False
                # No omitted source samples, and only stationary all-support
                # boundaries can receive the shared support controller's wait.
                if previous and any(load[i]<1 and previous[2][i]==1 for i in range(4)):
                    if previous[2]!=[1.]*4 or max(map(abs,previous[1]))>math.radians(1) or max(abs(q[j]-previous[0][j]) for j in range(16))>math.radians(.1):return False
                previous=(q,dq,load);count+=1;last=row
            return count==301+700*cycles and last['phase']=='COMPLETE_HOLD' and max(map(abs,previous[1]))<1e-10 and previous[2]==[1.]*4
    except (OSError,ValueError,TypeError,KeyError,csv.Error):return False


def valid(path,identity):
    try:
        meta=json.loads(Path(str(path)+'.manifest.json').read_text(encoding='utf-8'))
        return all(meta.get(k)==v for k,v in identity.items()) and meta.get('csv_sha256')==sha(path) and csv_valid(path,identity['direction'],identity['cycles'])
    except (OSError,ValueError,TypeError):return False


def prepared(direction='forward',cycles=2,generate=False):
    identity=context(direction,cycles)
    key=hashlib.sha256(json.dumps(identity,sort_keys=True).encode()).hexdigest()[:20]
    path=ROOT/'runtime/R5/trajectories'/f'{direction}_{cycles}_{key}.csv'
    if valid(path,identity):return path
    if not generate:raise RuntimeError(f'R5动作缓存未准备或身份不符；先执行 bash sim.sh R5_2-1 hw prepare-gaits --direction {direction} --cycles {cycles}')
    binary=ROOT/'build/R5/r5_2_1_export'
    if not binary.is_file():raise RuntimeError('缺少R5导出程序；先在板端执行 bash sim.sh R5 hw build')
    path.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='prepare_',dir=path.parent) as folder:
        output=Path(folder)/'gait.csv'
        subprocess.run([str(binary),'--direction',direction,'--cycles',str(cycles),'--output',str(output)],cwd=ROOT,check=True)
        emitted=json.loads(Path(str(output)+'.source.json').read_text(encoding='utf-8'))
        if any(emitted.get(k)!=identity[k] for k in ('version','direction','cycles','model_sha256','source_sha256','yaw_feedback')):
            raise RuntimeError('导出程序源码/模型身份过期；重新板端R5 hw build')
        if not csv_valid(output,direction,cycles):raise RuntimeError('新动作CSV时标、关节、阶段或支撑边界检查失败；未发布')
        meta=dict(identity,csv_sha256=sha(output),rows=301+700*cycles,duration_s=3+7*cycles,
                  period_s=7,warmup_s=3,hardware_validated=False,contact_source='planned_not_measured',
                  motor_gains='existing bounded support PD; simulator 120/2.5 and 20Nm not copied')
        metadata=Path(folder)/'meta.json';metadata.write_text(json.dumps(meta,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
        # A mismatched old cache is retained for inspection. Runtime never
        # generates/replaces a plan; only explicit preparation reaches here.
        if path.exists() or Path(str(path)+'.manifest.json').exists():
            backup=Path(folder)/'old';backup.mkdir()
            for old in (path,Path(str(path)+'.manifest.json')):
                if old.exists():shutil.copy2(old,backup/old.name)
            retained=path.parent/(path.stem+'_previous')
            if retained.exists():raise RuntimeError('已有旧缓存备份，请先检查；未覆盖')
            shutil.copytree(backup,retained)
        output.replace(path);metadata.replace(Path(str(path)+'.manifest.json'))
    return path
