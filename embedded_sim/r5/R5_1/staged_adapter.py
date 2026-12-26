# 功能与用途：准备并校验单足前进分段CSV、静止等待点及缓存身份，不隐式编译或控制硬件。
"""Explicitly prepare the optional R5_1 forward stage references. No motor/suction I/O."""
import csv
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import shutil
import subprocess
import tempfile
import time

HERE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('r5_1_stage_base',HERE/'adapter.py')
base=importlib.util.module_from_spec(spec);spec.loader.exec_module(base)
ROOT=base.ROOT
MARKERS=('R5_STAGE_READY','R5_STAGE_BEFORE_LIFT','R5_STAGE_LANDED')
REVISION=1
LIFT70_PROFILE = dict(lift_profile='lift70', lift_joint_target_deg=70., lift_joint_guarded_peak_deg=69.5,
                      swing_clearance_m=.185, swing_cycle_s=3.25, max_reference_speed_deg_s=80.)


def context(steps, *, lift70=False):
    identity = dict(base.context('forward',steps),segmented=True,stage_control_revision=REVISION,
                    staged_adapter_sha256=base.sha(Path(__file__)))
    if lift70:
        identity.update(LIFT70_PROFILE)
    return identity


def audit_details(line):
    base.require(line.startswith('SEGMENT_AUDIT '),'缺少分段几何记录')
    data=dict(part.split('=',1) for part in line.split()[1:])
    names=('max_body_ik_residual_m','measured_support_drift_m','anchor_mutation_m','hold_body_reference_drift')
    result={name:float(data[name]) for name in names}
    base.require(all(math.isfinite(value) and value>=0 for value in result.values()),'分段几何记录无效')
    base.require(result['anchor_mutation_m']<=1e-12 and result['hold_body_reference_drift']<=1e-12,'分段锚点/机身参考在保持中改变')
    return result


def csv_details(path,steps, *, lift70=False):
    base.steps_value(steps)
    speed_limit = LIFT70_PROFILE['max_reference_speed_deg_s'] if lift70 else 100.
    expected=[('startup',-1),('settle',-1),('R5_STAGE_READY',-1)]
    for n in range(steps):
        leg=base.ORDER[n%4]
        expected.extend([('body_shift',-1),('body_settle',-1),('R5_STAGE_BEFORE_LIFT',leg),
                         ('lift',leg),('travel',leg),('lower',leg),('touchdown',leg),
                         ('R5_STAGE_LANDING_SETTLE',leg),('R5_STAGE_LANDED',leg)])
    expected.append(('done',-1))
    events=[];rows=[]
    with path.open(encoding='utf-8',newline='') as stream:
        base.require(stream.readline().strip()==f'# im6014_r4_trajectory version=R5_1 schema=1 rate_hz=100 model_sha256={base.MODEL_SHA}', '分段CSV模型身份不符')
        reader=csv.DictReader(stream);base.require(reader.fieldnames==base.HEADER,'分段CSV须为标准55列')
        for tick,row in enumerate(reader):
            base.require(len(row)==55 and None not in row and all(v is not None for v in row.values()),'分段CSV维数不符')
            stamp=float(row['t_s']);leg=float(row['swing_leg']);phase=row['phase']
            values=list(map(float,(row[k] for k in base.HEADER[3:])))
            base.require(math.isfinite(stamp) and abs(stamp-tick*.01)<1e-7 and all(map(math.isfinite,values)), '分段CSV时标/数值不符')
            base.require(leg in (-1,0,1,2,3),'分段腿编号无效');leg=int(leg)
            q,dq,tau,load=values[:16],values[16:32],values[32:48],values[48:]
            swing=phase in ('lift','travel','lower','touchdown')
            base.require(load==[0. if swing and l==leg else 1. for l in range(4)] and (not swing or leg>=0), '分段支撑状态不符')
            base.require(not any(tau) and max(map(abs,dq))<=math.radians(speed_limit)+1e-7,
                         f'禁止导入仿真力矩或超过参考速度上限{speed_limit:g}°/s')
            if not events or (phase,leg)!=(events[-1]['phase'],events[-1]['leg']):
                events.append(dict(phase=phase,leg=leg,first=tick,last=tick,start_s=stamp,end_s=stamp))
            else:events[-1].update(last=tick,end_s=stamp)
            rows.append((q,dq,load))
    base.require([(e['phase'],e['leg']) for e in events]==expected,'分段顺序/腿序/次数不符')
    boundaries=[];landed=0
    for event in events:
        phase=event['phase'];end=event['last']
        if phase=='R5_STAGE_LANDED':landed+=1
        if phase not in MARKERS and phase!='done':continue
        base.require(end-event['first']>=2,'等待标记需要连续静止样本')
        a,b=rows[end-1],rows[end]
        base.require(max(map(abs,a[1]+b[1]))<=1e-10 and max(abs(x-y) for x,y in zip(a[0],b[0]))<=1e-10,'等待点不是实际静止端点')
        base.require(all(rows[i][2]==[1.]*4 for i in range(event['first'],end+1)), '等待点必须为四腿计划支撑')
        resume_step=resume_speed=0.
        if end+1<len(rows):
            resume_step=max(abs(x-y) for x,y in zip(b[0],rows[end+1][0]))
            resume_speed=max(map(abs,rows[end+1][1]))
            base.require(resume_step<=math.radians(.1) and resume_speed<=math.radians(1),
                         f'继续时位置/速度边界不连续: {phase} leg={event["leg"]} index={end} -> {end+1}; '
                         f'step_deg={math.degrees(resume_step):.9g} (limit=0.1), '
                         f'speed_deg_s={math.degrees(resume_speed):.9g} (limit=1)')
        if phase=='R5_STAGE_LANDED' and landed==steps:continue
        kind={'R5_STAGE_READY':'ready_for_body','R5_STAGE_BEFORE_LIFT':'body_done_before_lift',
              'R5_STAGE_LANDED':'landed_before_body','done':'complete'}[phase]
        boundaries.append(dict(after_index=end,time_s=event['end_s'],kind=kind,leg=event['leg'],
                               resume_step_deg=math.degrees(resume_step),resume_speed_deg_s=math.degrees(resume_speed)))
    base.require(len(boundaries)==2*steps+1,'分段边界数量不符')
    details = dict(rows=len(rows),duration_s=(len(rows)-1)*.01,phases=events,boundaries=boundaries,
                   single_leg_swings=steps,suction_integration=False,sealed_feet_validated=False,
                   contact_source='planned_not_measured',readiness_source='motor_feedback_only')
    if lift70:
        peaks = []
        guard = LIFT70_PROFILE['lift_joint_guarded_peak_deg']
        for start, end in zip((e for e in events if e['phase']=='lift'),
                              (e for e in events if e['phase']=='touchdown')):
            leg = start['leg']
            peak = max(abs(math.degrees(rows[i][0][4*leg+1])) for i in range(start['first'], end['last']+1))
            base.require(guard-.51 <= peak <= guard+1e-6,
                         f'第{len(peaks)+1}次摆腿 {base.LEGS[leg]} 第二关节峰值 {peak:.6g}° 超出70°档允许范围')
            peaks.append(peak)
        details['lift_joint_peaks_deg'] = peaks
    return details


def valid(path,identity):
    try:
        meta=json.loads(Path(str(path)+'.manifest.json').read_text(encoding='utf-8'))
        lift70 = identity.get('lift_profile') == 'lift70'
        if not all(meta.get(k)==v for k,v in identity.items()) or meta.get('csv_sha256')!=base.sha(path):
            return False
        details = csv_details(path,identity['steps'],lift70=lift70)
        return (meta.get('lift_profile') == identity.get('lift_profile') and
                meta.get('lift_joint_peaks_deg') == details.get('lift_joint_peaks_deg') and
                meta.get('boundaries') == details['boundaries']
                and meta.get('geometry_details')==audit_details(meta.get('geometry_audit','')))
    except (OSError,ValueError,TypeError,KeyError,RuntimeError,csv.Error):return False


def prepared(steps=4,generate=False, *, lift70=False):
    identity=context(steps,lift70=lift70)
    key=hashlib.sha256(json.dumps(identity,sort_keys=True).encode()).hexdigest()[:20]
    path=ROOT/'runtime/R5_1/stages'/f'forward_steps_{steps}_{key}.csv'
    if valid(path,identity):return path
    lift_option = ['--lift70'] if lift70 else []
    base.require(generate,f'分段缓存未准备或过期；先在板端执行 '
                 f'bash sim.sh R5_1 hw stage prepare --steps {steps}{" --lift70" if lift70 else ""}；未发送动作')
    binary=ROOT/'build/R5/r5_1_sim'
    base.require(binary.is_file(),'缺少分段规划程序；先在板端明确R5 hw build')
    emitted=json.loads(subprocess.run([str(binary),'--export-identity'],check=True,capture_output=True,text=True,cwd=ROOT).stdout)
    base.require(all(emitted.get(k)==identity[k] for k in ('version','model_sha256','source_sha256','rate_hz')),'分段规划程序与源码不一致；先板端R5 hw build')
    path.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='prepare_',dir=path.parent) as folder:
        output=Path(folder)/'stages.csv'
        # Preserve stdout with the cache: geometry residuals are evidence, not
        # proof of real suction constraints or measured robot body stability.
        result=subprocess.run([str(binary),'--headless','--check-gait','--segmented',*lift_option,'--cycles',str(steps),
                               '--hardware-trajectory',str(output)],cwd=ROOT,capture_output=True,text=True)
        transcript=result.stdout+'\n'+result.stderr
        evidence=path.parent/f'attempt_{time.time_ns()}.planner.txt'
        evidence.write_text(transcript,encoding='utf-8')
        if result.returncode:
            raise RuntimeError('分段规划检查失败，未发布；记录：'+str(evidence))
        try:
            audit=[line for line in result.stdout.splitlines() if line.startswith('SEGMENT_AUDIT ')]
            base.require(len(audit)==1,'规划缺少分段锚点审计结果')
            meta=dict(identity,**csv_details(output,steps,lift70=lift70),csv_sha256=base.sha(output),geometry_audit=audit[0],
                      geometry_details=audit_details(audit[0]),hardware_validated=False,compiled_reference_only=True)
        except (OSError,ValueError,RuntimeError,KeyError,csv.Error) as error:
            failed=path.parent/'failed_exports'/str(time.time_ns());failed.mkdir(parents=True)
            if output.exists():shutil.copy2(output,failed/'stages.csv')
            shutil.copy2(evidence,failed/'planner.txt')
            (failed/'error.txt').write_text(str(error)+'\n',encoding='utf-8')
            raise RuntimeError(str(error)+'；未发布；失败记录：'+str(failed)) from error
        metadata=Path(folder)/'meta.json';metadata.write_text(json.dumps(meta,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
        if path.exists() or Path(str(path)+'.manifest.json').exists():
            backup=path.parent/'cache_backups'/str(time.time_ns());backup.mkdir(parents=True)
            for old in (path,Path(str(path)+'.manifest.json')):
                if old.exists():shutil.copy2(old,backup/old.name)
        output.replace(path);metadata.replace(Path(str(path)+'.manifest.json'))
        Path(str(path)+'.planner.txt').write_text(transcript,encoding='utf-8')
    base.require(valid(path,identity),'分段缓存发布后检查失败；未发送动作')
    return path
