"""TQ3588 B3. Offline check and explicitly isolated installation are separate."""
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import shutil
import subprocess as sp
import sys
import tempfile
from zipfile import ZipFile

import stick_batch_check as batch
from stick_batch_check import ROOT, TESTS, MODEL, idle, verify, run
import install_stick_b2 as ops
from install_stick_b2 import require, hashes, check_monitor, stop_monitor, MONITOR, call

SRC='embedded_sim/r5/free_planner'
PREFIX='stick-b3-final.'
BUILDS=('build/R5','build/R5_free')
PACKAGE=Path('/root/R5-Stick-B3.zip')
R5_TARGETS=('r5ctl','r5_stage_pty_motors','r5_1_stage_control_test','r5_scheduler_trial_test','r5_async_csv_test',
            'r5_biped_stage_control_test','r5_reply_buffer_test','r5_cycle_timing_test','r5_2_1_export')
FREE_TARGETS=('r5_stick_model','r5_stick_plan','r5_1_free_sim','r5_free_swing_clock_test',
              'r5_1_free_online_segment_test')
OUTPUTS=('build/R5/r5ctl','build/R5/r4_pty_motors','build/R5_free/r5_stick_model',
         'build/R5_free/r5_stick_plan','build/R5/r5_2_1_export')
CORE=('R5-configure','R5-build','R5','R5_free-configure','R5_free-build','R5_free',
      'unit-stick','unit-free_control','monitor','baseline','cycles','drift','undo','matrix')
VIRTUAL=('pty-pinned','pty-legacy')


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def environment(folder):
    env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',IM6014_JOBS='2',
             PYTHONPATH=f'{folder}/suction/src:{folder}:{folder}/{TESTS}:{folder}/{SRC}/tests')
    env.pop('PYTHONOPTIMIZE',None)
    return env


def inputs():
    require(__debug__ and sys.platform=='linux' and os.geteuid()==0 and ROOT.resolve()==ROOT
            and Path(sys.argv[0]).absolute()==PACKAGE and PACKAGE.resolve()==PACKAGE,
            '仅在隔离的 TQ3588 上运行 /root/R5-Stick-B3.zip')
    idle(report=True)
    with ZipFile(PACKAGE) as z:
        require(z.testzip() is None,'压缩包损坏')
        manifest=json.loads(z.read('batch.json'))
        before,after=manifest['before'],manifest['after']
        require(len(after)==8 and after.keys()<=before.keys() and
                all(before[k] and (ROOT/k).resolve()==ROOT/k and '..' not in Path(k).parts
                    and not Path(k).is_absolute() for k in before),'清单异常')
        files={k:z.read(k) for k in after}
        require(all(sha256(b).hexdigest()==after[k] for k,b in files.items()),'包内文件不符')
        suite=z.read('stick_b3_suite.py').decode()
    verify(ROOT,before)
    return manifest,files,suite


def build(folder,env,servo):
    name,source,targets,pattern,count=(
        ('R5','embedded_sim/r5',R5_TARGETS,
         'reply_buffer|cycle_timing|scheduler_trial|async_csv|1_stage_control|biped_stage_control',6)
        if servo else ('R5_free',SRC,FREE_TARGETS,'free_online_segment|free_clock|free_entry',3))
    b='build/'+name
    run(str(folder/(name+'-configure')),['cmake','-S',source,'-B',b,
            '-DCMAKE_BUILD_TYPE=Release','-DBUILD_TESTING=ON'],env)
    run(str(folder/(name+'-build')),['cmake','--build',b,'--parallel','2','--target',*targets],env)
    run(str(folder/name),['ctest','--test-dir',b,'-R','^r5_('+pattern+')$',
            '--no-tests=error','--output-on-failure'],env)
    require(f'0 tests failed out of {count}' in (folder/(name+'.log')).read_text(),'原生回归数量异常')


def python_tests(folder,env,free_only=False):
    cases=[('unit-'+name,['python3','-m','unittest','discover','-s','coordination/tests',
                           '-p','test_'+name+'.py'],f'Ran {count} tests')
           for name,count in (('free_control',17),('stick',13))]
    cases.extend([('monitor',['bash','sim.sh','monitor','test'],'Ran 66 tests'),
                  ('baseline',['bash','sim.sh','combined-free','check-baseline'],'9/9 原自由参考'),
                  ('cycles',['bash','sim.sh','motor-only','check-cycles'],'40 组多周期参考核验通过')])
    for label,cmd,marker in (cases[:1] if free_only else cases):
        run(str(folder/label),cmd,env)
        require(marker in (folder/(label+'.log')).read_text(),label+' incomplete')


def evidence(tmp,manifest,labels):
    verify(ROOT,manifest['before'])
    verify(tmp,{**manifest['before'],**manifest['after']})
    names=OUTPUTS+tuple(k+'.log' for k in labels)
    require(all((tmp/k).resolve()==tmp/k and (tmp/k).is_file() for k in names),'回执路径异常')
    return dict(package=digest(PACKAGE),manifest=manifest,
                evidence={k:digest(tmp/k) for k in names})


def previous(tmp,manifest,complete):
    require(tmp.parent==Path('/root') and tmp.name.startswith(PREFIX)
            and tmp.resolve()==tmp and tmp.is_dir() and tmp.stat().st_uid==0
            and (tmp.stat().st_mode & 0o077)==0,'仅使用本包独立核验目录')
    receipt=tmp/('batch-ok.json' if complete else 'core-ok.json')
    labels=CORE+VIRTUAL if complete else CORE
    require(receipt.resolve()==receipt and receipt.is_file() and
            json.loads(receipt.read_bytes())==evidence(tmp,manifest,labels),'缺少匹配的离线核验回执')


def virtual(tmp,manifest):
    previous(tmp,manifest,False)
    require(not (tmp/'batch-ok.json').exists(),'已有完整回执')
    os.chdir(tmp)
    env=environment(tmp)
    # Restrict the Python driver and the three PTY children to separate CPUs.
    # Retain the mandatory four distinct /dev/pts checks for every r5ctl.
    code=batch.PTY.replace('def spawn(', 'os.sched_setaffinity(0,cpus[:-3])\ndef spawn(')
    require(code!=batch.PTY and 'refuse non-PTY config' in code,'PTY guard')
    pinned=tmp/'pinned-ok.json'
    for label,count in zip(VIRTUAL,(24,14)):
        log=tmp/(label+'.log')
        require(log.resolve()==log,'unexpected PTY log')
        if label=='pty-pinned' and pinned.is_file():
            require(pinned.resolve()==pinned and
                    json.loads(pinned.read_bytes())==evidence(tmp,manifest,CORE+(label,)),
                    '分核测试或构建已变化')
            print('PRIOR_OK pty-pinned 24',flush=True)
            continue
        if log.exists():
            log.rename(Path(tempfile.mkdtemp(prefix='prior-',dir=tmp))/log.name)
        run(label,['python3','-u','-c',code,label[4:],'build/R5/r5ctl',MODEL],env,timeout=1800)
        text=log.read_text(errors='replace')
        require(f'Ran {count} tests in ' in text and text.rstrip().endswith('\nOK'),label+' incomplete')
        if label=='pty-pinned':
            for profile in ('pair-v3','v4-30-optimized'):
                durations=dict(re.findall('RESUME '+profile+r' ws mode (early|center) request_to_go_ms (\d+)',text))
                require(set(durations)=={'early','center'},profile+' timing incomplete')
                saved=int(durations['center'])-int(durations['early'])
                print('TIMING',profile,'saved_ms',saved,flush=True)
                require(saved>0 and re.search(r'STICK_PLAN '+profile+r' gate 2 key s hit plan_ms \d+ overlap_ms [1-9]\d*',text),
                        '未验证提前规划 '+profile)
            require('STICK_PLAN pair-v3 gate 2 key s redirect' in text and
                    'STICK_PLAN v4-30-standard gate 2 key w hit' in text,'未验证改向或续步')
            previous(tmp,manifest,False)
            with pinned.open('x') as fp:
                json.dump(evidence(tmp,manifest,CORE+(label,)),fp,sort_keys=True)
    previous(tmp,manifest,False)
    idle(report=True)
    receipt=tmp/'batch-ok.json'
    with receipt.open('x') as fp:
        json.dump(evidence(tmp,manifest,CORE+VIRTUAL),fp,sort_keys=True,indent=2)
    print('B3_OFFLINE_OK',tmp,digest(receipt),flush=True)


def check(manifest,files,suite):
    tmp=Path(tempfile.mkdtemp(prefix=PREFIX,dir='/root'))
    print('CHECK_DIR',tmp,flush=True)
    with sp.Popen(['tar','-C',ROOT,'--exclude=./build','--exclude=./logs','--exclude=./suction/log',
                   '--exclude=./.git','--exclude=__pycache__','-cf','-','.'],stdout=sp.PIPE) as src:
        sp.run(['tar','-C',tmp,'-xf','-'],stdin=src.stdout,check=True)
        src.stdout.close()
        require(src.wait()==0,'复制失败')
    # tar restores the source directory mode on "." as well as its children.
    tmp.chmod(0o700)
    verify(tmp,manifest['before'])
    for name in ('build','runtime','controllers','coordination','monitoring','suction',SRC,'scripts'):
        require((tmp/name).resolve()==tmp/name,'临时目录有外部链接 '+name)
    for name,data in files.items():
        (tmp/name).write_bytes(data)
    verify(tmp,manifest['after'])
    os.chdir(tmp)
    env=environment(tmp)
    build(tmp,env,True)
    build(tmp,env,False)
    python_tests(tmp,env)
    for label,marker in (('drift','DRIFT '),('undo','RESTORE_AND_MATCH 11 / 11'),
                         ('matrix','MATRIX 138 / 138 []')):
        run(label,['python3','-u','-c',suite,label],env,timeout=3600)
        text=(tmp/(label+'.log')).read_text()
        require(marker in text,label+' incomplete')
        for line in text.splitlines():
            if line.startswith(('DRIFT ','RESTORE_AND_MATCH ','MATRIX ')):
                print(line,flush=True)
    idle()
    with (tmp/'core-ok.json').open('x') as fp:
        json.dump(evidence(tmp,manifest,CORE),fp,sort_keys=True)
    virtual(tmp,manifest)


def install(tmp,manifest,files):
    previous(tmp,manifest,True)
    os.chdir(ROOT)
    env=environment(ROOT)
    os.environ.update(PYTHONPATH=env['PYTHONPATH'],PYTHONDONTWRITEBYTECODE='1')
    sys.path.insert(0,str(ROOT))
    require(all((ROOT/n).resolve()==ROOT/n and (ROOT/n).is_dir()
                and (ROOT/n).stat().st_dev==ROOT.parent.stat().st_dev for n in BUILDS),
            '正式构建目录异常')
    check_monitor()
    from coordination.ownership import control_lock,run_dir
    with control_lock(exclusive=True):
        state=run_dir()/'state.json'
        require(not state.exists() or json.loads(state.read_bytes())['active'] is False,'联合任务未结束')
        idle()
        backup=Path(tempfile.mkdtemp(prefix='before-stick-b3.',dir='/root'))
        print('BACKUP',backup,flush=True)
        cal=hashes()
        (backup/'cal.json').write_text(json.dumps(cal,indent=2))
        shutil.copyfile(tmp/'batch-ok.json',backup/'batch-ok.json')
        archive=backup/'old.tar'
        sp.run(['tar','-cpf',archive,*files,*BUILDS],check=True)
        sp.run(['tar','-df',archive],check=True)
        previous(tmp,manifest,True)
        idle()
        changed=False
        try:
            stop_monitor()
            idle()
            verify(ROOT,manifest['before'])
            require(hashes()==cal,'配置变化')
            changed=True
            for name,data in files.items():
                staged=backup/('incoming-'+Path(name).name)
                staged.write_bytes(data)
                shutil.copymode(name,staged)
                staged.replace(name)
            final={**manifest['before'],**manifest['after']}
            verify(ROOT,final)
            # Both consumers of pair_v3.hpp must be rebuilt together.
            build(backup,env,True)
            ops.build_and_verify(vars(batch),backup)
            python_tests(backup,env,free_only=True)
            verify(ROOT,final)
            require(hashes()==cal,'配置摘要变化')
            idle()
            call('systemctl','start',*MONITOR)
            check_monitor()
            idle(report=True)
            require(hashes()==cal,'恢复监控后配置变化')
        except BaseException:
            print('B3_INSTALL_FAILED',backup,flush=True)
            if changed:
                stop_monitor()
                idle()
                for path in BUILDS:
                    Path(path).rename(backup/('failed-'+Path(path).name))
                sp.run(['tar','-xpf',archive],check=True)
                verify(ROOT,manifest['before'])
                require(hashes()==cal,'配置变化，保持隔离并核实')
            call('systemctl','start',*MONITOR)
            check_monitor()
            idle(report=True)
            print('B3_ORIGINAL_RESTORED',flush=True)
            raise
        print('B3_INSTALL_OK',len(files),'files, 4 configurations unchanged',backup,flush=True)


if __name__=='__main__':
    manifest,files,suite=inputs()
    if sys.argv[1:]==['check']:
        check(manifest,files,suite)
    elif len(sys.argv)==3 and sys.argv[1]=='--recheck-pty':
        virtual(Path(sys.argv[2]),manifest)
    elif len(sys.argv)==3 and sys.argv[1]=='--install-isolated':
        install(Path(sys.argv[2]),manifest,files)
    else:
        raise SystemExit('请先执行 check，仅限停服隔离期间')
