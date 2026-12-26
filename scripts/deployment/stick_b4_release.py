"""TQ3588 B4. Offline check and explicitly isolated installation are separate."""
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
PREFIX='stick-b4-final.'
BUILDS=('build/R5','build/R5_free')
PACKAGE=Path('/root/R5-Stick-B4r3.zip')
PREVIOUS_PACKAGE='fc78fdbaa5be13b00d7309db3b1edb059499838df75a8c40e137d78fc7741b25'
R5_TARGETS=('r5ctl','r5_stage_pty_motors','r5_1_stage_control_test','r5_scheduler_trial_test','r5_async_csv_test',
            'r5_biped_stage_control_test','r5_reply_buffer_test','r5_cycle_timing_test','r5_2_1_export')
FREE_TARGETS=('r5_stick_model','r5_stick_plan','r5_1_free_sim','r5_free_swing_clock_test',
              'r5_1_free_online_segment_test')
OUTPUTS=('build/R5/r5ctl','build/R5/r4_pty_motors','build/R5_free/r5_stick_model',
         'build/R5_free/r5_stick_plan','build/R5/r5_2_1_export')
CORE=('R5-configure','R5-build','R5','R5_free-configure','R5_free-build','R5_free',
      'unit-stick','unit-free_control','monitor','baseline','cycles','transfer','coordinator','drift','undo','matrix')
VIRTUAL=('pty-pinned','pty-legacy')

SPAWN_HELPER="""    if name!='r4_pty_motors':
        return original(args,*a,**kw)
    helper=Path.cwd()/'build/R5/r4_pty_motors'
    if (len(args)!=9 or Path(args[3]).absolute()!=helper or
            list(map(int,args[4:]))!=list(kw.get('pass_fds',()))):
        raise RuntimeError('unexpected native PTY command')
    child=original(args,*a,**kw)
    try:
        bounds=schedule_emulator(child,emulator[0],helper)
        print('EMULATOR_RR',child.pid,emulator[0],bounds,flush=True)
        return child
    except BaseException:
        child.kill()
        child.wait()
        raise
"""

# Python 3.10 can defer failure reporting until after tearDown. Capture the
# counters for all cases before cleanup and filter the completed log later.
OBSERVE="""
    original_teardown=cls.tearDown
    def report_failure(self):
        try:
            channels=self.motors.stats()['channels']
            print('EMULATOR',self._testMethodName,'frames',[c['frames'] for c in channels],
                  'service_peak_us',[c['max_native_service_us'] for c in channels],flush=True)
        finally:
            original_teardown(self)
    cls.tearDown=report_failure
"""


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
            '仅在隔离的 TQ3588 上运行 /root/R5-Stick-B4r3.zip')
    idle(report=True)
    with ZipFile(PACKAGE) as z:
        require(z.testzip() is None,'压缩包损坏')
        manifest=json.loads(z.read('batch.json'))
        before,after=manifest['before'],manifest['after']
        require(len(after)==10 and after.keys()<=before.keys() and
                [k for k,v in before.items() if v is None]==[SRC+'/tests/stick_transfer_test.py'] and
                all((ROOT/k).resolve()==ROOT/k and '..' not in Path(k).parts
                    and not Path(k).is_absolute() for k in before),'清单异常')
        files={k:z.read(k) for k in after}
        require(all(sha256(b).hexdigest()==after[k] for k,b in files.items()),'包内文件不符')
        suite=z.read('stick_b4_suite.py').decode()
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
           for name,count in (('free_control',18),('stick',20))]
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
    require(receipt.resolve()==receipt and receipt.is_file(),'缺少离线核验回执')
    saved=json.loads(receipt.read_bytes())
    expected=evidence(tmp,manifest,labels)
    # B4r3 changes only the PTY driver. Accept the exact B4 core evidence
    # without rewriting it. Never import an earlier virtual or final pass.
    if not complete and saved.get('package')==PREVIOUS_PACKAGE:
        expected['package']=PREVIOUS_PACKAGE
    require(saved==expected,'离线核验回执、源码、构建或日志不匹配')


def explain(log,tmp):
    """Read preserved output after the child has exited. No polling during tests."""
    lines=log.read_text(errors='replace').splitlines()
    failed=set(re.findall(r'^(?:FAIL|ERROR): (test_\w+)', '\n'.join(lines), re.M))
    test=''
    for line in lines:
        match=re.match(r'(test_\w+) \(',line)
        if match:
            test=match[1]
        if test not in failed or 'R5 stage evidence: ' not in line:
            continue
        folder=Path(line.split('R5 stage evidence: ',1)[1].strip())
        path=folder/'stdout.txt'
        if (folder.parent!=tmp/'build/R5/Testing' or not folder.name.startswith('r5_stage_')
                or path.resolve()!=path or not path.is_file()):
            continue
        last='before STICK'
        with path.open(errors='replace') as stream:
            for row in stream:
                if 'STICK run=' in row:
                    last=row.strip()[:65]
                if 'FAULT_HOLD:' in row:
                    print('EVIDENCE',test,last,row.split(';')[0].strip()[:175],flush=True)
                    break
    print('PTY_FAILURES',len(failed),log,flush=True)


def queue_check(tmp):
    from stick_b4_timing import prepare,run_pair
    cpus=sorted(os.sched_getaffinity(0))
    require(len(cpus)==8,'需要 TQ3588 的 8 个可用核心')
    groups=((cpus[7],),(cpus[6],))
    out=Path(tempfile.mkdtemp(prefix='queue-',dir=tmp))
    print('QUEUE_DIR',out,'groups',groups,'RR1 emulator only',flush=True)
    with ZipFile(PACKAGE) as z:
        prepare(out,z,queue=True)
    results={}
    # Independent, fresh PTYs for every arm. Any miss on either candidate
    # blocks the long run. Never repeat until a single favourable run.
    for tag in ('D1','D2'):
        results[tag]=run_pair(out,tag,cpus,groups,rr=True)
    (out/'summary.json').write_text(json.dumps(results))
    print('QUEUE_RESULT',results,flush=True)
    require(all(results[k]==(12000,0,0) for k in ('D1','D2')),
            'QUEUE_BLOCKED 虚拟电机单独设置 RR 后仍有超时，未启动完整回归')
    return groups


def virtual(tmp,manifest):
    previous(tmp,manifest,False)
    require(not (tmp/'batch-ok.json').exists(),'已有完整回执')
    os.chdir(tmp)
    env=environment(tmp)
    print('CORE_OK',tmp,'unchanged source, binaries and logs',flush=True)
    emulator,client=queue_check(tmp)
    previous(tmp,manifest,False)
    # Keep the same native responder as in the core receipt, without changes
    # to either poll loop. Only test processes receive these CPU masks.
    pin=f"""sys.path.insert(0,{str(PACKAGE)!r})
from stick_b4_timing import schedule_emulator
sys.path.pop(0)
emulator={emulator!r}
client={client!r}
planner=pin['r5_stick_plan']
driver=set(cpus)-set(emulator)-set(client)-{{planner}}
if (not driver or set(emulator) & set(client) or planner in emulator+client
        or not set(emulator+client)<=set(cpus)):
    raise RuntimeError('test affinity overlap')
os.sched_setaffinity(0,driver)
pin.update(r4_pty_motors=','.join(map(str,emulator)),r5ctl=','.join(map(str,client)))
"""
    marker="print('PTY',mode,pin,flush=True)"
    code=batch.PTY.replace(marker,pin+marker).replace('    suite=(',OBSERVE+'    suite=(')
    hook='    return original(args,*a,**kw)'
    require(code.count(hook)==1 and pin in code and OBSERVE in code and
            'refuse non-PTY config' in code,'PTY guard')
    code=code.replace(hook,SPAWN_HELPER)
    pinned=tmp/'pinned-ok.json'
    for label,count in zip(VIRTUAL,(25,14)):
        log=tmp/(label+'.log')
        require(log.resolve()==log,'unexpected PTY log')
        if label=='pty-pinned' and pinned.is_file():
            require(pinned.resolve()==pinned and
                    json.loads(pinned.read_bytes())==evidence(tmp,manifest,CORE+(label,)),
                    '分核测试或构建已变化')
            print('PRIOR_OK pty-pinned 25',flush=True)
            continue
        if log.exists():
            prior=log.rename(Path(tempfile.mkdtemp(prefix='prior-',dir=tmp))/log.name)
            print('PRIOR_LOG',prior,flush=True)
        try:
            run(label,['python3','-u','-c',code,label[4:],'build/R5/r5ctl',MODEL],env,timeout=1800)
        finally:
            if log.is_file():
                lines=log.read_text(errors='replace').splitlines()
                print(next((s for s in lines if s.startswith('PTY ')),'PTY launch unconfirmed'),flush=True)
                if any(s.startswith(('FAIL:', 'ERROR:')) for s in lines):
                    failed=set(re.findall(r'^(?:FAIL|ERROR): (test_\w+)', '\n'.join(lines), re.M))
                    for s in lines:
                        if 'EMULATOR test_' in s and s.split('EMULATOR ',1)[1].split()[0] in failed:
                            print(s[s.index('EMULATOR test_'):][:200],flush=True)
                    explain(log,tmp)
            idle()
        text=log.read_text(errors='replace')
        require(f'Ran {count} tests in ' in text and text.rstrip().endswith('\nOK'),label+' incomplete')
        verified=text.count('EMULATOR_RR ')
        print('RR_VERIFIED',label,verified,flush=True)
        require(verified>=count,label+' missing native PTY scheduling evidence')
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
    print('B4_OFFLINE_OK',tmp,digest(receipt),flush=True)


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
    run('transfer',['python3','-u',SRC+'/tests/stick_transfer_test.py',
                    ROOT/OUTPUTS[3],tmp/OUTPUTS[3]],env,timeout=1800)
    text=(tmp/'transfer.log').read_text()
    require('TRANSFER 3 / 3 blocked []' in text and text.count('EXIT_OK ')==12
            and text.count('RETURN_EXIT ')==4 and 'RETURN_ROLLBACK identical' in text,
            '换向或撤销复核不完整')
    print('TRANSFER 3 / 3, exits 12 + 4, rollback identical',flush=True)
    for label,marker in (('coordinator','COORDINATOR 3 / 3'),('drift','DRIFT '),('undo','RESTORE_AND_MATCH 11 / 11'),
                         ('matrix','MATRIX 145 / 145 []')):
        run(label,['python3','-u','-c',suite,label],env,timeout=3600)
        text=(tmp/(label+'.log')).read_text()
        require(marker in text,label+' incomplete')
        for line in text.splitlines():
            if line.startswith(('COORDINATOR ','DRIFT ','RESTORE_AND_MATCH ','MATRIX ')):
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
        backup=Path(tempfile.mkdtemp(prefix='before-stick-b4.',dir='/root'))
        print('BACKUP',backup,flush=True)
        cal=hashes()
        (backup/'cal.json').write_text(json.dumps(cal,indent=2))
        shutil.copyfile(tmp/'batch-ok.json',backup/'batch-ok.json')
        archive=backup/'old.tar'
        old=[k for k in files if manifest['before'][k] is not None]
        added=[k for k in files if k not in old]
        (backup/'added.json').write_text(json.dumps(added))
        sp.run(['tar','-cpf',archive,*old,*BUILDS],check=True)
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
                if name in old:
                    shutil.copymode(name,staged)
                else:
                    require(not Path(name).exists() and not Path(name).is_symlink(),'新增路径冲突')
                    staged.chmod(0o644)
                staged.replace(name)
            final={**manifest['before'],**manifest['after']}
            verify(ROOT,final)
            # Rebuild the servo status provider and both step exporters.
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
            print('B4_INSTALL_FAILED',backup,flush=True)
            if changed:
                stop_monitor()
                idle()
                for path in BUILDS:
                    Path(path).rename(backup/('failed-'+Path(path).name))
                sp.run(['tar','-xpf',archive],check=True)
                for name in added:
                    if Path(name).exists():
                        verify(ROOT,{name:manifest['after'][name]})
                        Path(name).rename(backup/('failed-'+Path(name).name))
                verify(ROOT,manifest['before'])
                require(hashes()==cal,'配置变化，保持隔离并核实')
            call('systemctl','start',*MONITOR)
            check_monitor()
            idle(report=True)
            print('B4_ORIGINAL_RESTORED',flush=True)
            raise
        print('B4_INSTALL_OK',len(files),'files, 4 configurations unchanged',backup,flush=True)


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
