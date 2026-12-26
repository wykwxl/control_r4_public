"""TQ3588 release. Separate offline PTY qualification and isolated installation."""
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
from stick_batch_check import ROOT, MODEL, TESTS, idle, verify, run
from stick_b4_release import (CORE, OUTPUTS, OBSERVE, build, environment, explain,
                              python_tests, require)
from stick_integration_check import digest, stage
import install_stick_b2 as ops


PACKAGE = Path('/root/R5-Stick-Final.zip')
SOFTWARE = 'd6a92ed5976986873b06babb49453a87d40a0032c82b85c77fbdfe541346044f'
TEST = TESTS+'/stick_pty_test.py'
REPORT = Path('/root/stick-report.pu94jygf')
PREFIX = 'stick-final.'
GROUPS = (('pinned',26),('legacy',14))
BUILDS = ('build/R5','build/R5_free')
EXTRA = ('controllers/r4/tests/pty_motors.cpp','controllers/r4/tests/pty_test.py',
         'coordination/ownership.py','coordination/motor_only.py','monitoring/server.py',
         'config_templates/r5_hardware.conf.example',TESTS+'/p002_reference.txt',MODEL)


def private(folder):
    require(folder.parent==Path('/root') and folder.resolve()==folder and
            folder.is_dir() and folder.stat().st_uid==0 and not folder.stat().st_mode & 0o077,
            '核验目录路径或权限异常')


def inventory(root,names):
    result={}
    for name in names:
        path=root/name
        require(path.resolve()==path and path.is_file(),'缺少核验文件 '+str(path))
        result[name]=digest(path)
    return result


def software(manifest,prior):
    private(REPORT)
    receipt=REPORT/'software-ok.json'
    require(receipt.resolve()==receipt and receipt.is_file(),'缺少软件整合回执')
    saved=json.loads(receipt.read_bytes())
    names=[label+'.log' for label in (*CORE,'intent','chains')]
    require(saved['software_only'] is True and saved['package']==SOFTWARE and
            saved['manifest']==prior and saved['logs']==inventory(REPORT,names),
            '软件整合回执或日志不匹配')
    # The only new delta from the integration run is the PTY test itself.
    require(manifest['before']==prior['before'] and TEST in prior['after'] and
            manifest['after']=={**prior['after'],TEST:manifest['after'][TEST]},
            '与整合验证版本有非测试差异')
    verify(ROOT,manifest['before'])
    return digest(receipt)


def intent(logs,env):
    run(str(logs/'intent'),['python3','-B','-m','unittest','discover','-s',
        'coordination/tests','-p','test_stick_intent.py'],env)
    text=(logs/'intent.log').read_text()
    require('Ran 14 tests in ' in text and text.rstrip().endswith('OK'),'意图用例不完整')


def validate_pty(folder,mode,count):
    text=(folder/('pty-'+mode+'.log')).read_text(errors='replace')
    require(f'Ran {count} tests in ' in text and text.rstrip().endswith('\nOK') and
            not re.search(r'^(FAIL|ERROR|FAILED|skipped)',text,re.M) and
            text.startswith('PTY '+mode+' '),mode+' 测试未完整通过')
    if mode=='legacy':
        return
    for profile in ('pair-v3','v4-30-optimized'):
        samples=re.findall('RESUME '+profile+r' ws mode (early|center) request_to_go_ms (\d+)',text)
        durations=dict(samples)
        require(len(samples)==2 and set(durations)=={'early','center'},profile+' 缺少计时')
        saved=int(durations['center'])-int(durations['early'])
        print('TIMING',profile,'saved_ms',saved,flush=True)
        require(saved>0 and re.search('STICK_PLAN '+profile+
                r' gate 2 key s hit plan_ms \d+ overlap_ms [1-9]\d*',text),
                '未验证提前规划 '+profile)
    require('STICK_PLAN pair-v3 gate 2 key s redirect' in text and
            'STICK_PLAN v4-30-standard gate 2 key w hit' in text,'未验证改向或续步')
    frames=re.findall(r'STICK_PLAN withdrawn v4-30-optimized gate=2 frames=(\d+)',text)
    require(len(frames)==1 and 0<int(frames[0])<1500 and int(frames[0])%8==0 and
            'RESUME v4-30-optimized ws mode withdraw request_to_go_ms ' in text,
            '未确认单足中途撤销与后退放行')
    print('WITHDRAW_PTY_OK frames',frames[0],flush=True)


def evidence(folder,manifest,proof):
    private(folder)
    require(folder.name.startswith(PREFIX),'核验目录不属于本包')
    verify(ROOT,manifest['before'])
    verify(folder,{**manifest['before'],**manifest['after']})
    extra=inventory(ROOT,EXTRA)
    verify(folder,extra)
    for mode,count in GROUPS:
        validate_pty(folder,mode,count)
    logs=[n+'.log' for n in (*CORE[:6],'intent','pty-pinned','pty-legacy')]
    return dict(package=digest(PACKAGE),software=proof,manifest=manifest,extra=extra,
                evidence=inventory(folder,(*OUTPUTS,*logs)))


def check(archive,manifest,proof):
    folder=Path(tempfile.mkdtemp(prefix=PREFIX,dir='/root'))
    print('CHECK_DIR',folder,flush=True)
    stage(folder,archive,manifest)
    verify(folder,inventory(ROOT,EXTRA))
    os.chdir(folder)
    env=environment(folder)
    build(folder,env,True)
    build(folder,env,False)
    intent(folder,env)
    marker="print('PTY',mode,pin,flush=True)"
    # Only test children have affinity masks. Keep the driver off the three
    # cores assigned to the emulator, test servo and private exporter.
    code=batch.PTY.replace(marker,'os.sched_setaffinity(0,set(cpus)-set(pin.values()))\n'+marker)
    code=code.replace('    suite=(',OBSERVE+'    suite=(')
    require('refuse non-PTY config' in code and OBSERVE in code and marker in code,
            '虚拟串口检查入口异常')
    blocked=[]
    for mode,count in GROUPS:
        idle()
        name='pty-'+mode
        try:
            run(name,['python3','-B','-u','-c',code,mode,'build/R5/r5ctl',MODEL],env,timeout=2400)
        except RuntimeError as error:
            idle()
            print('BLOCKED',mode,error,flush=True)
            explain(folder/(name+'.log'),folder)
            blocked.append(mode)
    idle(report=True)
    require(not blocked,'未通过 '+','.join(blocked))
    data=evidence(folder,manifest,proof)
    receipt=folder/'batch-ok.json'
    with receipt.open('x') as file:
        json.dump(data,file,sort_keys=True,indent=2)
    print('FINAL_PTY_OK 26+14',folder,digest(receipt),flush=True)


def install(folder,archive,manifest,proof):
    private(folder)
    receipt=folder/'batch-ok.json'
    require(receipt.resolve()==receipt and receipt.is_file() and
            json.loads(receipt.read_bytes())==evidence(folder,manifest,proof),
            '虚拟串口回执、源码、日志或构建不一致')
    os.chdir(ROOT)
    env=environment(ROOT)
    sys.path[:0]=[str(ROOT),str(ROOT/'suction/src')]
    from coordination.ownership import control_lock,run_dir
    require(all(Path(n).resolve()==ROOT/n and Path(n).is_dir() and
                Path(n).stat().st_dev==ROOT.parent.stat().st_dev for n in BUILDS),
            '构建路径异常')
    ops.check_monitor()
    with control_lock(exclusive=True):
        state=run_dir()/'state.json'
        require(not state.exists() or json.loads(state.read_bytes())['active'] is False,
                '联合任务未结束')
        idle()
        backup=Path(tempfile.mkdtemp(prefix='before-stick-final.',dir='/root'))
        print('BACKUP',backup,flush=True)
        cal=ops.hashes()
        (backup/'cal.json').write_text(json.dumps(cal,indent=2))
        shutil.copyfile(receipt,backup/'batch-ok.json')
        old=backup/'old.tar'
        before,after=manifest['before'],manifest['after']
        final={**before,**after}
        added=[k for k in after if before[k] is None]
        (backup/'added.json').write_text(json.dumps(added))
        sp.run(['tar','-cpf',old,*[k for k in after if k not in added]],check=True)
        sp.run(['tar','-df',old],check=True)
        incoming=backup/'incoming'
        for name in after:
            path=incoming/name
            path.parent.mkdir(parents=True,exist_ok=True)
            path.write_bytes(archive.read(name))
            if name in added:
                path.chmod(0o644)
            else:
                shutil.copymode(name,path)
        verify(incoming,after)
        verify(ROOT,before)
        idle()
        updating=False
        try:
            ops.stop_monitor()
            idle()
            verify(ROOT,before)
            require(ops.hashes()==cal,'配置变化')
            # Preserve the exact old binaries alongside the source archive.
            # Rebuild in empty directories at the final absolute paths.
            updating=True
            for name in BUILDS:
                (backup/name).parent.mkdir(exist_ok=True)
                Path(name).rename(backup/name)
            for name in after:
                (incoming/name).replace(name)
            verify(ROOT,final)
            build(backup,env,True)
            ops.build_and_verify(vars(batch),backup)
            python_tests(backup,env,free_only=True)
            intent(backup,env)
            verify(ROOT,final)
            require(ops.hashes()==cal,'配置变化')
            idle()
            ops.call('systemctl','start',*ops.MONITOR)
            ops.check_monitor()
            idle(report=True)
            require(ops.hashes()==cal,'恢复监控后配置变化')
        except BaseException:
            print('FINAL_INSTALL_FAILED',backup,flush=True)
            if updating:
                ops.stop_monitor()
                idle()
                for name in BUILDS:
                    if not (backup/name).exists():
                        continue
                    if Path(name).exists():
                        Path(name).rename(backup/('failed-'+Path(name).name))
                    (backup/name).rename(name)
                sp.run(['tar','-xpf',old],check=True)
                for name in added:
                    if not (incoming/name).exists() and Path(name).exists():
                        verify(ROOT,{name:after[name]})
                        Path(name).rename(backup/('failed-'+Path(name).name))
            verify(ROOT,before)
            require(ops.hashes()==cal,'配置有变化，维持隔离并核对')
            ops.call('systemctl','start',*ops.MONITOR)
            ops.check_monitor()
            idle(report=True)
            print('FINAL_ORIGINAL_RESTORED',flush=True)
            raise
        print('FINAL_INSTALL_OK',len(after),'files, 4 configurations unchanged',backup,flush=True)


def main():
    require(__debug__ and sys.platform=='linux' and os.geteuid()==0 and ROOT.resolve()==ROOT
            and PACKAGE.resolve()==PACKAGE and Path(sys.argv[0]).absolute()==PACKAGE,
            '仅在停服并隔离动力的 TQ3588 上运行 /root/R5-Stick-Final.zip')
    idle(report=True)
    with ZipFile(PACKAGE) as z:
        require(z.testzip() is None,'压缩包损坏')
        manifest=json.loads(z.read('batch.json'))
        proof=software(manifest,json.loads(z.read('integrated.json')))
        print('SOFTWARE_OK unchanged runtime, PTY test update only',flush=True)
        if sys.argv[1:]==['check']:
            check(z,manifest,proof)
        elif len(sys.argv)==3 and sys.argv[1]=='--install-isolated':
            install(Path(sys.argv[2]),z,manifest,proof)
        else:
            raise SystemExit('expected check or --install-isolated CHECK_DIR')


if __name__=='__main__':
    main()
