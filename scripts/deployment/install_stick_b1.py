"""TQ3588 only. Install the validated B1r1 payload during isolated maintenance."""
from hashlib import sha256
import io
import json
import os
from pathlib import Path
import runpy
import shutil
import subprocess as sp
import sys
import tempfile
import time
import urllib.request
from zipfile import ZipFile

ROOT = Path('/root/control_r4')
PACKAGE = Path('/root/R5-Stick-B1r1.zip')
DIGEST = '84163d9a284b8b3539fb9d51e00ef9755ad1ea49bc9eb91f0cf40a3dcd086788'
MONITOR = ['im6014-monitor-control.socket', 'im6014-monitor.service']
WORKER = 'im6014-monitor-control.service'
BUILDS = ('build/R5', 'build/R5_free')
CONFIG = ('/var/lib/im6014-r5/hardware.conf', 'runtime/R5/hardware.conf',
          'runtime/suction/hardware.json', 'suction/config/stage_control.json')


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def call(*args):
    return sp.check_output(args, text=True, timeout=30).strip()


def hashes():
    return {name: sha256(Path(name).read_bytes()).hexdigest() for name in CONFIG}


def stop_monitor():
    call('systemctl', 'stop', *MONITOR, WORKER)
    for unit in MONITOR+[WORKER]:
        require(call('systemctl','show',unit,'-p','ActiveState','--value')=='inactive', unit)


def check_monitor():
    require(call('systemctl','is-active',*MONITOR).splitlines()==['active','active'],
            '监控服务或控制套接字未开启')
    http = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    for i in range(12):
        try:
            with http.open('http://192.168.1.12:8765/api/state', timeout=2) as response:
                state = json.load(response)
            if (state.get('stick_stream_revision')==1 and not state.get('stick_model')
                    and not state.get('task_read_error') and state['task']['active'] is False
                    and state['task']['phase']!='UNAVAILABLE'):
                print('MONITOR 8765 STREAM 1', state['task']['phase'], flush=True)
                return
        except (OSError, ValueError, KeyError):
            pass
        time.sleep(.5)
    raise RuntimeError('8765 状态未通过')


def build_and_verify(api, backup):
    env = dict(os.environ, PYTHONPATH=f'{ROOT}/suction/src:{ROOT}', IM6014_JOBS='2',
               PYTHONDONTWRITEBYTECODE='1')
    env.pop('PYTHONOPTIMIZE',None)

    def run(name,*args):
        api['run'](str(backup/name), list(args), env)

    run('configure','cmake','-S','embedded_sim/r5','-B','build/R5',
        '-DCMAKE_BUILD_TYPE=Release','-DBUILD_TESTING=ON')
    run('servo','cmake','--build','build/R5','--parallel','2','--target','r5ctl',
        'r5_reply_buffer_test','r5_cycle_timing_test','r5_stage_pty_motors',
        'r5_1_stage_control_test','r5_biped_stage_control_test','r5_2_1_export')
    run('planner','bash','r5_sim.sh','build')
    run('stick','cmake','--build','build/R5_free','--parallel','2','--target',
        'r5_stick_plan','r5_stick_model')
    caps = json.loads(call('build/R5/r5ctl','capabilities'))
    require(caps['model_family']=='R5' and all(caps[k]==1 for k in
            ('stick_step_revision','stick_status_revision','motor_estop_revision')), 'R5 能力不符')
    for target in ('r5_stick_plan','r5_stick_model'):
        require(call('build/R5_free/'+target,'--model-revision')=='stick-03 v4 pair-v3',target)
    run('config','build/R5/r5ctl','validate','--config',CONFIG[0],'--gait','R5_2-1')
    run('native','ctest','--test-dir','build/R5','--no-tests=error','--output-on-failure',
        '-R','^r5_(reply_buffer|cycle_timing|1_stage_control|biped_stage_control)$')
    require('0 tests failed out of 4' in (backup/'native.log').read_text(),'原生回归数量不符')
    run('monitor','bash','sim.sh','monitor','test')
    run('unit','python3','-m','unittest','discover','-s','coordination/tests','-p','test_stick.py')
    run('baseline','bash','sim.sh','combined-free','check-baseline')
    run('cycles','bash','sim.sh','motor-only','check-cycles')
    for name,expected in [('monitor','Ran 66 tests'),('unit','Ran 6 tests'),
                          ('baseline','9/9 原自由参考'),('cycles','40 组多周期参考核验通过')]:
        require(expected in (backup/(name+'.log')).read_text(),name+' 回归结果不符')


def install():
    require(sys.platform=='linux' and os.geteuid()==0 and len(sys.argv)==3
            and sys.argv[1]=='--install-isolated', '仅在 TQ3588 隔离维护期间明确调用')
    receipt = Path(sys.argv[2])
    require(receipt.parent==Path('/root') and receipt.name.startswith('stick-b1.')
            and receipt.resolve()==receipt and ROOT.resolve()==ROOT,'工程或验收路径不符')
    os.chdir(ROOT)
    os.environ['PYTHONPATH']=f'{ROOT}/suction/src:{ROOT}'
    os.environ['PYTHONDONTWRITEBYTECODE']='1'
    sys.path.insert(0,str(ROOT))
    raw = PACKAGE.read_bytes()
    require(PACKAGE.resolve()==PACKAGE and sha256(raw).hexdigest()==DIGEST,'B1r1 包摘要不符')
    with ZipFile(io.BytesIO(raw)) as archive:
        manifest = json.loads(archive.read('batch.json'))
        before, after = manifest['before'], manifest['after']
        payload = {name:archive.read(name) for name in after}
    require(len(before)==12 and before.keys()==after.keys() and
            all(sha256(data).hexdigest()==after[name] for name,data in payload.items()), '包内文件不符')
    require(json.loads((receipt/'batch-ok.json').read_bytes())==manifest, '缺少对应的离线回执')
    api = runpy.run_path(str(PACKAGE), run_name='b1_preflight')
    idle, verify = api['idle'], api['verify']
    idle(report=True)
    verify(ROOT,before)
    verify(receipt,after)
    for path in BUILDS:
        p = ROOT/path
        require(p.is_dir() and p.resolve()==p and p.stat().st_dev==ROOT.parent.stat().st_dev,
                '构建目录异常 '+path)
    check_monitor()
    from coordination.ownership import control_lock,run_dir
    with control_lock(exclusive=True):
        current = run_dir()/'state.json'
        if current.exists():
            require(json.loads(current.read_bytes())['active'] is False, '联合任务尚未结束')
        idle()
        backup = Path(tempfile.mkdtemp(prefix='before-stick-b1.',dir='/root'))
        print('BACKUP',backup,flush=True)
        calibration = hashes()
        (backup/'cal.json').write_text(json.dumps(calibration,indent=2))
        (backup/'manifest.json').write_text(json.dumps(manifest,indent=2))
        tar = backup/'old.tar'
        existing = [name for name in before if before[name] is not None]
        sp.run(['tar','-cpf',tar,*existing,*BUILDS],check=True)
        sp.run(['tar','-df',tar],check=True)
        verify(ROOT,before)
        idle()
        changed = False
        try:
            stop_monitor()
            idle()
            verify(ROOT,before)
            require(hashes()==calibration,'维护前配置变化')
            changed = True
            for name,data in payload.items():
                staged = backup/('incoming-'+Path(name).name)
                staged.write_bytes(data)
                if before[name] is not None:
                    shutil.copymode(name,staged)
                staged.replace(name)
            verify(ROOT,after)
            build_and_verify(api,backup)
            verify(ROOT,after)
            require(hashes()==calibration,'配置摘要变化')
            idle()
            call('systemctl','start',*MONITOR)
            check_monitor()
            idle(report=True)
            require(hashes()==calibration,'恢复监控后配置摘要变化')
        except BaseException:
            print('B1_INSTALL_FAILED',backup,flush=True)
            if changed:
                stop_monitor()
                idle()
                for path in BUILDS:
                    Path(path).rename(backup/('failed-'+Path(path).name))
                for name,old in before.items():
                    if old is None and Path(name).is_file():
                        Path(name).rename(backup/('added-'+Path(name).name))
                sp.run(['tar','-xpf',tar],check=True)
                verify(ROOT,before)
                require(hashes()==calibration,'配置摘要变化，保持隔离并核实')
            call('systemctl','start',*MONITOR)
            check_monitor()
            idle(report=True)
            print('B1_ORIGINAL_RESTORED',flush=True)
            raise
        print('B1_INSTALL_OK 12 files, 4 configurations unchanged',backup,flush=True)


if __name__=='__main__':
    install()
