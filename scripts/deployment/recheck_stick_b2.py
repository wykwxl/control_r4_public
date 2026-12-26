"""TQ3588 offline B2 continuation after the pinned HTTP pair timeout.

Keep the failed log, verify the original B2 ZIP, prior results and working copy,
then repeat the entire pinned suite. No service commands or hardware I/O.
"""
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import runpy
import sys
import tempfile
from zipfile import ZipFile


PACKAGE = Path('/root/R5-Stick-B2.zip')
DIGEST = '231cc9503e91864a3b31eef8308ff7e2a0601bf392fef28e824d6eed8a703b9d'


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def local(name):
    path=Path.cwd()/name
    require(path.resolve()==path and path.is_file(), '检查文件异常 '+name)
    return path


def log(name):
    return local(name+'.log').read_text(errors='replace')


def check_prior():
    for name,count in [('unit',13),('monitor',66),('pty-default',2)]:
        data=log(name)
        require(f'Ran {count} tests in ' in data and data.rstrip().endswith('\nOK'),name)
    for name,marker in [('native','100% tests passed, 0 tests failed out of 3'),
                        ('baseline','9/9 原自由参考与 R5 执行器核对通过'),
                        ('cycles','40 组多周期参考核验通过')]:
        require(marker in log(name),name)
    tests={'v4-30-optimized':'aadddd','v4-30-standard':'wwdddd',
           'v4-15-standard':'ws','v4-15-optimized':'ws','pair-v3':'wwsad'}
    matches=log('equivalence')
    for p,keys in tests.items():
        require(f'MATCH {p} {keys} steps {len(keys)} restore_peak_ms ' in matches,p)
    hits(log('pty-default'))
    failed=log('pty-pinned')
    require('Ran 19 tests in ' in failed and 'FAIL: test_http_pair ' in failed and
            'feedback timeout/CRC failure rx_bytes=0 crc_bad=0 pending=4' in failed and
            failed.rstrip().endswith('FAILED (failures=1)'), '原始失败类型不符，请保留日志')
    print('PRIOR_OK 13+3+66, 9+40, MATCH 5, default 2',flush=True)
    details(failed)


def hits(data):
    rows=re.findall(r'STICK_PLAN (\S+) gate 2 key s hit plan_ms \d+ overlap_ms (\d+)',data)
    require({p for p,ms in rows if int(ms)>0}=={'pair-v3','v4-30-optimized'},'缺少预规划重叠记录')


def details(data):
    lines=data.splitlines()
    for i,line in enumerate(lines):
        if line.startswith(('FAIL: ','ERROR: ')):
            for item in lines[i:i+24]:
                if item.startswith(('FAIL: ','ERROR: ','AssertionError:','  File ','    result=','    until(','    pulse(')):
                    print('TRACE',item.strip()[:220],flush=True)
        if line.startswith('HTTP_PTY '):
            print(line[:400],flush=True)
    for line in lines:
        if line.startswith('test_http_pair '):
            block=data.split(line,1)[1].split('\ntest_',1)[0]
            folders=re.findall(r'R5 stage evidence: (\S+)',block)
            for folder in folders:
                p=Path(folder)/'stdout.txt'
                if (p.resolve()==p and p.is_file() and
                        p.parent.parent==Path.cwd()/'build/R5/Testing'):
                    events=[s for s in p.read_text(errors='replace').splitlines()
                            if 'STICK run=' in s or 'FAULT_HOLD:' in s]
                    for event in events[-7:]:
                        print('EVIDENCE',event[:210],flush=True)
            break


def timing(data):
    hits(data)
    require('STICK_PLAN pair-v3 gate 2 key s redirect' in data and
            'STICK_PLAN v4-30-standard gate 2 key w hit' in data and
            'Ran 19 tests in ' in data and data.rstrip().endswith('\nOK'),'分核验收不完整')
    for profile in ('v4-30-optimized','pair-v3'):
        readings=dict(re.findall(r'RESUME '+profile+r' ws mode (early|center) request_to_go_ms (\d+)',data))
        require(set(readings)=={'early','center'},profile+' 缺少前进转后退耗时')
        saved=int(readings['center'])-int(readings['early'])
        print('TIMING',profile,'center_ms',readings['center'],'early_ms',readings['early'],
              'saved_ms',saved,flush=True)
        require(saved>0,profile+' 本次未观察到步间提速')


# Keep the original three taskset bindings. Restrict just the test driver and
# its HTTP threads to the remaining CPUs. Child taskset expands the inherited
# affinity within the original cpuset. Collect helper stats after the test.
DRIVER = """
os.sched_setaffinity(0,cpus[:-3])
print('DRIVER',sorted(os.sched_getaffinity(0)),flush=True)
"""
OBSERVE = """
    teardown=cls.tearDown
    def observe(self):
        try:
            if self._testMethodName=='test_http_pair':
                info=self.motors.stats()['channels']
                print('HTTP_PTY', 'frames',[x['frames'] for x in info],
                      'service_peak_us',[x['max_native_service_us'] for x in info],
                      'cpus',[sorted(os.sched_getaffinity(p.pid)) for p in
                              (self.motors.process,self.process) if p.poll() is None],flush=True)
        finally:
            teardown(self)
    cls.tearDown=observe
"""


def main():
    require(sys.platform=='linux' and os.geteuid()==0 and len(sys.argv)==2 and __debug__,
            '仅在 TQ3588 上指定原 B2 核验目录')
    tmp=Path(sys.argv[1])
    require(tmp.parent==Path('/root') and re.fullmatch(r'stick-b2\.[a-z0-9_]{8}',tmp.name)
            and tmp.resolve()==tmp and tmp.is_dir(),'核验目录不符')
    require(PACKAGE.resolve()==PACKAGE and sha256(PACKAGE.read_bytes()).hexdigest()==DIGEST,'B2 包摘要不符')
    api=runpy.run_path(str(PACKAGE),run_name='b2_offline')
    root,idle,verify=api['ROOT'],api['idle'],api['verify']
    require(root.resolve()==root,'正式工程路径异常')
    idle(report=True)
    with ZipFile(PACKAGE) as z:
        manifest=json.loads(z.read('batch.json'))
    os.chdir(tmp)
    receipt=tmp/'batch-ok.json'
    require(not receipt.exists() and not receipt.is_symlink(),'已有验收回执')

    def verify_copy():
        verify(root,manifest['before'])
        verify(tmp,{**manifest['before'],**manifest['after']})
        for name in ('build/R5/r5ctl','build/R5/r4_pty_motors',
                     'controllers/r4/tests/pty_test.py',api['TESTS']+'/stage_pty_test.py',
                     api['MODEL'],'monitoring/server.py','scripts/r5_turn30.py'):
            require((root/name).resolve()==root/name and local(name).read_bytes()==(root/name).read_bytes(),
                    '基线不同 '+name)
        local('build/R5_free/r5_stick_plan')

    verify_copy()
    check_prior()
    require(len(os.sched_getaffinity(0))>=4,'测试需要至少四个可用核心')
    runner=api['PTY']
    require(runner.count('def spawn(')==1 and runner.count('    suite=(')==1,'测试入口不符')
    runner=runner.replace('def spawn(',DRIVER+'def spawn(').replace('    suite=(',OBSERVE+'    suite=(')
    env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',IM6014_JOBS='2',
             PYTHONPATH=f"{tmp}/suction/src:{tmp}:{tmp}/{api['TESTS']}")
    env.pop('PYTHONOPTIMIZE',None)
    evidence=Path(tempfile.mkdtemp(prefix='recheck-',dir=tmp))
    label=str(evidence/'pty-pinned')
    try:
        api['run'](label,['python3','-u','-c',runner,'pinned','build/R5/r5ctl',api['MODEL']],env)
    finally:
        if Path(label+'.log').is_file():
            details(log(label))
    timing(log(label))
    idle(report=True)
    verify_copy()
    with receipt.open('x') as output:
        json.dump(manifest,output,sort_keys=True)
    print('B2_OFFLINE_OK',tmp,flush=True)


if __name__=='__main__':
    main()
