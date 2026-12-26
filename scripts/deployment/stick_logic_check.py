"""Read-only B4 software checks. No device, monitor, simulated serial or install."""
from concurrent.futures import ThreadPoolExecutor
from contextlib import redirect_stdout
from hashlib import sha256
import io
import json
import os
from pathlib import Path
from threading import Event
import shutil
import subprocess
import sys
import tempfile
import time
from unittest.mock import Mock, patch
from zipfile import ZipFile

from stick_batch_check import idle, verify


BASE = Path('/root/stick-b4-final.syc7drhv')
PLAN = 'build/R5_free/r5_stick_plan'
SRC = 'embedded_sim/r5/free_planner'


def build_private(folder, archive):
    idle()
    src = folder/SRC
    shutil.copytree(BASE/SRC,src,ignore=shutil.ignore_patterns('build','__pycache__'))
    for name in ('controllers','trajectories','embedded_sim/r4/vendor',
                 'embedded_sim/r5/models','embedded_sim/r5/R5_2-1'):
        path = folder/name
        path.parent.mkdir(parents=True,exist_ok=True)
        assert (BASE/name).is_dir()
        path.symlink_to(BASE/name, target_is_directory=True)
    for name in ('src/stick_model.cpp','SOURCE_PROVENANCE.json'):
        (src/name).write_bytes(archive.read(SRC+'/'+name))
    record=json.loads((src/'SOURCE_PROVENANCE.json').read_bytes())['stick_b4_candidate']
    assert sha256((src/'src/stick_model.cpp').read_bytes()).hexdigest()==record['stick_model.cpp']
    build = (folder/PLAN).parent
    for command in (['cmake','-S',src,'-B',build,'-DCMAKE_BUILD_TYPE=Release','-DBUILD_TESTING=OFF'],
                    ['cmake','--build',build,'--target','r5_stick_plan','--parallel','2']):
        result=subprocess.run(command, cwd=folder, text=True, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT,timeout=900)
        if result.returncode:
            print(*[line for line in result.stdout.splitlines() if 'error:' in line][:8],sep='\n')
            print(result.stdout[-1200:])
            result.check_returncode()
    assert not (folder/PLAN).samefile(BASE/PLAN)
    print('PRIVATE_BUILD_OK',flush=True)


def check_profile(stick, profile, work, timed=False):
    work.mkdir()
    planner = stick.Planner(work, profile)
    state = dict(state='STICK_IDLE', stage_gate=0)
    requests, loads, starts = [], [], []
    planned_at, loaded_at, sizes = {}, {}, {}
    withdrawn = []
    completed = {}
    prepare = planner.prepare

    def counted(history, key, **options):
        requests.append((history, key))
        planned_at[history+key] = time.monotonic()
        try:
            leg=prepare(history,key,**options)
        except RuntimeError as exc:
            if isinstance(exc,getattr(stick,'PreviewWithdrawn',())):
                assert planner.history==history and not (work/'step.part').exists()
                withdrawn.append(str(exc))
            raise
        if history=='w' and key=='w':
            completed['ww']=sha256((work/'step.part').read_bytes()).digest()
        return leg

    def simulated_call(text):
        fields = text.split()
        if fields[0]=='stick-load':
            assert state['state']=='STICK_IDLE' and int(fields[3])==state['stage_gate']
            data = (work/('stick-'+fields[4])).read_bytes()
            lines = data.splitlines()
            tag, _, name, step, key, rows = lines[0].decode().split()
            assert (tag,name,step,key)==('STICK1',profile,fields[3],fields[5])
            assert 0<int(rows)==len(lines)-1
            sizes[key] = int(rows)
            loaded_at[key] = time.monotonic()
            loads.append((fields[5], sha256(data).digest()))
            state.update(state='STICK_READY', stick_ready=True)
            return 'OK checking only'
        assert fields[0]=='stick-go' and state['state']=='STICK_READY'
        assert int(fields[3])==state['stage_gate'] and fields[4]==s.token
        starts.append(loads[-1][0])
        state.update(state='STICK_MOVE', stick_ready=False)
        return 'OK single segment'

    planner.prepare = counted
    pool = ThreadPoolExecutor(1)
    s = stick.Session(profile, dict(stage_session='demo', stage_run=1), planner, pool, False)
    s.inspect = Mock(return_value=state)
    s.ticket, s.challenge = 'demo 1', 'first'

    def pulse(key):
        s.handle(dict(owner=s.owner, seq=s.seq+1, challenge=s.challenge, direction=key),
                 neutral=key=='-')

    def until(key, phase):
        end = time.monotonic()+50
        while s.phase!=phase:
            assert time.monotonic()<end, (profile, phase)
            pulse(key)
            time.sleep(.04)

    try:
        with patch.object(stick, 'finite') as hw, patch.object(stick, 'run_dir', return_value=work):
            hw.motor._call.side_effect = simulated_call
            s.plan('-')
            until('-', 'moving')
            state.update(state='STICK_IDLE', stage_gate=1)
            pulse('-')
            pulse('-')
            assert s.centered and s.phase=='hold'
            pulse('w')
            until('-', 'hold')
            assert s.preview and not s.pause and len(loads)==1 and starts==['-']
            forward = sha256((work/'step.part').read_bytes()).digest()
            until('w', 'ready')
            assert loads[-1]==('w', forward) and starts==['-']
            pulse('-')
            assert starts==['-']
            pulse('w')
            if timed:
                # Model only the exported 100 Hz playback interval. No
                # invented dwell, transport time or support measurements.
                span = sizes['w']*.01
                begin = time.monotonic()
                while True:
                    elapsed = time.monotonic()-begin
                    if elapsed>=span:
                        break
                    pulse('w' if elapsed<span/3 else 's')
                    assert s.phase=='moving' and starts==['-', 'w'] and len(loads)==2
                    time.sleep(max(0., min(.10, begin+span-time.monotonic())))
                assert s.preview and s.committed==''
                state.update(state='STICK_IDLE', stage_gate=2)
                pulse('s')
                assert s.phase=='hold' and len(loads)==2 and s.committed=='w'
                landed = s.landed_at
                until('s','ready')
                assert starts==['-', 'w'] and [key for key,_ in loads]==['-', 'w', 's']
                pulse('s')
                assert starts==['-', 'w', 's'] and s.phase=='moving'
                assert requests==[('', '-'), ('', 'w'), ('w', 'w'), ('w', 's')], requests
                return (loads, round(1000*(loaded_at['s']-landed)),
                        round(1000*(landed-planned_at['ws'])), sizes['w'],withdrawn,completed)
            pulse('s')
            pulse('s')
            assert s.preview and s.phase=='moving'
            state.update(state='STICK_IDLE', stage_gate=2)
            pulse('a')
            pulse('a')
            assert s.source=='miss' and len(loads)==2
            until('s', 'ready')
            assert starts==['-', 'w'] and [key for key,_ in loads]==['-', 'w', 's']
            pulse('s')
            assert starts==['-', 'w', 's'] and s.phase=='moving'
            assert requests==[('', '-'), ('', 'w'), ('w', 's')], requests
            print('LOGIC_OK',profile,'center_loads=0 W=1 S=1 A=0',flush=True)
    finally:
        if planner.process and planner.process.poll() is None:
            planner.process.kill()
        pool.shutdown(wait=True)
        planner.reset()


def verify_keep(stick, profile, work, expected):
    # No session and no executor. Exercise the full keep handshake separately.
    work.mkdir()
    p=stick.Planner(work,profile)
    try:
        for history,key in (('','-'),('','w'),('w','w')):
            p.prepare(history,key,withdraw=Event() if history else None)
            part=work/'step.part'
            if history:
                assert sha256(part.read_bytes()).digest()==expected, 'changed uninterrupted W'
            part.unlink()
    finally:
        p.reset()
    print('KEEP_OK',profile,'ww identical',flush=True)


def check():
    assert sys.platform=='linux' and os.geteuid()==0 and sys.argv[1:]==['check']
    assert BASE.resolve()==BASE and BASE.stat().st_uid==0 and not BASE.stat().st_mode & 0o077
    idle(report=True)
    with ZipFile(sys.argv[0]) as z, tempfile.TemporaryDirectory(prefix='stick-logic-',dir='/root') as tmp:
        assert z.testzip() is None
        receipt=json.loads((BASE/'core-ok.json').read_bytes())
        assert receipt['package']=='fc78fdbaa5be13b00d7309db3b1edb059499838df75a8c40e137d78fc7741b25'
        assert receipt['manifest']==json.loads(z.read('batch.json'))
        verify(BASE,{**receipt['manifest']['before'],**receipt['manifest']['after'],
                     PLAN:receipt['evidence'][PLAN]})
        folder=Path(tmp)
        shutil.copytree(BASE/'coordination',folder/'coordination',ignore=shutil.ignore_patterns('__pycache__'))
        for name in ('coordination/stick.py','coordination/tests/test_stick_intent.py'):
            (folder/name).write_bytes(z.read(name))
        paths=[str(folder),str(BASE),str(BASE/'suction/src')]
        env=dict(os.environ,PYTHONPATH=os.pathsep.join(paths),PYTHONDONTWRITEBYTECODE='1')
        env.pop('PYTHONOPTIMIZE',None)
        for name,count in [('test_stick.py',20),('test_stick_intent.py',14)]:
            run=subprocess.run([sys.executable,'-B','-m','unittest','discover','-s','coordination/tests',
                                '-p',name],env=env,cwd=folder,stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT,text=True,timeout=60)
            print(run.stdout.strip(),flush=True)
            assert run.returncode==0 and f'Ran {count} tests in ' in run.stdout and run.stdout.rstrip().endswith('OK')
        sys.path[:0]=paths
        (folder/'coordination/stick_previous.py').write_bytes(z.read('previous.py'))
        from coordination import stick, stick_previous
        assert Path(stick.__file__).resolve()==folder/'coordination/stick.py'
        assert Path(stick_previous.__file__).resolve()==folder/'coordination/stick_previous.py'
        build_private(folder,z)
        stick.PLANNER=folder/PLAN
        stick_previous.PLANNER=BASE/PLAN
        assert len(stick.PROFILES)==5 and stick.PROFILES==stick_previous.PROFILES
        for i,profile in enumerate(stick.PROFILES):
            idle()
            check_profile(stick,profile,folder/profile)
            results={}
            # Alternate order to reduce bias from a warming board.
            variants=[('before',stick_previous),('after',stick)]
            for label,module in (variants[::-1] if i%2 else variants):
                idle()
                detail=io.StringIO()
                try:
                    with redirect_stdout(detail):
                        results[label]=check_profile(module,profile,folder/(profile+'-'+label),True)
                except Exception:
                    print(detail.getvalue(),flush=True)
                    raise
            before,after=results['before'],results['after']
            assert before[0]==after[0] and before[3]==after[3], 'different step payloads '+profile
            assert len(after[4])<=1 and not before[4]
            if profile.startswith('v4-'):
                assert after[4] and not after[5], 'mid-swing withdrawal not exercised '+profile
                print('WITHDRAW_OK',profile,*after[4],flush=True)
                idle()
                verify_keep(stick,profile,folder/(profile+'-keep'),before[5]['ww'])
            else:
                assert not after[4] and before[5]==after[5]
            print('COMPARE',profile,'rows',after[3],'land_to_load_ms',before[1],after[1],
                  'saved_ms',before[1]-after[1],'reverse_start_before_land_ms',after[2],
                  'identical',flush=True)
    idle()
    print('LOGIC3_OK 20+14 tests, 5 profiles, no serial or installation')


if __name__=='__main__':
    if not __debug__:
        raise SystemExit('assertions required')
    check()
