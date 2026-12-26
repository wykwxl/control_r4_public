"""PTY timing evidence, Linux only. Called by the B4 arc check in its disposable directory."""
from pathlib import Path
import shutil
from stick_batch_check import PTY, MODEL, run, idle
from stick_b4_follow import TMP

# The controller prints only after an expired receive window has been observed.
# The native responder already stores CLOCK_MONOTONIC at frame processing start.
# No instrumentation runs in the normal controller transfer path.
TRACE=r'''
                std::cerr<<"PTY_WINDOW slot="<<slot<<" deadline_us="
                    <<std::chrono::duration_cast<std::chrono::microseconds>(deadline.time_since_epoch()).count()
                    <<" start_us="<<std::chrono::duration_cast<std::chrono::microseconds>(
                          (writeDeadline-std::chrono::milliseconds(3)).time_since_epoch()).count()
                    <<" pending="<<pending<<" late_us="<<late<<std::endl;
'''

OBSERVE=r'''
    previous=cls.tearDown
    def observe(self):
        try:
            import struct
            self.output.flush()
            log=(self.root/'stdout.txt').read_text(errors='replace')
            windows=re.findall(r'PTY_WINDOW slot=(\d+) deadline_us=(\d+) start_us=(\d+) pending=(\d+) late_us=(-?\d+)',log)
            stats=self.motors.stats()['channels']
            name=self._testMethodName
            print('FRAME_STATS',name,[s['frames'] for s in stats],
                  'peak_us',[s['max_native_service_us'] for s in stats],flush=True)
            if windows:
                # Read the emulator only after the failure, not in its response loop.
                for slot,d,start,pending,late in windows[:2]:
                    delta=[]
                    for ch,s in enumerate(stats):
                        packet=self.motors.request(f"FRAMES {ch} {max(0,s['frames']-128)}")
                        assert packet[:1]==b'F'
                        motor=(1 if ch<2 else 5)+int(slot)
                        matches=[round(1e6*t)-int(d) for t,i,m,_ in struct.iter_unpack('<dBB20s',packet[9:])
                                 if i==motor and m==1 and round(1e6*t)>=int(start)]
                        delta.append(matches[0] if matches else None)
                    print('WINDOW',name,'slot',slot,'pending',pending,'late_us',late,
                          'accept_minus_deadline_us',delta,flush=True)
            if name=='test_live_status_and_loss_evidence' and os.environ['B4_CLOCK']=='1':
                self.assertTrue(windows,'missing injected drop trace')
        finally:
            previous(self)
    cls.tearDown=observe
'''


def trace_build(out,env):
    src=out/'controllers/r4'
    shutil.copytree('controllers/r4',src,symlinks=True)
    f=src/'transport.hpp'
    assert f.resolve()==f
    text=f.read_text()
    mark='const auto late=std::chrono::duration_cast<std::chrono::microseconds>(end-deadline).count();'
    assert text.count(mark)==1
    f.write_text(text.replace(mark,mark+TRACE))
    (out/'embedded_sim').symlink_to(TMP/'embedded_sim',target_is_directory=True)
    (out/'r4_pty_motors').symlink_to(TMP/'build/R5/r4_pty_motors')
    from hashlib import sha256
    model=sha256(Path(MODEL).read_bytes()).hexdigest()
    assert model=='e11302b42176e7435dc8ac38ef3e0ca4d3bd15c65b4b79d1d9c44b94d43b6321'
    run(str(out/'clock-build'),['c++','-std=c++17','-O3','-DNDEBUG','-pthread',
        '-DIM6014_R5_BACKEND=1','-DR4_RELEASE_NAME="R5_2-1"',f'-DR4_MODEL_SHA="{model}"',
        '-DIM6014_DEFAULT_CONFIG="runtime/R5/hardware.conf"','-I',src/'include','-I',TMP/'src',
        src/'main.cpp','-o',out/'r5ctl'],env)


def exercise(out,env,diagnostic):
    tag='clock' if diagnostic else 'shared'
    idle()
    if diagnostic:
        trace_build(out,env)
    tests=('test_right_standard','test_stream_pair','test_live_status_and_loss_evidence','test_stream_single')
    # Default diagnostic reproduces Follow. The comparison lets only the two
    # simulated peers share both cores. The planner stays on its original core.
    affinity='os.sched_setaffinity(0,cpus[:-3])\n'
    if not diagnostic:
        affinity+="pin['r4_pty_motors']=pin['r5ctl']=','.join(map(str,cpus[-2:]))\n"
    code=PTY.replace('def spawn(',affinity+'def spawn(').replace('    suite=(',OBSERVE+'    suite=(')
    code=code.replace("('test_stream_single','test_stream_pair')",repr(tests))
    assert 'refuse non-PTY config' in code and OBSERVE in code and repr(tests) in code and affinity in code
    exe=out/'r5ctl' if diagnostic else TMP/'build/R5/r5ctl'
    log=out/(tag+'.log')
    try:
        run(str(out/tag),['python3','-u','-c',code,'field',exe,MODEL],
            dict(env,B4_CLOCK=str(int(diagnostic))),timeout=420)
    except RuntimeError:
        if not log.exists() or 'Ran 4 tests' not in log.read_text(errors='replace'):
            raise
        return False
    finally:
        if log.exists():
            for line in log.read_text(errors='replace').splitlines():
                if 'WINDOW test_' in line or 'FRAME_STATS test_' in line:
                    print(tag,line.split(' ... ')[-1][:220],flush=True)
    return 'Ran 4 tests' in log.read_text(errors='replace')
