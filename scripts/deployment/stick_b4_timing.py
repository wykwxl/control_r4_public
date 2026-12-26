"""TQ3588 only. Isolated STOP-mode PTY measurements, never an acceptance test."""
from contextlib import ExitStack
import csv
import json
import os
from pathlib import Path
import re
import socket
import struct
import subprocess as sp
import sys
import tempfile
import time
from zipfile import ZipFile

from stick_batch_check import ROOT, idle, verify, run

TMP=Path('/root/stick-b4-final.syc7drhv')
PKG=Path('/root/R5-Stick-B4-Timing.zip')
MOTOR=Path('build/R5/r4_pty_motors')
CORE='fc78fdbaa5be13b00d7309db3b1edb059499838df75a8c40e137d78fc7741b25'
TRACE="""
            {
                auto& w=timing::windows[timing::cycle][slot];
                w.observed=Clock::now();
                w.start=writeDeadline-std::chrono::milliseconds(3);
                w.deadline=deadline;
                for(int ch=0;ch<4;++ch) {
                    if(sent[ch]) w.sent|=1u<<ch;
                    if(received[ch]) w.received|=1u<<ch;
                }
            }
"""
RECORD=struct.Struct('<dBB20s')


def prepare(out,z,queue=False):
    # Copy inputs from the validated tree. Only the probe has an instrumented
    # transport header. The original responder is used unmodified in arm A.
    source=Path.cwd()/'controllers/r4'
    text=(source/'transport.hpp').read_text()
    mark='            if(pending) {\n                const auto end=Clock::now();'
    assert text.count(mark)==1
    if queue:
        stamp='const auto late=std::chrono::duration_cast<std::chrono::microseconds>(end-deadline).count();'
        assert text.count(stamp)==1
        text=text.replace(stamp,stamp+'\n                timing::snapshot(slot);')
    (out/'timed_transport.hpp').write_text(text.replace(mark,TRACE+mark))
    (out/'pty_timing.cpp').write_bytes(z.read('pty_timing.cpp'))
    if queue:
        run(str(out/'client'),['c++','-O3','-std=c++17','-pthread','-DPTY_QUEUE_SAMPLE',
                               '-I',source/'include',out/'pty_timing.cpp','-o',out/'client'],dict(os.environ))
        return
    body=z.read('pty_motors.cpp').decode()
    mark='delayed ? 1 : -1'
    assert body.count(mark)==1
    # On B, only wake the test responder every millisecond while idle.
    # Delayed injections, frame processing and client deadlines are unchanged.
    (out/'periodic.cpp').write_text(body.replace(mark,'delayed ? 1 : 1'))
    for name,file in [('client','pty_timing.cpp'),('periodic','periodic.cpp')]:
        run(str(out/name),['c++','-O3','-std=c++17','-pthread','-I',source/'include',
                           out/file,'-o',out/name],dict(os.environ))


def request(sock,text):
    sock.sendall(text.encode('ascii'))
    packet=sock.recv(4096)
    if not packet:
        raise RuntimeError('emulator control closed')
    return packet


def collect(sock,ch,total):
    result=[]
    while len(result)<total:
        packet=request(sock,f'FRAMES {ch} {len(result)}')
        n,count=struct.unpack_from('<II',packet,1)
        assert packet[:1]==b'F' and n==total and count and len(packet)==9+count*RECORD.size
        for when,idx,mode,raw in RECORD.iter_unpack(packet[9:]):
            assert mode==0 and raw[2]==idx and raw[3:16]==bytes(13)
            result.append((round(1e6*when),idx))
    assert len(result)==total
    return result


def schedule_emulator(child,core,helper):
    """One disposable native PTY child only. Never change the calling process."""
    import resource
    if helper!=Path.cwd()/MOTOR or helper.resolve()!=helper or child.pid<=1:
        raise RuntimeError('unexpected emulator path or PID')
    # Popen can still be in taskset. Do not promote it or the Python driver.
    exe=Path('/proc')/str(child.pid)/'exe'
    until=time.monotonic()+2
    while exe.resolve()!=helper:
        if child.poll() is not None or time.monotonic()>=until:
            raise RuntimeError('expected isolated r4_pty_motors process')
        time.sleep(.002)
    pid=child.pid
    if os.sched_getaffinity(pid)!={core} or os.sched_getscheduler(pid)!=os.SCHED_OTHER:
        raise RuntimeError('unexpected PTY helper affinity or initial policy')
    # Cap uninterrupted real-time CPU use. Never raise a pre-existing limit.
    limit=resource.RLIMIT_RTTIME
    prior=resource.prlimit(pid,limit)
    bounds=tuple(min(n,cap) if n!=resource.RLIM_INFINITY else cap
                 for n,cap in zip(prior,(25000,50000)))
    resource.prlimit(pid,limit,bounds)
    os.sched_setscheduler(pid,os.SCHED_RR,os.sched_param(1))
    if (os.sched_getscheduler(pid)!=os.SCHED_RR or os.sched_getparam(pid).sched_priority!=1
            or resource.prlimit(pid,limit)!=bounds or os.sched_getaffinity(pid)!={core}):
        raise RuntimeError('PTY helper scheduling verification failed')
    return bounds


def run_pair(out,tag,cpus,placement=None,rr=False):
    idle()
    paths=[out/(tag+ext) for ext in ('.slots','.errors','.emulator')]
    responder=Path.cwd()/MOTOR if placement or tag[0]=='A' else out/'periodic'
    emulator,client=placement or ((cpus[-1],),(cpus[-2],))
    assert set(emulator).isdisjoint(client) and set(emulator+client)<=set(cpus)
    def mask(group):
        return ','.join(map(str,group))
    after=-1
    with ExitStack() as stack:
        parent,control=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
        stack.callback(parent.close)
        stack.callback(control.close)
        parent.settimeout(3)
        masters=[]
        for _ in range(4):
            master,slave=os.openpty()
            stack.callback(os.close,master)
            stack.callback(os.close,slave)
            assert re.fullmatch('/dev/pts/[0-9]+',os.ttyname(slave))
            masters.append(master)
        fds=[control.fileno(),*masters]
        err=stack.enter_context(paths[2].open('xb'))
        child=sp.Popen(['taskset','-c',mask(emulator),responder,*map(str,fds)],
                       pass_fds=fds,cwd=out,stderr=err)
        stack.callback(child.wait)
        stack.callback(child.kill)
        control.close()
        assert request(parent,'PING')==b'OK' and os.sched_getaffinity(child.pid)==set(emulator)
        if rr:
            assert len(emulator)==1 and placement
            bounds=schedule_emulator(child,emulator[0],responder)
            print('EMULATOR_RR',tag,'cpu',emulator[0],'priority 1 rttime_us',bounds,flush=True)
        extra=[]
        if placement:
            try:
                fd=os.open('/proc/'+str(child.pid)+'/schedstat',os.O_RDONLY)
                stack.callback(os.close,fd)
                extra=[fd]
            except OSError:
                print('SCHEDSTAT unavailable',flush=True)
        args=masters+(extra or [-1]) if placement else masters
        with paths[0].open('xb') as stdout, paths[1].open('xb') as stderr:
            p=sp.run(['taskset','-c',mask(client),out/'client',*map(str,args)],
                     cwd=out,pass_fds=masters+extra,stdout=stdout,stderr=stderr,timeout=50)
        if p.returncode not in (0,3):
            raise RuntimeError(paths[1].read_text()[:300]+' '+paths[2].read_text()[:300])
        time.sleep(.1)
        if extra:
            try:
                after=int(os.pread(extra[0],128,0).split()[1])
            except (OSError,ValueError,IndexError):
                pass
        stats=json.loads(request(parent,'STATS'))['channels']
        frames=[collect(parent,ch,s['frames']) for ch,s in enumerate(stats)]
        assert request(parent,'QUIT')==b'OK' and child.wait(timeout=3)==0
    offsets=[0]*4
    errors=paths[1].read_text()
    snapshots={}
    for line in errors.splitlines():
        if line.startswith('QUEUE '):
            i,slot,*values=map(int,line.split()[1:])
            snapshots[i,slot]=values
    misses=0
    worst=[0]*4
    intervals=[]
    with (out/(tag+'.csv')).open('x',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['cycle','slot','start_us','deadline_us','observed_us','sent','received',
                         'accept0_us','accept1_us','accept2_us','accept3_us'])
        for line in paths[0].read_text().splitlines():
            i,slot,start,deadline,end,sent,received=map(int,line.split())
            times=[]
            for ch,rows in enumerate(frames):
                t=None
                if sent & (1<<ch) and offsets[ch]<len(rows):
                    t,idx=rows[offsets[ch]]
                    assert idx==(1 if ch<2 else 5)+slot and t>=start-1,(tag,ch,i,idx,slot,t,start)
                    offsets[ch]+=1
                times.append(t)
            writer.writerow([i,slot,start,deadline,end,sent,received,*times])
            duration=end-start
            intervals.append(duration)
            worst[slot]=max(worst[slot],duration)
            if received!=sent or sent!=15:
                misses+=1
                print('WINDOW',tag,i,slot,'mask',sent,received,'accept_minus_deadline_us',
                      [None if t is None else t-deadline for t in times],
                      'observed_minus_deadline_us',end-deadline,flush=True)
                if (i,slot) in snapshots:
                    begin,finish,*rest=snapshots[i,slot]
                    before,at=rest[-2:]
                    def delay(v):
                        return round((v-before)/1000,1) if 0<=before<=v and v else 'n/a'
                    print('QUEUE',tag,'sample_after_deadline_us',begin-deadline,finish-deadline,
                          'master_bytes',rest[:4],'runqueue_delta_us',delay(at),delay(after),flush=True)
    if 'SCHEDULER_GAP ' in errors:
        print('SCHEDULER_GAP',tag,'client exited before final slot capture',flush=True)
    else:
        assert offsets==[len(r) for r in frames] and intervals
        assert (p.returncode==0 and len(intervals)==12000 and not misses) or (p.returncode==3 and misses)
    print('SAMPLE',tag,'windows',len(intervals),'miss',misses,'slot_peak_us',worst,
          'over_3ms',sum(x>3000 for x in intervals),
          'service_peak_us',max(s['max_native_service_us'] for s in stats),flush=True)
    if p.returncode:
        print('STOPPED',tag,next((s for s in errors.splitlines() if s.startswith('MISS ')),errors[:185]),flush=True)
    idle()
    return len(intervals),misses,p.returncode


def check():
    if not (__debug__ and sys.platform=='linux' and os.geteuid()==0 and sys.argv[1:]==['check']
            and Path(sys.argv[0]).absolute()==PKG and PKG.resolve()==PKG and ROOT.resolve()==ROOT
            and TMP.resolve()==TMP and TMP.is_dir() and TMP.stat().st_uid==0 and
            not TMP.stat().st_mode & 0o077 and sys.byteorder=='little'):
        raise SystemExit('TQ3588 offline timing only')
    idle(report=True)
    os.chdir(TMP)
    cpus=sorted(os.sched_getaffinity(0))
    assert len(cpus)>=4
    with ZipFile(PKG) as z:
        manifest=json.loads(z.read('batch.json'))
        receipt=TMP/'core-ok.json'
        assert receipt.resolve()==receipt
        saved=json.loads(receipt.read_bytes())
        assert saved['package']==CORE and saved['manifest']==manifest
        assert str(MOTOR) in saved['evidence']
        verify(ROOT,manifest['before'])
        verify(TMP,{**manifest['before'],**manifest['after'],**saved['evidence']})
        out=Path(tempfile.mkdtemp(prefix='timing-',dir=TMP))
        print('TIMING_DIR',out,'cpu emulator/client',cpus[-1],cpus[-2],flush=True)
        log=TMP/'pty-pinned.log'
        if log.is_file() and log.resolve()==log:
            prior=log.read_text(errors='replace')
            err=prior.split('ERROR: test_live_status_and_loss_evidence ',1)
            if len(err)==2:
                lines=err[1].split('======')[0].splitlines()
                for line in lines:
                    if re.match(r'^[A-Za-z_.]*(?:Error|Interlock|Exception):',line):
                        print('PRIOR_ERROR',line[:200])
        prepare(out,z)
    results={}
    try:
        for tag in ('A1','B1','B2','A2'):
            results[tag]=run_pair(out,tag,cpus)
    finally:
        idle(report=True)
        verify(ROOT,manifest['before'])
        verify(TMP,{**manifest['before'],**manifest['after'],**saved['evidence']})
    print('TIMING_DONE',results,'diagnostic only, no installation or PTY pass')


if __name__=='__main__':
    check()
