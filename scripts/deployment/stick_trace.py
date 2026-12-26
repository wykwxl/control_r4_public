"""One offline STOP-only PTY trace on TQ3588. No release receipt."""
from contextlib import ExitStack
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

from stick_batch_check import idle, verify

FINAL = Path('/root/stick-final.k3rnmzou')
PACKAGE = Path('/root/R5-Stick-Trace.zip')
EDGE = struct.Struct('<5q')


def prior():
    """Read all channels, including those omitted by the first-error report."""
    log = FINAL/'pty-pinned.log'
    if log.resolve() != log or not log.is_file():
        raise RuntimeError('expected Final PTY log')
    text = log.read_text(errors='replace')
    failures = set(re.findall(r'^(?:FAIL|ERROR): (test_\w+)', text, re.M))
    case = ''
    found = set()
    for line in text.splitlines():
        match = re.match(r'(test_\w+) \(', line)
        if match:
            case = match[1]
        if case not in failures or 'R5 stage evidence: ' not in line:
            continue
        path = Path(line.split('R5 stage evidence: ', 1)[1].strip())/'stdout.txt'
        if (path.parent.parent != FINAL/'build/R5/Testing' or path.resolve() != path
                or not path.parent.name.startswith('r5_stage_') or not path.is_file()):
            continue
        channels = {}
        with path.open(errors='replace') as stream:
            for row in stream:
                hit = re.search(r'FAULT_HOLD: CH([1-4]): J(\d+)/.*?rx_bytes=(\d+) crc_bad=(\d+) pending=(\d+) late_us=(-?\d+)', row)
                if hit:
                    channels.setdefault(int(hit[1]), tuple(map(int, hit.groups()[1:])))
        if channels:
            found.add(case)
            print('PRIOR', case, 'axes', [v[0] for _,v in sorted(channels.items())],
                  'distinct_rx_crc_pending_late', sorted({v[1:] for v in channels.values()}))
    print('PRIOR_REPORTS', len(found), '/', len(failures), 'missing', sorted(failures-found), flush=True)


# Applied only to disposable copies. Keep both blocking polls, the shared
# deadline and the controller's normal read/validation path intact.
MOTOR = (
    ('struct Channel {', '''using Edge = std::array<long long,5>;
static Edge edges[4][capacity];
static long long entering, awake;
static long long nowUs() {
    return std::chrono::duration_cast<std::chrono::microseconds>(Clock::now().time_since_epoch()).count();
}
struct Channel {
    int index = -1;
    long long readAt = 0;'''),
    ('c.fd = std::stoi(argv[ch + 2]);', 'c.fd = std::stoi(argv[ch + 2]); c.index = ch;'),
    ('bool running = true;', '''for(auto& channel:edges) for(auto& e:channel) e[0]=nowUs();
        bool running = true;'''),
    ('if (::poll(fds.data()', 'entering=nowUs();\n            if (::poll(fds.data()'),
    ('// Drain motor requests', 'awake=nowUs();\n            // Drain motor requests'),
    ('input.insert(input.end(), bytes, bytes + n);', 'readAt=nowUs(); input.insert(input.end(), bytes, bytes + n);'),
    ('else write(raw);', '''else write(raw);
        const auto done=nowUs();
        if(mode || frame[2]!=id || slot!=int((records.size()-1)%4))
            throw std::runtime_error("unexpected STOP sequence");
        edges[index][records.size()-1]={entering,awake,readAt,done,id};'''),
    ('        return 0;', '''        static_assert(sizeof(Edge)==40);
        for(int ch=0;ch<4;++ch) {
            uint64_t n=channels[ch].records.size();
            std::cout.write(reinterpret_cast<const char*>(&n),sizeof(n));
            std::cout.write(reinterpret_cast<const char*>(edges[ch]),n*sizeof(Edge));
        }
        return std::cout.flush()?0:1;'''),
)

CLIENT = (
    ('#include <cstdio>', '#include <cstdio>\n#include <cstring>'),
    ('unsigned sent=0, received=0;', '''unsigned sent=0, received=0;
    long long writes[4]{}, reads[4]{}, pollStart=0, pollEnd=0;
    int polls=0, ready=-1;'''),
    ('cycles=3000;', 'cycles=9000;'),
    ('static int schedFd=-1;', 'static int schedFd=-1, statFd=-1;'),
    ('argc!=6', 'argc!=7'),
    ('schedFd=std::stoi(argv[5]);', 'schedFd=std::stoi(argv[5]); statFd=std::stoi(argv[6]);'),
    ('static void snapshot(int slot) {', 'static void snapshot(int slot,const std::array<int,4>& slave) {'),
    ('std::array<int,4> queued{};', '''char buf[512]{},state='?';
    if(::pread(statFd,buf,sizeof(buf)-1,0)>0) {
        const auto p=std::strrchr(buf,')');
        if(p && p[1]==' ' && p[2]) state=p[2];
    }
    const auto at=waitNs();
    std::array<int,4> queued{}, replies{};
    for(int i=0;i<4;++i)
        if(::ioctl(slave[i],FIONREAD,&replies[i])!=0) replies[i]=-1;'''),
    ('std::cerr<<" "<<waitBefore<<" "<<waitNs()', '''for(int n:replies) std::cerr<<" "<<n;
    std::cerr<<" "<<state<<" "<<waitBefore<<" "<<at'''),
    ('<<w.received<<"\\n";', '''<<w.received;
            for(auto t:w.writes) std::cout<<" "<<t;
            for(auto t:w.reads) std::cout<<" "<<t;
            std::cout<<" "<<w.pollStart<<" "<<w.pollEnd<<" "<<w.polls<<" "<<w.ready<<"\\n";'''),
)

BUS = (
    ('const auto writeDeadline=', 'auto& trace=timing::windows[timing::cycle][slot];\n            const auto writeDeadline='),
    ('writeDeadline);sent[c]=true;', 'writeDeadline);trace.writes[c]=timing::us(Clock::now());sent[c]=true;'),
    ('''const int ready=::poll(descriptors.data(),4,ms);
                if(Clock::now()>deadline''', '''trace.pollStart=timing::us(Clock::now());
                const int ready=::poll(descriptors.data(),4,ms);
                trace.pollEnd=timing::us(Clock::now()); ++trace.polls; trace.ready=ready;
                if(Clock::now()>deadline'''),
    ('if(buffers[c].bytesRead()+', 'trace.reads[c]=timing::us(Clock::now());\n                    if(buffers[c].bytesRead()+'),
    ('            if(pending) {\n                const auto end=Clock::now();',
     '''            trace.observed=Clock::now();
            trace.start=writeDeadline-std::chrono::milliseconds(3);
            trace.deadline=deadline;
            for(int ch=0;ch<4;++ch) {
                if(sent[ch]) trace.sent|=1u<<ch;
                if(received[ch]) trace.received|=1u<<ch;
            }
            if(pending) {
                const auto end=Clock::now();'''),
    ('(end-deadline).count();', '(end-deadline).count();\n                timing::snapshot(slot,fd_);'),
)


def build(tmp):
    source = FINAL/'controllers/r4'
    with ZipFile(PACKAGE) as z:
        verify(FINAL, json.loads(z.read('inputs.json')))
        inputs = [('motor.cpp', (source/'tests/pty_motors.cpp').read_text(), MOTOR),
                  ('client.cpp', z.read('pty_timing.cpp').decode(), CLIENT),
                  ('timed_transport.hpp', (source/'transport.hpp').read_text(), BUS)]
    for name, text, changes in inputs:
        for old, new in changes:
            if text.count(old) != 1:
                raise RuntimeError('trace marker mismatch '+name+' '+old)
            text = text.replace(old, new)
        (tmp/name).write_text(text)
    for name in ('motor', 'client'):
        sp.run(['c++','-std=c++17','-O3','-pthread','-DPTY_QUEUE_SAMPLE','-I',source/'include',
                name+'.cpp','-o',name], cwd=tmp, timeout=90, check=True)


def measure(tmp):
    idle()
    with ExitStack() as stack:
        parent, control = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        stack.callback(parent.close)
        stack.callback(control.close)
        parent.settimeout(4)
        masters = []
        for _ in range(4):
            master, slave = os.openpty()
            stack.callback(os.close, master)
            stack.callback(os.close, slave)
            if not re.fullmatch('/dev/pts/[0-9]+', os.ttyname(slave)):
                raise RuntimeError('not a PTY')
            masters.append(master)
        fds = [control.fileno(), *masters]
        output = stack.enter_context((tmp/'edges').open('xb'))
        child = sp.Popen(['taskset','-c','7',tmp/'motor',*map(str,fds)], pass_fds=fds, stdout=output)
        stack.callback(child.wait)
        stack.callback(child.kill)
        control.close()
        def request(command):
            parent.sendall(command)
            if parent.recv(128) != b'OK':
                raise RuntimeError('invalid emulator control reply')
        request(b'PING')
        extra = []
        for name in ('schedstat','stat'):
            fd = os.open(f'/proc/{child.pid}/{name}', os.O_RDONLY)
            stack.callback(os.close, fd)
            extra.append(fd)
        args = masters+extra
        print('TRACE_START STOP only, emulator/client CPU 7/6, up to 9000 cycles', flush=True)
        result = sp.run(['taskset','-c','6',tmp/'client',*map(str,args)], pass_fds=args,
                        capture_output=True, text=True, timeout=120)
        if result.returncode not in (0,3):
            raise RuntimeError(result.stderr[:500])
        time.sleep(.1)  # No more commands. Allow a late reply to be recorded.
        request(b'QUIT')
        if child.wait(timeout=4):
            raise RuntimeError('emulator failed')
    return result


def report(tmp, result):
    with (tmp/'edges').open('rb') as stream:
        channels = []
        for _ in range(4):
            n, = struct.unpack('<Q', stream.read(8))
            if n > 36000:
                raise RuntimeError('unexpected frame count')
            channels.append(list(EDGE.iter_unpack(stream.read(n*EDGE.size))))
        if stream.read(1):
            raise RuntimeError('unexpected trace data')
    rows = [list(map(int, line.split())) for line in result.stdout.splitlines()]
    misses = [r for r in rows if r[5:7] != [15,15]]
    print('TRACE_WINDOWS', len(rows), 'incomplete', len(misses), 'frames', list(map(len,channels)))
    for line in result.stderr.splitlines():
        if line.startswith(('MISS ','SCHEDULER_GAP ')):
            print(line)
        if line.startswith('QUEUE '):
            _, i, slot, begin, end, *q = line.split()
            deadline = next(r[3] for r in rows if r[:2] == [int(i),int(slot)])
            before, at = map(int, q[9:])
            print('SNAPSHOT', i, slot, 'after_deadline_us', int(begin)-deadline, int(end)-deadline,
                  'state', q[8], 'master_bytes', *q[:4], 'slave_bytes', *q[4:8],
                  'emulator_cycle_wait_us', (at-before)/1000 if 0 <= before <= at and at else 'n/a')
    if not result.returncode and (len(rows)!=36000 or misses or any(len(c)!=36000 for c in channels)):
        raise RuntimeError('incomplete clean trace')
    # A write can return after the peer's read on a different core. Keep
    # signed differences, and never treat write completion as delivery.
    spans = [[] for _ in range(4)]
    for r in rows:
        i, slot, start, _, end, sent, received, *data = r
        if sent != 15 or received != 15:
            continue
        for ch, channel in enumerate(channels):
            _, _, read, written, motor = channel[i*4+slot]
            if motor != (1 if ch<2 else 5)+slot or read < start-1 or not data[4+ch]:
                raise RuntimeError('inconsistent trace')
            spans[slot].append((read-data[ch], written-read, data[4+ch]-written, end-start))
    for slot, samples in enumerate(spans):
        if samples:
            print('COMPLETE', slot, 'cycles', len(samples)//4,
                  'peak_us request/service/response/total', *map(max,zip(*samples)))
    print('TRACE_US relative to deadline, channels 1..4, missing = NA')
    for row in misses[:4] or sorted(rows,key=lambda r:r[4]-r[2],reverse=True)[:1]:
        i, slot, start, deadline, end, sent, received, *data = row
        def offset(value):
            return value-deadline if value else 'NA'
        print('SLOT', i, slot, 'masks', sent, received, 'start/end', offset(start), offset(end),
              'last_client_poll', offset(data[8]), offset(data[9]), 'polls/ready', *data[10:])
        for ch, frames in enumerate(channels):
            index = i*4+slot
            edge = (0,0,0,0)
            if sent & (1<<ch) and index < len(frames):
                *edge, motor = frames[index]
                if motor != (1 if ch<2 else 5)+slot or edge[2] < start-1:
                    raise RuntimeError('trace order mismatch')
            print('CH', ch+1, 'client_write', offset(data[ch]), 'emu_poll_in/out_read_write',
                  *map(offset,edge), 'client_read', offset(data[4+ch]))
    print('TRACE_DONE', 'STOPPED' if result.returncode else 'NO_MISS', 'diagnostic only, no PTY pass or installation')


def check():
    if not (sys.platform=='linux' and os.geteuid()==0 and sys.byteorder=='little'
            and sys.argv[1:]==['check'] and Path(sys.argv[0]).absolute()==PACKAGE
            and PACKAGE.resolve()==PACKAGE and FINAL.resolve()==FINAL and FINAL.stat().st_uid==0
            and not FINAL.stat().st_mode & 0o077 and {6,7} <= os.sched_getaffinity(0)):
        raise SystemExit('TQ3588 Final offline diagnosis only')
    idle(report=True)
    prior()
    try:
        with tempfile.TemporaryDirectory(dir='/root', prefix='trace-') as folder:
            tmp = Path(folder)
            build(tmp)
            report(tmp, measure(tmp))
    finally:
        idle()


if __name__=='__main__':
    check()
