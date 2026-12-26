"""Time both ends in selected Final workloads. Never install from a trace."""
import hashlib
import json
import os
from pathlib import Path
import subprocess as sp
import sys
import tempfile
from zipfile import ZipFile

FINAL = Path('/root/R5-Stick-Final.zip')
SHA = '4688e4c041974a307bfbafc18ef6d60d716818838ab4f08268847f2bddf09813'
SELF = Path('/root/R5-Stick-Load.zip')
CASES = ('test_stream_single', 'test_single', 'test_cruise_pair')

# The code in this module is only used in the disposable test tree. The
# released controller and the emulator in the qualification run have no hooks.
PRELUDE = r'''
#include <cstdio>
#include <cstdlib>
namespace load_trace {
using Time=std::chrono::steady_clock::time_point;
static long long us(Time t=std::chrono::steady_clock::now()) {
    return std::chrono::duration_cast<std::chrono::microseconds>(t.time_since_epoch()).count();
}
struct Trace {
    long long writes[4]{}, reads[4]{}, pollStart=0, pollEnd=0;
    int polls=0, ready=-1;
};
struct Witness {
    int master[4]{}, stat=-1, sched=-1;
    Witness() {
        auto s=std::getenv("TEST_PTY_OBSERVE");
        if(!s || std::sscanf(s,"%d %d %d %d %d %d",&master[0],&master[1],&master[2],
                             &master[3],&stat,&sched)!=6) throw std::runtime_error("missing test fds");
        for(int fd:master) {
            unsigned n=0;
            if(::ioctl(fd,TIOCGPTN,&n)!=0) throw std::runtime_error("not PTY");
        }
    }
    long long waitNs() const {
        char s[128]{};
        long long run=0,wait=0;
        return ::pread(sched,s,sizeof(s)-1,0)>0 && std::sscanf(s,"%lld %lld",&run,&wait)==2 ? wait : -1;
    }
    void record(int slot,const std::array<int,4>& slave,Time deadline,const Trace& t,long long prior) const {
        long long begin=us();
        char s[512]{},state='?';
        if(::pread(stat,s,sizeof(s)-1,0)>0) {
            auto p=std::strrchr(s,')');
            if(p && p[1]==' ' && p[2]) state=p[2];
        }
        const auto at=waitNs();
        int in[4]{},out[4]{};
        for(int i=0;i<4;++i) {
            if(::ioctl(master[i],FIONREAD,&in[i])) in[i]=-1;
            if(::ioctl(slave[i],FIONREAD,&out[i])) out[i]=-1;
        }
        const auto end=us(), d=us(deadline);
        std::cerr<<"\nLOAD_GATE "<<slot<<" "<<d<<" "<<begin-d<<" "<<end-d<<" "<<state<<" "<<prior<<" "<<at
                 <<" "<<t.pollStart-d<<" "<<t.pollEnd-d<<" "<<t.polls<<" "<<t.ready;
        for(int i=0;i<4;++i)
            std::cerr<<" "<<t.writes[i]<<" "<<t.reads[i]<<" "<<in[i]<<" "<<out[i];
        std::cerr<<"\n"<<std::flush;
    }
};
}
'''

BUS = (
    ('namespace r4 {', PRELUDE+'\nnamespace r4 {'),
    ('LiveReplies result{previous,{},channelErrors_};',
     '''static const load_trace::Witness watch;
        const auto beforeWait=watch.waitNs();
        LiveReplies result{previous,{},channelErrors_};'''),
    ('const auto writeDeadline=', 'load_trace::Trace trace;\n            const auto writeDeadline='),
    ('writeDeadline);sent[c]=true;', 'writeDeadline);trace.writes[c]=load_trace::us();sent[c]=true;'),
    ('''const int ready=::poll(descriptors.data(),4,ms);
                if(Clock::now()>deadline''', '''trace.pollStart=load_trace::us();
                const int ready=::poll(descriptors.data(),4,ms);
                trace.pollEnd=load_trace::us(); ++trace.polls; trace.ready=ready;
                if(Clock::now()>deadline'''),
    ('if(buffers[c].bytesRead()+', 'trace.reads[c]=load_trace::us();\n                    if(buffers[c].bytesRead()+'),
    ('(end-deadline).count();', '(end-deadline).count();\n                watch.record(slot,fd_,deadline,trace,beforeWait);'),
)

# The fixture keeps the most recent mapped command for each of the four
# motor IDs per channel. The test driver queries this only after a fault.
MOTOR = (
    ('struct Channel {', '''static long long entering,awake;
static int waitFd=-1;
static long long waitNs() {
    char s[128]{};
    long long run=0,wait=0;
    return ::pread(waitFd,s,sizeof(s)-1,0)>0 && std::sscanf(s,"%lld %lld",&run,&wait)==2 ? wait : -1;
}
static long long nowUs() {
    return std::chrono::duration_cast<std::chrono::microseconds>(Clock::now().time_since_epoch()).count();
}
struct Channel {
    std::array<std::array<long long,6>,4> timing{};
    long long readAt=0;'''),
    ('#include <chrono>', '#include <chrono>\n#include <cstdio>'),
    ('bool running = true;', '''waitFd=::open("/proc/self/schedstat",O_RDONLY|O_CLOEXEC);
        bool running = true;'''),
    ('if (::poll(fds.data()', 'entering=nowUs();\n            if (::poll(fds.data()'),
    ('// Drain motor requests', 'awake=nowUs();\n            // Drain motor requests'),
    ('input.insert(input.end(), bytes, bytes + n);', 'readAt=nowUs(); input.insert(input.end(), bytes, bytes + n);'),
    ('else write(raw);', '''else write(raw);
        timing[slot]={entering,awake,readAt,nowUs(),mode,-1};'''),
    ('if (fds[4].revents & POLLIN)', '''// Once after draining a long poll, never between channel replies.
            if(awake-entering>=3000) {
                const auto wait=waitNs();
                for(auto& ch:channels) for(auto& e:ch.timing) if(e[1]==awake) e[5]=wait;
            }
            if (fds[4].revents & POLLIN)'''),
    ('if (command == "STATS") {', '''if (command == "EDGES") {
        int slot=-1;
        if(!(request>>slot) || slot<0 || slot>=4) throw std::runtime_error("bad slot");
        std::ostringstream out;
        for(const auto& ch:channels) for(auto t:ch.timing[slot]) out<<t<<" ";
        send(fd,out.str());return true;
    }
    if (command == "STATS") {'''),
)

HOOK = r'''
    if name == 'r4_pty_motors':
        result=original(args,*a,**kw)
        observe['motor']=result
        observe['masters']=tuple(map(int,args[-4:]))
        return result
    if name == 'r5ctl' and '--config' in args:
        motor=observe['motor']
        if motor.poll() is not None:
            raise RuntimeError('missing PTY server')
        with open(f'/proc/{motor.pid}/stat','rb') as stat, open(f'/proc/{motor.pid}/schedstat','rb') as sched:
            fds=observe['masters']+(stat.fileno(),sched.fileno())
            kw['pass_fds']=tuple(kw.get('pass_fds',()))+fds
            kw['env']=dict(kw.get('env') or os.environ,TEST_PTY_OBSERVE=' '.join(map(str,fds)))
            return original(args,*a,**kw)
'''

SUITE = r'''
    import time
    import stage_pty_test as stage
    def timing(self):
        self.output.flush()
        lines=(self.root/'stdout.txt').read_text(errors='replace').splitlines()
        records=[s.split() for s in lines if s.startswith('LOAD_GATE ')]
        if not records:
            print('LOAD_CASE',self._testMethodName,'no timeout snapshot',flush=True)
            return
        time.sleep(.03)
        _,slot,d,begin,end,state,prior,at,p0,p1,polls,ready,*values=records[0]
        slot,d,prior,at=map(int,(slot,d,prior,at))
        edges=list(map(int,self.motors.request('EDGES '+str(slot)).split()))
        after=int(Path(f'/proc/{self.motors.process.pid}/schedstat').read_text().split()[1])
        def waited(n):
            return round((n-prior)/1000,1) if 0<=prior<=n and n else 'n/a'
        print('LOAD_MISS',self._testMethodName,'slot',slot,'snapshot_us',begin,end,'emu_state',state,
              'wait_until_snapshot/later_us',waited(at),waited(after),'client_last_poll',p0,p1,polls,ready)
        for ch in range(4):
            written,read,master,slave=map(int,values[4*ch:4*ch+4])
            enter,wake,rx,tx,mode,when_drained=edges[6*ch:6*ch+6]
            # No matching event if the responder still shows a prior cycle.
            valid=bool(written and not read and rx and rx>=d-9000 and rx<=d+100000)
            print('LOAD_CH',ch+1,'queue_master/slave',master,slave,'client_write/read',
                  written-d if written else '-',read-d if read else '-','emu_poll_in/out_read_write',
                  [t-d for t in (enter,wake,rx,tx)] if valid else 'unmatched','mode',mode if valid else '-',
                  'wait_to_drain_us',waited(when_drained) if valid else '-')
        print('LOAD_REASON',next((s[:200] for s in lines if 'FAULT_HOLD:' in s),'missing'),flush=True)
    # Register after finish_process so the streams and PTY helper are still open
    # when the observer runs, including errors while waiting for initial WAIT.
    add_cleanup=cls.addCleanup
    def register(self,fn,*args,**kw):
        add_cleanup(self,fn,*args,**kw)
        if getattr(fn,'__func__',None) is stage.StagePTY.finish_process:
            add_cleanup(self,timing,self)
    cls.addCleanup=register
    cases=CASES_HERE
    suite=unittest.TestSuite(cls(n) for n in cases)
    result=unittest.TextTestRunner(verbosity=2,failfast=True).run(suite)
    sys.exit(0 if result.wasSuccessful() and not result.skipped and result.testsRun==len(cases) else 1)
'''


def replace(text, edits):
    for old,new in edits:
        if text.count(old)!=1:
            raise RuntimeError('unexpected source marker '+old)
        text=text.replace(old,new)
    return text


def diagnostic(folder, batch, release, stage, manifest, archive):
    stage(folder,archive,manifest)
    os.chdir(folder)
    with ZipFile(SELF) as z:
        batch.verify(folder,json.loads(z.read('inputs.json')))
    for name,edits in [('transport.hpp',BUS),('tests/pty_motors.cpp',MOTOR)]:
        file=Path('controllers/r4')/name
        file.write_text(replace(file.read_text(),edits))
    env=release.environment(folder)
    for target,src,targets in [('R5','embedded_sim/r5',['r5ctl','r5_stage_pty_motors']),
                                ('R5_free',release.SRC,['r5_stick_plan'])]:
        b='build/'+target
        batch.run('configure-'+target,['cmake','-S',src,'-B',b,'-DCMAKE_BUILD_TYPE=Release','-DBUILD_TESTING=ON'],env)
        batch.run('build-'+target,['cmake','--build',b,'--parallel','2','--target',*targets],env)
    marker="print('PTY',mode,pin,flush=True)"
    code=replace(batch.PTY.split('    suite=(',1)[0],[
        (marker,'observe={}\nos.sched_setaffinity(0,set(cpus)-set(pin.values()))\n'+marker),
        ('    return original(args,*a,**kw)',HOOK+'    return original(args,*a,**kw)'),
    ])+SUITE.replace('CASES_HERE',repr(CASES))
    if 'refuse non-PTY config' not in code or 'test_stream_single' not in code:
        raise RuntimeError('test guard missing')
    batch.idle()
    print('LOAD_START',*CASES,flush=True)
    proc=sp.run(['python3','-B','-u','-c',code,'pinned','build/R5/r5ctl',batch.MODEL],
                stdout=sp.PIPE,stderr=sp.STDOUT,text=True,env=env,timeout=420)
    batch.idle()
    for line in proc.stdout.splitlines():
        if 'LOAD_' in line or line.startswith(('FAIL','ERROR','Ran ','OK','RESUME ','STICK_STREAM exit')):
            print(line[:300],flush=True)
    if (proc.returncode or 'Ran 3 tests in ' not in proc.stdout or not proc.stdout.rstrip().endswith('\nOK')
            or 'LOAD_MISS' in proc.stdout or any('LOAD_CASE '+n+' no timeout snapshot' not in proc.stdout for n in CASES)):
        for line in proc.stdout.splitlines():
            if 'Error:' in line or 'Exception:' in line:
                print(line[:235])
        raise SystemExit('LOAD_BLOCKED no qualification or installation')
    print('LOAD_OK diagnostic only',flush=True)


def main():
    if not (__debug__ and sys.platform=='linux' and os.geteuid()==0 and sys.argv[1:]==['check']
            and Path(sys.argv[0]).absolute()==SELF and SELF.resolve()==SELF
            and FINAL.resolve()==FINAL and hashlib.sha256(FINAL.read_bytes()).hexdigest()==SHA):
        raise SystemExit('expected original /root/R5-Stick-Final.zip and Load check on TQ3588')
    sys.path.insert(0,str(FINAL))
    import stick_batch_check as batch
    import stick_b4_release as release
    from stick_integration_check import stage
    from final_preflight import software
    batch.idle(report=True)
    with ZipFile(FINAL) as z:
        manifest=json.loads(z.read('batch.json'))
        software(manifest,json.loads(z.read('integrated.json')))
        try:
            with tempfile.TemporaryDirectory(prefix='load-trace-',dir='/root') as temp:
                try:
                    diagnostic(Path(temp),batch,release,stage,manifest,z)
                finally:
                    os.chdir('/root')
        finally:
            batch.idle()
            batch.verify(batch.ROOT,manifest['before'])
    # No diagnostics enter qualification. Rebuild and run all original checks
    # from the unmodified release only after a clean workload, never retry.
    if FINAL.resolve()!=FINAL or hashlib.sha256(FINAL.read_bytes()).hexdigest()!=SHA:
        raise SystemExit('Final changed')
    print('FINAL_CLEAN_CHECK original archive, no installation',flush=True)
    raise SystemExit(sp.run(['python3','-B',FINAL,'check'],cwd='/root').returncode)


if __name__=='__main__':
    main()
