"""Linux offline comparison against a known-good, independent step exporter."""
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from time import monotonic


@contextmanager
def exporter(binary, profile):
    with TemporaryDirectory() as name:
        with subprocess.Popen([binary, profile], cwd=name, text=True, stdin=subprocess.PIPE,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as child:
            try:
                yield child, Path(name)/'step.part'
            finally:
                child.kill()


def issue(child, line):
    child.stdin.write(line+'\n')
    child.stdin.flush()


def segment(proc, history):
    child, file = proc
    key = history[-1:] or '-'
    if history:
        issue(child,key)
    observations = []
    for line in child.stdout:
        if line.startswith(('@swing ', '@landed ')):
            observations.append(line.strip())
        if line.startswith('@fault'):
            raise RuntimeError(f'{history} {line.strip()}')
        if line.startswith('@export '):
            if line.strip()!=f'@export {len(history)} {key}' or len(observations)!=(2 if history else 0):
                raise RuntimeError(f'export order {history} {line}')
            contents=file.read_bytes()
            file.unlink()
            if not contents:
                raise RuntimeError('empty trajectory')
            return observations,contents
    raise RuntimeError(f'exporter exited at {history}')


def compare(row):
    old,new,profile,keys,alternatives=row
    def checked(proc, history, role):
        try:
            return segment(proc, history)
        except RuntimeError as exc:
            raise RuntimeError(f'{profile} {role} {exc}') from exc

    with exporter(old,profile) as baseline, exporter(new,profile) as candidate:
        history=''
        if checked(baseline,'','direct')!=checked(candidate,'','candidate'):
            raise RuntimeError('startup mismatch '+profile)
        worst=0
        for key in keys:
            for other in alternatives.get(history,''):
                checked(candidate,history+other,'preview')
                start=monotonic()
                issue(candidate[0],f'discard {len(history)+1} {other}')
                ack=candidate[0].stdout.readline().strip()
                if ack!=f"@restored {len(history)} {history[-1:] or '-'}":
                    reason=candidate[0].stdout.read() if ack.startswith('stick model:') else ''
                    raise RuntimeError(f'bad restore {profile} {history} {ack} {reason[:200]}')
                worst=max(worst,monotonic()-start)
            history+=key
            if checked(baseline,history,'direct')!=checked(candidate,history,'candidate'):
                raise RuntimeError(f'trajectory or dynamics mismatch {profile} {history}')
        issue(candidate[0],f'discard {len(history)+1} {history[-1]}')
        reply=candidate[0].stdout.read()
        if ('@fault stale discard' not in reply or '@export' in reply or
                candidate[0].wait(timeout=5)==0):
            raise RuntimeError('accepted invalid discard')
        print('MATCH',profile,keys,'steps',len(keys),'restore_peak_ms',round(1000*worst,2),flush=True)


if __name__=='__main__':
    old,new=map(Path,sys.argv[1:])
    if old.samefile(new) or not all(p.is_absolute() and p.name=='r5_stick_plan' for p in (old,new)):
        raise SystemExit('need two separate step exporters')
    tests=[
        ('v4-30-standard','wwdddd',{'':'a','ww':'w'}),
        ('v4-30-optimized','aadddd',{'aa':'a'}),
        ('v4-15-standard','ws',{'w':'w'}),
        ('v4-15-optimized','ws',{'w':'w'}),
        ('pair-v3','wwsad',{'':'a','ww':'w','wws':'s'}),
    ]
    with ThreadPoolExecutor(2) as pool:
        list(pool.map(compare,[(old,new,*t) for t in tests]))
