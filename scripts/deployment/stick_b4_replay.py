"""Offline V4 field histories. Exercise the same Planner IPC as the coordinator."""
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager, ExitStack
from pathlib import Path
from tempfile import TemporaryDirectory
import math
import sys

from coordination import stick
from stick_checkpoint_test import exporter, segment

STD = 'v4-30-standard'
OLD = Path('/root/control_r4/build/R5_free/r5_stick_plan')
CASES = ('wwwwssss', 'ddddaaaa', 'sssswwwwaaa')


@contextmanager
def model():
    with TemporaryDirectory() as tmp:
        p = stick.Planner(Path(tmp), STD)
        try:
            yield p
        finally:
            p.reset()


def step(p, history, key):
    path = p.directory/'step.part'
    try:
        leg = p.prepare(history, key)
    except stick.CandidateRejected as exc:
        assert not path.exists() and p.history == history
        return None, str(exc)
    payload = path.read_bytes()
    assert payload and p.history == history + (key if key != '-' else '')
    path.unlink()
    return payload, leg


def replay(history):
    # Use B3 as the independent reference. Never issue a control request.
    with ExitStack() as stack, exporter(OLD, STD) as old:
        p=stack.enter_context(model())
        for n in range(len(history)+1):
            keys = history[:n]
            ref = segment(old, keys)[1]
            assert step(p, keys[:-1], keys[-1:] or '-')[0] == ref, keys
        good, bad, blocked = {}, {}, []
        for k in 'wsad':
            try:
                data, detail = step(p, history, k)
            except RuntimeError as exc:
                if not str(exc).startswith('@fault '):
                    raise
                print('BRANCH_BLOCKED',history,k,exc,flush=True)
                blocked.append(k)
                # Only this offline comparison may start an independent
                # model for another direction after a terminal model fault.
                p=stack.enter_context(model())
                assert step(p, '', '-')[0]
                for j, key in enumerate(history):
                    assert step(p, history[:j], key)[0]
                continue
            print('BRANCH', history, k, detail, flush=True)
            if data is None:
                bad[k] = detail
            else:
                good[k] = data
        assert good, 'no validated continuation '+history
        other = next(iter(good))
        assert segment(old, history+other)[1] == good[other], 'B3 alternative mismatch'
        for k, reason in bad.items():
            assert step(p, history, k) == (None, reason)
            assert step(p, history, other)[0] == good[other], 'changed trajectory after rollback'
        print('RESTORE', history, 'rejected', list(bad), 'matching', other, flush=True)
        return history, list(bad), blocked


def sweep(item):
    history, rejected, _ = item
    results = []
    if not rejected:
        return results
    with model() as p:
        assert step(p, '', '-')[0]
        for i,k in enumerate(history):
            assert step(p, history[:i], k)[0]
        for k in rejected:
            for tempo, preview in [(1.,1.), (1.10,1.), (1.20,1.), (1.,.85), (1.,.70),
                                   (1.10,.85), (1.10,.70), (1.,1.10)]:
                (p.directory/'probe.in').write_text(f'{tempo} {preview}')
                marker = p.directory/'probe.result'
                marker.unlink(missing_ok=True)
                try:
                    data, reason = step(p,history,k)
                except RuntimeError as exc:
                    # A different model protection can reject a trial. Do not
                    # accept that trajectory or continue with the dead worker.
                    if not str(exc).startswith('@fault '):
                        raise
                    print('TRIAL_STOP',history,k,tempo,preview,exc,flush=True)
                    return results
                if (tempo,preview)==(1.,1.):
                    assert data is None, 'baseline mismatch'
                if data is None:
                    print('TRIAL_REJECT',history,k,tempo,preview,reason,flush=True)
                    continue
                values = list(map(float,marker.read_text().split()))
                assert len(values)==5 and all(map(math.isfinite,values))
                margin,loss,yaw,acc,torque = values
                print('TRIAL_OK',history,k,tempo,preview,'margin_mm',round(margin*1000,2),
                      'loss_ms',round(loss*1000,2),'yaw_err',yaw,'acc',acc,'Nm',torque,flush=True)
                results.append((history,k,tempo,preview))
    return results


if __name__ == '__main__':
    if not __debug__ or sys.platform!='linux' or Path.cwd().parent!=Path('/root') or not Path.cwd().name.startswith('stick-b4.'):
        raise SystemExit('isolated offline replay only')
    import json
    with ThreadPoolExecutor(2) as pool:
        if sys.argv[1]=='replay':
            targets=list(pool.map(replay,CASES))
            Path('branches.json').write_text(json.dumps(targets))
            print('REPLAY_OK',targets,flush=True)
        elif sys.argv[1]=='sweep':
            stick.PLANNER=Path('build/probe/r5_stick_plan').resolve()
            results=list(pool.map(sweep,json.loads(Path('branches.json').read_text())))
            print('SWEEP_DONE',sum(map(len,results)),'simulation only',flush=True)
        else:
            raise SystemExit('unknown check')
