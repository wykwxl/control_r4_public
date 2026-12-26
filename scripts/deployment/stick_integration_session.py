"""Board-only session regression with private exporters and a simulated executor."""
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
import time
from unittest.mock import Mock, patch

from coordination import stick
from stick_checkpoint_test import exporter, segment


def direct(profile, keys):
    # The independent exporter sees no preview, withdrawal or session messages.
    with exporter(stick.PLANNER, profile) as proc:
        return [sha256(segment(proc, keys[:i])[1]).digest() for i in range(len(keys)+1)]


def exercise(profile, keys, cancel_at):
    expected = direct(profile, keys)
    state = dict(state='STICK_IDLE', stage_gate=0, stick_ready=False)
    loads, starts, acknowledgements = [], [], []
    allowed = None

    def simulated_call(message):
        fields = message.split()
        cmd, owner, run, gate, token = fields[:5]
        assert (owner, run, int(gate)) == ('demo', '1', state['stage_gate'])
        assert len(fields) == 6 and token == session.token
        if cmd == 'stick-load':
            assert state['state'] == 'STICK_IDLE' and allowed == fields[5]
            assert len(loads) == len(starts) == int(gate)
            data = (work/('stick-'+token)).read_bytes()
            assert sha256(data).digest() == expected[int(gate)], (profile, gate, 'payload')
            loads.append(allowed)
            state.update(state='STICK_READY', stick_ready=True)
            return 'OK checking'
        assert cmd == 'stick-go' and state['state'] == 'STICK_READY'
        assert state['stick_ready'] and len(loads) == len(starts)+1
        assert loads[-1] == allowed == session.key
        starts.append(allowed)
        state.update(state='STICK_MOVE', stick_ready=False)
        return 'OK one segment'

    def pulse(key):
        session.handle(dict(owner=session.owner, seq=session.seq+1,
                            challenge=session.challenge, direction=key), neutral=key=='-')
        assert not session.pause, (profile, session.gate, session.pause)

    def wait_for(key, done):
        end = time.monotonic()+50
        while not done():
            assert time.monotonic()<end, (profile, session.gate, session.phase)
            pulse(key)
            time.sleep(.04)

    with TemporaryDirectory() as tmp, patch.object(stick,'finite') as hw, \
            patch.object(stick,'run_dir',return_value=Path(tmp)), ThreadPoolExecutor(1) as pool:
        work = Path(tmp)
        hw.motor._call.side_effect = simulated_call
        planner = stick.Planner(work,profile)
        # Control only when the worker reports the real withdrawal. The
        # exporter still has to confirm a successful restore on its own.
        release = Event()
        prepare = planner.prepare
        def delayed_ack(history, key, **options):
            try:
                return prepare(history,key,**options)
            except stick.PreviewWithdrawn:
                if cancel_at.get(len(history))=='landing' and not release.wait(5):
                    raise RuntimeError('missing simulated landing')
                raise
        planner.prepare = delayed_ack
        session = stick.Session(profile,dict(stage_session='demo',stage_run=1),planner,pool,False)
        session.inspect = Mock(return_value=state)
        session.ticket, session.challenge = 'demo 1', 'initial'
        try:
            session.plan('-')
            for gate, key in enumerate('-'+keys):
                allowed = key
                wait_for(key, lambda: session.phase=='ready')
                assert len(starts)==gate and len(loads)==gate+1
                if gate:
                    pulse('-')
                    assert session.phase=='ready' and len(starts)==gate
                pulse(key)
                assert session.phase=='moving' and len(starts)==gate+1
                allowed = None
                if gate in cancel_at:
                    assert key=='w' and session.profile.startswith('v4-')
                    release.clear()
                    pulse('w')
                    pulse('w')
                    job = session.preview[3]
                    pulse('s')
                    pulse('s')
                    assert session.withdraw.is_set()
                    if cancel_at[gate]=='before':
                        wait_for('-',lambda: session.preview is None)
                        assert session.phase=='moving' and session.committed==keys[:gate-1]
                    else:
                        # Deliver landing while the acknowledgement is still
                        # pending in the session, without a new directional hint.
                        assert cancel_at[gate]=='landing'
                elif gate and gate<len(keys):
                    if profile=='pair-v3' and gate==2:
                        # Replace a completed private W prediction with S.
                        pulse('w')
                        pulse('w')
                        wait_for('w',lambda: session.preview[3].done())
                    pulse(keys[gate])
                    pulse(keys[gate])
                    assert session.preview[1]==keys[gate]
                state.update(state='STICK_IDLE',stage_gate=gate+1)
                pulse('-')
                assert session.phase=='hold' and session.committed==keys[:gate]
                if gate in cancel_at:
                    if cancel_at[gate]=='landing':
                        pulse('s')
                        assert session.phase=='hold' and not job.done()
                        pulse('-')
                        release.set()
                    wait_for('-',lambda: session.preview is None)
                    assert isinstance(job.exception(),stick.PreviewWithdrawn)
                    assert planner.history==keys[:gate] and not (work/'step.part').exists()
                    acknowledgements.append(gate)
                pulse('-')
                pulse('-')
                assert session.centered and session.phase=='hold'
                assert len(starts)==len(loads)==gate+1
            assert starts==loads==list('-'+keys) and acknowledgements==list(cancel_at)
            assert planner.history==keys and session.preview is None
        finally:
            release.set()
            if planner.process and planner.process.poll() is None:
                planner.process.kill()
            pool.shutdown(wait=True)
            planner.reset()
    print('CHAIN_OK',profile,keys,'withdraw',acknowledgements,'identical',len(loads),flush=True)


if __name__=='__main__':
    assert __debug__ and stick.PLANNER.samefile(Path.cwd()/'build/R5_free/r5_stick_plan')
    cases = [('v4-15-standard','ws',{1:'before'}),
             ('v4-15-optimized','ws',{1:'landing'}),
             ('v4-30-standard','wwwwssssa',{1:'before',4:'landing'}),
             ('v4-30-optimized','wwdddd',{2:'before'}),
             ('pair-v3','wwsad',{})]
    assert tuple(row[0] for row in cases)==stick.PROFILES
    for case in cases:
        exercise(*case)
    print('CHAINS 5 / 5',flush=True)
