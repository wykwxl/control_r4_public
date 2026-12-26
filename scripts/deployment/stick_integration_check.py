"""B4 + Logic3r1. Clean TQ3588 software regression only, no installation."""
from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess as sp
import sys
import tempfile
from zipfile import ZipFile

from stick_batch_check import ROOT, idle, verify, run
# The ZIP contains only the build/test subset of the B4 release helper.
from stick_b4_release import SRC, build, environment, python_tests


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def stage(folder, archive, manifest):
    # Build from the installed B3 input tree. Never reuse any previous build.
    before, after = manifest['before'], manifest['after']
    assert len(before)==34 and len(after)==11 and after.keys() <= before.keys()
    assert {n for n,h in before.items() if h is None} == {
        SRC+'/tests/stick_transfer_test.py', 'coordination/tests/test_stick_intent.py'}
    assert all(not Path(n).is_absolute() and '..' not in Path(n).parts for n in before)
    verify(ROOT,before)
    with sp.Popen(['tar','-C',ROOT,'--exclude=./build','--exclude=./logs','--exclude=./suction/log',
                   '--exclude=./.git','--exclude=__pycache__','-cf','-','.'],stdout=sp.PIPE) as src:
        sp.run(['tar','-C',folder,'--no-overwrite-dir','-xf','-'],stdin=src.stdout,check=True)
        src.stdout.close()
        assert src.wait()==0, 'B3 copy failed'
    folder.chmod(0o700)
    verify(folder,before)
    for top in ('runtime','controllers','coordination','monitoring','suction',SRC,'scripts'):
        assert (folder/top).resolve()==folder/top and (folder/top).is_dir(), top
    assert not (folder/'build').exists() and not (folder/'build').is_symlink()
    for name,h in after.items():
        data = archive.read(name)
        assert sha256(data).hexdigest()==h, name
        path = folder/name
        assert path.resolve()==path and not path.is_symlink(), name
        path.write_bytes(data)
    verify(folder,{**before,**after})


def regression(folder, report, archive):
    env = environment(folder)
    build(report,env,True)
    build(report,env,False)
    python_tests(report,env)
    run(str(report/'intent'),['python3','-B','-m','unittest','discover','-s',
        'coordination/tests','-p','test_stick_intent.py'],env)
    unit=(report/'intent.log').read_text()
    assert 'Ran 14 tests in ' in unit and unit.rstrip().endswith('OK')
    print('BASE_OK native 6+3 unit 18+20+14 monitor 66 references 9+40',flush=True)

    suite = archive.read('stick_b4_suite.py').decode()
    chain = archive.read('stick_integration_session.py').decode()
    plan = Path('build/R5_free/r5_stick_plan')
    assert (ROOT/plan).is_file() and not (ROOT/plan).samefile(folder/plan)
    cases = [
        ('chains',['-c',chain],{'CHAINS 5 / 5':1,'CHAIN_OK ':5}),
        ('transfer',[SRC+'/tests/stick_transfer_test.py',ROOT/plan,folder/plan],
         {'TRANSFER 3 / 3 blocked []':1,'EXIT_OK ':12,'RETURN_EXIT ':4,'RETURN_ROLLBACK identical':1}),
        ('coordinator',['-c',suite,'coordinator'],{'COORDINATOR 3 / 3':1}),
        ('drift',['-c',suite,'drift'],{'DRIFT ':4}),
        ('undo',['-c',suite,'undo'],{'RESTORE_AND_MATCH 11 / 11':1}),
        ('matrix',['-c',suite,'matrix'],{'MATRIX 145 / 145 []':1}),
    ]
    blocked=[]
    for label,cmd,markers in cases:
        idle()
        try:
            run(str(report/label),['python3','-B','-u',*cmd],env,timeout=3600)
            data=(report/(label+'.log')).read_text()
            lines=data.splitlines()
            for marker,count in markers.items():
                assert data.count(marker)==count, marker
            for line in lines:
                if line.startswith(('CHAIN_OK ','TRANSFER ','COORDINATOR ','DRIFT ',
                                    'RESTORE_AND_MATCH ','MATRIX ')):
                    print(line,flush=True)
        except (RuntimeError,AssertionError) as exc:
            # Keep results from independent groups, but never report success
            # for a partial run. Hardware preconditions remain mandatory.
            idle()
            print('BLOCKED',label,str(exc)[:240],flush=True)
            blocked.append(label)
    if blocked:
        raise RuntimeError('未通过 '+','.join(blocked))


def main():
    if (not __debug__ or sys.platform!='linux' or os.geteuid()!=0 or
            sys.argv[1:]!=['check'] or ROOT.resolve()!=ROOT):
        raise SystemExit('TQ3588 offline check only')
    package=Path(sys.argv[0]).absolute()
    idle(report=True)
    with ZipFile(package) as archive:
        assert archive.testzip() is None
        manifest=json.loads(archive.read('batch.json'))
        report=Path(tempfile.mkdtemp(prefix='stick-report.',dir='/root'))
        print('REPORT_DIR',report,flush=True)
        # Keep the isolated folder prefix required by the original B4 suite.
        with tempfile.TemporaryDirectory(prefix='stick-b4-final.integrated-',dir='/root') as tmp:
            folder=Path(tmp)
            stage(folder,archive,manifest)
            old=Path.cwd()
            try:
                os.chdir(folder)
                regression(folder,report,archive)
                verify(folder,{**manifest['before'],**manifest['after']})
            finally:
                os.chdir(old)
        verify(ROOT,manifest['before'])
        idle(report=True)
        summary=dict(software_only=True,package=digest(package),manifest=manifest,
                     logs={p.name:digest(p) for p in sorted(report.glob('*.log'))})
        (report/'software-ok.json').write_text(json.dumps(summary,sort_keys=True,indent=2))
        print('INTEGRATION_OK',report,'software only, no PTY or installation',flush=True)


if __name__=='__main__':
    main()
