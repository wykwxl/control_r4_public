"""Optional reverse-transfer sweep. Only uses the standalone trial executable."""
from pathlib import Path
import sys
from stick_b4_search import PROFILE,probe
from stick_checkpoint_test import segment,exporter

if __name__=='__main__':
    assert __debug__ and sys.platform=='linux' and Path.cwd().parent==Path('/root')
    assert Path.cwd().name.startswith('stick-transfer.')
    history='ddddaaaaa'
    with exporter(Path('build/reverse/r5_stick_plan').resolve(),PROFILE) as worker, open('reverse.jsonl','x') as log:
        for i in range(len(history)+1):
            segment(worker,history[:i])
        best=-1
        for leg in (0,1,2,3):
            for t,stride,high in [(1,1,0),(1,1,1),(1,.7,0),(1.1,.85,1),(1.2,.7,1),(1.25,.5,0)]:
                p=(t,1,stride,leg,high)
                status,detail,good=probe(worker,history,'s',p,log)
                if t==1 and stride==1 and not high:
                    print('REVERSE_BASE',p,detail,flush=True)
                if not good:
                    continue
                passed=''.join(k for k in 'wsad' if probe(worker,history,'s'+k,p,log)[0]=='@pass')
                if len(passed)>best:
                    best=len(passed)
                    print('REVERSE_PICK',p,detail,'next',passed,flush=True)
                if best==4:
                    break
            if best==4:
                break
        print('REVERSE_DONE',best,'/ 4 trial only',flush=True)
