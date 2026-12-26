"""Probe the five blocked next steps independently. No control IPC."""
from concurrent.futures import ThreadPoolExecutor
from collections import Counter
import json
import math
from pathlib import Path

from stick_checkpoint_test import exporter, issue, segment

OUT=Path(__file__).resolve().parent
PLAN=OUT/'build/r5_stick_plan'
REF=Path('build/R5_free/r5_stick_plan').resolve()
PROFILE='v4-30-standard'
H1,H2,H3='wwwwssss','ddddaaaa','sssswwwwaaa'
EXPECTED={(H1,'a'):'three-foot support polygon',(H2,'a'):'touchdown timeout:',
          (H3,'a'):'three-foot support polygon',(H3,'w'):'landing_accel_m_s2=',
          (H3,'s'):'replay resampling exceeded'}
# First swing only. Duration factor, landing preview factor, stride factor,
# slew headroom (deg/s) and optional turn heading correction.
DEFAULT=(1,1,1,0,0)


def variants(h,k):
    if k=='a':
        if h==H1:
            yield from [(1.1,1),(1.2,1),(1.1,.85)]
        elif h==H2:
            yield from [(1.1,1.1),(1,1.2),(1,1.3),(1,.95),(1.25,1),(1.35,1.1),
                        (1.2,.95),(1.15,1.2),(1.1,.85),(1.2,.75)]
        else:
            yield from [(1.1,1),(1.2,1),(1.3,1),(1,.9),(1,.75),(1,1.1),
                        (1.15,.8),(1.2,.65),(1.25,1.2)]
        for heading in (1.7,1.3,1.9):
            for t,p in [(1,1),(1.2,1),(1.15,.9)]:
                yield t,p,1,0,heading
    elif k=='s':
        for reserve in (2,5,8):
            for t,stride in [(1,1),(1.15,1),(1,.85),(1.2,.7)]:
                yield t,1,stride,reserve
        yield from [(1.2,.7,.8,6),(1.35,.8,.7,8),(1.25,1,.55,8)]
    else:
        yield from [(1.1,1),(1.2,1),(1.3,1),(1.35,1),(1,.8),(1.15,.8),(1.3,1.15)]
        for stride in (.85,.7,.55):
            for t in (1,1.15,1.3):
                yield t,1,stride


def probe(proc,h,keys,params,log):
    child,path=proc
    assert not path.exists()
    issue(child,'probe '+keys+' '+' '.join(map(str,params)))
    metrics,legs,landed,notes=[],[],[],[]
    result=None
    for raw in child.stdout:
        line=raw.strip()
        if line.startswith('@metrics '):
            fields=line.split()[1:]
            assert len(fields)==11,fields
            metrics.append([float(x) if i!=5 else x for i,x in enumerate(fields)])
        elif line.startswith('@swing '):
            legs.append(line.split()[1])
        elif line.startswith('@landed '):
            landed.append(list(map(float,line.split()[1:7])))
        elif line.startswith(('@rate ','REPLAY_FAULT')):
            notes.append(line[:180])
        elif line.startswith('@stop ') or line=='@pass':
            assert result is None
            result=line
        elif line=='@done':
            break
        elif line.startswith(('@fault','@export','@rejected')):
            raise RuntimeError(line)
    else:
        raise RuntimeError('probe exited '+h+keys)
    assert result is not None and metrics and not path.exists(),(h,keys,result)
    ok=result=='@pass'
    if ok:
        assert len(legs)==len(metrics)==len(landed)==len(keys)
        for i,(m,row) in enumerate(zip(metrics,landed)):
            assert len(row)==6 and row[0]==len(h)+i+1
            assert all(math.isfinite(x) for x in m[:5]+m[6:]+row)
            assert 0<m[0]<1e9 and m[1]<=.05 and m[2]<=3.000001 and m[3]<=3.000001
    record=dict(history=h,tail=keys,params=params,result=result,legs=legs,
                metrics=metrics,landed=landed,notes=notes)
    print(json.dumps(record),file=log,flush=True)
    m=metrics[-1]
    detail=(f'{"/".join(legs)} mm={m[0]*1000:.2f} loss_ms={m[1]*1000:.2f} '
            f'yaw_err={m[2]:.3f} acc={m[3]:.3f} Nm={m[4]:.2f} min_at={m[5]}/{m[6]:.3f}')
    if not ok:
        detail+=f' {result[6:]} force_N='+','.join(f'{f:.2f}' for f in m[7:])
        if notes:
            detail+=' '+notes[-1]
    elif landed:
        detail+=f' yaw={landed[-1][4]:.2f}'
    # A positive reserve is a shortlist preference, never a new acceptance
    # threshold for the actual planner.
    rankable=ok and min(m[0] for m in metrics)>.01 and metrics[-1][1]<=.01
    return result,detail,rankable


def work(h):
    unresolved=[]
    count=0
    with exporter(PLAN,PROFILE) as proc, (OUT/(h+'.jsonl')).open('x') as log:
        with exporter(REF,PROFILE) as baseline:
            for n in range(len(h)+1):
                assert segment(baseline,h[:n])==segment(proc,h[:n]),('prefix mismatch',h,n)
            reference_d=segment(baseline,h+'d')
        print('CHECKED',h,'identical prefix',flush=True)
        for k in ('aws' if h==H3 else 'a'):
            def trial(keys,p):
                nonlocal count
                count+=1
                return probe(proc,h,keys,p,log)
            failure,detail,_=trial(k,DEFAULT)
            print('BASE',h,k,detail,flush=True)
            assert failure.startswith('@stop ') and EXPECTED[h,k] in failure,(h,k,failure)
            best=None
            failures=Counter()
            for partial in variants(h,k):
                p=partial+DEFAULT[len(partial):]
                status,desc,keep=trial(k,p)
                if not keep:
                    failures[status.split('=')[0][:45]]+=1
                    continue
                # No parameter carries over. Check each possible next input
                # against its own simulation, including the unchanged D branch.
                follow={}
                for other in 'wsad':
                    s,info,_=trial(k+other,p)
                    follow[other]='ok' if s=='@pass' else info
                score=sum(x=='ok' for x in follow.values())
                if best is None or score>best[0]:
                    best=(score,p,desc,follow)
                if score==4 or (best[0]>=3 and sum(failures.values())>=6):
                    break
                # Bound the cost of checking all four exits from this gate.
                failures['partial exits']+=1
                if failures['partial exits']>=3:
                    break
            if best:
                score,p,desc,follow=best
                print('PICK',h,k,p,desc,'next',score,'/ 4',flush=True)
                for other,why in follow.items():
                    if why!='ok':
                        print('FOLLOW',h+k,other,why,flush=True)
                if score<4:
                    unresolved.append(h+k)
            else:
                print('UNSOLVED',h,k,dict(failures),flush=True)
                unresolved.append(h+k)
            # No branch may change the parent's landing state.
            assert trial(k,DEFAULT)[:2]==(failure,detail),('changed baseline',h,k)
        # The accepted D branch must still export exactly the same trajectory
        # after all failed attempts as it did from a fresh reference.
        assert segment(proc,h+'d')==reference_d,('changed alternative',h)
        print('CHECKED',h+'d','identical after trials',flush=True)
    if unresolved and h in (H2,H3):
        # A failed support triangle can be inherited from the previous A.
        # Investigate that placement separately. This never removes an
        # unresolved case or assumes the next stick input is known.
        with exporter(PLAN,PROFILE) as prev, (OUT/(h+'-prior.jsonl')).open('x') as log:
            for n in range(len(h)):
                segment(prev,h[:n])
            best=(-1,None,None)
            for p in [(1,.85,1,0,0),(1,1.15,1,0,0),(1,.7,1,0,0),
                      (1,1.3,1,0,0),(1.1,1,1,0,0),(1.15,.9,1,0,0)]:
                outcomes={}
                for k in 'awsd':
                    status,info,good=probe(prev,h[:-1],'a'+k,p,log)
                    count+=1
                    outcomes[k]=good
                    if k=='a' and not good:
                        break
                score=sum(outcomes.values())
                if score>best[0]:
                    best=score,p,outcomes
                if score==4:
                    break
            print('PRIOR_STEP',h,*best,flush=True)
    return unresolved,count


if __name__=='__main__':
    assert __debug__ and OUT.parent==Path.cwd()==Path('/root/stick-b4.b1yggnxx')
    assert OUT.name.startswith('follow-') and PLAN.is_file() and not PLAN.samefile(REF)
    with ThreadPoolExecutor(2) as pool:
        runs=list(pool.map(work,(H3,H1,H2)))
    summary=dict(unresolved=[k for names,_ in runs for k in names],trials=sum(n for _,n in runs))
    (OUT/'result.json').write_text(json.dumps(summary))
    print('SEARCH_DONE',summary,flush=True)
