"""Independent V4 30 standard arc-entry and continuation experiments."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import json
import math
from stick_checkpoint_test import exporter, issue, segment

OUT=Path(__file__).resolve().parent
PLAN=OUT/'build/r5_stick_plan'
REF=Path('build/R5_free/r5_stick_plan').resolve()
PROFILE='v4-30-standard'
BASE=(-1,1,1,-1,1,1,0)


def trials(n):
    # Entry foot, preview factor, period factor, restart foot, restart
    # preview and period factors, carry the next footprint into W/S.
    if n==1:
        for leg in (2,3,1):
            for p,t in ((1,1),(.75,1.1),(.6,1),(1.15,1.1)):
                yield -1,1,1,leg,p,t,0
        for p,t in ((.75,1.2),(.6,1.2),(.5,1.3)):
            yield -1,1,1,-1,p,t,0
    elif n==5:
        for entry,renew,p in [(0,-1,1),(0,-1,1.5),(-1,2,1.5),(-1,-1,1.5),
                              (3,3,1),(1,1,1),(0,-1,.7),(-1,2,.7)]:
            yield entry,p,1,renew,1,1,0
            yield entry,p,1.1,renew,.75,1.15,0
    else:
        for p in (.75,.5,1.15,.35,1.3):
            yield -1,p,1,-1,1,1,0
        for leg in (2,3,1):
            for p in (1,.65):
                yield leg,p,1,-1,1,1,1
                yield leg,p,1,-1,1,1,0
        for leg,p in [(-1,.75),(2,.85),(3,.85),(1,.85),(-1,1)]:
            yield leg,p,1.15,-1,1,1,int(leg>=0)


def evaluate(proc,h,n,params,record):
    child,path=proc
    assert not path.exists()
    issue(child,'arc '+' '.join(map(str,(n,*params))))
    nodes={}
    swing,yaw,notes=None,None,[]
    for raw in child.stdout:
        line=raw.strip()
        if line=='@arc_done':
            break
        if line.startswith(('@fault','@export','@rejected')):
            raise RuntimeError(line)
        if line.startswith(('@rate ','REPLAY_FAULT')):
            notes.append(line[:220])
        if line.startswith('@swing '):
            swing=line.split()[1]
        if line.startswith('@landed '):
            assert int(line.split()[1])==len(h)+min(n+1,len(nodes)+1)
            yaw=float(line.split()[5])
        if not line.startswith('@node '):
            continue
        parts=line.split(maxsplit=10)
        tag,status=parts[1:3]
        assert status in ('ok','stop') and tag not in nodes
        mm,loss,err,acc,torque,when=map(float,parts[3:9])
        if status=='ok':
            assert swing and yaw is not None and all(map(math.isfinite,(mm,loss,err,acc,torque,yaw)))
            assert mm>0 and loss<=50 and err<=3.000001 and acc<=3.000001
        nodes[tag]=dict(leg=swing,yaw=yaw,ok=status=='ok',margin_mm=mm,loss_ms=loss,
                        yaw_error=err,acc=acc,torque=torque,time=when,stage=parts[9],
                        reason=parts[10] if len(parts)>10 else '',notes=notes)
        swing,yaw,notes=None,None,[]
    else:
        raise RuntimeError('arc worker ended early')
    assert not path.exists() and nodes
    trunk=[str(i) for i in range(1,n+1)]
    if len(nodes)>n:
        assert list(nodes)==trunk+list('awsd') and all(nodes[j]['ok'] for j in trunk)
    else:
        assert list(nodes)==trunk[:len(nodes)] and not nodes[str(len(nodes))]['ok']
    print(json.dumps(dict(history=h,parameters=params,nodes=nodes)),file=record,flush=True)
    return nodes


def show(nodes):
    order=''.join(row['leg'] or '?' for k,row in nodes.items() if k.isdigit())
    branches=''.join(k.upper() if nodes[k]['ok'] else '-' for k in 'awsd' if k in nodes)
    bad=next(((k,r) for k,r in nodes.items() if not r['ok']),None)
    error=''
    if bad:
        k,r=bad
        error=f"stop={k}/{r['leg']} {r['reason'][:62]} mm={r['margin_mm']:.1f} acc={r['acc']:.2f}"
    return f'{order} exits={branches or "none"} {error}'


def score(nodes):
    good=[x for x in nodes.values() if x['ok']]
    passed=sum(nodes[k]['ok'] for k in 'awsd' if k in nodes)
    return (passed,len(good),min((x['margin_mm'] for x in good),default=-1),
            -max((x['loss_ms'] for x in good),default=0))


def sweep(h,n):
    with exporter(PLAN,PROFILE) as proc, (OUT/(h+'.jsonl')).open('x') as record:
        with exporter(REF,PROFILE) as ref:
            for i in range(len(h)+1):
                assert segment(proc,h[:i])==segment(ref,h[:i]),('prefix mismatch',h,i)
            # Compare an already validated continuation of each prefix.
            alt='d' if n==1 else 'a'
            direct=segment(ref,h+alt)
        print('PREFIX',h,'unchanged',flush=True)
        base=evaluate(proc,h,n,BASE,record)
        if n==3:
            assert 'three-foot support polygon' in base['a']['reason'] and base['d']['ok']
            assert 'landing_accel_m_s2' in base['w']['reason'] and 'resampling' in base['s']['reason']
        else:
            assert 'touchdown timeout' in base[str(n)]['reason']
        print('ARC',h,'base',show(base),flush=True)
        best,choice=base,BASE
        for params in trials(n):
            nodes=evaluate(proc,h,n,params,record)
            if score(nodes)>score(best):
                best,choice=nodes,params
                print('ARC',h,choice,show(best),flush=True)
            if score(best)[0]==4 and score(best)[2]>10 and score(best)[3]>=-10:
                break
        assert segment(proc,h+alt)==direct,('parent changed',h)
        result=score(best)
        valid=result[0]==4 and result[2]>10 and result[3]>=-10
        print('BEST',h,choice,show(best),'min_mm',round(result[2],2),'max_loss_ms',-result[3],
              'shortlist',valid,flush=True)
        if valid:
            print('VERIFY',h,[(k,v['leg'],v['yaw'],round(v['acc'],3)) for k,v in best.items()],flush=True)
        return dict(history=h,params=choice,shortlist=valid,metrics=best)


def right_to_left():
    runs=[sweep('ddddaaaa',1)]
    if not runs[-1]['shortlist']:
        runs.append(sweep('dddd',5))
    return runs


if __name__=='__main__':
    assert __debug__ and OUT.parent==Path.cwd()==Path('/root/stick-b4.b1yggnxx')
    assert OUT.name.startswith('arc-') and PLAN.is_file() and not PLAN.samefile(REF)
    with ThreadPoolExecutor(2) as pool:
        a=pool.submit(right_to_left)
        b=pool.submit(sweep,'sssswwww',3)
        right=a.result()
        forward=b.result()
    unresolved=[r['history'] for r in (right[-1],forward) if not r['shortlist']]
    (OUT/'result.json').write_text(json.dumps(dict(unresolved=unresolved,runs=right+[forward])))
    print('ARC_DONE unresolved',unresolved,flush=True)
