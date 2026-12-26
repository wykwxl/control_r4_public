"""Validate physical direction, discarded previews and clean exports on TQ3588."""
from concurrent.futures import ThreadPoolExecutor
from io import StringIO
from pathlib import Path
import json
import math
import sys

from stick_b4_search import probe
from stick_checkpoint_test import exporter, segment
import stick_transfer_test as transfer
from stick_transfer_test import PROFILE, take, discard

OUT=Path(__file__).resolve().parent
H='d'*4+'a'*5
LEGS=('FL','FR','RL','RR')


def prefix(worker,old):
    for i in range(len(H)+1):
        original=segment(old,H[:i])
        if segment(worker,H[:i])!=original:
            raise RuntimeError('prefix mismatch '+H[:i])
    row=original[0][1].split()
    print('PREFIX_OK',H,'identical',flush=True)
    return tuple(map(float,row[3:6]+[row[8]]))


def direction(history,pose,record):
    for k,row in zip(record['tail'],record['landed']):
        history+=k
        x,y,yaw=row[2:5]
        angle=math.radians(pose[2])
        mm=1000*((x-pose[0])*math.cos(angle)+(y-pose[1])*math.sin(angle))
        turn=math.remainder(yaw-pose[2],360)
        if (dict(w=mm,s=-mm,a=turn,d=-turn)[k]<=0 or
                abs(math.remainder(yaw-7.5*(history.count('a')-history.count('d')),360))>3):
            return False
        pose=x,y,yaw
    return True


def search(binary,reference):
    with exporter(binary,PROFILE) as p, (OUT/'branches.jsonl').open('x') as log:
        with exporter(reference,PROFILE) as old:
            initial=prefix(p,old)
        def check(keys,params):
            buf=StringIO()
            status,detail,preferred=probe(p,H,keys,params,buf)
            entry=json.loads(buf.getvalue())
            log.write(buf.getvalue())
            log.flush()
            ok=status=='@pass' and direction(H,initial,entry)
            if ok:
                assert entry['legs'][0]==LEGS[params[0]]
                if keys=='sa':
                    assert entry['legs'][1]==LEGS[params[4]]
                if keys!='s':
                    assert entry['landed'][0]==back
            elif status=='@pass':
                detail+=' direction mismatch'
            print('TRIAL',keys,params,detail,flush=True)
            return ok,preferred,detail,entry

        # Start with the actual blocked case. Do not turn a mismatch into a result.
        original=check('s',(0,1,1,0,1,.9,1))
        print('RETURN_BASE',original[2],flush=True)
        assert 'three-foot support polygon' in original[3]['result']
        # Prefer the established FL placement. Also consider previously successful
        # reverse variants if no turn from that placement is admissible.
        reverse=[(0,.85,1.1,1)]
        prior={}
        for line in Path('reverse.jsonl').read_text().splitlines():
            row=json.loads(line)
            assert row['history']==H
            t,_,stride,leg,height=row['params']
            if row['result']=='@pass':
                prior.setdefault((leg,stride,t,height),set()).add(row['tail'])
        for cfg,passed in prior.items():
            if cfg not in reverse and {'s','sw','ss','sd'}<=passed:
                reverse.append(cfg)
        for cfg in [(0,.8,1.1,1),(0,.85,1.2,1),(0,.75,1.15,1),(1,.85,1.1,1)]:
            if cfg not in reverse:
                reverse.append(cfg)
        for index,base in enumerate(reverse[:8]):
            normal=base+(1,.9,1)
            ok,preferred,msg,row=check('s',normal)
            print('RETURN_BACK',base,msg,flush=True)
            if not ok or not preferred:
                continue
            back=row['landed'][0]
            # Neither the back swing nor W/S/D may depend on left-return tuning.
            passed=True
            for k in 'wsd':
                valid,_,detail,_=check('s'+k,normal)
                if not valid:
                    print('RETURN_REJECT',base,k,detail,flush=True)
                    passed=False
                    break
            if not passed:
                continue
            turns=[(.9,1),(.5,1),(.9,1.1),(.65,1.2),(1.1,1.15)]
            for preview,time in turns if index==0 else turns[:2]:
                for leg in (1,3,0,2):
                    params=base+(leg,preview,time)
                    valid,preferred,detail,_=check('sa',params)
                    if index==0 and time==1 and preview==.9:
                        print('RETURN_LEFT',params,detail,flush=True)
                    if valid and preferred:
                        print('RETURN_PICK',params,detail,flush=True)
                        (OUT/'pick.json').write_text(json.dumps(params))
                        return
        raise RuntimeError('RETURN_BLOCKED no complete candidate, see '+str(log.name))


def export(binary,reference,b3):
    params=json.loads((OUT/'pick.json').read_text())
    with exporter(binary,PROFILE) as p:
        with exporter(reference,PROFILE) as old:
            pose=prefix(p,old)
            for k in 'awd':
                if take(old,H+k,pose)!=take(p,H+k,pose):
                    raise RuntimeError('alternative changed '+H+k)
                discard(old,H+k)
                discard(p,H+k)
            print('RETURN_UNCHANGED A W D')
        h=H+'s'
        first=take(p,h,pose,LEGS[params[0]])
        discard(p,h)
        again=take(p,h,pose,LEGS[params[0]])
        assert first==again,'reverse rollback'
        print('RETURN_LAND',h,again[2],'rollback identical')
        for k in 'awsd':
            result=take(p,h+k,again[0],LEGS[params[4]] if k=='a' else None)
            if k=='a':
                left=result
            print('RETURN_EXIT',h+k,result[2])
            discard(p,h+k)
        assert take(p,h+'a',again[0])==left,'left rollback'
        print('RETURN_ROLLBACK identical')
    # Re-run the original three failures with the same B3 baseline and full
    # four-way checks. No forked trial code in this executable.
    sys.argv[1:]=[str(b3),str(binary)]
    with ThreadPoolExecutor(2) as pool:
        results=list(pool.map(transfer.checked,transfer.CASES))
    print('TRANSFER',sum(results),'/',len(results))
    if not all(results):
        raise RuntimeError('RETURN_BLOCKED transfer')
    print('RETURN_EXPORT_OK')


if __name__=='__main__':
    assert __debug__ and sys.platform=='linux' and Path.cwd()==Path('/root/stick-transfer.5ce48amd')
    mode=sys.argv[1]
    binary,reference,b3=map(Path,sys.argv[2:])
    assert binary.resolve()==binary and binary.is_relative_to(OUT)
    if mode=='search':
        search(binary,reference)
    else:
        assert mode=='export'
        export(binary,reference,b3)
