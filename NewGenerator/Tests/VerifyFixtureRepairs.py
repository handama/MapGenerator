"""Erase individual frames or whole fixed bodies on frozen solved selections."""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import csv
import json
from pathlib import Path
import subprocess
import sys

from VerifySelectionCatalogue import read_table


def frames(path):
    with path.open(encoding='ascii') as stream:
        _,_,w,h,count=stream.readline().split()
        body=[]
        for row in stream:
            x,y,t,*_=map(int,row.split())
            if t:
                body.append((x,y))
    return w,h,count,body


def repair(args,entry):
    case=entry['directory']
    root=args.source/case
    w,h,n,body=frames(root/'selection.tsv')
    with (root/'stages/finished.state').open(encoding='ascii') as stream:
        next(stream)
        base={tuple(r[:2]):r[2:5] for row in stream if (r:=list(map(int,row.split())))}
    assert len(base)==int(n) and body
    if entry['type']=='bank-transition':
        # Keep the evidence distinguishing a back transition from a dry wall.
        p=read_table(root/'stages/selection-ports.tsv')
        bank=next(i for i in p if i['family']=='1')
        t=base[int(bank['x']),int(bank['y'])][0]
        body=[p for p in body if base[p][0]!=t]
    changed=set(body if args.mode!='single' else [body[len(body)//2]])
    out=args.out/case
    out.mkdir(parents=True)
    snap=out/'selection.tsv'
    with snap.open('w',encoding='ascii',newline='\n') as data:
        print('FA2SP_SELECTION',1,w,h,n,file=data)
        for p,(t,s,z) in base.items():
            print(*p,*( (0,0) if p in changed else (t,s)),z,-1,0,int(p in changed),0,file=data)
    cmd=[args.cli,'--ini',args.assets/'temperatmd.ini','--tiles',args.assets,
         '--width',w,'--height',h,'--players','0','--user-seed','41','--cliffs','0',
         '--water','0','--tech','0','--ore','0','--vegetation','0','--surface-density','0',
         '--roads','0','--highways','0','--slopes','0','--connectivity','100',
         '--complete',snap,'--out',out/'map.yrm','--stages',out/'stages']
    run=subprocess.run(cmd,capture_output=True,encoding='utf8',errors='replace')
    result=dict(directory=case,kind=entry['type'],expected=len(changed))
    if run.returncode:
        return dict(result,status='error',detail=run.stderr.strip()[:200])
    with (out/'stages/finished.state').open(encoding='ascii') as stream:
        next(stream)
        final={tuple(r[:2]):r[2:5] for row in stream if (r:=list(map(int,row.split())))}
    assert final.keys()==base.keys()
    assert all(base[p]==final[p] for p in base.keys()-changed), case
    matched=sum(final[p]==base[p] for p in changed)
    present=sum(bool(final[p][0]) for p in changed)
    status='exact' if matched==len(changed) else 'alternate' if present==len(changed) else 'incomplete'
    if status=='alternate' and args.mode=='body' and args.ramp_dir and args.tile_dir:
        # Several native images share the full footprint and all ports.
        # A complete erasure leaves no evidence for the lost art variant.
        # Require identical subframes/heights, full mating and an
        # independent native readback before accepting a substitution.
        stats=read_table(out/'stages/selection-summary.tsv')[0]
        assert all(base[p][1:]==final[p][1:] for p in changed),case
        assert int(stats['joined'])>0 and stats['joined']==stats['open'],case
        report=out/'terrain.json'
        checker=Path(__file__).resolve().parents[2]/'Tools'/'CheckTerrain.py'
        test=subprocess.run([sys.executable,'-B',checker,out/'map.yrm','--ini-dir',args.assets,
                             '--tile-dir',args.tile_dir,'--ramp-dir',args.ramp_dir,'--report',report],
                            capture_output=True)
        if not test.returncode:
            terrain=json.loads(report.read_text(encoding='utf-8-sig'))
            if not terrain['hard_errors'] and terrain['ports']==terrain['matched_ports']+terrain['border_ports']:
                status='equivalent'
    return dict(result,matched=matched,present=present,status=status,detail=run.stdout.strip())


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for opt in ('cli','assets','source','out'):
        p.add_argument('--'+opt,type=Path,required=True)
    p.add_argument('--mode',choices=['single','body'],required=True)
    p.add_argument('--type',action='append')
    p.add_argument('--tile-dir',type=Path)
    p.add_argument('--ramp-dir',type=Path)
    p.add_argument('--jobs',type=int,default=1)
    args=p.parse_args()
    cases=[r for r in read_table(args.source/'results.tsv') if int(r['interfaces']) and
           (not args.type or r['type'] in args.type)]
    if not cases or any(r['ok']!='1' for r in cases):
        p.error('a complete set of successful starter cases is required')
    args.out.mkdir(parents=True)
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        results=list(pool.map(lambda e:repair(args,e),cases))
    with (args.out/'results.tsv').open('w',encoding='utf8',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=['directory','kind','expected','matched','present','status','detail'],
                              delimiter='\t')
        writer.writeheader()
        writer.writerows(results)
    for kind in sorted({r['kind'] for r in results}):
        print(kind,dict(Counter(r['status'] for r in results if r['kind']==kind)))
    return int(any(r['status'] not in ('exact','equivalent') for r in results))


if __name__=='__main__':
    sys.exit(main())
