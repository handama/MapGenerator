"""Reproduce the isolated native fixture suite created by SelectionCatalogue.cpp."""
import argparse
import csv
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import shutil
import subprocess
import sys


def read_table(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f, delimiter="\t"))


def solve(args, row):
    name=row['directory']
    out=args.out/name
    out.mkdir(parents=True,exist_ok=False)
    snap=out/'selection.tsv'
    shutil.copyfile(args.cases/name/'selection.tsv',snap)
    with snap.open(encoding='ascii') as f:
        _,_,w,h,_=f.readline().split()
    stages=out/'stages'
    cmd=[args.cli,'--ini',args.assets/'temperatmd.ini','--tiles',args.assets,
         '--width',w,'--height',h,'--players','0','--user-seed','41',
         '--cliffs','0','--water','0','--tech','0','--ore','0','--vegetation','0',
         '--surface-density','0','--roads','0','--highways','0','--slopes','65',
         '--connectivity','100','--complete',snap,'--out',out/'map.yrm','--stages',stages]
    run=subprocess.run(cmd,capture_output=True,encoding='utf8',errors='replace')
    if run.returncode or not (out/'map.yrm').is_file():
        return dict(row,ok=0,reason=f'CLI {run.returncode} {run.stderr.strip()[:300]}')
    outcome=read_table(stages/'selection-summary.tsv')[0]
    failure=' '.join(p.read_text(encoding='utf8').strip() for p in sorted(stages.glob('*blocked.txt')))
    expected=int(row['interfaces'])
    # Back-facing transitions use exactly the same art as ordinary
    # two-port cliffs. With no bank, no shore may be invented here.
    if int(row['back_shore_evidence']):
        expected=2
    if not expected:
        target=read_table(args.cases/name/'expected.tsv')
        images={(int(v['x']),int(v['y'])):(int(v['tile']),int(v['sub']),int(v['level'])) for v in target}
        actual={}
        with (stages/'finished.state').open(encoding='ascii') as stream:
            next(stream)
            for line in stream:
                x,y,t,s,z,_=map(int,line.split())
                if t:
                    actual[x,y]=t,s,z
        if actual!=images or int(outcome['restored'])!=len(images)-1:
            failure+=' bridge support art mismatch'
    if int(outcome['open'])!=expected:
        failure+=f' expected {expected} ports'
    if int(outcome['joined'])!=expected or not int(outcome['changed']):
        failure+=' incomplete'
    return dict(row,**outcome,ok=int(not failure),reason=failure.strip())


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for option in ('cli','assets','cases','out'):
        p.add_argument('--'+option,required=True,type=Path)
    p.add_argument('--jobs',type=int,default=1)
    p.add_argument('--type',action='append')
    args=p.parse_args()
    cases=read_table(args.cases/'catalogue.tsv')
    if args.type:
        cases=[r for r in cases if r['type'] in args.type]
    if not cases:
        p.error('no cases')
    args.out.mkdir(parents=True,exist_ok=False)
    results=[]
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        for r in pool.map(lambda row:solve(args,row),cases):
            results.append(r)
            if not r['ok']:
                print(r['directory'],r['name'],r['reason'],flush=True)
    with (args.out/'results.tsv').open('w',encoding='utf8',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=[*cases[0],'open','joined','fixtures','landforms','paths',
                                          'restored','changed','ok','reason'],delimiter='\t')
        writer.writeheader()
        writer.writerows(results)
    for group,total in Counter(r['type'] for r in results).items():
        print(group,sum(r['ok'] for r in results if r['type']==group),'/',total)
    return int(any(not r['ok'] for r in results))


if __name__=='__main__':
    sys.exit(main())
