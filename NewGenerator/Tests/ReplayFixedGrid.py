"""Run each entry of a frozen fixed-grid manifest exactly once with the release CLI."""
import argparse
import concurrent.futures
import csv
import hashlib
import json
from pathlib import Path
import subprocess
from VerifyDryCliffs import check_output

def run_batch(args):
    spec=json.loads(args.manifest.read_text(encoding='utf8'))
    settings=spec['settings']
    assert all(settings['--'+k]==v for k,v in dict(
        theater='temperate',width='200',height='200',cliffs='100',roads='100',highways='100').items())
    assert '--grid30-clear' in spec['flags']
    target=args.out.resolve()
    target.mkdir(parents=True)
    if args.geometry_only:
        spec['flags'].append('--geometry-only')
    (target/'manifest.json').write_text(json.dumps(spec,ensure_ascii=False,indent=2),encoding='utf8')
    (target/'binary.sha256').write_text(hashlib.sha256(args.cli.read_bytes()).hexdigest(),encoding='ascii')
    def generate(sample):
        seed,water=sample['seed'],sample['water']
        name=f"{sample['id']:04d}"
        label=f'{name}-seed-{seed}'
        d=target/name
        d.mkdir()
        options={**settings,'--user-seed':seed,'--water':water,'--label':label,'--out':d,
                 '--stages':d,'--render-preview':d/(label+'.jpg')}
        cmd=[str(args.cli.resolve()),*(str(x) for pair in options.items() for x in pair),*spec['flags']]
        (d/'args.json').write_text(json.dumps(cmd,ensure_ascii=False,indent=2),encoding='utf8')
        result=subprocess.run(cmd,cwd=args.package,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
        (d/'run.log').write_bytes(result.stdout)
        status=next((l.strip() for l in result.stdout.decode('utf8',errors='replace').splitlines()
                     if l.startswith('RESULT ')),'MISSING')
        stage,_,reason=status.removeprefix('RESULT failed stage=').partition(' reason=')
        audit='pending'
        if not result.returncode:
            yrm=list(d.glob('*.yrm'))
            if len(yrm)==1 and status.startswith('RESULT ok') and (d/'pipeline.tsv').exists():
                report=d/'audit.json'
                checked=check_output(args,yrm[0],report)
                (d/'audit.log').write_text(checked.stdout,encoding='utf8')
                audit='passed' if not checked.returncode and report.exists() and not json.loads(
                    report.read_text(encoding='utf8'))['hard_errors'] else 'failed'
            else:
                audit='missing evidence'
        return [name,seed,water,stage,reason,result.returncode,audit]
    with (target/'report.tsv').open('x',encoding='utf8',newline='') as f:
        report=csv.writer(f,delimiter='\t',lineterminator='\n')
        report.writerow(['id','seed','water','stage','reason','exit','audit'])
        with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
            for row in pool.map(generate,spec['inputs']):
                report.writerow(row)
                f.flush()
                print(row[0],row[3][:70],row[4][:92],row[-1],flush=True)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ('manifest','out','cli','package','ini','tiles','checker'):
        parser.add_argument('--'+key,type=Path,required=True)
    parser.add_argument('--geometry-only',action='store_true')
    run_batch(parser.parse_args())
