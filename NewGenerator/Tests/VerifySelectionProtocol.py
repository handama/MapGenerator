"""Exercise the FA2sp CLI contract without --stages, using a real one-subtile gap."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import tempfile

sys.dont_write_bytecode = True
from VerifySelection import read_map, selection


def verify(cli,assets,case):
    path=case/'selection.tsv'
    (w,h),cells=selection(path)
    missing=json.loads((case/'expected.json').read_text(encoding='utf8'))['removed_cells']
    if len(missing)!=1:
        raise ValueError('use one of the road-one-frame cases from SelectionCases.py')
    target=tuple(missing[0])
    line=next(i for i,p in enumerate(cells,1) if p==target)
    assert cells[target]==((0,0,cells[target][0][2]),(-1,0),True,False)
    command=[str(cli.resolve()),'--ini',str(assets.resolve()/'temperatmd.ini'),'--tiles',str(assets.resolve()),
             '--width',str(w),'--height',str(h),'--user-seed','41','--players','0']
    for field in ('tech','ore','slopes','vegetation','roads','water','highways','cliffs','connectivity',
                  'surface-density','wetness','terrain-wave'):
        command.extend(['--'+field,'0'])
    command.extend(['--complete','selection.tsv','--out','result.yrm'])
    original={p:v[:2] for p,v in cells.items()}
    rows=[['FA2SP_SELECTION',1,w,h,len(cells)]]
    for p,(image,overlay,_,occupied) in cells.items():
        rows.append([*p,*image,*overlay,int(p==target),int(occupied)])
    def changed(fields,i=line):
        copy=rows.copy()
        copy[i]=copy[i].copy()
        for k,v in fields.items():
            copy[i][k]=v
        return copy

    def run(name,request,valid=True,extra=()):
        with tempfile.TemporaryDirectory(prefix='FA2sp selection ') as temp:
            root=Path(temp)
            (root/'selection.tsv').write_text(''.join('\t'.join(map(str,row))+'\n' for row in request),
                                              encoding='ascii',newline='\n')
            proc=subprocess.run([*command,*extra],cwd=root,capture_output=True,timeout=30)
            if valid and proc.returncode:
                raise AssertionError((name,proc.returncode,proc.stderr,proc.stdout))
            names={p.name for p in root.iterdir()}
            if not valid:
                assert proc.returncode==1 and b'failed stage=' in proc.stderr,(name,proc.returncode,proc.stderr)
                assert names=={'selection.tsv'},(name,names)
                return
            assert names=={'selection.tsv','result.yrm'},(name,names)
            output=root/'result.yrm'
            size,result,objects=read_map(output)
            assert size==(w,h) and not objects and result.keys()==cells.keys(),name
            return output.read_bytes(),result

    first,repaired=run('one editable cell',rows)
    assert repaired[target][0][0] and repaired[target][1]==(-1,0)
    assert {p for p in cells if repaired[p]!=original[p]}=={target}
    assert run('same input',rows)[0]==first
    assert run('explicit clear sentinel',changed({2:65535}))[0]==first
    image=repaired[target][0]
    applied=changed(dict(enumerate(image,2)))
    assert run('apply again',applied)[1]==repaired
    for name,fields in [('outside mask',{7:0}),('object',{8:1}),('extended overlay',{5:300,6:9}),
                        ('overlay 255',{5:255,6:8})]:
        assert run(name,changed(fields))[1]==original,name
    def marker(fields):
        request=changed({8:2, **fields})
        request[0]=changed({1:2},0)[0]
        return request
    assert run('height-only cannot be paved',marker({}))[1]==original
    invalid={
        'legacy marker':changed({8:2}),'bad permission':marker({8:3}),
        'unselected marker':marker({7:0}),'nonclear marker':marker({2:1}),
        'overlay on marker':marker({5:300}),'bad marker level':marker({4:15}),
        'bad magic':changed({0:'FA2'},0),'wrong version':changed({1:3},0),
        'wrong dimensions':changed({2:w+1},0),'wrong count':changed({4:len(cells)-1},0),
        'truncated':rows[:-1],'trailing data':rows+[['extra']],
        'duplicate':rows[:1]+[rows[2]]+rows[2:],
        'out of bounds':changed({0:0}),'invalid coordinate':changed({1:-2147483648}),
        'tile range':changed({2:65536}),'subtile range':changed({3:256}),
        'negative level':changed({4:-1}),'invalid overlay':changed({5:-2}),
        'invalid data':changed({6:256}),'invalid mask':changed({7:2}),'invalid occupied':changed({8:-1})
    }
    for name,request in invalid.items():
        run(name,request,False)
    run('new map settings',rows,False,['--players','2'])
    print(f'{case.name}: PASS, 9 accepted and {len(invalid)+1} rejected, no stage or log files')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cli',required=True,type=Path)
    parser.add_argument('--assets',required=True,type=Path)
    parser.add_argument('case',type=Path,nargs='+')
    args=parser.parse_args()
    for case in args.case:
        verify(args.cli,args.assets,case)
