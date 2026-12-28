"""Replay bridge edits on frozen temperate maps and compare both packed planes.

Use --qa for the reference1 and reference2 folders. Optional --paved points
to the existing common-coasts-full-final batch with maps 58 and 77.
"""
import argparse
from pathlib import Path
import subprocess
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'Tools'))
from CheckTerrain import map_cells
from SelectionCases import Native


def decode(path):
    theater, raw = map_cells(path, include_bridge_repair_huts=True)
    assert theater == 0
    lines = raw.splitlines()
    w,h,_ = map(int,lines[0].split())
    cells,occupied = {},set()
    for line in lines[1:]:
        fields = line.split()
        if fields[0] == '#':
            if fields[1] in ('building','wheel-obstacle','bridge-repair-hut','starting-point'):
                x,y = map(int,fields[2:4])
                radius = 2 if fields[1]=='building' else 0
                occupied.update((x+dx,y+dy) for dx in range(-radius,radius+1) for dy in range(-radius,radius+1))
            continue
        x,y,tile,sub,z,*rest = map(int,fields)
        cells[x,y] = (tile,sub,z,*(rest[3:5] or (-1,0)))
    assert len(cells)==(2*w-1)*h, path
    return w,h,cells,occupied


class Replay:
    def __init__(self,args,folder):
        self.args = args
        self.paint = Native(args.assets).floor_tiles()
        self.w,self.h,self.cells,self.occupied = decode(folder/'map.yrm')
        layers = (folder/'stages'/'finished-layers.state').read_text(encoding='ascii').splitlines()
        frames = [tuple(map(int,row.split())) for row in layers[1:]]
        assert {r[:2]:r[2:5]+r[8:] for r in frames}==self.cells, folder

    def check(self,name,*,strip=(),remove=(),select=None,block=(),replace=None,restore=True,clean_deck=False):
        dest = self.args.out/name
        dest.mkdir(parents=True)
        initial = dict(self.cells)
        for p in strip:
            assert initial[p][3]>=0, (name,p)
            initial[p] = (*initial[p][:3],-1,0)
        for p in remove:
            assert initial[p][0], (name,p)
            initial[p] = (0,0,0,-1,0)
        initial.update(replace or {})
        chosen = set(strip)|set(remove) if select is None else set(select)
        blocked = self.occupied|set(block)
        target = dict(initial)
        if restore:
            target.update((p,self.cells[p]) for p in chosen)
        if clean_deck:
            # A completely new high deck has no retained wear markers.
            for p in chosen:
                if target[p][3]==25:
                    target[p]=(*target[p][:4],9)
        changed = {p for p in initial if initial[p]!=target[p]}
        assert changed<=chosen-blocked, (name,changed-(chosen-blocked))
        with (dest/'selection.tsv').open('w',encoding='ascii',newline='\n') as stream:
            print('FA2SP_SELECTION',1,self.w,self.h,len(initial),file=stream)
            for p,frame in initial.items():
                print(*p,*frame,int(p in chosen),int(p in blocked),file=stream)
        command = [self.args.cli,'--ini',self.args.assets/'temperatmd.ini','--tiles',self.args.assets,
                   '--width',str(self.w),'--height',str(self.h),'--complete',dest/'selection.tsv',
                   '--out',dest/'map.yrm','--stages',dest/'stages','--cliffs','0','--slopes','0',
                   '--water','0','--veg','0','--surface-density','0','--tech','0','--ore','0']
        result = subprocess.run(command,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                                encoding='utf8',errors='replace')
        assert result.returncode==0, (name,result.stdout)
        w,h,actual,_ = decode(dest/'map.yrm')
        assert (w,h)==(self.w,self.h)
        # A 16-bit editor overlay occupies clearance but has no byte-plane
        # representation. Check the untouched terrain and the missing
        # deck cell independently of the editor's retained overlay.
        for p,image in (replace or {}).items():
            if image[3]>=255:
                assert target[p]==image and p not in changed
                target[p]=(*image[:3],-1,0)
        mismatches = [(p,target[p],actual.get(p)) for p in target if target[p]!=actual.get(p)]
        assert not mismatches, (name,result.stdout,len(mismatches),mismatches[:6])
        pipeline = (dest/'stages'/'pipeline.tsv').read_text().splitlines()
        assert pipeline[-2:]==['readback-yrm\tdone','publish-yrm\tdone']
        frozen = (dest/'stages'/'selection-fixed.state').read_text().splitlines()[1:]
        for x,y,t,s,z,_ in (map(int,line.split()) for line in frozen):
            # Editable floor paint is stripped for routing and restored
            # during commit. The packed result above must match exactly.
            p = x,y
            tile,sub,level,overlay,_ = initial[p]
            painted = (p in chosen and p not in blocked and overlay<0 and level<=14
                       and not sub and tile in self.paint)
            expected = (0,0,level) if painted else target[p][:3]
            assert expected==(t,s,z), (name,p,expected,(t,s,z))
        print('PASS',name,'changed',len(changed),'checked',len(actual),flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('qa','assets','cli','out','paved'):
        parser.add_argument('--'+name,type=Path,required=name!='paved')
    args = parser.parse_args()
    first = Replay(args,args.qa/'reference1')
    row = {(x,105) for x in range(134,137)}
    deck = {(x,y) for x in range(134,137) for y in range(96,123)}
    first.check('wood-fragments',strip=row|{(135,96),(93,125),(85,95),(86,91)},
                remove={(92,119),(93,120),(94,132)})
    first.check('wood-two-heads',strip={(93,y) for y in range(120,132)})
    front={(x,y) for x in range(91,96) for y in (118,119,120)}
    rear={(x,y) for x in range(91,96) for y in (132,133)}
    first.check('missing-wood-head',remove=rear)
    first.check('wood-head-and-deck',remove=rear,strip={(93,127)})
    first.check('wood-entry',remove=front)
    first.check('wood-both-abutments',remove=front|rear)
    first.check('wood-head-mask-hole',remove=rear,select=rear-{(92,132)},restore=False)
    first.check('wood-road-banks',strip=deck)
    first.check('whole-terminal',strip={(x,96) for x in range(134,137)})
    first.check('whole-low-wear',strip={(x,96) for x in range(84,87)})
    first.check('whole-low-break',strip={(x,91) for x in range(84,87)})
    first.check('unrelated-orphan',strip={(93,125),(135,105)},select={(135,105)})
    first.check('masked-lane',strip=row,select=row-{(134,105)},restore=False)
    first.check('occupied-lane',strip=row,block={(135,105)},restore=False)
    first.check('foreign-overlay',strip={(134,105)},
                replace={(135,105):(*first.cells[135,105][:3],27,0)},restore=False)
    first.check('occupied-water',strip=deck,block={(135,110)},restore=False)
    first.check('occupied-underpass',strip={(93,125)},block={(92,125)},restore=False)
    first.check('occupied-projection',strip={(93,125)},block={(91,123)},restore=False)
    for name,p in [('extended-underpass',(92,125)),('extended-projection',(91,123))]:
        first.check(name,strip={(93,125)},replace={p:(*first.cells[p][:3],500,7)},restore=False)
    first.check('wrong-high-floor',strip={(93,125)},replace={(92,126):(0,0,1,-1,0)},restore=False)
    first.check('one-head',strip={(93,125)},remove={(x,y) for x in range(91,96) for y in (132,133)},
                select={(93,125)},restore=False)
    second = Replay(args,args.qa/'reference2')
    # Keep the broken opening and the road below it. Restore the intact
    # row of another span without removing the adjacent native wear.
    cuts = {(200,297),(150,281),(262,263)}
    second.check('wear-and-break',strip=cuts,select=cuts|{(173,y) for y in range(156,164)})
    second.check('whole-high-wear',strip={(200,300)})
    if args.paved:
        high = Replay(args,args.paved/'58')
        high.check('road-pier',strip={(173,84),(173,95)},
                   remove={(172,72),(173,86),(174,87),(174,100)})
        high.check('blocked-pier',strip={(173,84)},remove={(173,86)},block={(173,86)},restore=False)
        pier={(x,y) for x in range(171,176) for y in (86,87)}
        front={(x,y) for x in range(171,176) for y in (71,72,73)}
        rear={(x,y) for x in range(171,176) for y in (100,101)}
        high.check('deck-and-shore',remove={(173,94)})
        high.check('deck-shore-and-head',remove=rear|{(173,94)})
        high.check('highway-entry',remove=front)
        high.check('whole-pier',remove=pier)
        high.check('highway-both-abutments',remove=front|rear)
        high.check('new-highway-deck',remove=front|rear,strip={(173,y) for y in range(74,100) if y!=86},clean_deck=True)
        low = Replay(args,args.paved/'77')
        low.check('road-lanes',strip={(160,204),(165,205),(169,203),(169,204),(169,205)})
        low.check('highway-banks',strip={(x,y) for x in range(198,201) for y in range(146,166)})


if __name__=='__main__':
    main()
