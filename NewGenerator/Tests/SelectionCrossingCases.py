"""Temperate bridge, bank and street sketches. Validate the YRM without planner diagnostics."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path
import sys
import tempfile

sys.dont_write_bytecode = True
from SelectionEdgeCases import CENTER, CLEAR, DOMAIN_SET, Native, catalogue, read_map, sketch, solve
from SelectionSketchCases import across, decode, topology


# Ten native placements in the sparse 80x80 editor example. No input
# water, level map, bridge overlays or preselected contour joins.
STREETS = [(302,(60,62)), (293,(74,62)), (304,(88,69)), (313,(76,92)), (194,(108,96))]
CAPS = [(174,(79,50)), (175,(80,38))]
RAMP = [(388,(51,93)), (389,(54,93)), (390,(55,95))]
FALL = [(543,(47,87)), (546,(49,87))]
JUNCTIONS = [(295,(68,85)), (313,(92,85)), (194,(110,93))]


@dataclass(frozen=True)
class Crossing:
    pier: int = 0
    vertical: bool = False
    wood: bool = False
    dry: bool = False
    offset: tuple = (0,0)
    end: int = 108
    support: int = 94

    def at(self,x,y):
        u,v = (y,x) if self.vertical else (x,y)
        return u+self.offset[0],v+self.offset[1]

    def images(self,caps=()):
        head = (821 if self.wood else 277)+3*self.vertical
        result = [(head+int(not self.dry),self.at(81,43)), (head+2,self.at(self.end-1,43))]
        if self.pier:
            result.append((self.pier+5*self.vertical,self.at(self.support,43)))
        for tile,p in caps:
            result.append(({174:173,175:170}[tile] if self.vertical else tile,self.at(*p)))
        return result

    def deck(self):
        # The full pier replaces its own row. A half pier replaces
        # one end of the native gap, a wreck lies wholly inside it.
        kind = (237 if self.wood else 24)+int(self.vertical)
        normal,near,far = (9,16,17) if self.vertical else (0,8,7)
        frames = dict.fromkeys(range(83,self.end-1),normal)
        p = self.support
        if self.pier==283:
            del frames[p]
        elif self.pier:
            if self.pier in (284,285):
                left,right = (p-4,p) if self.pier==284 else (p,p+4)
            else:
                # A submerged support occupies two rows. Both must fit
                # between the cuts, leaving four deck rows at either head.
                left = max(86,min(p-2,self.end-9))
                right = left+4
                assert left<p and p+1<right
            for row in range(left,right+1):
                del frames[row]
            if left!=p:
                frames[left] = near
            if right!=p:
                frames[right] = far
        return {self.at(x,45):(kind,frame) for x,frame in frames.items()}

    def verify(self,name,raw,owners):
        def socket(kind,x,y,d,side,z):
            if self.vertical:
                d = (6-d)%8
            end = (kind,*self.at(x,y),d,side,z)
            assert across(end) in owners, (name,'unjoined head',end)
        for x,d,side in ((81,6,1),(self.end,2,2)):
            socket('T' if self.wood else 'H',x,45,d,0,4)
            socket('C',x,43,0,side,0)
            socket('C',x,47,4,side,0)
            step = 1 if x==self.end else -1
            if not self.wood:
                assert raw[self.at(x+step,45)][0][0]==(294 if self.vertical else 293), name
            for y in range(44,47):
                assert raw[self.at(x+step,y)][0][2]==4, (name,'wrong landing',x,y)
        deck = self.deck()
        for x in range(84,self.end-1):
            if self.pier and x in (self.support,self.support+1):
                continue
            for y in range(44,47):
                t,_,z = raw[self.at(x,y)][0]
                assert not z, (name,'raised floor',x,y)
                if not self.dry or self.at(x,45) not in deck:
                    assert 315<=t<=326, (name,'broken channel',x,y,t)


def crop(art,pad,screen=True):
    if not pad:
        return DOMAIN_SET
    coord = (lambda x,y:(x-y,x+y)) if screen else (lambda x,y:(x,y))
    xs,ys = zip(*(coord(*p) for p in art))
    a,b,c,d = min(xs)-pad,max(xs)+pad,min(ys)-pad,max(ys)+pad
    return {p for p in DOMAIN_SET for x,y in [coord(*p)] if a<=x<=b and c<=y<=d}


def sockets(ini):
    catalog = catalogue(ini)
    # Wet walls reuse the front 22 dry cliff silhouettes. The last
    # four three-way contacts have distinct native frames and ports.
    for i in range(22):
        catalog[148+i] = catalog[49+i]
    catalog[174] = [('C',0,0,6,1),('C',0,0,0,1),('S',0,1,4,1)]
    catalog[175] = [('C',0,0,6,2),('C',1,1,4,1),('S',1,0,0,1)]
    for t,transposed in ((174,173),(175,170)):
        catalog[transposed] = [(k,y,x,(6-d)%8,s) for k,x,y,d,s in catalog[t]]
    return catalog


def check_network(name,native,catalog,images,crossings,raw,mask=DOMAIN_SET):
    deck = {p:o for p,(_,o) in raw.items() if o[0]>=0}
    expected = {p:o for crossing in crossings for p,o in crossing.deck().items()}
    assert deck==expected, (name,'bridge layers',deck.items()^expected.items())
    pieces = decode(native,catalog,{p:c for p,(c,_) in raw.items()},domain=DOMAIN_SET)
    owners = {port:key for key,ends in pieces.items() for port in ends}
    for crossing in crossings:
        crossing.verify(name,raw,owners)
    components,open_ends = topology(pieces)
    retained = {image for image in images if image[0] in catalog}
    assert retained<=pieces.keys(), (name,'lost images',retained-pieces.keys())
    for key,port in open_ends:
        if key not in retained:
            continue
        _,x,y,d,_,_ = across(port)
        if name.startswith('partial-') and port[0]=='H':
            # A diagonal cut can expose the middle lane alone.
            row = {(x+i,y) if d in (0,4) else (x,y+i) for i in (-1,0,1)}
            if not row<=mask:
                continue
        boundary = mask if name.startswith('partial-') else DOMAIN_SET
        assert (x,y) not in boundary, (name,'unjoined sketch',key,port)
    networks = (STREETS[:3],STREETS[3:])
    if name.startswith('damaged-'):
        networks = (images,)
    if name.startswith('partial-lane-'):
        networks = (STREETS[1:3],)
    elif name.startswith('partial-'):
        networks = ()
    for network in networks:
        requested = set(network)&retained
        if len(requested)>1:
            assert any(requested<=part for part in components), (name,'separate road stubs',requested)
    assert not ({(k,p) for k,p in pieces if k in (304,307)}-retained), (name,'new damage')


def lengths():
    # Both extremes of the interval where a native two-row support fits.
    # Intact artwork needs 5 and 6 rows to the heads. A cut must also
    # leave two four-row stubs and room for three clear rows between.
    for far in (93,96,101,108,113):
        limits = {0:(0,0), 283:(86,far-6), 284:(90,far-6),
                  285:(86,far-9), 286:(87,far-7), 287:(87,far-7)}
        for pier,(first,last) in limits.items():
            if pier and (far-81<13 or first>last):
                continue
            for row in sorted({first,last}):
                for vertical in (False,True):
                    span = Crossing(pier,vertical,end=far,support=row)
                    name = f'length-{far}-{pier}-{row}-{int(vertical)}'
                    yield name,[span],span.images(() if vertical else CAPS),0,True


def scenarios():
    yield from lengths()
    for vertical in (False,True):
        for shift in (0,7):
            road = [(293,(60,64)), (304,(73,64)), (293,(88,64+shift))]
            if vertical:
                road = [({293:294,304:307}[tile],(y,x)) for tile,(x,y) in road]
            for pad in (0,8):
                yield f'damaged-{int(vertical)}-{shift}-{pad}',[],road,pad,True
    for pier in (284,283,0):
        x = Crossing(pier)
        for pad in (8,16):
            yield f'partial-{pier}-{pad}',[x],x.images(CAPS)+STREETS,pad,True
        yield f'partial-lane-{pier}',[x],x.images(CAPS)+STREETS,16,True
        for cut,pad,screen in [('diagonal',8,True),('row',12,False),('holes',12,False)]:
            yield f'split-{cut}-{pier}',[x],x.images(CAPS)+STREETS,pad,screen
        for tag,pad,screen in [('all',0,True),('box',12,False),('wide',18,True),
                                ('slant',8,True),('corner',6,True)]:
            yield f'editor-{pier}-{tag}',[x],x.images(CAPS)+STREETS,pad,screen
    for vertical in (False,True):
        for pier in (0,283,284,285,286,287):
            span = Crossing(pier,vertical)
            for label,caps,pad in [('bare',[],0),('left',CAPS[:1],8),('right',CAPS[1:],8),
                                   ('flanks',CAPS,8),('coast',CAPS,0)]:
                yield f'{label}-{int(vertical)}-{pier}',[span],span.images(caps),pad,True
            dry = Crossing(pier,vertical,dry=True)
            yield f'dry-{int(vertical)}-{pier}',[dry],dry.images(),0,True
        for wood in (False,True):
            span = Crossing(vertical=vertical,wood=wood)
            for pad in (6,8,10,12):
                yield f'narrow-{int(wood)}-{int(vertical)}-{pad}',[span],span.images(),pad,True
        for dry in (False,True):
            span = Crossing(vertical=vertical,wood=True,dry=dry)
            for n in ((0,) if dry else (1,2)):
                for pad in (0,8):
                    yield f'wood-{int(vertical)}-{int(dry)}-{n}-{pad}',[span],span.images(CAPS[:n]),pad,True
    for pier in (283,284):
        first,second = Crossing(pier),Crossing(285,True)
        last = Crossing(wood=True,offset=(-12,74))
        base = first.images(CAPS)
        twin = base+second.images(CAPS)
        for tag,extra in [('ramp',RAMP),('wings',[(384,(56,89)),(385,(62,90))]),
                          ('fall',FALL),('shallow',[(804,(56,107))]),('junctions',JUNCTIONS),
                          ('roads-fall',STREETS+FALL),('ramp-roads',RAMP+JUNCTIONS)]:
            yield f'mixed-{tag}-{pier}',[first],base+extra,0,True
        yield f'twin-{pier}',[first,second],twin,0,True
        yield f'triple-{pier}',[first,second,last],twin+last.images(),0,True
        yield f'two-roads-{pier}',[first,second],twin+[(313,(91,98)),(194,(113,104)),(295,(104,74))],0,True
        yield f'wood-road-{pier}',[first,last],base+last.images()+[(295,(80,92)),(194,(108,89))],0,True
    for n,pad in ((3,8),(5,7),(5,10)):
        yield f'streets-{n}-{pad}',[],STREETS[:n],pad,True


def run(args,root,case):
    name,spans,images,pad,screen = case
    native = Native(args.assets)
    catalog = sockets(args.assets/'temperatmd.ini')
    art = sketch(native,images)
    if name=='editor-284-all' and args.source:
        size,source,objects = read_map(args.source)
        assert size==(80,80) and {p:c for p,(c,_) in source.items() if c[0]}==art
        assert {(x,y) for kind,x,y,_ in objects if kind=='starting-point'}==CENTER
        assert not any(o[0]>=0 for _,o in source.values())
    selected = sketch(native,spans[0].images(CAPS)) if name.startswith('partial-') else art
    mask = crop(selected,pad,screen)
    if name.startswith('partial-lane-'):
        # Only the last shoulder of the first row is missing. Giving
        # it back must connect both offset roads, even when a T needs
        # an end piece directly against its arm on the crop boundary.
        assert (75,63) in mask and (75,64) not in mask
        mask = mask | {(75,64)}
    elif name.startswith('split-diagonal-'):
        mask = {(x,y) for x,y in mask if x-y not in (24,25)}
    elif name.startswith('split-row-'):
        mask = {(x,y) for x,y in mask if y!=57}
    elif name.startswith('split-holes-'):
        mask = mask - {(61,54),(71,84),(94,64),(108,92),(64,80)}
    raw,_ = solve(args,native,catalog,root,name,art,mask,CENTER)
    check_network(name,native,catalog,images,spans,raw,mask)
    if name.startswith('partial-') and (75,64) not in mask and pad==16:
        assert (75,63) in mask and (75,64) not in mask
        assert all(raw[75,y][0]==CLEAR for y in range(62,65)), name
    calls = 1
    if name.startswith(('editor-','triple-','partial-lane-','split-')):
        before = {p:c for p,(c,_) in raw.items() if c!=CLEAR}
        overlays = {p:o for p,(_,o) in raw.items() if o[0]>=0}
        again,_ = solve(args,native,catalog,root,name+'-repeat',before,mask,CENTER,
                        overlays=overlays,unchanged=True)
        assert again==raw, (name,'second apply')
        calls += 1
        if name in ('editor-284-all','editor-283-all'):
            for label,p in [('head',(81,43)),('support',(94,45)),('corner',(95,47)),('deck',(89,45))]:
                initial,remaining = before.copy(),overlays.copy()
                del initial[p]
                remaining.pop(p,None)
                restored,_ = solve(args,native,catalog,root,name+'-restore-'+label,initial,mask,CENTER,
                                   overlays=remaining)
                assert restored==raw, (name,'fragment',p)
                calls += 1
    return calls


def protected(args,root):
    native = Native(args.assets)
    catalog = sockets(args.assets/'temperatmd.ini')
    count = 0
    for pier in (283,284,285,286,287):
        art = sketch(native,Crossing(pier).images())
        for label,omit,locked in [('hole',{(90,45)},set()),('object',set(),{(90,45)}),
                                  ('shoulder',set(),{(90,46)})]:
            name = f'reject-{pier}-{label}'
            raw,_ = solve(args,native,catalog,root,name,art,DOMAIN_SET-omit,CENTER,locked,unchanged=True)
            assert not any(o[0]>=0 for _,o in raw.values()), name
            count += 1
        for p in [(94,45),(95,47)]:
            name = f'fragment-{pier}-{p[0]}'
            partial = art.copy()
            del partial[p]
            raw,_ = solve(args,native,catalog,root,name,partial,DOMAIN_SET,CENTER)
            assert raw[p][0]==art[p], (name,p)
            check_network(name,native,catalog,Crossing(pier).images(),[Crossing(pier)],raw)
            count += 1
    for name,images in [('axis',[(278,(81,43)),(279,(107,43)),(289,(92,45))]),
                        ('short',[(278,(81,43)),(279,(92,43)),(284,(87,43))])]:
        raw,_ = solve(args,native,catalog,root,'reject-'+name,images,DOMAIN_SET,CENTER,unchanged=True)
        assert not any(o[0]>=0 for _,o in raw.values()), name
        count += 1
    return count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for option in ('cli','assets','source','out'):
        parser.add_argument('--'+option,type=Path,required=option in ('cli','assets'))
    parser.add_argument('--jobs',type=int,default=3)
    parser.add_argument('--case',action='append')
    args = parser.parse_args()
    cases = {c[0]:c for c in scenarios()}
    names = args.case or [*cases,'protected']
    with tempfile.TemporaryDirectory() as tmp:
        root = args.out or Path(tmp)
        with ThreadPoolExecutor(args.jobs) as pool:
            def check(name):
                return protected(args,root) if name=='protected' else run(args,root,cases[name])
            calls = sum(pool.map(check,names))
    print(f'PASS {calls} temperate selection applications. Verified native art, roads, banks and deck frames.')


if __name__=='__main__':
    main()
