"""Open longitudinal profiles, a companion to StudyTerraceChoices.
The unit is a drawing coordinate. Straight cross-links are structural requests.
"""
import argparse
import csv
import math
import itertools
from pathlib import Path
from random import Random

from StudyTerraceChoices import (scale,ink,paper,low,mid,high,cliff,white,gem,ore,
                                 Image,ImageDraw,points,stroke,label,dot)

W,H=730,450
homes=(112,365,618)
water='#296e94'
bridge='#e35b2c'


def course(x):
    return H/2+29*math.sin(x*.0105-1)+7*math.sin(.022*x)


def levels(x,side,wet):
    # Boundaries of a single section, ordered from the common axis outward.
    ripple=lambda t: 3*math.sin(.083*x+t)+2*math.sin(.19*x+t)+1.2*math.sin(.61*x+t)
    wave=math.sin(x*.024+.22*side)
    shore=0 if not wet else 6+38*(x/W)**1.8+4*(1+wave)+ripple(side)
    floor=shore+39+17*wave+6*math.cos(.055*x)+ripple(side+2)
    crown=floor+54+12*math.sin(.035*x+2*side)+ripple(side+4)
    return [course(x)+side*r for r in (shore,floor,crown)]


def candidates(wet,count):
    # Project onto each middle shoulder, excluding the outer seats' own ramps.
    xs=[x for x in range(34,W-34) if all(abs(x-h)>38 for h in homes)]
    def span(x):
        return levels(x,1,wet)[1]-levels(x,-1,wet)[1]
    def quality(links):
        approach=max(min(abs(h-x) for x in links) for h in homes)
        return approach+sum(span(x) for x in links)/count
    return min(itertools.combinations(xs,count),key=quality)


def paint(d,origin,wet,links,seed):
    u,v=origin
    rng=Random(seed)
    def at(x,h):
        return (x+u,v+h)
    d.rectangle(points([at(0,0),at(W,H)]),low)
    for side in (-1,1):
        limit=H if side>0 else 0
        for j,c in [(1,mid),(2,high)]:
            line=[at(x,levels(x,side,wet)[j]) for x in range(W+1)]
            d.polygon(points(line+[at(W,limit),at(0,limit)]),c)
            stroke(d,line,cliff,3)
    if wet:
        banks=[[at(x,levels(x,sign,wet)[0]) for x in range(W+1)] for sign in (-1,1)]
        d.polygon(points(banks[0]+banks[1][::-1]),water)
    def mineral(x,y,c):
        for _ in range(32):
            xx=x+rng.uniform(-14,14)
            yy=y+rng.uniform(-6,6)+3*math.sin(xx*.3)
            d.polygon(points([at(xx-3,yy),at(xx,yy+3),at(xx+3,yy),at(xx,yy-3)]),c)
    for s in (-1,1):
        for i,h in enumerate(homes):
            _,b,c=levels(h,s,wet)
            centre=(c+(H if s>0 else 0))*.5
            p=at(h,centre)
            dot(d,p,14,white)
            dot(d,p,12,ink)
            label(d,p,str(1+i+(3 if s>0 else 0)),14,white,'mm',True)
            mineral(h-43,(levels(h-43,s,wet)[2]+(H if s>0 else 0))*.5,ore)
            for x,j in [(h+16,2),(h-22,1)]:
                y=levels(x,s,wet)[j]
                line=[at(x,y-12),at(x,y+12)]
                stroke(d,line,cliff,13)
                stroke(d,line,white,9)
    for x in links:
        # Corresponding deposits stay on the same side of the crossing.
        def room(t,s):
            sections=[levels(a,s,wet) for a in range(t-18,t+19)]
            return max(s*r[1] for r in sections),min(s*r[2] for r in sections)
        def margin(t):
            return min(end-start for start,end in (room(t,-1),room(t,1)))
        slots=[t for t in range(19,W-19) if 26<=abs(t-x)<=70 and
               all(abs(t-h-dx)>25 for h in homes for dx in (16,-22))]
        t=max(slots,key=lambda a:margin(a)-abs(a-x)*.25)
        assert margin(t)>23
        for s in (-1,1):
            start,end=room(t,s)
            mineral(t,s*(start+end)*.5,gem)
        line=[at(x,levels(x,s,wet)[1]+s*7) for s in (-1,1)]
        stroke(d,line,ink,13)
        stroke(d,line,bridge,9)


def main():
    cli=argparse.ArgumentParser()
    cli.add_argument('--out',type=Path,required=True)
    args=cli.parse_args()
    args.out.mkdir(exist_ok=True,parents=True)
    im=Image.new('RGB',(scale*1536,scale*636),paper)
    d=ImageDraw.Draw(im)
    label(d,(28,34),'沿一条长谷组织两岸',26,bold=True)
    label(d,(1508,34),'同一纵向骨架   /   同一组出生站位   /   橙色为上层直跨意向',18,anchor='rm')
    with (args.out/'profiles.tsv').open('w',encoding='utf-8',newline='') as f:
        out=csv.writer(f,delimiter='\t',lineterminator='\n')
        out.writerow(['wet','x','upper8','upper4','upper0','lower0','lower4','lower8','span'])
        for j,(wet,count) in enumerate([(False,1),(True,2)]):
            links=candidates(wet,count)
            for x in range(W+1):
                profile=levels(x,-1,wet)[::-1]+levels(x,1,wet)
                assert min(profile)>0 and max(profile)<H and profile==sorted(profile)
                out.writerow([int(wet),x,*[round(y,1) for y in profile],int(x in links)])
            u=26+754*j
            paint(d,(u,74),wet,links,35)
            text=('两侧下谷，跨越处保留上层联系','河面渐宽，桥把不同段的中层台地相接')[j]
            label(d,(u+365,554),text,19,anchor='mm',bold=True)
    for j,(fill,s) in enumerate([(low,'谷底 0'),(mid,'中层 4'),(high,'家台 8'),(water,'水面'),(white,'坡口'),(ore,'普通矿'),(gem,'宝石')]):
        x=65+j*209
        d.rectangle(points([(x,589),(x+19,608)]),fill,ink)
        label(d,(x+29,598),s,16)
    im.resize((1536,636),Image.Resampling.LANCZOS).save(args.out/'valleys.png')


if __name__ == '__main__':
    main()
