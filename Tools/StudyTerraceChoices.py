"""Small design-space study. Only the graph is solved. The drawings use continuous
contours, never source cells or candidate terrain for NewGenerator.
"""
import argparse
import csv
import itertools
import math
from pathlib import Path
from random import Random

from PIL import Image, ImageDraw, ImageFont

N = 8
scale = 2
ink, paper = '#10293a', '#f3f0e7'
low, mid, high, cliff = '#a9c998', '#e5d7a8', '#d59d66', '#754d3f'
white, gem, ore = '#fffcec', '#af2454', '#fbd749'


def components(n, edges):
    region = list(range(n))
    for a,b in edges:
        x,y = region[a],region[b]
        region = [x if z==y else z for z in region]
    return sorted((tuple(i for i,x in enumerate(region) if x==v) for v in set(region)))


def solve(n, order):
    """M[i] is each home's shoulder. Central floor has index n.
    Link across a seam, enter the floor, or both. Every selected feature
    repeats under the requested rotation. Classify by deleting the floor.
    """
    assert n % order == 0
    stride = n // order
    results = []
    for flags in itertools.product((0,1), repeat=2*stride):
        links = flags[:stride]*order
        gates = flags[stride:]*order
        lateral = [(i,(i+1)%n) for i,on in enumerate(links) if on]
        inward = [(i,n) for i,on in enumerate(gates) if on]
        if len(components(n+1, lateral+inward))>1:
            continue
        blocks = components(n,lateral)
        results.append((blocks, links, gates))
    return results


def points(path):
    return [(round(x*scale),round(y*scale)) for x,y in path]


def stroke(d,path,fill,width):
    d.line(points(path),fill,width=round(width*scale),joint='curve')


def label(d,pt,s,size,fill=ink,anchor='lm',bold=False):
    font = ImageFont.truetype('msyhbd.ttc' if bold else 'msyh.ttc', round(size*scale))
    d.text(points([pt])[0],s,fill,font,anchor=anchor)


def dot(d,pt,r,fill):
    x,y=pt
    d.ellipse(points([(x-r,y-r),(x+r,y+r)]),fill)


def draw(d,origin,n,plan,seed):
    blocks, links, gates = plan
    x,y=origin
    rnd=Random(seed)
    waves=[(f,rnd.uniform(0,6.28),a) for f,a in [(3,5),(5,4),(9,4),(17,2),(29,1.7),(51,1.2)]]

    def loc(t,r,detail=False):
        ang=(t-.5)*math.tau/n-math.pi/2
        # A common deformation along the section keeps close banks apart.
        w=sum(a*math.sin(f*ang+p) for f,p,a in waves)
        if detail:
            r+=2.4*math.sin(ang*41+r*.13)+1.7*math.sin(ang*69+r*.18)
        r*=1+w/235
        ang+=.17*math.sin(.018*r)+.024*math.sin(3*ang+r*.015)
        return (x+r*math.cos(ang),y+r*math.sin(ang))

    def contour(a,b,r1,r2,fill,end):
        count=round(84*(b-a))
        def arc(u,outer):
            t=a+(b-a)*u
            scallop=(1-math.cos(2*math.pi*t))/2
            z=math.sin(math.pi*u)
            tip=0 if end else pow(max(0,1-z),10*(b-a))
            r=(r2+8*scallop-19*tip) if outer else (r1+9*scallop+16*tip)
            return loc(t,r,True)
        inner=[arc(i/count,False) for i in range(count+1)]
        outer=[arc(i/count,True) for i in range(count,-1,-1)]
        if end:
            d.polygon(points(outer),fill)
            d.polygon(points(inner),low)
            for line in [inner,outer]:
                stroke(d,line,cliff,3)
        else:
            poly=inner+outer
            d.polygon(points(poly),fill)
            stroke(d,poly+[poly[0]],cliff,3)

    breaks=[i for i,k in enumerate(links) if not k]
    if not breaks:
        contour(0,n,58,202,mid,True)
    else:
        for i,j in zip(breaks,breaks[1:]+[breaks[0]+n]):
            contour(i+.55,j+.45,58,202,mid,False)

    def mineral(pt,kind):
        xx,yy=pt
        for _ in range(15):
            a=rnd.uniform(0,math.tau)
            r=rnd.uniform(1,10)
            u,v=xx+r*math.cos(a),yy+r*math.sin(a)*.72
            d.polygon(points([(u-3,v),(u,v-3),(u+3,v),(u,v+3)]),kind)

    def ramp(t,r):
        line=[loc(t,r+delta) for delta in range(-11,14)]
        stroke(d,line,cliff,12)
        stroke(d,line,white,8)

    for i in range(n):
        contour(i-.34,i+.34,110,176,high,False)
        ramp(i-.12,111)
        if gates[i]:
            ramp(i,58)
        mineral(loc(i+.21,146),ore)
        mineral(loc(i-.17,190),ore)
        p=loc(i,146)
        dot(d,p,13,white)
        dot(d,p,11,ink)
        label(d,p,str(i+1),13,white,'mm',True)
    for i in range(0,n,2):
        mineral(loc(i+.35,22),gem)


def main():
    cli=argparse.ArgumentParser()
    cli.add_argument('--out', type=Path,required=True)
    cli.add_argument('--seed', type=int,default=23)
    args=cli.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    order=4
    results=solve(N,order)
    with (args.out/'plans.tsv').open('w',encoding='utf-8',newline='') as f:
        wr=csv.writer(f,delimiter='\t',lineterminator='\n')
        wr.writerow(['links_after_seat','inward_ramps','without_floor'])
        for parts,links,gates in results:
            wr.writerow([''.join(map(str,links)),''.join(map(str,gates)),
                         ' / '.join('+'.join(str(i+1) for i in k) for k in parts)])
    image=Image.new('RGB',(scale*1536,scale*674),paper)
    d=ImageDraw.Draw(image)
    label(d,(30,35),'只改变崖间低地伸多远',26,bold=True)
    label(d,(1506,35),'同一组出生台地、坡口和矿位    /    四向轮转    /    规划示意',18,anchor='rm')
    for j,k in enumerate([8,4,1]):
        # Match the requested number of groups, all inward entrances fixed.
        pool=[p for p in results if len(p[0])==k and all(p[2])]
        p=max(pool,key=lambda row:row[1])
        x=20+506*j
        d.rectangle(points([(x,74),(x+484,558)]),low)
        draw(d,(x+242,316),N,p,args.seed)
        groups='、'.join('+'.join(map(str,(a+1 for a in part))) for part in p[0])
        label(d,(x+242,585),f'去掉谷底后剩 {k} 组',19,anchor='mm',bold=True)
        label(d,(x+242,613),groups,16,anchor='mm')
    for j,(fill,s) in enumerate([(low,'谷底 0'),(mid,'中层 4'),(high,'家台 8'),(cliff,'崖边'),(white,'坡口'),(ore,'普通矿'),(gem,'宝石')]):
        x=65+j*209
        d.rectangle(points([(x,639),(x+19,658)]),fill,ink)
        label(d,(x+29,648),s,16)
    image.resize((1536,674),Image.Resampling.LANCZOS).save(args.out/'seams.png')


if __name__=='__main__':
    main()
