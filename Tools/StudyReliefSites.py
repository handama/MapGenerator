"""Location of actual mineral overlays by ground level and distance to the origin.
Distance is descriptive, not an assignment to a player or a timing model.
"""
import argparse
import csv
from pathlib import Path

import numpy as np
from StudyGateChoices import maps, read_scene
from StudyTerraceChoices import (Image, ImageDraw, label, stroke, dot, points,
                                 scale, paper, ink, low, mid, high, cliff, ore, gem, white)


def study(s, src, row, d, offset, writer):
    x,y=s.xy.T
    u,v=x-y,x+y
    left,top=offset
    tag=row['id']+'  '+row['title']
    label(d,(left,top),tag,21,bold=True)
    mask=s.inside
    span=max(np.ptp(u[mask]),np.ptp(v[mask]))
    k=427/(span+2)
    center=(u[mask].min()+u[mask].max())/2,(v[mask].min()+v[mask].max())/2
    def pt(a,b):
        return left+217+k*(a-b-center[0]), top+253+k*(a+b-center[1])
    def marker(i):
        return pt(x[i],y[i])
    overlays=np.frombuffer(maps.overlays(maps.read_sections(src),'OverlayPack'),np.uint8).reshape(512,512)[y,x]
    z=s.z
    minerals=[(mask & (overlays>=lo)&(overlays<=hi),name,c)
              for lo,hi,name,c in [(102,121,'ore',ore),(27,38,'gems',gem)]]
    color=[low,mid,high,'#b37151','#854944']
    for i in np.flatnonzero(mask):
        a,b=marker(i)
        c=color[min(4,z[i]//4)]
        if s.mask['cliff'][i]:
            c=cliff
        elif s.mask['water'][i]:
            c='#316c93'
        elif s.mask['ramp'][i]:
            c=white
        d.polygon(points([(a-k,b),(a,b-k),(a+k,b),(a,b+k)]),c)
    for filt,kind,c in minerals:
        for i in np.flatnonzero(filt):
            a,b=marker(i)
            d.polygon(points([(a-k,b),(a,b-k),(a+k,b),(a,b+k)]),c)
            writer.writerow([row['id'],row['title'],kind,x[i],y[i],z[i],
                             round(np.linalg.norm(s.xy[i]-s.c),2),int(s.covered[i])])
    for i,(a,b) in enumerate(s.p):
        pos=pt(a,b)
        dot(d,pos,10,ink)
        label(d,pos,str(i+1),12,white,'mm',True)
    levels=sorted(set(z[mask & (minerals[0][0] | minerals[1][0])]))
    label(d,(left+450,top+56),'标高',15,bold=True)
    for n,h in enumerate(levels):
        label(d,(left+453,top+88+n*24),str(h),14)
    for j,(filt,name,c) in enumerate(minerals):
        a=left+496+j*85
        b=top+56
        label(d,(a,b),'普通矿' if j==0 else '宝石',15)
        for n,h in enumerate(levels):
            size=np.count_nonzero(filt & (z==h))
            if not size:
                continue
            yy=b+32+n*24
            stroke(d,[(a,yy),(a+44*size/filt.sum(),yy)],c,11)
            label(d,(a+72,yy),str(size),13,anchor='rm')


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--root',type=Path,required=True)
    cli.add_argument('--tiles',type=Path,required=True)
    cli.add_argument('--out',type=Path,required=True)
    args=cli.parse_args()
    args.out.mkdir(exist_ok=True,parents=True)
    lookup=maps.catalog(maps.ROOT/'相关INI'/'temperatmd.ini',args.tiles)
    rows=maps.read_table(maps.STUDY/'samples.tsv')
    im=Image.new('RGB',(scale*1370,scale*1090),paper)
    d=ImageDraw.Draw(im)
    label(d,(25,33),'同在中部的矿，落在不同层次',25,bold=True)
    label(d,(1340,33),'原生格平面   /   颜色由绿至棕逐层升高   /   条长为各矿种内部占比',16,anchor='rm')
    with (args.out/'sites.tsv').open('w',encoding='utf-8',newline='') as f:
        writer=csv.writer(f,delimiter='\t',lineterminator='\n')
        writer.writerow('id title kind x y level radius covered'.split())
        for j,key in enumerate(['42','46','39','60']):
            row=next(r for r in rows if r['id']==key)
            src=args.root/row['file']
            study(read_scene(src,int(row['players']),lookup),src,row,d,
                  (27+680*(j%2),85+495*(j//2)),writer)
    im.resize((1370,1090),Image.Resampling.LANCZOS).save(args.out/'sites.png')
