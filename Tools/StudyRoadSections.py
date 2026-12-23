"""Read projected longitudinal sections on the three monotone routes of map 56."""
import argparse
from collections import defaultdict
import csv
from pathlib import Path

import numpy as np
from scipy.ndimage import label as groups

from StudyGateChoices import maps, read_scene
from StudyTerraceChoices import (scale, Image, ImageDraw, paper, ink, mid, low, high,
                                 label, stroke, points, dot, white, gem, ore)


def read(src, lookup, count):
    s = read_scene(src, count, lookup)
    _,_,x,y,_,_,z,fam,*_ = maps.read_cells(maps.read_sections(src),lookup)
    road = s.inside & np.isin(fam, [20,36,47])
    img = np.zeros((512,512), int)
    img[x[road],y[road]] = 1
    ids,n = groups(img)
    img[x[road],y[road]] = fam[road]==47
    segments,m = groups(img)
    assert np.all(np.bincount(segments.ravel())[1:]==12)
    cells = defaultdict(list)
    for i in np.flatnonzero(road):
        cells[ids[x[i],y[i]]].append(i)
    heights = dict(zip(zip(x,y),z))
    follow, heads = {}, set(cells)
    for run in s.runs:
        if run['status']!='continuous' or run['kind']!='paved-high':
            continue
        dx,dy = (2,0) if run['axis']=='x' else (0,2)
        a,b = (run['x1'],run['y1']), (run['x2'],run['y2'])
        p,q = (a[0]-dx,a[1]-dy),(b[0]+dx,b[1]+dy)
        i,j = ids[p],ids[q]
        assert i and j and i!=j and i not in follow and j in heads
        assert heights[p]==heights[q] and sum(a)<sum(b)
        follow[i] = j,a,b,heights[p]
        heads.remove(j)
    assert (n,m,len(follow),len(heads))==(13,24,10,3)
    routes, visited = [],set()
    for i in sorted(heads,key=lambda k:np.mean(x[cells[k]]-y[cells[k]])):
        roadparts, bars, steps = [],[],[]
        while True:
            assert i not in visited
            visited.add(i)
            part=sorted(cells[i],key=lambda t:(x[t]+y[t],x[t]-y[t]))
            roadparts+=part
            for t in part:
                if fam[t]==20 and (not steps or steps[-1]!=z[t]):
                    steps.append(int(z[t]))
            if i not in follow:
                break
            i,a,b,h=follow[i]
            bars.append((a,b,h))
        ramps=set(segments[x[roadparts],y[roadparts]])-{0}
        assert len(ramps)==len(steps)-1==8 and all(abs(a-b)==4 for a,b in zip(steps,steps[1:]))
        routes.append((roadparts,bars,steps))
    assert len(visited)==n
    return s,x,y,z,fam,routes


def draw(data,out):
    s,x,y,z,fam,routes=data
    im=Image.new('RGB',(scale*1480,scale*656),paper)
    d=ImageDraw.Draw(im)
    label(d,(28,36),'上上下下    /    三条路实际跨过了什么',25,bold=True)
    label(d,(1450,36),'原图 56    ·    10 座高架    ·    24 处公路坡',18,anchor='rm')
    u,v=x-y,x+y
    u0,u1=u[s.inside].min(),u[s.inside].max()
    v0,v1=v[s.inside].min(),v[s.inside].max()
    k=534/max(u1-u0,v1-v0)
    def pos(a,b):
        return (34+(a-b-u0)*k,81+(a+b-v0)*k)
    for t in np.flatnonzero(s.inside):
        a,b=pos(x[t],y[t])
        c=[low,mid,high][min(2,z[t]//4)]
        if s.mask['cliff'][t]:
            c='#8b6249'
        if s.mask['gems'][t]:
            c=gem
        if s.mask['ore'][t]:
            c=ore
        d.polygon(points([(a-k,b),(a,b-k),(a+k,b),(a,b+k)]),c)
    for player,p in enumerate(s.p,1):
        pt=pos(*p)
        dot(d,pt,11,ink)
        label(d,pt,str(player),13,white,'mm',True)
    colors=['#0a5d6c','#473978','#832f36']
    with (out/'roads.tsv').open('w',encoding='utf-8',newline='') as f:
        wr=csv.writer(f,delimiter='\t',lineterminator='\n')
        wr.writerow(['road','flat_levels','deck_start','deck_end','deck_height'])
        for j,(road,bars,steps) in enumerate(routes):
            left,base=670,201+176*j
            c=colors[j]
            def chart(station,h):
                return (left+753*(station-v0)/(v1-v0),base-h*8)
            seq=' → '.join(map(str,steps))
            label(d,(605,base-101),'ABC'[j]+'    '+seq,19,c,bold=True)
            label(d,(1436,base-101),f'{len(bars)} 座桥',17,ink,'rm')
            for h in [0,4,8]:
                stroke(d,[chart(v0,h),chart(v1,h)],'#c2c2b7',1)
                label(d,(638,base-8*h),str(h),13,anchor='rm')
            for t in road:
                dot(d,pos(x[t],y[t]),1.7,c)
                dot(d,chart(v[t],z[t]),2.8,c)
            for a,b,h in bars:
                stroke(d,[pos(*a),pos(*b)],'#fb5920',5)
                stroke(d,[chart(sum(a)-2,h),chart(sum(b)+2,h)],'#fb5920',6)
                wr.writerow(['ABC'[j],seq,','.join(map(str,a)),','.join(map(str,b)),h])
            pt=pos(x[road[0]],y[road[0]])
            dot(d,pt,11,c)
            label(d,pt,'ABC'[j],14,white,'mm',True)
    label(d,(605,602),'横轴为从上往下的投影位置 x + y，纵轴为原格标高。橙线为连续桥。',16)
    label(d,(605,629),'左侧按原格平面显示台地、矿与公路，省略高度投影和物件。',15)
    im.resize((1480,656),Image.Resampling.LANCZOS).save(out/'roads.png')


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--root',type=Path,required=True)
    cli.add_argument('--tiles',type=Path,required=True)
    cli.add_argument('--out',type=Path,required=True)
    args=cli.parse_args()
    args.out.mkdir(exist_ok=True,parents=True)
    row=next(r for r in maps.read_table(maps.STUDY/'samples.tsv') if r['id']=='56')
    draw(read(args.root/row['file'],maps.catalog(maps.ROOT/'相关INI'/'temperatmd.ini',args.tiles),
              int(row['players'])),args.out)
