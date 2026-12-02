"""Measure hand-map smoothness again after censoring parallels over six cells.

Each rejected interval is an entire native collinear run, including across
the seam of a ring. Its removal only censors intersecting windows. Windows
retain the same positions, smooth contour and denominators as the macro study.
"""
from collections import Counter, defaultdict
from pathlib import Path
import argparse
import json
import math
import numpy as np

from ContourFits import Contour, arc_fit, line_fit
from CorpusLandforms import raw_stations, normalized_path


def long_intervals(curve):
    dz = np.diff(curve.ports)
    xy = np.rint(np.c_[dz.real,dz.imag]*2).astype(int)
    dirs = xy//np.gcd(np.abs(xy[:,0]), np.abs(xy[:,1]))[:,None]
    changes=np.flatnonzero(np.any(dirs[1:]!=dirs[:-1],axis=1))+1
    cuts=np.r_[0,changes,len(dirs)]
    a,b=curve.port_stations[cuts[:-1]],curve.port_stations[cuts[1:]]
    bad=b-a>6+1e-8
    if curve.closed and len(a)>1 and np.all(dirs[-1]==dirs[0]):
        bad[0]=bad[-1]=b[0]-a[0]+b[-1]-a[-1]>6+1e-8
    return [(x,y) for x,y in zip(a[bad],b[bad])]


def measure(points, closed, stats):
    c=Contour(points,closed)
    if c.length<10-1e-8:
        return
    intervals=long_intervals(c)
    for span in (10,20,30):
        if c.length+1e-8<span:
            break
        if closed:
            starts=np.linspace(0,c.length,math.ceil(c.length/5),endpoint=False)
        else:
            end=max(0.,c.length-span)
            starts=np.linspace(0,end,math.ceil(end/5)+1)
        first,end=raw_stations(c,starts,span)
        clean=np.ones(len(starts),dtype=bool)
        for a,b in intervals:
            clean &= ~((first<b-1e-8)&(end>a+1e-8))
            if closed:
                period=c.port_stations[-1]
                clean &= ~((first<b+period-1e-8)&(end>a+period+1e-8))
        points=c.at(starts[:,None]+np.arange(span+1))
        line=line_fit(points)[0]>=80
        arc=arc_fit(points)[0]>=80
        for name,mask in (("all",np.ones(len(line),dtype=bool)),("under_cap",clean)):
            key=str(span)+"/"+name+"/"
            stats[key+"windows"]+=int(mask.sum())
            stats[key+"line80"]+=int(np.sum(mask&line))
            stats[key+"arc80"]+=int(np.sum(mask&arc))


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("root",type=Path)
    root=ap.parse_args().root
    read=lambda p:json.loads(p.read_bytes())
    maps={normalized_path(r['path']):r for r in read(root/'manifest.json')['maps'] if r['unique']}
    groups=defaultdict(Counter)
    for src in read(root/'paths/index.json'):
        m=maps.get(normalized_path(src['path']))
        if m is None or src['group']!='hand':
            continue
        stats=Counter()
        for chain in read(root/'paths'/src['file'])['chains']:
            if chain['kind']=='shore':
                measure(chain['points'],chain['closed'],stats)
        for name,w in (("weighted",m['weight']),(m['theater'],m['weight']),("raw",1)):
            for k,n in stats.items():
                groups[name][k]+=w*n
    prior=read(root/'landforms.json')['cohorts']
    for name,t in groups.items():
        for span in (10,20,30):
            for field in ("windows","line80","arc80"):
                if t[f"{span}/all/{field}"]!=prior[name]['totals'][f"macro/shore/{span}/{field}"]:
                    raise ValueError(f"Different macro support: {name} {span} {field}")
    dest=root/'generator-comparison/shore-limit-sensitivity.json'
    dest.write_text(json.dumps(groups,indent=1),encoding='utf8')
    print(groups['weighted'])


if __name__=='__main__':
    main()
