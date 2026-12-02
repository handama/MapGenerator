"""Compare island placement and native-supported raised ground on exported temperate maps.

All distances are map-grid Euclidean cells. This is an observational comparison;
the reference distribution is never fed back to terrain generation.
"""
import argparse
from collections import defaultdict
import gzip
import json
from functools import lru_cache
from pathlib import Path
import struct

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy import ndimage
from scipy.spatial import cKDTree, distance

from CorpusLandforms import ASSETS, QA, build_tilesets, load_grid, read_ini


def read(path):
    return json.loads(path.read_bytes())


@lru_cache(maxsize=1)
def crest_frames(assets):
    """Actual +4 TMP subframes, registered to the anchor of a verified native cliff."""
    cfg = read_ini(assets/"ini/temperatmd.ini")
    result = {}
    for item in build_tilesets(cfg):
        name = cfg.get(f"TileSet{item['section']:04d}", "FileName", fallback="").lower()
        if name not in ("cliff", "wcliff"):
            continue
        for i in range(item["count"]):
            f = assets/"temperate"/f"{name}{i+1:02d}.tem"
            if not f.exists():
                continue
            b = f.read_bytes()
            w,h = struct.unpack_from("<ii", b)
            result[item["base"]+i] = [(j%w,j//w) for j in range(w*h)
                if (p:=struct.unpack_from("<I",b,16+4*j)[0]) and b[p+40]==4]
    return result


def features(labels, areas, minimum, permitted=None):
    """One object per 4-connected component. Keep its outline for physical gap and likeness estimates."""
    bounds = ndimage.find_objects(labels)
    result = []
    for n,s in enumerate(bounds, 1):
        if s is None or areas[n]<minimum or (permitted is not None and n not in permitted):
            continue
        mask = labels[s]==n
        loc = np.argwhere(mask)
        center = loc.mean(axis=0)
        eigen,axes = np.linalg.eigh(np.cov((loc-center).T))
        axis = axes[:,1]
        relative = (loc-center) @ axes
        scale = max(np.abs(relative).max(), .5)
        # Align centroids and major axes, normalizing only overall scale.
        # Sampling the source mask on the normalized grid avoids holes in small objects.
        ij = np.indices((49,49)).reshape(2,-1).T-24
        source = np.rint((ij*(scale/23)) @ axes.T+center).astype(int)
        valid = np.all((source>=0)&(source<np.array(mask.shape)),axis=1)
        stamp = np.zeros(49*49,bool)
        stamp[valid]=mask[tuple(source[valid].T)]
        boundary=np.argwhere(mask&~ndimage.binary_erosion(mask))+[s[0].start,s[1].start]
        xy=center+[s[0].start,s[1].start]
        result.append(dict(area=int(areas[n]),center=[float(xy[1]),float(xy[0])],
            angle=float(np.degrees(np.arctan2(axis[0],axis[1]))%180),
            elongation=float(np.sqrt(eigen[1]/max(eigen[0],1.e-6))),border=boundary,
            stamp=stamp.reshape(49,49),degree=0))
    return result


def axis_difference(a,b):
    return abs((a-b+90)%180-90)


def cv(values):
    return float(np.std(values)/np.mean(values)) if len(values)>1 and np.mean(values)>0 else None


def likeness(a,b):
    # Allow mirror and reversal after major-axis registration.
    return max(np.count_nonzero(a&f)/np.count_nonzero(a|f) for f in (b,b[::-1],b[:,::-1],b[::-1,::-1]))


def summarize(objects, wet=None):
    objects.sort(key=lambda q:-q["area"])
    areas=[q["area"] for q in objects]
    record=dict(n=len(objects),area_cv=cv(areas),area_sum=sum(areas),largest_share=(max(areas)/sum(areas) if areas else None))
    centers=np.array([q["center"] for q in objects])
    if len(areas)>=2:
        matrix=distance.cdist(centers,centers)
        np.fill_diagonal(matrix,np.inf)
        nearest=matrix.min(axis=1)
        record.update(nearest_center_median=float(np.median(nearest)),nearest_center_cv=cv(nearest))
    if len(areas)>=4:
        radii=centers-centers.mean(axis=0)
        angles=np.sort(np.arctan2(radii[:,1],radii[:,0]))
        record.update(radial_cv=cv(np.linalg.norm(radii,axis=1)),
                      angular_gap_cv=cv(np.diff(np.r_[angles,angles[0]+2*np.pi])))
    # Banks in a common water component are counted if their shortest
    # center-to-center line across the two observed shores lies in water.
    nearest_channels={}
    likes=[]
    angles=[]
    for i,a in enumerate(objects):
        tree=cKDTree(a["border"]) if wet is not None else None
        for j in range(i+1,len(objects)):
            b=objects[j]
            likes.append(likeness(a["stamp"],b["stamp"]))
            if min(a["elongation"],b["elongation"])>=1.4:
                angles.append(axis_difference(a["angle"],b["angle"]))
            if tree is None:
                continue
            dist,index=tree.query(b["border"])
            k=int(dist.argmin()); p=b["border"][k]; q=a["border"][index[k]]
            samples=np.rint(np.linspace(p,q,1+int(np.ceil(dist[k]*2)))).astype(int)
            inside=samples[(samples!=p).any(axis=1)&(samples!=q).any(axis=1)]
            if len(inside) and np.all(wet[tuple(inside.T)]==1):
                gap=float(max(0,dist[k]-1))
                for obj in (i,j):
                    nearest_channels[obj]=min(nearest_channels.get(obj,float("inf")),gap)
    if likes:
        record.update(pair_shape_iou=float(np.median(likes)),max_shape_iou=float(max(likes)),shape_pairs=len(likes))
    if angles:
        record.update(pair_axis_difference=float(np.median(angles)),axis_pairs=len(angles))
    if nearest_channels:
        widths=list(nearest_channels.values())
        record.update(channel_median=float(np.median(widths)),channel_cv=cv(widths),channel_objects=len(widths))
    record["objects"]=[{k:v for k,v in p.items() if k in ("center","area","angle","elongation","grade")} for p in objects]
    return record


def analyse(state, document, assets, need_image=False):
    wet,z=load_grid(state,"temperate",assets)
    h,w=document["height"],document["width"]
    yy,xx=np.indices(wet.shape)
    domain=(xx+yy>w)&(xx+yy<=w+2*h)&(np.abs(xx-yy)<w)
    # Base game omitted clear records denote dry level-zero terrain.
    missing=(z==-100)&domain
    z[missing]=0;wet[missing]=0
    known=(wet>=0)&domain
    minimum=max(36,int(np.ceil(np.count_nonzero(known)*.0015)))
    labels,_=ndimage.label((wet==0)&domain)
    islands=features(labels,np.bincount(labels.ravel()),minimum)
    tops=defaultdict(set)
    frames=crest_frames(assets)
    for chain in document["chains"]:
        if chain["kind"]!="cliff":
            continue
        for p in chain["pieces"]:
            if p["kind"] not in ("cliff","water_cliff"):
                continue
            grade=p["z"]+4
            for dx,dy in frames.get(p["tile"],[]):
                x,y=p["x"]+dx,p["y"]+dy
                if 0<=y<wet.shape[0] and 0<=x<wet.shape[1] and z[y,x]==grade:
                    tops[grade].add((y,x))
    plateaus={}; high=np.zeros(wet.shape,dtype=np.int16)
    for grade,points in sorted(tops.items()):
        labels,_=ndimage.label((wet==0)&domain&(z>=grade))
        ids={int(labels[y,x]) for y,x in points}-{0}
        found=features(labels,np.bincount(labels.ravel()),minimum,ids)
        for item in found:
            item["grade"]=grade
        if need_image:
            sizes=np.bincount(labels.ravel())
            valid=[i for i in ids if sizes[i]>=minimum]
            high[np.isin(labels,valid)]=grade
        plateaus[grade]=found
    # Never count a nested higher floor as a separate neighbor of its base.
    # The horizon with the greatest native crest support represents the map.
    main_grade=max(tops,key=lambda g:(len(tops[g]),-g),default=None)
    result=dict(width=w,height=h,known_cells=int(known.sum()),missing_clear=int(missing.sum()),
        coverage=float(known.sum()/domain.sum()),wet_share=float(np.count_nonzero(wet==1)/known.sum()),
        minimum_area=minimum,land=summarize(islands,wet),plateau=summarize(plateaus.get(main_grade,[])),
        main_grade=main_grade,grade_counts={g:len(v) for g,v in plateaus.items()})
    return (result,(wet,z,domain,high)) if need_image else result


def sources(root,qa):
    corpus=qa/"paths"
    manifest={r["path"].casefold():r for r in read(qa/"manifest.json")["maps"] if r["theater"]=="temperate" and r["unique"]}
    for r in read(corpus/"index.json"):
        m=manifest.get(r["path"].casefold())
        if m is not None:
            yield dict(group="hand",name=Path(m["path"]).stem,map=m["path"],weight=m["weight"],author=m["author"]),corpus/r["file"]
    for version in ("r10","profile-source"):
        rows=read(root/version/"index.json")
        directory=root/version/("native/paths" if version=="r10" else "native")
        import hashlib
        for r in rows:
            if r["status"]!="ok" or r["parameters"]["theater"]!="temperate":
                continue
            ident=hashlib.sha256(Path(r["path"]).as_posix().casefold().encode("utf8")).hexdigest()[:20]
            yield dict(group=version,name=r["id"],map=r["path"],weight=1,type=r["land"]),directory/(ident+".json")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("root",type=Path,help="QA run root containing r10 and profile-source")
    p.add_argument("--assets",type=Path,default=ASSETS)
    p.add_argument("--hand",type=Path,default=QA)
    p.add_argument("--output",type=Path,required=True)
    args=p.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    rows=[]
    for meta,path in sources(args.root,args.hand):
        rows.append(dict(**meta,native=str(path),**analyse(path.with_suffix(".state.gz"),read(path),args.assets)))
    (args.output/"layout.json").write_text(json.dumps(rows,ensure_ascii=False,indent=1),encoding="utf8")


if __name__=="__main__":
    main()
