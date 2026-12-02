"""Measure the macro geometry of *locally valid* hand-map contour chains.

Consumes CorpusAuthors' manifest and the native corpus extractor's chains and
frozen states. Counts and lengths are merged with the weight of the map, once
per unique terrain. Censored paths stay open; their endpoints are never joined
to manufacture a feature. Everything is measured in map X/Y cells.
"""
import argparse
import gzip
import hashlib
import json
import math
import struct
from collections import Counter, defaultdict
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy import ndimage

from AnalyzeTerrainMetrics import build_tilesets, read_ini, section_base
from ContourFits import Contour, arc_fit, heading, line_fit


ROOT = Path(__file__).resolve().parents[1]
QA = ROOT / "Release/HandMapCorpus"
ASSETS = ROOT / "Release/TerrainRevisionQA/terrain-wave-product/checker/runtime-assets"
DIRECTIONS = ((0,-1),(1,0),(0,1),(-1,0))


def metric(table, key, value, weight=1):
    """Integer histograms keep the complete distribution practical for 500 maps."""
    table[key][int(round(value))] += weight


def percent(n, total):
    return round(100*n/total, 2) if total else None


def quantile(hist, q):
    total = sum(hist.values())
    at = 0
    for value, count in sorted(hist.items(), key=lambda pair: float(pair[0])):
        at += count
        if at >= total*q:
            return float(value)
    return None


def role_of(domain, piece):
    k = piece["kind"]
    if k == "water_cliff":
        return "transition" if 23 <= piece["slot"] <= 28 else "water_cliff"
    return k


def run_parts(values, closed):
    runs = []
    for role, length in values:
        if runs and runs[-1][0] == role:
            runs[-1][1] += length
        else:
            runs.append([role, length])
    if closed and len(runs) > 1 and runs[0][0] == runs[-1][0]:
        runs[0][1] += runs.pop()[1]
    return runs


def measure_chain(chain, stats, hist):
    domain = chain["kind"]
    coords = np.array(chain["points"], dtype=float)
    lengths = np.r_[0., np.cumsum(np.hypot(*np.diff(coords,axis=0).T))]
    parts = []
    for piece in chain["pieces"]:
        lo, hi = piece["first"], piece["last"]
        if hi < lo:
            raise ValueError("reversed piece span")
        length = lengths[hi]-lengths[lo]
        role = role_of(domain, piece)
        stats[f"length/{domain}/{role}"] += length
        parts.append((role,length))
    for role,length in run_parts(parts,chain["closed"]):
        # Length of the observed legal part is useful even where an illegal
        # join hides the actual beginning or end; keep that population named.
        if length > 0:
            metric(hist,f"observed_run/{domain}/{role}",length)
    if domain == "shore":
        wet = {"transition","water_cliff"}
        runs = run_parts([("wet" if r in wet else r,l) for r,l in parts], chain["closed"])
        for i,(r,l) in enumerate(runs):
            if r != "wet" or len(runs)<2:
                continue
            if not chain["closed"] and i in (0,len(runs)-1):
                continue
            if runs[i-1][0] == runs[(i+1)%len(runs)][0] == "shore":
                metric(hist,"bounded_shore_wet_shore",l)
    return coords, lengths


def raw_stations(curve,starts,span):
    first = np.interp(starts,curve.distance,curve.raw_stations)
    ends = starts+span
    if curve.closed:
        end = np.interp(ends%curve.length,curve.distance,curve.raw_stations) + (ends>=curve.length)*curve.port_stations[-1]
    else:
        end = np.interp(ends,curve.distance,curve.raw_stations)
    return first,end


def axis_labels(curve, starts, span):
    # Map smoothed endpoints back to raw native ports. Half-open intervals
    # make a shared terminal port count towards just the side that was walked.
    z = curve.ports
    dz = np.diff(z)
    codes = np.where(np.abs(dz.imag)<1e-7, np.where(dz.real>0,1,-1),
                     np.where(np.abs(dz.real)<1e-7,np.where(dz.imag>0,2,-2),0))
    raw = curve.port_stations
    first,end = raw_stations(curve,starts,span)
    if curve.closed:
        codes = np.tile(codes,2)
        raw = np.r_[raw, raw[-1]+raw[1:]]
    left = np.maximum(0,np.searchsorted(raw,first+1e-8,side="right")-1)
    right = np.searchsorted(raw,end-1e-8,side="left")
    labels = np.zeros(len(first),dtype=np.int8)
    for i,(a,b) in enumerate(zip(left,right)):
        sides = codes[a:b]
        if not len(sides) or (sides==0).any():
            continue
        turns = np.flatnonzero(sides[1:] != sides[:-1])
        if not len(turns):
            labels[i] = 1
        elif len(turns)==1 and abs(sides[0]) != abs(sides[-1]):
            labels[i] = 2
    return labels


def native_elbows(chain):
    """Intervals around one true quarter-turn owner with two straight flanks.

    A native corner often joins the ends of the perpendicular arms with one
    diagonal chord. Only the verified turning piece may carry that bevel.
    Replacing it with a same-heading offset cannot certify an axial elbow.
    """
    points=np.asarray(chain["points"])
    deltas=np.diff(points,axis=0)
    lengths=np.hypot(*deltas.T)
    distance=np.r_[0.,np.cumsum(lengths)]
    edge_dirs=np.full(len(deltas),-1)
    for d,(dx,dy) in enumerate(DIRECTIONS):
        edge_dirs[(dy*deltas[:,0]==dx*deltas[:,1])&(dx*deltas[:,0]+dy*deltas[:,1]>0)]=d
    n=len(deltas)
    result=[]
    for p in chain.get("pieces",()):
        lo,hi=p["first"],p["last"]
        left,right=p["enter"][0]^2,p["exit"][0]
        if hi!=lo+1 or (left-right)%2!=1:
            continue
        v=deltas[lo]
        advance=float(v @ DIRECTIONS[left]); exit_advance=float(v @ DIRECTIONS[right])
        if advance<0 or exit_advance<0:
            continue
        before=after=0.
        for sign,beg,d in ((-1,lo-1,left),(1,hi,right)):
            index=beg
            while ((chain["closed"] or 0<=index<n) and edge_dirs[index%n]==d
                   and (before if sign<0 else after)<31):
                if sign<0:
                    before+=lengths[index%n]
                else:
                    after+=lengths[index%n]
                index+=sign
        if min(before,after)<=0 or min(before+advance,after+exit_advance)<9.5:
            continue
        for shift in ((0,distance[-1]) if chain["closed"] else (0,)):
            a,b=distance[lo]+shift,distance[hi]+shift
            result.append((a-before,a,b,b+after,advance,exit_advance))
    return result


def beveled_labels(curve,starts,span,elbows):
    first,last=raw_stations(curve,starts,span)
    good=np.zeros(len(starts),dtype=bool)
    for lo,a,b,hi,advance,exit_advance in elbows:
        i,j=np.searchsorted(first,[lo-1e-8,a-9.5+advance+1e-8])
        if i<j:
            good[i:j]|=(last[i:j]>=b+9.5-exit_advance-1e-8)&(last[i:j]<=hi+1e-8)
    return good


def add_samples(hist, key, data):
    values, counts = np.unique(np.rint(data).astype(int),return_counts=True)
    hist[key].update(dict(zip(values.tolist(),counts.tolist())))


def macro(chain, stats, hist, examples):
    domain = chain["kind"]
    curve = Contour(chain["points"],chain["closed"])
    elbows=native_elbows(chain) if curve.length>=20 else []
    for span in (10,20,30):
        if curve.length+1e-8 < span:
            break
        # Every five cells (evenly around closed rings), including both
        # endpoints on open chains. Counts are sampled windows, not sites.
        if curve.closed:
            starts = np.linspace(0,curve.length,math.ceil(curve.length/5),endpoint=False)
        else:
            last = max(0.,curve.length-span)
            starts = np.linspace(0,last,math.ceil(last/5)+1)
        points = curve.at(starts[:,None]+np.arange(span+1))
        line,_,_,_,direction = line_fit(points)
        arc = arc_fit(points)[0]
        signed = (points-points.mean(axis=1)[:,None])*np.exp(-1j*np.angle(direction))[:,None]
        peak = np.max(abs(signed.imag),axis=1)
        key = f"macro/{domain}/{span}"
        add_samples(hist,key+"/line_score",line)
        add_samples(hist,key+"/arc_score",arc)
        add_samples(hist,key+"/normal_peak_tenths",10*peak)
        axes = axis_labels(curve, starts, span)
        stats[key+"/windows"] += len(starts)
        stats[key+"/line80"] += int(np.sum(line>=80))
        stats[key+"/arc80"] += int(np.sum(arc>=80))
        stats[key+"/axis_line80"] += int(np.sum((axes==1)&(line>=80)))
        # As with the editor fit, both arms must supply ten actual cells.
        # Score two independent line fits, their hinge gap and how much of
        # the direction change concentrates there. Smooth arcs compete.
        best = np.zeros(len(starts))
        right = np.zeros(len(starts))
        for pivot in range(10,span-9):
            a,b = points[:,:pivot+1],points[:,pivot:]
            ls,_,_,lm,ld = line_fit(a)
            rs,_,_,rm,rd = line_fit(b)
            turn = heading(ld,rd)
            local = heading(points[:,pivot-1]-points[:,pivot-4],
                            points[:,pivot+4]-points[:,pivot+1])
            mismatch = np.abs((turn-local+180)%360-180)
            gap = np.maximum(abs(lm[:,-1]-points[:,pivot]),abs(rm[:,0]-points[:,pivot]))
            score = np.minimum(ls,rs)*np.exp(-.5*((gap/1.65)**2+(mismatch/22)**2))
            score *= np.minimum(1,(100-np.maximum(line,arc))/25)
            score = np.where((np.abs(turn)>=30)&(np.abs(turn)<=155)&(turn*local>0),score,0)
            best = np.maximum(score,best)
            right = np.maximum(right,score*np.exp(-.5*((abs(turn)-90)/15)**2))
        if span>=20:
            add_samples(hist,key+"/corner_score",best)
            stats[key+"/corner80"] += int(np.sum(best>=80))
            stats[key+"/axis_corner80"] += int(np.sum((axes==2)&(right>=80)))
            native = beveled_labels(curve,starts,span,elbows)
            stats[key+"/beveled_axis_corner"] += int(np.sum(native))
            stats[key+"/beveled_axis_corner80"] += int(np.sum(native & (right>=80)))
            if native.any():
                i=int(np.argmax(np.where(native,right,-1)))
                label=domain+"/beveled_axis_corner"
                if right[i]*span**2>examples.get(label,{}).get("severity",-1):
                    examples[label]=dict(score=round(float(right[i]),3),span=span,
                                         severity=round(float(right[i])*span**2,2),at=curve.native_trace(starts[i],span)[0])
        for name, scores in (("line",line),("arc",arc),("corner",best)):
            i = int(np.argmax(scores)); score = float(scores[i])
            if score<80:
                continue
            k = domain+"/"+name
            severity = score*span**2
            if severity <= examples.get(k,{}).get("severity",0):
                continue
            examples[k] = dict(score=round(score,3),span=span,severity=round(severity,2),
                               at=curve.native_trace(starts[i],span)[0])


@lru_cache(maxsize=2)
def surface_catalog(theater, assets):
    # Same wet-side rule as MapGenConnections::IsWetSurface for ordinary
    # shore, coastal cliff and bridge art. Unsupported frames stay unknown.
    extension = ".sno" if theater=="snow" else ".tem"
    cfg = read_ini(assets/"ini"/("snowmd.ini" if theater=="snow" else "temperatmd.ini"))
    sets = build_tilesets(cfg)
    roles = {}
    for key in ("WaterSet","ShorePieces","WaterCliffs","WaterBridge","BridgeSet","WoodBridgeSet"):
        item = section_base(cfg,sets,key)
        if item:
            roles[item[0]]=key
    surface = np.full((sum(i["count"] for i in sets),256),-1,dtype=np.int8)
    for item in sets:
        stem = cfg.get(f"TileSet{item['section']:04d}","FileName",fallback="")
        base = item["base"]
        for n in range(item["count"]):
            path = assets/theater/(stem+f"{n+1:02d}"+extension)
            if not path.is_file():
                continue
            data = path.read_bytes()
            w,h = struct.unpack_from("<ii",data)
            for sub in range(min(w*h,256)):
                at = struct.unpack_from("<I",data,16+4*sub)[0]
                if not at:
                    continue
                role = "WaterCliffs" if theater=="snow" and stem.casefold()=="wclifx" else roles.get(base)
                z,terrain = data[at+40:at+42]
                wet = (role=="WaterSet" or
                       role=="WaterBridge" and ((sub//w in (1,2)) if n==0 else (sub%w in (1,2))) or
                       terrain in (9,10) and (role in ("WaterCliffs","ShorePieces") or
                                              role in ("BridgeSet","WoodBridgeSet") and z==0))
                # Unmodelled water-like art can break a connectivity proof
                # (especially ice). Do not turn such pixels into proven land.
                surface[base+n,sub] = -1 if terrain in (9,10) and not wet else int(wet)
    return surface


def load_grid(path, theater, assets):
    catalog = surface_catalog(theater,assets)
    with gzip.open(path,"rt",encoding="utf-8-sig") as source:
        width,height,*_ = map(int,next(source).split())
        rows = np.loadtxt(source,comments="#",usecols=(0,1,2,3,4),dtype=np.int32,ndmin=2)
    size = width+height+4
    wet = np.full((size,size),-1,dtype=np.int8)
    z = np.full((size,size),-100,dtype=np.int16)
    x,y,t,s,levels = rows.T
    in_map = (x>=0)&(x<size)&(y>=0)&(y<size)
    ok = in_map&(t>=0)&(t<len(catalog))&(s>=0)&(s<256)
    wet[y[ok],x[ok]] = catalog[t[ok],s[ok]]
    z[y[in_map],x[in_map]] = levels[in_map]
    return wet,z


def polygon_cells(points):
    """Rasterise a simple port polygon on integer tile centres, using even/odd
    crossings. Reject self-touching/self-intersecting rings before classifying
    their interiors. A four-cell spatial index keeps this linear on real banks.
    """
    vertices=[tuple(p) for i,p in enumerate(points) if i==0 or p!=points[i-1]]
    if len(vertices)>1 and vertices[0]==vertices[-1]:
        vertices.pop()
    if len(vertices)<3 or len(set(vertices))!=len(vertices):
        return None
    edges=list(zip(vertices,vertices[1:]+vertices[:1]))
    def cross(a,b,c):
        return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    buckets=defaultdict(list)
    for i,(a,b) in enumerate(edges):
        x0,x1=sorted((a[0],b[0])); y0,y1=sorted((a[1],b[1]))
        cells=[(x,y) for x in range(math.floor(x0/4),math.floor(x1/4)+1)
                     for y in range(math.floor(y0/4),math.floor(y1/4)+1)]
        for j in {j for c in cells for j in buckets[c]}:
            if j+1==i or j==0 and i==len(edges)-1:
                continue
            c,d=edges[j]
            if max(c[0],d[0])<x0 or min(c[0],d[0])>x1 or max(c[1],d[1])<y0 or min(c[1],d[1])>y1:
                continue
            if cross(a,b,c)*cross(a,b,d)<=0 and cross(c,d,a)*cross(c,d,b)<=0:
                return None
        for c in cells:
            buckets[c].append(i)
    x0=math.floor(min(p[0] for p in vertices))-4
    y0=math.floor(min(p[1] for p in vertices))-4
    w=math.ceil(max(p[0] for p in vertices))-x0+5
    h=math.ceil(max(p[1] for p in vertices))-y0+5
    rows=defaultdict(list)
    for (ax,ay),(bx,by) in edges:
        if ay==by:
            continue
        for y in range(math.ceil(min(ay,by)),math.ceil(max(ay,by))):
            rows[y].append(ax+(y-ay)*(bx-ax)/(by-ay))
    mask=np.zeros((h,w),dtype=bool)
    for y,cuts in rows.items():
        cuts.sort()
        if len(cuts)%2:
            return None
        for a,b in zip(cuts[::2],cuts[1::2]):
            mask[y-y0, math.ceil(a)-x0:math.ceil(b)-x0]=True
    return mask,x0,y0


def rect_fits(mask):
    """IoU for one and two axis-aligned rectangles. Bounds use exclusive high
    coordinates. Candidate splits include both axes and interlocking arms;
    coordinate ascent also allows overlapping rectangles. These are achieved
    approximation scores (lower bounds on optimal IoU).
    """
    where=np.argwhere(mask)
    if not len(where):
        return 0.,0.
    lo,hi=where.min(axis=0),where.max(axis=0)+1
    mask=mask[lo[0]:hi[0],lo[1]:hi[1]]
    h,w=mask.shape
    prefix=np.pad(mask.cumsum(0,dtype=int).cumsum(1),((1,0),(1,0)))
    area=prefix[-1,-1]
    box=[0,0,h,w]
    def size(r):
        a,b,c,d=r
        return np.maximum(0,c-a)*np.maximum(0,d-b)
    def inside(r):
        a,b,c,d=r
        return prefix[c,d]-prefix[a,d]-prefix[c,b]+prefix[a,b]
    def score(r,s):
        overlap=[np.maximum(r[0],s[0]),np.maximum(r[1],s[1]),
                 np.minimum(r[2],s[2]),np.minimum(r[3],s[3])]
        matched=inside(r)+inside(s)-np.where(size(overlap)>0,inside(overlap),0)
        return matched/(area+size(r)+size(s)-size(overlap)-matched)
    def refine(r,s,rounds=3,one=False):
        r,s=list(r),list(s)
        best=float(score(r,s))
        for _ in range(rounds):
            changed=False
            for rect,other in ((r,s),) if one else ((r,s),(s,r)):
                for d,limit in enumerate((h,w,h,w)):
                    vals=(np.arange(0,rect[d+2]) if d<2 else np.arange(rect[d-2]+1,limit+1))
                    proposal=rect.copy();proposal[d]=vals
                    scores=score(proposal,other);k=int(np.argmax(scores))
                    if scores[k]>best+1e-10:
                        rect[d]=int(vals[k]); best=float(scores[k]); changed=True
            if not changed:
                break
        return best,r,s
    if area==h*w:
        return 1.,1.
    empty=[0,0,0,0]
    singlescore,single,_=refine(box,empty,one=True)
    seeds=[]
    def bounded(part,dy=0,dx=0):
        yy,xx=np.nonzero(part)
        return [int(min(yy))+dy,int(min(xx))+dx,int(max(yy))+dy+1,int(max(xx))+dx+1] if len(yy) else None
    for cut in sorted({int(h*q) for q in (.15,.3,.5,.7,.85)}-{0,h}):
        seeds.append((bounded(mask[:cut]),bounded(mask[cut:],dy=cut)))
    for cut in sorted({int(w*q) for q in (.15,.3,.5,.7,.85)}-{0,w}):
        seeds.append((bounded(mask[:,:cut]),bounded(mask[:,cut:],dx=cut)))
    # A plus-shaped union can have the full map bounds on both halves of
    # either partition. Full-width rows and full-height columns recover it.
    rows=np.flatnonzero(mask.sum(1)>=.85*w)
    cols=np.flatnonzero(mask.sum(0)>=.85*h)
    if len(rows) and len(cols):
        seeds.append(([rows[0],0,rows[-1]+1,w],[0,cols[0],h,cols[-1]+1]))
    rem=mask.copy();a,b,c,d=single;rem[a:c,b:d]=False
    seeds.append((single,bounded(rem)))
    seeds=[(float(score(r,s)),r,s) for r,s in seeds if r and s]
    best2=singlescore
    for initial,r,s in sorted(seeds,key=lambda seed:-seed[0])[:3]:
        if initial>=1:
            return singlescore,1.
        best2=max(best2,refine(r,s)[0])
    return singlescore,best2


def rings(chain,wet,z,stats,hist,examples):
    if not chain["closed"]:
        return
    domain=chain["kind"]
    stats["rings/"+domain+"/closed"]+=1
    poly=polygon_cells(chain["points"])
    if not poly:
        return
    mask,x0,y0=poly
    h,w=mask.shape
    if x0<0 or y0<0 or y0+h>wet.shape[0] or x0+w>wet.shape[1]:
        return
    layer=wet[y0:y0+h,x0:x0+w]
    level=z[y0:y0+h,x0:x0+w]
    if not mask.any():
        return
    # Compare the two sides of the actual closed edge (not the map-wide
    # majority). Space samples out from the native port to clear its sprites.
    inner=ndimage.binary_erosion(mask) & ~ndimage.binary_erosion(mask,iterations=4)
    if inner.sum()<4:
        inner=mask
    outer=ndimage.binary_dilation(mask,iterations=4) & ~ndimage.binary_dilation(mask)
    if (layer[inner]>=0).mean()<.8 or (layer[outer]>=0).mean()<.8:
        return
    if domain=="shore":
        inside=np.mean(layer[inner]==1);outside=np.mean(layer[outer]==1)
        kind=("island" if inside<=.25 and outside>=.7 else
              "water_basin" if inside>=.7 and outside<=.25 else None)
    else:
        delta=float(np.median(level[inner])-np.median(level[outer]))
        kind="plateau" if delta>=3 else "depression" if delta<=-3 else None
    if kind is None:
        return
    area=int(mask.sum())
    band="small" if area<100 else "middle" if area<500 else "large"
    one,two=rect_fits(mask)
    rows,cols=np.where(mask)
    dims=(int(np.ptp(rows)+1),int(np.ptp(cols)+1))
    for k in ("rings/"+kind,"rings/"+kind+"/"+band):
        stats[k+"/n"]+=1
        stats[k+"/one90"]+=int(one>=.90)
        stats[k+"/two90"]+=int(two>=.90)
        metric(hist,k+"/single_iou_pct",100*one)
        metric(hist,k+"/double_iou_pct",100*two)
        metric(hist,k+"/area",area)
        metric(hist,k+"/aspect_tenths",10*max(dims)/min(dims))
    key="rect/"+kind
    significance=area*(two-one)
    if significance>examples.get(key,{}).get("area_gain",0):
        examples[key]=dict(area=area,one=round(one,3),two=round(two,3),area_gain=round(significance,2),
                           at=chain["points"][0])


def complete_falls(falls):
    """Require a unique, same-level native body path joining both end caps."""
    ports=defaultdict(list)
    for idx,fall in enumerate(falls):
        for x,y,d,side,datum,domain in fall["ports"]:
            if domain=="body":
                ports[x,y,d,side,datum].append(idx)
    adjacency=[set() for _ in falls]
    for (x,y,d,side,datum),owners in ports.items():
        dx,dy=DIRECTIONS[d]
        dest=ports.get((x+dx,y+dy,d^2,side,datum),[])
        if len(owners)==1 and len(dest)==1 and falls[owners[0]]["family"]==falls[dest[0]]["family"]:
            adjacency[owners[0]].add(dest[0])
    for i,cap in enumerate(falls):
        if cap["slot"]!=1:
            continue
        current=i;seen={i}
        while True:
            onward=adjacency[current]-seen
            if len(onward)!=1:
                break
            current=next(iter(onward));seen.add(current)
            if falls[current]["slot"]==4:
                yield cap,falls[current]
                break
            if falls[current]["slot"] not in (2,3):
                break


def fall_banks(doc,stats,hist):
    # Only actual mouth ports seed the distances. A nearby channel across
    # land cannot enter this sample. Along one ring the nearer mouth wins.
    mouths=defaultdict(set)
    cliff_ports=set()
    for chain in doc["chains"]:
        if chain["kind"]=="cliff":
            for piece in chain["pieces"]:
                for vertex,port in ((piece["first"],piece["enter"]),(piece["last"],piece["exit"])):
                    if port[3]=="cliff":
                        cliff_ports.add((*chain["points"][vertex],port[0],port[1],port[2]))
    for caps in complete_falls(doc.get("falls",[])):
        stats["fall/complete_bodies"]+=1
        cliff_ends=[]
        for fall in caps:
            for px,py,d,side,datum,domain in fall["ports"]:
                dx,dy=DIRECTIONS[d]
                point=(px+dx/2,py+dy/2)
                if domain=="cliff" and (*point,d^2,side,datum) in cliff_ports:
                    cliff_ends.append(point)
                if domain=="shore":
                    mouths[*point,datum,d^2,side].add("upper" if datum>fall["z"] else "lower")
        stats["fall/verified_cliff_seams"]+=len(cliff_ends)
        if len(cliff_ends)==2:
            width=math.dist(*cliff_ends)
            stats["fall/both_cliff_ends"]+=1
            stats["fall/verified_front_length"]+=width
            metric(hist,"fall/verified_front_width",width)
    for chain in doc["chains"]:
        if chain["kind"]!="shore":
            continue
        pts=chain["points"]
        cumulative=[0.]
        for a,b in zip(pts,pts[1:]):
            cumulative.append(cumulative[-1]+math.dist(a,b))
        starts=defaultdict(set)
        for p in chain["pieces"]:
            for idx,port in ((p["first"],p["enter"]),(p["last"],p["exit"])):
                for side in mouths.get((*pts[idx],port[2],port[0],port[1]),()):
                    starts[side].add(cumulative[idx])
        if not starts:
            continue
        for side,anchors in starts.items():
            stats["fall/"+side+"/chains"]+=1
            for p in chain["pieces"]:
                a,b=cumulative[p["first"]],cumulative[p["last"]]
                center=(a+b)/2
                distance=min(abs(center-anchor) for anchor in anchors)
                if chain["closed"]:
                    distance=min(distance,*(cumulative[-1]-abs(center-anchor) for anchor in anchors))
                band="0-10" if distance<10 else "10-30" if distance<30 else "30-60" if distance<60 else None
                if band is None:
                    continue
                k=f"fall/{side}/{band}"
                role=role_of("shore",p)
                stats[k+"/length"]+=b-a
                stats[k+"/"+role+"_length"]+=b-a
                if role!="shore":
                    continue
                if p["slot"] in (41,42):
                    stats[k+"/long_"+str(p["slot"])+"_n"]+=1
                    continue
                d0,d1=p["enter"][0]^2,p["exit"][0]
                dx,dy=DIRECTIONS[d0]
                v=np.subtract(pts[p["last"]],pts[p["first"]])
                stats[k+"/ordinary_n"]+=1
                if (d0-d1)%2:
                    stats[k+"/corner_n"]+=1
                if d0==d1 and abs(dx*v[1]-dy*v[0])>1e-6:
                    stats[k+"/shift_n"]+=1


def shore_waterbodies(doc,wet,z,stats):
    # Search the actual wet side of BOTH ports. A narrow isthmus, a map edge
    # or two different components should never flip a lake into an ocean.
    edge=(z!=-100) & ~ndimage.binary_erosion(z!=-100)
    components={}
    for chain in doc["chains"]:
        if chain["kind"]!="shore":
            continue
        points=chain["points"]
        for p in chain["pieces"]:
            if p["kind"]!="shore":
                continue
            level=p["enter"][2]
            if level not in components:
                labels,_=ndimage.label((wet==1)&(z==level))
                uncertain=ndimage.binary_dilation((wet<0)&(z==level))
                components[level]=labels,set(np.unique(labels[edge]))-{0},set(np.unique(labels[uncertain]))-{0}
            labels,touches_edge,uncertain=components[level]
            seen=[]
            for port,point in ((p["enter"],points[p["first"]]),(p["exit"],points[p["last"]])):
                d,side=port[:2]
                water_dir=(2 if side==1 else 0) if d%2 else (1 if side==1 else 3)
                dx,dy=DIRECTIONS[water_dir]
                ids=set()
                for distance in (1,2,3):
                    x,y=(math.floor(point[0]+dx*distance+.5),math.floor(point[1]+dy*distance+.5))
                    if 0<=x<labels.shape[1] and 0<=y<labels.shape[0] and labels[y,x]:
                        ids.add(int(labels[y,x]))
                seen.append(ids)
            kind="unknown"
            if len(seen[0])==1 and seen[0]==seen[1]:
                body=next(iter(seen[0]))
                kind="edge_connected" if body in touches_edge else "unknown" if body in uncertain else "interior_water"
            a,b=points[p["first"]],points[p["last"]]
            d,e=p["enter"][0]^2,p["exit"][0];dx,dy=DIRECTIONS[d]
            changed=abs(dx*(b[1]-a[1])-dy*(b[0]-a[0]))>1e-6
            key="waterbody/"+kind
            if p["slot"] in (41,42):
                stats[key+"/long_"+str(p["slot"])+"_n"]+=1
                continue
            stats[key+"/ordinary_n"]+=1
            stats[key+"/ordinary_length"]+=math.dist(a,b)
            stats[key+"/shift_n"]+=int(d==e and changed)
            stats[key+"/corner_n"]+=int((d-e)%2==1)


def opposed_banks(doc,wet,z,stats,hist,examples):
    """Confirm a single continuous body of water between two legal banks.

    Sample parallel lines at unit spacing. The transverse test rejects narrow
    peninsulas. Require locally unique continuation for three cross sections.
    A narrow strait and an equal-width river look identical from these data;
    the resulting population is deliberately named 'paired channels'.
    """
    sweeps=[defaultdict(list),defaultdict(list)]
    for chain in doc["chains"]:
        if chain["kind"]!="shore":
            continue
        pts=chain["points"]
        for p in chain["pieces"]:
            role=role_of("shore",p)
            if role not in ("shore","transition","water_cliff","water_bridge"):
                continue
            # At a coastal cliff the native wall ports have the cliff's
            # bottom datum, i.e. the elevation of adjacent sea.
            datum=p["enter"][2]
            for i in range(p["first"],p["last"]):
                start,end=pts[i:i+2]
                dx,dy=end[0]-start[0],end[1]-start[1]
                if not (dx or dy):
                    continue
                axis=0 if abs(dx)>=abs(dy) else 1
                a,b=start[axis],end[axis]
                # Non-grid offset avoids hitting shared half-cell ports.
                # x-sweeps win ties so 45-degree banks are not sampled twice.
                for row in range(math.ceil(min(a,b)-.125),math.ceil(max(a,b)-.125)):
                    t=(row+.125-a)/(b-a)
                    v=start[1-axis]+t*(end[1-axis]-start[1-axis])
                    sweeps[axis][row].append((v,role in ("transition","water_cliff"),datum))
    for axis,slices in enumerate(sweeps):
        previous={}; lastrow=None; groups=[]
        for row,crossings in sorted(slices.items()):
            if lastrow is None or row!=lastrow+1:
                previous={}
            lastrow=row
            candidates=[]
            crossings.sort()
            for left,right in zip(crossings,crossings[1:]):
                a,cliff_a,level=left
                b,cliff_b,other=right
                # Endcaps and TMP port paths can sit up to two cells inside
                # a graphics footprint. Demand proof across the entire middle.
                if level!=other or not 4<=b-a<=20:
                    continue
                lo,hi=math.ceil(a+1.5),math.floor(b-1.5)
                if lo>hi or lo<0 or hi>=wet.shape[axis] or row<0 or row>=wet.shape[1-axis]:
                    continue
                sel=(slice(lo,hi+1),row) if axis==0 else (row,slice(lo,hi+1))
                if not (np.all(wet[sel]==1) and np.all(z[sel]==level)):
                    continue
                candidates.append((row,a,b,int(cliff_a)+int(cliff_b)))
            eligible=[[g for prev,g in previous.items() if abs(prev[1]-a)<=2.01 and abs(prev[2]-b)<=2.01]
                      for row,a,b,_ in candidates]
            count=Counter(g for matches in eligible for g in matches)
            current={}
            for cur,matches in zip(candidates,eligible):
                if len(matches)==1 and count[matches[0]]==1:
                    g=matches[0]
                else:
                    g=len(groups);groups.append([])
                groups[g].append(cur);current[cur]=g
            previous=current
        for group in groups:
            if len(group)<3:
                continue
            stats["channels/segments"]+=1
            metric(hist,"channels/projected_observed_length",len(group))
            for _,a,b,cliffs in group:
                stats["channels/sections"]+=1
                stats[f"channels/sections_{cliffs}"]+=1
                metric(hist,"channels/width_tenths",10*(b-a))
            for role,length in run_parts([(r[3],1) for r in group],False):
                metric(hist,f"channels/banks_{role}_observed_length",length)
                if role and length>examples.get(f"channels/{role}",{}).get("span",0):
                    start=next(i for i in range(len(group)-int(length)+1)
                               if all(r[3]==role for r in group[i:i+int(length)]))
                    r,a,b,_=group[start]
                    examples[f"channels/{role}"]=dict(span=length,at=[r,round(a,1)] if not axis else [round(a,1),r])
            for (_,a,b,_),(_,c,d,_) in zip(group,group[1:]):
                l=c-a;r=d-b
                key=("both_still" if max(abs(l),abs(r))<.4 else "one_moves" if min(abs(l),abs(r))<.4 else
                     "same_way" if l*r>0 else "opposite")
                stats["channels/movement/"+key]+=1


def summarize(path,assets):
    doc=json.loads(path.read_text(encoding="utf-8-sig"))
    stats=Counter();hist=defaultdict(Counter);examples={}
    theater=doc["theater"]
    wet,z=load_grid(path.with_suffix(".state.gz"),theater,assets)
    for chain in doc["chains"]:
        if len(chain["points"])<2 or not chain["pieces"]:
            continue
        measure_chain(chain,stats,hist)
        macro(chain,stats,hist,examples)
        rings(chain,wet,z,stats,hist,examples)
    fall_banks(doc,stats,hist)
    shore_waterbodies(doc,wet,z,stats)
    opposed_banks(doc,wet,z,stats,hist,examples)
    return dict(stats=dict(stats),hist=hist,examples=examples)


def normalized_path(path):
    return str(Path(path).resolve()).replace("\\","/").casefold()


def dependency_digest(assets):
    """Invalidate cached summary if scoring code or actual theater art changes."""
    digest=hashlib.sha256()
    paths=[Path(__file__),Path(__file__).with_name("ContourFits.py"),Path(__file__).with_name("AnalyzeTerrainMetrics.py")]
    for theater,ini,ext in (("temperate","temperatmd.ini",".tem"),("snow","snowmd.ini",".sno")):
        paths.append(assets/"ini"/ini)
        paths.extend(sorted((assets/theater).glob("*"+ext)))
    for path in paths:
        digest.update(path.name.encode("utf-8"));digest.update(path.read_bytes())
    return digest.hexdigest()


def cached_summary(path,assets,cache,signature):
    key=hashlib.sha256(signature.encode("ascii")+path.read_bytes()+path.with_suffix(".state.gz").read_bytes()).hexdigest()
    output=cache/(path.stem+".json")
    if output.exists():
        saved=json.loads(output.read_text(encoding="utf-8"))
        if saved["key"]==key:
            return saved["summary"]
    summary=summarize(path,assets)
    # Finish the temp file before publishing a cache entry; a failed run
    # can resume without importing a partially written histogram.
    temp=output.with_suffix(".tmp")
    temp.write_text(json.dumps(dict(key=key,summary=summary),ensure_ascii=False),encoding="utf-8")
    temp.replace(output)
    return summary


def merge(rows):
    total=Counter(); dist=defaultdict(Counter); examples=defaultdict(list); per_map=defaultdict(Counter)
    for metadata,data,weight in rows:
        for key,value in data["stats"].items():
            total[key]+=value*weight
        for key,h in data["hist"].items():
            for value,count in h.items():
                dist[key][value]+=weight*count
        stats=data["stats"]
        for domain in ("shore","cliff"):
            prefix=f"length/{domain}/"
            length=sum(v for k,v in stats.items() if k.startswith(prefix))
            if length:
                for role in ("shore","cliff","transition","water_cliff","ramp","waterfall","water_bridge"):
                    metric(per_map,prefix+role,100*stats.get(prefix+role,0)/length,weight)
            for span in (10,20,30):
                key=f"macro/{domain}/{span}/";n=stats.get(key+"windows",0)
                if n:
                    for model in ["line80","arc80","axis_line80"]+(["corner80","axis_corner80","beveled_axis_corner","beveled_axis_corner80"] if span>=20 else []):
                        metric(per_map,key+model,100*stats.get(key+model,0)/n,weight)
        for k,item in data["examples"].items():
            examples[k].append(dict(item,path=metadata["path"],author=metadata.get("author","")))
    def summarize_hist(h):
        return dict(n=sum(h.values()),p25=quantile(h,.25),median=quantile(h,.5),p75=quantile(h,.75),p90=quantile(h,.9))
    return dict(maps=len(rows),weight_sum=sum(w for _,_,w in rows),totals={k:round(v,3) for k,v in sorted(total.items())},
                distribution={k:summarize_hist(h) for k,h in sorted(dist.items())},
                map_percent_distribution={k:summarize_hist(h) for k,h in sorted(per_map.items())},
                examples={k:sorted(alist,key=lambda i:-i.get("severity",i.get("area_gain",i.get("span",0))))[:5] for k,alist in examples.items()})


def write_report(result,out):
    cohorts=result["cohorts"];hand=cohorts["weighted"];generated=cohorts["generated"]
    lines=["# 手工地图的岸崖组成、河道与宏观形状","",
           f"有效手工地图 {hand['maps']} 张，三位指定作者每图 3 票，其余每图 1 票。下表是聚合结果，加权窗数和长度包含这项权重。对照为 {generated['maps']} 张实际导出图。", "",
           "完整 JSON 另列手工原始值、重点作者合并与分别统计、其他作者、各剧场、每图比例的四分位数、候选样例的地图和坐标。生成图涵盖两个种子，其中一个有三档波动。","",
           "## 岸崖组成","",
           "| 真实轮廓域 | 构成 | 手工加权格长 | 手工占比 | 生成占比 |",
           "|---|---|---:|---:|---:|"]
    def fmt(x):
        return "—" if x is None else f"{x:g}"
    def share(c,k,den):
        return fmt(percent(c["totals"].get(k,0),den))
    roles={"shore":"普通水岸","cliff":"普通陆崖","water_cliff":"涉水崖","transition":"岸崖转换",
           "ramp":"斜坡开口","waterfall":"瀑口","water_bridge":"桥岸","high_bridge":"高架桥头"}
    for domain in ("shore","cliff"):
        p="length/"+domain+"/"
        lengths=[sum(v for k,v in c["totals"].items() if k.startswith(p)) for c in (hand,generated)]
        for k in sorted({k for c in (hand,generated) for k in c["totals"] if k.startswith(p)}):
            lines.append(f"| {'岸' if domain=='shore' else '崖'} | {roles.get(k[len(p):],k[len(p):])} | {hand['totals'].get(k,0):,.1f} | {share(hand,k,lengths[0])}% | {share(generated,k,lengths[1])}% |")
    fields=[]
    for name,c in (("手工加权",hand),("生成",generated)):
        t=c["totals"]
        front=t.get("fall/verified_front_length",0)
        all_cliff=sum(v for k,v in t.items() if k.startswith("length/cliff/"))
        fields.append(f"{name} {t.get('fall/verified_cliff_seams',0)} 个合法崖接头，其中 {t.get('fall/both_cliff_ends',0)} 道瀑布两端都与崖线相接，落水面横跨共 {front:,.1f} 格，占崖线与这部分落水面总长的 {fmt(percent(front,front+all_cliff))}%")
    lines+=["","；".join(fields)+"。落水面长度取两端崖端口之间的实际距离，单侧失联的瀑布只计可确认的接头。"]
    lines+=["","同一段涉水崖能同时构成岸边和崖边，岸、崖两个分母分别计算。格长沿半格端口的欧氏距离累计，斜坡包含连接两翼的 +2 中线。","",
            "按每块普通岸两端的湿侧追踪同级连通水面，只有两端都指向唯一同一水体才分类。通边水面包括入海河和触边水域；内陆闭合水体包括湖泊和内河。下文‘错位 / 直角’的比例仅使用 1～40 号普通岸；41、42 在 JSON 分别计数，宏观曲线和总岸长仍保留它们的实际几何。","",
            "| 水面连通类型 | 手工加权岸块 | 手工错位 / 直角 % | 生成岸块 | 生成错位 / 直角 % |","|---|---:|---:|---:|---:|"]
    for kind,label in (("edge_connected","通到图界"),("interior_water","图内闭合"),("unknown","证据不足")):
        k=f"waterbody/{kind}/"; fields=[]
        for c in (hand,generated):
            n=c["totals"].get(k+"ordinary_n",0)
            fields.extend([str(n),share(c,k+"shift_n",n)+" / "+share(c,k+"corner_n",n)])
        lines.append(f"| {label} | "+" | ".join(fields)+" |")
    lines+=["",
            "## 10、20、30 格走势","",
            "按沿程约每 5 格取窗，沿用原生轮廓平滑和直线、圆弧评分。两臂折线要求每臂至少 10 格，评分同时考虑两臂拟合、交点和转向集中度；轴向类额外要求原始轨迹全程沿地图轴。百分比是分数达到 80 的窗口比例，直线与圆弧可重合。","",
            "| 轮廓 | 尺度 | 手工加权窗数 | 手工直线 / 生成 | 手工圆弧 / 生成 | 手工两臂折线 / 生成 | 手工轴直线 / 生成 | 手工全轴直角 / 生成 | 手工原生倒角直角 / 生成 |",
            "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for domain in ("shore","cliff"):
        for span in (10,20,30):
            k=f"macro/{domain}/{span}/"
            n=hand["totals"].get(k+"windows",0)
            def pair(field):
                if span==10 and field in ("corner80","axis_corner80","beveled_axis_corner80"):
                    return "—"
                return " / ".join(share(c,k+field,c["totals"].get(k+"windows",0)) for c in (hand,generated))
            lines.append(f"| {'岸' if domain=='shore' else '崖'} | {span} | {n:,} | "+ " | ".join(pair(field) for field in ("line80","arc80","corner80","axis_line80","axis_corner80","beveled_axis_corner80"))+" |")
    lines+=["","全轴直角限每个原始步都沿坐标轴。原生倒角直角允许唯一一块真实正交进出的图块在转向处形成斜边，两臂其余步必须各沿同一轴，并各有约 10 格有效支撑。两列均要求直角评分 ≥80。", "",
            "JSON 内的几何偏离量按垂直于拟合轴的最大距离记录（单位 0.1 格），典型样例按相似度乘长度平方排序。", "",
            "## 配对水道与瀑布","",
            "沿两个坐标轴每格取横断面。两岸均须落在合法轮廓上，岸距 4～20 格，中间要有连续同级真实水面，并连续三条断面都能唯一跟到同一对岸。量到的是河流或狭海峡等成对窄水道。转弯、岸距过宽和疑似错接处截断；长度为沿扫描轴的投影格数。", "",
            "| 配对水道 | 手工加权 | 生成 |","|---|---:|---:|"]
    for k,label in (("segments","连续片段"),("sections","合法横断面"),("sections_0","两边普通岸（断面）"),("sections_1","单侧涉水崖（断面）"),("sections_2","双侧涉水崖（断面）")):
        lines.append(f"| {label} | {hand['totals'].get('channels/'+k,0):,} | {generated['totals'].get('channels/'+k,0):,} |")
    for i in (1,2):
        k=f"channels/banks_{i}_observed_length"
        vals=[" / ".join(fmt(c["distribution"].get(k,{}).get(q)) for q in ("median","p90")) for c in (hand,generated)]
        lines.append(f"| {i} 侧涉水崖段长，中位 / P90 | {vals[0]} | {vals[1]} |")
    widths=[]
    for c in (hand,generated):
        h=c["distribution"].get("channels/width_tenths",{})
        widths.append(" / ".join(fmt(h[q]/10 if q in h else None) for q in ("median","p90")))
    lines.append(f"| 断面岸距，中位 / P90（格） | {widths[0]} | {widths[1]} |")
    if hand["totals"].get("channels/sections_2",0)==0:
        lines+=["","本次口径没有捕获双侧涉水崖的持续三断面样本。这个零值仅对应当前岸距、方向、水面和合法连接都能证实的子集。"]
    lines+=["",f"可由两端原生瀑口经同级主体完整连通的瀑布，手工加权 {hand['totals'].get('fall/complete_bodies',0)} 道，生成 {generated['totals'].get('fall/complete_bodies',0)} 道。取真实相接且方向、侧别、水位均匹配的岸端口区分上、下游，距离沿岸线计算。以下分母只含落在对应区间的普通短岸块，‘错位’为保持行进方向同时横移的单块。","",
            "| 岸侧与沿岸距离 | 手工加权岸块 | 手工错位 / 直角 % | 生成岸块 | 生成错位 / 直角 % |","|---|---:|---:|---:|---:|"]
    for side in ("upper","lower"):
        for band in ("0-10","10-30","30-60"):
            k=f"fall/{side}/{band}/";fields=[]
            for c in (hand,generated):
                n=c["totals"].get(k+"ordinary_n",0)
                fields += [str(n),share(c,k+"shift_n",n)+" / "+share(c,k+"corner_n",n)]
            lines.append(f"| {'上游' if side=='upper' else '下游'} {band} 格 | "+" | ".join(fields)+" |")
    lines+=["","## 完整岛与高台","",
           "只取简单闭合轮廓，比较内外两侧的实测水陆或高度。岛要求内侧主要为干陆、外侧主要为水；高台要求内侧的中位高度比外侧至少高 3 级。面积指外轮廓包围的整数格心数。单矩形与双矩形均取地图坐标轴方向，以实际求得的交并比计分，双矩形允许重叠。搜索最优值的下界达到 90% 才计入。","",
           "| 闭合样本 | 手工加权数量 | 手工单 / 双矩形 ≥90% | 生成数量 | 生成单 / 双矩形 ≥90% |","|---|---:|---:|---:|---:|"]
    for role,title in (("island","岛"),("plateau","高台")):
        for band,label in (("","全部"),("/small","＜100 格"),("/middle","100～499 格"),("/large","≥500 格")):
            k="rings/"+role+band+"/";fields=[]
            for c in (hand,generated):
                n=c["totals"].get(k+"n",0)
                fields.extend([str(n),share(c,k+"one90",n)+" / "+share(c,k+"two90",n)])
            lines.append(f"| {title}，{label} | "+" | ".join(fields)+" |")
    for domain,classified in (("shore",("island","water_basin")),("cliff",("plateau","depression"))):
        t=hand["totals"];n=t.get("rings/"+domain+"/closed",0)
        used=sum(t.get("rings/"+r+"/n",0) for r in classified)
        lines.append(f"\n手工加权{'岸线' if domain=='shore' else '崖线'}闭环 {n:,}，其中可判明内外侧 {used:,}，几何或侧面证据不足 {n-used:,}。")
    out.write_text("\n".join(lines)+"\n",encoding="utf-8")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base",type=Path,default=QA)
    parser.add_argument("--assets",type=Path,default=ASSETS)
    parser.add_argument("--jobs",type=int,default=4)
    parser.add_argument("--prime",action="store_true",help="cache currently available map measurements during extraction")
    args=parser.parse_args()
    manifest=json.loads((args.base/"manifest.json").read_text(encoding="utf-8-sig"))
    maps={normalized_path(m["path"]):m for m in manifest["maps"] if m["unique"]}
    folder=args.base/"paths"
    index=json.loads((folder/("states-index.json" if args.prime else "index.json")).read_text(encoding="utf-8-sig"))
    cache=args.base/"landform-cache";cache.mkdir(exist_ok=True)
    signature=dependency_digest(args.assets)
    records=[]; errors=[]
    for entry in index:
        key=normalized_path(entry["path"])
        if entry["group"]=="generated":
            meta=dict(path=entry["path"],author="",weight=1)
        elif key in maps:
            meta=maps[key]
        else:
            continue
        if args.prime and not (folder/entry["file"]).is_file():
            continue
        if not args.prime and entry["status"]!="ok":
            errors.append(entry);continue
        records.append((entry,meta))
    bins=defaultdict(list)
    from concurrent.futures import ProcessPoolExecutor
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        futures=[pool.submit(cached_summary,folder/e["file"],args.assets,cache,signature) for e,m in records]
        for i,((e,m),future) in enumerate(zip(records,futures)):
            data=future.result()
            if args.prime:
                continue
            if (i+1)%100==0:
                print("analysed",i+1,flush=True)
            if e["group"]=="generated":
                bins["generated"].append((m,data,1));continue
            weight=m["weight"]
            for key,w in (("weighted",weight),("raw",1),("priority" if weight==3 else "other",1),(m["theater"],weight)):
                bins[key].append((m,data,w))
            for author in m.get("authors",[]):
                if author.casefold() in {"gooey_106","handama","yugram"}:
                    bins["author/"+author].append((m,data,1))
    if args.prime:
        print("cached",len(records));return
    result=dict(cohorts={k:merge(rows) for k,rows in bins.items()},errors=errors)
    (args.base/"landforms.json").write_text(json.dumps(result,ensure_ascii=False,indent=1),encoding="utf-8")
    write_report(result,args.base/"landforms.md")


if __name__=="__main__":
    main()
