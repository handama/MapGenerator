"""Measure variation in local turning along a single continuous, legal native contour.

Calibrate low/high labels on author-weighted hand maps; apply the same absolute
activity thresholds to every cohort. Metrics describe variation, not an
acceptance target. Distances are in map-grid cells and angles in degrees.
"""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import gzip
import hashlib
import json
import math
import os
from pathlib import Path

import numpy as np

from ContourFits import Contour


SCALES = (8, 10, 12)


def read(path):
    return json.loads(path.read_bytes())


def canonical_curve(points, closed):
    """Anchor a closed serializer seam to a physical vertex and fix travel direction."""
    points = [tuple(p) for p in points]
    if closed and len(points) > 1:
        if points[0] == points[-1]:
            points.pop()
        first = min(points)
        # A legal self-touch can visit the same vertex from different sides.
        # Compare continuations only for that small set of tied anchors.
        candidates = []
        for travel in (points, list(reversed(points))):
            for i,p in enumerate(travel):
                if p == first:
                    candidates.append(travel[i:] + travel[:i])
        points = min(candidates)
    elif len(points)>1 and points[-1]<points[0]:
        points.reverse()
    return Contour(points, closed)


def bearing(curve, station):
    """Four-cell central secant of the tile-scale Gaussian-smoothed trace."""
    delta = curve.at(station+2) - curve.at(station-2)
    return np.divide(delta, np.abs(delta), out=np.zeros_like(delta), where=np.abs(delta)>1e-8)


def activity(curve, scale):
    count = math.floor((curve.length+1e-8)/scale)
    if count < 6:
        return None
    # Open remainders are trimmed symmetrically. On a circle the last
    # window reaches the first with exactly the same spacing as the others.
    step = curve.length/count if curve.closed else scale
    start = 0 if curve.closed else (curve.length-count*step)/2
    station = start + np.arange(count*scale+1)*step/scale
    direction = bearing(curve, station)
    if np.any(direction == 0):
        return None
    change = np.degrees(np.angle(direction[1:]*direction[:-1].conjugate())).reshape(count,scale)
    absolute = np.abs(change).sum(axis=1)*10/step
    net = np.abs(change.sum(axis=1))*10/step
    edges=curve.at(start+np.arange(count+1)*step)
    mid=curve.at(start+(np.arange(count)+.5)*step)
    before=np.roll(edges[1:]-edges[:-1],1)
    after=np.roll(edges[1:]-edges[:-1],-1)
    first_half=np.roll(mid-edges[:-1],-1)
    second_half=np.roll(edges[1:]-mid,-1)
    signed=lambda value:np.degrees(np.angle(value*before.conjugate()))
    turn_a,turn_b,whole=signed(first_half),signed(second_half),signed(after)
    # An isolated high window bending into another quiet reach can change
    # the actual course: both halves of the following quiet reach must still
    # point at least 25° to the same side; the full direction change is ≥30°.
    departure=((np.abs(whole)>=30)&(np.abs(turn_a)>=25)&(np.abs(turn_b)>=25)&(turn_a*turn_b>0)
               &(np.abs(before)>2)&(np.abs(first_half)>1)&(np.abs(second_half)>1))
    if not curve.closed:
        departure[[0,-1]]=False
    return np.round(absolute,2).tolist(), np.round(np.maximum(0,absolute-net),2).tolist(),departure.tolist()


def excursions(curve, span):
    """Fit flanks without using the excursion itself; count complete observed opportunities."""
    width = 6
    if curve.length < span+2*width:
        return Counter()
    if curve.closed:
        starts = np.linspace(0,curve.length,math.ceil(curve.length/5),endpoint=False)
    else:
        length = curve.length-span-2*width
        starts = width+np.linspace(0,length,math.ceil(length/5)+1)
    station = starts[:,None] + np.arange(-width,span+width+1)
    pts = curve.at(station)
    enter,leave = pts[:,width]-pts[:,0],pts[:,-1]-pts[:,-width-1]
    directions = bearing(curve,station[:,width:width+span+1])
    angle = lambda a,b: np.abs(np.degrees(np.angle(a*b.conjugate())))
    valid = (np.abs(enter)>2) & (np.abs(leave)>2) & np.all(directions!=0,axis=1)
    swung = np.max(angle(directions,enter[:,None]),axis=1)>=30
    returned = valid & swung & (angle(enter,leave)<=15)
    middle = pts[:,width+1:width+span]
    flanks = np.concatenate([pts[:,:width+1],pts[:,-width-1:]],axis=1)
    center = flanks.mean(axis=1)
    f = flanks-center[:,None]
    principal = np.exp(.5j*np.angle((f*f).sum(axis=1)))
    across = np.abs((f*principal[:,None].conjugate()).imag)
    tip = np.max(np.abs(((middle-center[:,None])*principal[:,None].conjugate()).imag),axis=1)
    def close_flanks(error, mid_peak):
        flank_peak=error.max(axis=1)
        return ((np.sqrt((error**2).mean(axis=1))<=.55) & (flank_peak<=1.)
                & (mid_peak>=np.maximum(1.25,flank_peak+.65)))
    # Flanks on the same line must also progress along it. A translated
    # parallel lane can recover its bearing without recovering its position.
    separation=(pts[:,-1]+pts[:,-width-1]-pts[:,0]-pts[:,width])/2
    enter_unit=enter/np.maximum(np.abs(enter),1e-9)
    leave_unit=leave/np.maximum(np.abs(leave),1e-9)
    same_track=((np.abs((separation*enter_unit.conjugate()).imag)<=1.25)
                &(np.abs((separation*leave_unit.conjugate()).imag)<=1.25)
                &((separation*enter_unit.conjugate()).real>0))
    line = returned & same_track & close_flanks(across,tip)
    # Algebraic circle regression on the two flanks. Solve the small 2×2
    # normal equations in batches; an exactly collinear support has det=0.
    x,y=f.real,f.imag
    xx,xy,yy=(x*x).sum(axis=1),(x*y).sum(axis=1),(y*y).sum(axis=1)
    rhs=(x*x+y*y)/2
    bx,by=(x*rhs).sum(axis=1),(y*rhs).sum(axis=1)
    determinant=xx*yy-xy*xy
    divisor=np.where(determinant>1e-7,determinant,1.)
    origin=center+((yy*bx-xy*by)+1j*(xx*by-xy*bx))/divisor
    radii=np.abs(flanks-origin[:,None])
    radius=radii.mean(axis=1)
    errors=np.abs(radii-radius[:,None])
    deviation=np.max(np.abs(np.abs(middle-origin[:,None])-radius[:,None]),axis=1)
    first=(pts[:,0]+pts[:,width])/2-origin
    last=(pts[:,-1]+pts[:,-width-1])/2-origin
    orientation=np.sign((enter*first.conjugate()).imag)
    tangent=orientation*1j
    sweep=angle(first,last)
    arc=(valid & (determinant>1e-7) & (radius>=4) & (sweep>=20) & (sweep<=145)
         & (angle(enter,tangent*first)<=15) & (angle(leave,tangent*last)<=15)
         & close_flanks(errors,deviation))
    return Counter(opportunities=int(valid.sum()), bearing=int(returned.sum()),
                   line=int(line.sum()), arc=int(arc.sum()), same_curve=int((line|arc).sum()))


def episodes(low, high, closed):
    """Count L–H–L triplets and windows in runs of at least three H's."""
    n=len(high)
    def mask(i):
        return i % n if closed else i
    centers=range(n) if closed else range(1,n-1)
    brief=sum(bool(high[i] and low[mask(i-1)] and low[mask(i+1)]) for i in centers)
    occupied=set()
    for i in centers:
        triplet=(mask(i-1),i,mask(i+1))
        if all(high[k] for k in triplet):
            occupied.update(triplet)
    return brief,len(centers),len(occupied)


def measure_map(job):
    path,meta,cache,version=job
    trace=path.read_bytes()
    key=hashlib.sha256(version+trace).hexdigest()
    cached=cache/(key+".json.gz")
    if cached.exists():
        chains=json.loads(gzip.decompress(cached.read_bytes()))
        for c in chains:
            c["data"]={int(s):a for s,a in c["data"].items()}
        return dict(**meta,chains=chains)
    doc=json.loads(trace)
    chains=[]
    for i,c in enumerate(doc["chains"]):
        curve=canonical_curve(c["points"],c["closed"])
        record={}
        for span in SCALES:
            result=activity(curve,span)
            if result is not None:
                record[span]=result
        if record:
            returns={s:excursions(curve,s) for s in (10,20)} if 10 in record else {}
            chains.append(dict(index=i,kind=c["kind"],closed=c["closed"],data=record,returns=returns))
    # A repeated map in two cohorts has the same measured geometry.
    tmp=cached.with_suffix("."+str(os.getpid())+".tmp")
    tmp.write_bytes(gzip.compress(json.dumps(chains,separators=(",",":")).encode(),compresslevel=1,mtime=0))
    tmp.replace(cached)
    return dict(**meta,chains=chains)


def jobs(directory, manifest=None):
    entries=read(directory/"index.json")
    result=[]
    norm=lambda p:Path(p).as_posix().casefold()
    authored={norm(m["path"]):m for m in read(manifest)["maps"] if m["unique"]} if manifest else None
    for entry in entries:
        if entry["status"]!="ok":
            continue
        name=norm(entry["path"])
        if authored is not None:
            if entry.get("group")!="hand" or name not in authored:
                continue
            metadata=authored[name]
            weight=metadata["weight"]
        else:
            weight=1
        result.append((directory/entry["file"],dict(name=entry.get("id",Path(entry["path"]).stem),
            seed=entry.get("user_seed"),land=entry.get("land"),sha256=entry["input_sha256"],theater=entry["theater"],weight=weight)))
    if not result or (authored is not None and len(result)!=len(authored)):
        raise ValueError(f"Incomplete manifest or empty cohort: {directory}")
    return result


def weighted_percentiles(values, weights, q):
    if not len(values):
        return [None]*len(q)
    order=np.argsort(values)
    values=np.asarray(values)[order]
    weight=np.cumsum(np.asarray(weights)[order])
    return [round(float(values[min(len(values)-1,np.searchsorted(weight,p*weight[-1]))]),3) for p in q]


def calibrate(rows):
    bounds={}
    for domain in ("shore","cliff"):
        for scale in SCALES:
            values=[];weights=[]
            for r in rows:
                for c in r["chains"]:
                    if c["kind"]==domain and scale in c["data"]:
                        v=c["data"][scale][0]
                        values.extend(v);weights.extend([r["weight"]]*len(v))
            bounds[domain,scale]=weighted_percentiles(values,weights,[.25,.75])
    return bounds


def aggregate(rows,bounds):
    output={}
    for domain in ("shore","cliff"):
        for scale in SCALES:
            low,high=bounds[domain,scale]
            counts,weighted=Counter(),Counter()
            map_values=[]
            for r in rows:
                unit=Counter(); contrasts=[]; fixed=[]; reverse=[]; levels=[]
                for c in r["chains"]:
                    if c["kind"]!=domain or scale not in c["data"]:
                        continue
                    v,back,departure=c["data"][scale]
                    v,back=np.asarray(v),np.asarray(back)
                    quiet,active=v<=low,v>=high
                    if low==high:  # An atom of the reference distribution cannot be both labels.
                        active=v>high
                    brief,triplets,sustained=episodes(quiet,active,c["closed"])
                    departure_trips = np.roll(quiet,1)&active&np.roll(quiet,-1)&departure
                    unit.update(dict(chains=1,windows=len(v),low=int(quiet.sum()),high=int(active.sum()),
                                triplets=triplets,low_high_low=brief,new_bearing=int(departure_trips.sum()),sustained_high=sustained))
                    bottom,top=np.percentile(v,(10,90))
                    contrasts.append(top-bottom);reverse.append(float(np.median(back)));levels.append(float(np.median(v)))
                    blocks=v[:6*(len(v)//6)].reshape(-1,6)
                    p10,p90=np.percentile(blocks,(10,90),axis=1)
                    fixed.append(float(np.median(p90-p10)))
                    if scale==10:
                        for span,t in c["returns"].items():
                            unit.update({f"middle{span}_{k}":val for k,val in t.items()})
                if contrasts:
                    counts.update(unit)
                    weighted.update({k:v*r["weight"] for k,v in unit.items()})
                    map_values.append(dict(map=r["name"],weight=r["weight"],counts=dict(unit),
                        contrast=float(np.median(contrasts)),fixed_six=float(np.median(fixed)),
                        reversal=float(np.median(reverse)),level=float(np.median(levels))))
            weights=[r["weight"] for r in map_values]
            denominators={"low":"windows","high":"windows","sustained_high":"windows","low_high_low":"triplets","new_bearing":"low_high_low"}
            if scale==10:
                for mid in (10,20):
                    denominators.update({f"middle{mid}_{k}":f"middle{mid}_opportunities" for k in ("line","arc","bearing","same_curve")})
            percentages={k:(round(100*weighted[k]/weighted[den],3) if weighted[den] else None)
                         for k,den in denominators.items()}
            # Preserve independent maps and their variation. Window percentages
            # pool legal length; contrast first summarizes each chain, then map.
            output[f"{domain}/{scale}"]=dict(maps=len(map_values),raw=counts,weighted=weighted,
                percent=percentages,rate_denominators=denominators,
                typical_map={k:weighted_percentiles([r[k] for r in map_values],weights,[.25,.5,.75])
                             for k in ("contrast","fixed_six","reversal","level")},per_map=map_values)
    return output


def markdown(result):
    rows=["# 长岸线与长悬崖的局部变化", "",
          "沿每条合法原生轮廓作约 1 格标准差平滑，再用跨 4 格的割线测切向。每隔约 1 格读取一次转角，"
          "对互不重叠的 8、10、12 格窗口累计转角绝对值，换算成每 10 格的度数。"
          "同一条轮廓固定行进方向和取窗起点，开放链在断口截止。每个尺度只纳入足以容纳 6 个完整窗口的链。",
          "", "低活动、高活动分别使用同种地形、同一尺度手工窗口的加权 P25 和 P75。"
          "加权仅用于汇总，gooeY_106、handama、Yugram 作品取三倍。地图、连续链和窗口数列的是实际样本。"
          "同链反差取活动的 P90−P10，每图先取其所有长链的中位数，再报地图之间的加权中位数。"
          "折返活动为总转角减去净转角绝对值，能够分辨单向持续弯曲和左右反复变化。",
          "", "| 图组 | 地形 | 窗长 | 地图 / 长链 / 窗口 | 手工低 / 高界 (°) | 同链反差 (°) | 典型活动 / 折返 (°) | 低 / 高窗口 | 低→高→低 | 短转后保持新方向 | 连续高窗口 |",
          "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    fmt=lambda v:"—" if v is None else f"{v:.2f}"
    for name,group in result["cohorts"].items():
        for key,m in group["measurements"].items():
            domain,scale=key.split("/")
            raw,p,typ=m["raw"],m["percent"],m["typical_map"]
            cells=[name,"水岸" if domain=="shore" else "悬崖",scale,
                f'{m["maps"]} / {raw.get("chains",0)} / {raw.get("windows",0)}',
                " / ".join(map(fmt,result["reference_thresholds"][key])),fmt(typ["contrast"][1]),
                f'{fmt(typ["level"][1])} / {fmt(typ["reversal"][1])}',
                f'{fmt(p["low"])}% / {fmt(p["high"])}%',fmt(p["low_high_low"])+"%",fmt(p["new_bearing"])+"%",fmt(p["sustained_high"])+"%"]
            rows.append("| "+" | ".join(cells)+" |")
    rows += ["", "低→高→低的分母为所有完整连续三窗，连续高窗口的分母为全部窗口，分子是至少三个相邻高窗口中的所有窗口。"
             "这里的“短”是单个活动窗口，两侧均安静。短转后保持新方向的分母仅为低→高→低三窗；两安静窗的整体方向差至少 30°，"
             "后一个安静窗口前、后半段必须各自向同一侧偏离原方向至少 25°。各列是观察量，不设置合格比例。", "",
             "## 转折后的走势", "",
             "在满足 10 格尺度长度条件的同一条链上，每约 5 格扫描 10、20 格的中心段，两边各保留 6 格肩部。"
             "恢复原方向要求中间相对入向至少转 30°，肩部方向差至多 15°。"
             "回到原直线额外要求两侧肩部互相外推时横向误差至多 1.25 格，中段显著偏离。回到原圆弧要求用两肩独立拟合的圆弧能预测出口切向，"
             "肩部间扫角在 20°～145°。两种位置恢复均要求肩部 RMS 至多 0.55 格、峰差至多 1 格，"
             "中间偏离至少 1.25 格且超过肩部峰差至少 0.65 格。未偏离的完整长直线或圆弧不会按“回来”计。"
             "窗口可重叠，同一实际弯段可能有多次可观察位置。分母为该中心段长度的有效窗口。",
             "", "| 图组 | 地形 | 中段格数 | 实际机会数 | 恢复原方向 | 回到原直线 | 回到原圆弧 | 回到任一走势 |",
             "|---|---|---:|---:|---:|---:|---:|---:|"]
    for name,g in result["cohorts"].items():
        for domain in ("shore","cliff"):
            m=g["measurements"][domain+"/10"]
            for mid in (10,20):
                prefix=f"middle{mid}_"
                cells=[name,"水岸" if domain=="shore" else "悬崖",str(mid),str(m["raw"].get(prefix+"opportunities",0))]
                cells += [fmt(m["percent"][prefix+k])+"%" for k in ("bearing","line","arc","same_curve")]
                rows.append("| "+" | ".join(cells)+" |")
    if result["matched_cohorts"]:
        rows+=["","## 同种子复核","","仅保留两批均成图、种子和地形选项一致的地图。下表采用 10 格尺度。"
               "等长反差将每条长链切成互不重叠的六窗组，依次取组内 P90−P10、每链及每图中位数，降低手工长链普遍较短对反差估计的影响。",
               "","| 图组 | 配对地图 | 地形 | 等长反差 (°) | 连续高窗 |","|---|---:|---|---:|---:|"]
        for pair in result["matched_cohorts"]:
            for tag,m in pair["measurements"].items():
                for domain in ("shore","cliff"):
                    detail=m[domain+"/10"]
                    rows.append(f"| {tag} | {len(pair['matched'])} | "+("岸" if domain=="shore" else "崖")
                                +f" | {fmt(detail['typical_map']['fixed_six'][1])} | {fmt(detail['percent']['sustained_high'])}% |")
    rows+=["", "JSON 保留所有分子、分母及每图摘要，同时给出地图间 P25/P50/P75 及统一六窗组的链内反差。"
           "手工全图库覆盖雪地与温和，温和子集和生成图使用同一套手工全图库阈值。"]
    return "\n".join(rows)+"\n"


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--hand-paths",type=Path,required=True)
    p.add_argument("--manifest",type=Path,required=True)
    p.add_argument("--cohort",nargs=2,metavar=("LABEL","PATHS"),action="append",default=[])
    p.add_argument("--output",type=Path,required=True,help="directory for activity.json, activity.md and per-map cache")
    p.add_argument("--jobs",type=int,default=3)
    args=p.parse_args()
    out=args.output
    cache=out/"cache"
    cache.mkdir(parents=True,exist_ok=True)
    code=hashlib.sha256(Path(__file__).read_bytes()+Path(__file__).with_name("ContourFits.py").read_bytes()).digest()
    inputs={"手工全图库":jobs(args.hand_paths,args.manifest)}
    for label,directory in args.cohort:
        if label in inputs or label=="手工温和":
            raise ValueError(f"Duplicate cohort: {label}")
        inputs[label]=jobs(Path(directory))
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        groups={label:list(pool.map(measure_map,[(path,m,cache,code) for path,m in refs],chunksize=3))
                for label,refs in inputs.items()}
    hand=groups.pop("手工全图库")
    bounds=calibrate(hand)
    groups={"手工全图库":hand,"手工温和":[r for r in hand if r["theater"]=="temperate"],**groups}
    result=dict(reference_thresholds={f"{d}/{s}":b for (d,s),b in bounds.items()},cohorts={},matched_cohorts=[])
    for label,cohort in groups.items():
        result["cohorts"][label]=dict(total_maps=len(cohort),weight_sum=sum(r["weight"] for r in cohort),
                                      measurements=aggregate(cohort,bounds))
    labels=[label for label,_ in args.cohort]
    for i,tag in enumerate(labels):
        for other in labels[i+1:]:
            two={name:{(r["name"],r["seed"],r["land"]):r for r in groups[name] if r["seed"] is not None}
                 for name in (tag,other)}
            shared=sorted(two[tag].keys() & two[other].keys())
            if shared:
                result["matched_cohorts"].append(dict(matched=shared,
                    measurements={name:aggregate([index[k] for k in shared],bounds) for name,index in two.items()}))
    (out/"activity.json").write_text(json.dumps(result,ensure_ascii=False,indent=1),encoding="utf8")
    (out/"activity.md").write_text(markdown(result),encoding="utf8")
    print(" ".join(f"{n}={len(g)}" for n,g in groups.items()))


if __name__=="__main__":
    main()
