"""Compare measured contours across independent maps and a pre-drawn generated cohort.

Consumes the per-map cache produced by CorpusLandforms. Keep the unit of
resampling at one map: hundreds of overlapping windows on a single coast
cannot supply hundreds of independent replications of that map.
"""
import argparse
from collections import Counter, defaultdict
from dataclasses import dataclass, replace
from datetime import datetime
import hashlib
from html import escape
import json
from pathlib import Path

import numpy as np

from CorpusLandforms import QA, normalized_path


def read(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


ROLE = {"shore":"普通水岸","cliff":"普通陆崖","transition":"岸崖转换","water_cliff":"涉水崖",
        "water_bridge":"桥岸","ramp":"斜坡开口","waterfall":"瀑口","high_bridge":"高架桥头"}
REGIONS = {"edge_connected":"通图界水体","interior_water":"内陆闭合水体","unknown":"水体归属未明"}
BANDS = {"":"全部面积","small":"小于 100 格","middle":"100～499 格","large":"至少 500 格"}
RINGS = {"island":"岛","water_basin":"水盆地","plateau":"高台","depression":"洼地"}
MODELS = {"line80":"近直线","arc80":"近圆弧","axis_line80":"完全沿轴的近直线",
          "corner80":"两臂折线","axis_corner80":"全程沿轴的直角",
          "beveled_axis_corner":"带一个原生倒角的轴向双臂（几何筛选）",
          "beveled_axis_corner80":"带一个原生倒角的轴向双臂（评分 ≥80）"}
DOMAINS = {"shore":"岸线","cliff":"崖线"}
TERRAIN = {"inland":"内陆","inland-water":"内陆水系","dry":"干地","ocean":"海洋","continent":"大陆","team-continent":"组队大陆",
           "archipelago":"群岛","islands":"列岛","island":"岛屿"}


@dataclass
class Sample:
    path: str
    weight: int
    theater: str
    terrain: str
    area: int
    data: dict
    layout: str = ""
    seed: int = -1
    authors: tuple = ()


def load_samples(base, batch, provisional=False):
    """Keep only deduplicated reference terrains and successful batch exports."""
    authored = {normalized_path(r["path"]):r for r in read(base/"manifest.json")["maps"] if r["unique"]}
    hand, generated = [], []
    for root, chosen, out in ((base,"hand",hand),(batch,"generated",generated)):
        if provisional and chosen=="generated":
            records=read(root/"batch.json")["records"]
            entries=[]
            for row in records:
                if row["status"]!="ok": continue
                path=Path(row["path"])
                ident=hashlib.sha256(path.as_posix().casefold().encode("utf-8")).hexdigest()[:20]+".json"
                if (root/"landform-cache"/ident).exists():
                    entries.append(dict(group="generated",status="ok",path=str(path),theater=row["theater"],file=ident))
        else:
            entries=read(root/"paths/index.json")
        for entry in entries:
            if entry["group"] != chosen:
                continue
            if entry["status"]!="ok":
                raise ValueError(f"Unmeasured input {entry['path']}: {entry['status']}")
            name = normalized_path(entry["path"])
            if chosen=="hand" and name not in authored:
                continue
            raw = root/"paths"/entry["file"]
            if chosen=="hand":
                m=authored[name]
                w,h=m["size"][2:]
                weight,terrain=m["weight"],""
            else:
                coords=read(raw)
                w,h=coords["width"],coords["height"]
                weight,terrain=1,""
            data=read(root/"landform-cache"/raw.name)["summary"]
            authors=tuple(m.get("authors",[])) if chosen=="hand" else ()
            out.append(Sample(entry["path"],weight,entry["theater"],terrain,(2*w-1)*h,data,authors=authors))
    if len(hand)!=len(authored) or not generated:
        raise ValueError("Missing independent authored maps or generated sample")
    return hand,generated


@dataclass
class Indicator:
    key: str
    section: str
    title: str
    numerator: tuple
    denominator: tuple
    factor: float
    unit: str


def indicators(samples):
    result=[]
    def add(key,section,title,num,den,factor=100,unit="%"):
        as_keys=lambda x: (x,) if isinstance(x,str) else tuple(x)
        result.append(Indicator(key,section,title,as_keys(num),as_keys(den),factor,unit))
    all_keys={k for sample in samples for k in sample.data["stats"]}
    for d in DOMAINS:
        prefix=f"length/{d}/"
        keys=sorted(k for k in all_keys if k.startswith(prefix))
        for k in keys:
            add(k,"岸崖组成",f"{DOMAINS[d]}中{ROLE.get(k.split('/')[-1],k)}的长度占比",k,keys)
        add("density/"+d,"地图面积标准化",DOMAINS[d]+"的可测长度",keys,"map/cells",10000,"格/万格")
        for k in keys:
            role=k.split("/")[-1]
            add(f"segments/{d}/{role}","连续段出现频次",f"{DOMAINS[d]}中连续{ROLE.get(role,role)}段数",
                f"hist_count:observed_run/{d}/{role}",keys,1000,"段/千格轮廓")

    waters=[f"waterbody/{kind}/ordinary_n" for kind in REGIONS]
    for kind,name in REGIONS.items():
        base=f"waterbody/{kind}/"
        add(base+"share","水面连通类型",name+"占全部短岸块",base+"ordinary_n",waters)
        for what,title in (("shift","短错位"),("corner","直角")):
            add(base+what,"水面连通类型",name+" / "+title,base+what+"_n",base+"ordinary_n")
        all_slots=[base+t for t in ("ordinary_n","long_41_n","long_42_n")]
        for slot in ("41","42"):
            add(base+slot,"水面连通类型",name+" / SHORE"+slot,base+"long_"+slot+"_n",all_slots)

    for d,domain in DOMAINS.items():
        for size in (10,20,30):
            base=f"macro/{d}/{size}/"
            for fit,title in MODELS.items():
                if size==10 and "corner" in fit: continue
                add(base+fit,"宏观轮廓",f"{domain} {size} 格 / {title}",base+fit,base+"windows")

    for k in range(3):
        add(f"channels/sections_{k}","成对窄水道",f"有 {k} 侧涉水崖的断面",f"channels/sections_{k}","channels/sections")
    moves=["both_still","one_moves","same_way","opposite"]
    move_keys=["channels/movement/"+k for k in moves]
    for k,name in zip(move_keys,["两岸同时保持位置","单岸横移","两岸同向横移","两岸反向横移"]):
        add(k,"成对窄水道",name,k,move_keys)
    add("channels/coverage","地图面积标准化","可测的成对窄水道段数","channels/segments","map/cells",10000,"段/万格")
    add("channels/per_map","地图覆盖率","至少有一段可测成对水道","present:channels/segments","map/one")
    add("fall/per_map","地图覆盖率","至少有一道可测完整瀑布","present:fall/complete_bodies","map/one")
    add("fall/density","地图面积标准化","可测的完整瀑布","fall/complete_bodies","map/cells",10000,"道/万格")
    add("fall/attached","瀑布主体与端口","两端均与崖体物理相接","fall/both_cliff_ends","fall/complete_bodies")
    add("fall/end_attachment","瀑布主体与端口","实际能证实的端口占完整瀑布两端","fall/verified_cliff_seams",
        ("fall/complete_bodies","fall/complete_bodies"))
    add("fall/front","瀑布主体与端口","两端相接的落水面占崖线加落水面的长度","fall/verified_front_length",
        ["fall/verified_front_length"]+sorted(k for k in all_keys if k.startswith("length/cliff/")))
    for side,title in (("upper","上游"),("lower","下游")):
        for band in ("0-10","10-30","30-60"):
            base=f"fall/{side}/{band}/"; where=f"{title} {band} 格 / "
            for what,label in (("shift","短错位"),("corner","直角")):
                add(base+what,"瀑口附近水岸",where+label,base+what+"_n",base+"ordinary_n")
            for slot in ("41","42"):
                add(base+slot,"瀑口附近长岸块",where+"SHORE"+slot,base+"long_"+slot+"_n",
                    [base+t for t in ("ordinary_n","long_41_n","long_42_n")])
            for role in ("shore","water_cliff","transition","water_bridge"):
                add(base+role,"瀑口附近岸线组成",where+ROLE[role]+"的长度占比",base+role+"_length",base+"length")
    for role,title in RINGS.items():
        add("rings/"+role+"/density","地图面积标准化","可验证完整闭环的"+title,"rings/"+role+"/n","map/cells",10000,"个/万格")
        add("rings/"+role+"/presence","地图覆盖率","至少有一个可验证完整闭环的"+title,
            "present:rings/"+role+"/n","map/one")
        for size,label in BANDS.items():
            base="rings/"+role+"/"+(size+"/" if size else "")
            for n,name in (("one","单矩形"),("two","双矩形并集")):
                add(base+n+"90","完整岛台与盆地",f"{title}（{label}） / {name}覆盖度 ≥90%",base+n+"90",base+"n")
        for size,label in list(BANDS.items())[1:]:
            add(f"rings/{role}/{size}/share","完整闭环的面积构成",f"{title}（{label}）占比",f"rings/{role}/{size}/n",
                f"rings/{role}/n")
    for d,roles in (("shore",("island","water_basin")),("cliff",("plateau","depression"))):
        add("rings/"+d+"/identified","完整闭环的可辨识度",DOMAINS[d]+"闭环可确定内外侧",
            ["rings/"+r+"/n" for r in roles],"rings/"+d+"/closed")
    return result


def term(m,key):
    if key=="map/cells": return m.area
    if key=="map/one": return 1
    if key.startswith("present:"): return int(m.data["stats"].get(key[8:],0)>0)
    if key.startswith("hist_count:"): return sum(m.data["hist"].get(key[11:],{}).values())
    return m.data["stats"].get(key,0)


def rounded(x):
    return round(float(x),5) if np.isfinite(x) else None


def cohort(samples, specs, replicates, seed):
    """Probability of drawing a map is uniform; put its original weight into each numerator/denominator once."""
    n=len(samples)
    terms={s for spec in specs for s in spec.numerator+spec.denominator}
    series={t:np.array([term(m,t) for m in samples],dtype=float) for t in terms}
    mat=lambda attr: np.stack([sum(series[t] for t in getattr(s,attr)) for s in specs],axis=1)
    a,b=mat("numerator"),mat("denominator")
    w=np.asarray([m.weight for m in samples]); factor=np.asarray([s.factor for s in specs])
    def divide(na,nb):
        with np.errstate(invalid="ignore",divide="ignore"):
            ra=na/nb*factor
            return np.where(nb>0,ra,np.nan)
    aw,bw=a*w[:,None],b*w[:,None]
    na,nb=aw.sum(axis=0),bw.sum(axis=0)
    rate=divide(na,nb); map_rates=divide(a,b)
    all_info=[]
    for j in range(len(specs)):
        ok=b[:,j]>0
        map_q=[]
        if np.any(ok):
            vals=np.repeat(map_rates[ok,j],w[ok])
            map_q=[rounded(q) for q in np.quantile(vals,(.25,.5,.75))]
        all_info.append(dict(value=rounded(rate[j]),numerator=rounded(na[j]),denominator=rounded(nb[j]),
                             maps=int(ok.sum()),positive_maps=int((a[:,j]>0).sum()),map_quartiles=map_q))
    boot=None
    if replicates:
        indices=np.random.default_rng(seed).multinomial(n,np.full(n,1/n),size=replicates)
        boot=divide(indices@aw,indices@bw)
    return all_info,boot


def hist_cohort(samples,keys):
    result={}
    for key in keys:
        pooled=Counter(); maps=0
        for row in samples:
            h=row.data["hist"].get(key,{})
            if h:
                maps+=1
                for k,v in h.items():
                    pooled[int(k)]+=v*row.weight
        if not pooled:
            result[key]=dict(n=0,maps=0,quartiles=[])
            continue
        values=sorted(pooled); counts=np.cumsum([pooled[k] for k in values])
        factor=.1 if key.endswith("_tenths") else 1
        q=[round(values[np.searchsorted(counts,counts[-1]*f)]*factor,3) for f in (.25,.5,.75,.9)]
        result[key]=dict(n=int(counts[-1]),maps=maps,quartiles=q)
    return result


def classify(hand, gen, delta, interval, unit):
    if hand["maps"]<8 or gen["maps"]<8 or interval is None: return "样本较少"
    if hand["positive_maps"]==gen["positive_maps"]==0: return "两组均未观察到"
    if gen["positive_maps"]<3 and hand["positive_maps"]<3: return "稀少事件"
    if unit!="%": return "计量见表"
    lo,hi=interval
    if abs(delta)>=5 and (lo>0 or hi<0): return "差异较大"
    lower,upper=sorted((hand["value"],gen["value"]))
    if upper>=2*lower and abs(delta)>=1 and (lo>0 or hi<0): return "相对差距明显"
    if max(abs(lo),abs(hi))<=3: return "接近"
    if lo>0 or hi<0: return "有方向差异"
    return "未分清"


def summarize(hand,gen,reps,size_check=None):
    size_check=size_check or []
    specs=indicators(hand+gen+size_check)
    groups={"hand":hand,"hand_temperate":[s for s in hand if s.theater=="temperate"],"generator":gen}
    groups["hand_snow"]=[s for s in hand if s.theater=="snow"]
    groups["hand_raw"]=[replace(s,weight=1) for s in hand]
    for label,condition in (("三位作者合计",lambda s:s.weight==3),("其他作者",lambda s:s.weight==1)):
        groups["author/"+label]=[replace(s,weight=1) for s in hand if condition(s)]
    for author in ("gooeY_106","handama","Yugram"):
        groups["author/"+author]=[replace(s,weight=1) for s in hand if any(a.casefold()==author.casefold() for a in s.authors)]
    if size_check:
        common={s.seed for s in size_check}&{s.seed for s in gen}
        if common:
            groups["size_check_paired"]=[s for s in size_check if s.seed in common]
            groups["main_paired"]=[s for s in gen if s.seed in common]
    for terrain in sorted({s.terrain for s in gen}):
        groups["terrain/"+terrain]=[s for s in gen if s.terrain==terrain]
    for layout in sorted({s.layout for s in gen}):
        groups["layout/"+layout]=[s for s in gen if s.layout==layout]
    by_group={}; boot={}
    for i,(label,samples) in enumerate(groups.items()):
        info,r=cohort(samples,specs,reps if label in ("hand","hand_temperate","generator") else 0,235137+i)
        by_group[label]=info
        if r is not None: boot[label]=r
    rows=[]
    for j,s in enumerate(specs):
        result=dict(id=s.key,section=s.section,title=s.title,unit=s.unit,groups={k:v[j] for k,v in by_group.items()})
        for ref in ("hand","hand_temperate"):
            a,b=result["groups"][ref],result["groups"]["generator"]
            contrast=boot["generator"][:,j]-boot[ref][:,j]
            observed=contrast[np.isfinite(contrast)]
            # Rare features may be missing in a replicate. Don't report 95% bounds if
            # more than 5% of the draws have zero denominator in either cohort.
            interval=[rounded(x) for x in np.quantile(observed,(.025,.975))] if len(observed)>=.95*reps else None
            delta=rounded(b['value']-a['value']) if a['value'] is not None and b['value'] is not None else None
            result[ref+"_comparison"]=dict(delta=delta,interval=interval,classification=classify(a,b,delta,interval,s.unit))
        rows.append(result)
    keys=sorted({k for row in hand+gen for k in row.data['hist']}|{"channels/banks_2_observed_length"})
    hist={label:hist_cohort(samples,keys) for label,samples in groups.items()}
    examples={}
    for group,members in groups.items():
        choices=defaultdict(list)
        for m in members:
            for k,item in m.data.get("examples",{}).items():
                choices[k].append(dict(map=m.path,terrain=m.terrain,**item))
        # A duplicate author weight never generates a duplicate exemplar.
        examples[group]={k:sorted(v,key=lambda o:-o.get("severity",o.get("area_gain",o.get("span",0))))[:5]
                         for k,v in choices.items()}
    return dict(map_counts={k:len(v) for k,v in groups.items()},replicates=reps,indicators=rows,
                distributions={k:{g:vals[k] for g,vals in hist.items()} for k in keys},examples=examples)


def hist_name(key):
    parts=key.split("/")
    if parts[0]=="macro":
        end={"line_score":"直线评分","arc_score":"圆弧评分","corner_score":"双臂折线评分",
             "normal_peak_tenths":"最大垂直偏离 / 格"}[parts[-1]]
        return f"{DOMAINS[parts[1]]} {parts[2]} 格 / "+end
    if parts[0]=="rings":
        field={"area":"面积 / 格","aspect_tenths":"包围盒长宽比","double_iou_pct":"双矩形覆盖度 / %",
               "single_iou_pct":"单矩形覆盖度 / %"}[parts[-1]]
        return RINGS[parts[1]]+"（"+BANDS[parts[2] if len(parts)==4 else ""]+"） / "+field
    if parts[0]=="observed_run":
        return f"{DOMAINS[parts[1]]}中的连续{ROLE.get(parts[-1],parts[-1])} / 格"
    if key=="bounded_shore_wet_shore": return "两端与普通岸相接的涉水崖 / 格"
    if key.startswith("channels/banks_"): return "连续 "+parts[-1].split("_")[1]+" 侧有崖的断面段长 / 格"
    return {"channels/width_tenths":"成对窄水道的水面宽度 / 格",
            "channels/projected_observed_length":"成对窄水道的投影段长 / 格",
            "fall/verified_front_width":"两端接崖的瀑布宽度 / 格"}.get(key,key)


def fmt(x, digits=2):
    if x is None: return "—"
    if x==int(x): return f"{int(x):,}"
    return f"{x:,.{digits}f}"


def html_table(headers, rows):
    cols="".join("<th>"+escape(str(s))+"</th>" for s in headers)
    body="".join("<tr>"+"".join("<td>"+escape(str(v))+"</td>" for v in row)+"</tr>" for row in rows)
    return "<div class=scroll><table><thead><tr>"+cols+"</tr></thead><tbody>"+body+"</tbody></table></div>"


def write_html(result,out):
    hist=result["distributions"];rows=result["indicators"];counts=result["map_counts"]
    planned=result.get("planned",counts["generator"])
    b=["<h1>随机批次中的悬崖、河道与岛台</h1>",
       f"<p>{counts['hand']} 个独立手工地形，其中温和 {counts['hand_temperate']} 个。生成对照为 {counts['generator']} 张独立成功导出图。指定作者的手工地形权重为 3，其他地图为 1。按分子和分母分别加权后合并。温和手工子集用于核对剧场差异。</p>",
       f"<p>主批次预先指定 {planned} 个种子。当前纳入的比例仅适用于成功生成且完成测量的地图。</p>",
       "<nav><a href='#rates'>逐项比例</a>　<a href='#dist'>长度、面积与评分分布</a>　<a href='#terrain'>各生成地形</a>　<a href='#method'>测量口径</a></nav>",
       "<h2 id='rates'>逐项比例与地图间波动</h2><p>变化方向统一取生成减手工。百分比指标的差值和区间单位为百分点。分母展示加权后的格长、块数、断面、窗口或闭环数，括号为实际有分母的独立地图数。分母为零记作“—”。</p>"]
    if result.get('provisional'):
        p=result['provisional']
        pending="、".join(str(n) for n in p['pending_seeds']) or "无"
        b.insert(1,f"<aside style='padding:14px 18px;background:#ffedb7'><strong>阶段性快照 · {escape(p['as_of'])}</strong><br>预抽 {planned} 张，已测量 {counts['generator']} 张，已失败 {p['failed']} 张；待生成种子 {pending}。迟返回的种子与当前成功样本可能不同，表中数值随最终批次更新。</aside>")
    elif "outcomes" in result:
        o=result["outcomes"]
        summary=f"本批提交 {planned} 个种子，产出并回读 {counts['generator']} 张；CLI 终审拒绝 {o['final_audit_rejected']} 张。"
        if o['cycle_stopped']:
            summary+=f"另有 {o['cycle_stopped']} 个种子在查明发生两态循环后停止。"
        if o['other']:
            summary+=f"其他未产出 {o['other']} 张。"
        b.insert(1,"<p><strong>"+summary+"</strong></p>")
    def denom(g):
        return f"{fmt(g['denominator'],1)} ({g['maps']})"
    sec=defaultdict(list)
    for m in rows: sec[m["section"]].append(m)
    for section,metrics in sec.items():
        lines=[]
        for m in metrics:
            info=m['groups']; h=info['hand'];t=info['hand_temperate'];g=info['generator'];c=m['hand_comparison']
            interval=c['interval']
            lines.append((m['title'],m['unit'],fmt(h['value']),fmt(t['value']),fmt(g['value']),fmt(c['delta']),
                          " ～ ".join(fmt(v) for v in interval) if interval else '—',denom(h),denom(g),c['classification']))
        b.append("<h3>"+escape(section)+"</h3>"+html_table(
            ("指标","单位","手工加权","仅温和手工","随机生成","差值","差值 95% 区间","手工分母 (图数)","生成分母 (图数)","全样本对照"),lines))
    if "main_paired" in counts:
        b.append(f"<h2>尺寸敏感性</h2><p>另取预定种子，在温和手工图面积分布抽到的尺寸上重复生成；下面只比较两种尺寸均成功的 {counts['main_paired']} 个相同种子。通过改变地图尺寸而引起的布局与河系变化都包括在内。</p>")
        for section,metrics in sec.items():
            ls=[]
            for m in metrics:
                info=m["groups"]; a=info["main_paired"]; z=info["size_check_paired"]
                ls.append((m["title"],m["unit"],fmt(info["hand_temperate"]["value"]),fmt(a["value"]),fmt(z["value"]),denom(a),denom(z)))
            b.append("<details><summary>"+escape(section)+"</summary>"+html_table(
                ("指标","单位","温和手工","相同种子 200×200","按手工尺寸重跑","标准尺寸分母 (图数)","对照尺寸分母 (图数)"),ls)+"</details>")
    b.append("<h2 id='dist'>所有已测量的分布</h2><p>共用同一分位数定义。每格显示下四分位、中位数、上四分位及 P90。样本量是对应分布的加权观测数。</p>")
    lines=[]
    for key,cohorts in hist.items():
        show=lambda g:" / ".join(fmt(n) for n in g["quartiles"]) or "—"
        h,t,g=(cohorts[k] for k in ("hand","hand_temperate","generator"))
        lines.append((hist_name(key),show(h),show(t),show(g),f"{h['n']:,} ({h['maps']})",f"{g['n']:,} ({g['maps']})"))
    b.append(html_table(("测量量","手工 P25 / P50 / P75 / P90","仅温和手工","随机生成","手工观测数 (图数)","生成观测数 (图数)"),lines))
    b.append("<h2 id='terrain'>各实际生成地形</h2><p>数字为该地形所有图合并后的值，括号为该项有可用分母的图数。较少见的单一地形供逐图核对。</p>")
    keys=[k for k in counts if k.startswith(("terrain/","layout/"))]
    heads=[("成图水系 " if k.startswith("terrain/") else "布局模式 ")+
           TERRAIN.get(k.split('/')[1],k.split('/')[1])+f"（{counts[k]}）" for k in keys]
    for section,metrics in sec.items():
        lines=[(m['title'],m['unit'])+tuple(fmt(m['groups'][k]['value'])+f" ({m['groups'][k]['maps']})" for k in keys) for m in metrics]
        b.append("<details><summary>"+escape(section)+"</summary>"+html_table(("指标","单位",*heads),lines)+"</details>")
    b.append("<h2>作者及剧场对照</h2><p>作者单列使用原始计数，雪地列沿用三倍作者权重。主表另列温和。每个单元格的分子、分母和有效地图数可在 JSON 查到。</p>")
    refs=["hand_raw","hand_snow"]+[k for k in counts if k.startswith("author/")]+["generator"]
    titles={"hand_raw":"手工等权","hand_snow":"手工雪地加权","generator":"生成全批"}
    heads=[titles.get(k,k.split("/")[-1])+f"（{counts[k]}）" for k in refs]
    for section,metrics in sec.items():
        lines=[(m['title'],m['unit'])+tuple(fmt(m['groups'][k]['value']) for k in refs) for m in metrics]
        b.append("<details><summary>"+escape(section)+"</summary>"+html_table(("指标","单位",*heads),lines)+"</details>")
    ex=[]
    for group,label in (("hand","手工"),("generator","生成")):
        for domain in DOMAINS:
            for model,name in (("line","直线"),("arc","圆弧"),("corner","两臂折线"),("beveled_axis_corner","原生倒角直角")):
                q=result["examples"][group].get(domain+"/"+model,[])
                if q:
                    p=q[0]
                    ex.append((label,DOMAINS[domain],name,Path(p["map"]).name,str(p["at"]),p["span"],fmt(p["score"]),fmt(p["severity"])))
    b.append("<h2>可回查的典型走势</h2><p>按相似度乘长度平方，每类列出一处实际坐标。极值受两组地图数影响。完整 JSON 每类保留五处独立地图样例。</p>"+
             html_table(("来源","轮廓","模型","地图","起点 X/Y","长度","相似度","严重度"),ex))
    b.append(f"""<h2 id='method'>测量口径与解读</h2><ul>
<li>在各样本组内独立等概率重抽整张地图 {result['replicates']:,} 次。每次保留地图本来的作者权重，计算两组差值的第 2.5 与 97.5 百分位。相邻窗口、同一瀑布的两岸及同一地图的闭环都随整图重抽。区间描述选图敏感性，未对大量并行指标作多重检验校正。</li>
<li>百分比“差异较大”要求绝对差值至少 5 个百分点且区间不跨零。差至少 1 点、两倍以上且区间不跨零的低频指标另标“相对差距明显”。在此前提下，区间完全落在 ±3 点内标“接近”。任一侧有分母的地图少于 8 张即标“样本较少”。稀少事件还应同时查看分子、原始地图数和各地形分母。双零只代表样本内未观察到。</li>
<li>所有轮廓按物理端口与同级水面测量，错接和缺块处截断。手工作品和生成器的可测完整度不同，面积标准化的“可测密度”也受断链和漏识别影响。每万格的分母取原图有效菱形格数 (2×宽−1)×高。</li>
<li>普通岸和涉水崖共同计入岸侧长度，崖侧长度单独作分母。斜坡含相对底部 +2 的中线。长岸块 41、42 分开报告，完整几何仍参与宏观走势和长度。</li>
<li>沿岸约每 5 格取 10、20、30 格窗，曲线拟合阈值 80。圆弧与直线类别可重叠。全轴直角须每步沿轴，原生倒角允许一个正交转角块的内斜边，两边各需约 10 格轴向支撑。</li>
<li>成对窄水道要求净距 4～20 格、同级湿面连续、两侧都为合法岸线并连续三条横断面，从两个坐标轴取断面。已识别水道包含狭海峡和河流。瀑布沿岸距离从原生瀑口上下游各自的接头起算。</li>
<li>完整岛台只采用能够辨认内外侧的简单闭环。面积按外圈包围格心数，单双矩形拟合取轴对齐矩形能达到的交并比下界，达到 90% 才计入。</li></ul>
<p><a href='{out.with_suffix(".json").name}'>分子、分母、逐图四分位数与各地形完整分布</a></p>""")
    css="""body{margin:24px auto;padding:12px 24px;max-width:1450px;background:#fbfaf6;color:#18392f;font:16px/1.6 'Microsoft YaHei',sans-serif}h1,h2,h3{line-height:1.3}h2{margin-top:36px;border-bottom:1px solid #bfd3c7}a{color:#006449}.scroll{overflow:auto;max-height:550px}table{border-collapse:collapse;width:100%;font-size:14px;font-variant-numeric:tabular-nums}th,td{border-bottom:1px solid #d9e1db;padding:5px 9px;text-align:right}th:first-child,td:first-child{text-align:left}th{background:#e0ede5;position:sticky;top:0}summary{cursor:pointer;margin:10px 0;font-weight:600}li{margin:.45em 0}"""
    out.write_text("<!doctype html><html lang='zh-CN'><meta charset='utf-8'><meta name='viewport' content='width=device-width, initial-scale=1'><title>随机地图地貌对照</title><style>"+css+"</style><main>"+"".join(b)+"</main></html>",encoding="utf-8")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--reference",type=Path,default=QA);p.add_argument("--batch",type=Path,default=QA/"generator-comparison")
    p.add_argument("--replicates",type=int,default=2000)
    p.add_argument("--size-check",type=Path,help="optional same-seed batch using dimensions sampled from reference maps")
    p.add_argument("--provisional",action="store_true",help="publish a separate timestamped snapshot from finished map caches")
    args=p.parse_args()
    if args.replicates<100: p.error("at least 100 map-level bootstrap replicates are required")
    hand,gen=load_samples(args.reference,args.batch,args.provisional)
    planned=apply_actual_terrain(args.batch,gen,args.provisional)
    size=[]
    if args.size_check:
        _,size=load_samples(args.reference,args.size_check)
        apply_actual_terrain(args.size_check,size)
    result=summarize(hand,gen,args.replicates,size)
    result['planned']=planned
    records=read(args.batch/"batch.json")["records"]
    rejected=[r for r in records if 'RESULT failed stage=final-audit' in (r.get('result') or '')]
    cycles=[r for r in records if r['status']!='ok' and 'cycle' in (str(r['status'])+' '+str(r.get('reason',''))).lower()]
    result['outcomes']=dict(completed=len(records),published=len(gen),final_audit_rejected=len(rejected),
                            cycle_stopped=len(cycles),other=len(records)-len(gen)-len(rejected)-len(cycles))
    stem="macro-comparison"
    if args.provisional:
        stem="provisional-macro"
        done={r["seed"] for r in records}
        result["provisional"]=dict(as_of=datetime.now().astimezone().isoformat(timespec="minutes"),
            pending_seeds=[r["seed"] for r in read(args.batch/"plan.json")["records"] if r["seed"] not in done],
            failed=sum(r["status"]!="ok" for r in records))
    write_html(result,args.batch/(stem+".html"))
    (args.batch/(stem+".json")).write_text(json.dumps(result,ensure_ascii=False,allow_nan=False),encoding="utf-8")
    print("compared",result["map_counts"],"metrics",len(result["indicators"]),"distributions",len(result["distributions"]))


def apply_actual_terrain(batch, gen, provisional=False):
    batch_log=read(batch/"batch.json")
    records=batch_log["records"]
    plan=read(batch/"plan.json")["records"]
    if len({r["seed"] for r in plan})!=len(plan) or (not provisional and sorted(r["seed"] for r in records)!=sorted(r["seed"] for r in plan)):
        raise ValueError("the planned independent seed list and finished batch must agree")
    metadata={normalized_path(r["path"]):r for r in records if r.get("status")=="ok" and r.get("path") and r.get("terrain")}
    if not provisional and len(gen)!=len(metadata):
        raise ValueError("successful generated maps and replay metadata differ in count")
    for row in gen:
        record=metadata[normalized_path(row.path)]
        row.terrain=record["terrain"]
        row.layout=record["land"]
        row.seed=record["seed"]
    return len(plan)


if __name__=="__main__":
    main()
