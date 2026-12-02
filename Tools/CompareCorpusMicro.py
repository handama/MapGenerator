"""Compare a fresh batch of generator maps with the measured hand-map corpus.

Ratios are ratios of weighted sums. Resampling units are separate maps; every
copy of a focused author's map carries the same 3x multiplier as its original.
Native shore ports and legal/unknown labels are supplied by CorpusShoreRhythm.
"""
import argparse
from collections import Counter, defaultdict
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
import hashlib
import html
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

# These matrix products run alongside the generator on the same workstation.
os.environ["OPENBLAS_NUM_THREADS"] = "1"
import numpy as np

from CorpusShoreRhythm import ACTIONS, SHIFTS, shore_blocks


ROOT = Path(__file__).resolve().parents[1] / "Release/HandMapCorpus"
SECTION_EVENTS = "水岸块与角组合"
SECTION_SPANS = "间距与横移"
SECTION_CHOICES = "直走 1～6 格后的实际选择"
SECTION_SHORE = "42 种普通岸块"
SECTION_WALL = "原生崖块与涉水崖"
SECTION_AUDIT = "原生审计覆盖"
ACTIONS_ZH = dict(straight="继续直走", offset="短错位块", two_corner_offset="双直角短台阶",
                  corner="其他确定转角", corner_unresolved="转角后续未见")


@dataclass
class Metric:
    id: str
    label: str
    section: str
    unit: str
    tolerance: float
    values: object
    quantile: float = 0


def pick(counts, keys=None):
    if keys is None:
        return sum(counts.values())
    return sum(counts.get(k, 0) for k in keys)


def ratio(metrics, code, label, section, unit, num, denom, tolerance=2):
    def values(row):
        c = row["counts"]
        n = pick(c.get(num[0], {}), num[1])
        d = pick(c.get(denom[0], {}), denom[1])
        return n, d
    metrics.append(Metric(code, label, section, unit, tolerance, values))


def incidence(metrics, code, label, section, family, slot, applicable_keys=None):
    def values(row):
        count=row['counts'].get(family,{})
        return int(count.get(slot,0)>0), int(pick(count,applicable_keys)>0)
    metrics.append(Metric(code, label, section, "%", 4, values))


def build_metrics(maps):
    rows = []
    events = ("events", None)
    length = ("lengths", None)
    shift = ("events", ("landward", "waterward"))
    turn = ("events", ("turn_water", "turn_land"))
    for code, title, num in [("offset", "短错位", shift), ("corner", "90° 转角", turn),
            ("straight", "直行", ("events", ("straight",))),
            ("waterward", "向水侧短错位", ("events", ("waterward",))),
            ("landward", "向陆侧短错位", ("events", ("landward",))),
            ("turn_water", "向水侧直角", ("events", ("turn_water",))),
            ("turn_land", "向陆侧直角", ("events", ("turn_land",)))]:
        ratio(rows, code+".pct", title+"占普通 1～40 岸块", SECTION_EVENTS, "%", num, events)
        ratio(rows, code+".per100", title+"个数／百格普通岸", SECTION_EVENTS, "/100格",
              num, length, tolerance=0.75)
    for code, label, bin_name, key in [
            ("stair", "反向双直角短台阶", "short_corner_pairs", "opposed"),
            ("nose", "同向双直角短方头", "short_corner_pairs", "same"),
            ("three", "连续三个直角的中角", "three_corner_clusters", "count"),
            ("isolated", "单独直角", "isolated_corners", "count"),
            ("long_arms", "两直臂均至少 8 格的直角", "long_arm_corner", "count")]:
        ratio(rows, "motif."+code+".per100", label+"个数／百格普通岸", SECTION_EVENTS, "/100格",
              (bin_name, (key,)), length, tolerance=0.35)
    for span in (6,10,15):
        group=f"offset_lookahead_{span}"
        ratio(rows, f"offset.next_in_{span}", f"入口后有完整可见的 {span} 格，其中再次出现短错位",
              SECTION_EVENTS, "%",(group,("yes",)),(group,None))
    ratio(rows, "offset.repeat", "保持航向的相邻短错位中连续向同侧偏移", SECTION_EVENTS,
          "%", ("offset_pairs", ("repeat",)), ("offset_pairs", None))
    ratio(rows, "offset.return", "保持航向的相邻短错位中向反侧收回", SECTION_EVENTS,
          "%", ("offset_pairs", ("return",)), ("offset_pairs", None))
    # The actual ordinary shore TMPs have two straight spans (1,2 grid cells)
    # and two 90-degree chords (sqrt(.5) and sqrt(4.5)). Separating the two
    # spans prevents an equal turn count from obscuring a texture difference.
    wide_straight=[str(i) for i in (1,2,3,9,10,11,17,18,19,25,26,27)]
    narrow_straight=[str(i) for i in (4,12,20,28)]
    narrow_turn=[str(i) for i in (7,8,15,16,23,24,31,32)]
    wide_turn=[str(i) for i in range(33,41)]
    ratio(rows,"straight.narrow","直行块中前进 1 格的短直块",SECTION_EVENTS,"%",
          ("slots",narrow_straight),("slots",narrow_straight+wide_straight))
    ratio(rows,"corner.narrow","直角块中端点相距 0.71 格的小转角",SECTION_EVENTS,"%",
          ("slots",narrow_turn),("slots",narrow_turn+wide_turn))
    for key,title in [('straight','进出同向且同线'),('offset','进出同向并侧移'),('corner','进出方向垂直')]:
        ratio(rows,"cliff.geometry."+key,"普通陆崖块中"+title+"的比例",SECTION_WALL,"%",
              ("cliff_geometry",(key,)),("cliff_geometry",None))
    for group, label in [("offset_interval", "相邻短错位入口沿岸间距"),
            ("offset_pair_gap_repeat", "同侧短错位间的直行净长"),
            ("offset_pair_gap_return", "反侧短错位间的直行净长"),
            ("corner_pair_gap_same", "同向直角间的直行净长"),
            ("corner_pair_gap_opposed", "反向直角间的直行净长"),
            ("lateral", "单块短错位的横移幅度")]:
        for q in (.25, .5, .75, .9):
            suffix = "p"+str(int(q*100))
            rows.append(Metric(group+"."+suffix, label+" "+suffix.upper(), SECTION_SPANS,
                               "格", 1, lambda m, g=group: m["counts"].get(g, {}), q))
    for n in range(1, 7):
        family = "decide_"+str(n)
        for action in ACTIONS:
            ratio(rows, f"decide.{n}.{action}", f"已直走 {n} 格 → "+ACTIONS_ZH[action],
                  SECTION_CHOICES, "%", (family, (action,)), (family, None))
        # On the mandatory 6-cell stop, this comparison conditions away
        # straight extensions in human maps and open-ended ambiguous corners.
        known_turns = ["offset", "two_corner_offset", "corner"]
        ratio(rows, f"decide.{n}.offset_among_resolved_changes",
              f"已直走 {n} 格且随后确定改向或侧移，其中短错位", SECTION_CHOICES, "%",
              (family, ("offset",)), (family, known_turns))
    for slot in map(str, range(1,43)):
        title = f"SHORE{int(slot):02d}"
        ratio(rows, f"shore.{slot}.pct", title+" 占全部普通岸块", SECTION_SHORE, "%",
              ("slots",(slot,)), ("slots",None), tolerance=0.6)
        ratio(rows, f"shore.{slot}.length_pct", title+" 占全部普通岸长", SECTION_SHORE, "%",
              ("slot_lengths",(slot,)), ("slot_lengths",None), tolerance=0.6)
        incidence(rows, f"shore.{slot}.presence", title+" 出现在有普通岸地图中的比例",
                  SECTION_SHORE,"slots",slot)
        if slot in ("41","42"):
            ratio(rows, f"shore.{slot}.per1000", title+" 个数／千块（频率单列）", SECTION_SHORE,
                  "/千块", ("slots",(slot,)), ("slots",None), tolerance=.5)
    # Compare physical tile slots separately for the bank and cliff viewpoints.
    # Shore 1..42 above already have their own native-bank denominator.
    for domain, view in [("shore","临水线"), ("cliff","崖线")]:
        name = "paths_"+domain+"_slots"
        lengths = "paths_"+domain+"_lengths"
        keys = sorted({key for m in maps for key in m["counts"].get(name,{})},
                      key=lambda s:(s.rsplit("/",1)[0],int(s.rsplit("/",1)[1])))
        for key in keys:
            family,slot = key.split("/")
            if family == "shore":
                continue
            family_keys = [k for k in keys if k.startswith(family+"/")]
            fam = {"cliff":"陆崖","ramp":"斜坡口","water_cliff":"涉水崖及接头",
                   "water_bridge":"桥岸","waterfall":"瀑口"}.get(family,family)
            label = f"{view} · {fam} {int(slot):02d}"
            ratio(rows, f"{domain}.{key}.share", label+" 占本轮廓块数", SECTION_WALL, "%",
                  (name,(key,)),(name,None),tolerance=.5)
            ratio(rows, f"{domain}.{key}.length", label+" 占本轮廓长度", SECTION_WALL, "%",
                  (lengths,(key,)),(lengths,None),tolerance=.5)
            ratio(rows, f"{domain}.{key}.within", label+" 占同类块数", SECTION_WALL, "%",
                  (name,(key,)),(name,family_keys),tolerance=1)
            incidence(rows, f"{domain}.{key}.presence", label+" 出现在有该类轮廓地图中的比例",
                      SECTION_WALL,name,key,family_keys)
    for key,label in [("valid","完整且局部合法"), ("rejected","完整但物理不合法"), ("incomplete","残缺或裁边")]:
        ratio(rows, "audit."+key, label+"占已识别锚点", SECTION_AUDIT, "%",
              ("native_coverage",(key,)), ("native_coverage",None))
    diagnostics=sorted({key for m in maps for key in m['counts'].get('native_diagnostics',{})})
    for key in diagnostics:
        ratio(rows,"diagnostic."+key,key+" 条数／千个已识别锚点",SECTION_AUDIT,
              "/千锚点",("native_diagnostics",(key,)),("native_coverage",None),tolerance=1)
    return rows


def number(x):
    return None if not np.isfinite(x) else round(float(x), 4)


def percentiles(values, quantiles, weights=None):
    """Weighted inverse empirical CDF (equivalent to map-level integer votes)."""
    ok = np.isfinite(values)
    if not ok.any():
        return [None]*len(quantiles)
    val = values[ok]
    idx = np.argsort(val, kind="stable")
    w = np.ones(len(idx)) if weights is None else weights[ok]
    cumulative = np.cumsum(w[idx])
    return [number(val[idx[min(len(idx)-1, np.searchsorted(cumulative, cumulative[-1]*q))]])
            for q in quantiles]


def divide(n, d, scale):
    return np.divide(n*scale, d, out=np.full_like(d, np.nan, dtype=float), where=d>0)


class Cohort:
    def __init__(self, maps, sample_count, rng):
        self.maps = maps
        self.weights = np.array([r["weight"] for r in maps], dtype=float)
        n = len(maps)
        self.draws = (rng.multinomial(n, np.full(n,1/n), size=sample_count)*self.weights
                      if sample_count and n else None)
        self.hist_cache = {}

    def measure(self, metric):
        if metric.quantile:
            return self.quantile(metric)
        totals = np.array([metric.values(m) for m in self.maps],dtype=float).reshape((-1,2))
        n,d = totals.T
        scale = 1000 if metric.unit.startswith("/千") else 100
        num,den = self.weights@totals
        val = number(scale*num/den) if den else None
        draws = None
        if self.draws is not None:
            draw_num,draw_den = (self.draws@totals).T
            draws = divide(draw_num,draw_den,scale)
        return self.describe(val,n,d,divide(n,d,scale)),draws

    def describe(self, value, n, d, map_values):
        return dict(value=value,num=number(self.weights@n),den=number(self.weights@d),
                    raw_num=number(n.sum()),raw_den=number(d.sum()),maps=int((d>0).sum()),
                    maps_with_numerator=int((n>0).sum()),
                    map_quartiles=percentiles(map_values,(.25,.5,.75),self.weights))

    def quantile(self, metric):
        # Four quantiles of one interval histogram reuse the same map draws.
        family = metric.id.rsplit(".",1)[0]
        if family not in self.hist_cache:
            hists=[metric.values(m) for m in self.maps]
            buckets=sorted({float(x) for h in hists for x in h})
            heights = np.zeros((len(hists),len(buckets)))
            index = {k:i for i,k in enumerate(buckets)}
            for i,h in enumerate(hists):
                for x,count in h.items():
                    heights[i,index[float(x)]]+=count
            cdf=np.cumsum(heights,axis=1)
            draws=self.draws@cdf if self.draws is not None else None
            self.hist_cache[family]=(np.array(buckets),cdf,self.weights@cdf,draws)
        bins,cdf,pooled,draws=self.hist_cache[family]
        if not len(bins):
            empty=dict(value=None,num=None,den=0,raw_num=None,raw_den=0,maps=0,
                       maps_with_numerator=None,map_quartiles=[None,None,None])
            return empty,None
        q=metric.quantile
        def read(values):
            totals=values[:,-1]
            idx=np.argmax(values>=q*totals[:,None],axis=1)
            return np.where(totals>0,bins[idx],np.nan)
        desc=self.describe(number(read(pooled[None,:])[0]), np.zeros(len(cdf)),
                           cdf[:,-1],read(cdf))
        desc.update(num=None,raw_num=None,maps_with_numerator=None)
        return desc,(None if draws is None else read(draws))


def effect(hand, gen, ci, threshold):
    if hand['value'] is None or gen['value'] is None:
        return '无可比观察'
    if min(hand['maps'],gen['maps']) < 8 or min(hand['raw_den'],gen['raw_den']) < 30:
        return '样本少'
    if ci[0] is None:
        return '证据不足'
    if ci[0] > threshold:
        return '明显较多'
    if ci[1] < -threshold:
        return '明显较少'
    if hand['value']==gen['value']==0:
        return '均为零'
    if ci[0] >= -threshold and ci[1] <= threshold:
        return '接近'
    if ci[0]>0 or ci[1]<0:
        return '有方向，幅度待定'
    return '尚难区分'


def pull(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def add_visibility_checks(maps, path_index):
    """Fixed horizons isolate gap rhythm from missing hand-map joins.

    A pair is observed even if a later block is bad, but its gap disappears
    from an ordinary pair histogram if the bad join occurs between the two.
    For these additional probabilities, every starting offset must have the
    very same minimum forward visibility, whether or not another offset occurs.
    """
    base=path_index.parent
    lookup={str(Path(row['path']).resolve()).casefold():base/row['file']
            for row in pull(path_index) if row['status']=='ok'}
    for m in maps:
        key=str(Path(m['path']).resolve()).casefold()
        counters={n:Counter() for n in (6,10,15)}
        geometry=Counter()
        for chain in pull(lookup[key])['chains']:
            if chain['kind']=='cliff':
                for piece in chain['pieces']:
                    if piece['kind']!='cliff':
                        continue
                    d=piece['enter'][0]^2
                    turn=(piece['exit'][0]-d)%4
                    a,b=chain['points'][piece['first']],chain['points'][piece['last']]
                    cross=(b[0]-a[0]) if d%2==0 else (b[1]-a[1])
                    if turn==0:
                        shape='offset' if cross else 'straight'
                    else:
                        shape='corner' if turn in (1,3) else 'reverse'
                    geometry[shape]+=1
            if chain['kind']!='shore':
                continue
            for pieces,closed in shore_blocks(chain):
                distance=0.
                offsets=[]
                for p in pieces:
                    if p.category in SHIFTS:
                        offsets.append(distance)
                    distance+=p.length
                for i,here in enumerate(offsets):
                    if i+1<len(offsets):
                        next_at=offsets[i+1]
                    elif closed and len(offsets)>1:
                        next_at=offsets[0]+distance
                    else:
                        next_at=float('inf')
                    ahead=distance if closed else distance-here
                    for span,h in counters.items():
                        if ahead+1e-8>=span:
                            h['yes' if next_at-here<=span+1e-8 else 'no']+=1
        for n,h in counters.items():
            m['counts'][f'offset_lookahead_{n}']=h
        m['counts']['cliff_geometry']=geometry


def form_of(map_path, by_path):
    path = str(Path(map_path).resolve()).casefold()
    return by_path.get(path, {})


def comparison(hand_maps, generated_maps, batch_records, resamples, size_maps=(),size_records=()):
    rng = np.random.default_rng(1803062)
    hand=Cohort(hand_maps, resamples,rng)
    generated=Cohort(generated_maps,resamples,rng)
    temperate=Cohort([m for m in hand_maps if m["theater"]=="temperate"],resamples,rng)
    subsets = {"手工等权":Cohort([dict(m,weight=1) for m in hand_maps],0,rng),
               "重点作者":Cohort([dict(m,weight=1) for m in hand_maps if m["weight"]==3],0,rng),
               "其他作者":Cohort([m for m in hand_maps if m["weight"]!=3],0,rng),
               "手工雪地":Cohort([m for m in hand_maps if m["theater"]=="snow"],0,rng)}
    for name in ("gooeY_106","handama","Yugram"):
        authored=[dict(m,weight=1) for m in hand_maps if name.casefold() in m.get("credited_authors",[])]
        if authored:
            subsets[name]=Cohort(authored,0,rng)
    by_path={str(Path(r['path']).resolve()).casefold():r for r in batch_records if r.get("path")}
    labels=defaultdict(list)
    for m in generated_maps:
        plan=form_of(m['path'],by_path)
        if batch_records and not plan:
            raise ValueError("missing terrain assignment: "+m['path'])
        for field,title in [('land','GUI类型'),('terrain','实际地形')]:
            if plan.get(field):
                labels[title+'/'+str(plan[field])].append(m)
    for label,items in labels.items():
        subsets[label]=Cohort(items,0,rng)
    pair=None
    if size_maps:
        # Use only same-seed pairs in which both configurations produced a map.
        # A different successful/failed subset must not be mistaken for a size effect.
        controls={str(Path(r['path']).resolve()).casefold():r for r in size_records}
        small={form_of(m['path'],controls)['seed']:m for m in size_maps}
        large={form_of(m['path'],by_path)['seed']:m for m in generated_maps}
        seeds=sorted(small.keys()&large.keys())
        subsets['尺寸复核全部成功图']=Cohort(size_maps,0,rng)
        if seeds:
            pair_seed=304801
            pair=(Cohort([large[s] for s in seeds],resamples,np.random.default_rng(pair_seed)),
                  Cohort([small[s] for s in seeds],resamples,np.random.default_rng(pair_seed)))
            subsets['配对200×200'],subsets['配对抽取尺寸']=pair
    groups=dict(hand=len(hand_maps),generated=len(generated_maps),temperate=len(temperate.maps),
                **{k:len(v.maps) for k,v in subsets.items()})
    coverage={k:dict(total=len(co.maps),
                     with_short_shore=sum(bool(sum(m['counts'].get('events',{}).values())) for m in co.maps),
                     with_cliff_contour=sum(bool(sum(m['counts'].get('paths_cliff_slots',{}).values()))
                                            for m in co.maps))
              for k,co in dict(hand=hand,generated=generated,temperate=temperate,**subsets).items()}
    rows=[]
    for metric in build_metrics(hand_maps+generated_maps):
        h,hd=hand.measure(metric)
        g,gd=generated.measure(metric)
        t,td=temperate.measure(metric)
        row=dict(id=metric.id,section=metric.section,label=metric.label,unit=metric.unit,
                 hand=h,generated=g,temperate=t)
        row['rare_group']=[name for name,summary in [('手工',h),('生成',g)]
                           if summary['maps_with_numerator'] is not None
                           and (summary['maps_with_numerator']<4 or summary['raw_num']<10)]
        for base,bootstrap,suffix in [(h,hd,''),(t,td,'_temperate')]:
            delta = (None if g['value'] is None or base['value'] is None
                     else number(g['value']-base['value']))
            ci = ([None,None] if gd is None or bootstrap is None
                  else percentiles(gd-bootstrap,(.025,.975)))
            relative=0.15*abs(base['value'] or 0)
            # For a high baseline percentage a pure 15% relative band can
            # call a sizeable 10-point change "close". Cap it at four points.
            threshold=round(max(metric.tolerance,min(4,relative) if metric.unit=="%" else relative),4)
            tag=effect(base,g,ci,threshold)
            row.update({k+suffix:v for k,v in dict(delta=delta,ci95=ci,tolerance=threshold).items()})
            row['class'+suffix]=tag
        sub={}; common_measure=[]
        for name,co in subsets.items():
            summary,draws=co.measure(metric)
            sub[name]=summary
            if name in ('配对200×200','配对抽取尺寸'):
                common_measure.append((summary,draws))
        row['subsets']=sub
        if pair:
            (large,ld),(small,sd)=common_measure
            delta=None if large['value'] is None or small['value'] is None else number(small['value']-large['value'])
            ci=([None,None] if ld is None or sd is None else percentiles(sd-ld,(.025,.975)))
            row["size_paired"]=dict(maps=len(pair[0].maps),delta=delta,ci95=ci)
        rows.append(row)
    return dict(schema=1, cohorts=groups,map_coverage=coverage,bootstrap=resamples,bootstrap_seed=1803062,
                units_of_resampling="independent maps within each cohort",
                contrast="generated minus author-weighted hand maps",rows=rows)


def fmt(value):
    return '—' if value is None else f'{value:,.2f}'.rstrip('0').rstrip('.')


def write_html(path,data):
    interim=data.get("snapshot")
    parts=["<!doctype html><html lang='zh'><meta charset='utf-8'><meta name='viewport' content='width=device-width, initial-scale=1'>",
           "<title>水岸及崖块逐项对照</title><style>body{font:16px/1.65 system-ui,sans-serif;max-width:1550px;margin:2em auto;padding:0 1em;color:#193c33;background:#fafbf6}h1,h2{line-height:1.25}thead{position:sticky;top:0;background:#e0e9df}table{border-collapse:collapse;width:100%;font-size:.87rem}th,td{text-align:right;padding:.28em .5em;border-bottom:1px solid #dce3dd}td:first-child,th:first-child{text-align:left}summary{cursor:pointer;font-weight:bold}tr:hover{background:#eaf2e8}.scroll{overflow:auto;max-height:38em}span{white-space:nowrap}a{color:#176751}</style>",
           "<main><h1>水岸及崖块逐项对照</h1>",
           f"<p>手工 {data['cohorts']['hand']} 张，温和手工 {data['cohorts']['temperate']} 张，"
           f"随机生成 {data['cohorts']['generated']} 张。三位指定作者的独立地形按 3 倍计权。数值为各图计数先加权求和后计算的比例或分位数。"
           "普通短岸指 01～40 号，长块 41 与 42 各自按千块计数，保持原生成频率。生成侧形状统计限成功导出的地图，抽样失败记录留在批次清单。</p>",
           "<p>差值为生成减手工，百分比之差单位为百分点。95% 区间分别对两组整图有放回抽样 "
           f"{data['bootstrap']:,} 次后取差值分位数。作者权重随原图保留。样本地图数是该指标有分母的图数。"
           "原始分子和分母合计、来源地图数、逐图指标的四分位及各地形分组结果见完整 JSON。"
           "间距会受断链影响，另列从每个短错位入口起拥有完整 6、10、15 格前方视野时再次观测到短错位的比例。</p>",
           "<p>“接近”表示整个差值区间位于实用容差内；“明显较多／少”表示整个区间越过容差。"
           "容差取手工值的 15% 和指标最小容差中较大者。百分比的容差上限为 4 个百分点，"
           "块数占比的最小容差为 0.5～2 个百分点，图上出现率为 4 个百分点，"
           "距离为 1 格，每百格频率为 0.35～0.75 次。每项的实际容差列在表内。"
           "任一组分母不足 30 或有观察的地图少于 8 张时标为样本少。任一组原始分子不足 10 或只出现在不足 4 张图时标注稀少。"
           "零观察表示在这个批次没有看到。多指标区间属于描述性比较。</p>"]
    subsets=list(data["rows"][0]["subsets"])
    if interim:
        parts.insert(2,"<p style='padding:.9em;background:#fff0bf;color:#523e07'><b>阶段样本 · 全批仍在运行</b>　"
                     +html.escape(interim['as_of'])+f"（北京时间），预抽 {interim['planned']} 个种子；"
                     f"{interim['ok']} 个已成功、{interim['failed']} 个已失败、{interim['pending']} 个尚无终态。"
                     f"本页只含 {interim['extracted']} 张已成功且有完整原生审计结果的地图，"
                     "长时间运行的种子可能改变最终分布。</p>")
    elif "batch_outcomes" in data:
        outcomes=data["batch_outcomes"]
        parts.insert(3,f"<p>正式批次预先抽取 <b>{outcomes['planned']}</b> 个种子。"
                     f"<b>{outcomes['ok']}</b> 个导出地图，{outcomes['failed']} 个由生成器终审拒绝，"
                     f"{outcomes['cycle_stopped']} 个经核验出现稳定循环而由试验停止。"
                     "形状统计使用实际导出的地图。每个指标的可观察分母另列。</p>")
    cover=data["map_coverage"]
    parts.append(f"<p>有可量普通短岸的地图为手工 {cover['hand']['with_short_shore']} 张与生成 "
                 f"{cover['generated']['with_short_shore']} 张；有合法崖线的分别为 "
                 f"{cover['hand']['with_cliff_contour']} 和 {cover['generated']['with_cliff_contour']} 张。</p>")
    parts.append("<p>生成图分组："+html.escape("、".join(k+" "+str(data['cohorts'][k])+" 张" for k in subsets if '/' in k))+"。</p>")
    core={"offset.per100","corner.per100","offset_interval.p50","offset_interval.p90",
          "offset.next_in_10","offset.return","motif.stair.per100","motif.nose.per100",
          "motif.three.per100","motif.isolated.per100","decide.5.offset",
          "decide.6.offset_among_resolved_changes","shore.41.per1000","shore.42.per1000"}
    parts.append("<h2>常用指标</h2><table><thead><tr><th>指标</th><th>加权手工</th><th>随机生成</th>"
                 "<th>差值区间（95%）</th><th>判断</th><th>仅与温和手工比较</th></tr></thead><tbody>")
    for r in data["rows"]:
        if r['id'] in core:
            cols=(r['label']+" ("+r['unit']+")",fmt(r['hand']['value']),fmt(r['generated']['value']),
                  " ～ ".join(fmt(v) for v in r['ci95']),r['class'],r['class_temperate'])
            parts.append("<tr>"+"".join("<td>"+html.escape(str(c))+"</td>" for c in cols)+"</tr>")
    parts.append("</tbody></table>")
    if "配对200×200" in subsets:
        parts.append(f"<p>尺寸复核汇报 {data['cohorts']['尺寸复核全部成功图']} 张成功的抽取尺寸图。"
                     f"其中 {data['cohorts']['配对200×200']} 个种子在原始 200×200 和抽取尺寸下均成功，"
                     "完整分组表并列这两组，JSON 附按同一种子整对重采样的差值区间。"
                     "此复核独立于主批分母。</p>")
    sections=list(dict.fromkeys(r['section'] for r in data['rows']))
    parts.append("<p>"+" · ".join(f"<a href='#section-{i}'>{html.escape(section)}</a>"
                                   for i,section in enumerate(sections))+"</p>")
    for i,section in enumerate(sections):
        rows=[r for r in data['rows'] if r['section']==section]
        parts.append(f"<h2 id='section-{i}'>"+html.escape(section)+"</h2>")
        if section==SECTION_EVENTS:
            parts.append("<p>两角之间只有直行块且净长至多 3 格即为短角对，同向角对形成方头，反向角对形成台阶。相邻角对可共享一个角。孤立角须看得到两侧变化，范围内均无邻角。</p>")
        elif section==SECTION_CHOICES:
            parts.append("<p>只在真实图块接头处选择下一块。直行起点及下一块都可见才入样本。手工图中的长直岸可合法入样，生成器执行六格上限。每档的最后一项把继续直行和后续未见的角从分母中扣除，使两组只在已确认出现变化的接头上比较短错位。</p>")
        elif section==SECTION_WALL:
            parts.append("<p>每个槽位在合法崖链或水岸链中分别计算出现次数、长度占比和同类内频率。涉水崖在两个视角量各自的轮廓，不将长度相加。斜坡按实际 +2 连线和代表侧翼计。</p>")
        elif section==SECTION_AUDIT:
            parts.append("<p>诊断条数按每千个已识别原生锚点列出，一个锚点或相邻地格可以触发多条诊断。此表用于追溯局部舍弃和素材覆盖，地形风格表只计算通过检查的连续段。</p>")
        parts.append("<div class='scroll'><table><thead><tr>"+"".join("<th>"+name+"</th>" for name in
                     ("指标","手工加权","生成","差值","95% 区间","容差","判断","手工温和","手工／生成原始分母","手工／生成图数"))
                     +"</tr></thead><tbody>")
        for r in rows:
            h,g,t=r['hand'],r['generated'],r['temperate']
            cols=[r['label']+" ("+r['unit']+")",fmt(h['value']),fmt(g['value']),fmt(r['delta']),
                  " ～ ".join(fmt(v) for v in r['ci95']),fmt(r['tolerance']),
                  r['class']+("（"+"/".join(r['rare_group'])+"稀少）" if r['rare_group'] else ""),
                  fmt(t['value']),
                  fmt(h['raw_den'])+" / "+fmt(g['raw_den']),str(h['maps'])+" / "+str(g['maps'])]
            parts.append("<tr>"+"".join("<td>"+html.escape(str(v))+"</td>" for v in cols)+"</tr>")
        parts.append("</tbody></table></div><details><summary>各生成地形与额外手工分组</summary><div class='scroll'><table><thead><tr><th>指标</th>"
                     +"".join("<th>"+html.escape(k)+"</th>" for k in subsets)+"</tr></thead><tbody>")
        for r in rows:
            parts.append("<tr><td>"+html.escape(r['label'])+"</td>"
                         +"".join("<td>"+fmt(r['subsets'][k]['value'])+"</td>" for k in subsets)+"</tr>")
        parts.append("</tbody></table></div></details>")
    result_file='provisional-micro.json' if interim else 'micro-comparison.json'
    generated_link="" if interim else "<a href='shore-rhythm.json'>生成逐图观测</a> · "
    parts.append(f"<p><a href='{result_file}'>逐项差值与复核数据</a> · "
                 "<a href='../shore-rhythm.json'>手工逐图观测</a> · "+generated_link+
                 "<a href='batch.json'>全部抽样记录与实际地形</a></p></main></html>")
    path.write_text("".join(parts),encoding="utf-8")


def current_snapshot(root,batch):
    """Analyse only hash-matched completed maps already extracted by the batch."""
    entries=[]
    with tempfile.TemporaryDirectory(dir=root) as tmpdir:
        tmp=Path(tmpdir)
        paths=tmp/'paths'
        paths.mkdir()
        for row in batch['records']:
            if row['status']!='ok':
                continue
            source=Path(row['path']).resolve()
            key=hashlib.sha256(source.as_posix().casefold().encode('utf-8')).hexdigest()[:20]+'.json'
            art=root/'paths'/key
            if not art.is_file():
                continue
            if pull(art)['input_sha256'].casefold()!=row['map_sha256'].casefold():
                raise ValueError(f"mismatched extraction for {source.name}")
            try:
                os.link(art,paths/key)
            except OSError:
                shutil.copyfile(art,paths/key)
            entries.append(dict(path=str(source),group='generated',status='ok',file=key))
        (paths/"index.json").write_text(json.dumps(entries,ensure_ascii=False),encoding='utf8')
        (tmp/"manifest.json").write_text('{"maps":[]}',encoding='utf8')
        subprocess.run([sys.executable,str(Path(__file__).with_name("CorpusShoreRhythm.py")),str(tmp)],
                       check=True)
        maps=pull(tmp/"shore-rhythm.json")["maps"]
        add_visibility_checks(maps,paths/"index.json")
    status=Counter(row['status'] for row in batch['records'])
    snapshot=dict(as_of=datetime.now(timezone(timedelta(hours=8))).strftime('%Y-%m-%d %H:%M'),
                  planned=batch['planned'],ok=status['ok'],failed=status['failed'],
                  pending=batch['planned']-len(batch['records']),extracted=len(maps))
    return maps,snapshot


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference",type=Path,default=ROOT/"shore-rhythm.json")
    parser.add_argument("--batch",type=Path,default=ROOT/"generator-comparison")
    parser.add_argument("--resamples",type=int,default=1500)
    parser.add_argument("--provisional",action="store_true",help="publish a separate, timestamped interim report")
    args=parser.parse_args()
    if args.resamples < 100:
        parser.error("--resamples must be at least 100")
    hand=[r for r in pull(args.reference)["maps"] if not r["generated"]]
    batch=pull(args.batch/"batch.json")
    records=batch["records"]
    if args.provisional:
        generated,snapshot=current_snapshot(args.batch,batch)
    else:
        generated=[r for r in pull(args.batch/"shore-rhythm.json")["maps"] if r["generated"]]
        add_visibility_checks(generated,args.batch/"paths/index.json")
        snapshot=None
    if not hand or not generated:
        raise ValueError("both study cohorts must have maps")
    credited={str(Path(r['path']).resolve()).casefold():[a.casefold() for a in r['authors']]
              for r in pull(args.reference.parent/"manifest.json")['maps'] if r['unique']}
    for m in hand:
        m['credited_authors']=credited[str(Path(m['path']).resolve()).casefold()]
    add_visibility_checks(hand,args.reference.parent/"paths/index.json")
    size_maps,size_records=[],[]
    size=args.batch/"size-check"
    if (size/"shore-rhythm.json").is_file():
        size_maps=[m for m in pull(size/"shore-rhythm.json")['maps'] if m['generated']]
        size_records=pull(size/"batch.json")['records']
        add_visibility_checks(size_maps,size/"paths/index.json")
    result=comparison(hand,generated,records,args.resamples,size_maps,size_records)
    basename="provisional-micro" if snapshot else "micro-comparison"
    if snapshot:
        result['snapshot']=snapshot
    else:
        outcomes=Counter(r["status"] for r in records)
        if len(records)!=batch['planned'] or outcomes['ok']!=len(generated):
            raise ValueError("formal report requires every planned seed to be accounted for")
        unexpected=set(outcomes)-{"ok","failed","cycle_stopped"}
        if unexpected:
            raise ValueError("unsupported final seed outcome(s): "+", ".join(sorted(unexpected)))
        result["batch_outcomes"]=dict(planned=batch['planned'],ok=outcomes['ok'],
                                      failed=outcomes['failed'],cycle_stopped=outcomes['cycle_stopped'])
    (args.batch/(basename+".json")).write_text(json.dumps(result,ensure_ascii=False,separators=(',',':'),allow_nan=False),
                                               encoding="utf-8")
    write_html(args.batch/(basename+".html"),result)
    print(result["cohorts"],len(result["rows"]),"metrics")


if __name__=="__main__":
    main()
