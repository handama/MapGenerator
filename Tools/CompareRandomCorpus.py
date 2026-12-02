"""Compare a pre-drawn release batch to hand maps and its paired size check.

The same seed may occur in the size experiment. Only the primary 200×200
run contributes to the main estimate. For the size sensitivity columns,
pool only the *same successful seeds* on both sides of the experiment.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import re
from statistics import median

from CorpusLandforms import merge
from CorpusShoreReport import table
from CorpusShoreRhythm import quantiles
from VerifyCorpusContours import longest_straight


def load(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def aggregate_batch(root, selected=None):
    batch = load(root / "batch.json")
    plan = load(root / "plan.json")["records"]
    planned = {r["seed"] for r in plan}
    observed = {r["seed"] for r in batch["records"]}
    if len(planned)!=len(plan) or planned!=observed or len(plan)!=len(batch["records"]):
        raise ValueError("incomplete or repeated seeds in "+str(root))
    success = {Path(r["path"]).resolve():r for r in batch["records"] if r["status"]=="ok"}
    micro = {Path(m["path"]).resolve():m for m in load(root / "shore-rhythm.json")["maps"]}
    paths = {Path(r["path"]).resolve():r for r in load(root/"paths/index.json")}
    if set(success)!=set(micro) or set(paths)!=set(success):
        raise ValueError("exported sources and analysed sources differ")
    sums = {}
    macro = []
    longest=0
    over=0
    for path,row in success.items():
        if selected is not None and row["seed"] not in selected:
            continue
        for key,values in micro[path]["counts"].items():
            sums.setdefault(key,Counter()).update(values)
        file=paths[path]["file"]
        summary=load(root/"landform-cache"/file)["summary"]
        macro.append(({"path":str(path)},summary,1))
        for chain in load(root/"paths"/file)["chains"]:
            if chain["kind"]=="shore":
                dist=longest_straight(chain["points"],chain["closed"])
                over+=int(dist>6)
                longest=max(longest,dist)
    return sums, merge(macro), {"chains_over_six":over,"longest_observed_shore":round(longest,4)}


def metrics(counts, macro):
    """Store rates using a physical denominator; absolute feature counts live in the source."""
    result={}
    def value(section,key,label,unit,v):
        result[key]=dict(section=section,label=label,unit=unit,value=v)
    def ratio(section,key,label,n,d,unit="%",scale=100):
        value(section,key,label,unit,scale*n/d if d else None)
    def q(section,key,label,hist,unit="格"):
        value(section,key,label,unit,hist.get("median") if hist else None)
    events=counts["events"];n=sum(events.values());length=sum(counts["lengths"].values())
    count_offset=events.get("waterward",0)+events.get("landward",0)
    count_corner=events.get("turn_water",0)+events.get("turn_land",0)
    for key,label,v in (("offset","短错位",count_offset),("corner","90° 转角",count_corner)):
        ratio("岸块与节奏",key+"_per100",label+"次数 / 百格岸线",v,length,"次/百格")
        ratio("岸块与节奏",key+"_pct",label+"块占比",v,n)
    iq=quantiles(counts.get("offset_interval",{}))
    value("岸块与节奏","offset_gap","相邻短错位间距中位数","格",iq[1] if iq else None)
    for typ,title in (("opposed","两次反向直角形成的短台阶"),("same","两次同向直角形成的短方头")):
        ratio("岸块与节奏","pair_"+typ,title,counts.get("short_corner_pairs",{}).get(typ,0),length,"次/百格")
    for s in ("41","42"):
        ratio("岸块与节奏","long"+s,"SHORE"+s+" 单独出现率",counts["slots"].get(s,0),sum(counts["slots"].values()),"次/千块",1000)
    t=macro["totals"];h=macro["distribution"]
    for domain,roles in (("shore",(("shore","普通岸"),("water_cliff","涉水崖"),("transition","岸崖过渡"))),
                         ("cliff",(("cliff","普通陆崖"),("ramp","斜坡开口"),("water_cliff","涉水崖")))):
        den=sum(v for k,v in t.items() if k.startswith("length/"+domain+"/"))
        domain_name="岸线" if domain=="shore" else "崖线"
        for role,role_name in roles:
            key=f"length/{domain}/{role}"
            ratio("岸崖构成",key,domain_name+"中"+role_name+"的长度占比",t.get(key,0),den)
        for span in (10,20,30):
            prefix=f"macro/{domain}/{span}/"
            for model,title in (("line80","直线"),("arc80","圆弧")):
                ratio("整体走势",prefix+model,f"{span} 格{domain_name}近似{title}",t.get(prefix+model,0),t.get(prefix+"windows",0))
    for side,name in (("upper","上游"),("lower","下游")):
        for band in ("0-10","10-30","30-60"):
            prefix=f"fall/{side}/{band}/"
            for typ,title in (("corner_n","直角"),("shift_n","短错位")):
                ratio("瀑布与河道",prefix+typ,f"瀑口{name}沿岸 {band} 格 · {title}",t.get(prefix+typ,0),t.get(prefix+"ordinary_n",0))
    q("瀑布与河道","channels/banks_1","单侧涉水崖持续断面的长度中位数",h.get("channels/banks_1_observed_length"))
    width=h.get("channels/width_tenths",{}).get("median")
    value("瀑布与河道","channels/width","配对窄水道岸距中位数","格",None if width is None else width/10)
    ratio("瀑布与河道","channels/double","双侧涉水崖占已识别窄水道断面",t.get("channels/sections_2",0),t.get("channels/sections",0))
    for role,name in (("island","岛屿"),("plateau","高台")):
        for model,title in (("one90","单矩形"),("two90","双矩形")):
            for band,label in (("",""),("/small","小型"),("/middle","中型"),("/large","大型")):
                key=f"rings/{role}{band}/"
                ratio("整体形状",key+model,label+name+" "+title+"拟合 ≥90%",t.get(key+model,0),t.get(key+"n",0))
    return result


def outcome(root):
    rows=load(root/"batch.json")["records"]
    def counts(group):
        success=[r for r in group if r["status"]=="ok"]
        rejected=sum(r["status"]!="ok" and (r.get("result") or "").startswith("RESULT failed") for r in group)
        reasons=Counter()
        for r in group:
            if r["status"]!="ok":
                if r["status"]=="cycle_stopped":
                    reason="岸线修形在两个状态间循环，确认重复后停止"
                else:
                    msg=r.get("result") or str(r.get("termination") or r.get("failure_kind") or f"exit {r.get('exit_code')}")
                    reason=re.split(r" at \(",msg.split("reason=")[-1])[0]
                    if reason=="shore_direction_length":
                        reason="岸线连续同向超过六格，CLI 终审拒绝"
                reasons[reason]+=1
        return dict(planned=len(group),passed=len(success),retried=sum(int(r["attempt"])>0 for r in success),
                    failed=len(group)-len(success),reasons=dict(reasons),
                    generator_rejections=rejected,other_terminations=len(group)-len(success)-rejected,
                    fallbacks=dict(Counter(r['fallback'] for r in success)),
                    realized=dict(Counter(r['terrain'] for r in success)))
    return counts(rows),{l:counts([r for r in rows if r["land"]==l]) for l in sorted({r["land"] for r in rows})}


def display(n):
    if n is None:
        return "—"
    return f"{n:.2f}".rstrip("0").rstrip(".")


def plot(rows, output):
    """A common 0..100 axis; the last two entries are restricted to small rings."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties
    font=FontProperties(fname="C:/Windows/Fonts/msyh.ttc")
    order=[
        ("offset_pct","短错位岸块"),("corner_pct","90° 转角岸块"),
        ("macro/shore/10/line80","10 格水岸近似直线"),("macro/cliff/10/line80","10 格悬崖近似直线"),
        ("length/shore/water_cliff","岸线中的涉水崖"),("length/cliff/ramp","崖线中的斜坡开口"),
        ("rings/island/small/two90","小岛接近双矩形"),("rings/plateau/small/two90","小高台接近双矩形")]
    lookup={r["key"]:r for r in rows}
    fig,ax=plt.subplots(figsize=(10.6,5.1),dpi=145)
    fig.set_facecolor("#fbfaf5");ax.set_facecolor("#fbfaf5")
    fig.subplots_adjust(left=.23,right=.90,top=.82,bottom=.14)
    fig.text(.045,.935,"手工地图与随机生成地图",fontproperties=font,fontsize=19,color="#203d35")
    fig.text(.045,.872,"同一行使用相同分母，单位为百分比。小岛与小高台的面积均小于 100 格。",fontproperties=font,fontsize=10,color="#526660")
    for i,(k,_) in enumerate(order):
        r=lookup[k];a=r["weighted"];b=r["random"]
        if a is not None and b is not None:
            ax.plot([a,b],[i,i],color="#a6b7ad",lw=2,zorder=2)
        ax.scatter([a],[i],marker="o",s=48,facecolor="#027868",label="手工作者加权" if i==0 else None,zorder=3)
        if b is not None:
            ax.scatter([b],[i],marker="D",s=36,facecolor="#b65c2b",label="随机生成主批" if i==0 else None,zorder=4)
        ax.text(101,i,f"{display(a)} / {display(b)}",va="center",fontsize=9,color="#3f5049")
    ax.set_yticks(range(len(order)),[s for _,s in order],fontproperties=font)
    ax.set_ylim(len(order)-.4,-.6);ax.set_xlim(0,100)
    ax.set_xticks(range(0,101,20),[str(n)+"%" for n in range(0,101,20)])
    ax.grid(axis="x",color="#d8e0d8",lw=.8);ax.tick_params(axis="both",length=0,pad=6)
    for spine in ax.spines.values(): spine.set_visible(False)
    ax.legend(loc="upper right",bbox_to_anchor=(1.04,1.26),ncol=2,prop=font,frameon=False)
    fig.savefig(output,bbox_inches="tight",facecolor=fig.get_facecolor())
    plt.close(fig)


def evidence_table(root):
    micro=load(root/"micro-comparison.json")["rows"]
    macro=load(root/"macro-comparison.json")["indicators"]
    items=[]
    for m in micro:
        if m["id"] in {"offset.per100","corner.per100","motif.stair.per100","motif.three.per100",
                       "offset.return","offset_interval.p50","offset_interval.p90","offset.next_in_10",
                       "decide.5.offset_among_resolved_changes","decide.6.offset_among_resolved_changes",
                       "cliff.geometry.straight","cliff.geometry.offset","shore.41.per1000","shore.42.per1000"}:
            items.append((m["class"],m["label"],m["unit"],m["hand"]["value"],m["generated"]["value"],m["ci95"]))
    for m in macro:
        if m["id"] in {"macro/shore/10/line80","macro/shore/20/line80","macro/cliff/10/line80",
                       "length/shore/water_cliff","length/cliff/ramp","length/cliff/water_cliff",
                       "rings/island/two90","rings/plateau/two90","channels/sections_1","fall/lower/10-30/corner"}:
            c=m["hand_comparison"]
            items.append((c["classification"],m["title"],m["unit"],m["groups"]["hand"]["value"],
                          m["groups"]["generator"]["value"],c["interval"]))
    rows=[[kind,label,unit,display(h),display(g),
           " 至 ".join(display(v) for v in ci) if ci else "—"] for kind,label,unit,h,g,ci in items]
    return ("<h2>哪些相近，哪些差异较大</h2><p>差值为生成减手工。95% 区间以整张地图重抽样，保留作者权重；"
            "每项实用容差、样本量及其余图块见两份全项报告。样本很少或区间太宽的项目单独标明。</p>"+
            table(["判读","观测量","单位","手工加权","随机生成","差值的 95% 区间"],rows))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study",type=Path)
    args=parser.parse_args()
    root=args.study/"generator-comparison";size_root=root/"size-check"
    hand=load(args.study/"shore-rhythm.json")["groups"]
    macro=load(args.study/"landforms.json")["cohorts"]
    base={g:metrics(hand[g]["counts"],macro[g]) for g in ("weighted","temperate")}
    def ids(folder):
        return {r["seed"] for r in load(folder/"batch.json")["records"] if r["status"]=="ok"}
    both=ids(root)&ids(size_root)
    for name,folder,selected in (("random",root,None),("paired_full",root,both),("paired_size",size_root,both)):
        mic,mac,check=aggregate_batch(folder,selected)
        base[name]=metrics(mic,mac)
        if name=="random":
            primary_integrity=check
    batch,by_land=outcome(root)
    small,by_small=outcome(size_root)
    names={"archipelago":"群岛","inland":"内陆","continent":"大岛屿","team-continent":"组队岛屿"}
    manifest=load(args.study/"manifest.json")["maps"]
    dimensions=[m["size"][2:] for m in manifest if m["unique"]]
    mainplan=load(root/"plan.json")
    sizes=load(size_root/"plan.json")["records"]
    rows=[]
    for k,item in base["weighted"].items():
        row=dict(key=k,section=item["section"],label=item["label"],unit=item["unit"])
        for cohort,vals in base.items():
            row[cohort]=vals[k]["value"]
        rows.append(row)
    info=dict(primary=batch,by_requested_land=by_land,paired_size_batch=small,paired_map_count=len(both),
              paired_seeds=sorted(both),release_check=primary_integrity,metrics=rows)
    (root/"overview.json").write_text(json.dumps(info,ensure_ascii=False,indent=1),encoding="utf8")
    plot(rows,root/"shape-comparison.png")
    body=["<h1>手工地图与随机生成地图的对照</h1>",
          f"<p>事先抽定 <b>{batch['planned']}</b> 个不同种子，其中 <b>{batch['passed']}</b> 张通过发布检查并导出。对照为 {len(dimensions)} 个独立手工地形，gooeY_106、handama、Yugram 作品按 3 倍计权。此前的两个示例种子独立存放。</p>",
          '<p><a href="micro-comparison.html">岸块、崖块与连续转角的全项对照</a>　<a href="macro-comparison.html">河谷、瀑布和宏观形状的全项对照</a>　<a href="overview.json">总表数据</a></p>',
          '<img src="shape-comparison.png" style="max-width:100%;height:auto" alt="手工与生成图的八项轮廓指标">',
          evidence_table(root),
          '<h2>这批地图怎样抽取</h2>',
          f"<p>批次种子 {mainplan['root_seed']}。每个种子调用正式 GUI 的随机地形与 11 项随机密度设置，温和剧场、200×200、8 位玩家。每个种子提交一次，允许 CLI 在内部重试。成功图中有 {batch['retried']} 张经过内部重试。下表按 GUI 抽到的地形模式分组，实际实现的地貌见逐图记录。</p>"]
    body.append(table(["随机地形","提交种子","成功地图","其中有内部重试","CLI 终审拒图","其他未产出"],[
        [names.get(l,l),d['planned'],d['passed'],d['retried'],d['generator_rejections'],d['other_terminations']] for l,d in by_land.items()]))
    fallback_names={'alternate-water':'调整水量','smaller-starting-area':'缩小起始区'}
    used=[f"{fallback_names.get(k,k)} {n} 张" for k,n in batch['fallbacks'].items() if k!='none']
    if used:
        body.append("<p>主批采用 CLI 最终交付的成图，成功样本中的备用方案包括"+"、".join(used)+"。分别记录在每图的 fallback 字段。</p>")
    if batch["reasons"]:
        body.append("<p>最终失败原因按种子计数。</p>"+table(["原因","种子数"],batch["reasons"].items()))
    proof=root/"verification/round-probe/recurrence-proof.json"
    if proof.exists():
        cases=load(proof)["cases"]
        body.append(f'<p>对 {len(cases)} 个未结束的种子按原参数重放，逐轮比对地图和岸块连接，发现修掉一段七格直岸就会在另一处重新形成七格直岸。每个种子都在两种状态间重复，已按循环停止单列。群岛只有 {by_land["archipelago"]["passed"]}/{by_land["archipelago"]["planned"]} 张交付，群岛分组的统计尤其容易受此影响。<a href="verification/round-probe/recurrence-proof.json">查看逐种子循环证据</a></p>')
    body.append(f"<p>在 {batch['passed']} 张成功图的可追踪原生岸线上，最长连续同向为 {display(primary_integrity['longest_observed_shore'])} 格，超过 6 格的链有 {primary_integrity['chains_over_six']} 条。手工地图有不完整拼法，所有走势在断口处截断。</p>")
    limit=load(root/"shore-limit-sensitivity.json")["weighted"]
    body.append("<h2>统一按六格上限复核水岸</h2><p>在原来的手工地图窗口中，剔除与任何一段超过六格的连续直岸有重叠的窗口。其余窗口保留原采样位置、平滑和权重。这样可以比较两边都满足六格上限的岸段，观察能否用许多小转折延续同一走势。下列比例为几何拟合评分达到 80 的窗口占比。</p>")
    extra=[]
    for span in (10,20,30):
        for key,label in (("line80","直线"),("arc80","圆弧")):
            def share(tag):
                prefix=f"{span}/{tag}/"
                return display(100*limit[prefix+key]/limit[prefix+"windows"])
            extra.append([span,label,share('all'),share('under_cap'),limit[f"{span}/under_cap/windows"],
                          display(base['random'][f"macro/shore/{span}/{key}"]['value'])])
    body.append(table(["窗口/格","走势","手工原样 %","手工剔除长直段后 %","保留的加权窗口","随机主批 %"],extra))
    if (root/"verification/shore42-hard-rule.json").exists():
        body.append('<p>41、42 号长岸块单列。42 号前进 3 格、横移 6 格，当前规则按两个端口的直线距离计为 6.708 格。用 handama 的《东线战场》回读，检查器在 (19,178) 对这块本身报了超过六格。<a href="verification/shore42-hard-rule.png">查看原图与端口连线</a>　<a href="verification/shore42-hard-rule.json">原生审计记录</a></p>')
    body.append("<h2>同种子尺寸复核</h2>")
    areas=[w*h for w,h in dimensions]
    body.append(f"<p>手工地图标称宽×高的中位数为 {median(areas):,.0f}，达到主批 40,000 的有 {sum(a>=40000 for a in areas)} 张。预先取主批第 1、4、7 … 46 号共 {small['planned']} 个种子，每个种子只改长宽。长宽从温和手工库按作者权重分为 16 个面积分位组，每组抽一对原图尺寸。其余参数逐项保留。</p>")
    body.append(f"<p>手工尺寸组成功 {small['passed']}/{small['planned']} 张，与 200×200 同时成功的有 {len(both)} 对。下面最后两列仅比较这 {len(both)} 对的相同种子。斜坡密度、玩家数和起始区大小仍是主批设置。矩形近似的比例只对内外侧可判明的完整闭环计算。空分母显示为“—”。</p>")
    if small["reasons"]:
        body.append(table(["尺寸复核中的失败原因","种子数"],small["reasons"].items()))
    for section in dict.fromkeys(r['section'] for r in rows):
        body.append("<h2>"+section+"</h2>")
        body.append(table(["指标","单位","手工加权","仅温和手工","随机主批","配对 200×200","配对手工尺寸"],
                    [[r["label"],r["unit"]]+[display(r[k]) for k in base] for r in rows if r["section"]==section]))
    body.append('<p><a href="plan.json">预抽种子与密度</a>　<a href="batch.json">全部生成结果</a>　<a href="size-check/batch.json">尺寸复核结果</a>　<a href="../authors.md">手工作者匹配</a>　<a href="../index.html">原始手工语料与四张示例</a></p>')
    css='body{max-width:1180px;margin:32px auto;padding:0 22px 50px;background:#fafaf6;color:#1b352e;font:16px/1.65 "Microsoft YaHei",sans-serif}h1{font-size:32px}h2{margin-top:34px;border-bottom:1px solid #bdccc4}table{border-collapse:collapse;width:100%;font-size:14px;font-variant-numeric:tabular-nums}td,th{text-align:right;border-bottom:1px solid #d6ded8;padding:5px 8px}td:first-child,th:first-child{text-align:left}th{background:#e0ebe4}.scroll{overflow:auto}a{color:#005c48}'
    (root/"index.html").write_text('<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>随机批次地形对照</title><style>'+css+'</style><main>'+''.join(body)+'</main></html>',encoding='utf8')


if __name__=="__main__":
    main()
