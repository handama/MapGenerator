"""Audit paired native exports and the actual station intervals of a labelled gallery.

Use --maps for one accepted export directory at a time, then --pair on the
two outputs. Count each deduplicated physical site once. Rotation of a closed
path's serializer seam does not create extra support for a photographed reach.
"""
import argparse
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

from ContourFits import Contour, actionable_matches
from CorpusLandforms import macro
from CorpusShoreRhythm import observe, shore_blocks
from MeasureShoreRuns import directed_summary


def read(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def compact(hit):
    return {k: v for k, v in hit.items() if k not in ("fit", "native_trace")}


def audit_map(args):
    directory, record = args
    doc = read(directory / record["file"])
    lengths, short, rhythm = Counter(), Counter(), defaultdict(Counter)
    hits = []
    for index, chain in enumerate(doc["chains"]):
        kind = chain["kind"]
        curve = Contour(chain["points"], chain["closed"])
        if curve.length >= 10 - 1e-8:
            lengths[kind] += curve.length
            hits.extend(dict(chain=index, terrain=kind, **compact(hit))
                        for hit in actionable_matches(curve))
            # Exactly the corpus window placements and 80-point fits, independent
            # of the revised site decision. Histograms here are pooled per map.
            macro(chain, short, defaultdict(Counter), {})
        if kind == "shore":
            for block, closed in shore_blocks(chain):
                observe(block, closed, rhythm, {})
    regions = {k: rhythm[k] for k in ("short_corner_pairs", "three_corner_clusters", "events")}
    return dict(id=record["id"], seed=record["user_seed"], cohort=record["cohort"], land=record["land"],
                parameters=record.get("parameters"), sha256=record["input_sha256"],
                traced_cells=dict(lengths), short_windows=short,
                ordinary_shore=regions, directed_runs=directed_summary(doc["chains"]),
                sites=sorted(hits, key=lambda h: -h["severity"]))


def totals(rows):
    amount, window, pairs, types = Counter(), Counter(), Counter(), Counter()
    for row in rows:
        amount["cells"] += sum(row["traced_cells"].values())
        window.update(row["short_windows"])
        shore = row["ordinary_shore"]
        pairs.update(shore["short_corner_pairs"])
        pairs["three_corner_clusters"] += shore["three_corner_clusters"].get("count", 0)
        pairs["ordinary_shore_pieces"] += sum(shore["events"].values())
        for site in row["sites"]:
            amount["sites"] += 1
            amount["severity"] += site["severity"]
            types[f'{site["terrain"]}/{site["model"]}'] += 1
    cells = amount["cells"]
    directed={}
    if rows and all("directed_runs" in row for row in rows):
        for kind in ("shore","cliff"):
            views=[row["directed_runs"][kind] for row in rows]
            directed[kind]=dict(maximum=max(v["maximum"] for v in views),over_six=sum(v["over_six"] for v in views),
                                maps_over_six=sum(v["over_six"]>0 for v in views))
    return dict(maps=len(rows), sites=amount["sites"], severity=round(amount["severity"], 2),
                traced_cells=round(cells, 3),
                sites_per_1000=1000*amount["sites"]/cells if cells else None,
                severity_per_1000=1000*amount["severity"]/cells if cells else None,
                site_types=types, short_windows=window, ordinary_shore=pairs,directed_runs=directed)


def paired(before, after, reduction_goal=50.):
    if not 0<=reduction_goal<100:
        raise ValueError("Required percentage reduction must be at least 0 and less than 100")
    old = {r["id"]: r for r in before}
    new = {r["id"]: r for r in after}
    if len(old)!=len(before) or len(new)!=len(after):
        raise ValueError("A native map was listed twice")
    shared = sorted(old.keys() & new.keys())
    for key in shared:
        if any(old[key].get(field) != new[key].get(field) for field in ("seed", "land", "cohort", "parameters")):
            raise ValueError(f"Inconsistent map pairing for {key}")
    def comparison(keys):
        a, b = (totals([side[k] for k in keys]) for side in (old, new))
        reduction = {name: (100*(1-b[name]/a[name]) if a[name] else None)
                     for name in ("sites", "severity", "sites_per_1000", "severity_per_1000")}
        goal = (reduction["sites"]>reduction_goal and reduction["severity"]>reduction_goal if a["sites"] else None)
        directed=all(not v["over_six"] for v in b["directed_runs"].values()) if b["directed_runs"] else None
        return dict(ids=keys, before=a, after=b, reduction_percent=reduction,
                    required_reduction_percent_exclusive=reduction_goal, contour_reduction_met=goal,
                    shore_and_cliff_at_most_six=directed,contour_acceptance=bool(goal and directed))
    cohorts = sorted({old[key]["cohort"] for key in shared})
    candidate=totals(after)["directed_runs"]
    return dict(all_paired=comparison(shared),candidate_directed_runs=candidate,
                by_cohort={c:comparison([k for k in shared if old[k]["cohort"]==c]) for c in cohorts},
                by_map={k:comparison([k]) for k in shared}, old_only=sorted(old.keys()-new.keys()),
                new_only={k:totals([new[k]]) for k in sorted(new.keys()-old.keys())})


def paired_markdown(result):
    all_maps = result["all_paired"]
    text = ["# 成图原生轮廓的成对复量", "",
            f"共有 {len(all_maps['ids'])} 张地图在两个版本均成功回读。每对使用相同种子、尺寸与地形参数。"
            "下表从成图的合法水岸、悬崖和坡口上测量可处理地点，严重度按相似度分数乘完整长度的平方计算。"
            "每千格指标按各图可容纳 10 格窗口的连续轮廓长度合并计算。", "",
            "| 项目 | 旧版 | 新版 | 降幅 |", "|---|---:|---:|---:|"]
    for field, label in (("sites","地点数"), ("severity","严重度"),
                         ("sites_per_1000","每千格地点数"), ("severity_per_1000","每千格严重度")):
        old, new = all_maps["before"][field], all_maps["after"][field]
        delta = all_maps["reduction_percent"][field]
        change = f"{delta:.1f}%" if delta is not None else "无旧版分母"
        text.append(f"| {label} | {old:,.3f} | {new:,.3f} | {change} |")
    goal=all_maps["contour_reduction_met"]
    target=all_maps["required_reduction_percent_exclusive"]
    directed=all_maps["after"]["directed_runs"]
    length_text=("新版同向岸段与崖段最长分别为 "
                 + "、".join(f'{directed[k]["maximum"]:.2f} 格（超出 6 格有 {directed[k]["over_six"]} 段）'
                            for k in ("shore","cliff"))+"。" if directed else "这份输入缺少完整的同向岸段或崖段结果。")
    text += ["", {True:f"这批地点数和总严重度均下降超过 {target:g}%。",
                  False:f"这批未达到地点数和总严重度均下降超过 {target:g}% 的目标。",
                  None:"旧版没有地点，无法估计降幅。"}[goal]+length_text,
             "", "## 逐种子", "", "| 编号 | 旧版地点 | 新版地点 | 旧版严重度 | 新版严重度 |",
             "|---|---:|---:|---:|---:|"]
    for key, row in result["by_map"].items():
        old, new = row["before"], row["after"]
        text.append(f"| {key} | {old['sites']} | {new['sites']} | {old['severity']:,.1f} | {new['severity']:,.1f} |")
    text += ["", "仅旧版成图为 " + ("、".join(result["old_only"]) or "零张") + "。仅新版成图为 "
             + ("、".join(result["new_only"]) or "零张") + "。", "",
             "## 10～30 格的局部形状", "",
             "同一条轮廓每约五格放置一个窗口。分子为达到 80 分的窗口数，一处可以同时符合多个模型。"
             "闭合链跨起点连续，开放链在合法接口终止处截断。", "",
             "| 地形与尺度 | 有效窗口 旧 → 新 | 直线 旧 → 新 | 圆弧 旧 → 新 | 硬折观测 旧 → 新 |",
             "|---|---:|---:|---:|---:|"]
    for domain, label in (("shore","水岸"),("cliff","悬崖")):
        for size in (10,20,30):
            base = f"macro/{domain}/{size}/"
            cells = []
            for metric in ("windows","line80","arc80","corner80"):
                if metric=="corner80" and size==10:
                    cells.append("两臂不足 20 格")
                    continue
                cells.append(" → ".join(str(all_maps[s]["short_windows"].get(base+metric,0))
                                        for s in ("before","after")))
            text.append(f"| {label} {size} 格 | " + " | ".join(cells) + " |")
    text += ["", "## 普通岸块的连续折角", "",
             "两拐之间至多有 3 格直岸。41/42 及非普通岸块在统计时分段，指标不会跨越这些接口。"
             "三连拐与双拐有重叠，每千块频率按有效普通岸块总数计算。", "",
             "| 类型 | 旧版组数 | 新版组数 | 每千块频率 旧 → 新 |", "|---|---:|---:|---:|"]
    a, b = (all_maps[side]["ordinary_shore"] for side in ("before","after"))
    for key, label in (("opposed","反向双拐"),("same","同向双拐"),("three_corner_clusters","三连拐")):
        count = [s.get(key,0) for s in (a,b)]
        rates = [f'{1000*s.get(key,0)/s["ordinary_shore_pieces"]:.1f}' if s["ordinary_shore_pieces"] else "无分母"
                 for s in (a,b)]
        text.append(f"| {label} | {count[0]} | {count[1]} | {' → '.join(rates)} |")
    return "\n".join(text) + "\n"


def gallery(directory):
    """Report measured overlaps in cells, rather than a hit anywhere on the map."""
    rows = []
    for ex in read(directory / "examples.json"):
        doc = read(directory.parent / "paths" / ex["chain_file"])
        if doc["input_sha256"].lower() != ex["source_sha256"].lower():
            raise ValueError(f"Marked gallery example {ex['id']} has changed source terrain")
        chain = doc["chains"][ex["chain"]]
        curve = Contour(chain["points"], chain["closed"])
        start, end = ex["start"], ex["start"] + ex["span"]
        def overlap(hit):
            a = hit["station"]
            reach = hit.get("station_span", hit["span"])
            shifts = (-curve.length, 0, curve.length) if curve.closed else (0,)
            return round(sum(max(0, min(a+s+reach, end)-max(a+s, start)) for s in shifts), 3)
        hits = []
        for hit in actionable_matches(curve):
            share = overlap(hit)
            if share > .001:
                item = dict(**compact(hit), overlap_cells=share, overlap_fraction=share/ex["span"])
                for ev in item.get("supporting_evidence", []):
                    ev["overlap_cells"] = overlap(ev)
                hits.append(item)
        rows.append(dict(id=ex["id"], map=ex["map"], chain=ex["chain"], start=start,
                         span=ex["span"], marked_ends=[ex["native"][0], ex["native"][-1]], hits=hits))
    return rows


def main():
    p = argparse.ArgumentParser(description=__doc__)
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument("--maps", type=Path, help="native paths/ containing index.json")
    mode.add_argument("--pair", type=Path, nargs=2, metavar=("OLD", "NEW"))
    mode.add_argument("--gallery", type=Path)
    p.add_argument("--jobs", type=int, default=3)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--markdown", type=Path, help="human-readable summary when running --pair")
    p.add_argument("--reduction-goal",type=float,default=50.,help="required percentage drop, strictly greater (default 50)")
    args = p.parse_args()
    if args.markdown and not args.pair:
        p.error("--markdown requires --pair")
    if args.maps:
        refs = read(args.maps / "index.json")
        generation_index = args.maps.parents[1] / "index.json"
        if generation_index.exists():
            runs = {run["id"]: run for run in read(generation_index)}
            for ref in refs:
                run = runs[ref["id"]]
                if run["status"]!="ok" or run["sha256"].lower()!=ref["input_sha256"].lower():
                    raise ValueError(f"Export differs from accepted generation for {ref['id']}")
                ref["parameters"] = run["parameters"]
        with ProcessPoolExecutor(max_workers=args.jobs) as pool:
            records = list(pool.map(audit_map, [(args.maps, r) for r in refs if r["status"]=="ok"]))
        result = dict(maps=records, totals=totals(records))
    elif args.pair:
        result = paired(*(read(path)["maps"] for path in args.pair),reduction_goal=args.reduction_goal)
    else:
        result = gallery(args.gallery)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    if args.markdown:
        args.markdown.parent.mkdir(parents=True, exist_ok=True)
        args.markdown.write_text(paired_markdown(result), encoding="utf-8")


if __name__ == "__main__":
    main()
