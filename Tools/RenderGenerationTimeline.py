"""Render a RMG_CAPTURE_TIMELINE capture as a reviewable page and full-size maps."""

import argparse
import base64
import configparser
from concurrent.futures import ThreadPoolExecutor
import csv
import hashlib
import html
import json
from pathlib import Path
import struct
import subprocess

from PIL import Image, ImageDraw, ImageFont

from RenderHighwayElevationPlan import render as render_plan


GROUPS = {
    "generation": "整图生成", "inland-water": "河湖", "shores": "水岸草图", "regions": "区域施工",
    "region-layout": "主体施工", "plateaus": "高台规划", "contact-planner": "水陆接缝试配",
    "reseed-regions": "高程与坡口", "layout-publication": "图块交接", "native-joints": "岸崖接缝",
    "settle-joints": "接缝细化", "regional-road-network": "道路与通行", "land-structure": "地面通行",
    "road-planner": "土路规划", "decorations": "装饰地形", "surface-paint": "地表装饰",
    "built-contour-style": "岸崖样式", "built-contour-directions": "岸崖走势限制",
}
VIEWS = {"built": "正式地形", "draft": "试配草稿", "bank-plan": "高程草稿与已选水崖、水坑",
         "water-plan": "水陆规划", "height-plan": "水陆和高程规划", "road-plan": "公路定稿占地",
         "contour-draft": "岸崖施工稿"}

# These timers wrap scopes that already report their own steps. Only omit
# the summary when the trace also contains its breakdown in the same interval.
SUMMARY_SCOPES = {
    ("generation", "initial-water"): ("inland-water",),
    ("generation", "prepare-shores"): ("shores",),
    ("generation", "assemble-regions"): ("regions",),
    ("generation", "plan-land-structure"): ("land-structure",),
    ("generation", "late-decoration"): ("decorations",),
    ("generation", "surface-and-vegetation"): ("surface-paint",),
    ("regions", "first-layout"): ("region-layout",),
    ("regions", "layout-recovery"): ("region-layout",),
    ("regions", "plan-ramp-contour-retry"): ("region-layout",),
    ("regions", "plan-road-network"): ("regional-road-network",),
    ("regions", "refine-built-contours"): ("built-contour-style",),
    ("regions", "seal-contour-directions"): ("built-contour-directions",),
    ("region-layout", "plateaus"): ("plateaus",),
    ("region-layout", "reseed-regions"): ("reseed-regions",),
    ("region-layout", "flat-height-field"): ("layout-publication",),
    ("region-layout", "fixed-highway-crossings"): ("layout-publication",),
    ("region-layout", "close-native-joints"): ("native-joints",),
    ("plateaus", "fit-water-contacts"): ("contact-planner",),
    ("native-joints", "settle-joints"): ("settle-joints",),
    ("native-joints", "ramp-rollback"): ("settle-joints",),
    ("land-structure", "small-landforms"): ("decorations",),
    ("land-structure", "dirt-roads"): ("road-planner",),
}

# These steps perform additional work around a separately timed operation.
# Keep that work visible and remove the time already on the other row.
TIMED_WITHIN_STEP = {
    ("regions", "publish-regional-terrain"): ("layout-publication", "install-regional-terrain"),
    ("generation", "initial-water"): ("layout-publication", "water-mask"),
    ("generation", "prepare-shores"): ("layout-publication", "water-mask"),
    ("reseed-regions", "structural-plateau-water"): ("layout-publication", "relief-mask"),
    ("region-layout", "stamp-ordinary-contours"): ("layout-publication", "install-contour-witnesses"),
    ("surface-paint", "reserve-beaches-and-routes"): ("generation", "prove-land-structure"),
}

TITLES = dict(line.split("|", 1) for line in """initialize|初始化空地图
initial-water|确定基础水面
prepare-shores|验证水岸和初始过水连接
trim-initial-shore-runs|限制初始岸线的直段
trim-island-shore-runs|限制主岛岸线的直段
initialize-regions|识别水区与陆区
assemble-regions|完成区域主体
select-raised-starts|选定高地出生位置
recalculate-starting-surface|重算出生区地表属性
reserve-land-routes|保留可达路线
tech-buildings|放置科技建筑
plan-land-structure|完成小地貌与土路规划
ore|放置矿区
organic-relief|生成普通地面起伏
late-decoration|补充小型地貌
decorative-relief|调整装饰附近的地面起伏
finish-native-art|修整岸崖与坡口外形
audit-decorated-contours|复核装饰后的岸崖接缝
highway-damage|设置公路破损
prove-land-structure|核验地面结构与保留通路
surface-and-vegetation|完成地表和植被
surface-proof-and-water-bridges|验证地表并补足过水连接
final-land-routes|复核出生点与资源通行
water-detail|铺设水面细节
bridge-damage|铺设桥梁破损
bridge-travel-benefits|复核桥梁寻路收益
straight-strip-art|换入直段的原生变化图块
final-inland-links|复核成品的内陆过水连通
final-audit|成品审计
rivers|规划主河和支流
river-provenance|标记河道归属
lakes|规划湖泊
edge-basin|检查边缘湖盆
ponds|规划普通水坑
waterfalls|试配瀑布与上下游
vary-lake-outlines|修形湖泊轮廓
repair-coastal-contacts|试配局部水陆连接
close-initial-shore-joins|验证岸线草图合缝
primary-island-relief|规划主岛高程
starting-areas|保留出生区平地
first-layout|完成首轮主体施工
layout-recovery|检查主体是否重试
plan-ramp-contour-retry|复核并修整坡口走势
contours-and-beach|检查岸崖和滩地
finish-plateau-basins|补充凹坑地貌
prepare-ramp-approaches|修整坡口两侧
plan-road-network|收尾道路与岛间连接
shore-islands|近岸小岛
sea-islands|海面小岛与细节
refine-built-contours|按手工图样式修型岸崖
native-cliff-examples|应用原生崖线拼法
native-shore-examples|应用原生岸线拼法
ramp-direction-style|检查并调整坡口走势
waterfall-side-repair|修理瀑布侧面接缝
shore-direction-limit|修理岸线长直段
cliff-direction-limit|修理崖线长直段
cliff-corner-repeat|修理连续悬崖拐角
cliff-corners-and-strips|定稿崖线拐角和岸崖直段图块
seal-contour-directions|核定岸崖直段和拐角
height-field|归一化主体高程
plateaus|确定主体高台和水崖
smooth-height-field|修整主体高程边界
reseed-regions|确定高程分区与坡口候选
connect-regions|连接相邻高地
ramp-fit|验证高地出口和涉水崖坡口
basin-witnesses|验收大水坑占地
fit-highway-network|试配完整公路网
settle-highway-draft|定稿前整理短支路、回环和孤立路桥
freeze-structural-plan|定稿公路与关键位置
fixed-highway-crossings|落位关键地块
stamp-ordinary-contours|铺普通岸崖块
cliff-images-and-seams|核对崖片与接缝
ground-fill|填充普通裸地
close-native-joints|完成岸崖和坡口合缝
close-land-contour-joints|在轮廓定稿前闭合剩余陆崖接缝
finish-dry-ports|在当前区域草稿闭合剩余陆崖端口
qualify-sites|筛选高台候选位置
fit-water-contacts|求解水陆接缝候选
plan-leading-plateau|规划主要陆地高台
inland-contours-and-refits|规划其余陆地高台
enumerate-and-rank-sites|调查并排序水崖位置
fit-fork|试配河汊
fit-first-valley|试配首段河谷
fit-valley-pairs|试配其余两岸河谷
plan-first-valley-junctions|定位首段河谷的过渡块
survey-fork-bank|定位河汊高地的过渡块
plan-valley-junctions|定位其余河段的过渡块
port-graph|建立原生岸崖端口图
river-bank-search|搜索水上崖段与过渡块
record-edits|记录已通过的局部地形方案
close-river-contours|沿已定高程接续固定过渡块
fit-single-rear-bank|试配单岸补位
fit-lake-first-pass|试配湖岸高台
fit-lake-alternates|试配候补湖岸
reserve-fitted-contacts|保留通过的水崖方案
heightfield-cliff-pass|调查高差边缘
plan-cliff-corner-levels|调整崖角高程
riverbank-contours|修整涉水高台轮廓
dry-contours|生成干崖轮廓变化
region-membership|更新高程分区
region-neighbours|整理邻接关系
structural-plateau-water|确定大水坑低程
reserve-river-waterward-arcs|预留水侧崖段与过渡块占地
grade-reservation|勘察公路坡道与桥头
ramp-sites|试配普通坡口
water-mask|写入干湿格
relief-mask|写入干湿格与高程
install-anchors|写入关键地块
install-regional-terrain|发布已验收的主体岸崖与公路
continue-planned-cliff-ends|在定稿前延伸临崖公路
continue-planned-highway-ends|在定稿前跨越崖壁和可通车水道
plan-decorative-highway-crossings|定稿装饰断桥和公路出海端
publish-regional-terrain|核对主体岸崖保护区
install-contour-witnesses|接续待铺的岸崖和路面子格
fixed-terrain-conflict|关键图块占格冲突，停止铺装准备
materialize-water-contacts|接合涉水崖与普通崖
settle-joints|检查并闭合原生端口
ramp-rollback|检查是否需要重建坡口
coast-before-cliffs|检查水陆冲突
close-local-joints|合拢局部接缝
cliff-refinement|细化崖壁接缝
shore-refinement|细化岸线接缝
joint-repair|验证局部修补
joint-retry|再次核对余下接缝
finish-beach|完成岸边滩地
required-island-links|验证必须接通的岛屿
fixed-highways|复核冻结的主公路
crossings|选择其他过水通路
finish-network|整理公路支路与路口
scenic-water-gaps|保留装饰断桥水道
landings-and-entry-audit|保护木桥岸头并补铺陆崖接缝
protect-bridge-landings|保护木桥岸头
small-landforms|生成小型地貌
dirt-roads|规划并铺设土路
highway-trail-joins|接合土路与主公路
bridge-repair-huts|设置维修小屋
seed-bridge-approaches|布置桥头土路入口
seed-ramp-crossings|选择穿越坡面的土路
seed-inland-trails|选择内陆土路起点
seed-edge-trails|选择边缘土路起点
grow-and-connect|生长并连接土路
connect-without-growth|接续已有土路
rank-sites|筛选小地貌候选
island-tries|试配装饰岛
cliff-and-pit-tries|试配小高地和凹坑
reserve-beaches-and-routes|划定滩地和已保留路线
surface-patterns|布置地表斑块
rocks-and-relief-detail|散布石块与地形细节
vegetation|生成植被
mineral-borders-and-tree-clearance|修整矿区地面并清理树木""".splitlines())


def pack_section(name, data, block_size, compress):
    packed = bytearray()
    for offset in range(0, len(data), block_size):
        block = data[offset:offset + block_size]
        encoded = compress(block)
        packed.extend(struct.pack("<HH", len(encoded), len(block)))
        packed.extend(encoded)
    text = base64.b64encode(packed).decode("ascii")
    entries = [f"{i}={text[start:start + 70]}" for i, start in enumerate(range(0, len(text), 70), 1)]
    return f"[{name}]\n" + "\n".join(entries)


def pack_overlay(block):
    output = bytearray()
    for offset in range(0, len(block), 63):
        segment = block[offset:offset + 63]
        output.append(0x80 | len(segment))
        output.extend(segment)
    return output + b"\x80"


def read_snapshot(path):
    with path.open(encoding="utf-8") as source:
        dimensions = tuple(map(int, next(source).split()))
        cells = [tuple(map(int, line.split())) for line in source if line.strip() and not line.startswith("#")]
    return dimensions, cells, Path(str(path) + ".objects").read_text(encoding="ascii")


def write_snapshot_map(path, cells, objects, map_header):
    tiles = bytearray()
    overlays = bytearray(b"\xff") * (512 * 512)
    frames = bytearray(512 * 512)
    for x, y, tile, sub, level, _, _, _, overlay, data in cells:
        tiles.extend(struct.pack("<HHIBBB", x, y, tile, sub, level, 0))
        if overlay >= 0:
            overlays[x + 512 * y] = overlay
            frames[x + 512 * y] = data

    sections = [map_header, pack_section("IsoMapPack5", tiles, 231, lambda b: bytes([len(b) + 17]) + b + b"\x11\x00\x00")]
    if any(value != 255 for value in overlays):
        sections.extend((pack_section("OverlayPack", overlays, 8192, pack_overlay),
                         pack_section("OverlayDataPack", frames, 8192, pack_overlay)))
    entries = {"Waypoints": [], "Terrain": [], "Structures": []}
    for line in objects.splitlines():
        kind, value, x, y, *rest = line.split()
        at = int(x) + 1000 * int(y)
        if kind == "start":
            entries["Waypoints"].append(f"{value}={at}")
        elif kind == "terrain":
            entries["Terrain"].append(f"{at}={value}")
        elif kind == "structure":
            entries["Structures"].append(f"{len(entries['Structures'])}=Neutral,{value},256,{x},{y},{rest[0]},None,0,0,1,0,0,None,None,None,1,0")
    sections.extend(f"[{section}]\n" + "\n".join(lines) for section, lines in entries.items() if lines)
    path.write_text("\n\n".join(sections) + "\n", encoding="ascii")


def read_timeline_rows(timeline, all_attempts):
    paths = [timeline]
    if all_attempts:
        def capture_order(path):
            stat = path.stat()
            seed, _, revision = path.stem.removeprefix("timeline-").partition("-try-")
            return stat.st_mtime_ns, stat.st_ctime_ns, seed, int(revision or 1)

        paths = sorted(timeline.parent.glob("timeline-*.tsv"), key=capture_order)
    order = 0
    for path in paths:
        with path.open(encoding="utf-8", newline="") as table:
            for row in csv.DictReader(table, delimiter="\t"):
                order += 1
                row["layout_id"] = path.stem.removeprefix("timeline-")
                row["layout_seed"] = row["layout_id"].split("-try-", 1)[0]
                if all_attempts:
                    row["layout_order"] = row["order"]
                    row["order"] = str(order)
                yield row


def generate_images(timeline, case, render_cli, fa2_root, game_root, jobs, all_attempts=False):
    report_file = case / "report.json"
    map_file = case / f"{case.name}.yrm"
    if not report_file.exists():
        report_file = case / "report-rejected.audit.json"
        map_file = case / f"{case.name}-rejected.yrm"
    report = json.loads(report_file.read_text(encoding="utf-8"))
    report["rejected_layout"] = map_file.stem.endswith("-rejected")
    ini = configparser.ConfigParser(strict=False, interpolation=None)
    ini.read(map_file, encoding="latin-1")
    map_header = "[Map]\n" + "\n".join(f"{key}={value}" for key, value in ini["Map"].items())
    out = case / "timed-review"
    (out / "images").mkdir(parents=True, exist_ok=True)
    (out / "maps").mkdir(exist_ok=True)
    rows, unique = [], {}

    def render(task):
        map_path, image_path = task
        command = [str(render_cli), "--render-map", str(map_path), "--render-output", str(image_path),
                   "--fa2-root", str(fa2_root), "--game-root", str(game_root), "--render-full", "--frame-mode",
                   "--render-lighting", "none", "--mark-players", "--emphasize-ore"]
        result = subprocess.run(command, capture_output=True, text=True, errors="replace", timeout=150)
        if result.returncode or not image_path.exists():
            raise RuntimeError(f"{map_path.name}: {result.stdout}\n{result.stderr}")
        with Image.open(image_path) as picture:
            picture.verify()
        print(image_path.name, flush=True)

    def render_tasks():
        for row in read_timeline_rows(timeline, all_attempts):
            source = case / row["state"]
            dimensions, cells, objects = read_snapshot(source)
            # Locks and internal marks do not change the render. Reuse the
            # image for an unchanged state while retaining the real capture.
            visible = [(x, y, tile, sub, level, ramp, overlay, data)
                       for x, y, tile, sub, level, ramp, _, _, overlay, data in cells]
            digest = hashlib.sha256(repr((visible, objects)).encode("ascii")).hexdigest()
            if digest not in unique:
                index = row["order"]
                map_path = out / "maps" / f"{index:0>3}.yrm"
                image_path = out / "images" / f"{index:0>3}.jpg"
                write_snapshot_map(map_path, cells, objects, map_header)
                unique[digest] = index, image_path.relative_to(out).as_posix()
                task = map_path, image_path
                # Test the framework resources before converting all snapshots.
                if len(unique) == 1:
                    render(task)
                else:
                    yield task
            row["same_as"], row["image"] = unique[digest]
            if row["view"] == "road-plan":
                paving = Path(str(source) + ".paving").read_text(encoding="ascii").splitlines()
                if paving:
                    proposal = out / "maps" / f"highway-plan-{row['order']}.txt"
                    width, height, _ = dimensions
                    terrain = [f"cell {x} {y} {level} {int(tile != 0)}" for x, y, tile, _, level, *_ in cells]
                    proposal.write_text("\n".join([f"RMG_HIGHWAY_PLAN 1 {width} {height} {row['layout_seed']} {row['attempt']}",
                                                   *terrain, *(f"paving {at} 0" for at in paving)]) + "\n", encoding="ascii")
                    image = out / "images" / f"highway-plan-{row['order']}.png"
                    render_plan(proposal, image, "与高度快照同一步的定稿坐标")
                    row["plan_image"] = image.relative_to(out).as_posix()
            rows.append(row)

    with ThreadPoolExecutor(max_workers=jobs) as pool:
        list(pool.map(render, render_tasks()))
    return out, report, rows


def steps_for_review(rows):
    steps = []
    last_mark = {}
    layout = None
    for index, row in enumerate(rows):
        if row["layout_id"] != layout:
            layout = row["layout_id"]
            last_mark.clear()
            first = index
        scope = row["scope"]
        interval = rows[last_mark.get(scope, first - 1) + 1:index]
        last_mark[scope] = index
        key = scope, row["step"]
        if any(item["scope"] in SUMMARY_SCOPES.get(key, ()) for item in interval):
            if row["view"] in {"water-plan", "height-plan", "road-plan"}:
                steps.append({**row, "duration": None})
            continue
        timed_within = TIMED_WITHIN_STEP.get(key)
        shared_us = sum(int(item["us"]) for item in interval if (item["scope"], item["step"]) == timed_within)
        steps.append({**row, "duration": max(0, int(row["us"]) - shared_us) / 1e6})

    timed = [row for row in steps if row["duration"] is not None]
    for rank, row in enumerate(sorted(timed, key=lambda item: item["duration"], reverse=True)[:5], start=1):
        row["slow_rank"] = rank
    return steps


def write_review(out, report, rows, baselines=()):
    layout_count = len({row["layout_id"] for row in rows})
    for row in rows:
        row["title"] = TITLES.get(row["step"], row["step"])
        row["group"] = GROUPS[row["scope"]]
        if layout_count > 1:
            row["group"] = f"{row['group']} · 布局 {row['layout_id']}"
        row["view_label"] = VIEWS[row["view"]]
        row["duration"] = int(row["us"]) / 1e6
    steps = steps_for_review(rows)
    total = sum(row["duration"] for row in rows if row["scope"] == "generation")
    measured = report["generation_ms"] / 1000
    params = report["params"]
    terrain = {"inland": "内陆", "continent": "大陆", "team-continent": "团队大陆", "archipelago": "群岛",
               "mountainous": "山地"}.get(params["land"], params["land"])
    heading = f"种子 {report['seed_user']} 的逐步生成记录"
    result = "保存的失败稿" if report["rejected_layout"] else "成品"
    summary = (f"{terrain} {params['width']}×{params['height']}，{params['players']} 人，公路 {params['highways']}，"
               f"悬崖 {params['cliffs']}。{result}硬错误 {report['stats']['hard_errors']}。")
    if layout_count > 1:
        summary += f"共保存 {layout_count} 份布局的步骤，按重放顺序排列。"
    trace_record = out.parent / "measurement.json"
    trace_cpu = json.loads(trace_record.read_text(encoding="utf-8")).get("logical_cpu") if trace_record.is_file() else None
    trace_label = "诊断重跑" if trace_cpu is None else f"固定到逻辑处理器 {trace_cpu} 的诊断重跑"
    diagnostic = (f"{trace_label}的 CLI 生成计时 {measured:.3f} 秒，包含阶段快照采集和写出。"
                  f"同次诊断的外层阶段计时之和为 {total:.3f} 秒，记录快照期间阶段时钟暂停。"
                  "两种计时器的起止范围不同，差额包含阶段计时范围之外的工作。")
    comparison = []
    for baseline in baselines:
        case = baseline["case"]
        if case["user_seed"] != report["seed_user"] or any(case[key] != params[key] for key in (
                "land", "theater", "width", "height", "players", "cliffs", "highways", "water", "connectivity")):
            raise ValueError("基准记录与当前阶段快照的地图参数不匹配")
        if baseline.get("trace_flags") or baseline["generation_seconds"] is None:
            raise ValueError("基准记录须为关闭诊断且具有完整生成计时的运行")
        cpu = baseline.get("logical_cpu")
        setting = "未绑核" if cpu is None else f"固定到逻辑处理器 {cpu}"
        verdict = "出图" if baseline.get("produced_map") else "失败"
        comparison.append(f"独立的无诊断运行（{setting}，{verdict}）用时 {baseline['generation_seconds']:.3f} 秒。")
    timing_summary = "".join([diagnostic, *comparison])
    document = HTML.replace("__TITLE__", html.escape(heading)).replace("__SUMMARY__", html.escape(summary))
    document = document.replace("__TIMING__", html.escape(timing_summary))
    document = document.replace("__ROWS__", json.dumps(steps, ensure_ascii=False).replace("<", "\\u003c"))
    (out / "逐步审查.html").write_text(document, encoding="utf-8")
    lines = [f"# {heading}", "", summary, "", timing_summary, "", "各行按采集顺序排列，显示单步耗时。", "",
             "| 序号 | 环节 | 步骤 | 秒 | 耗时排名 | 画面 |", "|---:|---|---|---:|---:|---|"]
    for row in steps:
        seconds = f"{row['duration']:.4f}" if row["duration"] is not None else ""
        lines.append(f"| {row['order']} | {row['group']} | {row['title']} | {seconds} | {row.get('slow_rank', '')} |"
                     f" [{row['view_label']}]({row['image']}) |")
    (out / "逐步耗时.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    (out / "frames.json").write_text(json.dumps(rows, ensure_ascii=False, indent=2), encoding="utf-8")

    highlights = {("generation", "initial-water"), ("reseed-regions", "structural-plateau-water"),
                  ("region-layout", "freeze-structural-plan"), ("layout-publication", "install-anchors"),
                  ("region-layout", "fixed-highway-crossings"), ("layout-publication", "install-regional-terrain"),
                  ("generation", "final-audit")}
    selected = [r for r in rows if (r["scope"], r["step"]) in highlights]
    font = ImageFont.truetype("C:/Windows/Fonts/msyh.ttc", 21)
    sheet = Image.new("RGB", (1600, ((len(selected)+1)//2)*480), "#171e26")
    draw = ImageDraw.Draw(sheet)
    timed_steps = {row["order"]: row["duration"] for row in steps}
    for index, row in enumerate(selected):
        x, y = (index%2)*800, (index//2)*480
        seconds = timed_steps.get(row["order"])
        label = row["view_label"] if seconds is None else f"{seconds:.3f} 秒"
        draw.text((x+20,y+12), f"{row['order']}  {row['title']}  {label}", fill="white", font=font)
        with Image.open(out / row.get("plan_image",row["image"])) as picture:
            picture.thumbnail((780,420))
            sheet.paste(picture, (x+(800-picture.width)//2,y+45))
    sheet.save(out / "施工概览.jpg", quality=92)


HTML = """<!doctype html>
<html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>__TITLE__</title>
<style>
body{margin:0;background:#141b22;color:#edf2f4;font:15px system-ui,sans-serif}header,main{padding:20px 25px}
h1,h2{margin:0 0 10px}p{line-height:1.55;color:#c2ced5;margin:7px 0}main{display:grid;grid-template-columns:minmax(300px,390px) 1fr;gap:16px;align-items:start}
aside,article{border:1px solid #34424e;border-radius:9px;background:#1e2731;padding:13px}article{position:sticky;top:10px}
ol{margin:9px 0 0;padding:0;list-style:none}li button{display:grid;grid-template-columns:32px 1fr 76px;width:100%;text-align:left;margin:1px 0;padding:7px;gap:6px}
button,select{font:inherit;color:inherit;background:#253442;border:1px solid #455968;border-radius:4px;padding:6px;cursor:pointer}
button[aria-current=true]{background:#335d64;border-color:#74cbb4}small,time{color:#b9d8cb}time{text-align:right;white-space:nowrap}
button.slow{background:#49391f;border-color:#95713c}button.slow[aria-current=true]{background:#634b28;border-color:#ffde98}
button.slow time,.slow-rank{color:#ffde98;font-weight:700}.slow-rank{display:block;margin-top:2px}
img{display:block;max-width:100%;margin:12px auto}a{color:#97e2d1}.actions{display:flex;flex-wrap:wrap;gap:12px;align-items:center}
@media(max-width:850px){main{grid-template-columns:1fr}article{order:-1;position:static}}
</style>
<header><h1>__TITLE__</h1><p>__SUMMARY__</p><p>__TIMING__</p><p>序号按采集顺序排列。各行显示单步耗时，金色标出最耗时的五步。</p></header>
<main><aside aria-label="生成步骤"><label for="filter">画面范围</label> <select id="filter"><option value="all">全部节点</option><option value="plan">水陆、高程和公路规划</option><option value="built">正式地形</option><option value="draft">试配草稿和水崖方案</option></select> <button id="sort" type="button">按耗时排序</button><ol id="list"></ol></aside>
<article aria-live="polite"><h2 id="heading"></h2><p id="description"></p><div class="actions"><button id="prev">上一步</button><button id="next">下一步</button><a id="full" target="_blank">打开整图</a><a id="state">原始快照</a></div><a id="picture-link" target="_blank"><img id="picture" alt="本步骤的全图"></a><div id="plan"></div></article></main>
<script>
const rows=__ROWS__;
const element=id=>document.getElementById(id);
let selected=rows[0], visible=rows, byTime=false;
const duration=row=>row.duration===null?'规划快照':row.duration>=1?`${row.duration.toFixed(3)} 秒`:`${(row.duration*1000).toFixed(2)} 毫秒`;
function show(){
  element('prev').disabled=!selected||visible.indexOf(selected)<=0;
  element('next').disabled=!selected||visible.indexOf(selected)>=visible.length-1;
  if(!selected){
    element('heading').textContent='当前筛选没有步骤';
    element('description').textContent='';
    for(const id of ['full','picture-link','state'])element(id).hidden=true;
    element('plan').replaceChildren();
    return;
  }
  for(const id of ['full','picture-link','state'])element(id).hidden=false;
  element('heading').textContent=`${selected.order}　${selected.title}`;
  const same=selected.same_as!==selected.order?`。画面与第 ${selected.same_as} 步相同`:'';
  const rank=selected.slow_rank?` · 耗时第 ${selected.slow_rank} 名`:'';
  element('description').textContent=`${selected.group} · ${selected.view_label} · ${duration(selected)}${rank}${same}`;
  for(const id of ['full','picture-link'])element(id).href=selected.image;
  element('picture').src=selected.image;
  element('state').href=`../${selected.state}`;
  element('plan').replaceChildren();
  if(selected.plan_image){const link=document.createElement('a'), image=document.createElement('img');link.href=selected.plan_image;link.target='_blank';image.src=link.href;image.alt='已定稿公路占地';link.append(image);element('plan').append(link);}
  for(const button of element('list').querySelectorAll('button'))button.setAttribute('aria-current',String(button.dataset.number===selected.order));
}
function list(){
  const filter=element('filter').value;
  const group=row=>row.view==='built'?'built':['water-plan','height-plan','road-plan'].includes(row.view)?'plan':'draft';
  visible=rows.filter(row=>filter==='all'||filter===group(row));
  if(byTime)visible.sort((a,b)=>(b.duration??-1)-(a.duration??-1));
  if(!visible.includes(selected))selected=visible[0];
  element('list').replaceChildren();
  for(const row of visible){const li=document.createElement('li'), button=document.createElement('button');button.dataset.number=row.order;
    for(const [tag, text] of [['small',row.order],['span',row.title],['time',duration(row)]]){const cell=document.createElement(tag);cell.textContent=text;button.append(cell);}
    if(row.slow_rank){button.classList.add('slow');const rank=document.createElement('small');rank.className='slow-rank';rank.textContent=`耗时第 ${row.slow_rank} 名`;button.children[1].append(rank);}
    button.onclick=()=>{selected=row;show();};li.append(button);element('list').append(li);}
  show();
}
element('filter').onchange=list;
element('sort').onclick=()=>{byTime=!byTime;element('sort').textContent=byTime?'按生成顺序':'按耗时排序';list();};
for(const [id,offset] of [['prev',-1],['next',1]])element(id).onclick=()=>{selected=visible[visible.indexOf(selected)+offset];show();};
list();
</script></html>"""


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("timeline", type=Path)
    parser.add_argument("--cli", type=Path, required=True)
    parser.add_argument("--fa2-root", type=Path, required=True)
    parser.add_argument("--game-root", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=3)
    parser.add_argument("--all-attempts", action="store_true",
                        help="include every saved layout attempt from the timeline directory")
    parser.add_argument("--baseline-measurement", type=Path, action="append", default=[],
                        help="measurement.json from a separate untraced run of the same map")
    args = parser.parse_args()
    write_review(*generate_images(args.timeline.resolve(), args.timeline.resolve().parent, args.cli.resolve(),
                                  args.fa2_root.resolve(), args.game_root.resolve(), args.jobs, args.all_attempts),
                 baselines=[json.loads(path.read_text(encoding="utf-8")) for path in args.baseline_measurement])
