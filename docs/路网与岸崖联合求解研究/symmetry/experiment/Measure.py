"""Geometry from directed curves. Travel is measured on the final YRM, including damage."""

import argparse
import concurrent.futures
import csv
import functools
import hashlib
import heapq
import math
import sys
from collections import defaultdict
from pathlib import Path

root = Path.cwd()
sys.path.insert(0, str(root / "NewGenerator/Tests"))
from VerifyBoundaryFill import state
from VerifyDryCliffs import require
from VerifyFinishing import point, rows
from VerifyLakeIslands import interior
from VerifyWater import contours, native_water_frames, published_walk_graph

ini = root / "相关INI/temperatmd.ini"
tiles = root.parent / "Release/MapGenerator-master/Tile资源/温和"


def transform(op, s):
    # Cell centres. Conversion of corner vertices would use s+1.
    if op == "M":
        return lambda p: (p[1], p[0])
    if op == "V":
        return lambda p: (s - p[1], s - p[0])
    if op == "R":
        return lambda p: (s - p[0], s - p[1])
    raise ValueError(op)


def overlap(a, b):
    return round(100 * len(a & b) / len(a | b), 3)


def by_pair(paths, turn):
    areas = [interior(edges) for closed, _, edges in paths if closed]
    if len(areas) != 2 or len(paths) != 2:
        return "-", "-"  # through roads may join, split or open circuits at bridge heads
    a, b = set(map(turn, areas[0])), areas[1]
    return overlap(a, b), len(a ^ b)


def travel(steps, start, blocked=frozenset()):
    dist, queue = {start: 0}, [(0, start)]
    while queue:
        n, p = heapq.heappop(queue)
        if dist[p] != n:
            continue
        for q in steps(p):
            if q in blocked:
                continue
            m = n + abs(p[0] - q[0]) + abs(p[1] - q[1])
            if m < dist.get(q, math.inf):
                heapq.heappush(queue, (m, q))
                dist[q] = m
    return dist


def core(p):
    return {(p[0] + x, p[1] + y) for x in range(-2, 4) for y in range(-2, 4)}


def mask(values):
    return "/".join(map(str, values))


def read(row, prefix):
    return tuple(int(row[prefix + k]) for k in ("x", "y"))


def metric(folder):
    d, yrm = folder / "stages", folder / "map.yrm"
    options = (folder / "args.txt").read_text("utf8").split()
    width, height = [int(options[options.index(key) + 1]) for key in ("--width", "--height")]
    op = folder.name[0]
    turn = transform(op, width + height)
    actual = contours(d / "contours.txt")
    dry = len(contours(d / "confirmed-contours.txt"))
    result = {"batch": folder.parent.name, "case": folder.name, "width": width, "height": height}
    for key, paths in (
        ("primary", contours(d / "primary-rims.txt").values()),
        ("approached", contours(d / "confirmed-shore-guides.txt").values()),
        ("shore", [v for k, v in actual.items() if k >= dry]),
        ("highland", contours(d / "raw-guides.txt").values()),
        ("gated", contours(d / "confirmed-contours.txt").values()),
        ("cliff", [v for k, v in actual.items() if k < dry]),
    ):
        result[key + "_iou"], result[key + "_delta"] = by_pair(paths, turn)
    require(result["primary_delta"] == result["highland_delta"] == 0, "symmetric inputs were lost")
    # Keep a common measure for maps with open circuits around raised bridgeheads.
    filled = state(d / "region-fill.state")
    wet = {point(r) for r in rows(d, "paved-water")}
    land = set(filled) - wet
    raised = {p for p in land if filled[p][2] > 0}
    result["land_all"] = overlap(set(map(turn, land)), land)
    result["high_all"] = overlap(set(map(turn, raised)), raised)
    areas = sorted(rows(d, "starting-areas"), key=lambda r: int(r["player"]))
    a, b = starts = list(map(point, areas))
    result["starts"] = mask(f"{x},{y}" for x, y in starts)
    result["level"] = mask(r["level"] for r in areas)
    result["area"] = mask(r["area"] for r in areas)
    mapped = set(map(turn, core(a)))
    result["spawn_L1"] = sum(abs(u - v) for u, v in zip(min(mapped), min(core(b))))
    result["core_overlap"] = len(mapped & core(b))
    result["exact_pairs"] = next((r["exact"] for r in rows(d, "joint-starts")), "-")
    kinds = {r["section"]: r["kind"] for r in rows(d, "path-sections")}
    for kind in ["highway", "trail"]:
        cells = {point(r) for r in rows(d, "path-owners") if kinds[r["section"]] == kind}
        result[kind + "_n"] = len(cells)
        result[kind + "_iou"] = overlap(set(map(turn, cells)), cells) if cells else "-"
    ramps = {point(r) for r in rows(d, "path-ramps")}
    result["gates"] = len({r["node"] for r in rows(d, "path-ramps")})
    result["gate_iou"] = overlap(set(map(turn, ramps)), ramps) if ramps else "-"
    native = native_water_frames(ini, tiles)[-1](with_paths=True)
    flat, adjacent = published_walk_graph(d, native, artifact=yrm)
    steps = functools.lru_cache(None)(adjacent)
    require(set(starts) <= flat.keys(), "bad start")
    dist = [travel(steps, p) for p in starts]
    result["walk"] = dist[0].get(b, -1)
    spans = []
    for r in rows(d, "supplement/planned-ground-bridges") or rows(d, "confirmed-ground-bridges"):
        if "exit" in (r["first-service"], r["last-service"]):
            continue
        x, y = read(r, "first-")
        u, v = read(r, "last-")
        dx, dy = int(u != x), int(v != y)
        spans.append((x - dx, y - dy, u + dx, v + dy))
    result["spans"] = len(spans)
    result["heads"] = ";".join(f"{x},{y}-{u},{v}" for x, y, u, v in spans) or "-"
    heads = {p for h in spans for p in [h[:2], h[2:]]}
    result["near_head"] = mask(min((m[p] for p in heads if p in m), default=-1) for m in dist)
    result["each_head"] = (
        ";".join(
            mask(min((m[p] for p in (h[:2], h[2:]) if p in m), default=-1) for m in dist) for h in spans
        )
        or "-"
    )
    # Block the middle cross-section, not the shore endpoints. Ground
    # bridges in this probe have three lanes. Keep companion spans open.
    detours = []
    for x, y, u, v in spans:
        mid = (x + u) // 2, (y + v) // 2
        cut = {(mid[0] + (i if x == u else 0), mid[1] + (i if y == v else 0)) for i in (-1, 0, 1)}
        direct = {}
        for lane in (-1, 0, 1):
            dx, dy = (lane, 0) if x == u else (0, lane)
            near, far = (x + dx, y + dy), (u + dx, v + dy)
            if far in steps(near):
                direct[near], direct[far] = far, near
        # Raised spans are direct landing-to-landing edges. Remove only those
        # edges, keeping the ground intact. Low bridges occupy their three lanes.
        if direct:
            detours.append(travel(lambda p, direct=direct: steps(p) - {direct.get(p)}, a).get(b, -1))
        else:
            detours.append(travel(steps, a, cut).get(b, -1))
    result["cut_walk"] = mask(detours) or "-"
    lots, materials = defaultdict(set), {}
    for r in rows(d, "minerals"):
        if r["kind"] != "pillar":
            lots[r["field"]].add(point(r))
            materials[r["field"]] = r["kind"]
    sites = defaultdict(lambda: [[], []])
    for r in rows(d, "resource-rights"):
        f = r["field"]
        key = r["award"] + "_" + materials[f]
        for i in range(2):
            if (1 << i) & int(r["players"]):
                sites[key][i].append((int(r["value"]), min(dist[i][p] for p in lots[f] if p in dist[i])))
    for key in ["home_ore", "home_gems", "wild_ore", "wild_gems", "shared_gems"]:
        result[key] = mask(",".join(str(dist) for _, dist in sorted(side)) or "-" for side in sites[key])
        result[key + "_value"] = mask(sum(price for price, _ in side) for side in sites[key])
    tech = rows(d, "technology")
    for category in ["private", "common"]:
        result["tech_" + category] = mask(
            ",".join(
                str(n)
                for n in sorted(
                    dist[i][read(r, "entry-")]
                    for r in tech
                    if int(r["players"]) == ((1 << i) if category == "private" else 3)
                )
            )
            or "-"
            for i in range(2)
        )
    result["tech_score840"] = mask(r["score-840"] for r in rows(d, "technology-budget"))
    result["sha256"] = hashlib.sha256(yrm.read_bytes()).hexdigest()
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directories", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    cases = [f.parent for d in args.directories for f in sorted(d.glob("*/args.txt"))]
    require(cases, "no inputs")
    failed = [f for f in cases if not (f / "map.yrm").is_file()]
    for f in failed:
        print(
            f.parent.name,
            f.name,
            "NO YRM",
            (f / "run.log").read_text("utf8", errors="replace").strip()[-250:],
        )
    cases = [f for f in cases if f not in failed]
    require(cases, "no published cases")
    with concurrent.futures.ProcessPoolExecutor(max_workers=3) as pool:
        data = list(pool.map(metric, cases))
    with args.out.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(data[0]), delimiter="\t", lineterminator="\n")
        writer.writeheader()
        writer.writerows(data)
    for r in data:
        print(
            r["batch"],
            r["case"],
            r["shore_iou"],
            r["cliff_iou"],
            r["spawn_L1"],
            r["gate_iou"],
            r["near_head"],
            r["walk"],
            r["wild_ore"],
        )
    sys.exit(int(bool(failed)))
