"""Validate gameplay symmetry on actual contours, fixtures, and published walking graphs."""

import argparse
import concurrent.futures
import csv
import functools
import hashlib
import json
import sys
import traceback
from collections import Counter
from pathlib import Path

folder = Path(__file__).resolve().parent
sys.path[:0] = [
    str(folder.parent / "sea/mixed"),
    str(folder.parent / "sea"),
    str(Path.cwd() / "docs/路网与岸崖联合求解研究/symmetry/experiment"),
]
import configparser
import itertools

import EconomyAudit
import VerifyMixed
import VerifySea
import VerifyShortcuts
from Measure import (
    contours,
    ini,
    interior,
    native_water_frames,
    overlap,
    point,
    published_walk_graph,
    require,
    rows,
    tiles,
    travel,
)
from VerifyAccessContinuity import edits
from VerifyWater import DIRECTIONS


def difference(p, q):
    return max(abs(x - y) for x, y in zip(p, q))


def geometry(path, turn, kind, raw):
    # The low-level loop order changes during insertion and paving. Associate
    # by orientation and largest intersection, then require a bijection.
    rings = []
    for closed, z, edges in path:
        require(closed and edges, "this study needs closed, nonempty rims")
        area = interior(edges)
        x, y, _ = edges[0]
        sign = (x, y) in area
        rings.append((z, sign, area))
    pairs = []
    for i, (z, inside, area) in enumerate(rings):
        mirror = set(map(turn, area))
        alternatives = [
            (overlap(mirror, b), j)
            for j, (level, sign, b) in enumerate(rings)
            if (level, sign) == (z, inside)
        ]
        score, j = max(alternatives)
        require(
            score > 0 and (not raw or score == 100), f"{kind} {i} has no matching oriented face ({score})"
        )
        pairs.append(
            {
                "index": i,
                "peer": j,
                "area": len(area),
                "inside_high": inside,
                "datum": z,
                "overlap": score,
            }
        )
    require(all(pairs[r["peer"]]["peer"] == r["index"] for r in pairs), f"{kind} pairs are not bijective")
    # A hole must not change parents. Test nesting as a relation,
    # even if a whole group of tiny rims has changed order.
    contains = {(i, j) for i, (_, _, a) in enumerate(rings) for j, (_, _, b) in enumerate(rings) if a < b}
    require(contains == {(pairs[i]["peer"], pairs[j]["peer"]) for i, j in contains}, "unpaired nesting")
    union = set()
    for _, _, area in rings:
        union ^= area
    return {
        "rings": pairs,
        "net": len(union),
        "overlap": overlap(union, set(map(turn, union))),
        "parent_links": sorted(contains),
    }


def sides(d, turn, summary, detail):
    def paths(name):
        return list(contours(d / (name + ".txt")).values())

    actual = paths("contours")
    draft = paths("paving-draft-contours")
    n = len(paths("confirmed-contours"))
    for domain, stages in [
        ("cliffs", [paths("raw-guides"), paths("confirmed-contours"), draft[:n], actual[:n]]),
        ("banks", [paths("original-shores"), paths("confirmed-shore-guides"), draft[n:], actual[n:]]),
    ]:
        require(len(set(map(len, stages))) == 1, "structural loop count changed in " + domain)
        detail[domain] = {}
        for phase, rings in zip(("planned", "confirmed", "draft", "paved"), stages):
            metric = geometry(rings, turn, domain, phase == "planned")
            detail[domain][phase] = metric
            summary[domain + "_" + phase] = metric["overlap"]

        def signature(metric):
            return Counter(
                (r["datum"], r["inside_high"], r["index"] == r["peer"]) for r in metric["rings"]
            )

        require(
            signature(detail[domain]["planned"]) == signature(detail[domain]["paved"]),
            f"{domain} changed orientation, level or symmetry orbit",
        )
    decor = [r for r in rows(d, "decorative-landforms") if r["result"] == "committed"]
    plots = {(point(r), r["rise"], r["level"], r["radius"]) for r in decor}
    require(plots == {(turn(p), a, b, c) for p, a, b, c in plots}, "unmatched decorative cliff")
    summary["decor"] = len(plots)
    detail["decor"] = [(p, a, b, c) for p, a, b, c in sorted(plots)]
    return [r["peer"] for r in detail["cliffs"]["paved"]["rings"]]


def step_path(d, yrm, frames, starts):
    flat, adj = published_walk_graph(d, frames, artifact=yrm, repaired=False)
    steps = functools.lru_cache(None)(adj)
    require(all(p in flat for p in starts), "non-walkable player start")
    distances = [travel(steps, p) for p in starts]
    require(
        all(starts[1 - i] in ds for i, ds in enumerate(distances)), "unexpectedly disconnected players"
    )
    return flat, steps, distances


def access(d, yrm, frames, turn, peers, starts, summary, detail):
    flat, steps, distance = step_path(d, yrm, frames, starts)
    packed = [list(map(int, s.split())) for s in (d / "ramps.txt").read_text().splitlines()[1:]]
    paths = [
        [tuple(map(int, v.split(","))) for v in row.split()[3:]]
        for row in (d / "ramp-courses.txt").read_text().splitlines()[1:]
    ]
    require(len(paths) == len(packed) > 0, "missing physical grades")
    grades = []
    roles = {int(r["index"]): r["result"] for r in rows(d, "trail-ramps")}
    paved = {point(r) for r in rows(d, "path-ramps")}
    for k, (record, path) in enumerate(zip(packed, paths)):
        i, z, _first, _last, width, x, y, u, v = record
        a, b = (x, y), (u, v)
        require((path[0], path[-1]) == (a, b), "wrong end of grade " + str(k))
        require(
            flat.get(a) == z + 4 and flat.get(b) == z, f"grade {k} blocked or wrong elevation at {a} {b}"
        )
        for p, q in itertools.pairwise(path):
            require(q in steps(p) and p in steps(q), f"nonreciprocal native edge {p}->{q}")
        require(all(p in ds for ds in distance for p in path), f"grade {k} outside playing component")
        art = (
            "highway" if roles.get(k) == "bound" else "trail" if roles.get(k) == "served" else "ordinary"
        )
        if art != "ordinary":
            require(paved.intersection(path), "road grade without native frames")
        grades.append(
            {
                "k": k,
                "kind": art,
                "contour": i,
                "datum": z,
                "width": width,
                "high": a,
                "low": b,
                "walk": len(path) - 1,
                "course": path,
                "to_upper": [ds[a] for ds in distance],
                "to_lower": [ds[b] for ds in distance],
            }
        )
    for s in grades:
        candidates = [
            q
            for q in grades
            if (q["datum"], q["contour"], q["width"]) == (s["datum"], peers[s["contour"]], s["width"])
        ]
        require(candidates, f"grade {s['k']} has no counterpart")

        def gap(q, s=s):
            return max(difference(turn(s[p]), q[p]) for p in ("high", "low"))

        mate = min(candidates, key=gap)
        s.update(peer=mate["k"], error=gap(mate), cost_gap=abs(s["walk"] - mate["walk"]))
        require(s["error"] <= 1 and s["cost_gap"] == 0, "opening/length mismatch " + str(s))
    require(all(grades[s["peer"]]["peer"] == s["k"] for s in grades), "grade reused or orphaned")
    detail["grades"] = grades
    summary.update(
        ramps=len(grades),
        max_error=max(s["error"] for s in grades),
        mixed=sum(s["kind"] == "highway" and grades[s["peer"]]["kind"] == "ordinary" for s in grades),
        player_walk=distance[0][starts[1]],
    )
    snapshots = rows(d, "walking-connectivity")
    advisory = []
    affected = edits(d)
    for row in snapshots:
        if row["status"] == "connected":
            continue
        for side in ("upper", "lower"):
            p = tuple(int(row[side + "-" + c]) for c in "xy")
            if p not in affected:
                continue
            neighbours = [(p[0] + x, p[1] + y) for x, y in DIRECTIONS]
            advisory.append(
                {
                    "point": p,
                    "stage_edit": affected[p],
                    "status": row["status"],
                    "adjacent_on_component": [q for q in neighbours if q in distance[0]],
                }
            )
    require(
        len(advisory) == sum(r["status"] != "connected" for r in snapshots), "unexplained access sample"
    )
    summary["advisories"] = len(advisory)
    detail["samples"] = snapshots
    detail["advisories"] = advisory
    detail["roads"] = {}
    types = {r["section"]: r["kind"] for r in rows(d, "path-sections")}
    for kind in ("highway", "trail"):
        cells = {point(r) for r in rows(d, "path-owners") if types[r["section"]] == kind}
        require(cells, "no " + kind)
        # Descriptive only. There is no lower or upper bound on road overlap.
        detail["roads"][kind] = {"cells": len(cells), "overlap": overlap(cells, {turn(x) for x in cells})}


def economy(case, d, turn, op, summary, detail):
    report = EconomyAudit.evaluate(case, op, ini, tiles)
    detail["economy"] = report
    require(not report["mineral_yrm_errors"], "wrong YRM mineral overlay")
    require(not any(report["pillar_y_differences"].values()), "missing or duplicate pillar in YRM")
    require(not report["pillar_symmetry"]["symmetric_difference_cells"], "pillar asymmetry")
    for material, item in report["minerals"].items():
        require(item["symmetric_difference_cells"] == 0, "mineral asymmetry " + material)
    for item in report["technology"]:
        require(not any(item["center_error"]), "wrong technology centre " + str(item))

    def flip(mask):
        return {0: 0, 1: 2, 2: 1, 3: 3}[int(mask)]

    # Catch asymmetric player rights even if all occupied cells agree.
    data = rows(d, "minerals")
    masks = Counter(
        (point(r), r["kind"], int(r["players"]), r["home"], r["value"], r["overlay"], r["frame"])
        for r in data
    )
    require(
        masks
        == Counter(
            (
                turn(point(r)),
                r["kind"],
                flip(r["players"]),
                r["home"],
                r["value"],
                r["overlay"],
                r["frame"],
            )
            for r in data
        ),
        "asymmetric field ownership",
    )
    buildings = rows(d, "technology")

    def centre(r):
        x, y = point(r)
        return (x + (int(r["width"]) - 1) / 2, y + (int(r["height"]) - 1) / 2)

    require(
        Counter((centre(r), r["type"], int(r["players"])) for r in buildings)
        == Counter((turn(centre(r)), r["type"], flip(r["players"])) for r in buildings),
        "asymmetric building rights",
    )
    ini_file = configparser.ConfigParser(interpolation=None, strict=False)
    ini_file.read(case / "map.yrm", encoding="latin1")
    actual_buildings = Counter(
        (str(t[1]), int(t[3]), int(t[4]))
        for line in ini_file["Structures"].values()
        for t in [line.split(",")]
        if t[1] != "CABHUT"
    )
    require(
        actual_buildings == Counter((r["type"], *point(r)) for r in buildings),
        "technology changed on export",
    )
    summary["tech"] = len(buildings)
    rights = {r["field"]: r for r in rows(d, "resource-rights")}
    detail["awards"] = list(rights.values())
    require({r["field"] for r in data} == set(rights), "missing final field ledger")
    actual = Counter(
        (
            point(r),
            r["kind"],
            int(rights[r["field"]]["players"]),
            rights[r["field"]]["award"],
            rights[r["field"]]["value"],
        )
        for r in data
    )
    require(
        actual
        == Counter(
            (
                turn(point(r)),
                r["kind"],
                flip(rights[r["field"]]["players"]),
                rights[r["field"]]["award"],
                rights[r["field"]]["value"],
            )
            for r in data
        ),
        "unpaired final resource rights",
    )
    summary["shared_deposits"] = sum(r["award"] == "shared" for r in rights.values())
    for k in ("ore", "gems", "pillar"):
        summary[k] = sum(1 for r in data if r["kind"] == k)
    require(all(summary[k] for k in ("ore", "gems", "pillar", "tech")), "empty economy")
    for label, items in [
        ("field", report["resource_distance_pairs"]),
        ("entry", report["technology_distance_pairs"]),
    ]:
        gaps = [s["absolute_distance_difference"] for s in items]
        require(None not in gaps, "inaccessible paired " + label)
        summary[label + "_gap"] = max(gaps, default=0)


def check(task):
    case, dest = task
    yrm = case / "map.yrm"
    d = case / "stages"
    summary = {"case": case.name}
    detail = {}
    try:
        summary["sha256"] = hashlib.sha256(yrm.read_bytes()).hexdigest()
        args = json.loads((case / "args.json").read_text("utf8"))
        op = args["env"]["MAP_PROBE_ACTION"]
        argv = args["argv"]
        s = sum(int(argv[argv.index("--" + name) + 1]) for name in ("width", "height"))

        def turn(p):
            return EconomyAudit._transform(*p, s, op)

        peers = sides(d, turn, summary, detail)
        players = sorted(rows(d, "starting-areas"), key=lambda r: int(r["player"]))
        starts = list(map(point, players))
        detail["players"] = players

        def plot(p):
            return {(p[0] + dx, p[1] + dy) for dx in range(-2, 4) for dy in range(-2, 4)}

        require(
            set(map(turn, plot(starts[0]))) == plot(starts[1])
            and players[0]["level"] == players[1]["level"],
            "start core",
        )
        require(all(r["requested"] == r["area"] for r in players), "reduced starting size")
        summary["base"] = int(players[0]["area"])
        frames = native_water_frames(ini, tiles)[-1](with_paths=True)
        access(d, yrm, frames, turn, peers, starts, summary, detail)
        detail["bridge"] = {}
        if args["env"].get("MAP_PROBE_MIXED") == "1":
            b = detail["bridge"] = VerifyMixed.verify(case, ini, tiles)
            summary["bridge_steps"] = "/".join(str(v["steps"]) for v in b["arms"])
            summary["to_bridge"] = "/".join(map(str, b["published"]["start_to_home"]))
        elif rows(d, "primary-islands"):
            spans = VerifySea.geometry(case, d, detail["bridge"])
            for repaired in (False, True):
                key = "repaired" if repaired else "published"
                detail["bridge"][key] = VerifySea.walk(d, yrm, frames, spans, repaired)
            summary["bridge_steps"] = "/".join(
                str(v) for v in detail["bridge"]["published"]["arm_lengths"]
            )
            summary["to_bridge"] = "/".join(
                str(v) for v in detail["bridge"]["published"]["start_to_home"]
            )
        else:
            b = detail["bridge"] = VerifyShortcuts.verify(d, yrm, frames, turn)
            summary["bridge_steps"] = "/".join(str(r["steps"]) for r in b.get("shortcuts", []))
        economy(case, d, turn, op, summary, detail)
        summary["result"] = "PASS"
    except Exception as e:  # noqa: BLE001 - keep the failed case and its traceback in the batch
        summary["result"] = "FAIL " + str(e)[:215]
        detail["exception"] = traceback.format_exc()
    (dest / (case.name + ".json")).write_text(
        json.dumps({"summary": summary, **detail}, ensure_ascii=False, indent=1), "utf8"
    )
    print(case.name, summary["result"], flush=True)
    return summary


def main():
    p = argparse.ArgumentParser()
    p.add_argument("batches", type=Path, nargs="+")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--jobs", type=int, default=3)
    args = p.parse_args()
    cases = [f.parent for b in args.batches for f in sorted(b.resolve().glob("*/args.json"))]
    require(cases and len({c.name for c in cases}) == len(cases), "empty or repeated cases")
    dest = args.out.resolve()
    dest.mkdir(parents=True, exist_ok=False)
    with concurrent.futures.ProcessPoolExecutor(max_workers=args.jobs) as pool:
        rows = list(pool.map(check, ((case, dest) for case in cases)))
    with (dest / "results.tsv").open("w", encoding="utf8", newline="") as h:
        w = csv.DictWriter(
            h,
            fieldnames=list(dict.fromkeys(k for r in rows for k in r)),
            delimiter="\t",
            lineterminator="\n",
        )
        w.writeheader()
        w.writerows(rows)
    return int(any(r["result"] != "PASS" for r in rows))


if __name__ == "__main__":
    sys.exit(main())
