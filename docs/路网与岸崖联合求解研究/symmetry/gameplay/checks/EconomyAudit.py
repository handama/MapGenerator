"""Independent economy/technology symmetry measurements from published YRM + stages."""

import configparser
import csv
import functools
import heapq
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

ROOT = Path.cwd()
sys.path.insert(0, str(ROOT / "Tools"))
from CheckTerrain import map_cells


def _rows(folder, filename):
    p = folder / "stages" / filename
    if not p.exists():
        return []
    with p.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f, delimiter="\t"))


def _transform(x, y, S, op):
    return {"M": (y, x), "V": (S - y, S - x), "R": (S - x, S - y), "X": (S - x, y), "Y": (x, S - y)}[op]


def _matching(left, right, key):
    """Greedy minimum-coordinate pairing, preserving unpaired observations."""
    unused = list(range(len(right)))
    pairs, missing = [], []
    for a in left:
        candidates = [(key(a, right[j]), j) for j in unused]
        if not candidates:
            missing.append(a)
            continue
        cost, j = min(candidates)
        pairs.append((a, right[j], cost))
        unused.remove(j)
    return pairs, missing, [right[j] for j in unused]


def evaluate(folder, op, ini=None, tiles=None):
    folder = Path(folder)
    if op not in "MVRXY" or len(op) != 1:
        raise ValueError("op must be one of 'M', 'V', 'R', 'X', or 'Y'")
    tests = ROOT / "NewGenerator" / "Tests"
    sys.path.insert(0, str(tests))
    from VerifyWater import native_water_frames, published_walk_graph

    ini = Path(ini) if ini else ROOT / "相关INI" / "temperatmd.ini"
    tiles = (
        Path(tiles) if tiles else ROOT.parent / "Release" / "MapGenerator-master" / "Tile资源" / "温和"
    )
    native = native_water_frames(ini, tiles)[-1](with_paths=True)
    stages = folder / "stages"
    walk = {}
    for repaired in (False, True):
        flat_r, adjacent = published_walk_graph(
            stages, native, artifact=folder / "map.yrm", repaired=repaired
        )
        walk[repaired] = (flat_r, functools.lru_cache(None)(adjacent))
    flat, steps = walk[False]
    _, decoded = map_cells(folder / "map.yrm")
    lines = [s for s in decoded.splitlines() if s and not s.startswith("#")]
    parsed = [list(map(int, s.split())) for s in lines]
    width, height, *_ = map(int, decoded.splitlines()[0].split())
    S = width + height
    overlay = {(r[0], r[1]): (r[-2], r[-1]) for r in parsed if len(r) >= 8 and r[-2] != -1}
    minerals = _rows(folder, "minerals.tsv")
    # YRM is authoritative for occupancy and material/frame; stages supply semantics.
    ores = []
    stage_minerals = []
    mineral_y_errors = []
    for r in minerals:
        x, y = int(r["x"]), int(r["y"])
        kind = r["kind"]
        actual = overlay.get((x, y))
        stage_minerals.append((kind, int(r["overlay"]), int(r["frame"]), x, y))
        if kind != "pillar" and actual != (int(r["overlay"]), int(r["frame"])):
            mineral_y_errors.append(
                {
                    "kind": kind,
                    "at": (x, y),
                    "expected": (int(r["overlay"]), int(r["frame"])),
                    "actual": actual,
                }
            )
        if actual is not None:
            ores.append((kind, actual[0], actual[1], x, y))
    # Pair like materials; compare transformed occupied cells and exact overlay frames.
    mineral_report = {}
    for kind in sorted({r[0] for r in ores}):
        a = [r for r in ores if r[0] == kind]
        b = [(r[0], r[1], r[2], *_transform(r[3], r[4], S, op)) for r in a]
        actual = [r for r in ores if r[0] == kind]
        expected_counts = Counter(b)
        actual_counts = Counter(actual)
        mineral_report[kind] = {
            "source_cells": len(a),
            "expected_by_material": {
                f"{k[0]}:{k[1]}": v for k, v in Counter((r[1], r[2]) for r in b).items()
            },
            "actual_by_material": {
                f"{k[0]}:{k[1]}": v for k, v in Counter((r[1], r[2]) for r in actual).items()
            },
            "missing": list((expected_counts - actual_counts).elements()),
            "extra": list((actual_counts - expected_counts).elements()),
            "symmetric_difference_cells": len(
                (expected_counts - actual_counts) + (actual_counts - expected_counts)
            ),
        }

    tech = _rows(folder, "technology.tsv")
    structures = []
    for r in tech:
        x, y, w, h = (int(r[k]) for k in ("x", "y", "width", "height"))
        # Rectangle center uses half-cell coordinates; transform center then compare
        # to same-orientation target rectangle, retaining fractional residuals.
        cx, cy = x + (w - 1) / 2, y + (h - 1) / 2
        tx, ty = _transform(cx, cy, S, op)
        structures.append(
            {
                "type": r["type"],
                "center": (cx, cy),
                "dims": (w, h),
                "entry": (int(r["entry-x"]), int(r["entry-y"])),
                "target_center": (tx, ty),
                "player": int(r["players"]),
            }
        )
    tech_report = []
    by_type = defaultdict(list)
    for s in structures:
        by_type[s["type"]].append(s)
    for typ, group in by_type.items():
        pairs, _missing, _extra = _matching(
            group,
            group,
            lambda a, b: (
                abs(a["center"][0] - b["target_center"][0]) + abs(a["center"][1] - b["target_center"][1]),
                a["dims"] != b["dims"],
            ),
        )
        for a, b, cost in pairs:
            tech_report.append(
                {
                    "type": typ,
                    "from": a["center"],
                    "mate": b["center"],
                    "target": a["target_center"],
                    "center_error": (
                        b["center"][0] - a["target_center"][0],
                        b["center"][1] - a["target_center"][1],
                    ),
                    "dims": a["dims"],
                    "mate_dims": b["dims"],
                    "entry": a["entry"],
                    "mate_entry": b["entry"],
                }
            )

    # True published-walk graph. Dijkstra charges cardinal world-cell distance,
    # matching the terrain study's `travel` metric.
    def travel(start, blocked=frozenset()):
        if start not in flat:
            return {}
        dist = {start: 0}
        queue = [(0, start)]
        while queue:
            cost, p = heapq.heappop(queue)
            if cost != dist[p]:
                continue
            for q in steps(p):
                if q in blocked:
                    continue
                n = cost + abs(p[0] - q[0]) + abs(p[1] - q[1])
                if n < dist.get(q, math.inf):
                    dist[q] = n
                    heapq.heappush(queue, (n, q))
        return dist

    starts = [
        (int(r["x"]), int(r["y"]))
        for r in sorted(_rows(folder, "starting-areas.tsv"), key=lambda r: int(r["player"]))
    ]
    pillars = [r for r in minerals if r["kind"] == "pillar"]
    pillar_positions = [(int(r["x"]), int(r["y"])) for r in pillars]
    yrm_positions = {(q[0], q[1]) for q in parsed}
    yrm_ini = configparser.ConfigParser(interpolation=None, strict=False)
    yrm_ini.read(folder / "map.yrm", encoding="latin-1")
    actual_tiberiums = (
        {
            (int(k) % 1000, int(k) // 1000)
            for k, v in yrm_ini["Terrain"].items()
            if v.upper() == "TIBTRE01"
        }
        if yrm_ini.has_section("Terrain")
        else set()
    )
    pillar_checks = [
        {
            "at": p,
            "exists_in_yrm": p in yrm_positions,
            "actual_tiberium": p in actual_tiberiums,
            "blocked_from_walk_graph": p not in flat,
            "material": int(r["overlay"]),
            "frame": int(r["frame"]),
        }
        for r, p in zip(pillars, pillar_positions)
    ]
    expected_pillar_coords = set(pillar_positions)
    pillar_y_differences = {
        "missing": sorted(expected_pillar_coords - actual_tiberiums),
        "extra": sorted(actual_tiberiums - expected_pillar_coords),
    }
    expected_pillars = Counter(
        (int(r["overlay"]), int(r["frame"]), *_transform(int(r["x"]), int(r["y"]), S, op))
        for r in pillars
    )
    actual_pillars = Counter(
        (int(r["overlay"]), int(r["frame"]), int(r["x"]), int(r["y"])) for r in pillars
    )
    pillar_symmetry = {
        "expected_missing": list((expected_pillars - actual_pillars).elements()),
        "unexpected_extra": list((actual_pillars - expected_pillars).elements()),
        "symmetric_difference_cells": sum((expected_pillars - actual_pillars).values())
        + sum((actual_pillars - expected_pillars).values()),
    }
    dist_rows = []
    repaired_ds = []
    if len(starts) >= 2:
        ds = [travel(p) for p in starts]
        for row, s in zip(tech, structures):
            e = s["entry"]
            players = int(row["players"])
            allowed = [i for i in range(2) if players & (1 << i)]
            vals = [ds[i].get(e) if i in allowed else None for i in range(2)]
            dist_rows.append(
                {
                    "type": s["type"],
                    "entry": e,
                    "player_mask": players,
                    "start_distances": vals,
                    "nearest_steps": min((v for v in vals if v is not None), default=None),
                    "reachable": any(v is not None for v in vals),
                }
            )
        flat, steps = walk[True]
        repaired_ds = [travel(p) for p in starts]
        flat, steps = walk[False]
        for row, s in zip(dist_rows, structures):
            player = row["player_mask"]
            e = s["entry"]
            row["repaired_start_distances"] = [
                repaired_ds[i].get(e) if player & (1 << i) else None for i in range(2)
            ]
    tech_distance_pairs = []
    # Shared buildings can be their own peer. The entrance may be different.
    for a in structures:
        if not (a["player"] & 1):
            continue
        targets = [
            b
            for b in structures
            if b["type"] == a["type"] and b["player"] & 2 and b["center"] == a["target_center"]
        ]
        if len(targets) != 1:
            raise ValueError(f"No unique counterpart for {a['type']} at {a['center']}")
        (b,) = targets
        da, db = ds[0].get(a["entry"]), ds[1].get(b["entry"])
        tech_distance_pairs.append(
            {
                "type": a["type"],
                "entry_a": a["entry"],
                "entry_b": b["entry"],
                "shared": a["player"] == 3,
                "distance_player_0": da,
                "distance_player_1": db,
                "absolute_distance_difference": abs(da - db)
                if da is not None and db is not None
                else None,
            }
        )
    # Match the gameplay definition in Economy.cpp and VerifyFinishing:
    # distance to the nearest actual mineral, excluding pillars. A deposit
    # may be adjacent to the start or surrounded by other deposits.
    awards = {r["field"]: int(r["players"]) for r in _rows(folder, "resource-rights.tsv")}
    fieldcells = defaultdict(set)
    for r in minerals:
        if r["kind"] in ("ore", "gems"):
            fieldcells[(r["field"], r["kind"])].add((int(r["x"]), int(r["y"])))
    resource_access = []
    access_by_shape = {}
    for (field, kind), foot in fieldcells.items():
        player = awards[field]

        def distances(all_dist, foot=foot, player=player):
            return [
                min((all_dist[i][p] for p in foot if p in all_dist[i]), default=None)
                if player & (1 << i)
                else None
                for i in range(2)
            ]

        record = {
            "field": int(field),
            "kind": kind,
            "players": player,
            "mineral_cells": len(foot),
            "start_distances": distances(ds),
            "repaired_start_distances": distances(repaired_ds),
        }
        resource_access.append(record)
        access_by_shape[(kind, frozenset(foot))] = record
    resource_pairs = []
    for (kind, foot), a in access_by_shape.items():
        if not (a["players"] & 1):
            continue
        b = access_by_shape[(kind, frozenset(_transform(*p, S, op) for p in foot))]
        da = a["start_distances"][0]
        db = b["start_distances"][1]
        resource_pairs.append(
            {
                "kind": kind,
                "field_player_0": a["field"],
                "field_player_1": b["field"],
                "shared": a["players"] == 3,
                "distance_player_0": da,
                "distance_player_1": db,
                "absolute_distance_difference": abs(da - db)
                if da is not None and db is not None
                else None,
            }
        )
    # Match the C++ export exactly, including one row per entitled person
    # for shared resources and none for unclaimed gems on lake islets.
    expected = Counter()
    for item in resource_access + dist_rows:
        key = item.get("kind") or item["type"]
        rights = item.get("players", item.get("player_mask"))
        for i, distance in enumerate(item["start_distances"]):
            if rights & (1 << i):
                if distance is None or item["repaired_start_distances"][i] is None:
                    raise ValueError(f"unreachable {key} for player {i}")
                expected[(i, key, distance)] += 1
    recorded = Counter(
        (int(r["player"]), r["kind"], int(r["steps"])) for r in _rows(folder, "economy-access.tsv")
    )
    if expected != recorded:
        raise ValueError(f"economy distance mismatch {expected - recorded} / {recorded - expected}")
    for row in dist_rows:
        finite = [v for v in row["start_distances"] if v is not None]
        row["start_distance_spread"] = max(finite) - min(finite) if len(finite) > 1 else None
    worst_entry = max(
        dist_rows,
        key=lambda r: r["start_distance_spread"] if r["start_distance_spread"] is not None else -1,
        default=None,
    )
    worst_center = max(
        tech_report, key=lambda r: abs(r["center_error"][0]) + abs(r["center_error"][1]), default=None
    )
    return {
        "op": op,
        "width": width,
        "height": height,
        "S": S,
        "yrm_cells": len(flat),
        "overlay_cells": len(overlay),
        "minerals": mineral_report,
        "mineral_yrm_errors": mineral_y_errors,
        "pillar_checks": pillar_checks,
        "pillar_positions_unique": len(set(pillar_positions)) == len(pillar_positions),
        "pillar_y_differences": pillar_y_differences,
        "pillar_symmetry": pillar_symmetry,
        "technology": tech_report,
        "technology_count_by_type": dict(Counter(r["type"] for r in tech)),
        "technology_distance_pairs": tech_distance_pairs,
        "resource_access": resource_access,
        "resource_distance_pairs": resource_pairs,
        "entry_distances": dist_rows,
        "worst_entry_distance_spread": worst_entry,
        "worst_technology_center_error": worst_center,
        "diagnostics": [],
    }


if __name__ == "__main__":
    import argparse
    import json

    ap = argparse.ArgumentParser()
    ap.add_argument("folder")
    ap.add_argument("op", choices="MVRXY")
    ap.add_argument("--ini")
    ap.add_argument("--tiles")
    a = ap.parse_args()
    print(json.dumps(evaluate(a.folder, a.op, a.ini, a.tiles), indent=2, default=list))
