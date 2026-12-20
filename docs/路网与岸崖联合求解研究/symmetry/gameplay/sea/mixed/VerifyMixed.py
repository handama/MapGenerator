"""Read a mixed relay from the YRM and test each physical deck in both directions."""

import json
import sys
from collections import deque
from functools import lru_cache
from pathlib import Path

root = Path.cwd()
sys.path.insert(0, str(root / "NewGenerator/Tests"))
import itertools

from VerifyDryCliffs import require
from VerifyFinishing import point, rows
from VerifyLakeIslands import interior
from VerifyWater import contours, map_cells, native_water_frames, published_walk_graph


def xy(row, prefix):
    return int(row[prefix + "x"]), int(row[prefix + "y"])


def verify(case, ini=None, tiles=None):
    """Return a JSON-ready record. The input directory is never changed."""
    case = Path(case).resolve()
    d, yrm = case / "stages", case / "map.yrm"
    ini = Path(ini) if ini else root / "相关INI/temperatmd.ini"
    tiles = Path(tiles) if tiles else root.parent / "Release/MapGenerator-master/Tile资源/温和"
    opts = json.loads((case / "args.json").read_text(encoding="utf8"))
    op = opts["env"]["MAP_PROBE_ACTION"]
    require(op in ("M", "V"), "mixed test requires a diagonal reflection")
    s = sum(int(opts["argv"][opts["argv"].index(k) + 1]) for k in ("--width", "--height"))
    flip = lambda p: (p[1], p[0]) if op == "M" else (s - p[1], s - p[0])
    primary = [interior(e) for closed, z, e in contours(d / "primary-rims.txt").values() if closed]
    require(
        len(primary) == 3
        and set(map(flip, primary[0])) == primary[1]
        and set(map(flip, primary[2])) == primary[2],
        "primary and relay pairing",
    )
    spans = rows(d, "confirmed-ground-bridges")
    require(
        spans == rows(d, "planned-ground-bridges")
        and len(spans) == 2
        and not rows(d, "confirmed-elevated-bridges")
        and {(r["kind"], r["purpose"]) for r in spans}
        == {("highway", "required"), ("trail", "optional")},
        "mixed bridge plan changed",
    )
    starts = [point(r) for r in sorted(rows(d, "starting-areas"), key=lambda r: int(r["island"]))]
    require(len(starts) == 2 and all(p in primary[i] for i, p in enumerate(starts)), "primary assignment")
    decoded = map_cells(yrm, include_bridge_repair_huts=True)[1].splitlines()
    huts = {
        tuple(map(int, line.split()[2:])) for line in decoded if line.startswith("# bridge-repair-hut ")
    }
    readback = {xy(r, "end-"): r for r in rows(d, "readback-repair")}
    require(
        len(huts) == len(readback) == 4 and huts == set(map(point, readback.values())), "CABHUT readback"
    )
    ends = {point(r): xy(r, "bank-") for r in rows(d, "confirmed-repair-ends")}
    links = {r["section"]: r["kind"] for r in rows(d, "path-sections")}
    sections = {r["section"] for r in rows(d, "readback-path")}
    arms = [None, None]
    lines = [None, None]
    for span in spans:
        u, v = (xy(span, k) for k in ("first-", "last-"))
        a, b = ends[u], ends[v]
        if a in primary[2]:
            a, b, u, v = b, a, v, u
        (k,) = [i for i in (0, 1) if a in primary[i]]
        require(b in primary[2] and arms[k] is None, "expected one crossing per home shore")
        dx, dy = (b[0] > a[0]) - (b[0] < a[0]), (b[1] > a[1]) - (b[1] < a[1])
        n = abs(a[0] - b[0]) + abs(a[1] - b[1])
        require(abs(dx) + abs(dy) == 1, "unaligned landing cells")

        def lane(i, j, a=a, dx=dx, dy=dy):
            return a[0] + dx * i + dy * j, a[1] + dy * i + dx * j

        require(u == lane(1, 0) and v == lane(n - 1, 0), "wrong inner dry landing")
        lines[k] = [[lane(i, j) for i in range(n + 1)] for j in (-1, 0, 1)]
        paved = span["kind"] == "highway"
        stamps = [r for r in rows(d, "bridge-stamps") if r["node"] == span["node"]]
        types = {int(r["type"]) for r in stamps}
        require(
            len(stamps) == 3 * (n - 1) and types <= set(range(205, 233) if paved else range(74, 102)),
            "wrong native bridge overlay material",
        )
        mouths = [r["section"] for r in rows(d, "path-ports") if r["node"] == span["node"]]
        require(all(j in sections and links[j] == span["kind"] for j in mouths), "unserved bridge port")
        if paved:
            require(
                len(mouths) == 2 and span["first-service"] == span["last-service"] == "direct",
                "highway requires two real pavement contacts",
            )
        services = []
        for tip in (u, v):
            row = readback[tip]
            walk = [tuple(map(int, p.split(","))) for p in row["walk"].split()]
            require(walk and walk[-1] == point(row), "invalid repair walk")
            services.append({"tip": tip, "stand": point(row), "steps": len(walk)})
        arms[k] = {
            "island": k + 1,
            "kind": span["kind"],
            "home": a,
            "relay": b,
            "steps": n,
            "level": int(span["level"]),
            "path_sections": mouths,
            "overlays": sorted(types),
            "huts": services,
        }
    require(
        {flip(p) for line in lines[0] for p in line} == {p for line in lines[1] for p in line}
        and arms[0]["level"] == arms[1]["level"]
        and flip(arms[0]["home"]) == arms[1]["home"],
        "unequal physical landing rows",
    )
    (road,) = [r for r in arms if r["kind"] == "highway"]
    offered = [r for r in rows(d, "mixed-survey") if r["result"] == "candidate"]
    layout = rows(d, "highway-layout")
    require(
        any(
            int(r["road-island"]) == road["island"]
            and xy(r, "home-") == road["home"]
            and xy(r, "far-") == road["relay"]
            and r["space"] == "1"
            and any(
                (p["axis"], p["lane"], p["first"], p["last"], p["turn"])
                == (r["axis"], r["lane"], r["begin"], r["end"], "-1")
                for p in layout
            )
            for r in offered
        ),
        "confirmed road was not in the joint corridor survey",
    )
    for stage in ("mixed-reserve", "mixed-final"):
        accepted = {
            (r["kind"], int(r["island"]), xy(r, "home-"), xy(r, "far-"))
            for r in rows(d, stage)
            if r["result"] in ("planned", "selected")
        }
        require(
            accepted == {(a["kind"], a["island"], a["home"], a["relay"]) for a in arms},
            stage + " differs from the physical bank assignment",
        )
    native = native_water_frames(ini, tiles)[-1](with_paths=True)
    out = {"arms": arms, "repair_huts": len(huts), "joint_candidates": len(offered)}
    for mode in ("published", "repaired"):
        _flat, adj = published_walk_graph(d, native, artifact=yrm, repaired=mode == "repaired")
        step = lru_cache(None)(adj)

        def travel(origin, blocked=frozenset(), step=step):
            dist, queue = {origin: 0}, deque([origin])
            while queue:
                p = queue.popleft()
                for q in step(p):
                    if q not in blocked and q not in dist:
                        dist[q] = dist[p] + 1
                        queue.append(q)
            return dist

        first, second = map(travel, starts)
        require(starts[1] in first and starts[0] in second, "disconnected start pair")
        cuts = []
        for lanes in lines:
            for line in lanes:
                for a, b in itertools.pairwise(line):
                    require(b in step(a) and a in step(b), f"broken lane {a} to {b}")
            cut = {line[len(line) // 2] for line in lanes}
            require(
                starts[1] not in travel(starts[0], cut) and starts[0] not in travel(starts[1], cut),
                "parallel crossing bypasses the relay",
            )
            cuts.append(sorted(cut))
        out[mode] = {
            "player_walk": first[starts[1]],
            "start_to_home": [first[arms[0]["home"]], second[arms[1]["home"]]],
            "relay_walk": travel(arms[0]["relay"])[arms[1]["relay"]],
            "cuts": cuts,
            "lanes": 3,
        }
        # A CABHUT is an obstacle. When all three deck lanes in the middle
        # are cut, an adjacent cell must remain reachable on its own shore.
        closed = {p for cut in cuts for p in cut}
        access = []
        for arm in arms:
            for side, hut in zip(("home", "relay"), arm["huts"]):
                x, y = hut["stand"]
                p = arm[side]
                dist = travel(p, closed)
                near = [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)]
                n = min((dist[q] for q in near if q in dist), default=-1)
                require(n >= 0, f"isolated maintenance hut {(x, y)} from {p}")
                access.append({"kind": arm["kind"], "side": side, "from_bank_to_neighbor": n})
        out[mode]["repair_after_cut"] = access
        shared = []
        for rec in rows(d, "technology"):
            if point(rec) not in primary[2]:
                continue
            entry = xy(rec, "entry-")
            require(
                rec["players"] == "3" and entry in first and entry in second, "unshared relay technology"
            )
            shared.append({"kind": rec["type"], "entry": entry, "steps": [first[entry], second[entry]]})
        out[mode]["relay_technology"] = shared
    return out


if __name__ == "__main__":
    print(json.dumps(verify(Path(sys.argv[1])), indent=2))
