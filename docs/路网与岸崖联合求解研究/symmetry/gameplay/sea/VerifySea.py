"""Rebuild all three low bridge lanes from the YRM and isolate each crossing."""

import functools
import json
import sys
from pathlib import Path

here = Path(__file__).resolve().parent
sys.path.insert(0, str(Path.cwd() / "docs/路网与岸崖联合求解研究/symmetry/experiment"))
from Measure import (
    contours,
    interior,
    overlap,
    point,
    published_walk_graph,
    read,
    require,
    rows,
    state,
    transform,
    travel,
)


def geometry(case, d, result):
    args = json.loads((case / "args.json").read_text(encoding="utf8"))
    op, argv = args["env"]["MAP_PROBE_ACTION"], args["argv"]
    w, h = (int(argv[argv.index(f"--{k}") + 1]) for k in ("width", "height"))
    turn = {"X": lambda p: (w + h - p[0], p[1]), "Y": lambda p: (p[0], w + h - p[1])}.get(op)
    turn = turn or transform(op, w + h)
    relay = op in ("M", "V")
    result.update(op=op, side=[w, h])
    seq = [r["stage"] for r in rows(d, "pipeline") if r["status"] == "done"]
    order = [
        "water-plan",
        "plan-guides",
        "road-plan",
        "plan-ramps",
        "plan-island-links",
        "plan-wood-bridges",
        "plan-trails",
        "confirm-structure",
        "stage-key-terrain",
        "solve-contours",
        "fill-structure-surface",
        "commit-structure",
        "pave-roads",
        "place-bridge-huts",
        "plan-starts",
        "plan-economy",
        "grade-surface",
        "check-ground-bridges",
        "finish-surface",
        "export-yrm",
        "readback-yrm",
        "report-connectivity",
        "publish-yrm",
    ]
    require([s for s in seq if s in order] == order, "stage order")
    empty = d / "road-plan-unfilled.state"
    require(not any(any(v) for v in state(empty).values()), "terrain already painted")
    for stage in (
        "plan-island-links",
        "plan-water-bridges",
        "plan-wood-bridges",
        "plan-trails",
        "network",
        "confirm-path",
    ):
        require(
            (d / (stage + "-unfilled.state")).read_bytes() == empty.read_bytes(),
            "painted before " + stage,
        )
    for kind in ("path-nodes", "path-sections", "path-ports", "routes"):
        require(rows(d, "planned-" + kind) == rows(d, "confirmed-" + kind), "replanned " + kind)
    primary = rows(d, "primary-islands")
    require([int(r["players"]) for r in primary] == [1, 1] + [0] * relay, "wrong island allocation")
    rings = [interior(edges) for closed, _, edges in contours(d / "primary-rims.txt").values() if closed]
    require(len(rings) == len(primary), "missing primary rim")
    require(set(map(turn, rings[0])) == rings[1], "residential islands do not match")
    if relay:
        require(set(map(turn, rings[2])) == rings[2], "transfer island does not match")
    filled = state(d / "region-fill.state")
    wet = {point(r) for r in rows(d, "paved-water")}
    land = set(filled) - wet
    result.update(land_iou=overlap(set(map(turn, land)), land), primary_area=list(map(len, rings)))
    roads = {r["section"]: r["kind"] for r in rows(d, "path-sections")}
    for k in ("highway", "trail"):
        cells = {point(r) for r in rows(d, "path-owners") if roads[r["section"]] == k}
        result[k + "_cells"] = len(cells)
        require(cells, "no " + k)
    require(rows(d, "readback-path"), "no path readback")
    choices = rows(d, "sea-crossings")
    (chosen,) = [r for r in choices if r["result"] == "selected"]
    x, y = read(chosen, "home-"), read(chosen, "far-")
    require(x in rings[0] and y in rings[-1], "wrong player-1 bank")
    expected = [(x, y)]
    if relay:
        require(turn(x) in rings[1] and turn(y) in rings[-1], "wrong player-2 bank")
        expected.append((turn(x), turn(y)))
    else:
        require(turn(x) == y and turn(y) == x, "direct bridge not self-corresponding")
    result.update(arms=expected, choices=len(choices) - 1)
    require(int(chosen["steps"]) == abs(x[0] - y[0]) + abs(x[1] - y[1]), "landing metric")
    seats = rows(d, "sea-reservations")
    result["reserved"] = [[read(r, "home-"), read(r, "far-")] for r in seats if r["result"] == "selected"]
    accepted = [r for r in rows(d, "wood-sites") if r["result"] == "accepted" and r["island-link"] == "1"]
    require(
        len(accepted) == len(expected) and all(r["required-bank"] == "1" for r in accepted),
        "extra crossing",
    )
    huts = {read(r, "end-") for r in rows(d, "readback-repair") if r["walk"].strip()}
    ends = {point(r): read(r, "bank-") for r in rows(d, "confirmed-repair-ends")}
    actual = []
    for r in rows(d, "confirmed-ground-bridges"):
        u, v = read(r, "first-"), read(r, "last-")
        require(r["kind"] == "trail" and {u, v} <= huts, "missing repairable wooden crossing")
        actual.append(frozenset((ends[u], ends[v])))
    require(
        len(expected) == len(actual) and set(actual) == set(map(frozenset, expected)),
        "actual landing cells differ",
    )
    require(not rows(d, "confirmed-elevated-bridges"), "additional elevated crossing")
    return expected


def walk(d, yrm, frames, spans, repaired):
    flat, adjacent = published_walk_graph(d, frames, artifact=yrm, repaired=repaired)
    steps = functools.lru_cache(None)(adjacent)
    a, b = map(point, sorted(rows(d, "starting-areas"), key=lambda r: int(r["player"])))
    require({a, b} <= flat.keys(), "unwalkable start")
    left, right = travel(steps, a), travel(steps, b)
    require(b in left and a in right, "unreachable opposite player")
    arm_lengths = []
    for (x, y), (u, v) in spans:
        require((x == u) != (y == v), "bent bridge")
        dx, dy = (u > x) - (u < x), (v > y) - (v < y)
        length = abs(x - u) + abs(y - v)

        def lane(i, j, x=x, y=y, dx=dx, dy=dy):
            return (x + i * dx + j * dy, y + i * dy + j * dx)

        for j in (-1, 0, 1):
            for i in range(length):
                p, q = lane(i, j), lane(i + 1, j)
                require(q in steps(p) and p in steps(q), f"blocked {p} to {q}")
        cut = {lane(length // 2, j) for j in (-1, 0, 1)}
        require(
            b not in travel(steps, a, cut) and a not in travel(steps, b, cut), "unpaired parallel route"
        )
        arm_lengths.append(length)
    return {
        "player_distance": left[b],
        "arm_lengths": arm_lengths,
        "cuts": len(spans),
        "start_to_home": [left[spans[0][0]], right[spans[1][0] if len(spans) == 2 else spans[0][1]]],
    }
