"""Measure single and joint deck failures on each final graph. No generator calls."""

import argparse
import csv
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from itertools import combinations
from pathlib import Path

here = Path(__file__).resolve().parent
sys.path[:0] = [str(here), str(here.parent.parent / "experiment")]
from EconomyAudit import _transform
from Measure import ini, native_water_frames, point, published_walk_graph, require, rows, tiles, travel


def get(r, stem):
    return tuple(int(r[stem + "-" + c]) for c in "xy")


def links(d, turn):
    tips = {point(r): r for r in rows(d, "confirmed-repair-ends")}
    out = {}
    for r in rows(d, "confirmed-ground-bridges"):
        a, b = [get(tips[get(r, k)], "bank") for k in ("first", "last")]
        elevated = int(tips[get(r, "first")]["elevated"])
        length = abs(a[0] - b[0]) + abs(a[1] - b[1])
        along = a[1] == b[1]

        def at(i, k, a=a, along=along):
            return (a[0] + i, a[1] + k) if along else (a[0] + k, a[1] + i)

        require(at(length, 0) == b, "noncanonical deck")
        # The high span is a weighted shortcut. Leave every edge of the
        # ground underneath it intact. A low span is a sequence of cells.
        edges = set()
        for k in (-1, 0, 1):
            if elevated:
                edges.add((at(0, k), at(length, k)))
            else:
                # Close the edges on either side of the midline to handle
                # spans with either parity without favouring one approach.
                for i in {(length - 1) // 2, length // 2}:
                    edges.add((at(i, k), at(i + 1, k)))
        out[r["node"]] = {"a": a, "b": b, "edges": edges, "length": length}
    by_points = {frozenset([v["a"], v["b"]]): i for i, v in out.items()}
    for i, v in out.items():
        j = by_points[frozenset((turn(v["a"]), turn(v["b"])))]
        v["peer"] = j
        require(
            {frozenset((turn(a), turn(b))) for a, b in v["edges"]}
            == {frozenset(e) for e in out[j]["edges"]},
            "different lost lanes",
        )
    return out


def verify(case):
    s = int(case.name.split("-")[-1]) * 2
    opts = json.loads((case / "args.json").read_text("utf8"))
    op = opts["env"]["MAP_PROBE_ACTION"]

    def turn(p):
        return _transform(*p, s, op)

    d = case / "stages"
    bridges = links(d, turn)
    if not bridges:
        return []
    require(len(bridges) <= 2, "control set contains at most one orbit")
    keys = sorted(bridges)
    starts = list(map(point, sorted(rows(d, "starting-areas"), key=lambda r: int(r["player"]))))
    frames = native_water_frames(ini, tiles)[-1](with_paths=True)

    def graph(repaired):
        _, edges = published_walk_graph(d, frames, artifact=case / "map.yrm", repaired=repaired)
        return lru_cache(None)(edges)

    full = graph(True)
    for link in bridges.values():
        require(all(b in full(a) and a in full(b) for a, b in link["edges"]), "missing real lane")

    def measure(steps):
        reach = travel(steps, starts[0])
        return (reach.get(starts[1]), {i: travel(steps, l["a"]).get(l["b"]) for i, l in bridges.items()})

    def trial(closed):
        off = {edge for i in closed for a, b in bridges[i]["edges"] for edge in ((a, b), (b, a))}
        return measure(lambda p: (q for q in full(p) if (p, q) not in off))

    scores = {subset: trial(subset) for k in range(len(keys) + 1) for subset in combinations(keys, k)}
    actual = tuple(sorted({r["node"] for r in rows(d, "bridge-damage") if r["condition"] == "broken"}))
    require(measure(graph(False)) == scores[actual], "real damaged crossing differs from the cut graph")
    require(scores[actual][0] is not None, "lost required connection")
    output = []
    for closed, (player, walks) in scores.items():
        reverse = tuple(sorted(bridges[k]["peer"] for k in closed))
        other, peers = scores[reverse]
        require((player is None) == (other is None), "dual cuts disconnect players differently")
        for i, b in bridges.items():
            j = b["peer"]
            distance, partner = walks[i], peers[j]
            require((distance is None) == (partner is None), "dual cuts split different banks")
            if i not in closed:
                require(distance == b["length"], "open deck length changed")
            output.append(
                {
                    "case": case.name,
                    "closed": "+".join(closed) or "-",
                    "node": i,
                    "peer": j,
                    "from_xy": ",".join(map(str, b["a"])),
                    "to_xy": ",".join(map(str, b["b"])),
                    "player_walk": player if player is not None else "split",
                    "bank_walk": distance if distance is not None else "split",
                    "reflected_cut": "+".join(reverse) or "-",
                    "peer_walk": partner if partner is not None else "split",
                    "gap": abs(distance - partner) if distance is not None else "",
                    "published": int(actual == closed),
                }
            )
    return output


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("cases", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=3)
    args = parser.parse_args()
    samples = sorted(p.parent for p in args.cases.resolve().glob("*/args.json"))
    with ProcessPoolExecutor(max_workers=args.jobs) as workers:
        items = [item for result in workers.map(verify, samples) for item in result]
    require(items, "no bridges")
    with args.out.open("x", encoding="utf8", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=items[0].keys(), delimiter="\t", lineterminator="\n")
        writer.writeheader()
        writer.writerows(items)
    print("PASS", len({(r["case"], r["closed"]) for r in items}), "states,", len(items), "bank pairs")


if __name__ == "__main__":
    main()
