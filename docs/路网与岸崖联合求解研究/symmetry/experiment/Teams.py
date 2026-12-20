"""Compare actual two-team travel, including all repairable crossings."""

import argparse
import concurrent.futures
import csv
import functools
import hashlib
from collections import Counter
from itertools import combinations, permutations
from pathlib import Path

from Measure import (
    core,
    ini,
    mask,
    native_water_frames,
    point,
    published_walk_graph,
    require,
    rows,
    tiles,
    transform,
    travel,
)


def measure(folder):
    d, yrm = folder / "stages", folder / "map.yrm"
    options = (folder / "args.txt").read_text("utf8").split()
    width, height, rate = [
        int(options[options.index(key) + 1]) for key in ("--width", "--height", "--connectivity")
    ]
    turn = transform(folder.name[0], width + height)
    starts = sorted(rows(d, "starting-areas"), key=lambda r: int(r["player"]))
    require([int(r["team"]) for r in starts] == [1, 1, 2, 2], "expected two teams of two players")
    at = list(map(point, starts))
    result = {"batch": folder.parent.name, "case": folder.name, "width": width, "height": height}
    result["starts"] = mask(f"{x},{y}" for x, y in at)
    result["areas"] = mask(r["area"] for r in starts)

    def displacement(pair):
        return [
            sum(abs(x - y) for x, y in zip(min(map(turn, core(at[i]))), min(core(at[j]))))
            for i, j in enumerate(pair)
        ]

    matches = min(permutations([2, 3]), key=lambda p: (max(displacement(p)), sum(displacement(p))))
    result["match"] = mask(matches)
    result["spawn_L1"] = mask(displacement(matches))
    native = native_water_frames(ini, tiles)[-1](with_paths=True)
    for key, repaired in [("as_built", False), ("repaired", True)]:
        _, steps = published_walk_graph(d, native, artifact=yrm, repaired=repaired)
        steps = functools.lru_cache(None)(steps)
        dist = [travel(steps, p) for p in at]
        pairs = {}
        for i, j in combinations(range(4), 2):
            length = dist[i].get(at[j], -1)
            require(
                (length >= 0)
                == (at[i] in dist[j])
                == (rate >= 80 or starts[i]["team"] == starts[j]["team"]),
                f"wrong connectivity for {at[i]} / {at[j]}",
            )
            pairs[i, j] = length
        result[key + "_teammates"] = mask([pairs[0, 1], pairs[2, 3]])
        result[key + "_opponents"] = mask(pairs[i, j] for i in range(2) for j in matches)
    wear = Counter(r["condition"] for r in rows(d, "bridge-damage"))
    result["scenic"] = wear["scenic"]
    result["exit_break"] = wear["exit-break"]
    result["scenic_xy"] = (
        ";".join(
            f"{r['first-x']},{r['first-y']}-{r['last-x']},{r['last-y']}"
            for r in rows(d, "bridge-damage")
            if r["condition"] == "scenic"
        )
        or "-"
    )
    deposits = rows(d, "resource-totals")
    result["economy"] = mask(int(r["base"]) + int(r["wild"]) for r in deposits)
    result["tech"] = mask(r["tech-score-840"] for r in deposits)
    result["sha256"] = hashlib.sha256(yrm.read_bytes()).hexdigest()
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("directories", type=Path, nargs="+")
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    folders = [f.parent for d in args.directories for f in sorted(d.glob("*/args.txt"))]
    require(folders, "no recorded team maps")
    with concurrent.futures.ProcessPoolExecutor(max_workers=3) as pool:
        data = list(pool.map(measure, folders))
    with args.out.open("w", encoding="utf-8", newline="") as stream:
        w = csv.DictWriter(stream, fieldnames=list(data[0]), delimiter="\t", lineterminator="\n")
        w.writeheader()
        w.writerows(data)
    for r in data:
        print(
            r["batch"],
            r["case"],
            r["spawn_L1"],
            r["as_built_teammates"],
            r["as_built_opponents"],
            r["scenic"],
        )
