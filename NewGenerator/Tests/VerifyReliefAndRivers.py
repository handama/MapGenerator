"""Replay the 150-square temperate plateau and boundary-river regressions."""
import argparse
from collections import deque
from pathlib import Path
import subprocess

from MeasurePlanWater import measure
from VerifyFinishing import point, rows, verify
from VerifyWater import native_water_frames, published_walk_graph


CASES = {
    # seed, cliffs, connectivity, veg, slopes, roads, highways, surface, wetness, wave
    "plateau": (1181405481, 40, 66, 88, 87, 63, 20, 94, 15, 2),
    "high": (1181405481, 100, 66, 88, 87, 63, 20, 94, 15, 2),
    "river": (3533478403, 100, 98, 86, 11, 49, 97, 22, 41, 45),
    "meander": (1387125524, 100, 58, 33, 49, 49, 58, 87, 82, 91),
}
OPTIONS = "user-seed cliffs connectivity veg slopes roads highways surface-density wetness terrain-wave".split()


def check_central_access(case, ini, tiles):
    """Measure the original seats on the walk graph available at plan-starts."""
    d = case / "stages"
    group, = rows(d, "symmetry")
    assert group["transform"] == "center" and group["order"] == "2"
    center = tuple(int(group[k])//2 for k in ("center2x", "center2y"))
    assert any(r["kind"] == "highway" and int(r["water"]) and
               all(int(r["first-"+k]) <= v <= int(r["last-"+k]) for k, v in zip("xy", center))
               for r in rows(d, "confirmed-ground-bridges")), "missing central highway bridge"
    frames = native_water_frames(ini, tiles)[-1](with_paths=True)
    flat, edges = published_walk_graph(d, frames, artifact=case/"map.yrm", structural=True, repaired=True)
    assert center in flat, "central bridge is not passable"
    steps, queue = {center: 0}, deque([center])
    while queue:
        p = queue.popleft()
        for q in edges(p):
            if q not in steps:
                steps[q] = steps[p]+1
                queue.append(q)
    seats = [point(r) for r in rows(d, "regional-seats")]
    assert len(seats) == int(group["players"]) and all(p in steps for p in seats)
    gaps = [abs(steps[p]-steps[q]) for p, q in zip(seats, seats[len(seats)//2:])]
    assert max(gaps) <= 8, f"unequal access to the central bridge from the original seats {gaps}"
    assert seats == [point(r) for r in rows(d, "starting-areas")], "planned seat moved"
    print("PASS central bridge walking gaps", gaps)


def check(name, case):
    stages = case / "stages"
    if name in ("river", "meander"):
        body, = rows(stages, "water-regions")
        water = measure(case)
        assert body["kind"] == "river" and body["centreline"] and not body["lake-mouths"]
        assert water["bodies"] == 1 and water["openings"] == 2, water
        return
    # A shared shelf with a cut has an outer closure and an inner rim.
    # Several independent hills at the same level do not qualify.
    regions = rows(stages, "relief-regions")
    base, = [r for r in regions if r["parent"] == "0" and int(r["rims"]) >= 2]
    assert int(base["area"]) > 150 * 150
    if name == "high":
        assert any(r["parent"] == base["region"] and int(r["height-step"]) > 0 for r in regions)
    else:
        # Follow the committed plot, never an absolute coordinate from a previous layout.
        plot = max((r for r in rows(stages, "decorative-landforms") if r["result"] == "committed"
                    and int(r["rise"]) > 0), key=lambda r: int(r["interior"]))
        floor = {point(r) for r in rows(stages, "decorative-frames")
                 if r["id"] == plot["id"] and r["tile"] == "0" and r["walkable"] == r["level"]}
        trees = {point(r) for r in rows(stages, "nature") if r["kind"] == "tree"}
        assert trees & floor, "empty decorative plateau"
        print("Plateau trees", len(trees & floor))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--cli", type=Path, default=Path("Release/NewGeneratorCli.exe"))
    parser.add_argument("--ini", type=Path, default=Path("相关INI/temperatmd.ini"))
    parser.add_argument("--tiles", type=Path, default=Path("../Release/MapGenerator-master/Tile资源/温和"))
    args = parser.parse_args()
    for name, values in CASES.items():
        case = args.output / name
        case.mkdir(parents=True, exist_ok=False)
        artifact = case / "map.yrm"
        options = [s for key, value in zip(OPTIONS, values, strict=True) for s in ("--" + key, str(value))]
        subprocess.run([args.cli.resolve(), "--symmetry", "--land", "inland", "--theater", "temperate",
                        "--width", "150", "--height", "150", "--players", "8", "--start-area", "650",
                        "--water", "52", "--ore", "50", "--tech", "1", *options,
                        "--stages", case / "stages", "--out", artifact], check=True)
        verify(case / "stages", args.ini, args.tiles, artifact)
        check(name, case)
        if name == "meander":
            check_central_access(case, args.ini, args.tiles)
