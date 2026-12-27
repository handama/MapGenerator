"""Check through paths, their curvature and their actual connected components."""
import argparse
import math
from pathlib import Path
import subprocess

from MeasurePlanWater import measure, perimeter
from VerifyFinishing import rows


def deflection(line):
    path = [tuple(map(int, v.split(','))) for v in line.split()]
    x, y = path[0]
    dx, dy = path[-1][0]-x, path[-1][1]-y
    return max(abs((u-x)*dy-(v-y)*dx) for u,v in path) / math.hypot(dx,dy)


def verify(case, expected, joined=False):
    stages = case / "stages"
    layout, = rows(stages, "layout")
    assert layout["arrangement"] == ("joined-rivers" if joined else "independent-rivers"), layout
    rivers = rows(stages, "water-regions")
    paths = rivers + rows(stages, "river-joins")
    assert len(paths) == expected and min(deflection(r["centreline"]) for r in paths) >= 4
    assert len(rivers) == len({r["system"] for r in rivers}) == (1 if joined else expected)
    assert all(r["kind"] == "river" and r["centreline"] and not r["lake-mouths"] for r in rivers)
    art, = rows(stages, "composition")
    symmetry, = rows(stages, "symmetry")
    if int(symmetry["order"]) == 8 and joined:
        assert int(art["water-order"]) == (2 if int(symmetry["seed"]) == 128 else 4)
        assert len(paths) == 4
    if int(symmetry["seed"]) == 3087295575:
        banks = rows(stages, "confirmed-shore-owners")
        assert len(banks) == 4 and all(int(b["height-step"]) == 4 for b in banks)
    result = measure(case)
    seed = int(symmetry["seed"])
    if seed in (271, 158):
        assert result["openings"] == 4, result
        assert symmetry["transform"].startswith("mirror") == (seed == 158)
        size = int(art["width"])
        border = set(perimeter(size, size))
        wet = {(int(r["x"]), int(r["y"])) for r in rows(stages, "confirmed-water") if int(r["region"])}
        centre = (size, size)
        assert centre not in wet
        dry, frontier = {centre}, [centre]
        while frontier:
            x, y = frontier.pop()
            assert (x, y) not in border, "central land reaches the frame"
            for q in ((x-1, y), (x+1, y), (x, y-1), (x, y+1)):
                if q not in wet and q not in dry:
                    dry.add(q)
                    frontier.append(q)
        assert len(dry) > 100
    else:
        assert result["openings"] == 2*expected, result
    if joined:
        assert result["bodies"] == 1 and result["two_opening_bodies"] == 0, result
    else:
        assert result["two_opening_bodies"] == result["bodies"] == expected, result
    snapshots = list(stages.glob("*-unfilled.state"))
    assert snapshots and all(p.read_bytes() == snapshots[0].read_bytes() for p in snapshots)
    print("PASS", case, expected, "joined" if joined else "independent")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--cli", type=Path, default=Path("Release/NewGeneratorCli.exe"))
    args = parser.parse_args()
    for seed, count, size, water, joined in [
        (1, 2, 248, 60, False), (29, 4, 248, 60, False),
        (21, 6, 248, 60, False), (36, 8, 248, 60, False),
        (714682677, 2, 150, 52, False), (10, 4, 200, 52, False),
        (3087295575, 2, 150, 52, True), (1608214327, 4, 150, 52, True),
        (128, 4, 200, 52, True), (271, 4, 200, 52, True), (158, 2, 200, 52, True),
    ]:
        folder = args.output / str(seed)
        folder.mkdir(parents=True, exist_ok=False)
        subprocess.run([args.cli.resolve(), "--plan-only", "--symmetry", "--land", "inland",
                        "--theater", "temperate", "--width", str(size), "--height", str(size),
                        "--water", str(water), "--cliffs", "100", "--players", "8", "--start-area", "650",
                        "--connectivity", "45", "--user-seed", str(seed),
                        "--stages", folder / "stages", "--out", folder / "map.yrm"], check=True)
        verify(folder, count, joined)
