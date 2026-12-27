"""Replay the 150-square temperate plateau and boundary-river regressions."""
import argparse
from pathlib import Path
import subprocess

from MeasurePlanWater import measure
from VerifyFinishing import point, rows, verify


CASES = {
    # seed, cliffs, connectivity, veg, slopes, roads, highways, surface, wetness, wave
    "plateau": (1181405481, 40, 66, 88, 87, 63, 20, 94, 15, 2),
    "high": (1181405481, 100, 66, 88, 87, 63, 20, 94, 15, 2),
    "river": (3533478403, 100, 98, 86, 11, 49, 97, 22, 41, 45),
    "meander": (1387125524, 100, 58, 33, 49, 49, 58, 87, 82, 91),
}
OPTIONS = "user-seed cliffs connectivity veg slopes roads highways surface-density wetness terrain-wave".split()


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
