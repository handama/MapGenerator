"""Stock terrain, phase, readback and component checks on existing samples."""

import argparse
import concurrent.futures
import contextlib
import csv
import hashlib
import json
import subprocess
import sys
import time
import traceback
from pathlib import Path

root = Path.cwd()
ini = root / "相关INI/temperatmd.ini"
tiles = root.parent / "Release/MapGenerator-master/Tile资源/温和"
sys.path.insert(0, str(root / "NewGenerator/Tests"))
from VerifyAccessContinuity import verify as continuity
from VerifyBoundaryFill import theater_tiles, verify_boundary_fill
from VerifyDryCliffs import require
from VerifyFinishing import rows
from VerifyFinishing import verify as finishing
from VerifyFixtureLayout import verify_layout
from VerifyOrdinarySurface import verify as grade
from VerifyStartRelations import verify as relations
from VerifyWater import native_water_frames


def check(params):
    case, out = params
    d = case / "stages"
    yrm = case / "map.yrm"
    out.mkdir(parents=True, exist_ok=False)
    row = {
        "case": case.name,
        "sha256": hashlib.sha256(yrm.read_bytes()).hexdigest() if yrm.exists() else None,
    }
    errors = []

    def terrain():
        with (out / "terrain.log").open("wb") as log:
            result = subprocess.run(
                [
                    sys.executable,
                    "-B",
                    "-X",
                    "utf8",
                    root / "Tools/CheckTerrain.py",
                    yrm,
                    "--ini-dir",
                    ini.parent,
                    "--tile-dir",
                    tiles,
                    "--report",
                    out / "terrain.json",
                    "--contour-fit",
                ],
                stdout=log,
                stderr=subprocess.STDOUT,
                check=False,
            )
        row["hard_errors"] = json.loads((out / "terrain.json").read_bytes())["hard_errors"]
        require(result.returncode == 0 and row["hard_errors"] == 0, "check terrain failed")

    def path():
        seq = [r["stage"] for r in rows(d, "pipeline") if r["status"] == "done"]
        stages = [
            "water-plan",
            "plan-guides",
            "road-plan",
            "confirm-structure",
            "stage-key-terrain",
            "solve-contours",
            "fill-structure-surface",
            "commit-structure",
            "pave-roads",
            "plan-starts",
            "plan-economy",
            "grade-surface",
            "finish-surface",
            "export-yrm",
            "readback-yrm",
            "report-connectivity",
            "publish-yrm",
        ]
        require([s for s in seq if s in stages] == stages, "stage order")
        row["path_frames"] = len(rows(d, "readback-path"))
        require(row["path_frames"] > 0, "missing path readback")
        require(
            (case / "run.log").read_text("utf8").lstrip().startswith("ok seed="), "CLI readback failure"
        )

    def access():
        stat, changes = continuity(d, yrm, native_water_frames(ini, tiles)[-1](with_paths=True))
        row["samples"] = " ".join(f"{a}->{b}={v}" for (a, b), v in sorted(stat.items()))
        row["edits"] = " ".join(f"{k}={v}" for k, v in sorted(changes.items()))

    checks = {
        "terrain": terrain,
        "layout": lambda: verify_layout(d, overpasses=set()),
        "fill": lambda: verify_boundary_fill(
            d, theater_tiles(ini, "WaterSet")[8], theater_tiles(ini, "BridgeSet"), terrain=(ini, tiles)
        ),
        "grade": lambda: grade(d, ini, tiles),
        "finishing": lambda: finishing(d, ini, tiles, yrm),
        "path": path,
        "access": access,
        "relations": lambda: relations(d, yrm, ini, tiles),
    }
    with (out / "checks.log").open("w", encoding="utf8") as log, contextlib.redirect_stdout(log):
        for key, fn in checks.items():
            print("Checking", key, flush=True)
            try:
                fn()
                row[key] = "PASS"
            except Exception as e:  # noqa: BLE001 - run the remaining independent checks after an error
                row[key] = "FAIL"
                errors.append(key + ": " + str(e)[:220])
                traceback.print_exc(file=log)
    row["result"] = " | ".join(errors) or "PASS"
    print(case.name, row["result"], flush=True)
    (out / "result.json").write_text(json.dumps(row, ensure_ascii=False, indent=2), "utf8")
    return row


def main():
    p = argparse.ArgumentParser()
    p.add_argument("folder", type=Path)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--jobs", type=int, default=3)
    args = p.parse_args()
    start = time.monotonic()
    work = args.out.resolve()
    work.mkdir(parents=True, exist_ok=False)
    tasks = [(f.parent, work / f.parent.name) for f in sorted(args.folder.resolve().glob("*/args.json"))]
    require(tasks, "empty test run")
    with concurrent.futures.ProcessPoolExecutor(max_workers=args.jobs) as pool:
        results = list(pool.map(check, tasks))
    with (work / "checks.tsv").open("w", encoding="utf8", newline="") as t:
        w = csv.DictWriter(
            t,
            fieldnames=list(dict.fromkeys(k for r in results for k in r)),
            delimiter="\t",
            lineterminator="\n",
        )
        w.writeheader()
        w.writerows(results)
    print("elapsed", round(time.monotonic() - start, 1))
    return int(any(r["result"] != "PASS" for r in results))


if __name__ == "__main__":
    sys.exit(main())
