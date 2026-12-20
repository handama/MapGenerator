"""Reconstruct geometry, hard constraints, and walking on the archived probe's YRMs.

The experiment is read-only. Store all results outside its inputs.
"""

import argparse
import concurrent.futures
import contextlib
import csv
import hashlib
import json
import subprocess
import sys
import traceback
from collections import Counter
from pathlib import Path

from Measure import (
    by_pair,
    contours,
    ini,
    mask,
    native_water_frames,
    overlap,
    point,
    published_walk_graph,
    require,
    root,
    rows,
    tiles,
    transform,
)
from VerifyAccessContinuity import edits
from VerifyAccessContinuity import verify as continuity
from VerifyBoundaryFill import theater_tiles, verify_boundary_fill
from VerifyFinishing import verify as finishing
from VerifyFixtureLayout import verify_layout
from VerifyOrdinarySurface import verify as grade
from VerifyStartRelations import verify as relations
from VerifyWater import walk_components


def geometry(case, d, row):
    opts = (case / "args.txt").read_text("utf8").split()
    w, h = [int(opts[opts.index(k) + 1]) for k in ("--width", "--height")]
    turn = transform(case.name[0], w + h)
    row.update(width=w, height=h)
    stages = [r["stage"] for r in rows(d, "pipeline") if r["status"] == "done"]
    expected = [
        "road-plan",
        "confirm-structure",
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
    require([s for s in stages if s in expected] == expected, "unexpected structure / publication order")
    require(rows(d, "readback-path"), "empty road readback")
    actual = contours(d / "contours.txt")
    n = len(contours(d / "confirmed-contours.txt"))
    for name, items in (
        ("primary", contours(d / "primary-rims.txt").values()),
        ("highland", contours(d / "raw-guides.txt").values()),
        ("shore", [v for k, v in actual.items() if k >= n]),
        ("cliff", [v for k, v in actual.items() if k < n]),
    ):
        row[name] = by_pair(items, turn)[0]
    require(row["primary"] == row["highland"] == 100, "unpaired input region")
    kinds = {r["section"]: r["kind"] for r in rows(d, "path-sections")}
    for kind in ["highway", "trail"]:
        cells = {point(r) for r in rows(d, "path-owners") if kinds[r["section"]] == kind}
        row[kind] = overlap(set(map(turn, cells)), cells) if cells else "-"
    ramps = rows(d, "path-ramps")
    bodies = {point(r) for r in ramps}
    row["ramps"] = len({r["node"] for r in ramps})
    row["ramp_overlap"] = overlap(set(map(turn, bodies)), bodies) if bodies else "-"
    if case.name.endswith("-corridors"):

        def ends(r):
            z = int(r["lane"])
            axis = int(r["axis"])
            require(r["turn"] == "-1" and r["lane"] == r["end-lane"], "bent trunk")
            return {(i, z) if axis else (z, i) for i in (int(r["first"]), int(r["last"]))}

        a, b = map(ends, rows(d, "highway-layout"))
        require(
            set(map(turn, a)) == b and "--highway-demand" not in opts, "demanded or unmatched terminals"
        )
        require(
            row["ramps"] == 4 and row["ramp_overlap"] == 100, "expected four paired plateau crossings"
        )
        require(row["shore"] != "-" and row["cliff"] != "-", "missing principal rim")
        row["candidate_pairs"] = len(rows(d, "paired-corridors"))
        require(row["candidate_pairs"] > 0, "missing chord survey")
    else:
        row["candidate_pairs"] = "-"


def access(d, yrm, frames, row):
    stats, impact = continuity(d, yrm, frames)
    results = Counter()
    for (_, now), n in stats.items():
        results[now] += n
    row.update(
        samples=sum(results.values()),
        connected=results["connected"],
        disconnected=results["disconnected"],
        blocked=results["endpoint-blocked"],
        changed=sum(impact.values()),
    )
    if results["connected"] == row["samples"]:
        return []
    flat, steps = published_walk_graph(d, frames, artifact=yrm, structural=True)
    before, _, _ = walk_components(flat, steps, {})
    change = edits(d)
    details = []
    for r in rows(d, "walking-connectivity"):
        if r["status"] == "connected":
            continue
        pts = [(int(r[k + "-x"]), int(r[k + "-y"])) for k in ["upper", "lower"]]
        a, b = (before.get(p) if p in flat else None for p in pts)
        old = "endpoint-blocked" if not a or not b else "connected" if a == b else "disconnected"
        details.append(
            {
                "batch": row["batch"],
                "case": row["case"],
                "contour": r["contour"],
                "upper": mask(pts[0]),
                "lower": mask(pts[1]),
                "before": old,
                "after": r["status"],
                "upper_edit": change.get(pts[0], "-"),
                "lower_edit": change.get(pts[1], "-"),
            }
        )
    require(sum(x["before"] == "connected" for x in details) == row["changed"], "lost advisory")
    return details


def check(task):
    case, out = task
    d, yrm = case / "stages", case / "map.yrm"
    out.mkdir(parents=True, exist_ok=False)
    row = {"batch": case.parent.name, "case": case.name}
    details = []
    with (out / "checks.log").open("w", encoding="utf8") as log, contextlib.redirect_stdout(log):
        try:
            report = out / "terrain.json"
            with (out / "terrain.log").open("wb") as h:
                subprocess.run(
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
                        report,
                        "--contour-fit",
                    ],
                    stdout=h,
                    stderr=subprocess.STDOUT,
                    check=True,
                )
            row["hard"] = json.loads(report.read_bytes())["hard_errors"]
            require(row["hard"] == 0, "terrain errors")
            geometry(case, d, row)
            verify_layout(d, overpasses=set())
            verify_boundary_fill(
                d,
                theater_tiles(ini, "WaterSet")[8],
                theater_tiles(ini, "BridgeSet"),
                terrain=(ini, tiles),
            )
            grade(d, ini, tiles)
            finishing(d, ini, tiles, yrm)
            frames = native_water_frames(ini, tiles)[-1](with_paths=True)
            details = access(d, yrm, frames, row)
            relations(d, yrm, ini, tiles)
            row["sha256"] = hashlib.sha256(yrm.read_bytes()).hexdigest()
            row["checks"] = "PASS"
        except (
            AssertionError,
            OSError,
            RuntimeError,
            ValueError,
            KeyError,
            IndexError,
            subprocess.CalledProcessError,
        ) as ex:
            traceback.print_exc(file=log)
            row["checks"] = "FAIL " + str(ex)[:200]
    return row, details


def save(path, records):
    fields = list(dict.fromkeys(k for item in records for k in item))
    with path.open("x", encoding="utf8", newline="") as out:
        table = csv.DictWriter(out, fieldnames=fields, delimiter="\t", lineterminator="\n")
        table.writeheader()
        table.writerows(records)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("experiment", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    target = args.out.resolve()
    batch = args.experiment.resolve()
    manifest = json.loads((batch / "manifest.json").read_bytes())
    if (
        (root / "Release/PortQA").resolve() not in target.parents
        or batch == target
        or batch in target.parents
    ):
        parser.error("--out must be a separate new directory under Release/PortQA")
    cases = [q.parent for q in sorted(batch.glob("**/args.txt"))]
    require(cases and len(cases) == manifest["count"], "incomplete invocation list")
    target.mkdir(parents=True, exist_ok=False)
    with concurrent.futures.ProcessPoolExecutor(max_workers=3) as pool:
        checked = list(pool.map(check, [(p, target / p.parent.name / p.name) for p in cases]))
    primary = [entry for entry, _ in checked]
    diagnostics = [r for _, group in checked for r in group]
    save(target / "acceptance.tsv", primary)
    if diagnostics:
        save(target / "advisory.tsv", diagnostics)
    for r in primary:
        print(r["batch"], r["case"], r["checks"])
    sys.exit(int(any(r["checks"] != "PASS" for r in primary)))


if __name__ == "__main__":
    main()
