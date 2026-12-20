"""Replay explicitly selected temperate inputs with independent YRM and stage checks."""

import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys

from VerifyAccessContinuity import verify as verify_continuity
from VerifyDryCliffs import require
from VerifyFinishing import verify as verify_finishing
from VerifyStartRelations import verify as verify_relations
from VerifyWater import native_water_frames


ROOT = Path(__file__).resolve().parents[2]
CASES = ROOT / "docs/路网与岸崖联合求解研究/evidence/temperate-cases.tsv"


def replay(args, record, frames):
    name = record["case"]
    folder = args.out / name
    folder.mkdir(parents=True, exist_ok=False)
    artifact = folder / "map.yrm"
    stages = folder / "stages"
    report = folder / "audit.json"
    options = record["arguments"]
    (folder / "args.txt").write_text(options + "\n", encoding="utf-8")
    with (folder / "run.log").open("wb") as log:
        subprocess.run([args.cli, "--ini", args.ini, "--tiles", args.tiles, *options.split(),
                        "--stages", stages, "--out", artifact], check=True, stdout=log, stderr=subprocess.STDOUT)
    with (folder / "audit.log").open("wb") as log:
        subprocess.run([sys.executable, "-B", ROOT / "Tools/CheckTerrain.py", artifact, "--ini-dir", args.ini.parent,
                        "--tile-dir", args.tiles, "--report", report, "--contour-fit"],
                       check=True, stdout=log, stderr=subprocess.STDOUT)
    require(json.loads(report.read_bytes())["hard_errors"] == 0, f"{name}: see {report}")
    verify_finishing(stages, args.ini, args.tiles, artifact)
    verify_continuity(stages, artifact, frames)
    verify_relations(stages, artifact, args.ini, args.tiles)
    same = hashlib.sha256(artifact.read_bytes()).hexdigest() == record["yrm-sha256"]
    require(same or not args.strict_hash, f"{name}: YRM differs from the reference build")
    print(f"PASS {name} hard=0 original-bytes={same}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for option in ("cli", "ini", "tiles", "out"):
        parser.add_argument("--" + option, type=Path, required=True)
    parser.add_argument("--case", nargs="+", required=True, metavar="NAME")
    parser.add_argument("--strict-hash", action="store_true", help="also require the original release's YRM bytes")
    args = parser.parse_args()
    with CASES.open(encoding="utf-8-sig") as src:
        records = {r["case"]: r for r in csv.DictReader(src, delimiter="\t")}
    missing = set(args.case).difference(records)
    if missing:
        parser.error(f"unknown cases {sorted(missing)}, see {CASES}")
    frames = native_water_frames(args.ini, args.tiles)[-1](with_paths=True)
    for name in dict.fromkeys(args.case):
        replay(args, records[name], frames)


if __name__ == "__main__":
    main()
