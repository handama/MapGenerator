"""Isolated median-of-three comparison against the preserved implementations."""
from pathlib import Path
import hashlib
import json
import os
import re
import shutil
import statistics
import subprocess

ROOT = Path(__file__).resolve().parents[2]
QA = ROOT / "MapGenerator/Release/SlopeContourQA"


def main():
    ini = next(p for p in (ROOT / "MapGenerator").iterdir() if (p / "temperatmd.ini").exists())
    fixtures = list((ROOT / "MapGenerator/Tests/Fixtures/OrganicHills").glob("*.bin"))
    fixtures += list((ROOT / "MapGenerator/Tests/Fixtures").glob("*-frozen-terrain.txt"))
    hashes = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in fixtures}
    records = {}
    for side, exe in (("before", QA / "Legacy.exe"), ("after", ROOT / "MapGenerator/Release/TerrainQuality/TerrainQuality.exe")):
        env = {k: v for k, v in os.environ.items() if not k.startswith("RMG_")}
        env.update(RMG_TEST_CASE="organic-hills", RMG_SLOPE_DENSITY="50")
        command = [str(exe), str(ini) + "/", str(ROOT / "Release/Resources/HighPriority")]
        run = subprocess.run(command, cwd=ROOT, env=env, capture_output=True)
        (QA / f"Performance-{side}-hills.log").write_bytes(run.stdout + run.stderr)
        if run.returncode:
            raise RuntimeError(f"{side} frozen hill benchmark failed: {run.returncode}")
        hills = {}
        destination = QA / f"Benchmark-{side}" / "Hills"
        destination.mkdir(parents=True, exist_ok=True)
        for path in (QA / "Density-50").glob("*"):
            if path.is_file():
                shutil.copy2(path, destination / path.name)
            if path.name.endswith("-metrics.json"):
                data = json.loads(path.read_text())
                hills[path.name.removesuffix("-after-metrics.json")] = data["median_ms"]
        contours = {}
        env.pop("RMG_SLOPE_DENSITY")
        env.update(RMG_TEST_CASE="frozen-runs", RMG_CONTOUR_OUTPUT=f"MapGenerator/Release/SlopeContourQA/Benchmark-{side}/Contours")
        for repeat in range(3):
            run = subprocess.run(command, cwd=ROOT, env=env, capture_output=True)
            (QA / f"Performance-{side}-contours-{repeat}.log").write_bytes(run.stdout + run.stderr)
            if run.returncode:
                raise RuntimeError(f"{side} frozen contour benchmark failed: {run.returncode}")
            text = run.stdout.decode("utf-8", errors="replace")
            for seed, ms in re.findall(r"CONTOUR-PERF seed=(\d+) ms=(\d+)", text):
                contours.setdefault(seed, []).append(int(ms))
        if len(hills) != 7 or len(contours) != 3 or any(len(v) != 3 for v in contours.values()):
            raise RuntimeError("Incomplete benchmark sample set")
        records[side] = {"hills_ms": hills, "contours_ms": {k: statistics.median(v) for k, v in contours.items()},
                         "exe_sha256": hashlib.sha256(exe.read_bytes()).hexdigest()}
        print(f"{side}: hills={sum(hills.values())} ms; contours={records[side]['contours_ms']}", flush=True)
    for path, digest in hashes.items():
        if hashlib.sha256(Path(path).read_bytes()).hexdigest() != digest:
            raise RuntimeError(f"Immutable benchmark input changed: {path}")
    ratios = {stage: sum(records["after"][stage].values()) / sum(records["before"][stage].values())
              for stage in ("hills_ms", "contours_ms")}
    result = {"method": "Same frozen inputs; one process at a time; stage medians of three; proof/IO excluded.",
              "passed": all(v <= 1.2 for v in ratios.values()), "ratios": ratios,
              "measurements": records, "fixture_hashes": hashes}
    (QA / "performance.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"passed": result["passed"], "ratios": ratios}), flush=True)
    return not result["passed"]


if __name__ == "__main__":
    raise SystemExit(main())
