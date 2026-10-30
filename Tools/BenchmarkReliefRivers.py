"""Compare preserved and current relief on identical immutable inputs."""
from pathlib import Path
import hashlib
import argparse
import json
import os
import re
import statistics
import subprocess

ROOT = Path(__file__).resolve().parents[2]
QA = ROOT / "MapGenerator/Release/ReliefRiverQA"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    global QA
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory',type=Path,default=QA)
    args=parser.parse_args()
    QA=args.directory.resolve()
    relative=str(QA.relative_to(ROOT)).replace('\\','/')
    # Stage timings must not contend with another generator or build process.
    processes = subprocess.run(
        ["powershell", "-NoProfile", "-Command",
         "Get-Process TerrainQuality,Legacy,cl,link,MapGenerator -ErrorAction SilentlyContinue | Select-Object -ExpandProperty ProcessName"],
        capture_output=True, check=False,
    )
    if processes.stdout.strip():
        raise RuntimeError("Finish other terrain tests and builds before benchmarking")
    ini = next(p for p in (ROOT / "MapGenerator").iterdir() if (p / "temperatmd.ini").exists())
    fixtures = list((ROOT / "MapGenerator/Tests/Fixtures/OrganicHills").glob("*.bin"))
    fixtures += list((ROOT / "MapGenerator/Tests/Fixtures").glob("*-frozen-terrain.txt"))
    hashes = {str(p.relative_to(ROOT)): digest(p) for p in fixtures}
    records = {}
    for side, exe in (("before", QA / "Legacy.exe"),
                      ("after", ROOT / "MapGenerator/Release/TerrainQuality/TerrainQuality.exe")):
        env = {k: v for k, v in os.environ.items() if not k.startswith("RMG_")}
        command = [str(exe), str(ini) + "/", str(ROOT / "Release/Resources/HighPriority")]

        def run(name):
            result = subprocess.run(command, cwd=ROOT, env=env, capture_output=True, timeout=1200)
            (QA / f"Performance-{side}-{name}.log").write_bytes(result.stdout + result.stderr)
            if result.returncode:
                raise RuntimeError(f"{side} {name} failed: {result.returncode}")
            return result.stdout.decode("utf-8", errors="replace")

        env.update(RMG_TEST_CASE="organic-hills", RMG_SLOPE_DENSITY="50",
                   RMG_HILLS_OUTPUT=f"{relative}/Benchmark-{side}/Hills")
        if side == "before":
            env["RMG_HILLS_BASELINE"] = "1"
        run("hills")
        suffix = "before" if side == "before" else "after"
        metrics = list((QA / f"Benchmark-{side}/Hills").glob(f"*-{suffix}-metrics.json"))
        hills = {p.name.removesuffix(f"-{suffix}-metrics.json"): json.loads(p.read_text())["median_ms"]
                 for p in metrics}
        if len(hills) != 7:
            raise RuntimeError("Incomplete frozen hill measurement set")
        env.pop("RMG_SLOPE_DENSITY")
        env.pop("RMG_HILLS_OUTPUT")
        env.pop("RMG_HILLS_BASELINE", None)
        env.update(RMG_TEST_CASE="frozen-runs",
                   RMG_CONTOUR_OUTPUT=f"{relative}/Benchmark-{side}/Contours")
        contours = {}
        for repeat in range(3):
            output = run(f"contours-{repeat}")
            for seed, ms in re.findall(r"CONTOUR-PERF seed=(\d+) ms=(\d+)", output):
                contours.setdefault(seed, []).append(int(ms))
        if len(contours) != 3 or any(len(v) != 3 for v in contours.values()):
            raise RuntimeError("Incomplete frozen contour measurement set")
        records[side] = {"hills_ms": hills,
                         "contours_ms": {k: statistics.median(v) for k, v in contours.items()},
                         "exe_sha256": digest(exe)}
        print(f"{side}: hills={sum(hills.values())} ms; contours={records[side]['contours_ms']}", flush=True)

    env = {k: v for k, v in os.environ.items() if not k.startswith("RMG_")}
    env.update(RMG_TEST_CASE="organic-hills", RMG_SLOPE_DENSITY="100",
               RMG_HILLS_OUTPUT=f"{relative}/Benchmark-maximum/Hills")
    maximum = subprocess.run(command, cwd=ROOT, env=env, capture_output=True, timeout=1200)
    (QA / "Performance-maximum-hills.log").write_bytes(maximum.stdout + maximum.stderr)
    if maximum.returncode:
        raise RuntimeError("Maximum-density frozen hill measurement failed")
    maximum_metrics = [json.loads(p.read_text()) for p in
                       (QA / "Benchmark-maximum/Hills").glob("*-after-metrics.json")]
    if len(maximum_metrics) != 7 or any(row["hard_errors"] for row in maximum_metrics):
        raise RuntimeError("Maximum-density measurement set is incomplete or invalid")
    for path, expected in hashes.items():
        if digest(ROOT / path) != expected:
            raise RuntimeError(f"Immutable benchmark input changed: {path}")
    ratios = {stage: sum(records["after"][stage].values()) / sum(records["before"][stage].values())
              for stage in ("hills_ms", "contours_ms")}
    result = {
        "method": "Identical immutable inputs; one process at a time; stage median of three; proof and IO excluded.",
        "passed": all(v <= 1.2 for v in ratios.values()), "ratios": ratios,
        "measurements": records, "fixture_hashes": hashes,
        "maximum_density": {"density": 100, "inputs": 7, "repeats_per_input": 3,
                            "stage_median_sum_ms": sum(row["median_ms"] for row in maximum_metrics),
                            "hard_errors": 0},
    }
    (QA / "performance.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"passed": result["passed"], "ratios": ratios,
                      "maximum_density": result["maximum_density"]}), flush=True)
    return not result["passed"]


if __name__ == "__main__":
    raise SystemExit(main())
