"""Measure fixed editor inputs in one process on one CPU, without QA proof overhead."""
from pathlib import Path
import argparse
import ctypes
import hashlib
import json
import os
import platform
import re
import statistics
import subprocess
import time

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "MapGenerator/Release/CoastalPerformance"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", type=Path, default=ROOT / "MapGenerator/Release/TerrainQuality/TerrainQuality.exe")
    parser.add_argument("--label", required=True)
    parser.add_argument("--scenario", action="append", help="UI seed:road density; water/cliffs 100, connectivity 64, slopes 83")
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--affinity", type=lambda v: int(v, 0), default=1, help="Windows processor affinity mask")
    parser.add_argument("--road-replay", action="store_true", help="time density 0/70 on the immutable road fixture")
    args = parser.parse_args()
    if args.repeats < 1 or args.affinity < 1:
        parser.error("repeats and affinity must be positive")
    running = subprocess.run(["powershell", "-NoProfile", "-Command",
        "Get-Process TerrainQuality,Profile -ErrorAction SilentlyContinue | Select-Object -ExpandProperty Id"], capture_output=True)
    if running.stdout.strip():
        raise RuntimeError("Finish other terrain drivers before measuring performance")
    ini = next(p for p in (ROOT / "MapGenerator").iterdir() if (p / "temperatmd.ini").exists())
    driver = args.exe.resolve()
    output = OUT / args.label
    output.mkdir(parents=True, exist_ok=True)
    env = {k: v for k, v in os.environ.items() if not k.startswith("RMG_")}
    env["RMG_TEST_CASE"] = "RoadGenerationBenchmark" if args.road_replay else "coastal-performance"
    env["RMG_BENCH_REPEATS"] = str(args.repeats)
    report = {"method": "sequential processes; repeated maps within each process; validation and serialization outside generation timer",
              "host": platform.platform(), "processor": platform.processor(), "affinity_mask": args.affinity,
              "exe_sha256": hashlib.sha256(driver.read_bytes()).hexdigest(), "scenarios": []}
    scenarios = ["road-replay"] if args.road_replay else args.scenario or ["52791:0", "220227671:100"]
    for scenario in scenarios:
        if not args.road_replay:
            seed, roads = map(int, scenario.split(":"))
            if not 0 <= roads <= 100:
                raise ValueError("road density must be between 0 and 100")
            env["RMG_BENCH_SEED"], env["RMG_BENCH_ROADS"] = str(seed), str(roads)
        logs, walls = [], []
        for repeat in range(args.repeats if args.road_replay else 1):
            log = output / f"{scenario.replace(':', '-')}-{repeat}.log"
            started = time.perf_counter()
            with log.open("wb") as stream:
                process = subprocess.Popen([str(driver), str(ini) + "/", str(ROOT / "Release/Resources/HighPriority")],
                                           cwd=ROOT, env=env, stdout=stream, stderr=subprocess.STDOUT)
                if not ctypes.windll.kernel32.SetProcessAffinityMask(ctypes.c_void_p(int(process._handle)), ctypes.c_size_t(args.affinity)):
                    process.terminate()
                    process.wait()
                    raise ctypes.WinError()
                code = process.wait()
            walls.append(round(time.perf_counter() - started, 4))
            logs.append(log.read_text(encoding="utf-8", errors="replace"))
            if code:
                raise RuntimeError(f"Benchmark failed ({code}): {log}")
        text = "\n".join(logs)
        stages = {}
        pattern = r"ROAD-BENCH density=(\d+) ms=(\d+)" if args.road_replay else r"COAST-PERF .*?stage=([^ ]+) ms=(\d+)"
        for stage, ms in re.findall(pattern, text):
            stages.setdefault(stage, []).append(int(ms))
        for stage, values in stages.items():
            if len(values) != args.repeats:
                raise RuntimeError(f"Incomplete timing set for {scenario}/{stage}")
        summary = {"scenario": scenario, "process_wall_seconds": walls,
                   "stages": {k: {"samples_ms": v, "median_ms": statistics.median(v), "worst_ms": max(v)} for k, v in stages.items()}}
        if args.road_replay:
            fingerprints = {}
            for density, fingerprint, hard in re.findall(r"ROAD-BENCH density=(\d+).*?hash=(\d+) hard=(\d+)", text):
                if int(hard) or density in fingerprints and fingerprints[density] != fingerprint:
                    raise RuntimeError("Road replay validation or deterministic replay failed")
                fingerprints[density] = fingerprint
            if set(fingerprints) != {"0", "70"}:
                raise RuntimeError("Incomplete road replay results")
            summary["fingerprints"] = fingerprints
        else:
            totals = re.findall(r"COAST-TOTAL .*?ms=(\d+) hash=(\d+) hard=(\d+)", text)
            if len(totals) != args.repeats or any(int(hard) for _, _, hard in totals) or len({h for _, h, _ in totals}) != 1:
                raise RuntimeError("Complete-map validation or deterministic replay failed")
            values = [int(ms) for ms, _, _ in totals]
            state = OUT / f"{seed}-roads-{roads}.state"
            saved = output / state.name
            saved.write_bytes(state.read_bytes())
            summary.update(seed=seed, roads=roads, width=80, height=80 if seed == 216004203 else 120,
                           water=100, cliffs=100, connectivity=64, slopes=83, vegetation=37, ore=0, technology=False,
                           total={"samples_ms": values, "median_ms": statistics.median(values), "worst_ms": max(values)},
                           state_sha256=hashlib.sha256(saved.read_bytes()).hexdigest())
        report["scenarios"].append(summary)
        (output / "performance.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print(json.dumps(summary, indent=2), flush=True)


if __name__ == "__main__":
    main()
