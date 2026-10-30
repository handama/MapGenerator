"""Compare frozen contour stage medians and record the added path costs."""
from pathlib import Path
import hashlib
import json
import os
import re
import statistics
import subprocess
import time

ROOT=Path(__file__).resolve().parents[2]
QA=ROOT/"MapGenerator/Release/TrailsContourOreQA"


def main():
    running=subprocess.run(["powershell","-NoProfile","-Command",
        "Get-Process TerrainQuality,cl,link,MapGenerator -ErrorAction SilentlyContinue | Select-Object -ExpandProperty ProcessName"],capture_output=True)
    if running.stdout.strip():raise RuntimeError("Finish other generator processes before measuring stage timings")
    ini=next(p for p in (ROOT/"MapGenerator").iterdir() if (p/"temperatmd.ini").exists())
    exe=ROOT/"MapGenerator/Release/TerrainQuality/TerrainQuality.exe"
    env={k:v for k,v in os.environ.items() if not k.startswith("RMG_")}
    env["RMG_TEST_CASE"]="frozen-runs"
    records={}
    for label,driver in (("before",QA/"Baseline/TerrainQuality.exe"),("after",exe)):
        samples={}
        env["RMG_CONTOUR_OUTPUT"]=f"MapGenerator/Release/TrailsContourOreQA/Performance-{label}"
        for repeat in range(3):
            result=subprocess.run([str(driver),str(ini)+"/",str(ROOT/"Release/Resources/HighPriority")],cwd=ROOT,env=env,capture_output=True,timeout=1200)
            (QA/f"Performance-{label}-{repeat}.log").write_bytes(result.stdout+result.stderr)
            if result.returncode:raise RuntimeError(f"Frozen contour replay failed: {label}, repeat {repeat}")
            for seed,ms in re.findall(rb"CONTOUR-PERF seed=(\d+) ms=(\d+)",result.stdout):samples.setdefault(seed.decode(),[]).append(int(ms))
        if len(samples)!=3 or any(len(v)!=3 for v in samples.values()):raise RuntimeError("Incomplete contour timing set")
        records[label]={seed:{"samples_ms":v,"median_ms":statistics.median(v)} for seed,v in samples.items()}
    before=sum(v["median_ms"] for v in records["before"].values())
    after=sum(v["median_ms"] for v in records["after"].values())
    result={"method":"identical frozen inputs, one generator at a time, median of three",
            "contours":records,"contour_ratio":after/before,
            "exe_sha256":hashlib.sha256(exe.read_bytes()).hexdigest()}
    totals={}
    for label,driver in (("before",QA/"Baseline/TerrainQuality.exe"),("after",exe)):
        env["RMG_TEST_CASE"]="editor-controls"
        env["RMG_EDITOR_OUTPUT"]=f"MapGenerator/Release/TrailsContourOreQA/BenchmarkMaps-{label}"
        samples=[]
        for repeat in range(3):
            started=time.perf_counter()
            run=subprocess.run([str(driver),str(ini)+"/",str(ROOT/"Release/Resources/HighPriority")],cwd=ROOT,env=env,capture_output=True,timeout=1200)
            samples.append(round(time.perf_counter()-started,4))
            (QA/f"Performance-editor-{label}-{repeat}.log").write_bytes(run.stdout+run.stderr)
            if run.returncode:raise RuntimeError(f"Editor map timing failed: {label}, repeat {repeat}")
        totals[label]={"samples_seconds":samples,"median_seconds":statistics.median(samples)}
    result["complete_editor_maps"]=totals
    result["complete_editor_ratio"]=totals["after"]["median_seconds"]/totals["before"]["median_seconds"]
    # The ordinary relief implementation is unchanged. Additional road and
    # shore-search timings are measured on full final maps separately.
    env.pop("RMG_CONTOUR_OUTPUT")
    env.pop("RMG_EDITOR_OUTPUT")
    env["RMG_TEST_CASE"]="trail-maps"
    result["final_maps"]=[]
    for repeat in range(3):
        run=subprocess.run([str(exe),str(ini)+"/",str(ROOT/"Release/Resources/HighPriority")],cwd=ROOT,env=env,capture_output=True,timeout=1200)
        (QA/f"Performance-maps-{repeat}.log").write_bytes(run.stdout+run.stderr)
        if run.returncode:raise RuntimeError(f"Full map timing failed: repeat {repeat}")
        for seed,roads,slopes,pillars,ms,hard in re.findall(rb"DIRT-ROAD-MAP seed=(\d+) roads=(\d+) road-slopes=(\d+) pillars=(\d+) lat-ms=(\d+) hard=(\d+)",run.stdout):
            result["final_maps"].append({"repeat":repeat,"seed":int(seed),"roads":int(roads),"slope_cells":int(slopes),"pillars":int(pillars),"lat_ms":int(ms),"hard_errors":int(hard)})
    (QA/"performance.json").write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps({"contour_median_ms":[before,after],"contour_ratio":after/before,"full_map_measurements":len(result["final_maps"])},indent=2))


if __name__=="__main__":main()
