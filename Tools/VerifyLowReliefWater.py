"""Verify the complete temperate delivery before replacing the local DLL."""
from pathlib import Path
import argparse
import datetime
import hashlib
import json
import re
import subprocess
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[2]
QA=ROOT/"MapGenerator/Release/LowReliefLegacyWaterQA"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def text(path):
    data=path.read_bytes()
    return data.decode("utf-16" if data.startswith(b"\xff\xfe") else "utf-8-sig",errors="replace")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preflight",action="store_true")
    args=parser.parse_args()
    sources=[p for p in (ROOT/"MapGenerator/MapGenerator").iterdir() if p.suffix in (".cpp",".h",".vcxproj")]
    sources.append(ROOT/"MapGenerator/Tests/TerrainTests.cpp")
    current={p.name:digest(p).upper() for p in sources}
    compiled=dict(line.split(":",1) for line in (ROOT/"MapGenerator/Release/TerrainQuality/sources.sha256").read_text().splitlines())
    assert current==compiled,"Regression driver must match every current source"
    for name in ("MapGenConnectionAudit.cpp","MapGenConnectionAudit.h","MapGenConnections.h"):
        assert digest(ROOT/"MapGenerator/MapGenerator"/name)==digest(QA/"InheritedSource"/name),"Connection rules and hard checks must remain unchanged"
    groups=[]
    for shard in range(4):
        log=text(QA/f"Full-{shard}.log")
        assert int(text(QA/f"Full-{shard}.exit"))==0
        assert "FAIL:" not in log and "Terrain tests: 0 failure(s)" in log
        cases=re.findall(r"CASE END (\w+)",log)
        assert len(cases)==log.count("CASE START")
        groups.extend(cases)
    assert len(groups)==len(set(groups))==100
    assert {"NaturalReliefControls","LegacyWaterControls","BridgeTravelBenefit","NaturalWaterfallReference"}<=set(groups)
    all_logs="\n".join(text(QA/f"Full-{i}.log") for i in range(4))
    assert "FROZEN-RAMP recovery=0 hard=2 ramps=24/24" in all_logs
    assert "FROZEN-RAMP recovery=1 hard=0 ramps=24/23" in all_logs
    for gate in ("Explore-10","Build","UnitTests","Baseline-build","Legacy-water","Review","Checker-build","Standalone-checks","Performance"):
        assert int(text(QA/f"{gate}.exit"))==0,gate
    assert not re.search(r"\berror (?:C|LNK|MSB)\d+",text(QA/"Build.log"),re.I)
    exploration=text(QA/"Explore-10.log")
    assert "Terrain tests: 0 failure(s)" in exploration and "FAIL:" not in exploration
    rows=re.findall(r"QA-SEED index=(\d+) seed=(\d+) size=(\d+)x(\d+) ms=(\d+) hard=(\d+) overlap=(\d+) filler=(\d+) objects-in-water=(\d+)",exploration)
    assert len(rows)==4 and {int(r[0]) for r in rows}==set(range(40,44))
    assert all(not any(map(int,r[5:])) for r in rows)
    for directory in ("Maps","Exploration"):
        review=json.loads((QA/directory/"review-summary.json").read_text())
        assert review["maps"]==4 and review["hard_errors"]==0
    reports=list((QA/"Maps").glob("*-standalone.json"))
    assert len(reports)==4 and all(json.loads(p.read_text())["hard_errors"]==0 for p in reports)
    relief=[]
    for seed in (5,42,7319):
        metrics={d:json.loads((QA/"After"/f"{seed}-d{d}.json").read_text()) for d in (0,10,25,50,75,100)}
        assert metrics[0]["lowest"]==metrics[0]["highest"]==4 and metrics[0]["slopes"]==0
        high=metrics[100]
        assert high["lowest"]<=2 and 6<=high["highest"]<=8
        assert 0<high["high_relief"]<high["cells"]*.10
        assert min(high["raised"],high["lowered"])>high["cells"]*.15
        assert high["normalized_rate"]>metrics[25]["normalized_rate"]*1.6
        assert high["slopes"]>metrics[50]["slopes"]
        assert all(m["hard_errors"]==0 for m in metrics.values())
        relief.append({"seed":seed,"settings":metrics})
    water={}
    for side in ("before","after"):
        metrics=[json.loads(p.read_text()) for p in (QA/f"Water-{side}").glob("*.json") if not p.stem.endswith("-audit")]
        assert len(metrics)==30 and all(m["hard_errors"]==0 for m in metrics)
        water[side]=metrics
    assert sum(r["lakes"] for r in water["after"])<sum(r["lakes"] for r in water["before"])
    before_rivers=sum(r["rivers"] for r in water["before"])
    after_rivers=sum(r["rivers"] for r in water["after"])
    assert after_rivers>=before_rivers
    assert sum(r["wet"] for r in water["after"] if r["density"]==100)<sum(r["wet"] for r in water["before"] if r["density"]==100)
    for record in json.loads((QA/"Review/comparison-sources.json").read_text()):
        assert digest(ROOT/record["path"])==record["sha256"]
    for path,expected in json.loads((QA/"fixture-hashes-before.json").read_text()).items():
        assert digest(ROOT/path)==expected,"An original frozen fixture changed"
    performance=json.loads((QA/"performance.json").read_text())
    assert performance["passed"]
    assert performance["measurements"]["after"]["exe_sha256"]==digest(ROOT/"MapGenerator/Release/TerrainQuality/TerrainQuality.exe")
    for path,expected in performance["fixture_hashes"].items():
        assert digest(ROOT/path)==expected
    host_data=(ROOT/"Supplementary/UnitTest.xml").read_bytes()
    try:host=ET.fromstring(host_data.decode("utf-8"))
    except UnicodeDecodeError:host=ET.fromstring(host_data.decode("gb18030"))
    assert int(host.attrib["tests"])==31 and int(host.attrib["failures"])==int(host.attrib["errors"])==0
    ET.ElementTree(host).write(QA/"host-unit-tests.xml",encoding="utf-8",xml_declaration=True)
    submodule=subprocess.run(["git","-C",str(ROOT/"FA2pp"),"status","--porcelain"],capture_output=True,check=True)
    assert not submodule.stdout.strip()
    installation=None
    if not args.preflight:
        installation=json.loads((QA/"installation.json").read_text(encoding="utf-8-sig"))
        assert len(installation["files"])==4
        for item in installation["files"]:
            assert digest(ROOT/"Release"/item["file"]).upper()==item["after"]
            assert digest(Path(installation["backup"])/item["file"]).upper()==item["before"]
            assert digest(ROOT/"Release"/item["file"])==digest(ROOT/"Release/RMGLowReliefWaterVerified"/item["file"])
    result={"date":datetime.datetime.now(datetime.timezone(datetime.timedelta(hours=8))).isoformat(),
            "status":"passed","terrain_groups":groups,"exploration":rows,"host_tests":31,
            "ordinary_relief":relief,"legacy_water":water,"performance":performance,
            "installation":installation,"FA2pp_clean":True,"generator_source_sha256":current,
            "frozen_ramp_input_sha256":digest(ROOT/"MapGenerator/Tests/Fixtures/ReportedCliffs/794160468-ramp-field.bin"),
            "framework":{"overlay":"temperatmd.ini + fa2extra_temperatmd.ini / NewMarbleMadness","missing_assets":0}}
    (QA/("preflight-validation.json" if args.preflight else "delivery-validation.json")).write_text(json.dumps(result,indent=2)+"\n",encoding="utf-8")
    print(json.dumps({"terrain_groups":len(groups),"exploration_maps":len(rows),"host_tests":31,
                      "river_paths_before_after":[before_rivers,after_rivers],"performance_ratios":performance["ratios"],
                      "installed":installation is not None},indent=2))


if __name__=="__main__":
    main()
