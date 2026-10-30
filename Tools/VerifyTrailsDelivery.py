"""Validate the final source, regression, rendering and installation evidence."""
from pathlib import Path
import argparse
import datetime
import hashlib
import json
import re
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
QA = ROOT / "MapGenerator/Release/TrailsContourOreQA"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def text(path):
    raw = path.read_bytes()
    for encoding in ("utf-8-sig", "utf-16", "gb18030"):
        try:
            return raw.decode(encoding)
        except UnicodeDecodeError:
            pass
    raise ValueError(f"Cannot decode {path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preflight", action="store_true")
    args = parser.parse_args()
    sources = json.loads((QA/"sources.sha256.json").read_text())
    assert all(digest(ROOT/path) == expected for path, expected in sources.items()), "Sources changed after validation started"
    fixtures = json.loads((QA/"fixtures-before.json").read_text())
    assert all(digest(ROOT/path) == expected for path, expected in fixtures.items()), "An existing frozen input changed"
    expected = re.findall(r'run\(&TerrainTests::\w+,"([^"]+)"\)', text(ROOT/"MapGenerator/Tests/TerrainTests.cpp"))
    started, ended = [], []
    logs = ""
    for shard in range(4):
        assert int(text(QA/f"Full-{shard}.exit")) == 0
        log = text(QA/f"Full-{shard}.log")
        assert "Terrain tests: 0 failure(s)" in log and "FAIL:" not in log
        started += re.findall(r"CASE START (\w+) shard=", log)
        ended += re.findall(r"CASE END (\w+) ms=", log)
        logs += log
    assert len(expected) == len(started) == len(ended) == 107
    assert sorted(expected) == sorted(started) == sorted(ended)
    for name in ("Focused", "Integrated", "WideCounterexamples", "RegionPipeline", "Build", "UnitTests", "PythonTests", "CheckerBuild", "Standalone", "ReplayPlanes", "Review", "Explore", "Performance"):
        assert int(text(QA/f"{name}.exit")) == 0, name
    assert not re.search(r"\berror (?:C|LNK|MSB)\d+", text(QA/"Build.log"), re.I)
    focused = text(QA/"Focused.log")
    assert "Terrain tests: 0 failure(s)" in focused and "FAIL:" not in focused
    assert len(re.findall(r"ROAD-SLOPE type=[0-4] .*hard=0", focused)) == 5
    assert len(re.findall(r"LAKE-SHAPE seed=\d+ original=1 varied=1", focused)) == 3
    assert "ORE-INTERIOR density=0 pillars=0" in focused
    assert "repaired=0 changed=2" in text(QA/"WideCounterexamples.log")
    assert re.search(r"SHORE-STYLE .*lateral=[1-9]\d* reverse=[1-9]\d*", focused)
    shore_metrics=json.loads((QA/"lake-shore-metrics.json").read_text())
    assert len(shore_metrics)==3
    assert all(r["after"]["offset_pieces"]>=r["before"]["offset_pieces"]*1.5 and
               r["after"]["longest_same_direction"]<=r["before"]["longest_same_direction"]*.6 for r in shore_metrics)
    maps = re.findall(r"DIRT-ROAD-MAP seed=(\d+) roads=(\d+) road-slopes=(\d+) pillars=(\d+) lat-ms=(\d+) hard=(\d+)", logs)
    assert len(maps) == 4 and all(int(row[1]) > 0 and int(row[5]) == 0 for row in maps)
    assert sum(int(row[2])>0 for row in maps)>=2
    exploration = text(QA/"Explore.log")
    assert "Terrain tests: 0 failure(s)" in exploration and "FAIL:" not in exploration
    rows = re.findall(r"QA-SEED index=(\d+) seed=(\d+) size=(\d+)x(\d+) ms=(\d+) hard=(\d+) overlap=(\d+) filler=(\d+) objects-in-water=(\d+)", exploration)
    assert len(rows) == 4 and all(all(int(v) == 0 for v in row[5:]) for row in rows)
    review = json.loads((QA/"Review/sources.json").read_text())
    assert review["missing_assets"] == []
    assert len(review["sources"]) >= 24
    assert all(digest(ROOT/r["path"]) == r["sha256"] for r in review["sources"])
    for file in (QA/"Standalone").glob("*.json"):
        assert json.loads(file.read_text())["hard_errors"] == 0, file.name
    assert all(digest(ROOT/p)==h for p,h in json.loads((QA/"standalone-inputs.json").read_text()).items())
    host = ET.fromstring(text(QA/"host-unit-tests.xml"))
    assert int(host.attrib["tests"]) == 31 and int(host.attrib["failures"]) == int(host.attrib["errors"]) == 0
    assert not subprocess.run(["git", "-C", str(ROOT/"FA2pp"), "status", "--porcelain"], capture_output=True, check=True).stdout.strip()
    performance = json.loads((QA/"performance.json").read_text())
    assert performance["exe_sha256"] == digest(ROOT/"MapGenerator/Release/TerrainQuality/TerrainQuality.exe")
    assert performance["contour_ratio"]<=1.2
    stage = ROOT/"Release/RMGTrailsContourOreVerified"
    files = {name:digest(stage/name).upper() for name in ("FA2sp.dll", "FA2sp.pdb", "FA2sp.UnitTest.dll", "FA2sp.UnitTest.pdb")}
    installation = None
    if not args.preflight:
        installation = json.loads((QA/"installation.json").read_text(encoding="utf-8-sig"))
        for item in installation["files"]:
            assert digest(ROOT/"Release"/item["file"]).upper() == files[item["file"]] == item["after"]
            assert digest(Path(installation["backup"])/item["file"]).upper() == item["before"]
    result = {"date": datetime.datetime.now(datetime.timezone(datetime.timedelta(hours=8))).isoformat(),
              "status":"passed", "terrain_groups":expected, "host_tests":31, "python_tests":4,
              "exploration":rows, "road_maps":maps, "source_hashes":sources,
              "framework_missing_assets":0, "performance":performance,
              "lake_shore_metrics":shore_metrics,
              "new_frozen_inputs":{str(p.relative_to(ROOT)):digest(p) for p in (ROOT/"MapGenerator/Tests/Fixtures/WideContours").glob("*.state")},
              "verified_files":files, "installation":installation}
    (QA/("preflight-validation.json" if args.preflight else "delivery-validation.json")).write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps({"terrain_groups":len(expected),"exploration_maps":len(rows),"host_tests":31,
                      "road_maps":len(maps),"installed":installation is not None},indent=2))


if __name__ == "__main__":
    main()
