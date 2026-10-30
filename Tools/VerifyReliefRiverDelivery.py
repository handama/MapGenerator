"""Collect current relief, contour and river verification evidence."""
from pathlib import Path
import argparse
import datetime
import hashlib
import json
import re
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
QA = ROOT / "MapGenerator/Release/ReliefRiverQA"


def text(path):
    data = path.read_bytes()
    return data.decode("utf-16" if data.startswith(b"\xff\xfe") else "utf-8-sig", errors="replace")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preflight", action="store_true", help="verify every gate before installing binaries")
    args = parser.parse_args()
    inputs = [p for p in (ROOT / "MapGenerator/MapGenerator").iterdir()
              if p.is_file() and p.suffix in (".cpp", ".h", ".vcxproj")]
    inputs.append(ROOT / "MapGenerator/Tests/TerrainTests.cpp")
    current_sources = {p.name: digest(p).upper() for p in inputs}
    compiled_sources = dict(line.split(":", 1) for line in
                            (ROOT / "MapGenerator/Release/TerrainQuality/sources.sha256").read_text().splitlines())
    assert current_sources == compiled_sources, "The tested driver must match all current generator sources"
    shards, groups = [], []
    for shard in range(4):
        log = QA / f"Full-{shard}.log"
        output = text(log)
        cases = re.findall(r"CASE END (\w+)", output)
        assert int(text(QA / f"Full-{shard}.exit")) == 0
        assert len(cases) == output.count("CASE START")
        assert "FAIL:" not in output and "Terrain tests: 0 failure(s)" in output
        groups.extend(cases)
        shards.append({"shard": shard, "groups": cases, "log": str(log.relative_to(ROOT)),
                       "sha256": digest(log)})
    assert len(groups) == len(set(groups)) == 100
    assert {"NaturalReliefControls", "RiverNetworkControls", "CliffContourSilhouettes"} <= set(groups)

    exploration_log = text(QA / "Explore-9.log")
    assert int(text(QA / "Explore-9.exit")) == 0
    assert "Exploration batch 9" in exploration_log and "FAIL:" not in exploration_log
    exploration = []
    for index, seed, width, height, ms, hard, overlap, filler, objects in re.findall(
            r"QA-SEED index=(\d+) seed=(\d+) size=(\d+)x(\d+) ms=(\d+) hard=(\d+) overlap=(\d+) filler=(\d+) objects-in-water=(\d+)", exploration_log):
        assert int(hard) == int(overlap) == int(filler) == int(objects) == 0
        assert 36 <= int(index) <= 39
        exploration.append({"seed": int(seed), "width": int(width), "height": int(height), "ms": int(ms)})
    assert len(exploration) == 4
    reviews = {}
    for directory in ("Maps", "Exploration"):
        review = json.loads((QA / directory / "review-summary.json").read_text(encoding="utf-8"))
        assert review["maps"] == 4 and review["hard_errors"] == 0
        reviews[directory] = review
    standalone = list((QA / "Maps").glob("*-standalone.json"))
    assert len(standalone) == 4
    assert all(json.loads(p.read_text())["hard_errors"] == 0 for p in standalone)

    relief = []
    for path in sorted((QA / "After").glob("*.json")):
        row = json.loads(path.read_text())
        assert row["hard_errors"] == 0
        if row["density"] in (10, 25):
            assert 2 <= row["highest"] - row["lowest"] <= 3
        if row["density"] == 100:
            assert 4 <= row["highest"] - row["lowest"] <= 6
            assert row["raised"] > row["cells"] * .45
        relief.append({"sample": path.stem, **row})
    assert len(relief) == 18
    for seed in (5, 42, 7319):
        rows = [row for row in relief if row["sample"].startswith(f"{seed}-")]
        rows.sort(key=lambda row: row["density"])
        assert all(a["gradient"] < b["gradient"] for a, b in zip(rows, rows[1:]))
        assert rows[-1]["normalized_rate"] > rows[2]["normalized_rate"] * 1.5

    river_log = "\n".join(text(QA / f"Full-{shard}.log") for shard in range(4))
    rivers = []
    for seed, density, paths, lakes, wet, components, largest, u, v, hard in re.findall(
            r"RIVER-NETWORK seed=(\d+) density=(\d+) paths=(\d+) lakes=(\d+) wet=(\d+) components=(\d+) largest=(\d+) span=([0-9.]+)/([0-9.]+) hard=(\d+)", river_log):
        assert int(hard) == 0 and int(paths) > 0
        if int(density) > 80:
            assert int(largest) >= int(wet) * .93 and float(u) >= 85 and float(v) >= 130 and int(lakes) == 0
        rivers.append({"seed": int(seed), "density": int(density), "paths": int(paths), "lakes": int(lakes),
                       "wet": int(wet), "components": int(components), "largest": int(largest)})
    assert len(rivers) == 30
    low = [row for row in rivers if row["density"] < 50]
    assert sum(row["lakes"] > 0 for row in low) <= len(low) // 3

    for panel in json.loads((QA / "Review/comparison-sources.json").read_text()):
        assert digest(ROOT / panel["path"]) == panel["sha256"]
    performance = json.loads((QA / "performance.json").read_text())
    assert performance["passed"]
    for path, expected in performance["fixture_hashes"].items():
        assert digest(ROOT / path) == expected
    for gate in ("Final-review", "Final-baseline-build", "Performance", "Checker-build", "Standalone-checks"):
        assert int(text(QA / f"{gate}.exit")) == 0
    for gate in ("Build", "UnitTests"):
        assert int(text(ROOT / f"Release/RMGReliefRiver{gate}.exit")) == 0
    assert not re.search(r"\berror (?:C|LNK|MSB)\d+", text(ROOT / "Release/RMGReliefRiverBuild.log"), re.I)
    host_path = ROOT / "Supplementary/UnitTest.xml"
    try:
        host = ET.fromstring(host_path.read_bytes().decode("utf-8"))
    except UnicodeDecodeError:
        host = ET.fromstring(host_path.read_bytes().decode("gb18030"))
    assert int(host.attrib["tests"]) == 31
    assert int(host.attrib["failures"]) == int(host.attrib["errors"]) == 0
    ET.ElementTree(host).write(QA / "host-unit-tests.xml", encoding="utf-8", xml_declaration=True)
    status = subprocess.run(["git", "-C", str(ROOT / "FA2pp"), "status", "--porcelain"], capture_output=True, check=True)
    assert not status.stdout.strip()

    installation = None
    if not args.preflight:
        installation = json.loads((QA / "installation.json").read_text(encoding="utf-8"))
        assert len(installation["files"]) == 4
        for item in installation["files"]:
            assert digest(ROOT / "Release" / item["file"]).upper() == item["after"]
            assert digest(Path(installation["backup"]) / item["file"]).upper() == item["before"]
            assert digest(ROOT / "Release" / item["file"]) == digest(ROOT / "Release/RMGReliefRiverVerified" / item["file"])
    originals = QA / "BeforeSource"
    changed_sources = {}
    for old in originals.rglob("*"):
        if not old.is_file() or old.suffix not in (".cpp", ".h", ".rc", ".ini"):
            continue
        current = ROOT / old.relative_to(originals)
        if current.exists() and digest(current) != digest(old):
            changed_sources[str(current.relative_to(ROOT))] = digest(current)
    result = {
        "date": datetime.datetime.now(datetime.timezone(datetime.timedelta(hours=8))).isoformat(),
        "status": "passed", "theater": "TEMPERATE", "terrain_regressions": {"groups": 100, "shards": shards},
        "host": {"configuration": "Release x86", "build_errors": 0, "tests": 31, "failures": 0},
        "exploration": {"batch": 9, "maps": exploration}, "reviews": reviews,
        "ordinary_relief": {"primary_control": "actual height change frequency", "measurements": relief},
        "rivers": {"measurements": rivers, "low_water_maps": len(low),
                   "low_water_maps_with_lakes": sum(row["lakes"] > 0 for row in low)},
        "performance": performance, "installation": installation, "FA2pp_clean": True,
        "tested_generator_sources_sha256": current_sources,
        "changed_source_sha256": changed_sources,
        "framework": {"overlay": "temperatmd.ini + fa2extra_temperatmd.ini / NewMarbleMadness", "missing_assets": 0,
                      "manifest": "Review/comparison-sources.json"},
    }
    destination = QA / ("preflight-validation.json" if args.preflight else "delivery-validation.json")
    destination.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"terrain_groups": 100, "host_tests": 31, "new_exploration_maps": 4,
                      "stage_time_ratios": performance["ratios"], "installation": installation}, ensure_ascii=True, indent=2))


if __name__ == "__main__":
    main()
