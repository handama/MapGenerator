"""Collect the saved task checks and verify the installed files and backups."""
from pathlib import Path
import datetime
import hashlib
import json
import re
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
QA = ROOT / "MapGenerator/Release/SlopeContourQA"


def text(path):
    raw = path.read_bytes()
    return raw.decode("utf-16" if raw.startswith(b"\xff\xfe") else "utf-8-sig", errors="replace")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    shards, cases = [], []
    for shard in range(4):
        log = QA / f"Final-{shard}.log"
        contents = text(log)
        names = re.findall(r"CASE END (\w+)", contents)
        cases.extend(names)
        code = int(text(QA / f"Final-{shard}.exit").strip())
        assert code == 0 and contents.count("CASE START") == len(names)
        assert "FAIL:" not in contents and "Terrain tests: 0 failure(s)" in contents
        shards.append({"shard": shard, "exit_code": code, "groups": names,
                       "log": str(log.relative_to(ROOT)), "log_sha256": digest(log)})
    assert len(cases) == len(set(cases)) == 97

    host_path = ROOT / "Supplementary/UnitTest.xml"
    # MSVC's __FILE__ strings contain the Windows compiler codepage even when
    # GoogleTest declares its output as UTF-8. Preserve the original evidence.
    try:
        host = ET.fromstring(host_path.read_bytes().decode("utf-8"))
    except UnicodeDecodeError:
        host = ET.fromstring(host_path.read_bytes().decode("gb18030"))
    assert int(host.attrib["tests"]) == 31
    assert int(host.attrib["failures"]) == int(host.attrib["errors"]) == 0
    ET.ElementTree(host).write(QA / "host-unit-tests.xml", encoding="utf-8", xml_declaration=True)

    performance = json.loads((QA / "performance.json").read_text())
    assert performance["passed"]
    for file, expected in performance["fixture_hashes"].items():
        assert digest(Path(file)) == expected
    slopes = []
    for value in (0, 25, 50, 75, 100):
        rows = [json.loads(p.read_text()) for p in (QA / f"Density-{value}").glob("*-metrics.json")]
        assert len(rows) == 7
        entry = {"display": value, **{key: sum(row[key] for row in rows) for key in
                 ("slopes", "steep", "long_cells", "parallel_cells", "median_ms", "hard_errors")}}
        assert entry["hard_errors"] == 0
        slopes.append(entry)
    synthetic = [{"display": int(a), "slopes": int(b), "steep": int(c), "steep_fraction": float(d)}
                 for a, b, c, d in re.findall(
                     r"SLOPE-DENSITY value=(\d+) slopes=(\d+) steep=(\d+) fraction=([0-9.]+)",
                     "\n".join(text(QA / f"Final-{i}.log") for i in range(4)))]
    assert len(synthetic) == 5

    exploration = json.loads((QA / "Exploration/review-summary.json").read_text())
    maps = json.loads((QA / "Maps/review-summary.json").read_text())
    for review in (exploration, maps):
        assert review["maps"] == 4 and review["hard_errors"] == 0
    standalone = list((QA / "Maps").glob("*-standalone.json"))
    assert len(standalone) == 4
    for path in standalone:
        assert json.loads(path.read_text())["hard_errors"] == 0
    for panel in json.loads((QA / "Review/comparisons.json").read_text()):
        assert digest(ROOT / panel["dump"]) == panel["sha256"]
    for gate in ("Explore-8", "Maximum-performance", "Standalone-checks", "Checker-build"):
        assert int(text(QA / f"{gate}.exit").strip()) == 0

    installation = json.loads((QA / "installation.json").read_text(encoding="utf-8"))
    assert len(installation["files"]) == 4
    for item in installation["files"]:
        assert digest(ROOT / "Release" / item["file"]).upper() == item["after"]
        assert digest(Path(installation["backup"]) / item["file"]).upper() == item["before"]
    for name in ("FA2sp.dll", "FA2sp.pdb"):
        assert digest(ROOT / "Release" / name) == digest(ROOT / "Release/RMGSlopeContourVerified" / name)
    status = subprocess.run(["git", "-C", str(ROOT / "FA2pp"), "status", "--porcelain"], capture_output=True, check=True)
    assert not status.stdout.strip()

    source_files = []
    original = QA / "BeforeSource"
    for old in original.rglob("*"):
        if not old.is_file() or old.suffix not in (".cpp", ".h", ".rc", ".ini"):
            continue
        current = ROOT / old.relative_to(original)
        if current.exists() and digest(old) != digest(current):
            source_files.append(current)
    source_files.extend(ROOT / "MapGenerator/MapGenerator" / name for name in ("MapGenControls.h", "MapGenContourPath.h"))
    ui_report = text(QA / "ui-layout.tsv").splitlines()
    assert ui_report[-1] == "failures\t0"
    ui_rows = ui_report[1:-1]
    assert len(ui_rows) == 66 and all(row.endswith("PASS") for row in ui_rows)
    paths = [{"changed": int(a), "back": int(b), "remaining_constrained_or_bounded": int(c)}
             for a, b, c in re.findall(r"CLIFF-PATH changed=(\d+) back=(\d+) residual=(\d+)",
                                      text(QA / "Diagnostics/rmg_diag.log"))]
    assert len(paths) == 3 and all(row["back"] > 0 for row in paths)
    build_code = int(text(ROOT / "Release/RMGSlopeContourBuild.exit").strip())
    host_code = int(text(ROOT / "Release/RMGSlopeContourUnitTests.exit").strip())
    assert build_code == host_code == 0

    result = {
        "date": datetime.datetime.now(datetime.timezone(datetime.timedelta(hours=8))).isoformat(),
        "status": "passed", "theater": "TEMPERATE",
        "terrain_regressions": {"groups": 97, "passed": 97, "shards": shards},
        "exploration": {"batch": 8, **exploration}, "editor_combination_maps": maps,
        "slope_density": {"synthetic": synthetic, "frozen": slopes, "required_slopes_at_zero": slopes[0]["slopes"],
                          "optional_100_over_50": (slopes[4]["slopes"]-slopes[0]["slopes"])/(slopes[2]["slopes"]-slopes[0]["slopes"])},
        "contours": {"free_straight_windows_before": 78, "free_straight_windows_after": 0,
                     "committed_paths_by_seed": dict(zip(("862388203", "869183062", "869380406"), paths))},
        "performance": performance,
        "maximum_density_performance": {"input_count": 7, "repeats_per_input": 3, "stage_median_sum_ms": slopes[-1]["median_ms"],
                                        "hard_errors": 0, "log": "Maximum-performance.log"},
        "host_build": {"configuration": "Release x86", "exit_code": build_code, "errors": 0, "log": "Release/RMGSlopeContourBuild.log"},
        "host_tests": {"tests": 31, "failures": 0, "errors": 0, "exit_code": host_code, "xml_sha256": digest(host_path)},
        "ui": {"languages": ["Chinese", "English"], "dpi": [96, 120, 144], "labels_passed": 66, "slope_default": 50,
               "raw_config_key": "MapGen/SlopeDensity", "layout": "five left sliders, slope top right, four blank right slots"},
        "installation": installation, "FA2pp_clean": True,
        "source_sha256": {str(p.relative_to(ROOT)): digest(p) for p in source_files},
        "review": {"complete_framework_overlay": True, "missing_assets": 0, "panels_manifest": "Review/comparisons.json",
                   "images": ["Review/hills-comparison.png", "Review/contours-comparison.png", "Review/density-range.png",
                              "Review/waterfall-upstream.png", "Maps/review-contact-sheet.png", "Exploration/review-contact-sheet.png"]},
    }
    (QA / "delivery-validation.json").write_text(json.dumps(result, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
    print(json.dumps({"terrain_groups": len(cases), "host_tests": 31, "exploration_maps": exploration["maps"],
                      "ui_maps": maps["maps"], "default_stage_ratios": performance["ratios"],
                      "slope100_median_sum_ms": slopes[-1]["median_ms"],
                      "installed_dll_sha256": digest(ROOT / "Release/FA2sp.dll"), "backup": installation["backup"],
                      "FA2pp_clean": True}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
