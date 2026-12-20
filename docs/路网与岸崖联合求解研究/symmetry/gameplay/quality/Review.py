import argparse
import csv
import hashlib
import json
import shutil
import subprocess
import sys
from pathlib import Path

root = Path.cwd()
sys.path.insert(0, str(root / "NewGenerator/Tests"))
from VerifyDryCliffs import require
from VerifyFinishing import rows, state
from VerifyWater import map_cells


def seam_sheet(cases, target, data):
    # Use the same FA2 overlay and NewMarbleMadness renderer as the stock
    # quality tool. The native seam samples complement its contour selections.
    import importlib.util

    from PIL import Image

    spec = importlib.util.spec_from_file_location("terrain_framework", root / "Tests/RenderFramework.py")
    renderer = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(renderer)
    panels = []
    for row in data:
        name = row["case"]
        d = cases / name / "stages"
        roles = {r["index"]: r["result"] for r in rows(d, "trail-ramps")}
        for index, record in enumerate((d / "ramps.txt").read_text().splitlines()[1:]):
            *_, x, y, a, b = map(int, record.split())
            role = {"bound": "highway", "served": "trail"}.get(roles.get(str(index)), "ordinary")
            panels.append(
                renderer.view(
                    target / (name + ".txt"),
                    (x + a) // 2,
                    (y + b) // 2,
                    8,
                    f"{name} | {role} {index} | ({x},{y}) -> ({a},{b})",
                    [(x, y), (a, b)],
                )
            )
    require(panels, "no physical ramps")
    width, height = panels[0].size
    sheet = Image.new("RGB", (width * 4, height * ((len(panels) + 3) // 4)), (28, 34, 38))
    for i, picture in enumerate(panels):
        sheet.paste(picture, ((i % 4) * width, (i // 4) * height))
    sheet.save(target / "ramp-seams.png")
    print("Reviewed", len(panels), "published ramp seams")


def main():
    parser = argparse.ArgumentParser(description="Build standard contact sheets from verified snapshots.")
    parser.add_argument("cases", type=Path)
    parser.add_argument("checks", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    dest = args.out.resolve()
    dest.mkdir(parents=True, exist_ok=False)
    with (args.checks / "checks.tsv").open("r", encoding="utf8") as f:
        data = list(csv.DictReader(f, delimiter="\t"))
    require(data, "no checks")
    for r in data:
        name = r["case"]
        case = args.cases / name
        m = case / "map.yrm"
        require(r["result"] == "PASS" and r["sha256"] == hashlib.sha256(m.read_bytes()).hexdigest(), name)
        report = args.checks / name / "terrain.json"
        require(json.loads(report.read_bytes())["hard_errors"] == 0, "terrain")
        cells = state(case / "stages", "finished")
        published = {
            r[:2]: r[2:5]
            for r in (
                tuple(map(int, x.split()))
                for x in map_cells(m)[1].splitlines()[1:]
                if not x.startswith("#")
            )
        }
        require(published == {p: r[:3] for p, r in cells.items()}, name + " YRM differs")
        (dest / (name + ".txt")).write_text(
            "".join(" ".join(map(str, p + r)) + "\n" for p, r in cells.items()), encoding="ascii"
        )
        shutil.copyfile(report, dest / (name + ".json"))
    subprocess.run(
        [sys.executable, "-B", "-X", "utf8", "Tools/ReviewTerrainQuality.py", "--directory", str(dest)],
        check=True,
    )
    seam_sheet(args.cases, dest, data)


if __name__ == "__main__":
    main()
