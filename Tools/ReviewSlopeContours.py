"""Render identical frozen inputs and coordinates with the full framework assets."""
from pathlib import Path
import hashlib
import importlib.util
import json

from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
QA = ROOT / "MapGenerator/Release/SlopeContourQA"


def read_cells(path):
    return {tuple(r[:2]): r[2:] for r in
            (list(map(int, line.split())) for line in path.read_text().splitlines())}


def focus(before, after, radius):
    a, b = read_cells(before), read_cells(after)
    candidates = [p for p in a if p in b and a[p] != b[p]]
    if not candidates:
        raise RuntimeError(f"Comparison has no actual changes: {before}")
    return max(candidates[::8], key=lambda p: sum(
        q in b and a[q] != b[q] for q in a
        if abs(q[0]-p[0]) <= radius and abs(q[1]-p[1]) <= radius))


def main():
    spec = importlib.util.spec_from_file_location("framework", ROOT / "MapGenerator/Tests/RenderFramework.py")
    renderer = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(renderer)
    destination = QA / "Review"
    destination.mkdir(exist_ok=True)
    records = []

    def sheet(name, rows):
        canvas = Image.new("RGB", (920 * len(rows[0]), 610 * len(rows)), (28, 34, 38))
        for y, row in enumerate(rows):
            for x, (path, center, radius, label) in enumerate(row):
                canvas.paste(renderer.view(path, *center, radius, label, []), (920*x, 610*y))
                records.append({"sheet": name, "dump": str(path.relative_to(ROOT)),
                                "center": center, "radius": radius,
                                "sha256": hashlib.sha256(path.read_bytes()).hexdigest()})
        canvas.save(destination / name)

    hills = []
    for seed in ("37684046", "869380406", "flat-5"):
        old = QA / "Benchmark-before/Hills" / f"{seed}-after.txt"
        current = QA / "Benchmark-after/Hills" / f"{seed}-after.txt"
        center = focus(old, current, 9)
        hills.append([(path, center, 9, f"{seed} | {label} | center {center}") for path, label in (
            (old, "previous"), (current, "slope 50"),
            (QA / "Density-100" / f"{seed}-after.txt", "slope 100"))])
    sheet("hills-comparison.png", hills)

    contours = []
    for seed in ("862388203", "869183062", "869380406"):
        old = QA / "Benchmark-before/Contours/frozen-after" / f"{seed}.txt"
        current = QA / "Benchmark-after/Contours/frozen-after" / f"{seed}.txt"
        center = focus(old, current, 10)
        contours.append([(path, center, 10, f"{seed} | {label} | center {center}")
                         for path, label in ((old, "previous"), (current, "current"))])
    sheet("contours-comparison.png", contours)

    seed = "flat-5"
    center = (80, 80)
    sheet("density-range.png", [[(QA / f"Density-{density}" / f"{seed}-after.txt", center, 16,
                                 f"Same input | slope {density} | center {center}")
                                for density in (0, 25, 50, 75, 100)]])
    (destination / "comparisons.json").write_text(json.dumps(records, indent=2) + "\n", encoding="utf-8")
    print(f"Rendered {len(records)} panels with identical input files and cell ranges; missing assets: {len(renderer.missing)}")


if __name__ == "__main__":
    main()
