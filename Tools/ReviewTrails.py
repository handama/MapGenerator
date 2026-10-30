"""Render the frozen contour comparisons, road grades and finished ore fields."""
from pathlib import Path
import configparser
import hashlib
import importlib.util
import json

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
QA = ROOT / "MapGenerator/Release/TrailsContourOreQA"


def main():
    spec = importlib.util.spec_from_file_location("framework", ROOT / "MapGenerator/Tests/RenderFramework.py")
    framework = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(framework)
    output = QA / "Review"
    output.mkdir(exist_ok=True)
    records = []
    font = ImageFont.truetype("C:/Windows/Fonts/arial.ttf", 18)
    small = ImageFont.truetype("C:/Windows/Fonts/arial.ttf", 13)

    def read(path):
        return {tuple(v[:2]): v[2:] for v in
                (list(map(int, row.split())) for row in path.read_text().splitlines())}

    def panel(path, center, radius, label, objects=None):
        rows = {p: v for p, v in read(path).items()
                if abs(p[0]-center[0]) <= radius and abs(p[1]-center[1]) <= radius}
        layers = []
        for (x, y), (tile, sub, z, slope) in sorted(rows.items(), key=lambda e: (sum(e[0]), e[0][0])):
            for pic, mask, dx, dy in framework.pieces(tile, sub, z, slope):
                layers.append((pic, mask, (x-y)*30+dx, (x+y)*15-z*15+dy))
        left = min(v[2] for v in layers)
        top = min(v[3] for v in layers)
        right = max(v[2]+v[0].width for v in layers)
        bottom = max(v[3]+v[0].height for v in layers)
        pic = Image.new("RGB", (right-left, bottom-top), "#1c2226")
        for tile, mask, x, y in layers:
            pic.paste(tile, (x-left, y-top), mask)
        draw = ImageDraw.Draw(pic)
        if objects:
            def cell(x, y):
                z = rows[x, y][2]
                px, py = (x-y)*30-left, (x+y)*15-z*15-top
                return [(px+30,py), (px+60,py+15), (px+30,py+30), (px,py+15)]

            for x, y, overlay, data in objects.get("overlays", []):
                if (x, y) not in rows:
                    continue
                points = cell(x, y)
                if 74 <= overlay <= 98:
                    draw.line(points+[points[0]], fill="#66d9ff", width=3)
                elif 102 <= overlay <= 113 or 27 <= overlay <= 38:
                    px = sum(p[0] for p in points)/4
                    py = sum(p[1] for p in points)/4
                    draw.ellipse((px-3,py-3,px+3,py+3), fill="#e5b650")
            for x, y, name in objects.get("objects", []):
                if (x, y) not in rows or not name.startswith("TIBTRE"):
                    continue
                points = cell(x, y)
                px = sum(p[0] for p in points)/4
                py = sum(p[1] for p in points)/4
                draw.ellipse((px-9,py-9,px+9,py+9), fill="#b75612", outline="#ffe4a0", width=2)
                draw.text((px+12,py-8), name, font=small, fill="#ffe4a0", stroke_width=2, stroke_fill="#15191c")
        pic.thumbnail((900, 550))
        result = Image.new("RGB", (920, 610), "#1c2226")
        result.paste(pic, ((920-pic.width)//2, 50+(550-pic.height)//2))
        ImageDraw.Draw(result).text((15, 12), label, font=font, fill="white")
        records.append({"path": str(path.relative_to(ROOT)), "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                        "center": list(center), "radius": radius})
        return result

    def sheet(name, rows):
        canvas = Image.new("RGB", (920*len(rows[0]), 610*len(rows)), "#1c2226")
        for y, row in enumerate(rows):
            for x, p in enumerate(row):
                canvas.paste(p, (x*920, y*610))
        canvas.save(output/name)

    directory = next(p for p in (ROOT/"MapGenerator").iterdir() if (p/"temperatmd.ini").exists())
    cfg = configparser.ConfigParser(strict=False, interpolation=None, inline_comment_prefixes=(";",))
    cfg.read(directory/"temperatmd.ini", encoding="latin1")
    starts, running = {}, 0
    for index in range(1000):
        starts[index] = running
        running += cfg.getint(f"TileSet{index:04d}", "TilesInSet", fallback=0)
    grades = starts[cfg.getint("General", "DirtRoadSlopes")]
    roads, bridges, ore = [], [], []
    for path in sorted((QA/"Maps").glob("*.txt")):
        cells = read(path)
        objects = json.loads(path.with_name(path.stem+"-objects.json").read_text())
        slopes = [p for p, v in cells.items() if grades <= v[0] < grades+8]
        candidates=slopes or [p for p,v in cells.items() if starts[cfg.getint("General","DirtRoadCurve")]<=v[0]<starts[cfg.getint("General","DirtRoadCurve")]+24
                             or starts[cfg.getint("General","DirtRoadStraight")]<=v[0]<starts[cfg.getint("General","DirtRoadStraight")]+66]
        center = max(candidates, key=lambda p: sum(abs(p[0]-q[0]) <= 4 and abs(p[1]-q[1]) <= 4 for q in candidates))
        label="path through cliff ramp" if slopes else "legal flat-ground paths"
        roads.append(panel(path, center, 12, f"{path.stem} | {label}", objects))
        banks = [(x,y) for x,y,o,d in objects["overlays"] if o in (92,94,96,98) and d == 1]
        if banks:
            bridges.append(panel(path, banks[0], 13, f"{path.stem} | bridge cells outlined in blue", objects))
        pillars = [(x,y) for x,y,n in objects["objects"] if n.startswith("TIBTRE")]
        if pillars:
            ore.append(panel(path, pillars[0], 11, f"{path.stem} | ore dots / pillar circles", objects))
    if roads:
        sheet("paths-through-ramps.png", [roads[:2], roads[2:4]])
    if len(bridges) == 4:
        sheet("bridge-approaches.png", [bridges[:2], bridges[2:]])
    if len(ore) == 4:
        sheet("ore-pillar-interiors.png", [ore[:2], ore[2:]])

    lakes = []
    for seed in (5,42,913):
        old, new = (QA/f"lake-{seed}-{suffix}.txt" for suffix in ("old", "new"))
        if old.exists() and new.exists():
            lakes.append([panel(old,(80,80),30,f"Same frozen lake input {seed} | previous"),
                          panel(new,(80,80),30,f"Same frozen lake input {seed} | lateral / return bends")])
    if lakes:
        sheet("lake-contours.png", lakes)
    details=[]
    shore=starts[cfg.getint("General","ShorePieces")]
    for seed in (5,42,913):
        old,new=QA/f"lake-{seed}-old.txt",QA/f"lake-{seed}-new.txt"
        if not old.exists() or not new.exists():continue
        a,b=read(old),read(new)
        changed=[p for p in a if a[p]!=b[p] and (shore<=a[p][0]<shore+42 or shore<=b[p][0]<shore+42)]
        if not changed:continue
        center=max(changed,key=lambda p:sum(abs(p[0]-q[0])<=7 and abs(p[1]-q[1])<=7 for q in changed))
        details.append([panel(old,center,10,f"Same shore cells {seed} | previous"),
                        panel(new,center,10,f"Same shore cells {seed} | native offset shore pieces")])
    if details:sheet("lake-shore-details.png",details)
    local = []
    for seed in (5,42,913):
        old, new = QA/"ShallowLake"/f"lake-{seed}-new.txt", QA/f"lake-{seed}-new.txt"
        if old.exists() and new.exists():
            local.append([panel(old,(80,80),30,f"Same lake {seed} | short, shallow bends"),
                          panel(new,(80,80),30,f"Same lake {seed} | mixed native shores and return bends")])
    if local:
        sheet("lake-local-amplitude.png", local)

    contours = []
    for seed in (862388203,869183062,869380406):
        old = QA/"ContourBaseline/frozen-after"/f"{seed}.txt"
        new = QA/"Contours/frozen-after"/f"{seed}.txt"
        if not old.exists() or not new.exists():
            continue
        a, b = read(old), read(new)
        changed = [p for p in a if a[p] != b[p]]
        if not changed:
            raise RuntimeError(f"No real contour change in frozen comparison {seed}")
        center = max(changed[::8], key=lambda p: sum(abs(p[0]-q[0]) <= 10 and abs(p[1]-q[1]) <= 10 for q in changed))
        contours.append([panel(old,center,12,f"Same frozen cliff input {seed} | previous"),
                         panel(new,center,12,f"Same frozen cliff input {seed} | wider detours")])
    if contours:
        sheet("cliff-contours.png", contours)
    before,after=QA/"WideFailures/826467046.txt",QA/"WideFailures/waterfall-after.txt"
    if before.exists() and after.exists():
        sheet("frozen-waterfall-plane-repair.png",[[panel(before,(94,156),10,"Same immutable layout | six exposed height edges"),
                                                    panel(after,(94,156),10,"Native plane repair | two height changes, zero errors")]])
    result = {"missing_assets": sorted(framework.missing), "sources": records}
    (output/"sources.json").write_text(json.dumps(result,indent=2)+"\n")
    print(f"Rendered {len(records)} panels; missing assets: {len(framework.missing)}")


if __name__ == "__main__":
    main()
