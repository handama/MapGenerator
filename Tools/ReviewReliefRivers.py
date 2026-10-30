"""Review real height variation and full framework silhouettes on saved inputs."""
from pathlib import Path
import hashlib
import importlib.util
import json
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
QA = ROOT / "MapGenerator/Release/ReliefRiverQA"
CORNERS = ((0,0,0,0),(0,1,1,0),(0,0,1,1),(1,0,0,1),(1,1,0,0),
           (0,0,1,0),(0,0,0,1),(1,0,0,0),(0,1,0,0),(0,1,1,1),
           (1,0,1,1),(1,1,0,1),(1,1,1,0),(0,1,2,1),(1,0,1,2),
           (2,1,0,1),(1,2,1,0),(0,1,0,1),(1,0,1,0))


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def rows(path):
    return {tuple(row[:2]): row[2:] for row in
            (list(map(int, line.split())) for line in path.read_text().splitlines())}


def main():
    spec = importlib.util.spec_from_file_location("framework", ROOT / "MapGenerator/Tests/RenderFramework.py")
    renderer = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(renderer)
    out = QA / "Review"
    out.mkdir(exist_ok=True)
    records = []

    def framework_sheet(name, groups):
        sheet = Image.new("RGB", (920*len(groups[0]), 610*len(groups)), (28,34,38))
        for y, group in enumerate(groups):
            for x, (path, center, radius, label) in enumerate(group):
                sheet.paste(renderer.view(path, *center, radius, label, []), (x*920,y*610))
                records.append({"sheet": name, "path": str(path.relative_to(ROOT)), "sha256": digest(path),
                                "center": center, "radius": radius})
        sheet.save(out / name)

    groups = []
    for seed in (3,42,7319):
        a = QA / "Cliff-before" / f"{seed}-input.txt"
        b = QA / "Cliff-after" / f"{seed}-input.txt"
        assert digest(a) == digest(b), "Cliff comparison inputs differ"
        groups.append([(QA/f"Cliff-{side}"/f"{seed}.txt",(80,80),22,
                        f"Same frozen contour {seed} | {side}") for side in ("before","after")])
    framework_sheet("cliff-silhouettes.png",groups)

    groups = []
    for water in (25,60,100):
        groups.append([(QA/f"Water-{side}"/f"42-w{water}.txt",(125,125),125,
                        f"Seed 42 | water {water} | {side} | entire map") for side in ("before","after")])
    framework_sheet("river-networks.png",groups)

    groups = []
    for seed in (5,42,7319):
        groups.append([(path,(80,80),24,f"Seed {seed} | {label}") for path,label in (
            (QA/"Before"/f"{seed}-d100.txt","previous 100"),
            (QA/"After"/f"{seed}-d25.txt","current 25"),
            (QA/"After"/f"{seed}-d100.txt","current 100"))])
    framework_sheet("ordinary-relief.png",groups)

    # One colour scale for all panels; display actual surface heights, not
    # tile IDs or separately normalised colours that could hide flat terrain.
    palette=((33,51,72),(39,83,94),(57,115,92),(112,147,78),(176,166,76),(207,137,73),(217,93,75))
    font=ImageFont.truetype("C:/Windows/Fonts/arial.ttf",18)
    small=ImageFont.truetype("C:/Windows/Fonts/arial.ttf",15)
    sheet=Image.new("RGB",(480*4,470*3),(28,34,38))
    for y,seed in enumerate((5,42,7319)):
        for x,(side,density) in enumerate((("Before",100),("After",25),("After",50),("After",100))):
            path=QA/side/f"{seed}-d{density}.txt";field=rows(path)
            surface={p:c[2]+sum(CORNERS[c[3]])*.25 for p,c in field.items()}
            data=Image.new("RGB",(80,80))
            for v in range(80):
                for u in range(80):
                    z=max(0,min(6,surface.get((1+u+v,80-u+v),0)))
                    lo=int(z);hi=min(6,lo+1);f=z-lo
                    data.putpixel((u,v),tuple(round(palette[lo][k]*(1-f)+palette[hi][k]*f) for k in range(3)))
            offset=(x*480,y*470);sheet.paste(data.resize((360,360),Image.Resampling.NEAREST),(offset[0]+50,offset[1]+48))
            draw=ImageDraw.Draw(sheet);label=f"Seed {seed} | {'previous' if side=='Before' else 'current'} {density}"
            draw.text((offset[0]+15,offset[1]+12),label,font=font,fill="white")
            squares=[]
            for (px,py),z in surface.items():
                for q in ((px+1,py),(px,py+1)):
                    if q in surface:squares.append((z-surface[q])**2)
            step=(sum(squares)/len(squares))**.5
            high=max(c[2]+max(CORNERS[c[3]]) for c in field.values());low=min(c[2] for c in field.values())
            draw.text((offset[0]+30,offset[1]+419),f"Height {low}-{high} | adjacent RMS {step:.3f}",font=small,fill="white")
            for level,colour in enumerate(palette):
                xx=offset[0]+35+level*58;draw.rectangle((xx,offset[1]+449,xx+24,offset[1]+462),fill=colour)
                draw.text((xx+27,offset[1]+446),str(level),font=small,fill="white")
    sheet.save(out/"actual-height-fields.png")
    assert not renderer.missing
    (out/"comparison-sources.json").write_text(json.dumps(records,indent=2)+"\n",encoding="utf-8")
    print(f"Rendered {len(records)} complete framework panels and 12 height maps; missing assets: 0")


if __name__ == "__main__":
    main()
