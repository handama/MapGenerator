"""Render signed ordinary relief and the restored legacy water pipeline."""
from pathlib import Path
import hashlib
import importlib.util
import json
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
QA = ROOT / "MapGenerator/Release/LowReliefLegacyWaterQA"
CORNERS = ((0,0,0,0),(0,1,1,0),(0,0,1,1),(1,0,0,1),(1,1,0,0),
           (0,0,1,0),(0,0,0,1),(1,0,0,0),(0,1,0,0),(0,1,1,1),
           (1,0,1,1),(1,1,0,1),(1,1,1,0),(0,1,2,1),(1,0,1,2),
           (2,1,0,1),(1,2,1,0),(0,1,0,1),(1,0,1,0))


def main():
    spec = importlib.util.spec_from_file_location("framework", ROOT / "MapGenerator/Tests/RenderFramework.py")
    renderer = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(renderer)
    output = QA / "Review"
    output.mkdir(exist_ok=True)
    font = ImageFont.truetype("C:/Windows/Fonts/arial.ttf", 18)
    small = ImageFont.truetype("C:/Windows/Fonts/arial.ttf", 15)
    records = []

    def framework(name, groups):
        sheet = Image.new("RGB", (920*len(groups[0]), 610*len(groups)), (28,34,38))
        for y, row in enumerate(groups):
            for x, (path, center, radius, label) in enumerate(row):
                sheet.paste(renderer.view(path, *center, radius, label, []), (x*920, y*610))
                records.append({"sheet": name, "path": str(path.relative_to(ROOT)),
                                "sha256": hashlib.sha256(path.read_bytes()).hexdigest()})
        sheet.save(output / name)

    framework("ordinary-relief-framework.png", [
        [(QA/"After"/f"{seed}-d{density}.txt", (80,80), 26, f"Seed {seed} | relief {density} | datum 4")
         for density in (25,50,100)] for seed in (5,42,7319)])
    framework("frozen-ramp-recovery.png", [[
        (QA/"Frozen-ramp-before.txt",(61,69),10,"Same frozen input | recovery disabled | hard 2"),
        (QA/"Frozen-ramp-after.txt",(61,69),10,"Same frozen input | one rollback | hard 0")]])
    framework("legacy-water-comparison.png", [
        [(QA/f"Water-{side}"/f"42-w{water}.txt", (125,125), 125,
          f"Seed 42 | water {water} | {'original legacy' if side=='before' else 'restored + quotas'}")
         for side in ("before","after")] for water in (25,60,100)])
    maps = sorted((QA / "Maps").glob("*.txt"))
    framework("final-maps.png", [[(path,(125,125),125,path.stem) for path in maps]])

    # All settings share the same absolute height colours, centred on datum 4.
    # No per-map normalisation: valleys cannot be hidden by a raised baseline.
    palette = ((34,50,81),(40,74,117),(48,104,131),(67,132,128),(106,150,105),
               (157,168,88),(195,162,75),(218,132,75),(220,90,80))
    sheet = Image.new("RGB", (480*4,470*3), (28,34,38))
    for row, seed in enumerate((5,42,7319)):
        for col, density in enumerate((10,25,50,100)):
            path = QA / "After" / f"{seed}-d{density}.txt"
            data = [list(map(int,line.split())) for line in path.read_text().splitlines()]
            field = {(x,y): level+sum(CORNERS[slope])*.25 for x,y,tile,sub,level,slope in data}
            panel = Image.new("RGB", (80,80))
            for v in range(80):
                for u in range(80):
                    z = max(0,min(8,field.get((1+u+v,80-u+v),4)))
                    lo, hi = int(z), min(8,int(z)+1)
                    panel.putpixel((u,v),tuple(round(palette[lo][k]*(1-z+lo)+palette[hi][k]*(z-lo)) for k in range(3)))
            ox,oy = col*480,row*470
            sheet.paste(panel.resize((360,360),Image.Resampling.NEAREST),(ox+50,oy+48))
            draw = ImageDraw.Draw(sheet)
            draw.text((ox+15,oy+12),f"Seed {seed} | relief {density} | datum 4",font=font,fill="white")
            metrics = json.loads(path.with_suffix(".json").read_text())
            draw.text((ox+15,oy+417),f"Corners {metrics['lowest']}-{metrics['highest']} | rate {metrics['normalized_rate']:.3f}",font=small,fill="white")
            for level,colour in enumerate(palette):
                x = ox+15+level*51
                draw.rectangle((x,oy+449,x+23,oy+462),fill=colour)
                draw.text((x+26,oy+446),f"{level-4:+}",font=small,fill="white")
            records.append({"sheet":"signed-height-fields.png","path":str(path.relative_to(ROOT)),
                            "sha256":hashlib.sha256(path.read_bytes()).hexdigest()})
    sheet.save(output / "signed-height-fields.png")
    assert not renderer.missing
    (output / "comparison-sources.json").write_text(json.dumps(records,indent=2)+"\n",encoding="utf-8")
    print(f"Rendered {len(records)} map/height panels; complete NewMarbleMadness overlay; missing assets 0")


if __name__ == "__main__":
    main()
