"""Render complete generated maps, water-cliff joins and native wooden decks."""
from pathlib import Path
import argparse
import hashlib
import importlib.util
import json
import struct

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', type=Path, default=ROOT / 'MapGenerator/Release/WaterCliffQA')
    parser.add_argument('--state', type=Path)
    parser.add_argument('--center', type=int, nargs=2)
    parser.add_argument('--radius', type=int, default=22)
    args = parser.parse_args()
    qa = args.directory.resolve()
    out = qa / 'Review'
    out.mkdir(parents=True, exist_ok=True)
    spec = importlib.util.spec_from_file_location('framework', ROOT / 'MapGenerator/Tests/RenderFramework.py')
    frame = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(frame)
    source = ROOT / 'MapGenerator/Release/TrailCliffWoodBridgeQA/Assets'
    shp_path, pal_path = source / 'bridgb.tem', source / 'isotem.pal'
    shp = shp_path.read_bytes()
    palette = [min(255, v * 4) for v in pal_path.read_bytes()]
    _, full_width, full_height, count = struct.unpack_from('<4H', shp)
    deck_cache = {}
    font = ImageFont.truetype('C:/Windows/Fonts/arial.ttf', 24)

    def deck(index):
        if index not in deck_cache:
            assert 0 <= index < count
            x, y, w, h, compression, _, _, offset = struct.unpack_from('<4HB3x3I', shp, 8 + index * 24)
            assert compression == 3
            pixels = bytearray(w * h)
            for row in range(h):
                length = struct.unpack_from('<H', shp, offset)[0]
                pos, end, col = offset + 2, offset + length, 0
                while pos < end:
                    value = shp[pos]
                    pos += 1
                    if value:
                        assert col < w
                        pixels[row * w + col] = value
                        col += 1
                    else:
                        col += shp[pos]
                        pos += 1
                assert col <= w + 1
                offset = end
            pic = Image.frombytes('P', (w, h), bytes(pixels))
            pic.putpalette(palette)
            deck_cache[index] = pic.convert('RGB'), pic.point(lambda v: 255 if v else 0, 'L'), x, y
        return deck_cache[index]

    records = []

    def render(path, target, title, center=None, radius=17):
        records.append({'path': str(path.relative_to(ROOT)), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()})
        cells = {tuple(r[:2]): r[2:] for r in (list(map(int, l.split())) for l in path.read_text().splitlines()[1:])}
        if center:
            cells = {p: v for p, v in cells.items() if max(abs(p[0] - center[0]), abs(p[1] - center[1])) <= radius}
        layers, decks = [], []
        for (x, y), value in sorted(cells.items(), key=lambda e: (sum(e[0]), e[0][0])):
            tile, sub, z, slope = value[:4]
            for pic, mask, dx, dy in frame.pieces(tile, sub, z, slope):
                layers.append((pic, mask, (x-y)*30+dx, (x+y)*15-z*15+dy))
            if len(value) >= 8 and value[6] in (237, 238):
                data = value[7]
                pic, mask, dx, dy = deck(data)
                decks.append((pic, mask, (x-y)*30+30-full_width//2+dx,
                              (x+y)*15-z*15+15-full_height//2+dy+(-1 if data < 9 else -16)))
        left = min(p[2] for p in layers)
        top = min(p[3] for p in layers + decks)
        right = max(p[2] + p[0].width for p in layers + decks)
        bottom = max(p[3] + p[0].height for p in layers + decks)
        result = Image.new('RGB', (right-left, bottom-top), '#1c2226')
        for pic, mask, x, y in layers + decks:
            result.paste(pic, (x-left, y-top), mask)
        result.thumbnail((2400, 1600) if center is None else (1440, 1000))
        image = Image.new('RGB', (result.width, result.height + 48), '#1c2226')
        image.paste(result, (0, 48))
        ImageDraw.Draw(image).text((14, 10), title, font=font, fill='white')
        image.save(out / target)
        return cells

    if args.state:
        render(args.state.resolve(), args.state.stem+'.png', args.state.stem, args.center, args.radius)
        assert not frame.missing
        return
    for path in sorted((qa / 'Maps').glob('*.state')):
        if path.stem.endswith('-regions'):
            continue
        seed = path.stem
        cells = render(path, f'map-{seed}.png', f'Seed {seed} | 100 x 150 | complete temperate map')
        joins = [p for p, v in cells.items() if 170 <= v[0] < 176 and v[1] == 0]
        islands = [p for p, v in cells.items() if len(v) >= 6 and v[5] & 16 and v[2] == 4 and v[0] == 0]
        if joins:
            render(path, f'coast-{seed}.png', 'Native transitions | mainland cliff meets lake', joins[0])
        if islands:
            render(path, f'island-{seed}.png', 'Raised island | water faces and shared back cliffs', islands[len(islands)//2], 13)
    maximum = qa / 'wood-max.state'
    if maximum.exists():
        render(maximum, 'water-wood-max.png', 'Water front / shared land back | 29-cell wood bridge span', (100, 74), 24)
    for path in (Path(__file__), Path(frame.__file__), frame.extra, frame.iniDir / 'temperatmd.ini', shp_path, pal_path):
        records.append({'path': str(path.relative_to(ROOT)), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()})
    (out / 'sources.json').write_text(json.dumps({'missing_assets': sorted(frame.missing), 'sources': records}, indent=2) + '\n')
    assert not frame.missing
    print(f'Rendered complete maps and water-cliff details to {out}; missing assets: 0')


if __name__ == '__main__':
    main()
