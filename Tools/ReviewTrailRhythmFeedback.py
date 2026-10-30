"""Inspect actual native road chains and render complete feedback maps."""
from collections import Counter
from functools import lru_cache
from pathlib import Path
import argparse
import hashlib
import importlib.util
import json
import re
import struct

from PIL import Image, ImageDraw, ImageFont
from ReviewTerrainQuality import assets

ROOT = Path(__file__).resolve().parents[2]
QA = ROOT / 'MapGenerator/Release/TrailRhythmBridgeCliffQA'


def shp_frame(shp, palette, index):
    _, full_width, full_height, count = struct.unpack_from('<4H', shp)
    assert 0 <= index < count
    x, y, width, height, compression, _, _, offset = struct.unpack_from('<4HB3x3I', shp, 8+index*24)
    if not width or not height:
        return None
    assert compression == 3
    pixels = bytearray(width*height)
    for row in range(height):
        length = struct.unpack_from('<H', shp, offset)[0]
        pos, end, col = offset+2, offset+length, 0
        while pos < end:
            value = shp[pos]
            pos += 1
            if value:
                assert col < width
                pixels[row*width+col] = value
                col += 1
            else:
                col += shp[pos]
                pos += 1
        offset = end
    pic = Image.frombytes('P', (width, height), bytes(pixels))
    pic.putpalette(palette)
    return pic.convert('RGB'), pic.point(lambda v: 255 if v else 0, 'L'), x, y, full_width, full_height


def rows(path):
    lines = path.read_text(encoding='utf-8').splitlines()
    if path.suffix == '.state':
        lines = lines[1:]
    return {tuple(r[:2]): r[2:] for r in (list(map(int, line.split())) for line in lines)}


def catalogue(paths):
    bases = {key: next(i for i, p in enumerate(paths) if p.name.lower() == name)
             for key, name in [('curves', 'droadc01.tem'), ('straight', 'droads01.tem'),
                               ('slopes', 'drslpe01.tem'), ('junctions', 'droadj01.tem')]}
    source = (ROOT / 'MapGenerator/MapGenerator/MapGenRoadConnections.h').read_text(encoding='utf-8')
    result = {}
    for base, slot, body in re.findall(r'add\((curves|straight|slopes|junctions),(\d+),\{(.*?)\}\);', source):
        ports = [tuple(map(int, p.split(','))) for p in re.findall(r'\{([^{}]+)\}', body)]
        result[bases[base] + int(slot)] = ports
    return result


def road_stats(path, paths, art):
    cells = rows(path)
    images, seen, ports = [], set(), {}
    for (x, y), v in cells.items():
        tile, sub, z = v[:3]
        if tile not in art:
            continue
        raw = paths[tile].read_bytes()
        width = struct.unpack_from('<i', raw)[0]
        off = struct.unpack_from('<I', raw, 16 + 4*sub)[0]
        image = x-sub % width, y-sub//width, tile, z-raw[off+40]
        if image in seen:
            continue
        seen.add(image)
        images.append(image)
    for i, (x, y, tile, z) in enumerate(images):
        for e, (a, b, d, h) in enumerate(art[tile]):
            ports[x+a, y+b, d, z+h] = i, e
    dx, dy = (0, 1, 1, 1, 0, -1, -1, -1), (-1, -1, 0, 1, 1, 1, 0, -1)
    maximum, windows, focus, short_run = 0, 0, None, 0
    for i, image in enumerate(images):
        for entering in (0, 1):
            at, incoming, distance, walked, counts = i, entering, 0, set(), Counter()
            repeating, same, previous = False, 0, None
            while at not in walked and distance <= 16 and len(art[images[at][2]]) == 2:
                walked.add(at)
                x, y, tile, z = images[at]
                a, b = art[tile][incoming], art[tile][incoming ^ 1]
                if not paths[tile].name.lower().startswith('drslpe'):
                    counts[tile] += 1
                    if counts[tile] > maximum:
                        maximum, focus = counts[tile], [x, y]
                    repeating |= counts[tile] > 3
                    same = same+1 if tile == previous else 1
                    short_run = max(short_run, same)
                    previous = tile
                distance += max(abs(b[0]-a[0]+dx[b[2]]), abs(b[1]-a[1]+dy[b[2]]))
                match = ports.get((x+b[0]+dx[b[2]], y+b[1]+dy[b[2]], (b[2]+4) % 8, z+b[3]))
                if match is None:
                    break
                at, incoming = match
            windows += repeating
    return {'images': len(images), 'junctions': sum(len(art[p[2]]) > 2 for p in images),
            'max_same_tile_in_16_cells': maximum, 'repeating_windows': windows,
            'consecutive_identical': short_run, 'focus': focus}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stats-only', action='store_true')
    args = parser.parse_args()
    paths, _, _, _ = assets()
    art = catalogue(paths)
    report = {}
    for folder in ('BeforeMaps', 'Maps'):
        for path in sorted((QA / folder).glob('*.state')):
            if path.stem.isdigit():
                report[f'{folder}/{path.stem}'] = road_stats(path, paths, art)
    (QA / 'road-rhythm.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))
    if args.stats_only:
        return
    spec = importlib.util.spec_from_file_location('framework', ROOT / 'MapGenerator/Tests/RenderFramework.py')
    frame = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(frame)
    output = QA / 'Review'
    output.mkdir(exist_ok=True)
    font = ImageFont.truetype('C:/Windows/Fonts/arial.ttf', 23)
    native = ROOT / 'MapGenerator/Release/LocalTrailDetailQA/Assets'
    shp = (native / 'bridgb.tem').read_bytes()
    palette = [min(255, value*4) for value in (native / 'isotem.pal').read_bytes()]
    _, deck_width, deck_height, _ = struct.unpack_from('<4H', shp)

    @lru_cache(None)
    def deck(index):
        return shp_frame(shp, palette, index)[:4]

    @lru_cache(None)
    def low_deck(kind, index):
        return shp_frame((QA / f'Assets/lobrdg{kind-73:02d}.tem').read_bytes(), palette, index)

    hut_palette = [min(255, value*4) for value in (native / 'unittem.pal').read_bytes()]
    hut_image = shp_frame((QA / 'Assets/ctbhut.shp').read_bytes(), hut_palette, 0)

    def render(source, target, title, center=None, radius=14):
        cells = rows(source)
        if center:
            cells = {p: v for p, v in cells.items() if max(abs(p[0]-center[0]), abs(p[1]-center[1])) <= radius}
        layers, decks = [], []
        for (x, y), v in sorted(cells.items(), key=lambda e: (sum(e[0]), e[0][0])):
            tile, sub, z, slope = v[:4]
            for pic, mask, a, b in frame.pieces(tile, sub, z, slope):
                layers.append((pic, mask, (x-y)*30+a, (x+y)*15-z*15+b))
            if len(v) >= 8 and v[6] in (237, 238):
                pic, mask, a, b = deck(v[7])
                decks.append((pic, mask, (x-y)*30+30-deck_width//2+a,
                              (x+y)*15-z*15+15-deck_height//2+b+(-1 if v[7] < 9 else -16)))
            if len(v) >= 8 and 74 <= v[6] <= 101:
                low = low_deck(v[6], v[7])
                if low:
                    pic, mask, a, b, w, h = low
                    decks.append((pic, mask, (x-y)*30+30-w//2+a, (x+y)*15-z*15+15-h//2+b))
        structures = source.with_name(source.stem+'-structures.txt')
        if structures.exists():
            for line in structures.read_text().splitlines():
                x, y, name = line.split()
                x, y = int(x), int(y)
                if name == 'CABHUT' and (x, y) in cells:
                    pic, mask, a, b, w, h = hut_image
                    decks.append((pic, mask, (x-y)*30+30-w//2+a, (x+y)*15-cells[x, y][2]*15+30-h+b))
        left, top = min(v[2] for v in layers), min(v[3] for v in layers+decks)
        right, bottom = max(v[2]+v[0].width for v in layers), max(v[3]+v[0].height for v in layers+decks)
        picture = Image.new('RGB', (right-left, bottom-top), '#1c2226')
        for pic, mask, x, y in layers:
            picture.paste(pic, (x-left, y-top), mask)
        draw = ImageDraw.Draw(picture)
        for (x, y), v in cells.items():
            if v[0] in art:
                px, py = (x-y)*30-left, (x+y)*15-v[2]*15-top
                draw.line([(px+30, py), (px+60, py+15), (px+30, py+30), (px, py+15), (px+30, py)], fill='#693314', width=4)
        for pic, mask, x, y in decks:
            picture.paste(pic, (x-left, y-top), mask)
        picture.thumbnail((2200, 1800) if center is None else (1400, 950), Image.Resampling.LANCZOS)
        labeled = Image.new('RGB', (picture.width, picture.height+45), '#1c2226')
        labeled.paste(picture, (0, 45))
        ImageDraw.Draw(labeled).text((15, 8), title, font=font, fill='white')
        labeled.save(output / target)

    for seed in (167676062, 167676063, 167676064):
        source = QA / f'Maps/{seed}.state'
        render(source, f'map-{seed}.png', f'{seed} | 100 x 150 | water 38 / cliffs 94 / connectivity 96 / slopes 82')
    render(QA / 'bridge-replay.state', 'bridge-replay.png', 'Original terrain | short branch to the upper bridge bank', (125, 90), 13)
    for seed in (3, 42, 7319):
        render(QA / f'Cliffs/{seed}-before.state', f'cliff-{seed}-before.png', 'Original unchanged circle', (80, 80), 21)
        render(QA / f'Cliffs/{seed}.state', f'cliff-{seed}.png', 'Original circle | compact returns on the rear half', (80, 80), 21)
    for seed in (167676062, 167676063):
        focus = report[f'Maps/{seed}']['focus']
        if focus:
            render(QA / f'Maps/{seed}.state', f'road-{seed}.png', 'Native road lengths and corners', focus, 13)
    if (QA / 'teaching-connections.state').exists():
        render(QA / 'teaching-connections.state', 'bridge-connection-reference.png', 'Measured high bridge connections | both lateral alignments', (79, 130), 16)
    sources = [ROOT / 'MapGenerator/MapGenerator/MapGenRoadConnections.h', Path(__file__), Path(frame.__file__), frame.extra]
    sources += list((QA / 'Maps').glob('*.state'))
    sources += list((QA / 'Assets').glob('*'))
    sources += [native / name for name in ('bridgb.tem', 'isotem.pal', 'unittem.pal')]
    manifest = {'whole_maps': 3, 'missing_assets': sorted(frame.missing),
                'sources': {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}}
    (output / 'sources.json').write_text(json.dumps(manifest, indent=2)+'\n')


if __name__ == '__main__':
    main()
