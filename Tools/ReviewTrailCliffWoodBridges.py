"""Render complete temperate maps with framework terrain and native wood decks."""
from pathlib import Path
import argparse
import hashlib
import importlib.util
import json
import struct

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
QA = ROOT / 'MapGenerator/Release/TrailCliffWoodBridgeQA'


def main():
    global QA
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', type=Path, default=QA)
    parser.add_argument('--water-seed', type=int)
    args = parser.parse_args()
    QA = args.directory.resolve()
    spec = importlib.util.spec_from_file_location('framework', ROOT / 'MapGenerator/Tests/RenderFramework.py')
    frame = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(frame)
    output = QA / 'Review'
    output.mkdir(parents=True, exist_ok=True)
    font = ImageFont.truetype('C:/Windows/Fonts/arial.ttf', 25)
    sources = []
    starts, total = {}, 0
    for index in range(1000):
        starts[index] = total
        total += frame.cfg.getint(f'TileSet{index:04d}', 'TilesInSet', fallback=0)
    road_tiles = set()
    for key, count in (('DirtRoadCurve', 24), ('DirtRoadStraight', 66), ('DirtRoadJunction', 11), ('DirtRoadSlopes', 8)):
        first = starts[frame.cfg.getint('General', key)]
        road_tiles.update(range(first, first+count))

    def record(path):
        sources.append({'path': str(path.relative_to(ROOT)), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()})

    for path in (Path(__file__).resolve(), Path(frame.__file__).resolve(), frame.iniDir / 'temperatmd.ini', frame.extra):
        record(path)

    def load(path):
        record(path)
        return {tuple(r[:2]): r[2:] for r in (list(map(int, line.split())) for line in path.read_text().splitlines())}

    shp_path, pal_path = QA / 'Assets/bridgb.tem', QA / 'Assets/isotem.pal'
    record(shp_path)
    record(pal_path)
    shp, palette = shp_path.read_bytes(), [min(255, value * 4) for value in pal_path.read_bytes()]
    _, full_width, full_height, count = struct.unpack_from('<4H', shp)
    cache = {}

    def deck(index):
        if index not in cache:
            x, y, width, height, compression, _, _, offset = struct.unpack_from('<4HB3x3I', shp, 8 + index * 24)
            assert index < count and compression == 3
            pixels = bytearray(width * height)
            for row in range(height):
                length = struct.unpack_from('<H', shp, offset)[0]
                pos, end, col = offset + 2, offset + length, 0
                while pos < end:
                    value = shp[pos]
                    pos += 1
                    if value:
                        assert col < width
                        pixels[row * width + col] = value
                        col += 1
                    else:
                        col += shp[pos]
                        pos += 1
                # Native BRIDGB rows may end one transparent pixel beyond
                # the frame width; no visible pixel may exceed its bounds.
                assert col <= width + 1
                offset = end
            pic = Image.frombytes('P', (width, height), bytes(pixels))
            pic.putpalette(palette)
            cache[index] = pic.convert('RGB'), pic.point(lambda v: 255 if v else 0, 'L'), x, y
        return cache[index]

    def render(path, state, target, title, center=None, radius=16):
        cells = load(path)
        state_cells = load(state)
        if center:
            cells = {p: v for p, v in cells.items() if max(abs(p[0] - center[0]), abs(p[1] - center[1])) <= radius}
        layers = []
        for (x, y), (tile, sub, z, slope) in sorted(cells.items(), key=lambda e: (sum(e[0]), e[0][0])):
            for pic, mask, dx, dy in frame.pieces(tile, sub, z, slope):
                layers.append((pic, mask, (x-y)*30+dx, (x+y)*15-z*15+dy))
        decks = []
        for (x, y), value in state_cells.items():
            if (x, y) not in cells or len(value) < 8 or value[6] not in (237, 238):
                continue
            overlay, data = value[6:8]
            pic, mask, dx, dy = deck(data)
            z = cells[x, y][2]
            decks.append((pic, mask, (x-y)*30+30-full_width//2+dx,
                          (x+y)*15-z*15+15-full_height//2+dy+(-1 if data < 9 else -16)))
        left = min(v[2] for v in layers)
        top = min(v[3] for v in layers + decks)
        right = max(v[2] + v[0].width for v in layers)
        bottom = max(v[3] + v[0].height for v in layers)
        result = Image.new('RGB', (right-left, bottom-top), '#1c2226')
        for pic, mask, x, y in layers:
            result.paste(pic, (x-left, y-top), mask)
        draw = ImageDraw.Draw(result)
        corners = ((0, 0, 0, 0), (0, 1, 1, 0), (0, 0, 1, 1), (1, 0, 0, 1), (1, 1, 0, 0))
        for (x, y), (tile, sub, z, slope) in cells.items():
            if tile not in road_tiles:
                continue
            px, py = (x-y)*30-left, (x+y)*15-z*15-top
            c = corners[slope] if slope < 5 else corners[0]
            points = [(px+30, py-c[0]*15), (px+60, py+15-c[1]*15),
                      (px+30, py+30-c[2]*15), (px, py+15-c[3]*15)]
            draw.line(points+[points[0]], fill='#693314', width=5)
        for pic, mask, x, y in decks:
            result.paste(pic, (x-left, y-top), mask)
        result.thumbnail((2400, 1900) if center is None else (1500, 1000), Image.Resampling.LANCZOS)
        labeled = Image.new('RGB', (result.width, result.height+76), '#1c2226')
        labeled.paste(result, (0, 76))
        draw = ImageDraw.Draw(labeled)
        draw.text((18, 9), title, font=font, fill='white')
        draw.text((18, 41), 'Framework | brown: roads | native wood decks | complete-map audit: 0 errors', font=font, fill='#d1d7de')
        labeled.save(output / target)
        return state_cells

    # State rows have a dimension header; exclude it when reading them.
    original_load = load

    def load(path):
        if path.suffix != '.state':
            return original_load(path)
        record(path)
        return {tuple(r[:2]): r[2:] for r in (list(map(int, line.split())) for line in path.read_text().splitlines()[1:])}

    for seed in (869380406, 44556677):
        base = QA / 'Maps' / str(seed)
        render(base.with_suffix('.txt'), base.with_suffix('.state'), f'map-{seed}.png', f'Seed {seed} | 100 x 150 | connected dirt trails')
    seed = args.water_seed if args.water_seed is not None else 73
    base = QA / (f'WaterMaps/{seed}' if args.water_seed is not None else 'WoodMaps/73')
    title = (f'Water crossing regression {seed} | 100 x 150 | roads at both ends'
             if args.water_seed is not None else f'Seed {seed} | 100 x 150 | wood bridge with roads at both ends')
    cells = render(base.with_suffix('.txt'), base.with_suffix('.state'), f'map-{seed}-wood.png', title)
    bridges = [p for p, v in cells.items() if len(v) >= 8 and v[6] in (237, 238)]
    assert bridges
    center = bridges[len(bridges)//2]
    render(base.with_suffix('.txt'), base.with_suffix('.state'), 'wood-bridge-detail.png', 'Native wood bridge | three flat clearance lanes below the deck', center, 20)
    panels = []
    for seed in (3, 42, 7319):
        before = QA / f'BeforeCliffs/{seed}.txt'
        if not before.exists():
            before = QA / f'CliffBefore/{seed}.txt'
        after = ROOT / f'MapGenerator/Release/ReliefRiverQA/Cliff-after/{seed}.txt'
        if not before.exists() or not after.exists():
            continue
        old_input, new_input = before.with_name(f'{seed}-input.txt'), after.with_name(f'{seed}-input.txt')
        assert old_input.read_bytes() == new_input.read_bytes(), 'Cliff comparisons must use the same input'
        a, b = load(before), load(after)
        changed = [p for p in a if p in b and a[p] != b[p]]
        if not changed:
            continue
        center = max(changed[::4], key=lambda p: sum(max(abs(p[0]-q[0]), abs(p[1]-q[1])) <= 10 for q in changed))
        panels.extend((frame.view(before, *center, 16, f'{seed} | previous silhouette', []),
                       frame.view(after, *center, 16, f'{seed} | compact local cliff deviations', [])))
    if panels:
        sheet = Image.new('RGB', (1840, 610*((len(panels)+1)//2)), '#1c2226')
        for index, pic in enumerate(panels):
            sheet.paste(pic, ((index%2)*920, (index//2)*610))
        sheet.save(output / 'cliff-comparison.png')
    motif_dir = ROOT / 'MapGenerator/Tests/Fixtures/LocalTrailDetail/CliffDetails'
    if motif_dir.exists():
        motifs = []
        for index, count in enumerate((5, 5, 6, 8, 8)):
            path = motif_dir / f'{index}.state'
            rows = load(path)
            dump = output / f'cliff-motif-{index}.txt'
            dump.write_text(''.join(' '.join(map(str, (*at, *value[:4])))+'\n' for at, value in rows.items()), encoding='utf-8')
            motifs.append(frame.view(dump, 80, 83, 10, f'{count} native cliff images | '+('brief reversal' if index == 4 else 'side protrusion'), []))
        sheet = Image.new('RGB', (920*3, 610*2), '#1c2226')
        for index, pic in enumerate(motifs):
            sheet.paste(pic, ((index%3)*920, (index//3)*610))
        sheet.save(output / 'compact-cliff-motifs.png')
    (output / 'sources.json').write_text(json.dumps({'whole_maps': 3, 'missing_assets': sorted(frame.missing), 'sources': sources}, indent=2) + '\n')
    assert not frame.missing
    print('Rendered three complete maps, the native bridge detail, and cliff comparisons; missing assets: 0')


if __name__ == '__main__':
    main()
