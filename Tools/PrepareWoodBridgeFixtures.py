"""Freeze the user's two high wooden bridges, without changing the map."""
from pathlib import Path
import configparser
import hashlib
import json

from CheckTerrain import map_cells, overlays
from PrepareRoadFixtures import mix

ROOT = Path(__file__).resolve().parents[2]


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map', type=Path)
    args = parser.parse_args()
    game = args.map.parent
    get = mix((game / 'ra2.mix').read_bytes())
    native = mix(get('temperat.mix'))
    dest = ROOT / 'Release/MapGenerator-master/Tile资源/温和'
    hashes = {}
    for i in range(1, 17):
        name = f'ovrpsb{i:02d}.tem'
        data = native(name)
        if not data:
            raise FileNotFoundError(name)
        (dest / name).write_bytes(data)
        hashes[name] = hashlib.sha256(data).hexdigest()
    _, text = map_cells(args.map)
    cells = {tuple(c[:2]): c[2:5] for c in (list(map(int, line.split())) for line in text.splitlines()[1:])}
    ini = configparser.ConfigParser(interpolation=None, strict=False)
    ini.read_string(args.map.read_bytes().decode('latin1'))
    types, frames = overlays(ini, 'OverlayPack'), overlays(ini, 'OverlayDataPack')
    overlay = [(i % 512, i // 512, t, frames[i]) for i, t in enumerate(types) if t != 255]
    fixture = ROOT / 'MapGenerator/Tests/Fixtures/WoodBridges'
    fixture.mkdir(exist_ok=True)
    (fixture / 'reference.txt').write_text('\n'.join(' '.join(map(str, (x, y, *v))) for (x, y), v in sorted(cells.items()) if v[0] == 0 or 49 <= v[0] < 89 or 821 <= v[0] < 837) + '\n')
    (fixture / 'overlays.txt').write_text('\n'.join(' '.join(map(str, o)) for o in overlay) + '\n')
    (fixture / 'source.json').write_text(json.dumps({'path': str(args.map), 'sha256': hashlib.sha256(args.map.read_bytes()).hexdigest(), 'tmp': hashes}, ensure_ascii=False, indent=2) + '\n')
    print('Overlays:', overlay[:5], overlay[-5:], 'count', len(overlay))
    for cx, cy in ((84, 72), (115, 72), (129, 65), (129, 96)):
        print('Cliff neighbors:', cx, cy, [(x, y, v) for (x, y), v in cells.items() if cx - 3 <= x <= cx + 6 and cy - 3 <= y <= cy + 7 and 49 <= v[0] < 89])


if __name__ == '__main__':
    main()
