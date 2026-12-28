"""Replay cliff completion on painted temperate floors and verify exported YRM cells."""
import argparse
from pathlib import Path
import subprocess
import sys
import tempfile

sys.dont_write_bytecode = True
from SelectionFixedSketches import heads
from SelectionSketchCases import CLEAR, DOMAIN, Native, catalogue, decode, sketch, topology
from VerifySelection import read_map, verify


def exercise(args, root):
    native = Native(args.assets)
    art = catalogue(args.assets/'temperatmd.ini')
    paints = native.floor_tiles()
    assert len(paints) == 68, 'needs the four standard temperate materials and their LAT images'
    plain = {name: native.groups[native.general.getint(name+'Tile')][0]
             for name in ('Green', 'Sand', 'Rough', 'Pave')}
    sand = plain['Green']  # Temperate GreenTile is the editor’s LAT Sand.
    calls = 0

    def run(name, original, mask, marker=None, protected=(), overlay=None, connected=True, deck=None):
        nonlocal calls
        calls += 1
        folder = root/name
        folder.mkdir()
        with (folder/'selection.tsv').open('w', encoding='ascii', newline='\n') as out:
            print('FA2SP_SELECTION', 2 if marker else 1, 80, 80, len(DOMAIN), file=out)
            for p in DOMAIN:
                cover = (20, 0) if p == overlay else (-1, 0)
                occupied = 2 if p == marker else int(p in protected)
                print(*p, *original.get(p, CLEAR), *cover, int(p in mask), occupied, file=out)
        cmd = [args.cli.resolve(), '--ini', args.assets.resolve()/'temperatmd.ini', '--tiles', args.assets.resolve(),
               '--width', '80', '--height', '80', '--user-seed', '41', '--players', '0']
        for field in ('cliffs', 'water', 'slopes', 'ore', 'tech', 'vegetation', 'surface-density', 'roads', 'highways'):
            cmd += ['--'+field, '0']
        cmd += ['--complete', 'selection.tsv', '--out', 'map.yrm', '--stages', 'stages']
        proc = subprocess.run(cmd, cwd=folder, capture_output=True, timeout=60)
        assert proc.returncode == 0, (name, proc.stderr, proc.stdout)
        checks = argparse.Namespace(assets=args.assets, selection=None, cases=None, expected=None, strict=False,
                                    bridge_overlay=[], require_connected=connected, unchanged=False,
                                    min_changed=int(connected), require=[], no_blocked=False)
        errors, _ = verify(folder, checks)
        assert not errors, (name, errors[:4])
        size, raw, objects = read_map(folder/'map.yrm')
        assert size == (80, 80) and not objects and raw.keys() == set(DOMAIN)
        cells = {p: c for p, (c, _) in raw.items()}
        layers = dict(deck or {})
        if overlay is not None:
            layers[overlay] = (20, 0)
        for p, (image, layer) in raw.items():
            before = original.get(p, CLEAR)
            if p not in mask or p in protected or p == overlay or (before[0] and before[0] not in paints):
                assert image == before, (name, p, before, image)
            assert layer == layers.get(p, (-1, 0)), (name, p, layer)
        return cells

    for name, pieces, limits, remaining in (
        ('hill', [(71, (79, 75)), (52, (79, 83))], (75, 74, 85, 86), 0),
        ('cut', [(71, (70, 68)), (71, (87, 68))], (72, 60, 86, 76), 2),
    ):
        x0, y0, x1, y1 = limits
        mask = {(x, y) for x, y in DOMAIN if x0 <= x <= x1 and y0 <= y <= y1}
        fixed = sketch(native, pieces)
        clear = run(name+'-clear', fixed, mask)
        components, open_ports = topology(decode(native, art, clear))
        assert len(components) == 1 and len(open_ports) == remaining
        for label, palette in [*[(k, [v]) for k, v in plain.items()], ('all-lat', sorted(paints))]:
            painted = {p: (palette[i % len(palette)], 0, 0) for i, p in enumerate(sorted(mask - fixed.keys()))}
            assert set(palette) == {c[0] for c in painted.values()}
            result = run(name+'-'+label, fixed | painted, mask)
            for p, (tile, sub, z) in clear.items():
                expected = (painted[p][0], 0, z) if p in painted and tile == 0 else (tile, sub, z)
                assert result[p] == expected, (name, label, p, result[p], expected)
            assert run(name+'-'+label+'-again', result, mask, connected=False) == result
        if name == 'hill':
            filled = {p: (sand, 0, 0) for p in mask} | fixed
            start = (80, 80)
            marked = run('painted-start', filled, mask, marker=start)
            assert marked[start] == (sand, 0, 4)
            # A protected island inside the work area cannot be paved or lifted.
            run('holes', filled, mask - {(79, 79)}, protected={(80, 80)}, overlay=(81, 81), connected=False)
        assert run(name+'-undo', fixed, mask) == clear

    # Wet bridgeheads require both a new water surface and deck overlays.
    mask = {(x, y) for x, y in DOMAIN if 43 <= x <= 117 and 43 <= y <= 117}
    fixed, deck = heads(native, axis=True, paved=True, wet=True, pier=True)
    clear = run('bridge-clear', fixed, mask, deck=deck)
    filled = {p: (sand, 0, 0) for p in mask} | fixed
    result = run('bridge-sand', filled, mask, deck=deck)
    assert any(315 <= result[p][0] <= 326 for p in deck)
    for p, (tile, sub, z) in clear.items():
        expected = (sand, 0, z) if p in mask and not tile else (tile, sub, z)
        assert result[p] == expected, ('bridge', p, result[p], expected)
    print(f'PASS {calls} applications covering {len(paints)} floor images, markers, holes, repeat, undo and bridge decks.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cli', type=Path, required=True)
    parser.add_argument('--assets', type=Path, required=True)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='FA2sp painted ') as temp:
        exercise(args, Path(temp))
