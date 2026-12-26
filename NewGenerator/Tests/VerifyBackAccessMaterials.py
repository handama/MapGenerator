"""Exercise the temperate material catalogue and mode-2 overlay rules in a private fixture."""
import argparse
import configparser
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile

from VerifyDryCliffs import require, theater_tiles
from VerifyPathCurves import instrumented_cli


ROOT = Path(__file__).resolve().parents[2]
PROBE = r"""
#include "TerrainRules/CliffRules.h"
#include <iostream>
int wmain(int argc, wchar_t** argv) {
    if (argc != 3) return 2;
    try {
        const auto rules = NewGenerator::CliffRules::Load(argv[1], argv[2], false, false, false, {});
        const auto tile = rules.BackAccessTile();
        const auto& backs = rules.CliffBacks();
        std::cout << tile << ' ' << (tile && rules.IsFlatGround(tile, 0)) << ' '
                  << backs.Converts(0) << backs.Converts(11) << backs.Converts(14, 0)
                  << backs.Converts(14, 1) << backs.Converts(0, 2) << backs.Converts(11, 3)
                  << backs.Converts(14, 4) << '\n';
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
"""


def verify(args, directory):
    exe = instrumented_cli(directory / 'build', args.cli, 'Main.cpp', PROBE)
    ini = directory / 'temperatmd.ini'
    shutil.copyfile(args.ini, ini)
    config = configparser.ConfigParser(interpolation=None, strict=False, inline_comment_prefixes=(';',))
    config.read(ini, encoding='latin-1')
    sections = {int(s[7:]): s for s in config.sections() if s.lower().startswith('tileset')}

    def filename(group, index):
        key = config.getint('General', group)
        return config.get(sections[key], 'FileName').lower() + f'{index:02}.tem'

    def copy_family(group):
        for slot in range(1, len(theater_tiles(ini, group)) + 1):
            name = filename(group, slot)
            shutil.copyfile(args.tiles / name, directory / name)

    def write_frame(path, height, terrain, slope):
        # Only the TMP header, subcell offset and metadata read by the catalogue.
        path.write_bytes(struct.pack('<5I40x3B', 1, 1, 0, 0, 20, height, terrain, slope))

    def expect(name, group, mode=2):
        overlay = ('[OverlayTypes]\n0=DEFAULT\n3=TILE\n4=ORE\n5=WALL\n6=TRACK\n'
                   '[TILE]\nNoUseTileLandType=no\n[ORE]\nTiberium=yes\nNoUseTileLandType=no\n'
                   '[WALL]\nLand=Wall\nNoUseTileLandType=no\n'
                   '[TRACK]\nLand=Railroad\nNoUseTileLandType=no\n')
        general = '[General]\n' + (f'CliffBackImpassability={mode}\n' if mode is not None else '')
        (directory / 'rulesmd.ini').write_text(general + overlay, encoding='ascii')
        actual = subprocess.check_output([exe, ini, directory], text=True).strip()
        tile = theater_tiles(ini, group).start if group else 0
        flags = '1010011' if mode in (2, 258, -254) else '0000000'
        expected = f'{tile} {int(bool(group))} {flags}'
        require(actual == expected, f'{name}: got {actual}, expected {expected}')
        print(f'PASS {name} tile={tile} mode={mode} conversions={flags}')

    copy_family('CliffSet')
    reserve = directory / filename('MiscPaveTile', 1)
    expect('missing', None)
    for name, values in [('water', (0, 9, 0)), ('beach', (0, 10, 0)), ('clear', (0, 13, 0)),
                         ('ice', (0, 1, 0)), ('slope', (0, 11, 1)), ('raised', (1, 11, 0))]:
        write_frame(reserve, *values)
        expect(name, None)
    write_frame(reserve, 0, 11, 0)
    expect('last resort', 'MiscPaveTile')
    copy_family('SandTile')
    expect('missing transitions', 'MiscPaveTile')
    copy_family('ClearToSandLat')
    for mode in (None, 0, 1, 2, 3, 258, -254):
        expect('natural sand preferred', 'SandTile', mode)
    write_frame(directory / filename('ClearToSandLat', 16), 0, 13, 0)
    expect('one unsafe LAT', 'MiscPaveTile')
    copy_family('GreenTile')
    copy_family('ClearToGreenLat')
    expect('another safe ordinary ground preferred', 'GreenTile')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cli', type=Path, default=ROOT / 'Release/NewGenerator/Win32/Release/NewGeneratorCli.exe')
    parser.add_argument('--ini', type=Path, default=ROOT / '相关INI/temperatmd.ini')
    parser.add_argument('--tiles', type=Path, default=ROOT.parent / 'Release/MapGenerator-master/Tile资源/温和')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='back-material-') as temp:
        verify(args, Path(temp))
