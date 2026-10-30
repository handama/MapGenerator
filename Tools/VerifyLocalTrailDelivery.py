"""Verify the local trail, compact cliff and water-crossing wood bridge delivery."""
from pathlib import Path
import argparse
import configparser
import hashlib
import json
import re
import struct
import subprocess
import xml.etree.ElementTree as ET

from VerifyTrailCliffWoodDelivery import ROOT, digest, read

QA = ROOT / 'MapGenerator/Release/LocalTrailDetailQA'


def bridge_roads(path, starts, ini):
    rows = {tuple(v[:2]): v[2:] for v in (list(map(int, line.split())) for line in read(path).splitlines()[1:])}
    first = starts[ini.getint('General', 'WoodBridgeSet')]
    water = starts[ini.getint('General', 'WaterSet')]
    roads = set()
    for key, count in (('DirtRoadCurve', 24), ('DirtRoadStraight', 66), ('DirtRoadJunction', 11), ('DirtRoadSlopes', 8)):
        base = starts[ini.getint('General', key)]
        roads.update(range(base, base+count))
    missing, heads, wet = [], 0, 0
    landings = {0: (-1, 2), 2: (2, 2), 3: (2, -1), 5: (2, 2)}
    for (x, y), v in rows.items():
        if v[0]-first in landings and v[1] == 0:
            heads += 1
            dx, dy = landings[v[0]-first]
            upper = v[2]+(4 if v[0]-first in (2, 5) else 0)
            # A neighboring cap may be one level above/below the deck when
            # a real one-cell slope connects it to the landing. The native
            # audit separately verifies every shared surface vertex.
            if not any((n := rows.get((x+dx+ox, y+dy+oy))) and n[0] in roads
                       and abs(n[2]-upper) <= 1
                       for ox in (-1, 0, 1) for oy in (-1, 0, 1)):
                missing.append((x, y))
        if len(v) >= 8 and v[6] in (237, 238):
            wet += water <= v[0] < water+14
            for lane in (-1, 0, 1):
                n = rows[(x, y+lane) if v[6] == 237 else (x+lane, y)]
                assert n[2] == v[2] and n[3] == 0, f'Three-lane clearance: {path} {(x,y)}'
    return {'heads': heads, 'missing': missing, 'water_cells': wet}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--installed', action='store_true')
    args = parser.parse_args()
    sources = json.loads(read(QA / 'sources.sha256.json'))
    assert all(digest(ROOT / path) == value for path, value in sources.items()), 'Validated sources changed'
    built = dict(line.split(':', 1) for line in read(ROOT / 'MapGenerator/Release/TerrainQuality/sources.sha256').splitlines())
    for path, value in sources.items():
        if path.startswith('MapGenerator/MapGenerator/') or path == 'MapGenerator/Tests/TerrainTests.cpp':
            assert built[Path(path).name].lower() == value, path
    for manifest in (QA / 'fixture-hashes.json', ROOT / 'MapGenerator/Release/TrailsContourOreQA/fixtures-before.json'):
        assert all(digest(ROOT / path) == value for path, value in json.loads(read(manifest)).items()), manifest
    registered = re.findall(r'run\(&TerrainTests::\w+,"(\w+)"\)', read(ROOT / 'MapGenerator/Tests/TerrainTests.cpp'))
    completed, logs = [], []
    for shard in range(4):
        assert int(read(QA / f'regression-{shard}.exit')) == 0
        log = read(QA / f'regression-{shard}.log')
        assert 'Terrain tests: 0 failure(s)' in log and not re.search(r'^FAIL:', log, re.M)
        completed.extend(re.findall(r'CASE END (\w+) ', log))
        logs.append(log)
    assert sorted(completed) == sorted(registered), 'Every registered terrain regression must finish exactly once'
    log = '\n'.join(logs)
    for name in ('explore', 'host-build', 'host-tests', 'checker-build'):
        assert int(read(QA / f'{name}.exit')) == 0, name
    fresh = re.findall(r'QA-SEED index=(\d+) seed=(\d+) size=(\d+)x(\d+) ms=(\d+) hard=(\d+) overlap=(\d+) filler=(\d+) objects-in-water=(\d+)', read(QA / 'explore.log'))
    assert len(fresh) == 4 and all(all(int(v) == 0 for v in row[5:]) for row in fresh)
    assert not re.search(r'\berror (?:C|LNK|MSB)\d+', read(QA / 'host-build.log'), re.I)
    host = ET.fromstring(read(QA / 'host-tests.xml'))
    assert int(host.attrib['tests']) == 31 and int(host.attrib['failures']) == int(host.attrib['errors']) == 0
    states = json.loads(read(QA / 'standalone-inputs.json'))
    assert len(states) >= 10 and all(digest(ROOT / path) == value for path, value in states.items())
    reports = list((QA / 'Standalone').glob('*.json'))
    assert len(reports) == len(states) and all(json.loads(read(path))['hard_errors'] == 0 for path in reports)
    replay = json.loads(read(QA / 'frozen-replay.json'))
    assert len(replay) == 3
    assert sorted(item['status'] for item in replay) == ['protected_rejection', 'repaired', 'repaired']
    for item in replay:
        assert digest(ROOT / item['input']) == item['sha256']
        expected = 7 if item['status'] == 'protected_rejection' else 0
        assert item['hard_errors'] == expected == json.loads(read(ROOT / item['report']))['hard_errors']
        assert item['protected_cells'] > 0
        def rows(path):
            return {tuple(v[:2]): v[2:] for v in (list(map(int, line.split())) for line in read(path).splitlines()[1:])}
        original = rows(ROOT / item['input'])
        fixed = rows(QA / 'FrozenReplay' / Path(item['input']).name)
        locked = {at: value for at, value in original.items() if value[4]}
        assert len(locked) == item['protected_cells']
        assert all(fixed[at][:4] == value[:4] and fixed[at][4] for at, value in locked.items())
        if item['status'] == 'protected_rejection':
            assert all(fixed[at][:4] == value[:4] for at, value in original.items())
    ini_path = next(p / 'temperatmd.ini' for p in (ROOT / 'MapGenerator').iterdir() if (p / 'temperatmd.ini').exists())
    ini = configparser.ConfigParser(strict=False, interpolation=None, inline_comment_prefixes=(';',))
    ini.read(ini_path, encoding='latin1')
    starts, count = {}, 0
    for index in range(1000):
        starts[index] = count
        count += ini.getint(f'TileSet{index:04d}', 'TilesInSet', fallback=0)
    banks = {path: bridge_roads(ROOT / path, starts, ini) for path in states if '/CliffDetails/' not in path and Path(path).name != 'wood-water.state'}
    assert all(not value['missing'] for value in banks.values()), banks
    assert any(value['water_cells'] > 0 and value['heads'] >= 2 for value in banks.values()), 'Complete crossing with both landing roads'
    lost = bridge_roads(ROOT / 'MapGenerator/Tests/Fixtures/LocalTrailDetail/73-lost-landing.state', starts, ini)
    assert len(lost['missing']) == 1, 'Original missing-approach counterexample must remain detectable'
    local = re.findall(r'ROAD-LOCAL-COMPARE seed=(\d+) parallel=(\d+)/(\d+) nearby=(\d+)/(\d+) peak=(\d+)/(\d+) images=(\d+)/(\d+)', log)
    assert len(local) == 4 and sum(int(v[2]) for v in local) < sum(int(v[1]) for v in local)*.7
    assert sum(int(v[6]) for v in local) <= sum(int(v[5]) for v in local)
    motifs = re.findall(r'CLIFF-DETAIL fixture=(\d+) blocks=(\d+) reach=(\d+) hard=(\d+)', log)
    assert len(motifs) == 5 and all(4 <= int(v[1]) <= 8 and int(v[3]) == 0 for v in motifs)
    review = json.loads(read(QA / 'Review/sources.json'))
    assert review['whole_maps'] == 3 and review['missing_assets'] == []
    assert all(digest(ROOT / item['path']) == item['sha256'] for item in review['sources'])
    assert all((QA / 'Review' / name).exists() for name in ('cliff-comparison.png', 'compact-cliff-motifs.png', 'wood-bridge-detail.png'))
    for folder in ('Maps', 'WaterMaps', 'Exploration'):
        assert json.loads(read(QA / folder / 'review-summary.json'))['hard_errors'] == 0
    assert not subprocess.run(['git', '-C', str(ROOT / 'FA2pp'), 'status', '--porcelain'], capture_output=True, check=True).stdout.strip()
    stage = ROOT / 'Release/RMGLocalTrailVerified'
    files = {name: digest(stage / name) for name in ('FA2sp.dll', 'FA2sp.pdb', 'FA2sp.UnitTest.dll', 'FA2sp.UnitTest.pdb')}
    for name in ('FA2sp.dll', 'FA2sp.UnitTest.dll'):
        data = (stage / name).read_bytes()
        pe = struct.unpack_from('<I', data, 60)[0]
        assert data[pe:pe+4] == b'PE\0\0' and struct.unpack_from('<H', data, pe+4)[0] == 0x14c
    assert digest(ROOT / 'Supplementary/FA2sp.UnitTest.dll') == files['FA2sp.UnitTest.dll']
    installation = None
    if args.installed:
        installation = json.loads(read(QA / 'installation.json'))
        for item in installation['files']:
            assert digest(ROOT / 'Release' / item['file']) == files[item['file']] == item['after'].lower()
            assert digest(Path(installation['backup']) / item['file']) == item['before'].lower()
    result = {'status': 'passed', 'terrain_regressions': len(completed), 'host_tests': 31, 'fresh_maps': fresh,
              'independent_reports': len(reports), 'frozen_replay': replay, 'bridge_banks': banks, 'local_road_comparison': local,
              'cliff_motifs': motifs, 'framework_maps': 3, 'verified_files': files, 'installation': installation}
    (QA / ('delivery-validation.json' if args.installed else 'preflight-validation.json')).write_text(json.dumps(result, indent=2)+'\n', encoding='utf-8')
    print(json.dumps({k: result[k] for k in ('status', 'terrain_regressions', 'host_tests', 'independent_reports', 'framework_maps')}))


if __name__ == '__main__':
    main()
