"""Verify the complete road, cliff and elevated wooden bridge delivery."""
from pathlib import Path
import argparse
import hashlib
import json
import re
import struct
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
QA = ROOT / 'MapGenerator/Release/TrailCliffWoodBridgeQA'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read(path):
    data = path.read_bytes()
    if data.startswith((b'\xff\xfe', b'\xfe\xff')):
        return data.decode('utf-16')
    for encoding in ('utf-8-sig', 'gb18030'):
        try:
            return data.decode(encoding)
        except UnicodeDecodeError:
            pass
    raise ValueError(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--installed', action='store_true')
    args = parser.parse_args()
    sources = json.loads(read(QA / 'sources.sha256.json'))
    assert all(digest(ROOT / path) == value for path, value in sources.items()), 'Native sources changed after validation'
    built = dict(line.split(':', 1) for line in read(ROOT / 'MapGenerator/Release/TerrainQuality/sources.sha256').splitlines())
    assert all(built[Path(path).name].lower() == value for path, value in sources.items()), 'Terrain driver does not match the validated sources'
    frozen = json.loads(read(ROOT / 'MapGenerator/Release/TrailsContourOreQA/fixtures-before.json'))
    assert all(digest(ROOT / path) == value for path, value in frozen.items()), 'A previous immutable fixture changed'
    registered = re.findall(r'run\(&TerrainTests::\w+,"(\w+)"\)', read(ROOT / 'MapGenerator/Tests/TerrainTests.cpp'))
    completed = []
    for shard in range(4):
        assert int(read(QA / f'regression-{shard}.exit')) == 0
        log = read(QA / f'regression-{shard}.log')
        assert 'Terrain tests: 0 failure(s)' in log and not re.search(r'^FAIL:', log, re.M)
        completed.extend(re.findall(r'CASE END (\w+) ', log))
    assert sorted(completed) == sorted(registered), 'Every registered terrain regression must complete exactly once'
    for name in ('explore', 'host-build', 'host-tests', 'checker-build'):
        assert int(read(QA / f'{name}.exit')) == 0, name
    fresh = re.findall(r'QA-SEED index=(\d+) seed=(\d+) size=(\d+)x(\d+) ms=(\d+) hard=(\d+) overlap=(\d+) filler=(\d+) objects-in-water=(\d+)', read(QA / 'explore.log'))
    assert len(fresh) == 4 and all(all(int(v) == 0 for v in row[5:]) for row in fresh)
    assert not re.search(r'\berror (?:C|LNK|MSB)\d+', read(QA / 'host-build.log'), re.I)
    host = ET.fromstring(read(QA / 'host-tests.xml'))
    assert int(host.attrib['tests']) == 31 and int(host.attrib['failures']) == int(host.attrib['errors']) == 0
    states = json.loads(read(QA / 'standalone-inputs.json'))
    assert len(states) == 7 and all(digest(ROOT / path) == value for path, value in states.items())
    reports = list((QA / 'Standalone').glob('*.json'))
    assert len(reports) == 7 and all(json.loads(read(path))['hard_errors'] == 0 for path in reports)
    wood = re.findall(r'WOOD-BRIDGE-MAP seed=(\d+) overlay-cells=(\d+) bridges=(\d+) hard=(\d+)', read(QA / 'wood-bridges.log'))
    assert len(wood) == 3 and any(int(row[1]) > 0 for row in wood) and all(int(row[3]) == 0 for row in wood)
    networks = re.findall(r'ROAD-FINAL-NETWORK seed=(\d+) junctions=(\d+) components=(\d+) largest=(\d+)/(\d+) longest=(\d+)', read(QA / 'final-maps.log'))
    assert len(networks) == 4 and all(int(row[5]) <= 9 for row in networks)
    review = json.loads(read(QA / 'Review/sources.json'))
    assert review['whole_maps'] == 3 and review['missing_assets'] == []
    assert all(digest(ROOT / item['path']) == item['sha256'] for item in review['sources'])
    assert (QA / 'Review/cliff-comparison.png').exists()
    assert not subprocess.run(['git', '-C', str(ROOT / 'FA2pp'), 'status', '--porcelain'], capture_output=True, check=True).stdout.strip()
    stage = ROOT / 'Release/RMGTrailCliffWoodVerified'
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
    result = {'status': 'passed', 'registered_terrain_regressions': len(completed), 'fresh_maps': fresh,
              'host_tests': 31, 'standalone_reports': len(reports), 'road_networks': networks,
              'natural_wood_maps': wood, 'framework_maps': 3, 'missing_assets': [], 'source_hashes': sources,
              'verified_files': files, 'installation': installation}
    (QA / ('delivery-validation.json' if args.installed else 'preflight-validation.json')).write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps({key: result[key] for key in ('status', 'registered_terrain_regressions', 'host_tests', 'standalone_reports', 'framework_maps')}))


if __name__ == '__main__':
    main()
