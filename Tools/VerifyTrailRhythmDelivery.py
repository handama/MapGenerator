"""Verify sources, complete-map checks, regressions and the installed x86 build."""
from pathlib import Path
import argparse
import hashlib
import json
import re
import struct
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
QA = ROOT / 'MapGenerator/Release/TrailRhythmBridgeCliffQA'
STAGE = ROOT / 'Release/RMGTrailRhythmVerified'


def read(path):
    data = path.read_bytes()
    return data.decode('utf-16' if data.startswith((b'\xff\xfe', b'\xfe\xff')) else 'utf-8-sig', errors='replace')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--installed', action='store_true')
    args = parser.parse_args()
    sources = json.loads(read(QA / 'sources.sha256.json'))
    fixtures = json.loads(read(QA / 'fixture-hashes.json'))
    for records in (sources, fixtures):
        assert all(digest(ROOT / p) == h for p, h in records.items()), 'Validated inputs changed'
    built = dict(line.split(':', 1) for line in read(ROOT / 'MapGenerator/Release/TerrainQuality/sources.sha256').splitlines())
    for p, h in sources.items():
        if p.startswith('MapGenerator/MapGenerator/') or p == 'MapGenerator/Tests/TerrainTests.cpp':
            assert built[Path(p).name].lower() == h, p
    registered = re.findall(r'run\(&TerrainTests::\w+,"(\w+)"\)', read(ROOT / 'MapGenerator/Tests/TerrainTests.cpp'))
    completed, logs = [], []
    for shard in range(4):
        assert int(read(QA / f'regression-{shard}.exit')) == 0, shard
        log = read(QA / f'regression-{shard}.log')
        assert 'Terrain tests: 0 failure(s)' in log and not re.search(r'^FAIL:', log, re.M)
        completed.extend(re.findall(r'CASE END (\w+) ', log))
        logs.append(log)
    assert sorted(completed) == sorted(registered), 'Every registered regression must finish exactly once'
    for name in ('explore-current', 'host-build', 'host-tests', 'checker-build'):
        assert int(read(QA / f'{name}.exit')) == 0, name
    fresh = re.findall(r'QA-SEED index=(\d+) seed=(\d+) size=(\d+)x(\d+) ms=(\d+) hard=(\d+) overlap=(\d+) filler=(\d+) objects-in-water=(\d+)', read(QA / 'explore-current.log'))
    assert len(fresh) == 4 and all(all(int(v) == 0 for v in row[5:]) for row in fresh)
    assert not re.search(r'\berror (?:C|LNK|MSB)\d+', read(QA / 'host-build.log'), re.I)
    host = ET.fromstring(read(QA / 'host-tests.xml'))
    assert int(host.attrib['tests']) == 31 and int(host.attrib['failures']) == int(host.attrib['errors']) == 0
    log = '\n'.join(logs)
    assert 'DIRECT-BRIDGE-REFERENCE accepted=16 low=8 high=8 left=8 right=8' in log
    assert 'HIGH-BRIDGE-BENEFIT gorge-half-length=8 bridges=0' in log
    assert re.search(r'HIGH-BRIDGE-BENEFIT gorge-half-length=28 bridges=[1-9]', log)
    assert 'BRIDGE-PASSING-REPLAY reached=1' in log
    inputs = json.loads(read(QA / 'standalone-inputs.json'))
    assert len(inputs) >= 12 and all(digest(ROOT / p) == h for p, h in inputs.items())
    reports = list((QA / 'Standalone').glob('*.json'))
    assert len(reports) == len(inputs) and all(json.loads(read(p))['hard_errors'] == 0 for p in reports)
    negatives = list(QA.glob('*-shore-negative.json'))
    assert len(negatives) == 4 and all(any(i['code'] == 'road_shore_reservation' for i in json.loads(read(p))['issues']) for p in negatives)
    rhythm = json.loads(read(QA / 'road-rhythm.json'))
    assert rhythm['BeforeMaps/167676062']['consecutive_identical'] >= 6
    assert all(v['max_same_tile_in_16_cells'] <= 3 and v['repeating_windows'] == 0 for k, v in rhythm.items() if k.startswith('Maps/'))
    review = json.loads(read(QA / 'Review/sources.json'))
    assert review['whole_maps'] == 3 and review['missing_assets'] == []
    assert all(digest(ROOT / p) == h for p, h in review['sources'].items())
    assert json.loads(read(ROOT / 'MapGenerator/Release/AutonomousTerrainQA/review-summary.json'))['hard_errors'] == 0
    assert not subprocess.run(['git', '-C', str(ROOT / 'FA2pp'), 'status', '--porcelain'], capture_output=True, check=True).stdout.strip()
    files = {name: digest(STAGE / name) for name in ('FA2sp.dll', 'FA2sp.pdb', 'FA2sp.UnitTest.dll', 'FA2sp.UnitTest.pdb')}
    for name in ('FA2sp.dll', 'FA2sp.UnitTest.dll'):
        data = (STAGE / name).read_bytes()
        pe = struct.unpack_from('<I', data, 60)[0]
        assert data[pe:pe+4] == b'PE\0\0' and struct.unpack_from('<H', data, pe+4)[0] == 0x14c
    assert digest(ROOT / 'Supplementary/FA2sp.UnitTest.dll') == files['FA2sp.UnitTest.dll']
    installation = None
    if args.installed:
        installation = json.loads(read(QA / 'installation.json'))
        for item in installation['files']:
            assert digest(ROOT / 'Release' / item['file']) == files[item['file']] == item['after'].lower()
            assert digest(Path(installation['backup']) / item['file']) == item['before'].lower()
    result = {'status': 'passed', 'terrain_regressions': len(completed), 'host_tests': 31,
              'fresh_maps': fresh, 'independent_reports': len(reports), 'framework_maps': 3,
              'road_rhythm': rhythm, 'verified_files': files, 'installation': installation}
    (QA / ('delivery-validation.json' if args.installed else 'preflight-validation.json')).write_text(json.dumps(result, indent=2)+'\n', encoding='utf-8')
    print(json.dumps({k: result[k] for k in ('status', 'terrain_regressions', 'host_tests', 'independent_reports', 'framework_maps')}))


if __name__ == '__main__':
    main()
