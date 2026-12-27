"""Freeze one production paving window and replay it through the shared entry.

For each case the same binary records a window (NG_FREEZE_WINDOW), then
replays it from the recorded request (NG_REPLAY_WINDOW). A replay must report
state=match and outcome=match with exit code 0. Corrupting the recorded
outcome must report a mismatch with exit code 3.
"""
import argparse
import csv
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]

# Original 200x200 eight-player runs. Keep all controls here so the
# regression also works without the ignored batch results or pinned_run.py.
FIELDS = 'water connectivity veg slopes roads highways surface-density wetness terrain-wave tech'.split()
CASES = {
    394109585: ('5:265,152:275,142:66', 'archipelago', (51, 60, 70, 43, 45, 47, 42, 76, 92, 1)),
    434924067: ('4:301,159:310,159:184', 'team-continent', (59, 68, 11, 59, 80, 31, 29, 81, 40, 1)),
    1262938059: ('23:291,225:302,235:653', 'inland', (36, 27, 82, 25, 80, 28, 84, 37, 81, 1)),
    1882589419: ('9:86,235:92,245:139', 'archipelago', (75, 51, 55, 52, 19, 18, 63, 45, 89, 0)),
    # Exercise the failed CourseStart path even when the old arc
    # connects directly. Check the recovered chain after withdrawal.
    154328321: ('6:128,246:145,235:350', 'inland', (95, 59, 17, 50, 42, 22, 72, 81, 63, 0)),
}

# The transport planner changes the physical guide set. Keep the legacy
# selectors above for its predecessor. Bind current tests to fixed directed
# sockets, including a complete search at the limit and a withdrawn span.
TRANSPORT_PORTS = {
    394109585: '5:182,113:185,120:152',
    434924067: '2:311,169:327,180:36',
    1262938059: '17:202,276:206,271:175',
    1882589419: '3:328,163:338,173:49',
    154328321: '2:105,115:110,115:132',
}
# Recessed ledges alter the source contours on this map. Keep a fixed
# failed span and assert reconnection to its original end from an earlier port.
FRAME_PORTS = {**TRANSPORT_PORTS, 154328321: '3:321,206:323,217:189'}


def command(args, seed):
    _, land, settings = CASES[seed]
    cmd = [args.exe.resolve(), '--ini', args.ini.resolve(), '--tiles', args.tiles.resolve(),
           '--width', 200, '--height', 200, '--land', land, '--theater', 'temperate',
           '--user-seed', seed, '--symmetry', '--progress', '--cliffs', 100, '--ore', 50,
           '--players', 8, '--start-area', 800]
    for key, value in zip(FIELDS, settings, strict=True):
        cmd.extend(['--' + key, value])
    for key, path in [('fa2-root', args.fa2_root), ('game-root', args.game_root)]:
        if path:
            cmd.extend(['--' + key, path.resolve()])
    return list(map(str, cmd))


def check_selection(folder, seed, manifest):
    """A reproducible failed window is only useful when its arc is recovered."""
    with (folder / 'record/stages/native-selection-diagnostics.tsv').open(encoding='utf-8-sig') as f:
        windows = list(csv.DictReader(f, delimiter='\t'))
    for row in windows:
        allowance = int(row['allowance'])
        if allowance not in (640, 5000) or not 0 <= int(row['used']) <= allowance:
            raise AssertionError(f"{seed} wrong window budget at {row['window_serial']}")
        if int(row['estimates_frozen']) and not (
                int(row['reverse_settled']) >= allowance and int(row['invalidated_returns']) > 0
                and int(row['attachment_changes']) > 0):
            raise AssertionError(f"{seed} estimates stopped early at {row['window_serial']}")

    def port(row, prefix):
        return row[prefix + '-x'], row[prefix + '-y']

    contour = [row for row in windows if row['contour'] == manifest['contour']]
    # Curve scheduling may change the global serial without changing
    # either socket. Only accept an unambiguous occurrence and bind
    # replay to its actual serial, state digest and complete outcome.
    occurrences = [i for i, row in enumerate(contour)
                   if port(row, 'start') == tuple(manifest['entry'].split('\t'))
                   and port(row, 'goal') == tuple(manifest['exit'].split('\t'))]
    if len(occurrences) != 1:
        raise AssertionError(f'{seed} expected a unique directed socket pair, got {occurrences}')
    i, = occurrences
    current = contour[i]
    if current['window_serial'] != manifest['serial']:
        raise AssertionError(f'{seed} selection does not match the recorded ports')
    if manifest['outcome'] == 'ok' and current['outcome'] == 'connected':
        return
    if seed != 154328321 or manifest['outcome'] != 'failed' or current['outcome'] != 'unresolved':
        raise AssertionError(f'{seed} expected the recorded window to connect')
    # The failing request was preceded by two short connected spans.
    # An earlier port becomes the start of the new chain after withdrawal.
    earlier = {port(row, 'start') for row in contour[:i] if row['outcome'] == 'connected'}
    earlier.discard(port(current, 'start'))
    end = None
    for row in contour[i+1:]:
        if row['outcome'] != 'connected':
            continue
        start = port(row, 'start')
        if (end is None and start not in earlier) or (end is not None and start != end):
            break
        end = port(row, 'goal')
        if end == port(current, 'goal'):
            print(f"PASS {seed} earlier port reconnected to {end} at window {row['window_serial']}", flush=True)
            return
    raise AssertionError(f'{seed} no recovered chain to the failed window exit')


def verify(args, root, seed, negative):
    ports = CASES[seed][0] if args.legacy_ports else (
        TRANSPORT_PORTS if args.transport_ports else FRAME_PORTS)[seed]
    selector, original_serial = ports.rsplit(':', 1)
    folder = root / str(seed)
    folder.mkdir()
    frozen = folder / 'frozen'

    def run(name, env, rc):
        output = folder / name
        output.mkdir()
        cmd = command(args, seed) + ['--stages', name + '/stages', '--out', name + '/map.yrm']
        environ = {k: v for k, v in os.environ.items() if k not in
                   ('NG_REPLAY_WINDOW', 'NG_FREEZE_WINDOW', 'NG_FREEZE_DIR')}
        path = output / 'run.log'
        with path.open('wb') as log:
            process = subprocess.run(cmd, cwd=folder, env={**environ, **env},
                                     stdout=log, stderr=subprocess.STDOUT, timeout=300)
        if process.returncode != rc:
            raise AssertionError(f'{seed} {name} returned {process.returncode}, expected {rc}. See {path}')
        return path.read_text(encoding='utf-8', errors='replace')

    text = run('record', {'NG_FREEZE_WINDOW': selector, 'NG_FREEZE_DIR': 'frozen',
                          'NG_SELECT_DIAG': '1'}, 0)
    if 'RESULT ok ' not in text or not (folder / 'record/map.yrm').is_file():
        raise AssertionError(f'{seed} record did not publish the whole map')
    manifest = dict(line.split('\t', 1) for line in (frozen / 'manifest.txt').read_text().splitlines())
    fields = [manifest['contour'], manifest['entry'].replace('\t', ','),
              manifest['exit'].replace('\t', ',')]
    if manifest['version'] != '2' or ':'.join(fields) != selector:
        raise AssertionError(f'{seed} wrong recorded request {fields}')
    if seed == 154328321 and manifest['outcome'] != 'failed':
        raise AssertionError(f'{seed} missing withdrawal control')
    check_selection(folder, seed, manifest)
    if original_serial != manifest['serial']:
        print(f"INFO {seed} global serial {original_serial} -> {manifest['serial']}, unique pair", flush=True)
    text = run('replay', {'NG_REPLAY_WINDOW': 'frozen'}, 0)
    if 'REPLAY result=match state=match outcome=match ' not in text:
        raise AssertionError(f'{seed} replay did not match')
    print(f'PASS {seed} window={selector} outcome={manifest["outcome"]} published and replayed', flush=True)
    if negative:
        # Flip a real flag directly next to the former padding. The v2
        # result is entirely significant, including these two flags.
        bad = folder / 'corrupt'
        shutil.copytree(frozen, bad)
        expected = bad / 'expected-selection.bin'
        data = bytearray(expected.read_bytes())
        size = int.from_bytes(data[1:9], 'little')
        data[9+size+16+16+16+1] ^= 1  # entry, tail, first run, singleHeading, allOffsets
        expected.write_bytes(data)
        text = run('negative', {'NG_REPLAY_WINDOW': 'corrupt'}, 3)
        if 'REPLAY result=mismatch state=match outcome=mismatch ' not in text:
            raise AssertionError(f'{seed} did not detect a corrupted outcome')
        print(f'PASS {seed} corrupted allOffsets rejected', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, default=ROOT / 'Release/Batch20261224Fix/frozen-window-replay')
    parser.add_argument('--exe', type=Path, default=ROOT / 'Release/NewGenerator/Win32/Release/NewGeneratorCli.exe')
    parser.add_argument('--ini', type=Path, default=ROOT / '相关INI/temperatmd.ini')
    parser.add_argument('--tiles', type=Path, default=ROOT.parent / 'Release/MapGenerator-master/Tile资源/温和')
    parser.add_argument('--fa2-root', type=Path, default=ROOT.parent / 'Release')
    parser.add_argument('--game-root', type=Path)
    archived = parser.add_mutually_exclusive_group()
    archived.add_argument('--legacy-ports', action='store_true', help='use the pre-transport guide set')
    archived.add_argument('--transport-ports', action='store_true', help='use the original transport guide set')
    parser.add_argument('--seed', type=int, choices=CASES, action='append')
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    root = Path(tempfile.mkdtemp(prefix='windows-', dir=args.out.resolve()))
    print(root, flush=True)
    for i, seed in enumerate(dict.fromkeys(args.seed or CASES)):
        verify(args, root, seed, negative=i == 0)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
