"""Verify independent lighting and moisture controls on one fixed temperate surface."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys

from VerifyDryCliffs import require
from VerifyFinishing import rows, verify


def sample(args, time, wetness):
    directory = args.out / (time if wetness == 100 else 'dry')
    directory.mkdir(parents=True, exist_ok=True)
    yrm, d = directory / 'map.yrm', directory / 'stages'
    subprocess.run([args.cli, '--ini', args.ini, '--tiles', args.tiles, '--out', yrm, '--stages', d,
                    '--seed', '12', '--width', '86', '--height', '92', '--water', '0', '--cliffs', '0',
                    '--surface-density', '80', '--veg', '36', '--time', time, '--wetness', str(wetness)],
                   check=True)
    report = directory / 'audit.json'
    subprocess.run([sys.executable, '-B', Path(__file__).resolve().parents[2] / 'Tools/CheckTerrain.py',
                    yrm, '--report', report, '--ini-dir', args.ini.parent, '--tile-dir', args.tiles], check=True)
    require(json.loads(report.read_text(encoding='utf-8'))['hard_errors']==0, f'{directory}: terrain errors')
    verify(d, args.ini, args.tiles, yrm)
    light, = rows(d,'lighting')
    require(light['time']==time, f'{directory}: explicit time ignored')
    raw = yrm.read_bytes()
    block, = re.findall(rb'(?ms)^\[Lighting\]\r?\n.*?(?=^\[|\Z)', raw)
    dark = sum(row['material']=='1' for row in rows(d,'surface-cover'))
    preview, = re.findall(rb'(?ms)^\[PreviewPack\]\r?\n.*?(?=^\[)', raw)
    # Time affects the lit preview, the export comment and the file digest.
    payload = raw.split(b'[Digest]', 1)[0].replace(block, b'').replace(preview, b'')
    payload = payload.replace(b' Time=' + time.encode() + b' ', b' Time=* ')
    return block, hashlib.sha256(payload).hexdigest(), dark, preview


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for option in ('cli','ini','tiles','out'):
        parser.add_argument('--'+option, type=Path, required=True)
    args = parser.parse_args()
    lit = [sample(args, time, 100) for time in ('morning','afternoon','dusk','night')]
    require(len({r[0] for r in lit})==4 and len({r[1] for r in lit})==1, 'time changed objects or terrain')
    require(len({r[3] for r in lit}) == 4, 'preview did not follow map lighting')
    block, _, dry, _ = sample(args, 'afternoon', 0)
    require(lit[1][0] == block and lit[1][2] > dry, 'moisture controls or lighting coupled')
    print(f'PASS four distinct times, distinct previews, common non-lighting SHA256 {lit[0][1]}, dark cells {dry} -> {lit[1][2]}')


if __name__=='__main__':
    main()
