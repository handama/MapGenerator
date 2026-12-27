"""Compare two Windows Release CLIs on the recorded paving maps, without stage files.

Each pair starts together on two distinct logical CPUs. Choose different physical
cores of the same type. Swap their roles for the next pair. No retries, no
filtering of slow jobs. Output hashes can be checked against the audited maps.
"""
import argparse
import csv
import ctypes
import hashlib
import json
import os
import subprocess
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from ctypes import wintypes as win
from pathlib import Path


MAPS = Path(__file__).resolve().parents[2] / 'docs/路网与岸崖联合求解研究/evidence/paving-full-maps.tsv'


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def process_api():
    api = ctypes.WinDLL('kernel32', use_last_error=True)
    api.OpenProcess.argtypes = [win.DWORD, win.BOOL, win.DWORD]
    api.OpenProcess.restype = win.HANDLE
    api.SetProcessAffinityMask.argtypes = [win.HANDLE, ctypes.c_size_t]
    api.GetProcessTimes.argtypes = [win.HANDLE] + [ctypes.POINTER(win.FILETIME)] * 4
    api.CloseHandle.argtypes = [win.HANDLE]
    return api


def measure(api, exe, cpu, folder, args, barrier):
    folder.mkdir(parents=True)
    artifact = folder / 'map.yrm'
    command = [exe, *args, '--out', artifact]
    env = {k: v for k, v in os.environ.items() if not k.upper().startswith('NG_')}
    log = folder / 'run.log'
    with log.open('wb') as stream:
        barrier.wait(timeout=30)
        start = time.perf_counter()
        with subprocess.Popen(command, env=env, stdout=stream, stderr=subprocess.STDOUT) as process:
            # PROCESS_SET_INFORMATION | PROCESS_QUERY_INFORMATION, on this child only.
            handle = api.OpenProcess(0x0200 | 0x0400, False, process.pid)
            if not handle:
                raise ctypes.WinError(ctypes.get_last_error())
            try:
                if not api.SetProcessAffinityMask(handle, 1 << cpu):
                    raise ctypes.WinError(ctypes.get_last_error())
                rc = process.wait()
                duration = time.perf_counter() - start
                stamps = [win.FILETIME() for _ in range(4)]
                if not api.GetProcessTimes(handle, *(ctypes.byref(t) for t in stamps)):
                    raise ctypes.WinError(ctypes.get_last_error())
            finally:
                api.CloseHandle(handle)
    ticks = sum((t.dwHighDateTime << 32) + t.dwLowDateTime for t in stamps[2:])
    lines = log.read_text(encoding='utf-8', errors='replace').splitlines()
    result = next((line.split() for line in reversed(lines) if line.startswith('RESULT ')), [])
    ok = (rc == 0 and result[:2] == ['RESULT', 'ok'] and 'disconnected=0' in result
          and 'blocked-endpoints=0' in result and artifact.is_file())
    return start, dict(logical_cpu=cpu, wall_s=round(duration, 4), cpu_s=round(ticks / 1e7, 4),
                       ok=int(ok), yrm_sha256=sha(artifact) if artifact.is_file() else '')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--before', required=True, type=Path)
    parser.add_argument('--after', required=True, type=Path)
    parser.add_argument('--cpus', nargs=2, required=True, type=int, metavar=('CPU1', 'CPU2'))
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--seed', action='append', help='restrict to one or more recorded seeds')
    parser.add_argument('--verify-hashes', action='store_true', help='require both published reference hashes')
    args = parser.parse_args()
    if os.name != 'nt' or len(set(args.cpus)) != 2 or not all(
            0 <= i < min(os.cpu_count() or 1, 8 * ctypes.sizeof(ctypes.c_size_t)) for i in args.cpus):
        parser.error('use two distinct Windows processor indices in the current group')
    with MAPS.open(encoding='utf-8-sig', newline='') as stream:
        rows = [r for r in csv.DictReader(stream, delimiter='\t') if not args.seed or r['seed'] in args.seed]
    if not rows or (args.seed and set(args.seed) != {r['seed'] for r in rows}):
        parser.error('unknown seed')
    versions = {'before': args.before.resolve(), 'after': args.after.resolve()}
    metadata = dict(executables={k: sha(v) for k, v in versions.items()}, inputs=sha(MAPS),
                    seeds=[r['seed'] for r in rows], cpus=args.cpus, check_hashes=args.verify_hashes)
    api = process_api()
    out = args.out.resolve()
    out.mkdir(parents=True)
    (out / 'run.json').write_text(json.dumps(metadata, indent=2) + '\n', encoding='utf-8')
    failures = []
    with ThreadPoolExecutor(max_workers=2) as pool, (out / 'runtime.tsv').open(
            'w', newline='', encoding='utf-8') as report:
        for index, row in enumerate(rows):
            seed = row['seed']
            barrier = threading.Barrier(2)
            submitted = {key: pool.submit(measure, api, exe, args.cpus[(index+i) % 2],
                                          out / seed / key, row['args'].split(), barrier)
                         for i, (key, exe) in enumerate(versions.items())}
            data = {'seed': seed}
            starts = []
            for key, task in submitted.items():
                start, metrics = task.result()
                starts.append(start)
                data.update((key + '_' + k, v) for k, v in metrics.items())
                if not metrics['ok'] or (args.verify_hashes and metrics['yrm_sha256'] != row[key + '_sha256']):
                    failures.append((seed, key))
            data['start_gap_ms'] = round(abs(starts[0] - starts[1]) * 1000, 3)
            if not index:
                writer = csv.DictWriter(report, fieldnames=list(data), delimiter='\t', lineterminator='\n')
                writer.writeheader()
            writer.writerow(data)
            report.flush()
            print(index + 1, '/', len(rows), seed, data['before_wall_s'], data['after_wall_s'], flush=True)
    if failures:
        raise SystemExit(f'Failed map or hash verification: {failures}')


if __name__ == '__main__':
    main()
