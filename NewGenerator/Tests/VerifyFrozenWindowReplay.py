"""Freeze one production paving window and replay it through the shared entry.

For each case the same binary records a window (NG_FREEZE_WINDOW), then
replays it from the recorded request (NG_REPLAY_WINDOW). A replay must report
state=match and outcome=match with exit code 0. Corrupting the recorded
outcome must report a mismatch with exit code 3.
"""
import argparse
import pathlib
import shutil
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'Release/Batch20261224Fix/perf'))
import pinned_run  # noqa: E402

CASES = [
    (394109585, '5:265,152:275,142'),
    (434924067, '4:305,158:313,164'),
    (1262938059, '23:302,235:322,223'),
]


def label_for(seed, selector):
    return f'{seed}-{selector.replace(":", "_").replace(",", "-")}'


def read_result(frozen):
    path = frozen / 'replay-result.txt'
    if not path.exists():
        return 'no-result'
    lines = path.read_text(encoding='utf-8').splitlines()
    return lines[0].split('\t')[1] if lines else 'empty'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=pathlib.Path,
                        default=ROOT / 'Release/Batch20261224Fix/frozen-window-replay')
    args = parser.parse_args()
    failures = []
    for seed, selector in CASES:
        label = label_for(seed, selector)
        frozen = (args.out / label).resolve()
        shutil.rmtree(frozen, ignore_errors=True)
        freeze = pinned_run.run(seed, dest=str(args.out / 'run' / label), timeout=300,
                                extra_env={'NG_FREEZE_WINDOW': selector, 'NG_FREEZE_DIR': str(frozen)})
        if not (frozen / 'window-context.bin').exists():
            failures.append((label, 'freeze', 'no context'))
            print(f'{label}: freeze failed', flush=True)
            continue
        replay = pinned_run.run(seed, dest=str(args.out / 'replay' / label), timeout=300,
                                extra_env={'NG_REPLAY_WINDOW': str(frozen)})
        result = read_result(frozen)
        ok = replay['rc'] == 0 and result == 'match'
        print(f'{label}: freeze={freeze["wall"]}s replay={replay["wall"]}s rc={replay["rc"]} result={result}',
              flush=True)
        if not ok:
            failures.append((label, 'replay', f'rc={replay["rc"]} result={result}'))

    seed, selector = CASES[0]
    label = f'{seed}-corrupt'
    frozen = (args.out / label).resolve()
    shutil.rmtree(frozen, ignore_errors=True)
    shutil.copytree(args.out / label_for(seed, selector), frozen)
    expected = frozen / 'expected-selection.bin'
    data = bytearray(expected.read_bytes())
    data[0] ^= 0xFF
    expected.write_bytes(bytes(data))
    replay = pinned_run.run(seed, dest=str(args.out / 'replay' / label), timeout=300,
                            extra_env={'NG_REPLAY_WINDOW': str(frozen)})
    result = read_result(frozen)
    ok = replay['rc'] == 3 and result == 'mismatch'
    print(f'{label}: rc={replay["rc"]} result={result}', flush=True)
    if not ok:
        failures.append((label, 'negative-control', f'rc={replay["rc"]} result={result}'))

    if failures:
        for item in failures:
            print('FAIL', item)
        return 1
    print('frozen window replay OK')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
