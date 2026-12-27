"""Local approach, ordering, detour, nested bank and terrace regressions.

Build variants by translating real projected approach footprints. Check the
production temporary occupancy at every depth against an independent exact
assignment over the small fixture. Arms of one curve may meet on a short mate.
"""
import argparse
import csv
import itertools
import json
import random
import subprocess
import time
import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZipFile

from VerifyCurveArchitecture import compiler_environment

SRC = Path(__file__).resolve().parents[1]


def templates():
    # The frozen fixture records linear subcell indices in a width-400 map.
    archive = SRC.parent / 'docs/路网与岸崖联合求解研究/evidence/port-windows.zip'
    shapes = {}
    with ZipFile(archive) as data:
        names = sorted((p for p in data.namelist() if p.startswith('seats-')),
                       key=lambda p: int(Path(p).stem.split('-')[1]))
        for name in names:
            values = iter(map(int, data.read(name).split()))
            for slot in range(next(values)):
                options = set()
                for _ in range(next(values)):
                    live, n = next(values), next(values)
                    cells = frozenset(next(values) for _ in range(n))
                    if live:
                        options.add(cells)
                # An option containing another one never adds a way to
                # avoid occupancy. Keep all incomparable alternatives.
                options = [p for p in options if not any(q < p for q in options)]
                if len(options) < 2:
                    continue
                anchor = min(frozenset.intersection(*options) or frozenset.union(*options))
                rows = tuple(sorted(tuple(sorted((p % 400 - anchor % 400, p // 400 - anchor // 400)
                                                 for p in opt)) for opt in options))
                shapes.setdefault(rows, (name, slot))
            if next(values, None) is not None:
                raise ValueError(f'unread rows in {name}')
    if len(names) != 30 or len(shapes) < 2:
        raise ValueError('missing physical approach examples')
    return list(shapes)


def assignment(ports, occupied):
    # Deliberately enumerate combinations in input order. No production
    # masks, filtering, component projection or search budget are used.
    selected = []

    def visit(i):
        if i == len(ports):
            return True
        owner, alternatives = ports[i]
        for option in alternatives:
            if occupied.isdisjoint(option) and all(
                    a == owner or option.isdisjoint(cells) for a, cells in selected):
                selected.append((owner, option))
                if visit(i + 1):
                    return True
                selected.pop()
        return False

    return visit(0)


def cases():
    def move(rows, dx, dy):
        return [frozenset((x + dx, y + dy) for x, y in row) for row in rows]

    examples = templates()
    for a, rows in enumerate(examples):
        left = move(rows, 0, 0)
        first = frozenset.union(*left)
        for b, other in enumerate(examples):
            for dx, dy in itertools.product(range(-5, 6), repeat=2):
                right = move(other, dx, dy)
                second = frozenset.union(*right)
                if first.isdisjoint(second):
                    continue
                ports = [(0, left), (1, right)]
                # The guard protects a viable set of approaches from
                # losing its last completion in this edit.
                if not assignment(ports, set()):
                    continue
                cell = min(first & second)
                for obstruction in sorted(first | second):
                    steps = [{obstruction}, {cell}]
                    yield 'translated', (a, b, dx, dy), ports, steps
                    if obstruction != cell:
                        yield 'reversed', (a, b, dx, dy), ports[::-1], steps[::-1]
                yield 'shared', (a, b, dx, dy), [(0, left), (0, right)], [{cell}]

    # No pair of these independent ports alone proves a three-way
    # shortage. At the last obstruction there are fewer lanes than ports.
    for n in range(2, 7):
        for extra in range(3):
            for turn in range(4):
                def point(i):
                    return ((i, 0), (0, i), (-i, 0), (0, -i))[turn]
                ports = [(i, [frozenset([point(j)]) for j in range(n + extra)])
                         for i in range(n)]
                steps = [{point(i)} for i in reversed(range(n - 1, n + extra))]
                yield 'bottleneck', (n, extra, turn), ports, steps
                if n <= 3:
                    # The only surviving row can be in a different word.
                    wide = [(i, [options[0]] * 64 + options[1:]) for i, options in ports]
                    yield 'multiword', (n, extra, turn), wide, steps

    # Independent stress sample. Vary three to six claims together,
    # including coincident rows, short shared mates, multiple changes
    # per push and repeated occupancy of a frame. These are abstract
    # conflicts, not an assertion that each layout is native tile art.
    rng = random.Random(0xFA2)
    for i in range(4096):
        n = 3 + i % 4
        cells = [(x, y) for x in range(4) for y in range(3)]
        ports = []
        for j in range(n):
            owner = j if i % 2 == 0 else rng.randrange(j + 1)
            choices = [frozenset(rng.sample(cells, rng.randint(1, 3)))
                       for _ in range(rng.randint(1, 4))]
            ports.append((owner, choices))
        if not assignment(ports, set()):
            continue
        steps = [set(rng.sample(cells, rng.randint(1, 3))) for _ in range(1 + i % 4)]
        yield 'mixed', (i,), ports, steps

    # Check separate components and partial rollbacks.
    for width in range(1, 6):
        ports = [(i, [frozenset({(i, j)}) for j in range(width)]) for i in range(3)]
        yield 'independent', (width,), ports, [{(1, j)} for j in range(width)]


def serialize(ports, steps):
    numbers = {}

    def line(block):
        cells = [numbers.setdefault(cell, len(numbers)) for cell in sorted(block)]
        return ' '.join(map(str, [len(cells), *cells]))

    parts = [f'{len(ports)} {len(steps)}']
    for owner, options in ports:
        parts.append(f'{owner} {len(options)}')
        parts.extend(map(line, options))
    parts.extend(map(line, steps))
    return '\n'.join(parts) + '\n'


def run(exe, output):
    counters = {}
    failure = {}
    output.mkdir(parents=True, exist_ok=True)
    tested, inputs = [], bytearray()
    for family, param, ports, steps in cases():
        occupied = set()
        expected = [assignment(ports, occupied)]
        for step in steps:
            occupied.update(step)
            expected.append(assignment(ports, occupied))
        if not expected[0]:
            raise ValueError('bad initial assignment')
        bits = ''.join(str(int(v)) for v in expected + expected[-2::-1])
        inputs.extend(serialize(ports, steps).encode('ascii'))
        tested.append((family, param, ports, steps, bits))
    start = time.perf_counter()
    result = subprocess.run([exe], input=inputs, capture_output=True, check=True)
    elapsed = time.perf_counter() - start
    actual = result.stdout.decode('ascii').splitlines()
    if len(actual) != len(tested):
        raise AssertionError('incomplete approach output')
    with (output / 'approaches.tsv').open('w', encoding='utf-8', newline='') as f:
        log = csv.writer(f, delimiter='\t')
        log.writerow(['case', 'family', 'parameters', 'taken', 'expected', 'actual'])
        for i, ((family, param, ports, steps, expected), got) in enumerate(zip(tested, actual)):
            log.writerow([i, family, param, [sorted(s) for s in steps], expected, got])
            if len(got) != len(expected) or set(got) - set('01'):
                raise ValueError('missing feasibility report')
            dest = counters.setdefault(family, Counter())
            dest['cases'] += 1
            dest['bad_cases'] += int(expected != got)
            dest['rewind_errors'] += int(got != got[::-1])
            for truth, bit in zip(expected[1:len(steps)+1], got[1:len(steps)+1]):
                dest['open' if truth == '1' else 'blocked'] += 1
                dest['false_open'] += int(truth == '0' and bit == '1')
                dest['false_block'] += int(truth == '1' and bit == '0')
            if expected != got and family not in failure:
                failure[family] = dict(index=i, parameters=param, expected=expected, actual=got,
                                       ports=[(a, [sorted(q) for q in choices]) for a, choices in ports],
                                       steps=[sorted(q) for q in steps])
    summary = dict(cases=len(tested), seconds=round(elapsed, 4), families=counters, first_errors=failure)
    (output / 'approaches.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
    print(json.dumps(counters), 'seconds', round(elapsed, 4))
    if failure:
        raise AssertionError(f'{len(failure)} families differ from exhaustive assignments')


def run_topology(compiler, env, tmp, output, objects):
    # Link the same compiled implementation as the Win32 Release CLI.
    project = ET.parse(SRC / 'NewGenerator.vcxproj')
    parts = [objects / (Path(node.attrib['Include']).stem + '.obj')
             for node in project.findall('.//{*}ClCompile[@Include]')
             if Path(node.attrib['Include']).name != 'Main.cpp']
    if not parts or not all(p.is_file() for p in parts):
        raise RuntimeError(f'Build NewGenerator Win32 Release before testing ({objects})')
    exe = tmp / 'LocalTopologyCases.exe'
    subprocess.run([compiler, '/nologo', '/std:c++20', '/utf-8', '/permissive-', '/EHsc', '/MD',
                    '/O2', '/DNDEBUG', '/I' + str(SRC), SRC / 'Tests/LocalTopologyCases.cpp',
                    *parts, '/Fe:' + str(exe), '/link', '/OPT:REF'], cwd=tmp, env=env, check=True)
    sample = subprocess.run([exe], cwd=tmp, capture_output=True, check=False)
    (output / 'topology.tsv').write_bytes(sample.stdout)
    print(sample.stdout.decode('ascii'), end='')
    if sample.stderr:
        print(sample.stderr.decode(errors='replace'))
    sample.check_returncode()
    data = list(csv.DictReader(sample.stdout.decode('ascii').splitlines(), delimiter='\t'))
    families = {'order', 'returns', 'nested', 'circuits', 'barriers', 'sealed', 'retained'}
    if {row['family'] for row in data} != families or len(data) != len(families):
        raise AssertionError('missing local structure family')
    for row in data:
        if not int(row['open']) or not int(row['blocked']) or any(
                int(row[key]) for key in ('false_open', 'false_block', 'invalid', 'looser')):
            raise AssertionError(row)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--objects', type=Path,
                        default=SRC.parent / 'Release/NewGenerator/Win32/Release/obj')
    parser.add_argument('--approaches-only', action='store_true')
    args = parser.parse_args()
    objects = args.objects.resolve()
    compiler, env = compiler_environment(None if args.approaches_only else objects)
    with TemporaryDirectory() as tmp:
        exe = Path(tmp) / 'LocalApproachCases.exe'
        subprocess.run([compiler, '/nologo', '/std:c++20', '/utf-8', '/permissive-', '/EHsc', '/MD',
                        '/O2', '/DNDEBUG', '/I' + str(SRC), SRC / 'Tests/LocalApproachCases.cpp',
                        SRC / 'ApproachSupports.cpp', '/Fe:' + str(exe)], cwd=tmp, env=env, check=True)
        run(exe, args.out)
        if not args.approaches_only:
            run_topology(compiler, env, Path(tmp), args.out, objects)


if __name__ == '__main__':
    main()