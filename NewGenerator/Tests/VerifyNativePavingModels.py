"""Build certified local terrain exercises and call the production native solver.

The model generator sees legal native ports and frame offsets, never a search
result. Each exercise includes a physical witness that is checked first and
kept out of the solve. Only the actual returned placements can pass a case.
"""

import argparse
import csv
import hashlib
import itertools
import json
import os
import random
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from collections import Counter, defaultdict
from dataclasses import dataclass
from pathlib import Path

from VerifyCurveArchitecture import compiler_environment

SRC = Path(__file__).resolve().parents[1]
HISTORY = SRC.parent / 'docs/路网与岸崖联合求解研究/evidence/paving-history.tsv'
# The wire format uses BoundaryFamily ordinals. This table contains no tile IDs.
CLIFF, SHORE, WATER_CLIFF = range(3)
COMBINATIONS = (613308, 894031, 222212, 471532)
# Independent draws added after the original 5,104-case comparison.
FOLLOW_UP = (637266301, 1487740128, 1927404612)
SQUEEZES = (522160679, 1331824611, 1727797122, *FOLLOW_UP)
WIDE = (781315362, 891360986, 393293163, 92516662)
# Drawn after the first four suites were solved. Keep these for regression.
EXTRA = (123360729, 929677786, 1760741576, 302197944, 668867644, 972294318)
catalog = {}

DIR = ((0, -1), (1, 0), (0, 1), (-1, 0))
CORNER = ((0, 0), (1, 0), (1, 1), (0, 1))


def add(a, b, m=1):
    return a[0] + m * b[0], a[1] + m * b[1]


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1]


def vec(word):
    v = 0, 0
    for d in word:
        v = add(v, DIR[(int(d) + 1) % 4])
    return v


def read_catalog(text):
    groups = defaultdict(list)
    for line in text.splitlines():
        prefix, frames = line.split(' f ')
        f, i, p, q = prefix.split()
        ports = [tuple(map(int, s.split(','))) for s in (p, q)]
        cells = [tuple(map(int, s.split(',')))[:2] for s in frames.split()]
        for entry in (0, 1):
            x, y, face, d = ports[entry]
            u, v, end, k = ports[1 - entry]
            if face != (d + 3) % 4 or end != (k + 1) % 4:
                continue
            delta = u - x, v - y
            t = DIR[(d + 1) % 4]
            if k == d:
                count = 1 + dot(t, delta)
                bump = dot(DIR[d], delta)
                assert count in (1, 2) and abs(bump) <= 1
                token = {1: '+', -1: '-', 0: 's' if count == 1 else 'd'}[bump]
                word = str(d) if count == 1 else str(d) + (str((d - bump) % 4) if bump else '') + str(d)
            else:
                delta = add(add(add(delta, CORNER[k]), CORNER[d], -1), DIR[(k + 1) % 4])
                a = dot(delta, t)
                b = dot(delta, DIR[(k + 1) % 4])
                assert a >= 0 and b >= 0
                word = str(d) * a + str(k) * b
                token = 'L' if k == (d + 3) % 4 else 'R'
            groups[int(f), d, token].append((len(cells), int(i), entry, (x, y), k, word, cells))
    return {key: min(vals) for key, vals in groups.items()}


@dataclass
class Arm:
    family: int
    start: tuple
    guide: str
    pieces: list
    footprint: set
    proof: str
    level: int = 0
    owner: int = 1

    def data(self):
        return [
            self.family,
            self.level,
            self.owner if self.family else 0,
            *self.start,
            self.guide,
            len(self.pieces),
            *(v for p in self.pieces for v in p),
        ]


def arm(f, v, d, strokes, guide=None):
    """Compose a physical proof. Its straight, step and corner tokens
    select legal transforms from the catalog, never a hardcoded sprite.
    The input guide is allowed to differ between the immutable sockets.
    """
    start = v
    word = ''
    pieces = []
    footprint = set()
    for char in strokes:
        _, shape, entry, offset, turn, w, cells = catalog[f, d, char]
        origin = add(add(v, CORNER[d], -1), offset, -1)
        pieces.append((shape, entry, *origin))
        for p in cells:
            footprint.add(add(origin, p))
        word += w
        d = turn
        v = add(v, vec(w))
    if guide is None:
        guide = word
    assert vec(word) == vec(guide) and word[0] == guide[0] and word[-1] == guide[-1], (word, guide)
    return Arm(f, start, guide, pieces, footprint, word)


def straight(n):
    return 'd' * (n // 2) + 's' * (n % 2)


def detour(d, n, side, left, right):
    # Shift the central guide, leaving both socket directions unchanged.
    if side == 0:
        return str(d) * n
    assert left and right and n > left + right
    sign = 1 if side > 0 else -1
    return (
        str(d) * left
        + str((d - sign) % 4) * abs(side)
        + str(d) * (n - left - right)
        + str((d + sign) % 4) * abs(side)
        + str(d) * right
    )


def case(name, arms, blocked=(), sealed=False, seed=17, marks=()):
    walls = sorted(set(blocked))
    record = [name, seed, int(sealed), len(arms), len(walls)]
    for line in arms:
        record += line.data()
    for p in walls:
        record += list(p)
    record.append(len(marks))
    for p in marks:
        record += list(p)
    return ' '.join(map(str, record))


def pt(d, x, y, center=(36, 36)):
    return add(add(center, DIR[(d + 1) % 4], x), DIR[(d + 2) % 4], y)


def cell(d, x, y):
    return add(pt(d, x, y), CORNER[d], -1)


def levels(types, phase):
    # Cross-sections alternate dry/high and low sides. Match the two
    # adjacent faces before instantiating any geometry.
    datum = [0]
    for i, (f, g) in enumerate(itertools.pairwise(types)):
        step = 0
        if (i + phase) % 2 == 0:
            if bool(f) != bool(g):
                return None
        else:
            step = (int(f != SHORE) - int(g != SHORE)) * 4
        datum.append(datum[-1] + step)
    return [h - min(datum) for h in datum]


def stage_y(z, i, spacing=2):
    # A change of datum at a common dry face requires the bare row
    # between a sand apron and an ordinary rock. Include it in the
    # source fixture and the certificate regardless of solve outcome.
    return i * spacing + sum(z[j] != z[j + 1] for j in range(i))


def channel(types, d, phase, n, shift=0, spacing=2, dx=0):
    lines = []
    datums = levels(types, phase)
    assert datums is not None
    for i, f in enumerate(types):
        reverse = (i + phase) % 2 == 0
        axis = d ^ 2 if reverse else d
        start = pt(d, (n // 2 if reverse else -n // 2) + dx * i, stage_y(datums, i, spacing))
        left, right = 1 + 2 * i + shift - dx * i, 1 + 2 * i - shift + dx * i
        one, two = ('-', '+') if f == SHORE else ('RL', 'LR')
        length = 2 if f == SHORE else 1
        if not reverse:
            one, two = two, one
        if reverse:
            left, right = right, left
        strokes = straight(left) + one + straight(n - left - right - 2 * length) + two + straight(right)
        line = arm(f, start, axis, strokes, str(axis) * n)
        line.level = datums[i]
        line.owner = 1 + (i + phase) // 2
        lines.append(line)
    return lines


def pinched():
    # A local bend reduces the interval between two otherwise straight
    # guides by one row. Keep the same feasible sockets and proof as the
    # corresponding parallel channel, but move neither of the fixed ends.
    for m in (2, 3):
        for types in itertools.product(range(3), repeat=m):
            for phase in (0, 1):
                heights = levels(types, phase)
                if heights is None:
                    continue
                n = 4 * m + 6
                for d in range(4):
                    for bend in range(m - 1):
                        lines = channel(types, d, phase, n)
                        a = lines[bend]
                        axis = int(a.guide[0])
                        a.guide = detour(axis, n, 1 if axis != d else -1, 2 + d, 3 + (3 - d))
                        pins = [cell(d, k, stage_y(heights, m - 1)) for k in (-1, 1)]
                        for j, presentation in enumerate((lines, lines[::-1])):
                            key = ''.join(map(str, types))
                            yield case(f'pinch-{key}-{phase}-{d}-{bend}-{j}', presentation, pins)


def matrix():
    for m in (2, 3):
        for types in itertools.product(range(3), repeat=m):
            for phase in (0, 1):
                if levels(types, phase) is None:
                    continue
                for d in range(4):
                    n = 4 * m + 4
                    lines = channel(types, d, phase, n)
                    for order in (list(range(m)), list(reversed(range(m)))):
                        typ = ''.join(map(str, types))
                        name = f'mix-{typ}-{phase}-{d}-' + ''.join(map(str, order))
                        yield case(
                            name, [lines[i] for i in order], [cell(d, 0, stage_y(levels(types, phase), m - 1))]
                        )


def cascade():
    for d in range(4):
        for phase in (0, 1):
            for m in (2, 3, 4):
                for n in [4 * m + 4, 4 * m + 6]:
                    for dx in (0, 1):
                        lines = channel([SHORE] * m, d, phase, n, dx)
                        for bw in [1, 3] if n >= 4 * m + 6 else [1]:
                            blocks = [cell(d, i, 2 * m - 2) for i in range(dx - bw // 2, dx + bw // 2 + 1)]
                            for order in (list(range(m)), list(reversed(range(m)))):
                                key = f'cascade-{d}-{phase}-{m}-{n}-{dx}-{bw}-' + ''.join(map(str, order))
                                yield case(key, [lines[i] for i in order], blocks)


def hook(f, d, point, side, run, width, bias):
    # Right bends project one edge onto each arm, outside caps may
    # instead be entirely carried by the touching frames.
    corner = 1 if side == 'R' or f == SHORE else 0
    strokes = straight(run - corner) + side + straight(width - 2 * corner) + side + straight(run - corner)
    axis = (d + (1 if side == 'R' else -1)) % 4
    guide = str(d) * (run + bias) + str(axis) * width + str(d ^ 2) * (run + bias)
    return arm(f, point, d, strokes, guide)


def hooks():
    for d in range(4):
        for f in (CLIFF, SHORE, WATER_CLIFF):
            for w in [3, 5]:
                for length in (6, 9):
                    for side in 'RL':
                        if side == 'L' and f != SHORE and d >= 2:
                            continue
                        start = -length // 2
                        unit = 1 if side == 'R' else -1
                        first = hook(f, d, pt(d, start, -unit * (w // 2)), side, length, w, 1)
                        yield case(
                            f'hook-{f}-{d}-{length}-{w}-{side}',
                            [first],
                            [cell(d, start + length + 1, unit // 2)],
                            marks=[cell(d, start + length - 2, unit // 2)],
                        )
            if f != SHORE and d >= 2:
                continue
            for gap in (2, 3):
                for w in (4, 6):
                    for length in (7, 10):
                        for obstruction in (0, 1):
                            a = hook(f, d, pt(d, -5, -w // 2 - gap), 'R', length + gap, w + gap * 2, obstruction)
                            inner = hook(f, d, pt(d, -5, w // 2), 'L', length, w, 1)
                            inner.owner = 2
                            locks = [cell(d, length + gap - 5 + 1, 0)] if obstruction else []
                            for swap in (0, 1):
                                name = f'nested-{f}-{d}-{gap}-{length}-{w}-{obstruction}-{swap}'
                                yield case(
                                    name,
                                    ([a, inner] if not swap else [inner, a]),
                                    locks,
                                    marks=[cell(d, length - 7, 0)],
                                )


def staggered():
    for f in range(3):
        for d in range(4):
            for sign in (-1, 1):
                bend = ('+' if sign > 0 else '-') if f == SHORE else ('LR' if sign > 0 else 'RL')
                advance = 2 if f == SHORE else 1
                for n in (5, 7, 9, 11, 15):
                    x = -n // 2
                    for lead in (1, 2):
                        if lead + advance + 1 >= n:
                            continue
                        guide = str(d) * (n - 1) + str((d - sign) % 4) + str(d)
                        a = arm(f, pt(d, x, 0), d, straight(lead) + bend + straight(n - advance - lead), guide)
                        blocks = [cell(d, x + lead + advance, 0 if sign > 0 else -1)]
                        key = f'offset-{f}-{d}-{sign}-{n}-{lead}'
                        yield case(key, [a], blocks)
                        if n in (7, 11) and lead == 1:
                            yield case('sealed-' + key, [a], blocks, True)
            for length, height in [(2, 2), (2, 4), (3, 4), (4, 5), (6, 3), (9, 6)]:
                for side, sign in [('R', 1), ('L', -1)]:
                    if f != SHORE and side == 'L' and d == 2:
                        continue
                    corner = 1 if f == SHORE or side == 'R' else 0
                    lex = str((d + sign) % 4)
                    guide = str(d) * (length - 1) + lex + str(d) + lex * (height - 1)
                    a = arm(
                        f, pt(d, -3, 0), d, straight(length - corner) + side + straight(height - corner), guide
                    )
                    blocks = [cell(d, -4, sign), cell(d, length - 1, sign)]
                    key = f'elbow-{f}-{d}-{length}-{height}-{side}'
                    yield case(key, [a], blocks)


def necks():
    for d in range(4):
        for high in (0, 1):
            for w in (1, 3):
                for gap in (1, 2):
                    for length in (10, 14, 18):
                        x = -length // 2
                        center = cell(d, 0, 0)
                        first, last = ('LR', 'RL') if high else ('RL', 'LR')
                        reference = straight(1) + first + straight(length - 4) + last + straight(1)
                        course = arm(CLIFF, pt(d, x, 0), d, reference, str(d) * length)
                        key = f'walk-{d}-{high}-{w}-{gap}-{length}'
                        yield case(key, [course]) + f' passage {center[0]} {center[1]} {d} {w} {gap} {high}'


def ring(f, d, x, y, length, width, dilate=0):
    # Start on a straight so the seam of the certificate is unambiguous.
    n = (length - 2) // 2
    cmd = (
        straight(n)
        + 'R'
        + straight(width - 2)
        + 'R'
        + straight(length - 2)
        + 'R'
        + straight(width - 2)
        + 'R'
        + straight(length - 2 - n)
    )
    w = ''.join(
        str((d + offset) % 4) * size
        for offset, size in enumerate((n + 1 + dilate, width, length + dilate, width, length - 1 - n))
    )
    a = arm(f, pt(d, x + length - 1 - n, y), d, cmd, w)
    a.guide = '*' + a.guide + '/' + a.proof
    return a


def enclosed():
    for f in (0, 1, 2):
        for d in range(4):
            for length, w in ((5, 5), (7, 5), (8, 6), (10, 9)):
                x, y = -length // 2, -w // 2
                for pin in (0, 1):
                    locks = [cell(d, x + length + 1, y + w // 2)] if pin else []
                    a = ring(f, d, x, y, length, w, pin)
                    yield case(f'ring-{f}-{d}-{length}-{w}-{pin}', [a], locks, marks=[cell(d, 0, 0)])
            for g in (2, 3):
                for n in (6, 9):
                    a = ring(f, d, -n - 1, -3, n, 6)
                    c = ring(f, d, g - 1, -3, n, 6, 1)
                    for i, lines in enumerate(([a, c], [c, a])):
                        yield case(
                            f'twin-{f}-{d}-{g}-{n}-{i}',
                            lines,
                            [cell(d, g + n, 0)],
                            marks=[cell(d, -4, 0), cell(d, g + 2, 0)],
                        )


def layouts(seed, count, pinch=False):
    """Vary order, handedness, independent endpoint shifts, wall width and drift."""
    rng = random.Random(seed)
    for k in range(count):
        m = 2 + k % 3
        phase = rng.randrange(2)
        d = rng.randrange(4)
        choices = [
            pattern for pattern in itertools.product(range(3), repeat=m) if levels(pattern, phase) is not None
        ]
        types = rng.choice(choices)
        heights = levels(types, phase)
        pad = rng.randint(1, 2)
        n = m * 4 + 4 + 2 * pad + 2 * rng.randrange(2)
        shift = rng.randint(-pad, pad)
        edge_shift = [rng.randint(-i, i) for i in range(m)]
        order = list(range(m))
        rng.shuffle(order)
        width = 1 + rng.randrange(2)
        lines = []
        for i, f in enumerate(types):
            reverse = (i + phase) % 2 == 0
            axis = d ^ 2 if reverse else d
            dx = edge_shift[i]
            x0 = (-n // 2 if not reverse else n // 2) + dx
            p = pt(d, x0, stage_y(heights, i))
            a = 1 + 2 * i + pad + shift - dx
            z = 1 + 2 * i + pad - shift + dx
            assert min(a, z) > 0
            # The centre of a two-cell barrier lies half a cell farther
            # right. Keep its last attachment outside both rigid cells.
            if width == 2 and types[-1] == SHORE and n == 4 * m + 4 + 2 * pad:
                z = max(int(f != SHORE), z - 1)
            outset, inset = ('-', '+') if f == SHORE else ('RL', 'LR')
            if not reverse:
                outset, inset = inset, outset
            if reverse:
                a, z = z, a
            middle = n - a - z - (4 if f == SHORE else 2)
            strokes = straight(a) + outset + straight(middle) + inset + straight(z)
            line = arm(f, p, axis, strokes, str(axis) * n)
            line.owner = 1 + (i + phase) // 2
            line.level = heights[i]
            lines.append(line)
        blocks = [cell(d, x, stage_y(heights, m - 1)) for x in range(shift, shift + width)]
        if rng.randrange(2):
            blocks.append(cell(d, shift + rng.randint(-2, 2), -3))
        if pinch:
            # Move either member of a random pair towards the other.
            # The wall at the old edge may only touch a neighbouring row.
            j = rng.randrange(m - 1)
            rise = rng.choice([0, 1])
            line = lines[j + rise]
            axis = int(line.guide[0])
            sign = (-1 if axis == d else 1) * (1 if rise == 0 else -1)
            left = rng.randint(2, n // 2 - 1)
            right = rng.randint(2, n // 2 - 1)
            line.guide = detour(axis, n, sign, left, right)
        family = 'squeeze' if pinch else 'holdout'
        key = f'{family}-{seed}-{k:03}-' + ''.join(map(str, types)) + '-' + ''.join(map(str, order))
        yield key, [lines[i] for i in order], blocks, rng.randrange(1, 2**31)


def shuffled(seed, count, pinch=False):
    for key, arms, blocks, draw in layouts(seed, count, pinch):
        yield case(key, arms, blocks, seed=draw)


def orientations():
    """Rotate six frozen four-way layouts and permute all arms independently.

    Rebuild the certificate at the new heading using the actual native ports.
    Rotating the old footprint directly would assume rotationally symmetric art.
    """
    symbols = {(shape[1], shape[2]): token for (_, _, token), shape in catalog.items()}

    def turn(point, steps, is_cell=False):
        x, y = point
        for _ in range(steps):
            x, y = 72 - y - int(is_cell), x
        return x, y

    def rotated(a, steps):
        segments = ''.join(symbols[p[:2]] for p in a.pieces)
        guide = ''.join(str((int(d) + steps) % 4) for d in a.guide)
        line = arm(a.family, turn(a.start, steps), int(guide[0]), segments, guide)
        line.level, line.owner = a.level, a.owner
        return line

    # The first three drew a shared vertex, a cut-off middle pair and a
    # costly withdrawal. The second batch includes a kink on the outer arm.
    sources = (
        (1487740128, 29),
        (1927404612, 176),
        (1487740128, 44),
        (891360986, 176),
        (393293163, 122),
        (92516662, 236),
    )
    for i, (seed, at) in enumerate(sources):
        _, arms, blocks, draw = next(itertools.islice(layouts(seed, at + 1, True), at, None))
        assert len(arms) == 4
        for d in range(4):
            spun = [rotated(a, d) for a in arms]
            walls = [turn(p, d, True) for p in blocks]
            for order in itertools.permutations(range(4)):
                name = f'pressure-{i}-{d}-' + ''.join(map(str, order))
                yield case(name, [spun[j] for j in order], walls, seed=draw)


def leg(n, material):
    # A planted answer must also respect the 30-cell macro reach.
    if n < 30:
        return straight(n)
    third = n // 3
    c = 1 if material == SHORE else 0
    return (
        straight(third - 1)
        + 'R'
        + straight(2 - c)
        + 'L'
        + straight(n - 2 * third - 2 * c)
        + 'L'
        + straight(2 - c)
        + 'R'
        + straight(third - 1)
    )


def dimensions(path):
    """Use only the measured vector between exit cells. Rebuild at the origin."""
    with path.open(encoding='utf-8-sig', newline='') as src:
        spans = [r for r in csv.DictReader(src, delimiter='\t') if r['stage'] == 'solve-contours' and r['span']]
    for row in spans:
        delta = (int(row['last_x']) - int(row['first_x']), int(row['last_y']) - int(row['first_y']))
        assert sum(map(abs, delta)) == int(row['span'])
        for material in range(3):
            name = f'vector-{row["seed"]}-{material}'
            if delta == (0, 0):
                # Same-cell reports are represented by closed rims. The length
                # controls the size only, no original footprint is assumed.
                n = max(5, min(11, int(row['guide_length'] or 20) // 4))
                d = n % 4
                b = ring(material, d, -n // 2, -n // 2, n, n, 1)
                yield case(name, [b], [cell(d, -n // 2 + n + 1, 0)], marks=[cell(d, 0, 0)])
                continue
            for d in range(4):
                x = dot(delta, DIR[(d + 1) % 4])
                y = dot(delta, DIR[(d + 2) % 4])
                if x > 0 and y >= 0:
                    break
            # Coordinates in the original report are the two outgoing
            # sockets. A right turn puts the end one station past its socket.
            u, v = -(x // 2), -(y // 2)
            if y:
                guide = str(d) * (x + 1) + str((d + 1) % 4) * y + str(d ^ 2) + str((d + 1) % 4)
                strokes = leg(x - 1, material) + 'R' + leg(y, material)
                stone = cell(d, u + x + 1, v)
            else:
                guide = detour(d, x, 1 if x >= 3 else 0, 1, 1)
                strokes = leg(x, material)
                stone = cell(d, 0, -2)
            a = arm(material, pt(d, u, v), d, strokes, guide)
            last = int(guide[-1])
            entry = add(a.start, CORNER[(d + 1) % 4], -1)
            exit = add(add(a.start, vec(guide)), CORNER[(last + 1) % 4], -1)
            assert add(exit, entry, -1) == delta
            yield case(name, [a], [stone])


FAMILIES = {
    'cascade': cascade,
    'mixed': matrix,
    'returns': hooks,
    'ports': staggered,
    'passages': necks,
    'rings': enclosed,
    'history': lambda: dimensions(HISTORY),
    'pinched': pinched,
    'orientations': orientations,
}


def corpus(families, seeds, count):
    # Keep the original random names when the identity rotation is
    # also present, so that the alias tells us which draw supplied it.
    default = [f for f in FAMILIES if f != 'orientations'] + ['combinations', 'squeezes', 'orientations']
    for family in families or default:
        if family in {'combinations', 'squeezes'}:
            pinch = family == 'squeezes'
            draws = SQUEEZES if pinch else (*COMBINATIONS, *EXTRA, *FOLLOW_UP)
            for seed in seeds or draws:
                yield from shuffled(seed, count or 192, pinch)
            if not seeds:
                for seed in WIDE:
                    yield from shuffled(seed, count or 256, pinch)
        else:
            yield from FAMILIES[family]()


def build(out):
    # Include the implementation exactly once in the test translation
    # unit. Link all the other objects from the real Release project.
    obj = SRC.parent / 'Release/NewGenerator/Win32/Release/obj'
    project = ET.parse(SRC / 'NewGenerator.vcxproj')
    sources = [Path(n.get('Include')) for n in project.findall('.//{*}ClCompile[@Include]')]
    objects = [obj / (s.stem + '.obj') for s in sources if s.name not in {'Main.cpp', 'ContourSolver.cpp'}]
    if not objects or not all(p.is_file() for p in objects):
        raise SystemExit('Build NewGenerator.vcxproj Release Win32 first.')
    cc, env = compiler_environment(obj)
    exe = out / 'NativePavingModels.exe'
    cmd = [
        cc,
        '/nologo',
        '/std:c++20',
        '/utf-8',
        '/permissive-',
        '/EHsc',
        '/O2',
        '/MD',
        '/DNDEBUG',
        '/I' + str(SRC),
        SRC / 'Tests/NativePavingModels.cpp',
        *objects,
        '/Fe:' + str(exe),
        '/link',
        '/OPT:REF',
    ]
    subprocess.run(cmd, cwd=out, env=env, check=True)
    return exe


def write_table(path, entries, fields):
    with path.open('w', encoding='utf-8', newline='') as stream:
        w = csv.DictWriter(stream, fields, delimiter='\t', lineterminator='\n')
        w.writeheader()
        w.writerows(entries)


def prepare(out, records):
    # The same physical problem can appear under several historic seeds
    # or be constructed by two different grammars. Keep the alias map.
    unique = {}
    names = set()
    aliases = []
    expected = {}
    for line in records:
        name, _, body = line.partition(' ')
        if name in names:
            raise ValueError('duplicate case name ' + name)
        names.add(name)
        canonical = unique.setdefault(body, name)
        aliases.append({'case': name, 'canonical': canonical})
        expected[canonical] = 'blocked' if int(body.split(' ', 2)[1]) else 'solved'
    if not unique:
        raise ValueError('empty model suite')
    write_table(out / 'aliases.tsv', aliases, ['case', 'canonical'])
    text = ''.join(f'{key} {record}\n' for record, key in unique.items())
    (out / 'cases.txt').write_bytes(text.encode('ascii'))
    return expected, aliases


# Counters are kept separately from timings. A contended CPU can change
# elapsed time considerably without changing the amount of search.
COUNTERS = (
    'expanded',
    'used',
    'budget_exhausted',
    'rejected_passage',
    'rejected_outline',
    'complete_chains',
    'reverse_settled',
    'invalidated_returns',
    'attachment_changes',
)


def measure(out, expected, aliases):
    with (out / 'result.tsv').open(encoding='utf-8', newline='') as stream:
        records = list(csv.DictReader(stream, delimiter='\t'))
    if list(expected) != [r['case'] for r in records]:
        raise ValueError('missing, out-of-order or duplicate solve results')
    # An invalid certificate stops before any selection. This must be
    # reported as a construction error even when it was the only input.
    log = out / 'native-selection-diagnostics.tsv'
    windows = log.read_bytes() if log.exists() else b''
    fields = windows.splitlines()[0].decode('utf-8-sig').split('\t') if windows else []
    indexes = {k: fields.index(k) for k in COUNTERS} if fields else {}
    totals = defaultdict(Counter)
    entries = []
    failed = []
    start = 0
    for r in records:
        key = r['case']
        end = int(r['log_end'])
        if not start <= end <= len(windows):
            raise ValueError('bad diagnostic boundary ' + key)
        sample = Counter()
        for line in windows[start:end].splitlines():
            if not line or line.startswith(b'contour\t'):
                continue
            cols = line.split(b'\t')
            for k, i in indexes.items():
                sample[k] += int(cols[i])
            sample['windows'] += 1
        start = end
        group = key.partition('-')[0]
        if group == 'holdout':
            group = 'additional' if int(key.split('-')[1]) in EXTRA else 'combinations'
        reason = r['status']
        if reason != expected[key]:
            failed.append(key)
            if len(failed) <= 10:
                print(key, reason, r['reason'][:140], file=sys.stderr)
        sample['cases'] = 1
        sample[reason] = 1
        for k in ('us', 'edits', 'committed', 'shaped'):
            sample[k] = int(r[k])
        totals[group].update(sample)
        totals['all'].update(sample)
        entries.append(
            {
                'case': key,
                'family': group,
                'status': reason,
                'expected': expected[key],
                'windows': sample['windows'],
                **{k: sample[k] for k in COUNTERS},
            }
        )
    if start != len(windows):
        raise ValueError('unattributed selection counters')
    if not totals['all']['windows'] and any(r['status'] != 'invalid' for r in records):
        raise ValueError('missing selection diagnostics')
    write_table(out / 'effort.tsv', entries, list(entries[0]))
    summary = {
        'unique': len(records),
        'requests': len(aliases),
        'failed': failed,
        'groups': dict(totals),
        'inputs_sha256': hashlib.sha256((out / 'cases.txt').read_bytes()).hexdigest(),
    }
    (out / 'summary.json').write_text(json.dumps(summary, indent=2, sort_keys=True) + '\n', encoding='utf-8')
    for family, stats in totals.items():
        if family != 'all':
            print(
                f'{family:<15} {stats["solved"]:>5} solved  {stats["blocked"]:>3} blocked  '
                f'{stats["cases"] - stats["solved"] - stats["blocked"]:>3} unexpected'
            )
    print(len(records), 'distinct inputs,', len(aliases) - len(records), 'aliases,', len(failed), 'unexpected')
    return int(bool(failed))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ini', type=Path, default=SRC.parent / '相关INI/temperatmd.ini')
    parser.add_argument('--tiles', type=Path, required=True, help='Temperate tile directory')
    parser.add_argument('--out', type=Path, required=True, help='A new or empty results directory')
    parser.add_argument('--exe', type=Path, help='A prebuilt NativePavingModels executable')
    parser.add_argument('--family', action='append', choices=[*FAMILIES, 'combinations', 'squeezes'])
    parser.add_argument('--seed', action='append', type=int, help='Replace the combination suite seeds')
    parser.add_argument('--count', type=int, help='Override cases per draw, default 192 for new seeds')
    parser.add_argument('--input', type=Path, help='Replay an existing cases.txt without generating new fixtures')
    args = parser.parse_args()
    if args.input and (args.seed or args.family or args.count is not None):
        parser.error('--input cannot be combined with --seed, --count or --family')
    if args.count is not None and args.count <= 0:
        parser.error('--count must be positive')
    if args.seed and args.family and not {'combinations', 'squeezes'}.intersection(args.family):
        parser.error('--seed needs combinations or squeezes')
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    if any(out.iterdir()):
        parser.error('use an empty --out directory to keep previous evidence intact')
    if not args.ini.is_file() or not args.tiles.is_dir():
        parser.error('missing ini or tile directory')
    env = {k: v for k, v in os.environ.items() if not k.upper().startswith('NG_')}
    with tempfile.TemporaryDirectory(prefix='native-', dir=out) as td:
        exe = args.exe.resolve() if args.exe else build(Path(td))
        cmd = [exe, args.ini.resolve(), args.tiles.resolve()]
        description = subprocess.check_output([*cmd, '--catalog'], env=env)
        (out / 'catalog.txt').write_bytes(description)
        catalog.update(read_catalog(description.decode('ascii')))
        records = (
            args.input.read_text(encoding='ascii').splitlines()
            if args.input
            else corpus(args.family, args.seed, args.count)
        )
        expected, aliases = prepare(out, records)
        with (out / 'result.tsv').open('wb') as output:
            subprocess.run(
                [*cmd, out / 'cases.txt', out], env={**env, 'NG_SELECT_DIAG': '1'}, stdout=output, check=True
            )
    return measure(out, expected, aliases)


if __name__ == '__main__':
    sys.exit(main())
