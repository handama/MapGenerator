"""Compare ordinary hills from identical frozen inputs, with framework art."""
from __future__ import annotations

import configparser
from collections import deque
import hashlib
import importlib.util
import json
from pathlib import Path
import struct

from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
OUTPUT = ROOT / "MapGenerator/Release/OrganicHillsQA"
FIXTURES = ROOT / "MapGenerator/Tests/Fixtures/OrganicHills"


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def rows(path):
    return {tuple(row[:2]): tuple(row[2:]) for row in
            (list(map(int, line.split())) for line in path.read_text().splitlines())}


def frozen_mask(path, source, morphable):
    """Use the original Win32 fixture's locks, never the candidate's output.

    Adjacent cells share fixed vertices, so omit their contours from style
    acceptance as well. This deliberately excludes more than the solver pins.
    No game map or user configuration format is involved.
    """
    data = path.read_bytes()
    magic, side, _ = struct.unpack_from("<Iii", data)
    if magic != 0x4F484C31:
        raise ValueError(f"Unknown ordinary-hill fixture: {path}")
    # R250Random is 1024 bytes in the original Win32 fixture, WorkCell is 80.
    work = 12 + 1024
    offset = work + side * side * 80
    count = struct.unpack_from("<I", data, offset)[0]
    offset += 4
    if count != len(source):
        raise ValueError(f"Fixture ABI does not match its saved input: {path}")
    fixed = set()
    for index in range(count):
        cell = struct.unpack_from("<13i", data, offset + index * 52)
        at = cell[0] & 65535, (cell[0] >> 16) & 65535
        if source[at] != (cell[2], cell[4], cell[1], cell[3]):
            raise ValueError(f"Input dump differs from frozen cell {at}: {path}")
        if (cell[2] not in morphable or cell[5] >= 0 or cell[7] & 2
                or data[work + (at[0] + side * at[1]) * 80 + 69]):
            fixed.add(at)
    offset += count * 52
    count = struct.unpack_from("<I", data, offset)[0]
    offset += 4 + count  # decorative marks
    count = struct.unpack_from("<I", data, offset)[0]
    offset += 4 + count * 8  # starting points
    count = struct.unpack_from("<I", data, offset)[0]
    offset += 4
    for index in range(count):
        fixed.add(struct.unpack_from("<hh", data, offset + index * 68))
    return {p for x, y in fixed for dx in (-1, 0, 1) for dy in (-1, 0, 1)
            if (p := (x + dx, y + dy)) in source}


def measure(field, mask, structural):
    distances = dict.fromkeys(field, 10000)
    queue = deque(p for p, c in field.items() if c[0] in structural)
    for p in queue:
        distances[p] = 0
    while queue:
        x, y = queue.popleft()
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                p = x + dx, y + dy
                if p in distances and distances[p] > distances[x, y] + 1:
                    distances[p] = distances[x, y] + 1
                    queue.append(p)
    ordinary = {p: c for p, c in field.items() if p not in mask
                and c[0] not in structural and 0 < c[3] < 19}
    long_cells = parallel_cells = longest = 0
    focus = None
    for (x, y), (_, _, level, slope) in ordinary.items():
        if slope > 4:
            continue
        dx = int(slope in (2, 4))
        dy = 1 - dx
        prior = ordinary.get((x - dx, y - dy))
        if prior is not None and prior[2:] == (level, slope):
            continue
        line = []
        p = x, y
        while p in ordinary and ordinary[p][2:] == (level, slope):
            line.append(p)
            p = p[0] + dx, p[1] + dy
        if len(line) > longest:
            longest, focus = len(line), line[len(line) // 2]
        if len(line) >= 8:
            long_cells += len(line)
            d = distances[x, y]
            if 2 <= d <= 6 and all(abs(distances[p] - d) <= 1 for p in line):
                parallel_cells += len(line)
    return {"slopes": len(ordinary), "long_cells": long_cells,
            "parallel_cells": parallel_cells, "longest": longest, "focus": focus}


def main():
    renderer = load_module("hill_framework", ROOT / "MapGenerator/Tests/RenderFramework.py")
    ini_dir = next(p for p in (ROOT / "MapGenerator").iterdir()
                   if (p / "temperatmd.ini").exists())
    ini = configparser.ConfigParser(strict=False, interpolation=None,
                                    inline_comment_prefixes=(";",))
    ini.read(ini_dir / "temperatmd.ini", encoding="latin1")
    morphable, structural, first = set(), set(), 0
    structural_sets = {ini.getint("General", key) for key in
                       ("CliffSet", "ShorePieces", "WaterSet", "SlopeSetPieces",
                        "WaterfallEast", "WaterfallWest", "WaterfallNorth", "WaterfallSouth")}
    for index in range(1000):
        section = f"TileSet{index:04d}"
        count = ini.getint(section, "TilesInSet", fallback=0)
        tiles = set(range(first, first + count))
        if ini.getboolean(section, "Morphable", fallback=False) or index == 0:
            morphable.update(tiles)
        if index in structural_sets:
            structural.update(tiles)
        first += count
    morphable.update((-1, 65535))
    records, pictures = [], []
    totals = {side: {key: 0 for key in ("slopes", "long_cells", "parallel_cells")}
              for side in ("before", "after")}
    for fixture in sorted(FIXTURES.glob("*.bin")):
        name = fixture.stem
        source = rows(OUTPUT / f"{name}-input.txt")
        mask = frozen_mask(fixture, source, morphable)
        record = {"sample": name, "input_sha256": hashlib.sha256(fixture.read_bytes()).hexdigest(),
                  "fixed_boundary_cells_excluded": len(mask)}
        for side in ("before", "after"):
            dump = OUTPUT / f"{name}-{side}.txt"
            values = measure(rows(dump), mask, structural)
            record[side] = {**values, "dump_sha256": hashlib.sha256(dump.read_bytes()).hexdigest()}
            for key in totals[side]:
                totals[side][key] += values[key]
        focus = record["before"]["focus"] or next(iter(source))
        record["focus"] = focus
        for side in ("before", "after"):
            pictures.append(renderer.view(OUTPUT / f"{name}-{side}.txt", *focus, 10,
                            f"{name} {side} | same frozen input | ({focus[0]},{focus[1]})", []))
        records.append(record)
    before, after = totals["before"], totals["after"]
    passed = (before["slopes"] > 0 and after["slopes"] >= .8 * before["slopes"]
              and all(after[k] <= .6 * before[k] for k in ("long_cells", "parallel_cells")))
    summary = {"fixed_boundaries_excluded": True, "style_passed": passed,
               "totals": totals, "records": records}
    (OUTPUT / "style-review.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    (OUTPUT / "comparison-sources.json").write_text(json.dumps(records, indent=2) + "\n", encoding="utf-8")
    sheet = Image.new("RGB", (1840, 610 * len(records)), (28, 34, 38))
    for index, picture in enumerate(pictures):
        sheet.paste(picture, ((index % 2) * 920, (index // 2) * 610))
    sheet.save(OUTPUT / "same-input-comparison.png")
    if renderer.missing:
        raise RuntimeError(f"Incomplete framework: {sorted(renderer.missing)}")
    print(json.dumps({"passed": passed, "totals": totals}))
    return not passed


if __name__ == "__main__":
    raise SystemExit(main())
