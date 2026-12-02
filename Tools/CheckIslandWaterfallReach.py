#!/usr/bin/env python3
"""Verify an island waterfall's final upstream spring and downstream sea.

The coordinates identify wet cells on the two sides of the waterfall, plus
the original spring. Shore frames count as wet only when their native TMP
terrain type is 9 or 10, matching IsRiverFallWater. Distances and connectivity
are in generator-state coordinates. This is a focused final-state check, not a
replacement for the whole-map terrain audit.
"""
from __future__ import annotations

import argparse
from collections import deque
from pathlib import Path
import struct
import sys

from AnalyzeTerrainMetrics import DEFAULT_INI, build_tilesets, read_ini, section_base


def point(value):
    try:
        x, y = value.split(",")
        return int(x), int(y)
    except ValueError as error:
        raise argparse.ArgumentTypeError("expected x,y") from error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("state", type=Path)
    parser.add_argument("--source", required=True, type=point)
    parser.add_argument("--upper", required=True, type=point)
    parser.add_argument("--lower", required=True, type=point)
    parser.add_argument("--ini", type=Path, default=DEFAULT_INI)
    parser.add_argument("--tiles", type=Path, required=True,
                        help="directory containing the theater's native TMP files")
    args = parser.parse_args()

    cfg = read_ini(args.ini)
    sets = build_tilesets(cfg)
    shore = section_base(cfg, sets, "ShorePieces")
    water = section_base(cfg, sets, "WaterSet")
    falls = [section_base(cfg, sets, name) for name in
             ("WaterfallEast", "WaterfallWest", "WaterfallSouth", "WaterfallNorth")]
    if not shore or not water or any(item is None for item in falls):
        raise ValueError("theater INI is missing water, shore or waterfall tile sets")

    # Read the precise water/land classification for each shore subtile. A
    # whole shore piece includes dry frames, so flooding all its frames would
    # incorrectly prove that a disconnected watercourse reaches the sea.
    frame_types = {}
    shore_set = next(item for item in sets if item["base"] == shore[0])
    stem = cfg.get(f"TileSet{shore_set['section']:04d}", "FileName")
    extension = ".sno" if args.ini.stem.lower().startswith("snow") else ".tem"
    for slot in range(shore[1]):
        path = args.tiles / f"{stem}{slot + 1:02d}{extension}"
        data = path.read_bytes()
        width, height = struct.unpack_from("<ii", data)
        for sub in range(width * height):
            offset = struct.unpack_from("<I", data, 16 + sub * 4)[0]
            if offset:
                frame_types[shore[0] + slot, sub] = data[offset + 41]

    lines = args.state.read_text(encoding="utf-8").splitlines()
    cells = {}
    for line in lines[1:]:
        fields = list(map(int, line.split()))
        cells[fields[0], fields[1]] = tuple(fields[2:5])  # tile, subtile, level
    neighbors = ((1, 0), (-1, 0), (0, 1), (0, -1))

    def adjacent(at):
        return ((at[0] + dx, at[1] + dy) for dx, dy in neighbors)

    def is_fall(at):
        tile = cells[at][0]
        return any(base <= tile < base + count for base, count, _ in falls)

    def wet(at, level):
        if at not in cells:
            return False
        tile, sub, z = cells[at]
        return z == level and (water[0] <= tile < water[0] + water[1]
                               or frame_types.get((tile, sub)) in (9, 10))

    def flood(seed):
        if seed not in cells or not wet(seed, cells[seed][2]):
            raise ValueError(f"{seed} is not a wet water or shore frame")
        if not any(at in cells and is_fall(at) for at in adjacent(seed)):
            raise ValueError(f"{seed} does not touch a native waterfall frame")
        level = cells[seed][2]
        reached, queue = {seed}, deque([seed])
        while queue:
            for at in adjacent(queue.popleft()):
                if at not in reached and wet(at, level):
                    reached.add(at)
                    queue.append(at)
        return reached, any(at not in cells for cell in reached for at in adjacent(cell)), level

    upper, upper_edge, upper_level = flood(args.upper)
    lower, lower_edge, lower_level = flood(args.lower)
    if upper_level != lower_level + 4:
        raise ValueError(f"water levels are {upper_level}/{lower_level}, expected a four-level fall")
    if args.source not in upper or upper_edge:
        raise ValueError("upstream water must reach the island source and remain isolated from the map edge")
    if not lower_edge:
        raise ValueError("downstream water does not reach the map-edge sea")
    print(f"PASS upper={len(upper)} level={upper_level} source={args.source} edge=0 "
          f"lower={len(lower)} level={lower_level} edge=1")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, ValueError, struct.error) as error:
        print(f"FAIL {error}", file=sys.stderr)
        raise SystemExit(1)
