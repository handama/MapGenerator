#!/usr/bin/env python3
"""Terrain richness / structure metrics for a generated map.

Answers a question the hard audit cannot: a blank flat map has zero hard
errors, but it is not a map.  This tool measures what was actually built:

  * how many different terrain blocks (tiles) and tilesets appear;
  * how many block *pieces* each family used, reconstructed from the real
    IsoFootprint tables in MapGenRiver.cpp (cliff / water cliff / shore /
    destroyable cliff), not guessed from tile adjacency;
  * how many distinct cliff *types* (cliff slots) were used out of the
    available 40 / 28, and which ones;
  * level structure: histogram, elevated blocks, step edges;
  * monotony: top-tile share, flat share, longest same-tile run, entropy;
  * water shape: components, coast edges.

Read-only and generator-independent: everything is recomputed from the
`.state` dump plus the theater INI.  The generator's own counters are never
trusted.

Exit codes: 0 = report written and every policy check passed,
           1 = policy violation (see `violations`), 2 = unusable input.

Usage:
    python MapGenerator/Tools/AnalyzeTerrainMetrics.py <map.state>
    python MapGenerator/Tools/AnalyzeTerrainMetrics.py <map.state> \
        --baseline base.json --json map.metrics.json
"""
from __future__ import annotations

import argparse
import configparser
import hashlib
import json
import math
import re
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_INI = ROOT / "MapGenerator/相关INI/temperatmd.ini"
DEFAULT_RIVER = ROOT / "MapGenerator/MapGenerator/MapGenRiver.cpp"

DIRS4 = ((0, -1), (1, 0), (0, 1), (-1, 0))

# General keys that name a tile-family section, in the order used for the
# mutually exclusive role histogram (first match wins).
ROLE_KEYS = [
    ("watercliff", ["WaterCliffs"]),
    ("cliff", ["CliffSet", "DestroyableCliffs"]),
    ("shore", ["ShorePieces"]),
    ("waterfall", ["WaterfallEast", "WaterfallWest", "WaterfallNorth",
                   "WaterfallSouth", "WaterCaves"]),
    ("bridge", ["BridgeSet", "WoodBridgeSet", "WaterBridge", "TrainBridgeSet"]),
    ("water", ["WaterSet", "Ice1Set", "Ice2Set", "IceShoreSet"]),
    ("ramp", ["CliffRamps", "RampBase", "RampSmooth", "MMRampBase",
              "SlopeSetPieces", "SlopeSetPieces2", "DirtRoadSlopes",
              "PavedRoadSlopes", "MonorailSlopes"]),
    ("pave", ["PaveTile", "MiscPaveTile", "ClearToPaveLat"]),
    ("sand", ["SandTile", "ClearToSandLat"]),
    ("rough", ["RoughTile", "ClearToRoughLat", "RoughGround"]),
    ("green", ["GreenTile", "ClearToGreenLat"]),
    ("height", ["HeightBase"]),
    ("clear", ["ClearTile"]),
]

# Flat IsoFootprint tables that can be reconstructed without parsing TMPs.
# (role, ini key, table name, slot count)
FOOTPRINT_FAMILIES = [
    ("cliff", "CliffSet", "kCliffFootprints", 40),
    ("watercliff", "WaterCliffs", "kCliffWaterFootprints", 28),
    ("shore", "ShorePieces", "kShoreFootprints", 42),
    ("destroyable", "DestroyableCliffs", "kDestroyableCliffFootprints", 2),
]

# Roles that must not regress when a baseline is supplied.
DEFAULT_WATCHED_ROLES = ("cliff", "watercliff", "shore", "ramp", "waterfall")


def die(message):
    """Unusable input: exit 2, so a broken gate is not confused with a red one."""
    print(message, file=sys.stderr)
    raise SystemExit(2)


# --------------------------------------------------------------------------
# theater INI
# --------------------------------------------------------------------------
def read_ini(path: Path):
    if not path.exists():
        die(f"theater INI not found: {path}")
    cfg = configparser.ConfigParser(strict=False, interpolation=None,
                                    inline_comment_prefixes=(";",))
    cfg.read(path, encoding="latin-1")
    return cfg


def build_tilesets(cfg):
    """[{section, base, count, setname}] in cumulative tile-index order."""
    sets = []
    total = 0
    for index in range(1000):
        section = f"TileSet{index:04d}"
        if not cfg.has_section(section):
            continue
        count = cfg.getint(section, "TilesInSet", fallback=0)
        if count <= 0:
            continue
        sets.append({"section": index, "base": total, "count": count,
                     "setname": cfg.get(section, "SetName", fallback="")})
        total += count
    return sets


def section_base(cfg, sets, key):
    number = cfg.getint("General", key, fallback=-1)
    if number < 0:
        return None
    for item in sets:
        if item["section"] == number:
            return item["base"], item["count"], item["setname"]
    return None


def build_roles(cfg, sets):
    roles = {}
    for role, keys in ROLE_KEYS:
        ranges = []
        for key in keys:
            found = section_base(cfg, sets, key)
            if found:
                base, count, name = found
                ranges.append({"key": key, "base": base, "count": count,
                               "setname": name})
        roles[role] = ranges
    return roles


def section_of(tile, sets):
    for item in sets:
        if item["base"] <= tile < item["base"] + item["count"]:
            return item
    return None


def role_of(tile, roles):
    """Mutually exclusive role: the first matching role in ROLE_KEYS order."""
    for role, ranges in roles.items():
        for item in ranges:
            if item["base"] <= tile < item["base"] + item["count"]:
                return role
    return None


# --------------------------------------------------------------------------
# IsoFootprint tables (same data the generator stamps with)
# --------------------------------------------------------------------------
def read_footprint_table(source: str, name: str, slots: int):
    """Parse `static const IsoFootprint name[slots] = { {w,h,mask,{z..}}, ... };`

    Returns a list of {sub: (dx, dy, dz)} or None when the table cannot be
    trusted (wrong slot count, mask/z mismatch).  Never guesses.
    """
    anchor = source.find(f"{name}[{slots}]")
    if anchor < 0:
        return None
    body_start = source.find("{", anchor)
    depth = 0
    end = body_start
    for index in range(body_start, len(source)):
        char = source[index]
        if char == "{":
            depth += 1
        elif char == "}":
            depth -= 1
            if depth == 0:
                end = index + 1
                break
    body = source[body_start + 1:end - 1]

    rows = re.findall(
        r"\{\s*(\d+)\s*,\s*(\d+)\s*,\s*0x([0-9A-Fa-f]+)\w*\s*"
        r"(?:,\s*\{([^}]*)\})?\s*\}",
        body)
    if len(rows) != slots:
        return None
    table = []
    for width, height, mask, zs in rows:
        width, height, mask = int(width), int(height), int(mask, 16)
        # A row without a z list ({ 2, 2, 0xFULL }) leaves `IsoFootprint::z`
        # zero-initialised, so every frame sits at dz = 0.
        zlist = [int(v) for v in re.findall(r"-?\d+", zs)] if zs else []
        frames = {}
        zi = 0
        for bit in range(width * height):
            if not (mask >> bit) & 1:
                continue
            # `MapCell::Height` (the state dump's `sub`) is the raw grid index
            # row*width+col, not the packed order of the mask bits
            # (MapGenTerrainShape.cpp: `c->Height % s.w`, `Height / s.w`).
            dz = zlist[zi] if zi < len(zlist) else 0
            frames[bit] = (bit % width, bit // width, dz)
            zi += 1
        if zlist and zi != len(zlist):
            return None
        table.append(frames)
    return table


def load_footprints(river_path: Path):
    if not river_path.exists():
        return {}
    source = river_path.read_text(encoding="utf-8", errors="replace")
    tables = {}
    for role, _key, table, slots in FOOTPRINT_FAMILIES:
        parsed = read_footprint_table(source, table, slots)
        if parsed is not None:
            tables[role] = parsed
    return tables


# --------------------------------------------------------------------------
# state dump
# --------------------------------------------------------------------------
def load_state(path: Path):
    lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
    if not lines:
        die(f"empty state file: {path}")
    header = [int(v) for v in lines[0].split()]
    if len(header) < 2:
        die(f"bad state header: {path}")
    width, height = header[0], header[1]
    base_level = header[2] if len(header) > 2 else 0
    cells = {}
    for line in lines[1:]:
        parts = line.split()
        if len(parts) < 6:
            continue
        x, y, tile, sub, level, ramp = (int(v) for v in parts[:6])
        cells[(x, y)] = {"tile": tile, "sub": sub, "level": level,
                         "ramp": ramp,
                         "overlay": int(parts[8]) if len(parts) > 8 else -1}
    return width, height, base_level, cells


def diamond_cells(width, height):
    side_w, side_h = width, height
    return sum(1 for y in range(side_h * 2 + side_w + 1)
               for x in range(side_w * 2 + side_h + 1)
               if side_w < x + y <= side_w + 2 * side_h
               and abs(x - y) < side_w)


def classify(cells, sets, roles):
    by_role = Counter()
    by_set = Counter()
    unknown = 0
    multi = 0
    for cell in cells.values():
        tile = cell["tile"]
        if tile == 0xFFFF:
            continue
        if section_of(tile, sets) is None:
            unknown += 1
            continue
        by_set[section_of(tile, sets)["section"]] += 1
        matches = [role for role, ranges in roles.items()
                   for item in ranges
                   if item["base"] <= tile < item["base"] + item["count"]]
        if len(set(matches)) > 1:
            multi += 1
        first = role_of(tile, roles)
        if first:
            by_role[first] += 1
    return by_role, by_set, unknown, multi


def reconstruct_pieces(cells, tile_base, table):
    """Return (pieces, unmatched_cells, incomplete_pieces, slot_hist, len_hist).

    A piece is identified by (origin, tile, datum); every frame of the
    footprint must be present with the matching level.
    """
    pieces = {}
    unmatched = 0
    for (x, y), cell in cells.items():
        slot = cell["tile"] - tile_base
        if not 0 <= slot < len(table):
            continue
        frames = table[slot]
        sub = cell["sub"]
        if sub not in frames:
            unmatched += 1
            continue
        dx, dy, dz = frames[sub]
        key = (x - dx, y - dy, cell["tile"], cell["level"] - dz)
        pieces.setdefault(key, []).append((x, y, sub))
    incomplete = 0
    for (ox, oy, tile, datum), members in pieces.items():
        frames = table[tile - tile_base]
        if len(members) != len(frames):
            incomplete += 1
            continue
        for x, y, sub in members:
            dx, dy, dz = frames[sub]
            other = cells.get((ox + dx, oy + dy))
            if other is None or other["level"] != datum + dz:
                incomplete += 1
                break
    slot_hist = Counter()
    len_hist = Counter()
    for (ox, oy, tile, datum), members in pieces.items():
        slot_hist[tile - tile_base + 1] += 1
        len_hist[min(len(members), 4)] += 1
    return pieces, unmatched, incomplete, slot_hist, len_hist


def components(cells, wanted):
    remaining = {at for at, cell in cells.items() if wanted(cell)}
    total = 0
    while remaining:
        total += 1
        stack = [remaining.pop()]
        while stack:
            x, y = stack.pop()
            for dx, dy in DIRS4:
                neighbour = (x + dx, y + dy)
                if neighbour in remaining:
                    remaining.discard(neighbour)
                    stack.append(neighbour)
    return total


def longest_same_tile_run(cells, axis):
    best = 0
    for fixed in {at[1] for at in cells} if axis == 0 else {at[0] for at in cells}:
        run = 0
        previous = None
        values = (sorted(at[0] for at in cells if at[1] == fixed) if axis == 0
                  else sorted(at[1] for at in cells if at[0] == fixed))
        for value in values:
            at = (value, fixed) if axis == 0 else (fixed, value)
            tile = cells[at]["tile"]
            if tile == previous:
                run += 1
            else:
                previous, run = tile, 1
            best = max(best, run)
    return best


def step_edges(cells):
    steps = Counter()
    for (x, y), cell in cells.items():
        for dx, dy in DIRS4:
            other = cells.get((x + dx, y + dy))
            if other is None:
                continue
            delta = abs(cell["level"] - other["level"])
            if delta:
                steps[delta] += 1
    # every edge is seen twice
    return {str(k): v // 2 for k, v in sorted(steps.items())}


def elevated_blocks(cells, threshold):
    return components(cells, lambda c: c["level"] >= threshold)


def water_coast_edges(cells, roles):
    edges = 0
    for (x, y), cell in cells.items():
        if role_of(cell["tile"], roles) != "water":
            continue
        for dx, dy in DIRS4:
            other = cells.get((x + dx, y + dy))
            if other is not None and role_of(other["tile"], roles) != "water":
                edges += 1
    return edges


# --------------------------------------------------------------------------
# report
# --------------------------------------------------------------------------
def analyze(state_path: Path, ini_path: Path, river_path: Path):
    cfg = read_ini(ini_path)
    sets = build_tilesets(cfg)
    roles = build_roles(cfg, sets)
    footprints = load_footprints(river_path)
    width, height, base_level, cells = load_state(state_path)
    expected = diamond_cells(width, height)

    by_role, by_set, unknown, multi = classify(cells, sets, roles)
    tile_counter = Counter(cell["tile"] for cell in cells.values())
    level_counter = Counter(cell["level"] for cell in cells.values())
    total = len(cells)
    top_tile, top_count = tile_counter.most_common(1)[0]
    entropy = 0.0
    for count in tile_counter.values():
        share = count / total
        entropy -= share * math.log2(share)
    levels = sorted(level_counter)
    modal_level = level_counter.most_common(1)[0][1]

    role_types = {}
    for role in roles:
        role_types[role] = sorted({cell["tile"] for cell in cells.values()
                                   if role_of(cell["tile"], roles) == role})
    available = {role: sum(item["count"] for item in ranges)
                 for role, ranges in roles.items()}

    piece_report = {}
    for role, key, _table, slots in FOOTPRINT_FAMILIES:
        found = section_base(cfg, sets, key)
        if not found or role not in footprints:
            piece_report[role] = {"available": False}
            continue
        base, count, name = found
        pieces, unmatched, incomplete, slot_hist, len_hist = \
            reconstruct_pieces(cells, base, footprints[role])
        used_slots = sorted(slot_hist)
        piece_report[role] = {
            "available": True,
            "setname": name,
            "slots": slots,
            "cells": by_role.get(role, 0),
            "types": len(role_types.get(role, [])),
            "slots_used": used_slots,
            "slot_available": slots,
            "slot_hist": {str(k): v for k, v in sorted(slot_hist.items())},
            "pieces": len(pieces),
            "piece_frames": {str(k): v for k, v in sorted(len_hist.items())},
            "unmatched_cells": unmatched,
            "partial_pieces": incomplete,
            "partial_share": (incomplete / len(pieces)) if pieces else 0.0,
            "top_slot_share": (max(slot_hist.values()) / len(pieces)) if pieces else 0.0,
            "pieces_per_1000_cells": (1000.0 * len(pieces) / total) if total else 0.0,
        }

    water_cells = by_role.get("water", 0)
    report = {
        "schema": 1,
        "state": str(state_path),
        "state_sha256": hashlib.sha256(state_path.read_bytes()).hexdigest(),
        "ini": str(ini_path),
        "map": {"width": width, "height": height, "base_level": base_level,
                "cells": total, "expected_cells": expected},
        "tiles": {
            "distinct": len(tile_counter),
            "distinct_sets": len(by_set),
            "unknown_cells": unknown,
            "multi_role_cells": multi,
            "top_tile": top_tile,
            "top_share": top_count / total if total else 0.0,
            "entropy_bits": entropy,
            "entropy_norm": (entropy / math.log2(len(tile_counter))
                             if len(tile_counter) > 1 else 0.0),
            "longest_run_x": longest_same_tile_run(cells, 0),
            "longest_run_y": longest_same_tile_run(cells, 1),
        },
        "levels": {
            "distinct": len(level_counter),
            "min": levels[0] if levels else 0,
            "max": levels[-1] if levels else 0,
            "span": (levels[-1] - levels[0]) if levels else 0,
            "histogram": {str(k): v for k, v in sorted(level_counter.items())},
            "flat_share": modal_level / total if total else 0.0,
            "elevated_cells": sum(count for level, count in level_counter.items()
                                  if level >= base_level + 4),
            "elevated_blocks": elevated_blocks(cells, base_level + 4),
            "step_edges": step_edges(cells),
        },
        "roles": {
            role: {
                "cells": by_role.get(role, 0),
                "cells_per_1000": (1000.0 * by_role.get(role, 0) / total) if total else 0.0,
                "types": len(role_types.get(role, [])),
                "types_available": available.get(role, 0),
                "tiles": role_types.get(role, [])[:64],
            }
            for role in roles
        },
        "pieces": piece_report,
        "water": {
            "cells": water_cells,
            "components": components(cells, lambda c: role_of(c["tile"], roles) == "water"),
            "coast_edges": water_coast_edges(cells, roles),
        },
    }
    return report


# --------------------------------------------------------------------------
# policy
# --------------------------------------------------------------------------
def compare(baseline, current, watched=DEFAULT_WATCHED_ROLES):
    """Non-inferiority rules.  Returns [(severity, metric, base, now, note)]."""
    out = []

    def add(severity, metric, base, now, note=""):
        out.append({"severity": severity, "metric": metric,
                    "baseline": base, "now": now, "note": note})

    def ratio_floor(metric, base, now, factor, severity="block"):
        if base <= 0:
            return
        if now < base * factor:
            add(severity, metric, base, now, f"floor={factor:.2f}*baseline")

    if current["map"]["cells"] != current["map"]["expected_cells"]:
        add("block", "map.cells", current["map"]["expected_cells"],
            current["map"]["cells"], "cell count != diamond")
    if baseline["map"]["cells"] != current["map"]["cells"]:
        add("warn", "map.area", baseline["map"]["cells"], current["map"]["cells"],
            "different area: counts are compared as densities per 1000 cells")
    if current["tiles"]["unknown_cells"]:
        add("block", "tiles.unknown_cells", 0, current["tiles"]["unknown_cells"])

    ratio_floor("tiles.distinct", baseline["tiles"]["distinct"],
                current["tiles"]["distinct"], 0.95)
    ratio_floor("levels.span", baseline["levels"]["span"],
                current["levels"]["span"], 0.95)
    if current["levels"]["flat_share"] > baseline["levels"]["flat_share"] + 0.05:
        add("block", "levels.flat_share", baseline["levels"]["flat_share"],
            current["levels"]["flat_share"], "flatness regressed")
    if current["tiles"]["top_share"] > baseline["tiles"]["top_share"] + 0.05:
        add("block", "tiles.top_share", baseline["tiles"]["top_share"],
            current["tiles"]["top_share"], "one tile dominates more")
    if current["tiles"]["entropy_norm"] < baseline["tiles"]["entropy_norm"] - 0.05:
        add("block", "tiles.entropy_norm", baseline["tiles"]["entropy_norm"],
            current["tiles"]["entropy_norm"], "variety dropped")

    for role in watched:
        base_role = baseline["roles"].get(role, {})
        now_role = current["roles"].get(role, {})
        # Cells and pieces scale with map area, so they are compared as
        # densities; the number of distinct types does not scale.
        ratio_floor(f"roles.{role}.cells_per_1000",
                    base_role.get("cells_per_1000", 0.0),
                    now_role.get("cells_per_1000", 0.0), 0.95)
        ratio_floor(f"roles.{role}.types", base_role.get("types", 0),
                    now_role.get("types", 0), 0.90)

    for role in ("cliff", "watercliff", "shore"):
        base_piece = baseline["pieces"].get(role, {})
        now_piece = current["pieces"].get(role, {})
        if not base_piece.get("available"):
            continue
        ratio_floor(f"pieces.{role}.pieces_per_1000",
                    base_piece.get("pieces_per_1000_cells", 0.0),
                    now_piece.get("pieces_per_1000_cells", 0.0), 0.90)
        ratio_floor(f"pieces.{role}.types", base_piece.get("types", 0),
                    now_piece.get("types", 0), 0.90)
        if now_piece.get("unmatched_cells", 0) > base_piece.get("unmatched_cells", 0):
            add("block", f"pieces.{role}.unmatched_cells",
                base_piece.get("unmatched_cells", 0),
                now_piece["unmatched_cells"],
                "cell/sub is not a frame of that footprint")
        elif now_piece.get("unmatched_cells"):
            add("warn", f"pieces.{role}.unmatched_cells", 0,
                now_piece["unmatched_cells"],
                "pre-existing in the baseline; must not grow")
        # A partially covered piece is either an overlap at a join (normal) or
        # a half-stamped defect.  Old maps sit at 0-11%, so a jump must be
        # explained rather than silently accepted.
        base_share = base_piece.get("partial_share", 0.0)
        now_share = now_piece.get("partial_share", 0.0)
        if now_piece.get("pieces", 0) >= 20 and now_share > base_share + 0.05:
            add("warn", f"pieces.{role}.partial_share", base_share, now_share,
                "frames overwritten or half-stamped; explain the jump")
    return out


def render(report, violations=None):
    lines = []
    map_info = report["map"]
    tiles = report["tiles"]
    levels = report["levels"]
    lines.append(f"# {Path(report['state']).name}")
    lines.append("")
    lines.append(f"- map {map_info['width']}x{map_info['height']} "
                 f"base={map_info['base_level']} "
                 f"cells={map_info['cells']}/{map_info['expected_cells']}")
    lines.append(f"- tiles: distinct={tiles['distinct']} "
                 f"sets={tiles['distinct_sets']} "
                 f"top_share={tiles['top_share']:.3f} "
                 f"entropy={tiles['entropy_bits']:.2f}b "
                 f"({tiles['entropy_norm']:.2f} norm) "
                 f"unknown={tiles['unknown_cells']}")
    lines.append(f"- levels: {levels['min']}..{levels['max']} "
                 f"span={levels['span']} distinct={levels['distinct']} "
                 f"flat={levels['flat_share']:.3f} "
                 f"elevated={levels['elevated_cells']} cells / "
                 f"{levels['elevated_blocks']} blocks")
    lines.append("")
    lines.append("| role | cells | types | avail | pieces | frames | slots | partial |")
    lines.append("|---|---:|---:|---:|---:|---|---:|---:|")
    for role, info in report["roles"].items():
        if not info["cells"] and not report["pieces"].get(role, {}).get("pieces"):
            continue
        piece = report["pieces"].get(role, {})
        has_pieces = piece.get("available")
        pieces = piece.get("pieces", "-") if has_pieces else "n/a"
        frames = (json.dumps(piece.get("piece_frames", {}), ensure_ascii=False)
                  if has_pieces else "-")
        if has_pieces:
            slots = f"{len(piece.get('slots_used', []))}/{piece.get('slot_available', 0)}"
            avail = piece.get("slot_available", 0)
            partial = f"{piece.get('partial_share', 0.0):.2f}"
        else:
            slots = "-"
            avail = info["types_available"]
            partial = "-"
        lines.append(f"| {role} | {info['cells']} | {info['types']} | "
                     f"{avail} | {pieces} | {frames} | {slots} | {partial} |")
    lines.append("")
    lines.append(f"- water: cells={report['water']['cells']} "
                 f"components={report['water']['components']} "
                 f"coast_edges={report['water']['coast_edges']}")
    lines.append(f"- step edges: {json.dumps(levels['step_edges'], ensure_ascii=False)}")
    if violations:
        lines.append("")
        lines.append(f"## violations ({len(violations)})")
        for item in violations:
            lines.append(f"- [{item['severity']}] {item['metric']}: "
                         f"baseline={item['baseline']} now={item['now']} "
                         f"{item['note']}")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("state", type=Path)
    parser.add_argument("--ini", type=Path, default=DEFAULT_INI)
    parser.add_argument("--river", type=Path, default=DEFAULT_RIVER)
    parser.add_argument("--baseline", type=Path, default=None,
                        help="previous metrics JSON; enables non-inferiority checks")
    parser.add_argument("--json", type=Path, default=None)
    parser.add_argument("--markdown", type=Path, default=None)
    parser.add_argument("--watched-roles", default=",".join(DEFAULT_WATCHED_ROLES))
    args = parser.parse_args()

    if not args.state.exists():
        die(f"state not found: {args.state}")
    report = analyze(args.state, args.ini, args.river)

    violations = []
    if args.baseline:
        if not args.baseline.exists():
            die(f"baseline not found: {args.baseline}")
        baseline = json.loads(args.baseline.read_text(encoding="utf-8"))
        if baseline.get("schema") != report["schema"]:
            die(f"baseline schema {baseline.get('schema')} != {report['schema']}; "
                f"regenerate it with the current tool")
        watched = tuple(role for role in args.watched_roles.split(",") if role)
        violations = compare(baseline, report, watched)
        report["baseline"] = str(args.baseline)
        report["violations"] = violations

    text = render(report, violations)
    print(text)
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n",
                             encoding="utf-8")
    if args.markdown:
        args.markdown.parent.mkdir(parents=True, exist_ok=True)
        args.markdown.write_text(text + "\n", encoding="utf-8")
    return 1 if any(item["severity"] == "block" for item in violations) else 0


if __name__ == "__main__":
    sys.exit(main())
