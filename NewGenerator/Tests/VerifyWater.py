"""Check curve planning, native paving, and the exported temperate water fixtures."""

import argparse
from collections import defaultdict, deque
import configparser
import csv
from dataclasses import dataclass
from functools import cache
from itertools import groupby
import json
import math
from pathlib import Path
import struct
import sys

from VerifyCurveArchitecture import verify_curve_architecture
from VerifyDryCliffs import (check_output, check_stage_order, edge_grade, footprint, inside_local_size, local_bounds,
                             ramp_lengths, require, run, verify_main_cliff_access)

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "Tools"))
from CheckTerrain import map_cells, verified_dry_contacts


DIRECTIONS = ((0, -1), (1, 0), (0, 1), (-1, 0))
SHORE_OFFSETS = {5, 6, 13, 14, 21, 22, 29, 30}
SHORE_WAVE_GAIN = 1.30
# Shore41/42 offsets from the four placements in 特殊水岸沙地范围.yrm.
LANDMARK_BEACH = {
    41: ({(1,-1),(2,-1),(3,-1),(0,0),(-1,1),(-1,2),(-1,3)},
         {(1,-2),(2,-2),(3,-2),(0,-1),(-1,0),(-2,1),(-2,2),(-2,3)}),
    42: ({(2,-1),(3,-1),(1,0),(4,0),(0,1),(1,1),(5,1),(6,1),(-1,2),(0,3),(0,4)},
         {(1,-2),(2,-2),(3,-2),(0,-1),(1,-1),(4,-1),(-1,0),(0,0),(5,0),(6,0),
          (-2,1),(-1,1),(-2,2),(-1,3),(-1,4)}),
}


@dataclass(frozen=True)
class WaterCase:
    width: int
    height: int
    seed: int
    water: int
    cliffs: int
    connectivity: int
    layout: str
    wave: int = 50
    slopes: int = 50


CASES = {
    "lake": WaterCase(112, 112, 4817, 6, 0, 0, "inland"),
    "river": WaterCase(144, 156, 1002, 45, 0, 0, "inland"),
    "high-water": WaterCase(144, 156, 1002, 100, 0, 0, "broad-lake"),
    "inlet": WaterCase(144, 156, 3, 100, 0, 0, "inlet"),
    "four-corners": WaterCase(144, 156, 4817, 100, 0, 0, "four-corners"),
    "mixed": WaterCase(144, 156, 1002, 45, 100, 25, "inland"),
}
FEEDBACK_CASES = {
    "batch-0001": WaterCase(200, 200, 1065568854, 53, 100, 62, "inland", 100, 91),
    "batch-0002": WaterCase(200, 200, 3926061219, 28, 100, 38, "inland", 100, 96),
    "batch-0003": WaterCase(200, 200, 2848114583, 67, 100, 73, "inland", 100, 72),
    "batch-0004": WaterCase(200, 200, 1417254823, 40, 100, 96, "inland", 100, 76),
    "batch-0005": WaterCase(200, 200, 3473068988, 81, 100, 26, "coastal", 100, 15),
}
SHORE_CASES = {
    "tiered-river": WaterCase(200, 200, 4223251917, 14, 100, 53, "inland", 32, 18),
    "wet-massif": WaterCase(200, 200, 1668541573, 62, 100, 6, "inland", 26, 56),
    "wet-edge-access": WaterCase(200, 200, 2485947920, 43, 100, 77, "inland", 23, 32),
    "river-lake-junction": WaterCase(200, 200, 3080203334, 23, 100, 28, "inland", 34, 24),
    "river-ending-in-lake": WaterCase(144, 156, 7, 40, 0, 0, "inland", 100),
    "shore-edge": WaterCase(200, 200, 4045306554, 100, 100, 70, "coastal", 100, 60),
    "ramp-clearance": WaterCase(200, 200, 1490420960, 90, 100, 70, "coastal", 100, 53),
    "unclosable-island": WaterCase(200, 200, 871115102, 45, 100, 17, "inland", 100, 81),
    "ramp-approach": WaterCase(200, 200, 2067596155, 79, 100, 73, "coastal", 100, 35),
    "water-bridge-y": WaterCase(144, 156, 1, 40, 0, 100, "inland", 100),
    "water-bridge-x": WaterCase(144, 156, 7, 40, 0, 100, "inland", 100),
    "water-bridge-clearance-y": WaterCase(151, 196, 197656849, 8, 85, 80, "inland", 100, 59),
}


def table(path):
    with path.open(encoding="utf-8", newline="") as source:
        return list(csv.DictReader(source, delimiter="\t"))


def contours(path):
    guides = {}
    for line in path.read_text(encoding="ascii").splitlines():
        if line.startswith("contour "):
            _, index, level, closed, _ = line.split()
            edges = []
            guides[int(index)] = (bool(int(closed)), int(level), edges)
        else:
            edges.append(tuple(map(int, line.split())))
    return guides


def neighbors(at):
    x, y = at
    return {(x + dx, y + dy) for dx, dy in DIRECTIONS}


def connected(cells):
    remaining = cells.copy()
    frontier = [remaining.pop()]
    for at in frontier:
        added = remaining & neighbors(at)
        remaining.difference_update(added)
        frontier.extend(added)
    return not remaining


def native_water_frames(ini_path, tiles):
    ini = configparser.ConfigParser(interpolation=None, strict=False, inline_comment_prefixes=(";",))
    ini.read(ini_path, encoding="latin-1")
    sections = {int(section[7:]): section for section in ini.sections() if section.lower().startswith("tileset")}
    counts = {index: ini.getint(section, "TilesInSet", fallback=0) for index, section in sections.items()}
    shore = ini.getint("General", "ShorePieces")
    water = ini.getint("General", "WaterSet")
    green = ini.getint("General", "GreenTile")
    bridge = ini.getint("General", "WaterBridge")
    def base(family):
        return sum(count for index, count in counts.items() if index < family)

    @cache
    def template(family, slot):
        prefix = ini.get(sections[family], "FileName").lower()
        data = (tiles / f"{prefix}{slot:02}.tem").read_bytes()
        width, height = struct.unpack_from("<II", data)
        frames = {}
        for sub in range(width * height):
            offset, = struct.unpack_from("<I", data, 16 + 4 * sub)
            if offset:
                frames[sub] = tuple(data[offset + 41:offset + 43])
        return base(family) + slot - 1, width, frames

    fill, beach = base(water) + 8, base(green)
    wet_subtiles = {(fill, 0)}
    bridge_base = base(bridge)
    wet_subtiles.update((bridge_base,sub) for sub in (2,3,4,5))
    wet_subtiles.update((bridge_base+1,sub) for sub in (1,2,5,6))
    mixed_landmarks = set()
    widths = {}
    for slot in range(1, 43):
        tile, width, frames = template(shore, slot)
        widths[tile] = width
        for sub, (terrain, _) in frames.items():
            if terrain in (9, 10):
                wet_subtiles.add((tile, sub))
                if slot >= 41 and terrain == 10:
                    mixed_landmarks.add((tile, sub))

    # Look up art on the entire diamond, including native junctions and
    # wing frames which do not themselves appear in the walk graph.
    families = {base(f)+s-1: (f, s) for f, count in counts.items() for s in range(1, count+1)}

    @cache
    def land(tile, sub):
        if (tile, sub) == (0, 0):
            return 0
        return template(*families[tile])[2][sub][0]

    @cache
    def bridge_walk_frames(*, with_paths=False):
        ordinary = ((ini.getint("General", "CliffSet"), 40), (shore, 42), (green, 1), (bridge, 2))
        ramps = ((ini.getint("General", "SlopeSetPieces"), 10), (ini.getint("General", "RampBase"), 18))
        flat = {(0, 0)}
        ramp_slopes = {}
        for family, count in ordinary:
            for slot in range(1, count + 1):
                tile, _, frames = template(family, slot)
                flat.update((tile, sub) for sub, frame in frames.items() if frame == (14, 0))
        for family, count in ramps:
            for slot in range(1, count + 1):
                tile, _, frames = template(family, slot)
                ramp_slopes.update(((tile, sub), slope) for sub, (terrain, slope) in frames.items() if terrain != 15)
        if with_paths:
            # Select via the active theater. A path may replace flat
            # ground at either end, or the native tread itself.
            roads = ('DirtRoadCurve', 'DirtRoadStraight', 'DirtRoadJunction', 'PavedRoads',
                     'PavedRoadEnds', 'DirtRoadSlopes', 'PavedRoadSlopes')
            covers = ('RoughTile','ClearToRoughLat','GreenTile','ClearToGreenLat',
                      'SandTile','ClearToSandLat','PaveTile','ClearToPaveLat')
            for name in (*roads, 'WaterCliffs', *covers):
                if not ini.has_option('General', name):
                    continue
                family = ini.getint('General', name)
                prefix = ini.get(sections[family], 'FileName').lower()
                for slot in range(1, counts[family] + 1):
                    if not (tiles / f'{prefix}{slot:02}.tem').is_file():
                        continue
                    tile, _, frames = template(family, slot)
                    for sub, (terrain, slope) in frames.items():
                        floor = name in covers and (terrain<=6 or 11<=terrain<=14)
                        if not slope and (name in roads or terrain == 14 or floor):
                            flat.add((tile, sub))
                        elif name in roads and terrain != 15:
                            ramp_slopes[tile, sub] = slope
        return flat, ramp_slopes, land

    return wet_subtiles, widths, fill, beach, mixed_landmarks, bridge_walk_frames


def verify_offset_runs(owners, contours, widths):
    by_contour = defaultdict(dict)
    first = min(widths)
    for (x, y), row in owners.items():
        if row["structure"] != "shore":
            continue
        tile, sub = int(row["tile"]), int(row["subTile"])
        width = widths[tile]
        by_contour[int(row["contour"])][x - sub % width, y - sub // width, tile] = tile - first + 1
    longest = 0
    for index, pieces in by_contour.items():
        # Footprints are listed in the order of their native connections.
        offsets = [slot in SHORE_OFFSETS for slot in pieces.values()]
        if contours[index][0]:
            offsets += offsets[:2]
        length = 0
        for offset in offsets:
            length = length + 1 if offset else 0
            longest = max(longest, length)
        require(longest <= 2, f"shore {index}: three consecutive native offset pieces")
    return longest


def hidden_apron(cells, at, datum):
    # Independently reproduce the isometric sightline on actual subcells.
    # Two units of height cover one diagonal step at this projection.
    x, y = at
    return any((q := cells.get((x + n, y + n))) is not None and q[2] >= datum + 2 * n
               for n in range(1, 8))


def verify_landmarks(owners, widths, projections, cells, wet, beach_tile):
    anchors = defaultdict(lambda: defaultdict(set))
    base = min(widths)
    for (x, y), row in owners.items():
        tile, sub = int(row["tile"]), int(row["subTile"])
        if row["structure"] == "shore" and tile >= base + 40:
            width = widths[tile]
            anchors[tile - base + 1][x - sub % width, y - sub // width].add((x, y))
    allowed = set()
    windows = []
    for slot, positions in anchors.items():
        for (x, y), frames in positions.items():
            require(f"({x},{y})" in projections, f"SHORE{slot}: no curve projection for {(x, y)}")
            require(all(max(abs(a - x), abs(b - y)) >= 45 for a, b in positions.keys() - {(x, y)}),
                    f"SHORE{slot}: repeated landmark near {(x, y)}")
            minimum, extension = LANDMARK_BEACH[slot]
            required = {(x + dx, y + dy) for dx, dy in minimum}
            datum = cells[x, y][2]
            missing = {at for at in required if cells.get(at) != (beach_tile, 0, datum, 0)
                       and not (at in cells and hidden_apron(cells, at, datum))
                       and not (owners.get(at, {}).get("structure") == "shore" and at not in wet
                                and cells[at][2:] == (datum, 0))}
            require(not missing, f"SHORE{slot} at {(x, y)}: missing minimum sand at {sorted(missing)}")
            maximum = required | {(x + dx, y + dy) for dx, dy in extension}
            allowed.update(maximum)
            xx, yy = zip(*({(x, y)} | frames | maximum))
            windows.append((slot, (x, y), range(min(xx), max(xx)+1), range(min(yy), max(yy)+1), frames))
    for slot, origin, xs, ys, frames in windows:
        excess = {(x, y) for x in xs for y in ys if (x, y) not in allowed
                  and any(max(abs(x-a), abs(y-b)) <= 2 for a, b in frames)
                  and cells.get((x, y)) == (beach_tile, 0, cells[origin][2], 0)}
        require(not excess, f"SHORE{slot} at {origin}: sand outside the maximum at {sorted(excess)}")
    return tuple(len(anchors[slot]) for slot in (41, 42))


def shore_terminals(ports):
    result = set()
    for p in ports:
        if p["family"] == 1:
            x, y = p["x"], p["y"]
            dx, dy = DIRECTIONS[p["facing"]]
            result.add(((x+dx, y+dy), (x, y)))
    return result


def verify_shore_apron(cells, wet, painted, shore_tiles, beach_tile, terminals=(), *, evidence=()):
    first_landmark = min(shore_tiles) + 40
    missing = []
    for (x, y), frame in painted.items():
        if frame["structure"] != "shore" or (x, y) in wet or cells[x, y][0] >= first_landmark:
            continue
        datum = cells[x, y][2]
        for dx, dy in DIRECTIONS:
            at = (x + dx, y + dy)
            cell = cells.get(at)
            if cell is None or at in wet or ((x, y), at) in terminals or ((x, y), at) in evidence:
                continue
            tile, _, elevation, slope = cell
            neighbor = painted.get(at, {}).get("structure")
            if elevation == datum and not slope and (tile == beach_tile or neighbor in ("shore", "water-bridge")):
                continue
            if not hidden_apron(cells, at, datum):
                missing.append(((x, y), at))
    require(not missing, f"shore land face lacks same-level sand or shore at {missing[:12]} ({len(missing)} faces)")


def verify_beach(path, cells, wet, painted, contours, beach_tile):
    courses = defaultdict(list)
    inner_cells, outer_cells = set(), set()
    for row in table(path):
        index, width = int(row["contour"]), int(row["width"])
        courses[index].append((width, bool(row["outer-x"])))
        if not width:
            continue
        inner = int(row["x"]), int(row["y"])
        require(inner not in inner_cells and inner not in painted and inner not in wet,
                f"duplicate or occupied beach cell {inner}")
        require(cells[inner] == (beach_tile, 0, contours[index][1], 0), f"missing first layer of GreenTile at {inner}")
        inner_cells.add(inner)
        if row["outer-x"]:
            outer = int(row["outer-x"]), int(row["outer-y"])
            require(outer not in outer_cells and outer not in painted and outer not in wet,
                    f"duplicate or occupied outer apron at {outer}")
            require(max(abs(outer[0] - inner[0]), abs(outer[1] - inner[1])) == 1, f"outer apron is detached at {outer}")
            require(cells[outer] == (beach_tile if width == 2 else 0, 0, contours[index][1], 0), f"wrong beach width at {inner}")
            outer_cells.add(outer)
        else:
            require(width == 1, f"missing second beach cell at {inner}")
    require(not inner_cells & outer_cells, "first and second beach layers overlap")
    widths = set()
    longest = 0
    for index, course in courses.items():
        widths.update(width for width, _ in course)
        loop = course + course if contours[index][0] else course
        for width, run in groupby(loop, key=lambda station: station[0]):
            if width:
                require(width in (1, 2), f"invalid beach width {width}")
                segment = list(run)
                if min(len(course), len(segment)) > 6:
                    require(width == 1 and not any(outer for _, outer in segment[6:]),
                            f"shore {index}: six-cell beach rule exceeded with room to widen")
                longest = max(longest, min(len(course), len(segment)))
    require({1, 2} <= widths, f"beach widths={widths}")
    return longest


def published_decks(directory, overlays, bounds, flat, links, *, structural=False, passages=None):
    from VerifyFinishing import rows, structural_overlays
    overlays = structural_overlays(directory, overlays)
    # The structural plan already separates scenic half-spans. Random
    # damage on an otherwise complete span only exists in the final state.
    breaks = {"scenic"} if structural else {"broken", "scenic"}
    gaps = {r['node']:r for r in rows(directory, "bridge-damage") if r["condition"] in breaks}
    # The final route table is cumulative. Each paving pass records only its new lanes.
    stamps = rows(directory, 'bridge-stamps') + rows(directory / 'supplement', 'bridge-stamps')
    deck = defaultdict(set)
    for row in stamps:
        p = int(row['x']), int(row['y'])
        require(overlays.get(p) == (int(row['type']), int(row['frame'])), f'YRM deck missing at {p}')
        deck[row['node']].add(p)
    require(len(overlays) == len(stamps) == sum(map(len, deck.values())), 'overlapping or stray deck')
    axes = {}
    if not stamps:
        return axes
    records = directory / 'supplement' / 'planned-ground-bridges.tsv'
    if not records.is_file():
        records = directory / 'confirmed-ground-bridges.tsv'
    for row in table(records):
        if 'exit' in (row['first-service'], row['last-service']):
            continue
        a = int(row['first-x']), int(row['first-y'])
        b = int(row['last-x']), int(row['last-y'])
        level = int(row['level'])
        along_x = a[1] == b[1]
        length = abs(b[0] - a[0]) + abs(b[1] - a[1])

        def at(station, lane):
            return (a[0] + station, a[1] + lane) if along_x else (a[0] + lane, a[1] + station)

        require(length and at(length, 0) == b, f'invalid bridge axis at {a}')
        footprint = deck[row['node']]
        require(footprint, f'missing deck at {a}')
        # A low span stamps all three lanes across its complete length.
        # For an elevated span only the landings are linked. Retain the
        # ground plane and its own connectivity beneath the deck.
        # Overlay type definitions in MapGenBridgeTiles.h and PreviewHarness.
        low = {74 <= overlays[p][0] <= 101 or 205 <= overlays[p][0] <= 232 for p in footprint}
        require(len(low) == 1, f'mixed deck types at {a}')
        if True in low:
            require(footprint == {at(i, k) for k in (-1, 0, 1) for i in range(length + 1)},
                    f'incomplete low bridge at {a}')
            gap = gaps.get(row['node'])
            coord = 'x' if along_x else 'y'
            if passages is not None and not gap:
                # Sever axial travel across one transverse seam. The rest
                # of the deck remains usable from its own shore.
                middle = length//2
                passages[row['node']] = [(at(middle,k),at(middle+1,k)) for k in (-1,0,1)]
            for p in footprint:
                if gap and int(gap['first-'+coord]) < p[0 if along_x else 1] < int(gap['last-'+coord]):
                    flat.pop(p,None)
                    continue
                axes[p] = along_x
                if inside_local_size(p, level, 0, bounds):
                    flat[p] = level
        elif row['node'] not in gaps:
            for lane in (-1, 0, 1):
                p, q = at(-1, lane), at(length + 1, lane)
                if flat.get(p) == flat.get(q) == level:
                    links[p].add(q)
                    links[q].add(p)
                    if passages is not None:
                        passages.setdefault(row['node'],[]).append((p,q))
    return axes


def covered_clear(cells, land):
    """Lua tile classification. Test the +2,+2 position before LocalSize clipping."""
    hidden = set()
    for (x, y), (tile, sub, z) in cells.items():
        above = cells.get((x+2, y+2))
        if (above and above[2] >= z+4 and land(tile, sub) in (0, 13)
                and land(*above[:2]) in (7, 8, 15)):
            hidden.add((x, y))
    return hidden


def published_walk_graph(directory, native_frames, ordinary=None, artifact=None, *, structural=False, repaired=False,
                         passages=None):
    artifact = artifact or directory / "map.yrm"
    _, decoded = map_cells(artifact, include_bridge_repair_huts=True)
    cells, overlays, blocked = {}, {}, set()
    for line in decoded.splitlines()[1:]:
        if line.startswith('# bridge-repair-hut '):
            blocked.add(tuple(map(int, line.split()[2:])))
        if not line.startswith('#'):
            x, y, tile, sub, level, _, *overlay = map(int, line.split())
            cells[x, y] = tile, sub, level
            if overlay and overlay[-2] != -1:
                overlays[x, y] = tuple(overlay[-2:])
    from VerifyFinishing import rows, point
    if structural:
        cells = {(x,y):(tile,sub,z) for x,y,tile,sub,z,_ in footprint(directory / 'economy.state')}
    else:
        blocked.update(point(r) for r in rows(directory,'nature'))
        blocked.update(point(r) for r in rows(directory,'minerals') if r['kind']=='pillar')
        for r in rows(directory,'technology'):
            x,y = point(r)
            blocked.update((x+i,y+j) for i in range(int(r['width'])) for j in range(int(r['height'])))
    fixed = directory / 'junction-frames.tsv'
    if fixed.exists():
        blocked.update((int(row['x']), int(row['y'])) for row in table(fixed))
    bounds = local_bounds(artifact.parent)
    flat_frames, ramp_slopes, land = native_frames
    hidden = covered_clear(cells, land)
    blocked.update(hidden)
    if not structural and (directory/'cliff-backs.tsv').is_file():
        trace = rows(directory,'cliff-backs')
        observed = set(map(point,trace))
        require(observed == hidden and len(trace) == len(hidden),
                f'{directory}: cliff backs disagree with YRM at {sorted(observed ^ hidden)[:3]}')
        for r in trace:
            p = point(r)
            dx, dy = p[0]+2, p[1]+2
            low, high = cells[p], cells[dx,dy]
            require((int(r['terrain']),int(r['level']),int(r['rock-x']),int(r['rock-y']),
                     int(r['rock-terrain']),int(r['rock-level'])) ==
                    (land(*low[:2]),low[2],dx,dy,land(*high[:2]),high[2]),
                    f'{directory}: incorrect cliff cover from {p} to {(dx,dy)}')
    flat = {at: level for at, (tile, sub, level) in cells.items() if at not in blocked
            and (tile, sub) in flat_frames and inside_local_size(at, level, 0, bounds)}
    ramp_steps = defaultdict(set)
    # A repaired game keeps its final terrain and objects. Only repairable
    # decks are restored. Scenic breaks and one-bank exits stay separated.
    axes = published_decks(directory, overlays, bounds, flat, ramp_steps, structural=structural or repaired,
                           passages=passages)
    # Compare native YRM grades with the pre-grading layer, which already
    # contains every fixed ramp. A new grade may be entered from any edge
    # whose two world-space corner heights agree, including a flat side.
    if ordinary is None:
        ordinary = {}
    original = directory / 'before-hills.state'
    if not structural and original.exists():
        for x, y, _, _, _, old_slope in footprint(original):
            at = x, y
            if old_slope or at in blocked:
                continue
            tile, sub, z = cells[at]
            slope = ramp_slopes.get((tile, sub))
            if slope and inside_local_size(at, z, slope, bounds):
                require(at not in axes, f'ordinary slope displaced a bridge at {at}')
                ordinary[at] = tile, z, slope
        for at, cell in ordinary.items():
            for d, (dx, dy) in enumerate(DIRECTIONS):
                q = at[0]+dx, at[1]+dy
                if q in axes and axes[q] != bool(dx):
                    continue
                neighbor = ordinary.get(q) or ((0, flat[q], 0) if q in flat else None)
                if neighbor and edge_grade(cell, d) == edge_grade(neighbor, d ^ 2):
                    ramp_steps[at].add(q)
                    ramp_steps[q].add(at)
    ramps = directory / 'ramp-courses.txt'
    courses = ramps.read_text(encoding='ascii').splitlines()[1:] if ramps.is_file() else []
    for course in courses:
        route = [tuple(map(int, point.split(","))) for point in course.split()[3:]]
        require(len(route)==len(set(route)), f"repeated cell in published ramp course {course}")
        native = {}
        for at in route:
            tile, sub, level = cells[at]
            slope = 0 if (tile, sub) in flat_frames else ramp_slopes.get((tile, sub))
            require(slope is not None, f"published ramp course hits a blocking frame at {at}")
            native[at] = (tile, level, slope)
        if any(not inside_local_size(at, level, slope, bounds) for at, (_, level, slope) in native.items()):
            continue
        require(hidden.isdisjoint(route), f"cliff covers a fixed ramp course at {hidden.intersection(route)}")
        for at, peer in zip(route, route[1:]):
            direction = DIRECTIONS.index((peer[0] - at[0], peer[1] - at[1]))
            require(edge_grade(native[at], direction) == edge_grade(native[peer], direction ^ 2),
                    f"published ramp course loses its native grade between {at} and {peer}")
            if at not in hidden and peer not in hidden:
                ramp_steps[at].add(peer)
                ramp_steps[peer].add(at)

    def steps(at):
        available = ramp_steps.get(at, set())
        if at in flat:
            for peer in neighbors(at):
                along_x = at[1] == peer[1]
                if flat.get(peer) == flat[at] and axes.get(at, along_x) == axes.get(peer, along_x) == along_x:
                    available = available | {peer}
        return available

    return flat, steps


def verify_published_bridge_routes(directory, crossings, native_frames):
    flat, steps = published_walk_graph(directory, native_frames)

    def distance(starts, goals, limit, excluded=frozenset()):
        seen = set(starts) & flat.keys()
        queue = deque((at, 0) for at in seen)
        while queue:
            at, walked = queue.popleft()
            if at in goals:
                return walked
            if walked == limit:
                continue
            for peer in steps(at) - seen - excluded:
                seen.add(peer)
                queue.append((peer, walked + 1))
        return None

    for near, far, wet_deck in crossings:
        require(distance(near, far, 5) == 5, f"published WaterBridge lost its five-cell crossing from {near} to {far}")
        bypass = distance(near, far, 20, wet_deck)
        require(bypass is None, f"published WaterBridge has a {bypass}-cell bypass from {near} to {far}")


def walk_components(flat, steps, ordinary):
    surface = flat.keys() | ordinary.keys()
    components = {}
    sizes, grades = {}, {}
    for start in sorted(surface, key=lambda p: (p[1], p[0])):
        if start in components:
            continue
        component = len(sizes) + 1
        components[start] = component
        queue = [start]
        for at in queue:
            for peer in steps(at):
                if peer not in components:
                    components[peer] = component
                    queue.append(peer)
        sizes[component] = sum(at in flat for at in queue)
        grades[component] = sum(at in ordinary for at in queue)
    return components, sizes, grades


def verify_published_access(directory, native_frames, artifact=None):
    ordinary = {}
    flat, steps = published_walk_graph(directory, native_frames, ordinary, artifact)
    surface = flat.keys() | ordinary.keys()
    components, sizes, grades = walk_components(flat, steps, ordinary)
    regions = table(directory / "walk-regions.tsv")
    require(sizes == {int(r["component"]): int(r["flat-cells"]) for r in regions},
            "published walk components differ from the final report")
    require(grades == {int(r["component"]): int(r.get("slope-cells", 0)) for r in regions},
            "published ordinary slopes differ from the final report")
    for row in table(directory / "walking-connectivity.tsv"):
        upper = int(row["upper-x"]), int(row["upper-y"])
        lower = int(row["lower-x"]), int(row["lower-y"])
        actual = tuple(components[p] if p in surface else 0 for p in (upper, lower))
        require(actual == (int(row["upper-component"]), int(row["lower-component"])),
                f"published walk components differ at {upper} and {lower}")
        status = "endpoint-blocked" if 0 in actual else (
            "connected" if actual[0] == actual[1] else "disconnected")
        require(row["status"] == status, f"wrong published walk status at {upper} and {lower}")
    return flat, components


def verify_water_bridges(directory, actual, cells, wet, painted, beach_tile, bridge_walk_frames, name):
    path = directory / "water-bridges.tsv"
    if not path.exists():
        require(not name.startswith("water-bridge-"), "the native cross-river fixture did not place a bridge")
        return
    confirmed = table(directory / "confirmed-water-bridges.tsv")
    actual_rows = table(path)
    require(len(confirmed) == len(actual_rows), "a fixed bridge bank was removed during paving")
    confirmed_wet = {(int(row["x"]), int(row["y"])) for row in table(directory / "confirmed-water.tsv")}
    stages = {(x, y): (t, sub, z, slope) for x, y, t, sub, z, slope in footprint(directory / "water-bridge-stamps.state")}
    beach = {(int(row["x"]), int(row["y"])): row for row in table(directory / "beach-widths.tsv") if int(row["width"])}
    groups = defaultdict(list)
    for planned, row in zip(confirmed, actual_rows):
        fields = ("tile", "x", "y", "bank", "entry-x", "entry-y", "exit-x", "exit-y")
        require(all(planned[key] == row[key] for key in fields), "paving moved an approved WaterBridge port")
        groups[int(row["bridge"])].append(row)
        ports = (int(row["entry-x"]), int(row["entry-y"])), (int(row["exit-x"]), int(row["exit-y"]))
        edges = actual[int(row["contour"])][2]
        first, last = map(int, (row["first"], row["last"]))
        require(last - first == 1 and (edges[first][:2], edges[last % len(edges)][:2]) == ports,
                "the actual shore did not preserve the bridge's two-cell interval")
    orientations = set()
    crossings = []
    for rows in groups.values():
        a, b = rows
        require([r["bank"] for r in rows] == ["0", "1"], "a bridge must replace one interval on each bank")
        y_crossing = a["entry-y"] == a["exit-y"]
        orientations.add("y" if y_crossing else "x")
        x, y, tile = map(int, (a["x"], a["y"], a["tile"]))
        def at_depth(lane, depth):
            return (x + lane, y + depth) if y_crossing else (x + depth, y + lane)

        crossings.append((tuple(at_depth(lane, -1) for lane in range(2)),
                          tuple(at_depth(lane, 4) for lane in range(2)),
                          {at_depth(lane, depth) for lane in range(2) for depth in (1, 2)}))
        datum = actual[int(a["contour"])][1]
        require(int(a["open-water-width"]) <= 1, "bridge widened the natural channel allowance")
        distance = int(a["route-before"])
        require(distance == -1 or distance - 5 > 15, "bridge does not save more than 15 cells")
        for lane in range(2):
            for depth in range(4):
                at = at_depth(lane, depth)
                dx, dy = at[0] - x, at[1] - y
                sub = dy * (2 if y_crossing else 4) + dx
                require(cells[at] == stages[at] == (tile, sub, datum, 0), f"fixed bridge frame changed at {at}")
                require(painted[at]["structure"] == "water-bridge" and (at in wet) == (depth in (1, 2)),
                        f"bridge deck changed the river's wet side at {at}")
            for depth, outward in ((-1,-1), (4,1)):
                at = at_depth(lane, depth)
                require(at not in confirmed_wet, f"bridge landing was still wet at structural confirmation at {at}")
                require(cells.get(at) == (beach_tile, 0, datum, 0) and at in beach,
                        f"bridge landing did not join the ordinary beach course at {at}")
                row = beach[at]
                if row["outer-x"]:
                    outside = (at[0], at[1]+outward) if y_crossing else (at[0]+outward, at[1])
                    require((int(row["outer-x"]), int(row["outer-y"])) == outside,
                            f"bridge landing widened away from its walking approach at {at}")
    if name.startswith("water-bridge-"):
        require(name[-1] in orientations, f"bridge fixture is missing its {name[-1]} crossing")
    if name == "water-bridge-clearance-y":
        require((29, 156) not in confirmed_wet and (29, 156) not in wet,
                "the original landing was flooded by the curve insertion")
        require(any((row["x"], row["y"]) == ("28", "152") for row in confirmed),
                "the original crossing site was not preserved")
    verify_published_bridge_routes(directory, crossings, bridge_walk_frames(with_paths=True))


def map_edges(at, width, height):
    x, y = at
    return {i for i, distance in enumerate((x-y+width-1, width-1-x+y, x+y-width-1, width+2*height-x-y))
            if distance == 0}


def width_samples(wet, course, cells, junctions):
    widths = []
    for index, at in enumerate(course):
        if at not in wet:
            continue
        if any(abs(at[0]-x) + abs(at[1]-y) <= 16 for x, y in junctions):
            continue
        before, after = course[max(0, index-2)], course[min(len(course)-1, index+2)]
        dx, dy = after[0]-before[0], after[1]-before[1]
        length = math.hypot(dx, dy)
        if not length:
            continue
        count = 1
        ends = []
        for side in (-1, 1):
            def sample(distance):
                return (math.floor(at[0] + 0.5 - side * distance * dy / length),
                        math.floor(at[1] + 0.5 + side * distance * dx / length))

            distance = 1
            while sample(distance) in wet:
                count += 1
                distance += 1
            ends.append(sample(distance) in cells)
        if all(ends):
            widths.append(count)
    return widths


def course_bend(course):
    # Compare the inland reach against its chord. Mouth adjustments should
    # not count as bends in the interior of the map.
    interior = course[3:-3]
    if len(interior) < 3:
        return 0.0
    x, y = interior[0]
    dx, dy = interior[-1][0] - x, interior[-1][1] - y
    chord = math.hypot(dx, dy)
    if not chord:
        return 0.0
    return max(abs(dx * (b - y) - dy * (a - x)) for a, b in interior) / chord


def sustained_turn(course):
    interior = course[2:-2]
    bearings = [math.atan2(b[1]-a[1], b[0]-a[0]) for a, b in zip(interior, interior[4:])]
    changes = [abs(math.remainder(after-before, math.tau)) for i, before in enumerate(bearings)
               for after in bearings[i+4:i+10]]
    return math.degrees(max(changes, default=0.0))


def longest_straight_reach(course, endpoints=None):
    longest = 0.0
    for i, (x, y) in enumerate(course):
        for j in range(i+2, len(course)):
            if endpoints is not None and not endpoints((x, y), course[j]):
                continue
            dx, dy = course[j][0]-x, course[j][1]-y
            chord = math.hypot(dx, dy)
            if chord > longest and all(abs(dx * (b-y) - dy * (a-x)) <= 2.5 * chord for a, b in course[i:j+1]):
                longest = chord
    return longest


def follows_same_edge(a, b, width, height):
    def margins(at):
        x, y = at
        return width + x - y, width + y - x, x + y - width, width + 2 * height - x - y

    return any(max(first,last) <= 22 and abs(first-last) <= 7 for first,last in zip(margins(a),margins(b)))


def facing_banks(banks, wet, owners):
    # Cross only continuous water, counting each section once. The two
    # ends must belong to distinct arcs on the same water body.
    faces = {edge: i for i, edges in banks.items() for edge in edges}
    for (x, y, facing), i in faces.items():
        dx, dy = DIRECTIONS[facing]
        at = (x + dx, y + dy)
        if wet.get(at) != owners[i]:
            continue
        while wet.get(at) == owners[i]:
            at = (at[0] + dx, at[1] + dy)
        j = faces.get((*at, facing ^ 2))
        if j is not None and j > i and owners[j] == owners[i]:
            yield (x, y), at, dx, dy


def verify_valley_sections(banks, wet, owners, snapshot):
    levels = {(x, y): level for x, y, _, _, level, _ in footprint(snapshot)}

    def stepped(at, dx, dy):
        # A distant hill past a descent, inlet or a gap does not belong
        # to this bank. Require each of the three shelves in order.
        previous = 0
        for _ in range(42):
            level = levels.get(at)
            if at in wet or not level or level not in (previous, previous + 4):
                return False
            if level == 12:
                return True
            previous = level
            at = at[0] + dx, at[1] + dy
        return False

    long_banks = {i: edges for i, edges in banks.items() if len(edges) >= 100}
    count = sum(stepped(a, -dx, -dy) and stepped(b, dx, dy)
                for a, b, dx, dy in facing_banks(long_banks, wet, owners))
    require(count >= 10, f"{snapshot.name}: only {count} river sections rise to 4, 8 and 12 on both banks")


def check_sockets(directory, ports, actual, owners):
    claims = set()
    for p in ports:
        at, i, start = (p['x'], p['y']), p['contour'], p['start']
        require((i, start) not in claims, f'{directory}: endpoint claimed twice at {at}')
        claims.add((i, start))
        closed, level, line = actual[i]
        require(not closed and level == p['level'] and line, f'{directory}: invalid terminal at {at}')
        dx, dy = DIRECTIONS[p['facing']]
        mate = at[0]+dx, at[1]+dy
        edge = line[0 if start else -1]
        outward = (p['facing'] + (3 if start else 1)) % 4
        require(edge == (*mate, outward) and p['side'] == (1 if outward in (1, 2) else 2),
                f'{directory}: terminal orientation at {at} does not match edge {edge}')
        kind = ('cliff', 'shore', 'water-cliff')[p['family']]
        require(owners[at]['structure'] == 'junction' and owners[mate]['structure'] == kind
                and int(owners[mate]['contour']) == i, f'{directory}: missing native mate at {mate}')


def read_water_owners(directory, phase, regions):
    owners = {}
    for row in table(directory / phase):
        at = int(row["x"]), int(row["y"])
        region = int(row["region"])
        require(region in regions and at not in owners and row["level"] == regions[region].get("level", "0"),
                f"{phase}: invalid water level or duplicate owner at {at}")
        owners[at] = region
    require(set(owners.values()) == regions.keys(), f"{phase}: region lost or added")
    return owners


def verify_water_plan(directory, wet_frames, shore_tiles, fill_tile, beach_tile, mixed_landmarks, bridge_walk_frames,
                      name, width, height, expected_layout, *, live_survey=False, read=None, artifact=None):
    clipped_terminals = None
    layout, = table(directory / "water-layout.tsv")
    require(layout["layout"] == expected_layout, f"expected {expected_layout}, got {layout['layout']}")
    regions = {int(row["region"]): row for row in table(directory / "water-regions.tsv")}
    kinds = [row["kind"] for row in regions.values()]
    if name in ("lake", "high-water"):
        require(kinds == ["lake"], "expected one enclosed lake")
    branches = [(int(row["region"]), [tuple(map(int, point.split(","))) for point in row["centreline"].split()])
                for row in table(directory / "river-branches.tsv")]
    joins = [(int(row["region"]), [tuple(map(int, point.split(","))) for point in row["centreline"].split()])
             for row in table(directory / "river-joins.tsv")]
    if name in ("river", "mixed"):
        require(kinds.count("river") + len(joins) >= 2
                and any(row["contains-lake"] == "1" for row in regions.values()), "missing a main river or lake")
    if name == "river":
        require(branches, "expected a tributary in the river-network fixture")
    if name == "river-lake-junction":
        require(any(regions[region]["kind"] == "river" and regions[region]["contains-lake"] == "1"
                    for region, _ in branches), "expected one connected water region with a river, lake and tributary")
    courses = {key: [tuple(map(int, point.split(","))) for point in row["centreline"].split()]
               for key, row in regions.items()}
    lake_mouths = {key: {tuple(map(int, point.split(","))) for point in row["lake-mouths"].split()}
                   for key, row in regions.items()}
    if name == "river-ending-in-lake":
        require(any(lake_mouths.values()), "expected a river terminating inside a lake")
    if name in ("river", "mixed"):
        trunks = [courses[key] for key, row in regions.items() if row["kind"] == "river"]
        require(any(course_bend(path) >= 10.0 and sustained_turn(path) >= 65.0 for path in trunks),
                "expected an inland river bend with a sustained change in heading")
    if name in FEEDBACK_CASES:
        paths = [path for path in courses.values() if path] + [path for _, path in branches + joins]
        require(paths, "expected at least one through-river or river joining the coast")
        longest = max(longest_straight_reach(path) for path in paths)
        require(longest < 60, f"river stays near a straight line for {longest:.1f} cells")
        longest_on_edge = max(longest_straight_reach(path, lambda a,b: follows_same_edge(a,b,width,height)) for path in paths)
        require(longest_on_edge < 40, f"river parallels a map edge for {longest_on_edge:.1f} cells")
        planned_dry = height * (2 * width - 1) - len(table(directory / "planned-water.tsv"))
        raised = sum(level>=4 for _,_,_,_,level,_ in footprint(directory / "height.state"))
        require(raised >= .24 * planned_dry, f"cliffs at density 100 cover only {raised / planned_dry:.1%} of dry land")
    relief = directory / "relief-regions.tsv"
    if relief.exists():
        require(all(int(row["area"]) <= height * (2 * width - 1) // 2
                    for row in table(relief) if row["parent"] == "0"),
                "an individual relief region covers more than half the map")
    source = contours(directory / "shore-guides.txt")
    actual = contours(directory / "contours.txt")
    offset = len(actual) - len(source)
    wave = {int(row["contour"]): (float(row["min-multiplier"]), float(row["max-multiplier"]))
            for row in table(directory / "paving-wave.tsv")}
    drop_ends = defaultdict(list)
    if (directory / "junction-seams.tsv").exists():
        for r in table(directory / "junction-seams.tsv"):
            lo, hi = int(r["left-owner"]), int(r["right-owner"])
            if not lo or not hi:
                continue
            require(regions[lo]["system"] == regions[hi]["system"] and
                    int(regions[lo]["level"])+4 == int(regions[hi]["level"]),
                    "fall must join two levels in a single water system")
            at = int(r["x"]), int(r["y"])
            drop_ends[lo, 0].append(at)
            drop_ends[hi, 1].append(at)
    river_waves = []
    walls = set()
    endpoints = defaultdict(set)
    ports = []
    if (directory / "junction-ports.tsv").exists():
        for p in table(directory / "junction-ports.tsv"):
            ports.append({k: int(v) for k, v in p.items()})
            i = int(p["contour"])
            endpoints[i].add(int(p["start"]))
    painted = {(int(row["x"]), int(row["y"])): row for row in table(directory / "paving-owners.tsv")}
    terminals = shore_terminals(ports)
    for row in table(directory / "shore-owners.tsv"):
        minimum, maximum = wave[offset + int(row["shore"])]
        region = regions[int(row["water-region"])]
        kind = region["kind"]
        if int(row.get("height-step", 0)) == 4:
            coast = int(row["shore"])
            walls.add(coast)
            closed = source[coast][0]
            expected = set() if closed else {0, 1}
            fixed = endpoints[offset + coast].copy()
            if live_survey and not closed:
                # A true exit at the diamond edge needs no incident third arm.
                # Require the identical directed end on both surveys and its
                # own native water-cliff stamp. An interior open end still needs
                # a junction. Historical inputs retain the strict port count.
                for end in expected - fixed:
                    index = 0 if end else -1
                    edges = actual[offset + coast][2]
                    require(edges and source[coast][2][index] == edges[index],
                            f"water cliff {coast} changed its free terminal")
                    x, y, direction = edges[index]
                    dx, dy = DIRECTIONS[direction]
                    dry, wet_side = (x, y), (x + dx, y + dy)
                    owner = painted.get(dry, {})
                    require((map_edges(dry, width, height) or map_edges(wet_side, width, height))
                            and owner.get("contour") == str(offset + coast) and owner.get("structure") == "water-cliff",
                            f"water cliff {coast} lacks a map exit or junction at {dry}")
                    fixed.add(end)
            require((minimum, maximum) == (1., 1.) and fixed == expected
                    and actual[offset + coast][0] == closed,
                    f"water cliff {coast} lost its profile, loop or terminal")
            continue
        if kind in ("river", "coast"):
            limit = SHORE_WAVE_GAIN * (2 / 3 if region["contains-lake"] == "1" or kind == "coast" else .5)
            require(.1 * SHORE_WAVE_GAIN - 1e-6 <= minimum <= maximum <= limit + 1e-6,
                    f"river multipliers out of range: {(minimum, maximum)}")
            river_waves.append((minimum, maximum))
        elif kind == "lake" and lake_mouths[int(row["water-region"])]:
            # A closed lake receiving channels keeps its basin gain away
            # from those channels. A bank sample comes from an integral
            # section width, using exactly the same curve input as a river.
            require(region["contains-lake"] == "1" and courses[int(row["water-region"])],
                    "a channel-fed lake needs a named level and an approach")
            channel = [SHORE_WAVE_GAIN * (.1 + .4 * i / 9) for i in range(10)]
            require(any(math.isclose(minimum, value, abs_tol=1e-6) for value in channel)
                    and math.isclose(maximum, SHORE_WAVE_GAIN * 2 / 3, abs_tol=1e-6),
                    f"missing channel or basin wave on a joined bank: {(minimum, maximum)}")
        elif kind == "lake":
            require(all(math.isclose(value, SHORE_WAVE_GAIN * 2 / 3, abs_tol=1e-6) for value in (minimum, maximum)),
                    f"lake multiplier differs from 1.30 × 2/3: {(minimum, maximum)}")
    if name == "river":
        require(any(minimum < maximum for minimum, maximum in river_waves), "river bank ignored along-course width")
    shape_owners = {int(row["shore"]): int(row["water-region"]) for row in table(directory / "shore-owners.tsv")}
    require(shape_owners.keys() == source.keys(), "unowned shore guide")
    if name == "wet-massif":
        open_banks = [i for i in walls if not source[i][0]]
        require(len({shape_owners[i] for i in open_banks}) >= 2 and max(len(source[i][2]) for i in open_banks) >= 100,
                "the large plateau no longer follows both river systems or lost its long bank")
        basins = {int(row["host"]) for row in table(directory / "lake-islands.tsv")}
        require(any(shape_owners[i] in basins and regions[shape_owners[i]]["kind"] == "river"
                    and regions[shape_owners[i]]["contains-lake"] == "1" and source[i][0]
                    for i in walls), "missing closed island in the original lake of a merged water body")
        directions = {int(row["direction"]) for row in table(directory / "junction-ports.tsv") if row["family"] == "2"}
        require(directions == {0, 1, 2, 3}, "missing a front or rear bank orientation")
    if name in ("wet-massif", "tiered-river"):
        rows = table(relief)
        parents = {int(row["region"]): int(row["parent"]) for row in rows}
        summits = {parents[p] for p in parents.values() if p and parents[p]}
        sides = defaultdict(set)
        for row in rows:
            if row["parent"] == "0" and int(row["region"]) in summits:
                sides[row["source-region"]].add(row["region"])
        require(any(len(group) >= 2 for group in sides.values()),
                "both sides of the original massif must retain independent upper terraces")
    if name == "wet-edge-access":
        require(walls, "the map-edge access fixture lost its water cliffs")
    cells = {(x, y): (tile, sub, level, slope) for x, y, tile, sub, level, slope in footprint(directory / "cliffs.state")}
    check_sockets(directory, ports, actual, painted)
    if name == "ramp-clearance":
        original = {(x, y): level for x, y, _, _, level, _ in footprint(directory / "ramp-layout.state")}
        confirmed = {(x, y): level for x, y, _, _, level, _ in footprint(directory / "height.state")}
        clearance = {(int(row["x"]), int(row["y"])): int(row["level"]) for row in table(directory / "ramp-clearance.tsv")}
        require(clearance and all(confirmed[at] == level for at, level in clearance.items()),
                "the proposed ramp approach lacks its requested levels")
        require(any(original[at] != level for at, level in clearance.items()), "the ramp did not get any extra room")
        require((directory / "confirmed-contours.txt").read_bytes() != (directory / "ramp-layout-contours.txt").read_bytes(),
                "the original cliff did not yield to the ramp approach")
    if name in FEEDBACK_CASES:
        open_land = {index: edges for index, (closed, _, edges) in actual.items() if index < offset and not closed and edges}
        exits = 0
        for index, edges in open_land.items():
            for start, (x, y, direction) in ((1, edges[0]), (0, edges[-1])):
                # Internal terminals have already been matched to actual native frames.
                if start in endpoints[index]:
                    continue
                exits += 1
                dx, dy = DIRECTIONS[direction]
                adjacent = neighbors((x, y)) | neighbors((x + dx, y + dy))
                require(any(map_edges(at, width, height) and painted.get(at, {}).get("contour") == str(index)
                            for at in adjacent), f"open cliff {index} lacks a paved map exit at {(x, y)}")
        if name == "batch-0004":
            require(exits, "expected a land cliff continuing to the map edge")
    require({at for at, cell in cells.items() if cell[0] in shore_tiles}
            == {at for at, row in painted.items() if row["structure"] == "shore"}, "a shore frame has no source contour")
    for filename in ("height.state", "ramp-stamps.state", "water-bridge-stamps.state"):
        snapshot = directory / filename
        if snapshot.exists():
            require(not any(tile in shore_tiles or tile == fill_tile for _, _, tile, _, _, _ in footprint(snapshot)),
                    f"water appeared before the structure commit in {filename}")

    # In the additional live survey, the sampled river centre guides the
    # bank shape. Interior samples can end on the dry face of their own
    # oriented edge. Endpoints, mouths and tributary joins stay mandatory.
    # The historical fixtures below retain all original per-cell assertions.
    # Contacts can split a bank into new arms or displace it before
    # a road is attached. Use the survey saved with each owner table.
    planned_file = directory / "planned-shores.txt"
    planned = contours(planned_file) if planned_file.exists() else source
    reference = defaultdict(set)
    if live_survey:
        for bank, (_, _, edges) in planned.items():
            reference[shape_owners[bank]].update((x, y) for x, y, _ in edges)

    stages = {}
    for phase in ("planned-water.tsv", "paved-water.tsv"):
        def water_anchors(path, owner):
            ends = set(path[:1] + path[-1:])
            if phase != "planned-water.tsv":
                return ends
            if live_survey:
                moved = set(path) - region_cells[owner]
                if moved:
                    require(moved <= reference[owner], f"course outside its own bank: {moved}")
                    print(f"SURVEY {directory} region {owner} dry bank samples {sorted(moved)}")
                return ends | (set(path) - reference[owner])
            return set(path)

        owners = read_water_owners(directory, phase, regions)
        region_cells = defaultdict(set)
        for at, region in owners.items():
            region_cells[region].add(at)
        for region, wet in region_cells.items():
            kind = regions[region]["kind"]
            component = wet
            if live_survey and phase == "paved-water.tsv" and not connected(wet):
                # Only the actual TMP, its incident directed low side and a
                # physically clipped corner can prove a disconnected tail.
                # Use the same proof as the independent junction regression.
                from VerifyJunctions import verify_reaches
                if clipped_terminals is None:
                    require(read is not None, "need native TMP proof of the clipped terminal")
                    water = {i:(int(r['system']),int(r['level'])) for i,r in regions.items()}
                    require(len(painted)==len(table(directory / "paving-owners.tsv")),
                            "duplicate native frame owner")
                    clipped_terminals = verify_reaches(directory,water,read,
                        contours(directory / "native-paving-contours.txt"),painted,cells)
                component = wet-clipped_terminals[region]
            require(connected(component), f"{phase}: disconnected water region {region}")
            border = [at for at in wet if map_edges(at,width,height)]
            course = courses[region]
            require(water_anchors(course, region) <= component, f"{phase}: lost a river mouth or junction")
            if kind == "river":
                system = regions[region].get("system", str(region))
                total = sum(len(path) for key, path in courses.items() if regions[key].get("system", str(key)) == system)
                require(total >= 8 and len(course) >= 7, f"{phase}: lost the main river course")
                mouth_edges = [{side for x, y in border if math.hypot(x-end[0], y-end[1]) <= 12
                                for side in map_edges((x, y), width, height)} for end in (course[0], course[-1])]
                for end in (0, 1):
                    sockets = drop_ends.get((region, end))
                    if sockets:
                        require(min(math.dist(course[-end], p) for p in sockets) <= 12,
                                f"{phase}: course disconnected from waterfall in region {region}")
                        mouth_edges[end].add(("fall", end))
                if course[-1] in lake_mouths[region]:
                    x, y = course[-1]
                    require(regions[region]["contains-lake"] == "1" and mouth_edges[0] and not mouth_edges[1]
                            and {(x+dx, y+dy) for dx in range(-2, 3) for dy in range(-2, 3)} <= wet,
                            f"{phase}: river {region} does not terminate inside its receiving lake")
                    if not any(owner == region for owner, _ in branches + joins):
                        require(len({side for at in border for side in map_edges(at,width,height)}) == 1,
                                f"{phase}: lake-ending river {region} still has a downstream map exit")
                else:
                    require(any(first != last for first in mouth_edges[0] for last in mouth_edges[1]),
                            f"{phase}: through river must reach both map exits")
                if phase == "paved-water.tsv" and name in ("river", "mixed"):
                    junctions = [path[-1] for owner, path in branches if owner == region]
                    cuts = width_samples(wet,course,cells,junctions)
                    require(cuts and max(cuts)-min(cuts) >= 2, "river lacks sustained width changes")
            elif kind == "coast":
                require(border, f"{phase}: coastal water must reach the map edge")
            else:
                require(not border, f"{phase}: lake {region} is not enclosed")
                if course or lake_mouths[region]:
                    feeders = [course] + [path for owner, path in joins if owner == region]
                    require(all(feeders) and regions[region]["contains-lake"] == "1"
                            and {path[-1] for path in feeders} == lake_mouths[region]
                            and lake_mouths[region] <= component,
                            f"{phase}: lake {region} lost an inlet or its bank")
        for region, path in branches + joins:
            require(path and water_anchors(path, region) <= region_cells[region], f"{phase}: river reach lost its connection")
        for region, mouths in lake_mouths.items():
            ends = {path[-1] for owner, path in joins if owner == region}
            if courses[region]:
                ends.add(courses[region][-1])
            require(mouths <= ends, f"{phase}: a recorded lake mouth does not end its river")
        for region, branch in branches:
            main_courses = [courses[region]] + [path for owner, path in joins if owner == region]
            require(any(branch[-1] in main for main in main_courses), f"{phase}: tributary lacks a main-channel junction")
            if expected_layout == "inland":
                require(all(math.dist(a,b) <= 9 for a,b in zip(branch,branch[1:])),
                        f"{phase}: tributary course jumps across its junction")
        stages[phase] = owners

    wet = stages["paved-water.tsv"]
    if name in ("wet-massif", "tiered-river"):
        rivers = [i for i in walls if regions[shape_owners[i]]["kind"] == "river"]
        banks = {i: actual[offset + i][2] for i in rivers}
        require(any(facing_banks(banks, wet, shape_owners)),
                "the actual river no longer has cliffs facing each other across the water")
        if name == "tiered-river":
            # Measure the paved edges, not the distance of the noise masks.
            faces = {(x, y, side, level) for i, (_, level, path) in actual.items()
                     if i < offset for x, y, side in path}
            def sections(gap):
                return sum(all((x + n*DIRECTIONS[side][0], y + n*DIRECTIONS[side][1], side, z) in faces
                               for n, z in ((gap, 4), (2*gap, 0)))
                           for x, y, side, level in faces if level == 8)
            require(sections(2) >= 4 and sections(4) >= 4,
                    "the three-tier fixture must retain both touching and open terraces")
            longest = 0
            for i, (closed, level, path) in actual.items():
                if i >= offset or level < 4:
                    continue
                # Count consecutive matching edges, including a closed
                # contour's seam. Isolated narrow steps cannot add up.
                def touching(edge):
                    x, y, side = edge
                    dx, dy = DIRECTIONS[side]
                    return side if (x + 2*dx, y + 2*dy, side, level - 4) in faces else None
                for side, group in groupby(path + path if closed else path, touching):
                    if side is not None:
                        longest = max(longest, min(len(path), sum(1 for _ in group)))
            require(longest > 14, f"the paved terrace still has only short reaches: {longest}")
            print(f"PASS longest touching terrace {longest} cells")
            verify_valley_sections({i: planned[i][2] for i in rivers}, stages["planned-water.tsv"],
                                   shape_owners, directory / "height.state")
            verify_valley_sections(banks, wet, shape_owners, directory / "region-fill.state")
    # Cliff and fall reference cells cover either side of a liquid polygon.
    # Validate their heights against the actual TMP, separately from flat water.
    raised_frames = {at for at, row in painted.items() if row["structure"] in ("water-cliff", "junction")}
    # Elevated road/trail heads can consume native water-cliff cells.
    # Match every affected cell to the actual declared wall side, original
    # stamp and top face. A bare 'head' owner does not grant an exception.
    heads = set()
    if any(row["structure"] == "head" for row in painted.values()):
        from VerifyBoundaryFill import wet_head_frames
        heads = wet_head_frames(directory, painted, cells)
        require(all(at in wet and int(regions[wet[at]]["level"]) == z for at,z in heads),
                "bridge abutment lost its declared wet face")
        raised_frames.update(at for at,_ in heads)
    require(wet.keys() - raised_frames == {at for at, cell in cells.items() if cell[:2] in wet_frames},
            "native wet cells differ from solved regions")
    require(all(cells[at][2:] == (int(regions[wet[at]].get("level", 0)), 0)
                for at in wet.keys() - raised_frames), "water has inconsistent native elevation or slope")
    if raised_frames:
        filled = {(int(r["x"]), int(r["y"])): int(r["region"]) for r in table(directory / "region-fill-water.tsv")}
        require(wet == filled, "junction overlay changed the solved polygon")
    if expected_layout != "inland":
        target = int(layout["target"])
        require(abs(len(wet)-target) <= max(60,target//25), "high-water layout missed the requested area")
    if expected_layout == "inlet":
        require(len(set().union(*(map_edges(at,width,height) for at in wet))) == 1, "inlet opens at more than one edge")
    if expected_layout == "four-corners":
        for x,y in ((width,1),(1,width),(width+height-1,height),(height,width+height-1)):
            require(any((x+dx,y+dy) in wet for dx in range(-3,4) for dy in range(-3,4)),
                    f"missing coastal water at corner {x},{y}")
    if name == "shore-edge":
        for low, high in ((width + 1, width + 11), (width + 2*height - 10, width + 2*height)):
            strip = {at for at in cells if -195 <= at[0] - at[1] <= -75 and low <= sum(at) <= high}
            require(strip and all(strip <= owners.keys() for owners in stages.values()),
                    f"a thin edge shore returned in projected rows {low}–{high}")
    omission_file = directory / "omitted-contours.tsv"
    omitted = {int(row["contour"]): int(row["water-region"]) for row in table(omission_file)} if omission_file.exists() else {}
    surveys = {"planned-water.tsv": planned}
    if (directory / "contact-water.tsv").exists():
        surveys["contact-water.tsv"] = source
    if (directory / "confirmed-shore-guides.txt").exists():
        surveys["confirmed-water.tsv"] = contours(directory / "confirmed-shore-guides.txt")
    for phase, survey in surveys.items():
        require(survey.keys() == shape_owners.keys(), f"{phase}: changed shore ownership")
        if phase not in stages:
            stages[phase] = read_water_owners(directory, phase, regions)
    witnesses = directory / "confirmed-face-witnesses.tsv"
    if witnesses.exists():
        named = {p for path in [*courses.values(), *(r for _, r in branches + joins)]
                 for p in path[:1] + path[-1:]}
        marks = {(int(r["x"]), int(r["y"])) for r in table(witnesses)}
        require(marks and marks <= named, f"unexpected named endpoints {marks - named}")
        for p in marks:
            region = stages["confirmed-water.tsv"].get(p)
            require(region and wet.get(p) == region, f"paved-water.tsv: changed endpoint face at {p}")
    # The original island is replayed from its directed banks in RunJunctionFixtures.
    # A new layout for the same seed need not contain it at the old coordinates.
    for coast, region in shape_owners.items():
        kind = regions[region]["kind"]
        for phase, contour in ([(phase, survey[coast]) for phase, survey in surveys.items()]
                               + [("paved-water.tsv", actual[offset + coast])]):
            closed, level, edges = contour
            if phase == "paved-water.tsv" and omitted.get(offset + coast) == region:
                before = source[coast][2]
                twice_area = 0
                corners = ((0, 0), (1, 0), (1, 1), (0, 1))
                for x, y, direction in before:
                    sx, sy = corners[direction]
                    dx, dy = DIRECTIONS[(direction + 1) % 4]
                    twice_area += (x + sx) * dy - (y + sy) * dx
                require(closed and not edges and 0 < twice_area <= 32, f"discarded a protected shore or large shore {coast}")
                continue
            require((closed or kind != "lake" or endpoints[offset + coast] == {0, 1})
                    and level == int(regions[region].get("level", 0)) and edges, f"{phase}: missing bank {coast}")
            for x, y, direction in edges:
                dx, dy = DIRECTIONS[direction]
                land, water = (x, y), (x + dx, y + dy)
                require(land not in stages[phase] and stages[phase].get(water) == region, f"{phase}: opposite sides at {land}")
                if phase == "paved-water.tsv":
                    index = str(offset + coast)
                    if coast in walls:
                        require(any(painted.get(at, {}).get("contour") == index
                                    and (painted[at]["structure"] == "water-cliff" or
                                             at == water and (at, level) in heads) for at in (water, land)),
                                f"uncovered native water cliff at {land}")
                        continue
                    require(painted.get(water, {}).get("contour") == index
                            and (painted.get(land, {}).get("contour") == index
                                 or land not in painted and cells[water][:2] in mixed_landmarks),
                            f"native shore does not cover both sides at {land}")
    attempts = table(directory / "paving-retries.tsv")
    accepted_attempt = max((int(row["attempt"]) for row in attempts), default=0)
    projections = {row["location"] for row in attempts
                   if int(row["attempt"]) == accepted_attempt and row["action"] == "project-native-window"}
    landmarks = verify_landmarks(painted, shore_tiles, projections, cells, wet, beach_tile)
    if name == "shore-edge":
        require(all(landmarks), f"both large native shores must stamp in the feedback map: {landmarks}")
    verify_shore_apron(cells, wet, painted, shore_tiles, beach_tile, terminals, evidence=verified_dry_contacts(directory, cells))
    # With paths the second beach layer follows native road placement.
    # The earlier cliffs snapshot remains authoritative for the shoreline.
    roads = directory / "roads.state"
    beach_cells = ({(x,y):(tile,sub,z,slope) for x,y,tile,sub,z,slope in footprint(roads)}
                   if roads.is_file() else cells)
    beach = verify_beach(directory / "beach-widths.tsv", beach_cells, wet, painted, actual, beach_tile)
    verify_water_bridges(directory, actual, cells, wet, painted, beach_tile, bridge_walk_frames, name)
    # Final LAT can replace a walkable beach even when roads and ground
    # decoration are disabled. Verify every published terrain family.
    verify_published_access(directory, bridge_walk_frames(with_paths=True), artifact)
    return len(wet), verify_offset_runs(painted, actual, shore_tiles), beach, landmarks


def verify_current_survey(directory, args, command, case, native):
    """The unmodified CLI still has to pass the original seed end-to-end."""
    from VerifyBoundaryFill import verify_boundary_fill
    from VerifyDryCliffs import theater_tiles
    from VerifyFinishing import verify as verify_finishing
    directory.mkdir(parents=True, exist_ok=True)
    yrm = directory / "map.yrm"
    generated = run(command + ["--out", yrm, "--stages", directory])
    (directory / "generate.log").write_text(generated.stdout, encoding="utf-8")
    require(generated.returncode == 0, f"{directory}: {generated.stdout}")
    has_ramps = len((directory / "confirmed-ramps.txt").read_text(encoding="ascii").splitlines()) > 1
    check_stage_order(directory, args.ini, has_ramps=has_ramps, has_water=True)
    verify_boundary_fill(directory, theater_tiles(args.ini, "WaterSet")[8], theater_tiles(args.ini, "BridgeSet"),
                         terrain=(args.ini, args.tiles))
    verify_finishing(directory, args.ini, args.tiles, yrm)
    from VerifyJunctions import native_catalog
    wet, *_ = verify_water_plan(directory, *native, "current-survey", case.width, case.height,
                                case.layout, live_survey=True, read=native_catalog(args.ini,args.tiles))
    report = directory / "audit.json"
    checked = check_output(args, yrm, report)
    require(checked.returncode == 0 and not json.loads(report.read_text(encoding="utf-8"))["hard_errors"],
            f"{directory}: {checked.stdout}")
    print(f"PASS current survey seed={case.seed} wet={wet} hard=0", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for option in ("cli", "ini", "tiles", "checker", "out"):
        parser.add_argument(f"--{option}", required=True, type=Path)
    cases = CASES | FEEDBACK_CASES | SHORE_CASES
    parser.add_argument("--case", action="append", choices=cases)
    args = parser.parse_args()
    verify_curve_architecture()
    native = native_water_frames(args.ini, args.tiles)
    wet_areas = {}
    for name in args.case or CASES:
        case = cases[name]
        directory = args.out / name
        directory.mkdir(parents=True, exist_ok=True)
        yrm = directory / "map.yrm"
        command = [args.cli.resolve(), "--ini", args.ini, "--tiles", args.tiles, "--width", str(case.width),
                   "--height", str(case.height), "--seed", str(case.seed), "--water", str(case.water),
                   "--cliffs", str(case.cliffs), "--connectivity", str(case.connectivity),
                   "--terrain-wave", str(case.wave), "--slopes", str(case.slopes)]
        import MassifFixtures
        if name in MassifFixtures.CASES:
            verify_current_survey(directory / "current", args, command, case, native)
            print(f"REPLAY {name} guide geometry from {MassifFixtures.CASES[name]}", flush=True)
            generated = MassifFixtures.replay(name, args.out, command, directory)
        else:
            generated = run(command + ["--out", yrm, "--stages", directory])
        (directory / "generate.log").write_text(generated.stdout, encoding="utf-8")
        require(generated.returncode == 0, f"{name}: {generated.stdout}")
        has_ramps = len((directory / "confirmed-ramps.txt").read_text(encoding="ascii").splitlines()) > 1
        check_stage_order(directory, args.ini, has_ramps=has_ramps, has_water=True)
        wet_areas[name], offsets, beach, landmarks = verify_water_plan(directory, *native, name, case.width, case.height, case.layout)
        require(sum(length > 15 for length in ramp_lengths(directory)) <= 2, "more than two ramps exceed width 15")
        if case.connectivity <= 50:
            require(all(length <= 10 for length in ramp_lengths(directory)), "long automatic ramp at 50 connectivity or lower")
        if case.connectivity>50 and has_ramps:
            planned_wet = {(int(row["x"]), int(row["y"])) for row in table(directory / "planned-water.tsv")}
            wet = {(int(row["x"]), int(row["y"])) for row in table(directory / "paved-water.tsv")}
            walls = {(int(row["x"]), int(row["y"])) for row in table(directory / "paving-owners.tsv")
                     if row["structure"] in ("cliff", "water-cliff", "junction", "ramp")}
            dry_ground = {(x, y) for x, y, *_ in footprint(directory / "cliffs.state")} - wet - walls
            require(verify_main_cliff_access(directory, planned_wet, dry_ground, beach_tile=native[3]),
                    "no main cliff access in the fixture")
            if name == "ramp-approach":
                anchors = ("219", "94", "193", "116")
                columns = ("upper-x", "upper-y", "lower-x", "lower-y")
                require(any(tuple(row[key] for key in columns) == anchors for row in table(directory / "main-cliff-access.tsv")),
                        "lost the original 0010 approach between the upper and lower plateaus")
                flat, components = verify_published_access(directory, native[-1](with_paths=True))
                upper, lower = (219, 94), (193, 116)
                require(upper in flat and lower in flat and flat[upper] == 8 and flat[lower] == 4
                        and components[upper] == components[lower],
                        "original 0010 YRM access no longer crosses from height 8 to 4")
        report = directory / "audit.json"
        checked = check_output(args, yrm, report)
        require(checked.returncode == 0, f"{name}: independent YRM check failed: {checked.stdout}")
        audit = json.loads(report.read_text(encoding="utf-8"))
        require(audit["hard_errors"] == 0, f"{name}: native checker reported {audit['hard_errors']} hard errors")
        issues = audit["issues"]
        soft = len(issues)
        if name == "batch-0005" and case.connectivity == 26:
            cliff_patterns = sum(issue["code"] == "cliff_pattern_run" for issue in issues)
            shore_patterns = sum(issue["code"] == "shore_pattern_run" for issue in issues)
            require(cliff_patterns < 11 and shore_patterns < 3,
                    f"periodic boundaries returned in the frozen batch: cliff={cliff_patterns}, shore={shore_patterns}")
        if name == "lake":
            replay = run(command + ["--out", directory, "--label", "gui", "--progress"])
            require(replay.returncode == 0 and "PROGRESS 100" in replay.stdout
                    and yrm.read_bytes() == (directory / "gui.yrm").read_bytes(),
                    "CLI protocol or snapshots changed the water map")
        print(f"PASS {name} wet={wet_areas[name]} shore-offset-run={offsets} beach-run={beach} "
              f"SHORE41={landmarks[0]} SHORE42={landmarks[1]} hard=0 soft={soft}", flush=True)
    if {"river", "high-water"} <= wet_areas.keys():
        require(wet_areas["high-water"] > wet_areas["river"], "high water did not increase the wet area")


if __name__ == "__main__":
    main()
