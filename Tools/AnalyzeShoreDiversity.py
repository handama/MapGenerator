"""Read-only native port-angle analysis of frozen maps and hand-made references.

Angles come from the real port midpoints, never tile names or texture variants.
Ten-cell windows use Euclidean map-cell arc length and a one-cell stride.
"""
from __future__ import annotations

import argparse
from bisect import bisect_right
from collections import Counter, defaultdict
import configparser
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import re
import statistics
import struct

ROOT = Path(__file__).resolve().parents[2]
OFFSETS = ((0, -1), (1, 0), (0, 1), (-1, 0))


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def read_links(name, count, fallback):
    source = (ROOT / 'MapGenerator/MapGenerator/MapGenConnections.h').read_text()
    body = source.split('inline MicroCliffLink ' + name + '(int slot)', 1)[1].split('\n    }', 1)[0]
    rules = re.findall(r'if\(slot(<=|==)(\d+)\)return \{\{(.*?)\}\};', body)
    result = {}
    for slot in range(1, count + 1):
        selected = next((text for op, num, text in rules
                         if (slot <= int(num) if op == '<=' else slot == int(num))), fallback)
        result[slot] = [tuple(map(int, end.split(','))) for end in re.findall(r'E\{([^}]+)\}', selected)]
    return result


def vector(ports):
    points = [(p[0] + .5 * OFFSETS[p[2]][0], p[1] + .5 * OFFSETS[p[2]][1]) for p in ports]
    return points[1][0] - points[0][0], points[1][1] - points[0][1]


def angle_key(v, unoriented=False):
    x, y = round(v[0] * 2), round(v[1] * 2)
    common = math.gcd(x, y)
    if not common:
        return 0, 0
    x, y = x // common, y // common
    if unoriented and (x < 0 or (not x and y < 0)):
        x, y = -x, -y
    return x, y


def angle(v):
    return math.degrees(math.atan2(v[1], v[0])) % 360


def turn(a, b):
    return abs(math.degrees(math.atan2(a[0] * b[1] - a[1] * b[0], a[0] * b[0] + a[1] * b[1])))


class Catalogue:
    def __init__(self):
        directory = next(p for p in (ROOT / 'MapGenerator').iterdir() if (p / 'temperatmd.ini').exists())
        ini = configparser.ConfigParser(strict=False, interpolation=None, inline_comment_prefixes=(';',))
        ini.read(directory / 'temperatmd.ini', encoding='latin1')
        cliff_set = ini.getint('General', 'CliffSet')
        shore_set = ini.getint('General', 'ShorePieces')
        self.paths, self.tiles, self.frames = [], {}, {}
        cliff_links = read_links('MicroCliffLinks', 40, 'E{0,0,0,1},E{0,0,1,2}')
        shore_links = read_links('MicroShoreLinks', 42, 'E{0,0,3,1},E{1,1,2,2}')
        for index in range(1000):
            section = f'TileSet{index:04d}'
            count = ini.getint(section, 'TilesInSet', fallback=0)
            stem = ini.get(section, 'FileName', fallback='')
            for n in range(count):
                tile, slot = len(self.paths), n + 1
                path = ROOT / 'Release/MapGenerator-master/Tile资源/温和' / f'{stem}{slot:02d}.tem'
                self.paths.append(path)
                if index == cliff_set and slot <= 40:
                    self.tiles[tile] = 'cliffs', slot, cliff_links[slot]
                elif index == shore_set and slot <= 42:
                    self.tiles[tile] = 'shores', slot, shore_links[slot]
                elif stem.lower() == 'wcliff':
                    ports = cliff_links.get(slot)
                    if slot in (23, 28):
                        ports = cliff_links[1 if slot == 23 else 21]
                    elif slot in (24, 26):
                        ports = [(0, 0, 0, 1), (0, 0, 3, 1)]
                    elif slot in (25, 27):
                        ports = [(0, 0, 3, 1), (0, 0, 0, 1)]
                    if ports:
                        self.tiles[tile] = 'cliffs', slot, ports
        self.angles = {}
        for category in ('cliffs', 'shores'):
            keys = {angle_key(vector(p)) for t, (_, _, p) in self.tiles.items()
                    if self.tiles[t][0] == category and self.paths[t].exists()}
            self.angles[category] = keys | {(-x, -y) for x, y in keys}

    def shape(self, tile):
        if tile not in self.frames:
            data = self.paths[tile].read_bytes()
            width, height = struct.unpack_from('<ii', data)
            frames = {}
            for sub in range(width * height):
                offset = struct.unpack_from('<I', data, 16 + 4 * sub)[0]
                if offset:
                    frames[sub] = sub % width, sub // width, data[offset + 40]
            self.frames[tile] = frames
        return self.frames[tile]


def read_state(path, snapshot=None):
    if path.suffix.lower() in ('.yrm', '.mpr', '.map'):
        checker = load_module('map_decoder', ROOT / 'MapGenerator/Tools/CheckTerrain.py')
        theater, text = checker.map_cells(path)
        if theater:
            raise ValueError('This reference analysis uses temperate native assets only')
    else:
        text = path.read_text(encoding='utf-8-sig')
    if snapshot:
        if snapshot.exists():
            raise ValueError(f'Preserve existing snapshot: {snapshot}')
        snapshot.parent.mkdir(parents=True, exist_ok=True)
        snapshot.write_text(text, encoding='utf-8')
    lines = text.splitlines()
    dimensions = list(map(int, lines[0].split()))
    return dimensions, {tuple(r[:2]): r[2:] for r in (list(map(int, line.split())) for line in lines[1:])}


def trace(rows, catalogue, category):
    pieces, seen, fragments = [], set(), []
    for (x, y), value in rows.items():
        tile, sub, z = value[:3]
        if tile not in catalogue.tiles or catalogue.tiles[tile][0] != category:
            continue
        shape = catalogue.shape(tile)
        if sub not in shape:
            continue
        fx, fy, fz = shape[sub]
        anchor = x - fx, y - fy, tile, z - fz
        if anchor in seen:
            continue
        seen.add(anchor)
        ax, ay, _, datum = anchor
        if not all(rows.get((ax + dx, ay + dy), [])[:3] == [tile, frame, datum + dz]
                   for frame, (dx, dy, dz) in shape.items()):
            fragments.append(anchor)
            continue
        pieces.append(anchor)
    ports = defaultdict(list)
    for index, (x, y, tile, z) in enumerate(pieces):
        for end, (ex, ey, d, side) in enumerate(catalogue.tiles[tile][2]):
            ports[x + ex, y + ey, d, side, z].append((index, end))

    def neighbour(index, end):
        x, y, tile, z = pieces[index]
        ex, ey, d, side = catalogue.tiles[tile][2][end]
        dx, dy = OFFSETS[d]
        found = ports.get((x + ex + dx, y + ey + dy, d ^ 2, side, z), [])
        return found[0] if len(found) == 1 else None

    starts = [(i, e) for i in range(len(pieces)) for e in range(2) if neighbour(i, e) is None]
    starts.extend((i, 0) for i in range(len(pieces)))
    visited, paths = set(), []
    for start, first_entry in starts:
        if start in visited:
            continue
        index, entry, closed, sequence = start, first_entry, False, []
        while index not in visited:
            visited.add(index)
            x, y, tile, z = pieces[index]
            _, slot, ends = catalogue.tiles[tile]
            points = [(x + p[0] + .5 * OFFSETS[p[2]][0], y + p[1] + .5 * OFFSETS[p[2]][1])
                      for p in (ends[entry], ends[entry ^ 1])]
            v = points[1][0] - points[0][0], points[1][1] - points[0][1]
            signature = (tuple(sorted(tuple(p) for p in ends)), tuple(catalogue.shape(tile).values()))
            sequence.append({'anchor': [x, y], 'tile': tile, 'slot': slot, 'points': points,
                             'vector': v, 'angle_key': angle_key(v), 'geometry': signature,
                             'length': math.hypot(*v)})
            nxt = neighbour(index, entry ^ 1)
            if nxt is None:
                break
            index, entry = nxt
            if index == start and entry == first_entry:
                closed = True
                break
        paths.append({'closed': closed, 'sequence': sequence})
    return paths, fragments


def quantiles(values):
    if not values:
        return {'count': 0}
    ordered = sorted(values)
    return {'count': len(values), 'min': min(values), 'p10': ordered[int((len(ordered) - 1) * .1)],
            'median': statistics.median(values), 'mean': statistics.mean(values),
            'p90': ordered[int((len(ordered) - 1) * .9)], 'max': max(values)}


def max_run(sequence, key, closed):
    if not sequence:
        return 0., 0
    runs = []
    for part in sequence:
        kind = part[key]
        if runs and runs[-1][0] == kind:
            runs[-1][1] += part['length']
            runs[-1][2] += 1
        else:
            runs.append([kind, part['length'], 1])
    if closed and len(runs) > 1 and runs[0][0] == runs[-1][0]:
        runs[0][1] += runs[-1][1]
        runs[0][2] += runs[-1][2]
        runs.pop()
    return max(run[1] for run in runs), max(run[2] for run in runs)


def analyze_path(path, available):
    sequence = path['sequence']
    length = sum(p['length'] for p in sequence)
    angles = set(p['angle_key'] for p in sequence)
    undirected_catalogue = {angle_key(v, True) for v in available}
    def at(parts, distances, value):
        i = min(bisect_right(distances, value) - 1, len(parts) - 1)
        p = parts[max(i, 0)]
        fraction = min(1., max(0., (value - distances[max(i, 0)]) / p['length']))
        return p['points'][0][0] + fraction * p['vector'][0], p['points'][0][1] + fraction * p['vector'][1]
    expanded = sequence + sequence if path['closed'] else sequence
    distances = [0.]
    for part in expanded:
        distances.append(distances[-1] + part['length'])
    window_results = []
    if length >= 10:
        starts = list(range(math.floor(length if path['closed'] else length - 10) + 1))
        if path['closed']:
            starts = [v for v in starts if v < length - 1e-8]
        elif not starts or length - 10 - starts[-1] > 1e-8:
            starts.append(length - 10)
        for begin in starts:
            end = begin + 10
            i = max(0, bisect_right(distances, begin + 1e-8) - 1)
            j = min(len(expanded), bisect_right(distances, end - 1e-8))
            parts = expanded[i:j]
            keys = [p['angle_key'] for p in parts]
            turns = sum(turn(a['vector'], b['vector']) for a, b in zip(parts, parts[1:]))
            clipped = [{**p, 'length': min(end, distances[k + 1]) - max(begin, distances[k])}
                       for k, p in enumerate(parts, i)]
            geometry_run = max_run(clipped, 'geometry', False)[1]
            angle_run = max_run(clipped, 'angle_key', False)[0]
            # Native window endpoints retain partial pieces; their turn occurs
            # only where the joint lies strictly inside the complete window.
            samples = [at(expanded, distances, begin + k * .5) for k in range(21)]
            chord = samples[-1][0] - samples[0][0], samples[-1][1] - samples[0][1]
            chord_length = math.hypot(*chord)
            smooth = [(samples[(k+1)*5][0]-samples[k*5][0], samples[(k+1)*5][1]-samples[k*5][1]) for k in range(4)]
            smooth_length = sum(math.hypot(*v) for v in smooth)
            angled = sum(math.hypot(*v) for v in smooth if sum(a*b for a,b in zip(v,chord)) < .90630778703665 * math.hypot(*v) * chord_length)
            lateral = [(chord[0]*(p[1]-samples[0][1])-chord[1]*(p[0]-samples[0][0])) / max(1e-9,chord_length) for p in samples]
            repeated_pair = max((sum(keys[k] == keys[k-period] for k in range(period,len(keys))) / (len(keys)-period)
                                 for period in (1,2) if len(keys)>period+1), default=0.)
            window_results.append({'begin': begin, 'turn_degrees': turns,
                'angle_types': len(set(keys)), 'angle_coverage': len(set(keys))/len(available),
                'unoriented_angle_types': len({angle_key(v, True) for v in keys}),
                'unoriented_angle_coverage': len({angle_key(v, True) for v in keys}) / len(undirected_catalogue),
                'native_images':len(parts), 'max_repeated_geometry_images':geometry_run,
                'max_same_angle_length':min(10., angle_run), 'period_1_or_2_repeat_ratio':repeated_pair,
                'detour':10/max(1e-9,chord_length), 'smoothed_detour':smooth_length/max(1e-9,chord_length),
                'angled_length_share':angled/max(1e-9,smooth_length), 'lateral_range':max(lateral)-min(lateral)})
    turn_sum = sum(turn(a['vector'], b['vector']) for a, b in zip(sequence, sequence[1:]))
    if path['closed'] and len(sequence)>1:
        turn_sum += turn(sequence[-1]['vector'],sequence[0]['vector'])
    same_angle = max_run(sequence,'angle_key',path['closed'])
    same_geometry = max_run(sequence,'geometry',path['closed'])
    return {'closed':path['closed'],'native_images':len(sequence),'length':length,
            'turn_degrees':turn_sum,'angle_degrees':sorted(angle(v) for v in angles),
            'angle_types':len(angles),'angle_coverage':len(angles)/len(available),
            'max_same_angle_length':same_angle[0], 'max_same_angle_images':same_angle[1],
            'max_repeated_geometry_images':same_geometry[1],
            'anchors':[{k:p[k] for k in ('anchor','tile','slot','vector')} for p in sequence],
            'windows':window_results}


def analyze(path, catalogue, snapshot=None):
    dimensions, rows = read_state(path, snapshot)
    result = {'input':str(path.resolve()),'sha256':hashlib.sha256(path.read_bytes()).hexdigest(),'dimensions':dimensions}
    for category in ('cliffs','shores'):
        paths, fragments = trace(rows,catalogue,category)
        records = [analyze_path(p,catalogue.angles[category]) for p in paths]
        windows = [w for p in records for w in p['windows']]
        metrics = ('turn_degrees','angle_types','angle_coverage','unoriented_angle_types','unoriented_angle_coverage',
                   'max_repeated_geometry_images','max_same_angle_length','period_1_or_2_repeat_ratio',
                   'detour','smoothed_detour','angled_length_share','lateral_range')
        result[category]={'available_angle_types':len(catalogue.angles[category]),
                          'available_angle_degrees':sorted(angle(v) for v in catalogue.angles[category]),
                          'available_unoriented_angle_types':len({angle_key(v,True) for v in catalogue.angles[category]}),
                          'complete_native_images':sum(p['native_images'] for p in records),
                          'fragments':fragments,'paths':len(paths),'closed_paths':sum(p['closed'] for p in paths),
                          'windows':len(windows),'window_metrics':{m:quantiles([w[m] for w in windows]) for m in metrics},
                          'max_same_angle_length':max((p['max_same_angle_length'] for p in records),default=0.),
                          'max_repeated_geometry_images':max((p['max_repeated_geometry_images'] for p in records),default=0),
                          'details':records}
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('inputs',type=Path,nargs='+')
    parser.add_argument('--report',type=Path,required=True)
    parser.add_argument('--snapshot',type=Path,help='Separate decoded state; only with one map input')
    args=parser.parse_args()
    if args.report.exists():
        parser.error('Preserve existing report; select a new output path')
    if args.snapshot and len(args.inputs)!=1:
        parser.error('--snapshot requires exactly one input')
    catalogue=Catalogue()
    report={'schema':1,'window_cells':10,'stride_cells':1,
            'definitions':{'angle':'signed real port midpoint vector; both catalogue traversal directions are available',
                           'unoriented_angle':'orientation modulo 180 degrees; also reported to avoid counting a mere reversal as a new slope',
                           'turn':'absolute principal angle in degrees at each native image joint',
                           'repeat':'exact port-and-effective-footprint geometry; texture variants are merged',
                           'limits':'descriptive read-only metrics; slope/bridge pieces terminate native two-port chains; not a hard-constraint validator'},
            'records':[analyze(path,catalogue,args.snapshot) for path in args.inputs]}
    args.report.parent.mkdir(parents=True,exist_ok=True)
    args.report.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    for record in report['records']:
        print(record['input'],record['dimensions'])
        for category in ('cliffs','shores'):
            r=record[category]
            print(category,'images',r['complete_native_images'],'paths',r['paths'],'windows',r['windows'],
                  'angles',r['available_angle_types'],'longest_angle',r['max_same_angle_length'],
                  'repeated_geometry',r['max_repeated_geometry_images'])
            for metric in ('turn_degrees','angle_types','unoriented_angle_types','max_repeated_geometry_images','max_same_angle_length'):
                print(' ',metric,r['window_metrics'][metric])
    return 0


if __name__=='__main__':
    raise SystemExit(main())
