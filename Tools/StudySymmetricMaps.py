"""Measure selected TEMPERATE maps using native cells, overlays and start orbits.

This independent, read-only study is not a generator input or a quality gate.
"""
from __future__ import annotations

import argparse
import base64
import csv
import hashlib
import itertools
import sys
import math
import re
import struct
from collections import Counter, defaultdict
from functools import cache
from pathlib import Path

import numpy as np
from scipy import ndimage
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components, dijkstra
from scipy.spatial import cKDTree

from CheckTerrain import lzo1x, overlays

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'NewGenerator' / 'Tests'))
from StrategicSymmetry import access_responses, exchange_pairs
from CliffBackRules import BackRules, CONVERTED, PROBES, read_rules
sys.path.pop(0)
STUDY = ROOT / "docs" / "路网与岸崖联合求解研究" / "symmetry" / "reference"
TECH = dict(CAMACH=(3,3), CAOUTP=(4,3), CATHOSP=(6,4), CAAIRP=(3,3),
            CAOILD=(2,2), CASLAB=(3,3), CAPOWR=(2,2))


def read_sections(path):
    """Read Westwood INI values literally. Ignore empty keys in mod sections."""
    ini, section = {}, {}
    for row in path.read_bytes().decode('utf-8-sig', errors='replace').splitlines():
        line = row.split(';', 1)[0].strip()
        if line.startswith('[') and line.endswith(']'):
            section = ini.setdefault(line[1:-1], {})
        elif '=' in line:
            key, value = line.split('=', 1)
            if key.strip():
                section[key.strip()] = value.strip()
    return ini


def decode_packs(m):
    section = m['IsoMapPack5']
    raw = base64.b64decode(''.join(section[i] for i in sorted(section, key=int)), validate=True)
    data, pos = bytearray(), 0
    while pos < len(raw):
        length, expected = struct.unpack_from('<HH', raw, pos)
        pos += 4
        if not length or not expected or pos + length > len(raw):
            raise ValueError("invalid IsoMapPack5 block")
        data.extend(lzo1x(raw[pos:pos+length], expected))
        pos += length
    return data


def numbers(s):
    return tuple(map(int, s.split(',')))


def catalog(ini, tiles):
    # Track native slot and subtile, including the mixed wet/dry templates.
    sets = read_sections(ini)
    base, entries, families = 0, {}, []
    for section in sorted(s for s in sets if re.fullmatch(r'TileSet\d{4}', s)):
        info = sets[section]
        family = int(section[-4:])
        for slot in range(1, int(info['TilesInSet'])+1):
            families.append((family, slot))
            index = base
            base += 1
            path = tiles / f"{info['FileName']}{slot:02}.tem"
            if not path.is_file():
                continue
            raw = path.read_bytes()
            cols, rows = struct.unpack_from('<II', raw)
            for sub in range(cols*rows):
                offset, = struct.unpack_from('<I', raw, 16+4*sub)
                if not offset:
                    continue
                height, land, slope = raw[offset+40:offset+43]
                # See VerifyWater.py and MapGenBridgeTiles::WetHeadChannelFrame.
                wet = family == 21 or land in (9, 10)
                if family == 76:
                    wet = sub in ((2,3,4,5) if slot == 1 else (1,2,5,6))
                if family in (19, 80) and height == 0:
                    wet |= (slot == 2 and sub % cols >= 1) or (slot == 5 and sub // cols >= 1)
                entries[index, sub] = family, slot, land, slope, int(wet), height
    lookup = np.full((base, 256, 6), -1, np.int16)
    lookup[:, :, :2] = np.asarray(families)[:, None, :]
    for key, value in entries.items():
        lookup[key] = value
    return lookup


def read_cells(m, lookup):
    w, h = numbers(m['Map']['Size'])[-2:]
    count = (2*w-1)*h
    raw = decode_packs(m)
    if len(raw) < 11*count or raw[11*count:] not in (b'', b'\0'*4):
        raise ValueError('bad trailing bytes')
    records = np.frombuffer(raw, dtype='<u2,<u2,<u4,u1,u1,u1', count=count)
    x, y, tile, sub, z = (records[key].astype(np.int32) for key in records.dtype.names[:5])
    tile[tile == 65535] = 0
    if not np.all((0 <= x) & (x < 512) & (0 <= y) & (y < 512)) or len(np.unique(x*512+y)) != count:
        raise ValueError('missing, duplicate or invalid tile coordinates')
    if tile.max() >= len(lookup):
        raise ValueError(f'unknown tile number {tile.max()}')
    family, slot, land, slope, wet, height = lookup[tile, sub].T
    left, top, width, depth = numbers(m['Map']['LocalSize'])
    edge = w + 2*top + z
    edge += (slope > 0) & (x+y < edge+4)
    inside = ((x-y < 2*(left+width)-w) & (y-x < w-2*left)
              & (x+y > edge) & (x+y <= edge + 2*depth + 2))
    return w, h, x, y, tile, sub, z, family, slot, land, slope, wet, inside


def bridges(x, y, family, slot, sub, land, z, overlay, frame, huts):
    """Pair actual terminals and inspect every station. Never merge deck blobs."""
    members = np.flatnonzero(np.isin(family, [19, 80]))
    templates = {(x[i], y[i]): i for i in members}
    runs = []
    terminals = defaultdict(list)
    for i in members:
        side = slot[i]
        if side > 6:
            continue
        along_x = side <= 3
        start = side not in (3, 6)
        # The innermost road frame on the centre line of an abutment.
        if sub[i] != (7 if start else 4 if along_x else 2):
            continue
        key = (True, family[i] == 19, along_x, int(y[i] if along_x else x[i]))
        terminals[key].append((int(x[i] if along_x else y[i]), start))
    low = np.where(overlay >= 205, overlay.astype(int)-131, overlay)
    for b, a in np.argwhere(np.isin(low, (92, 94, 96, 98)) & (frame == 1)):
        side = low[b,a]
        along_x = side in (92, 94)
        key = (False, overlay[b,a] >= 205, along_x, int(b if along_x else a))
        terminals[key].append((int(a if along_x else b), side in (94, 96)))

    unmatched = 0
    for (high, paved, along_x, fixed), stations in sorted(terminals.items()):
        def point(u):
            return (u, fixed) if along_x else (fixed, u)

        begin = None
        for at, start in sorted(stations):
            if start:
                unmatched += int(begin is not None)
                begin = at
                continue
            if begin is None:
                unmatched += 1
                continue
            first, last = point(begin), point(at)
            broken, missing, piers, covered = [], [], [], []
            for u in range(begin+1, at):
                a, b = point(u)
                if high:
                    code = (24 if paved else 237) + int(not along_x)
                    i = templates.get((a,b))
                    if overlay[b,a] == code:
                        f = frame[b,a]
                        if f in ((7,8) if along_x else (16,17)):
                            broken.append(u)
                        elif f in ((0,4,5,6) if along_x else (9,13,14,15)):
                            covered.append(u)
                        else:
                            missing.append(u)
                    elif (i is not None and slot[i] == (7 if along_x else 12)
                          and land[i] == 11 and z[i] == z[templates[first]]):
                        piers.append(u)
                    else:
                        missing.append(u)
                else:
                    cells = [(a, b+j) if along_x else (a+j, b) for j in (-1,0,1)]
                    values = [int(overlay[v,h]) - 131*int(paved) for h,v in cells]
                    if any(l in (81,82,90,91,100,101) for l in values):
                        broken.append(u)
                    elif all(l in (range(74,81) if along_x else range(83,90)) for l in values):
                        covered.append(u)
                    else:
                        missing.append(u)
            # Presence is descriptive. A hut does not establish playability.
            nearby = sum(any(math.dist(p,h) <= math.sqrt(5) for h in huts) for p in (first,last))
            status = ('cut' if broken else 'absent' if not (piers or covered) and missing
                      else 'unresolved' if missing else 'continuous')
            if high and z[templates[first]] != z[templates[last]]:
                status = 'unresolved'
            runs.append(dict(kind=('paved' if paved else 'wood') + ('-high' if high else '-low'),
                             axis='x' if along_x else 'y', x1=first[0], y1=first[1], x2=last[0],
                             y2=last[1], steps=at-begin, status=status, deck=len(covered),
                             piers=len(piers), damage=len(broken), missing=len(missing),
                             near_huts=nearby, pier_at=csv_numbers(piers), cut_at=csv_numbers(broken)))
            begin = None
        unmatched += int(begin is not None)
    return runs, unmatched


def csv_numbers(nums):
    return ','.join(map(str, nums))


def read_structures(m):
    tech, huts = defaultdict(list), []
    for text in m.get('Structures',{}).values():
        parts = text.split(',')
        if len(parts) < 5:
            continue
        kind = parts[1].upper()
        if kind == 'CABHUT':
            huts.append(tuple(map(int, parts[3:5])))
        if kind in TECH:
            f = np.asarray(TECH[kind])
            tech[kind].append(np.asarray(parts[3:5], dtype=float) + (f-1)*.5)
    return tech, huts


def covered_clear(xy, z, land, overlay=None, rules=BackRules()):
    """Recalc_Attributes on the full map before clipping to LocalSize."""
    if not rules.enabled:
        return np.zeros_like(land, dtype=bool)
    # The one-cell border on the low side prevents wraparound. Include
    # high water and high roads in the samples regardless of TileType.
    height = np.full((515, 515), -1, dtype=np.int32)
    x, y = xy.astype(np.int32).T + 1
    height[y, x] = z
    dry = ((land >= 0) & (land <= 6)) | ((land >= 11) & (land <= 14))
    subject = np.isin(land, CONVERTED)
    if overlay is not None:
        subject &= ~np.isin(overlay, tuple(rules.mineral))
        subject |= np.isin(overlay, tuple(rules.own))
    high = np.maximum.reduce([height[y+dy, x+dx] for dx, dy in PROBES])
    return dry & subject & (high >= height[y, x]+4)


def components(scene, family, land, slope, overlay=None, rules=BackRules()):
    """Four-neighbour terrain graph. Add clear longitudinal crossings as edges.

    The graph intentionally omits object blocking, repairs and naval units.
    Missing pavement and farm TMPs are labelled as flat dry tiles. Tunnels
    and unknown artwork remain out of the graph. No start gets relocated.
    """
    sys.path.insert(0, str(ROOT / 'NewGenerator' / 'Tests'))
    from VerifyDryCliffs import SLOPE_CORNERS, EDGE_VERTICES
    sys.path.pop(0)
    flat = (land < 0) & np.isin(family, (35,38,40))
    traversable = (np.isin(land,(0,11,12,13,14)) | flat) & scene.inside
    scene.covered = scene.inside & covered_clear(scene.xy, scene.z, np.where(flat, 14, land), overlay, rules)
    scene.covered_slopes = int(np.sum(scene.covered & (slope != 0)))
    traversable &= ~scene.covered
    # A low bridge can only be crossed along its centre line. The terminal
    # overlays can stand on a wet shore, so join the dry approaches.
    low_cells = set()
    for run in scene.runs:
        if run['kind'].endswith('low'):
            along_x = run['axis']=='x'
            for k in range(run['steps']+1):
                for side in (-1,0,1):
                    low_cells.add((run['x1']+(k if along_x else side),
                                   run['y1']+(side if along_x else k)))
    x,y = scene.xy.T
    index = np.full((512,512), -1, int)
    index[y,x] = np.arange(len(x))
    if low_cells:
        a,b = np.asarray(list(low_cells)).T
        ids = index[b,a]
        traversable[ids[ids>=0]] = False
    # WaterBridge is a short terrain crossing, not an ordinary shore.
    active = np.flatnonzero(traversable)
    corners = np.asarray(SLOPE_CORNERS)[np.maximum(slope,0)] + scene.z[:,None]
    left, right = [], []
    for dx,dy,side in ((1,0,1),(0,1,2)):
        q = index[np.minimum(y[active]+dy,511), np.minimum(x[active]+dx,511)]
        use = (q>=0) & traversable[q]
        for i,j in zip(EDGE_VERTICES[side], EDGE_VERTICES[side^2]):
            use &= corners[active,i] == corners[q,j]
        left.extend(active[use])
        right.extend(q[use])
    a,b = scene.p.T.astype(int)
    starts = index[b,a]
    if (starts<0).any() or not traversable[starts].all():
        return None
    pairs = len(starts)*(len(starts)-1)//2

    # Contract dry terrain before adding any gate. A ford with many
    # adjacent TMPs is one opportunity, parallel crossings remain distinct.
    def labels(src, dst):
        g = csr_matrix((np.ones(len(src), np.uint8),(src,dst)), shape=(len(x),len(x)))
        return connected_components(g,directed=False)[1]

    def joined(label):
        return sum(v*(v-1)//2 for v in Counter(label[starts]).values())

    i,j = np.asarray(left,int),np.asarray(right,int)
    keep = (family[i]!=76) & (family[j]!=76)
    dry = labels(i[keep],j[keep])
    base, shallow = joined(dry), joined(labels(i,j))
    ford = (family[i]==76) & (family[j]==76)
    connected = labels(i[ford],j[ford])
    banks, border = defaultdict(set), defaultdict(list)
    for edge in np.flatnonzero(~(keep | ford)):
        a,b = i[edge],j[edge]
        if family[b]==76:
            a,b = b,a
        banks[connected[a]].add(dry[b])
        border[connected[a]].append(edge)
    gates = [tuple(ends) for ends in banks.values() if len(ends)>1]
    removed = [border[label] for label,ends in banks.items() if len(ends)>1]
    costs = [1]*len(left)
    for run in scene.runs:
        if run['status'] != 'continuous':
            continue
        extra = int(run['kind'].endswith('low'))
        dx,dy = (extra,0) if run['axis']=='x' else (0,extra)
        ends = [(run['x1']-dx,run['y1']-dy),(run['x2']+dx,run['y2']+dy)]
        if not all(0<=u<512 and 0<=v<512 for u,v in ends):
            continue
        a,b = (index[v,u] for u,v in ends)
        if a>=0 and b>=0 and traversable[a] and traversable[b]:
            left.append(a)
            right.append(b)
            gates.append((dry[a],dry[b]))
            removed.append([len(left)-1])
            costs.append(run['steps'] + 2*extra)
    scene.graph = starts, csr_matrix((costs, (left,right)), shape=(len(x),len(x)))
    scene.network = tuple(dry[starts]), gates
    scene.trials = np.asarray(left,int), np.asarray(right,int), np.asarray(costs), removed
    return base, shallow, joined(labels(left,right)), pairs


class Scene:
    def __init__(self, source, count, lookup, rules=BackRules()):
        m = read_sections(source)
        if m['Map']['Theater'].upper() != 'TEMPERATE':
            raise ValueError(f'not a temperate map: {source}')
        self.digest = hashlib.sha256(source.read_bytes()).hexdigest()
        self.local = numbers(m['Map']['LocalSize'])
        marks = [int(m['Waypoints'][str(i)]) for i in range(count)]
        self.p = np.asarray([(i % 1000, i // 1000) for i in marks], float)
        self.c = self.p.mean(axis=0)
        self.tech, huts = read_structures(m)
        self.huts = len(huts)
        (self.w,self.h,x,y,tile,sub,z,family,slot,land,slope,wet,inside) = read_cells(m, lookup)
        self.center = np.full(2,(self.w+self.h)*.5)
        self.excluded = int(((land < 0) & inside).sum())
        self.unknown = Counter(family[(land < 0) & inside].tolist())
        self.area = int(inside.sum())
        self.xy = np.column_stack((x,y))
        self.inside = inside
        self.z = z
        self.mask = dict(water=inside & (wet == 1), cliff=inside & np.isin(family, (10,15,56)),
                         ramp=inside & np.isin(family, (23,25,47)))
        overlay, frame = (np.frombuffer(overlays(m,name),np.uint8).reshape(512,512)
                          for name in ('OverlayPack','OverlayDataPack'))
        ov = overlay[y,x]
        self.mask.update(ore=inside & (ov >= 102) & (ov <= 121),
                         gems=inside & (ov >= 27) & (ov <= 38))
        footprint = np.zeros((512,512),bool)
        footprint[y,x] = inside
        water = np.zeros_like(footprint)
        water[y,x] = self.mask['water']
        # Do not count the map's outer edge as the shoreline of an ocean.
        boundary = ndimage.binary_dilation(footprint & ~water) & water
        self.mask['bank'] = boundary[y,x]
        self.touches = int((water & ~ndimage.binary_erosion(footprint)).sum())
        labels, count_bodies = ndimage.label(water)
        self.major_water = int(np.bincount(labels[water]).max()) if count_bodies else 0
        self.water_full = int((wet==1).sum())
        self.points = {k:self.xy[v] for k,v in self.mask.items()}
        self.index = {k:cKDTree(points) for k,points in self.points.items() if len(points)}
        deck = (np.isin(ov, (24,25,237,238)) | ((ov>=74)&(ov<=101)) | ((ov>=205)&(ov<=232)))
        self.deck = int((inside & deck).sum())
        self.shallow = int((inside & (family == 76)).sum())
        self.head = int((inside & np.isin(family, [19,80])).sum())
        self.runs, self.unmatched = bridges(x, y, family, slot, sub, land, z, overlay, frame, huts)
        self.shallows = Counter()
        for i in np.flatnonzero(family == 76):
            width = 2 if slot[i] == 1 else 4
            self.shallows[(int(x[i]-sub[i]%width), int(y[i]-sub[i]//width), int(slot[i]))] += 1
        self.reach = components(self, family, land, slope, ov, rules)
        self.shallow_points = self.xy[(family == 76) & inside]


D4 = {'center':((-1.,0),(0,-1.)), 'mirror-xy':((0.,1.),(1.,0.)),
      'mirror-sum':((0.,-1.),(-1.,0.)), 'mirror-x':((-1.,0),(0,1.)), 'mirror-y':((1.,0),(0,-1.))}


def order(name):
    return 2 if name in D4 else int(name[-1])


def turn(name,k=1):
    if name in D4:
        return np.asarray(D4[name]) if k%2 else np.eye(2)
    theta = 2*math.pi*k/order(name)
    a,b = np.round([math.cos(theta),math.sin(theta)], 12)
    return np.array([[a,-b],[b,a]])


def project(points, name, center, k=1):
    return (points-center) @ turn(name,k).T + center


@cache
def cycles(n,k):
    # For 8 players there are at most 8! permutations to examine, once.
    base = np.arange(n)
    all_p = np.array(list(itertools.permutations(range(n))))
    powers = []
    p = all_p.copy()
    valid = np.ones(len(all_p),bool)
    for _ in range(1,k):
        powers.append(p)
        valid &= (p!=base).all(axis=1)
        p = np.take_along_axis(all_p, p, axis=1)
    valid &= (p==base).all(axis=1)
    return np.stack(powers,axis=1)[valid]


def candidates(n):
    return [*D4, *(f'rotate-{k}' for k in range(3,n+1) if n%k==0)] if n%2==0 else [
        f'rotate-{k}' for k in range(3,n+1) if n%k==0]


def seeded_cover(starts, target, offset):
    # Each cohort in StartingAreas is projected from its first seat. Oblique
    # turns round once. Re-projecting a rounded seat would introduce drift.
    n = len(starts)
    images = np.floor(target+.5-offset)
    lookup = {tuple(p):i for i,p in enumerate(starts)}
    orbits = set()
    for i in range(n):
        indices = {i, *(lookup.get(tuple(p)) for p in images[:,i])}
        if None not in indices and len(indices) == 1+len(images):
            orbits.add(sum(1<<j for j in indices))
    masks = {0}
    for orbit in orbits:
        masks |= {v|orbit for v in masks if not v & orbit}
    return (1<<n)-1 in masks


def match(scene, kind, center, offset=0.):
    k = order(kind)
    p = scene.p + offset
    target = np.array([project(p,kind,center,j) for j in range(1,k)])
    perms = cycles(len(p),k)
    error = (p[perms]-target)
    squared = np.sum(error**2,axis=-1)
    ms = squared.mean(axis=(1,2))
    j = ms.argmin()
    exact = seeded_cover(scene.p, target, offset)
    return (float(np.sqrt(ms[j])), float(np.sqrt(squared[j].max())), exact,
            csv_numbers(perms[j,0]+1))


def ratio(a):
    return round(float(a),4)


def delta(scene, kind, name, center):
    # Coverage tests ask the inverse question as well. For an involution the
    # inverse is the same. For rotations both turns are present in the orbit.
    points = scene.points[name]
    if not len(points):
        return {}
    target = np.concatenate([project(points,kind,center,k) for k in range(1,order(kind))])
    d = scene.index[name].query(target)[0]
    index = np.zeros((512,512),bool)
    index[tuple(points.T)] = True
    rounded = np.floor(target+.5).astype(int)
    keep = ((rounded >= 0)&(rounded < 512)).all(axis=1)
    # Nearest-cell pullback avoids multiplying pixels during oblique turns.
    overlap = index[tuple(rounded[keep].T)].sum()/len(target)
    return {name+'_hit':ratio(overlap), name+'_near2':ratio((d<=2).mean()),
            name+'_near4':ratio((d<=4).mean()), name+'_near8':ratio((d<=8).mean()),
            name+'_p90':ratio(np.percentile(d,90))}


def tech_scores(scene, kind, center):
    distances = []
    for items in scene.tech.values():
        index = cKDTree(items)
        for k in range(1,order(kind)):
            distances.extend(index.query(project(np.asarray(items),kind,center,k))[0])
    return dict(tech_hit=ratio(np.mean(np.array(distances)<=.71)), tech_near4=ratio(
        np.mean(np.array(distances)<=4))) if distances else {}


def score(scene, kind):
    rms, worst, exact, perm = match(scene, kind, scene.c)
    _, fixed_max, wp_locked, _ = match(scene, kind, scene.center)
    _, plot_max, core_locked, _ = match(scene, kind, scene.center, .5)
    result = dict(transform=kind, perm=perm, spawn_rms=ratio(rms), spawn_max=ratio(worst),
                  centered_exact=int(exact), wp_locked=int(wp_locked), plot_locked=int(core_locked),
                  wp_max=ratio(fixed_max), plot_max=ratio(plot_max))
    for key in ('water','bank','cliff','ramp','ore','gems'):
        result.update(delta(scene,kind,key,scene.c))
    result.update(tech_scores(scene, kind, scene.c))
    return result


def detour_profile(scene, original, peers):
    """Measure the effect of closing an entrance, including redundant links."""
    starts, _ = scene.graph
    src,dst,cost,removed = scene.trials
    i,j = np.triu_indices(len(starts),1)
    mask = np.ones(len(src),bool)
    critical, longer, largest, impacts = 0,0,0,[]
    for cut in removed:
        mask[cut] = False
        graph = csr_matrix((cost[mask],(src[mask],dst[mask])),shape=scene.graph[1].shape)
        mask[cut] = True
        alternate = dijkstra(graph,directed=False,indices=starts)[:,starts]
        lost = np.isfinite(original) & ~np.isfinite(alternate)
        finite = np.isfinite(original) & np.isfinite(alternate)
        delta = np.subtract(alternate,original,out=np.zeros_like(original),where=finite)
        if lost.any():
            critical += 1
        elif delta.max() > 0:
            longer += 1
        largest = max(largest,int(delta.max()))
        impacts.append(delta)
    # For each playable pair compare the complete distribution of finite
    # delays. Disconnections are checked independently by their partitions.
    if impacts:
        ordered = np.sort(impacts,axis=0)
        a,b = ordered[:,i,j],ordered[:,peers[i],peers[j]]
        difference = ratio(2*abs(a-b).sum()/(a+b).sum()) if (a+b).sum() else ''
    else:
        difference = ''
    return dict(critical=critical, shortcuts=longer, longest_detour=largest, delay_difference=difference)


def response(scene, distance, peers, radius):
    """Opportunity and counterfactual measures at the chosen player permutation."""
    homes, gates = scene.network
    baseline, changes = access_responses(homes, gates)
    swapped = Counter()
    for cut, count in changes.items():
        swapped[exchange_pairs(cut,peers)] += count
    if len(baseline) != scene.reach[2]:
        raise ValueError(f'contracting dry regions lost a route at {scene.p}')
    profile = np.array([np.bincount(row[row<=radius].astype(int),minlength=radius+1).cumsum()
                        for row in distance])
    # Integrate expansion over the whole opening, not just the final radius.
    def normalised(a, b):
        return ratio(2*abs(a-b).sum()/max(1.,(a+b).sum()))

    def encode(cut):
        return ','.join(f'{a+1}-{b+1}' for a,b in sorted(cut)) or '-'

    data = dict(gates=len(gates), critical=len(gates)-changes[frozenset()],
                cut_mismatch=sum((changes-swapped).values()),
                losses=' '.join(f'{encode(cut)}*{n}' for cut,n in sorted(changes.items(),
                                key=lambda item: encode(item[0]))),
                growth_difference=normalised(profile,profile[peers]))
    # A tied arrival splits the claim. No arbitrary distance window, and
    # completely inaccessible targets are not claimed by all players.
    def arrival(key, times):
        valid = times[:,np.isfinite(times).any(axis=0)]
        data[key+'_available'] = valid.shape[1]
        data[key+'_first'] = data[key+'_difference'] = data[key+'_claim'] = ''
        if not valid.shape[1]:
            return
        first = valid.min(axis=1)
        data[key+'_first'] = csv_numbers(int(v) if np.isfinite(v) else '-' for v in first)
        if np.isfinite(first).all():
            data[key+'_difference'] = normalised(first,first[peers])
        closest = valid == valid.min(axis=0)
        claim = (closest/closest.sum(axis=0)).sum(axis=1)
        data[key+'_claim'] = normalised(claim,claim[peers])

    arrival('mine',distance[:,scene.mask['ore'] | scene.mask['gems']])
    visits = []
    for kind, buildings in scene.tech.items():
        width,height = TECH[kind]
        for center in buildings:
            x0,y0 = center-(np.array([width,height])-1)*.5
            x,y = scene.xy.T
            door = (((x==x0-1) | (x==x0+width)) & (y>=y0) & (y<y0+height) |
                    ((y==y0-1) | (y==y0+height)) & (x>=x0) & (x<x0+width))
            if door.any():
                visits.append(distance[:,door].min(axis=1))
    arrival('tech',np.array(visits).T if visits else distance[:,:0])
    return data


def alternatives(paths, peers):
    """Blind control: keep the terrain, change who plays whose role."""
    k, player = 1, peers[0]
    while player:
        k += 1
        player = peers[player]
    options = cycles(len(peers),k)[:,0]
    options = options[~((options == peers).all(axis=1) | (options == np.argsort(peers)).all(axis=1))]
    result = dict(other_actions=len(options), other_access_matches=0, comparable_actions=0,
                  other_distance='', actions_better='', actions_tied='')
    if not len(options):
        return result
    images = np.vstack((peers, options))
    i,j = np.triu_indices(len(paths),1)
    u,v = images[:,i],images[:,j]
    original, image = paths[i,j], paths[u,v]
    valid = (np.isfinite(original)==np.isfinite(image)).all(axis=1)
    result['other_access_matches'] = int(valid[1:].sum())
    distinct = ((u!=i)|(v!=j)) & ((u!=j)|(v!=i)) & np.isfinite(original) & np.isfinite(image)
    count = distinct.sum(axis=1)
    if not valid[0] or not count[0]:
        return result
    a,b = np.where(distinct,original,0.),np.where(distinct,image,0.)
    difference = (np.abs(a-b)/np.maximum(1,(a+b)/2)).sum(axis=1)/np.maximum(1,count)
    # Compare the same amount of evidence; do not give credit to a
    # permutation which drops a difficult trip by swapping its endpoints.
    data = difference[1:][valid[1:] & (count[1:] == count[0])]
    if len(data):
        other, goal = np.round(data,12), round(difference[0],12)
        result.update(comparable_actions=len(other),other_distance=ratio(np.median(data)),
                      actions_better=int((other<goal).sum()),actions_tied=int((other==goal).sum()))
    return result


def layout(scene, perm):
    """Compare terrain around corresponding bases, without requiring congruent coastlines."""
    n = len(scene.p)
    peers = np.array(numbers(perm)) - 1
    x, y = scene.xy.T
    west, north, width, height = scene.local
    # The central half of each displayed dimension occupies about 1/4 of the map.
    u, v = x-y + scene.w - 2*west, x+y-scene.z - scene.w - 2*north
    window = (2*abs(u-width) <= width) & (2*abs(v-height-1) <= height) & scene.inside
    water = scene.mask['water']
    count = int(water.sum())
    footprint = np.zeros((512,512),bool)
    footprint[y,x] = scene.inside
    wet = np.zeros_like(footprint)
    wet[y,x] = water
    connected, _ = ndimage.label(wet)
    rim = wet & ~ndimage.binary_erosion(footprint)
    exterior = np.unique(connected[rim])
    open_cells = np.isin(connected,exterior)
    # Distinct wet masses touching the outside are different from one enclosing sea.
    data = dict(wet=count, edge_bodies=len(exterior), edge_connected=int(open_cells.sum()),
                central_water=ratio(water[window].mean()), outer_water=ratio(water[scene.inside & ~window].mean()),
                largest_share=ratio(scene.major_water/count) if count else '')
    if scene.reach is None:
        return data
    starts, graph = scene.graph
    # Distances are in cardinal cell steps. Every deck edge is charged its actual span.
    distance = dijkstra(graph, directed=False, indices=starts)
    paths = distance[:,starts]
    # Use one scale for the whole map. The smallest pair of bases defines disjoint home ranges.
    spacing = np.linalg.norm(scene.p[:,None,:] - scene.p[None,:,:],axis=2)
    radius = int(spacing[np.triu_indices(n,1)].min()/2)
    radius2 = radius**2
    masks = np.sum((scene.p[:,None,:]-scene.xy)**2,axis=-1) <= radius2
    dry = (distance<=radius).sum(axis=1)
    shore = (masks & water).sum(axis=1) / (masks & scene.inside).sum(axis=1)
    def relative(a, b):
        return abs(a-b)/np.maximum(1,(a+b)/2)
    # Compare different physical trips only. Swapping the ends of a single
    # undirected path would, trivially, give a zero on every two-player map.
    ia,ib = np.triu_indices(n,1)
    different = ((peers[ia]!=ib) | (peers[ib]!=ia)) & ((peers[ia]!=ia) | (peers[ib]!=ib))
    a, b = paths[ia[different],ib[different]], paths[peers[ia[different]],peers[ib[different]]]
    keep = np.isfinite(a) & np.isfinite(b)
    data.update(response(scene, distance, peers, radius))
    disruption = detour_profile(scene, paths, peers)
    if disruption['critical'] != data['critical']:
        raise ValueError(f'gate closure changed a different partition at {scene.p}')
    data.update(disruption)
    data.update(alternatives(paths, peers))
    data.update(home_radius=radius, walk_area=csv_numbers(dry),
                walk_difference=ratio(np.mean(relative(dry,dry[peers]))),
                water_difference=ratio(abs(shore-shore[peers]).mean()),
                compared_pairs=len(a), access_changes=int((np.isfinite(a)!=np.isfinite(b)).sum()),
                finite_pairs=int(keep.sum()),
                distance_difference=ratio(np.mean(relative(a[keep],b[keep]))) if keep.any() else '',
                distances=csv_numbers(int(v) if np.isfinite(v) else '-' for v in paths[ia,ib]))
    return data


def measure(scene):
    runs = scene.runs
    count = Counter(run['status'] for run in runs)
    water = len(scene.points['water'])
    starts = ' '.join(csv_numbers(p) for p in scene.p.astype(int))
    reach = scene.reach or ('',)*4
    return dict(size=csv_numbers((scene.w,scene.h)), local=csv_numbers(scene.local), starts=starts,
                cx=ratio(scene.c[0]), cy=ratio(scene.c[1]), local_cells=scene.area, wet_cells=water,
                wet_fraction=ratio(water/scene.area), wet_full=scene.water_full,
                edge_wet=scene.touches, largest_wet=scene.major_water, bank_cells=len(scene.points['bank']),
                cliff_cells=len(scene.points['cliff']), ramp_cells=len(scene.points['ramp']),
                ore_cells=len(scene.points['ore']), gems_cells=len(scene.points['gems']),
                tech_count=sum(map(len,scene.tech.values())), deck_overlay=scene.deck,
                abutment_or_pier=scene.head, shallow_cells=scene.shallow,
                shallow_templates=sum(v==8 for v in scene.shallows.values()),
                partial_shallows=sum(v!=8 for v in scene.shallows.values()),
                unmatched_ends=scene.unmatched, continuous=count['continuous'],
                cut=count['cut'], empty=count['absent'], unresolved=count['unresolved'],
                huts=scene.huts, base_pairs=reach[0], shallow_pairs=reach[1],
                terrain_pairs=reach[2], all_pairs=reach[3], missing_tmp=scene.excluded,
                blocked_clear=int(scene.covered.sum()), blocked_slopes=scene.covered_slopes,
                missing_sets=csv_numbers(sorted(scene.unknown)), sha256=scene.digest)


def read_table(path):
    with path.open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f,delimiter='\t'))


def write_table(path, records):
    columns = list(dict.fromkeys(k for r in records for k in r))
    # Keep the last column populated even on a dry map or a span with no gaps.
    for tag in ('sha256', 'transform', 'status', 'cells'):
        if tag in columns:
            columns.append(columns.pop(columns.index(tag)))
            break
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        writer = csv.DictWriter(f, columns, delimiter='\t', lineterminator='\n')
        writer.writeheader()
        writer.writerows(records)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True,help='directory containing Maps and INI')
    parser.add_argument('--ini',type=Path,default=ROOT/'相关INI'/'temperatmd.ini')
    parser.add_argument('--tiles',type=Path,required=True,help='TEMPERATE tile directory')
    parser.add_argument('--input',type=Path,default=STUDY/'samples.tsv')
    parser.add_argument('--out',type=Path,required=True,help='separate results directory')
    args = parser.parse_args()
    samples = read_table(args.input)
    lookup = catalog(args.ini,args.tiles)
    summary, alternatives, connections, shallow, layouts = [], [], [], [], []
    for row in samples:
        fields = dict(id=row['id'],title=row['title'],players=row['players'])
        source = (args.root / row['file']).resolve()
        if not source.is_relative_to(args.root.resolve()):
            raise ValueError(f'outside map folder: {source}')
        scene = Scene(source, int(fields['players']), lookup, read_rules(args.ini.with_name('rulesmd.ini')))
        modes = candidates(len(scene.p))
        options = [score(scene, mode) for mode in modes]
        picked, = [d for d in options if d['transform']==row['view']]
        eligible = [d for d in options if scene.w==scene.h or d['transform'] not in ('mirror-x','mirror-y')]
        summary.append({**fields, **measure(scene),
                        'fixed_plot_any':max(d['plot_locked'] for d in eligible),
                        'fixed_waypoint_any':max(d['wp_locked'] for d in eligible),
                        'full_rotation_rms':options[-1]['spawn_rms'] if len(scene.p)>=3 else '',
                        **picked})
        layouts.append({**fields, **layout(scene, picked['perm']), 'transform':picked['transform']})
        alternatives.extend({**fields,**v} for v in options)
        connections.extend({**fields,**v} for v in scene.runs)
        shallow.extend({**fields, 'x':x, 'y':y, 'slot':s, 'cells':n}
                       for (x,y,s),n in sorted(scene.shallows.items()))
    args.out.mkdir(parents=True,exist_ok=True)
    for name, rows in [('measurements',summary),('alternatives',alternatives),
                       ('spans',connections),('shallows',shallow),('layouts',layouts)]:
        write_table(args.out/f'{name}.tsv',rows)
    print(f'{len(summary)} maps, {len(alternatives)} transforms, {len(connections)} matched spans, '
          f'{len(shallow)} shallow-water templates (including partials)')


if __name__ == '__main__':
    main()
