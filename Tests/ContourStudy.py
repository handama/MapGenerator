import argparse
import json
import math
from collections import deque
from pathlib import Path

MASK = 0xffffffff

# 24-step (15 degree) rotation table in Q8 fixed point (256 == 1.0),
# mirroring the planned C++ lobe rotation so the study measures what the
# generator will build.
_STEPS = 24
COS_Q8 = [round(256.0 * math.cos(2 * math.pi * k / _STEPS)) for k in range(_STEPS)]
SIN_Q8 = [round(256.0 * math.sin(2 * math.pi * k / _STEPS)) for k in range(_STEPS)]


def coord_hash(x, y, salt):
    h = ((x * 0x9e3779b1) ^ (y * 0x85ebca77) ^ ((salt + 0x165667b1) * 0xc2b2ae3d)) & MASK
    h = ((h ^ (h >> 15)) * 0x2c1b3c6d) & MASK
    h = ((h ^ (h >> 12)) * 0x297a2d39) & MASK
    return (h ^ (h >> 15)) & MASK


def noise(x, y, scale, seed):
    qx, fx = divmod(x, scale)
    qy, fy = divmod(y, scale)
    a = coord_hash(qx, qy, seed) % 257 - 128
    b = coord_hash(qx + 1, qy, seed) % 257 - 128
    c = coord_hash(qx, qy + 1, seed) % 257 - 128
    d = coord_hash(qx + 1, qy + 1, seed) % 257 - 128
    return int((a*(scale-fx)*(scale-fy) + b*fx*(scale-fy) + c*(scale-fx)*fy + d*fx*fy)/(scale*scale))


def smooth(cells, r, rounds=4):
    for _ in range(rounds):
        remove, add = [], []
        for y in range(-r, r+1):
            for x in range(-r, r+1):
                votes = sum((x+dx, y+dy) in cells for dx, dy in ((1,0),(-1,0),(0,1),(0,-1)))
                if (x, y) in cells and votes <= 1:
                    remove.append((x, y))
                if (x, y) not in cells and votes >= 3:
                    add.append((x, y))
        cells.difference_update(remove)
        cells.update(add)
    return cells


def shape(seed, params):
    """Compact, elongated, bent-ridge and crescent prototypes using the
    generator's fixed-point rotation, domain noise and smoothing constants."""
    r = params['r']
    h = coord_hash(seed, 0, 0x719)

    def angle(bits):
        ang = bits % _STEPS
        if ang % 6 == 0:
            ang = (ang + 3) % _STEPS
        return ang

    count = 2 + ((h >> 4) % 3)
    off = max(3, r // 5)
    lobes = [(0, 0, r-2, r-3, angle(h >> 6))]
    for k in range(count - 1):
        v = coord_hash(k, seed, h)
        lobes.append(((v % (2*off+1)) - off, ((v >> 8) % (2*off+1)) - off,
                      max(4, r - 10 + ((v >> 16) % 5)), max(4, r - 11 + ((v >> 20) % 5)),
                      angle(v >> 24)))
    form = params.get('form', 0)
    amp = 3 if form == 0 else 2
    macro_angle = angle(h >> 12)
    oct2 = params['octave2']
    result = set()
    for y in range(-r, r+1):
        for x in range(-r, r+1):
            u = x + int((amp * noise(x, y, 6, h)
                         + oct2 * noise(x, y, 14, h ^ 0x2ae1)) / 128)
            v = y + int((amp * noise(x, y, 6, h ^ 0x51c7)
                         + oct2 * noise(x, y, 14, (h ^ 0x2ae1) ^ 0x51c7)) / 128)
            def ellipse(a, b, rx, ry):
                return a*a*ry*ry + b*b*rx*rx <= rx*rx*ry*ry
            if form:
                c, s = COS_Q8[macro_angle], SIN_Q8[macro_angle]
                a, b = int((u*c + v*s)/256), int((-u*s + v*c)/256)
                length = r - 3
                width = max(7, r * (48 if params['layers'] == 1 else 65) // 100)
                if form == 1:
                    inside = ellipse(a, b, length, width)
                elif form == 2:
                    bend = int((a*a - length*length//2)/(2*length))
                    inside = ellipse(a, b-bend, length, width)
                else:
                    inside = ellipse(a, b, r-2, r-3) and not ellipse(
                        a-r//2-((h >> 20) % 3), b, max(5, r*68//100), r*63//100)
            else:
                inside = False
                for cx, cy, rx, ry, ang in lobes:
                    ex, ey = u-cx, v-cy
                    c, s = COS_Q8[ang], SIN_Q8[ang]
                    if ellipse(int((ex*c + ey*s)/256), int((-ex*s + ey*c)/256), rx, ry):
                        inside = True
                        break
            if inside:
                result.add((x, y))
    return smooth(result, r)


def chamfer_from(seeds, allowed, r):
    """Chamfer distance (orth 3 / diag 4) from the seed set, relaxed only over
    the `allowed` cells (the massif interior), mirroring the C++ field where
    outside cells are 0-sources and never relaxation targets."""
    inf = 4 * r + 16
    d = {}
    for y in range(-r, r+1):
        for x in range(-r, r+1):
            if (x, y) in allowed:
                d[(x, y)] = 0 if (x, y) in seeds else inf
            else:
                d[(x, y)] = 0 if (x, y) in seeds else None
    for back in (False, True):
        ys = range(r, -r-1, -1) if back else range(-r, r+1)
        for y in ys:
            for x in (range(r, -r-1, -1) if back else range(-r, r+1)):
                if (x, y) not in allowed:
                    continue
                neigh = ((-1, 0, 3), (0, -1, 3), (-1, -1, 4), (1, -1, 4)) if not back \
                    else ((1, 0, 3), (0, 1, 3), (1, 1, 4), (-1, 1, 4))
                best = d[(x, y)]
                for dx, dy, cost in neigh:
                    n = (x+dx, y+dy)
                    if d.get(n) is not None:
                        best = min(best, cost + d[n])
                d[(x, y)] = best
    return d


def layer_grid(seed, params):
    """Level assignment prototype: warped distance field + per-layer tilted
    spacing, mirroring the planned BuildCliffPlateaus changes."""
    r = params['r']
    cells = shape(seed, params)
    outside = {(x, y) for y in range(-r, r+1) for x in range(-r, r+1)} - cells
    field = chamfer_from(outside, cells, r)
    d = {p: field[p] for p in cells}
    h = coord_hash(seed, 0, 0x719)
    warp_scale = max(10, r // 2)
    grid = {}
    spacing_var = params['spacing_var']
    for (x, y) in cells:
        dv = d[(x, y)] + params['warp_amp'] * noise(x, y, warp_scale, h ^ 0x9e37) // 128
        level, threshold = 1, 0
        for layer in range(1, params['layers']):
            hl = coord_hash(layer, seed & 0xff, h ^ 0x314d)
            axis = x if (hl & 1) else y
            tilt = axis if (hl & 2) else -axis
            spread = (2 * spacing_var * ((hl >> 24) % (spacing_var + 1)) // (spacing_var + 1)
                      - spacing_var) if spacing_var > 0 else 0
            threshold += params['spacing_base'] + spread + 12 * tilt // r
            if dv <= threshold:
                break
            level += 1
        grid[(x, y)] = level
    return grid


def boundary(cells, level):
    """Cells at `level` that touch a lower level (outside counts as 0)."""
    return {p for p in cells if cells[p] == level
            and any(cells.get((p[0]+dx, p[1]+dy), 0) < level
                    for dx, dy in ((1,0),(-1,0),(0,1),(0,-1)))}


def measure_layer(cells, bnd, level):
    """Straight runs, turn density and ramp anchors of one contour."""
    longest = 0
    starts = 0
    for dx, dy in ((1, 0), (0, 1), (-1, 0), (0, -1)):
        for x, y in bnd:
            if (x-dy, y+dx) not in bnd:
                starts += 1
                length = 1
                while (x+dy*length, y-dx*length) in bnd:
                    length += 1
                longest = max(longest, length)
    anchors = 0
    for x, y in bnd:
        for dx, dy in ((1, 0), (0, 1), (-1, 0), (0, -1)):
            ok = True
            for t in range(-4, 5):
                for n in range(-2, 7):
                    high = cells.get((x+dx*n-dy*t, y+dy*n+dx*t), 0) >= level
                    if (t == 0 and high != (n <= 0)) or (n == -2 and not high) or (n == 6 and high):
                        ok = False
                        break
                if not ok:
                    break
            if ok:
                anchors += 1
                break
    return dict(longest=longest, starts=starts, anchors=anchors, cells=len(bnd))


def components(grid):
    seen = set()
    count = 0
    for p in grid:
        if p in seen:
            continue
        count += 1
        queue = deque([p])
        seen.add(p)
        while queue:
            x, y = queue.popleft()
            for dx, dy in ((1,0),(-1,0),(0,1),(0,-1)):
                n = (x+dx, y+dy)
                if n in grid and n not in seen:
                    seen.add(n)
                    queue.append(n)
    return count


def measure(grid, params):
    per_level = []
    spacing = []
    for level in range(2, params['layers'] + 1):
        bnd = boundary(grid, level)
        if not bnd:
            continue
        per_level.append(measure_layer(grid, bnd, level))
        if level + 1 <= params['layers']:
            nxt = boundary(grid, level + 1)
            if nxt:
                d = chamfer_from(nxt, set(grid), params['r'])
                spacing.extend(d[p] // 3 for p in bnd)
    edges = sum(m['cells'] for m in per_level) * 4
    starts = sum(m['starts'] for m in per_level)
    return dict(
        longest=max((m['longest'] for m in per_level), default=0),
        anchors=min((m['anchors'] for m in per_level), default=0),
        turns_per_100=round(100 * starts / max(1, edges), 2),
        spacing_min=min(spacing) if spacing else 0,
        spacing_max=max(spacing) if spacing else 0,
        spacing_kinds=len(set(spacing)),
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seeds', type=int, default=24)
    parser.add_argument('--radius', type=int, default=31)
    parser.add_argument('--layers', type=int, default=3)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()

    results = []
    for warp_amp in (0, 6, 9, 12):
        for spacing_var in (0, 5, 10):
            for octave2 in (0, 3):
                params = dict(r=args.radius, layers=args.layers, warp_amp=warp_amp,
                              spacing_base=27, spacing_var=spacing_var, octave2=octave2)
                samples = []
                for seed in range(args.seeds):
                    grid = layer_grid(seed, params)
                    m = measure(grid, params)
                    m['components'] = components(grid)
                    samples.append(m)
                results.append(dict(warp_amp=warp_amp, spacing_var=spacing_var,
                                    octave2=octave2,
                    longest_max=max(s['longest'] for s in samples),
                    longest_mean=round(sum(s['longest'] for s in samples)/len(samples), 1),
                    anchors_min=min(s['anchors'] for s in samples),
                    turns_max=max(s['turns_per_100'] for s in samples),
                    turns_mean=round(sum(s['turns_per_100'] for s in samples)/len(samples), 1),
                    spacing_min=min(s['spacing_min'] for s in samples),
                    spacing_max=max(s['spacing_max'] for s in samples),
                    spacing_kinds_min=min(s['spacing_kinds'] for s in samples),
                    split=sum(s['components'] > 1 for s in samples)))
    args.output.write_text(json.dumps(results, indent=2), encoding='utf-8')
    print(json.dumps(results, indent=2))


if __name__ == '__main__':
    main()
