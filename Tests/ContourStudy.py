import argparse
import json
import math
from collections import deque
from pathlib import Path

MASK = 0xffffffff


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


def shape(seed, scale, amplitude, r=31):
    h = coord_hash(seed, 0, 0x719)
    lobes = [(0, 0, r-5, r-7)]
    for k in range(2):
        v = coord_hash(k, seed, h)
        lobes.append(((v % 17)-8, ((v >> 8) % 17)-8, r-9+(v % 5), r-13+((v >> 12) % 6)))
    result = set()
    for y in range(-r, r+1):
        for x in range(-r, r+1):
            u = x + int(amplitude * noise(x, y, scale, h) / 128)
            v = y + int(amplitude * noise(x, y, scale, h ^ 0x51c7) / 128)
            if any((u-cx)**2*ry**2+(v-cy)**2*rx**2 <= rx**2*ry**2 for cx, cy, rx, ry in lobes):
                result.add((x, y))
    for _ in range(4):
        remove, add = [], []
        for y in range(-r, r+1):
            for x in range(-r, r+1):
                votes = sum((x+dx, y+dy) in result for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)))
                if (x,y) in result and votes <= 1:
                    remove.append((x,y))
                if (x,y) not in result and votes >= 3:
                    add.append((x,y))
        result.difference_update(remove)
        result.update(add)
    return result


def measure(cells):
    longest, edges, starts, anchors = 0, 0, 0, 0
    for dx,dy in ((1,0),(0,1),(-1,0),(0,-1)):
        boundary = {(x,y) for x,y in cells if (x+dx,y+dy) not in cells}
        edges += len(boundary)
        for x,y in boundary:
            if (x+dy,y-dx) not in boundary:
                starts += 1
                length = 1
                while (x-dy*length,y+dx*length) in boundary:
                    length += 1
                longest = max(longest,length)
            valid = True
            for t in range(-4,5):
                for n in range(-2,7):
                    high = (x+dx*n-dy*t,y+dy*n+dx*t) in cells
                    if (t == 0 and high != (n <= 0)) or (n == -2 and not high) or (n == 6 and high):
                        valid = False
                        break
                if not valid:
                    break
            anchors += valid
    pending, seen, components = set(cells), set(), 0
    while pending:
        components += 1
        queue = deque([pending.pop()])
        while queue:
            x,y = queue.popleft()
            for dx,dy in ((1,0),(0,1),(-1,0),(0,-1)):
                n = x+dx,y+dy
                if n in pending:
                    pending.remove(n)
                    queue.append(n)
    return dict(longest=longest, edges=edges, turns=starts, anchors=anchors, components=components)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seeds', type=int, default=24)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    results = []
    for scale in (6,10,14,20):
        for amplitude in (0,2,4,6):
            samples = [measure(shape(seed,scale,amplitude)) for seed in range(args.seeds)]
            results.append(dict(scale=scale,amplitude=amplitude,
                longest_max=max(s['longest'] for s in samples),
                longest_mean=round(sum(s['longest'] for s in samples)/len(samples),2),
                turns_per_100=round(100*sum(s['turns'] for s in samples)/sum(s['edges'] for s in samples),2),
                anchors_min=min(s['anchors'] for s in samples),
                disconnected=sum(s['components'] != 1 for s in samples)))
    args.output.write_text(json.dumps(results,indent=2),encoding='utf-8')
    print(json.dumps(results,indent=2))


if __name__ == '__main__':
    main()
