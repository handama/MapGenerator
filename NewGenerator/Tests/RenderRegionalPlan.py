"""Draw the planning guides, with optional confirmed entrances. Never reads a YRM."""
from pathlib import Path
import argparse
import csv
import json
import collections

from PIL import Image, ImageDraw, ImageFont

BG = '#142739'
WHITE = '#f5f9fd'
SOFT = '#b4ccdb'
SEA = '#236a95'
CLIFF = '#65473f'
RAMP = '#fff6dd'
LEVEL = ['#abcfa0', '#dfd7af', '#dcb482', '#c28566']
ROAD = '#33495e'
BRIDGE = '#ff632c'
FALLS = '#66f5fc'
FORD = '#ffe476'
DIRECTION = [(0, -1), (1, 0), (0, 1), (-1, 0)]
LABEL = {'head-of-bay': '湾头洼地', 'shared-saddle': '共用鞍部', 'nested-fronts': '多级前沿',
         'allied-fronts': '同队共台', 'spurs': '山嘴与谷口', 'lowland': '低地', 'river': '共用河谷',
         'watershed': '汇合山脊', 'ring': '共用环台', 'divide': '轴线山脊',
         'ridge-and-bay': '山脊与水湾', 'allied-watershed': '分层共用山脊',
         'high-pass': '双层山口', 'estuaries': '湾头争路', 'passes': '交会山口',
         'joined-waters': '支流汇湖', 'connected-ridges': '山脊交会', 'upland-basin': '台地湖盆',
         'lake-streams': '河口与湖湾', 'inward': '双向汇水',
         'meander': '双弯河谷', 'confluence': '两河汇流', 'frontiers': '邻区分层'}


def tsv(file):
    if file.exists():
        with file.open(encoding='utf-8-sig') as stream:
            return list(csv.DictReader(stream, delimiter='\t'))
    return []


def edges(path):
    if path.exists():
        for line in path.read_text().splitlines():
            if line.startswith('contour '):
                _, index, level, closed, count = line.split()
            elif line.strip():
                x, y, d = map(int, line.split())
                dx, dy = DIRECTION[d]
                yield (x, y), (x + dx, y + dy), int(level)


def regions(cells, lines, sea):
    """Seed each directed side, then traverse faces without crossing any boundary.

    Open ends at the diamond are barriers too. A lower pocket inside a raised
    plateau gets the low value of its own edge. No sorting by containment.
    """
    frontier, value, barrier = collections.deque(), {}, set()
    for right, left, level in lines:
        barrier.add((right, left))
        barrier.add((left, right))
        for p, v in [(right, 0 if sea else level + 4), (left, 1 if sea else level)]:
            if p in cells and p not in value:
                frontier.append(p)
                value[p] = v
    while frontier:
        p = x, y = frontier.popleft()
        for dx, dy in DIRECTION:
            q = x + dx, y + dy
            if q in cells and q not in value and (p, q) not in barrier:
                frontier.append(q)
                value[q] = value[p]
    return value


def font(size, bold=False):
    for file in ['msyhbd.ttc' if bold else 'msyh.ttc', 'simhei.ttf', 'NotoSansCJK-Regular.ttc']:
        try:
            return ImageFont.truetype(file, size)
        except OSError:
            pass
    return ImageFont.load_default(size)


def draw(sample, width=None, height=None, title=None, portals=True, pixels=880):
    d = sample / 'stages' if (sample / 'stages').is_dir() else sample
    args = d.parent / 'args.json'
    a = json.loads(args.read_text(encoding='utf-8-sig')) if args.exists() else []
    opts = dict(zip(a, a[1:]))
    info = (tsv(d / 'symmetry.tsv') or [{}])[0]
    # Random-size cases can have different final bounds than the CLI
    # hints. Read the domain header only. All landforms come from guides.
    domain = next((d / f for f in ('height.state', 'road-plan-unfilled.state') if (d / f).exists()), None)
    if domain:
        with domain.open(encoding='ascii') as inp:
            opts['--width'], opts['--height'], *_ = inp.readline().split()
    if not ((width or opts.get('--width')) and (height or opts.get('--height'))):
        raise ValueError('Provide --width and --height for a draft without a domain snapshot')
    w, h = int(width or opts['--width']), int(height or opts['--height'])
    seed = opts.get('--user-seed', opts.get('--seed', info.get('seed', '')))
    relief = list(edges(d / ('original-relief.txt' if (d/'original-relief.txt').exists() else 'raw-guides.txt')))
    banks = list(edges(d / 'original-shores.txt'))
    cells = {(x, y) for y in range(1, w + h + 1)
             for x in range(abs(y - w) + 1, min(w + y - 1, w + 2*h - y) + 1)}
    wet = regions(cells, banks, True)
    level = regions(cells, relief, False)
    # x-y and x+y have the same scale here. Keep cell centres on the grid
    # of the drawing even if the long side does not divide the output width.
    scale = max(2, (max(1200, 2*pixels) + 2*w-1) // (2*w))
    margin, head, foot = 34, 126, 104
    ww, hh = 2*w*scale, 2*h*scale
    im = Image.new('RGB', (ww+2*margin, hh+head+foot), BG)
    pen = ImageDraw.Draw(im)

    def xy(p):
        x, y = p
        return margin + round((x-y+w)*scale), head + round((x+y-w-.5)*scale)

    def marker(p, colour, r=scale):
        x, y = xy(p)
        pen.polygon([(x-r,y), (x,y+r), (x+r,y), (x,y-r)], fill=colour)

    for p in sorted(cells):
        marker(p, SEA if wet.get(p, 0) else LEVEL[min(3, level.get(p, 0)//4)])
    for right, left, _ in relief:
        marker(right, CLIFF)
    homes = tsv(d / 'regional-seats.tsv')
    roles = tsv(d / 'regional-places.tsv')
    if not homes:
        homes = [dict(p, x=p['goal-x'], y=p['goal-y']) for p in tsv(d/'starting-areas.tsv')]
    junctions = tsv(d/'junction-frames.tsv')
    if portals:
        # The same route can cross a junction or a shared deck. Use its
        # ordered stations instead of drawing a line between its ends.
        highways = collections.defaultdict(list)
        for stage in ('confirmed', 'arterial', 'requested'):
            sections = {p['section'] for p in tsv(d / f'{stage}-path-sections.tsv') if p['kind'] == 'highway'}
            routes = {p['route'] for p in tsv(d / f'{stage}-routes.tsv') if p['section'] in sections}
            for station in tsv(d / f'{stage}-route-line.tsv'):
                if station['route'] in routes:
                    p = int(station['x2'])/2, int(station['y2'])/2
                    highways[station['route']].append(xy(p))
            if highways:
                break
        for line in highways.values():
            if len(line) > 1:
                pen.line(line, ROAD, width=4*scale, joint='curve')
                pen.line(line, '#b5bdaf', width=max(1,scale//2))
        for cell in junctions:
            marker((int(cell['x']),int(cell['y'])), FALLS, scale+1)
        # Label the confirmed high-to-low water seams, not the requested
        # stations. A land/water transition has no downstream direction.
        falls = collections.defaultdict(list)
        for s in tsv(d / 'junction-seams.tsv'):
            if min(int(s['left-owner']), int(s['right-owner'])) > 0 and int(s['right-level']) > int(s['left-level']):
                falls[s['junction']].append(s)
        for seam in falls.values():
            s = seam[len(seam)//2]
            x, y = int(s['x']), int(s['y'])
            dx, dy = DIRECTION[int(s['outward'])]
            def project(u, v):
                return xy((x+u*dx-v*dy, y+u*dy+v*dx))
            arrow = [project(u, v) for u, v in [(-5,-1), (1,-1), (1,-3), (6,0), (1,3), (1,1), (-5,1)]]
            pen.polygon(arrow, WHITE, BG, max(1, scale//2))
        fords = collections.defaultdict(list)
        for bank in tsv(d / 'confirmed-water-bridges.tsv'):
            a, b = [(int(bank[k+'-x']), int(bank[k+'-y'])) for k in ('entry', 'exit')]
            fords[bank['bridge']].append(xy(((a[0]+b[0])/2, (a[1]+b[1])/2)))
        for pair in fords.values():
            if len(pair) == 2:
                pen.line(pair, FORD, width=4*scale)
        for filename in ('elevated-before-links.tsv', 'confirmed-ground-bridges.tsv'):
            for r in tsv(d / filename):
                pair = [(int(r[k+'-x']), int(r[k+'-y'])) for k in ('first', 'last')]
                pen.line(list(map(xy, pair)), BRIDGE, width=max(8, scale*4))
        ramps = d / 'confirmed-ramps.txt'
        if ramps.exists():
            for line in ramps.read_text().splitlines()[1:]:
                _, _, _, _, lanes, x, y, u, v = map(int, line.split())
                pen.line([xy((x, y)), xy((u, v))], RAMP, width=scale*max(3, lanes+2))
    for p in homes:
        x, y = xy((int(p['x']), int(p['y'])))
        r = max(26, ww//58)
        pen.ellipse((x-r,y-r,x+r,y+r), BG, WHITE, 4)
        pen.text((x,y-1), str(int(p['player'])+1), WHITE, font(r+3, True), anchor='mm')
    key = roles[0]['arrangement'] if roles else ''
    name = title or LABEL.get(key, key or '原规划')
    pen.text((margin,54), name, WHITE, font(min(44, ww//28), True), anchor='lm')
    pen.text((ww+margin,56), f'程序规划图    {w} × {h}    种子 {seed}', SOFT, font(min(30, ww//49)), anchor='rm')
    legend = [(SEA,'水域'), (LEVEL[0],'平地'), (LEVEL[1],'+4'), (LEVEL[2],'+8')]
    if any(z >= 12 for z in level.values()):
        legend.append((LEVEL[3],'+12'))
    legend.append((CLIFF,'崖线'))
    if portals:
        if highways:
            legend.append((ROAD, '公路'))
        legend += [(RAMP,'坡口'), (BRIDGE,'桥位')]
        if fords:
            legend.append((FORD, '浅水桥'))
        if junctions:
            legend += [(FALLS, '接口与流向' if falls else '岸崖接口')]
    for i, (c, text) in enumerate(legend):
        x = margin + i * ww // len(legend)
        y = hh + head + 50
        pen.rectangle((x, y-15, x+31, y+16), c)
        size = min(29, (ww // len(legend) - 48) // len(text))
        pen.text((x+44, y), text, WHITE, font(size), anchor='lm')
    return im.resize((pixels, round(im.height*pixels/im.width)), Image.Resampling.LANCZOS)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sample', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--width', type=int)
    parser.add_argument('--height', type=int)
    parser.add_argument('--title')
    parser.add_argument('--no-portals', dest='portals', action='store_false')
    parser.add_argument('--pixels', type=int, default=880)
    args = vars(parser.parse_args())
    output = args.pop('output')
    output.parent.mkdir(parents=True, exist_ok=True)
    draw(**args).save(output)
