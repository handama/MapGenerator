"""Draw directed contour and clearance snapshots from CurveAvoidance."""
import argparse
import csv
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

COLORS = ['#51dfc3', '#ffce72', '#f687bd', '#c0a0ff']
CORNER = ((0, 0), (1, 0), (1, 1), (0, 1))
WHITE, MUTED = '#f4f8fa', '#a4b4c6'


def arcs(path, by_id=False):
    out = {}
    for row in path.read_text(encoding='ascii').splitlines():
        if row.startswith('contour'):
            station, level = map(int, row.split()[1:3])
            if by_id:
                level = station
            out.setdefault(level, [])
            continue
        x, y, d = map(int, row.split())
        out[level].append(tuple((x + CORNER[t][0], y + CORNER[t][1]) for t in (d, (d + 1) % 4)))
    return out


def font_path():
    return next(p for p in (Path('C:/Windows/Fonts/msyh.ttc'), Path('C:/Windows/Fonts/simhei.ttf'),
                            Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')) if p.exists())


def render(root):
    font = font_path()
    cases = [('single', '单层悬崖'), ('stack', '紧贴三层悬崖'),
             ('shore', '水岸'), ('island', '湖中岛岸线带动两层悬崖'),
             ('inside', '从顶层向外退让'), ('fixed', '固定原弧反例'),
             ('valley', '不规则占位切入三层'), ('offset', '两侧同时占位，崖线移至中间'),
             ('bidirectional', '同组三层崖线在两处反向移动'), ('partial', '固定冲突只影响一处占位'),
             ('summit', '湖岸带动三层悬崖'), ('spaced', '台地宽度足够，传递停止'),
             ('opposite', '两侧同时占位，崖线居中不动'), ('reverse', '反序输入三层悬崖'),
             ('secondary-lock', '次生位移遇锁，整组恢复')]
    cases = [(name,title) for name,title in cases if (root/(name+'-cells.tsv')).exists()]
    if not cases:
        raise ValueError('missing footprint snapshots')
    size = 1560, 98+426*((len(cases)+1)//2)
    scale = 2
    canvas = Image.new('RGB', tuple(n*scale for n in size), '#0c1623')
    g = ImageDraw.Draw(canvas)
    def label(x, y, text, size=17, color=WHITE):
        g.text((x*scale, y*scale), text, font=ImageFont.truetype(str(font), size*scale), fill=color)
    def rect(x, y, w, h, color):
        g.rectangle((x*scale, y*scale, (x+w)*scale-1, (y+h)*scale-1), fill=color)
    label(32, 18, '曲线让路   /   实测几何对照', 29)
    for k, (color, text) in enumerate([('#a6b6cb', '原弧'), ('#4281ec', '占位格'), (COLORS[0], '直接调整'),
                                       (COLORS[1], '传递一次'), (COLORS[2], '传递两次'),
                                       (COLORS[3], '传递三次'), ('#ff685d', '固定冲突')]):
        rect(635+130*k, 36, 17, 8, color)
        label(661+130*k, 26, text, 17, MUTED)
    for k, (name, title) in enumerate(cases):
        left, top = 32+760*(k % 2), 84+426*(k//2)
        with (root/(name+'-cells.tsv')).open(encoding='ascii') as f:
            cells = list(csv.DictReader(f, delimiter='\t'))
        changes = {(int(r.get('contour',-1)), int(r['x']), int(r['y'])): int(r['depth'])
                   for r in cells if r['status'] == 'moved'}
        moved = len({p[1:] for p in changes})
        blocked = sum(r['status']=='blocked' for r in cells)
        label(left, top, title, 21)
        info = f'{moved} 格变更' + (f'    {blocked} 格固定冲突' if blocked else '')
        label(left+385, top+3, info, 17, MUTED)
        before, after = (arcs(root/(name+'-'+phase+'.txt'), by_id=True) for phase in ['before', 'after'])
        wide = name in ('valley', 'bidirectional', 'partial', 'spaced')
        xmin, ymin, size_x, size_y, step = (57, 61, 39, 37, 9) if wide else (67, 68, 22, 21, 16)
        def visible(a):
            return xmin <= a[0] <= xmin+size_x and ymin <= a[1] <= ymin+size_y
        for col, lines in enumerate([before, after]):
            x0, y0 = left+365*col, top+42
            def xy(p):
                return ((x0+(p[0]-xmin)*step)*scale, (y0+(p[1]-ymin)*step)*scale)
            for x in range(xmin, xmin+size_x):
                for y in range(ymin, ymin+size_y):
                    x1, y1 = xy((x, y))
                    rect(x1//scale, y1//scale, step-1, step-1, '#17273b')
            for cell in sorted(cells, key=lambda c: ['moved', 'object', 'blocked'].index(c['status'])):
                status = cell['status']
                if not col and status != 'object':
                    continue
                color = {'object':'#3567b4', 'blocked':'#ff685d', 'moved':
                         ['#21554e', '#725533', '#653d59', '#574783'][int(cell['depth'])]}[status]
                a, b = int(cell['x']), int(cell['y'])
                if xmin <= a < xmin+size_x and ymin <= b < ymin+size_y:
                    x, y = xy((a, b))
                    rect(x//scale, y//scale, step-1, step-1, color)
            if col:
                for level, edges in before.items():
                    for i, (p, q) in enumerate(edges):
                        if i%2 and visible(p) and visible(q):
                            g.line([xy(p), xy(q)], '#a6b6cb', width=2*scale)
            for rim, edges in lines.items():
                for p, q in edges:
                    if visible(p) and visible(q):
                        x, y = min(p[0],q[0]), min(p[1],q[1])
                        adjacent = [(x,y), (x-int(p[0]==q[0]),y-int(p[1]==q[1]))]
                        tier = next((changes[(r,u,v)] for r in (rim,-1) for u,v in adjacent
                                     if (r,u,v) in changes), None)
                        color = COLORS[tier] if col and tier is not None else '#a6b6cb'
                        g.line([xy(p), xy(q)], color, width=3*scale)
            label(x0+6, y0+3, '调整后' if col else '原始', 15)
    canvas.resize(size, Image.Resampling.LANCZOS).save(root/'avoidance.png')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    render(parser.parse_args().directory)
