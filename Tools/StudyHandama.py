"""Build a read-only terrain atlas from the extracted Handama YRMs. No generator inputs."""
import argparse
import json
import os
import re
from pathlib import Path

import numpy as np

import StudySymmetricMaps as M


THEATERS = dict(TEMPERATE='temperat', NEWURBAN='urbann', SNOW='snow', URBAN='urban', DESERT='desert')


def catalog(path):
    sections = M.read_sections(path)
    rows = [(v['FileName'].lower(), slot + 1) for k, v in sorted(sections.items())
            if re.fullmatch(r'TileSet\d{4}', k)
            for slot in range(int(v['TilesInSet'].replace('o', '0')))]
    return tuple(map(np.asarray, zip(*rows)))


def inspect(src, catalogs, number, real, out):
    m = M.read_sections(src)
    theme = m['Map']['Theater'].upper()
    names, slots = catalogs[theme]
    w, h = M.numbers(m['Map']['Size'])[-2:]
    left, top, width, depth = M.numbers(m['Map']['LocalSize'])
    raw = np.frombuffer(M.decode_packs(m), dtype='<u2,<u2,<u4,u1,u1,u1')
    x, y, tile, sub, z = (raw[k].astype(int) for k in raw.dtype.names[:5])
    tile[tile == 65535] = 0
    f = names[tile]
    # Sparse maps omit some clear cells. Only paint their base layer.
    u, v = np.meshgrid(np.arange(1, 2*w), np.arange(1, 2*h+1))
    yes = (u + v) % 2 == 0
    xx, yy = ((u+v)//2)[yes], (w+(v-u)//2)[yes]
    assert len(xx) == (2*w-1)*h and len(set(zip(x,y))) == len(x)
    assert set(zip(x,y)).issubset(set(zip(xx,yy)))
    grid = np.zeros((512,512), int)
    grid[y,x] = z
    start = []
    for i in range(8):
        if str(i) in m['Waypoints']:
            b, a = divmod(int(m['Waypoints'][str(i)]), 1000)
            start.append((a, b, grid[b,a]))
    overlay, frame = (np.frombuffer(M.overlays(m,n),np.uint8).reshape(512,512)
                      for n in ['OverlayPack','OverlayDataPack'])
    tech, huts = M.read_structures(m)
    family = np.select([f=='ovrps', f=='ovrpsb'], [19,80], default=0)
    # Classify spans only. No land/path claims from a bridgehead.
    # The road strip on the native Ovrps pier spans three cells.
    pier = (family == 19) & (((slots[tile] == 7) & np.isin(sub, (2,4,6))) |
                              ((slots[tile] == 12) & np.isin(sub, (1,2,3))))
    runs, unmatched = M.bridges(x, y, family, slots[tile], sub, np.where(pier, 11, -1),
                               z, overlay, frame, huts)
    assert not any(r['status'] == 'unresolved' for r in runs), src
    bridges = [[r[k] for k in ('x1','y1','x2','y2','status','kind')] for r in runs]
    tubes = set()
    for line in m.get('Tubes',{}).values():
        a,b,_,c,d = M.numbers(line)[:5]
        if a < c:
            tubes.add((a,b,c,d))
    types = np.zeros_like(grid)
    def pref(*prefix):
        return np.isin(f, [name for name in np.unique(f) if name.startswith(prefix)])
    types[y,x] = np.select([f=='water', pref('clif','wclif','dclif','crevas'),
                            pref('ramp','rmpx','prslpe','drslpe'), f=='wbrdge',
                            pref('proad','ovrps','tunnel','tunnex','p_end'), pref('w-'),
                            pref('shore','pshor'), pref('droad')],
                           [1,2,3,4,5,6,7,8], default=0)
    # Rectangular overview in flattened map coordinates. Do not claim playable bounds.
    use = ((xx-yy+w >= 2*left) & (xx-yy+w < 2*(left+width)) &
           (xx+yy-w >= 2*top) & (xx+yy-w < 2*(top+depth)+2))
    xx, yy = xx[use], yy[use]
    ov = overlay[yy,xx]
    ore = np.select([(ov>=102)&(ov<=121), (ov>=27)&(ov<=38)], [1,2], default=0)
    lines = []
    for a,b,q,t,o in sorted(zip(xx,yy,grid[yy,xx],types[yy,xx],ore), key=lambda row:(row[1],row[0])):
        if lines and lines[-1][1:5] == [b,q,t,o] and lines[-1][0]+lines[-1][5] == a:
            lines[-1][5] += 1
        else:
            lines.append([a,b,q,t,o,1])
    facilities = [[k,*p] for k,points in tech.items() for p in points]
    jpg = Path(os.path.relpath(real/f'{number:02}.jpg',out)).as_posix()
    print(number,src.stem, [int(p[2]) for p in start], len(bridges), unmatched)
    return dict(title=src.stem, number=number, starts=start, tech=facilities, spans=bridges,
                tunnels=sorted(tubes), cells=lines, image=jpg, bounds=[w,left,top,width,depth])


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--src', type=Path, required=True)
    cli.add_argument('--ini', type=Path, required=True, help='TX theater INI directory')
    cli.add_argument('--out', type=Path, default=M.STUDY.parent/'handama')
    args = cli.parse_args()
    files = sorted(args.src.glob('*.yrm'))
    assert len(files) == 22
    catalogs = {k:catalog(args.ini/(v+'md.ini')) for k,v in THEATERS.items()}
    data = [inspect(p,catalogs,i,args.src.parent/'real',args.out) for i,p in enumerate(files,1)]
    args.out.mkdir(parents=True,exist_ok=True)
    html = Path(__file__).with_suffix('.html').read_text('utf8')
    payload = json.dumps(data,ensure_ascii=False,separators=(',',':'),default=int)
    (args.out/'index.html').write_text(html.replace('/*MAPS*/[]',payload),'utf8')
