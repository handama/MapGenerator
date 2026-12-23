"""Small offline comparison of the existing eight-player reference terrains."""
import argparse
import json
import os
from pathlib import Path

import numpy as np
from StudyGateChoices import read_scene
import StudySymmetricMaps as maps


def describe(row, src, lookup, out, renders):
    s = read_scene(src, int(row['players']), lookup)
    raw = maps.read_sections(src)
    _, _, x, y, _, _, z, family, _, _, _, wet, _ = maps.read_cells(raw, lookup)
    overlay = np.frombuffer(maps.overlays(raw, 'OverlayPack'), np.uint8).reshape(512, 512)[y, x]
    # Store a run per equal interval along a native row. Only reference
    # geometry is exported. None of this data is a generator input.
    markers = np.select([family == 76, np.isin(family,(30,49,50,51)), np.isin(family, (23,25,47)),
                         (overlay >= 27) & (overlay <= 38), (overlay >= 102) & (overlay <= 121),
                         np.isin(family,(10,15,56))], [1,6,2,3,4,5], default=0)
    height = np.where(wet == 1, -1-z, z)
    cells = np.column_stack((x, y, height, markers))[s.inside].tolist()
    lines = []
    for a,b,h,m in sorted(cells, key=lambda t: (t[1],t[0])):
        if lines and lines[-1][1:4] == [b,h,m] and lines[-1][0]+lines[-1][4] == a:
            lines[-1][4] += 1
        else:
            lines.append([a,b,h,m,1])
    bridges = [[r['x1'],r['y1'],r['x2'],r['y2'],r['status']] for r in s.runs]
    land = s.inside & (wet != 1)
    print(row['title'], 'starts', [(x[i].item(), y[i].item(), z[i].item()) for i in s.graph[0]],
          'elevations', np.unique(z[land]).tolist(), 'bridge status', [e[-1] for e in bridges])
    jpg = renders / (row['id']+'.jpg')
    return dict(title=row['title'], id=row['id'], lines=lines, starts=s.p.astype(int).tolist(),
                bridges=bridges, image=Path(os.path.relpath(jpg,out)).as_posix())


if __name__ == '__main__':
    parse=argparse.ArgumentParser(description=__doc__)
    parse.add_argument('--root',type=Path,required=True,help='parent of Maps')
    parse.add_argument('--tiles',type=Path,required=True)
    parse.add_argument('--out',type=Path,default=maps.STUDY.parent/'choices')
    parse.add_argument('--renders',type=Path,default=maps.ROOT/'Release/PortQA/region-play/atlas66/real')
    args=parse.parse_args()
    lookup=maps.catalog(maps.ROOT/'相关INI'/'temperatmd.ini',args.tiles)
    rows={r['id']:r for r in maps.read_table(maps.STUDY/'samples.tsv')}
    samples=[describe(rows[i],args.root/rows[i]['file'],lookup,args.out,args.renders)
             for i in ('64','58','61','59')]
    template=Path(__file__).with_suffix('.html').read_text(encoding='utf8')
    args.out.mkdir(parents=True,exist_ok=True)
    data=json.dumps(samples,ensure_ascii=False,separators=(',',':'),default=int)
    (args.out/'four.html').write_text(template.replace('/*DATA*/[]',data),encoding='utf8')
