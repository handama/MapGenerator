"""Render three complete framework maps and road/junction detail panels."""
from pathlib import Path
import argparse
import configparser
import hashlib
import importlib.util
import json

from PIL import Image, ImageDraw, ImageFont

ROOT=Path(__file__).resolve().parents[2]
QA=ROOT/'MapGenerator/Release/RoadNetworkQA'


def main():
    global QA
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory',type=Path,default=QA)
    parser.add_argument('--seeds',nargs=3,help='Three complete-map seeds to show')
    args=parser.parse_args();QA=args.directory.resolve()
    spec=importlib.util.spec_from_file_location('road_framework',ROOT/'MapGenerator/Tests/RenderFramework.py')
    frame=importlib.util.module_from_spec(spec);spec.loader.exec_module(frame)
    output=QA/'Review';output.mkdir(exist_ok=True)
    sources=[]
    font=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',28)
    ini=next((ROOT/'MapGenerator').glob('*/temperatmd.ini'))
    cfg=configparser.ConfigParser(strict=False,interpolation=None,inline_comment_prefixes=(';',));cfg.read(ini,encoding='latin1')
    starts={};running=0
    for i in range(1000):starts[i]=running;running+=cfg.getint(f'TileSet{i:04d}','TilesInSet',fallback=0)
    junction=starts[cfg.getint('General','DirtRoadJunction')]
    grades=starts[cfg.getint('General','DirtRoadSlopes')]
    curves=starts[cfg.getint('General','DirtRoadCurve')]
    straight=starts[cfg.getint('General','DirtRoadStraight')]

    def read(path):
        sources.append({'path':str(path.relative_to(ROOT)),'sha256':hashlib.sha256(path.read_bytes()).hexdigest()})
        return {tuple(r[:2]):r[2:] for r in (list(map(int,l.split())) for l in path.read_text().splitlines())}

    def whole(path,cells):
        # Draw each layer at its real elevation, then reduce the finished map.
        layers=[]
        for (x,y),(tile,sub,z,slope) in sorted(cells.items(),key=lambda e:(sum(e[0]),e[0][0])):
            for pic,mask,dx,dy in frame.pieces(tile,sub,z,slope):layers.append((pic,mask,(x-y)*30+dx,(x+y)*15-z*15+dy))
        left=min(v[2] for v in layers);top=min(v[3] for v in layers)
        right=max(v[2]+v[0].width for v in layers);bottom=max(v[3]+v[0].height for v in layers)
        pic=Image.new('RGB',(right-left,bottom-top),'#1c2226')
        for tile,mask,x,y in layers:pic.paste(tile,(x-left,y-top),mask)
        draw=ImageDraw.Draw(pic)
        corners=((0,0,0,0),(0,1,1,0),(0,0,1,1),(1,0,0,1),(1,1,0,0))
        def cell_polygon(x,y):
            _,_,z,slope=cells[x,y];px,py=(x-y)*30-left,(x+y)*15-z*15-top
            shape=corners[slope] if slope<5 else corners[0]
            return [(px+30,py-shape[0]*15),(px+60,py+15-shape[1]*15),
                    (px+30,py+30-shape[2]*15),(px,py+15-shape[3]*15)]
        for (x,y),(tile,sub,z,slope) in cells.items():
            if curves<=tile<curves+24 or straight<=tile<straight+66 or junction<=tile<junction+11 or grades<=tile<grades+8:
                points=cell_polygon(x,y);draw.line(points+[points[0]],fill='#693314',width=5)
        objects=path.with_name(path.stem+'-objects.json');sources.append({'path':str(objects.relative_to(ROOT)),'sha256':hashlib.sha256(objects.read_bytes()).hexdigest()})
        for x,y,overlay,data in json.loads(objects.read_text())['overlays']:
            if 74<=overlay<=98 and (x,y) in cells:
                points=cell_polygon(x,y);draw.line(points+[points[0]],fill='#5ed6ff',width=5)
        pic.thumbnail((2700,2100),Image.Resampling.LANCZOS)
        result=Image.new('RGB',(pic.width,pic.height+90),'#1c2226');result.paste(pic,(0,90))
        ImageDraw.Draw(result).text((20,10),f'Seed {path.stem} | 100 x 150 | water 60 / cliffs 100 / slopes 50 / connectivity 56',font=font,fill='white')
        ImageDraw.Draw(result).text((20,47),'Framework view | brown outlines: road cells | blue outlines: bridge cells',font=font,fill='#eed5b7')
        result.save(output/f'map-{path.stem}.png')

    panels=[];rendered=[]
    wanted=set(args.seeds or [p.stem for p in sorted((QA/'Maps').glob('*.txt'))[:3]])
    for index,path in enumerate(sorted((QA/'Maps').glob('*.txt'))):
        cells=read(path)
        if path.stem in wanted:whole(path,cells);rendered.append(path.stem)
        candidates=[p for p,v in cells.items() if junction<=v[0]<junction+11]
        if candidates:
            center=max(candidates,key=lambda p:sum(abs(p[0]-q[0])<=6 and abs(p[1]-q[1])<=6 for q in candidates))
            panels.append(frame.view(path,*center,15,f'{path.stem} | connected native junctions',[]))
        slopes=[p for p,v in cells.items() if grades<=v[0]<grades+8]
        if slopes:
            center=max(slopes,key=lambda p:sum(abs(p[0]-q[0])<=5 and abs(p[1]-q[1])<=5 for q in slopes))
            panels.append(frame.view(path,*center,13,f'{path.stem} | native road slopes',[]))
    if panels:
        sheet=Image.new('RGB',(1840,610*((len(panels)+1)//2)),'#1c2226')
        for i,pic in enumerate(panels):sheet.paste(pic,((i%2)*920,(i//2)*610))
        sheet.save(output/'junctions-and-slopes.png')
    relief=[]
    for density in (0,50,100):
        path=QA/f'road-network-s{density}.txt';cells=read(path)
        candidates=[p for p,v in cells.items() if junction<=v[0]<junction+11]
        if not candidates:candidates=[p for p,v in cells.items() if curves<=v[0]<curves+24 or straight<=v[0]<straight+66 or grades<=v[0]<grades+8]
        center=max(candidates,key=lambda p:sum(abs(p[0]-q[0])<=10 and abs(p[1]-q[1])<=10 for q in candidates))
        relief.append(frame.view(path,*center,22,f'Same planned network | slope density {density}',[]))
    sheet=Image.new('RGB',(920,610*3),'#1c2226')
    for i,pic in enumerate(relief):sheet.paste(pic,(0,610*i))
    sheet.save(output/'same-network-relief.png')
    frozen=[]
    for seed,cx,cy in ((869380406,120,127),(901317,201,153)):
        old=ROOT/f'MapGenerator/Tests/Fixtures/RoadNetworkPublished/{seed}.txt';new=QA/f'Replay/{seed}.txt'
        if not old.exists() or not new.exists():continue
        read(old);read(new)
        frozen.extend([frame.view(old,cx,cy,9,f'{seed} | same frozen layout | published',[]),frame.view(new,cx,cy,9,f'{seed} | physical corner constraints',[])])
    if frozen:
        sheet=Image.new('RGB',(1840,610*((len(frozen)+1)//2)),'#1c2226')
        for i,pic in enumerate(frozen):sheet.paste(pic,((i%2)*920,(i//2)*610))
        sheet.save(output/'frozen-slope-fixes.png')
    assert len(rendered)==3,'Three requested complete maps must exist'
    report={'sources':sources,'missing_assets':sorted(frame.missing),'whole_maps':len(rendered),'rendered_seeds':rendered,'detail_panels':len(panels)+len(relief)+len(frozen)}
    (output/'sources.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({'whole_maps':3,'detail_panels':report['detail_panels'],'missing_assets':report['missing_assets']}))
    return bool(frame.missing)


if __name__=='__main__':raise SystemExit(main())
