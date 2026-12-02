"""Write the human-readable corpus tables, native TMP atlas and local examples."""
import argparse
import configparser
import gzip
import html
import json
import struct
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont
from PreviewHarness import preview_render as art
from CorpusShoreRhythm import ACTIONS, DIR, normalize, path_key

ROOT = Path(__file__).resolve().parents[2]
CAT = dict(straight="直行", waterward="向水侧错位", landward="向陆侧错位",
           turn_water="转向水侧", turn_land="转向陆侧")
GROUP = dict(weighted="手工 · 作者加权", unweighted="手工 · 等权", priority="三位作者合计",
             other="其余与作者未知", generated="生成图对照", temperate="温和 · 加权", snow="雪地 · 加权")
INK, MUTE, BG, LINE = "#153932", "#506963", "#f9f8f3", "#cddbd2"


def font(size, bold=False):
    return ImageFont.truetype(str(Path("C:/Windows/Fonts") / ("msyhbd.ttc" if bold else "msyh.ttc")), size)


def tile_catalog():
    config = configparser.ConfigParser(interpolation=None, strict=False)
    config.read(ROOT / "Supplementary/ConnectedTileDrawer.ini", encoding="utf-8-sig")
    frame = art.PlainTheater("temperate")
    base = art.section_base(frame.cfg, frame.cfg.getint("General", "ShorePieces"))
    catalog = {}
    for section in config.sections():
        if not section.startswith("Shore."):
            continue
        points, ports = [], []
        for i in (0, 1):
            prefix = f"ConnectionPoint{i}"
            x, y = map(int, config[section][prefix].split(","))
            d = config.getint(section, prefix+".Direction") // 2
            side = 2 if config[section].get(prefix+".Side", "Front").lower() == "back" else 1
            ports.append([d, side, 0, "shore"])
            points.append((x + DIR[d][0]/2, y + DIR[d][1]/2))
        for raw in config[section]["TileIndices"].split(","):
            slot = int(raw)+1
            p, = normalize([dict(slot=slot, tile=base+slot-1, x=0, y=0, first=0, last=1,
                                 enter=ports[0], exit=ports[1])], points)
            catalog[slot] = p
    return frame, catalog


def tile_image(frame, tile):
    data = frame.paths[tile].read_bytes()
    w, h = struct.unpack_from("<ii", data)
    cells = {}
    for i in range(w*h):
        pos, = struct.unpack_from("<I", data, 16+i*4)
        if pos:
            cells[i%w,i//w] = dict(tile=tile, sub=i, level=data[pos+40], ramp=0, overlay=-1)
    return art.render_art(frame, cells, "", 1000, 1000, set())[0]


def atlas(path, catalog, frame):
    shifts = [p for _,p in sorted(catalog.items()) if p.category in ("waterward","landward")]
    cols, w, h = 4, 255, 178
    image = Image.new("RGB", (40+cols*w, 140+3*h), BG)
    draw = ImageDraw.Draw(image)
    draw.text((23, 13), "同向错位的原生水岸块", font=font(31,True), fill=INK)
    draw.text((24, 60), "温和剧场原始 TMP 图像。编号从 01 起。位移沿地图网格测量，统一沿右手为水的一侧行进。", font=font(16), fill=MUTE)
    for i, p in enumerate(shifts):
        x, y = 22+w*(i%cols), 102+h*(i//cols)
        if i >= 8:
            y += 39
        if i == 8:
            draw.text((23,y-53),"长错位块 · 单独统计，沿用当前生成频率",font=font(18,True),fill=INK)
        draw.line((x,y-10,x+w-13,y-10), fill=LINE)
        draw.text((x,y), f"SHORE{p.slot:02}", font=font(17,True), fill=INK)
        img = tile_image(frame,p.tile)
        img.thumbnail((w-30,100), Image.Resampling.LANCZOS)
        image.paste(img, (int(x+(w-16-img.width)/2), int(y+31+(100-img.height)/2)))
        draw.text((x,y+139), f"前进 {p.advance:g} 格　{CAT[p.category][:3]} {abs(p.lateral):g} 格",
                  font=font(15), fill=INK)
    image.save(path)


def local_examples(path, details):
    # Use different source maps when possible; the listed anchors are the same
    # native pieces measured by the statistical pass.
    themes = [("waterward","一块岸块向水侧错位"),("landward","一块岸块向陆侧错位"),
              ("two_corner_offset","两个反向直角形成台阶"),("square_head","两个同向直角形成方头")]
    choices, seen = [], set()
    paths = path.parent / 'paths'
    index = json.loads((paths / 'index.json').read_text(encoding='utf-8'))
    states = {path_key(r['path']): (paths / r['file']).with_suffix('.state.gz') for r in index}
    sources = sorted((r for r in details if r['weight']==3 and not r['generated']),
                     key=lambda r:(r['theater']!="temperate", -r['rates']['pieces'],r['path']))
    for kind, title in themes:
        candidates = [r for r in sources if kind in r["examples"]]
        candidates.sort(key=lambda r: r['path'] in seen)
        for row in candidates:
            point = row["examples"][kind]
            try:
                raw = gzip.decompress(states[path_key(row["path"])].read_bytes()).decode("ascii")
                frame = art.PlainTheater(row["theater"])
                if row["theater"] == "snow" and not (frame.folder / "isosno.pal").is_file():
                    # Do not silently display snow references with the temperate palette.
                    continue
                x, y = point['x'], point['y']
                w,h,*_ = map(int,raw.splitlines()[0].split())
                cells = {(cx,cy):dict(tile=0,sub=0,level=0,ramp=0,overlay=-1)
                         for cx in range(x-7,x+8) for cy in range(y-7,y+8)
                         if w < cx+cy <= w+2*h and abs(cx-cy)<w}
                for line in raw.splitlines()[1:]:
                    if line.startswith("#") or not line.strip():
                        continue
                    cx,cy,t,s,z,*_ = map(int,line.split())
                    if abs(cx-x)<=7 and abs(cy-y)<=7:
                        cells[cx,cy]=dict(tile=t,sub=s,level=z,ramp=0,overlay=-1)
                if (x,y) not in cells:
                    continue
                # Use the native render's painter order and frame offsets. Crop
                # to a Cartesian screen window centered on the measured artwork.
                layers = []
                for (cx,cy), c in sorted(cells.items(),key=art.sort_key):
                    px,py = art.iso_origin(cx-x,cy-y,c["level"]-cells[x,y]["level"])
                    for sprite,mask,ox,oy in frame.pieces(c["tile"],c["sub"]):
                        layers.append((sprite,mask,px+ox,py+oy))
                crop = Image.new("RGB",(402,186),(28,34,38))
                for sprite,mask,px,py in layers:
                    crop.paste(sprite,(px+171,py+78),mask)
                marks=ImageDraw.Draw(crop)
                for endpoint in (point["start"],point["end"]):
                    mx,my=art.iso_origin(endpoint[0]-x,endpoint[1]-y,0)
                    mx,my=mx+201,my+93
                    marks.ellipse((mx-4,my-4,mx+4,my+4),outline="#19382e",width=3)
                    marks.ellipse((mx-3,my-3,mx+3,my+3),outline="white",width=2)
            except (ValueError,KeyError,OSError,configparser.Error):
                continue
            choices.append((title,row,point,crop))
            seen.add(row['path'])
            break
    if not choices:
        return []
    width,height=432,264
    out=Image.new("RGB",(width*2,75+height*((len(choices)+1)//2)),BG)
    draw=ImageDraw.Draw(out)
    draw.text((18,13),"手工地图上的实际岸段",font=font(28,True),fill=INK)
    draw.text((359,25),"两个白圈标出所统计岸段的原生端口",font=font(15),fill=MUTE)
    for i,(title,row,p,crop) in enumerate(choices):
        x,y=16+width*(i%2),68+height*(i//2)
        draw.text((x,y),title,font=font(17,True),fill=INK)
        out.paste(crop,(x,y+33))
        draw.text((x,y+227),f"{Path(row['path']).stem}  ·  ({p['x']}, {p['y']})  ·  {row['author']}",
                  fill=MUTE,font=font(13))
    out.save(path)
    return [dict(title=t,path=r['path'],author=r['author'],**p) for t,r,p,_ in choices]


def table(header, rows):
    def cells(data, tag):
        return "".join(f"<{tag}>{html.escape(str(cell))}</{tag}>" for cell in data)
    return ("<div class='scroll'><table><thead><tr>" + cells(header,"th") +
            "</tr></thead><tbody>" + "".join("<tr>"+cells(row,"td")+"</tr>" for row in rows) +
            "</tbody></table></div>")


def pct(value, denom):
    return f"{100*value/denom:.1f}%" if denom else "—"


def landform_tables(path):
    """Embed the companion report's headings, paragraphs and GFM tables."""
    if not path.exists():
        return ""
    blocks, rows = [], []
    def flush():
        if rows:
            blocks.append(table(rows[0],rows[2:]))
            rows.clear()
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.startswith("|"):
            rows.append([field.strip() for field in line.strip("|").split("|")])
            continue
        flush()
        if line.startswith("## "):
            blocks.append("<h3>"+html.escape(line[3:])+"</h3>")
        elif line and not line.startswith("# "):
            blocks.append("<p>"+html.escape(line)+"</p>")
    flush()
    return '<h2 id="landforms">岸崖组成、河道与宏观轮廓</h2>'+''.join(blocks)


def report(root, data, catalog, examples):
    groups = data["groups"]
    w = groups["weighted"]["counts"]
    hand=groups["weighted"]["rates"]
    controls=groups.get("generated",{}).get("rates")
    lead='<p>沿真实岸块端口追踪，统一按水在右侧行进。所有距离都是地图网格中的距离。</p>'
    if controls and controls["pieces"] and hand["pieces"]:
        lead += (f"<p>每百格普通岸，手工作者加权样本有 <b>{hand['offsets_per100']:.2f}</b> 处短错位、"
                 f"<b>{hand['corners_per100']:.2f}</b> 处直角；本次 {groups['generated']['maps']} 张生成对照分别为 "
                 f"<b>{controls['offsets_per100']:.2f}</b> 和 <b>{controls['corners_per100']:.2f}</b>。"
                 "长错位块 SHORE41、SHORE42 单列并维持现有投放频率。</p>")
    if (root / "generator-comparison/index.html").is_file():
        lead = ('<p><strong><a href="generator-comparison/index.html">查看独立随机批次与手工地图的完整对照</a></strong>'
                '　本页保留原始手工统计和四张固定种子回放。</p>') + lead
    body = ['<h1>手工地图的水岸与悬崖</h1>',lead,
            '<nav><a href="#groups">语料与作者</a><a href="#choice">直行后的选择</a><a href="#rhythm">错位与直角</a><a href="#long">41 / 42</a><a href="#slots">图块图鉴</a><a href="#cliffs">崖块明细</a><a href="#landforms">河道与宏观轮廓</a><a href="#maps">逐图明细</a></nav>',
            '<h2 id="groups">语料与作者</h2><p>作者加权总量把三位重点作者的地图各计三次，其余各计一次。每位作者单列时使用原始计数。地图权重先用于事件数和长度，得到总比例；逐图中位数另外计算。常规指标涵盖 SHORE01–40；走到 41、42 或其他材质时结束该段观察。下列“格”为两个接口间的欧氏格长。</p>']
    rows=[]
    order = ["weighted","unweighted","priority","other","gooeY_106","handama","Yugram","temperate","snow","generated"]
    by_name={k.casefold():k for k in groups}
    displayed=[by_name[k.casefold()] for k in order if k.casefold() in by_name]
    for k in displayed:
        g=groups[k];r=g['rates']
        rows.append([GROUP.get(k,k),g['maps_with_shore'],g['maps'],f"{r['pieces']:,}",f"{r['length']:,.0f}",
                     r['offset_percent'],r['corner_percent'],r['offsets_per100'],r['corners_per100'],
                     (g['per_map_quartiles']['offset_percent'] or ['—']*4)[1]])
    body.append(table(["样本","有普通岸的图","地图数","普通岸块数","岸长/格","错位块 %","90°块 %","错位/百格","90°/百格","逐图错位比例中位数 %"],rows))
    rows=[]
    for k in displayed:
        s=groups[k]['counts']['native_coverage'];total=sum(s.values())
        rows.append([GROUP.get(k,k),s.get('valid',0),s.get('incomplete',0),s.get('rejected',0),
                     pct(s.get('valid',0),total)])
    body.append('<h3>能被原生素材确认的范围</h3><p>此处按已识别图块锚点计数，每个锚点只计一次。缺子格或裁边的图块单列，完整但违反物理接缝的图块剔除。后续走势表按能够追踪的合法局部计算。</p>')
    body.append(table(["样本","完整且通过局部检查","缺子格或裁边","完整但局部违规","通过比例"],rows))
    body.append('<h2 id="choice">直行到第几格之后，用什么改变走势</h2><p>只在两块的真实接头处记录决定；两格宽的岸块内部没有选择机会。直段的起点和下一块必须都已观察到。两个反向角之间只允许直块，净空不超过 3 格，单列为组合错位。缺失后续证据的角单列。手工超六格的合法拼接保留在观察数据中，生成器仍遵守六格硬上限。</p>')
    rows=[]
    for k in displayed:
        g=groups[k]
        for i in range(1,7):
            s=g['counts'].get(f'decide_{i}',{}); n=sum(s.values())
            rows.append([GROUP.get(k,k),i,n]+[pct(s.get(ev,0),n) for ev in ACTIONS])
    body.append(table(["样本","已直行/格","可观察接头","继续直行","单块错位","组合错位","其余真转角","后续缺失的角"],rows))
    body.append('<h2 id="rhythm">错位和直角的节奏</h2><p>相邻错位的间隔取两块入口之间的沿岸距离，可以跨过真转角。“同侧/回摆”只比较中间全为直行块的两次错位。角间距取两角之间直行块的净长度。短角对允许与相邻角对共享一个角。</p>')
    rows=[]
    for k in displayed:
        g=groups[k];c=g['counts'];interval=g['rates']['offset_gap_quartiles'] or ['—']*4
        pairs=c.get('offset_pairs',{});sp=c.get('short_corner_pairs',{})
        rows.append([GROUP.get(k,k),interval[0],interval[1],interval[2],pct(pairs.get('return',0),sum(pairs.values())),
                     sp.get('opposed',0),sp.get('same',0),c.get('isolated_corners',{}).get('count',0),
                     c.get('three_corner_clusters',{}).get('count',0),c.get('long_arm_corner',{}).get('count',0)])
    body.append(table(["样本","错位间隔 P25","P50","P75","同航向错位回摆率","短反向角对","短同向角对","孤立角","短三连角中心","两臂各≥8格的角"],rows))
    body.append('<h2 id="long">SHORE41 和 SHORE42 的独立频率</h2><p>两个长错位槽位各自计数，以全部 01–42 岸块为分母。常规八种短错位块的调节目标排除这两项。完整地貌轮廓仍使用地图中实际存在的长块。</p>')
    rows=[]
    for k in displayed:
        c=groups[k]['counts'];total=sum(c['slots'].values())
        for s in ('41','42'):
            rows.append([GROUP.get(k,k),s,c['slots'].get(s,0),f"{total:,}",pct(c['slots'].get(s,0),total),
                         c['slot_maps'].get(s,0)])
    body.append(table(["样本","槽位","次数","全部普通岸块数","出现率","有该槽的地图数（随组加权）"],rows))
    body.append('<h2 id="slots">原生岸块图鉴</h2><img src="shore-atlas.png" alt="保持航向、横向错位的全部原生岸块"><p>单块前进量与横移量均按入口航向投影。图鉴中转角的侧移只表示端点投影；计数中的“错位块”要求出口保持原航向。</p>')
    rows=[]
    for slot,p in sorted(catalog.items()):
        s=str(slot); u=groups['unweighted']['counts']
        rows.append([f"SHORE{slot:02}",CAT[p.category],f"{p.advance:g}",f"{p.lateral:+g}",u['slots'].get(s,0),
                     u['slot_maps'].get(s,0),w['slots'].get(s,0),pct(w['slots'].get(s,0),sum(w['slots'].values())),
                     pct(w['slot_lengths'].get(s,0),sum(w['slot_lengths'].values()))])
    body.append(table(["图块","几何类型","前进","横移（水侧为正）","原始次数","出现于几张图","加权次数","加权块数占比","加权岸长占比"],rows))
    if examples:
        body.append('<img src="shore-examples.jpg" alt="来自手工原图的局部与坐标">')
    body.append('<h2 id="cliffs">崖线上的原生图块</h2><p>按独立崖线上的实际经过次数和所占长度统计。带踏面的坡口以整段中线和代表侧翼登记。涉水崖在此表沿崖侧计量，另在地貌报告中沿湿侧量岸长，两份长度分别使用。</p>')
    rows=[]
    labels={'cliff':'陆崖','water_cliff':'涉水崖与过渡','ramp':'坡口','waterfall':'瀑布端','water_bridge':'临水桥'}
    raw=groups['unweighted']['counts'];gen=groups.get('generated',{}).get('counts',{})
    lengths=w.get('paths_cliff_lengths',{}); lensum=sum(lengths.values())
    occurrences=w.get('paths_cliff_slots',{})
    for label in sorted(set(occurrences)|set(gen.get('paths_cliff_slots',{})),
                        key=lambda text:(text.split('/')[0],int(text.split('/')[1]))):
        role,slot=label.split('/')
        rows.append([labels.get(role,role),slot,raw.get('paths_cliff_slots',{}).get(label,0),
                     raw.get('paths_cliff_maps',{}).get(label,0),occurrences.get(label,0),
                     pct(occurrences.get(label,0),sum(occurrences.values())),pct(lengths.get(label,0),lensum),
                     gen.get('paths_cliff_slots',{}).get(label,0)])
    body.append(table(["崖线角色","槽位","原始次数","原始地图数","加权次数","加权次数占比","加权长度占比","生成图次数"],rows))
    body.append(landform_tables(root/"landforms.md"))
    body.append('<h2 id="maps">逐图明细</h2><p>生成图按单张列出；同一种子在不同波动下的回放属于参数对照。作者为空的地图保留 1 倍。合法链上没有普通岸块的地图也列在这里。</p>')
    rows=[]
    for m in sorted(data['maps'],key=lambda r:(not r['generated'],r['weight']!=3,r['author'].lower(),r['path'].lower())):
        r=m['rates']
        rows.append([Path(m['path']).name,m['theater'],m['author'] or ('生成图' if m['generated'] else '未知'),
                     m['weight'],r['pieces'],r['offset_percent'] if r['pieces'] else '—',r['corner_percent'] if r['pieces'] else '—'])
    body.append(table(["地图","剧场","作者","权重","岸块数","同向错位 %","90° %"],rows))
    body.append('<p><a href="landforms.md">悬崖、河谷与宏观轮廓统计</a>　<a href="manifest.json">作者与指纹清单</a>　<a href="shore-rhythm.json">逐图完整岸线数据</a></p>')
    styles = """body{max-width:1170px;margin:auto;padding:34px 24px 80px;color:#19372e;background:#faf9f4;font:16px/1.65 "Microsoft YaHei",sans-serif}h1{font-size:32px}h2{margin:40px 0 8px;border-bottom:1px solid #9eb9ad}nav{display:flex;gap:18px;flex-wrap:wrap}a{color:#00604b}table{border-collapse:collapse;font-size:14px;width:100%;font-variant-numeric:tabular-nums}th,td{border-bottom:1px solid #d6ded9;text-align:right;padding:5px 8px}th:first-child,td:first-child{text-align:left}th{background:#dfebe2}tbody tr:hover{background:#eaf1ea}.scroll{overflow:auto;max-height:580px}thead{position:sticky;top:0}img{max-width:100%;height:auto}"""
    (root/'index.html').write_text('<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>手工地图的水岸与悬崖</title><style>'+styles+'</style><main>'+''.join(body)+'</main></html>',encoding="utf-8")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root",type=Path)
    parser.add_argument("--atlas-only",action="store_true")
    args=parser.parse_args()
    frame,catalog=tile_catalog()
    args.root.mkdir(parents=True,exist_ok=True)
    atlas(args.root/"shore-atlas.png",catalog,frame)
    if not args.atlas_only:
        data=json.loads((args.root/"shore-rhythm.json").read_text(encoding="utf-8"))
        examples=local_examples(args.root/"shore-examples.jpg",data['maps'])
        report(args.root,data,catalog,examples)


if __name__=="__main__":
    main()
