from functools import lru_cache
from pathlib import Path
from tempfile import NamedTemporaryFile
import configparser,struct
from PIL import Image,ImageDraw,ImageFont
import zlib
root=Path(__file__).resolve().parents[2];out=root/'MapGenerator/Release/IslandQA';framework=out/'Framework'
framework.mkdir(parents=True,exist_ok=True)
iniDir=next(p for p in (root/'MapGenerator').iterdir() if p.is_dir() and (p/'temperatmd.ini').exists())
mix=(root/'Release/fa2extra.mix').read_bytes()
count=struct.unpack_from('<H',mix,4)[0];dataStart=10+12*count
extracted=set()
entries={struct.unpack_from('<III',mix,10+12*i)[0]:struct.unpack_from('<III',mix,10+12*i)[1:] for i in range(count)}
def extract(name):
 name=name.lower();p=framework/name
 if name in extracted:return p
 raw=name.upper().encode('ascii');n=len(raw)%4
 if n:raw+=bytes([n])+raw[len(raw)-n:len(raw)-n+1]*(3-n)
 entry=entries.get(zlib.crc32(raw))
 if entry:
  offset,size=entry
  payload=mix[dataStart+offset:dataStart+offset+size]
  if not p.exists() or p.read_bytes()!=payload:
   # Independent render processes share this cache. Publish complete assets.
   with NamedTemporaryFile(dir=framework, delete=False) as output:
    temporary=Path(output.name)
    output.write(payload)
   try:
    temporary.replace(p)
   except PermissionError:
    if not p.exists() or p.read_bytes()!=payload:raise
   finally:
    temporary.unlink(missing_ok=True)
 extracted.add(name)
 return p
extra=extract('fa2extra_temperatmd.ini')
cfg=configparser.ConfigParser(strict=False,interpolation=None,inline_comment_prefixes=(';',))
cfg.read(iniDir/'temperatmd.ini',encoding='latin1')
cfg.read(extra,encoding='latin1')
flatSets={cfg.getint('General',k,fallback=-1) for k in ['ClearTile','RoughTile','SandTile','GreenTile','PaveTile','MiscPaveTile','ClearToRoughLat','ClearToSandLat','ClearToGreenLat','ClearToPaveLat']}
mapped=[];palettes=[];flatMapped=[]
for i in range(1000):
 sec=f'TileSet{i:04d}';n=cfg.getint(sec,'TilesInSet',fallback=0);base=cfg.get(sec,'FileName',fallback='')
 # Match Hooks.INI: overlay fa2extra first, then append/copy the named
 # NewMarbleMadness section and resolve the resulting MarbleMadness target.
 target=cfg.get(sec,'NewMarbleMadness',fallback='').strip()
 if not target:target=f'TileSet{cfg.getint(sec,"MarbleMadness",fallback=i):04d}'
 base=cfg.get(target,'FileName',fallback='');pal=cfg.get(target,'CustomPalette',fallback='iso').lower()
 if not pal.endswith('.pal'):pal+='.pal'
 flat=not cfg.has_option(sec,'MarbleMadness') and not cfg.has_option(sec,'NewMarbleMadness') and (i in flatSets or cfg.getboolean(sec,'Morphable',fallback=False) or base.lower().endswith('lat'))
 for k in range(n):
  mapped.append(extract(f'{base.lower()}{k+1:02d}.tem'));palettes.append(extract(pal));flatMapped.append(flat)
heightName=cfg.get(f'TileSet{cfg.getint("General","HeightBase"):04d}', 'FileName')
cache={};missing=set()
def pieces(t,h,level=0,slope=0):
 t=0 if t==65535 else t
 path=mapped[t] if t<len(mapped) else Path("missing")
 if t<len(flatMapped) and flatMapped[t]:
  if slope:
   rampSection=f'TileSet{cfg.getint("General","MMRampBase"):04d}'
   path=extract(f'{cfg.get(rampSection,"FileName").lower()}{slope:02d}.tem');h=0
  else:path=extract(f'{heightName.lower()}{level+1:02d}.tem')
 if not path.exists():
  missing.add(path.name)
  raise FileNotFoundError(f'Missing framework TMP: {path.name} (tile={t}, subtile={h})')
 key=(str(path),h)
 if key in cache:return cache[key]
 palpath=extract('marble.pal') if (t<len(flatMapped) and flatMapped[t]) else palettes[t]
 if not palpath.exists():
  missing.add(palpath.name);raise FileNotFoundError(f'Missing framework palette: {palpath.name}')
 pal=[min(255,v*4) for v in palpath.read_bytes()]
 b=path.read_bytes();o=struct.unpack_from('<I',b,16+4*h)[0]
 if not o:return []
 hdr=struct.unpack_from('<9i',b,o);raw=b[o+52:o+952];im=Image.new('P',(60,30));im.putpalette(pal);mask=Image.new('L',(60,30));k=0
 for y in range(30):
  w=4*(y+1) if y<15 else 4*(29-y)
  for x in range(30-w//2,30+w//2):
   v=raw[k];im.putpixel((x,y),v);mask.putpixel((x,y),255 if v else 0);k+=1
 result=[(im.convert('RGB'),mask,0,0)]
 if b[o+36]&1:
  ew,eh=hdr[7:9]
  if 0<ew<2000 and 0<eh<2000:
   extra=Image.frombytes('P',(ew,eh),b[o+hdr[2]:o+hdr[2]+ew*eh]);extra.putpalette(pal);m=extra.point(lambda v:255 if v else 0,'L')
   result.append((extra.convert('RGB'),m,hdr[5]-hdr[0],hdr[6]-hdr[1]))
 cache[key]=result;return result


def bridge_asset(name):
    path = root / 'Release/MapGenerator-master/Tile资源/温和' / name
    return path if path.is_file() else root / 'MapGenerator/Release/TrailCliffWoodBridgeQA/Assets' / name


@lru_cache(maxsize=1)
def bridge_palette():
    return [min(255, value * 4) for value in bridge_asset('isotem.pal').read_bytes()]


@lru_cache(maxsize=1)
def wood_bridge_art():
    return bridge_asset('bridgb.tem').read_bytes(), bridge_palette()


@lru_cache(maxsize=128)
def bridge_overlay_frame(overlay, index):
    """Place the SHP against the tile rather than the center of its diamond."""
    elevated = overlay in (24, 25, 237, 238)
    if overlay in (237, 238):
        shp, palette = wood_bridge_art()
    else:
        if overlay in (24, 25):
            name = 'bridge.tem'
        elif 74 <= overlay <= 101:
            name = f'lobrdg{overlay-73:02d}.tem'
        elif 205 <= overlay <= 232:
            name = f'lobrdb{overlay-204:02d}.tem'
        else:
            raise ValueError(f'invalid bridge overlay {overlay}')
        shp, palette = bridge_asset(name).read_bytes(), bridge_palette()
    _, full_width, full_height, count = struct.unpack_from('<4H', shp)
    if not 0 <= index < count:
        raise ValueError(f'invalid bridge overlay {overlay} frame {index}')
    x, y, width, height, compression, _, _, offset = struct.unpack_from('<4HB3x3I', shp, 8 + index * 24)
    if not width or not height:
        return None
    assert compression == 3
    pixels = bytearray(width * height)
    for row in range(height):
        length = struct.unpack_from('<H', shp, offset)[0]
        pos, end, col = offset + 2, offset + length, 0
        while pos < end:
            value = shp[pos]
            pos += 1
            if value:
                assert col < width
                pixels[row * width + col] = value
                col += 1
            else:
                col += shp[pos]
                pos += 1
        # BRIDGB can end a row one transparent pixel past the visible frame.
        assert col <= width + 1
        offset = end
    pic = Image.frombytes('P', (width, height), bytes(pixels))
    pic.putpalette(palette)
    # CIsoViewExt::GetOverlayDrawOffset is relative to the diamond top once
    # the editor's terrain/SHP blit offsets cancel. Keep the cropped SHP frame's origin.
    shift = (-16 if 9 <= index <= 17 else -1) if elevated else 15
    return (pic.convert('RGB'), pic.point(lambda value: 255 if value else 0, 'L'),
            x + 30 - full_width // 2, y - full_height // 2 + shift)


def wood_bridge_frame(index):
    return bridge_overlay_frame(237 if index < 9 else 238, index)


font=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',18);small=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',15)
def view(path,cx,cy,r,label,marks):
 rows=[list(map(int,l.split())) for l in path.read_text().splitlines()];rows=[row for row in rows if abs(row[0]-cx)<=r and abs(row[1]-cy)<=r]
 allpieces=[]
 for x,y,t,h,level,slope in sorted(rows,key=lambda row:(row[0]+row[1],row[0])):
  for im,m,dx,dy in pieces(t,h,level,slope):allpieces.append((im,m,(x-y)*30+dx,(x+y)*15-level*15+dy))
 lx=min(v[2] for v in allpieces);ly=min(v[3] for v in allpieces);rx=max(v[2]+v[0].width for v in allpieces);by=max(v[3]+v[0].height for v in allpieces)
 im=Image.new('RGB',(rx-lx,by-ly),(28,34,38))
 for pic,m,x,y in allpieces:im.paste(pic,(x-lx,y-ly),m)
 cells={(row[0],row[1]):row for row in rows};draw=ImageDraw.Draw(im)
 for x,y in marks:
  row=cells[x,y];px=(x-y)*30-lx+30;py=(x+y)*15-row[4]*15-ly+15
  draw.ellipse((px-4,py-4,px+4,py+4),outline='#ff6666',width=2);draw.text((px+7,py-20),f'({x},{y}) L{row[4]}',font=small,fill='#ff6666',stroke_width=2,stroke_fill='#12181c')
 im.thumbnail((900,560));p=Image.new('RGB',(920,610),(28,34,38));p.paste(im,((920-im.width)//2,45+(560-im.height)//2));ImageDraw.Draw(p).text((15,12),label,font=font,fill='white');return p

if __name__=='__main__':
 import argparse
 parser=argparse.ArgumentParser(description='Render terrain dumps using the editor fa2extra INI overlay and framework TMPs.')
 parser.add_argument('dump',type=Path);parser.add_argument('output',type=Path)
 parser.add_argument('--center',type=int,nargs=2,required=True);parser.add_argument('--radius',type=int,default=10)
 parser.add_argument('--label',default='Framework')
 parser.add_argument('--mark',type=int,nargs=2,action='append',default=[]);args=parser.parse_args()
 result=view(args.dump,*args.center,args.radius,args.label,args.mark)
 args.output.parent.mkdir(parents=True,exist_ok=True);result.save(args.output)
 if missing:raise SystemExit('Missing framework images: '+', '.join(sorted(missing)))
