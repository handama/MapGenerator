"""Copy native road TMP metadata from the local game's MIX files for QA."""
from pathlib import Path
import argparse
import base64
import hashlib
import json
import struct
import zlib

from Crypto.Cipher import Blowfish

ROOT=Path(__file__).resolve().parents[2]
MODULUS=int.from_bytes(base64.b64decode("AihRvNoIbTn85FZRYNZRcT+i6KpU+maCsEqr3Q5q+LDB5tH7Tz2qQ38V")[2:],"big")


def mix(data):
    flags=struct.unpack_from("<I",data)[0]
    if flags&0xffff:
        pos,header=0,data
    elif flags&0x20000:
        predata=data[4:84]
        key=b"".join(pow(int.from_bytes(predata[k:k+40],"little"),65537,MODULUS).to_bytes(40,"little")[:39] for k in (0,40))[:56]
        fish=Blowfish.new(key,Blowfish.MODE_ECB)
        count=struct.unpack_from("<H",fish.decrypt(data[84:92]))[0]
        size=((6+count*12+7)//8)*8
        header=fish.decrypt(data[84:84+size]);pos,start=0,84+size
    else:
        pos,header=4,data
    count=struct.unpack_from("<H",header,pos)[0]
    if not flags&0x20000:start=pos+6+count*12
    entries={i:(start+offset,size) for i,offset,size in struct.iter_unpack("<III",header[pos+6:pos+6+12*count])}

    def get(name):
        raw=name.upper().encode("ascii");tail=len(raw)%4
        if tail:raw+=bytes([tail])+raw[len(raw)-tail:len(raw)-tail+1]*(3-tail)
        entry=entries.get(zlib.crc32(raw))
        return data[entry[0]:entry[0]+entry[1]] if entry else None
    return get


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("game",type=Path,help="Local game directory containing ra2.mix and ra2md.mix")
    parser.add_argument("--highways",action="store_true",help="Also install paved roads and bridge artwork for the headless preview")
    args=parser.parse_args()
    containers=[]
    for parent in ("ra2.mix","ra2md.mix"):
        get=mix((args.game/parent).read_bytes())
        for name in ("isotemp.mix","isotemmd.mix"):
            content=get(name)
            if content:containers.append(mix(content))
        if args.highways:
            for name in ("temperat.mix", "temperatmd.mix", "cache.mix"):
                content=get(name)
                if content:containers.append(mix(content))
    destination=ROOT/"Release/MapGenerator-master/Tile资源/温和"
    destination.mkdir(parents=True,exist_ok=True)
    manifest={}
    families=[("droads",66),("droadc",24),("droadj",11),("drslpe",8)]
    if args.highways:
        families.extend((('proad',21),('p_end',4),('prslpe',4),('ovrps',16),('lobrdg',28),('lobrdb',28)))
    names=[f"{prefix}{slot:02d}.tem" for prefix,count in families for slot in range(1,count+1)]
    if args.highways:
        names.extend(('bridge.tem', 'bridgb.tem', 'isotem.pal'))
    for name in names:
        data=next((get(name) for get in reversed(containers) if get(name)),None)
        if data is None:raise FileNotFoundError(f"Native art unavailable: {name}")
        target=destination/name
        if not target.exists() or target.read_bytes()!=data:target.write_bytes(data)
        manifest[name]=hashlib.sha256(data).hexdigest()
    output=ROOT/"MapGenerator/Release/TrailsContourOreQA"
    output.mkdir(exist_ok=True)
    (output/"road-tmp-fixtures.json").write_text(json.dumps(manifest,indent=2)+"\n")
    print(f"Prepared {len(manifest)} native temperate road TMPs; game archives were read only.")


if __name__=="__main__":main()
