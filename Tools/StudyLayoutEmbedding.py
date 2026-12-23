"""Compare the placement of one shared platform, independently of the walk graph.
The four abstract diagrams are explanatory figures only. They emit no map data.
"""
import argparse
from functools import lru_cache
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.ndimage import label, binary_erosion, binary_dilation
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components

from StudySymmetricMaps import ROOT, STUDY, Scene, catalog, read_table, write_table
from StudyMapTopology import prepare

PAPER, INK = '#faf7ef', '#173241'
SEA, BASE, HIGH, PASS, OTHER = '#347996','#9bcc9c','#edc375','#ed563e','#d0d4c2'
PALETTE = [SEA, BASE, HIGH, PASS, OTHER, PAPER, INK]


@lru_cache(None)
def font(size):
    return ImageFont.truetype('msyh.ttc',size)


def text(d,x,y,value,size=21,color=INK,anchor='lm'):
    d.text((x,y),value,fill=color,font=font(size),anchor=anchor)


def marker(d,x,y,name):
    d.ellipse((x-17,y-17,x+17,y+17),INK,'white',2)
    text(d,x,y-1,name,19,'white','mm')


def legend(d,x,y,n=5):
    for i,name in enumerate(['水面','出生低地','公共高地','连接区','其余陆地及禁行格'][:n]):
        a = x+i*148
        d.rectangle((a,y-9,a+18,y+9),PALETTE[i])
        text(d,a+28,y,name,19)


def colorize(arr):
    colors = np.array([list(bytes.fromhex(c[1:])) for c in PALETTE],dtype=np.uint8)
    return Image.fromarray(colors[arr])


def excursion(scene,offset):
    # Least half-width of a strip about the infinite AB line connecting the starts.
    i,j,c,_ = scene.trials
    starts, graph = scene.graph
    need = np.maximum(abs(offset[i]),abs(offset[j]))
    levels = np.unique(need)
    def joins(limit):
        keep = need<=limit
        g = csr_matrix((c[keep],(i[keep],j[keep])),shape=graph.shape)
        a,b = connected_components(g,directed=False)[1][starts]
        return a==b
    lo,hi = -1,len(levels)-1
    while hi-lo>1:
        mid = (lo+hi)//2
        if joins(levels[mid]):
            hi = mid
        else:
            lo = mid
    assert joins(levels[hi]) and (lo<0 or not joins(levels[lo]))
    return levels[hi]


def inspect(s,k,title,img,cx):
    build,steps = prepare(s)
    _,g,homes,_ = build(100)
    assert len(g)==5 and len(g.edges)==4
    a,b = s.p
    u = b-a
    v = np.array([-u[1],u[0]])
    scale = u@u
    normal = (s.xy-a)@v/scale
    colors = np.full(len(normal),5)
    colors[s.inside] = 4
    colors[s.mask['water']] = 0
    ports = []
    for h in homes:
        colors[g.nodes[h]['cells']] = 1
        j, = g[h]
        cells = g.nodes[j]['cells']
        colors[cells] = 3
        ports.append(normal[cells].mean())
    p, = [n for n in g if g.nodes[n]['kind']=='plate' and n not in homes]
    q = g.nodes[p]['cells']
    colors[q] = 2
    reach = excursion(s,normal)
    # Inverse sampling keeps the exact tile masks, even after rotation.
    lookup = np.full((512,512),5,int)
    lookup[tuple(s.xy.T)] = colors
    yy,xx = np.mgrid[-327:327,-327:327]
    x,y = np.rint(a[:,None,None] + u[:,None,None]*(.5+xx/232) + v[:,None,None]*yy/232).astype(int)
    field = lookup[x%512,y%512]
    field[(x<0)|(x>=512)|(y<0)|(y>=512)] = 5
    cy = 487
    img.paste(colorize(field),(cx-327,cy-327))
    d = ImageDraw.Draw(img)
    text(d,cx,130,f'{k}    {title}',26,anchor='mm')
    for x in range(cx-222,cx+221,12):
        d.line((x,cy,x+6,cy),INK,2)
    for i,n in enumerate('AB'):
        marker(d,cx+(i*2-1)*116,cy,n)
    for h in homes:
        j, = g[h]
        delta = s.xy[g.nodes[j]['cells']].mean(axis=0)-(a+b)/2
        x,y = np.array([cx,cy])+232*np.array([delta@u,delta@v])/scale
        d.ellipse((x-6,y-6,x+6,y+6),PASS,'white',2)
    text(d,cx,842,'两处连接区中心距轴线    '+ '    /    '.join(f'{v:+.1%}' for v in ports),21,anchor='mm')
    text(d,cx,882,f'连通所需的最小半宽    {reach:.1%} D',23,anchor='mm')
    return dict(id=k,title=title,D=round(np.sqrt(scale),5),portA=round(ports[0],6),portB=round(ports[1],6),
                high_negative=int((normal[q]<0).sum()),high_positive=int((normal[q]>0).sum()),
                high_on_axis=int((normal[q]==0).sum()),minimum_halfwidth=round(reach,6),
                walk=int(steps[0,1]),grid_lower_bound=int(abs(u).sum()))


def schematic(k):
    # Four schematic sets in a fixed coordinate system, with two fixed sites.
    y,x = np.mgrid[:250,:420]
    def ellipse(cx,cy,rx,ry):
        return ((x-cx)/rx)**2 + ((y-cy)/ry)**2 <= 1
    left = ellipse(84,125,56,49)
    right = ellipse(336,125,56,49)
    if k==0:
        high = ((abs(x-210-.31*(y-125))<95-0.0026*(y-125)**2) & (abs(y-125)<104))
        high |= ellipse(171,49,64,34) | ellipse(240,204,65,33)
        gates = [(109,102),(310,148)]
    elif k==1:
        high = ellipse(210,289,192,159) & ~ellipse(210,89,113,99)
        high |= ellipse(89,201,48,42) | ellipse(332,209,53,53)
        gates = [(84,159),(336,156)]
    elif k==2:
        high = (ellipse(116,125,113,113) | ellipse(296,125,120,104) |
                ellipse(193,125,104,57))
        gates = [(139,125),(281,125)]
    else:
        high = ellipse(210,125,95,107) & ~ellipse(201,121,57,67)
        high |= ellipse(174,49,44,29) | ellipse(262,195,42,33)
        gates = [(115,125),(305,125)]
    if k!=2:
        left = left & ~high
        right = right & ~high
    else:
        high &= ~(left | right)
    arr = np.zeros_like(x)
    arr[left|right]=1
    arr[high]=2
    # Each colored connector must touch just the high ground and its own lowland.
    assert label(high)[1]==1 and label(left|right)[1]==2
    assert left[125,84] and right[125,336]
    for (a,b),side in zip(gates,[left,right]):
        patch = ellipse(a,b,10,10)
        assert (patch&side).any() and (patch&high).any() and not (patch&(arr==0)).any(),(k,a,b)
        arr[patch]=3
    assert arr[125,84]==arr[125,336]==1
    low,n = label(arr==1)
    ports,m = label(arr==3)
    assert label(arr==2)[1]==1 and n==m==2 and low[125,84]!=low[125,336]
    served = []
    for j in range(1,m+1):
        border = binary_dilation(ports==j) & (ports==0)
        assert (arr[border]==2).any()
        target, = set(low[border])-{0}
        served.append(target)
    assert len(set(served))==2
    for side in [left,right,high]:
        arr[side & ~binary_erosion(side) & (arr!=3)] = 6
    return colorize(arr)


def diagrams(out):
    img = Image.new('RGB',(1370,1040),PAPER)
    d = ImageDraw.Draw(img)
    text(d,35,41,'同一条步行链，四种海陆构图',32)
    text(d,1330,41,'示意图    /    画幅、出生点和连接数量固定',21,anchor='rm')
    legend(d,35,90,4)
    for k,(name,desc) in enumerate([
        ('横贯山脊','高地插在两侧之间，入口向相反方向错开'),
        ('绕湾高岸','高地贴一侧边界延伸，海湾隔开两家'),
        ('双盆地','两块出生低地被同一片高原包围'),
        ('环湖高地','湖泊占据高地内部，形成两条绕行方向')]):
        x,y = 35+(k%2)*675,132+(k//2)*442
        pic = schematic(k).resize((624,371),Image.Resampling.NEAREST)
        img.paste(pic,(x,y))
        for u,n in [(84,'A'),(336,'B')]:
            marker(d,x+u*624/420,y+185,n)
        text(d,x,y+406,name,23)
        text(d,x+130,y+406,desc,19)
    img.save(out/'variants.png')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('root','tiles','out'):
        p.add_argument('--'+arg,type=Path,required=True)
    args = p.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    diagrams(args.out)
    img = Image.new('RGB',(1370,948),PAPER)
    d = ImageDraw.Draw(img)
    text(d,32,38,'将出生点 A、B 对齐后看公共高地',31)
    legend(d,560,38)
    d.line((36,82,1334,82),'#c2c8bf',2)
    d.line((685,105,685,897),'#c2c8bf',2)
    lookup = catalog(ROOT/'相关INI/temperatmd.ini',args.tiles)
    samples=read_table(STUDY/'samples.tsv')
    refs=read_table(STUDY/'measurements.tsv')
    data=[]
    for k,cx in [(20,342),(22,1027)]:
        row = samples[k-1]
        s=Scene(args.root/row['file'],2,lookup)
        assert s.digest==refs[k-1]['sha256']
        data.append(inspect(s,k,row['title'],img,cx))
    text(d,685,922,'D 为 A、B 直线距离，图中取相同长度。虚线上方为负，下方为正。红点标出连接区中心。',18,anchor='mm')
    img.save(args.out/'aligned.png')
    write_table(args.out/'profiles.tsv',data)


if __name__=='__main__':
    main()



