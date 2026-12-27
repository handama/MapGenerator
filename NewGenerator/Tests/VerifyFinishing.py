"""Reconstruct every post-structure edit without treating the final snapshot as its own proof."""
from collections import Counter, defaultdict
import argparse
import base64
import hashlib
import struct
import configparser
import csv
import math
from pathlib import Path
from fractions import Fraction
import sys

from VerifyDryCliffs import inside_local_size, local_bounds, require, footprint, theater_tiles

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "Tools"))
from CheckTerrain import map_cells, lzo1x


def rows(folder, name):
    path = folder / (name + ".tsv")
    if not path.is_file():
        return []
    with path.open(encoding="utf-8") as src:
        return list(csv.DictReader(src, delimiter="\t"))


def point(r):
    return int(r["x"]), int(r["y"])


def state(folder, name):
    return {r[:2]:r[2:6] for r in footprint(folder / (name + ".state"))}


def stage_list(d):
    def optional(name, present):
        return name + ("\tdone" if present else "\tskipped")
    return [optional("plan-starts", (d / "starting-areas.tsv").exists()),
            optional("plan-economy", (d / "minerals.tsv").exists() or (d / "technology.tsv").exists()),
            optional("decorate-landforms", (d / "decorative-landforms.tsv").exists()),
            *(["grade-surface\tdone"] if (d / "hills.state").exists() else []),
            optional("decoration", rows(d, "details")),
            optional("surface-cover", (d / "surface-cover.tsv").exists()),
            "vegetation-rocks\tdone"]


def verify_pipeline(d, published=None):
    """Match the single structural/finishing sequence to independent snapshots."""
    phases = rows(d, "pipeline")
    order = [r["stage"] for r in phases]
    trace = {r["stage"]:r["status"] for r in phases}
    available = lambda name:(d/name).exists()
    joint = available("path-clearance-unfilled.state")
    automatic = available("plan-trails-unfilled.state")
    road = available("road-plan-unfilled.state")
    decks = bool(rows(d,"confirmed-ground-bridges") or rows(d/"supplement","planned-ground-bridges"))
    finishing = [s.split("\t") for s in stage_list(d)]
    expected = ["parameters","water-plan","plan-waterfalls","plan-guides"]
    if not joint:
        expected.append("finalize-guides")
    expected += ["region-levels","road-plan"]
    if joint:
        expected += ["path-clearance","finalize-guides"]
    expected.append("plan-ramps")
    if available("plan-island-links-unfilled.state"):
        expected.append("plan-island-links")
    expected.append("plan-water-bridges")
    if automatic:
        expected += ["plan-wood-bridges","plan-trails"]
    expected += ["plan-ground-bridges","plan-elevated-bridges"]
    if available("hills.state"):
        expected.append("plan-hills")
    expected += ["confirm-structure","stage-key-terrain","solve-contours",
                 "fill-structure-surface","commit-structure"]
    if road:
        expected.append("pave-roads")
    if available("supplement"):
        expected += ["supplement-bridges","stage-supplement","pave-supplement"]
    if decks:
        expected.append("place-bridge-huts")
    expected += [stage for stage,_ in finishing]+["check-ramp-landings","check-water-bridges"]
    if decks:
        expected.append("check-ground-bridges")
    expected += ["bridge-condition","lighting","finish-surface","export-yrm",
                 "readback-yrm","report-connectivity","publish-yrm"]
    require(order==expected, f"{d}: unexpected pipeline {order}, expected {expected}")
    require(all(trace[k]==v for k,v in finishing), f"{d}: finishing stages disagree with snapshots")
    require(trace["bridge-condition"]==("done" if decks else "skipped"), f"{d}: missing deck checks")
    for k in ("parameters","plan-guides","region-levels","finalize-guides","confirm-structure",
              "solve-contours","fill-structure-surface","commit-structure","lighting","finish-surface",
              "export-yrm","readback-yrm","report-connectivity","publish-yrm",
              "plan-hills","plan-island-links","place-bridge-huts","check-ground-bridges"):
        require(k not in trace or trace[k]=="done", f"{d}: skipped {k}")
    if trace.get("pave-roads")=="done":
        require(available("readback-path.tsv"), f"{d}: paved road without independent readback")
    blank = (d/"plan-ramps-unfilled.state").read_bytes()
    lines = blank.splitlines()[1:]
    require(lines and all(s.endswith(b" 0 0 0 0") and s.count(b" ")==5 for s in lines),
            f"{d}: terrain was committed during planning")
    if published is not None:
        keys = {tuple(map(int,s.split()[:2])) for s in lines}
        require(len(keys)==len(lines) and keys==published.keys(), f"{d}: planning domain differs from YRM")
    for k in ("plan-water-bridges","plan-island-links","plan-trails","plan-wood-bridges","plan-hills"):
        if k in trace:
            require(available(k+"-unfilled.state"), f"{d}: missing pre-commit evidence for {k}")
    for p in d.glob("*-unfilled.state"):
        require(p.read_bytes()==blank, f"{p}: inconsistent empty structural layer")


def final_surface(d, structural=None):
    if not (d / "economy.state").is_file():
        require(structural is not None, "missing economy snapshot")
        return structural
    base = state(d, "economy")
    if structural is not None:
        require(structural == base, "starting areas or resource planning modified the structural layer")
    published = state(d, "landforms") if (d / "landforms.state").is_file() else base
    plots = {r["id"]:r for r in rows(d, "decorative-landforms") if r["result"] == "committed"}
    frames = {}
    nature = {point(r):int(r["level"]) for r in rows(d, "nature")}
    for r in rows(d, "decorative-frames"):
        p = point(r)
        section = plots[r["id"]]
        x, y = point(section)
        require(p not in frames and base[p] == (0,0,int(section["level"]),0)
                and max(abs(p[0]-x),abs(p[1]-y)) < int(section["radius"]), f"landform overwrite at {p}")
        frames[p] = tuple(int(r[k]) for k in ("tile","subtile","level","slope"))
        if p in nature:
            require(frames[p] == (0, 0, nature[p], 0) and int(r["walkable"]) == nature[p],
                    f"nature occupied decorative wall or cliff back at {p}")
    require(base | frames == published, "unaccounted landform edits")
    if (d / "hills.state").is_file():
        require(state(d, "before-hills") == published, "discontinuous ordinary terrain input")
        for r in rows(d, "hill-surface"):
            p = point(r)
            require(published[p] == tuple(int(r[k]) for k in ("old-tile","old-subtile","old-level"))+(0,),
                    f"overlap at {p}")
            published[p] = tuple(int(r[k]) for k in ("tile","subtile","level","slope"))
        require(published == state(d, "hills"), "unaccounted ordinary terrain edits")
    art = state(d, "decoration")
    changes = {p for p in art if published[p] != art[p]}
    expected = Counter()
    for row in rows(d, "details"):
        expected[int(row["tile"])] += int(row["frames"])
    require(Counter(art[p][0] for p in changes) == expected and all(
        published[p][2:] == art[p][2:] and published[p][1] == published[p][3] == 0 for p in changes),
        "decorative TMP or elevation changed without a complete entry")
    for r in rows(d, "surface-cover"):
        p = point(r)
        require(art[p][1:] == (0,int(r["level"]),0) and p not in changes, f"cover crossed art at {p}")
        art[p] = int(r["tile"]),0,int(r["level"]),0
    require(art == state(d, "cover") == state(d, "nature"), "unaccounted final cover edits")
    if not (d/"finished.state").exists():
        return art  # frozen pre-finish snapshots
    worn = state(d, "bridge-condition")
    gaps = {r['node']:r for r in rows(d, 'bridge-damage') if r['condition']=='exit-break'}
    for pier in rows(d, 'bridge-piers'):
        gap = gaps.get(pier['node'])
        if not gap:
            continue
        x, y = point(pier)
        a, b, u, v = (int(gap[k]) for k in ('first-x','first-y','last-x','last-y'))
        if not (a<=x<=u and b<=y<=v):
            continue
        old, new = art[x,y][0], worn[x,y][0]
        require(new-old in (3,4), f'missing native wreck at {(x,y)}')
        floor = int(pier['level'])-4
        for i in range(2):
            for lane in range(-2,3):
                p = (x+i,y+lane) if a!=u else (x+lane,y+i)
                sub = 2*(lane+2)+i if a!=u else 5*i+lane+2
                raised = i==0 and abs(lane)<=1
                require(art[p]==(old,sub,floor+4*raised,0), f'wrong intact mount at {p}')
                art[p] = new,sub,floor+(4 if new-old==3 else 1)*raised,0
    require(art == worn, "unaccounted wear on the tile plane")
    occupied = set()
    for r in rows(d,"lat"):
        p = point(r)
        require(p not in occupied and art[p][1:]==(0,int(r["level"]),0), f"LAT on fixed art at {p}")
        occupied.add(p)
        art[p] = int(r["tile"]),0,int(r["level"]),0
    for r in rows(d,"smooth-water"):
        x,y = point(r)
        side,tile,base,z = (int(r[k]) for k in ("side","tile","base","level"))
        require(side in (1,2), "unsupported SmoothWater size")
        for sub in range(side*side):
            p = x+sub%side,y+sub//side
            require(p not in occupied and art[p]==(base,0,z,0), f"overlapping/partial SmoothWater at {p}")
            occupied.add(p)
            art[p] = tile,sub,z,0
    require(art == state(d,"finished"), "unaccounted pre-export ground change")
    require(read_layers(d,"finished")==read_layers(d,"bridge-condition"), "finishing changed overlay")
    return art


def read_layers(d, name):
    path = d / (name+"-layers.state")
    return {r[:2]:r[8:] for r in footprint(path) if r[8] != -1} if path.exists() else {}


def damage_contract(d):
    """Derive the complete three-lane pattern from its axis and tear limits."""
    expected = {}
    cuts = set()
    spans = {r["node"]:r for r in rows(d, "confirmed-ground-bridges")}
    for b in [*spans.values(), *rows(d/"supplement", "planned-ground-bridges")]:
        if b["kind"] != "trail":
            continue
        a,c = [tuple(int(b[side+"-"+axis]) for axis in "xy") for side in ("first","last")]
        require((a[0]==c[0]) != (a[1]==c[1]) and math.dist(a,c)+1 < 30,
                f"invalid wooden bridge from {a} to {c}, including its heads")
    piers = defaultdict(set)
    for r in rows(d, "bridge-piers"):
        piers[r["node"]].add(point(r))
    for r in rows(d, "bridge-damage"):
        node, mode = r["node"], r["condition"]
        x,y,u,v = (int(r[k]) for k in ("first-x","first-y","last-x","last-y"))
        high, paved, broken = (int(r[k]) for k in ("elevated","paved","broken"))
        along_x = x != u
        require(along_x != (y!=v) and u>=x and v>=y, f"invalid wear axis {node}")
        steps = u-x+v-y
        require(mode in ("worn","kept-connection","broken","scenic","exit-break") and broken == (mode!="worn"),
                f"unclassified bridge wear {node}")
        if mode == "kept-connection":
            continue
        exit_side = None
        if mode == "exit-break":
            span = spans[node]
            edge, = [end for end in ("first","last") if span[end+"-service"]=="exit"]
            exit_side = int(edge=="last")
            a,b = ((int(span[s+"-x"]),int(span[s+"-y"])) for s in ("first","last"))
            tip,limit = ((x,y),(u,v)) if exit_side else ((u,v),(x,y))
            distance = lambda p,q: abs(p[0]-q[0])+abs(p[1]-q[1])
            bank = a if exit_side else b
            require(high and paved and span["kind"]=="highway" and steps>=1 and
                    (b if exit_side else a)==limit and distance(bank,tip)>=5 and
                    distance(bank,tip)+steps==distance(a,b) and
                    all(distance(p,tip)>=2 for p in piers[node]),
                    f"invalid exit tail or detached pier at {tip}")
        if broken:
            require(node not in cuts, f"multiple gaps on {node}")
            cuts.add(node)
            require(exit_side is not None or (not paved and steps>1) or (mode=="scenic" and paved and high and 3<=steps-1<=48),
                    f"unsupported permanent gap on {node}")
        else:
            require(1<=steps<=5, f"invalid worn length on {node}")
        if high:
            art = ((8,-1,7) if broken else (5,6,4)) if along_x else ((16,-1,17) if broken else (13,15,14))
        else:
            art = ((82,100,81) if broken else (79,80,78)) if along_x else ((90,101,91) if broken else (87,89,88))
        for i in range(steps+1):
            part = art[0 if not i and exit_side!=0 else 2 if i==steps and exit_side!=1 else 1]
            for lane in (0,) if high else (-1,0,1):
                p = (x+i,y+lane) if along_x else (x+lane,y+i)
                if exit_side is not None and p in piers[node]:
                    require(part<0, f"tip on support at {p}")
                    continue
                require(p not in expected, f"repeated wear frame at {p}")
                if high:
                    tile = (24 if paved else 237) + int(not along_x)
                    old = tile, (0 if along_x else 9)
                    new = (255,0) if part<0 else (tile,part)
                else:
                    shift = 131*paved
                    old = (74+p[0]%4 if along_x else 83+p[1]%4) + shift, lane+1
                    new = part+shift, (0 if lane==1 and part not in (100,101) else lane+1)
                expected[p] = node,*old,*new
    actual = {point(r):(r["node"],*(int(r[k]) for k in ("old-type","old-frame","type","frame")))
              for r in rows(d,"damage-frames")}
    require(actual == expected, f"incorrect native damage sequences in {d}")


def structural_overlays(d, decoded):
    damage_contract(d)
    remaining = dict(decoded)
    changes = rows(d,"damage-frames")
    touched = set()
    for r in changes:
        p = point(r)
        require(p not in touched and remaining.get(p,(255,0)) == (int(r["type"]),int(r["frame"])),
                f"damage readback mismatch at {p}")
        touched.add(p)
        remaining[p] = int(r["old-type"]),int(r["old-frame"])
    if (d/"bridge-condition.state").exists():
        require(remaining == read_layers(d,"nature"), "damage changed intact overlays")
    for row in rows(d,"minerals"):
        if row["kind"] == "pillar":
            continue
        p = point(row)
        require(remaining.pop(p,None) == (int(row["overlay"]),int(row["frame"])), f"mineral mismatch at {p}")
    for row in rows(d,"nature"):
        if row["kind"] == "rock":
            p = point(row)
            require(remaining.pop(p,None) == (int(row["object"]),0), f"rock mismatch at {p}")
    return remaining


def verify_light_cover(d, src, ini, actual):
    lamp, = rows(d, "lighting")
    require(lamp["time"] in ("morning","afternoon","dusk","night"), "unknown time")
    light = src["Lighting"]
    for key in ("ambient","level","red","green","blue"):
        require(abs(float(light[key])-float(lamp[key]))<.000001, f"wrong lighting {key}")
    expected = {"dominatorambientchangerate","nukeambientchangerate"} | {
        prefix+k for prefix in ("","ion","dominator") for k in ("red","green","blue","level","ambient","ground")}
    require(set(light)==expected, f"incomplete lighting section {set(light)^expected}")
    finished = (d/"finished.state").exists()
    paints = rows(d,"lat" if finished else "surface-cover")
    if not paints and not finished:
        return
    catalog = {i+1:(theater_tiles(ini,t+"Tile")[0],theater_tiles(ini,"ClearTo"+t+"Lat"))
               for i,t in enumerate(("Rough","Sand","Green","Pave"))}
    source = {tile:m for m,(plain,edges) in catalog.items() for tile in (plain,*edges)}
    materials = {p:source[c[0]] for p,c in actual.items() if c[0] in source}
    require(len({point(r) for r in paints})==len(paints) and
            all(materials.get(point(r))==int(r["material"]) for r in paints), "invalid cover set or repeated transition")
    if finished:
        before = state(d,"bridge-condition")
        require(set(materials)=={point(r) for r in paints} and
                all(before[p][0]==catalog[m][0] for p,m in materials.items()),
                "missing LAT or transition calculated before export")
        pipeline=(d/"pipeline.tsv").read_text().splitlines()
        require(pipeline.count("finish-surface\tdone")==1 and
                pipeline.index("finish-surface\tdone")+1==pipeline.index("export-yrm\tdone"),
                "surface finishing must run exactly once, immediately before export")
    # The General entries drive the flat fills and native shore aprons.
    joins = {3:set(theater_tiles(ini,"ShorePieces"))|set(theater_tiles(ini,"WaterBridge")),
             4:set(theater_tiles(ini,"PavedRoads"))|set(theater_tiles(ini,"PavedRoadEnds"))}
    for r in paints:
        x,y = p = point(r)
        m = materials[p]
        edge = 0
        for i,(dx,dy) in enumerate(((0,-1),(1,0),(0,1),(-1,0))):
            q = x+dx,y+dy
            if materials.get(q)==m or actual.get(q,(-1,))[0] in joins.get(m,()):
                continue
            edge |= 1<<i
        plain, transitions = catalog[m]
        require(edge==int(r["mask"]) and actual[p][0]==(transitions[edge] if edge else plain),
                f"LAT mismatch at {p}, material {m}, mask {edge} expected, got {r['mask']}")


def verify_smooth_water(d, ini, actual, read):
    if not (d/"finished.state").exists():
        return
    water = theater_tiles(ini, "WaterSet")
    before = state(d,"bridge-condition")
    wet = {point(r):int(r["region"]) for r in rows(d,"paved-water")}
    targets = {p for p,c in before.items() if c[0]==water[8]}
    changes = {point(r):r for r in rows(d,"smooth-water")}
    require(len(changes)==len(rows(d,"smooth-water")) and targets<=wet.keys(),
            "lost or duplicate water origin")
    # Independently repack from the original water and the final face labels.
    for x,y in sorted(targets,key=lambda p:(p[1],p[0])):
        p = x,y
        if p not in targets:
            continue
        square = {(x+i,y+j) for i in (0,1) for j in (0,1)}
        big = square<=targets and all((wet[q],before[q][2])==(wet[p],before[p][2]) for q in square)
        r = changes.pop(p)
        t = int(r["tile"])
        w,frames = read(t)
        require(t in (water[:6] if big else water[8:13]) and int(r["base"])==water[8] and
                int(r["water"])==wet[p] and int(r["side"])==w==(2 if big else 1) and
                set(frames)==set(range(w*w)), f"wrong water image at {p}")
        for sub,c in frames.items():
            q = x+sub%w,y+sub//w
            require(c==(0,9,0) and actual[q]==(t,sub,before[p][2]), f"broken water subcell at {q}")
            targets.remove(q)
    require(not changes and not targets,"incomplete water finish")


def verify_tech(d, src, actual, objects, overlays, claimed):
    types = {"CAMACH":(3,3,10),"CAOUTP":(4,3,3),"CATHOSP":(6,4,8),"CAAIRP":(3,3,6),
             "CAOILD":(2,2,6),"CASLAB":(3,3,8),"CAPOWR":(2,2,4)}
    structures = {}
    taken = set(objects)
    for _,r in (src.items("Structures") if src.has_section("Structures") else ()):
        name = r.split(",")
        p = int(name[3]),int(name[4])
        require(name[0]=="Neutral" and p not in taken, f"invalid building at {p}")
        if name[1]=="CABHUT":
            taken.add(p)
        else:
            require(p not in structures, f"duplicate structure at {p}")
            structures[p] = name[1]
    authored = layout_tech(d)
    access,unique = [],defaultdict(int)
    common = set()
    offshore = {}
    records = rows(d, "offshore-technology")
    maritime = {point(r):r for r in records}
    require(len(maritime)==len(records), "duplicate offshore award")
    for r in rows(d,"technology"):
        x,y = p = point(r)
        t,mask = r["type"],int(r["players"])
        w,h,score = types[t]
        require(structures.pop(p,None)==t and tuple(int(r[k]) for k in ("width","height","score"))==(w,h,score),
                f"incorrect YRM foundation {t} at {p}")
        if (t,p) not in authored and t not in ("CAOILD","CAPOWR"):
            require(not unique[t]&(mask or 1), f"repeated exclusive type {t}")
            unique[t] |= mask or 1
            if not int(r.get("island",0)) and mask.bit_count()>1:
                require(t not in common, f"repeated public building {t}")
                common.add(t)
        for i in range(w):
            for j in range(h):
                q=x+i,y+j
                require(actual[q]==(0,0,actual[p][2]) and q not in claimed and q not in taken and q not in overlays,
                        f"obstructed building {t} at {q}")
                taken.add(q)
        door=int(r["entry-x"]),int(r["entry-y"])
        require(door in {(x-1,y+(h-1)//2),(x+w,y+(h-1)//2),(x+(w-1)//2,y-1),(x+(w-1)//2,y+h)},
                f"invalid entrance {t} {door}")
        island = int(r.get("island", 0))
        if island:
            from VerifyLakeIslands import interior
            from VerifyWater import contours
            if not offshore:
                from SymmetricEconomy import shared_axis
                rims = contours(d/"island-rims.txt")
                bases = rows(d,"starting-areas")
                symmetry = rows(d, "symmetry") if len(bases)>1 else []
            require(1<=island<=len(rims), f"missing island {island} for technology at {p}")
            closed, _, rim = rims[island-1]
            land = interior(rim)
            footprint = {(x+i,y+j) for i in range(w) for j in range(h)}
            require(island not in offshore and closed and (footprint|{door}) <= land and
                    not any(point(b) in land for b in bases), f"invalid offshore technology at {p}")
            offshore[island] = r
            if (d/"offshore-technology.tsv").exists():
                require(p in maritime, f"missing offshore award at {p}")
                obj = maritime.pop(p)
                a,b = x+(w-1)*.5,y+(h-1)*.5
                dist = [math.hypot(a-u,b-v) for u,v in map(point,bases)]
                closest = min(dist,default=0)
                fixed = symmetry and shared_axis(r, symmetry[0])
                owners = [k for k,z in enumerate(dist) if fixed or z-closest<=min(8,.30*closest)]
                spread = max((dist[k]-closest for k in owners),default=0)
                require(point(obj)==p and int(obj["island"])==island and
                        int(obj["players"])==mask==sum(1<<i for i in owners) and
                        math.isclose(float(obj["nearest"]),closest,rel_tol=1e-5) and
                        math.isclose(float(obj["spread"]),spread,rel_tol=1e-5,abs_tol=1e-7),
                        f"incorrect offshore proximity claim {p}")
            else:
                require(not mask, f"unexpected offshore owners {p}")
        else:
            access.append((mask,authored[t,p]["id"] if (t,p) in authored else t,{door},score))
    require(not maritime, "unmatched offshore award")
    if offshore:
        if not symmetry or any(shared_axis(r, symmetry[0]) for r in offshore.values()):
            require(len(offshore)==1, "multiple independent offshore awards")
        else:
            # An orbit is one grant. All native foundations, actual island
            # identities and rotated sets of contenders must agree.
            from SymmetricEconomy import building_center, image
            meta, = symmetry
            order, n = int(meta['order']), len(bases)
            require(order>0 and n%order==0, "invalid offshore team formation")
            members = n//order
            first = next((r for r in offshore.values() if int(r['players'])&((1<<members)-1)), None)
            require(first is not None, "offshore grant lacks a representative")
            levels = {(rims[i-1][1],actual[point(r)][2]) for i,r in offshore.items()}
            require(len(levels)==1, "unequal offshore water or foundation levels")
            tolerance = 1e-6 if 4%order==0 else .500001
            matched = set()
            for k in range(order):
                x,y = image(building_center(first),meta['transform'],int(meta['center2x']),order,k)
                owner, shift = int(first['players']), k*members
                mask = ((owner<<shift)|(owner>>(n-shift)))&((1<<n)-1)
                peers = [r for r in offshore.values() if r['type']==first['type'] and int(r['players'])==mask
                         and max(abs(x-building_center(r)[0]),abs(y-building_center(r)[1]))<=tolerance]
                require(len(peers)==1, f"missing offshore counterpart at {(x,y)}")
                matched.add(int(peers[0]['island']))
            require(matched==offshore.keys(), "incomplete offshore technology orbit")
    require(not structures, "unexpected buildings in YRM")
    return access


def layout_fields(d, prices):
    """Match explicit parcels to independently decoded cells, not random grant quotas."""
    entries = [r for r in rows(d, "layout-economy") if r["kind"] in ("gems", "ore")]
    if not entries:
        return {}
    deposits = defaultdict(list)
    anchors = {}
    for r in rows(d, "minerals"):
        if r["kind"] != "pillar":
            deposits[r["field"]].append(r)
        anchors[point(r)] = r["field"]
    result = {}
    for obj in entries:
        f = anchors.get(point(obj))
        require(f in prices and f not in result and int(obj["cells"]) == len(deposits[f])
                and int(obj["value"]) == prices[f] and all(r["kind"] == obj["kind"] for r in deposits[f]),
                f"invalid authored mineral parcel {obj}")
        result[f] = obj
    return result


def layout_tech(d):
    authored = {(r["kind"],point(r)): r for r in rows(d,"layout-economy") if r["kind"] not in ("ore","gems")}
    native = {(r["type"],point(r)): r for r in rows(d,"technology")}
    for key,obj in authored.items():
        require(key in native and int(obj["cells"]) == int(native[key]["width"])*int(native[key]["height"])
                and int(obj["value"]) == int(native[key]["score"]), f"invalid authored foundation {obj}")
    return authored


def check_technology_budget(d, bases, scores):
    """Cross-check the planner's award log against verified YRM foundations."""
    budget = rows(d, "technology-budget")
    tech = rows(d, "technology")
    fixed = layout_tech(d)
    if fixed:
        grant = rows(d, "layout-technology-budget")
        if grant:
            row, = grant
            require(len(tech) == max(len(fixed),int(row["target"])) == len(fixed)+int(row["automatic"])
                    and len(fixed) == int(row["requested"]), "technology credit mismatch")
        else:
            require(len(tech) == len(fixed), "unreported automatic technology")
    if not budget:
        require(not (bases and len(tech)>len(fixed) and (d/"starting-shelves.tsv").exists()),
                "missing technology award log")
        return
    require(len(budget)==len(bases), "missing technology budget per player")
    if (d/"technology-access.tsv").exists():
        candidates=set()
        for r in rows(d,"technology-access"):
            delta=int(r["blocked-spread"])
            require(0<=int(r["before-spread"])<=8 and (r["eligible"]=="1")==(0<=delta<=8),
                    f"invalid projected shared route at {point(r)}")
            if r["eligible"]=="1":
                candidates.add((r["type"],r["players"],point(r)))
        for r in tech:
            if int(r["island"]) or int(r["players"]).bit_count()<2:
                continue
            door=int(r["entry-x"]),int(r["entry-y"])
            require((r["type"],r["players"],door) in candidates,
                    f"unvalidated joint technology foundation at {door}")
    for a,r in enumerate(budget):
        sites,lots,alternatives = (int(r[k]) for k in ("private-sites","reserved-lots","alternatives"))
        require(0 <= lots <= alternatives <= sites and bool(lots)==bool(alternatives),
                f"invalid private technology options for player {a}")
        awards = [int(t["players"]) for t in tech if int(t["players"]) & (1<<a)]
        private = sum(not int(t["island"]) and int(t["players"])==1<<a for t in tech)
        status = ("allocated" if awards else "no-foundation" if not sites
                  else "no-independent-lot" if not lots else "no-common-score")
        require(int(r["player"])==a and r["team"]==bases[a]["team"] and
                int(r["awards"])==len(awards) and int(r["score-840"])==scores[a] and
                r["status"]==status and private<=lots,
                f"published technology disagrees with budget for player {a}")


def public_lots(d, field, cells, order, price):
    """Check every separate part of a common award on its own terrain."""
    coast = rows(d, 'public-gem-banks')
    upland = rows(d, 'public-gem-shelves')
    require(not (coast and upland), 'two different ledgers for one common award')
    banks = coast or upland
    if not banks:
        return []
    require(len(banks) == order and all(b['field'] == str(field) and int(b['turn']) == k
            for k, b in enumerate(banks)), 'incomplete public group')
    require(order > 1 and len({b['level'] for b in banks}) == len({b['value'] for b in banks}) == 1
            and int(banks[0]['value'])*order == price, 'unbalanced public prizes')
    wet = {point(r): (r['region'], r['level']) for r in rows(d, 'paved-water')}
    if coast:
        host = public_lake(d, wet)
        require(host[1] == banks[0]['level'], 'shore award without its lake')
    frames = {point(r): int(r['frame']) for r in rows(d, 'minerals') if r['field'] == str(field)}
    assigned, lots = set(), []
    for b in banks:
        at, radius = point(b), float(b['radius'])
        group = {p for p in cells if math.dist(p, at) <= radius + 1e-4 and
                 (not coast or all(math.dist(p,at)<math.dist(p,point(peer)) for peer in banks if peer!=b))}
        require(at in group and len(group) == int(b['cells']) and group.isdisjoint(assigned)
                and not group.intersection(wet), f'overlapping or misplaced public lot {at}')
        require(50*sum(frames[p] for p in group) == int(b['value']), f'wrong public value at {at}')
        if coast:
            require(any(body == host and math.dist(at, p) <= math.ceil(radius)+1
                        for p, body in wet.items()), f'lot at {at} is not on the common lake')
        assigned.update(group)
        lots.append(group)
    require(assigned == set(cells), 'incomplete public coverage')
    return lots


def public_lake(d, wet):
    info, = rows(d, 'public-gems')
    centre = tuple(int(info[k])//2 for k in ('center2x', 'center2y'))
    host = wet.get(centre)
    if host is None:
        # A dry pivot must be a recorded lake island. Independently
        # recover its actual perimeter before accepting the host ID.
        from VerifyLakeIslands import interior, region
        from VerifyWater import contours, neighbors
        islands = rows(d, 'lake-islands')
        require(islands and (d/'island-rims.txt').exists(), 'shore award without its lake')
        rims = contours(d/'island-rims.txt')
        matches = []
        for r in islands:
            closed, level, edges = rims[int(r['island'])-1]
            if closed and level == int(r['level']) and centre in interior(edges):
                matches.append((r['host'], r['level']))
        dry = state(d, 'cliffs').keys() - wet.keys()
        require(len(matches) == 1 and centre in dry, 'shore award without a unique lake island')
        host, = matches
        land = region(centre, dry)
        perimeter = {peer for p in land for peer in neighbors(p) if peer not in land}
        require(perimeter and all(wet.get(p) == host for p in perimeter),
                'common island does not belong to the surrounding lake')
    return host


def verify_mineral_shelves(d, frames, artifact, bases):
    """Rebuild the flat components before pillars and buildings block them."""
    from VerifyLakeIslands import interior
    from VerifyWater import contours, neighbors, published_walk_graph
    flat, _ = published_walk_graph(d, frames, artifact=artifact, structural=True)
    starts = set(map(point, bases))
    bottom = min(flat.values()) if starts else 0
    excluded = set(map(point, rows(d, "paved-water")))
    if (d/"island-rims.txt").is_file():
        for _, _, rim in contours(d/"island-rims.txt").values():
            island = interior(rim)
            if island.isdisjoint(starts):
                excluded.update(island)
    ground = state(d, "economy")
    remaining = {p for p,z in flat.items() if z>=bottom+4 and p not in excluded and ground[p][2]==z}
    deposits = {point(r):int(r["field"]) for r in rows(d,"minerals") if r["kind"]!="pillar"}
    for field in rows(d, "public-gems"):
        if field.get("shape") != "terraces":
            continue
        tiers = defaultdict(set)
        for p, index in deposits.items():
            if index != int(field["field"]):
                continue
            require(p in remaining, f"terrace grant outside a walkable highland at {p}")
            tiers[flat[p]].add((2*p[0]>=int(field["center2x"]), 2*p[1]>=int(field["center2y"])))
        require(len(tiers)>=2 and all(len({q[k] for q in sectors})==2
                                      for sectors in tiers.values() for k in (0,1)),
                f"missing or one-sided terrace grant {tiers}")
    shared = {point(r): r for r in rows(d, 'public-gem-shelves')}
    pending = set(shared)
    expected = {}
    while remaining:
        component = [remaining.pop()]
        for p in component:
            for q in neighbors(p) & remaining:
                if flat[q]==flat[p]:
                    remaining.remove(q)
                    component.append(q)
        if len(component)<96:  # MinimumMainPlateauArea
            continue
        at = min(component, key=lambda p:(p[1],p[0]))
        first = min((deposits[p] for p in component if p in deposits), default=-1)
        sites = pending.intersection(component)
        if sites:
            require(len(sites) == 1 and starts.isdisjoint(component), f'not a distinct neutral shelf at {at}')
            site, = sites
            lot = shared[site]
            cells = {p for p in component if p in deposits}
            require(int(lot['level']) == flat[at] and len(cells) == int(lot['cells']) and
                    all(deposits[p] == int(lot['field']) and math.dist(p, site) <= float(lot['radius'])+1e-4
                        for p in cells), f'public lot crosses a cliff or another grant at {site}')
            pending.remove(site)
        expected[at] = flat[at],len(component),int(not starts.isdisjoint(component)),first
    require(not pending, f'public lot missing a major plateau at {sorted(pending)}')
    for r in rows(d,"mineral-shelves"):
        p = point(r)
        recorded = tuple(int(r[k]) for k in ("level","area","settled","field"))
        require(expected.pop(p,None)==recorded and 0<=int(r["eligible-cells"])<=recorded[1],
                f"incorrect mineral shelf or deposit at {p}")
    require(not expected, f"unreported mineral shelves at {sorted(expected)[:3]}")


def verify_access(d, ini, tiles, artifact, bases, facilities, prices, actual, joined=False):
    """Use exported frames and actual damage. No generator route is an input."""
    from VerifyWater import native_water_frames, published_walk_graph
    import heapq
    from functools import lru_cache
    shelves = (d/"mineral-shelves.tsv").is_file()
    if not bases and not shelves:
        return
    frames = native_water_frames(ini,tiles)[-1](with_paths=True)
    if shelves:
        verify_mineral_shelves(d,frames,artifact,bases)
    if not bases:
        return
    flat, edges = published_walk_graph(d, frames, artifact=artifact)
    adjacent = lru_cache(None)(edges)
    def travel(start):
        require(start in flat, f"unwalkable start at {start}")
        dist, queue = {start:0}, [(0,start)]
        while queue:
            steps,p = heapq.heappop(queue)
            if dist[p]!=steps:
                continue
            for q in adjacent(p):
                cost = steps+abs(p[0]-q[0])+abs(p[1]-q[1])
                if cost < dist.get(q,sys.maxsize):
                    dist[q] = cost
                    heapq.heappush(queue, (cost,q))
        return dist
    distances = [travel(point(b)) for b in bases]
    from VerifyStartRelations import check_starts
    check_starts(d,bases,lambda i,j: point(bases[j]) in distances[i],joined)
    n = len(bases)
    homes, wild, plots, scores = ([0]*n for _ in range(4))
    locations, records = defaultdict(set), {}
    for row in rows(d,"minerals"):
        if row["kind"]!="pillar":
            locations[row["field"]].add(point(row))
            records[row["field"]]=row
    explicit = layout_fields(d,prices)
    fixed = layout_tech(d)
    authored_doors = {(fixed[r["type"],point(r)]["id"], (int(r["entry-x"]),int(r["entry-y"])))
                      for r in rows(d,"technology") if (r["type"],point(r)) in fixed}
    authored_fields = {frozenset(locations[f]) for f in explicit}
    claims = rows(d,"resource-rights")
    require(len(claims)==len(prices)==len(locations), "incomplete resource ledger")
    planned = []
    sharing = defaultdict(list)
    for r in claims:
        f,mask = r["field"], int(r["players"])
        count, category, value = mask.bit_count(), r["award"], int(r["value"])
        require(0<=mask<1<<n and value==prices[f] and int(r["island"])==int(records[f]["island"]),
                f"wrong award for field {f}")
        if category=="neutral" and f in explicit:
            require(not mask and not int(explicit[f]["player"]), "incorrect authored mine owner")
            continue
        if category=="public":
            require(n>1 and not mask and not int(r["island"]) and not int(records[f]["home"])
                    and len(locations[f])>=4, "invalid public deposit")
            planned.append(((1<<n)-1, "public", locations[f], value))
            continue
        if category=="offshore":
            require(not count and int(r["island"])>0 and len(locations[f])>=4,"invalid unowned offshore deposit")
            continue
        require(count and (category=="shared")==bool(count>1)
                and (category=="home")==bool(int(records[f]["home"])), f"invalid owners of field {f}")
        if count>1:
            require(records[f]["kind"]=="gems" and not int(records[f]["home"]), "shared home plot or ore")
            sharing[mask].append((int(records[f]["players"]),value))
        costs = []
        for a in range(n):
            if not (1<<a)&mask:
                continue
            costs.append(min((distances[a].get(q,sys.maxsize) for q in locations[f]), default=sys.maxsize))
            if category=="home":
                homes[a]+=value//count
            else:
                wild[a]+=Fraction(value,count)
                plots[a]+=1
        require((f in explicit or max(costs)<sys.maxsize) and max(costs)-min(costs)==int(r["difference"])<=8,
                f"YRM path difference for field {f} {costs}")
        if count>1:
            require(all(min(distances[b].get(p,sys.maxsize) for p in locations[f])>=min(costs)
                        for b in range(n) if not (1<<b)&mask), f"closer nonowner of shared field {f}")
        planned.append((mask,records[f]["kind"],locations[f],value))
    bonus = [r for r in claims if r['award']=='public']
    if (d/'mineral-map.tsv').exists():
        physical, = rows(d, 'mineral-map')
        # One price per decoded field, independent of the number of claimants.
        raw = sum(prices.values())
        home = sum(homes)
        public = sum(prices[r['field']] for r in bonus)
        public += sum(prices[f] for f,r in explicit.items() if not int(r["player"]))
        offshore = sum(prices[r['field']] for r in claims if r['award']=='offshore')
        require(raw-home == sum(wild)+public+offshore and (explicit or 3*home <= 5*(raw-home) <= 10*home),
                f'physical home {home}, outside {raw-home} (including {public} public, {offshore} offshore)')
        require(tuple(map(int, physical.values())) ==
                (n, home, sum(wild), public, offshore, raw-home, (3*home+4)//5, 2*home),
                f'physical ledger disagrees with YRM {physical}')
    if bonus:
        check = rows(d,'public-gems')
        require(all(locations[bonus[0]['field']] <= route.keys() for route in distances),
                "unreachable part of the public deposit")
        value = prices[bonus[0]['field']]
        rich = sum(50*int(r['frame']) for r in rows(d,'minerals')
                   if r['field']==bonus[0]['field'] and r['kind']=='gems')
        exterior = sum(prices.values())-sum(homes)
        require(len(bonus)==len(check)==1 and int(check[0]['value'])==value
                and int(check[0]['home-value'])==max(homes)>0 and 10*value>=exterior and 2*rich>=value,
                f"public value {value}, gems {rich}, outside {exterior}")
    if rows(d, 'public-gem-banks') or rows(d, 'public-gem-shelves'):
        meta, = rows(d, 'symmetry')
        order = int(meta['order'])
        f = bonus[0]['field']
        lots = public_lots(d, f, locations[f], order, prices[f])
        for k, group in enumerate(lots):
            eta = [min(distances[i].get(p, sys.maxsize) for p in group
                       for i in range(t*n//order, (t+1)*n//order)) for t in range(order)]
            require(max(eta) < sys.maxsize and abs(eta[k] - eta[(k+1) % order]) <= 8,
                    f"YRM public approaches {k} at {min(group)}, team costs {eta}")
    assigned = 0
    for mask, entries in sharing.items():
        require(not assigned & mask and len(entries)==mask.bit_count() and
                {b for b,v in entries}=={1<<a for a in range(n) if mask & (1<<a)} and
                len({v for b,v in entries})==1, f"incomplete or unequal gem group {mask}")
        assigned |= mask
    teams = [int(b["team"]) or -i-1 for i,b in enumerate(bases)]
    counts = dict.fromkeys(teams,0)
    maritime = [t for t in rows(d,"technology") if int(t["island"])]
    if maritime:
        from VerifyLakeIslands import interior
        from VerifyWater import contours
        rims = contours(d/"island-rims.txt")
    for r in maritime:
        door = int(r["entry-x"]),int(r["entry-y"])
        require(door in flat and all(door not in path for path in distances),
                f"offshore technology has a blocked or land-reachable door at {door}")
        island = int(r["island"])
        land = interior(rims[island-1][2])
        require(not any(flat[p]==actual[p][2] and any(p in path for path in distances)
                        for p in land & flat.keys()), f"land access to offshore technology island {island}")
        mask = int(r["players"])
        interested = [a for a in range(n) if mask&(1<<a)]
        for team in {teams[a] for a in interested}:
            counts[team]+=1
        for a in interested:
            scores[a]+=int(r["score"])*840//len(interested)
    for mask,t,points,value in facilities:
        if any((t,p) in authored_doors for p in points):
            require(points <= flat.keys(), f"blocked authored building door {points}")
            continue
        require(0<mask<1<<n, f"unknown tech owners at {points}")
        costs = [min(distances[a].get(p,sys.maxsize) for p in points) for a in range(n) if mask&(1<<a)]
        require(max(costs)<sys.maxsize and max(costs)-min(costs)<=8,
                f"unequal shared land technology routes at {points} {costs}")
        credited = set()
        for a in range(n):
            if (1<<a)&mask:
                require(mask==(1<<n)-1 or teams[a] not in credited, f"same team charged twice for {t} at {points}")
                if teams[a] not in credited:
                    counts[teams[a]] += 1
                credited.add(teams[a])
                scores[a] += value*840//mask.bit_count()
    require(fixed or len(set(counts.values()))<=1, f"unequal team quotas {counts}")
    for mask,kind,points,_ in planned:
        for a in range(n):
            if mask & (1<<a):
                unreachable = points.difference(distances[a])
                require(not unreachable or frozenset(points) in authored_fields,
                        f"unreachable {kind} for player {a} at {min(unreachable, default=None)}")
    measurements = iter(rows(d,"economy-access"))
    for mask,t,points,value in planned+facilities:
        for a in range(n):
            if (1<<a)&mask:
                r=next(measurements)
                cost=min(distances[a].get(p,sys.maxsize) for p in points)
                require(int(r['player'])==a and r["kind"]==t and int(r["value"])==value and
                        point(r) in points and distances[a].get(point(r),sys.maxsize)==cost and
                        int(r["steps"])==(-1 if cost==sys.maxsize else cost),
                        f"YRM access player {a} to {t} via {point(r)}, log {r['steps']}, measured {cost}")
    require(next(measurements,None) is None,"unexpected reachability record")
    check_technology_budget(d, bases, scores)
    totals = rows(d,"resource-totals")
    require(len(totals)==n, "missing player totals")
    budget = rows(d,"mineral-budget") if (d/"mineral-budget.tsv").exists() else []
    if any(homes) and not explicit:
        require(len(budget)==1, "missing mineral budget")
        target = {k:int(v) for k,v in budget[0].items()}
        require(target["min"]*10==9*target["nominal"] and target["max"]*10==11*target["nominal"]
                and target["min"]<=target["home-target"]<=target["max"]
                and 0<target["home"]<=target["home-target"]
                and (target["home"]>=target["min"] or target["plot-capacity"]<target["min"])
                and target["home"]==homes[0] and target["wild"]==wild[0]
                and target["wild-min"]==(3*homes[0]+4)//5
                and target["wild-min"]<=target["wild"]<=target["wild-target"]<=2*homes[0]
                and 60<=target["percent"]<=200, "mineral budget disagrees with decoded deposits")
    for a,r in enumerate(totals):
        require((homes[a],wild[a],plots[a],scores[a])==tuple(int(r[k]) for k in ("base","wild","fields","tech-score-840"))
                and (fixed or scores[a]==scores[0]) and plots[a]<=4
                and (explicit or (homes[a]==homes[0] and wild[a]==wild[0] and 3*homes[a]<=5*wild[a]<=10*homes[a])),
                f"imbalanced player {a} in YRM")


def verify_home_offers(d, prices):
    """A chosen opening lot must survive assignment and final overlay smoothing."""
    if not (d / "mineral-offers.tsv").is_file():
        return  # Frozen layouts that predate the price book.
    offers = [r for r in rows(d, "mineral-offers") if int(r["home"]) and int(r["price"])]
    # Automatic offers precede the debit for authored minerals. Check
    # the revised price, native cell counts and final field numbering.
    fixed = layout_fields(d, prices)
    updated = {r["original"]:r for r in rows(d, "layout-mineral-offers")}
    if updated:
        for offer in offers:
            change = updated[offer["field"]]
            require(0 <= int(change["price"]) <= int(offer["price"]), "credit increased an automatic offer")
            offer.update({k:change[k] for k in ("field","price","deposits","pillars")})
        offers = [r for r in offers if int(r["price"])]
    lots = defaultdict(list)
    for cell in rows(d, "minerals"):
        if int(cell["home"]) and cell["field"] not in fixed:
            lots[cell["field"]].append(cell)
    require(len(lots) == len(offers) and set(lots) == {r["field"] for r in offers},
            "missing or duplicate opening lot in mineral offers")
    contacts = {r["field"]:int(r["added"])-int(r["removed"])
                for r in rows(d,"mineral-contacts") if int(r["joined"])}
    for r in offers:
        field = r["field"]
        cells = lots[field]
        pillars = sum(c["kind"] == "pillar" for c in cells)
        material = "gems" if int(r["gems"]) else "ore"
        require(prices[field] == int(r["price"]) <= int(r["ceiling"])
                and pillars == int(r["pillars"]) and
                len(cells) - pillars == int(r["deposits"])+contacts.get(field,0)
                and all(int(c["players"]) == 1 << int(r["player"]) and c["kind"] in (material, "pillar")
                        for c in cells), f"opening lot {field} at {point(r)} differs from its quote")


def verify_export(artifact, src):
    raw = artifact.read_bytes()
    body, digest = raw.split(b'[Digest]\n')
    require(digest == b'1=' + base64.b64encode(hashlib.sha1(body).digest()) + b'\n', "wrong YRM Digest")
    require(body.startswith(b'; Generated by the MapGenerator made by handama & yaoyaojiang\n; MapSeed=')
            and b'\r' not in body, "wrong YRM preamble")
    sections = ['Header', 'Preview', 'PreviewPack', 'Basic', 'Map', 'Lighting', 'IsoMapPack5',
                'OverlayDataPack', 'OverlayPack', 'Houses', *src['Houses'].values()]
    sections += [s for s in ['Waypoints', 'MapGeneratorPlayerRegions', 'Terrain', 'Structures'] if s in src]
    require(src.sections() == sections + ['Digest'], "wrong YRM section order")
    require(list(src['Header']) == ['width', 'height', 'startx', 'starty',
            *(f'waypoint{i}' for i in range(1, 9)), 'numberstartingpoints'], "wrong lobby header order")
    left, top, w, h = map(int, src['Map']['LocalSize'].split(','))
    width, height = 2*w+1, h+6
    require(src['Preview']['Size'] == f'0,0,{width},{height}', "wrong preview crop")
    packed = base64.b64decode(''.join(src['PreviewPack'].values()), validate=True)
    rgb = bytearray()
    pos = 0
    while pos < len(packed):
        size, count = struct.unpack_from('<HH', packed, pos)
        pos += 4
        require(0 < count <= 8192 and pos+size <= len(packed), "wrong preview block")
        rgb.extend(lzo1x(packed[pos:pos+size], count))
        pos += size
    require(len(rgb) == width*height*3 and any(rgb), "empty or truncated preview")
    map_width = int(src['Map']['Size'].split(',')[2])
    expected_red = set()
    for value in src['Waypoints'].values() if 'Waypoints' in src else ():
        y, x = divmod(int(value), 1000)
        u, v = x-y+map_width-1-(2*left-1), (x+y-map_width-1)//2-(top-4)
        expected_red.update(y*width+x for y in range(max(v-2, 0), min(v+2, height))
                            for x in range(max(u-2, 0), min(u+2, width)))
    red = {i for i in range(width*height) if rgb[i*3:i*3+3] == bytes([240, 0, 0])}
    require(red == expected_red, "wrong 4x4 preview start markers")


def verify(d, ini, tiles, artifact, *, joined=False):
    from VerifyJunctions import native_catalog
    from VerifyWater import connected
    _, decoded = map_cells(artifact)
    data = [tuple(map(int,line.split())) for line in decoded.splitlines()[1:] if not line.startswith("#")]
    actual = {r[:2]:r[2:5] for r in data}
    verify_pipeline(d,actual)
    overlays = {r[:2]:r[8:] for r in data if len(r)>8 and r[8]!=-1}
    source = "roads" if (d/"roads.state").exists() else "cliffs"
    if (d/"supplement/roads.state").is_file():
        source = "supplement/roads"
    structural = state(d,source)
    require(actual == {p:c[:3] for p,c in final_surface(d,structural).items()}, f"{d}: wrong YRM cells")
    end = "bridge-condition" if (d/"bridge-condition.state").exists() else "nature"
    require(overlays == read_layers(d,end), "wrong final YRM overlay data")
    require(structural_overlays(d, overlays) == read_layers(d,source), "unaccounted bridge overlay change")
    src = configparser.ConfigParser(interpolation=None)
    src.read(artifact,encoding="utf-8-sig")
    verify_export(artifact, src)
    objects = {(int(k)%1000,int(k)//1000):v for k,v in src.items("Terrain")} if "Terrain" in src else {}
    trees = {point(row):row["object"] for row in rows(d,"nature") if row["kind"]=="tree"}
    pillars = {point(row):"TIBTRE01" for row in rows(d,"minerals") if row["kind"]=="pillar"}
    require(objects == trees | pillars and not objects.keys() & overlays.keys(), "YRM object ownership mismatch")
    from VerifyStartRelations import check_breaks, check_exits
    check_breaks(d)
    check_exits(d,ini,artifact)
    bases = rows(d,"starting-areas")
    require(int(src["Header"]["NumberStartingPoints"]) == len(bases) == int(src["Basic"]["MaxPlayer"]), "player count")
    plots = defaultdict(set)
    if bases:
        for k,v in src.items("MapGeneratorPlayerRegions"):
            if k.startswith("start"):
                continue
            a,x,y,length = map(int,v.split(","))
            plots[a].update((x,j) for j in range(y,y+length))
    streets = ("PavedRoads","PavedRoadEnds","DirtRoadJunction","DirtRoadStraight","DirtRoadCurve")
    roads = {i:name for name in streets for i in theater_tiles(ini,name)}
    paints = tuple(name for t in ("Rough","Sand","Green","Pave")
                   for name in (t+"Tile","ClearTo"+t+"Lat"))
    cover = {i for name in paints for i in theater_tiles(ini,name)}
    read = native_catalog(ini,tiles,("WaterSet",*streets,*paints))
    road_plots = Counter()
    claimed = set()
    for r in bases:
        a,x,y = int(r["player"]),*point(r)
        require(int(src["Waypoints"][str(a)]) == x+1000*y and
                src["Header"]["Waypoint"+str(a+1)] == f"{(y-x+512)//2},{(x+y+1)//2}", f"transposed lobby point {a}")
        require(src["MapGeneratorPlayerRegions"][f"Start{a}"] == f"{x},{y},{r['team']}",
                f"wrong lobby team or start {a}")
        area = plots[a]
        require(len(area) == int(r["area"]) and not claimed & area and
                all(actual[q][2] == int(r["level"]) for q in area), f"incorrect player area {a}")
        require(connected(area), f"disconnected starting area {a}")
        radius = math.sqrt(len(area)/(2*math.pi))
        reach = range(-math.floor(radius), math.floor(radius)+1)
        disk = {(x+i,y+j) for i in reach for j in reach if math.hypot(i,j)<=radius}
        blocked = (disk-area) | disk.intersection(objects) | disk.intersection(overlays)
        require(not blocked, f"obstructed starting disk for {a} at {min(blocked, default=None)}")
        if "disk-r2" in r:
            require(int(r["disk-r2"])==int(len(area)/(2*math.pi)) and int(r["disk-limit"])>=len(area),
                    f"incorrect starting disk budget for {a}")
        for q in area:
            tile,sub,z = structural[q][:3]
            if not tile:
                image,frame,after_z = actual[q]
                require(after_z==z and not frame and (not image or image in cover),
                        f"foreign ground in starting surface {a} at {q}")
                if image:
                    dz,land,slope = read(image)[1][frame]
                    require(not dz and not slope and land in (0,11,12,13,14),
                            f"unbuildable starting surface {a} at {q}")
                continue
            require(tile in roads and actual[q] == (tile,sub,z) and q not in overlays and q not in objects,
                    f"changed or obstructed street in starting area {a} at {q}")
            _,land,slope = read(tile)[1][sub]
            require(not slope and land in (0,11,12,13,14), f"non-buildable street at {q}")
            road_plots["trail" if roads[tile].startswith("Dirt") else "highway"] += 1
        claimed.update(area)
        require(all((x+i,y+j) in area and (x+i,y+j) not in objects for i in range(-2,4) for j in range(-2,4)),
                f"occupied start for {a}")
    from VerifyWater import covered_clear, native_water_frames
    hidden = covered_clear(actual, native_water_frames(ini,tiles)[-1](with_paths=True)[2], overlays)
    require(hidden.isdisjoint(claimed), f"cliff covers player land at {sorted(hidden & claimed)[:3]}")
    verify_light_cover(d,src,ini,actual)
    facilities = verify_tech(d,src,actual,objects,overlays,claimed)
    verify_smooth_water(d,ini,actual,read)
    prior = state(d,"hills" if (d/"hills.state").is_file() else
                  "landforms" if (d/"landforms.state").is_file() else "economy")
    touched = set()
    paths = set(theater_tiles(ini,"DirtRoadStraight")) | set(theater_tiles(ini,"DirtRoadCurve"))
    water = theater_tiles(ini,"WaterSet")
    for r in rows(d,"details"):
        x,y = point(r)
        slot,tile,z = (int(r[k]) for k in ("slot","tile","level"))
        reef = r["kind"] == "reef"
        require(slot in ((7,8,14) if reef else (16,33,49,66)), f"unexpected detail {r}")
        require(tile == (water if reef else theater_tiles(ini,"DirtRoadStraight"))[slot-1],"wrong native detail")
        width,frames = read(tile)
        require(len(frames)==int(r["frames"]), f"incomplete image at {(x,y)}")
        near = False
        for sub, (_,terrain,slope) in frames.items():
            p = x+sub%width,y+sub//width
            require(p not in touched and actual[p]==(tile,sub,z) and not slope and
                    prior[p]==(water[8] if reef else 0,0,z,0) and (terrain==15)==reef, f"changed or partial detail at {p}")
            touched.add(p)
            near |= any(prior.get((p[0]+dx,p[1]+dy),(-1,))[0] in paths
                        for dy in range(-3,4) for dx in range(-3+abs(dy),4-abs(dy)))
        require(reef or near, f"mark is detached from the original trail {(x,y)}")
    kinds = {r["field"]:r["kind"] for r in rows(d,"minerals") if r["kind"]!="pillar"}
    for row in rows(d,"minerals"):
        if row["kind"]!="pillar":
            continue
        p = point(row)
        low, high = (27,38) if kinds[row["field"]]=="gems" else (102,121)
        require(all(low <= overlays.get((p[0]+dx,p[1]+dy),(-1,))[0] <= high
                    for dx in (-1,0,1) for dy in (-1,0,1) if dx or dy), f"invalid pillar at {p}")
    bounds = local_bounds(artifact.parent)
    prices = Counter()
    for r in rows(d,"minerals"):
        pos = point(r)
        require(pos not in hidden and inside_local_size(pos,actual[pos][2],0,bounds),
                f"mineral or pillar behind a cliff or outside LocalSize at {pos}")
        if r["kind"]=="pillar":
            continue
        p=point(r)
        n=sum(27<=k<=38 or 102<=k<=121 for dx in (-1,0,1) for dy in (-1,0,1)
              for k in [overlays.get((p[0]+dx,p[1]+dy),(-1,))[0]])
        frame = (0,0,1,3,4,6,7,8,10,11)[n]
        require(overlays[p][1]==frame,f"wrong smoothing at {p}")
        prices[r["field"]] += frame*(50 if r["kind"]=="gems" else 25)
    require(all(int(r["value"]) == prices[r["field"]] for r in rows(d,"minerals")), "field values do not match YRM")
    if (d/"mineral-mix.tsv").exists():
        gold = sum(25*data for tile,data in overlays.values() if 102<=tile<=121)
        gems = sum(50*data for tile,data in overlays.values() if 27<=tile<=38)
        mix, = rows(d,"mineral-mix")
        authored = layout_fields(d,prices)
        require(gold+gems==sum(prices.values()) and (authored or 4*gems<=7*gold) and
                (gold,gems,7*gold//4)==tuple(int(mix[k]) for k in ("gold","gems","gem-limit")),
                f"YRM gem/gold ratio or physical totals disagree {gems}/{gold}")
    verify_home_offers(d, prices)
    verify_access(d,ini,tiles,artifact,bases,facilities,prices,actual,joined)
    print(f"PASS {d} {len(bases)} players, {len(prices)} fields, {len(pillars)} pillars, {len(trees)} trees, {len(touched)} decorative frames, "
          f"{road_plots['trail']} trail and {road_plots['highway']} highway cells in starting plots")


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cases",nargs="+",type=Path)
    parser.add_argument("--ini",type=Path,required=True)
    parser.add_argument("--tiles",type=Path,required=True)
    args=parser.parse_args()
    for case in args.cases:
        verify(case/"stages" if (case/"stages").exists() else case,args.ini,args.tiles,case/"map.yrm")
