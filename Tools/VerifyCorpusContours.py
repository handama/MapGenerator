"""Verify every exported physical join and quantify catalogue coverage on unique hand maps."""
import argparse
from collections import Counter, defaultdict
import itertools
import json
from pathlib import Path

from AnalyzeTerrainMetrics import build_tilesets, read_ini


def longest_straight(points, closed):
    # A half-cell is exactly representable. Keep integer directions until
    # the comparison to six cells so a diagonal is not measured in pieces.
    import math
    vectors = []
    for a,b in zip(points,points[1:]):
        dx,dy = (round(2*(v-u)) for u,v in zip(a,b))
        unit = math.gcd(dx,dy)
        if unit:
            vectors.append(((dx//unit,dy//unit), dx, dy))
    runs = [(key, list(group)) for key,group in itertools.groupby(vectors,lambda v:v[0])]
    if closed and len(runs)>1 and runs[0][0]==runs[-1][0]:
        runs[0][1].extend(runs.pop()[1])
    return max((math.hypot(sum(v[1] for v in group),sum(v[2] for v in group))*.5
                for _,group in runs),default=0)


def verify(output, assets):
    paths=output/"paths"
    rows=json.loads((paths/"index.json").read_bytes())
    maps={r["path"].casefold():r for r in json.loads((output/"manifest.json").read_bytes())["maps"]}
    sets={th:build_tilesets(read_ini(assets/"ini"/file)) for th,file in
          (("temperate","temperatmd.ini"),("snow","snowmd.ini"))}
    placements={k:Counter() for k in ("valid","rejected","incomplete")}
    integrity=Counter()
    special=defaultdict(Counter)
    shore_slots=defaultdict(Counter)
    coverage=Counter()
    for row in rows:
        if row["status"]!="ok":
            raise ValueError(f"Input was not extracted: {row['path']}")
        doc=json.loads((paths/row["file"]).read_bytes())
        th=row["theater"]
        if doc["theater"]!=th:
            raise ValueError(f"Wrong theater: {row['path']}")
        unique=row["group"]=="hand" and maps[row["path"].casefold()]["unique"]
        if unique:
            cov=doc["coverage"]
            weight=maps[row["path"].casefold()]["weight"]
            for k in placements:
                placements[k][th]+=sum(cov[k+"_by_tile"].values())
            # These are observed subcells: this catalogue does not supply
            # full oriented coast/cliff endpoint semantics for these sets.
            for s in sets[th]:
                name=s["setname"]
                if name in ("Rubble Cliffs","Grass Rubble Cliffs","Grass Water Caves A",
                            "Snow Water Caves A","Ice Crevas","Ice Cliff Patches"):
                    count=sum(cov["input_cells_by_tile"].get(str(tile),0)
                              for tile in range(s["base"],s["base"]+s["count"]))
                    entry=special[f"{th}: {name}"]
                    entry["cells"]+=count
                    entry["maps"]+=bool(count)
                if th=="snow" and name=="Ice Water Cliffs":
                    count=cov["input_cells_by_tile"].get(str(s["base"]+9),0)
                    entry=special["snow: WClifx10"]
                    entry["cells"]+=count
                    entry["maps"]+=bool(count)
        for chain in doc["chains"]:
            points,parts=chain["points"],chain["pieces"]
            assert parts and parts[0]["first"]==0 and parts[-1]["last"]==len(points)-1
            assert all(2*v==int(2*v) for point in points for v in point)
            assert not chain["closed"] or points[0]==points[-1]
            integrity["chains"]+=1
            for a,b in zip(parts,parts[1:]+(parts[:1] if chain["closed"] else [])):
                assert points[a["last"]]==points[b["first"]]
                assert (a["exit"][0]^2)==b["enter"][0] and a["exit"][1:]==b["enter"][1:]
                integrity["verified_joins"]+=1
            for part in parts:
                assert 0 <= part["first"] < part["last"] < len(points)
                integrity["observations"]+=1
                if part["kind"]=="ramp":
                    integrity["ramp_spans"]+=1
                if part["kind"]!="shore":
                    continue
                if unique:
                    shore_slots[part["slot"]]["raw"]+=1
                    shore_slots[part["slot"]]["weighted"]+=weight
                if (part["enter"][0]^2)==part["exit"][0]:
                    lateral_axis=0 if part["exit"][0]%2==0 else 1
                    if points[part["first"]][lateral_axis]!=points[part["last"]][lateral_axis]:
                        integrity["same_heading_offset_occurrences"]+=1
            if unique and chain["kind"]=="shore" and longest_straight(points,chain["closed"])>6:
                coverage["unique_hand_shore_chains_over_six"]+=1
    result={"source_count":len(rows),"failed":0,"integrity":integrity,
            "unique_hand_placements":placements,"special_source_subcells":special,
            "unique_hand_shore_slots":dict(sorted(shore_slots.items())),**coverage}
    (output/"paths-coverage.json").write_text(json.dumps(result,ensure_ascii=False,indent=1),encoding="utf8")
    print(f"{len(rows)} inputs, {integrity['verified_joins']} joins, {len(shore_slots)} ordinary shore slots")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    parser.add_argument("--assets",type=Path,required=True)
    args=parser.parse_args()
    verify(args.output,args.assets)
