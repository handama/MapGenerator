"""Measure exact directed runs of exported shore and cliff ports in map cells."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path


def runs(path):
    points = path['points']
    if path['closed'] and points and points[-1] != points[0]:
        points = points + [points[0]]
    segments = []
    materials=[path.get("kind","unknown")]*(len(points)-1)
    for part in path.get("pieces",[]):
        materials[part["first"]:part["last"]]=[part["kind"]]*(part["last"]-part["first"])
    for ramp in path.get("ramp_spans",[]):
        materials[ramp["first"]:ramp["last"]]=["ramp"]*(ramp["last"]-ramp["first"])
    for i,(a,b) in enumerate(zip(points,points[1:])):
        dx, dy = round(2*(b[0]-a[0])), round(2*(b[1]-a[1]))
        gcd = math.gcd(dx, dy)
        if not gcd:
            continue
        key = (dx//gcd, dy//gcd)
        length = math.hypot(dx, dy)/2
        if segments and segments[-1]['direction'] == key:
            segments[-1]['length'] += length
            segments[-1]['end'] = b
            segments[-1]['materials'].add(materials[i])
        else:
            segments.append(dict(direction=key, length=length, start=a, end=b,materials={materials[i]}))
    if path['closed'] and len(segments) > 1 and segments[0]['direction'] == segments[-1]['direction']:
        segments[0]['length'] += segments[-1]['length']
        segments[0]['start'] = segments[-1]['start']
        segments[0]['materials'].update(segments[-1]['materials'])
        segments.pop()
    for run in segments:
        run["materials"]=sorted(run["materials"])
    return segments


def directed_summary(paths):
    """Whole native half-grid direction runs, including both ramp flanks and tread."""
    result={}
    for kind in ("shore","cliff"):
        histogram=Counter()
        material=Counter()
        over=[]
        longest=0.
        for chain,path in enumerate(paths):
            if path["kind"]!=kind:
                continue
            for row in runs(path):
                length=row["length"]
                longest=max(longest,length)
                histogram[f"{length:.3f}"]+=1
                if length>6+1e-8:
                    material["+".join(row["materials"])]+=1
                    over.append(dict(chain=chain,**row))
        result[kind]=dict(maximum=longest,total_runs=sum(histogram.values()),over_six=len(over),
                          length_histogram=histogram,over_six_materials=material,
                          violations=sorted(over,key=lambda r:-r["length"]))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('paths', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    doc = json.loads(args.paths.read_text(encoding='utf-8-sig'))
    paths = doc['chains'] if isinstance(doc,dict) else doc
    all_runs = [dict(chain=i, datum=p.get('datum',p['pieces'][0]['z'] if p.get('pieces') else None), closed=p['closed'], **run)
                for i,p in enumerate(paths) if p['kind']=='shore' for run in runs(p)]
    violations = sorted((r for r in all_runs if r['length'] > 6+1e-8), key=lambda r: -r['length'])
    report = dict(shore_chains=sum(p['kind']=='shore' for p in paths), runs=len(all_runs),
                  maximum=max((r['length'] for r in all_runs), default=0),
                  violations=len(violations), over_six=violations,directed_runs=directed_summary(paths))
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    for kind,v in report["directed_runs"].items():
        print(f"{kind}: runs={v['total_runs']} violations={v['over_six']} maximum={v['maximum']:.3f}")


if __name__ == '__main__':
    main()
