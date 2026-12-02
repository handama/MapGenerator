"""Measure ordinary shore choices on validated native port chains (no map writes).

Each chain is oriented with water on its right. Endpoints use map cells, not
isometric screen pixels. Leave other materials and broken chains as boundaries:
neither a decision nor a motif may look through an unobserved neighbour.
"""
import argparse
from collections import Counter, defaultdict
from dataclasses import dataclass
import gzip
import json
import math
from pathlib import Path


DIR = ((0, -1), (1, 0), (0, 1), (-1, 0))
SHIFTS = {"waterward", "landward"}
CORNERS = {"turn_water", "turn_land"}
ACTIONS = ("straight", "offset", "two_corner_offset", "corner", "corner_unresolved")
LONG_OFFSETS = {41, 42}  # Measured individually; their generation frequency is held fixed.


def water_direction(port):
    # Same side convention as ShoreWaterFaces in MapGenConnectionAudit.cpp.
    direction, side = port[:2]
    if direction % 2:
        return 2 if side == 1 else 0
    return 1 if side == 1 else 3


@dataclass
class Piece:
    slot: int
    tile: int
    x: int
    y: int
    start: tuple
    end: tuple
    category: str
    length: float
    advance: float
    lateral: float


def normalize(block, points):
    """Native port numbering can follow either sense on a ring or open chain."""
    reverse = water_direction(block[0]["enter"]) != (((block[0]["enter"][0] ^ 2) + 1) % 4)
    result = []
    for raw in (reversed(block) if reverse else block):
        entry, leave = (raw["exit"], raw["enter"]) if reverse else (raw["enter"], raw["exit"])
        a, b = (raw["last"], raw["first"]) if reverse else (raw["first"], raw["last"])
        start, end = tuple(points[a]), tuple(points[b])
        heading = entry[0] ^ 2
        water = water_direction(entry)
        if water != (heading + 1) % 4:
            raise ValueError(f"inconsistent wet side near {start}")
        dx, dy = end[0] - start[0], end[1] - start[1]
        fx, fy = DIR[heading]
        wx, wy = DIR[water]
        along, across = dx * fx + dy * fy, dx * wx + dy * wy
        if leave[0] == heading:
            category = ("waterward" if across > 0 else "landward") if across else "straight"
        elif (leave[0] - heading) % 4 in (1, 3):
            category = "turn_water" if leave[0] == water else "turn_land"
        else:
            raise ValueError(f"unexpected reversing shore slot {raw['slot']} near {start}")
        result.append(Piece(raw['slot'], raw['tile'], raw['x'], raw['y'], start, end, category,
                            math.hypot(dx, dy), along, across))
    return result


def shore_blocks(chain):
    """Break at other materials and the independently measured long offsets."""
    pieces, points = chain["pieces"], chain["points"]
    if not pieces:
        return
    closed = chain["closed"]
    if closed:
        cut = next((i for i, p in enumerate(pieces) if p["kind"] != "shore" or p["slot"] in LONG_OFFSETS), None)
        if cut is not None:
            pieces = pieces[cut:] + pieces[:cut]
            closed = False
    block = []
    for p in pieces:
        if p["kind"] == "shore" and p["slot"] not in LONG_OFFSETS:
            block.append(p)
        elif block:
            yield normalize(block, points), False
            block = []
    if block:
        yield normalize(block, points), closed


def quantiles(hist):
    total = sum(hist.values())
    if not total:
        return None
    ordered = sorted((float(k), v) for k, v in hist.items())
    result = []
    for fraction in (.25, .50, .75, .90):
        current = 0
        for value, n in ordered:
            current += n
            if current >= total * fraction:
                result.append(round(value, 2))
                break
    return result


def observe(pieces, closed, stat, examples):
    """Estimate decisions *at actual joints*. Do not invent joints inside wide art."""
    n = len(pieces)
    if not n:
        return
    def at(index):
        if closed or 0 <= index < n:
            return pieces[index % n]
        return None

    def example(kind, p, q=None, size=0):
        if kind not in examples or size > examples[kind]["size"]:
            examples[kind] = dict(x=p.x, y=p.y, slot=p.slot, start=list(p.start),
                                  end=list((q or p).end), size=size)

    def walk_straights(index, direction):
        # The next change is itself excluded. An open end censors the sample.
        distance = 0
        for step in range(1, n):
            p = at(index + direction * step)
            if p is None or p.category != "straight":
                return p, distance
            distance += p.length
        return None, distance

    # Record the statistics of consecutive offsets, including across the seam,
    # without letting a turn change the meaning of their wet-side displacement.
    cumulative = []
    length = 0
    offset_positions = []
    for i, p in enumerate(pieces):
        cumulative.append(length)
        if p.category in SHIFTS:
            offset_positions.append(i)
        length += p.length
    for prev, nxt in zip(offset_positions, offset_positions[1:]):
        stat["offset_interval"][round(cumulative[nxt] - cumulative[prev], 1)] += 1
    if closed and offset_positions:
        distance = length + cumulative[offset_positions[0]] - cumulative[offset_positions[-1]]
        stat["offset_interval"][round(distance, 1)] += 1

    for i, p in enumerate(pieces):
        cat = p.category
        stat["events"][cat] += 1
        stat["lengths"][cat] += p.length
        stat["slots"][p.slot] += 1
        stat["slot_lengths"][p.slot] += p.length
        example(cat, p)
        if cat in SHIFTS:
            stat["lateral"][abs(p.lateral)] += 1
            q, gap = walk_straights(i, 1)
            if q and q.category in SHIFTS:
                pattern = "repeat" if cat == q.category else "return"
                stat["offset_pairs"][pattern] += 1
                stat["offset_pair_gap_" + pattern][round(gap, 1)] += 1
        if cat in CORNERS:
            q, gap = walk_straights(i, 1)
            if q and q.category in CORNERS:
                pat = "opposed" if q.category != cat else "same"
                stat["corner_pair_gap_" + pat][round(gap, 1)] += 1
                if gap <= 3:
                    stat["short_corner_pairs"][pat] += 1
                    example("two_corner_offset" if pat == "opposed" else "square_head", p, q, gap)
            prev, arm1 = walk_straights(i, -1)
            if prev and q and arm1 >= 8 and gap >= 8:
                stat["long_arm_corner"]["count"] += 1
                example("long_arm_corner", p, size=min(arm1, gap))
            if prev and prev.category in CORNERS and q and q.category in CORNERS and arm1 <= 3 and gap <= 3:
                stat["three_corner_clusters"]["count"] += 1
            if prev and q and not (prev.category in CORNERS and arm1 <= 3) and not (q.category in CORNERS and gap <= 3):
                stat["isolated_corners"]["count"] += 1
        if cat != "straight":
            continue
        # Find the start of this run, at most six cells back. Longer runs and
        # starts hidden by a bad join cannot contribute a 1..6-cell decision.
        distance = p.length
        earlier = None
        for step in range(1, n):
            earlier = at(i-step)
            if earlier is None or earlier.category != "straight" or distance > 6:
                break
            distance += earlier.length
        q = at(i+1)
        if not q or not earlier or earlier.category == "straight" or not 1 <= distance <= 6:
            continue
        if q.category == "straight":
            action = "straight"
        elif q.category in SHIFTS:
            action = "offset"
        else:
            following, gap = walk_straights(i+1, 1)
            if following and following.category in CORNERS and following.category != q.category and gap <= 3:
                action = "two_corner_offset"
            else:
                action = "corner_unresolved" if following is None and gap <= 3 else "corner"
        stat[f"decide_{int(distance)}"][action] += 1


def add_stats(target, source, weight):
    for key, values in source.items():
        for label, value in values.items():
            target[key][label] += value * weight


def rates(s):
    counts = s["events"]
    n = sum(counts.values())
    length = sum(s["lengths"].values())
    def rate(value, denom):
        return round(100 * value / denom, 2) if denom else None
    offsets = sum(counts[k] for k in SHIFTS)
    corners = sum(counts[k] for k in CORNERS)
    return dict(pieces=n, length=round(length, 2), offset_percent=rate(offsets, n),
                corner_percent=rate(corners, n), offsets_per100=rate(offsets, length),
                corners_per100=rate(corners, length), offset_gap_quartiles=quantiles(s["offset_interval"]),
                return_gap_quartiles=quantiles(s["offset_pair_gap_return"]),
                repeat_gap_quartiles=quantiles(s["offset_pair_gap_repeat"]))


def path_key(path):
    return str(Path(path).resolve()).replace('\\', '/').casefold()


def read_json(path):
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt", encoding="utf-8-sig") as stream:
        return json.load(stream)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="folder containing manifest.json and paths/index.json")
    args = parser.parse_args()
    root = args.root
    manifest = read_json(root / "manifest.json")["maps"]
    exports = read_json(root / "paths/index.json")
    exports = exports if isinstance(exports, list) else exports["maps"]
    lookup = {path_key(row["path"]): row for row in manifest}
    expected = {k for k,row in lookup.items() if row["unique"]}
    seen_hand = {path_key(row["path"]) for row in exports if row["group"] == "hand"}
    missing = expected - seen_hand
    if missing:
        raise ValueError(f"paths/index.json is missing {len(missing)} independent hand terrains")
    if len({path_key(row["path"]) for row in exports}) != len(exports):
        raise ValueError("duplicate source path in contour index")
    sums = defaultdict(lambda: defaultdict(Counter))
    samples = defaultdict(list)
    details, failures = [], []
    for entry in exports:
        source = entry["path"]
        generated = entry["group"] == "generated"
        row = {} if generated else lookup[path_key(source)]
        if not generated and not row["unique"]:
            continue
        if entry["status"] != "ok":
            failures.append(entry)
            continue
        data = read_json(root / "paths" / entry["file"])
        stat, examples = defaultdict(Counter), {}
        coverage = data["coverage"]
        for label in ("valid", "rejected", "incomplete"):
            stat["native_coverage"][label] = sum(coverage[label+"_by_tile"].values())
        stat["native_diagnostics"].update(coverage["hard_diagnostics"])
        for chain in data["chains"]:
            domain = chain["kind"]
            # Occurrences and lengths within each contour view. A wet cliff
            # can describe both a bank and a wall, so keep these views separate.
            pts = chain["points"]
            for p in chain["pieces"]:
                a,b = p["first"],p["last"]
                role_slot = f"{p['kind']}/{p['slot']}"
                span = sum(math.dist(pts[j],pts[j+1]) for j in range(a,b))
                stat["paths_"+domain+"_slots"][role_slot] += 1
                stat["paths_"+domain+"_lengths"][role_slot] += span
                if domain == "shore" and p["kind"] == "shore" and p["slot"] in LONG_OFFSETS:
                    stat["slots"][p["slot"]] += 1
                    stat["slot_lengths"][p["slot"]] += span
            if chain["kind"] == "shore":
                for pieces, closed in shore_blocks(chain):
                    observe(pieces, closed, stat, examples)
        theater = data["theater"]
        author, weight = row.get("author", ""), row.get("weight", 1)
        groups = {"generated": 1} if generated else {
            "weighted": weight, "unweighted": 1, str(theater): weight,
            "priority" if weight == 3 else "other": 1}
        if not generated and weight == 3:
            for name in row.get("authors", []):
                if name.casefold() in {"gooey_106","yugram","handama"}:
                    groups[name] = 1
        for slot in list(stat["slots"]):
            stat["slot_maps"][slot] = 1
        for slot in stat["paths_cliff_slots"]:
            stat["paths_cliff_maps"][slot] = 1
        metrics = rates(stat)
        for group, w in groups.items():
            add_stats(sums[group], stat, w)
            samples[group].append((metrics, w))
        details.append(dict(path=source, theater=theater, author=author, weight=weight,
                            generated=generated, rates=metrics, counts=stat, examples=examples))
    result = {}
    for group, s in sums.items():
        vals = samples[group]
        percentiles = {}
        for metric in ("offset_percent", "corner_percent", "offsets_per100", "corners_per100"):
            hist = Counter()
            for sample, weight in vals:
                if sample[metric] is not None:
                    hist[sample[metric]] += weight
            percentiles[metric] = quantiles(hist)
        result[group] = dict(maps=len(vals), maps_with_shore=sum(x['pieces'] > 0 for x,_ in vals),
                             map_weight=sum(w for _,w in vals), rates=rates(s),
                             per_map_quartiles=percentiles, counts=s)
    out = root / "shore-rhythm.json"
    out.write_text(json.dumps(dict(groups=result, maps=details, failures=failures),
                              ensure_ascii=False, separators=(',',':')), encoding="utf-8")
    print(f"{len(details)} maps, groups: {list(result)}")


if __name__ == "__main__":
    main()
