"""Exercise the independent CLI with frozen height fields and seeded noise."""

import argparse
from collections import Counter
import configparser
import csv
import json
import math
from pathlib import Path
import subprocess
import sys

from VerifyCurveArchitecture import verify_curve_architecture


def write_fixture(path, width, height, elevation):
    with path.open("w", encoding="ascii") as out:
        print(width, height, file=out)
        for y in range(width + height):
            for x in range(width + height):
                if abs(x - y) < width and width < x + y <= width + 2 * height:
                    level = elevation(x, y)
                    if level:
                        print(x, y, level, file=out)


def layers(x, y):
    if 108 <= x < 119 and 105 <= y < 116:
        return 8
    if 92 <= x < 102 and 91 <= y < 102:
        return 0
    return 4 if 84 <= x < 128 and 83 <= y < 127 else 0


def adjacent(x, y):
    left = 60 <= x < 73 and 72 <= y < 84
    right = 79 <= x < 93 and 73 <= y < 85
    return 4 if left or right else 0


def run(command):
    return subprocess.run(command, encoding="utf-8", errors="replace", stdout=subprocess.PIPE, stderr=subprocess.STDOUT)


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def check_output(args, artifact, report, *flags):
    return run([sys.executable, args.checker, artifact, "--report", report,
                "--ini-dir", args.ini.parent, "--tile-dir", args.tiles, *flags])


def footprint(state):
    lines = state.read_text(encoding="ascii").splitlines()
    return [tuple(map(int, line.split())) for line in lines[1:]]


def theater_tiles(ini_path, name):
    ini = configparser.ConfigParser(interpolation=None, strict=False, inline_comment_prefixes=(";",))
    ini.read(ini_path, encoding="latin-1")
    tile_set = ini.getint("General", name)
    counts = {int(section[7:]): ini.getint(section, "TilesInSet", fallback=0)
              for section in ini.sections() if section.lower().startswith("tileset")}
    base = sum(count for index, count in counts.items() if index < tile_set)
    return range(base, base + counts[tile_set])


def check_stage_order(directory, ini_path, has_ramps, has_water=False):
    ramp_status = "done" if has_ramps else "skipped"
    water_status = "done" if has_water else "skipped"
    bridge_status = "done" if (directory / "confirmed-water-bridges.tsv").exists() else "skipped"
    key_status = "done" if has_ramps or bridge_status == "done" else "skipped"
    expected = [
        "stage\tstatus", "parameters\tdone", f"water-plan\t{water_status}", "plan-guides\tdone",
        "finalize-guides\tdone", "region-levels\tdone", "road-plan\tunimplemented", f"plan-ramps\t{ramp_status}",
        f"plan-water-bridges\t{bridge_status}", "confirm-structure\tdone", f"stage-key-terrain\t{key_status}", "solve-contours\tdone",
        "commit-structure\tdone", "decoration\tunimplemented", f"check-ramp-landings\t{ramp_status}",
        "export-yrm\tdone", "readback-yrm\tdone", "publish-yrm\tdone",
    ]
    trace = (directory / "pipeline.tsv").read_text(encoding="ascii").splitlines()
    require(trace == expected, f"{directory.name}: unexpected stage order {trace}")
    paved = footprint(directory / "cliffs.state")
    for phase in ("plan-ramps", "plan-water-bridges"):
        unfilled = footprint(directory / f"{phase}-unfilled.state")
        require(unfilled and [row[:2] for row in unfilled] == [row[:2] for row in paved],
                f"{phase}: unfilled snapshot has the wrong map domain")
        require(all(not any(row[2:]) for row in unfilled), f"{phase}: map already has placed terrain")
    with (directory / "paving-owners.tsv").open(encoding="utf-8") as source:
        expected_projections = {row["contour"] for row in csv.DictReader(source, delimiter="\t")
                                if row["structure"] in ("cliff", "shore")}
    with (directory / "paving-retries.tsv").open(encoding="utf-8") as source:
        actual_projections = {row["contour"] for row in csv.DictReader(source, delimiter="\t")
                              if row["action"] == "project-native-arc"}
    require(expected_projections <= actual_projections,
            f"{directory.name}: native layer projection missing for {expected_projections - actual_projections}")
    if not has_ramps:
        return

    planned = footprint(directory / "height.state")
    staged = footprint(directory / "ramp-stamps.state")
    require(len(planned) == len(staged) == len(paved), "staging changed the map domain")
    require(all(tile == 0 and sub == 0 and slope == 0 for _, _, tile, sub, _, slope in planned),
            "elevation plan already contains native tiles")
    cliff_tiles = theater_tiles(ini_path, "CliffSet")
    require(all(tile not in cliff_tiles for _, _, tile, _, _, _ in staged),
            "ordinary cliff frames appeared during key terrain staging")
    require(any(tile in cliff_tiles for _, _, tile, _, _, _ in paved), "ordinary cliff frames were not added")
    frames = [(key, final) for key, final in zip(staged, paved) if any(key[2:])]
    require(any(key[2] > 0 for key, _ in frames), "no native ramp frames before cliff solving")
    require(any(key[5] for key, _ in frames), "ramp draft has no graded treads")
    require(all(key == final for key, final in frames), "ordinary cliff placement rewrote a ramp frame")
    rows = (directory / "paving-owners.tsv").read_text(encoding="ascii").splitlines()[1:]
    owners = {}
    for line in rows:
        x, y, contour, kind, tile, sub = line.split()
        at = (int(x), int(y))
        require(at not in owners and int(contour) >= 0 and kind in ("cliff", "ramp", "shore", "water-bridge"),
                f"invalid owner at {at}")
        owners[at] = int(tile), int(sub)
    owned_tiles = (owners.keys() if has_water else {(x, y) for x, y, tile, _, _, _ in paved if tile})
    require(all(owners.get((x, y)) == (tile, sub) for x, y, tile, sub, _, _ in paved if (x, y) in owned_tiles),
            "a paved cell has no matching contour ownership record")


def contour_types(path):
    records = path.read_text(encoding="ascii").splitlines()
    types = Counter()
    contour = None
    offsets = [(0, 0), (1, 0), (1, 1), (0, 1)]

    def record(rim):
        if rim is None:
            return
        low, closed, points = rim
        if closed:
            area = sum(x * v - u * y for (x, y), (u, v) in zip(points, points[1:] + points[:1]))
            types[low, "hole" if area < 0 else "outer"] += 1
        else:
            types[low, "open"] += 1

    for line in records:
        if line.startswith("contour "):
            record(contour)
            _, _, low, closed, _ = line.split()
            contour = (int(low), bool(int(closed)), [])
        else:
            x, y, direction = map(int, line.split())
            ox, oy = offsets[direction]
            contour[2].append((x + ox, y + oy))
    record(contour)
    return types


def rejected_joints(args):
    base = theater_tiles(args.ini, "CliffSet").start
    flat = footprint(args.out / "flat" / "cliffs.state")
    cases = {
        "c39-disconnected-row": {(64, 64): (39, 4), (65, 64): (39, 4), (66, 64): (39, 4)},
        "c14-incompatible-successor": {(64, 64): (14, 0), (64, 63): (26, 4)},
    }
    for name, edits in cases.items():
        directory = args.out / name
        directory.mkdir(parents=True, exist_ok=True)
        state, report = directory / "map.state", directory / "audit.json"
        with state.open("w", encoding="ascii") as out:
            print("64 64 0", file=out)
            for x, y, tile, sub, level, slope in flat:
                if (x, y) in edits:
                    slot, level = edits[x, y]
                    tile = base + slot - 1
                print(x, y, tile, sub, level, slope, file=out)
        checked = check_output(args, state, report)
        require(checked.returncode == 1, f"{name}: checker result: {checked.stdout}")
        issues = json.loads(report.read_text(encoding="utf-8"))["issues"]
        require(any(i["hard"] and i["code"] == "cliff_port" and (i["x"], i["y"]) == (64, 64) for i in issues),
                f"{name}: checker did not identify the incompatible port")
        print(f"PASS {name}")


def generated_noise(args):
    root = args.out / "noise-and-tiers"
    root.mkdir(parents=True, exist_ok=True)
    shared = [args.cli.resolve(), "--ini", args.ini, "--tiles", args.tiles,
              "--width", "200", "--height", "200", "--cliffs", "100"]
    seed = "2829013388"
    plain = root / "plain.yrm"
    generated = run(shared + ["--seed", seed, "--out", plain, "--stages", root])
    require(generated.returncode == 0, generated.stdout)
    types = contour_types(root / "contours.txt")
    require(all(types[datum, "outer"] > 0 for datum in (0, 4, 8)), f"expected three nested tiers, got {types}")
    print("PASS noise-and-tiers")

    gui = root / "gui.yrm"
    generated = run(shared + ["--user-seed", seed, "--out", root, "--label", "gui", "--progress",
                              "--land", "archipelago", "--theater", "snow", "--players", "8",
                              "--water", "0", "--highways", "80", "--roads", "70", "--slopes", "60"])
    require(generated.returncode == 0 and "PROGRESS 100" in generated.stdout
            and "OUT " in generated.stdout and "RESULT ok terrain=inland" in generated.stdout, generated.stdout)
    require(plain.read_bytes() == gui.read_bytes(), "unsupported GUI options changed the exported map")
    print("PASS gui-parameter-compatibility")


def contour_edges(path):
    result = {}
    for line in path.read_text(encoding="ascii").splitlines():
        fields = line.split()
        if fields[0] == "contour":
            edges = result[int(fields[1])] = []
        else:
            edges.append(tuple(map(int, fields)))
    return result


def wave_deviation(directory, name="contours.txt"):
    guides = contour_edges(directory / "guides.txt")
    outer = max(guides, key=lambda i: len(guides[i]))
    actual = contour_edges(directory / name)[outer]
    excursion = []
    for side in range(4):
        # This fixture has one rectangular outer rim. Compare corresponding
        # stations along each of its four sides before smoothing over 10 cells.
        along = side % 2
        reference = {}
        for edge in guides[outer]:
            if edge[2] == side:
                reference.setdefault(edge[along], []).append(edge[1 - along])
        positions = {}
        for edge in actual:
            station, depth = edge[along], edge[1 - along]
            if edge[2] == side and station in reference:
                # A shaped shoulder can pass the same station twice.
                # Match the nearest corresponding depth in the guide.
                positions.setdefault(station, []).extend(depth - prior for prior in reference[station])
        offsets = [min(positions[station], key=abs) for station in sorted(reference)]
        excursion.extend(abs(sum(offsets[i:i + 10])) / 10 for i in range(len(offsets) - 9))
    return max(excursion)


def paving_wave(args):
    fixture = args.out / "layers" / "input.txt"
    low = args.out / "wave-0"
    deviations = []
    draft_deviations = []
    simple_outer = []
    for wave in (0, 25, 50, 75, 100):
        folder = args.out / f"wave-{wave}"
        artifact = folder / "map.yrm"
        generated = run([args.cli.resolve(), "--ini", args.ini, "--tiles", args.tiles,
                         "--heightfield", fixture, "--seed", "4817", "--terrain-wave", str(wave),
                         "--out", artifact, "--stages", folder])
        require(generated.returncode == 0, generated.stdout)
        check_stage_order(folder, args.ini, has_ramps=False)
        if args.checker:
            checked = check_output(args, artifact, folder / "audit.json")
            require(checked.returncode == 0, checked.stdout)
        for name in ("guides.txt", "confirmed-contours.txt", "height.state"):
            require((low / name).read_bytes() == (folder / name).read_bytes(), f"wave changed the input {name}")
        deviations.append(wave_deviation(folder))
        draft_deviations.append(wave_deviation(folder, "paving-draft-contours.txt"))
        guides = contour_edges(folder / "guides.txt")
        outer = max(guides, key=lambda i: len(guides[i]))
        with (folder / "paving-style.tsv").open(encoding="utf-8") as source:
            rows = csv.DictReader(source, delimiter="\t")
            profile = next(row for row in rows if int(row["contour"]) == outer)
        simple_outer.append((int(profile["straight"]) + int(profile["circular"])) / int(profile["windows"]))
    require(draft_deviations[0] <= 2 and 4 <= draft_deviations[-1] <= 8,
            f"planned shoulders exceeded the wave allowance: {draft_deviations}")
    require(deviations[0] <= 2 and deviations == sorted(deviations) and deviations[-1] >= 4,
            f"expected shallow zero-wave shoulders and increasing 10-cell deviation: {deviations}")
    require(len(set(deviations)) >= 3, f"wave barely changed the 10-cell deviation: {deviations}")
    require(simple_outer[-1] < .5 and simple_outer[2] > simple_outer[3] > simple_outer[4],
            f"expected fewer 10–20-cell straight and circular windows at higher wave: {simple_outer}")
    require((low / "map.yrm").read_bytes() != (args.out / "wave-100" / "map.yrm").read_bytes(),
            "wave did not change the exported paving")
    print(f"PASS fixed-guide-paving-wave (draft deviation {draft_deviations}, "
          f"native deviation {deviations}, simple windows {simple_outer})")


def wave_matrix(args):
    cases = (
        (11, 884559960, 73, 46),
        (40, 1417254823, 96, 76),
        (90, 1490420960, 70, 53),
    )
    for water, seed, connectivity, slopes in cases:
        fixed = ("guides.txt", "height.state", "confirmed-contours.txt", "confirmed-ramps.txt",
                 "shore-guides.txt", "planned-water.tsv")
        baseline = args.out / f"water{water}-wave0"
        wet_at_zero = {}
        for wave in (0, 100):
            directory = args.out / f"water{water}-wave{wave}"
            artifact = directory / "map.yrm"
            generated = run([args.cli.resolve(), "--ini", args.ini, "--tiles", args.tiles,
                             "--width", "200", "--height", "200", "--seed", str(seed), "--cliffs", "100",
                             "--water", str(water), "--connectivity", str(connectivity), "--slopes", str(slopes),
                             "--terrain-wave", str(wave), "--out", artifact, "--stages", directory])
            directory.mkdir(parents=True, exist_ok=True)
            (directory / "generate.log").write_text(generated.stdout, encoding="utf-8")
            require(generated.returncode == 0, generated.stdout)
            check_stage_order(directory, args.ini, has_ramps=True, has_water=True)
            for name in fixed:
                require((directory / name).read_bytes() == (baseline / name).read_bytes(),
                        f"water {water}: wave changed the confirmed input {name}")
            if args.checker:
                checked = check_output(args, artifact, directory / "audit.json")
                require(checked.returncode == 0, checked.stdout)
            with (directory / "paving-wave.tsv").open(encoding="utf-8") as source:
                strengths = {int(row["strength"]) for row in csv.DictReader(source, delimiter="\t")}
            require(strengths == {wave}, f"water {water}: requested wave {wave}, paved with {strengths}")
            dry = contour_edges(directory / "confirmed-contours.txt").keys()
            with (directory / "paving-style.tsv").open(encoding="utf-8") as source:
                shapes = list(csv.DictReader(source, delimiter="\t"))
            rows = [row for row in shapes if int(row["contour"]) in dry]
            shore = [row for row in shapes if int(row["contour"]) not in dry]
            windows = sum(int(row["windows"]) for row in rows)
            simple = sum(int(row["straight"]) + int(row["circular"]) for row in rows)
            require(windows > 0 and (wave != 100 or 2 * simple < windows),
                    f"water {water}, wave {wave}: {simple}/{windows} simple cliff windows")
            with (directory / "paved-water.tsv").open(encoding="utf-8") as source:
                wet = {(int(row["x"]), int(row["y"])): int(row["region"])
                       for row in csv.DictReader(source, delimiter="\t")}
            if wave == 0:
                wet_at_zero = wet
            else:
                delta = sum(wet_at_zero.get(at) != wet.get(at) for at in wet_at_zero.keys() | wet.keys())
                require(delta > 0, f"water {water}: the wave changed no water-boundary cells")
                print(f"PASS water {water}: {delta} cells changed wet status or owner", flush=True)
                if water == 11:
                    lake = {at for at, owner in wet_at_zero.items() if owner == 2}
                    near_lake = []
                    for sample in (baseline, directory):
                        rim = contour_edges(sample / "contours.txt")[19]
                        near_lake.append({(x, y, d) for x, y, d in rim
                                          if any(abs(x-u)+abs(y-v)<=24 for u, v in lake)})
                    require(lake and near_lake[0] and near_lake[0] != near_lake[1],
                            "the original lake-side section of cliff 19 lost its high wave")
            print(f"PASS water {water}, wave {wave}: {simple}/{windows} ({simple / windows:.1%}) simple cliff windows",
                  flush=True)
            shore_windows = sum(int(row["windows"]) for row in shore)
            shore_simple = sum(int(row["straight"]) + int(row["circular"]) for row in shore)
            print(f"water {water}, wave {wave}: {shore_simple}/{shore_windows} simple shore windows", flush=True)


SIDES = ((0, -1), (1, 0), (0, 1), (-1, 0))
SLOPE_CORNERS = (
    (0,0,0,0), (0,1,1,0), (0,0,1,1), (1,0,0,1), (1,1,0,0),
    (0,0,1,0), (0,0,0,1), (1,0,0,0), (0,1,0,0), (0,1,1,1),
    (1,0,1,1), (1,1,0,1), (1,1,1,0), (0,1,2,1), (1,0,1,2),
    (2,1,0,1), (1,2,1,0), (0,1,0,1), (1,0,1,0),
)
EDGE_VERTICES = ((0,1), (1,2), (3,2), (0,3))


def edge_grade(cell, side):
    _, level, slope = cell
    return tuple(level + SLOPE_CORNERS[slope][corner] for corner in EDGE_VERTICES[side])


def labelled(heights, equal_height):
    labels = {}
    sizes = []
    for at, height in heights.items():
        if at in labels:
            continue
        region = len(sizes)
        queue = [at]
        labels[at] = region
        for x, y in queue:
            for dx, dy in SIDES:
                other = x + dx, y + dy
                if other in heights and other not in labels and (not equal_height or heights[other] == height):
                    labels[other] = region
                    queue.append(other)
        sizes.append(len(queue))
    return labels, sizes


def local_bounds(directory):
    ini = configparser.ConfigParser(interpolation=None)
    ini.read(directory / "map.yrm", encoding="ascii")
    _, _, map_width, map_height = map(int, ini["Map"]["Size"].split(","))
    bounds = tuple(map(int, ini["Map"]["LocalSize"].split(",")))
    require(bounds == (3, 5, map_width - 6, map_height - 11), f"editor LocalSize mismatch: {bounds}")
    return map_width, bounds


def inside_local_size(at, level, slope, bounds):
    map_width, (left, top, width, height) = bounds
    x, y = at
    top_edge = map_width + 2 * top + level
    slope_edge = int(bool(slope) and x + y < top_edge + 4)
    return (x - y < 2 * (left + width) - map_width and y - x < map_width - 2 * left
            and top_edge + slope_edge < x + y <= top_edge + slope_edge + 2 * height + 2)


def ramp_graph(directory, other_dry_ground=()):
    rows = footprint(directory / "cliffs.state")
    cells = {(x, y): (tile, height, slope) for x, y, tile, _, height, slope in rows}
    bounds = local_bounds(directory)
    labels, areas = labelled({p: z for p, (tile, z, slope) in cells.items()
                              if not slope and (tile == 0 or p in other_dry_ground)
                              and inside_local_size(p, z, slope, bounds)}, True)
    links = [set() for _ in areas]
    count = 0
    ramps = (directory / "ramps.txt").read_text(encoding="ascii").splitlines()[1:]
    courses = (directory / "ramp-courses.txt").read_text(encoding="ascii").splitlines()[1:]
    require(len(ramps) == len(courses), "missing ramp walking course")
    for line, course in zip(ramps, courses):
        _, datum, _, _, _, hx, hy, lx, ly = map(int, line.split())
        route = [tuple(map(int, xy.split(","))) for xy in course.split()[3:]]
        require(route[0] == (hx, hy) and route[-1] == (lx, ly), f"wrong ramp endpoints: {route}")
        require(cells[hx, hy] == (0, datum + 4, 0) and cells[lx, ly] == (0, datum, 0),
                f"blocked ramp landing at {(hx, hy)} or {(lx, ly)}")
        for p, q in zip(route, route[1:]):
            side = SIDES.index((q[0] - p[0], q[1] - p[1]))
            require(edge_grade(cells[p], side) == edge_grade(cells[q], side ^ 2),
                    f"broken native ramp vertex edge between {p} and {q}")
        if any(not inside_local_size(p, cells[p][1], cells[p][2], bounds) for p in route):
            continue
        a, b = labels[hx, hy], labels[lx, ly]
        links[a].add(b)
        links[b].add(a)
        count += 1
    return count, labels, areas, links


def reached_from(links, start):
    connected = {start}
    queue = [start]
    for region in queue:
        unseen = links[region] - connected
        connected.update(unseen)
        queue.extend(unseen)
    return connected


def ramp_reach(directory):
    count, _, areas, links = ramp_graph(directory)
    seed_region = max(range(len(areas)), key=areas.__getitem__)
    return count, len(reached_from(links, seed_region))


def ramp_lengths(directory):
    lengths = []
    for row in (directory / "confirmed-ramps.txt").read_text(encoding="ascii").splitlines()[1:]:
        _, _, first, last, lanes, *_ = map(int, row.split())
        lengths.append(max(lanes, last - first + 1 - 6))
    return lengths


def verify_main_cliff_access(directory, planned_wet=(), other_dry_ground=()):
    bounds = local_bounds(directory)
    heights = {(x, y): z for x, y, _, _, z, _ in footprint(directory / "height.state")
               if (x, y) not in planned_wet and inside_local_size((x, y), z, 0, bounds)}
    planned, sizes = labelled(heights, True)
    required = set()
    for edges in contour_edges(directory / "confirmed-contours.txt").values():
        for x, y, facing in edges:
            dx, dy = SIDES[facing]
            upper, lower = planned.get((x, y)), planned.get((x + dx, y + dy))
            if upper is not None and lower is not None and min(sizes[upper], sizes[lower]) >= 50:
                required.add((upper, lower))
    _, labels, _, links = ramp_graph(directory, other_dry_ground)
    reported = set()
    if required:
        with (directory / "main-cliff-access.tsv").open(encoding="ascii", newline="") as source:
            for row in csv.DictReader(source, delimiter="\t"):
                upper = (int(row["upper-x"]), int(row["upper-y"]))
                lower = (int(row["lower-x"]), int(row["lower-y"]))
                require(upper in labels and lower in labels and labels[lower] in reached_from(links, labels[upper]),
                        f"main cliff {row['contour']} is impassable from {upper} to {lower}")
                reported.add((planned[upper], planned[lower]))
    require(required == reported, "the ramp plan omitted an approach between major dry regions")
    return len(reported)


def local_size_detour(args):
    root = args.out / "local-size-detour"
    root.mkdir(parents=True, exist_ok=True)
    fixture = root / "heightfield.txt"
    write_fixture(fixture, 112, 112, lambda x, y: 4 if 75 <= x <= 94 and y >= 46 else 0)
    command = [args.cli.resolve(), "--ini", args.ini, "--tiles", args.tiles,
               "--heightfield", fixture, "--seed", "4817", "--terrain-wave", "0", "--slopes", "0"]
    for connectivity, label in ((0, "without-ramps"), (51, "with-ramps")):
        folder = root / label
        generated = run(command + ["--connectivity", str(connectivity), "--out", folder / "map.yrm", "--stages", folder])
        require(generated.returncode == 0, generated.stdout)
        if connectivity:
            require(verify_main_cliff_access(folder) == 2 and ramp_reach(folder) == (2, 3),
                    "each visible side needs its own connection to the plateau")
            if args.checker:
                checked = check_output(args, folder / "map.yrm", folder / "audit.json")
                require(checked.returncode == 0, checked.stdout)
        else:
            bounds = local_bounds(folder)
            flat = {(x, y): z for x, y, tile, _, z, _ in footprint(folder / "cliffs.state") if not z and not tile}
            whole, _ = labelled(flat, True)
            playable, _ = labelled({p: z for p, z in flat.items() if inside_local_size(p, z, 0, bounds)}, True)
            west, east = (58, 110), (124, 75)
            require(whole[west] == whole[east] and playable[west] != playable[east],
                    "fixture needs a dry detour only outside LocalSize")
    print("PASS local-size-detour")


def local_size_region_area(args):
    root = args.out / "local-size-region-area"
    root.mkdir(parents=True, exist_ok=True)
    fixture = root / "heightfield.txt"
    write_fixture(fixture, 112, 112, lambda x, y: 4 if (85 <= x <= 94 and 131 <= y <= 135
                  or 118 <= x <= 124 and 142 <= y <= 148) else 0)
    artifact = root / "map.yrm"
    generated = run([args.cli.resolve(), "--ini", args.ini, "--tiles", args.tiles,
                     "--heightfield", fixture, "--seed", "4817", "--terrain-wave", "0", "--slopes", "0",
                     "--connectivity", "51", "--out", artifact, "--stages", root])
    require(generated.returncode == 0, generated.stdout)
    require(verify_main_cliff_access(root) == 1 and len(ramp_lengths(root)) == 1,
            "the 50-cell plateau must be connected while the 49-cell plateau is optional")
    if args.checker:
        checked = check_output(args, artifact, root / "audit.json")
        require(checked.returncode == 0, checked.stdout)
    print("PASS local-size-region-area")


def nested_ramps(args):
    root = args.out / "ordinary-ramps"
    uses = []
    long_ramps = []
    for connectivity in (0, 25, 50, 51, 75, 100):
        directory = root / str(connectivity)
        output = directory / "map.yrm"
        generated = run([args.cli.resolve(), "--ini", args.ini, "--tiles", args.tiles,
                         "--width", "200", "--height", "200", "--seed", "7", "--cliffs", "100",
                         "--terrain-wave", "50", "--slopes", "80", "--connectivity", str(connectivity),
                         "--out", output, "--stages", directory])
        require(generated.returncode == 0, generated.stdout)
        uses.append(ramp_reach(directory))
        long_ramps.append(sum(length > 10 for length in ramp_lengths(directory)))
        if connectivity > 50:
            require(verify_main_cliff_access(directory) > 1, "the layered fixture has no required cliff access")
        else:
            require(not (directory / "main-cliff-access.tsv").exists(), "main cliff access started at 50 or lower")
    counts, reachable = zip(*uses)
    require(uses[0] == (0, 1) and all(a < b for a, b in zip(counts, counts[1:]))
            and 1 < reachable[1] < reachable[3],
            f"connectivity did not increase the ramp count and accessible ground: {uses}")
    require(long_ramps[:3] == [0, 0, 0] and long_ramps == sorted(long_ramps) and long_ramps[-1] > 0,
            f"long ramp counts should rise only above 50 connectivity: {long_ramps}")
    print(f"PASS ordinary-ramp-connectivity (total {list(counts)}, long {long_ramps})")

    directory = root / "100"
    heights = {(x, y): z for x, y, _, _, z, _ in footprint(directory / "height.state")}
    support, _ = labelled({p: z for p, z in heights.items() if z >= 4}, False)
    peaks, _ = labelled({p: z for p, z in heights.items() if z >= 8}, False)
    owners = {region: support[p] for p, region in peaks.items()}
    require(max(Counter(owners.values()).values(), default=0) >= 2, "expected sibling summits on one base")
    print("PASS sibling-summits")

    longest = 0
    for line in (directory / "confirmed-contours.txt").read_text(encoding="ascii").splitlines():
        if line.startswith("contour "):
            datum = int(line.split()[2])
            length, previous = 0, None
        elif datum >= 4:
            x, y, side = map(int, line.split())
            dx, dy = SIDES[side]
            band = [heights.get((x + step * dx, y + step * dy)) for step in (1, 2, 3)]
            length = (length + 1 if side == previous else 1) if band == [datum, datum, datum - 4] else 0
            previous = side
            longest = max(longest, length)
    require(longest >= 5, f"two-cell ledge too short: {longest}")
    print("PASS parallel-two-cell-ledge")

    if args.checker:
        checked = check_output(args, directory / "map.yrm", directory / "audit.json")
        require(checked.returncode == 0, checked.stdout)


def measured_turn(trace):
    headings = [(b[0]-a[0], b[1]-a[1]) for a, b in zip(trace, trace[1:]) if a != b]
    turns = (math.atan2(a[0]*b[1]-a[1]*b[0], a[0]*b[0]+a[1]*b[1])
             for a, b in zip(headings, headings[1:]))
    return round(abs(math.degrees(sum(turns))))


def ramp_ports(directory):
    contours = contour_edges(directory / "contours.txt")
    result = set()
    for line in (directory / "ramps.txt").read_text(encoding="ascii").splitlines()[1:]:
        contour, datum, first, last, *_ = map(int, line.split())
        edges = contours[contour]
        x, y, direction = edges[first]
        result.add((contour, datum, (x, y, (direction + 3) % 4), edges[last][:2] + ((edges[last][2] + 1) % 4,)))
    return result


def projected_window(reference, cut, displacement, closed=True):
    corners = ((0, 0), (1, 0), (1, 1), (0, 1))
    vertices = [(x + corners[side][0], y + corners[side][1]) for x, y, side in reference]
    count = len(vertices)

    def vertex(station):
        return vertices[station % count]

    def anchor(station, limit, direction):
        x, y = vertex(station)
        port = (x + displacement[0], y + displacement[1])

        def distance(i):
            return math.dist(vertex(i), port)

        nearest = min(range(station, limit + direction, direction), key=distance)
        reach = nearest + direction * math.ceil(distance(nearest))
        return min(max(reach, min(limit, station)), max(limit, station))

    inlet, outlet = cut
    first = anchor(inlet, outlet - count if closed else 1, -1)
    finish = anchor(outlet, inlet + count if closed else count - 1, 1)
    old = {reference[i % count] for i in range(first, finish)}
    points = [vertex(i) for i in range(first, finish + 1)]
    dx, dy = displacement
    x, y = zip(*(points + [(x + dx, y + dy) for x, y in points]))
    return old, (min(x), max(x), min(y), max(y))


def check_changed_connection(original, cut, actual, shift, closed):
    allowed, (left, right, top, bottom) = projected_window(original, cut, shift, closed)
    removed, added = set(original) - set(actual), set(actual) - set(original)
    require(removed and removed <= allowed
            and all(left - 1 <= x <= right and top - 1 <= y <= bottom for x, y, _ in added),
            f"offset {shift} changed the working contour outside the connection")


def draft_ramp_cut(directory):
    contour, _, first, last, *_ = map(int, (directory / "paving-draft-ramps.txt").read_text(encoding="ascii").splitlines()[1].split())
    return contour_edges(directory / "paving-draft-contours.txt")[contour], (first, last + 1)


def rectangular_ramp_offsets(args):
    root = args.out / "rectangular-ramp-offsets"
    root.mkdir(parents=True, exist_ok=True)
    fixture = root / "input.txt"
    write_fixture(fixture, 112, 112, lambda x, y: 4 if 68 <= x <= 132 and 74 <= y <= 126 else 0)
    command = [args.cli.resolve(), "--ini", args.ini, "--tiles", args.tiles, "--heightfield", fixture,
               "--seed", "4817", "--terrain-wave", "0", "--connectivity", "25", "--slopes", "0"]
    for offset in (0, 2, 4, 6, 8, 10):
        folder = root / str(offset)
        folder.mkdir(parents=True, exist_ok=True)
        artifact = folder / "map.yrm"
        options = ["--out", artifact, "--stages", folder]
        if offset:
            moves = folder / "moves.txt"
            moves.write_text(f"117 74 0 {offset}\n", encoding="ascii")
            options += ["--ramp-moves", moves]
        generated = run(command + options)
        (folder / "generate.log").write_text(generated.stdout, encoding="utf-8")
        require(generated.returncode == 0, generated.stdout)
        check_stage_order(folder, args.ini, has_ramps=True)
        require(ramp_reach(folder) == (1, 2), f"offset {offset} did not preserve the walk between the two regions")
        y = 74 + offset
        require(ramp_ports(folder) == {(0, 0, (117, y, 3), (124, y, 1))},
                f"offset {offset} lost its original contour or one of the fixed ports")
        contour, cut = draft_ramp_cut(folder)
        binding = (folder / "confirmed-ramps.txt").read_text(encoding="ascii").splitlines()[1].split()[:5]
        guides = (folder / "guides.txt").read_bytes()
        if not offset:
            original_contour, original_binding, original_guide = contour, binding, guides
            original_cut = cut
        else:
            require(guides == original_guide and binding == original_binding,
                    f"offset {offset} changed the original guide or its cut")
            check_changed_connection(original_contour, original_cut, contour, (0, offset), closed=True)
        if args.checker:
            report = folder / "audit.json"
            checked = check_output(args, artifact, report, "--contour-fit")
            require(checked.returncode == 0, checked.stdout)
            native = json.loads(report.read_text(encoding="utf-8"))["contour_fit"]["ramps"]
            expected = {(116.5, y), (124.5, y)}
            require(len(native) == 1 and {tuple(native[0]["trace"][0]), tuple(native[0]["trace"][-1])} == expected,
                    f"offset {offset} did not preserve both native interfaces on readback")
        print(f"PASS rectangular-ramp-offset-{offset}")


def ramp_tread_wave(args):
    root = args.out / "ramp-tread-wave"
    root.mkdir(parents=True, exist_ok=True)
    fixture = args.out / "rectangular-ramp-offsets" / "input.txt"
    wing_tiles = theater_tiles(args.ini, "SlopeSetPieces")
    for lanes, samples in ((9, ((0, 0), (25, 1), (50, 2), (100, 2))), (12, ((25, 1), (100, 5)))):
        plan = root / f"plan-{lanes}.txt"
        plan.write_text(f"0 41 {46 + lanes} 0 109 74 {lanes}\n", encoding="ascii")
        confirmed, wings = None, None
        for strength, displacement in samples:
            folder = root / str(lanes) / str(strength)
            yrm = folder / "map.yrm"
            generated = run([args.cli.resolve(), "--ini", args.ini, "--tiles", args.tiles, "--heightfield", fixture,
                             "--seed", "4817", "--terrain-wave", str(strength), "--straight-ramps", plan,
                             "--out", yrm, "--stages", folder])
            require(generated.returncode == 0, generated.stdout)
            check_stage_order(folder, args.ini, has_ramps=True)
            actual = (folder / "confirmed-ramps.txt").read_bytes()
            actual_wings = {cell for cell in footprint(folder / "cliffs.state") if cell[2] in wing_tiles}
            if confirmed is None:
                confirmed, wings = actual, actual_wings
            require(bool(wings) and actual_wings == wings and actual == confirmed,
                    "ramp tread wave changed a wing, landing or original interval")
            require(ramp_ports(folder) == {(0, 0, (109, 74, 3), (114 + lanes, 74, 1))}
                    and ramp_reach(folder) == (1, 2), "ramp tread wave changed a port or lost walking access")
            course = (folder / "ramp-courses.txt").read_text(encoding="ascii").splitlines()[1].split()
            require(list(map(int, course[:3])) == [0, 0, displacement], f"unexpected tread wave: {course}")
            if lanes == 12 and strength == 100:
                rim = contour_edges(folder / "contours.txt")[0]
                _, _, first, last, *_ = map(int, (folder / "ramps.txt").read_text(encoding="ascii").splitlines()[1].split())
                require(max(abs(rim[i % len(rim)][1] - 74) for i in range(first, last + 1)) == displacement,
                        "the ramp interval did not move with the native tread")
            if args.checker:
                report = folder / "audit.json"
                checked = check_output(args, yrm, report, "--contour-fit")
                require(checked.returncode == 0, checked.stdout)
                native = json.loads(report.read_text(encoding="utf-8"))["contour_fit"]["ramps"]
                require(len(native) == 1, "expected one ramp in YRM readback")
                trace = native[0]["trace"]
                require({tuple(trace[0]), tuple(trace[-1])} == {(108.5, 74), (114.5 + lanes, 74)}
                        and max(abs(y - 74) for _, y in trace) == displacement,
                        f"YRM ramp trace changed an endpoint or failed to apply wave {strength}")
        print(f"PASS ramp-tread-wave width {lanes} (native deviation {[amount for _, amount in samples]})")


def ramp_grade_spacing(args):
    root = args.out / "ramp-grade-spacing"
    root.mkdir(parents=True, exist_ok=True)
    fixture = args.out / "rectangular-ramp-offsets" / "input.txt"
    plan = root / "plan.txt"
    plan.write_text("0 41 58 0 109 74 12\n", encoding="ascii")
    initial = None
    high_wave_profiles = []
    for seed, wave in ((4817, 0), (4817, 100), (4819, 100)):
        directory = root / f"seed-{seed}-wave-{wave}"
        yrm = directory / "map.yrm"
        generated = run([args.cli.resolve(), "--ini", args.ini, "--tiles", args.tiles, "--heightfield", fixture,
                         "--seed", str(seed), "--terrain-wave", str(wave), "--straight-ramps", plan,
                         "--out", yrm, "--stages", directory])
        require(generated.returncode == 0, generated.stdout)
        (directory / "generate.log").write_text(generated.stdout, encoding="utf-8")
        check_stage_order(directory, args.ini, has_ramps=True)
        confirmed = (directory / "confirmed-ramps.txt").read_bytes()
        if initial is None:
            initial = confirmed
        require(confirmed == initial and ramp_reach(directory) == (1, 2),
                "spacing changed a reserved landing or lost walking access")
        with (directory / "paving-owners.tsv").open(encoding="ascii") as source:
            owned = {(int(row["x"]), int(row["y"])) for row in csv.DictReader(source, delimiter="\t")
                     if row["structure"] == "ramp"}
        flats = Counter((x, level) for x, y, tile, _, level, slope in footprint(directory / "cliffs.state")
                        if (x, y) in owned and tile == slope == 0 and 0 < level < 4)
        profile = tuple(tuple(flats[x, level] for level in (1, 2, 3)) for x in range(112, 124))
        if wave:
            high_wave_profiles.append(profile)
        else:
            require(not flats, "zero wave added intermediate flat cells")
        if args.checker:
            report = directory / "audit.json"
            checked = check_output(args, yrm, report, "--contour-fit")
            require(checked.returncode == 0, checked.stdout)
            native = json.loads(report.read_text(encoding="utf-8"))["contour_fit"]["ramps"]
            require(len(native) == 1, "expected one ramp in YRM readback with intermediate landings")
            trace = native[0]["trace"]
            require({tuple(trace[0]), tuple(trace[-1])} == {(108.5, 74), (126.5, 74)},
                    "spacing changed a native ramp terminal")
        print(f"PASS ramp-grade-spacing seed {seed}, wave {wave}, flat cells per section {profile}")
    # Pair the interior columns on either side of X=118 so symmetric wing taper cannot pass this check.
    for level in range(3):
        require(any(profile[6-distance][level] != profile[6+distance][level]
                    for profile in high_wave_profiles for distance in range(1, 5)),
                f"high wave left level {level + 1} symmetric across the ramp")
    require(high_wave_profiles[0] != high_wave_profiles[1], "changing seed kept all intermediate flat lengths")


def diagonal_wide_ramp(args):
    root = args.out / "diagonal-wide-ramp"
    root.mkdir(parents=True, exist_ok=True)
    fixture = root / "input.txt"
    write_fixture(fixture, 112, 112, lambda x, y: 4 if y >= 94 + 3 * ((x - 64) // 10) else 0)
    plan = root / "plan.txt"
    plan.write_text("0 162 182 0 155 121 12\n", encoding="ascii")
    command = [args.cli.resolve(), "--ini", args.ini, "--tiles", args.tiles, "--heightfield", fixture,
               "--seed", "4817", "--terrain-wave", "0", "--straight-ramps", plan]
    for label, (dx, dy) in (("original", (0, 0)), ("shifted", (-1, 3))):
        folder = root / label
        folder.mkdir(parents=True, exist_ok=True)
        artifact = folder / "map.yrm"
        options = ["--out", artifact, "--stages", folder]
        if dx or dy:
            moves = folder / "moves.txt"
            moves.write_text(f"155 121 {dx} {dy}\n", encoding="ascii")
            options += ["--ramp-moves", moves]
        generated = run(command + options)
        (folder / "generate.log").write_text(generated.stdout, encoding="utf-8")
        require(generated.returncode == 0, generated.stdout)
        check_stage_order(folder, args.ini, has_ramps=True)
        require(contour_types(folder / "guides.txt") == Counter({(0, "open"): 1}),
                "expected one oblique open guide")
        require(ramp_ports(folder) == {(0, 0, (155 + dx, 121 + dy, 3), (172 + dx, 124 + dy, 1))},
                "wide ramp changed its guide ownership or fixed ports")
        require(ramp_reach(folder) == (1, 2), "wide ramp lost the walk between its two ground levels")
        _, _, _, _, lanes, *_ = map(int, (folder / "ramps.txt").read_text(encoding="ascii").splitlines()[1].split())
        turn, stagger, _ = map(int, (folder / "ramp-courses.txt").read_text(encoding="ascii").splitlines()[1].split()[:3])
        require(lanes == 12 and turn == 0 and stagger == -3, "wide ramp lost its width or diagonal course")
        contours, cut = draft_ramp_cut(folder)
        guide = (folder / "guides.txt").read_bytes()
        if label == "original":
            original, original_cut, original_guide = contours, cut, guide
        else:
            require(guide == original_guide, "shifting the wide ramp changed its oblique guide")
            check_changed_connection(original, original_cut, contours, (dx, dy), closed=False)
        if args.checker:
            report = folder / "audit.json"
            checked = check_output(args, artifact, report, "--contour-fit")
            require(checked.returncode == 0, checked.stdout)
            native = json.loads(report.read_text(encoding="utf-8"))["contour_fit"]["ramps"]
            expected = {(154.5 + dx, 121 + dy), (172.5 + dx, 124 + dy)}
            require(len(native) == 1 and {tuple(native[0]["trace"][0]), tuple(native[0]["trace"][-1])} == expected,
                    "YRM readback lost an interface of the diagonal wide ramp")
        print(f"PASS diagonal-wide-ramp-{label}")


def straight_ramp_on_diagonal(args):
    folder = args.out / "straight-ramp-on-diagonal"
    folder.mkdir(parents=True, exist_ok=True)
    fixture = args.out / "diagonal-wide-ramp" / "input.txt"
    plan = folder / "plan.txt"
    plan.write_text("0 162 189 0 156 124 9\n", encoding="ascii")
    artifact = folder / "map.yrm"
    generated = run([args.cli.resolve(), "--ini", args.ini, "--tiles", args.tiles, "--heightfield", fixture,
                     "--seed", "4817", "--terrain-wave", "0", "--straight-ramps", plan,
                     "--out", artifact, "--stages", folder])
    (folder / "generate.log").write_text(generated.stdout, encoding="utf-8")
    require(generated.returncode == 0, generated.stdout)
    check_stage_order(folder, args.ini, has_ramps=True)
    confirmed = (folder / "confirmed-ramps.txt").read_text(encoding="ascii").splitlines()[1].split()
    owner, datum, first, last, lanes = map(int, confirmed[:5])
    require((owner, datum, lanes) == (0, 0, 9), "straight ramp changed its contour or width")
    reference = contour_edges(folder / "raw-guides.txt")[0]
    shaped = contour_edges(folder / "confirmed-contours.txt")[owner]
    require(shaped[first] == (156, 124, 0) and shaped[last % len(shaped)] == (170, 124, 0),
            "guide finalization changed a fixed ramp port")
    require(reference[162] == (155, 121, 0) and reference[189] == (176, 127, 0),
            "the original cut must span two heights in map coordinates")
    corners = ((0, 0), (1, 0), (1, 1), (0, 1))
    vertices = [(x + corners[side][0], y + corners[side][1]) for x, y, side in reference]
    reaches = (min(math.dist((156, 124), p) for p in vertices[1:163]),
               min(math.dist((171, 124), p) for p in vertices[190:-1]))
    require(tuple(map(math.ceil, reaches)) == (4, 7), f"expected two distinct projection distances, got {reaches}")
    require(ramp_ports(folder) == {(0, 0, (156, 124, 3), (170, 124, 1))},
            "straight ramp did not retain both fixed ports on the same y coordinate")
    require(ramp_reach(folder) == (1, 2), "the straight ramp did not join the two height regions")
    if args.checker:
        report = folder / "audit.json"
        checked = check_output(args, artifact, report, "--contour-fit")
        require(checked.returncode == 0, checked.stdout)
        native = json.loads(report.read_text(encoding="utf-8"))["contour_fit"]["ramps"]
        require(len(native) == 1 and all(y == 124 for _, y in native[0]["trace"])
                and {tuple(native[0]["trace"][0]), tuple(native[0]["trace"][-1])} == {(155.5, 124), (170.5, 124)},
                "YRM readback lost the straight ramp or one of its fixed ports")
    print("PASS straight-ramp-on-diagonal")


def perpendicular_ramp(args):
    folder = args.out / "perpendicular-ramp"
    folder.mkdir(parents=True, exist_ok=True)
    fixture, plan, yrm = folder / "input.txt", folder / "plan.txt", folder / "map.yrm"
    write_fixture(fixture, 112, 112, lambda x, y: 4 if y >= 112 else 0)
    plan.write_text("0 94 122 1 110 105 9\n", encoding="ascii")
    generated = run([args.cli.resolve(), "--ini", args.ini, "--tiles", args.tiles, "--heightfield", fixture,
                     "--seed", "4817", "--terrain-wave", "0", "--straight-ramps", plan,
                     "--out", yrm, "--stages", folder])
    (folder / "generate.log").write_text(generated.stdout, encoding="utf-8")
    require(generated.returncode == 0, generated.stdout)
    check_stage_order(folder, args.ini, has_ramps=True)
    require(ramp_ports(folder) == {(0, 0, (110, 105, 0), (110, 119, 2))} and ramp_reach(folder) == (1, 2),
            "the perpendicular ramp lost its fixed ports or walking connection")
    if args.checker:
        report = folder / "audit.json"
        checked = check_output(args, yrm, report, "--contour-fit")
        require(checked.returncode == 0, checked.stdout)
        native = json.loads(report.read_text(encoding="utf-8"))["contour_fit"]["ramps"]
        require(len(native) == 1 and {tuple(native[0]["trace"][0]), tuple(native[0]["trace"][-1])}
                == {(110, 104.5), (110, 119.5)}, "YRM readback lost a perpendicular ramp interface")
    print("PASS perpendicular-ramp")


def narrow_ramp_return(args):
    root = args.out / "narrow-ramp-return"
    root.mkdir(parents=True, exist_ok=True)
    fixture = root / "input.txt"
    write_fixture(fixture, 112, 112, lambda x, y: 4 if y >= 94 + 2 * ((x - 64) // 6) else 0)
    plan = root / "plan.txt"
    plan.write_text("0 85 96 0 95 104 4 parallel\n", encoding="ascii")
    command = [args.cli.resolve(), "--ini", args.ini, "--tiles", args.tiles, "--heightfield", fixture,
               "--seed", "4817", "--terrain-wave", "0", "--straight-ramps", plan]
    for label, (dx, dy) in (("original", (0, 0)), ("shifted", (2, -2))):
        folder = root / label
        folder.mkdir(parents=True, exist_ok=True)
        artifact = folder / "map.yrm"
        options = ["--out", artifact, "--stages", folder]
        if dx or dy:
            moves = folder / "moves.txt"
            moves.write_text(f"95 104 {dx} {dy}\n", encoding="ascii")
            options += ["--ramp-moves", moves]
        generated = run(command + options)
        (folder / "generate.log").write_text(generated.stdout, encoding="utf-8")
        require(generated.returncode == 0, generated.stdout)
        check_stage_order(folder, args.ini, has_ramps=True)
        planned = (folder / "confirmed-ramps.txt").read_text(encoding="ascii").splitlines()[1].split()
        owner, datum, first, last, lanes = map(int, planned[:5])
        raw = contour_edges(folder / "raw-guides.txt")[owner]
        guide_at_ports = contour_edges(folder / "confirmed-contours.txt")[owner]
        require((owner, datum, lanes) == (0, 0, 4), "narrow ramp changed its contour or width")
        require((guide_at_ports[first], guide_at_ports[last]) == (raw[85], raw[96]),
                "narrow ramp changed its original cut anchors")
        require(ramp_ports(folder) == {(0, 0, (95 + dx, 104 + dy, 3), (104 + dx, 106 + dy, 1))},
                "narrow ramp lost one of its fixed ports")
        require(ramp_reach(folder) == (1, 2), "narrow ramp did not preserve travel between the two levels")
        outline, cut = draft_ramp_cut(folder)
        guide = (folder / "guides.txt").read_bytes()
        if label == "original":
            original, original_guide = outline, guide
            original_cut = cut
        else:
            require(guide == original_guide, "the return changed the original guide")
        if args.checker:
            report = folder / "audit.json"
            checked = check_output(args, artifact, report, "--contour-fit")
            require(checked.returncode == 0, checked.stdout)
            ramps = json.loads(report.read_text(encoding="utf-8"))["contour_fit"]["ramps"]
            expected = {(94.5 + dx, 104 + dy), (104.5 + dx, 106 + dy)}
            require(len(ramps) == 1 and {tuple(ramps[0]["trace"][0]), tuple(ramps[0]["trace"][-1])} == expected,
                    "YRM readback lost an interface of the narrow ramp")
        if dx or dy:
            check_changed_connection(original, original_cut, outline, (dx, dy), closed=False)
    print("PASS narrow-ramp-return")


def moved_ramp(args, original, command):
    folder = args.out / "offset-ramp-cut"
    folder.mkdir(parents=True, exist_ok=True)
    moves = folder / "moves.txt"
    moves.write_text("146 222 3 0\n", encoding="ascii")
    artifact = folder / "map.yrm"
    generated = run(command + ["--ramp-moves", moves, "--out", artifact, "--stages", folder])
    require(generated.returncode == 0, generated.stdout)
    check_stage_order(folder, args.ini, has_ramps=True)
    require((folder / "guides.txt").read_bytes() == (original / "guides.txt").read_bytes(),
            "a displaced ramp rewrote the original guides")
    reference = ramp_ports(original)
    source = (5, 0, (146, 222, 1), (146, 207, 1))
    shifted = (5, 0, (149, 222, 1), (149, 207, 1))
    require(source in reference, "frozen ramp is missing from the baseline")
    require(ramp_ports(folder) == ((reference - {source}) | {shifted}), "a relocated ramp lost or moved another port")
    if args.checker:
        report = folder / "audit.json"
        audited = check_output(args, artifact, report, "--contour-fit")
        require(audited.returncode == 0, audited.stdout)
        native = json.loads(report.read_text(encoding="utf-8"))["contour_fit"]["ramps"]
        expected = {(149.5, 222), (149.5, 207)}
        require(any({tuple(ramp["trace"][0]), tuple(ramp["trace"][-1])} == expected for ramp in native),
                "YRM did not preserve both shifted ramp interfaces")
    print("PASS offset-ramp-cut")


def rotated_ramps(args):
    cases = [("offset-winding-and-rotated-ramps", 9, {90, 180, 270}),
             ("full-winding-ramp", 22, {360}),
             ("stacked-ramp-landing-clearance", 19, {90, 180})]
    for name, seed, expected in cases:
        folder = args.out / name
        folder.mkdir(parents=True, exist_ok=True)
        encoded = Path(__file__).with_name("Fixtures") / f"ramp-heights-{seed}.txt"
        bounds, *rows = encoded.read_text(encoding="ascii").splitlines()
        heights = {}
        for row in rows:
            y, first, past, level = map(int, row.split())
            for x in range(first, past):
                heights[x, y] = level
        if 360 in expected:
            # Preserve the original full-turn rim and give its apex one
            # elevation. A second terrace would need its own access there.
            labels, _ = labelled(heights, False)
            winding_plateau = labels[38, 211]
            heights = {at: min(level, 4) if labels[at] == winding_plateau else level for at, level in heights.items()}
        fixture = folder / "heightfield.txt"
        with fixture.open("w", encoding="ascii") as frozen:
            frozen.write(bounds + "\n")
            for (x, y), level in heights.items():
                frozen.write(f"{x} {y} {level}\n")
        artifact = folder / "map.yrm"
        command = [args.cli.resolve(), "--ini", args.ini, "--tiles", args.tiles,
                   "--heightfield", fixture, "--seed", str(seed),
                   "--cliffs", "100", "--connectivity", "100", "--slopes", "100"]
        generated = run(command + ["--out", artifact, "--stages", folder])
        require(generated.returncode == 0, generated.stdout)
        shapes = [list(map(int, line.split()[:3]))
                  for line in (folder / "ramp-courses.txt").read_text(encoding="ascii").splitlines()[1:]]
        angles = {abs(degree) for degree, _, _ in shapes}
        require(expected <= angles, f"missing planned rotations: {angles}")
        ramp_widths = [int(line.split()[4]) for line in (folder / "ramps.txt").read_text(encoding="ascii").splitlines()[1:]]
        require(max(ramp_widths) <= 12 and sum(width>10 for width in ramp_widths) <= 1,
                f"too many wide ramps: {ramp_widths}")
        if seed == 9:
            check_stage_order(folder, args.ini, has_ramps=True)
            without_stages = folder / "without-stages.yrm"
            generated = run(command + ["--out", without_stages])
            require(generated.returncode == 0, generated.stdout)
            require(artifact.read_bytes() == without_stages.read_bytes(), "stage capture changed the exported map")
            require(any(stagger for _, stagger, _ in shapes) and any(wave for _, _, wave in shapes),
                    "expected both offset flanks and a winding tread")
            widths = {width for width, shape in zip(ramp_widths,shapes) if shape[0] == 0}
            require(len(widths) >= 4 and max(widths) > 6, f"expected distinct native widths, got {widths}")
        require(ramp_reach(folder)[0] == len(shapes), "a native slope route is missing")
        if args.checker:
            report = folder / "audit.json"
            audited = check_output(args, artifact, report, "--contour-fit")
            require(audited.returncode == 0, audited.stdout)
            ramps = json.loads(report.read_text(encoding="utf-8"))["contour_fit"]["ramps"]
            actual = {measured_turn(entry["trace"]) for entry in ramps}
            require(expected <= actual, f"missing rotations in the exported native art: {actual}")
            require(len(shapes) == len(ramps),
                    f"packed map preserved {len(ramps)} of {len(shapes)} native wing pairs")
        print(f"PASS {name}")
        if seed == 9:
            moved_ramp(args, folder, command)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cli", required=True, type=Path)
    parser.add_argument("--ini", required=True, type=Path)
    parser.add_argument("--tiles", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--checker", type=Path, help="optional existing read-only CheckTerrain.py")
    parser.add_argument("--wave-matrix", action="store_true", help="run the six complete wave comparison maps")
    args = parser.parse_args()
    verify_curve_architecture()
    if args.wave_matrix:
        wave_matrix(args)
        return
    cases = [
        ("flat", 64, 64, None, Counter()),
        ("raised-flat", 24, 24, lambda x, y: 4, Counter()),
        ("layers", 106, 106, layers, Counter({(0, "outer"): 1, (0, "hole"): 1, (4, "outer"): 1})),
        ("adjacent", 78, 78, adjacent, Counter({(0, "outer"): 2})),
        ("boundary", 60, 64, lambda x, y: 4 if x < 62 else 0, Counter({(0, "open"): 1})),
        ("diamond", 64, 64, lambda x, y: 4 if abs(x - 64) + abs(y - 64) <= 8 else 0, Counter({(0, "outer"): 1})),
        ("invalid-tier", 60, 64, lambda x, y: 8 if (x, y) == (62, 62) else 0, None),
    ]
    for name, width, height, field, expected in cases:
        directory = args.out / name
        directory.mkdir(parents=True, exist_ok=True)
        yrm = directory / "map.yrm"
        command = [args.cli.resolve(), "--ini", args.ini, "--tiles", args.tiles, "--out", yrm,
                   "--stages", directory, "--width", str(width), "--height", str(height), "--seed", "4817"]
        if field is not None:
            fixture = directory / "input.txt"
            write_fixture(fixture, width, height, field)
            command += ["--heightfield", fixture]
        else:
            command += ["--cliffs", "0"]
        generated = run(command)
        (directory / "generate.log").write_text(generated.stdout, encoding="utf-8")
        if expected is None:
            require(generated.returncode != 0 and "unseparated cliff tiers" in generated.stdout and not yrm.exists(),
                    f"{name}: accepted an elevation jump of two tiers: {generated.stdout}")
            print(f"PASS {name}")
            continue
        require(generated.returncode == 0, f"{name}: {generated.stdout}")
        check_stage_order(directory, args.ini, has_ramps=False)
        actual = contour_types(directory / "contours.txt")
        require(actual == expected, f"{name}: expected {expected}, got {actual}")
        planned = footprint(directory / "height.state")
        paved = footprint(directory / "cliffs.state")
        require(len(planned) == len(paved) == height * (2 * width - 1), f"{name}: incomplete map domain")
        require(all(tile == 0 and sub == 0 and slope == 0 for _, _, tile, sub, _, slope in planned),
                f"{name}: planning stage already contains native art")
        require(any(tile for _, _, tile, _, _, _ in paved) == bool(expected), f"{name}: unexpected paving result")
        if not expected:
            require(paved == planned, f"{name}: region fill changed the datum of flat ground")
        if args.checker:
            checked = check_output(args, yrm, directory / "audit.json")
            require(checked.returncode == 0, f"{name}: independent YRM check failed: {checked.stdout}")
        print(f"PASS {name}")
    generated_noise(args)
    paving_wave(args)
    local_size_detour(args)
    local_size_region_area(args)
    nested_ramps(args)
    rectangular_ramp_offsets(args)
    ramp_tread_wave(args)
    ramp_grade_spacing(args)
    diagonal_wide_ramp(args)
    straight_ramp_on_diagonal(args)
    perpendicular_ramp(args)
    narrow_ramp_return(args)
    rotated_ramps(args)
    if args.checker:
        rejected_joints(args)


if __name__ == "__main__":
    main()
