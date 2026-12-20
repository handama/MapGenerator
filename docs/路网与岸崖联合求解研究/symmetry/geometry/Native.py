from collections import defaultdict
from pathlib import Path

here = Path(__file__).resolve().parent
families = defaultdict(list)
corners = {}
for line in (here / "native.txt").read_text(encoding="utf-8").splitlines():
    key, *args = line.split()
    if key == "V":
        corners[int(args[0])] = tuple(map(int, args[1:]))
    elif key == "S":
        family, name, n = args
        entry = {"name": name, "n": int(n), "p": [], "f": [], "trace": []}
        families[family].append(entry)
    elif key == "F":
        entry["f"].append(tuple(map(int, args)))
    elif key == "T":
        entry["trace"].append(tuple(map(int, args)))
    elif key == "P":
        entry["p"].append((key, *map(int, args)))
    else:
        entry["p"].append((key, *map(int, args), 0, 0, 0, 0, 0, 0))

transforms = {
    "I": (lambda x, y: (x, y), (0, 1, 2, 3)),
    "M": (lambda x, y: (y, x), (0, 3, 2, 1)),
    "R": (lambda x, y: (-x, -y), (2, 3, 0, 1)),
    "V": (lambda x, y: (-y, -x), (2, 1, 0, 3)),
}


def slope_table(order):
    native = list(corners.values())
    return [native.index(tuple(c[i] for i in order)) for c in native]


slopes = {mode: slope_table(order) for mode, (_, order) in transforms.items()}


def signature(shape, mode, level):
    transform = transforms[mode][0]
    ports = [
        (*transform(x, y), role, *transform(u, v), *transform(dx, dy), family, z)
        for role, x, y, u, v, dx, dy, family, z in shape["p"]
    ]
    if level == 0:
        if not any(item[2] == "P" for item in ports):
            a, b = ports
            return ((b[0] - a[0], b[1] - a[1]),)
        return tuple(sorted(item[2:] for item in ports))
    x0, y0 = min(ports)[:2]
    normalized = tuple(sorted((x - x0, y - y0, *values) for x, y, *values in ports))
    if level == 1:
        return normalized
    frames = []
    for x, y, z, slope, terrain, sub_tile in shape["f"]:
        x, y = transform(x, y)
        fields = (z, slopes[mode][slope], terrain) if level >= 3 else ()
        frames.append((x - x0, y - y0, *fields))
    result = (normalized, tuple(sorted(frames)))
    if level == 4:
        # FollowNativeTrace adds 2 * origin to samples already in half-cell units.
        trace = [(x - 2 * x0, y - 2 * y0) for x, y in (transform(x, y) for x, y in shape["trace"])]
        result += (min(tuple(trace), tuple(reversed(trace))),)
    return result


with (
    (here / "matches.tsv").open("w", encoding="utf-8", newline="") as matches,
    (here / "summary.tsv").open("w", encoding="utf-8", newline="") as summary,
):
    print(
        "group",
        "name",
        "mode",
        "directions",
        "socket_positions",
        "footprint",
        "z_slope_terrain",
        "trace",
        sep="\t",
        file=matches,
    )
    print(
        "group",
        "unique",
        "variants",
        "mode",
        "directions",
        "socket_positions",
        "footprint",
        "z_slope_terrain",
        "trace",
        sep="\t",
        file=summary,
    )
    for family, items in families.items():
        references = [defaultdict(list) for _ in range(5)]
        for shape in items:
            for level in range(5):
                references[level][signature(shape, "I", level)].append(shape["name"])
        for mode in ("M", "V", "R"):
            hits = [0] * 5
            for shape in items:
                found = [
                    references[level].get(signature(shape, mode, level), []) for level in range(5)
                ]
                hits = [count + bool(match) for count, match in zip(hits, found)]
                print(
                    family,
                    shape["name"],
                    mode,
                    *[",".join(names) or "-" for names in found],
                    sep="\t",
                    file=matches,
                )
            print(
                family,
                len(items),
                sum(shape["n"] for shape in items),
                mode,
                *hits,
                sep="\t",
                file=summary,
            )
