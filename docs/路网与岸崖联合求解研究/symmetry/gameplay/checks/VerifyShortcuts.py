"""Check actual cross-valley shortcuts before and after repairs (controlled study cases)."""

from functools import lru_cache

from CheckTerrain import map_cells
from Measure import point, published_walk_graph, require, rows, travel


def xy(r, part):
    return tuple(int(r[part + "-" + c]) for c in "xy")


def verify(d, yrm, frames, turn):
    spans = rows(d, "confirmed-ground-bridges")
    for name in ("confirmed-elevated-bridges", "water-bridges"):
        require(not rows(d, name), "unsupported additional crossing " + name)
    require(not rows(d / "supplement", "planned-ground-bridges"), "additional shortcut outside study")
    if not spans:
        require(not rows(d, "bridge-stamps"), "unregistered bridge")
        return {}
    require(rows(d, "planned-ground-bridges") == spans, "unconfirmed bridge candidates")
    banks = {point(r): xy(r, "bank") for r in rows(d, "confirmed-repair-ends") if int(r["elevated"])}
    decoded = map_cells(yrm, include_bridge_repair_huts=True)[1].splitlines()
    huts = {
        tuple(map(int, line.split()[2:])) for line in decoded if line.startswith("# bridge-repair-hut ")
    }
    read = {xy(r, "end"): point(r) for r in rows(d, "readback-repair")}
    require(
        set(read) == set(banks) and huts == set(read.values()) and len(huts) == 2 * len(spans),
        "incomplete real repair huts",
    )
    wear = rows(d, "bridge-damage")
    shortcuts = []
    pairs = {}
    for span in spans:
        require(span["water"] == "0" and span["purpose"] == "optional", "not a dry shortcut")
        a, b = (xy(span, k) for k in ("first", "last"))
        u, v = banks[a], banks[b]
        broken = set()
        for r in wear:
            if r["node"] != span["node"] or r["condition"] != "broken":
                continue
            x, y = xy(r, "first")
            x2, y2 = xy(r, "last")
            broken.update((i, j) for i in range(x, x2 + 1) for j in range(y, y2 + 1))
        length = sum(abs(i - j) for i, j in zip(u, v))
        require(length > 2 and (u[0] == v[0] or u[1] == v[1]), "bad axis")
        shortcuts.append(
            {
                "node": span["node"],
                "kind": span["kind"],
                "a": u,
                "b": v,
                "steps": length,
                "level": int(span["level"]),
                "broken": sorted(broken),
                "huts": [read[a], read[b]],
            }
        )
        pairs[frozenset((u, v))] = shortcuts[-1]
    require(len(pairs) == len(spans), "reused crossing")
    for row in shortcuts:
        mate = pairs[frozenset((turn(row["a"]), turn(row["b"])))]
        require(
            row["level"] == mate["level"] and set(map(turn, row["broken"])) == set(mate["broken"]),
            "asymmetric break or bank height",
        )
        row["mate"] = mate["node"]
    origin = point(rows(d, "starting-areas")[0])
    for repaired in (False, True):
        flat, adj = published_walk_graph(d, frames, artifact=yrm, repaired=repaired)
        step = lru_cache(None)(adj)
        ds = travel(step, origin)
        for row in shortcuts:
            u, v = row["a"], row["b"]
            live = repaired or not row["broken"]
            lane_count = 0
            for k in (-1, 0, 1):
                dx, dy = (0, k) if u[1] == v[1] else (k, 0)
                p, q = (u[0] + dx, u[1] + dy), (v[0] + dx, v[1] + dy)
                require(
                    flat.get(p) == flat.get(q) == row["level"] and p in ds and q in ds,
                    "inaccessible bank",
                )
                require((q in step(p)) == live and (p in step(q)) == live, "incorrect shortcut state")
                if live:
                    lane_count += 1
            approaches = []
            for bank, (x, y) in zip((u, v), row["huts"]):
                # Measure to a neighbour on the same bank without taking the shortcut.
                end = {u: v, v: u}[bank]
                distances = travel(step, bank, blocked={end})
                steps = min(
                    (
                        distances[p]
                        for p in [(x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)]
                        if p in distances
                    ),
                    default=None,
                )
                require(steps is not None and (x, y) not in flat, "unserviceable hut")
                approaches.append(steps)
            row["repaired" if repaired else "published"] = {
                "lanes": lane_count,
                "walk": travel(step, u)[v],
                "hut": approaches,
            }
    return {"shortcuts": shortcuts, "decisions": wear}
