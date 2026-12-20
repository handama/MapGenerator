"""Offline integrity check of the frozen study. No game installation or C++ build required."""

import csv
import hashlib
import io
import json
import lzma
import tarfile
import zipfile
from collections import Counter
from pathlib import Path

BASE = Path(__file__).resolve().parent
EVIDENCE = BASE / "evidence"


def verify(condition, why):
    if not condition:
        raise RuntimeError(why)


def table(name):
    with (EVIDENCE / name).open(encoding="utf8", newline="") as f:
        return list(csv.DictReader(f, delimiter="\t"))


def indexed(name):
    items = table(name)
    data = {r["case"]: r for r in items}
    verify(len(items) == len(data), name + " duplicate case")
    return data


def ramps(data):
    for line in data.decode("ascii").splitlines()[1:]:
        points = [tuple(map(int, p.split(","))) for p in line.split()[3:]]
        yield points[0], points[-1], len(points) - 1


def check():
    checksums = BASE.parents[1] / "SHA256SUMS.txt"
    wanted = {"maps.zip", "controls.zip", "stages.tar.xz"}
    for row in checksums.read_text("utf8").splitlines():
        digest, location = row.split("  ", 1)
        if not location.startswith("symmetry/gameplay/evidence/"):
            continue
        item = EVIDENCE / Path(location).name
        if item.name in wanted:
            verify(hashlib.sha256(item.read_bytes()).hexdigest() == digest, item.name)
            wanted.remove(item.name)
    verify(not wanted, "missing manifest entry")
    selected = {}
    evidence = {}
    with (
        lzma.open(EVIDENCE / "stages.tar.xz") as stream,
        tarfile.open(fileobj=stream, mode="r|", bufsize=1024 * 1024) as z,
    ):
        for entry in z:
            if not entry.isfile() or entry.name == "STAGES.txt":
                continue
            group, case, folder, part = entry.name.split("/")
            verify(folder == "stages", "unrecognized snapshot")
            if part in {
                "ramp-courses.txt",
                "bridge-damage.tsv",
                "walking-connectivity.tsv",
                "readback-path.tsv",
            }:
                evidence[group, case, part] = z.extractfile(entry).read()
    stats = Counter()
    worst = 0
    with zipfile.ZipFile(EVIDENCE / "maps.zip") as archive:
        for group, suffix, n in [("main", "", 12), ("gap", "-gap", 5)]:
            outcomes = indexed("checks" + suffix + ".tsv")
            symmetry = indexed("gameplay" + suffix + ".tsv")
            cuts = table("cuts" + suffix + ".tsv")
            verify(set(outcomes) == set(symmetry) and len(outcomes) == n, "sample count")
            expected = {f"{group}/{k}/map.yrm" for k in outcomes}
            verify(
                {p for p in archive.namelist() if p.startswith(group + "/") and p.endswith("map.yrm")}
                == expected,
                "YRM count",
            )
            for key, r in outcomes.items():
                path = f"{group}/{key}/"
                obs = json.loads(archive.read(path + "audit.json"))
                m = obs["summary"]
                verify(
                    r["result"] == m["result"] == "PASS" and int(r["hard_errors"]) == 0,
                    key + " hard errors",
                )
                verify(all(str(value) == symmetry[key][k] for k, value in m.items()), key + " summary")
                verify(
                    hashlib.sha256(archive.read(path + "map.yrm")).hexdigest()
                    == r["sha256"]
                    == m["sha256"],
                    key + " map hash",
                )
                mode = json.loads(archive.read(path + "args.json"))["injection"]
                verify(mode == ("force-gap" if suffix else "none"), key + " wrong group")

                def stages(f, group=group, key=key):
                    return evidence.get((group, key, f), b"")

                verify(
                    len(stages("readback-path.tsv").splitlines()) - 1 == int(r["path_frames"]) > 0,
                    key + " readback",
                )
                routes = list(ramps(stages("ramp-courses.txt")))
                verify(
                    [(tuple(g["high"]), tuple(g["low"]), g["walk"]) for g in obs["grades"]] == routes,
                    key + " ramp courses",
                )
                selected[group, key] = routes
                verify(
                    m["cliffs_planned"] == m["banks_planned"] == 100 and m["base"] == 400,
                    key + " initial plan",
                )
                verify(m["max_error"] <= 1, key + " width or location")
                verify(
                    all(
                        v["error"] <= 1
                        and not v["cost_gap"]
                        and obs["grades"][v["peer"]]["peer"] == v["k"]
                        for v in obs["grades"]
                    ),
                    key + " counterpart",
                )
                samples = list(
                    csv.DictReader(
                        io.StringIO(stages("walking-connectivity.tsv").decode("utf8")), delimiter="\t"
                    )
                )
                verify(samples == obs["samples"], key + " access mismatch")
                if suffix:
                    records = csv.DictReader(
                        io.StringIO(stages("bridge-damage.tsv").decode("utf8")), delimiter="\t"
                    )
                    states = [(d["node"], d["condition"]) for d in records]
                    verify(bool(states), key + " missing damage request")
                    if key.startswith("inland-"):
                        verify(
                            len(states) == 2 and all(tag == "broken" for i, tag in states),
                            key + " joint cut",
                        )
                        verify(
                            all(
                                w["published"]["lanes"] == 0 and w["repaired"]["lanes"] == 3
                                for w in obs["bridge"]["shortcuts"]
                            ),
                            key + " repair",
                        )
                    else:
                        verify(
                            not any(tag == "broken" for i, tag in states)
                            and any(tag == "kept-connection" for i, tag in states),
                            key + " lost crossing",
                        )
                else:
                    for k in ["ramps", "mixed", "ore", "gems", "pillar", "tech", "advisories"]:
                        stats[k] += m[k]
                    for g in obs["grades"]:
                        mate = obs["grades"][g["peer"]]
                        worst = max(
                            worst,
                            *(
                                abs(g[side][i] - mate[side][1 - i])
                                for side in ("to_upper", "to_lower")
                                for i in range(2)
                            ),
                        )
            verify(
                {v["case"] for v in cuts} == {k for k, row in symmetry.items() if row["bridge_steps"]},
                group + " missing crossings",
            )
            for v in cuts:
                if v["published"] == "1":
                    verify(v["player_walk"] != "split", "published disconnection")
                if v["closed"] != "-" and not v["case"].startswith("inland"):
                    verify(v["player_walk"] == "split", v["case"] + " unexpected bypass")
            print(group, n, "maps,", len({(v["case"], v["closed"]) for v in cuts}), "bridge states")
    with zipfile.ZipFile(EVIDENCE / "controls.zip") as control:
        before = list(ramps(control.read("walk/stages/ramp-courses.txt")))
        after = selected["main", "inland-R-259-184"]
        verify([v[:2] for v in before[-2:]] == [v[:2] for v in after[-2:]], "different landing")
        verify(
            [v[2] for v in before[-2:]] == [7, 5] and [v[2] for v in after[-2:]] == [5, 5],
            "negative control",
        )
    print("PASS, ordinary case totals:", dict(stats))
    print("Largest approach difference:", worst, "steps")


if __name__ == "__main__":
    check()
