"""Cross-check the published tables and the source YRMs without an installed theater.

This does not replace the full terrain and travel audit in experiment/Audit.py.
"""

from collections import Counter
from csv import DictReader
from hashlib import sha256
from io import StringIO
from pathlib import Path
from zipfile import ZipFile

DATA = Path(__file__).resolve().parent / "evidence"


def table(name):
    return list(
        DictReader((DATA / (name + ".tsv")).read_text(encoding="utf8").splitlines(), delimiter="\t")
    )


def require(holds, why):
    if not holds:
        raise ValueError(why)


def key(row):
    return row["batch"], row["case"]


def split(item):
    return list(map(int, item.split("/")))


def check_cases():
    primary = table("acceptance")
    expected = {key(r): r for r in primary}
    require(len(expected) == len(primary) == 27, "unexpected matrix")
    require(
        Counter(r["batch"] for r in primary) == {"teams": 12, "duel": 6, "rectangle": 6, "control": 3},
        "batches",
    )
    inputs = table("doubles") + table("fours")
    require(len(inputs) == len(primary) and {key(r) for r in inputs} == set(expected), "measurements")
    groups = Counter(key(r) for r in table("advisory"))
    paired = 0
    with ZipFile(DATA / "cases.zip") as z:
        require(z.testzip() is None, "map CRC")
        names = {n for n in z.namelist() if n.endswith(".yrm")}
        require(len(names) == 28, "missing departure control or main YRM")
        for row in inputs:
            name = "/".join(key(row)) + ".yrm"
            result = expected[key(row)]
            require(row["sha256"] == result["sha256"] == sha256(z.read(name)).hexdigest(), name)
            require(result["checks"] == "PASS" and result["hard"] == "0", "failed audit " + name)
            require(
                int(result["samples"]) - int(result["connected"]) == groups[key(row)],
                "lost advisory " + name,
            )
            if row["case"].endswith("corridors"):
                paired += 1
                require(
                    int(result["ramps"]) == 4 and float(result["ramp_overlap"]) == 100,
                    "ramp mismatch " + name,
                )
            if row["batch"] == "teams":
                isolated = row["case"].split("-")[2] == "75"
                for stage in ("as_built", "repaired"):
                    require(
                        all(d > 0 for d in split(row[stage + "_teammates"])), "two teammates cut " + name
                    )
                    require(
                        all((d < 0) == isolated for d in split(row[stage + "_opponents"])),
                        "opponent " + name,
                    )
                require(
                    len(set(split(row["economy"]))) == len(set(split(row["tech"]))) == 1,
                    "budgets " + name,
                )
        require(paired == 18, "trunk pairs")
        after = table("departures")
        require(len(after) == 3, "incomplete start comparison")
        departure = {r["case"]: r for r in table("departures-qa")}
        for r in after:
            tag = r["case"]
            folder = "departures" if tag.startswith("V-") else "duel"
            name = f"{folder}/{tag}.yrm"
            require(sha256(z.read(name)).hexdigest() == r["sha256"] == departure[tag]["sha256"], name)
            require(departure[tag]["checks"] == "PASS" and int(r["trail_n"]) > 0, name)
        for f in ("acceptance", "advisory", "doubles", "fours", "departures", "departures-qa"):
            require(
                z.read(f + ".tsv").decode().splitlines()
                == (DATA / (f + ".tsv")).read_text(encoding="utf8").splitlines(),
                f,
            )
    print("PASS 27 YRMs, 18 paired highway layouts, 3 independent start comparisons")


def check_fixtures():
    with ZipFile(DATA / "coast-259.zip") as z:
        require(z.testzip() is None, "coast CRC")
        for file in ("water-input.txt", "water-banks.txt", "water-entry.tsv"):
            require(z.read("individual/" + file) == z.read("paired/" + file), file)
        require(b"failed stage=water-plan" in z.read("individual/run.log"), "negative coast")
        require(b"publish-yrm\tdone" in z.read("paired/stages/pipeline.tsv"), "paired coast")
        left = next(DictReader(StringIO(z.read("individual/unshaped.tsv").decode()), delimiter="\t"))
        require((left["x"], left["y"]) == ("171", "233"), "unshaped window")
        right = next(DictReader(StringIO(z.read("paired/paired-banks.tsv").decode()), delimiter="\t"))
        require(right["first"] == right["twin"] == "0", "remaining reaches")
    with ZipFile(DATA / "departures-164.zip") as z:
        require(z.testzip() is None, "departure CRC")
        for f in (
            "primary-rims.txt",
            "contours.txt",
            "highway-layout.tsv",
            "path-ramps.tsv",
            "confirmed-ground-bridges.tsv",
            "starting-areas.tsv",
        ):
            require(z.read("baseline/stages/" + f) == z.read("both/stages/" + f), f)
        require(z.read("baseline/yrm.sha256") == z.read("fork/yrm.sha256"), "fork only")
        for f, group in (("baseline", "duel"), ("both", "departures")):
            src = "acceptance" if group == "duel" else "departures-qa"
            row = next(r for r in table(src) if r["batch"] == group and r["case"] == "V-164-90-corridors")
            require(z.read(f + "/yrm.sha256").decode().strip() == row["sha256"], group)
    faces = table("arrangement")
    require(
        len(faces) == 12
        and all(
            r["rings"] == "7"
            and r["faces"] == "8"
            and all(
                r[k] == "OK"
                for k in ("duplicate-rejected", "wrong-parent-rejected", "wrong-side-rejected")
            )
            for r in faces
        ),
        "face checks",
    )
    for action in "MVR":
        samples = {(r["case"], r["side"]): r for r in table("walking") if r["action"] == action}
        require(
            len(samples) == 8
            and samples["2", "0"]["forward"] == samples["2", "1"]["forward"] == "20"
            and samples["2", "1"]["without-upper-gate"] == "-1",
            action,
        )
    print("PASS frozen water-plan, trail starts, 12 face tests and 24 walking rows")


if __name__ == "__main__":
    check_cases()
    check_fixtures()
