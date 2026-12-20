"""Isolated terrain-orbit experiment. Run in MapGenerator after a Release build."""

import argparse
import concurrent.futures
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

root = Path.cwd().resolve()
project = root / "NewGenerator"
here = Path(__file__).resolve().parent
sys.path[:0] = [
    str(project / "Tests"),
    str(here.parent / "econ"),
    str(here.parent / "sea"),
    str(here.parent / "sea/mixed"),
]
from EconomyStudy import apply as economy
from VerifyPathCurves import instrumented_cli


def text(name):
    return (here / name).read_text("utf-8-sig")


def change(body, a, b):
    if body.count(a) != 1:
        raise ValueError(f"unique source anchor expected {a!r}")
    return body.replace(a, b)


def probe(sea, force_gap=False):
    copies = {}

    def read(name):
        return copies.get(Path(name), '#include "Paired.h"\n' + (project / name).read_text("utf-8-sig"))

    def edit(name, pairs):
        code = read(name)
        for a, b in pairs:
            code = change(code, a, b)
        copies[Path(name)] = code

    edit(
        "Main.cpp",
        [
            (
                "water=PlanWaterGuides(ground,settings.water,settings.density,settings.seed);",
                "water=SymmetryStudy::Lakes(ground,settings.seed);",
            ),
            (
                "    } else water=PlanIslandSea(",
                "        SymmetryStudy::Plots(ground,water.settlement,settings.seed);\n    } else water=PlanIslandSea(",
            ),
            (
                "PlanDryGuides(ground,settings.density,settings.seed,water.area,std::move(terraces),contacts)",
                "SymmetryStudy::Highlands(ground,water,settings.seed)",
            ),
        ],
    )
    site = "    const auto assignment=AssignLandings(layout,groups,landings,capacity,principal,envelope);"
    valid = "            if ((source && origin[i]!=source) || (required && id!=required)) continue;"
    edit(
        "StartingAreas.cpp",
        [
            (site, site + "\n" + text("Plots.inc")),
            (valid, valid + "\n            if (p!=joint[a]) continue;"),
        ],
    )
    branch = "    for (int n=0;n<count;++n) {"
    axis = "        for (int axis : {preferred,preferred^1}) {"
    edit(
        "RoadLayout.cpp",
        [
            (branch, text("IndependentRoad.inc") + branch),
            (
                axis,
                """        if (!n && localGrade) {
            const auto c=*localGrade;
            best=Option{c,c,-1,survey.Conflict(c,c.begin,c.end),survey.Strip(c,c.begin,c.end),islands.Impact(c,c,-1)};
        } else """
                + axis.strip(),
            ),
        ],
    )
    cut = "    const bool attached=!dryHits.empty() || !spans.heads.empty();"
    edit("PathClearance.cpp", [(cut, text("Passages.inc") + cut)])
    ramps = read("RampPlan.cpp")
    seat = "        // A long return needs both ends of the same continuous shelf."
    ramps = change(ramps, seat, text("SeatOrbits.inc") + seat)
    start = ramps.index("            for (const auto* seat : fewest) {")
    stop = ramps.index("            return false;\n        };", start)
    ramps = change(ramps, ramps[start:stop], text("SeatSearch.inc"))
    start = ramps.index("        // With only one wide seat left")
    stop = ramps.index("        return plan;", start)
    ramps = change(ramps, ramps[start:stop], text("OptionalPairs.inc"))
    latch = "            if (width>widthLimit) return false;"
    copies[Path("RampPlan.cpp")] = change(
        ramps,
        latch,
        latch
        + "\n            if (shape->upperLanding!=original.upperLanding || shape->lowerLanding!=original.lowerLanding\n"
        "                || shape->lanes!=original.lanes) return false;\n"
        "            const auto walkCost=[](const RampShape& t) {\n"
        "                return t.walk.empty() ? t.LandingDistance() : static_cast<int>(t.walk.size())-1;\n"
        "            };\n"
        "            if (walkCost(*shape)!=walkCost(original)) return false;",
    )
    import SecureSeats

    SecureSeats.apply(copies, read, change, text)
    import Landforms

    Landforms.apply(copies, read, change)
    style = "    const auto styles=MakePavingWaves(guides.size(),water,wave);"
    edit("ContourSolver.cpp", [(style, text("Detail.inc"))])
    import Bridges

    Bridges.apply(copies, read, change, text)
    economy(copies)
    if sea:
        import SeaStudy

        SeaStudy.apply(copies)
        import MixedStudy

        MixedStudy.apply(copies)
    if force_gap:
        # Fault injection only. Preserve candidate selection and both banks' reachability checks.
        key = Path("TerrainRules/BridgeWear.cpp")
        copies[key] = change(
            copies[key],
            "for (auto roll=rng()%4;roll>=2 && !runs.empty();roll=rng()%4)",
            "for (auto roll=3u;roll>=2 && !runs.empty();roll=0u)",
        )
    return copies


def build(folder, cli, sea, force_gap):
    copies = probe(sea, force_gap)
    out = folder / "build"
    out.mkdir(parents=True, exist_ok=False)
    for name in ["Paired.h", "GradePair.h"]:
        shutil.copyfile(here / name, out / name)
    os.environ["CL"] = "/MP4 " + os.environ.get("CL", "")
    return instrumented_cli(out, cli, "Main.cpp", copies.pop(Path("Main.cpp")), replacements=copies)


def trial(folder, exe, args, trial):
    land, mode, seed, side = trial.split("-")
    mixed = land == "mixed"
    if mixed:
        if mode not in ("M", "V"):
            raise ValueError("a mixed relay requires an axis-swapping mirror")
        land = "archipelago"
    if mode not in ("M", "V", "R", "X", "Y") or land not in ("archipelago", "inland"):
        raise ValueError(trial)
    work = folder / trial
    work.mkdir(parents=True, exist_ok=False)
    argv = [
        str(exe),
        "--ini",
        str(args.ini.resolve()),
        "--tiles",
        str(args.tiles.resolve()),
        "--width",
        side,
        "--height",
        side,
        "--land",
        land,
        "--seed",
        seed,
        "--players",
        "2",
        "--start-area",
        "400",
        "--connectivity",
        "90",
        "--water",
        "0",
        "--cliffs",
        "25",
        "--slopes",
        "70",
        "--hills",
        "40",
        "--roads",
        "70",
        "--highways",
        ("75" if land == "archipelago" else "30"),
        "--terrain-wave",
        "50",
        "--veg",
        "45",
        "--surface-density",
        "50",
        "--wetness",
        "65",
        "--ore",
        "60",
        "--tech",
        "1",
        "--out",
        str(work / "map.yrm"),
        "--stages",
        str(work / "stages"),
    ]
    overrides = {"MAP_PROBE_ACTION": mode, "MAP_PROBE_DIR": str(work), "MAP_PROBE_MIXED": str(int(mixed))}
    (work / "args.json").write_text(
        json.dumps(
            {
                "argv": argv,
                "env": overrides,
                "injection": "force-gap" if args.force_gap else "prebuilt" if args.use else "none",
            },
            ensure_ascii=False,
            indent=2,
        ),
        "utf8",
    )
    t = time.perf_counter()
    result = subprocess.run(
        argv,
        env={**os.environ, **overrides},
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    (work / "run.log").write_bytes(result.stdout)
    output = result.stdout.decode("utf8", "replace")
    report = {
        "trial": trial,
        "returncode": result.returncode,
        "seconds": round(time.perf_counter() - t, 2),
        "result": output.strip().splitlines()[-1:],
    }
    print(json.dumps(report, ensure_ascii=False), flush=True)
    return report


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path, required=True)
    p.add_argument(
        "--cli", type=Path, default=root / "Release/NewGenerator/Win32/Release/NewGeneratorCli.exe"
    )
    p.add_argument("--ini", type=Path, default=root / "相关INI/temperatmd.ini")
    p.add_argument(
        "--tiles", type=Path, default=root.parent / "Release/MapGenerator-master/Tile资源/温和"
    )
    p.add_argument("--use", type=Path)
    p.add_argument("--sea", action="store_true")
    p.add_argument(
        "--force-gap",
        action="store_true",
        help="Separate fault injection build. Request a gap on the first roll.",
    )
    p.add_argument("cases", nargs="*")
    args = p.parse_args()
    if args.force_gap and args.use:
        p.error("cannot inject into a prebuilt executable")
    if (
        args.cases
        and not (args.use or args.sea)
        and any(c.startswith(("archipelago-", "mixed-")) for c in args.cases)
    ):
        p.error("include --sea for archipelago/mixed cases")
    dest = args.out.resolve()
    dest.mkdir(parents=True, exist_ok=False)
    exe = args.use.resolve() if args.use else build(dest, args.cli, args.sea, args.force_gap)
    (dest / "exe.sha256").write_text(hashlib.sha256(exe.read_bytes()).hexdigest() + "\n", "ascii")
    with concurrent.futures.ThreadPoolExecutor(3) as pool:
        outcomes = list(pool.map(lambda c: trial(dest, exe, args, c), args.cases))
    (dest / "outcomes.json").write_text(json.dumps(outcomes, ensure_ascii=False, indent=2), "utf8")
    return int(any(o["returncode"] for o in outcomes))


if __name__ == "__main__":
    sys.exit(main())
