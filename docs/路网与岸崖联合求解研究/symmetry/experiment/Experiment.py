"""Isolated two-island experiment. Run from MapGenerator after a Win32 Release build.

No map or object in the production build is replaced. Compile an instrumented
program once per experiment. Every trial is a single independent invocation.
"""

import argparse
import concurrent.futures
import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

root = Path.cwd().resolve()
sys.path.insert(0, str(root / "NewGenerator/Tests"))
from VerifyPathCurves import instrumented_cli


def build(work, cli, joint, fixed_link, central, paired_coast, paired_fields, departures):
    def read(name):
        return '#include "Paired.h"\n' + (root / "NewGenerator" / name).read_text(encoding="utf-8-sig")

    def change(s, a, b):
        if s.count(a) != 1:
            raise RuntimeError("source changed: " + a)
        return s.replace(a, b)

    code = change(
        read("Main.cpp"),
        "PlanDryGuides(ground,settings.density,settings.seed,water.area,std::move(terraces),contacts)",
        "SymmetryStudy::Highlands(ground,water,settings.seed)",
    )
    call = "    plan.primary=AllocateIslandSpace(map,plan.settlement,target,reserve,seed);"
    coast = change(
        read("IslandPlan.cpp"),
        call,
        "    SymmetryStudy::Sites(plan.settlement,map);\n"
        + call
        + "\n    SymmetryStudy::Pair(map,plan.primary);",
    )
    (work / "build").mkdir(parents=True, exist_ok=False)
    (work / "build/Paired.h").write_bytes(Path(__file__).with_name("Paired.h").read_bytes())
    copies = {Path("IslandPlan.cpp"): coast}
    if joint:
        slot = "    const auto assignment=AssignLandings(layout,groups,landings,capacity,principal,envelope);"
        starts = change(
            read("StartingAreas.cpp"),
            slot,
            slot + "\n" + Path(__file__).with_name("PairStarts.inc").read_text("utf-8"),
        )
        guard = "            if ((source && origin[i]!=source) || (required && id!=required)) continue;"
        copies[Path("StartingAreas.cpp")] = change(
            starts, guard, guard + "\n            if (joint[a]!=p) continue;"
        )
    if fixed_link or central:
        old = "return std::tuple{!site.crossesSea,site.crowded,span.Length()+4*site.blocked,site.blocked,CoordinateHash(a.x,a.y,seed),a};"
        new = """const auto delta=SymmetryStudy::Action(map).Map(span.first)-span.last;
        const int error=site.crossesSea ? delta.x*delta.x+delta.y*delta.y : 0;
        return std::tuple{!site.crossesSea,site.crowded,site.crossesSea ? site.blocked : 0,error,
            span.Length()+4*site.blocked,site.blocked,CoordinateHash(a.x,a.y,seed),a};"""
        if central:
            new = new.replace(
                "const auto delta=",
                "if (SymmetryStudy::Action(map).op!='R') return std::tuple{!site.crossesSea,site.crowded,0,0,span.Length()+4*site.blocked,site.blocked,CoordinateHash(a.x,a.y,seed),a};\n        const auto delta=",
            )
        copies[Path("TrailLayout.cpp")] = change(read("TrailLayout.cpp"), old, new)
    if departures:
        path = Path("TrailLayout.cpp")
        trail = copies[path] if path in copies else read("TrailLayout.cpp")
        search = "    bool CanBranch(const PathGraph& paths) const { return !Forks(paths).empty(); }"
        trail = change(trail, search, Path(__file__).with_name("Departure.inc").read_text("utf8"))
        # Replace just the independent start selection, leaving the original
        # forward growth, ranking, stamping and terminal checks in place.
        begin = trail.index(
            "            int best=INT_MIN;", trail.index("// The first independent spine")
        )
        end = trail.index("            for (int i=0;i<5;++i) prefix.push_back", begin)
        copies[path] = change(
            trail, trail[begin:end], Path(__file__).with_name("Spine.inc").read_text("utf8")
        )
    roads = read("RoadLayout.cpp")
    marker = "    for (int n=0;n<count;++n) {"
    roads = change(
        roads, marker, Path(__file__).with_name("PairRoads.inc").read_text("utf8") + "\n" + marker
    )
    marker = "        for (int axis : {preferred,preferred^1}) {"
    roads = change(
        roads,
        marker,
        """        if (!twins.empty()) {
            const auto c=twins.at(n);
            best=Option{c,c,-1,survey.Conflict(c,c.begin,c.end),survey.Strip(c,c.begin,c.end),islands.Impact(c,c,-1)};
        } else """
        + marker.strip(),
    )
    copies[Path("RoadLayout.cpp")] = roads
    # Log intermediate guides without invoking a second solve.
    water = '#include "MapFile.h"\n#include <fstream>\n' + read("WaterPlan.cpp")
    water = change(
        water,
        "    int area=survey();",
        r"""    const std::filesystem::path capture(_wgetenv(L"MAP_PROBE_DIR"));
    SaveContours(capture/"water-input.txt",region.rims);
    SaveContours(capture/"water-banks.txt",shores);
    int area=survey();
    std::ofstream(capture/"water-entry.tsv")<<"area\tcomponents\tshores\n"<<area<<'\t'
        <<RegionComponents(inside).size()<<'\t'<<shores.size()<<'\n';""",
    )
    water = change(
        water,
        "            if (needsShape(bank)) return false;",
        r"""            if (needsShape(bank)) {
                const std::filesystem::path dump(_wgetenv(L"MAP_PROBE_DIR"));
                SaveContours(dump/"unshaped.txt",{bank});
                std::ofstream out(dump/"unshaped.tsv");
                out<<"index\tlength\tx\ty\n";
                for (const auto& r : MeasureMacroReaches(bank)) {
                    const auto p=bank.Edges()[r.first].Start();
                    out<<r.first<<'\t'<<r.length<<'\t'<<p.x<<'\t'<<p.y<<'\n';
                }
                return false;
            }""",
    )
    if paired_coast:
        marker = "    auto protectedCells=plan.GuideLocks(boundary);"
        water = change(
            water, marker, marker + "\n" + Path(__file__).with_name("PairCoast.inc").read_text("utf8")
        )
    copies[Path("WaterPlan.cpp")] = water
    if paired_fields:
        marker = "        if (price.value<minimum || price.count<(island ? 4 : 2)) return 0;"
        copies[Path("Economy.cpp")] = change(
            read("Economy.cpp"),
            marker,
            marker + "\n" + Path(__file__).with_name("PairFields.inc").read_text("utf8"),
        )
    return instrumented_cli(work / "build", cli, "Main.cpp", code, replacements=copies)


def trial(task):
    work, prog, op, seed, size, conn, style, balance, teams = task
    out = work / (op + "-" + str(seed) + "-" + str(conn) + "-" + style)
    out.mkdir(exist_ok=False)
    total = sum(size)
    r, c, a = total // 8, total // 2, total // 32
    x, y = (c - r + a, c - r - a) if op == "V" else (c - r + a, c + r + a)

    def twin(x, y, d):
        if op == "M":
            return y, x, 3 - d
        if op == "V":
            return total - y, total - x, (1 - d) % 4
        return total - x, total - y, (d + 2) % 4

    endpoints = [(x - 31, y, 1), (x + 31, y, 3)]
    roads = []
    if style == "paired":
        for i, arm in enumerate((endpoints, [twin(*p) for p in endpoints])):
            spec = out / f"arm{i}.txt"
            spec.write_text(
                "".join(f"{u} {v} {d} 0\n" for u, v, d in arm) + "stop 0 orchard\nstop 1 market\n",
                encoding="ascii",
            )
            roads.extend(["--highway-demand", spec])
    options = [
        "--seed",
        seed,
        "--land",
        "team-continent" if teams else "archipelago",
        "--width",
        size[0],
        "--height",
        size[1],
        "--players",
        4 if teams else 2,
        "--start-area",
        400,
        "--water",
        0,
        "--cliffs",
        25,
        "--slopes",
        70,
        "--hills",
        40,
        "--roads",
        70,
        "--highways",
        75 if style != "paired" else 0,
        "--connectivity",
        conn,
        "--veg",
        45,
        "--surface-density",
        50,
        "--wetness",
        65,
        "--ore",
        60,
        "--tech",
        1,
        *roads,
    ]
    ini = root / "相关INI/temperatmd.ini"
    tiles = root.parent / "Release/MapGenerator-master/Tile资源/温和"
    cmd = [
        prog,
        "--ini",
        ini,
        "--tiles",
        tiles,
        "--out",
        out / "map.yrm",
        "--stages",
        out / "stages",
        *options,
    ]
    (out / "args.txt").write_text(" ".join(map(str, options)) + "\n", encoding="utf8")
    with (out / "run.log").open("wb") as f:
        run = subprocess.run(
            list(map(str, cmd)),
            check=False,
            stdout=f,
            stderr=subprocess.STDOUT,
            env={
                **os.environ,
                "MAP_PROBE_DIR": str(out),
                "MAP_PROBE_ACTION": op,
                "MAP_PROBE_TRUNKS": str(int(style == "corridors")),
                "MAP_PROBE_BALANCE": str(balance),
            },
        )
    print(
        out.name, run.returncode, (out / "run.log").read_text("utf8", errors="replace")[-235:], flush=True
    )
    return run.returncode


def main():
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument("--out", type=Path, required=True)
    a.add_argument(
        "--matrix",
        action="store_true",
        help="run the 27 published inputs, ignoring single-batch selectors",
    )
    a.add_argument("--teams", action="store_true", help="two teams of two")
    a.add_argument("--ops", default="MVR", help="M left/right, V top/bottom, R half-turn")
    a.add_argument("--seeds", type=int, nargs="+", default=[164])
    a.add_argument("--size", type=int, nargs=2, default=[150, 150])
    a.add_argument("--conn", type=int, nargs="+", default=[90], choices=[75, 90])
    a.add_argument(
        "--style",
        nargs="+",
        default=["corridors"],
        choices=["corridors", "paired", "free"],
        help="automatic dry chords, specified terminals, or normal automatic highways",
    )
    a.add_argument("--starts", choices=["joint", "independent", "exact", "heads"], default="joint")
    a.add_argument("--bridge", choices=["original", "axis", "central"], default="central")
    a.add_argument("--individual-coasts", action="store_true")
    a.add_argument("--individual-fields", action="store_true")
    a.add_argument(
        "--departures",
        action="store_true",
        help="compare first-step support at forks and independent trail starts",
    )
    opt = a.parse_args()
    if (
        not opt.ops
        or not set(opt.ops) <= set("MVR")
        or any(len(set(t)) != len(t) for t in (opt.ops, opt.conn, opt.style, opt.seeds))
    ):
        a.error("each operation, seed, connection value and style must occur exactly once in its list")
    if not opt.matrix and not opt.teams and opt.conn != [90]:
        a.error("the two-player probe uses connectivity 90")
    work = opt.out.resolve()
    if (root / "Release/PortQA").resolve() not in work.parents:
        a.error("--out must be a new directory under Release/PortQA")
    cli = root / "Release/NewGenerator/Win32/Release/NewGeneratorCli.exe"
    if not cli.exists():
        a.error("build the Win32 Release CLI first")
    work.mkdir(parents=True, exist_ok=False)
    prog = build(
        work,
        cli,
        opt.starts != "independent",
        opt.bridge == "axis",
        opt.bridge == "central",
        not opt.individual_coasts,
        not opt.individual_fields,
        opt.departures,
    )
    balance = {"joint": 2, "heads": 1, "independent": 0, "exact": 0}[opt.starts]
    jobs = []

    def batch(folder, ops, seeds, size, links, styles, teams):
        jobs.extend(
            (folder, prog, op, seed, size, conn, style, balance, teams)
            for seed in seeds
            for conn in links
            for style in styles
            for op in ops
        )

    if opt.matrix:
        batch(work / "duel", "MVR", [164, 259], (150, 150), [90], ["corridors"], False)
        batch(work / "rectangle", "MVR", [164, 259], (161, 140), [90], ["corridors"], False)
        batch(work / "control", "MVR", [164], (161, 140), [90], ["free"], False)
        batch(work / "teams", "MVR", [164], (150, 150), [75, 90], ["corridors", "free"], True)
    else:
        batch(work, opt.ops, opt.seeds, opt.size, opt.conn, opt.style, opt.teams)
    for folder in {task[0] for task in jobs}:
        if folder != work:
            folder.mkdir()
    digest = lambda f: hashlib.sha256(f.read_bytes()).hexdigest()
    manifest = {"options": vars(opt), "count": len(jobs), "exe": digest(prog), "cli": digest(cli)}
    (work / "manifest.json").write_text(json.dumps(manifest, default=str, indent=2), encoding="utf8")
    with concurrent.futures.ThreadPoolExecutor(max_workers=3) as pool:
        results = list(pool.map(trial, jobs))
    print(f"{results.count(0)}/{len(results)} generated", flush=True)
    sys.exit(int(any(results)))


if __name__ == "__main__":
    main()
