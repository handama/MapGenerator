"""In-memory overrides for the temperate two-coast gameplay experiment."""

from pathlib import Path

here = Path(__file__).resolve().parent


def apply(copies):
    """Add sea-only overrides to the instrumented_cli source table, in place."""
    root = Path.cwd() / "NewGenerator"

    def insert(name):
        return (here / name).read_text(encoding="utf8").rstrip() + "\n"

    def patch(name, *changes):
        key = Path(name)
        code = copies[key] if key in copies else (root / name).read_text(encoding="utf-8-sig")
        for before, after in changes:
            if code.count(before) != 1:
                raise ValueError(f"{name} changed near {before!r}")
            code = code.replace(before, after)
        copies[key] = insert("SeaCommon.inc") + code

    allocation = "    plan.primary=AllocateIslandSpace(map,plan.settlement,target,reserve,seed);"
    patch(
        "IslandPlan.cpp",
        (
            allocation,
            "    if (SeaStudy::Active(plan)) SymmetryStudy::Sites(plan.settlement,map);\n"
            + allocation
            + "\n"
            + insert("Relay.inc"),
        ),
    )
    locks = "    auto protectedCells=plan.GuideLocks(boundary);"
    patch("WaterPlan.cpp", (locks, locks + "\n" + insert("FreeCoasts.inc")))
    sites = "    AssignReachableTeams(*this,choices);"
    patch("BankLinks.cpp", (sites, insert("Approaches.inc") + sites))
    # Use existing local-road candidates. They retain their own survey,
    # loss scoring, material choices, terminals and native reservations.
    through = "    const bool through=density>=50 && (!onIslands || mode<50);"
    patch(
        "RoadLayout.cpp",
        (
            through,
            "    const bool through=density>=50 && !SeaStudy::Active(terrain.water) && (!onIslands || mode<50);",
        ),
    )
    wood = "    std::vector<Site> candidates;"
    early = "    const auto projected=SurveyWood(terrain,clearance,rules,{});"
    prior = "    for (const auto& prior : bridges.spans) prior.span.Attach(baseline);"
    accept = '        report("accepted");\n        b.fixture=FixtureId{FixtureId::Bridge,next++};'
    finish = "    if (!bridges.spans.empty())\n        bridges.CheckTravel(*this,terrainWalk,TravelStage::AsBuilt,"
    patch(
        "TrailLayout.cpp",
        (wood, wood + "\n" + insert("WoodPairs.inc")),
        (
            early,
            early.replace("const auto", "auto")
            + "\n    projected.SelectCrossing(terrain,bridges,rules,directory);",
        ),
        (
            prior,
            prior + "\n    projected.SelectCrossing(terrain,bridges,rules,directory,&baseline);\n"
            "    std::size_t seaAccepted=0;",
        ),
        (accept, "        if (site.crossesSea) ++seaAccepted;\n" + accept),
        (
            finish,
            "    if (SeaStudy::Active(terrain.water) && seaAccepted!=terrain.water.approaches.size())\n"
            '        throw std::runtime_error("incomplete paired crossing after ordinary bridge acceptance");\n'
            + finish,
        ),
    )
    return copies
