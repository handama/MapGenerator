"""Isolated paired economy experiment, to be imported by the study build.

Call apply(replacements) from MapGenerator before instrumented_cli(). The
test build supplies Paired.h. The production source files and objects stay
untouched and both the original budget accounting and YRM audit run.
"""

from pathlib import Path
from textwrap import indent


def _read(name):
    return Path(__file__).with_name(name).read_text(encoding="utf-8-sig").rstrip()


def _replace(text, marker, inserted):
    if text.count(marker) != 1:
        raise ValueError(f"economy probe expected one source anchor {marker!r}")
    return text.replace(marker, inserted)


def _section(text, first, after, inserted):
    if text.count(first) != 1 or text.count(after) != 1:
        raise ValueError(f"source moved between {first!r} and {after!r}")
    start = text.index(first)
    end = text.index(after, start)
    return text[:start] + inserted + "\n" + text[end:]


def _lakes(root):
    source = '#include "Paired.h"\n' + (root / "JunctionPlan.cpp").read_text(encoding="utf-8-sig")
    begin = source.index("void PlanLakeIslands(")
    end = source.index("ContactPlanner PlanContacts(", begin)
    planner = source[begin:end]
    planner = _replace(
        planner,
        "    for (std::size_t id=0; id<water.regions.size(); ++id) {\n"
        "        auto [room,budget]=IslandRoom(map,water,id,IslandRange::Lakes);",
        _read("PairedLakeRooms.inc"),
    )
    planner = _replace(
        planner,
        "            auto island=SelectAnchoredPlateau(map,{},start,end,rank,{},0,target);",
        _read("PairedLakeAnchor.inc"),
    )
    marker = "            const auto reason=AddIsland(map,water,rules,relief,originalBanks,id,"
    planner = _replace(planner, marker, _read("PairedLakeCommit.inc") + "\n" + marker)
    return _replace(source, source[begin:end], planner)


def apply(replacements):
    root = Path.cwd() / "NewGenerator"
    paths = (Path("Economy.cpp"), Path("Technology.cpp"))
    if any(path in replacements for path in (*paths, Path("JunctionPlan.cpp"))):
        raise ValueError("economy or technology translation unit already instrumented")
    economy, technology = (
        '#include "Paired.h"\n' + (root / path).read_text(encoding="utf-8-sig") for path in paths
    )
    marker = "    // For each allocation all members grow the SAME offsets in independent"
    economy = _replace(economy, marker, _read("PairedDistricts.inc") + "\n" + marker)
    marker = "    // For each allocation all members grow the SAME offsets in independent"
    economy = _replace(economy, marker, _read("IslandMates.inc") + "\n" + marker)
    economy = _replace(
        economy,
        "        const int participants=island ? 1 : copies;",
        "        const bool twoIslands=island && islandPeer[island]!=island;\n"
        "        const int participants=island ? 1+int(twoIslands) : copies;",
    )
    economy = _replace(
        economy,
        "            if (district[i]<first || district[i]>=first+participants || used[i] || (owner[i]>=0)!=home) return;",
        "            if (used[i] || (owner[i]>=0)!=home) return;\n"
        "            if (island ? district[i]!=first && district[i]!=copies+islandPeer[island] :\n"
        "                district[i]<first || district[i]>=first+participants) return;",
    )
    economy = _replace(
        economy,
        "            field.island=island;",
        "            field.island=twoIslands && a ? islandPeer[island] : island;",
    )
    economy = _replace(
        economy,
        "        if (islandSpace[id]<4) continue;",
        "        const int peer=islandPeer[id];\n"
        "        if (peer<id || std::max(islandSpace[id],islandSpace[peer])<4) continue;",
    )
    economy = _replace(
        economy,
        "std::clamp(islandSpace[id]/12,8,24)",
        "std::clamp(std::min(islandSpace[id],islandSpace[peer])/12,8,24)",
    )
    frontier = "        using Entry=std::tuple<int,std::uint32_t,Point>;"
    pricing = "        const auto price=FitPrice(offsets,gems,pillars,ceiling,"
    growth = economy[economy.index(frontier) : economy.index(pricing)]
    growth = _replace(growth, "        std::vector<Point> offsets;\n", "")
    plan = _replace(
        _read("PairedMinerals.inc"), "            // INSERT_RELAY_ISLAND", _read("PairedOffshore.inc")
    )
    plan = _replace(plan, "            // INSERT_PRIVATE_GROWTH", indent(growth.rstrip(), "    "))
    economy = _section(economy, "        CommonGems shared;", pricing, plan)
    marker = "        if (price.value<minimum || price.count<(island ? 4 : 2)) return 0;"
    economy = _replace(
        economy,
        marker,
        "        if (island && (price.count!=int(offsets.size()) || price.count<4))\n"
        '            throw std::runtime_error("relay island cannot fit a complete priced orbit");\n'
        + marker,
    )
    marker = "            c.overlay=static_cast<std::uint8_t>(MineralTile(field.gems,CoordinateHash(p.x,p.y,seed)));"
    economy = _replace(
        economy,
        marker,
        "            const auto variant=std::min(p,action.Map(p));\n"
        "            c.overlay=static_cast<std::uint8_t>(MineralTile(field.gems,CoordinateHash(variant.x,variant.y,seed)));",
    )
    technology = _section(
        technology,
        "    std::vector<unsigned> priority;",
        "    if (n && !stages.empty()) {",
        _read("PairedTechnology.inc"),
    )
    replacements[Path("JunctionPlan.cpp")] = _lakes(root)
    replacements[paths[0]] = economy
    replacements[paths[1]] = technology
    return replacements
