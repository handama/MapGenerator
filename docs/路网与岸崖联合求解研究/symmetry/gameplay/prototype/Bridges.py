from pathlib import Path
from textwrap import indent


def apply(copies, read, change, text):
    key = Path("TrailLayout.cpp")
    code = read(key.name)
    marker = "    bool checkedBypasses=false;"
    code = change(code, marker, text("BridgePairs.inc") + marker)
    marker = "    if (!bridges.spans.empty())\n        bridges.CheckTravel(*this,terrainWalk,TravelStage::AsBuilt,"
    code = change(
        code,
        marker,
        """    if (terrain.water.primary.empty() && bridges.spans.size()-countBefore!=pairedCount)
        throw std::runtime_error("jointly offered bridge did not survive the full movement checks");
"""
        + marker,
    )
    copies[key] = code
    key = Path("TerrainRules/BridgeWear.cpp")
    source = read(key)
    start = source.index(
        "    for (const auto& link : bridges.spans) {", source.index("void PlayableMap::ApplyBridgeWear")
    )
    art = source.index("            const auto art=deck.Pattern(gap);", start)
    stop = source.index("        };\n        if (span.scenic)", art)
    copies[key] = change(
        source,
        source[start:stop],
        text("WearGroups.inc") + indent(source[art:stop], "    ") + "            }\n",
    )
