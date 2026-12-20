"""Optional mixed relay. Call apply(copies) after SeaStudy.apply(copies).

Run the experiment in MapGenerator. Only MAP_PROBE_MIXED=1 with an active
two-residential-island M or V relay opts into a highway and a timber arm.
"""

from pathlib import Path

here = Path(__file__).resolve().parent


def change(body, a, b):
    if body.count(a) != 1:
        raise ValueError(f"mixed study expected one anchor {a!r}, found {body.count(a)}")
    return body.replace(a, b)


def fragment(name):
    return (here / name).read_text(encoding="utf-8-sig").rstrip()


def apply(copies):
    """Use the same physical proposal and eligibility rules in both surveys."""
    island = Path("IslandPlan.cpp")
    main = Path("RoadLayout.cpp")
    trail = Path("TrailLayout.cpp")
    bridge = Path("GroundBridge.cpp")
    if not all(k in copies for k in (island, main, trail)):
        raise ValueError("invoke SeaStudy.apply(copies) first")

    def gate(code):
        label = "} // namespace SeaStudy"
        return change(
            code,
            label,
            """
inline bool Mixed(const WaterPlan& water,const MapDomain& map) {
    const auto* flag=std::getenv("MAP_PROBE_MIXED");
    return flag && flag[0]=='1' && !flag[1] && Active(water) && NeedsRelay(map);
}
"""
            + label,
        )

    code = gate(copies[island])
    code = change(
        code,
        "constexpr int reach=BankApproach::Apron;",
        "const int reach=BankApproach::Apron+(SeaStudy::Mixed(plan,map) ? CliffPortApproach : 0);",
    )
    for k in ("radius", "margin"):
        code = change(code, "constexpr int " + k + "=", "const int " + k + "=")
    copies[island] = '#include "TerrainRules/CliffRules.h"\n' + code

    code = gate(copies[trail])
    source = fragment("Partner.inc").replace("void SelectCrossing(", "void SelectMixed(")
    head = "    void SelectCrossing("
    body = "        if (!SeaStudy::Active(plan)) return;"
    code = change(
        code,
        body,
        body
        + """
        if (SeaStudy::Mixed(plan,terrain.levels))
            return SelectMixed(terrain,existing,rules,directory,baseline);""",
    )
    code = change(code, head, source + "\n" + head)
    code = change(
        code,
        "seaAccepted!=terrain.water.approaches.size()",
        "seaAccepted+std::size_t(SeaStudy::Mixed(terrain.water,terrain.levels))!=terrain.water.approaches.size()",
    )
    copies[trail] = code
    survey = code[
        code.index("struct PathGraph::WoodSurvey {") : code.index(
            "PathGraph::WoodSurvey PathGraph::SurveyWood("
        )
    ]

    # The single-map CLI plans one road at a time. Carry only the selected
    # physical interval from its proposal into the later contact projection.
    # This allows wholly unrelated decks in the same executable to keep
    # their ordinary shoulder rules, even with the relay flag present.
    binding = """
namespace MixedSeat {
using namespace NewGenerator;
using Goal=std::optional<std::pair<Point,Point>>;
inline thread_local Goal intent;
inline bool Matches(const BridgeSpan& s) {
    if (!intent || !s.paved || s.exitSide>=0 || s.elevated) return false;
    const auto& [a,b]=*intent;
    return s.AlongX() ? a.y==b.y && a.y==s.first.y && a.x<=s.last.x && b.x>=s.first.x
                      : a.x==b.x && a.x==s.first.x && a.y<=s.last.y && b.y>=s.first.y;
}
}
"""
    include = '#include "GroundBridge.h"'
    road = gate(copies[main])
    road = change(road, include, include + '\n#include "BankLinks.h"\n' + binding)
    road = change(road, "void PathGraph::PlanHighways(", survey + "\nvoid PathGraph::PlanHighways(")
    road = change(
        road,
        "    const bool onIslands=!terrain.water.primary.empty();",
        "    MixedSeat::intent.reset();\n    const bool onIslands=!terrain.water.primary.empty();",
    )
    corridor = fragment("Corridor.inc")
    corridor = change(
        corridor,
        "SeaStudy::Active(terrain.water) && SeaStudy::NeedsRelay(map)",
        "SeaStudy::Mixed(terrain.water,map)",
    )
    corridor = change(
        corridor,
        "            for (const auto& site : wood.candidates) {",
        "            MixedSeat::Goal selected;\n            for (const auto& site : wood.candidates) {",
    )
    corridor = change(
        corridor,
        "                const auto offers=projected.ProposePassages(",
        "                MixedSeat::intent=std::pair{c.At(u+1),c.At(v-1)};\n"
        "                const auto offers=projected.ProposePassages(",
    )
    corridor = change(
        corridor,
        "if (!best || offer.Rank()<best->Rank()) best=offer;",
        "if (!best || offer.Rank()<best->Rank()) { best=offer; selected=MixedSeat::intent; }",
    )
    corridor = change(
        corridor,
        "            if (!best) throw",
        "            MixedSeat::intent=selected;\n            if (!best) throw",
    )
    if "        if (!n && localGrade) {" in road:
        road = change(
            road, "        if (!n && localGrade) {", corridor + "\n        else if (!n && localGrade) {"
        )
    else:
        axis = "        for (int axis : {preferred,preferred^1}) {"
        road = change(road, axis, corridor + "\n        else " + axis.strip())
    copies[main] = road

    code = (
        copies[bridge]
        if bridge in copies
        else (Path.cwd() / "NewGenerator" / bridge).read_text(encoding="utf-8-sig")
    )
    code = change(code, include, include + "\n" + binding)
    initial = "    if (span.elevated || optional) return;"
    code = change(
        code,
        initial,
        initial
        + """
    // Leave the same two dry rows as SurveyWood on the matching highway.
    // Additional clearance, turns, guide extent, space checks and the paved
    // length limit remain the ordinary FitApproaches conditions.
    const bool paired=MixedSeat::Matches(span);
    const Point originalEnds[]={span.first,span.last};""",
    )
    copies[bridge] = change(
        code,
        "        if (!needsSpace && !wet && !std::ranges::any_of(banks,corner)) return false;",
        """        const auto advance=lip-originalEnds[side];
        const bool needsApron=paired && std::abs(advance.x)+std::abs(advance.y)<2;
        if (!needsApron && !needsSpace && !wet && !std::ranges::any_of(banks,corner)) return false;""",
    )
    return copies
