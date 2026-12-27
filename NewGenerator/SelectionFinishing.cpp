#include "SelectionFinishing.h"
#include "Gameplay.h"
#include "TerrainRules/ScenarioRules.h"

#include <stdexcept>
#include <utility>

namespace NewGenerator
{
MapObjects FinishSelection(const MapDomain& domain,const CliffRules& rules,const PlayOptions& play,
    const std::vector<bool>& editable,std::vector<MapCell>& cells,std::uint32_t seed)
{
    if (cells.size()!=std::size_t(domain.Extent())*domain.Extent() || editable.size()!=cells.size())
        throw std::invalid_argument("selection and surface must use MapDomain::Index");
    if (!play.ore && !play.technology && !play.vegetation && !play.surface) return {};

    // A selection starts on the committed surface. Structural claims are
    // already excluded by the caller. No guides, ramps or starts are needed.
    TerrainDraft fixed;
    fixed.keyFrames.resize(cells.size());
    fixed.clearLandings.resize(cells.size());
    fixed.boundaryFrames.resize(cells.size());
    const PavingPlan paving{};
    const PathBridges bridges{};
    const WaterPlan water{};
    ServiceSpace space;
    std::vector<int> walkable(cells.size(),MapDomain::Outside);
    std::vector<Point> open;
    PlayableMap world(domain,rules,fixed,paving,bridges,water,space,{},cells,walkable,seed,{});
    world.EachMapCell([&](Point p,std::size_t i) {
        const auto& c=cells[i];
        if (!editable[i] || world.occupied[i] || c.tile || c.subTile || c.slope || c.overlay!=255 ||
            MinimumClearLevel(domain,rules,cells,p)>c.elevation) {
            world.Reserve(p);
            return;
        }
        open.push_back(p);
        walkable[i]=c.elevation;
    });
    if (open.empty()) return {};
    world.selection=open;
    world.owner.assign(cells.size(),-1);

    // Use only the granted flats for bypass tests. Every possible contact
    // with the rest of the map survives, including contacts around holes.
    // A new deposit must not change any existing 3x3 smoothing kernel.
    for (auto p : open) {
        const auto i=domain.Index(p);
        const bool local=domain.InsideLocalSize(p,walkable[i]);
        bool edge=false,mineral=false;
        for (int d=0;d<8;++d) {
            const auto q=p+GridStep(d);
            if (!domain.Contains(q)) { edge=true; continue; }
            const auto j=domain.Index(q);
            if (walkable[j]!=walkable[i] || (local && !domain.InsideLocalSize(q,walkable[j]))) edge=true;
            if (MapGenOre::OverlayKind(cells[j].overlay)!=MapGenOre::Kind::None) mineral=true;
        }
        // The visible margin can carry ground and scenery. The normal
        // mineral and technology tests still require playable ground.
        if (local && edge) space.floorGoals.insert(int(i));
        if (mineral) world.potentialLots.push_back(p);
    }

    world.AllocateEconomy(play,{});
    world.DressSurface(play);
    if (play.vegetation) world.ScatterNature(play,{});
    if (play.surface) world.FinishSurface();
    return std::move(world.objects);
}
}
