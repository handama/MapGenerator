    // The study supplies two lake owners. Pair them from their actual
    // directed guide interiors, not the order in which holes are added.
    const SymmetryStudy::Action islandAction(map);
    const auto imageOf=[&](const Spans& area) {
        return RegionInterior(islandAction.Images(OutlineRegionSpans(area,true)),map.Extent());
    };
    const bool pairedLakes=water.layout==WaterLayout::Inland && water.regions.size()==2 &&
        water.regions[0].kind==WaterKind::Lake && water.regions[1].kind==WaterKind::Lake;
    if (pairedLakes) {
        const auto& a=water.regions[0];
        const auto& b=water.regions[1];
        const auto reflected=RegionInterior(islandAction.Images(a.rims),map.Extent());
        const auto target=RegionInterior(b.rims,map.Extent());
        const int common=RegionArea(map,Intersection(reflected,target));
        if (a.level!=b.level || 2*common<=std::max(RegionArea(map,reflected),RegionArea(map,target)))
            throw std::runtime_error("paired lake hosts do not correspond");
    }
    for (std::size_t id=0;id<(pairedLakes ? 1u : water.regions.size());++id) {
        auto [room,budget]=IslandRoom(map,water,id,IslandRange::Lakes);
        if (pairedLakes) {
            const auto other=IslandRoom(map,water,1,IslandRange::Lakes);
            room=Intersection(room,imageOf(other.room));
            // Both holes spend from the same water allowance. The local
            // one-eighth limits and dry elevation budget still apply.
            budget=std::min({budget,other.budget,WaterAllowance(water)/2});
        }
