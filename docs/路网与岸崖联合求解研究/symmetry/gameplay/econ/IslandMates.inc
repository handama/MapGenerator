    // Island ids need not be consecutive. Match real unowned footprints
    // by mutual majority, preserving the owning water body and its datum.
    std::vector<int> islandPeer(islandSpace.size());
    std::iota(islandPeer.begin(),islandPeer.end(),0);
    if (islandSpace.size()>2) {
        std::vector<int> land(islandSpace.size());
        std::map<std::pair<int,int>,int> pairArea;
        Each([&](Point p,std::size_t i) {
            const int a=offshore[i];
            if (!a) return;
            ++land[a];
            const Point q=action.Map(p);
            if (!domain.Contains(q)) return;
            const int b=offshore[domain.Index(q)];
            if (b>a) ++pairArea[{a,b}];
        });
        for (const auto& [pair,overlap] : pairArea) {
            const auto [a,b]=pair;
            if (2*overlap<=std::max(land[a],land[b])) continue;
            const auto& left=hydrology.islands[a-1];
            const auto& right=hydrology.islands[b-1];
            const auto& x=hydrology.regions.at(left.host-1);
            const auto& y=hydrology.regions.at(right.host-1);
            if (x.kind!=y.kind || x.level!=y.level)
                throw std::runtime_error("mapped offshore ore changes host type or datum");
            islandPeer[a]=b;
            islandPeer[b]=a;
        }
    }
