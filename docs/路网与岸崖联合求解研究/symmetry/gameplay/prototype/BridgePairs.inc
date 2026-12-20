    // Optional, same-level shortcuts must also form whole orbits. Use
    // the actual bank approaches, without relying on section ids or on
    // a material match. A direct, self-corresponding crossing counts once.
    std::size_t pairedCount=0;
    const auto countBefore=bridges.spans.size();
    if (terrain.water.primary.empty() && !candidates.empty()) {
        const SymmetryStudy::Action action(map);
        using Axis=std::tuple<Point,Point,int,bool>;
        const auto key=[&](const BridgeSpan& s,bool image) {
            auto a=s.At(-1),b=s.At(s.Length()+1);
            if (image) { a=action.Map(a); b=action.Map(b); }
            if (b<a) std::swap(a,b);
            return Axis{a,b,s.level,s.elevated};
        };
        std::map<Axis,std::size_t> catalogue;
        std::ofstream groups;
        if (!directory.empty()) {
            groups.open(directory/"optional-bridge-orbits.tsv");
            groups<<"first-x\tfirst-y\tlast-x\tlast-y\tlevel\televated\tresult\n";
        }
        const auto record=[&](const BridgeSpan& s,const char* result) {
            if (groups.is_open()) groups<<s.first.x<<'\t'<<s.first.y<<'\t'<<s.last.x<<'\t'<<s.last.y
                <<'\t'<<s.level<<'\t'<<s.elevated<<'\t'<<result<<'\n';
        };
        for (std::size_t i=0;i<candidates.size();++i)
            catalogue.try_emplace(key(candidates[i].bridge.span,false),i);
        std::vector<std::pair<std::size_t,std::size_t>> orbits;
        for (std::size_t i=0;i<candidates.size();++i) {
            const auto& s=candidates[i].bridge.span;
            auto peer=catalogue.find(key(s,true));
            if (peer==catalogue.end()) { record(s,"no-image"); continue; }
            if (peer->second>=i) orbits.emplace_back(i,peer->second);
        }
        const auto price=[&](auto pair) {
            const auto& a=candidates[pair.first];
            const auto& b=candidates[pair.second];
            return std::tuple{a.crowded||b.crowded,std::max(a.blocked,b.blocked),a.bridge.span.Length(),pair.first};
        };
        std::ranges::stable_sort(orbits,{},price);
        auto slots=remaining;
        auto allocated=map.fixtures.All();
        auto travel=baseline;
        std::vector<Site> selected;
        for (auto [i,j] : orbits) {
            const auto& a=candidates[i].bridge;
            const auto& b=candidates[j].bridge;
            const auto& s=a.span;
            const auto& t=b.span;
            const int count=i==j ? 1 : 2;
            if (slots[s.elevated]<count) continue;
            const auto left=a.Declaration(rules,map,surface),right=b.Declaration(rules,map,surface);
            if (allocated.PlacementConflict(map,left) || allocated.PlacementConflict(map,right) ||
                (i!=j && (s.Overlap(t) || left.PlacementConflict(map,right) || right.PlacementConflict(map,left)))) {
                record(s,"footprint");
                continue;
            }
            const auto useful=[&](const BridgeSpan& proposed,const BridgeSpan& opposite) {
                auto copy=travel;
                if (i!=j) opposite.Attach(copy);
                const auto [before,after]=proposed.Measure(copy);
                return BridgeBenefit(before,after,false,proposed.elevated);
            };
            if (!useful(s,t) || (i!=j && !useful(t,s))) {record(s,"bypass"); continue;}
            slots[s.elevated]-=count;
            for (std::size_t x=0;x<std::size_t(count);++x) {
                auto& site=candidates[x ? j : i];
                record(site.bridge.span,"selected");
                site.bridge.span.Attach(travel);
                allocated.Add(x ? right : left);
                selected.push_back(std::move(site));
            }
        }
        candidates=std::move(selected);
        pairedCount=candidates.size();
    }
