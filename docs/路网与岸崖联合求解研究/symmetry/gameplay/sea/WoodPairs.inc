    // Project the entire required crossing before either arm is registered.
    // Both the ramp reservation and the final survey use the same operation.
    // The ordinary bridge planner still records and verifies every span.
    void SelectCrossing(const TerrainPlan& terrain,const PathBridges& existing,const CliffRules& rules,
        const std::filesystem::path& directory,const LocalWalkGraph* baseline=nullptr) {
        const auto& plan=terrain.water;
        if (!SeaStudy::Active(plan)) return;
        const auto& map=terrain.levels;
        const SymmetryStudy::Action action(map);
        const bool relay=SeaStudy::NeedsRelay(map);
        const auto surface=[&](Point p){return ReadBoundaryCell(map,terrain.wet,p);};
        std::vector<CurveRegionSource> source;
        for (const auto& coast : plan.primary) source.push_back({int(source.size()+1),coast.rims});
        const CurveRegionValues coasts(map.Extent(),source);
        const auto id=[&](Point p){return map.Contains(p) ? coasts[map.Index(p)] : 0;};
        LocalWalkGraph::Regions regions;
        std::vector<std::size_t> representative;
        if (baseline) {
            regions=baseline->Components();
            representative=banks.Representatives(map,regions.label);
            std::set<std::size_t> ids(representative.begin(),representative.end());
            if (ids.contains(0) || ids.size()!=plan.primary.size())
                throw std::runtime_error("an unpaired crossing already joins two residential or relay banks");
        }
        std::map<SeaStudy::Route,std::size_t> catalogue;
        for (std::size_t i=0;i<candidates.size();++i) {
            const auto& site=candidates[i];
            const auto& bridge=site.bridge;
            const auto& span=bridge.span;
            if (!site.crossesSea || !span.Repairable() || span.elevated) continue;
            // The walk graph and BridgeLanding share this centre, including
            // when the proposed trail uses one of its lateral road sockets.
            const auto a=span.At(-1),b=span.At(span.Length()+1);
            const auto x=id(a),y=id(b);
            const auto r=SeaStudy::Orient(relay,x,y,a,b);
            if (!r) continue;
            if (baseline && (regions.label[map.Index(a)]!=representative[x-1] ||
                regions.label[map.Index(b)]!=representative[y-1])) continue;
            if (map.fixtures.All().PlacementConflict(map,bridge.Declaration(rules,map,surface)) ||
                std::ranges::any_of(existing.spans,[&](const auto& prior){return span.Overlap(prior.span).has_value();}))
                continue;
            catalogue.emplace(*r,i);
        }
        std::ofstream log;
        if (!directory.empty()) {
            log.exceptions(std::ios::failbit|std::ios::badbit);
            log.open(directory/(baseline ? "sea-crossings.tsv" : "sea-reservations.tsv"));
            log<<"island\thome-x\thome-y\tfar-x\tfar-y\tpeer-home-x\tpeer-home-y\tpeer-far-x\tpeer-far-y\tlevel\tsteps\tseat-error\tresult\n";
        }
        const auto record=[&](const SeaStudy::Route& r,const BridgeSpan& s,int error,const char* result) {
            if (!log.is_open()) return;
            const auto peer=r.Image(action);
            log<<r.island<<'\t'<<r.home.x<<'\t'<<r.home.y<<'\t'<<r.far.x<<'\t'<<r.far.y<<'\t'
               <<peer.home.x<<'\t'<<peer.home.y<<'\t'<<peer.far.x<<'\t'<<peer.far.y<<'\t'
               <<s.level<<'\t'<<s.Length()+2<<'\t'<<error<<'\t'<<result<<'\n';
        };
        using Rank=std::tuple<int,int,int,int,Point>;
        std::optional<Rank> best;
        std::optional<SeaStudy::Route> chosen;
        std::size_t first=0,second=0;
        for (const auto& [r,i] : catalogue) {
            if (r.island!=1) continue;
            const auto& a=candidates[i].bridge;
            const auto& s=a.span;
            std::size_t j=i;
            if (relay) {
                const auto peer=catalogue.find(r.Image(action));
                if (peer==catalogue.end()) continue;
                j=peer->second;
                const auto& b=candidates[j].bridge;
                const auto& t=b.span;
                if (s.level!=t.level || s.Overlap(t) || s.Length()!=t.Length()) continue;
                const auto left=a.Declaration(rules,map,surface),right=b.Declaration(rules,map,surface);
                if (left.PlacementConflict(map,right) || right.PlacementConflict(map,left)) continue;
                auto joint=map.fixtures.All();
                joint.Add(left);
                if (joint.PlacementConflict(map,right)) continue;
                if (baseline) {
                    auto with=*baseline;
                    s.Attach(with);
                    t.Attach(with);
                    if (with.Measure(r.far,peer->first.far).status!=LocalWalkGraph::Status::Reached ||
                        with.Measure(peer->first.far,r.far).status!=LocalWalkGraph::Status::Reached ||
                        with.Measure(r.home,peer->first.home).status!=LocalWalkGraph::Status::Reached ||
                        with.Measure(peer->first.home,r.home).status!=LocalWalkGraph::Status::Reached) continue;
                }
            } else if (!r.Direct(action)) continue;
            const auto& desired=plan.approaches.at(0);
            const auto delta=[](Point a,Point b) {
                const auto d=a-b;
                return std::abs(d.x)+std::abs(d.y);
            };
            const int error=delta(s.first,desired.a)+delta(s.last,desired.b);
            const Rank rank{candidates[i].crowded || candidates[j].crowded,error,
                std::max(candidates[i].blocked,candidates[j].blocked),s.Length(),s.first};
            record(r,s,error,"candidate");
            if (best && rank>=*best) continue;
            best=rank;
            chosen=r;
            first=i;
            second=j;
        }
        if (!chosen) throw std::runtime_error("no symmetric physical crossing in bank survey");
        record(*chosen,candidates[first].bridge.span,std::get<1>(*best),"selected");
        std::vector<Site> kept;
        kept.push_back(std::move(candidates[first]));
        if (second!=first) kept.push_back(std::move(candidates[second]));
        for (auto& site : candidates) if (!site.crossesSea) kept.push_back(std::move(site));
        candidates=std::move(kept);
    }
