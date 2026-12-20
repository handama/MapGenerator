    void SelectCrossing(const TerrainPlan& terrain,const PathBridges& existing,const CliffRules& rules,
        const std::filesystem::path& directory,const LocalWalkGraph* baseline=nullptr) {
        const auto& plan=terrain.water;
        if (!SeaStudy::Active(plan)) return;
        const auto& map=terrain.levels;
        const SymmetryStudy::Action action(map);
        if (plan.primary.size()!=3 || !SeaStudy::NeedsRelay(map))
            throw std::runtime_error("mixed bridge study requires two residential islands and a relay");
        const auto surface=[&](Point p){return ReadBoundaryCell(map,terrain.wet,p);};
        std::vector<CurveRegionSource> source;
        for (const auto& coast : plan.primary) source.push_back({int(source.size()+1),coast.rims});
        const CurveRegionValues coasts(map.Extent(),source);
        const auto id=[&](Point p){return map.Contains(p) ? coasts[map.Index(p)] : 0;};
        const auto route=[&](const BridgeSpan& s) {
            const auto a=s.At(-1),b=s.At(s.Length()+1);
            return SeaStudy::Orient(true,id(a),id(b),a,b);
        };
        const PathBridge* road=nullptr;
        for (const auto& earlier : existing.spans) {
            const auto& s=earlier.span;
            if (s.exitSide>=0 || id(s.At(-1))==id(s.At(s.Length()+1))) continue;
            if (road || !s.Repairable() || !s.paved || earlier.optional || s.elevated || !route(s))
                throw std::runtime_error("unexpected prior bridge between primary islands");
            road=&earlier;
        }
        if (!road) throw std::runtime_error("mixed candidate lost the planned highway before ramp protection");
        const auto paved=*route(road->span),expected=paved.Image(action);
        LocalWalkGraph::Regions regions;
        std::vector<std::size_t> ids;
        if (baseline) {
            regions=baseline->Components();
            ids=banks.Representatives(map,regions.label);
            if (ids.size()!=3 || ids[paved.island-1]!=ids[2] || ids[expected.island-1]==ids[2] ||
                !ids[0] || !ids[1] || !ids[2])
                throw std::runtime_error("the highway did not join exactly the designated bank and relay");
        }
        std::ofstream audit;
        if (!directory.empty()) {
            audit.open(directory/(baseline ? "mixed-final.tsv" : "mixed-reserve.tsv"));
            audit<<"kind\tisland\thome-x\thome-y\tfar-x\tfar-y\tlevel\tsteps\tresult\n";
        }
        const auto record=[&](const char* kind,const SeaStudy::Route& r,const BridgeSpan& s,const char* why) {
            if (audit.is_open()) audit<<kind<<'\t'<<r.island<<'\t'<<r.home.x<<'\t'<<r.home.y<<'\t'
                <<r.far.x<<'\t'<<r.far.y<<'\t'<<s.level<<'\t'<<s.Length()+2<<'\t'<<why<<'\n';
        };
        record("highway",paved,road->span,"planned");
        std::optional<std::size_t> chosen;
        for (std::size_t i=0;i<candidates.size();++i) {
            const auto& site=candidates[i];
            const auto& link=site.bridge;
            const auto& span=link.span;
            if (!site.crossesSea || span.paved || !link.optional || !span.Repairable() || span.elevated) continue;
            const auto r=route(span);
            if (!r || r->island!=expected.island) continue;
            if (*r!=expected || span.level!=road->span.level || span.Length()!=road->span.Length()) {
                record("trail",*r,span,"not-mate");
                continue;
            }
            if (map.fixtures.All().PlacementConflict(map,link.Declaration(rules,map,surface)) ||
                std::ranges::any_of(existing.spans,[&](const auto& prior){return span.Overlap(prior.span).has_value();})) {
                record("trail",*r,span,"occupied");
                continue;
            }
            if (baseline) {
                if (regions.label[map.Index(r->home)]!=ids[r->island-1] ||
                    regions.label[map.Index(r->far)]!=ids[2]) continue;
                auto after=*baseline;
                const auto [without,with]=span.Measure(after);
                if (!BridgeBenefit(without,with,false,false)) continue;
                if (after.Measure(r->home,paved.home).status!=LocalWalkGraph::Status::Reached ||
                    after.Measure(paved.home,r->home).status!=LocalWalkGraph::Status::Reached ||
                    after.Measure(paved.far,r->far).status!=LocalWalkGraph::Status::Reached ||
                    after.Measure(r->far,paved.far).status!=LocalWalkGraph::Status::Reached) continue;
            }
            chosen=i;
            record("trail",*r,span,"selected");
            break;
        }
        if (!chosen) throw std::runtime_error("missing the projected wood mate of the actual highway landing");
        std::vector<Site> kept;
        kept.push_back(std::move(candidates[*chosen]));
        for (auto& site : candidates) if (!site.crossesSea) kept.push_back(std::move(site));
        candidates=std::move(kept);
    }
