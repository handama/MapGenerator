    if (SeaStudy::Active(plan)) {
        SymmetryStudy::Pair(map,plan.primary);
        if (SeaStudy::NeedsRelay(map)) {
            const SymmetryStudy::Action action(map);
            const int sum=map.Width()+map.Height();
            // Select one free axis position against both original coasts.
            // Its whole noise window, including the shore margin, must fit.
            constexpr int reach=BankApproach::Apron;
            constexpr int radius=reach+BankApproach::HalfWidth;
            constexpr int margin=radius+ShoreClearance;
            std::optional<Point> center;
            std::tuple<int,int,unsigned> best;
            for (int x=1;x<map.Extent();++x) {
                const Point p{x,action.Map(Point{x,0}).y};
                if (p!=action.Map(p)) continue;
                bool open=true;
                for (int dx : {-margin,margin}) for (int dy : {-margin,margin})
                    open&=map.InsideLocalSize(p+Point{dx,dy},0);
                if (!open) continue;
                int space=map.Extent();
                for (const auto& island : plan.primary) {
                    if (Covers(island.rims,p)) { open=false; break; }
                    for (const auto& rim : island.rims) for (const auto& edge : rim.Edges()) {
                        const auto d=p-edge.high;
                        space=std::min(space,std::max(std::abs(d.x),std::abs(d.y)));
                    }
                }
                if (!open || space<margin) continue;
                const auto score=std::tuple{std::abs(2*x-sum),-space,CoordinateHash(p.x,p.y,seed)};
                if (!center || score<best) { center=p; best=score; }
            }
            if (!center) throw std::runtime_error("no shared island envelope on reflection axis");
            // Start with room for two three-lane approaches. Only the
            // envelope is geometric. Ordinary shore art is chosen later.
            const Point p=*center;
            std::vector<RegionSpan> core;
            for (int y=-reach+1;y<reach;++y)
                core.push_back({p.y+y,p.x-reach+1,p.x+reach});
            const auto spans=SelectAnchoredPlateau(map,core,p-Point{radius,radius},
                p+Point{radius+1,radius+1},seed^0x43e51a62u,{},0,4*reach*reach);
            const auto starter=OutlineRegionSpans(spans,true);
            auto rim=CombineRegionRims(starter,action.Images(starter),RimOperation::Join);
            if (rim.size()!=1 || !rim.front().closed || !Covers(rim,p))
                throw std::runtime_error("central transfer island lost its shore");
            const int area=RegionArea(map,RegionInterior(rim,map.Extent()));
            // Register after dividing the residential land. The existing
            // forest and final bank audit see the third required component.
            // No start slot, team or bonus offshore economy is introduced.
            plan.primary.push_back({p,0,area,area,std::move(rim)});
            plan.settlement.coasts.push_back({p,0,0,plan.settlement.coasts.front().link});
        }
    }
