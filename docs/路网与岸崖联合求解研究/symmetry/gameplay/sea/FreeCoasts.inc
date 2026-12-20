    if (SeaStudy::Active(plan) && body.kind==WaterKind::Coast && body.course.empty()
        && plan.junctions.empty() && plan.anchors.empty()) {
        const SymmetryStudy::Action action(boundary);
        // Infer the two residential rings by containment, independently of
        // the order in which a third, self-corresponding ring was emitted.
        std::vector<std::size_t> ids;
        std::vector<Contour> coasts;
        for (std::size_t i=0;i<body.rims.size();++i) {
            auto visible=ClipContourToMap(boundary,body.rims[i],owner);
            if (visible.empty()) continue;
            if (visible.size()!=1 || !visible.front().closed) return false;
            if (plan.primary.size()==3 && Covers(visible,plan.primary[2].center)) {
                auto& central=visible.front();
                if (needsShape(central)) {
                    const auto p=central.Edges().front().high;
                    ContourEditor(view,central,protectedCells,&wet).ShapeMacroGuide(
                        CoordinateHash(p.x,p.y,0x67756964u));
                    if (needsShape(central)) return false;
                    RejoinVisibleArcs(boundary,body.rims[i],visible);
                }
                continue;
            }
            ids.push_back(i);
            coasts.push_back(std::move(visible.front()));
        }
        if (coasts.size()!=2) return false;
        const auto key=[](const Contour& c) {
            const auto at=[](RimEdge e){ return std::pair{e.high.y,e.high.x}; };
            return at(*std::ranges::min_element(c.Edges(),{},at));
        };
        if (key(coasts[1])<key(coasts[0])) {
            std::swap(ids[0],ids[1]);
            std::swap(coasts[0],coasts[1]);
        }
        const auto set=[](const Contour& c) {
            return std::set<RimEdge>(c.Edges().begin(),c.Edges().end());
        };
        if (set(action.Images({coasts[0]}).front())!=set(coasts[1]))
            throw std::runtime_error("unmatched original residential coast pair");
        const auto p=coasts[0].Edges().front().high;
        ContourEditor(view,coasts[0],protectedCells,&wet).ShapeMacroGuide(
            CoordinateHash(p.x,p.y,0x67756964u));
        coasts[1]=action.Images({coasts[0]}).front();
        if (!CombineRegionRims({&coasts[0],1},{&coasts[1],1},RimOperation::Intersect).empty()) return false;
        for (std::size_t i=0;i<ids.size();++i) {
            if (needsShape(coasts[i]) ||
                std::ranges::any_of(coasts[i].Edges(),[&](RimEdge e){return !e.InMap(boundary);})) return false;
            if (plan.primary.size()==3 &&
                !CombineRegionRims({&coasts[i],1},plan.primary[2].rims,RimOperation::Intersect).empty())
                return false;
            RejoinVisibleArcs(boundary,body.rims[ids[i]],{&coasts[i],1});
        }
        return true;
    }
