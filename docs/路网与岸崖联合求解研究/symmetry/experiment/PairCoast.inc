    // Both unsettled, closed shores are available here. Do not carry an
    // axis-dependent edit across an existing attachment.
    if (body.kind==WaterKind::Coast && plan.primary.size()==2 && plan.junctions.empty() && plan.anchors.empty()) {
        const SymmetryStudy::Action action(boundary);
        std::vector<std::size_t> ids;
        std::vector<Contour> exposed;
        for (std::size_t i=0;i<body.rims.size();++i) {
            const auto visible=ClipContourToMap(boundary,body.rims[i],owner);
            if (visible.empty()) continue;
            if (visible.size()!=1 || !visible.front().closed) throw std::runtime_error("non-free coastline");
            ids.push_back(i);
            exposed.push_back(visible.front());
        }
        if (exposed.size()!=2) throw std::runtime_error("unexpected coast count");
        // Order by the topmost vertex. The order is fixed before evaluation.
        const auto key=[](const Contour& c) {
            const auto label=[](RimEdge e){return std::pair{e.high.y,e.high.x};};
            return label(*std::ranges::min_element(c.Edges(),{},label));
        };
        if (key(exposed[1])<key(exposed[0])) {
            std::swap(ids[0],ids[1]);
            std::swap(exposed[0],exposed[1]);
        }
        const auto edges=[](const Contour& c) { return std::set<RimEdge>(c.Edges().begin(),c.Edges().end()); };
        if (edges(action.Images({exposed[0]}).front())!=edges(exposed[1]))
            throw std::runtime_error("unmatched wet and dry sides");
        auto& a=exposed.front();
        const auto root=a.Edges().front().high;
        const auto edits=ContourEditor(view,a,protectedCells,&wet).ShapeMacroGuide(CoordinateHash(root.x,root.y,0x67756964u));
        exposed[1]=action.Images({a}).front();
        const std::filesystem::path dump(_wgetenv(L"MAP_PROBE_DIR"));
        SaveContours(dump/"paired-banks.txt",exposed);
        std::ofstream log(dump/"paired-banks.tsv");
        log<<"x\ty\tedits\tfirst\ttwin\n"<<root.x<<'\t'<<root.y<<'\t'<<edits<<'\t'
           <<MeasureMacroReaches(a).size()<<'\t'<<MeasureMacroReaches(exposed[1]).size()<<'\n';
        if (!CombineRegionRims({&exposed[0],1},{&exposed[1],1},RimOperation::Intersect).empty())
            throw std::runtime_error("paired coasts collided");
        for (std::size_t i=0;i<ids.size();++i) {
            if (needsShape(exposed[i]) || std::ranges::any_of(exposed[i].Edges(),[&](auto e){return !e.InMap(boundary);}))
                return false;
            RejoinVisibleArcs(boundary,body.rims[ids[i]],{&exposed[i],1});
        }
        return true;
    }
