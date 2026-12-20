    if (!dryHits.empty()) {
        const SymmetryStudy::Action act(ground);
        const auto limit=plan.ramps.size();
        const auto cliffs=std::span(rims).first(reliefCount);
        for (std::size_t k=0;k<limit;++k) {
            const auto& r=plan.ramps[k];
            if (!r.pathNode) continue;
            const auto id=SymmetryStudy::Companion(act,cliffs,r.contour);
            auto peer=SymmetryStudy::Counterpart(act,cliffs,id,rules,r,r.replacement);
            if (!peer) throw std::runtime_error("no paired grade with matching sockets");
            if (std::ranges::any_of(plan.ramps,[&](const PlannedRamp& q) {
                return q.contour==id && q.replacement==peer->replacement && q.shape->lanes==r.shape->lanes;
            })) continue;
            plan.ramps.push_back(std::move(*peer));
        }
    }
