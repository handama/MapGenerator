        auto request=SymmetryStudy::Counterpart(action,contours,imageId,rules,ramp,placed.replacement);
        if (!request) continue;
        auto& mate=*request;
        if (!RampWalkInsideLocalSize(ground,mate) || !DryRampFootprint(ground,wet,mate)) continue;
        if (!VisitRampFootprint(ground,mate,[&](Point p){return !claims.occupied[ground.Index(p)];})) continue;
        if (!VisitApproach(ground,mate,[&](Point p){return reserve.empty() || !reserve[ground.Index(p)];})) continue;
        const auto mateSpace=mate.Space();
        if (!held.AllowsApproaches(mateSpace) || !ramp.Space().AllowsApproaches(mateSpace) ||
            !PreservesEnclosedFaces(contours,imageId,mateSpace)) continue;
        auto& image=inserts.emplace_back(InsertRamp(mate));
