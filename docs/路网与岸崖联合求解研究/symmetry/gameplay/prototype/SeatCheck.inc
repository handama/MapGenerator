        const auto& imageArc=image.connection;
        const auto& otherRim=edited[imageArc.contour];
        mate.contour=imageArc.contour;
        mate.first=imageArc.cut.first;
        mate.last=imageArc.cut.last;
        mate.replacement.clear();
        if (!LeavesOrdinaryArcs(otherRim,imageArc.cut,RampFrames(mate))) continue;
        if (!wet.empty()) {
            const auto& profile=ProfileFor(otherRim);
            const auto right=profile.SurfaceForSide(otherRim,BoundaryProfile::RightLayer).waterOwner;
            const auto left=profile.SurfaceForSide(otherRim,BoundaryProfile::LeftLayer).waterOwner;
            if (std::ranges::any_of(otherRim.Edges(),[&](const RimEdge& e) {
                return e.InMap(surface) && (wet[surface.Index(e.high)]!=right || wet[surface.Index(e.Low())]!=left);
            })) continue;
        }
        const int hi=fitted.At(surface,mate.origin+mate.shape->upperLanding);
        const int lo=fitted.At(surface,mate.origin+mate.shape->lowerLanding);
        const auto incident=std::ranges::find_if(required,[&](const auto& item) {
            return item.second==imageId && hi==successor(item.first.first) && lo==successor(item.first.second);
        });
        if (incident==required.end() || !walks.KeepsWalks(mate,hi,lo)) continue;
