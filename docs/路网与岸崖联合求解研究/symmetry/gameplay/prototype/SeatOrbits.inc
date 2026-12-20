        // The existing search works in directed walk components. An offer
        // must connect corresponding upper and lower components, and fit
        // the other landing's local approach. Neither skin nor trail paths
        // take part in the incidence test.
        const SymmetryStudy::Action transform(ground);
        const auto high=[](const Candidate* a){return a->ramp.origin+a->ramp.shape->upperLanding;};
        const auto low=[](const Candidate* a){return a->ramp.origin+a->ramp.shape->lowerLanding;};
        const auto gap=[](Point a,Point b){return std::max(std::abs(a.x-b.x),std::abs(a.y-b.y));};
        const auto error=[&](const Candidate* a,const Candidate* b) {
            return std::max(gap(transform.Map(high(a)),high(b)),gap(transform.Map(low(a)),low(b)));
        };
        const auto crossingSteps=[](const Candidate* s) {
            const auto& shape=*s->ramp.shape;
            return shape.walk.empty() ? shape.LandingDistance() : static_cast<int>(shape.walk.size())-1;
        };
        using Partner=std::pair<const Candidate*,const Candidate*>;
        const auto scorePair=[&](Partner p) {
            const auto [a,b]=p;
            return std::tuple{error(a,b),!a->sharesMainFloor || !b->sharesMainFloor,
                a->changesNeighbour || b->changesNeighbour,
                std::max(a->score,b->score),a->score+b->score};
        };
        std::vector<Partner> links;
        std::map<std::tuple<Point,int,int>,std::vector<const Candidate*>> byUpper;
        for (auto b : seats)
            byUpper[{high(b),b->ramp.shape->lanes,b->ramp.datum}].push_back(b);
        for (auto a : seats) {
            const Point h=transform.Map(high(a)),l=transform.Map(low(a));
            const int top=land.At(ground,h),bottom=land.At(ground,l);
            if (top<0 || bottom<0) continue;
            for (int dy=-CliffPortApproach;dy<=CliffPortApproach;++dy)
                for (int dx=-CliffPortApproach;dx<=CliffPortApproach;++dx) {
                    const auto group=byUpper.find({h+Point{dx,dy},a->ramp.shape->lanes,a->ramp.datum});
                    if (group==byUpper.end()) continue;
                    for (auto b : group->second) {
                        if (b->ramp.contour<=a->ramp.contour || top!=b->upperRegion || bottom!=b->lowerRegion) continue;
                        if (land.At(ground,transform.Map(high(b)))!=a->upperRegion ||
                            land.At(ground,transform.Map(low(b)))!=a->lowerRegion) continue;
                        if (error(a,b)>CliffPortApproach) continue;
                        if ((high(b)-low(b))!=(h-l)) continue;
                        if (crossingSteps(a)!=crossingSteps(b)) continue;
                        links.emplace_back(a,b);
                    }
                }
        }
        std::ranges::stable_sort(links,{},scorePair);
        std::map<const Candidate*,std::vector<const Candidate*>> partners;
        for (const auto& [a,b] : links) { partners[a].push_back(b); partners[b].push_back(a); }
        std::erase_if(seats,[&](auto s){return !partners.contains(s);});
        const auto offer=[&](const Candidate* a,const Candidate* b,bool necessary) {
            if (!take(a->ramp,necessary)) return false;
            if (take(b->ramp,necessary)) {
                if (keepsJointWalks()) return true;
                release();
            }
            release();
            return false;
        };
