    if (SeaStudy::Active(*this)) {
        const SymmetryStudy::Action action(map);
        const bool relay=SeaStudy::NeedsRelay(map);
        std::map<SeaStudy::Route,const BankApproach*> surveyed;
        for (const auto& c : choices)
            if (auto r=SeaStudy::Orient(relay,c.from,c.to,c.a,c.b)) surveyed.emplace(*r,&c);
        using Rank=std::tuple<int,int,Point>;
        std::optional<Rank> best;
        for (const auto& [r,c] : surveyed) {
            if (r.island!=1) continue;
            const auto* peer=c;
            if (relay) {
                const auto it=surveyed.find(r.Image(action));
                if (it==surveyed.end()) continue;
                peer=it->second;
                if (c->Overlaps(peer->a,peer->b,BankApproach::Apron) ||
                    peer->Overlaps(c->a,c->b,BankApproach::Apron)) continue;
            } else if (!r.Direct(action)) continue;
            const Rank rank{-std::min(c->slack,peer->slack),c->length,c->a};
            if (best && rank>=*best) continue;
            best=rank;
            approaches={*c};
            if (relay) approaches.push_back(*peer);
        }
        if (!best) throw std::runtime_error("no corresponding bank approaches for the residential islands");
        return;
    }
