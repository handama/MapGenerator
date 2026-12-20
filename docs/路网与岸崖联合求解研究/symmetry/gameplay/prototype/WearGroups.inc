    const SymmetryStudy::Action action(domain);
    std::set<const PathBridge*> finished;
    for (const auto& leader : bridges.spans) {
        if (finished.contains(&leader)) continue;
        const auto& span=leader.span;
        std::vector<const PathBridge*> members{&leader};
        bool mayBreak=true;
        if (span.Repairable() && span.exitSide<0 && !span.scenic) {
            const auto a=action.Map(span.At(-1)),b=action.Map(span.At(span.Length()+1));
            const auto mate=std::ranges::find_if(bridges.spans,[&](const PathBridge& p) {
                const auto& t=p.span;
                const auto x=t.At(-1),y=t.At(t.Length()+1);
                return t.level==span.level && t.Repairable() && ((x==a && y==b) || (x==b && y==a));
            });
            if (mate==bridges.spans.end()) throw std::runtime_error("unpaired movement bridge at "+At(a));
            if (&*mate!=&leader) {
                const auto& t=mate->span;
                // A paved bridge has no gap art. Keep independent cosmetic
                // weathering when the two physical decks cannot share a cut.
                mayBreak=span.elevated==t.elevated && span.paved==t.paved && span.piers.empty() && t.piers.empty()
                    && Paired(domain,span,huts) && Paired(domain,t,huts);
                if (mayBreak) { members.push_back(&*mate); finished.insert(&*mate); }
            }
        }
        const auto apply=[&](int from,int to,bool gap,int roll) {
            const auto bounds=[&](const PathBridge* p) {
                if (p==&leader || p->span.At(-1)==action.Map(span.At(-1))) return std::pair{from,to};
                return std::pair{span.Length()-to,span.Length()-from};
            };
            std::vector<BridgeDamage> pending;
            for (auto p : members) {
                const auto [left,right]=bounds(p);
                const auto& part=p->span;
                pending.push_back({part.At(left),part.At(right),part.elevated,part.paved,gap,part.exitSide});
            }
            bool clear=true;
            if (gap && span.Repairable()) {
                auto trial=damage;
                trial.insert(trial.end(),pending.begin(),pending.end());
                const auto network=Traffic(slopes,trial);
                clear=mayBreak && std::ranges::all_of(members,[&](auto p){return ConnectedBanks(p->span,network);});
            }
            for (std::size_t index=0;index<members.size();++index) {
                const auto& link=*members[index];
                const auto& span=link.span;
                const Deck deck{span.elevated,span.paved,span.AlongX()};
                const auto [first,last]=bounds(&link);
                const auto& part=pending[index];
                log<<link.node<<'\t'<<part.begin.x<<'\t'<<part.begin.y<<'\t'<<part.end.x<<'\t'<<part.end.y<<'\t'
                    <<span.elevated<<'\t'<<span.paved<<'\t'<<gap<<'\t'<<roll;
                if (!clear) {
                    log<<"\tkept-connection\n";
                    continue;
                }
                damage.push_back(part);
