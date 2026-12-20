    auto styles=MakePavingWaves(guides.size(),water,wave);
    // The large turns already belong to the shared plan. Independent
    // variation is at the scale of one native corner. Invert the profile's
    // own linear StyleOffset law instead of sampling another random course.
    for (std::size_t id=0;id<styles.size();++id) {
        auto& style=styles[id];
        const auto& source=id<guides.size() ? guides[id] : water.shores[id-guides.size()];
        const auto& rule=ProfileFor(source).curve;
        if (!style.strength || rule.maximumOffset<=rule.minimumOffset) continue;
        const auto room=std::clamp(rule.cornerRoom,rule.minimumOffset,rule.maximumOffset);
        const double limit=100.*(room-rule.minimumOffset)/(rule.maximumOffset-rule.minimumOffset);
        style.multiplier=std::min(style.multiplier,limit/style.strength);
        for (auto& s : style.samples) s.multiplier=std::min(s.multiplier,limit/style.strength);
    }
