    const SymmetryStudy::Action action(domain);
    const int cohort=players/2;
    if (players!=2 && players!=4)
        throw std::runtime_error("paired mineral study expects two or four players");
    const auto mate=[&](int a) { return a<cohort ? a+cohort : a-cohort; };
    const auto mirrorMask=[&](unsigned mask) {
        const unsigned low=(1u<<cohort)-1;
        return ((mask&low)<<cohort)|(mask>>cohort);
    };
    // Intersect the two independently legal domains after eroding the
    // inter-district gap. A reserved lot on either side removes the orbit.
    // Neither the surface nor the two players' starts are edited here.
    const auto assigned=district;
    Each([&](Point p,std::size_t i) {
        const int a=assigned[i];
        if (a<0 || a>=players) return;
        const auto q=action.Map(p);
        if (!domain.Contains(q)) { district[i]=-1; return; }
        const auto j=domain.Index(q);
        if (assigned[j]!=mate(a) || used[i] || used[j] || (owner[i]>=0)!=(owner[j]>=0)
            || distance[a][i]==NoRoute || distance[mate(a)][j]==NoRoute) district[i]=-1;
    });
    auto seats=Open(stages,"paired-mineral-sites.tsv",
        "first-field\thome\tmaterial\tcontest\tplayer\tpeer\tcandidates\tx\ty\tpeer-x\tpeer-y\tclearance\twalk\tpeer-walk\tgroup");
