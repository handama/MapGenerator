    // Optional study. Intersect each dry chord with the transformed terminal
    // domain of its partner. Only the two local, two-grade trunks are in scope.
    std::vector<Corridor> twins;
    if (const auto flag=std::getenv("MAP_PROBE_TRUNKS"); flag && *flag=='1') {
        if (terrain.water.primary.size()!=2 || count!=2)
            throw std::runtime_error("this probe needs two islands and two trunk requests");
        const SymmetryStudy::Action transform(map);
        const auto body=RegionInterior(terrain.water.primary.front().rims,extent);
        const auto peer=RegionInterior(terrain.water.primary.back().rims,extent);
        const auto terminal=[&](Point p) {
            return map.Contains(p) && map.InsideLocalSize(p,map.Level(p)) &&
                   survey.LevelGround(p,CliffPortApproach);
        };
        const auto paired=[&](const Corridor& c) {
            Point p=transform.Map(c.At(c.begin)),q=transform.Map(c.At(c.end));
            if (q<p) std::swap(p,q);
            if (p.x==q.x) return Corridor{0,p.x,p.y,q.y,0,false,true};
            return Corridor{1,p.y,p.x,q.x,0,false,true};
        };
        using Rank=std::tuple<int,int,int,int,int,std::uint32_t>;
        std::optional<Rank> selected;
        std::ofstream ledger;
        if (!directory.empty()) {
            ledger.open(directory/"paired-corridors.tsv");
            ledger<<"axis\tlane\tfirst\tlast\tpeer-axis\tpeer-lane\tpeer-first\tpeer-last\tplot-loss\tsupport\tconflict\tshortest-leg\n";
        }
        for (const int axis : {0,1}) for (const auto& band : axis ? body : TransposeSpans(body)) {
            Corridor a{axis,band.y,band.past,band.first,0,false,true};
            int up=-1,down=-1;
            bool valid=true;
            for (int i=band.first;i<band.past;++i) {
                const auto p=a.At(i),q=transform.Map(p);
                if (!map.Contains(q) || !Covers(peer,q) || survey.At(p).waterOwner || survey.At(q).waterOwner ||
                    map.Level(p)!=map.Level(q)) { valid=false; break; }
                if (i>band.first) {
                    const int step=map.Level(p)-map.Level(a.At(i-1));
                    if (step>0 && up<0) up=i;
                    else if (step<0 && up>=0 && down<0) down=i;
                    else if (step!=0) { valid=false; break; }
                }
                if ((up<0 || down>=0) && terminal(p) && terminal(q)) {
                    if (up<0) a.begin=std::min(a.begin,i);
                    else a.end=i;
                }
            }
            if (!valid || up<=a.begin || down<=up || a.end<down) continue;
            const auto b=paired(a);
            if (!islands.Admits(a,a.begin,a.end) || !islands.Admits(b,b.begin,b.end)) continue;
            const int support=std::max(survey.Strip(a,a.begin,a.end),survey.Strip(b,b.begin,b.end));
            if (support>=Survey::Occupied) continue;
            const int shorter=std::min({up-a.begin,down-up,a.end-down+1});
            const int risk=std::max(survey.Conflict(a,a.begin,a.end),survey.Conflict(b,b.begin,b.end));
            const int loss=std::max(islands.Impact(a,a,-1).first,islands.Impact(b,b,-1).first);
            if (ledger.is_open()) ledger<<a.axis<<'\t'<<a.lane<<'\t'<<a.begin<<'\t'<<a.end<<'\t'
                <<b.axis<<'\t'<<b.lane<<'\t'<<b.begin<<'\t'<<b.end<<'\t'<<loss<<'\t'<<support<<'\t'
                <<risk<<'\t'<<shorter<<'\n';
            const Rank rank{loss,support,risk,-shorter,a.begin-a.end,CoordinateHash(axis,a.lane,seed)};
            if (!selected || rank<*selected) {
                selected=rank;
                twins={a,b};
            }
        }
        if (twins.empty()) throw std::runtime_error("no shared dry chord through both plateaus");
    }
