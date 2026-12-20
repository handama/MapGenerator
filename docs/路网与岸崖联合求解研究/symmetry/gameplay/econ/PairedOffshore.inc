            // A self-mapped island owns whole cell orbits. For distinct
            // hosts each frontier step contributes one cell per island.
            // Retain the stock size roll, native erosion and smoothing.
            poses.front()={Point{},Point{1,0},Point{0,1}};
            const int pairedDistrict=copies+islandPeer[island];
            if (twoIslands) {
                const auto origin=action.Map(Point{});
                poses[1]={origin,action.Map(Point{1,0})-origin,action.Map(Point{0,1})-origin};
            }
            const auto roll=CoordinateHash(island,0,seed^0x4e85du);
            const bool futureRing=gems && count>=12 && (roll>>9)%4==0;
            std::optional<Point> hub;
            if (pillars || futureRing) {
                // One pillar must lie on the fixed locus. Reserve its
                // eight-cell ring plus the normal inter-field gap while
                // locating gems, without marking anything on the map.
                std::tuple<int,std::uint32_t> best;
                for (const auto p : queue) {
                    const auto i=domain.Index(p);
                    const auto q=action.Map(p);
                    if (district[i]!=first || (!twoIslands && q!=p) || !open(q,pairedDistrict,cells[i].elevation)) continue;
                    const int space=std::min(clearance[i],clearance[domain.Index(q)]);
                    if (space<2) continue;
                    const auto rank=std::tuple{std::min(3,space),CoordinateHash(p.x,p.y,seed)};
                    if (!hub || rank>best) { hub=p; best=rank; }
                }
            }
            if (pillars) {
                if (!hub) throw std::runtime_error("relay island lacks a fixed, free 3x3 ore ring");
                offsets.push_back(*hub);
                for (int d=0;d<8;++d) offsets.push_back(*hub+GridStep(d));
            } else {
                const auto canonical=[&](Point p) { return twoIslands ? p : std::min(p,action.Map(p)); };
                std::vector<bool> valid(cells.size());
                for (const auto p : queue) {
                    const auto i=domain.Index(p);
                    if (district[i]!=first || !open(action.Map(p),pairedDistrict,cells[i].elevation)) continue;
                    if (hub && std::max(std::abs(p.x-hub->x),std::abs(p.y-hub->y))<=2) continue;
                    valid[i]=true;
                }
                // Label connected components in the quotient graph once.
                // Prefer capacity, then a compact site near the fixed locus.
                std::vector<bool> seen(cells.size());
                using SiteRank=std::tuple<int,int,std::uint32_t>;
                std::optional<std::pair<int,SiteRank>> best;
                Point center{};
                for (const auto p : queue) {
                    const auto i=domain.Index(p);
                    if (!valid[i] || seen[i] || canonical(p)!=p) continue;
                    const int level=cells[i].elevation;
                    const auto rank=[&](Point u) {
                        const auto v=action.Map(u);
                        const int gap=std::min(clearance[domain.Index(u)],clearance[domain.Index(v)]);
                        return SiteRank{std::min(radius+1,gap),twoIslands ? 0 : -Dist2(u,v),CoordinateHash(u.x,u.y,salt)};
                    };
                    std::vector<Point> component{p};
                    seen[i]=true;
                    int capacity=0;
                    bool fixedPoint=false;
                    Point base=p;
                    for (std::size_t k=0;k<component.size();++k) {
                        const auto u=component[k];
                        const bool fixed=twoIslands || action.Map(u)==u;
                        capacity+=fixed ? 1 : 2;
                        fixedPoint|=fixed;
                        if (rank(u)>rank(base)) base=u;
                        for (auto d : Direction) {
                            const auto q=canonical(u+d);
                            if (!domain.Contains(q)) continue;
                            const auto j=domain.Index(q);
                            if (seen[j] || !valid[j] || cells[j].elevation!=level) continue;
                            seen[j]=true;
                            component.push_back(q);
                        }
                    }
                    int usable=std::min(capacity,deposits);
                    if (!fixedPoint) usable-=usable%2;
                    const auto score=std::pair{usable,rank(base)};
                    if (!best || score>*best) { best=score; center=base; }
                }
                if (!best || best->first<4)
                    throw std::runtime_error("relay island lacks four legal gem cells in one symmetric component");
                using Entry=std::tuple<int,std::uint32_t,Point>;
                std::priority_queue<Entry,std::vector<Entry>,std::greater<>> frontier;
                std::set<Point> marked{center};
                frontier.emplace(0,0,center);
                const int level=cells[domain.Index(center)].elevation;
                // Admit fixed cells in pairs when the remaining count is
                // even. Committing one early could strand a single cell
                // on the half-turn whose only fixed point we just used.
                const int target=best->first;
                std::optional<Point> pending;
                while (!frontier.empty() && int(offsets.size())<target) {
                    const auto u=std::get<2>(frontier.top());
                    frontier.pop();
                    const auto v=action.Map(u);
                    const int left=target-int(offsets.size());
                    if (twoIslands) {
                        offsets.push_back(u);
                    } else if (u!=v) {
                        if (left>=2) { offsets.push_back(u); offsets.push_back(v); }
                    } else if (left%2) {
                        offsets.push_back(u);
                    } else if (pending) {
                        offsets.push_back(*pending);
                        offsets.push_back(u);
                        pending.reset();
                    } else pending=u;
                    for (auto d : Direction) {
                        const auto q=canonical(u+d);
                        if (!domain.Contains(q)) continue;
                        const auto j=domain.Index(q);
                        if (!valid[j] || cells[j].elevation!=level || !marked.insert(q).second) continue;
                        const int radial=std::min(Dist2(q,center),Dist2(action.Map(q),center));
                        frontier.emplace(radial,CoordinateHash(q.x,q.y,salt),q);
                    }
                }
            }
