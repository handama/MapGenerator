    // This two-island experiment keeps the normal shelf, 6x6 visibility,
    // island and walking-component filters. Rank a pair, not two independent optima.
    const SymmetryStudy::Action action(domain);
    const int cohort=count/2;
    if ((count!=2 && count!=4) || !separate || layout.slots[0].island==layout.slots[cohort].island)
        throw std::runtime_error("joint landing probe requires two independent coasts");
    // Compare actual distances to either dry end of the designated link.
    // Reverse open arcs, because legal contacts need not be reciprocal.
    const auto graph=Walking();
    const auto unreachable=std::numeric_limits<int>::max();
    using Arc=std::pair<int,int>;
    std::vector<std::vector<Arc>> incoming(graph.Size());
    for (int i=0;i<int(graph.Size());++i) if (graph.Level(i)!=MapDomain::Outside)
        graph.VisitOpenSteps(i,[&](auto step) {
            incoming[step.peer].emplace_back(step.length,i);
            return false;
        });
    const auto travel=[&](const std::vector<int>& goals) {
        std::vector<int> cost(graph.Size(),unreachable);
        std::priority_queue<Arc,std::vector<Arc>,std::greater<>> queue;
        for (auto i : goals) {
            if (!cost[i]) continue;
            queue.emplace(0,i);
            cost[i]=0;
        }
        while (!queue.empty()) {
            const auto [distance,i]=queue.top();
            queue.pop();
            if (distance!=cost[i]) continue;
            for (const auto& [length,j] : incoming[i]) if (distance+length<cost[j]) {
                cost[j]=distance+length;
                queue.emplace(cost[j],j);
            }
        }
        return cost;
    };
    // Exclude private spurs, decorative gaps and boundary exits.
    std::vector<int> mouths;
    if (principal.size()==2 && principal[0] && principal[0]==principal[1]) {
        for (const auto& link : bridges.spans) {
            const auto& span=link.span;
            if (span.scenic || span.exitSide>=0) continue;
            for (Point p : {span.At(-1),span.At(span.Length()+1)}) {
                if (!domain.Contains(p) || graph.Level(graph.Index(p))==MapDomain::Outside) continue;
                if (regions.label[graph.Index(p)]==principal[0]) mouths.push_back(graph.Index(p));
            }
        }
    }
    const auto toBridge=travel(mouths);
    const auto mode=std::getenv("MAP_PROBE_BALANCE");
    const bool balance=mode && *mode=='1';
    const bool soft=mode && *mode=='2';
    std::vector<Point> joint(count);
    std::vector<int> assigned(room.size(),0);
    struct Candidate {
        Point p;
        int level, room, radius, cost, head, spacing, formation, meeting;
        bool connected;
    };
    for (int k=0;k<cohort;++k) {
        std::array<std::vector<Candidate>,2> sides;
        std::array<std::vector<int>,2> toLeader;
        if (k) for (int side=0;side<2;++side)
            toLeader[side]=travel({graph.Index(joint[side*cohort])});
        for (int side=0;side<2;++side) for (Point p : possible) {
            const int a=k+cohort*side;
            const auto i=domain.Index(p);
            const int id=static_cast<int>(regions.label[i]);
            const auto& slot=layout.slots[a];
            if (origin[i]!=slot.island || (assignment[a] && assignment[a]!=id)) continue;
            const int available=room[piece[i]]/(assigned[piece[i]]+1);
            if (available<minimum) continue;
            const int headroom=std::min({envelope,available,capacity[id]/cohort});
            int spacing=4*targetClearance*targetClearance;
            for (int j=0;j<k;++j) for (int peer : {j,j+cohort}) {
                const auto d=joint[peer]-p;
                if (std::max(std::abs(d.x),std::abs(d.y))<6) spacing=0;
                spacing=std::min(spacing,Squared(d));
            }
            if (!spacing) continue;
            const int radius=std::min(clearance[i],targetClearance);
            const int offset=targetClearance-radius;
            const auto cost=Squared(p-slot.target)+std::max(0,headroom-nearby[i])+offset*offset;
            const bool served=connectivity<WaterPlan::FullConnectivity || principal[slot.island-1]==regions.label[i];
            Point residual=p-slot.target;
            if (k) {
                const int leader=side*cohort;
                residual=residual-(joint[leader]-layout.slots[leader].target);
            }
            const int formation=cohort==1 ? 0 : std::abs(residual.x)+std::abs(residual.y);
            const int meeting=k ? toLeader[side][i] : 0;
            if (meeting==unreachable) continue;
            const int gap=2*targetClearance-int(std::sqrt(spacing));
            sides[side].push_back({p,floor[i],headroom,radius,cost,toBridge[i],gap,formation,meeting,served});
        }
        // A target point may be inside a plateau. Preserve the requested
        // team travel scale, not a rigid offset from one arbitrarily fixed base.
        const auto offset=layout.slots[k].target-layout.slots.front().target;
        const int rendezvous=k ? std::max(std::abs(offset.x)+std::abs(offset.y),2*targetClearance) : 0;
        using Merit=std::tuple<bool,int,bool,int,int,int,int,int,int,int,std::uint32_t>;
        std::optional<Merit> chosen;
        int twins=0,chosenError=0;
        for (const auto& a : sides[0]) {
            // A 6x6 plot spans [-2,+3] relative to the waypoint; compare
            // transformed occupied squares, whose centres are at (+.5,+.5).
            const Point mapped=action.Map(a.p)+(action.op=='M' ? Point{} : Point{-1,-1});
            for (const auto& b : sides[1]) {
                if (std::max(std::abs(b.p.x-a.p.x),std::abs(b.p.y-a.p.y))<6) continue;
                const int error=Squared(mapped-b.p);
                if (!error && a.level==b.level) ++twins;
                const int move=std::abs(mapped.x-b.p.x)+std::abs(mapped.y-b.p.y);
                const int radius=std::min(a.radius,b.radius);
                const int imbalance=a.head==unreachable || b.head==unreachable ? 0 : std::abs(a.head-b.head);
                // Minimax in the same units (cells). No amplification factors.
                const int sync=std::abs(a.meeting-b.meeting);
                const int arrive=std::max(std::abs(a.meeting-rendezvous),std::abs(b.meeting-rendezvous));
                const int worst=std::max({move,targetClearance-radius,imbalance,sync,a.spacing,b.spacing,arrive});
                const Merit score{a.connected && b.connected,std::min(a.room,b.room),a.level==b.level,soft ? -worst : -error,
                    soft ? -(cohort==1 ? move : move+imbalance+sync) : -std::max(a.spacing,b.spacing),soft ? -move : radius,soft ? radius : (balance ? -imbalance : 0),
                    -std::max(a.formation,b.formation),-std::max(a.cost,b.cost),-a.cost-b.cost,
                    CoordinateHash(a.p.x,a.p.y,seed)};
                if (!chosen || score>*chosen) { chosen=score; joint[k]=a.p; joint[k+cohort]=b.p; chosenError=error; }
            }
        }
        if (!chosen) throw std::runtime_error("empty paired landing domain");
        for (int peer : {k,k+cohort}) ++assigned[piece[domain.Index(joint[peer])]];
        if (!stages.empty()) {
            std::ofstream out(stages/"joint-starts.tsv", k ? std::ios::app : std::ios::trunc);
            if (!k) out<<"first\tsecond\texact\terror2\tlevel-match\theadroom\thead-a\thead-b\n";
            const auto costAt=[&](int slot) {
                const auto value=toBridge[domain.Index(joint[slot])];
                return value==unreachable ? -1 : value;
            };
            out<<sides[0].size()<<'\t'<<sides[1].size()<<'\t'<<twins<<'\t'
               <<chosenError<<'\t'<<std::get<2>(*chosen)<<'\t'<<std::get<1>(*chosen)<<'\t'
               <<costAt(k)<<'\t'<<costAt(k+cohort)<<'\n';
        }
    }
