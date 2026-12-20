    // The waypoints represent 6x6 plots, whose centre is waypoint+(.5,.5).
    // Index the intersection of the two *eligible* plots in the real domain.
    if (count!=2) throw std::runtime_error("this plot survey expects two players");
    const SymmetryStudy::Action action(domain);
    std::vector<bool> allowed(floor.size());
    for (auto p : possible) allowed[domain.Index(p)]=true;
    std::array<Point,2> joint{};
    using PlotKey=std::tuple<bool,int,int,int,int,int,Point>;
    std::optional<PlotKey> selectedPair;
    for (Point p : possible) {
        Point q=action.Plot(p);
        if (!domain.Contains(q) || !allowed[domain.Index(q)]) continue;
        const auto i=domain.Index(p), j=domain.Index(q);
        if (floor[i]!=floor[j] || std::max(std::abs(p.x-q.x),std::abs(p.y-q.y))<6) continue;
        if (room[piece[i]]<minimum*(1+(piece[i]==piece[j])) || room[piece[j]]<minimum) continue;
        int shortfall=0,displacement=0,available=INT_MAX;
        bool valid=true,served=true;
        for (int side=0;side<2;++side) {
            const auto pos=side ? q : p;
            const auto idx=domain.Index(pos);
            const auto& slot=layout.slots[side];
            const int id=static_cast<int>(regions.label[idx]);
            if ((slot.island && origin[idx]!=slot.island) || (assignment[side] && assignment[side]!=id)
                || (main && std::size_t(id)!=main)) { valid=false; break; }
            if (separate && connectivity>=WaterPlan::FullConnectivity)
                served=served && principal[slot.island-1]==regions.label[idx];
            const int offset=std::max(0,targetClearance-clearance[idx]);
            shortfall=std::max(shortfall,offset*offset+std::max(0,envelope-nearby[idx]));
            displacement=std::max(displacement,Squared(pos-slot.target));
            available=std::min(available,room[piece[idx]]/(1+(piece[i]==piece[j])));
        }
        if (!valid) continue;
        const auto spacing=std::max(0,4*targetClearance*targetClearance-Squared(p-q));
        const PlotKey rank{!served,std::max(0,demand-available),shortfall+displacement+spacing,shortfall,displacement,-available,p};
        if (!selectedPair || rank<*selectedPair) { selectedPair=rank; joint={p,q}; }
    }
    if (!selectedPair) throw std::runtime_error("empty intersection of the eligible starting plots");
