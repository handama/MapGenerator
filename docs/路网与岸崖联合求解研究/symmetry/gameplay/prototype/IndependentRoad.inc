    // Request one independent inland road with both a rising and a
    // descending approach. No mirrored route, terminals or surfacing.
    std::optional<Corridor> localGrade;
    if (!onIslands && !through) {
        using Rank=std::tuple<int,int,int,int,std::uint32_t>;
        std::optional<Rank> bestGrade;
        for (int axis : {0,1}) for (int t=1;t<extent;++t) {
            const auto [lo,hi]=map.AxisRange(t);
            Corridor c{axis,t,lo,hi,0,false,true};
            int start=-1,up=-1,down=-1;
            const auto shelf=[&](int j) {
                const auto p=c.At(j);
                return map.InsideLocalSize(p,map.Level(p)) && survey.LevelGround(p,CliffPortApproach);
            };
            const auto offer=[&] {
                if (start<0 || up<0 || down<0 || c.end<=down) return;
                // A free road is still not allowed to consume a conjugate
                // landing with its own stop. Project the independent physical
                // slope from each directed contact, including both wings and
                // the native approaches, before scoring any terminal.
                const SymmetryStudy::Action action(map);
                int first=start,last=c.end;
                for (auto [station,step] : {std::pair{up,-1},std::pair{down-1,1}}) {
                    const auto high=action.Map(c.At(station));
                    const auto outStep=action.Map(c.At(station+step))-high;
                    const int out=int(std::ranges::find(Direction,outStep)-Direction.begin());
                    const auto& options=rules.Ramps(out);
                    const auto it=std::ranges::find(options,rules.PathRamp(BoundaryFamily::Highway,out).lanes,&RampShape::lanes);
                    if (it==options.end()) return;
                    const auto twice=it->ports[0].cell+it->ports[1].cell;
                    const auto origin=high-Point{twice.x/2,twice.y/2};
                    const RampPlacement image{&*it,origin,map.BaseLevel(),out,0,0,0};
                    const auto envelope=image.Space();
                    for (auto p : envelope.apron) {
                        if (std::abs((axis ? p.y : p.x)-t)>survey.half) continue;
                        const auto j=axis ? p.x : p.y;
                        if (j<up) first=std::max(first,j+1);
                        else if (j>=down) last=std::min(last,j-1);
                        else return;
                    }
                }
                while (first<up && !shelf(first)) ++first;
                while (last>=down && !shelf(last)) --last;
                if (first>=up || last<down) return;
                auto leg=c;
                leg.begin=first;
                leg.end=last;
                const int support=survey.Strip(leg,first,last);
                if (support>=Survey::Occupied || !islands.Admits(leg,first,last)) return;
                const int shorter=std::min({up-first,down-up,last-down+1});
                const Rank rank{support,survey.Conflict(leg,first,last),-shorter,first-last,CoordinateHash(axis,t,seed)};
                if (!bestGrade || rank<*bestGrade) { bestGrade=rank; localGrade=leg; }
            };
            for (int j=lo;j<=hi;++j) {
                const auto p=c.At(j);
                if (survey.At(p).waterOwner) {
                    offer();
                    start=up=down=-1;
                } else if (map.Level(p)==map.BaseLevel()) {
                    if (up>=0 && down<0) { down=j; c.end=j; }
                    if (shelf(j)) {
                        if (start<0) start=j;
                        if (down>=0) c.end=j;
                    }
                } else {
                    if (down>=0) { offer(); start=up=down=-1; }
                    if (start>=0 && up<0) up=j;
                }
            }
            offer();
        }
        if (!localGrade) throw std::runtime_error("no inland trunk through a plateau");
    }
