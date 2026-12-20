        if (!n && SeaStudy::Active(terrain.water) && SeaStudy::NeedsRelay(map)) {
            // A road demand is generated only for a complete mixed crossing.
            // Its line and fixed end stops are still built by PlanHighways.
            const SymmetryStudy::Action action(map);
            const auto& water=terrain.water;
            const auto surface=[&](Point p){return survey.At(p);};
            const auto wood=SurveyWood(terrain,{},rules,{});
            const auto& rims=wood.rims;
            std::vector<CurveRegionSource> src;
            for (const auto& coast : water.primary) src.push_back({int(src.size()+1),coast.rims});
            const CurveRegionValues coast(map.Extent(),src);
            const auto id=[&](Point p){return map.Contains(p) ? coast[map.Index(p)] : 0;};
            std::ofstream audit;
            if (!directory.empty()) {
                audit.open(directory/"mixed-survey.tsv");
                audit<<"road-island\thome-x\thome-y\tfar-x\tfar-y\taxis\tlane\tbegin\tend\tdeck-first\tdeck-last\tspace\tresult\n";
            }
            const auto log=[&](const SeaStudy::Route& road,const Corridor& c,int first,int last,int space,const char* why) {
                if (audit.is_open()) audit<<road.island<<'\t'<<road.home.x<<'\t'<<road.home.y<<'\t'
                    <<road.far.x<<'\t'<<road.far.y<<'\t'<<c.axis<<'\t'<<c.lane<<'\t'<<c.begin<<'\t'
                    <<c.end<<'\t'<<first<<'\t'<<last<<'\t'<<space<<'\t'<<why<<'\n';
            };
            for (const auto& site : wood.candidates) {
                const auto& timber=site.bridge;
                const auto& t=timber.span;
                if (!site.crossesSea || t.elevated || t.paved || !timber.optional || !t.Repairable()) continue;
                const auto a=t.At(-1),b=t.At(t.Length()+1);
                const auto r=SeaStudy::Orient(true,id(a),id(b),a,b);
                if (!r) continue;
                const auto road=r->Image(action);
                const int axis=road.home.x!=road.far.x;
                const auto along=[&](Point p){return axis ? p.x : p.y;};
                const auto [u,v]=std::minmax({along(road.home),along(road.far)});
                Corridor c{axis,axis ? road.home.y : road.home.x,u,v,0,false,true};
                if (id(road.home)!=road.island || id(road.far)!=3 || v-u-1>BridgeSpan::MaximumGroundRows) {
                    log(road,c,0,0,0,"extent");
                    continue;
                }
                PathCurve line(0,profile);
                line.allowSupport_=true;
                const auto terminal=[&](int end) {
                    const int facing=(axis ? 3 : 0)^(end*2),dir=end ? 1 : -1;
                    const int anchor=end ? v : u;
                    const int bank=id(c.At(anchor));
                    bool found=false;
                    for (int at=anchor;at>0 && at<extent;at+=dir) {
                        const auto p=c.At(at);
                        if (id(p)!=bank || !map.InsideLocalSize(p,t.level) ||
                            surface(p).waterOwner || surface(p).level!=t.level) break;
                        if (std::abs(at-anchor)<CliffPortApproach || !survey.LevelGround(p,3)) continue;
                        const auto stop=PathEnd::Stop(map,rules.PathFixtures(),profile.family,
                            {p,facing^2,CliffPort::Center},[&](Point q){return survey.At(q)==survey.At(p);});
                        if (!stop || !map.InsideLocalSize(stop->socket.cell,t.level)) continue;
                        if (std::ranges::any_of(stop->fixed->frames,[&](const auto& frame){
                            const auto q=stop->Origin()+frame.offset;
                            return !map.InsideLocalSize(q,t.level) || id(q)!=bank;
                        })) continue;
                        line.ends_[end]=*stop;
                        (end ? c.end : c.begin)=at;
                        found=true;
                        if (bank==3) break;
                    }
                    return found;
                };
                const bool left=terminal(0),right=terminal(1);
                if (!left || !right || c.end-c.begin<9) {
                    log(road,c,0,0,0,"terminal");
                    continue;
                }
                const auto support=survey.Strip(c,c.begin,c.end);
                if (support>=Survey::Occupied) {log(road,c,0,0,0,"support"); continue;}
                line.ReadTerminalLevels(map);
                line.guide_=PathCurve::OpenGuide(line.Entry(),line.Exit());
                if (line.guide_.empty()) {log(road,c,0,0,0,"guide"); continue;}
                // Keep only a single dry-to-dry low channel. No supplementary
                // crossing, unrequested cap, high span or ramp is introduced.
                PathGraph projected;
                projected.sections_.push_back(std::move(line));
                const auto hits=projected.Intersections(projected.sections_,map,surface,rims);
                if (hits.size()!=2 || BankInterval(hits).size()!=2 || hits.front().fromLevel!=hits.front().toLevel) {
                    log(road,c,0,0,0,"contacts"); continue;
                }
                const auto offers=projected.ProposePassages(hits,map,surface,rims,rules,{},{});
                if (offers.size()!=1 || !std::holds_alternative<PathBridge>(offers.front().piece)) {
                    log(road,c,0,0,0,"no-highway"); continue;
                }
                const auto& highway=std::get<PathBridge>(offers.front().piece);
                const auto& span=highway.span;
                const int f=along(span.first),l=along(span.last);
                // One bank pair is now served by this road. Preserve the other
                // approach's original full setback as well as its actual deck.
                const int margin=survey.half+BridgeSpan::HeadDepth+CliffPortApproach;
                const bool held=std::ranges::any_of(water.approaches,[&](const BankApproach& a){
                    return a.from!=road.island && a.to!=road.island &&
                        a.Overlaps(c.At(c.begin),c.At(c.end),margin);
                });
                if (!span.paved || span.elevated || highway.optional || !span.Repairable() ||
                    !span.ValidExtent() || span.level!=t.level || f!=u+1 || l!=v-1) {
                    log(road,c,f,l,!held,"landing"); continue;
                }
                if (held) {log(road,c,f,l,0,"approach"); continue;}
                const auto fixed=highway.Declaration(rules,map,surface);
                const auto mate=timber.Declaration(rules,map,surface);
                auto joint=map.fixtures.All();
                if (span.Overlap(t) || joint.PlacementConflict(map,fixed) || joint.PlacementConflict(map,mate) ||
                    fixed.PlacementConflict(map,mate) || mate.PlacementConflict(map,fixed)) {
                    log(road,c,f,l,1,"overlap");continue;
                }
                joint.Add(fixed);
                if (joint.PlacementConflict(map,mate)) {log(road,c,f,l,1,"footprint"); continue;}
                auto with=walking;
                const auto [before,after]=span.Measure(with);
                const auto [oldWalk,newWalk]=t.Measure(with);
                if (!BridgeBenefit(before,after,true,false) || !BridgeBenefit(oldWalk,newWalk,false,false) ||
                    with.Measure(road.home,r->home).status!=LocalWalkGraph::Status::Reached ||
                    with.Measure(r->home,road.home).status!=LocalWalkGraph::Status::Reached ||
                    with.Measure(road.far,r->far).status!=LocalWalkGraph::Status::Reached) {
                    log(road,c,f,l,1,"walk");continue;
                }
                const int risk=survey.Conflict(c,c.begin,c.end);
                if (risk>=10000) {log(road,c,f,l,1,"bypass"); continue;}
                c.terminalCost=4*(extent-(c.end-c.begin));
                const int cost=10*risk+c.terminalCost+int(CoordinateHash(c.lane,c.lane,seed)%90)+(axis!=preferred ? 35 : 0);
                const Option offer{c,c,-1,cost,support,islands.Impact(c,c,-1)};
                log(road,c,f,l,1,"candidate");
                if (!best || offer.Rank()<best->Rank()) best=offer;
            }
            if (!best) throw std::runtime_error("no joint highway/wood crossing with matched physical landings");
        }
