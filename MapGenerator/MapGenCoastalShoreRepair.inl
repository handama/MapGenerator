    // One cliff fit keeps the same source coast and theatre catalogue.
    // Different cliff contours can leave an identical blocked shore window.
    struct BackshoreSearch
    {
        using CellState = std::tuple<XY, int, int, int, int, bool, bool, bool, int, int>;
        using Window = std::tuple<int, int, int, int, unsigned, std::vector<XY>, std::set<XY>, std::vector<CellState>>;
        bool prepared = false;
        std::set<XY> oldDry, fringe;
        std::vector<Placement> sources;
        std::set<Window> failedWindows;
        XY unclosed{-1, -1};
    };

    // A complete cliff transaction can consume an old shore image yet leave
    // its low dry frames exposed directly to water behind a shared back.
    // Reconnect complete native shore chains in the original shore band;
    // neither the cliff planes nor any pre-existing surface level may move.
    bool RestoreLostCoastalShores(const Snapshot& reference,Snapshot& scene,unsigned seed,const Audit* knownReference=nullptr,
                                  bool* complete=nullptr,const std::set<XY>* requiredWet=nullptr,
                                  BackshoreSearch* search=nullptr,const Audit* knownScene=nullptr,
                                  const std::set<XY>* islandGaps=nullptr)
    {
        if(complete)*complete=true;
        const auto kind=[](const Snapshot& s,const Cell& c) {
            const auto art=s.shapes.find(c.tile);return art==s.shapes.end()?Kind::Ground:art->second.kind;
        };
        const auto bareAt=[&](const Snapshot& s, XY at) {
            const auto cell=s.cells.find(at);
            if(cell==s.cells.end() || kind(s,cell->second)!=Kind::Ground || cell->second.ramp)return false;
            for(int d=0;d<4;++d) {
                const auto n=s.cells.find({at.first+DX[d],at.second+DY[d]});
                if(n!=s.cells.end() && n->second.level==cell->second.level
                    && kind(s,n->second)==Kind::Water && OpenWater(s.shapes.at(n->second.tile)))return true;
            }
            return false;
        };
        BackshoreSearch localSearch;
        auto& coast = search ? *search : localSearch;
        coast.unclosed = {-1, -1};
        // Every contour in this fit starts from the same source shoreline.
        // Only the exposure of its old dry beach changes in each draft.
        if (!coast.prepared) {
            const auto computedReference = knownReference ? Audit{} : Check(reference);
            const auto& originalAudit = knownReference ? *knownReference : computedReference;
            for (const auto& p : originalAudit.pieces) {
                const auto& art = reference.shapes.at(p.tile);
                if (!p.complete || art.kind != Kind::Shore || art.slot >= 41) continue;
                coast.sources.push_back(p);
                for (const auto& f : art.frames) {
                    if (f.terrain == 14) coast.oldDry.emplace(p.x + f.x, p.y + f.y);
                    const int fringeWidth = islandGaps ? 3 : 2;
                    for (int y = -fringeWidth; y <= fringeWidth; ++y) for (int x = -fringeWidth; x <= fringeWidth; ++x)
                        coast.fringe.emplace(p.x + f.x + x, p.y + f.y + y);
                }
            }
            coast.prepared = true;
        }
        std::set<XY> exposed, goals;
        if (islandGaps) {
            // The whole lower island is new land. An opened edge can be in
            // its interior floor, beyond the old dry shore frames.
            exposed = *islandGaps;
            goals = exposed;
        } else {
            for (const auto at : coast.oldDry) if (bareAt(scene, at)) exposed.insert(at);
        }
        if(exposed.empty())return false;
        auto currentAudit = knownScene ? *knownScene : Check(scene);
        if (!islandGaps) for(const auto at:exposed) {
            const auto c=scene.cells.find(at);bool back=false;
            for(const auto& p:currentAudit.pieces) {
                const auto& art=scene.shapes.at(p.tile);
                if(!p.complete || p.datum!=c->second.level || (art.kind!=Kind::Cliff && art.kind!=Kind::WaterCliff))continue;
                const bool sharedBack=std::any_of(art.ports.begin(),art.ports.end(),[](const Port& e){return e.domain==Domain::Cliff && e.side==2;});
                if(!sharedBack)continue;
                for(const auto& f:art.frames)if(f.z==4 && std::abs(p.x+f.x-at.first)<=2 && std::abs(p.y+f.y-at.second)<=2)back=true;
                if(back)break;
            }
            if(back)goals.insert(at);
        }
        const auto allGoals=exposed;
        RandomMapGenerator::DiagLog("BACK-RESTORE-SCOPE exposed=%zu shared-back=%zu",allGoals.size(),goals.size());
        struct RepairGroup { std::vector<XY> cells; LandAccessWindow bounds; };
        std::vector<RepairGroup> repairs;
        while(!goals.empty()) {
            const auto start=*goals.begin();std::vector<XY> group{start};goals.erase(start);
            for(size_t q=0;q<group.size();++q)for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx) {
                const XY at{group[q].first+xx,group[q].second+yy};if(goals.erase(at))group.push_back(at);
            }
            if(group.size()>16)continue;
            int left=start.first,right=left,top=start.second,bottom=top;
            for(const auto at:group){left=(std::min)(left,at.first);right=(std::max)(right,at.first);top=(std::min)(top,at.second);bottom=(std::max)(bottom,at.second);}
            repairs.push_back({std::move(group), {left-4, top-4, right+4, bottom+4}});
        }
        if (complete) {
            const auto reachableByRepair = [&](XY at) {
                return std::any_of(repairs.begin(), repairs.end(), [&](const auto& repair) {
                    return repair.bounds.Contains(at);
                });
            };
            // These transactions can only change their edit boxes. If
            // neither a dry frame nor the open water exposing it can be
            // changed, trying alternate shore templates cannot close it.
            for (const auto at : allGoals) {
                if (reachableByRepair(at)) continue;
                const int level = scene.cells.at(at).level;
                for (int dir = 0; dir < 4; ++dir) {
                    const XY next{at.first + DX[dir], at.second + DY[dir]};
                    const auto cell = scene.cells.find(next);
                    if (cell == scene.cells.end() || cell->second.level != level || reachableByRepair(next)) continue;
                    const auto art = scene.shapes.find(cell->second.tile);
                    if (art == scene.shapes.end() || !OpenWater(art->second)) continue;
                    *complete = false;
                    coast.unclosed = at;
                    RandomMapGenerator::DiagLog("BACK-RESTORE no editable shore at=%d,%d", at.first, at.second);
                    return false;
                }
            }
        }
        bool changed=false;
        for (const auto& repair : repairs) {
            const auto& group = repair.cells;
            const auto start = group.front();
            const auto& bounds = repair.bounds;
            const int left=bounds.left, top=bounds.top, right=bounds.right, bottom=bounds.bottom;
            const int datum=scene.cells.at(start).level;
            // The existing repair rules already restrict edits to this box.
            // Keep neighbouring TMP owners and their ports as read-only context.
            constexpr int margin=6;
            const auto local=Crop(scene,left-margin,top-margin,right+margin,bottom+margin);
            BackshoreSearch::Window key;
            if (search) {
                std::vector<BackshoreSearch::CellState> cells;
                cells.reserve(local.cells.size());
                for (const auto& entry : local.cells) {
                    const auto& cell = entry.second;
                    cells.emplace_back(entry.first, cell.tile, cell.sub, cell.level, cell.ramp, cell.locked,
                                       cell.sand, cell.waterfallPlane, cell.overlay, cell.overlayData);
                }
                key = std::make_tuple(left, top, right, bottom, seed, group,
                                      requiredWet ? *requiredWet : std::set<XY>{}, std::move(cells));
                if (coast.failedWindows.count(key)) {
                    RandomMapGenerator::DiagLog("BACK-RESTORE repeated blocked footprint at=%d,%d", start.first, start.second);
                    continue;
                }
            }
            const auto localReference=Crop(reference,left-margin,top-margin,right+margin,bottom+margin);
            auto rules=ShoreClearance(local,Check(local),datum);
            if (requiredWet) rules.wet.insert(requiredWet->begin(), requiredWet->end());
            struct Choice {Placement p;int cost;};std::vector<Choice> choices;
            std::set<std::tuple<int,int,int>> seen;
            for(const auto& source:coast.sources) {
                if(source.datum!=datum)continue;bool nearSource=false;
                for(const auto& f:reference.shapes.at(source.tile).frames)for(const auto at:group)
                    nearSource|=std::abs(source.x+f.x-at.first)+std::abs(source.y+f.y-at.second)<=2;
                if(!nearSource)continue;
                for(int yy=-2;yy<=2;++yy)for(int xx=-2;xx<=2;++xx) {
                    Placement p=source;p.x+=xx;p.y+=yy;if(!seen.emplace(p.x,p.y,p.tile).second)continue;
                    bool fits=true,touches=false;int flips=0;
                    for(const auto& f:scene.shapes.at(p.tile).frames) {
                        const XY at{p.x+f.x,p.y+f.y};const auto c=scene.cells.find(at);
                        if(c==scene.cells.end() || c->second.locked || c->second.overlay>=0 || c->second.ramp || c->second.level!=datum
                            || at.first<left || at.first>right || at.second<top || at.second>bottom || !coast.fringe.count(at)
                            || !ShoreSurfaceFits(rules,at,f.terrain)){fits=false;break;}
                        const auto art=scene.shapes.find(c->second.tile);
                        if(art!=scene.shapes.end() && !OpenWater(art->second)){fits=false;break;}
                        const bool wet=kind(scene,c->second)==Kind::Water;
                        flips+=wet==(f.terrain==14);
                        for(const auto goal:group)touches|=std::abs(goal.first-at.first)+std::abs(goal.second-at.second)<=1;
                    }
                    if(fits && touches)choices.push_back({p,flips*4+std::abs(xx)+std::abs(yy)});
                }
            }
            std::stable_sort(choices.begin(),choices.end(),[](const Choice& a,const Choice& b){return a.cost<b.cost;});
            int attempts=0;bool accepted=false, reachedWholeProof=false;
            for(const auto& choice:choices) {
                if(++attempts>160)break;Snapshot trial;if(!StageReplacement(local,{}, {choice.p},trial))continue;
                bool bounded=true;
                for(auto& e:trial.cells) {
                    const auto& old=local.cells.at(e.first);
                    const bool outside=e.first.first<left || e.first.first>right || e.first.second<top || e.first.second>bottom;
                    if(outside && std::tie(old.tile,old.sub,old.level,old.ramp)!=std::tie(e.second.tile,e.second.sub,e.second.level,e.second.ramp)){bounded=false;break;}
                    if(outside || e.second.overlay>=0)e.second.locked=true;
                }
                if(!bounded)continue;
                for(const auto& f:trial.shapes.at(choice.p.tile).frames)trial.cells.at({choice.p.x+f.x,choice.p.y+f.y}).locked=true;
                ShoreJoinOptions join;
                join.requiredWet = requiredWet;
                if (islandGaps) join.mode = ShoreJoinMode::BentBank;
                if(!JoinCoast(localReference,trial,datum,seed+attempts*0x9E3779B1u,coast.fringe,join))continue;
                // These locks were only for the shore fit. Audit again
                // after restoring the original boundary and overlay locks.
                for(auto& e:trial.cells)e.second.locked=local.cells.at(e.first).locked;
                auto after=Check(trial);
                if(after.Count("shore_land_side") && FillShoreLandSides(trial,&after))after=Check(trial);
                if(after.Count("shore_sand_in_water") && ClearShoreWaterSides(trial,&after))after=Check(trial);
                bool clean=true;
                for(const auto at:group)clean&=!bareAt(trial,at);
                for(const auto& entry:trial.cells)if(bareAt(trial,entry.first) && !bareAt(local,entry.first)) {
                    clean=false;
                    break;
                }
                if(!clean)continue;
                int flips=0;
                for(const auto& e:local.cells) {
                    const auto& c=trial.cells.at(e.first);
                    if(e.second.overlay!=c.overlay || e.second.overlayData!=c.overlayData || e.second.level!=c.level){clean=false;break;}
                    const bool outside=e.first.first<left || e.first.first>right || e.first.second<top || e.first.second>bottom;
                    const auto art=scene.shapes.find(e.second.tile);
                    const bool structural=art!=scene.shapes.end() && art->second.kind!=Kind::Shore && art->second.kind!=Kind::Water;
                    const auto replacement=trial.shapes.find(c.tile);
                    const bool wetCounterpart=structural && art->second.kind==Kind::Cliff && art->second.slot<=22
                        && replacement!=trial.shapes.end() && replacement->second.kind==Kind::WaterCliff
                        && SameCliffFootprint(art->second,replacement->second);
                    if((outside || (structural && !wetCounterpart) || e.second.locked || e.second.overlay>=0)
                        && std::tie(e.second.tile,e.second.sub,e.second.ramp)!=std::tie(c.tile,c.sub,c.ramp)){clean=false;break;}
                    const bool wetBefore=kind(scene,e.second)==Kind::Water,wetAfter=kind(trial,c)==Kind::Water;
                    flips+=wetBefore!=wetAfter;
                }
                if(!clean || flips>8+int(group.size())*2)continue;
                reachedWholeProof = true;
                auto merged=scene;
                for(const auto& entry:trial.cells)merged.cells.at(entry.first)=entry.second;
                after=Check(merged);
                if(!PreservesHardConstraints(scene,merged,currentAudit,after) || !PreservesLandAccess(scene,merged))continue;
                RandomMapGenerator::DiagLog("BACK-RESTORE accepted group=%zu root=%d,%d tile=%d attempts=%d flips=%d hard=%d/%d\n",group.size(),choice.p.x,choice.p.y,choice.p.tile,attempts,flips,currentAudit.HardErrors(),after.HardErrors());
                // The next group sees this accepted shore and its proof.
                // Rejected replacements leave both untouched.
                scene=std::move(merged);
                currentAudit=std::move(after);
                accepted=changed=true;
                break;
            }
            // Only reuse local failures. Land access and the final audit
            // can change when a different part of the new cliff moves.
            if (search && attempts && !reachedWholeProof) {
                if (coast.failedWindows.size() >= 64) coast.failedWindows.clear();
                coast.failedWindows.insert(std::move(key));
            }
            RandomMapGenerator::DiagLog("BACK-RESTORE group=%zu at=%d,%d choices=%zu attempts=%d accepted=%d\n",group.size(),start.first,start.second,choices.size(),attempts,accepted);
        }
        if(complete) {
            for (const auto at : allGoals) if (bareAt(scene, at)) {
                *complete = false;
                coast.unclosed = at;
                break;
            }
        }
        return changed;
    }

    // A new back contour cannot strand a tiny ordinary upper surface on
    // its explicitly lower side. Require independent native back segments
    // and a lower wet neighbour; ambiguous corners keep their normal audit.
    bool CoastalLowBackPlanesFit(const Snapshot& original,const Snapshot& scene,
                                const std::vector<Placement>& created,const Audit& audit)
    {
        struct Segment {double ax,ay,vx,vy,high;int datum;bool fresh;};
        std::vector<Segment> segments;std::set<XY> seeds;
        std::set<std::tuple<int,int,int>> fresh;
        for(const auto& p:created)fresh.emplace(p.x,p.y,p.tile);
        const auto ordinary=[&](const Cell& c){return !scene.shapes.count(c.tile) && c.ramp>=0 && c.ramp<19;};
        for(const auto& p:audit.pieces) {
            const auto& art=scene.shapes.at(p.tile);
            if(!p.complete || art.kind!=Kind::Cliff || art.ports.size()!=2
                || !std::all_of(art.ports.begin(),art.ports.end(),[](const Port& e){return e.domain==Domain::Cliff && e.side==2;}))continue;
            const auto& a=art.ports[0];const auto& b=art.ports[1];
            const double ax=p.x+a.x+.5*DX[a.dir],ay=p.y+a.y+.5*DY[a.dir];
            const double vx=p.x+b.x+.5*DX[b.dir]-ax,vy=p.y+b.y+.5*DY[b.dir]-ay;
            const int hx=a.dir%2?0:(a.side==1?-1:1),hy=a.dir%2?(a.side==1?-1:1):0;
            const double high=vx*hy-vy*hx;if(vx*vx+vy*vy<1e-6 || std::abs(high)<1e-6)continue;
            bool changed=fresh.count({p.x,p.y,p.tile})!=0;
            if(changed) {
                changed=false;
                for(const auto& f:art.frames) {
                    const XY at{p.x+f.x,p.y+f.y};const auto old=original.cells.find(at),now=scene.cells.find(at);
                    if(old==original.cells.end() || now==scene.cells.end()
                        || std::tie(old->second.tile,old->second.sub,old->second.level,old->second.ramp)
                        !=std::tie(now->second.tile,now->second.sub,now->second.level,now->second.ramp)){changed=true;break;}
                }
            }
            segments.push_back({ax,ay,vx,vy,high,p.datum,changed});
            if(changed)for(const auto& f:art.frames)for(int yy=-4;yy<=4;++yy)for(int xx=-4;xx<=4;++xx) {
                const XY at{p.x+f.x+xx,p.y+f.y+yy};const auto c=scene.cells.find(at);
                if(c!=scene.cells.end() && ordinary(c->second) && c->second.level==p.datum+4)seeds.insert(at);
            }
        }
        std::set<XY> seen;
        for(const auto start:seeds) {
            if(!seen.insert(start).second)continue;
            const int top=scene.cells.at(start).level;bool protectedSurface=false,access=false,wet=false;
            std::vector<XY> group{start};
            for(size_t q=0;q<group.size();++q) {
                const auto& c=scene.cells.at(group[q]);protectedSurface|=c.locked || c.overlay>=0;
                for(int d=0;d<4;++d) {
                    const XY at{group[q].first+DX[d],group[q].second+DY[d]};const auto n=scene.cells.find(at);if(n==scene.cells.end())continue;
                    const auto& next=n->second;const auto art=scene.shapes.find(next.tile);
                    if(ordinary(next) && next.level==top) {
                        if(seen.insert(at).second)group.push_back(at);
                    } else if((ordinary(next) && (next.ramp || c.ramp) && std::abs(next.level-top)<=1)
                        || (art!=scene.shapes.end() && (art->second.kind==Kind::Ramp || art->second.kind==Kind::HighBridge)))access=true;
                    if(next.level!=top-4 || art==scene.shapes.end())continue;
                    const auto* frame=FrameAt(art->second,next.sub);
                    wet|=OpenWater(art->second) || (art->second.kind==Kind::Shore && frame && (frame->terrain==9 || frame->terrain==10));
                }
            }
            if(group.size()>16 || protectedSurface || access || !wet)continue;
            bool low=true,freshWitness=false;
            for(const auto at:group) {
                double best=16.01;int expected=0,witnesses=0;bool ambiguous=false;
                for(const auto& s:segments) {
                    if(s.datum!=top-4)continue;
                    const double length=s.vx*s.vx+s.vy*s.vy;
                    const double t=(std::max)(0.0,(std::min)(1.0,((at.first-s.ax)*s.vx+(at.second-s.ay)*s.vy)/length));
                    const double x=at.first-s.ax-t*s.vx,y=at.second-s.ay-t*s.vy,distance=x*x+y*y;
                    const double cross=s.vx*(at.second-s.ay)-s.vy*(at.first-s.ax);
                    if(distance>16 || std::abs(cross)<1e-6)continue;
                    const int side=cross*s.high<0?-1:1;
                    if(side<0){++witnesses;freshWitness|=s.fresh;}
                    if(distance<best-1e-6){best=distance;expected=side;ambiguous=false;}
                    else if(std::abs(distance-best)<1e-6 && expected!=side)ambiguous=true;
                }
                if(expected!=-1 || ambiguous || witnesses<2){low=false;break;}
            }
            if(low && freshWitness) {
                RandomMapGenerator::DiagLog("COAST-BACK-PLANE rejected isolated=%zu at=%d,%d upper=%d lower=%d",group.size(),start.first,start.second,top,top-4);
                return false;
            }
        }
        return true;
    }
