#include "pch.h"
#include "MapGen.h"
#include "MapGenConnectionAudit.h"
#include "MapGenHillSurface.h"
#include "MapGenRoadConnections.h"
#include "MapGenWoodBridges.h"
#include <algorithm>
#include <cmath>
#include <set>
#include <sstream>
#include <tuple>
#include <functional>

namespace MapGenConnections
{
    namespace {
        constexpr int dx[4]={0,1,0,-1},dy[4]={-1,0,1,0};
        using Anchor=std::tuple<int,int,int>;
        using Key=std::tuple<int,int,int,int,int,Domain>;
        const Frame* FindFrame(const Shape& s,int sub) {
            for(const auto& f:s.frames)if(f.sub==sub)return &f;
            return nullptr;
        }
        Kind CellKind(const Snapshot& s,const Cell& c) {
            const auto i=s.shapes.find(c.tile);return i==s.shapes.end()?Kind::Ground:i->second.kind;
        }
        bool OrdinaryWater(const Snapshot& s,const Cell& c) {
            const auto shape=s.shapes.find(c.tile);
            return shape!=s.shapes.end() && shape->second.kind==Kind::Water && !shape->second.frames.empty()
                && shape->second.slot!=7 && shape->second.slot!=8 && shape->second.slot!=14;
        }
        bool Walkable(const Snapshot& s,const Cell& c) {
            if(c.ramp<0 || c.ramp>=19)return false;
            const auto kind=CellKind(s,c);if(kind==Kind::Ground)return true;
            if(kind!=Kind::Ramp && kind!=Kind::Shore && kind!=Kind::WoodBridge && kind!=Kind::WaterBridge)return false;
            const auto shape=s.shapes.find(c.tile);const auto* frame=FindFrame(shape->second,c.sub);if(!frame)return false;
            // Ramp TMPs include both walkable ground and impassable rock.
            // The shore's dry sand cells are also real walkable surfaces.
            return kind==Kind::Shore?frame->terrain==14:frame->terrain!=15;
        }
        int SurfaceRamp(const Snapshot& s,const Cell& c) {
            const auto kind=CellKind(s,c);
            if(kind==Kind::Ground) {
                if(!s.surfaceRamps)return -1;
                const auto found=s.surfaceRamps->find({c.tile,c.sub});
                return found==s.surfaceRamps->end()?-1:found->second;
            }
            if((kind==Kind::Ramp || kind==Kind::Shore || kind==Kind::WoodBridge || kind==Kind::WaterBridge) && Walkable(s,c)) {
                const auto* frame=FindFrame(s.shapes.at(c.tile),c.sub);
                return frame?frame->ramp:-1;
            }
            return -1;
        }
    }

    bool IsCliffBackCovered(const Snapshot& scene,XY at)
    {
        const auto own=scene.cells.find(at);
        if(own==scene.cells.end() || own->second.ramp)return false;
        const auto terrain=[&](const Cell& c) {
            const auto shape=scene.shapes.find(c.tile);
            if(shape!=scene.shapes.end()) {
                const auto* f=FindFrame(shape->second,c.sub);
                return f?f->terrain:-1;
            }
            if(scene.surfaceTerrains) {
                const auto found=scene.surfaceTerrains->find({c.tile,c.sub});
                return found==scene.surfaceTerrains->end()?-1:found->second;
            }
            // Hand-authored geometry fixtures historically have no TMP table.
            return 0;
        };
        const auto& c=own->second;const int floor=terrain(c);
        if(floor!=0 && floor!=13)return false;
        const auto shape=scene.shapes.find(c.tile);
        if(shape!=scene.shapes.end()) {
            const auto* f=FindFrame(shape->second,c.sub);if(!f || f->ramp)return false;
        } else if(scene.surfaceRamps) {
            const auto ramp=scene.surfaceRamps->find({c.tile,c.sub});
            if(ramp!=scene.surfaceRamps->end() && ramp->second)return false;
        }
        bool covered=false;
        for(int delta:{1,2}) {
            const auto high=scene.cells.find({at.first+delta,at.second+delta});
            if(high==scene.cells.end() || high->second.level<c.level+4)continue;
            const int type=terrain(high->second);
            if(type==7 || type==8 || type==15){covered=true;break;}
        }
        if(!covered)return false;
        if(c.overlay>=74 && c.overlay<=101)return false;
        for(int lane=-1;lane<=1;++lane) {
            const auto x=scene.cells.find({at.first,at.second+lane}),y=scene.cells.find({at.first+lane,at.second});
            if((x!=scene.cells.end() && x->second.overlay==MapGenWoodBridges::OverlayX)
                || (y!=scene.cells.end() && y->second.overlay==MapGenWoodBridges::OverlayY))return false;
        }
        return true;
    }

    std::vector<MapGenRoads::BridgeLanding> RoadBridgeLandings(const Snapshot& scene)
    {
        std::vector<MapGenRoads::BridgeLanding> result;
        for(const auto& e:scene.cells) {
            const auto& c=e.second;const int x=e.first.first,y=e.first.second,o=c.overlay;
            if(c.overlayData==1 && (o==92 || o==94 || o==96 || o==98))result.push_back(MapGenRoads::LowBridgeLanding(x,y,c.level,o));
            if(c.sub)continue;const auto found=scene.shapes.find(c.tile);
            if(found==scene.shapes.end() || found->second.kind!=Kind::WoodBridge)continue;
            const auto* f=FindFrame(found->second,0);if(!f)continue;
            for(const auto& h:MapGenWoodBridges::Heads)if(h.slot==found->second.slot) {
                const int dir=h.dx==1?6:h.dx==-1?2:h.dy==1?0:4;
                result.push_back({x+h.entryX,y+h.entryY,c.level-f->z+4,dir});
            }
        }
        for(auto& bank:result)for(int lane=-1;lane<=1;++lane) {
            const auto c=scene.cells.find({bank.x+(MapGenRoads::DY[bank.dir]?lane:0),bank.y+(MapGenRoads::DX[bank.dir]?lane:0)});
            if(c==scene.cells.end() || c->second.level!=bank.z || c->second.ramp
                || CellKind(scene,c->second)==Kind::Shore || CellKind(scene,c->second)==Kind::Water
                || CellKind(scene,c->second)==Kind::Cliff || CellKind(scene,c->second)==Kind::WaterCliff
                || IsCliffBackCovered(scene,c->first))bank.direct=false;
        }
        return result;
    }

    std::vector<Port> PortsFor(Kind kind,int slot,int family)
    {
        std::vector<Port> ports;
        const auto add=[&](MicroCliffEnd e,Domain domain,int datum=0) {
            if(e.dir>=0)ports.push_back({e.x,e.y,e.dir,e.side,datum,domain});
        };
        if(kind==Kind::Cliff && slot>=1 && slot<=40)
            for(const auto& e:MicroCliffLinks(slot).ends)add(e,Domain::Cliff);
        if(kind==Kind::WaterCliff) {
            if(slot>=1 && slot<=22)for(const auto& e:MicroCliffLinks(slot).ends)add(e,Domain::Cliff);
            // Measured from the six native transitions in the teaching map.
            // The first two ports carry the cliff datum; the third is shore.
            if(slot==23) {add({0,0,0,2},Domain::Cliff);add({1,1,1,1},Domain::Cliff);add({0,1,3,1},Domain::Shore);}
            if(slot==24 || slot==26) {
                add({0,0,0,1},Domain::Cliff);add({0,0,3,1},Domain::Cliff);
                add({slot==24?0:1,slot==24?1:0,1,1},Domain::Shore);
            }
            if(slot==25 || slot==27) {
                add({0,0,3,1},Domain::Cliff);add({0,0,0,1},Domain::Cliff);
                add({slot==25?1:0,slot==25?0:1,2,1},Domain::Shore);
            }
            if(slot==28) {add({0,0,3,2},Domain::Cliff);add({1,1,2,1},Domain::Cliff);add({1,0,0,1},Domain::Shore);}
        }
        if(kind==Kind::Shore && slot>=1 && slot<=42)
            for(const auto& e:MicroShoreLinks(slot).ends)add(e,Domain::Shore);
        if(kind==Kind::WaterBridge) {
            // The two banks have independent shore chains. The middle two
            // rows/columns carry the native shallow crossing artwork.
            if(slot==1) {
                add({0,0,3,1},Domain::Shore);add({1,0,1,1},Domain::Shore);
                add({0,3,3,2},Domain::Shore);add({1,3,1,2},Domain::Shore);
            } else if(slot==2) {
                add({0,0,0,1},Domain::Shore);add({0,1,2,1},Domain::Shore);
                add({3,0,0,2},Domain::Shore);add({3,1,2,2},Domain::Shore);
            }
        }
        if(kind==Kind::Ramp)add(MicroRampEnd(slot),Domain::Cliff);
        if(kind==Kind::WoodBridge) {
            if(slot==1 || slot==2) {add({0,0,0,1},Domain::Cliff);add({0,4,2,1},Domain::Cliff);}
            if(slot==3) {add({1,0,0,2},Domain::Cliff);add({1,4,2,2},Domain::Cliff);}
            if(slot==4 || slot==5) {add({0,0,3,1},Domain::Cliff);add({4,0,1,1},Domain::Cliff);}
            if(slot==6) {add({0,1,3,2},Domain::Cliff);add({4,1,1,2},Domain::Cliff);}
        }
        if(kind!=Kind::Waterfall || family<0 || family>3 || slot<1 || slot>4)return ports;
        const bool horizontal=family>=2,front=family==0 || family==2;
        const bool cap=slot==1 || slot==4,start=horizontal?slot==1:slot==4;
        const int span=slot==2?1:2;
        const auto body=[&](int u,int dir) {
            ports.push_back({horizontal?u:0,horizontal?0:u,dir,family+1,0,Domain::WaterfallBody});
        };
        if(!cap || !start)body(0,horizontal?3:0);
        if(!cap || start)body(span-1,horizontal?1:2);
        if(!cap)return ports;
        add(WaterfallCliffEnd(family,slot),Domain::Cliff);
        const int ordinary=start?(horizontal?9:1):(horizontal?25:17);
        for(bool before:{true,false}) {
            const int v=before?-2:(front?4:2),z=before?(front?4:0):(front?0:4);
            for(const auto& e:MicroShoreLinks(ordinary).ends) {
                const int x=(horizontal?0:v)+e.x+dx[e.dir],y=(horizontal?v:0)+e.y+dy[e.dir];
                const int u=horizontal?x:y,n=horizontal?y:x;
                if(u>=0 && u<2 && n>=0 && n<(front?4:2))add({x,y,e.dir^2,e.side},Domain::Shore,z);
            }
        }
        return ports;
    }

    int CliffMaterial(const Shape& shape,const Port& port)
    {
        if(port.domain!=Domain::Cliff || port.side==2)return 0;
        if(shape.kind==Kind::Cliff && shape.slot>=23)return 0;
        if(shape.kind==Kind::WaterCliff) {
            if(shape.slot<=22)return 2;
            if(shape.slot==23 || shape.slot==28)return 2;
            const bool wetLeft=shape.slot==24 || shape.slot==26;
            return (port.dir==3)==wetLeft?2:1;
        }
        if(shape.kind==Kind::WoodBridge && (shape.slot==2 || shape.slot==5))return 2;
        return 1;
    }

    bool CompatibleCliffPorts(const Shape& a,const Port& pa,const Shape& b,const Port& pb)
    {
        if((a.kind==Kind::WaterCliff && a.slot<=22 && b.kind==Kind::Ramp)
            || (b.kind==Kind::WaterCliff && b.slot<=22 && a.kind==Kind::Ramp))return false;
        const int ma=CliffMaterial(a,pa),mb=CliffMaterial(b,pb);
        return !ma || !mb || ma==mb;
    }

    int EnclosedCliffGroundPlane(const Snapshot& scene,XY at,std::vector<XY>* enclosed)
    {
        if(enclosed)enclosed->clear();
        const auto ground=scene.cells.find(at);
        if(ground==scene.cells.end() || ground->second.ramp || CellKind(scene,ground->second)!=Kind::Ground
            || ground->second.level<4)return -1;
        const int top=ground->second.level,datum=top-4;
        std::vector<XY> group{at};std::set<XY> visited{at};
        std::vector<std::pair<XY,XY>> rim;
        int left=at.first,right=at.first,north=at.second,south=at.second;
        for(size_t n=0;n<group.size();++n)for(int d=0;d<4;++d) {
            const XY xy{group[n].first+dx[d],group[n].second+dy[d]};
            const auto c=scene.cells.find(xy);if(c==scene.cells.end())return -1;
            if(CellKind(scene,c->second)==Kind::Ground) {
                if(c->second.ramp || c->second.level!=top)return -1;
                if(!visited.insert(xy).second)continue;
                left=(std::min)(left,xy.first);right=(std::max)(right,xy.first);
                north=(std::min)(north,xy.second);south=(std::max)(south,xy.second);
                if(group.size()>=49 || right-left>=7 || south-north>=7)return -1;
                group.push_back(xy);
            } else rim.emplace_back(group[n],xy);
        }
        std::set<Anchor> seen;int backs=0;
        for(const auto& edge:rim) {
            const auto c=scene.cells.find(edge.second);
            const auto art=scene.shapes.find(c->second.tile);
            if(art==scene.shapes.end())return -1;
            const auto& shape=art->second;const auto* frame=FindFrame(shape,c->second.sub);
            // A coastline can bound the same low pocket. It must expose an
            // actual lower water/sand frame, never an elevated walkable exit.
            if(shape.kind==Kind::Water || shape.kind==Kind::Shore) {
                if(!frame || c->second.ramp || c->second.level!=datum)return -1;
                continue;
            }
            if(shape.kind!=Kind::Cliff && shape.kind!=Kind::WaterCliff)return -1;
            if(!frame || shape.ports.size()!=2)return -1;
            const int x=c->first.first-frame->x,y=c->first.second-frame->y,z=c->second.level-frame->z;
            if(z!=datum)return -1;
            const bool first=seen.emplace(x,y,shape.tile).second;
            if(first)for(const auto& f:shape.frames) {
                const auto other=scene.cells.find({x+f.x,y+f.y});
                if(other==scene.cells.end() || other->second.tile!=shape.tile || other->second.sub!=f.sub
                    || other->second.level!=z+f.z || other->second.ramp!=f.ramp)return -1;
            }
            const auto& a=shape.ports[0];const auto& b=shape.ports[1];
            if(a.domain!=Domain::Cliff || b.domain!=Domain::Cliff)return -1;
            const double ax=x+a.x+.5*dx[a.dir],ay=y+a.y+.5*dy[a.dir];
            const double vx=x+b.x+.5*dx[b.dir]-ax,vy=y+b.y+.5*dy[b.dir]-ay;
            const int hx=a.dir%2?0:(a.side==1?-1:1),hy=a.dir%2?(a.side==1?-1:1):0;
            const double high=vx*hy-vy*hx,cross=vx*(edge.first.second-ay)-vy*(edge.first.first-ax);
            if(std::abs(high)<1e-6 || cross*high>=-1e-6)return -1;
            if(first)backs+=a.side==2 && b.side==2;
        }
        if(backs<2 || seen.size()<3)return -1;
        if(enclosed)*enclosed=std::move(group);
        return datum;
    }

    std::vector<std::vector<XY>> UnsupportedWaterGround(const Snapshot& scene)
    {
        const auto ground=[&](const Cell& c) {
            return !c.ramp && CellKind(scene,c)==Kind::Ground && !scene.roadShapes.count(c.tile)
                && SurfaceRamp(scene,c)<=0;
        };
        const auto wetBoundary=[&](const Cell& c) {
            if(c.ramp)return false;
            if(OrdinaryWater(scene,c))return true;
            const auto shape=scene.shapes.find(c.tile);
            if(shape==scene.shapes.end())return false;
            const auto* frame=FindFrame(shape->second,c.sub);
            if(frame && shape->second.kind==Kind::WaterCliff && shape->second.slot<=22 && frame->z==0)return true;
            // A mixed shore's wet frame supports water, not a dry island.
            // Its real dry sand (terrain14) still protects legal island floor.
            return frame && !frame->ramp && (frame->terrain==9 || frame->terrain==10)
                && (shape->second.kind==Kind::Shore
                    || (shape->second.kind==Kind::WaterCliff && frame->z==0));
        };
        const auto backWall=[&](const Cell& cell,int low) {
            if(cell.ramp || cell.level!=low+4)return false;
            const auto shape=scene.shapes.find(cell.tile);
            if(shape==scene.shapes.end() || shape->second.kind!=Kind::Cliff || shape->second.ports.size()!=2)return false;
            const auto* frame=FindFrame(shape->second,cell.sub);
            return frame && frame->z==4 && std::all_of(shape->second.ports.begin(),shape->second.ports.end(),
                [](const Port& port){return port.domain==Domain::Cliff && port.side==2;});
        };
        std::set<XY> visited;std::vector<std::vector<XY>> result;
        for(const auto& e:scene.cells) {
            if(!ground(e.second) || visited.count(e.first))continue;
            int wet=0;bool possible=true;
            for(int d=0;d<4;++d) {
                const auto n=scene.cells.find({e.first.first+dx[d],e.first.second+dy[d]});
                if(n==scene.cells.end()){possible=false;break;}
                if(backWall(n->second,e.second.level))continue;
                if(n->second.level!=e.second.level){possible=false;break;}
                if(wetBoundary(n->second))++wet;
                else if(!ground(n->second)){possible=false;break;}
            }
            if(!possible || wet<2)continue;
            std::vector<XY> group{e.first};std::set<XY> local{e.first};visited.insert(e.first);bool enclosed=true;
            int wetEdges=0,wallEdges=0;
            // A raised native back wall can close a small pocket on one side.
            // Require the water to form most of the pocket's outside edge.
            for(size_t q=0;q<group.size() && enclosed;++q)for(int d=0;d<4;++d) {
                const XY at{group[q].first+dx[d],group[q].second+dy[d]};const auto n=scene.cells.find(at);
                if(n==scene.cells.end()){enclosed=false;break;}
                if(backWall(n->second,e.second.level)){++wallEdges;continue;}
                if(n->second.level!=e.second.level){enclosed=false;break;}
                if(wetBoundary(n->second)){++wetEdges;continue;}
                if(!ground(n->second)){enclosed=false;break;}
                if(local.insert(at).second) {
                    if(!visited.insert(at).second){enclosed=false;break;}
                    group.push_back(at);
                    if(group.size()>128){enclosed=false;break;}
                }
            }
            if(enclosed && (!wallEdges || (group.size()<=2 && wetEdges>wallEdges)))result.push_back(std::move(group));
        }
        return result;
    }

    int ClearUnsupportedWaterGround(Snapshot& scene,const Audit* known)
    {
        if(known && !known->Count("water_ground_residue"))return 0;
        std::vector<int> water;
        for(const auto& s:scene.shapes)if(s.second.kind==Kind::Water && s.second.slot>=9 && s.second.slot<=13
            && s.second.frames.size()==1 && s.second.frames.front().z==0 && s.second.frames.front().ramp==0)water.push_back(s.first);
        if(water.empty())return 0;
        int changed=0;
        for(const auto& group:UnsupportedWaterGround(scene)) {
            bool locked=false;
            for(const auto at:group) {const auto& c=scene.cells.at(at);locked|=c.locked || c.overlay>=0;}
            if(locked)continue;
            for(const auto at:group) {
                auto& c=scene.cells.at(at);c.tile=water[RandomMapGenerator::CoordHash(at.first,at.second,0x5EA100u)%water.size()];
                c.sub=c.ramp=0;c.sand=false;++changed;
            }
        }
        return changed;
    }

    namespace {
        struct UnseamedCliffPocket {
            std::vector<XY> water;
            std::vector<Placement> cliffs;
        };

        // Detect a small low-side puddle with bare ground on its perimeter
        // and no shore or native shoreline transition anywhere along it.
        std::vector<UnseamedCliffPocket> FindUnseamedCliffPockets(const Snapshot& scene, const Audit& audit)
        {
            constexpr size_t maxPocketCells = 16;
            std::set<XY> visited;
            std::vector<UnseamedCliffPocket> pockets;
            for (const auto& piece : audit.pieces) {
                const auto& art = scene.shapes.at(piece.tile);
                if (!piece.complete || art.kind != Kind::WaterCliff || art.slot > 22) continue;
                for (const auto& frame : art.frames) {
                    const XY start{piece.x + frame.x, piece.y + frame.y};
                    if (frame.z || !scene.cells.count(start) || visited.count(start)) continue;
                    const int datum = piece.datum;
                    std::vector<XY> wet{start};
                    std::set<XY> found{start};
                    std::set<Anchor> cliffs;
                    UnseamedCliffPocket pocket;
                    bool enclosed = true, bareEdge = false;
                    for (size_t i = 0; i < wet.size() && enclosed; ++i) {
                        const auto at = wet[i];
                        const auto& cell = scene.cells.at(at);
                        const auto& shape = scene.shapes.at(cell.tile);
                        const auto* part = FindFrame(shape, cell.sub);
                        if (!part) { enclosed = false; break; }
                        if (shape.kind == Kind::Water) pocket.water.push_back(at);
                        else {
                            const int x = at.first - part->x, y = at.second - part->y;
                            if (cliffs.emplace(x, y, cell.tile).second)
                                pocket.cliffs.push_back({x, y, cell.tile, datum});
                        }
                        for (int dir = 0; dir < 4; ++dir) {
                            const XY next{at.first + dx[dir], at.second + dy[dir]};
                            const auto n = scene.cells.find(next);
                            if (n == scene.cells.end()) { enclosed = false; break; }
                            const auto kind = CellKind(scene, n->second);
                            if (kind == Kind::Shore || kind == Kind::Waterfall || kind == Kind::WaterBridge || kind == Kind::WoodBridge) {
                                enclosed = false; break;
                            }
                            const auto artIt = scene.shapes.find(n->second.tile);
                            if (kind == Kind::WaterCliff && artIt->second.slot > 22) { enclosed = false; break; }
                            if (kind == Kind::Water && (!OrdinaryWater(scene, n->second) || n->second.level != datum)) {
                                enclosed = false; break;
                            }
                            if (n->second.level != datum) continue;
                            if (kind == Kind::Ground && shape.kind == Kind::Water) bareEdge = true;
                            if ((kind == Kind::Water || kind == Kind::WaterCliff) && found.insert(next).second) {
                                wet.push_back(next);
                                if (wet.size() > maxPocketCells) { enclosed = false; break; }
                            }
                        }
                    }
                    if (!enclosed || !bareEdge || pocket.water.empty()) continue;
                    // Retire only whole images. A face or water image shared
                    // with another plane/component cannot be repaired here.
                    for (const auto& at : wet) {
                        const auto& cell = scene.cells.at(at);
                        const auto& shape = scene.shapes.at(cell.tile);
                        const auto* part = FindFrame(shape, cell.sub);
                        const int x = at.first - part->x, y = at.second - part->y;
                        for (const auto& f : shape.frames) {
                            const XY xy{x + f.x, y + f.y};
                            const auto c = scene.cells.find(xy);
                            if (c == scene.cells.end() || c->second.tile != cell.tile || c->second.sub != f.sub
                                || c->second.level != datum + f.z || (f.z == 0 && !found.count(xy))) {
                                enclosed = false; break;
                            }
                        }
                        if (!enclosed) break;
                    }
                    if (enclosed) {
                        visited.insert(found.begin(), found.end());
                        pockets.push_back(std::move(pocket));
                    }
                }
            }
            return pockets;
        }

        bool StageDryCliffPocket(Snapshot& scene, const Audit& audit, const UnseamedCliffPocket& pocket)
        {
            // Wet faces can share material across C34 even when their low
            // frames are not physically adjacent. Dry the complete front.
            std::map<Key, int> fronts;
            for (size_t i = 0; i < audit.pieces.size(); ++i) {
                const auto& p = audit.pieces[i];
                if (!p.complete) continue;
                const auto& art = scene.shapes.at(p.tile);
                for (const auto& e : art.ports) if (e.domain == Domain::Cliff && e.side == 1)
                    fronts[{p.x + e.x, p.y + e.y, e.dir, e.side, p.datum + e.datum, e.domain}] = static_cast<int>(i);
            }
            auto chain = pocket.cliffs;
            std::set<Anchor> visited;
            for (const auto& p : chain) visited.emplace(p.x, p.y, p.tile);
            const std::set<XY> water(pocket.water.begin(), pocket.water.end());
            std::map<XY, int> tiles;
            for (const auto at : water) tiles[at] = 0;
            for (size_t i = 0; i < chain.size(); ++i) {
                if (i == 16) return false;
                const auto piece = chain[i];
                const auto& wet = scene.shapes.at(piece.tile);
                for (const auto& e : wet.ports) if (e.domain == Domain::Cliff && e.side == 1) {
                    const auto next = fronts.find({piece.x + e.x + dx[e.dir], piece.y + e.y + dy[e.dir],
                        e.dir ^ 2, e.side, piece.datum + e.datum, e.domain});
                    if (next == fronts.end()) continue;
                    const auto& p = audit.pieces[next->second];
                    const auto& art = scene.shapes.at(p.tile);
                    if (art.kind != Kind::WaterCliff && !(art.kind == Kind::Cliff && art.slot == 34)) continue;
                    if (visited.emplace(p.x, p.y, p.tile).second) chain.push_back(p);
                }
                if (wet.kind == Kind::Cliff) continue;
                if (wet.slot > 22) return false;
                for (const auto& f : wet.frames) if (!f.z) for (int d = 0; d < 4; ++d) {
                    const XY at{piece.x + f.x + dx[d], piece.y + f.y + dy[d]};
                    const auto n = scene.cells.find(at);
                    if (n == scene.cells.end()) return false;
                    const auto kind = CellKind(scene, n->second);
                    if ((kind == Kind::Water && !water.count(at)) || kind == Kind::Shore || kind == Kind::Waterfall
                        || kind == Kind::WaterBridge || kind == Kind::WoodBridge) return false;
                }
                const auto sameGeometry = [&](const auto& entry) {
                    const auto& dry = entry.second;
                    if (dry.kind != Kind::Cliff || dry.slot != wet.slot || dry.frames.size() != wet.frames.size()
                        || dry.ports.size() != wet.ports.size()) return false;
                    return std::equal(wet.frames.begin(), wet.frames.end(), dry.frames.begin(), [](const Frame& a, const Frame& b) {
                        return std::tie(a.x, a.y, a.sub, a.z, a.ramp) == std::tie(b.x, b.y, b.sub, b.z, b.ramp);
                    }) && std::equal(wet.ports.begin(), wet.ports.end(), dry.ports.begin(), [](const Port& a, const Port& b) {
                        return std::tie(a.x, a.y, a.dir, a.side, a.datum, a.domain) == std::tie(b.x, b.y, b.dir, b.side, b.datum, b.domain);
                    });
                };
                const auto dry = std::find_if(scene.shapes.begin(), scene.shapes.end(), sameGeometry);
                if (dry == scene.shapes.end()) return false;
                for (const auto& f : wet.frames) tiles[{piece.x + f.x, piece.y + f.y}] = dry->first;
            }
            for (const auto& entry : tiles) {
                const auto& cell = scene.cells.at(entry.first);
                if (cell.locked || cell.overlay >= 0 || cell.ramp || cell.waterfallPlane) return false;
            }
            for (const auto& entry : tiles) {
                auto& cell = scene.cells.at(entry.first);
                cell.tile = entry.second;
                if (!cell.tile) { cell.sub = 0; cell.sand = false; }
            }
            return true;
        }
    }

    std::vector<std::vector<Placement>> UnsupportedShoreIslands(const Snapshot& scene,const Audit& audit)
    {
        std::map<Key,std::vector<std::pair<int,int>>> ports;
        for(size_t n=0;n<audit.pieces.size();++n) {
            const auto& p=audit.pieces[n];const auto& s=scene.shapes.at(p.tile);
            if(!p.complete || s.kind!=Kind::Shore || s.ports.size()!=2)continue;
            for(int e=0;e<2;++e){auto at=s.ports[e];at.x+=p.x;at.y+=p.y;at.datum+=p.datum;ports[{at.x,at.y,at.dir,at.side,at.datum,at.domain}].emplace_back(static_cast<int>(n),e);}
        }
        std::set<int> seen;std::vector<std::vector<Placement>> result;
        for(size_t root=0;root<audit.pieces.size();++root) {
            const auto& start=audit.pieces[root];const auto& first=scene.shapes.at(start.tile);
            if(seen.count(static_cast<int>(root)) || !start.complete || first.kind!=Kind::Shore || first.ports.size()!=2)continue;
            std::vector<Placement> group;std::vector<XY> polygon;std::set<XY> footprint;
            int id=static_cast<int>(root),incoming=0;double drySign=0;bool closed=false,consistent=true;
            while(!seen.count(id)) {
                seen.insert(id);const auto& p=audit.pieces[id];const auto& s=scene.shapes.at(p.tile);group.push_back(p);
                const auto& a=s.ports[incoming];const auto& b=s.ports[incoming^1];
                const int ax=2*(p.x+a.x)+dx[a.dir],ay=2*(p.y+a.y)+dy[a.dir];
                const int bx=2*(p.x+b.x)+dx[b.dir],by=2*(p.y+b.y)+dy[b.dir];
                polygon.emplace_back(ax,ay);polygon.emplace_back(bx,by);
                const int nx=a.dir%2?0:(a.side==1?-1:1),ny=a.dir%2?(a.side==1?-1:1):0;
                const int cross=(bx-ax)*ny-(by-ay)*nx;
                if(!cross || (drySign && drySign*cross<0))consistent=false;else drySign=cross;
                for(const auto& f:s.frames)footprint.emplace(p.x+f.x,p.y+f.y);
                const auto n=ports.find({p.x+b.x+dx[b.dir],p.y+b.y+dy[b.dir],b.dir^2,b.side,p.datum+b.datum,b.domain});
                if(n==ports.end() || n->second.size()!=1)break;
                id=n->second.front().first;incoming=n->second.front().second;
                if(id==static_cast<int>(root)){closed=incoming==0;break;}
            }
            if(!closed || !consistent || group.size()<4)continue;
            int64_t area=0;for(size_t n=0;n<polygon.size();++n) {
                const auto a=polygon[n],b=polygon[(n+1)%polygon.size()];area+=int64_t(a.first)*b.second-int64_t(b.first)*a.second;
            }
            // A pond has its dry side outside; an island has it inside.
            if(area*drySign<=0)continue;
            bool wetSupport=false,uncertain=false;std::set<XY> dryWitnesses;
            int dryRuns=0;std::set<std::tuple<int,int,int>> dryPieces;
            for(const auto& p:group) {
                const auto& s=scene.shapes.at(p.tile);
                const auto wetFrame=[&](int x,int y) {
                    for(const auto& f:s.frames)if(f.x==x && f.y==y)return f.terrain==9 || f.terrain==10;
                    return false;
                };
                const auto inspect=[&](int x,int y) {
                    const XY at{p.x+x,p.y+y};if(footprint.count(at))return false;
                    const auto c=scene.cells.find(at);if(c==scene.cells.end() || c->second.level!=p.datum || c->second.ramp){uncertain=true;return false;}
                    const auto art=scene.shapes.find(c->second.tile);
                    if(art==scene.shapes.end()){dryWitnesses.insert(at);return true;}
                    const auto* f=FindFrame(art->second,c->second.sub);
                    if(art->second.kind==Kind::Water || (art->second.kind==Kind::Shore && f && (f->terrain==9 || f->terrain==10)))wetSupport=true;
                    else if(art->second.kind==Kind::Shore && f && f->terrain==14){dryWitnesses.insert(at);return true;}
                    else uncertain=true;
                    return false;
                };
                const auto dryEdge=[&](bool a,bool b) {if(a && b){++dryRuns;dryPieces.emplace(p.x,p.y,p.tile);}};
                for(int x=0;x+1<s.width;++x)for(int y:{0,s.height-1})if(wetFrame(x,y) && wetFrame(x+1,y)) {
                    const bool a=inspect(x,y?s.height:-1),b=inspect(x+1,y?s.height:-1);dryEdge(a,b);
                }
                for(int y=0;y+1<s.height;++y)for(int x:{0,s.width-1})if(wetFrame(x,y) && wetFrame(x,y+1)) {
                    const bool a=inspect(x?s.width:-1,y),b=inspect(x?s.width:-1,y+1);dryEdge(a,b);
                }
            }
            // A nearby real coast or ramp cannot justify an island ring whose
            // other complete wet edges are already buried in dry mainland.
            // Require independent two-cell edges from at least two native
            // pieces; a genuine island has water outside all these wet runs.
            const bool provenDryContact=dryRuns>=2 && dryPieces.size()>=2;
            if(dryWitnesses.size()>=4 && ((!wetSupport && !uncertain) || provenDryContact))result.push_back(std::move(group));
        }
        return result;
    }

    int FillUnsupportedShoreIslands(Snapshot& scene,const Audit* known)
    {
        const auto computed=known?Audit{}:Check(scene);const auto& audit=known?*known:computed;int changed=0;
        for(const auto& group:UnsupportedShoreIslands(scene,audit)) {
            Snapshot trial;if(!StageReplacement(scene,group,{},trial))continue;
            for(const auto& p:group)for(const auto& f:scene.shapes.at(p.tile).frames) {
                auto& c=trial.cells.at({p.x+f.x,p.y+f.y});c.tile=scene.beachTile;c.sub=c.ramp=0;c.sand=true;
            }
            const auto after=Check(trial);
            if(!PreservesHardConstraints(scene,trial,audit,after) || !PreservesLandAccess(scene,trial))continue;
            scene=std::move(trial);changed+=static_cast<int>(group.size());
        }
        return changed;
    }

    std::vector<ShoreArtifact> MisplacedShoreComponents(const Snapshot& scene,const Audit& audit)
    {
        std::map<Key,std::pair<int,int>> ports;std::map<XY,int> owners;
        for(size_t n=0;n<audit.pieces.size();++n) {
            const auto& p=audit.pieces[n];const auto& s=scene.shapes.at(p.tile);if(!p.complete)continue;
            if(s.kind==Kind::Shore || s.kind==Kind::Cliff || s.kind==Kind::WaterCliff)
                for(const auto& f:s.frames)owners[{p.x+f.x,p.y+f.y}]=static_cast<int>(n);
            if(s.kind!=Kind::Shore || s.slot>40 || s.ports.size()!=2)continue;
            for(int e=0;e<2;++e) {
                const auto& at=s.ports[e];ports[{p.x+at.x,p.y+at.y,at.dir,at.side,p.datum+at.datum,at.domain}]={static_cast<int>(n),e};
            }
        }
        const auto next=[&](int id,int e) {
            const auto& p=audit.pieces[id];const auto& end=scene.shapes.at(p.tile).ports[e];
            const auto found=ports.find({p.x+end.x+dx[end.dir],p.y+end.y+dy[end.dir],end.dir^2,end.side,p.datum+end.datum,end.domain});
            return found==ports.end()?-1:found->second.first;
        };
        const auto ground=[&](const Cell& c) {
            return !c.ramp && CellKind(scene,c)==Kind::Ground && !scene.roadShapes.count(c.tile) && SurfaceRamp(scene,c)<=0;
        };
        const auto dry=[&](XY at,int z) {
            const auto cell=scene.cells.find(at);if(cell==scene.cells.end() || cell->second.level!=z)return false;
            if(ground(cell->second))return true;
            const auto art=scene.shapes.find(cell->second.tile);
            if(art==scene.shapes.end() || art->second.kind!=Kind::Shore || art->second.slot>40)return false;
            const auto* frame=FindFrame(art->second,cell->second.sub);return frame && frame->terrain==14 && !frame->ramp;
        };
        std::vector<ShoreArtifact> result;std::set<XY> seenGround;
        // A correct island has a native shore between every dry cell and
        // the sea. An old pond ring left inside a later lake has the opposite
        // orientation, with an exposed sand apron on its outside.
        for(const auto& entry:scene.cells) {
            const auto& c=entry.second;if(!c.sand || !ground(c) || seenGround.count(entry.first))continue;
            bool naked=false;for(int d=0;d<4;++d) {
                const auto n=scene.cells.find({entry.first.first+dx[d],entry.first.second+dy[d]});
                naked|=n!=scene.cells.end() && n->second.level==c.level && OrdinaryWater(scene,n->second);
            }
            if(!naked)continue;
            std::vector<XY> queue{entry.first};seenGround.insert(entry.first);std::set<int> pieces;
            ShoreArtifact artifact;artifact.water=true;bool certain=true;
            for(size_t q=0;q<queue.size() && certain;++q) {
                const auto at=queue[q];const auto& own=scene.cells.at(at);
                if(ground(own))artifact.ground.push_back(at);
                else {
                    const auto id=owners.find(at);if(id==owners.end()){certain=false;break;}
                    pieces.insert(id->second);
                }
                for(int d=0;d<4;++d) {
                    const XY xy{at.first+dx[d],at.second+dy[d]};const auto n=scene.cells.find(xy);
                    if(n==scene.cells.end() || n->second.level!=c.level){certain=false;break;}
                    if(dry(xy,c.level)) {
                        if(seenGround.insert(xy).second)queue.push_back(xy);
                        if(queue.size()>256){certain=false;break;}
                        continue;
                    }
                    const auto art=scene.shapes.find(n->second.tile);
                    const auto* frame=art==scene.shapes.end()?nullptr:FindFrame(art->second,n->second.sub);
                    if(!OrdinaryWater(scene,n->second) && !(art!=scene.shapes.end() && art->second.kind==Kind::Shore
                        && art->second.slot<=40 && frame && (frame->terrain==9 || frame->terrain==10))) {certain=false;break;}
                }
            }
            if(!certain || pieces.size()<4)continue;
            for(int id:pieces) {
                const auto& p=audit.pieces[id];const auto& art=scene.shapes.at(p.tile);
                // Only whole closed native rings can be retired. A mainland
                // coast, clipped edge, ramp or actual outer island is retained.
                for(int e=0;e<2;++e)if(!pieces.count(next(id,e)))certain=false;
                for(const auto& f:art.frames)if(f.terrain==14 && !seenGround.count({p.x+f.x,p.y+f.y}))certain=false;
                artifact.pieces.push_back(p);
            }
            // A genuine island's dry side points into its loop. Prove the
            // opposite winding for every ring before removing an old pond;
            // an unrelated bare-sand defect must not retire a real island.
            std::set<int> traced;
            for(int root:pieces)if(certain && !traced.count(root)) {
                int id=root,in=0,drySign=0;int64_t area=0;bool closed=false;
                while(traced.insert(id).second) {
                    const auto& p=audit.pieces[id];const auto& s=scene.shapes.at(p.tile);
                    const auto& a=s.ports[in];const auto& b=s.ports[in^1];
                    const int ax=2*(p.x+a.x)+dx[a.dir],ay=2*(p.y+a.y)+dy[a.dir];
                    const int bx=2*(p.x+b.x)+dx[b.dir],by=2*(p.y+b.y)+dy[b.dir];
                    area+=int64_t(ax)*by-int64_t(ay)*bx;
                    const int nx=a.dir%2?0:(a.side==1?-1:1),ny=a.dir%2?(a.side==1?-1:1):0;
                    const int sign=(bx-ax)*ny-(by-ay)*nx;
                    if(!sign || (drySign && drySign*sign<0)){certain=false;break;}drySign=sign;
                    const auto mate=ports.find({p.x+b.x+dx[b.dir],p.y+b.y+dy[b.dir],b.dir^2,b.side,p.datum+b.datum,b.domain});
                    if(mate==ports.end()){certain=false;break;}
                    id=mate->second.first;in=mate->second.second;
                    if(id==root){closed=in==0;break;}
                }
                if(!closed || area*drySign>=0)certain=false;
            }
            if(certain)result.push_back(std::move(artifact));
        }
        // Two consecutive wet border frames establish a real water edge;
        // one mixed corner frame alone cannot establish its visible side.
        std::set<int> badWetEdges;
        for(size_t id=0;id<audit.pieces.size();++id) {
            const auto& p=audit.pieces[id];const auto& s=scene.shapes.at(p.tile);
            if(!p.complete || s.kind!=Kind::Shore || s.slot>40)continue;
            const auto wet=[&](int x,int y) {
                for(const auto& f:s.frames)if(f.x==x && f.y==y)return f.terrain==9 || f.terrain==10;
                return false;
            };
            const auto bareDry=[&](int x,int y) {
                const auto n=scene.cells.find({p.x+x,p.y+y});return n!=scene.cells.end() && n->second.level==p.datum && ground(n->second);
            };
            for(int x=0;x+1<s.width;++x)for(int y:{0,s.height-1})if(wet(x,y) && wet(x+1,y)
                && bareDry(x,y?s.height:-1) && bareDry(x+1,y?s.height:-1))badWetEdges.insert(static_cast<int>(id));
            for(int y=0;y+1<s.height;++y)for(int x:{0,s.width-1})if(wet(x,y) && wet(x,y+1)
                && bareDry(x?s.width:-1,y) && bareDry(x?s.width:-1,y+1))badWetEdges.insert(static_cast<int>(id));
        }
        std::set<int> visited;
        for(int root:badWetEdges) {
            if(visited.count(root))continue;
            std::vector<int> queue{root};visited.insert(root);bool certain=true,openWater=false;int terminals=0;
            ShoreArtifact artifact;
            for(size_t q=0;q<queue.size() && certain;++q) {
                const int id=queue[q];const auto& p=audit.pieces[id];const auto& s=scene.shapes.at(p.tile);
                artifact.pieces.push_back(p);
                for(int e=0;e<2;++e) {
                    const int other=next(id,e);
                    if(other>=0) {if(visited.insert(other).second)queue.push_back(other);if(queue.size()>32)certain=false;continue;}
                    ++terminals;const auto& end=s.ports[e];const XY at{p.x+end.x+dx[end.dir],p.y+end.y+dy[end.dir]};
                    const auto owner=owners.find(at);
                    if(owner==owners.end()){certain=false;continue;}
                    const auto& back=audit.pieces[owner->second];const auto& art=scene.shapes.at(back.tile);
                    const auto cell=scene.cells.find(at);
                    if((art.kind!=Kind::Cliff && art.kind!=Kind::WaterCliff) || back.datum!=p.datum || cell==scene.cells.end()
                        || cell->second.level!=p.datum+4 || !std::any_of(art.ports.begin(),art.ports.end(),[](const Port& port){return port.domain==Domain::Cliff && port.side==2;}))certain=false;
                }
                for(const auto& f:s.frames)if(f.terrain==9 || f.terrain==10)for(int d=0;d<4;++d) {
                    const auto n=scene.cells.find({p.x+f.x+dx[d],p.y+f.y+dy[d]});
                    openWater|=n!=scene.cells.end() && n->second.level==p.datum && OrdinaryWater(scene,n->second);
                }
            }
            // A shore leading to real water remains a coast. Only the
            // isolated land-facing branch between two backs is a residue.
            if(certain && terminals==2 && !openWater)result.push_back(std::move(artifact));
        }
        return result;
    }

    int RepairMisplacedShoreComponents(Snapshot& scene,const Audit* known)
    {
        const auto computed=known?Audit{}:Check(scene);const auto& audit=known?*known:computed;int changed=0;
        std::vector<int> water;
        for(const auto& e:scene.shapes)if(e.second.kind==Kind::Water && e.second.slot>=9 && e.second.slot<=13 && e.second.frames.size()==1)water.push_back(e.first);
        for(const auto& artifact:MisplacedShoreComponents(scene,audit)) {
            if(artifact.water && water.empty())continue;
            std::set<XY> cells(artifact.ground.begin(),artifact.ground.end());
            for(const auto& p:artifact.pieces)for(const auto& f:scene.shapes.at(p.tile).frames)cells.emplace(p.x+f.x,p.y+f.y);
            bool protectedCell=false;
            for(const auto at:cells) {const auto c=scene.cells.find(at);protectedCell|=c==scene.cells.end() || c->second.locked || c->second.overlay>=0 || c->second.ramp;}
            if(protectedCell)continue;
            Snapshot trial;if(!StageReplacement(scene,artifact.pieces,{},trial))continue;
            for(const auto at:cells) {
                auto& c=trial.cells.at(at);const unsigned hash=static_cast<unsigned>(at.first)*73856093u ^ static_cast<unsigned>(at.second)*19349663u;
                c.tile=artifact.water?water[hash%water.size()]:scene.beachTile;c.sub=c.ramp=0;c.sand=!artifact.water;
            }
            auto after=Check(trial);
            if(after.Count("shore_land_side") && FillShoreLandSides(trial,&after))after=Check(trial);
            if(!PreservesHardConstraints(scene,trial,audit,after) || !PreservesLandAccess(scene,trial))continue;
            scene=std::move(trial);changed+=static_cast<int>(cells.size());
        }
        return changed;
    }

    int Audit::HardErrors() const {
        return static_cast<int>(std::count_if(issues.begin(),issues.end(),[](const Issue& i){return i.hard;}));
    }
    int Audit::Count(const char* code) const {
        return static_cast<int>(std::count_if(issues.begin(),issues.end(),[&](const Issue& i){return i.code==code;}));
    }
    std::string Audit::Json() const {
        std::ostringstream o;
        o<<"{\n  \"schema\":1,\"rules\":\"editor-plus-approved-20261026\",\n  \"pieces\":"<<pieces.size()
         <<",\"ports\":"<<ports<<",\"matched_ports\":"<<matchedPorts<<",\"border_ports\":"<<borderPorts
         <<",\"hard_errors\":"<<HardErrors()<<",\"issues\":[";
        for(size_t n=0;n<issues.size();++n) {
            const auto& i=issues[n];
            o<<(n?",\n":"\n")<<"    {\"code\":\""<<i.code<<"\",\"hard\":"<<(i.hard?"true":"false")
             <<",\"x\":"<<i.x<<",\"y\":"<<i.y<<",\"tile\":"<<i.tile<<",\"other_tile\":"<<i.otherTile
             <<",\"expected\":"<<i.expected<<",\"actual\":"<<i.actual<<",\"piece\":"<<i.piece<<'}';
        }
        o<<"\n  ]\n}\n";return o.str();
    }

    namespace {
    // Preserve the ordered map's iteration and iterator identity while using
    // direct lookups for bounded map coordinates. Sparse snapshots retain
    // the original map operations and do not allocate a large empty grid.

    class AuditCellLookup {
        using Cells=std::map<XY,Cell>;
        const Cells& cells_;
        std::vector<Cells::const_iterator> grid_;
        int left_=0,top_=0,width_=0,height_=0;
    public:
        explicit AuditCellLookup(const Cells& cells):cells_(cells) {
            if(cells.empty())return;
            int left=cells.begin()->first.first,right=left,top=cells.begin()->first.second,bottom=top;
            for(const auto& cell:cells) {left=(std::min)(left,cell.first.first);right=(std::max)(right,cell.first.first);top=(std::min)(top,cell.first.second);bottom=(std::max)(bottom,cell.first.second);}
            const int64_t width=int64_t(right)-left+1,height=int64_t(bottom)-top+1;
            if(width>2048 || height>2048 || width*height>4194304 || width*height>int64_t(cells.size())*16)return;
            left_=left;top_=top;width_=static_cast<int>(width);height_=static_cast<int>(height);
            grid_.assign(static_cast<size_t>(width*height),cells.end());
            for(auto cell=cells.begin();cell!=cells.end();++cell)grid_[static_cast<size_t>(int64_t(cell->first.first)-left_+(int64_t(cell->first.second)-top_)*width_)]=cell;
        }
        auto find(const XY& at)const {
            if(grid_.empty())return cells_.find(at);
            const int64_t x=int64_t(at.first)-left_,y=int64_t(at.second)-top_;
            return x<0 || y<0 || x>=width_ || y>=height_?cells_.end():grid_[static_cast<size_t>(x+y*width_)];
        }
        auto begin()const{return cells_.begin();}
        auto end()const{return cells_.end();}
        size_t size()const{return cells_.size();}
        size_t gridSize()const{return grid_.size();}
        int index(const XY& at)const{const int64_t x=int64_t(at.first)-left_,y=int64_t(at.second)-top_;return grid_.empty() || x<0 || y<0 || x>=width_ || y>=height_?-1:static_cast<int>(x+y*width_);}
        size_t count(const XY& at)const{return find(at)!=end();}
        const Cell& at(const XY& at)const{const auto cell=find(at);return cell==end()?cells_.at(at):cell->second;}
    };
    class AuditCellOwners {
        const AuditCellLookup& cells_;
        std::vector<int> grid_;
        std::map<XY,int> sparse_;
    public:
        explicit AuditCellOwners(const AuditCellLookup& cells):cells_(cells),grid_(cells.gridSize(),-1){}
        int find(const XY& at)const {
            const int index=cells_.index(at);
            if(index>=0)return grid_[index];
            const auto found=sparse_.find(at);return found==sparse_.end()?-1:found->second;
        }
        std::pair<int,bool> emplace(const XY& at,int owner) {
            const int index=cells_.index(at);
            if(index>=0){int& slot=grid_[index];const bool inserted=slot<0;if(inserted)slot=owner;return {slot,inserted};}
            const auto result=sparse_.emplace(at,owner);return {result.first->second,result.second};
        }
    };
    class AuditShapeLookup {
        using Shapes=std::map<int,Shape>;
        const Shapes& shapes_;
        std::vector<Shapes::const_iterator> grid_;
        int first_=0;
    public:
        explicit AuditShapeLookup(const Shapes& shapes):shapes_(shapes) {
            if(shapes.empty())return;
            const int64_t span=int64_t(shapes.rbegin()->first)-shapes.begin()->first+1;
            if(span>65536 || span>int64_t(shapes.size())*16)return;
            first_=shapes.begin()->first;grid_.assign(static_cast<size_t>(span),shapes.end());
            for(auto shape=shapes.begin();shape!=shapes.end();++shape)grid_[static_cast<size_t>(int64_t(shape->first)-first_)]=shape;
        }
        auto find(int tile)const {
            if(grid_.empty())return shapes_.find(tile);
            const int64_t index=int64_t(tile)-first_;
            return index<0 || index>=static_cast<int64_t>(grid_.size())?shapes_.end():grid_[static_cast<size_t>(index)];
        }
        auto end()const{return shapes_.end();}
        const Shape& at(int tile)const{const auto shape=find(tile);return shape==end()?shapes_.at(tile):shape->second;}
    };
    }

    Audit Check(const Snapshot& scene)
    {
        const AuditCellLookup cells(scene.cells);
        const AuditShapeLookup shapes(scene.shapes);
        const auto cellKind=[&](const Cell& c) {
            const auto shape=shapes.find(c.tile);return shape==shapes.end()?Kind::Ground:shape->second.kind;
        };
        const auto walkable=[&](const Cell& c) {
            if(c.ramp<0 || c.ramp>=19)return false;
            const auto shape=shapes.find(c.tile);const auto kind=shape==shapes.end()?Kind::Ground:shape->second.kind;
            if(kind==Kind::Ground)return true;
            if(kind!=Kind::Ramp && kind!=Kind::Shore && kind!=Kind::WoodBridge && kind!=Kind::WaterBridge)return false;
            const auto* frame=FindFrame(shape->second,c.sub);if(!frame)return false;
            return kind==Kind::Shore?frame->terrain==14:frame->terrain!=15;
        };
        const auto surfaceRamp=[&](const Cell& c) {
            const auto kind=cellKind(c);
            if(kind==Kind::Ground) {
                if(!scene.surfaceRamps)return -1;
                const auto found=scene.surfaceRamps->find({c.tile,c.sub});
                return found==scene.surfaceRamps->end()?-1:found->second;
            }
            if((kind==Kind::Ramp || kind==Kind::Shore || kind==Kind::WoodBridge || kind==Kind::WaterBridge) && walkable(c)) {
                const auto* frame=FindFrame(shapes.at(c.tile),c.sub);return frame?frame->ramp:-1;
            }
            return -1;
        };
        Audit out;std::vector<std::pair<Anchor,int>> votes;votes.reserve(cells.size());
        const auto issue=[&](const char* code,int x,int y,int tile,int other,int expected,int actual,int piece,bool hard=true) {
            out.issues.push_back({code,x,y,tile,other,expected,actual,piece,hard});
        };
        for(const auto& entry:cells) {
            const auto& c=entry.second;const auto s=shapes.find(c.tile);if(s==shapes.end())continue;
            const auto* f=FindFrame(s->second,c.sub);
            if(!f || s->second.width<1) {
                issue(s->second.frames.empty()?"metadata_missing":"invalid_subframe",entry.first.first,entry.first.second,c.tile,-1,0,c.sub,-1);continue;
            }
            votes.emplace_back(Anchor{entry.first.first-f->x,entry.first.second-f->y,c.tile},c.level-f->z);
        }
        std::map<Anchor,int> ids;AuditCellOwners owners(cells);
        // Sort both the anchor and datum. Counting equal datums in ascending
        // order preserves the original smallest-datum tie break and piece IDs.
        std::sort(votes.begin(),votes.end());
        for(size_t vote=0;vote<votes.size();) {
            const Anchor anchor=votes[vote].first;
            int datum=0,most=0;
            do {
                const int level=votes[vote].second;int count=0;
                do {++count;++vote;}while(vote<votes.size() && votes[vote].first==anchor && votes[vote].second==level);
                if(count>most){datum=level;most=count;}
            }while(vote<votes.size() && votes[vote].first==anchor);
            const int id=static_cast<int>(out.pieces.size());ids[anchor]=id;
            Placement p{std::get<0>(anchor),std::get<1>(anchor),std::get<2>(anchor),datum,true};
            const auto& s=shapes.at(p.tile);
            for(const auto& f:s.frames) {
                const XY at{p.x+f.x,p.y+f.y};const auto c=cells.find(at);if(c==cells.end())continue;
                const auto owned=owners.emplace(at,id);
                if(!owned.second && owned.first!=id)
                    issue("effective_cell_overlap",at.first,at.second,p.tile,out.pieces[owned.first].tile,0,0,id);
                const bool image=c->second.tile==p.tile && c->second.sub==f.sub;
                if(!image)issue("incomplete_image",at.first,at.second,p.tile,c->second.tile,f.sub,c->second.sub,id);
                else if(c->second.level!=datum+f.z)issue("frame_height",at.first,at.second,p.tile,-1,datum+f.z,c->second.level,id);
                else if(c->second.ramp!=f.ramp)issue("frame_slope",at.first,at.second,p.tile,-1,f.ramp,c->second.ramp,id);
                p.complete&=image && c->second.level==datum+f.z && c->second.ramp==f.ramp;
            }
            out.pieces.push_back(p);
        }
        // Rebuild elevated spans from actual overlays and complete heads,
        // independently of the generator's candidate/bridge bookkeeping.
        for(const auto& entry:cells)if(MapGenWoodBridges::Overlay(entry.second.overlay)) {
            const int type=entry.second.overlay,ax=type==MapGenWoodBridges::OverlayX,ay=1-ax;
            const int x=entry.first.first,y=entry.first.second;
            const auto previous=cells.find({x-ax,y-ay});
            if(previous!=cells.end() && previous->second.overlay==type)continue;
            int length=0;
            while(true) {
                const auto c=cells.find({x+ax*length,y+ay*length});
                if(c==cells.end() || c->second.overlay!=type)break;++length;
            }
            if(length>MapGenWoodBridges::MaxOverlayCells)
                issue("wood_bridge_span",x,y,entry.second.tile,-1,MapGenWoodBridges::MaxOverlayCells,length,-1);
            for(int u=0;u<length;++u)for(int lane=-1;lane<=1;++lane) {
                const int xx=x+ax*u+ay*lane,yy=y+ay*u+ax*lane;const auto cell=cells.find({xx,yy});
                if(cell==cells.end() || cell->second.ramp || cell->second.level!=entry.second.level
                    || cellKind(cell->second)==Kind::Cliff || cellKind(cell->second)==Kind::WaterCliff || cellKind(cell->second)==Kind::Ramp)
                    issue("wood_bridge_clearance",xx,yy,cell==cells.end()?-1:cell->second.tile,-1,entry.second.level,cell==cells.end()?-1:cell->second.level,-1);
                if(!lane && cell!=cells.end() && cell->second.overlayData!=(ax?0:9))
                    issue("wood_bridge_overlay",xx,yy,cell->second.tile,-1,ax?0:9,cell->second.overlayData,-1);
            }
            for(int end=0;end<2;++end) {
                const int hx=x+ax*(end?length:-2)-ay*2,hy=y+ay*(end?length:-2)-ax*2;
                const int slot=ax?(end?3:1):(end?6:4);bool found=false;
                for(const auto& p:out.pieces)if(p.x==hx && p.y==hy && p.datum==entry.second.level && p.complete) {
                    const auto& shape=shapes.at(p.tile);found|=shape.kind==Kind::WoodBridge && MapGenWoodBridges::CanonicalSlot(shape.slot)==slot;
                }
                if(!found)issue("wood_bridge_head",hx,hy,-1,-1,slot,0,-1);
            }
        }
        for(const auto& p:out.pieces)if(shapes.at(p.tile).kind==Kind::WaterBridge && p.complete) {
            const bool acrossY=shapes.at(p.tile).slot==1;
            for(int end:{-1,4})for(int lane=0;lane<2;++lane) {
                const XY at{p.x+(acrossY?lane:end),p.y+(acrossY?end:lane)};
                const auto cell=cells.find(at);
                if(cell==cells.end() || cell->second.level!=p.datum || cell->second.ramp || !walkable(cell->second))
                    issue("water_bridge_landing",at.first,at.second,p.tile,
                        cell==cells.end()?-1:cell->second.tile,p.datum,cell==cells.end()?-1:cell->second.level,-1);
            }
        }
        for(const auto& p:out.pieces)if(shapes.at(p.tile).kind==Kind::WoodBridge) {
            const auto& shape=shapes.at(p.tile);
            for(const auto& h:MapGenWoodBridges::Heads)if(h.slot==shape.slot) {
                const int x=p.x+(h.dx>0?2:h.dx<0?-1:2),y=p.y+(h.dy>0?2:h.dy<0?-1:2);
                const auto c=cells.find({x,y});
                if(c==cells.end() || c->second.overlay!=(h.dx?MapGenWoodBridges::OverlayX:MapGenWoodBridges::OverlayY))
                    issue("wood_bridge_deck",x,y,p.tile,-1,h.dx?237:238,c==cells.end()?-1:c->second.overlay,-1);
            }
        }
        // Low bridge end art extends to the next row, beyond the overlay's
        // own cells. All three landing lanes must meet the bridge level.
        for(const auto& entry:cells) {
            const auto& c=entry.second;const int overlay=c.overlay;
            if(c.overlayData!=1 || (overlay!=92 && overlay!=94 && overlay!=96 && overlay!=98))continue;
            const auto landing=MapGenRoads::LowBridgeLanding(entry.first.first,entry.first.second,c.level,overlay);
            for(int lane=-1;lane<=1;++lane) {
                const XY at{landing.x+(MapGenRoads::DY[landing.dir]?lane:0),
                            landing.y+(MapGenRoads::DX[landing.dir]?lane:0)};
                const auto found=cells.find(at);
                if(found==cells.end()) {
                    issue("low_bridge_landing",at.first,at.second,-1,-1,c.level,-1,-1);continue;
                }
                const auto& target=found->second;const auto kind=cellKind(target);
                if(target.level!=c.level || target.ramp || (kind!=Kind::Ground && kind!=Kind::Shore)
                    || !walkable(target) || IsCliffBackCovered(scene,at))
                    issue("low_bridge_landing",at.first,at.second,target.tile,-1,c.level,target.level,-1);
            }
        }
        // A cliff-free cardinal edge between flat cells four levels apart
        // is an exposed wall even when all surviving image ports match.
        // Ordinary hills are handled separately through their slope corners.
        std::map<XY,int> groundPlanes;
        for(const auto& entry:cells) {
            const auto& c=entry.second;
            if(c.ramp || c.level<4 || cellKind(c)!=Kind::Ground || groundPlanes.count(entry.first))continue;
            // Every bounded grid component has a corner. Start only there,
            // rather than flooding ordinary plateau interiors on each audit.
            int boundary=0;
            for(int d=0;d<4;++d) {
                const auto n=cells.find({entry.first.first+dx[d],entry.first.second+dy[d]});
                boundary+=n!=cells.end() && cellKind(n->second)!=Kind::Ground;
            }
            if(boundary<2)continue;
            std::vector<XY> group;const int low=EnclosedCliffGroundPlane(scene,entry.first,&group);
            if(low>=0)for(const auto xy:group)groundPlanes[xy]=low;
        }
        for(const auto& entry:groundPlanes)
            issue("cliff_ground_plane",entry.first.first,entry.first.second,cells.at(entry.first).tile,-1,entry.second,cells.at(entry.first).level,-1);
        for(const auto& entry:cells) {
            const auto& a=entry.second;if(a.ramp || !walkable(a))continue;
            for(int d:{1,2}) {
                const XY xy{entry.first.first+dx[d],entry.first.second+dy[d]};const auto n=cells.find(xy);
                if(n==cells.end())continue;const auto& b=n->second;
                if(!b.ramp && walkable(b) && cellKind(a)!=Kind::WoodBridge && cellKind(b)!=Kind::WoodBridge && std::abs(a.level-b.level)>=4)
                    issue("unpainted_height_edge",entry.first.first,entry.first.second,a.tile,b.tile,a.level,b.level,-1);
            }
        }
        struct Endpoint {Port p;int owner;};
        std::vector<Endpoint> endpoints;std::map<Key,std::vector<int>> ports;
        for(size_t n=0;n<out.pieces.size();++n) {
            const auto& p=out.pieces[n];const auto& s=shapes.at(p.tile);
            for(auto e:s.ports) {
                e.x+=p.x;e.y+=p.y;e.datum+=p.datum;if(!cells.count({e.x,e.y}))continue;
                // A surviving fragment cannot make a valid neighbour appear
                // connected. Keep its expected open ports in the report, but
                // never offer them as a connection to another image.
                if(p.complete)ports[{e.x,e.y,e.dir,e.side,e.datum,e.domain}].push_back(static_cast<int>(endpoints.size()));
                endpoints.push_back({e,static_cast<int>(n)});
            }
            if(s.kind==Kind::Ramp) {
                const auto mate=RampMate(s.slot);
                if(mate.slot) {
                    const auto found=ids.find({p.x+mate.x,p.y+mate.y,p.tile+mate.slot-s.slot});
                    if(found==ids.end() || out.pieces[found->second].datum!=p.datum || !out.pieces[found->second].complete)
                        issue("ramp_assembly",p.x,p.y,p.tile,-1,mate.slot,0,static_cast<int>(n));
                }
            }
            if(s.kind==Kind::Cliff && (s.slot==27 || s.slot==28 || s.slot==31 || s.slot==32)) {
                const int off=s.slot==27 || s.slot==31?1:0;const auto c=cells.find({p.x+off,p.y+off});
                if(c!=cells.end() && cellKind(c->second)==Kind::Ground && c->second.ramp==0 && c->second.level!=p.datum+(off?4:0))
                    issue("sparse_corner_plane",c->first.first,c->first.second,p.tile,c->second.tile,p.datum+(off?4:0),c->second.level,static_cast<int>(n));
                bool crowded=false;
                for(const auto& f:s.frames)for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx) {
                    const XY at{p.x+f.x+xx,p.y+f.y+yy};const auto neighbor=cells.find(at);
                    if(neighbor==cells.end() || neighbor->second.level!=p.datum)continue;
                    const auto shape=shapes.find(neighbor->second.tile);
                    if(shape==shapes.end() || shape->second.kind!=Kind::Cliff)continue;
                    const auto* frame=FindFrame(shape->second,neighbor->second.sub);
                    if(frame && frame->z==0)crowded=true;
                }
                // Nearby low feet can be hidden by a shared back corner.
                // Exact frame ownership, the hole's plane and ports remain
                // hard constraints; proximity alone is a visual diagnostic.
                if(crowded)issue("sparse_corner_clearance",p.x,p.y,p.tile,-1,0,1,static_cast<int>(n),false);
            }
        }
        std::vector<std::vector<int>> graph(out.pieces.size());out.ports=static_cast<int>(endpoints.size());
        for(const auto& endpoint:endpoints) {
            const auto& e=endpoint.p;const int x=e.x+dx[e.dir],y=e.y+dy[e.dir];
            const auto found=ports.find({x,y,e.dir^2,e.side,e.datum,e.domain});int matches=0,neighbor=-1;
            if(out.pieces[endpoint.owner].complete && found!=ports.end())for(int index:found->second)if(endpoints[index].owner!=endpoint.owner) {
                const auto& other=endpoints[index];
                if(e.domain==Domain::Cliff && !CompatibleCliffPorts(shapes.at(out.pieces[endpoint.owner].tile),e,
                    shapes.at(out.pieces[other.owner].tile),other.p))continue;
                ++matches;neighbor=other.owner;
            }
            const auto& piece=out.pieces[endpoint.owner];
            // A shoreline may disappear behind a back face at the lower
            // datum. This is a terminal, not a cliff-to-shore port match.
            if(!matches && e.domain==Domain::Shore) {
                const auto own=owners.find({x,y});
                if(own>=0) {
                    const auto& back=out.pieces[own];const auto& art=shapes.at(back.tile);
                    const auto cell=cells.find({x,y});
                    if(back.complete && back.datum==e.datum && cell!=cells.end() && cell->second.level==back.datum+4
                        && (art.kind==Kind::Cliff || art.kind==Kind::WaterCliff)) {
                        const bool onlyBack=std::all_of(art.ports.begin(),art.ports.end(),[](const Port& port){return port.domain==Domain::Cliff && port.side==2;});
                        if(onlyBack)matches=1;
                        for(const auto& port:art.ports) {
                        if(port.domain!=Domain::Cliff || port.side!=2)continue;
                        if((port.dir%2==0 && e.dir==1 && x==back.x+port.x)
                            || (port.dir%2==1 && e.dir==2 && y==back.y+port.y)){matches=1;break;}
                        }
                    }
                }
            }
            if(matches==1){++out.matchedPorts;if(neighbor>=0)graph[endpoint.owner].push_back(neighbor);}
            else if(matches>1)issue("ambiguous_port",e.x,e.y,piece.tile,-1,1,matches,endpoint.owner);
            else if(!cells.count({x,y}))++out.borderPorts;
            else issue(e.domain==Domain::Cliff?"cliff_port":e.domain==Domain::Shore?"shore_port":"waterfall_body",
                       e.x,e.y,piece.tile,cells.at({x,y}).tile,e.datum,cells.at({x,y}).level,endpoint.owner);
        }
        std::vector<bool> visited(out.pieces.size(),false);
        // The shared front filler C34 carries its visible material through
        // to the next face. Sharing that art does not replace a wet/dry
        // transition or provide an ordinary ramp terminal in the water.
        std::set<int> checkedFillers;
        for(size_t root=0;root<out.pieces.size();++root) {
            const auto& first=shapes.at(out.pieces[root].tile);
            if(first.kind!=Kind::Cliff || first.slot!=34 || checkedFillers.count(static_cast<int>(root)))continue;
            std::vector<int> group{static_cast<int>(root)};checkedFillers.insert(static_cast<int>(root));std::set<int> materials;
            for(size_t q=0;q<group.size();++q) {
                const auto& p=out.pieces[group[q]];if(!p.complete)continue;
                for(const auto& port:shapes.at(p.tile).ports) {
                    auto e=port;e.x+=p.x;e.y+=p.y;e.datum+=p.datum;
                    const auto found=ports.find({e.x+dx[e.dir],e.y+dy[e.dir],e.dir^2,e.side,e.datum,e.domain});
                    if(found==ports.end())continue;
                    for(int end:found->second) {
                        const auto& neighbor=endpoints[end];const auto& shape=shapes.at(out.pieces[neighbor.owner].tile);
                        if(shape.kind==Kind::Cliff && shape.slot==34) {
                            if(checkedFillers.insert(neighbor.owner).second)group.push_back(neighbor.owner);
                        } else {const int material=CliffMaterial(shape,neighbor.p);if(material)materials.insert(material);}
                    }
                }
            }
            if(materials.size()>1)for(int id:group) {
                const auto& p=out.pieces[id];issue("cliff_material",p.x,p.y,p.tile,-1,1,2,id);
            }
        }
        for(size_t root=0;root<out.pieces.size();++root) {
            if(visited[root] || shapes.at(out.pieces[root].tile).kind!=Kind::Cliff)continue;
            std::vector<int> group{static_cast<int>(root)};visited[root]=true;bool closed=true,upper=true;
            for(size_t j=0;j<group.size();++j) {
                const int id=group[j];const auto& s=shapes.at(out.pieces[id].tile);
                closed&=graph[id].size()==2 && out.pieces[id].complete;
                for(const auto& f:s.frames)upper&=f.z==4;
                for(int k:graph[id]) {
                    if(shapes.at(out.pieces[k].tile).kind!=Kind::Cliff){closed=false;continue;}
                    if(!visited[k]){visited[k]=true;group.push_back(k);}
                }
            }
            if(closed && upper)for(int id:group) {
                const auto& p=out.pieces[id];issue("filler_only_loop",p.x,p.y,p.tile,-1,0,4,id);
            }
        }
        // The visible feet of water cliffs belong to the lower water plane.
        // This also prevents a repair from substituting wet art on dry land.
        std::set<XY> waterFootErrors;
        for(size_t n=0;n<out.pieces.size();++n) {
            const auto& p=out.pieces[n];const auto& s=shapes.at(p.tile);
            if(p.complete && s.kind==Kind::Cliff && s.slot<=22) {
                bool wet=false;int lowSides=0;
                for(const auto& port:s.ports)if(port.domain==Domain::Cliff && port.side==1)lowSides|=1<<(port.dir%2?2:1);
                for(const auto& f:s.frames)if(f.z==0)for(int d=0;d<4;++d) {
                    if(!(lowSides&(1<<d)))continue;
                    const auto c=cells.find({p.x+f.x+dx[d],p.y+f.y+dy[d]});
                    if(c==cells.end() || c->second.level!=p.datum)continue;
                    const auto art=shapes.find(c->second.tile);if(art==shapes.end())continue;
                    const auto* frame=FindFrame(art->second,c->second.sub);
                    wet|=art->second.kind==Kind::Water || (art->second.kind==Kind::Shore && frame && (frame->terrain==9 || frame->terrain==10));
                }
                if(wet)issue("land_cliff_water_side",p.x,p.y,p.tile,-1,2,1,static_cast<int>(n));
            }
            if(!p.complete || s.kind!=Kind::WaterCliff || s.slot>22)continue;
            for(const auto& f:s.frames)if(f.z==0)for(int d=0;d<4;++d) {
                const XY at{p.x+f.x+dx[d],p.y+f.y+dy[d]};const auto c=cells.find(at);if(c==cells.end())continue;
                const auto kind=cellKind(c->second);
                const auto shore=shapes.find(c->second.tile);
                const auto* shoreFrame=kind==Kind::Shore?FindFrame(shore->second,c->second.sub):nullptr;
                const bool dryShore=shoreFrame && shoreFrame->terrain==14;
                if((kind==Kind::Ground || dryShore) && c->second.level==p.datum && waterFootErrors.insert(at).second)
                    issue("water_cliff_water_side",at.first,at.second,p.tile,c->second.tile,0,1,static_cast<int>(n));
                if((kind==Kind::Water || (shoreFrame && !dryShore)) && c->second.level!=p.datum && waterFootErrors.insert(at).second)
                    issue("water_cliff_water_plane",at.first,at.second,p.tile,c->second.tile,p.datum,c->second.level,static_cast<int>(n));
            }
        }
        // Ordinary land faces need a green ground strip before the fully
        // dry part of a shore. Shared upper back faces may still hide a
        // lower shoreline; the six WaterCliff transition images own their
        // native mixed shoreline footprint instead.
        std::set<XY> cliffShoreErrors;
        for(size_t n=0;n<out.pieces.size();++n) {
            const auto& p=out.pieces[n];const auto& s=shapes.at(p.tile);
            if(!p.complete || s.kind!=Kind::Cliff)continue;
            int frontLowSides=0;
            for(const auto& port:s.ports)if(port.domain==Domain::Cliff && port.side==1)
                frontLowSides|=1<<(port.dir%2?2:1);
            for(const auto& f:s.frames)for(int d=0;d<4;++d) {
                const XY at{p.x+f.x+dx[d],p.y+f.y+dy[d]};const auto c=cells.find(at);
                if(c==cells.end() || cellKind(c->second)!=Kind::Shore)continue;
                const auto& shore=shapes.at(c->second.tile);const auto* frame=FindFrame(shore,c->second.sub);
                if(!frame || frame->terrain!=14)continue;
                const bool samePlane=c->second.level==p.datum+f.z;
                const bool frontFoot=(frontLowSides&(1<<d)) && c->second.level==p.datum;
                if((samePlane || frontFoot) && cliffShoreErrors.insert(at).second)
                    issue("cliff_shore_clearance",at.first,at.second,p.tile,c->second.tile,1,0,static_cast<int>(n));
            }
        }
        // A fully dry TMP frame cannot share an edge with pure open water.
        // Ports alone do not describe sparse-image holes or the land behind
        // an ordinary corner; both sides must agree on the surface too.
        std::set<XY> drySideErrors;
        for(size_t n=0;n<out.pieces.size();++n) {
            const auto& p=out.pieces[n];const auto& s=shapes.at(p.tile);
            if(!p.complete || s.kind!=Kind::Shore)continue;
            for(const auto& f:s.frames)if(f.terrain==14)for(int d=0;d<4;++d) {
                const XY at{p.x+f.x+dx[d],p.y+f.y+dy[d]};const auto c=cells.find(at);
                if(c!=cells.end() && c->second.level==p.datum+f.z
                    && cellKind(c->second)==Kind::Water && drySideErrors.insert(at).second)
                    issue("shore_land_side",at.first,at.second,p.tile,c->second.tile,1,0,static_cast<int>(n));
            }
        }
        // A bare sand diamond surrounded by water/wet shore frames is not an
        // island: a real island has shoreline art between its land and sea.
        // Require a complete wet neighbourhood and some ordinary open water;
        // do not infer a side from a mixed beach frame's coarse terrain byte.
        for(const auto& entry:cells) {
            const auto& c=entry.second;
            if(!c.sand || c.ramp || cellKind(c)!=Kind::Ground)continue;
            bool wet=true,openWater=false;
            for(int d=0;d<4 && wet;++d) {
                const auto n=cells.find({entry.first.first+dx[d],entry.first.second+dy[d]});
                if(n==cells.end() || n->second.level!=c.level){wet=false;break;}
                const auto kind=cellKind(n->second);
                if(kind==Kind::Water){openWater=true;continue;}
                if(kind!=Kind::Shore){wet=false;break;}
                const auto* f=FindFrame(shapes.at(n->second.tile),n->second.sub);
                wet=f && (f->terrain==9 || f->terrain==10);
            }
            if(wet && openWater)issue("shore_sand_in_water",entry.first.first,entry.first.second,c.tile,-1,0,1,-1);
        }
        std::set<XY> beaches;
        for(size_t n=0;n<out.pieces.size();++n) {
            const auto& p=out.pieces[n];const auto& s=shapes.at(p.tile);if(s.kind!=Kind::Shore)continue;
            for(const auto& f:s.frames)for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx) {
                const XY at{p.x+f.x+xx,p.y+f.y+yy};const auto c=cells.find(at);
                if(c==cells.end() || c->second.level!=p.datum || !beaches.insert(at).second)continue;
                const auto kind=cellKind(c->second);
                if(kind==Kind::Shore || kind==Kind::Water || kind==Kind::Waterfall)continue;
                // Complete cliff/ramp art may reach the beach at its actual
                // lower plane. Ports and TMP frames validate those joins.
                if(kind==Kind::Cliff || kind==Kind::WaterCliff || kind==Kind::Ramp)continue;
                if(c->second.ramp)
                    issue("beach_blocked",at.first,at.second,p.tile,c->second.tile,p.datum,c->second.level,static_cast<int>(n));
                else if(!c->second.sand)issue("beach_missing",at.first,at.second,p.tile,c->second.tile,1,0,static_cast<int>(n),false);
            }
        }
        std::set<XY> waterPlanes;
        for(size_t id=0;id<out.pieces.size();++id) {
            const auto& p=out.pieces[id];const auto& s=shapes.at(p.tile);
            if(s.kind!=Kind::Waterfall)continue;
            const bool horizontal=s.family>=2,front=s.family==0 || s.family==2;
            const int depth=front?4:2;
            for(const auto& f:s.frames)for(int d=0;d<4;++d) {
                const XY at{p.x+f.x+dx[d],p.y+f.y+dy[d]};const auto c=cells.find(at);
                if(c==cells.end() || cellKind(c->second)!=Kind::Water)continue;
                const int normal=horizontal?at.second-p.y:at.first-p.x;
                if(normal>=0 && normal<depth)continue;
                const int expected=p.datum+((normal<0?front:!front)?4:0);
                if(c->second.level!=expected && waterPlanes.insert(at).second)
                    issue("waterfall_water_plane",at.first,at.second,p.tile,c->second.tile,expected,c->second.level,static_cast<int>(id));
            }
        }
        // Ordinary surfaces use the real TMP slope, including diagonal and
        // saddle patterns. A cliff wall is a discontinuity, not a shared edge.
        constexpr int ea[2][2]={{1,2},{3,2}},eb[2][2]={{0,3},{0,1}};
        for(const auto& entry:cells) {
            const auto& c=entry.second;const int slope=surfaceRamp(c);
            if(slope<0 || slope>=19)continue;
            if(c.ramp!=slope)issue("ordinary_slope_art",entry.first.first,entry.first.second,c.tile,-1,slope,c.ramp,-1);
            for(int k=0;k<4;++k)if(c.level<0 || c.level+MapGenHills::Corners[slope][k]>RandomMapGenerator::kMaxTerrainLevel) {
                issue("ordinary_slope_height",entry.first.first,entry.first.second,c.tile,-1,RandomMapGenerator::kMaxTerrainLevel,c.level+MapGenHills::Corners[slope][k],-1);break;
            }
            // Water and wet shore frames have no walkable SurfaceRamp. They
            // must still constrain a raised ordinary-ground edge; otherwise
            // a free hill vertex can overhang a lower sea behind valid cliffs.
            if(slope && cellKind(c)==Kind::Ground) {
                constexpr int wetEdge[4][2]={{0,1},{1,2},{3,2},{0,3}};
                for(int d=0;d<4;++d) {
                    const XY at{entry.first.first+dx[d],entry.first.second+dy[d]};
                    const auto other=cells.find(at);if(other==cells.end())continue;
                    const auto& n=other->second;const auto kind=cellKind(n);
                    const auto shore=shapes.find(n.tile);
                    const auto* f=kind==Kind::Shore?FindFrame(shore->second,n.sub):nullptr;
                    if(kind!=Kind::Water && !(f && f->terrain!=14))continue;
                    const int a=MapGenHills::Corners[slope][wetEdge[d][0]],b=MapGenHills::Corners[slope][wetEdge[d][1]];
                    if((a || b) && (c.level+a!=n.level || c.level+b!=n.level)) {
                        issue("ordinary_slope_water_edge",entry.first.first,entry.first.second,c.tile,n.tile,n.level,c.level+(std::max)(a,b),-1);break;
                    }
                }
            }
            for(int d=0;d<2;++d) {
                const XY at{entry.first.first+(d==0),entry.first.second+(d==1)};const auto other=cells.find(at);
                if(other==cells.end())continue;const auto& n=other->second;const int next=surfaceRamp(n);
                // A prefabricated cliff ramp owns its internal rock faces;
                // those are validated by complete TMP frames and assemblies.
                if(next<0 || next>=19 || (cellKind(c)==Kind::Ramp && cellKind(n)==Kind::Ramp)
                    || (!slope && !next && std::abs(c.level-n.level)>=4))continue;
                bool matches=true;
                for(int k=0;k<2;++k)matches&=c.level+MapGenHills::Corners[slope][ea[d][k]]==n.level+MapGenHills::Corners[next][eb[d][k]];
                if(!matches)issue("ordinary_slope_edge",entry.first.first,entry.first.second,c.tile,n.tile,c.level,n.level,-1);
            }
        }
        // Reconstruct complete road images independently of generation ledgers.
        // Ordinary road relief may touch the rock face, but cannot rise above
        // the upper surface of an incident cliff. This also covers back caps
        // whose cells are excluded from the ordinary ground vertex graph.
        constexpr int roadEdge[4][2]={{0,1},{1,2},{3,2},{0,3}};
        for(const auto& entry:cells) {
            const auto& c=entry.second;if(!scene.roadShapes.count(c.tile))continue;
            const int slope=surfaceRamp(c);if(slope<0 || slope>=19)continue;
            for(int d=0;d<4;++d) {
                const XY at{entry.first.first+dx[d],entry.first.second+dy[d]};const auto owned=owners.find(at);
                if(owned<0)continue;const auto& p=out.pieces[owned];
                if(shapes.at(p.tile).kind!=Kind::Cliff)continue;
                const int top=p.datum+4;
                const int actual=(std::max)(c.level+MapGenHills::Corners[slope][roadEdge[d][0]],c.level+MapGenHills::Corners[slope][roadEdge[d][1]]);
                if(actual>top)issue("road_cliff_plane",entry.first.first,entry.first.second,c.tile,p.tile,top,actual,owned);
            }
        }
        // Reconstruct complete road images independently of generation ledgers.
        // A cap exposes one port; every other road port needs an exact mate.
        const auto bridgeLandings=RoadBridgeLandings(scene);
        std::set<Anchor> roads;
        using RoadKey=std::tuple<int,int,int,int>;
        std::map<RoadKey,int> roadPorts;
        for(const auto& entry:cells) {
            const auto shape=scene.roadShapes.find(entry.second.tile);
            if(shape==scene.roadShapes.end())continue;
            const auto& s=shape->second;const auto* frame=FindFrame(s,entry.second.sub);
            if(!frame){issue("road_subframe",entry.first.first,entry.first.second,s.tile,-1,0,entry.second.sub,-1);continue;}
            const int x=entry.first.first-frame->x,y=entry.first.second-frame->y,z=entry.second.level-frame->z;
            if(!roads.emplace(x,y,s.tile).second)continue;
            for(const auto& f:s.frames) {
                const auto at=cells.find({x+f.x,y+f.y});
                if(at==cells.end() || at->second.tile!=s.tile || at->second.sub!=f.sub || at->second.level!=z+f.z)
                    issue("road_incomplete",x+f.x,y+f.y,s.tile,at==cells.end()?-1:at->second.tile,f.sub,at==cells.end()?-1:at->second.sub,-1);
            }
            for(const auto& p:s.ports)++roadPorts[{x+p.x,y+p.y,p.dir,z+p.datum}];
        }
        for(const auto& entry:roadPorts) {
            const int x=std::get<0>(entry.first),y=std::get<1>(entry.first),d=std::get<2>(entry.first),z=std::get<3>(entry.first);
            const XY outside{x+MapGenRoads::DX[d],y+MapGenRoads::DY[d]};
            if(entry.second==1 && cells.count({x,y}) && !cells.count(outside))continue;
            const auto mate=roadPorts.find({outside.first,outside.second,(d+4)%8,z});
            bool bridge=false;for(const auto& bank:bridgeLandings)bridge|=bank.Matches(x,y,d,z);
            if(entry.second==1 && bridge)continue;
            if(entry.second!=1 || mate==roadPorts.end() || mate->second!=1)
                issue("road_port",x,y,-1,-1,1,mate==roadPorts.end()?0:mate->second,-1);
        }
        for(const auto& e:cells)if(scene.roadShapes.count(e.second.tile)) {
            bool apron=false;for(const auto& bank:bridgeLandings)apron|=bank.Contains(e.first.first,e.first.second,e.second.level);
            if(apron)continue;
            bool reserved=false;
            for(int yy=-1;yy<=1 && !reserved;++yy)for(int xx=-1;xx<=1;++xx) {
                const auto n=cells.find({e.first.first+xx,e.first.second+yy});
                if(n!=cells.end() && cellKind(n->second)==Kind::Shore){reserved=true;break;}
            }
            if(reserved)issue("road_shore_reservation",e.first.first,e.first.second,e.second.tile,-1,0,1,-1);
        }
        for(const auto& group:scene.foundations) {
            int level=-1;
            for(const auto& at:group) {
                const auto cell=cells.find(at);if(cell==cells.end())continue;const auto& c=cell->second;
                if(level<0)level=c.level;
                const int slope=surfaceRamp(c);
                if(c.ramp || slope>0)issue("building_surface",at.first,at.second,c.tile,-1,0,c.ramp,-1);
                if(c.level!=level)issue("building_height",at.first,at.second,c.tile,-1,level,c.level,-1);
            }
        }
        for(const auto& group:UnsupportedShoreIslands(scene,out))for(const auto& p:group)
            issue("shore_island_on_land",p.x,p.y,p.tile,-1,1,0,-1);
        for (const auto& pocket : FindUnseamedCliffPockets(scene, out)) {
            const auto at = pocket.water.front();
            issue("unseamed_water_cliff_pocket", at.first, at.second, cells.at(at).tile, -1, 0, static_cast<int>(pocket.water.size()), -1);
        }
        for(const auto& group:UnsupportedWaterGround(scene))for(const auto at:group)
            issue("water_ground_residue",at.first,at.second,cells.at(at).tile,-1,0,1,-1);
        for(const auto& artifact:MisplacedShoreComponents(scene,out))for(const auto& p:artifact.pieces)
            issue(artifact.water?"shore_lake_in_sea":"shore_inland_back_chain",p.x,p.y,p.tile,-1,0,1,-1);
        return out;
    }

    int FillShoreLandSides(Snapshot& scene,const Audit* known)
    {
        const auto computed=known?Audit{}:Check(scene);const auto& audit=known?*known:computed;std::set<XY> targets;
        for(const auto& issue:audit.issues)if(issue.hard && issue.code=="shore_land_side")targets.emplace(issue.x,issue.y);
        if(targets.empty())return 0;
        std::vector<int> singles;
        for(const auto& entry:scene.shapes)if(entry.second.kind==Kind::Water && entry.second.slot>=9
            && entry.second.slot<=13 && entry.second.frames.size()==1)singles.push_back(entry.first);
        if(singles.empty())return 0;
        std::set<Anchor> handled;int changes=0;
        for(const auto& at:targets) {
            const auto found=scene.cells.find(at);if(found==scene.cells.end())continue;
            const auto source=found->second;const auto shape=scene.shapes.find(source.tile);
            if(shape==scene.shapes.end() || shape->second.kind!=Kind::Water)continue;
            const auto& water=shape->second;
            if(water.slot==7 || water.slot==8 || water.slot==14)continue;
            const auto* frame=FindFrame(water,source.sub);if(!frame)continue;
            const int ax=at.first-frame->x,ay=at.second-frame->y,datum=source.level-frame->z;
            if(!handled.emplace(ax,ay,source.tile).second)continue;
            bool valid=true;
            for(const auto& f:water.frames) {
                const auto c=scene.cells.find({ax+f.x,ay+f.y});if(c==scene.cells.end())continue;
                const auto& v=c->second;
                if(v.locked || v.tile!=source.tile || v.sub!=f.sub || v.level!=datum+f.z)valid=false;
            }
            if(!valid)continue;
            // Split an intersected 2x2 water image in full, preserving every
            // unaffected wet cell as a complete ordinary single-cell image.
            for(const auto& f:water.frames) {
                const XY xy{ax+f.x,ay+f.y};const auto c=scene.cells.find(xy);if(c==scene.cells.end())continue;
                auto& v=c->second;const bool land=targets.count(xy)!=0;
                const unsigned hash=static_cast<unsigned>(xy.first)*73856093u ^ static_cast<unsigned>(xy.second)*19349663u;
                v.tile=land?scene.beachTile:singles[hash%singles.size()];v.sub=0;v.ramp=0;v.sand=land;++changes;
            }
        }
        return changes;
    }

    int ClearShoreWaterSides(Snapshot& scene,const Audit* known)
    {
        const auto computed=known?Audit{}:Check(scene);const auto& audit=known?*known:computed;
        std::vector<int> singles;
        for(const auto& entry:scene.shapes)if(entry.second.kind==Kind::Water && entry.second.slot>=9
            && entry.second.slot<=13 && entry.second.frames.size()==1)singles.push_back(entry.first);
        if(singles.empty())return 0;
        int changed=0;
        for(const auto& issue:audit.issues)if(issue.hard && issue.code=="shore_sand_in_water") {
            const auto found=scene.cells.find({issue.x,issue.y});if(found==scene.cells.end())continue;
            auto& c=found->second;if(c.locked || !c.sand || c.ramp || CellKind(scene,c)!=Kind::Ground)continue;
            const unsigned hash=static_cast<unsigned>(issue.x)*73856093u ^ static_cast<unsigned>(issue.y)*19349663u;
            c.tile=singles[hash%singles.size()];c.sub=0;c.ramp=0;c.sand=false;++changed;
        }
        return changed;
    }

    static bool StageReplacementImpl(const Snapshot& scene,const std::vector<Placement>& removed,
                          const std::vector<Placement>& added,Snapshot& staged,bool repairHeights)
    {
        std::set<XY> reusable,occupied,waterReset;
        std::set<Anchor> waterImages;
        for(const auto& p:removed) {
            const auto shape=scene.shapes.find(p.tile);if(shape==scene.shapes.end())return false;
            const bool fragment=repairHeights && shape->second.kind==Kind::Shore && !p.complete;
            if(!p.complete && !fragment)return false;
            for(const auto& f:shape->second.frames) {
                const XY at{p.x+f.x,p.y+f.y};const auto c=scene.cells.find(at);if(c==scene.cells.end())continue;
                if(fragment && (c->second.tile!=p.tile || c->second.sub!=f.sub))continue;
                if(c->second.locked || c->second.tile!=p.tile || c->second.sub!=f.sub || c->second.level!=p.datum+f.z || c->second.ramp!=f.ramp)return false;
                reusable.insert(at);
            }
        }
        for(const auto& p:added) {
            const auto shape=scene.shapes.find(p.tile);if(shape==scene.shapes.end() || shape->second.frames.empty())return false;
            bool inside=false;
            for(const auto& f:shape->second.frames) {
                const XY at{p.x+f.x,p.y+f.y};const auto c=scene.cells.find(at);
                if(c==scene.cells.end())continue; // TMP art is clipped by the actual map diamond.
                inside=true;
                if(c->second.locked || p.datum+f.z<0 || p.datum+f.z>12 || !occupied.insert(at).second)return false;
                const bool wet=(((shape->second.kind==Kind::Shore || shape->second.kind==Kind::WaterCliff) && c->second.level==p.datum)
                    || ((shape->second.kind==Kind::WoodBridge || shape->second.kind==Kind::WaterBridge) && c->second.level==p.datum)) && OrdinaryWater(scene,c->second);
                const bool deck=shape->second.kind==Kind::WoodBridge && f.terrain==11 && c->second.level==p.datum;
                if(!reusable.count(at) && ((CellKind(scene,c->second)!=Kind::Ground && !wet) || c->second.ramp
                    || (repairHeights?std::abs(c->second.level-p.datum-f.z)>4:(!deck && c->second.level!=p.datum+f.z))))return false;
                if(wet) {
                    const auto& water=scene.shapes.at(c->second.tile);const auto* own=FindFrame(water,c->second.sub);if(!own)return false;
                    const int ax=at.first-own->x,ay=at.second-own->y,datum=c->second.level-own->z;
                    if(waterImages.emplace(ax,ay,c->second.tile).second)for(const auto& part:water.frames) {
                        const XY xy{ax+part.x,ay+part.y};const auto other=scene.cells.find(xy);if(other==scene.cells.end())continue;
                        const auto& cell=other->second;
                        if(cell.locked || cell.tile!=c->second.tile || cell.sub!=part.sub || cell.level!=datum+part.z || cell.ramp!=part.ramp)return false;
                        waterReset.insert(xy);
                    }
                }
            }
            if(!inside)return false;
        }
        std::vector<int> water;
        for(const auto& entry:scene.shapes)if(entry.second.kind==Kind::Water && entry.second.slot>=9 && entry.second.slot<=13 && entry.second.frames.size()==1)water.push_back(entry.first);
        if(!waterReset.empty() && water.empty())return false;
        staged=scene;
        for(const auto& xy:waterReset) {
            auto& c=staged.cells.at(xy);const unsigned hash=static_cast<unsigned>(xy.first)*73856093u ^ static_cast<unsigned>(xy.second)*19349663u;
            c.tile=water[hash%water.size()];c.sub=0;c.ramp=0;c.sand=false;
        }
        for(const auto& at:reusable){auto& c=staged.cells[at];c.tile=0;c.sub=0;c.ramp=0;c.sand=false;}
        for(const auto& p:removed)if(scene.shapes.at(p.tile).kind==Kind::Shore)for(const auto& f:scene.shapes.at(p.tile).frames) {
            const XY xy{p.x+f.x,p.y+f.y};const auto found=staged.cells.find(xy);if(found==staged.cells.end())continue;
            const auto& original=scene.cells.at(xy);if(original.tile!=p.tile || original.sub!=f.sub)continue;
            auto& c=found->second;const bool wet=f.terrain==9 || f.terrain==10;
            
            if(wet && water.empty())return false;
            const unsigned hash=static_cast<unsigned>(xy.first)*73856093u ^ static_cast<unsigned>(xy.second)*19349663u;
            c.tile=wet?water[hash%water.size()]:scene.beachTile;c.sub=0;c.ramp=0;c.sand=!wet;
        }
        for(const auto& p:added)for(const auto& f:scene.shapes.at(p.tile).frames) {
            const auto at=staged.cells.find({p.x+f.x,p.y+f.y});if(at==staged.cells.end())continue;
            auto& c=at->second;c.tile=p.tile;c.sub=f.sub;c.level=p.datum+f.z;c.ramp=f.ramp;c.sand=false;
        }
        return true;
    }

    bool StageReplacement(const Snapshot& scene,const std::vector<Placement>& removed,
                          const std::vector<Placement>& added,Snapshot& staged)
    {
        return StageReplacementImpl(scene,removed,added,staged,false);
    }
    bool ClosesChangedImages(const Snapshot& before,const Snapshot& after,const Audit& audit)
    {
        std::set<int> changed;
        for(size_t id=0;id<audit.pieces.size();++id) {
            const auto& p=audit.pieces[id];const auto& shape=after.shapes.at(p.tile);
            for(const auto& f:shape.frames) {
                const XY xy{p.x+f.x,p.y+f.y};const auto a=before.cells.find(xy),b=after.cells.find(xy);
                if(a==before.cells.end() || b==after.cells.end())continue;
                if(a->second.tile!=b->second.tile || a->second.sub!=b->second.sub || a->second.level!=b->second.level || a->second.ramp!=b->second.ramp) {
                    changed.insert(static_cast<int>(id));break;
                }
            }
        }
        for(const auto& issue:audit.issues)if(issue.hard && changed.count(issue.piece))return false;
        return true;
    }

    bool PreservesHardConstraints(const Snapshot& before,const Snapshot& after,const Audit& prior,const Audit& next)
    {
        for(const auto& entry:before.cells)if(entry.second.locked) {
            const auto found=after.cells.find(entry.first);if(found==after.cells.end())return false;
            const auto& a=entry.second;const auto& b=found->second;
            if(!b.locked || std::tie(a.tile,a.sub,a.level,a.ramp)!=std::tie(b.tile,b.sub,b.level,b.ramp))return false;
        }
        if(!ClosesChangedImages(before,after,next))return false;
        std::map<std::string,int> counts;std::set<std::tuple<std::string,int,int>> existing;
        for(const auto& i:prior.issues)if(i.hard){++counts[i.code];existing.emplace(i.code,i.x,i.y);}
        for(const auto& i:next.issues)if(i.hard && (--counts[i.code]<0 || !existing.count({i.code,i.x,i.y})))return false;
        return true;
    }

    bool OnlyAddsLand(const Snapshot& before,const Snapshot& after)
    {
        const auto retained=[&](XY at,const Cell& a,const Cell* b) {
            if(!Walkable(before,a) || IsCliffBackCovered(before,at))return true;
            return b && a.level==b->level && a.ramp==b->ramp
                && Walkable(after,*b) && !IsCliffBackCovered(after,at);
        };
        // TMP catalogues are immutable during ordinary placement transactions.
        // Compare their movement-relevant fields as well as shared ground
        // metadata before restricting the check to changed cells' influences.
        bool sameMetadata=before.surfaceRamps==after.surfaceRamps && before.surfaceTerrains==after.surfaceTerrains
            && before.shapes.size()==after.shapes.size();
        if(sameMetadata) {
            auto other=after.shapes.begin();
            for(const auto& shape:before.shapes) {
                if(shape.first!=other->first || shape.second.kind!=other->second.kind
                    || shape.second.frames.size()!=other->second.frames.size()){sameMetadata=false;break;}
                for(size_t i=0;i<shape.second.frames.size();++i) {
                    const auto& a=shape.second.frames[i];const auto& b=other->second.frames[i];
                    if(a.sub!=b.sub || a.ramp!=b.ramp || a.terrain!=b.terrain){sameMetadata=false;break;}
                }
                if(!sameMetadata)break;++other;
            }
        }
        if(!sameMetadata) {
            auto next=after.cells.begin();
            for(const auto& entry:before.cells) {
                while(next!=after.cells.end() && next->first<entry.first)++next;
                if(!retained(entry.first,entry.second,next!=after.cells.end() && next->first==entry.first?&next->second:nullptr))return false;
            }
            return true;
        }
        std::vector<XY> affected;
        const auto include=[&](XY at) {
            affected.push_back(at);
            // A rock's shadow reaches only these two diagonal clear cells.
            affected.emplace_back(at.first-1,at.second-1);affected.emplace_back(at.first-2,at.second-2);
            // A bridge overlay changes coverage exemptions in its three lanes.
            affected.emplace_back(at.first-1,at.second);affected.emplace_back(at.first+1,at.second);
            affected.emplace_back(at.first,at.second-1);affected.emplace_back(at.first,at.second+1);
        };
        auto old=before.cells.begin(),next=after.cells.begin();
        while(old!=before.cells.end() || next!=after.cells.end()) {
            if(next==after.cells.end() || (old!=before.cells.end() && old->first<next->first)) {
                if(!retained(old->first,old->second,nullptr))return false;
                include(old->first);++old;
            } else if(old==before.cells.end() || next->first<old->first) {
                include(next->first);++next;
            } else {
                const auto& a=old->second;const auto& b=next->second;
                if(a.tile!=b.tile || a.sub!=b.sub || a.level!=b.level || a.ramp!=b.ramp || a.overlay!=b.overlay) {
                    if(!retained(old->first,a,&b))return false;
                    include(old->first);
                }
                ++old;++next;
            }
        }
        std::sort(affected.begin(),affected.end());affected.erase(std::unique(affected.begin(),affected.end()),affected.end());
        for(const auto at:affected) {
            const auto a=before.cells.find(at);if(a==before.cells.end())continue;
            const auto b=after.cells.find(at);
            if(!retained(at,a->second,b==after.cells.end()?nullptr:&b->second))return false;
        }
        return true;
    }


    bool PreservesLandAccess(const Snapshot& before,const Snapshot& after)
    {
        const auto walkable=[](const Snapshot& s,XY at,const Cell& c){return Walkable(s,c) && !IsCliffBackCovered(s,at);};

        if(OnlyAddsLand(before,after))return true;
        int left=0,right=0,top=0,bottom=0;bool first=true;
        for(const auto* scene:{&before,&after})for(const auto& entry:scene->cells) {
            const int x=entry.first.first,y=entry.first.second;
            if(first){left=right=x;top=bottom=y;first=false;}
            else {left=(std::min)(left,x);right=(std::max)(right,x);top=(std::min)(top,y);bottom=(std::max)(bottom,y);}
        }
        const int64_t width=int64_t(right)-left+1,height=int64_t(bottom)-top+1;
        if(!first && width<=2048 && height<=2048 && (width+2)*(height+2)<=4194304) {
            const int stride=static_cast<int>(width)+4,count=stride*(static_cast<int>(height)+4);
            const auto index=[&](const XY& at){return at.first-left+2+(at.second-top+2)*stride;};
            const auto flood=[&](const Snapshot& scene) {
                static const int z[19][4]={
                    {0,0,0,0},{0,1,1,0},{0,0,1,1},{1,0,0,1},{1,1,0,0},
                    {0,0,1,0},{0,0,0,1},{1,0,0,0},{0,1,0,0},{0,1,1,1},
                    {1,0,1,1},{1,1,0,1},{1,1,1,0},{0,1,2,1},{1,0,1,2},
                    {2,1,0,1},{1,2,1,0},{0,1,0,1},{1,0,1,0}};
                const int offset[4]={1,stride,-1,-stride};
                const int ea[4][2]={{1,2},{3,2},{0,3},{0,1}},eb[4][2]={{0,3},{0,1},{1,2},{3,2}};
                enum : uint8_t {Pass=1,FlatClear=2,Rock=4,Bridge=8};
                struct Surface {int level=0;uint8_t ramp=0,flags=0;};
                struct Art {bool pass=false,flatClear=false,rock=false;};
                // Repeated clear/water subframes dominate these scans. A
                // call-local, key-checked cache avoids a tree lookup per cell;
                // collisions only reclassify art and never reuse a stale entry.
                struct ArtEntry {int tile=0,sub=0;Art art;bool valid=false;};
                ArtEntry art[512];
                const auto describe=[&](const Cell& c)->const Art& {
                    const auto key=std::make_pair(c.tile,c.sub);
                    auto& cached=art[(static_cast<uint32_t>(c.tile)*2654435761u^static_cast<uint32_t>(c.sub)*2246822519u)&511u];
                    if(cached.valid && cached.tile==c.tile && cached.sub==c.sub)return cached.art;
                    Art value;int terrain=-1,ramp=0;const auto shape=scene.shapes.find(c.tile);
                    if(shape!=scene.shapes.end()) {
                        const auto kind=shape->second.kind;const auto* frame=FindFrame(shape->second,c.sub);
                        value.pass=kind==Kind::Ground || (frame && (kind==Kind::Ramp || kind==Kind::Shore || kind==Kind::WoodBridge || kind==Kind::WaterBridge)
                            && (kind==Kind::Shore?frame->terrain==14:frame->terrain!=15));
                        if(frame){terrain=frame->terrain;ramp=frame->ramp;}
                    } else {
                        value.pass=true;
                        if(scene.surfaceTerrains) {
                            const auto found=scene.surfaceTerrains->find(key);
                            if(found!=scene.surfaceTerrains->end())terrain=found->second;
                        } else terrain=0;
                        if(scene.surfaceRamps) {
                            const auto found=scene.surfaceRamps->find(key);
                            if(found!=scene.surfaceRamps->end())ramp=found->second;
                        }
                    }
                    value.flatClear=!ramp && (terrain==0 || terrain==13);
                    value.rock=terrain==7 || terrain==8 || terrain==15;
                    cached.tile=c.tile;cached.sub=c.sub;cached.art=value;cached.valid=true;return cached.art;
                };
                std::vector<Surface> grid(count);std::vector<uint8_t> seen(count,0);std::vector<int> queue;queue.reserve(scene.cells.size());
                for(const auto& entry:scene.cells) {
                    const auto& cell=entry.second;const auto& image=describe(cell);const int at=index(entry.first);
                    auto& surface=grid[at];surface.level=cell.level;surface.ramp=static_cast<uint8_t>(cell.ramp);
                    surface.flags|=(image.pass && cell.ramp>=0 && cell.ramp<19?Pass:0)
                        |(image.flatClear && !cell.ramp?FlatClear:0)|(image.rock?Rock:0);
                    if(cell.overlay>=74 && cell.overlay<=101)surface.flags|=Bridge;
                    if(cell.overlay==MapGenWoodBridges::OverlayX)for(int lane=-1;lane<=1;++lane)grid[at+stride*lane].flags|=Bridge;
                    if(cell.overlay==MapGenWoodBridges::OverlayY)for(int lane=-1;lane<=1;++lane)grid[at+lane].flags|=Bridge;
                }
                const int diagonal=stride+1;
                for(int at=0;at<count;++at) {
                    auto& surface=grid[at];if(!(surface.flags&Pass))continue;
                    if((surface.flags&(FlatClear|Bridge))==FlatClear) {
                        const auto& first=grid[at+diagonal];const auto& second=grid[at+2*diagonal];
                        if(((first.flags&Rock) && first.level>=surface.level+4)
                            || ((second.flags&Rock) && second.level>=surface.level+4)){surface.flags&=static_cast<uint8_t>(~Pass);continue;}
                    }
                    if(surface.level==scene.baseLevel && !surface.ramp){seen[at]=1;queue.push_back(at);}
                }
                for(size_t q=0;q<queue.size();++q) {
                    const int at=queue[q];const auto a=grid[at];
                    for(int d=0;d<4;++d) {
                        const int to=at+offset[d];const auto b=grid[to];if(seen[to] || !(b.flags&Pass))continue;
                        bool connected=true;for(int k=0;k<2;++k)connected&=a.level+z[a.ramp][ea[d][k]]==b.level+z[b.ramp][eb[d][k]];
                        if(connected){seen[to]=1;queue.push_back(to);}
                    }
                }
                return seen;
            };
            const auto was=flood(before),now=flood(after);auto n=after.cells.begin();
            for(const auto& entry:before.cells) {
                const auto& a=entry.second;const auto& at=entry.first;
                if(!was[index(at)] || a.level<=before.baseLevel || a.ramp || a.waterfallPlane || CellKind(before,a)!=Kind::Ground)continue;
                while(n!=after.cells.end() && n->first<at)++n;
                if(n==after.cells.end() || n->first!=at)continue;const auto& b=n->second;
                if(a.tile==b.tile && a.sub==b.sub && a.level==b.level && a.ramp==b.ramp && !now[index(at)]){RandomMapGenerator::DiagLog("ACCESS lost (%d,%d) level=%d",at.first,at.second,a.level);return false;}
            }
            return true;
        }
        // Sparse or unusually distant coordinates use the unbounded model.
        const auto reachable=[&](const Snapshot& s) {
            static const int z[19][4]={
                {0,0,0,0},{0,1,1,0},{0,0,1,1},{1,0,0,1},{1,1,0,0},
                {0,0,1,0},{0,0,0,1},{1,0,0,0},{0,1,0,0},{0,1,1,1},
                {1,0,1,1},{1,1,0,1},{1,1,1,0},{0,1,2,1},{1,0,1,2},
                {2,1,0,1},{1,2,1,0},{0,1,0,1},{1,0,1,0}};
            const int nx[]={1,0,-1,0},ny[]={0,1,0,-1};
            const int edgeA[4][2]={{1,2},{3,2},{0,3},{0,1}},edgeB[4][2]={{0,3},{0,1},{1,2},{3,2}};
            std::set<XY> seen;std::vector<XY> queue;
            for(const auto& entry:s.cells)if(walkable(s,entry.first,entry.second) && entry.second.level==s.baseLevel && !entry.second.ramp) {
                seen.insert(entry.first);queue.push_back(entry.first);
            }
            for(size_t i=0;i<queue.size();++i) {
                const auto at=queue[i];const auto& a=s.cells.at(at);
                for(int d=0;d<4;++d) {
                    const XY xy{at.first+nx[d],at.second+ny[d]};if(seen.count(xy))continue;
                    const auto next=s.cells.find(xy);if(next==s.cells.end() || !walkable(s,xy,next->second))continue;
                    const auto& b=next->second;bool connects=true;
                    for(int k=0;k<2;++k)connects&=a.level+z[a.ramp][edgeA[d][k]]==b.level+z[b.ramp][edgeB[d][k]];
                    if(connects){seen.insert(xy);queue.push_back(xy);}
                }
            }
            return seen;
        };
        const auto wasReachable=reachable(before),nowReachable=reachable(after);
        for(const auto& at:wasReachable) {
            const auto& a=before.cells.at(at);
            // Mouth ground is explicitly reclassified by the directed
            // waterfall-side pass after joins. Its old plane may be the bug
            // being repaired, rather than an established plateau route.
            if(a.level<=before.baseLevel || a.ramp || a.waterfallPlane || CellKind(before,a)!=Kind::Ground)continue;
            const auto next=after.cells.find(at);if(next==after.cells.end())continue;
            const auto& b=next->second;
            if(a.tile==b.tile && a.sub==b.sub && a.level==b.level && a.ramp==b.ramp && !nowReachable.count(at)){RandomMapGenerator::DiagLog("ACCESS lost (%d,%d) level=%d",at.first,at.second,a.level);return false;}
        }
        return true;
    }

    RepairResult Repair(Snapshot& scene,int candidateBudget,int commitBudget,RepairScope scope)
    {
        RepairResult result;result.before=Check(scene);result.after=result.before;
        candidateBudget=(std::max)(0,candidateBudget);commitBudget=(std::max)(0,commitBudget);
        // Every accepted transaction must strictly reduce hard errors. A
        // legal scene cannot accept a repair, even if it contains harmless
        // clipped shore images at the map boundary.
        if(result.after.HardErrors()==0)return result;
        const auto accept=[&](Snapshot& staged,bool waterfallJoin=false) {
            auto audit=Check(staged);
            // Shore fragments can become complete during any repair. Commit
            // their newly required dry land in the same audited transaction.
            if(audit.Count("shore_land_side") && FillShoreLandSides(staged,&audit))audit=Check(staged);
            if(audit.Count("shore_sand_in_water") && ClearShoreWaterSides(staged,&audit))audit=Check(staged);
            if(!PreservesHardConstraints(scene,staged,result.after,audit) || audit.HardErrors()>=result.after.HardErrors()){++result.rejected;return false;}
            std::map<std::string,int> counts;
            std::set<std::tuple<std::string,int,int>> existing;
            for(const auto& i:result.after.issues)if(i.hard){++counts[i.code];existing.emplace(i.code,i.x,i.y);}
            for(const auto& i:audit.issues)if(i.hard && (--counts[i.code]<0 || !existing.count({i.code,i.x,i.y}))){++result.rejected;return false;}
            if(!waterfallJoin && !PreservesLandAccess(scene,staged)){++result.rejected;return false;}
            scene=std::move(staged);result.after=std::move(audit);++result.accepted;return true;
        };
        // Committing replaces both the snapshot and its audit. Keep the
        // catalogue and each pass's findings alive while nested searches
        // unwind after acceptance; their range iterators must stay valid.
        const auto shapes=scene.shapes;
        while(result.after.HardErrors()>0 && result.accepted<commitBudget && result.candidates<candidateBudget) {
            const auto current=result.after;
            bool changed=false;std::vector<Placement> loop;
            for(const auto& i:current.issues)if(scope!=RepairScope::Shores && i.code=="filler_only_loop" && i.piece>=0)loop.push_back(current.pieces[i.piece]);
            Snapshot staged;
            if(scope!=RepairScope::Cliffs && current.Count("shore_island_on_land")) {
                ++result.candidates;staged=scene;
                if(FillUnsupportedShoreIslands(staged,&current) && accept(staged))continue;
            }
            if (scope == RepairScope::All && current.Count("unseamed_water_cliff_pocket")) {
                for (const auto& pocket : FindUnseamedCliffPockets(scene, current)) {
                    ++result.candidates;
                    staged = scene;
                    if (StageDryCliffPocket(staged, current, pocket) && accept(staged)) { changed = true; break; }
                }
                if (changed) continue;
            }
            if(scope!=RepairScope::Cliffs && current.Count("water_ground_residue")) {
                ++result.candidates;staged=scene;
                if(ClearUnsupportedWaterGround(staged,&current) && accept(staged))continue;
            }
            if(scope!=RepairScope::Shores && current.Count("cliff_ground_plane")) {
                ++result.candidates;staged=scene;
                for(const auto& i:current.issues)if(i.code=="cliff_ground_plane") {
                    auto& c=staged.cells.at({i.x,i.y});if(!c.locked && c.overlay<0)c.level=i.expected;
                }
                if(accept(staged))continue;
            }
            if(scope!=RepairScope::Cliffs && (current.Count("shore_lake_in_sea") || current.Count("shore_inland_back_chain"))) {
                ++result.candidates;staged=scene;
                if(RepairMisplacedShoreComponents(staged,&current) && accept(staged))continue;
            }
            if(scope!=RepairScope::Cliffs && current.Count("shore_sand_in_water")) {
                ++result.candidates;staged=scene;
                if(ClearShoreWaterSides(staged,&current) && accept(staged))continue;
            }
            if(scope!=RepairScope::Cliffs && current.Count("shore_land_side")) {
                ++result.candidates;staged=scene;
                if(FillShoreLandSides(staged,&current) && accept(staged))continue;
            }
            if(!loop.empty()) {
                ++result.candidates;
                if(StageReplacementImpl(scene,loop,{},staged,true))changed=accept(staged);
            }
            if(changed)continue;
            // If a coast/fall has replaced part of an ordinary 2x2 water
            // image, its surviving cells must become complete single-cell
            // water images. Reef variants are never discarded this way.
            std::vector<int> singles;
            for(const auto& entry:shapes)if(entry.second.kind==Kind::Water && entry.second.slot>=9
                && entry.second.slot<=13 && entry.second.frames.size()==1)singles.push_back(entry.first);
            // Compact a surviving shore strip without changing its wet/dry
            // cells. A fully overwritten beach side may leave only water;
            // that remnant is ordinary water, not a partial coastline image.
            for(const auto& p:current.pieces) {
                if(result.candidates>=candidateBudget)break;
                const auto& s=shapes.at(p.tile);
                if(p.complete || s.kind!=Kind::Shore)continue;
                std::map<XY,Frame> surviving;bool locked=false,allWet=true,allDry=true;
                for(const auto& f:s.frames) {
                    const XY at{p.x+f.x,p.y+f.y};const auto c=scene.cells.find(at);
                    if(c==scene.cells.end() || c->second.tile!=p.tile || c->second.sub!=f.sub)continue;
                    surviving[at]=f;locked|=c->second.locked;allWet&=f.terrain==9 || f.terrain==10;allDry&=f.terrain==14;
                }
                if(locked || surviving.empty())continue;
                if((allWet && !singles.empty()) || allDry) {
                    staged=scene;
                    for(const auto& f:surviving) {
                        auto& c=staged.cells[f.first];const unsigned hash=static_cast<unsigned>(f.first.first)*73856093u ^ static_cast<unsigned>(f.first.second)*19349663u;
                        c.tile=allDry?scene.beachTile:singles[hash%singles.size()];c.sub=0;c.ramp=0;c.sand=allDry;
                    }
                    ++result.candidates;if(accept(staged)){changed=true;break;}
                }
                for(const auto& entry:shapes) {
                    if(result.candidates>=candidateBudget || changed)break;
                    const auto& shape=entry.second;if(shape.kind!=Kind::Shore || shape.frames.empty() || shape.slot>=41)continue;
                    std::set<XY> anchors;
                    for(const auto& own:surviving)for(const auto& f:shape.frames)
                        if(f.terrain==own.second.terrain)anchors.emplace(own.first.first-f.x,own.first.second-f.y);
                    for(const auto& at:anchors) {
                        int covered=0;bool fits=true;
                        for(const auto& f:shape.frames) {
                            const XY xy{at.first+f.x,at.second+f.y};const auto c=scene.cells.find(xy);if(c==scene.cells.end())continue;
                            const auto old=surviving.find(xy);
                            if(old==surviving.end() || old->second.terrain!=f.terrain || c->second.level!=p.datum+f.z){fits=false;break;}
                            ++covered;
                        }
                        if(!fits || covered!=static_cast<int>(surviving.size()))continue;
                        ++result.candidates;staged=scene;
                        for(const auto& f:shape.frames) {
                            auto c=staged.cells.find({at.first+f.x,at.second+f.y});if(c==staged.cells.end())continue;
                            c->second.tile=shape.tile;c->second.sub=f.sub;c->second.ramp=f.ramp;
                        }
                        if(accept(staged)){changed=true;break;}
                        if(result.candidates>=candidateBudget)break;
                    }
                    if(changed)break;
                }
                if(changed)break;
            }
            if(changed)continue;
            // Repack an unlocked fragment with the complete shores that
            // overwrite it, preserving its original wet/dry and height mask.
            // Existing object cells remain immutable transaction boundaries.
            if(scope!=RepairScope::Cliffs && !singles.empty())for(const auto& fragment:current.pieces) {
                if(fragment.complete || shapes.at(fragment.tile).kind!=Kind::Shore)continue;
                std::set<XY> broken;
                for(const auto& f:shapes.at(fragment.tile).frames)broken.emplace(fragment.x+f.x,fragment.y+f.y);
                std::vector<Placement> removed{fragment};std::map<XY,bool> region;bool locked=false;
                for(const auto& p:current.pieces) {
                    if(p.x==fragment.x && p.y==fragment.y && p.tile==fragment.tile)continue;
                    const auto& s=shapes.at(p.tile);if(s.kind!=Kind::Shore || p.datum!=fragment.datum)continue;
                    bool touches=false;for(const auto& f:s.frames)touches|=broken.count({p.x+f.x,p.y+f.y})!=0;
                    if(touches)removed.push_back(p);
                }
                if(removed.size()<2 || removed.size()>4)continue;
                for(const auto& p:removed)for(const auto& f:shapes.at(p.tile).frames) {
                    const XY xy{p.x+f.x,p.y+f.y};const auto c=scene.cells.find(xy);
                    if(c==scene.cells.end() || c->second.tile!=p.tile || c->second.sub!=f.sub)continue;
                    locked|=c->second.locked || c->second.ramp || c->second.level!=fragment.datum;
                    region[xy]=f.terrain==14;
                }
                if(locked || region.empty() || region.size()>32)continue;
                struct Cover {Placement piece;std::set<XY> cells;int rank;};std::vector<Cover> covers;
                std::set<std::tuple<int,int,int>> seen;
                for(const auto& entry:shapes) {
                    const auto& s=entry.second;if(s.kind!=Kind::Shore || s.slot>=41 || s.frames.empty())continue;
                    for(const auto& xy:region)for(const auto& pin:s.frames) {
                        const int ax=xy.first.first-pin.x,ay=xy.first.second-pin.y;
                        if(!seen.emplace(ax,ay,s.tile).second)continue;
                        Cover cover{{ax,ay,s.tile,fragment.datum,true},{},-static_cast<int>(s.frames.size())};bool fits=true;
                        for(const auto& f:s.frames) {
                            const XY at{ax+f.x,ay+f.y};const auto own=region.find(at);
                            if(own==region.end() || f.z || f.ramp || (f.terrain==14)!=own->second){fits=false;break;}
                            cover.cells.insert(at);
                        }
                        if(fits){if(ax==fragment.x && ay==fragment.y && s.tile==fragment.tile)cover.rank-=100;covers.push_back(std::move(cover));}
                    }
                }
                std::stable_sort(covers.begin(),covers.end(),[](const Cover&a,const Cover&b){return a.rank<b.rank;});
                std::set<XY> covered;std::vector<Placement> path;int budget=4096;bool repaired=false;
                const auto pack=[&](const auto& self)->void {
                    if(repaired || --budget<0 || result.candidates>=candidateBudget)return;
                    auto next=region.begin();while(next!=region.end() && covered.count(next->first))++next;
                    if(next==region.end()) {
                        ++result.candidates;
                        if(StageReplacementImpl(scene,removed,path,staged,true) && accept(staged))repaired=true;
                        return;
                    }
                    const auto at=next->first;
                    for(const auto& cover:covers) {
                        if(!cover.cells.count(at) || std::any_of(cover.cells.begin(),cover.cells.end(),[&](XY xy){return covered.count(xy)!=0;}))continue;
                        path.push_back(cover.piece);covered.insert(cover.cells.begin(),cover.cells.end());self(self);
                        if(repaired)return;
                        for(const auto& xy:cover.cells)covered.erase(xy);path.pop_back();
                        if(budget<0 || result.candidates>=candidateBudget)return;
                    }
                    covered.insert(at);self(self);covered.erase(at);
                };
                pack(pack);if(repaired){changed=true;break;}
            }
            if(changed)continue;
            bool partialWater=false;
            if(!singles.empty()) {
                staged=scene;
                for(const auto& p:current.pieces) {
                    const auto& s=shapes.at(p.tile);
                    if(p.complete || s.kind!=Kind::Water || s.slot==7 || s.slot==8 || s.slot==14)continue;
                    for(const auto& f:s.frames) {
                        const XY at{p.x+f.x,p.y+f.y};const auto cell=scene.cells.find(at);
                        if(cell==scene.cells.end() || cell->second.locked || cell->second.tile!=p.tile || cell->second.sub!=f.sub)continue;
                        auto& target=staged.cells[at];
                        const unsigned hash=static_cast<unsigned>(at.first)*73856093u ^ static_cast<unsigned>(at.second)*19349663u;
                        target.tile=singles[hash%singles.size()];target.sub=0;target.ramp=0;partialWater=true;
                    }
                }
            }
            if(partialWater && result.candidates<candidateBudget) {
                ++result.candidates;changed=accept(staged);
            }
            if(changed)continue;
            std::map<Key,std::vector<int>> existingPorts;
            for(size_t id=0;id<current.pieces.size();++id) {
                const auto& p=current.pieces[id];if(!p.complete)continue;
                for(const auto& e:shapes.at(p.tile).ports)
                    existingPorts[{p.x+e.x,p.y+e.y,e.dir,e.side,p.datum+e.datum,e.domain}].push_back(static_cast<int>(id));
            }
            // A contour cut can be flattened while joining nearby ramps.
            // Remove its now unsupported cliff chain as complete images, only
            // when the real terrain heights and every other constraint still
            // validate. A genuine height boundary cannot pass this transaction.
            if(scope!=RepairScope::Shores && scene.surfaceRamps) {
                std::set<int> visited;
                for(const auto& issue:current.issues) {
                    if(result.candidates>=candidateBudget || changed)break;
                    if(issue.code!="cliff_port" || issue.piece<0 || visited.count(issue.piece))continue;
                    const auto& first=current.pieces[issue.piece];
                    if(shapes.at(first.tile).kind!=Kind::Cliff)continue;
                    std::vector<int> pending{issue.piece};visited.insert(issue.piece);
                    bool attached=false,complete=true;
                    for(size_t q=0;q<pending.size();++q) {
                        const auto& p=current.pieces[pending[q]];complete&=p.complete;
                        for(const auto& port:shapes.at(p.tile).ports) {
                            const auto linked=existingPorts.find({p.x+port.x+dx[port.dir],p.y+port.y+dy[port.dir],port.dir^2,port.side,p.datum+port.datum,port.domain});
                            if(linked==existingPorts.end())continue;
                            for(int id:linked->second) {
                                if(id==pending[q])continue;
                                if(shapes.at(current.pieces[id].tile).kind!=Kind::Cliff){attached=true;continue;}
                                if(visited.insert(id).second)pending.push_back(id);
                            }
                        }
                    }
                    if(attached || !complete || pending.size()>128)continue;
                    std::vector<Placement> removed;for(int id:pending)removed.push_back(current.pieces[id]);
                    ++result.candidates;
                    Snapshot cleared;
                    if(!StageReplacementImpl(scene,removed,{},cleared,false))continue;
                    staged=cleared;
                    if(accept(staged)){changed=true;break;}
                    std::set<XY> footprint;std::map<int,int> planes;
                    for(const auto& p:removed)for(const auto& f:shapes.at(p.tile).frames)footprint.emplace(p.x+f.x,p.y+f.y);
                    for(const auto& at:footprint)for(int direction=0;direction<4;++direction) {
                        const XY next{at.first+dx[direction],at.second+dy[direction]};
                        if(footprint.count(next))continue;
                        const auto n=scene.cells.find(next);if(n==scene.cells.end())continue;
                        const int ramp=SurfaceRamp(scene,n->second);if(ramp<0 || ramp>=19)continue;
                        for(int corner=0;corner<4;++corner)++planes[n->second.level+MapGenHills::Corners[ramp][corner]];
                    }
                    std::vector<std::pair<int,int>> ranked;
                    for(const auto& plane:planes)ranked.emplace_back(-plane.second,plane.first);
                    std::sort(ranked.begin(),ranked.end());
                    for(const auto& rank:ranked) {
                        if(result.candidates>=candidateBudget || changed)break;
                        const int level=rank.second;if(level<0 || level>12)continue;
                        bool valid=true;staged=cleared;
                        for(const auto& at:footprint) {
                            auto c=staged.cells.find(at);if(c==staged.cells.end())continue;
                            if(std::abs(c->second.level-level)>4){valid=false;break;}
                            c->second.level=level;
                        }
                        if(!valid)continue;
                        ++result.candidates;if(accept(staged)){changed=true;break;}
                    }
                    if(changed)break;
                }
            }
            if(changed)continue;
            const auto openCount=[&](const Placement& p,int excluded) {
                int count=0;
                for(const auto& e:shapes.at(p.tile).ports) {
                    const auto found=existingPorts.find({p.x+e.x+dx[e.dir],p.y+e.y+dy[e.dir],e.dir^2,e.side,p.datum+e.datum,e.domain});
                    bool match=false;
                    if(found!=existingPorts.end())for(int id:found->second)match|=id!=excluded;
                    if(!match && scene.cells.count({p.x+e.x+dx[e.dir],p.y+e.y+dy[e.dir]}))++count;
                }
                return count;
            };
            // Close a genuinely missing image before replacing good ones.
            // Every new port must match an existing terminal or leave the
            // actual map diamond; the shared transaction gate still applies.
            for(const auto& issue:current.issues) {
                if(result.candidates>=candidateBudget || changed)break;
                if((issue.code!="cliff_port" && issue.code!="shore_port") || issue.piece<0 || (scope==RepairScope::Cliffs && issue.code!="cliff_port") || (scope==RepairScope::Shores && issue.code!="shore_port"))continue;
                const auto& source=current.pieces[issue.piece];
                for(const auto& port:shapes.at(source.tile).ports) {
                    if(changed || result.candidates>=candidateBudget)break;
                    const auto domain=issue.code=="cliff_port"?Domain::Cliff:Domain::Shore;if(port.domain!=domain)continue;
                    const XY at{source.x+port.x+dx[port.dir],source.y+port.y+dy[port.dir]};
                    const auto match=existingPorts.find({at.first,at.second,port.dir^2,port.side,source.datum+port.datum,port.domain});
                    if(match!=existingPorts.end() || !scene.cells.count(at))continue;
                    for(const auto& entry:shapes) {
                        if(changed || result.candidates>=candidateBudget)break;
                        const auto& shape=entry.second;const auto kind=domain==Domain::Cliff?Kind::Cliff:Kind::Shore;
                        if(shape.kind!=kind || (kind==Kind::Shore && shape.slot>=41))continue;
                        for(const auto& e:shape.ports) {
                            if(changed || result.candidates>=candidateBudget)break;
                            if(e.domain!=domain || e.dir!=(port.dir^2) || e.side!=port.side)continue;
                            const Placement candidate{at.first-e.x,at.second-e.y,shape.tile,source.datum+port.datum-e.datum,true};
                            if(openCount(candidate,-1))continue;
                            ++result.candidates;
                            if(StageReplacementImpl(scene,{}, {candidate},staged,true) && accept(staged)){changed=true;break;}
                        }
                    }
                }
            }
            if(changed)continue;            std::map<XY,int> owner;
            for(size_t id=0;id<current.pieces.size();++id) {
                const auto& p=current.pieces[id];if(!p.complete)continue;
                for(const auto& f:shapes.at(p.tile).frames)if(scene.cells.count({p.x+f.x,p.y+f.y}))owner[{p.x+f.x,p.y+f.y}]=static_cast<int>(id);
            }
            const auto coupledRewrite=[&]() {
                const auto isLocked=[&](int id) {
                    const auto& p=current.pieces[id];
                    for(const auto& f:shapes.at(p.tile).frames){const auto c=scene.cells.find({p.x+f.x,p.y+f.y});if(c!=scene.cells.end() && c->second.locked)return true;}
                    return false;
                };
                int coupledWork=16000;struct End {int owner;Port port;};std::vector<End> pending;
                for(size_t id=0;id<current.pieces.size();++id) {
                    const auto& p=current.pieces[id];if(!p.complete)continue;
                    for(auto port:shapes.at(p.tile).ports) {
                        if(port.domain==Domain::WaterfallBody || (scope==RepairScope::Cliffs && port.domain!=Domain::Cliff) || (scope==RepairScope::Shores && port.domain!=Domain::Shore))continue;
                        port.x+=p.x;port.y+=p.y;port.datum+=p.datum;
                        if(!scene.cells.count({port.x+dx[port.dir],port.y+dy[port.dir]}))continue;
                        const auto found=existingPorts.find({port.x+dx[port.dir],port.y+dy[port.dir],port.dir^2,port.side,port.datum,port.domain});
                        if(found==existingPorts.end())pending.push_back({static_cast<int>(id),port});
                    }
                }
                for(size_t a=0;a<pending.size();++a)for(size_t b=a;b<pending.size();++b) {
                    if(coupledWork<=0)return false;const auto one=pending[a],two=pending[b];if(one.port.domain!=two.port.domain || one.port.datum!=two.port.datum
                        || std::abs(one.port.x-two.port.x)+std::abs(one.port.y-two.port.y)>10)continue;
                    const Kind kind=one.port.domain==Domain::Cliff?Kind::Cliff:Kind::Shore;
                    if(a==b && kind==Kind::Cliff)continue;
                    std::vector<int> blockers;
                    for(size_t id=0;id<current.pieces.size();++id) {
                        const auto& p=current.pieces[id];const auto& s=shapes.at(p.tile);
                        if(!p.complete || s.kind!=kind || p.datum!=one.port.datum || isLocked(static_cast<int>(id)) || (kind==Kind::Shore && s.slot>=41))continue;
                        if(std::abs(p.x-one.port.x)+std::abs(p.y-one.port.y)<=5 || std::abs(p.x-two.port.x)+std::abs(p.y-two.port.y)<=5)blockers.push_back(static_cast<int>(id));
                    }
                    std::stable_sort(blockers.begin(),blockers.end(),[&](int x,int y){
                        const auto distance=[&](int id){const auto& p=current.pieces[id];return (std::min)(std::abs(p.x-one.port.x)+std::abs(p.y-one.port.y),std::abs(p.x-two.port.x)+std::abs(p.y-two.port.y));};return distance(x)<distance(y);
                    });
                    if(blockers.size()>4)blockers.resize(4);
                    for(int blocker:blockers)for(int extent=0;extent<3;++extent) {
                        if(result.candidates>=candidateBudget)return false;
                        std::set<int> removedIds{blocker};
                        for(const auto& end:{one,two})if(shapes.at(current.pieces[end.owner].tile).kind==kind && !isLocked(end.owner))removedIds.insert(end.owner);
                        for(int round=0;round<extent;++round) {
                            const auto previous=removedIds;
                            for(int id:previous) {
                                const auto& p=current.pieces[id];for(const auto& e:shapes.at(p.tile).ports) {
                                    const auto found=existingPorts.find({p.x+e.x+dx[e.dir],p.y+e.y+dy[e.dir],e.dir^2,e.side,p.datum+e.datum,e.domain});
                                    if(found!=existingPorts.end())for(int next:found->second)if(current.pieces[next].complete && shapes.at(current.pieces[next].tile).kind==kind && !isLocked(next))removedIds.insert(next);
                                }
                            }
                        }
                        std::vector<Placement> removed;std::set<XY> reusable;std::map<Key,Port> fixed;std::vector<Port> border;bool locked=false;
                        const auto addFixed=[&](Port e){fixed[{e.x,e.y,e.dir,e.side,e.datum,e.domain}]=e;};
                        for(const auto& end:{one,two})if(!removedIds.count(end.owner))addFixed(end.port);
                        for(int id:removedIds) {
                            const auto& p=current.pieces[id];const auto& s=shapes.at(p.tile);removed.push_back(p);
                            for(const auto& f:s.frames){const auto c=scene.cells.find({p.x+f.x,p.y+f.y});if(c!=scene.cells.end()){reusable.insert(c->first);locked|=c->second.locked;}}
                            for(auto e:s.ports) {
                                e.x+=p.x;e.y+=p.y;e.datum+=p.datum;
                                const auto found=existingPorts.find({e.x+dx[e.dir],e.y+dy[e.dir],e.dir^2,e.side,e.datum,e.domain});
                                if(found!=existingPorts.end())for(int next:found->second)if(!removedIds.count(next)) {e.x+=dx[e.dir];e.y+=dy[e.dir];e.dir^=2;addFixed(e);break;}
                                if(found==existingPorts.end() && scene.cells.count({e.x,e.y}) && !scene.cells.count({e.x+dx[e.dir],e.y+dy[e.dir]})){e.x+=dx[e.dir];e.y+=dy[e.dir];e.dir^=2;border.push_back(e);}
                            }
                        }
                        if((fixed.size()==1 || fixed.size()==3) && !border.empty())addFixed(border.front());
                        if(locked || (fixed.size()!=2 && fixed.size()!=4))continue;
                        std::vector<Port> ends;for(const auto& entry:fixed)ends.push_back(entry.second);
                        std::vector<int> palette;std::set<std::vector<int>> geometries;
                        for(const auto& entry:shapes) {
                            const auto& s=entry.second;if(s.kind!=kind || s.ports.size()!=2 || s.frames.empty() || (kind==Kind::Shore && s.slot>=41))continue;
                            std::vector<int> key;for(const auto& p:s.ports){key.push_back(p.x);key.push_back(p.y);key.push_back(p.dir);key.push_back(p.side);}
                            for(const auto& f:s.frames){key.push_back(f.x);key.push_back(f.y);key.push_back(f.z);if(kind==Kind::Shore)key.push_back(f.terrain);}
                            if(geometries.insert(key).second)palette.push_back(entry.first);
                        }
                        int left=ends.front().x,right=left,top=ends.front().y,bottom=top;
                        for(const auto& e:ends){left=(std::min)(left,e.x);right=(std::max)(right,e.x);top=(std::min)(top,e.y);bottom=(std::max)(bottom,e.y);}
                        for(const auto& xy:reusable){left=(std::min)(left,xy.first);right=(std::max)(right,xy.first);top=(std::min)(top,xy.second);bottom=(std::max)(bottom,xy.second);}
                        left-=2;right+=2;top-=2;bottom+=2;int total=1000;std::set<XY> occupied;std::vector<Placement> combined;
                        const auto trace=[&](Port start,Port goal,const std::function<bool(const std::vector<Placement>&)>& complete) {
                            using PKey=std::tuple<int,int,int,int>;const auto key=[](const Port& p){return PKey{p.x,p.y,p.dir,p.side};};
                            const auto fits=[&](int tile,int ax,int ay) {
                                bool inside=false;for(const auto& f:shapes.at(tile).frames) {
                                    const XY xy{ax+f.x,ay+f.y};const auto c=scene.cells.find(xy);if(c==scene.cells.end())continue;inside=true;
                                    if(xy.first<left || xy.first>right || xy.second<top || xy.second>bottom || occupied.count(xy) || c->second.locked || c->second.ramp
                                        || (!reusable.count(xy) && ((CellKind(scene,c->second)!=Kind::Ground && !(kind==Kind::Shore && OrdinaryWater(scene,c->second))) || std::abs(c->second.level-one.port.datum-f.z)>4)))return false;
                                }return inside;
                            };
                            const auto advance=[&](const Shape& s,int incoming,int ax,int ay){auto p=s.ports[incoming^1];p.x+=ax+dx[p.dir];p.y+=ay+dy[p.dir];p.dir^=2;return p;};
                            std::map<PKey,int> distance;std::vector<Port> queue{goal};distance[key(goal)]=0;
                            for(size_t q=0;q<queue.size();++q) {
                                if(--coupledWork<=0)return false;const auto at=queue[q];const int cost=distance.at(key(at));if(cost>=10)continue;
                                for(int tile:palette)for(int in=0;in<2;++in){const auto& s=shapes.at(tile);const auto& out=s.ports[in^1];if(out.dir!=(at.dir^2) || out.side!=at.side)continue;
                                    const int ax=at.x+dx[at.dir]-out.x,ay=at.y+dy[at.dir]-out.y;if(!fits(tile,ax,ay))continue;auto before=s.ports[in];before.x+=ax;before.y+=ay;if(distance.emplace(key(before),cost+1).second)queue.push_back(before);}
                            }
                            const auto first=distance.find(key(start));if(first==distance.end())return false;
                            std::vector<Placement> path;std::set<PKey> visited;int local=180;bool joined=false;
                            const auto walk=[&](const auto& self,Port at,int depth,int limit)->void {
                                if(joined || --coupledWork<0 || --local<0 || --total<0 || result.candidates>=candidateBudget)return;
                                if(key(at)==key(goal)){joined=complete(path);return;}
                                const auto d=distance.find(key(at));if(d==distance.end() || depth+d->second>limit || !visited.insert(key(at)).second)return;
                                struct Choice {int cost,tile,in,x,y;};std::vector<Choice> choices;
                                for(int tile:palette)for(int in=0;in<2;++in){const auto& s=shapes.at(tile);const auto& e=s.ports[in];if(e.dir!=at.dir || e.side!=at.side)continue;
                                    const int ax=at.x-e.x,ay=at.y-e.y;if(!fits(tile,ax,ay))continue;const auto next=advance(s,in,ax,ay);const auto cost=distance.find(key(next));if(cost!=distance.end() && depth+1+cost->second<=limit)choices.push_back({cost->second,tile,in,ax,ay});}
                                std::stable_sort(choices.begin(),choices.end(),[](const Choice& x,const Choice& y){return x.cost<y.cost;});
                                for(const auto& choice:choices){const auto& s=shapes.at(choice.tile);path.push_back({choice.x,choice.y,choice.tile,one.port.datum,true});std::vector<XY> used;
                                    for(const auto& f:s.frames){const XY xy{choice.x+f.x,choice.y+f.y};if(scene.cells.count(xy)){occupied.insert(xy);used.push_back(xy);}}
                                    self(self,advance(s,choice.in,choice.x,choice.y),depth+1,limit);if(joined)return;path.pop_back();for(const auto& xy:used)occupied.erase(xy);if(total<0 || local<0)break;}
                                visited.erase(key(at));
                            };
                            for(int limit=first->second;limit<=10 && local>0 && total>0 && !joined;++limit)walk(walk,start,0,limit);
                            return joined;
                        };
                        const auto incoming=[](Port p){p.x+=dx[p.dir];p.y+=dy[p.dir];p.dir^=2;return p;};
                        const auto commit=[&](const std::vector<Placement>& tail) {
                            auto added=combined;added.insert(added.end(),tail.begin(),tail.end());++result.candidates;
                            if(!StageReplacementImpl(scene,removed,added,staged,true))return false;
                            if(kind==Kind::Cliff) {
                                struct Segment {double ax,ay,vx,vy,sign;int low;};std::vector<Segment> segments;
                                const auto segment=[&](const Placement& p) {
                                    const auto& s=shapes.at(p.tile);if(s.kind!=Kind::Cliff || s.ports.size()!=2)return;
                                    const auto& a=s.ports[0];const auto& b=s.ports[1];
                                    const double ax=p.x+a.x+0.5*dx[a.dir],ay=p.y+a.y+0.5*dy[a.dir],vx=p.x+b.x+0.5*dx[b.dir]-ax,vy=p.y+b.y+0.5*dy[b.dir]-ay;
                                    const int hx=a.dir%2?0:(a.side==1?-1:1),hy=a.dir%2?(a.side==1?-1:1):0;
                                    if(vx*vx+vy*vy>0)segments.push_back({ax,ay,vx,vy,vx*hy-vy*hx,p.datum});
                                };
                                for(const auto& p:added)segment(p);
                                for(size_t id=0;id<current.pieces.size();++id)if(!removedIds.count(static_cast<int>(id))) {
                                    const auto& p=current.pieces[id];if(p.complete && p.x>=left-3 && p.x<=right+3 && p.y>=top-3 && p.y<=bottom+3)segment(p);
                                }
                                std::set<XY> ground=reusable;
                                for(const auto& p:added)for(const auto& f:shapes.at(p.tile).frames)for(int yy=-2;yy<=2;++yy)for(int xx=-2;xx<=2;++xx)ground.emplace(p.x+f.x+xx,p.y+f.y+yy);
                                for(const auto& xy:ground) {
                                    const auto found=staged.cells.find(xy);if(found==staged.cells.end())continue;auto& c=found->second;
                                    if(c.locked || c.ramp || CellKind(staged,c)!=Kind::Ground)continue;
                                    double best=4.01;int level=c.level;bool ambiguous=false;
                                    for(const auto& s:segments) {
                                        if(c.level!=s.low && c.level!=s.low+4)continue;const double len=s.vx*s.vx+s.vy*s.vy;
                                        const double t=(std::max)(0.0,(std::min)(1.0,((xy.first-s.ax)*s.vx+(xy.second-s.ay)*s.vy)/len));
                                        const double qx=xy.first-s.ax-t*s.vx,qy=xy.second-s.ay-t*s.vy,distance=qx*qx+qy*qy,cross=s.vx*(xy.second-s.ay)-s.vy*(xy.first-s.ax);
                                        if(std::abs(cross)<1e-6 || distance>best+1e-6)continue;const int expected=s.low+(cross*s.sign>0?4:0);
                                        if(distance<best-1e-6){best=distance;level=expected;ambiguous=false;}else if(level!=expected)ambiguous=true;
                                    }
                                    if(best<=4 && !ambiguous)c.level=level;
                                }
                            }
                            return accept(staged);
                        };
                        for(size_t partner=1;partner<ends.size();++partner) {
                            std::vector<Port> rest;for(size_t k=1;k<ends.size();++k)if(k!=partner)rest.push_back(ends[k]);
                            if(trace(incoming(ends[0]),ends[partner],[&](const std::vector<Placement>& path){combined=path;if(rest.empty())return commit({});return trace(incoming(rest[0]),rest[1],commit);}))return true;
                            if(total<=0 || result.candidates>=candidateBudget)break;
                        }
                    }
                }
                return false;
            };            const auto splitImage=[&](const Placement& old,int excluded) {
                const auto& oldShape=shapes.at(old.tile);std::set<XY> reusable,occupied;std::vector<Placement> removed{old};std::set<int> excludedIds{excluded};
                // Two independent clipped border images can compete for the
                // same narrow continuation. Move them in one transaction.
                if(oldShape.kind==Kind::Shore)for(size_t id=0;id<current.pieces.size();++id) {
                    const auto& p=current.pieces[id];const auto& s=shapes.at(p.tile);
                    if(static_cast<int>(id)==excluded || !p.complete || s.kind!=oldShape.kind || s.slot>=41 || std::abs(p.x-old.x)>4 || std::abs(p.y-old.y)>4)continue;
                    bool border=false,locked=false;
                    for(const auto& e:s.ports)border|=!scene.cells.count({p.x+e.x+dx[e.dir],p.y+e.y+dy[e.dir]});
                    for(const auto& f:s.frames){const auto c=scene.cells.find({p.x+f.x,p.y+f.y});if(c!=scene.cells.end())locked|=c->second.locked;}
                    if(border && !locked){removed.push_back(p);excludedIds.insert(static_cast<int>(id));}
                }
                for(const auto& p:removed)for(const auto& f:shapes.at(p.tile).frames)if(scene.cells.count({p.x+f.x,p.y+f.y}))reusable.emplace(p.x+f.x,p.y+f.y);
                std::vector<int> palette;std::set<std::vector<int>> geometries;
                for(const auto& entry:shapes) {
                    const auto& s=entry.second;if(s.kind!=oldShape.kind || s.ports.size()!=2 || s.frames.empty() || (s.kind==Kind::Shore && s.slot>=41))continue;
                    std::vector<int> key;for(const auto& p:s.ports){key.push_back(p.x);key.push_back(p.y);key.push_back(p.dir);key.push_back(p.side);}
                    for(const auto& f:s.frames){key.push_back(f.x);key.push_back(f.y);key.push_back(f.z);if(s.kind==Kind::Shore)key.push_back(f.terrain);}
                    if(geometries.insert(key).second)palette.push_back(entry.first);
                }
                std::vector<Placement> path;const int depthLimit=oldShape.kind==Kind::Shore?5:3,margin=oldShape.kind==Kind::Shore?4:2;int nodes=oldShape.kind==Kind::Shore?1600:500;bool joined=false;
                const auto walk=[&](const auto& self,Port input)->void {
                    if(joined || --nodes<0 || result.candidates>=candidateBudget || path.size()>=static_cast<size_t>(depthLimit))return;
                    for(int tile:palette)for(size_t incoming=0;incoming<2;++incoming) {
                        const auto& s=shapes.at(tile);const auto& e=s.ports[incoming];
                        if(e.dir!=input.dir || e.side!=input.side || e.domain!=input.domain)continue;
                        Placement candidate{input.x-e.x,input.y-e.y,tile,input.datum-e.datum,true};
                        bool fits=true,inside=false;std::vector<XY> cells;
                        for(const auto& f:s.frames) {
                            const XY xy{candidate.x+f.x,candidate.y+f.y};const auto c=scene.cells.find(xy);if(c==scene.cells.end())continue;
                            inside=true;
                            if(c->second.locked || occupied.count(xy) || std::abs(xy.first-old.x)>oldShape.width+margin || std::abs(xy.second-old.y)>oldShape.height+margin
                                || (!reusable.count(xy) && ((CellKind(scene,c->second)!=Kind::Ground && !(s.kind==Kind::Shore && OrdinaryWater(scene,c->second))) || c->second.ramp || std::abs(c->second.level-candidate.datum-f.z)>4))){fits=false;break;}
                            cells.push_back(xy);
                        }
                        if(!fits || !inside)continue;
                        path.push_back(candidate);for(const auto& xy:cells)occupied.insert(xy);
                        const auto& out=s.ports[incoming^1];Port next=out;next.x+=candidate.x+dx[out.dir];next.y+=candidate.y+dy[out.dir];next.dir^=2;next.datum+=candidate.datum;
                        const auto match=existingPorts.find({next.x,next.y,next.dir,next.side,next.datum,next.domain});bool closes=!scene.cells.count({next.x,next.y});
                        if(match!=existingPorts.end())for(int id:match->second)closes|=!excludedIds.count(id);
                        if(closes) {
                            ++result.candidates;
                            if(StageReplacementImpl(scene,removed,path,staged,true) && accept(staged)){joined=true;return;}
                        } else self(self,next);
                        if(joined)return;path.pop_back();for(const auto& xy:cells)occupied.erase(xy);
                        if(nodes<0 || result.candidates>=candidateBudget)return;
                    }
                };
                for(const auto& end:oldShape.ports) {
                    Port input=end;input.x+=old.x;input.y+=old.y;input.datum+=old.datum;walk(walk,input);if(joined)break;
                }
                return joined;
            };            const int simpleLimit=(std::min)(candidateBudget,result.candidates+(candidateBudget-result.candidates)/2+1);
            std::vector<std::pair<Placement,int>> splitCandidates;
            std::set<int> tried;
            for(const auto& i:current.issues) {
                if(result.candidates>=simpleLimit)break;
                if((i.code!="cliff_port" && i.code!="shore_port") || i.piece<0 || (scope==RepairScope::Cliffs && i.code!="cliff_port") || (scope==RepairScope::Shores && i.code!="shore_port"))continue;
                // An image can have no open ports of its own yet occupy the
                // neighbour's required terminal, especially at the map edge.
                std::vector<int> related{i.piece};const auto& broken=current.pieces[i.piece];
                for(const auto& e:shapes.at(broken.tile).ports) {
                    const auto found=owner.find({broken.x+e.x+dx[e.dir],broken.y+e.y+dy[e.dir]});
                    if(found!=owner.end() && found->second!=i.piece)related.push_back(found->second);
                }
                for(int source:related) {
                if(!tried.insert(source).second)continue;
                const auto old=current.pieces[source];const auto oldKind=shapes.at(old.tile).kind;
                if(!old.complete || (oldKind!=Kind::Cliff && oldKind!=Kind::Shore) || (scope==RepairScope::Cliffs && oldKind!=Kind::Cliff) || (scope==RepairScope::Shores && oldKind!=Kind::Shore))continue;
                const int previousOpen=openCount(old,source);
                bool waterfallJoin=false;
                if(oldKind==Kind::Cliff)for(const auto& p:current.pieces) {
                    const auto& s=shapes.at(p.tile);
                    if(s.kind==Kind::Waterfall && (s.slot==1 || s.slot==4) && p.datum==old.datum
                        && std::abs(p.x-i.x)+std::abs(p.y-i.y)<=12)waterfallJoin=true;
                }
                for(const auto& s:shapes) {
                    if(result.candidates>=simpleLimit)break;
                    if(s.second.kind!=oldKind || s.first==old.tile)continue;
                    // Landmark shores belong to the planner with its 45-cell
                    // spacing quota, not to a local defect substitution.
                    if(oldKind==Kind::Shore && s.second.slot>=41)continue;
                    std::set<XY> anchors{{old.x,old.y}};
                    // Align either old endpoint as well as the anchor. This
                    // can replace a narrow straight with a wide diagonal
                    // without moving its already-correct neighbour.
                    for(const auto& a:shapes.at(old.tile).ports)for(const auto& b:s.second.ports)
                        if(a.dir==b.dir && a.side==b.side && a.domain==b.domain && a.datum==b.datum)
                            anchors.emplace(old.x+a.x-b.x,old.y+a.y-b.y);
                    for(const auto& at:anchors) {
                        if(result.candidates>=simpleLimit)break;
                        const Placement candidate{at.first,at.second,s.first,old.datum,true};
                        const int nextOpen=openCount(candidate,source);
                        if(nextOpen>previousOpen || (nextOpen==previousOpen && source==i.piece))continue;
                        ++result.candidates;
                        if(StageReplacementImpl(scene,{old},{candidate},staged,true) && accept(staged,waterfallJoin)){changed=true;break;}
                    }
                    if(changed)break;
                }
                splitCandidates.emplace_back(old,source);
                if(changed)break;
                }
                if(changed)break;
            }
            if(!changed && result.candidates<candidateBudget)changed=coupledRewrite();
            if(!changed)for(const auto& candidate:splitCandidates){if(result.candidates>=candidateBudget)break;if(splitImage(candidate.first,candidate.second)){changed=true;break;}}
            if(!changed)break;
        }
        result.budgetExhausted=result.candidates>=candidateBudget || (result.accepted>=commitBudget && result.after.HardErrors()>0);
        return result;
    }
}

MapGenConnections::Snapshot RandomMapGenerator::CaptureTerrainConnections() const
{
    using namespace MapGenConnections;
    Snapshot scene;scene.beachTile=greenTileIndex_>=0?greenTileIndex_:0;scene.baseLevel=baseLevel_;if(!cellSlots_)return scene;
    const auto add=[&](int tile,Kind kind,int slot,int family=-1) {
        if(tile<0)return;
        Shape s;s.tile=tile;s.kind=kind;s.slot=slot;s.family=family;s.ports=PortsFor(kind,slot,family);
        const auto* a=TileCellAttrAt(tile,0);
        if(a && a->cellsInX>0 && a->cellsInY>0) {
            s.width=a->cellsInX;s.height=a->cellsInY;
            for(int sub=0;sub<s.width*s.height;++sub) {
                const auto* f=TileCellAttrAt(tile,sub);if(f && f->hasFrame)
                    s.frames.push_back({sub%s.width,sub/s.width,sub,f->heightOffset,f->rampType,f->terrainType});
            }
        }
        scene.shapes[tile]=std::move(s);
    };
    for(int slot=1;slot<=40;++slot)if(shoreTileIndex_>=0)add(shoreTileIndex_+slot-1,Kind::Cliff,slot);
    for(int slot=1;slot<=28;++slot)if(waterCliffsIndex_>=0)add(waterCliffsIndex_+slot-1,Kind::WaterCliff,slot);
    for(int slot=1;slot<=42;++slot)if(shorePieces_>=0)add(shorePieces_+slot-1,Kind::Shore,slot);
    for(int slot=1;slot<=2;++slot)if(waterBridgeIndex_>=0)add(waterBridgeIndex_+slot-1,Kind::WaterBridge,slot);
    for(int slot=1;slot<=10;++slot)if(slopeSetPiecesIndex_>=0)add(slopeSetPiecesIndex_+slot-1,Kind::Ramp,slot);
    for(int family=0;family<4;++family)if(waterFamily4Base_[family]>=0)
        for(int slot=1;slot<=4;++slot)add(waterFamily4Base_[family]+slot-1,Kind::Waterfall,slot,family);
    for(int slot=1;slot<=14;++slot)if(waterTileIndex_>=0)add(waterTileIndex_+slot-1,Kind::Water,slot);
    for(const auto& h:MapGenWoodBridges::Heads)if(woodBridgeSetIndex_>=0)add(woodBridgeSetIndex_+h.slot-1,Kind::WoodBridge,h.slot);
    for(const auto& art:MapGenRoads::Catalogue(dirtRoadCurveIndex_,dirtRoadStraightIndex_,dirtRoadSlopesIndex_,dirtRoadJunctionIndex_)) {
        Shape s;s.tile=art.tile;
        const auto* a=TileCellAttrAt(art.tile,0);if(!a)continue;
        s.width=a->cellsInX;s.height=a->cellsInY;
        for(int sub=0;sub<s.width*s.height;++sub) {
            const auto* f=TileCellAttrAt(art.tile,sub);
            if(f && f->hasFrame)s.frames.push_back({sub%s.width,sub/s.width,sub,f->heightOffset,f->rampType,f->terrainType});
        }
        for(const auto& p:art.ports)s.ports.push_back({p.x,p.y,p.dir,1,p.z});
        if(!s.frames.empty())scene.roadShapes[art.tile]=std::move(s);
    }
    uint64_t surfaceHash=14695981039346656037ULL;
    for(const auto& shape:scene.shapes){surfaceHash^=shape.first;surfaceHash*=1099511628211ULL;}
    for(const auto& tile:tileCellAttrs_) {
        surfaceHash^=tile.size();surfaceHash*=1099511628211ULL;
        for(const auto& f:tile){surfaceHash^=f.hasFrame+(f.rampType<<8)+(f.terrainType<<16);surfaceHash*=1099511628211ULL;}
    }
    if(!hillSurfaceMetadata_ || !surfaceTerrainMetadata_ || hillSurfaceMetadataHash_!=surfaceHash) {
        auto ramps=std::make_shared<SurfaceRamps>();
        auto terrains=std::make_shared<SurfaceTerrains>();
        for(size_t tile=0;tile<tileCellAttrs_.size();++tile) {
            if(scene.shapes.count(static_cast<int>(tile)))continue;
            const auto& frames=tileCellAttrs_[tile];
            for(size_t sub=0;sub<frames.size();++sub)if(frames[sub].hasFrame) {
                const auto key=std::make_pair(static_cast<int>(tile),static_cast<int>(sub));
                (*terrains)[key]=frames[sub].terrainType;
                if(frames[sub].terrainType!=15 && frames[sub].rampType<19)(*ramps)[key]=frames[sub].rampType;
            }
        }
        (*ramps)[{65535,0}]=(*ramps)[{-1,0}]=0;
        hillSurfaceMetadata_=std::move(ramps);surfaceTerrainMetadata_=std::move(terrains);hillSurfaceMetadataHash_=surfaceHash;
    }
    scene.surfaceRamps=hillSurfaceMetadata_;scene.surfaceTerrains=surfaceTerrainMetadata_;
    std::set<XY> objects;for(const auto& o:terrainObjects_)objects.emplace(o.coords.X,o.coords.Y);
    std::set<XY> foundations;
    CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto* c=it.Next()) {
        const XY at{static_cast<int16_t>(c->MapCoords&0xffff),static_cast<int16_t>(static_cast<uint32_t>(c->MapCoords)>>16)};
        const size_t mark=static_cast<size_t>(at.first+size_.workSide*at.second);
        scene.cells[at]={c->IsoTileTypeIndex,c->Height,c->Level,c->SlopeIndex,
            c->OverlayTypeIndex>=0 || IsHighWoodBridgeClearance(at.first,at.second) || IsWoodBridgeLanding(at.first,at.second) || (c->AltFlags&AltCellFlags_ContainsBuilding)!=0 || objects.count(at)!=0 || IsDirtRoadTile(c),IsGreenGroundTile(c),
            mark<decorativeTerrain_.size() && (decorativeTerrain_[mark]&8)!=0,c->OverlayTypeIndex,c->OverlayData};
        if(c->AltFlags&AltCellFlags_ContainsBuilding)foundations.insert(at);
    }
    while(!foundations.empty()) {
        std::vector<XY> group{*foundations.begin()};foundations.erase(foundations.begin());
        for(size_t q=0;q<group.size();++q)for(int d=0;d<4;++d) {
            constexpr int ox[4]={0,1,0,-1},oy[4]={-1,0,1,0};
            const XY at{group[q].first+ox[d],group[q].second+oy[d]};if(foundations.erase(at))group.push_back(at);
        }
        scene.foundations.push_back(std::move(group));
    }
    return scene;
}

MapGenConnections::Audit RandomMapGenerator::AuditTerrainConnections(const char* phase) const
{
    const auto scene = CaptureTerrainConnections();
    auto audit = MapGenConnections::Check(scene);
    if (plateauWaterContactsAssembled_ && !PlateauWaterContactsIntact(scene, phase)) {
        const auto& at = plateauWaterContacts_.front().shore;
        audit.issues.push_back({"plateau_water_contact", at.first, at.second});
    }
    if (!RiverFallChainIntact(scene, phase)) {
        const auto& head = riverFallWitness_.upper;
        audit.issues.push_back({"river_fall_chain", head.x, head.y});
    }
    return audit;
}

MapGenConnections::RepairResult RandomMapGenerator::RepairTerrainConnections(int candidateBudget,int commitBudget,MapGenConnections::RepairScope scope)
{
    const auto started=GetTickCount64();
    auto scene=CaptureTerrainConnections();auto result=MapGenConnections::Repair(scene,candidateBudget,commitBudget,scope);
    if (result.accepted && !WaterLandformsIntact(scene)) {
        DiagLog("CONNECTION-REPAIR rollback reason=water-landform");
        result.rejected += result.accepted;
        result.accepted = 0;
        result.after = result.before;
    }
    if(result.accepted)for(const auto& entry:scene.cells) {
        auto* c=GetCellAt(entry.first.first,entry.first.second);const auto& v=entry.second;
        if(c && (c->IsoTileTypeIndex!=v.tile || c->Height!=v.sub || c->Level!=v.level || c->SlopeIndex!=v.ramp)) {
            if(IsWaterTile(c) || IsShoreTile(c)) {
                if(decorativeTerrain_.empty())decorativeTerrain_.resize(static_cast<size_t>(size_.workSide)*size_.workSide,0);
                decorativeTerrain_[entry.first.first+size_.workSide*entry.first.second]|=4;
            }
            c->IsoTileTypeIndex=v.tile;c->Height=static_cast<uint8_t>(v.sub);c->Level=v.level;c->SlopeIndex=static_cast<uint8_t>(v.ramp);
        }
    }
    char profile[4]={};if(GetEnvironmentVariableA("RMG_PROFILE_CONNECTIONS",profile,sizeof(profile)))
        std::printf("GENERIC-PROFILE ms=%llu before=%d after=%d accepted=%d candidates=%d\n",GetTickCount64()-started,result.before.HardErrors(),result.after.HardErrors(),result.accepted,result.candidates);
    DiagLog("CONNECTION-REPAIR before=%d after=%d accepted=%d candidates=%d exhausted=%d",
        result.before.HardErrors(),result.after.HardErrors(),result.accepted,result.candidates,result.budgetExhausted?1:0);
    return result;
}
