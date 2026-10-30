#include "pch.h"
#include "MapGen.h"
#include "MapGenControls.h"
#include "MapGenWoodBridges.h"
#include "MapGenShorePath.h"
#include <algorithm>
#include <cmath>
#include <deque>
#include <fstream>
#include <map>
#include <set>
#include <tuple>

namespace
{
    using namespace MapGenConnections;
    constexpr int DX[]={0,1,0,-1},DY[]={-1,0,1,0};
    using Key=std::tuple<int,int,int,int,int,Domain>;
    Key KeyOf(const Port& e) {return {e.x,e.y,e.dir,e.side,e.datum,e.domain};}
    Port At(const Placement& p,Port e) {e.x+=p.x;e.y+=p.y;e.datum+=p.datum;return e;}
    Port Across(Port e) {e.x+=DX[e.dir];e.y+=DY[e.dir];e.dir^=2;return e;}
    const Frame* FrameAt(const Shape& s,int sub) {for(const auto& f:s.frames)if(f.sub==sub)return &f;return nullptr;}
    bool OpenWater(const Shape& s) {return s.kind==Kind::Water && s.slot!=7 && s.slot!=8 && s.slot!=14;}
    void TrimIslandResidue(const Snapshot& temporaryShore,const Snapshot& beforeIsland,Snapshot& scene,int datum,int waterTile,unsigned seed)
    {
        const auto originalWater=[&](XY at) {
            const auto c=beforeIsland.cells.find(at);if(c==beforeIsland.cells.end() || c->second.locked || c->second.overlay>=0
                || c->second.level!=datum || c->second.ramp)return false;
            const auto s=beforeIsland.shapes.find(c->second.tile);return s!=beforeIsland.shapes.end() && OpenWater(s->second);
        };
        const auto lowGround=[&](const Cell& c) {
            return c.level==datum && !c.ramp && !scene.shapes.count(c.tile) && !scene.roadShapes.count(c.tile);
        };
        std::set<XY> roots;
        for(const auto& entry:temporaryShore.cells) {
            const auto shape=temporaryShore.shapes.find(entry.second.tile);
            if(shape==temporaryShore.shapes.end() || shape->second.kind!=Kind::Shore)continue;
            const auto* frame=FrameAt(shape->second,entry.second.sub);if(!frame || frame->terrain!=14)continue;
            const auto current=scene.cells.find(entry.first);
            if(current==scene.cells.end() || !lowGround(current->second) || !originalWater(entry.first))continue;
            for(int d=0;d<4;++d) {
                const auto n=scene.cells.find({entry.first.first+DX[d],entry.first.second+DY[d]});if(n==scene.cells.end())continue;
                const auto s=scene.shapes.find(n->second.tile);
                if(n->second.level==datum && s!=scene.shapes.end() && OpenWater(s->second)){roots.insert(entry.first);break;}
            }
        }
        std::set<XY> seen;
        for(const auto root:roots) {
            if(!seen.insert(root).second)continue;
            std::vector<XY> group{root};bool protectedSurface=false;
            for(size_t q=0;q<group.size();++q) {
                const auto at=group[q];const auto& c=scene.cells.at(at);
                protectedSurface|=c.locked || c.overlay>=0 || c.tile!=scene.beachTile || !originalWater(at);
                for(int d=0;d<4;++d) {
                    const XY next{at.first+DX[d],at.second+DY[d]};const auto n=scene.cells.find(next);
                    if(n==scene.cells.end()){protectedSurface=true;continue;}
                    if(lowGround(n->second)) {if(seen.insert(next).second)group.push_back(next);continue;}
                    const auto s=scene.shapes.find(n->second.tile);
                    if(s!=scene.shapes.end() && s->second.kind==Kind::Shore) {
                        const auto* f=FrameAt(s->second,n->second.sub);
                        if(f && f->terrain==14 && n->second.level==datum)protectedSurface=true;
                    } else if(s!=scene.shapes.end() && s->second.kind==Kind::Ramp)protectedSurface=true;
                    else if(n->second.ramp || scene.roadShapes.count(n->second.tile))protectedSurface=true;
                }
            }
            if(protectedSurface || group.size()>3)continue;
            for(const auto xy:group) {
                auto& c=scene.cells.at(xy);c.tile=waterTile+8+RandomMapGenerator::CoordHash(xy.first,xy.second,seed)%5;
                c.sub=c.ramp=0;c.sand=false;
            }
        }
    }
    bool IslandRampAccess(const Snapshot& scene,const std::set<XY>& floor,int datum,int cx,int cy,int minimumLand)
    {
        static const int z[19][4]={
            {0,0,0,0},{0,1,1,0},{0,0,1,1},{1,0,0,1},{1,1,0,0},
            {0,0,1,0},{0,0,0,1},{1,0,0,0},{0,1,0,0},{0,1,1,1},
            {1,0,1,1},{1,1,0,1},{1,1,1,0},{0,1,2,1},{1,0,1,2},
            {2,1,0,1},{1,2,1,0},{0,1,0,1},{1,0,1,0}};
        const int dx[]={1,0,-1,0},dy[]={0,1,0,-1};
        const int aedge[4][2]={{1,2},{3,2},{0,3},{0,1}},bedge[4][2]={{0,3},{0,1},{1,2},{3,2}};
        const auto pass=[&](XY at,const Cell& c) {
            if(c.ramp<0 || c.ramp>=19 || IsCliffBackCovered(scene,at))return false;
            const auto shape=scene.shapes.find(c.tile);
            if(shape==scene.shapes.end())return true;
            if(shape->second.kind!=Kind::Ramp && shape->second.kind!=Kind::Shore)return false;
            const auto* frame=FrameAt(shape->second,c.sub);
            return frame && (shape->second.kind==Kind::Shore?frame->terrain==14:frame->terrain!=15);
        };
        std::set<XY> seen;std::vector<XY> queue;
        for(const auto& entry:scene.cells) {
            if(std::abs(entry.first.first-cx)>25 || std::abs(entry.first.second-cy)>25 || entry.second.level!=datum || !pass(entry.first,entry.second))continue;
            const auto s=scene.shapes.find(entry.second.tile);
            if(s!=scene.shapes.end() && s->second.kind==Kind::Shore) {seen.insert(entry.first);queue.push_back(entry.first);}
        }
        bool ramp=false;
        for(size_t i=0;i<queue.size();++i) {
            const auto at=queue[i];const auto& a=scene.cells.at(at);
            const auto shape=scene.shapes.find(a.tile);ramp|=shape!=scene.shapes.end() && shape->second.kind==Kind::Ramp;
            for(int d=0;d<4;++d) {
                const XY next{at.first+dx[d],at.second+dy[d]};
                if(std::abs(next.first-cx)>30 || std::abs(next.second-cy)>30 || seen.count(next))continue;
                const auto b=scene.cells.find(next);if(b==scene.cells.end() || !pass(next,b->second))continue;
                bool joined=true;for(int k=0;k<2;++k)joined&=a.level+z[a.ramp][aedge[d][k]]==b->second.level+z[b->second.ramp][bedge[d][k]];
                if(joined){seen.insert(next);queue.push_back(next);}
            }
        }
        int reachable=0;for(const auto xy:floor)reachable+=seen.count(xy)!=0;
        return ramp && reachable>=minimumLand;
    }
    // 1 = ordinary dry land, 2 = open water, 3 = existing shore footprint.
    int Surface(const Snapshot& s,XY xy,int datum)
    {
        const auto c=s.cells.find(xy);if(c==s.cells.end() || c->second.locked || c->second.ramp || c->second.level!=datum)return 0;
        const auto a=s.shapes.find(c->second.tile);
        if(a==s.shapes.end())return 1;
        if(OpenWater(a->second))return 2;
        return a->second.kind==Kind::Shore?3:0;
    }
    struct ShoreRules {std::set<XY> wet,dry,bridgeDry;};
    ShoreRules ShoreClearance(const Snapshot& scene,const Audit& audit,int datum)
    {
        ShoreRules rules;
        for(const auto& p:audit.pieces) {
            const auto& s=scene.shapes.at(p.tile);if(!p.complete)continue;
            if(s.kind==Kind::WaterCliff && s.slot<=22 && p.datum==datum)for(const auto& f:s.frames)if(f.z==0)
                for(int d=0;d<4;++d)rules.wet.emplace(p.x+f.x+DX[d],p.y+f.y+DY[d]);
            if(s.kind!=Kind::Cliff)continue;
            int frontLowSides=0;
            for(const auto& port:s.ports)if(port.domain==Domain::Cliff && port.side==1)frontLowSides|=1<<(port.dir%2?2:1);
            for(const auto& f:s.frames)for(int d=0;d<4;++d)
                if(p.datum+f.z==datum || (p.datum==datum && (frontLowSides&(1<<d))))
                    rules.dry.emplace(p.x+f.x+DX[d],p.y+f.y+DY[d]);
        }
        for(const auto& e:scene.cells) {
            const auto& c=e.second;
            if(c.level!=datum || c.overlayData!=1 || (c.overlay!=92 && c.overlay!=94 && c.overlay!=96 && c.overlay!=98))continue;
            const auto landing=MapGenRoads::LowBridgeLanding(e.first.first,e.first.second,c.level,c.overlay);
            for(int lane=-1;lane<=1;++lane)rules.bridgeDry.emplace(landing.x+(MapGenRoads::DY[landing.dir]?lane:0),landing.y+(MapGenRoads::DX[landing.dir]?lane:0));
        }
        return rules;
    }
    bool ShoreSurfaceFits(const ShoreRules& rules,XY at,int terrain)
    {
        // A rough TMP subframe is real dry ground. It cannot replace the
        // wet toe of a water face, or the green apron of an ordinary cliff.
        if(terrain!=14 && rules.bridgeDry.count(at))return false;
        return terrain!=14 || (!rules.wet.count(at) && !rules.dry.count(at));
    }
    bool JoinCoast(const Snapshot& original,Snapshot& scene,int datum,unsigned seed,const std::set<XY>& shoreFringe,Audit* failedAudit=nullptr,int materialPass=0,bool keepWater=false);
    bool RepairShoreContacts(Snapshot& scene,unsigned seed);
    bool RestoreWetCliffFaces(Snapshot& scene);
    bool SameCliffFootprint(const Shape& a,const Shape& b)
    {
        if(a.width!=b.width || a.height!=b.height || a.frames.size()!=b.frames.size() || a.ports.size()!=b.ports.size())return false;
        for(size_t n=0;n<a.frames.size();++n) {
            const auto& f=a.frames[n];const auto& g=b.frames[n];
            if(std::tie(f.x,f.y,f.sub,f.z,f.ramp)!=std::tie(g.x,g.y,g.sub,g.z,g.ramp))return false;
        }
        for(size_t n=0;n<a.ports.size();++n)if(KeyOf(a.ports[n])!=KeyOf(b.ports[n]))return false;
        return true;
    }
    bool Inside(const std::vector<std::pair<double,double>>& polygon,int x,int y)
    {
        bool hit=false;
        for(size_t i=0,j=polygon.size()-1;i<polygon.size();j=i++) {
            const auto& a=polygon[i];const auto& b=polygon[j];
            if((a.second>y)!=(b.second>y) && x<(b.first-a.first)*(y-a.second)/(b.second-a.second)+a.first)hit=!hit;
        }
        return hit;
    }
    struct Art {Shape shape;std::vector<Placement> parts;bool ramp=false;};
    int RampSide(const Art& art)
    {
        if(!art.ramp || art.shape.ports.size()!=2)return 0;
        const int side=art.shape.ports.front().side;
        if(side!=1 && side!=2)return 0;
        for(const auto& port:art.shape.ports)if(port.domain!=Domain::Cliff || port.side!=side)return 0;
        return side;
    }
    int VisualVariant(const Snapshot& scene,int tile,int x,int y,unsigned seed)
    {
        const auto& source=scene.shapes.at(tile);
        if(source.kind!=Kind::Cliff && source.kind!=Kind::WaterCliff && source.kind!=Kind::Shore)return tile;
        std::vector<int> choices;
        for(const auto& entry:scene.shapes) {
            const auto& s=entry.second;
            if(s.kind!=source.kind || s.width!=source.width || s.height!=source.height
                || s.frames.size()!=source.frames.size() || s.ports.size()!=source.ports.size())continue;
            bool same=true;
            for(size_t n=0;n<s.frames.size();++n) {
                const auto& a=s.frames[n];const auto& b=source.frames[n];
                same&=std::tie(a.x,a.y,a.sub,a.z,a.ramp,a.terrain)==std::tie(b.x,b.y,b.sub,b.z,b.ramp,b.terrain);
            }
            for(size_t n=0;n<s.ports.size();++n)same&=KeyOf(s.ports[n])==KeyOf(source.ports[n]);
            if(same)choices.push_back(entry.first);
        }
        const unsigned hash=static_cast<unsigned>(x)*73856093u ^ static_cast<unsigned>(y)*19349663u ^ seed;
        return choices.empty()?tile:choices[hash%choices.size()];
    }
    std::vector<Art> CoastalArt(const Snapshot& scene,int ramps)
    {
        std::vector<Art> result;
        const int waterCliffSlots[]={1,2,3,5,8,9,12,15,18,19,21,22,23,26,27,28,29,31,32,33,34,35,38,39,40};
        for(const auto& e:scene.shapes) {
            const auto& s=e.second;
            if((s.kind!=Kind::Cliff && s.kind!=Kind::WaterCliff) || s.frames.empty())continue;
            if(s.kind==Kind::Cliff && (s.ports.size()!=2
                || s.ports[0].domain!=Domain::Cliff || s.ports[1].domain!=Domain::Cliff))continue;
            if(s.kind==Kind::WaterCliff && s.slot<=22
                && std::find(std::begin(waterCliffSlots),std::end(waterCliffSlots),s.slot)==std::end(waterCliffSlots))continue;
            result.push_back({s,{{0,0,s.tile,0,true}},false});
        }
        // Minimal native ramp assemblies, including the split back halves.
        // They expose the same two cliff terminals as a short dry wall run.
        const std::vector<std::vector<Placement>> kits={
            {{0,0,ramps,0,true},{3,0,ramps+1,0,true}},
            {{0,0,ramps+3,0,true},{0,3,ramps+2,0,true}},
            {{0,0,ramps+4,0,true},{3,0,ramps+5,0,true},{4,2,ramps+6,0,true}},
            {{0,0,ramps+7,0,true},{0,3,ramps+8,0,true},{2,4,ramps+9,0,true}}
        };
        for(size_t k=0;k<kits.size();++k) {
            Art a;a.ramp=true;a.parts=kits[k];a.shape.kind=Kind::Ramp;a.shape.slot=101+static_cast<int>(k);bool valid=true;
            std::set<XY> used;
            for(const auto& p:a.parts) {
                const auto found=scene.shapes.find(p.tile);if(found==scene.shapes.end() || found->second.frames.empty()){valid=false;break;}
                for(auto f:found->second.frames) {f.x+=p.x;f.y+=p.y;if(!used.emplace(f.x,f.y).second)valid=false;a.shape.frames.push_back(f);}
                for(auto e:found->second.ports)a.shape.ports.push_back(At(p,e));
            }
            if(valid && a.shape.ports.size()==2)result.push_back(std::move(a));
        }
        return result;
    }

    bool AddCoastalRamp(const Snapshot& original,Snapshot& scene,const std::vector<Placement>& created,
                        const std::vector<Art>& arts,int datum)
    {
        using Anchor=std::tuple<int,int,int>;
        std::set<Anchor> fresh;for(const auto& p:created)fresh.emplace(p.x,p.y,p.tile);
        const auto audit=Check(scene);std::map<XY,int> owners;
        for(size_t id=0;id<audit.pieces.size();++id)for(const auto& f:scene.shapes.at(audit.pieces[id].tile).frames)
            owners[{audit.pieces[id].x+f.x,audit.pieces[id].y+f.y}]=static_cast<int>(id);
        std::set<std::tuple<int,int,int>> tried;int checks=0;
        for(const auto& wall:audit.pieces) {
            const auto& shape=scene.shapes.at(wall.tile);
            if(shape.kind!=Kind::Cliff || !wall.complete || !fresh.count({wall.x,wall.y,wall.tile}))continue;
            for(const auto& port:shape.ports)for(const auto& kit:arts)if(kit.ramp)for(const auto& input:kit.shape.ports) {
                if(input.dir!=port.dir || input.side!=port.side)continue;
                const int ax=wall.x+port.x-input.x,ay=wall.y+port.y-input.y;
                if(!tried.emplace(ax,ay,kit.shape.slot).second)continue;
                bool fits=true;std::set<XY> footprint;std::set<int> ids;
                for(const auto& f:kit.shape.frames) {
                    const XY xy{ax+f.x,ay+f.y};const int mask=Surface(original,xy,datum);const auto c=scene.cells.find(xy);
                    if((mask!=1 && mask!=3) || c==scene.cells.end() || c->second.locked || c->second.ramp){fits=false;break;}
                    footprint.insert(xy);const auto owner=owners.find(xy);
                    if(owner!=owners.end()) {
                        const auto& p=audit.pieces[owner->second];const auto& a=scene.shapes.at(p.tile);
                        if(!p.complete || a.kind!=Kind::Cliff || !fresh.count({p.x,p.y,p.tile})){fits=false;break;}
                        ids.insert(owner->second);
                    }
                }
                if(!fits || ids.empty())continue;
                std::vector<Placement> removed;
                for(int id:ids) {
                    const auto& p=audit.pieces[id];removed.push_back(p);
                    for(const auto& f:scene.shapes.at(p.tile).frames)if(!footprint.count({p.x+f.x,p.y+f.y}))fits=false;
                }
                if(!fits)continue;
                Snapshot cleared;if(!StageReplacement(scene,removed,{},cleared))continue;
                std::vector<Placement> added;
                for(auto p:kit.parts){p.x+=ax;p.y+=ay;p.datum=datum;added.push_back(p);}
                for(const auto& p:added)for(const auto& f:scene.shapes.at(p.tile).frames) {
                    auto& c=cleared.cells.at({p.x+f.x,p.y+f.y});c.tile=0;c.sub=c.ramp=0;c.level=datum+f.z;c.sand=false;
                }
                Snapshot trial;if(!StageReplacement(cleared,{},added,trial))continue;
                if(++checks>128)return false;
                if(Check(trial).HardErrors() || !PreservesLandAccess(original,trial))continue;
                scene=std::move(trial);return true;
            }
        }
        return false;
    }

    bool RepairCoastJoints(Snapshot& scene)
    {
        auto audit=Check(scene);
        if(audit.Count("shore_island_on_land") && FillUnsupportedShoreIslands(scene,&audit))audit=Check(scene);
        if(audit.Count("water_cliff_water_side") || audit.Count("cliff_shore_clearance") || audit.Count("land_cliff_water_side")) {
            if(!RepairShoreContacts(scene,0xC0457u))return false;
            audit=Check(scene);
        }
        std::vector<XY> focus;
        for(const auto& i:audit.issues)if(i.hard) {
            if(i.code!="shore_port" && i.code!="shore_land_side" && i.code!="shore_sand_in_water"
                && i.code!="water_cliff_water_side" && i.code!="cliff_shore_clearance"
                && i.code!="incomplete_image" && i.code!="effective_cell_overlap")return false;
            focus.emplace_back(i.x,i.y);
        }
        if(focus.empty())return true;
        Snapshot local=scene;local.cells.clear();local.foundations.clear();
        for(const auto& e:scene.cells)for(const auto xy:focus)
            if(std::abs(e.first.first-xy.first)<=10 && std::abs(e.first.second-xy.second)<=10){local.cells.insert(e);break;}
        const auto repair=Repair(local,768,24,RepairScope::Shores);if(repair.after.HardErrors())return false;
        auto trial=scene;for(const auto& e:local.cells)trial.cells.at(e.first)=e.second;
        if(Check(trial).HardErrors())return false;scene=std::move(trial);return true;
    }

    void RestoreRiverShores(const Snapshot& original,Snapshot& scene,const std::vector<uint8_t>& raw,int side,int datum,int waterTile)
    {
        std::map<std::tuple<int,int,int>,Placement> originals;
        const auto originalWet=[&](XY xy) {
            const auto c=original.cells.find(xy);if(c==original.cells.end())return false;
            const auto a=original.shapes.find(c->second.tile);if(a==original.shapes.end())return false;
            const auto* f=FrameAt(a->second,c->second.sub);
            return a->second.kind==Kind::Water || (a->second.kind==Kind::Shore && f && f->terrain!=14);
        };
        for(const auto& e:original.cells) {
            const auto a=original.shapes.find(e.second.tile);if(a==original.shapes.end() || a->second.kind!=Kind::Shore)continue;
            const auto* f=FrameAt(a->second,e.second.sub);if(!f)continue;
            const int x=e.first.first-f->x,y=e.first.second-f->y;
            originals.emplace(std::make_tuple(x,y,a->first),Placement{x,y,a->first,e.second.level-f->z,true});
        }
        std::vector<Placement> keep;std::set<XY> footprint;
        for(const auto& e:originals) {
            const auto& p=e.second;const auto& s=original.shapes.at(p.tile);bool same=p.datum==datum;
            for(const auto& f:s.frames) {
                const XY xy{p.x+f.x,p.y+f.y};const auto c=original.cells.find(xy);
                if(c==original.cells.end() || c->second.tile!=p.tile || c->second.sub!=f.sub){same=false;break;}
                for(int y=-2;y<=2 && same;++y)for(int x=-2;x<=2;++x) {
                    const XY at{xy.first+x,xy.second+y};if(!original.cells.count(at))continue;
                    if(originalWet(at)!=(raw[at.first+side*at.second]!=0)){same=false;break;}
                }
            }
            if(!same)continue;keep.push_back(p);for(const auto& f:s.frames)footprint.emplace(p.x+f.x,p.y+f.y);
        }
        if(keep.empty())return;
        std::vector<Placement> removed;
        for(const auto& p:Check(scene).pieces) {
            const auto& s=scene.shapes.at(p.tile);if(s.kind!=Kind::Shore)continue;
            bool hit=false;for(const auto& f:s.frames)hit|=footprint.count({p.x+f.x,p.y+f.y})!=0;
            if(hit)removed.push_back(p);
        }
        Snapshot cleared;if(!StageReplacement(scene,removed,{},cleared))return;
        for(const auto& p:removed)for(const auto& f:scene.shapes.at(p.tile).frames) {
            const XY xy{p.x+f.x,p.y+f.y};const auto c=cleared.cells.find(xy);if(c==cleared.cells.end())continue;
            c->second.tile=raw[xy.first+side*xy.second]?waterTile:0;c->second.sub=c->second.ramp=0;c->second.level=datum;c->second.sand=false;
        }
        Snapshot restored;if(StageReplacement(cleared,{},keep,restored))scene=std::move(restored);
    }

    // Reconnect only within the old coast. A wet shore frame can use open
    // water or an old shore frame, never an ordinary mainland ground cell.
    bool JoinCoast(const Snapshot& original,Snapshot& scene,int datum,unsigned seed,const std::set<XY>& shoreFringe,Audit* failedAudit,int materialPass,bool keepWater)
    {
        const auto finishMaterial=[&]() {
            if(!RestoreWetCliffFaces(scene))return false;
            auto proof=Check(scene);
            // A short native shore loop can close inside the dry ramp foot.
            // Repair only its proven complete footprint before the island's
            // unchanged top-floor and real-ramp access gates validate commit.
            if(proof.Count("shore_island_on_land") && FillUnsupportedShoreIslands(scene,&proof))proof=Check(scene);
            if(proof.Count("shore_land_side") && FillShoreLandSides(scene,&proof))proof=Check(scene);
            if(proof.Count("shore_sand_in_water") && ClearShoreWaterSides(scene,&proof))proof=Check(scene);
            // Material follows the complete visible face chain. If its newly
            // wet toes still touch temporary dry shore, retile that shore
            // with the updated native clearance rules in the same transaction.
            if(materialPass<2 && proof.Count("water_cliff_water_side"))
                return JoinCoast(original,scene,datum,seed,shoreFringe,failedAudit,materialPass+1,keepWater);
            return true;
        };
        const auto initial=Check(scene);std::vector<XY> joints;
        auto rules=ShoreClearance(scene,initial,datum);
        if(keepWater)for(const auto& entry:original.cells) {
            const auto shape=original.shapes.find(entry.second.tile);
            if(shape==original.shapes.end() || entry.second.level!=datum)continue;
            const auto* frame=FrameAt(shape->second,entry.second.sub);
            if(OpenWater(shape->second) || (shape->second.kind==Kind::Shore && frame && (frame->terrain==9 || frame->terrain==10)))
                rules.wet.insert(entry.first);
        }
        for(const auto& i:initial.issues)if(i.hard && (i.code=="shore_port" || i.code=="water_cliff_water_side"
            || i.code=="cliff_shore_clearance"))joints.emplace_back(i.x,i.y);
        // A transition can straddle an old shoreline image. Retile complete
        // neighbouring shores together so their old footprints do not block
        // the short connection to the new native transition terminal.
        std::set<XY> clearedShores;
        for(const auto& p:initial.pieces) {
            const auto& s=scene.shapes.at(p.tile);
            if(!p.complete || s.kind!=Kind::Shore || s.slot>=41 || p.datum!=datum)continue;
            bool touchesJoint=false,locked=false;
            for(const auto& f:s.frames) {
                const XY xy{p.x+f.x,p.y+f.y};const auto c=scene.cells.find(xy);
                if(c==scene.cells.end()){locked=true;break;}locked|=c->second.locked;
                for(const auto joint:joints)touchesJoint|=std::abs(xy.first-joint.first)+std::abs(xy.second-joint.second)<=3;
            }
            if(!touchesJoint || locked)continue;
            for(const auto& f:s.frames) {
                auto& c=scene.cells.at({p.x+f.x,p.y+f.y});
                c.tile=f.terrain==14?scene.beachTile:0;
                if(f.terrain!=14)for(const auto& a:scene.shapes)if(OpenWater(a.second) && a.second.width==1 && a.second.height==1){c.tile=a.first;break;}
                c.sub=c.ramp=0;c.sand=f.terrain==14;
                clearedShores.emplace(p.x+f.x,p.y+f.y);
            }
        }
        for(const auto at:clearedShores) {
            const bool wet=rules.wet.count(at)!=0,dry=rules.dry.count(at)!=0;
            auto& c=scene.cells.at(at);
            if(wet) {
                for(const auto& a:scene.shapes)if(OpenWater(a.second) && a.second.width==1 && a.second.height==1) {
                    c.tile=a.first;c.sub=c.ramp=0;c.sand=false;break;
                }
            }
            else if(dry){c.tile=scene.beachTile;c.sub=c.ramp=0;c.sand=true;}
        }
        for(const auto& i:Check(scene).issues)if(i.hard && i.code=="water_cliff_water_side" && shoreFringe.count({i.x,i.y})) {
            auto& c=scene.cells.at({i.x,i.y});
            if(c.sand)for(const auto& a:scene.shapes)if(OpenWater(a.second) && a.second.width==1 && a.second.height==1){c.tile=a.first;c.sub=0;c.sand=false;break;}
        }
        const auto check=Check(scene);std::map<Key,std::vector<std::pair<int,Port>>> ports;
        for(size_t id=0;id<check.pieces.size();++id) {
            const auto& p=check.pieces[id];if(!p.complete)continue;
            for(const auto& e:scene.shapes.at(p.tile).ports)if(e.domain==Domain::Shore) {
                const auto at=At(p,e);ports[KeyOf(at)].push_back({static_cast<int>(id),at});
            }
        }
        std::vector<Port> pending;std::set<Key> pendingKeys;
        for(const auto& i:check.issues)if(i.hard && i.code=="shore_port" && i.piece>=0) {
            const auto& p=check.pieces[i.piece];
            for(const auto& e:scene.shapes.at(p.tile).ports)if(e.domain==Domain::Shore) {
                const auto at=At(p,e);if(at.x==i.x && at.y==i.y && !ports.count(KeyOf(Across(at))) && pendingKeys.insert(KeyOf(at)).second)pending.push_back(at);
            }
        }
        if(pending.empty())return finishMaterial();
        // Shorelines can terminate independently behind back faces. These
        // are optional terminals: the cliff does not require a shore there.
        std::set<Key> backGoals;std::vector<Port> backTargets;
        for(const auto& p:check.pieces) {
            const auto& s=scene.shapes.at(p.tile);
            if(!p.complete || p.datum!=datum || (s.kind!=Kind::Cliff && s.kind!=Kind::WaterCliff))continue;
            const bool onlyBack=std::all_of(s.ports.begin(),s.ports.end(),[](const Port& e){return e.domain==Domain::Cliff && e.side==2;});
            for(const auto& f:s.frames)if(f.z==4) {
                const int x=p.x+f.x,y=p.y+f.y;bool nearShore=Surface(original,{x,y},datum)==3;
                for(int d=0;d<4;++d)nearShore|=Surface(original,{x+DX[d],y+DY[d]},datum)==3;
                if(!nearShore)continue;
                for(int dir=0;dir<4;++dir) {
                    const int out=dir^2;bool terminal=onlyBack;
                    for(const auto& e:s.ports)if(e.domain==Domain::Cliff && e.side==2)
                        terminal|=(e.dir%2==0 && out==1 && f.x==e.x) || (e.dir%2==1 && out==2 && f.y==e.y);
                    if(terminal)for(int side=1;side<=2;++side) {
                        Port goal{x,y,dir,side,datum,Domain::Shore};
                        if(backGoals.insert(KeyOf(goal)).second)backTargets.push_back(goal);
                    }
                }
            }
        }
        std::vector<const Shape*> shore;
        const int slots[]={1,4,5,6,7,9,12,13,14,15,17,20,21,22,23,25,28,29,30,31,33,35,37,39};
        for(int slot:slots)for(const auto& a:scene.shapes)if(a.second.kind==Kind::Shore && a.second.slot==slot && !a.second.frames.empty())shore.push_back(&a.second);
        std::vector<Placement> placed;std::set<XY> used;std::vector<bool> paired(pending.size());int budget=12000;
        const auto pair=[&](auto&& self)->bool {
            size_t first=0;while(first<pending.size() && paired[first])++first;if(first==pending.size())return true;
            paired[first]=true;std::vector<size_t> goals;
            for(size_t n=first+1;n<pending.size();++n)if(!paired[n])goals.push_back(n);
            std::sort(goals.begin(),goals.end(),[&](size_t a,size_t b){return std::abs(pending[a].x-pending[first].x)+std::abs(pending[a].y-pending[first].y)<std::abs(pending[b].x-pending[first].x)+std::abs(pending[b].y-pending[first].y);});
            if(!backTargets.empty())goals.push_back(pending.size());
            Port back=pending[first];int backDistance=100000;
            for(const auto& e:backTargets) {
                const int d=std::abs(e.x-pending[first].x)+std::abs(e.y-pending[first].y);
                if(d<backDistance){backDistance=d;back=e;}
            }
            for(size_t goal:goals) {
                const Port target=goal<pending.size()?pending[goal]:back;
                std::set<Key> trail;
                const auto walk=[&](auto&& recurse,Port at,int depth)->bool {
                    if(--budget<0)return false;
                    if(backGoals.count(KeyOf(at)) && self(self))return true;
                    if(goal<pending.size() && KeyOf(at)==KeyOf(target)) {paired[goal]=true;if(self(self))return true;paired[goal]=false;return false;}
                    if(depth>8+std::abs(target.x-pending[first].x)+std::abs(target.y-pending[first].y) || !trail.insert(KeyOf(at)).second)return false;
                    struct Choice {Placement p;Port next;int rank;};std::vector<Choice> choices;
                    for(const auto* a:shore)for(int in=0;in<2;++in) {
                        const auto& e=a->ports[in];if(e.dir!=at.dir || e.side!=at.side)continue;
                        Placement p{at.x-e.x,at.y-e.y,a->tile,datum,true};bool fits=true;
                        for(const auto& f:a->frames) {
                            const XY xy{p.x+f.x,p.y+f.y};const int mask=Surface(original,xy,datum);const auto c=scene.cells.find(xy);
                            if(!mask || c==scene.cells.end() || c->second.locked || c->second.level!=datum || c->second.ramp || used.count(xy)) {fits=false;break;}
                            if(!ShoreSurfaceFits(rules,xy,f.terrain)) {fits=false;break;}
                            const auto art=scene.shapes.find(c->second.tile);
                            if(art!=scene.shapes.end() && !OpenWater(art->second)) {fits=false;break;}
                            if(((f.terrain==14 && mask==2) || (f.terrain!=14 && mask==1)) && !shoreFringe.count(xy)){fits=false;break;}
                        }
                        if(!fits)continue;const Port next=Across(At(p,a->ports[in^1]));
                        int distance=std::abs(next.x-target.x)+std::abs(next.y-target.y);
                        if(backDistance<100000)distance=(std::min)(distance,std::abs(next.x-back.x)+std::abs(next.y-back.y));
                        choices.push_back({p,next,distance*30+static_cast<int>((seed+a->slot*11+p.x*7+p.y*17)%19)});
                    }
                    std::sort(choices.begin(),choices.end(),[](const Choice& a,const Choice& b){return a.rank<b.rank;});
                    for(const auto& c:choices) {
                        for(const auto& f:scene.shapes.at(c.p.tile).frames)used.emplace(c.p.x+f.x,c.p.y+f.y);placed.push_back(c.p);
                        if(recurse(recurse,c.next,depth+1))return true;
                        placed.pop_back();for(const auto& f:scene.shapes.at(c.p.tile).frames)used.erase({c.p.x+f.x,c.p.y+f.y});
                        if(budget<0)break;
                    }
                    trail.erase(KeyOf(at));return false;
                };
                if(walk(walk,Across(pending[first]),0))return true;
                if(budget<0)break;
            }
            paired[first]=false;return false;
        };
        if(!pair(pair)) {
            RandomMapGenerator::DiagLog("COAST-CONTACT-JOIN pending=%zu cleared=%zu budget=%d",pending.size(),clearedShores.size(),budget);
            if(failedAudit)failedAudit->issues=check.issues;
            return false;
        }
        for(auto& p:placed)p.tile=VisualVariant(scene,p.tile,p.x,p.y,seed);
        Snapshot result;if(!StageReplacement(scene,{},placed,result)){if(failedAudit)failedAudit->issues=check.issues;return false;}scene=std::move(result);
        // Retiling a shoreline can expose another ordinary cliff foot to
        // water even when every cliff terminal itself stayed in place.
        return finishMaterial();
    }

    #include "MapGenCoastalShoreRepair.inl"

    struct DryCoastSwap {std::vector<Placement> before,after;};
    bool RestoreWetCliffFaces(Snapshot& scene)
    {
        const auto audit=Check(scene);std::vector<Placement> removed,added;std::set<int> seen;
        std::map<Key,std::vector<std::pair<int,int>>> ports;
        std::vector<std::pair<int,int>> pending;std::set<std::pair<int,int>> visited;
        for(size_t id=0;id<audit.pieces.size();++id) {
            const auto& p=audit.pieces[id];if(!p.complete)continue;const auto& s=scene.shapes.at(p.tile);
            for(size_t e=0;e<s.ports.size();++e)if(s.ports[e].domain==Domain::Cliff) {
                ports[KeyOf(At(p,s.ports[e]))].emplace_back(static_cast<int>(id),static_cast<int>(e));
                if(CliffMaterial(s,s.ports[e])==2)pending.emplace_back(static_cast<int>(id),static_cast<int>(e));
            }
        }
        for(const auto& issue:audit.issues) {
            if(issue.code!="land_cliff_water_side" || issue.piece<0)continue;
            seen.insert(issue.piece);
            const auto& s=scene.shapes.at(audit.pieces[issue.piece].tile);
            for(size_t e=0;e<s.ports.size();++e)if(s.ports[e].domain==Domain::Cliff && s.ports[e].side==1)
                pending.emplace_back(issue.piece,static_cast<int>(e));
        }
        for(size_t q=0;q<pending.size();++q) {
            const auto end=pending[q];if(!visited.insert(end).second)continue;
            const auto& p=audit.pieces[end.first];const auto& s=scene.shapes.at(p.tile);
            const auto found=ports.find(KeyOf(Across(At(p,s.ports[end.second]))));
            if(found==ports.end() || found->second.size()!=1)continue;
            const auto other=found->second.front();const auto& a=scene.shapes.at(audit.pieces[other.first].tile);
            if(a.kind!=Kind::Cliff || a.ports[other.second].side!=1)continue;
            // C34 carries a visible front material through its shared art.
            // A front-to-back C39/C40 does not carry it to the back plane.
            if(a.slot<=22)seen.insert(other.first);else if(a.slot!=34)continue;
            for(size_t e=0;e<a.ports.size();++e)if(a.ports[e].domain==Domain::Cliff && a.ports[e].side==1)
                pending.emplace_back(other.first,static_cast<int>(e));
        }
        for(int id:seen) {
            const auto p=audit.pieces[id];const auto& dry=scene.shapes.at(p.tile);int wet=-1;
            for(const auto& entry:scene.shapes) {
                const auto& candidate=entry.second;
                if(candidate.kind!=Kind::WaterCliff || !SameCliffFootprint(dry,candidate))continue;
                // WC10 has an extra frame: its dry counterpart must use an
                // equivalent wet variant, rather than assume equal slots fit.
                if(wet<0 || candidate.slot==dry.slot)wet=entry.first;
                if(candidate.slot==dry.slot)break;
            }
            if(wet<0)return false;
            removed.push_back(p);auto replacement=p;replacement.tile=wet;added.push_back(replacement);
        }
        if(removed.empty())return true;
        Snapshot trial;if(!StageReplacement(scene,removed,added,trial))return false;
        scene=std::move(trial);return true;
    }
    std::vector<DryCoastSwap> DryContactAlternatives(const Snapshot& scene,const Audit& audit)
    {
        std::map<Key,std::vector<int>> ports;
        for(size_t n=0;n<audit.pieces.size();++n) {
            const auto& p=audit.pieces[n];if(!p.complete)continue;
            for(const auto& e:scene.shapes.at(p.tile).ports)if(e.domain==Domain::Cliff)
                ports[KeyOf(At(p,e))].push_back(static_cast<int>(n));
        }
        std::set<int> seen;std::vector<DryCoastSwap> alternatives;
        for(const auto& issue:audit.issues) {
            if(issue.code!="water_cliff_water_side" || issue.piece<0 || seen.count(issue.piece))continue;
            const auto& root=audit.pieces[issue.piece];const auto& rootShape=scene.shapes.at(root.tile);
            if(rootShape.kind!=Kind::WaterCliff || rootShape.slot>22)continue;
            std::vector<int> chain{issue.piece};seen.insert(issue.piece);bool valid=true;
            for(size_t q=0;q<chain.size();++q) {
                const auto& p=audit.pieces[chain[q]];const auto& s=scene.shapes.at(p.tile);
                for(const auto& e:s.ports)if(e.domain==Domain::Cliff && e.side==1) {
                    const auto next=Across(At(p,e));const auto found=ports.find(KeyOf(next));
                    if(found==ports.end()) {if(scene.cells.count({next.x,next.y}))valid=false;continue;}
                    if(found->second.size()!=1){valid=false;continue;}
                    const int id=found->second.front();const auto& other=audit.pieces[id];const auto& shape=scene.shapes.at(other.tile);
                    int material=-1;
                    for(const auto& end:shape.ports)if(KeyOf(At(other,end))==KeyOf(next))material=CliffMaterial(shape,end);
                    if(material==0)continue;
                    // Keep native transition mouths and water bridge heads.
                    // A dry substitution is only valid for the whole visible
                    // wet chain between neutral shared-back terminals.
                    if(material!=2 || shape.kind!=Kind::WaterCliff || shape.slot>22){valid=false;continue;}
                    if(seen.insert(id).second)chain.push_back(id);
                }
            }
            DryCoastSwap swap;
            for(int id:chain) {
                const auto p=audit.pieces[id];const auto& wet=scene.shapes.at(p.tile);int dry=-1;
                for(const auto& entry:scene.shapes) {
                    const auto& a=entry.second;
                    if(a.kind!=Kind::Cliff || a.slot!=wet.slot || a.width!=wet.width || a.height!=wet.height
                        || a.frames.size()!=wet.frames.size() || a.ports.size()!=wet.ports.size())continue;
                    bool same=true;
                    for(size_t k=0;k<a.frames.size();++k) {
                        const auto& f=a.frames[k];const auto& g=wet.frames[k];
                        same&=std::tie(f.x,f.y,f.sub,f.z,f.ramp)==std::tie(g.x,g.y,g.sub,g.z,g.ramp);
                    }
                    for(size_t k=0;k<a.ports.size();++k)same&=KeyOf(a.ports[k])==KeyOf(wet.ports[k]);
                    if(same){dry=entry.first;break;}
                }
                if(dry<0){valid=false;break;}
                auto replacement=p;replacement.tile=dry;swap.before.push_back(p);swap.after.push_back(replacement);
            }
            if(valid && !swap.before.empty())alternatives.push_back(std::move(swap));
        }
        return alternatives;
    }

    bool RepairShoreContacts(Snapshot& scene,unsigned seed)
    {
        auto working=scene;
        if(!RestoreWetCliffFaces(working))return false;
        const auto count=[](const Audit& a){return a.Count("water_cliff_water_side")+a.Count("cliff_shore_clearance");};
        for(int pass=0;pass<4;++pass) {
            const auto prior=Check(working);if(!count(prior)){scene=std::move(working);return true;}
            std::set<int> datums;
            for(const auto& i:prior.issues)if(i.hard && (i.code=="water_cliff_water_side" || i.code=="cliff_shore_clearance")) {
                const auto c=working.cells.find({i.x,i.y});if(c!=working.cells.end())datums.insert(c->second.level);
            }
            Snapshot best;int bestContacts=count(prior),bestErrors=prior.HardErrors();
            for(int datum:datums) {
                std::set<XY> fringe;
                for(const auto& p:prior.pieces) {
                    const auto& s=working.shapes.at(p.tile);if(!p.complete || s.kind!=Kind::Shore || p.datum!=datum)continue;
                    for(const auto& f:s.frames)for(int yy=-2;yy<=2;++yy)for(int xx=-2;xx<=2;++xx)
                        fringe.emplace(p.x+f.x+xx,p.y+f.y+yy);
                }
                const auto alternatives=DryContactAlternatives(working,prior);
                const auto originalRules=ShoreClearance(working,prior,datum);
                bool bridgeConflict=false;
                for(const auto at:originalRules.wet)if(originalRules.bridgeDry.count(at)) {
                    const auto c=working.cells.find(at);if(c==working.cells.end() || c->second.level!=datum)continue;
                    const auto s=working.shapes.find(c->second.tile);
                    if(s==working.shapes.end() || s->second.kind==Kind::Shore || s->second.kind==Kind::Water)bridgeConflict=true;
                }
                for(size_t alternative=0;alternative<=alternatives.size() && bestContacts>0;++alternative)
                for(unsigned variation=0;variation<3;++variation) {
                    if(!alternative && bridgeConflict)continue;
                    auto trial=working;
                    if(alternative && !StageReplacement(working,alternatives[alternative-1].before,alternatives[alternative-1].after,trial))continue;
                    if(!JoinCoast(working,trial,datum,seed+variation*0x9E3779B1u,fringe)) {
                        RandomMapGenerator::DiagLog("COAST-CONTACT-TRY pass=%d datum=%d material=%zu variation=%u join=0",pass,datum,alternative,variation);continue;
                    }
                    auto after=Check(trial);
                    if(after.Count("shore_port") || after.Count("shore_land_side") || after.Count("shore_sand_in_water")) {
                        Repair(trial,768,24,RepairScope::Shores);after=Check(trial);
                    }
                    const bool constraints=PreservesHardConstraints(working,trial,prior,after);
                    const bool access=constraints && PreservesLandAccess(working,trial);
                    RandomMapGenerator::DiagLog("COAST-CONTACT-TRY pass=%d datum=%d material=%zu variation=%u contacts=%d/%d hard=%d/%d constraints=%d access=%d",
                        pass,datum,alternative,variation,count(prior),count(after),prior.HardErrors(),after.HardErrors(),constraints?1:0,access?1:0);
                    if(!constraints)for(const auto& i:after.issues)if(i.hard)RandomMapGenerator::DiagLog("COAST-CONTACT-REJECT code=%s xy=%d,%d tile=%d other=%d",i.code.c_str(),i.x,i.y,i.tile,i.otherTile);
                    if(count(after)>=count(prior) || !constraints || !access)continue;
                    // A small first improvement can strand the search even
                    // when another native material repairs the whole coast.
                    // Compare all bounded alternatives; finish early at zero.
                    if(count(after)>bestContacts || (count(after)==bestContacts && after.HardErrors()>=bestErrors))continue;
                    bestContacts=count(after);bestErrors=after.HardErrors();best=std::move(trial);
                    if(!bestContacts)break;
                }
                if(!bestContacts)break;
            }
            if(bestContacts>=count(prior))return false;
            working=std::move(best);
        }
        if(count(Check(working)))return false;scene=std::move(working);return true;
    }
}

int RandomMapGenerator::RepairCoastalContacts(const MapGenConnections::Snapshot* originalShore)
{
    using namespace MapGenConnections;
    const auto original=CaptureTerrainConnections();const auto before=Check(original);
    const bool contacts=before.Count("water_cliff_water_side") || before.Count("cliff_shore_clearance") || before.Count("land_cliff_water_side");
    if(!contacts && !before.Count("cliff_ground_plane") && !before.Count("shore_island_on_land") && !before.Count("water_ground_residue")
        && !before.Count("shore_lake_in_sea") && !before.Count("shore_inland_back_chain") && !originalShore)return 0;
    auto source=original;
    std::set<XY> protectedCells;
    for(const auto& object:terrainObjects_)protectedCells.emplace(object.coords.X,object.coords.Y);
    for(const auto& group:source.foundations)protectedCells.insert(group.begin(),group.end());
    // A low bridge overlay reserves its deck, not an invalid water/shore
    // image below it. Retile that image atomically while preserving every
    // overlay byte and every real object/foundation cell.
    for(auto& e:source.cells)if(e.second.overlay>=74 && e.second.overlay<=101 && !protectedCells.count(e.first)) {
        const auto s=source.shapes.find(e.second.tile);
        if(s!=source.shapes.end() && (s->second.kind==Kind::Shore || s->second.kind==Kind::Water))e.second.locked=false;
    }
    auto staged=source;
    if(before.Count("shore_lake_in_sea") || before.Count("shore_inland_back_chain"))RepairMisplacedShoreComponents(staged,&before);
    if(before.Count("shore_island_on_land"))FillUnsupportedShoreIslands(staged,&before);
    if(before.Count("water_ground_residue"))ClearUnsupportedWaterGround(staged,&before);
    if(contacts && !RepairShoreContacts(staged,config_.mapRngSeed^0xC0457u))return 0;
    for(const auto& issue:before.issues)if(issue.code=="cliff_ground_plane") {
        auto& c=staged.cells.at({issue.x,issue.y});if(!c.locked && c.overlay<0)c.level=issue.expected;
    }
    if(originalShore)RestoreLostCoastalShores(*originalShore,staged,config_.mapRngSeed^0xC0457u);
    const auto after=Check(staged);
    if(!PreservesHardConstraints(source,staged,before,after) || !PreservesLandAccess(source,staged))return 0;
    for(const auto& e:original.cells) {
        const auto& next=staged.cells.at(e.first);
        if(e.second.overlay!=next.overlay || e.second.overlayData!=next.overlayData)return 0;
    }
    const bool hasChanges=std::any_of(staged.cells.begin(),staged.cells.end(),[&](const auto& e) {
        const auto& old=original.cells.at(e.first);const auto& c=e.second;
        return std::tie(old.tile,old.sub,old.level,old.ramp)!=std::tie(c.tile,c.sub,c.level,c.ramp);
    });
    if(!hasChanges)return 0;
    const size_t terrainSize=static_cast<size_t>(size_.workSide)*size_.workSide;
    if(decorativeTerrain_.size()<terrainSize)decorativeTerrain_.resize(terrainSize,0);
    int changed=0;
    for(const auto& e:staged.cells) {
        const auto& old=original.cells.at(e.first);const auto& c=e.second;
        if(std::tie(old.tile,old.sub,old.level,old.ramp)==std::tie(c.tile,c.sub,c.level,c.ramp))continue;
        auto* cell=GetCellAt(e.first.first,e.first.second);
        cell->IsoTileTypeIndex=c.tile;cell->Height=static_cast<uint8_t>(c.sub);cell->Level=c.level;cell->SlopeIndex=static_cast<uint8_t>(c.ramp);
        decorativeTerrain_[e.first.first+size_.workSide*e.first.second]|=32;
        WorkAt(e.first.first,e.first.second).Byte(69)=1;++changed;
    }
    if(changed) {
        connectionRefineValid_[0]=connectionRefineValid_[1]=false;
        DiagLog("COAST-CONTACTS changed=%d before=%d after=%d",changed,before.HardErrors(),after.HardErrors());
    }
    return changed;
}

int RandomMapGenerator::RefineWaterCliffTiles()
{
    using namespace MapGenConnections;
    if(!cellSlots_ || waterCliffsIndex_<0)return 0;
    CellIterator scan;scan.Reset(cellSlots_,size_.mapWidth,slotStride_);bool hasWet=false;
    while(const auto* c=scan.Next())if(c->IsoTileTypeIndex>=waterCliffsIndex_ && c->IsoTileTypeIndex<waterCliffsIndex_+22){hasWet=true;break;}
    if(!hasWet)return 0;
    const auto original=CaptureTerrainConnections();auto scene=original;
    int changes=0;
    const auto inside=[&](const Placement& p) {
        const auto& s=scene.shapes.at(p.tile);
        return std::all_of(s.frames.begin(),s.frames.end(),[&](const Frame& f){return scene.cells.count({p.x+f.x,p.y+f.y})!=0;});
    };
    // Shared C39/C40 backs connect wet corners too. They must not split the
    // visible run into independent single-corner chains.
    const auto initialAudit=Check(scene);int maximumEdits=0;
    for(const auto& p:initialAudit.pieces)maximumEdits+=scene.shapes.at(p.tile).kind==Kind::WaterCliff;
    int stripMerges=0,cornerMerges=0;
    for(int pass=0;pass<maximumEdits;++pass) {
        const auto audit=Check(scene);std::map<Key,std::pair<int,int>> ports;
        for(size_t n=0;n<audit.pieces.size();++n) {
            const auto& p=audit.pieces[n];const auto& s=scene.shapes.at(p.tile);
            if(!p.complete || !inside(p) || (s.kind!=Kind::Cliff && s.kind!=Kind::WaterCliff))continue;
            for(size_t e=0;e<s.ports.size();++e)if(s.ports[e].domain==Domain::Cliff)
                ports[KeyOf(At(p,s.ports[e]))]={static_cast<int>(n),static_cast<int>(e)};
        }
        const auto next=[&](int id,int end) {
            const auto& p=audit.pieces[id];const auto& s=scene.shapes.at(p.tile);
            const auto found=ports.find(KeyOf(Across(At(p,s.ports[end]))));
            return found==ports.end()?std::pair<int,int>{-1,-1}:found->second;
        };
        bool changed=false;
        // The one-cell WC8/WC18 strips have no alternate art. Combine pairs
        // into native two-cell strips before selecting texture variants.
        for(size_t root=0;root<audit.pieces.size() && !changed;++root) {
            const auto& p=audit.pieces[root];const auto& s=scene.shapes.at(p.tile);
            if(!p.complete || !inside(p) || s.kind!=Kind::WaterCliff || (s.slot!=8 && s.slot!=18))continue;
            const bool transpose=s.slot==18;const int sx=transpose?0:1,sy=transpose?1:0;
            for(int e=0;e<2 && !changed;++e) {
                const auto n=next(static_cast<int>(root),e);if(n.first<0)continue;
                const auto& q=audit.pieces[n.first];
                if(q.tile!=p.tile || q.datum!=p.datum || q.x!=p.x+sx || q.y!=p.y+sy || !inside(q))continue;
                const int wide=waterCliffsIndex_+(transpose?15:5)-1+CoordHash(p.x,p.y,0xD021u)%3;
                Snapshot trial;if(!StageReplacement(scene,{p,q},{{p.x,p.y,wide,p.datum,true}},trial))continue;
                const auto after=Check(trial);
                if(!PreservesHardConstraints(scene,trial,audit,after) || !PreservesLandAccess(scene,trial))continue;
                scene=std::move(trial);changed=true;++changes;++stripMerges;
            }
        }
        if(changed)continue;
        for(bool transpose:{false,true}) {
            const int smallSlot=transpose?22:2,largeSlot=transpose?21:1,cap=transpose?40:39;
            const auto straight=[&](const Shape& s){return s.kind==Kind::WaterCliff && (transpose?s.slot>=15 && s.slot<=18:s.slot>=5 && s.slot<=8);};
            const auto nearby=[&](int id,int out) {
                for(int step=0;step<12;++step) {
                    const auto n=next(id,out);if(n.first<0)return 0;
                    const auto& s=scene.shapes.at(audit.pieces[n.first].tile);
                    if(s.kind==Kind::WaterCliff && (s.slot==smallSlot || s.slot==largeSlot))return s.slot;
                    if(!straight(s) && !(s.kind==Kind::Cliff && s.slot==cap))return 0;
                    id=n.first;out=n.second^1;
                }
                return 0;
            };
            for(size_t root=0;root<audit.pieces.size() && !changed;++root) {
                const auto& a=audit.pieces[root];const auto& shape=scene.shapes.at(a.tile);
                if(!a.complete || !inside(a) || shape.kind!=Kind::WaterCliff || shape.slot!=smallSlot)continue;
                std::vector<int> ids{static_cast<int>(root)};int id=static_cast<int>(root),out=transpose?0:1;bool found=false;
                for(int step=0;step<6;++step) {
                    const auto n=next(id,out);if(n.first<0)break;
                    const auto& s=scene.shapes.at(audit.pieces[n.first].tile);
                    if(!(s.kind==Kind::WaterCliff && s.slot==smallSlot) && !straight(s) && !(s.kind==Kind::Cliff && s.slot==cap))break;
                    ids.push_back(n.first);id=n.first;out=n.second^1;
                    if(s.kind==Kind::WaterCliff && s.slot==smallSlot){found=ids.size()>=3;break;}
                }
                if(!found || nearby(static_cast<int>(root),(transpose?0:1)^1)==largeSlot || nearby(ids.back(),out)==largeSlot)continue;
                const auto& b=audit.pieces[ids.back()];const int along=transpose?b.y-a.y:b.x-a.x,normal=transpose?b.x-a.x:b.y-a.y;
                if(along<1 || along>4 || normal!=1)continue;
                std::vector<Placement> removed,added{{a.x,a.y,waterCliffsIndex_+largeSlot-1,a.datum,true}};
                for(int t=2;t<=along;++t)added.push_back({a.x+(transpose?1:t),a.y+(transpose?t:1),waterCliffsIndex_+(transpose?18:8)-1,a.datum,true});
                for(int n:ids)removed.push_back(audit.pieces[n]);
                Snapshot trial;if(!StageReplacement(scene,removed,added,trial))continue;
                std::set<XY> used;for(const auto& p:added)for(const auto& f:scene.shapes.at(p.tile).frames)used.emplace(p.x+f.x,p.y+f.y);
                for(const auto& p:removed)for(const auto& f:scene.shapes.at(p.tile).frames) {
                    const XY at{p.x+f.x,p.y+f.y};if(used.count(at))continue;
                    auto& c=trial.cells.at(at);
                    if(f.z==0){c.tile=waterTileIndex_+8+CoordHash(at.first,at.second,config_.mapRngSeed)%5;c.sand=false;}
                }
                const auto after=Check(trial);
                if(!PreservesHardConstraints(scene,trial,audit,after) || !PreservesLandAccess(scene,trial))continue;
                scene=std::move(trial);changed=true;++changes;++cornerMerges;
            }
            if(changed)break;
        }
        if(!changed)break;
    }
    const auto audit=Check(scene);std::map<Key,std::pair<int,int>> ports;
    for(size_t n=0;n<audit.pieces.size();++n) {
        const auto& p=audit.pieces[n];const auto& s=scene.shapes.at(p.tile);
        if(!p.complete || !inside(p) || (s.kind!=Kind::Cliff && s.kind!=Kind::WaterCliff))continue;
        for(int e=0;e<2;++e)ports[KeyOf(At(p,s.ports[e]))]={static_cast<int>(n),e};
    }
    const auto next=[&](int id,int end) {
        const auto& p=audit.pieces[id];const auto found=ports.find(KeyOf(Across(At(p,scene.shapes.at(p.tile).ports[end]))));
        return found==ports.end()?std::pair<int,int>{-1,-1}:found->second;
    };
    std::vector<std::pair<int,int>> roots;
    for(size_t n=0;n<audit.pieces.size();++n) {
        const auto& s=scene.shapes.at(audit.pieces[n].tile);if(s.kind!=Kind::Cliff && s.kind!=Kind::WaterCliff)continue;
        for(int e=0;e<2;++e)if(next(static_cast<int>(n),e).first<0)roots.emplace_back(static_cast<int>(n),e);
    }
    for(size_t n=0;n<audit.pieces.size();++n)roots.emplace_back(static_cast<int>(n),0);
    std::set<int> visited;std::map<int,std::vector<int>> variants;
    for(const auto root:roots) {
        int id=root.first,in=root.second;std::vector<int> history;
        while(id>=0 && visited.insert(id).second) {
            const auto& p=audit.pieces[id];const auto& s=scene.shapes.at(p.tile);
            if(s.kind!=Kind::Cliff && s.kind!=Kind::WaterCliff)break;
            if(p.complete && inside(p) && s.kind==Kind::WaterCliff && s.slot<=22) {
                auto found=variants.find(p.tile);
                if(found==variants.end()) {
                    std::vector<int> choices;
                    for(const auto& entry:scene.shapes) {
                        const auto& a=entry.second;
                        if(a.kind!=s.kind || a.width!=s.width || a.height!=s.height || a.frames.size()!=s.frames.size() || a.ports.size()!=s.ports.size())continue;
                        bool same=true;
                        for(size_t n=0;n<s.frames.size();++n) {
                            const auto& f=s.frames[n];const auto& g=a.frames[n];
                            same&=std::tie(f.x,f.y,f.sub,f.z,f.ramp,f.terrain)==std::tie(g.x,g.y,g.sub,g.z,g.ramp,g.terrain);
                        }
                        for(size_t n=0;n<s.ports.size();++n)same&=KeyOf(s.ports[n])==KeyOf(a.ports[n]);
                        if(same)choices.push_back(entry.first);
                    }
                    found=variants.emplace(p.tile,std::move(choices)).first;
                }
                const auto& choices=found->second;int chosen=p.tile,best=100000;bool locked=false;
                for(const auto& f:s.frames)locked|=scene.cells.at({p.x+f.x,p.y+f.y}).locked;
                if(!locked && !choices.empty()) {
                    const size_t begin=CoordHash(p.x,p.y,config_.mapRngSeed^0xA47u)%choices.size();
                    for(size_t n=0;n<choices.size();++n) {
                        const int tile=choices[(begin+n)%choices.size()];int score=static_cast<int>(n);
                        if(!history.empty() && tile==history.back())score+=1000;
                        if(history.size()>1 && tile==history[history.size()-2])score+=250;
                        if(score<best){best=score;chosen=tile;}
                    }
                    if(chosen!=p.tile) {
                        for(const auto& f:s.frames)scene.cells.at({p.x+f.x,p.y+f.y}).tile=chosen;
                        ++changes;
                    }
                }
                history.push_back(chosen);
            }
            const auto n=next(id,in^1);id=n.first;in=n.second;
        }
    }
    if(!changes)return 0;
    for(const auto& e:scene.cells) {
        const auto& before=original.cells.at(e.first);const auto& c=e.second;
        if(std::tie(before.tile,before.sub,before.level,before.ramp)==std::tie(c.tile,c.sub,c.level,c.ramp))continue;
        auto* cell=GetCellAt(e.first.first,e.first.second);cell->IsoTileTypeIndex=c.tile;cell->Height=static_cast<uint8_t>(c.sub);cell->Level=c.level;cell->SlopeIndex=static_cast<uint8_t>(c.ramp);
        WorkAt(e.first.first,e.first.second).Byte(69)=1;
    }
    connectionRefineValid_[0]=connectionRefineValid_[1]=false;
    DiagLog("WET-CLIFF-STYLE strips=%d corners=%d variants=%d",stripMerges,cornerMerges,changes-stripMerges-cornerMerges);return changes;
}

int RandomMapGenerator::BuildCoastalCliffs(int quota,int islandX,int islandY,int islandMinimumLand,const MapGenConnections::Snapshot* beforeIsland,const MapGenConnections::Placement* bridgeAnchor)
{
    using namespace MapGenConnections;
    const bool islandTarget=islandX>=0 && islandY>=0;
    const int preferredIslandRampSide=islandTarget
        ?(CoordHash(islandX,islandY,config_.mapRngSeed^0x49534C44u)&1u?1:2):0;
    char dedupProfile[4]={};const bool profileDedup=GetEnvironmentVariableA("RMG_PROFILE_COAST_DEDUP",dedupProfile,sizeof(dedupProfile))>0;
    char noDedup[4]={};const bool deduplicate=GetEnvironmentVariableA("RMG_COAST_NO_DEDUP",noDedup,sizeof(noDedup))==0;
    char noFast[4]={};const bool fastSearch=GetEnvironmentVariableA("RMG_COAST_NO_FAST",noFast,sizeof(noFast))==0;
    auto original=CaptureTerrainConnections();
    Snapshot whole;
    if(islandTarget) {
        whole=std::move(original);original=whole;original.cells.clear();original.foundations.clear();
        for(int x=islandX-25;x<=islandX+25;++x) {
            auto it=whole.cells.lower_bound({x,islandY-25});
            while(it!=whole.cells.end() && it->first.first==x && it->first.second<=islandY+25) {
                original.cells.insert(*it);++it;
            }
        }
        for(const auto& foundation:whole.foundations) {
            std::vector<XY> group;for(const auto xy:foundation)if(original.cells.count(xy))group.push_back(xy);
            if(!group.empty())original.foundations.push_back(std::move(group));
        }
    }
    auto audit=Check(original);
    if((audit.Count("water_cliff_water_side") || audit.Count("cliff_shore_clearance") || audit.Count("land_cliff_water_side"))
        && std::all_of(audit.issues.begin(),audit.issues.end(),[](const Issue& i) {
            return !i.hard || i.code=="water_cliff_water_side" || i.code=="cliff_shore_clearance" || i.code=="land_cliff_water_side";
        }) && !islandTarget && RepairCoastalContacts()) {
        original=CaptureTerrainConnections();audit=Check(original);
    }
    if(audit.HardErrors())return 0;
    auto arts=CoastalArt(original,slopeSetPiecesIndex_);if(arts.empty())return 0;
    MapGenPathStyle::DirectionCatalogue directionCatalogue;
    for(const auto& a:arts) {
        if(a.shape.ports.size()<2)continue;
        const auto& first=a.shape.ports[0];const auto& last=a.shape.ports[1];
        if(first.domain!=Domain::Cliff || last.domain!=Domain::Cliff)continue;
        const double vx=last.x+.5*DX[last.dir]-first.x-.5*DX[first.dir];
        const double vy=last.y+.5*DY[last.dir]-first.y-.5*DY[first.dir];
        directionCatalogue.Add({vx,vy});directionCatalogue.Add({-vx,-vy});
    }
    directionCatalogue.Prepare();
    size_t bridgeRoot=arts.size();const MapGenWoodBridges::Head* bridgeDirection=nullptr;
    if(bridgeAnchor) {
        const auto head=original.shapes.find(bridgeAnchor->tile);
        if(head==original.shapes.end() || head->second.kind!=Kind::WoodBridge)return 0;
        for(const auto& h:MapGenWoodBridges::Heads)if(h.slot==head->second.slot)bridgeDirection=&h;
        if(!bridgeDirection)return 0;
        const auto& h=*bridgeDirection;
        const int slot=h.dx<0?38:h.dy<0?26:h.dx?18:8;
        const int tile=((h.slot==2 || h.slot==5)?waterCliffsIndex_:shoreTileIndex_)+slot-1;
        const auto precursor=original.shapes.find(tile);if(precursor==original.shapes.end() || precursor->second.frames.empty())return 0;
        // The exact native five-cell straight is the root of each bank.
        // Later bridge replacement therefore finds two already aligned ends.
        Art root;root.shape=head->second;root.shape.kind=precursor->second.kind;root.shape.slot=slot;root.shape.frames.clear();
        for(int u=0;u<5;++u) {
            Placement part{h.dx<0?1:h.dy?u:0,h.dy<0?1:h.dx?u:0,tile,0,true};
            root.parts.push_back(part);
            for(auto frame:precursor->second.frames){frame.x+=part.x;frame.y+=part.y;root.shape.frames.push_back(frame);}
        }
        arts.push_back(std::move(root));
    }
    std::set<XY> shoreFringe;
    for(const auto& p:audit.pieces)if(original.shapes.at(p.tile).kind==Kind::Shore)
        for(const auto& f:original.shapes.at(p.tile).frames)for(int yy=-2;yy<=2;++yy)for(int xx=-2;xx<=2;++xx)
            shoreFringe.emplace(p.x+f.x+xx,p.y+f.y+yy);
    if(bridgeAnchor && (bridgeDirection->slot==2 || bridgeDirection->slot==5)) {
        // Wet bridge transitions may reshape existing shore subframes, but
        // must not introduce water into ordinary land or consume open water.
        for(auto it=shoreFringe.begin();it!=shoreFringe.end();) {
            const auto cell=original.cells.find(*it);
            const auto shape=cell==original.cells.end()?original.shapes.end():original.shapes.find(cell->second.tile);
            if(shape==original.shapes.end() || shape->second.kind!=Kind::Shore)it=shoreFringe.erase(it);
            else ++it;
        }
    }
    int commitFailure=0;
    const auto commit=[&](Snapshot& stamped,const std::vector<Placement>& placed,const std::set<XY>& floor,
                          int datum,unsigned seed,int ramps)->bool {
        commitFailure=0;
        if(Check(stamped).HardErrors()){commitFailure=1;return false;}
        if((config_.connectivity || islandTarget) && !ramps && !AddCoastalRamp(original,stamped,placed,arts,datum)){commitFailure=2;return false;}
        if(islandTarget && beforeIsland)TrimIslandResidue(original,*beforeIsland,stamped,datum,waterTileIndex_,seed);
        // Residue cleanup can expose the true wet foot of a formerly dry
        // corner. Its native material belongs to this same island transaction.
        if(!RestoreWetCliffFaces(stamped)){commitFailure=4;return false;}
        wchar_t debugPath[32768]={};const bool captureFailure=islandTarget && GetEnvironmentVariableW(L"RMG_CAPTURE_ISLAND_SHORE_FAILURE",debugPath,static_cast<DWORD>(std::size(debugPath)))>0;
        Snapshot unrepaired;if(captureFailure)unrepaired=stamped;
        bool backshoreComplete=true;
        RestoreLostCoastalShores(original,stamped,seed,&audit,&backshoreComplete);
        if(!backshoreComplete){
            static bool captured=false;
            if(captureFailure && !captured) {
                const auto dump=[&](const Snapshot& local,const wchar_t* suffix) {
                    auto merged=whole;for(const auto& entry:local.cells)merged.cells.at(entry.first)=entry.second;
                    const std::wstring path=std::wstring(debugPath)+suffix;std::ofstream out(path.c_str());
                    out<<size_.mapWidth<<' '<<size_.mapHeight<<' '<<baseLevel_<<'\n';
                    for(const auto& entry:merged.cells) {
                        const auto& c=entry.second;const auto xy=entry.first;const size_t mark=static_cast<size_t>(xy.first+size_.workSide*xy.second);
                        out<<xy.first<<' '<<xy.second<<' '<<c.tile<<' '<<c.sub<<' '<<c.level<<' '<<c.ramp<<' '<<c.locked<<' '
                            <<(mark<decorativeTerrain_.size()?int(decorativeTerrain_[mark]):0)<<' '<<c.overlay<<' '<<c.overlayData<<'\n';
                    }
                };
                dump(unrepaired,L"-before.state");dump(stamped,L"-after.state");captured=true;
            }
            commitFailure=3;return false;
        }
        const auto finalProof=Check(stamped);
        if(finalProof.HardErrors()){
            for(const auto& issue:finalProof.issues)if(issue.hard)DiagLog("COAST-COMMIT-AUDIT code=%s xy=%d,%d tile=%d other=%d",issue.code.c_str(),issue.x,issue.y,issue.tile,issue.otherTile);
            static bool captured=false;
            if(captureFailure && !captured) {
                const auto dump=[&](const Snapshot& local,const wchar_t* suffix) {
                    auto merged=whole;for(const auto& entry:local.cells)merged.cells.at(entry.first)=entry.second;
                    const std::wstring path=std::wstring(debugPath)+suffix;std::ofstream out(path.c_str());
                    out<<size_.mapWidth<<' '<<size_.mapHeight<<' '<<baseLevel_<<'\n';
                    for(const auto& entry:merged.cells) {
                        const auto& c=entry.second;const auto xy=entry.first;
                        out<<xy.first<<' '<<xy.second<<' '<<c.tile<<' '<<c.sub<<' '<<c.level<<' '<<c.ramp<<' '<<c.locked<<" 0 "<<c.overlay<<' '<<c.overlayData<<'\n';
                    }
                };
                dump(unrepaired,L"-proof-before.state");dump(stamped,L"-proof-after.state");captured=true;
            }
            commitFailure=4;return false;
        }
        if(islandTarget && !IslandRampAccess(stamped,floor,datum,islandX,islandY,islandMinimumLand)){commitFailure=5;return false;}
        if(!CoastalLowBackPlanesFit(original,stamped,placed,finalProof)){commitFailure=6;return false;}
        if(!PreservesLandAccess(original,stamped)){commitFailure=7;return false;}
        if(islandTarget) {
            auto merged=whole;
            for(const auto& e:stamped.cells)merged.cells.at(e.first)=e.second;
            const auto before=Check(whole),after=Check(merged);
            if(!PreservesHardConstraints(whole,merged,before,after)){commitFailure=8;return false;}
        }
        for(const auto& e:original.cells)if(!original.shapes.count(e.second.tile) && !shoreFringe.count(e.first)) {
            const auto& c=stamped.cells.at(e.first);const auto s=stamped.shapes.find(c.tile);
            if(s!=stamped.shapes.end() && s->second.kind==Kind::Water)return false;
            if(s!=stamped.shapes.end() && s->second.kind==Kind::Shore) {
                const auto* f=FrameAt(s->second,c.sub);if(f && (f->terrain==9 || f->terrain==10))return false;
            }
        }
        if(decorativeTerrain_.empty())decorativeTerrain_.resize(static_cast<size_t>(size_.workSide)*size_.workSide,0);
        for(const auto& e:stamped.cells) {
            const auto& old=original.cells.at(e.first);const auto& c=e.second;
            if(std::tie(old.tile,old.sub,old.level,old.ramp)==std::tie(c.tile,c.sub,c.level,c.ramp))continue;
            auto* cell=GetCellAt(e.first.first,e.first.second);cell->IsoTileTypeIndex=c.tile;cell->Height=static_cast<uint8_t>(c.sub);cell->Level=c.level;cell->SlopeIndex=static_cast<uint8_t>(c.ramp);
            decorativeTerrain_[e.first.first+size_.workSide*e.first.second]|=32;WorkAt(e.first.first,e.first.second).Byte(69)=1;
        }
        connectionRefineValid_[0]=connectionRefineValid_[1]=false;
        return true;
    };
    struct DeferredCoast {Snapshot scene;std::vector<Placement> placed;std::set<XY> floor;int datum=0,ramps=0,score=1000000;unsigned seed=0;};
    DeferredCoast deferred;
    const auto remember=[&](const Snapshot& scene,const Audit& proof,const std::vector<Placement>& placed,const std::set<XY>& floor,
                            int datum,unsigned seed,int ramps) {
        if(islandTarget || deferred.score==0)return;
        if(!std::all_of(proof.issues.begin(),proof.issues.end(),[](const Issue& i) {
            return !i.hard || i.code=="shore_port" || i.code=="shore_land_side" || i.code=="shore_sand_in_water"
                || i.code=="water_cliff_water_side" || i.code=="cliff_shore_clearance"
                || i.code=="incomplete_image" || i.code=="effective_cell_overlap";
        }))return;
        const int score=proof.HardErrors()+(config_.connectivity && !ramps?10:0);
        if(score<deferred.score)deferred={scene,placed,floor,datum,ramps,score,seed};
    };
    std::map<Key,std::pair<int,int>> portMap;
    for(size_t id=0;id<audit.pieces.size();++id) {
        const auto& p=audit.pieces[id];const auto& s=original.shapes.at(p.tile);
        if(!p.complete || s.kind!=Kind::Shore)continue;
        for(int end=0;end<2;++end)portMap[KeyOf(At(p,s.ports[end]))]={static_cast<int>(id),end};
    }
    std::set<int> visited;std::vector<std::vector<int>> coasts;
    for(size_t root=0;root<audit.pieces.size();++root) {
        const auto& shape=original.shapes.at(audit.pieces[root].tile);
        if(shape.kind!=Kind::Shore || visited.count(static_cast<int>(root)))continue;
        std::vector<int> line;int id=static_cast<int>(root),incoming=0;
        while(id>=0 && !visited.count(id)) {
            visited.insert(id);line.push_back(id);const auto& p=audit.pieces[id];const auto& s=original.shapes.at(p.tile);
            const auto found=portMap.find(KeyOf(Across(At(p,s.ports[incoming^1]))));
            if(found==portMap.end())break;id=found->second.first;incoming=found->second.second;
        }
        if(line.size()>=6) {
            if(islandTarget) {
                int nearest=1000000;
                for(int pieceId:line) {
                    const auto& p=audit.pieces[pieceId];
                    nearest=(std::min)(nearest,(p.x-islandX)*(p.x-islandX)+(p.y-islandY)*(p.y-islandY));
                }
                if(nearest>25*25)continue;
            }
            coasts.push_back(std::move(line));
        }
    }
    if(bridgeAnchor && !coasts.empty()) {
        const auto gap=[&](const std::vector<int>& coast) {
            int best=1000000;for(int id:coast){const auto& p=audit.pieces[id];best=(std::min)(best,std::abs(p.x-bridgeAnchor->x)+std::abs(p.y-bridgeAnchor->y));}
            return best;
        };
        const auto nearest=std::min_element(coasts.begin(),coasts.end(),[&](const auto& a,const auto& b){return gap(a)<gap(b);});
        if(gap(*nearest)>9)return 0;
        auto chosen=std::move(*nearest);coasts.clear();coasts.push_back(std::move(chosen));
    }
    if(islandTarget && coasts.size()>1) {
        const auto distance=[&](const std::vector<int>& coast) {
            int best=1000000;
            for(int id:coast) {
                const auto& p=audit.pieces[id];
                best=(std::min)(best,(p.x-islandX)*(p.x-islandX)+(p.y-islandY)*(p.y-islandY));
            }
            return best;
        };
        const auto nearest=std::min_element(coasts.begin(),coasts.end(),[&](const auto& a,const auto& b){return distance(a)<distance(b);});
        auto chosen=std::move(*nearest);coasts.clear();coasts.push_back(std::move(chosen));
    }
    const auto riverAt=[&](int x,int y) {
        for(int yy=-2;yy<=2;++yy)for(int xx=-2;xx<=2;++xx) {
            const int px=x+xx,py=y+yy;if(px<0 || py<0 || px>=size_.workSide || py>=size_.workSide)continue;
            const size_t index=px+size_.workSide*py;if(index<riverChannelMask_.size() && riverChannelMask_[index])return true;
        }
        return false;
    };
    const auto riverContact=[&](const std::vector<int>& coast) {
        int count=0;for(int id:coast){const auto& p=audit.pieces[id];count+=riverAt(p.x,p.y);}return count;
    };
    std::sort(coasts.begin(),coasts.end(),[&](const auto& a,const auto& b){
        const int ca=riverContact(a),cb=riverContact(b);if((ca>0)!=(cb>0))return ca>0;
        return CoordHash(a.front(),static_cast<int>(a.size()),config_.mapRngSeed)<CoordHash(b.front(),static_cast<int>(b.size()),config_.mapRngSeed);
    });
    int built=0,attempts=0;
    using PlacementKey=std::tuple<int,int,int,int>;
    std::map<std::pair<int,int>,std::set<std::vector<PlacementKey>>> seenCandidates;
    std::map<std::tuple<int,int,size_t>,int> fastSpent;
    for(int searchPhase=fastSearch?0:1;searchPhase<2 && built<quota;++searchPhase)
    for(const auto& coast:coasts)for(int variation=0;variation<(bridgeAnchor?3:8) && built<quota;++variation) {
        const unsigned seed=CoordHash(coast.front(),variation,config_.mapRngSeed^0xC0457u);
        const int datum=audit.pieces[coast.front()].datum;
        if(bridgeAnchor && datum!=bridgeAnchor->datum)continue;
        // A share of the actual coast determines reach. There is no fixed
        // maximum contact length; large coastlines can form long cliff runs.
        const unsigned fractions[]={25+seed%76,70,15,100,35,10,50,85};
        const size_t count=(std::max)(size_t(4),coast.size()*fractions[variation]/100);
        bool closed=false;
        for(const auto& e:original.shapes.at(audit.pieces[coast.front()].tile).ports) {
            const auto n=portMap.find(KeyOf(Across(At(audit.pieces[coast.front()],e))));
            closed|=n!=portMap.end() && n->second.first==coast.back();
        }
        size_t begin=(seed>>8)%(closed?coast.size():coast.size()-count+1);
        std::vector<size_t> riverSections;
        for(size_t n=0;n<coast.size();++n){const auto& p=audit.pieces[coast[n]];if(riverAt(p.x,p.y))riverSections.push_back(n);}
        if(!riverSections.empty()) {
            const size_t center=riverSections[(seed>>8)%riverSections.size()];
            begin=closed?(center+coast.size()-count/2)%coast.size():(std::min)(coast.size()-count,center>count/2?center-count/2:0);
        }
        const int sizeClass=(seed>>16)%5;
        const int reach=sizeClass<2?6+static_cast<int>((seed>>10)%8):sizeClass<4?14+static_cast<int>((seed>>10)%14):28+static_cast<int>((seed>>10)%29);
        std::set<XY> desired;
        if(islandTarget)for(size_t n=0;n<count;++n) {
            const auto& p=audit.pieces[coast[(begin+n)%coast.size()]];const auto& s=original.shapes.at(p.tile);
            for(const auto& e:s.ports) {
                const int nx=e.dir%2?0:(e.side==1?-1:1),ny=e.dir%2?(e.side==1?-1:1):0;
                int depth=0;
                for(int v=1;v<=reach+12;++v) {
                    const int mask=Surface(original,{p.x+e.x+nx*v,p.y+e.y+ny*v},datum);
                    if(mask!=1 && mask!=3)break;depth=v;
                }
                const int width=(std::min)(depth-2,(std::max)(6,reach+ShapeNoise(p.x+e.x,p.y+e.y,24,seed)/32));
                if(width<4)continue;
                // Preserve the compact low island's actual ramp-kit space
                // and its eighty-cell upper plane.
                for(int v=0;v<=width;++v)for(int u=-2;u<=2;++u) {
                    const XY xy{p.x+e.x+nx*v+DX[e.dir]*u,p.y+e.y+ny*v+DY[e.dir]*u};
                    const int mask=Surface(original,xy,datum);if(mask==1 || mask==3)desired.insert(xy);
                }
            }
        }
        // Shore contact chooses the location, never the inland outline.
        // Extruding every turn of the shore made a second, uniformly winding
        // coastline on land. Use the same macro field and local displacement
        // as inland massifs, then let real water clip its wet side.
        if(!islandTarget || (sizeClass>=2 && !desired.empty())) {
            const auto& p=audit.pieces[coast[(begin+count/2)%coast.size()]];
            const auto& shape=original.shapes.at(p.tile);const auto e=shape.ports.front();
            const int nx=e.dir%2?0:(e.side==1?-1:1),ny=e.dir%2?(e.side==1?-1:1):0;
            const int rx=(std::max)(12,reach+4),ry=(std::max)(12,reach*3/4),width=2*rx+3;
            const auto contour=PlateauContour(rx,ry,1,seed^0x1A51Fu);
            const int cx=p.x+e.x+nx*reach/3,cy=p.y+e.y+ny*reach/3;
            for(int y=-ry;y<=ry;++y)for(int x=-rx;x<=rx;++x)if(contour[x+rx+1+(y+ry+1)*width]) {
                const XY xy{cx+x,cy+y};const int mask=Surface(original,xy,datum);if(mask==1 || mask==3)desired.insert(xy);
            }
        }
        if(bridgeAnchor) {
            desired.clear();const auto& h=*bridgeDirection;
            const int cx=bridgeAnchor->x+h.entryX,cy=bridgeAnchor->y+h.entryY;
            const int reach=variation==0?18:variation==1?15:13,halfWidth=variation==0?9:variation==1?7:6;
            for(int depth=-1;depth<=reach;++depth)for(int lateral=-halfWidth;lateral<=halfWidth;++lateral) {
                const int width=(std::min)({halfWidth,3+depth,reach-depth+1});
                if(std::abs(lateral)>width)continue;
                const int bend=variation?((std::min)(5,(std::max)(0,depth)/2))*(variation==1?1:-1):0;
                const int across=lateral+bend;
                const XY xy{cx-h.dx*depth+h.dy*across,cy-h.dy*depth+h.dx*across};
                const int mask=Surface(original,xy,datum);
                if(mask==1)desired.insert(xy);
                else if(mask==3) {
                    const auto& cell=original.cells.at(xy);const auto* frame=FrameAt(original.shapes.at(cell.tile),cell.sub);
                    if(frame && frame->terrain==14)desired.insert(xy);
                }
            }
        }
        if(desired.size()<35)continue;
        // One plateau follows one connected height field. Small land pockets
        // separated by old cliffs or a narrow bay are independent candidates.
        std::set<XY> remaining=desired;std::vector<XY> largest;int components=0;
        while(!remaining.empty()) {
            std::vector<XY> group{*remaining.begin()};remaining.erase(remaining.begin());++components;
            for(size_t q=0;q<group.size();++q)for(int d=0;d<4;++d) {
                const XY next{group[q].first+DX[d],group[q].second+DY[d]};if(remaining.erase(next))group.push_back(next);
            }
            if(group.size()>largest.size())largest=std::move(group);
        }
        desired=std::set<XY>(largest.begin(),largest.end());if(desired.size()<35)continue;
        int left=desired.begin()->first,right=left,top=desired.begin()->second,bottom=top;
        std::set<XY> edge;
        for(const auto xy:desired) {
            left=(std::min)(left,xy.first);right=(std::max)(right,xy.first);top=(std::min)(top,xy.second);bottom=(std::max)(bottom,xy.second);
            for(int d=0;d<4;++d)if(!desired.count({xy.first+DX[d],xy.second+DY[d]})){edge.insert(xy);break;}
        }
        left-=3;right+=3;top-=3;bottom+=3;
        const int fieldWidth=right-left+1,fieldHeight=bottom-top+1;
        std::vector<uint8_t> surfaces(static_cast<size_t>(fieldWidth)*fieldHeight),wanted(surfaces.size());
        for(int y=top;y<=bottom;++y)for(int x=left;x<=right;++x) {
            const size_t index=x-left+fieldWidth*(y-top);
            int mask=Surface(original,{x,y},datum);
            if(bridgeAnchor && mask==3) {
                const auto& cell=original.cells.at({x,y});const auto* frame=FrameAt(original.shapes.at(cell.tile),cell.sub);
                if(frame && (frame->terrain==9 || frame->terrain==10))mask=2;
            }
            surfaces[index]=static_cast<uint8_t>(mask);wanted[index]=desired.count({x,y})!=0;
        }
        const auto surfaceAt=[&](XY xy) {return xy.first<left || xy.first>right || xy.second<top || xy.second>bottom?0:int(surfaces[xy.first-left+fieldWidth*(xy.second-top)]);};
        const auto wantedAt=[&](XY xy) {return xy.first>=left && xy.first<=right && xy.second>=top && xy.second<=bottom && wanted[xy.first-left+fieldWidth*(xy.second-top)]!=0;};
        std::map<XY,int> distance;std::deque<XY> queue;
        for(const auto xy:edge){distance[xy]=0;queue.push_back(xy);}
        while(!queue.empty()) {
            const auto xy=queue.front();queue.pop_front();const int cost=distance[xy];
            for(int d=0;d<4;++d) {
                const XY next{xy.first+DX[d],xy.second+DY[d]};if(next.first<left || next.first>right || next.second<top || next.second>bottom)continue;
                if(distance.emplace(next,cost+1).second)queue.push_back(next);
            }
        }
        struct Piece {Placement p;int art,in;};std::vector<Piece> path;std::set<XY> occupied;
        int budget=0,totalWork=0,maxDepth=0,loops=0,noRamp=0,badFloor=0,badJoin=0,badAudit=0,badAccess=0,joinCalls=0,duplicates=0;
        int crossed=0,blockedFloor=0,smallFloor=0,maxFloor=0;bool committed=false;
        bool fastPass=false;int dominated=0;
        using SearchState=std::tuple<Key,int,int,int,bool,int>;
        std::map<SearchState,size_t> bestLength;
        auto& closedCandidates=seenCandidates[{coast.front(),variation}];
        std::vector<int8_t> fixedFits(arts.size()*surfaces.size(),-1);
        const auto fixedFit=[&](const Art& a,int x,int y) {
            if(bridgeAnchor && a.shape.tile==bridgeAnchor->tile && (x!=bridgeAnchor->x || y!=bridgeAnchor->y))return false;
            const bool pureBack=islandTarget && a.shape.kind==Kind::Cliff
                && std::all_of(a.shape.ports.begin(),a.shape.ports.end(),[](const Port& port){return port.domain==Domain::Cliff && port.side==2;});
            if(!islandTarget && a.shape.kind==Kind::WaterCliff && a.shape.slot>=23)for(const auto& e:a.shape.ports)if(e.domain==Domain::Shore) {
                const auto end=At({x,y,0,datum,true},e);
                bool shore=surfaceAt({end.x,end.y})==3;
                for(int d=0;d<4;++d)shore|=surfaceAt({end.x+DX[d],end.y+DY[d]})==3;
                if(!shore)return false;
            }
            for(const auto& f:a.shape.frames) {
                const XY xy{x+f.x,y+f.y};const int mask=surfaceAt(xy);
                if(!mask || xy.first<left || xy.first>right || xy.second<top || xy.second>bottom)return false;
                if(bridgeAnchor && bridgeDirection->slot!=2 && bridgeDirection->slot!=5) {
                    if(mask!=1)return false;
                    for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx) {
                        const auto nearby=original.cells.find({xy.first+dx,xy.second+dy});if(nearby==original.cells.end())return false;
                        const auto art=original.shapes.find(nearby->second.tile);
                        if(art!=original.shapes.end() && (art->second.kind==Kind::Water || art->second.kind==Kind::Shore))return false;
                    }
                }
                if(f.z>0 && mask==2)return false;
                if(a.ramp && (mask!=1 || (!islandTarget && shoreFringe.count(xy))))return false;
                if(pureBack && mask==3)return false;
                if(f.z==0 && a.shape.kind==Kind::WaterCliff && a.shape.slot<=22 && mask==1)return false;
                if(f.z==0 && a.shape.kind==Kind::WaterCliff && a.shape.slot<=22 && mask==3) {
                    const auto& c=original.cells.at(xy);const auto* old=FrameAt(original.shapes.at(c.tile),c.sub);
                    if(!old || (old->terrain!=9 && old->terrain!=10))return false;
                }
                if(f.z==0 && a.shape.kind==Kind::Cliff && a.shape.slot<=22 && mask==2)return false;
                if(f.z==0 && a.shape.kind==Kind::Cliff && a.shape.slot<=22 && mask==3) {
                    const auto& c=original.cells.at(xy);const auto* old=FrameAt(original.shapes.at(c.tile),c.sub);
                    if(old && (old->terrain==9 || old->terrain==10))return false;
                }
                if(a.shape.kind==Kind::WaterCliff && a.shape.slot>=23 && ((f.terrain==14 && mask==2) || (f.terrain==10 && mask==1)))return false;
            }
            return true;
        };
        const auto fit=[&](const Art& a,int x,int y) {
            if(x<left || x>right || y<top || y>bottom)return false;
            const size_t index=static_cast<size_t>(&a-arts.data())*surfaces.size()+x-left+fieldWidth*(y-top);
            auto& cached=fixedFits[index];
            if(cached<0)cached=fixedFit(a,x,y)?1:0;
            if(!cached)return false;
            for(const auto& f:a.shape.frames)if(occupied.count({x+f.x,y+f.y}))return false;
            return true;
        };
        const auto portMismatch=[&](const Art& a,int x,int y) {
            int mismatch=0;
            for(const auto& e:a.shape.ports)if(e.domain==Domain::Cliff) {
                const int nx=e.dir%2?0:(e.side==1?-1:1),ny=e.dir%2?(e.side==1?-1:1):0;
                const double px=x+e.x+.5*DX[e.dir],py=y+e.y+.5*DY[e.dir];
                const XY high{static_cast<int>(std::round(px+nx*.75)),static_cast<int>(std::round(py+ny*.75))};
                const XY low{static_cast<int>(std::round(px-nx*.75)),static_cast<int>(std::round(py-ny*.75))};
                mismatch+=!wantedAt(high);mismatch+=wantedAt(low);
            }
            return mismatch;
        };
        const auto submit=[&]()->bool {
            int ramps=0,wet=0,frontWet=0;bool touchesCoast=false,frontRamp=false;std::vector<std::pair<double,double>> polygon;
            std::vector<Placement> placed;std::set<XY> frames;
            for(const auto& p:path) {
                const auto& a=arts[p.art];ramps+=a.ramp;wet+=a.shape.kind==Kind::WaterCliff;
                frontRamp|=a.ramp && RampSide(a)==1;
                frontWet+=a.shape.kind==Kind::WaterCliff && a.shape.slot>=24 && a.shape.slot<=27;
                const auto& e=a.shape.ports[p.in^1];
                polygon.emplace_back(p.p.x+e.x+0.5*DX[e.dir],p.p.y+e.y+0.5*DY[e.dir]);
                for(const auto& f:a.shape.frames){frames.emplace(p.p.x+f.x,p.p.y+f.y);touchesCoast|=Surface(original,{p.p.x+f.x,p.p.y+f.y},datum)==3;}
                for(auto q:a.parts){q.x+=p.p.x;q.y+=p.p.y;q.datum=datum;placed.push_back(q);}
            }
            ++loops;
            if(deduplicate) {
                std::vector<PlacementKey> key;key.reserve(placed.size());
                for(const auto& p:placed)key.emplace_back(p.x,p.y,p.tile,p.datum);
                std::sort(key.begin(),key.end());
                if(!closedCandidates.insert(std::move(key)).second){++duplicates;return false;}
            }
            if((!touchesCoast && !bridgeAnchor) || (islandTarget && (!ramps || !wet || (frontRamp && !frontWet)))){++noRamp;return false;}
            const auto cross=[](const auto& a,const auto& b,const auto& c){return (b.first-a.first)*(c.second-a.second)-(b.second-a.second)*(c.first-a.first);};
            const auto on=[](const auto& a,const auto& b,const auto& c){return c.first>=(std::min)(a.first,b.first) && c.first<=(std::max)(a.first,b.first) && c.second>=(std::min)(a.second,b.second) && c.second<=(std::max)(a.second,b.second);};
            for(size_t i=0;i<polygon.size();++i)for(size_t j=i+2;j<polygon.size();++j) {
                if(i==0 && j+1==polygon.size())continue;
                const auto& a=polygon[i];const auto& b=polygon[(i+1)%polygon.size()];const auto& c=polygon[j];const auto& d=polygon[(j+1)%polygon.size()];
                const double ac=cross(a,b,c),ad=cross(a,b,d),ca=cross(c,d,a),cb=cross(c,d,b);
                if((ac*ad<0 && ca*cb<0) || (!ac && on(a,b,c)) || (!ad && on(a,b,d)) || (!ca && on(c,d,a)) || (!cb && on(c,d,b))){++badFloor;++crossed;return false;}
            }
            std::set<XY> floor;int overlap=0;
            for(int y=top;y<=bottom;++y)for(int x=left;x<=right;++x)if(!frames.count({x,y}) && Inside(polygon,x,y)) {
                const int mask=Surface(original,{x,y},datum);if(mask!=1 && mask!=3){++badFloor;++blockedFloor;return false;}
                floor.emplace(x,y);overlap+=desired.count({x,y})!=0;
            }
            maxFloor=(std::max)(maxFloor,static_cast<int>(floor.size()));
            if(floor.size()<static_cast<size_t>(islandTarget?islandMinimumLand:config_.connectivity?48:24) || overlap*5<static_cast<int>(desired.size())){++badFloor;++smallFloor;return false;}
            auto trial=original;std::set<XY> changed=frames;changed.insert(floor.begin(),floor.end());
            std::set<int> removed;
            for(size_t id=0;id<audit.pieces.size();++id) {
                const auto& p=audit.pieces[id];const auto& s=original.shapes.at(p.tile);
                if(s.kind!=Kind::Shore && !OpenWater(s))continue;
                bool touch=false;for(const auto& f:s.frames)touch|=changed.count({p.x+f.x,p.y+f.y})!=0;
                if(!touch)continue;if(!p.complete)return false;removed.insert(static_cast<int>(id));
                for(const auto& f:s.frames) {
                    const XY xy{p.x+f.x,p.y+f.y};auto c=trial.cells.find(xy);if(c==trial.cells.end())continue;
                    if(c->second.locked)return false;
                    const bool dry=s.kind==Kind::Shore && f.terrain==14;
                    c->second.tile=dry?greenTileIndex_:waterTileIndex_+8+CoordHash(xy.first,xy.second,seed)%5;
                    c->second.sub=c->second.ramp=0;c->second.sand=dry;
                }
            }
            for(const auto xy:floor) {auto& c=trial.cells.at(xy);c.tile=0;c.sub=c.ramp=0;c.level=datum+4;c.sand=false;}
            // Stage the intended levels on temporary plain cells, then let
            // the shared native placement gate own every actual TMP frame.
            for(const auto& p:placed)for(const auto& f:trial.shapes.at(p.tile).frames) {
                auto& c=trial.cells.at({p.x+f.x,p.y+f.y});c.tile=0;c.sub=c.ramp=0;c.level=datum+f.z;c.sand=false;
            }
            for(auto& p:placed)p.tile=VisualVariant(trial,p.tile,p.x,p.y,seed);
            Snapshot stamped;if(!StageReplacement(trial,{},placed,stamped))return false;
            if(!RestoreWetCliffFaces(stamped))return false;
            Audit failedJoin;
            ++joinCalls;
            if((!bridgeAnchor || bridgeDirection->slot==2 || bridgeDirection->slot==5) && !JoinCoast(original,stamped,datum,seed,shoreFringe,!islandTarget && wet?&failedJoin:nullptr,0,bridgeAnchor!=nullptr)){
                if(wet)remember(stamped,failedJoin,placed,floor,datum,seed,ramps);
                ++badJoin;return false;
            }
            auto proof=Check(stamped);
            if(proof.HardErrors()) {
                if(wet)remember(stamped,proof,placed,floor,datum,seed,ramps);
                if(!badAudit)for(const auto& i:proof.issues)if(i.hard)DiagLog("COAST-AUDIT code=%s xy=%d,%d tile=%d other=%d",i.code.c_str(),i.x,i.y,i.tile,i.otherTile);
                ++badAudit;return false;
            }
            if(!commit(stamped,placed,floor,datum,seed,ramps)){
                if(!badAccess)DiagLog("COAST-COMMIT-FAIL reason=%d floor=%zu ramps=%d",commitFailure,floor.size(),ramps);
                ++badAccess;return false;
            }
            DiagLog("COASTAL-PLATEAU coast=%zu selected=%zu walls=%zu land=%zu ramps=%d",coast.size(),count,path.size(),floor.size(),ramps);
            return true;
        };
        bool frontRampSeed=false;
        const auto walk=[&](auto&& self,int winding,int rampCount,int material,int wetCount)->bool {
            ++totalWork;maxDepth=(std::max)(maxDepth,static_cast<int>(path.size()));if(--budget<0)return false;
            const auto& p=path.back();const auto& art=arts[p.art];const auto& e=art.shape.ports[p.in^1];
            const auto at=Across(At(p.p,e));const auto& first=path.front();const auto start=At(first.p,arts[first.art].shape.ports[first.in]);
            const int firstMaterial=CliffMaterial(arts[first.art].shape,arts[first.art].shape.ports[first.in]);
            if(profileDedup && islandTarget && frontRampSeed && variation==5 && path.size()==5
                && std::any_of(path.begin(),path.end(),[&](const Piece& q){return q.p.x==104 && q.p.y==150 && RampSide(arts[q.art])==1;}))
                std::printf("ISLAND-SEED-ENTRY last=%d/%d/%d at=%d,%d start=%d,%d/%d/%d closed=%d\n",art.shape.slot,p.in,e.dir,e.x,e.y,
                    start.x,start.y,start.dir,start.side,KeyOf(at)==KeyOf(start)?1:0);
            if(KeyOf(at)==KeyOf(start) && path.size()>=8 && (!firstMaterial || !material || material==firstMaterial)
                && CompatibleCliffPorts(art.shape,e,arts[first.art].shape,arts[first.art].shape.ports[first.in]) && submit())return true;
            if(path.size()>edge.size()*2+16)return false;
            if(fastPass) {
                const int restriction=art.ramp?1:art.shape.kind==Kind::WaterCliff && art.shape.slot<=22?2:0;
                const SearchState state{KeyOf(at),material,rampCount,restriction,wetCount>0,winding};
                const auto prior=bestLength.find(state);
                if(prior!=bestLength.end() && prior->second<=path.size()){++dominated;return false;}
                bestLength[state]=path.size();
            }
            std::vector<MapGenShorePath::Point> tail;
            double walked=0;
            for(auto prior=path.rbegin();prior!=path.rend() && walked<12;++prior) {
                const auto& shape=arts[prior->art].shape;
                const auto& pi=shape.ports[prior->in];const auto& po=shape.ports[prior->in^1];
                const MapGenShorePath::Point one{prior->p.x+pi.x+.5*DX[pi.dir],prior->p.y+pi.y+.5*DY[pi.dir]};
                const MapGenShorePath::Point two{prior->p.x+po.x+.5*DX[po.dir],prior->p.y+po.y+.5*DY[po.dir]};
                walked+=std::hypot(two.first-one.first,two.second-one.second);tail.push_back(one);
            }
            std::reverse(tail.begin(),tail.end());
            tail.emplace_back(at.x-.5*DX[at.dir],at.y-.5*DY[at.dir]);
            struct Choice {Piece p;int rank,winding;};std::vector<Choice> choices;
            const bool frontRoot=islandTarget && (frontRampSeed || RampSide(arts[first.art])==1
                || (arts[first.art].shape.kind==Kind::WaterCliff && arts[first.art].shape.slot>=24 && arts[first.art].shape.slot<=27));
            const bool hasFrontWet=std::any_of(path.begin(),path.end(),[&](const Piece& prior) {
                const auto& shape=arts[prior.art].shape;
                return shape.kind==Kind::WaterCliff && shape.slot>=24 && shape.slot<=27;
            });
            for(size_t n=0;n<arts.size();++n) {
                const auto& a=arts[n];if(a.ramp && ((!config_.connectivity && !islandTarget) || rampCount>=2))continue;
                for(int in=0;in<2;++in) {
                    const auto& input=a.shape.ports[in];const auto& out=a.shape.ports[in^1];
                    if(input.dir!=at.dir || input.side!=at.side || !CompatibleCliffPorts(art.shape,e,a.shape,input))continue;
                    const bool frontWetPiece=a.shape.kind==Kind::WaterCliff && a.shape.slot>=24 && a.shape.slot<=27;
                    if(frontRoot && !hasFrontWet
                        && (input.side!=1 || out.side!=1 || (a.shape.kind==Kind::WaterCliff && !frontWetPiece)))continue;
                    const int incomingMaterial=CliffMaterial(a.shape,input);
                    if(material && incomingMaterial && material!=incomingMaterial)continue;
                    const int hx=out.dir%2?0:(out.side==1?-1:1),hy=out.dir%2?(out.side==1?-1:1):0;
                    const int nextWinding=DX[out.dir]*hy-DY[out.dir]*hx;
                    if(nextWinding!=winding && !(frontRoot && hasFrontWet)
                        && (!islandTarget || input.side==out.side))continue;
                    const int ax=at.x-input.x,ay=at.y-input.y;if(!fit(a,ax,ay))continue;
                    int mismatch=0;for(const auto& f:a.shape.frames)if(!a.ramp || f.z==0 || f.z==4)mismatch+=wantedAt({ax+f.x,ay+f.y})!=(f.z>0);
                    const auto dist=distance.find({ax+out.x,ay+out.y});if(dist==distance.end())continue;
                    const int contourLimit=islandTarget && (frontRampSeed || RampSide(arts[path.front().art])==1)?6:3;
                    if(dist->second>contourLimit)continue;
                    int rank=mismatch*65+portMismatch(a,ax,ay)*110+dist->second*35+static_cast<int>(CoordHash(ax,ay,seed+a.shape.slot)%15);
                    if(islandTarget) {
                        const auto next=Across(At({ax,ay,0,datum,true},out));
                        const int close=std::abs(next.x-start.x)+std::abs(next.y-start.y);
                        rank+=(std::min)(100,close)*(frontRoot?8:24);
                        if(!wetCount && a.shape.kind==Kind::WaterCliff && a.shape.slot<=22)rank-=350;
                        if(frontRoot && frontWetPiece)rank-=4000;
                        for(const auto& port:a.shape.ports)if(port.domain==Domain::Shore && !portMap.count(KeyOf(Across(At({ax,ay,0,datum,true},port)))))rank+=180;
                    }
                    int straight=0;
                    for(auto prior=path.rbegin();prior!=path.rend();++prior) {
                        const auto& shape=arts[prior->art].shape;
                        if(shape.ports[prior->in^1].dir!=out.dir)break;
                        ++straight;
                    }
                    if(straight>=2)rank+=(islandTarget?70:35)*straight*straight;
                    tail.emplace_back(ax+out.x+.5*DX[out.dir],ay+out.y+.5*DY[out.dir]);
                    const auto tailStyle=MapGenPathStyle::TailNativeMeasure(tail,directionCatalogue);
                    rank+=static_cast<int>((bridgeAnchor?tailStyle.headingPenalty:tailStyle.penalty)*240);tail.pop_back();
                    if(a.ramp) {
                        rank+=rampCount?400:-400;
                        const int side=RampSide(a);
                        if(islandTarget && side)rank+=side==preferredIslandRampSide?-250:250;
                    }
                    const auto family=[](const Art& item) {
                        int slot=item.shape.slot;
                        if(item.ramp)return 200+slot;
                        if(item.shape.kind==Kind::WaterCliff && slot>=23)return 100+slot;
                        if(slot==4)return 3;
                        for(int first:{5,9,12,15,23,35})if(slot>=first && slot<=first+2)return first;
                        if(slot==20)return 19;return slot;
                    };
                    const int currentFamily=family(a);int repeated=0;
                    for(auto prior=path.rbegin();prior!=path.rend() && family(arts[prior->art])==currentFamily;++prior)++repeated;
                    rank+=repeated*repeated*70;
                    if(path.size()>=3 && currentFamily==family(arts[path[path.size()-2].art])
                        && family(art)==family(arts[path[path.size()-3].art]))rank+=200;
                    choices.push_back({{{ax,ay,0,datum,true},static_cast<int>(n),in},rank,nextWinding});
                }
            }
            std::sort(choices.begin(),choices.end(),[](const Choice& a,const Choice& b){return a.rank<b.rank;});
            if(profileDedup && islandTarget && frontRampSeed && variation==5 && path.size()==5
                && std::any_of(path.begin(),path.end(),[&](const Piece& q){return q.p.x==104 && q.p.y==150 && RampSide(arts[q.art])==1;}))
                std::printf("ISLAND-SEED-CHOICES count=%zu\n",choices.size());
            for(const auto& c:choices) {
                const auto& a=arts[c.p.art];for(const auto& f:a.shape.frames)occupied.emplace(c.p.p.x+f.x,c.p.p.y+f.y);
                const auto& out=a.shape.ports[c.p.in^1];const int outgoingMaterial=CliffMaterial(a.shape,out);
                path.push_back(c.p);if(self(self,c.winding,rampCount+a.ramp,out.side==2?0:outgoingMaterial?outgoingMaterial:material,
                    wetCount+(a.shape.kind==Kind::WaterCliff)))return true;
                path.pop_back();for(const auto& f:a.shape.frames)occupied.erase({c.p.p.x+f.x,c.p.p.y+f.y});
                if(budget<0)break;
            }
            return false;
        };
        struct Root {Piece p;int rank;};std::vector<Root> roots;
        using RootKey=std::tuple<int,int,int,std::vector<int>>;
        std::set<RootKey> rootKeys;
        const auto rootShapeKey=[&](int artIndex) {
            const auto& art=arts[artIndex];const auto& shape=art.shape;
            std::vector<int> key{static_cast<int>(shape.kind),shape.slot,shape.width,shape.height,art.ramp?1:0,
                static_cast<int>(shape.frames.size()),static_cast<int>(shape.ports.size())};
            for(const auto& frame:shape.frames) {
                key.push_back(frame.x);key.push_back(frame.y);key.push_back(frame.sub);key.push_back(frame.z);
                key.push_back(frame.ramp);key.push_back(frame.terrain);
            }
            for(const auto& port:shape.ports) {
                key.push_back(port.x);key.push_back(port.y);key.push_back(port.dir);key.push_back(port.side);
                key.push_back(port.datum);key.push_back(static_cast<int>(port.domain));
            }
            return key;
        };
        const auto addRoot=[&](Piece piece,int rank) {
            const RootKey key{piece.p.x,piece.p.y,piece.in,rootShapeKey(piece.art)};
            if(rootKeys.insert(key).second)roots.push_back({piece,rank});
        };
        if(bridgeAnchor && fit(arts[bridgeRoot],bridgeAnchor->x,bridgeAnchor->y))
            for(int in=0;in<2;++in)addRoot({{bridgeAnchor->x,bridgeAnchor->y,0,datum,true},static_cast<int>(bridgeRoot),in},-100000);
        std::set<XY> origins;origins.emplace(audit.pieces[coast[begin]].x,audit.pieces[coast[begin]].y);
        std::set<size_t> sections;
        for(size_t step=0;step<count;++step) {
            const auto& p=audit.pieces[coast[(begin+step)%coast.size()]];const auto& s=original.shapes.at(p.tile);
            if(std::any_of(s.ports.begin(),s.ports.end(),[](const Port& e){return e.side==1;}) && sections.insert(step*8/count).second)origins.emplace(p.x,p.y);
        }
        if(islandTarget && !bridgeAnchor) {
            std::vector<XY> rampOrigins(edge.begin(),edge.end());
            std::sort(rampOrigins.begin(),rampOrigins.end(),[&](XY a,XY b){return CoordHash(a.first,a.second,seed)<CoordHash(b.first,b.second,seed);});
            if(rampOrigins.size()>16)rampOrigins.resize(16);
            for(const auto origin:rampOrigins)for(int y=origin.second-5;y<=origin.second+1;++y)for(int x=origin.first-5;x<=origin.first+1;++x)for(size_t n=0;n<arts.size();++n) {
                const auto& a=arts[n];if(!a.ramp || !fit(a,x,y))continue;
                int mismatch=0;bool high=false;
                for(const auto& f:a.shape.frames)if(f.z==0 || f.z==4) {
                    mismatch+=wantedAt({x+f.x,y+f.y})!=(f.z>0);high|=f.z==4 && wantedAt({x+f.x,y+f.y});
                }
                if(!high)continue;
                for(int in=0;in<2;++in) {
                    const auto& out=a.shape.ports[in^1];const auto dist=distance.find({x+out.x,y+out.y});
                    const int contourLimit=RampSide(a)==1?6:3;
                    if(dist==distance.end() || dist->second>contourLimit)continue;
                    addRoot({{x,y,0,datum,true},static_cast<int>(n),in},mismatch*65+portMismatch(a,x,y)*110+dist->second*35+static_cast<int>(CoordHash(x,y,seed+in+a.shape.slot)%31));
                }
            }
        }
        if(!bridgeAnchor)for(const auto origin:origins)for(int y=origin.second-2;y<=origin.second+3;++y)for(int x=origin.first-2;x<=origin.first+3;++x)for(size_t n=0;n<arts.size();++n) {
            const auto& a=arts[n];const bool back=a.shape.kind==Kind::Cliff && std::all_of(a.shape.ports.begin(),a.shape.ports.end(),[](const Port& e){return e.side==2;});
            const bool frontTransition=a.shape.kind==Kind::WaterCliff && a.shape.slot>=24 && a.shape.slot<=27;
            if(a.ramp || (!back && !frontTransition && (a.shape.kind!=Kind::WaterCliff || a.shape.slot>22)) || !fit(a,x,y))continue;
            if(!std::any_of(a.shape.frames.begin(),a.shape.frames.end(),[&](const Frame& f){return f.z==4 && wantedAt({x+f.x,y+f.y});}))continue;
            for(int in=0;in<2;++in) {
                int mismatch=0;for(const auto& f:a.shape.frames)mismatch+=wantedAt({x+f.x,y+f.y})!=(f.z>0);
                addRoot({{x,y,0,datum,true},static_cast<int>(n),in},mismatch*20+portMismatch(a,x,y)*110+(a.shape.slot==5 || a.shape.slot==15?0:30)+static_cast<int>(CoordHash(x,y,seed+in+a.shape.slot)%31));
            }
        }
        std::sort(roots.begin(),roots.end(),[](const Root& a,const Root& b){
            return std::tie(a.rank,a.p.p.x,a.p.p.y,a.p.art,a.p.in)<std::tie(b.rank,b.p.p.x,b.p.p.y,b.p.art,b.p.in);
        });
        ++attempts;
        std::vector<size_t> selectedRoots;
        if(islandTarget) {
            std::vector<size_t> frontRamps,backRamps,otherRamps,frontTransitions,cliffRoots;
            for(size_t i=0;i<roots.size();++i) {
                const auto& art=arts[roots[i].p.art];
                if(art.shape.kind==Kind::WaterCliff && art.shape.slot>=24 && art.shape.slot<=27) {
                    frontTransitions.push_back(i);continue;
                }
                if(!art.ramp){cliffRoots.push_back(i);continue;}
                const int side=RampSide(art);
                if(side==1)frontRamps.push_back(i);
                else if(side==2)backRamps.push_back(i);
                else otherRamps.push_back(i);
            }
            size_t front=0,back=0;
            size_t transition=0;
            for(int slot=0;slot<16;++slot) {
                const auto appendRamp=[&](int side) {
                    auto& candidates=side==1?frontRamps:backRamps;
                    auto& next=side==1?front:back;
                    if(next<candidates.size())selectedRoots.push_back(candidates[next++]);
                };
                if(preferredIslandRampSide==1)appendRamp(1);
                else appendRamp(2);
                if(transition<frontTransitions.size())selectedRoots.push_back(frontTransitions[transition++]);
                if(preferredIslandRampSide==1)appendRamp(2);
                else appendRamp(1);
                if(front>=frontRamps.size() && back>=backRamps.size())break;
            }
            for(size_t i=0;i<(std::min)(size_t(8),otherRamps.size());++i)selectedRoots.push_back(otherRamps[i]);
            for(size_t i=0;i<(std::min)(size_t(16),cliffRoots.size());++i)selectedRoots.push_back(cliffRoots[i]);
        } else {
            for(size_t i=0;i<(std::min)(size_t(16),roots.size());++i)selectedRoots.push_back(i);
        }
        struct FrontSeed {std::vector<Piece> path;int rank=0;int cliffLength=0;};
        const auto frontSeeds=[&](const Root& root) {
            std::vector<FrontSeed> result;
            if(!islandTarget || !arts[root.p.art].ramp || RampSide(arts[root.p.art])!=1)return result;
            struct SideSeed {std::vector<Piece> cliffs;Piece transition;int rank=0;int depth=0;};
            const auto occupy=[&](const Piece& piece,bool add) {
                for(const auto& frame:arts[piece.art].shape.frames) {
                    const XY cell{piece.p.x+frame.x,piece.p.y+frame.y};
                    if(add)occupied.insert(cell);else occupied.erase(cell);
                }
            };
            const auto nativeCliff=[](const Art& art) {
                return art.shape.kind==Kind::Cliff && art.shape.ports.size()==2
                    && art.shape.ports[0].domain==Domain::Cliff && art.shape.ports[1].domain==Domain::Cliff;
            };
            const auto nativeTransition=[](const Art& art) {
                return art.shape.kind==Kind::WaterCliff && art.shape.slot>=23 && art.shape.slot<=28
                    && art.shape.ports.size()>=3 && art.shape.ports[0].domain==Domain::Cliff
                    && art.shape.ports[1].domain==Domain::Cliff;
            };
            const auto& ramp=arts[root.p.art];
            const auto sideSeeds=[&](int rampPort,bool left) {
                std::vector<SideSeed> found,dryEnds;
                struct State {std::vector<Piece> cliffs;int rank=0;};
                std::vector<State> frontier;
                const auto rootTarget=Across(At(root.p.p,ramp.shape.ports[rampPort]));
                std::set<std::tuple<int,int,int,int>> seenCliffs;
                for(size_t n=0;n<arts.size();++n)if(nativeCliff(arts[n]))for(int connection=0;connection<2;++connection) {
                    const auto& item=arts[n];const auto& port=item.shape.ports[connection];
                    if(port.dir!=rootTarget.dir || port.side!=rootTarget.side
                        || !CompatibleCliffPorts(ramp.shape,ramp.shape.ports[rampPort],item.shape,port))continue;
                    const int x=rootTarget.x-port.x,y=rootTarget.y-port.y;if(!fit(item,x,y))continue;
                    Piece piece{{x,y,0,datum,true},static_cast<int>(n),left?connection^1:connection};
                    const auto key=std::make_tuple(x,y,item.shape.slot,piece.in);
                    if(!seenCliffs.insert(key).second)continue;
                    frontier.push_back({{piece},portMismatch(item,x,y)*110
                        +static_cast<int>(CoordHash(x,y,seed+item.shape.slot)%31)});
                }
                const int maximumCliffs=(std::min)(16,(std::max)(6,static_cast<int>(edge.size()/3)));
                for(int depth=1;depth<=maximumCliffs && !frontier.empty();++depth) {
                    std::sort(frontier.begin(),frontier.end(),[](const State& a,const State& b){return a.rank<b.rank;});
                    if(frontier.size()>24)frontier.resize(24);
                    std::vector<State> nextFrontier;
                    std::set<std::vector<std::tuple<int,int,int,int>>> seenPaths;
                    for(const auto& state:frontier) {
                        for(const auto& cliff:state.cliffs)occupy(cliff,true);
                        const auto& outer=state.cliffs.back();const auto& outerShape=arts[outer.art].shape;
                        const int openIndex=left?outer.in:(outer.in^1);
                        const auto& open=outerShape.ports[openIndex];const auto target=Across(At(outer.p,open));
                        dryEnds.push_back({state.cliffs,Piece{{},-1,0},state.rank-depth*45,depth});
                        for(size_t n=0;n<arts.size();++n)if(nativeTransition(arts[n])) {
                            const auto& wet=arts[n];
                            for(size_t connector=0;connector<wet.shape.ports.size();++connector) {
                                const auto& port=wet.shape.ports[connector];if(port.domain!=Domain::Cliff)continue;
                                if(port.dir!=target.dir || port.side!=target.side
                                    || !CompatibleCliffPorts(outerShape,open,wet.shape,port))continue;
                                const int x=target.x-port.x,y=target.y-port.y;if(!fit(wet,x,y))continue;
                                const Piece transition{{x,y,0,datum,true},static_cast<int>(n),left?static_cast<int>(connector)^1:static_cast<int>(connector)};
                                occupy(transition,true);
                                bool extendable=false;
                                const auto& exit=wet.shape.ports[transition.in^1];const auto nextAt=Across(At(transition.p,exit));
                                for(const auto& next:arts)if((nativeCliff(next) || nativeTransition(next)))
                                    for(size_t nextPortIndex=0;nextPortIndex<next.shape.ports.size();++nextPortIndex) {
                                        const auto& nextPort=next.shape.ports[nextPortIndex];
                                        if(nextPort.domain!=Domain::Cliff || nextPort.dir!=nextAt.dir || nextPort.side!=nextAt.side
                                            || !CompatibleCliffPorts(wet.shape,exit,next.shape,nextPort))continue;
                                        const int nextX=nextAt.x-nextPort.x,nextY=nextAt.y-nextPort.y;
                                        if(fit(next,nextX,nextY))extendable=true;
                                    }
                                occupy(transition,false);
                                if(extendable)found.push_back({state.cliffs,transition,state.rank
                                    +portMismatch(wet,x,y)*110+static_cast<int>(CoordHash(x,y,seed+wet.shape.slot)%31)-depth*45,depth});
                            }
                        }
                        if(depth<maximumCliffs)for(size_t n=0;n<arts.size();++n)if(nativeCliff(arts[n]))
                            for(int connection=0;connection<2;++connection) {
                                const auto& item=arts[n];const auto& port=item.shape.ports[connection];
                                if(port.dir!=target.dir || port.side!=target.side
                                    || !CompatibleCliffPorts(outerShape,open,item.shape,port))continue;
                                const int x=target.x-port.x,y=target.y-port.y;if(!fit(item,x,y))continue;
                                Piece piece{{x,y,0,datum,true},static_cast<int>(n),left?connection^1:connection};
                                auto cliffs=state.cliffs;cliffs.push_back(piece);
                                std::vector<std::tuple<int,int,int,int>> key;
                                for(const auto& part:cliffs)key.emplace_back(part.p.x,part.p.y,arts[part.art].shape.slot,part.in);
                                if(!seenPaths.insert(std::move(key)).second)continue;
                                nextFrontier.push_back({std::move(cliffs),state.rank+portMismatch(item,x,y)*110
                                    +static_cast<int>(CoordHash(x,y,seed+item.shape.slot)%31)-depth*45});
                            }
                        for(const auto& cliff:state.cliffs)occupy(cliff,false);
                    }
                    std::sort(nextFrontier.begin(),nextFrontier.end(),[](const State& a,const State& b){return a.rank<b.rank;});
                    if(nextFrontier.size()>24)nextFrontier.resize(24);frontier=std::move(nextFrontier);
                }
                const auto selectByDepth=[&](std::vector<SideSeed>& options) {
                    std::sort(options.begin(),options.end(),[](const SideSeed& a,const SideSeed& b){return a.rank<b.rank;});
                    std::vector<SideSeed> selected;
                    for(int depth=1;depth<=maximumCliffs;++depth) {
                        int count=0;
                        for(const auto& option:options)if(option.depth==depth && count++<4)selected.push_back(option);
                    }
                    return selected;
                };
                return std::make_pair(selectByDepth(dryEnds),selectByDepth(found));
            };
            const auto leftCandidates=sideSeeds(root.p.in,true);
            const auto rightCandidates=sideSeeds(root.p.in^1,false);
            const auto& leftDryOptions=leftCandidates.first;const auto& leftOptions=leftCandidates.second;
            const auto& rightDryOptions=rightCandidates.first;const auto& rightOptions=rightCandidates.second;
            std::set<std::vector<PlacementKey>> seen;
            std::map<int,int> countByLength;
            const auto addPrefix=[&](const SideSeed& left,bool leftWet,const SideSeed& right,bool rightWet) {
                if(!leftWet && !rightWet)return;
                if(left.depth+right.depth<(leftWet?0:1)+(rightWet?0:1))return;
                std::vector<Piece> addedLeft,addedRight;bool leftWetAdded=false,rightWetAdded=false;
                bool fits=true;
                for(const auto& piece:left.cliffs) {
                    if(!fit(arts[piece.art],piece.p.x,piece.p.y)){fits=false;break;}
                    occupy(piece,true);addedLeft.push_back(piece);
                }
                if(fits && leftWet) {
                    if(!fit(arts[left.transition.art],left.transition.p.x,left.transition.p.y))fits=false;
                    else {occupy(left.transition,true);leftWetAdded=true;}
                }
                if(fits)for(const auto& piece:right.cliffs) {
                    if(!fit(arts[piece.art],piece.p.x,piece.p.y)){fits=false;break;}
                    occupy(piece,true);addedRight.push_back(piece);
                }
                if(fits && rightWet) {
                    if(!fit(arts[right.transition.art],right.transition.p.x,right.transition.p.y))fits=false;
                    else {occupy(right.transition,true);rightWetAdded=true;}
                }
                if(fits) {
                    std::vector<Piece> prefix;
                    if(leftWet)prefix.push_back(left.transition);
                    for(auto it=left.cliffs.rbegin();it!=left.cliffs.rend();++it)prefix.push_back(*it);
                    prefix.push_back(root.p);for(const auto& piece:right.cliffs)prefix.push_back(piece);
                    if(rightWet)prefix.push_back(right.transition);
                    const auto start=At(prefix.front().p,arts[prefix.front().art].shape.ports[prefix.front().in]);
                    const auto finish=Across(At(prefix.back().p,arts[prefix.back().art].shape.ports[prefix.back().in^1]));
                    if(KeyOf(start)!=KeyOf(finish)) {
                        std::vector<PlacementKey> key;
                        for(const auto& piece:prefix)for(auto part:arts[piece.art].parts) {
                            part.x+=piece.p.x;part.y+=piece.p.y;part.datum=datum;key.emplace_back(part.x,part.y,part.tile,part.datum);
                        }
                        std::sort(key.begin(),key.end());const int length=left.depth+right.depth;
                        if(seen.insert(key).second && countByLength[length]<3) {
                            ++countByLength[length];result.push_back({std::move(prefix),left.rank+right.rank+(leftWet&&rightWet?250:0),length});
                        }
                    }
                }
                if(rightWetAdded)occupy(right.transition,false);
                for(const auto& piece:addedRight)occupy(piece,false);
                if(leftWetAdded)occupy(left.transition,false);
                for(const auto& piece:addedLeft)occupy(piece,false);
            };
            for(const auto& left:leftOptions)for(const auto& right:rightDryOptions)addPrefix(left,true,right,false);
            for(const auto& left:leftDryOptions)for(const auto& right:rightOptions)addPrefix(left,false,right,true);
            for(const auto& left:leftOptions)for(const auto& right:rightOptions)addPrefix(left,true,right,true);
            std::map<int,FrontSeed> byLength;
            for(auto& candidate:result) {
                const auto found=byLength.find(candidate.cliffLength);
                if(found==byLength.end() || candidate.rank<found->second.rank)byLength[candidate.cliffLength]=std::move(candidate);
            }
            std::vector<FrontSeed> distinct;for(auto& entry:byLength)distinct.push_back(std::move(entry.second));
            if(distinct.size()<=3)return distinct;
            std::vector<FrontSeed> balanced;
            for(const size_t index:{size_t(0),distinct.size()/2,distinct.size()-1})balanced.push_back(std::move(distinct[index]));
            return balanced;
        };
        for(size_t i=0;i<selectedRoots.size() && !committed;++i) {
            const auto& root=roots[selectedRoots[i]];const auto& a=arts[root.p.art];
            const int priorLoops=loops,priorJoin=badJoin,priorAudit=badAudit,priorAccess=badAccess;
            fastPass=searchPhase==0;bestLength.clear();
            const auto rootKey=std::make_tuple(coast.front(),variation,selectedRoots[i]);
            const int allowance=static_cast<int>(2000+edge.size()*10)-fastSpent[rootKey];
            const int phaseBudget=fastPass?(std::min)(allowance,600):allowance;
            occupied.clear();for(const auto& f:a.shape.frames)occupied.emplace(root.p.p.x+f.x,root.p.p.y+f.y);
            auto starts=(a.ramp && RampSide(a)==1)?frontSeeds(root):std::vector<FrontSeed>{};
            if(islandTarget && a.ramp && RampSide(a)==1)
                starts.push_back({{root.p},root.rank+1000});
            if(starts.empty())starts.push_back({{root.p},root.rank});
            wchar_t stepDirectory[32768]={};
            static bool capturedIslandSteps=false;
            if(islandTarget && !capturedIslandSteps
                && GetEnvironmentVariableW(L"RMG_CAPTURE_ISLAND_STEPS",stepDirectory,static_cast<DWORD>(std::size(stepDirectory)))>0
                && starts.front().path.size()>1 && std::any_of(starts.front().path.begin(),starts.front().path.end(),[&](const Piece& q) {
                    const auto& shape=arts[q.art].shape;return shape.kind==Kind::WaterCliff && shape.slot>=23 && shape.slot<=28;
                })) {
                const auto capture=[&](const std::vector<Piece>& stage,int number) {
                    auto trial=beforeIsland?*beforeIsland:original;std::vector<Placement> placed;
                    std::set<XY> changed;std::map<XY,int> intendedLevels;
                    for(const auto& piece:stage) {
                        const auto& item=arts[piece.art];
                        for(const auto& frame:item.shape.frames) {
                            const XY at{piece.p.x+frame.x,piece.p.y+frame.y};changed.insert(at);intendedLevels[at]=datum+frame.z;
                        }
                        for(auto part:item.parts) {part.x+=piece.p.x;part.y+=piece.p.y;part.datum=datum;placed.push_back(part);}
                    }
                    std::vector<Placement> removed;std::vector<int> removedIds;std::set<XY> fragments;
                    const auto initial=beforeIsland?Check(*beforeIsland):Check(original);
                    for(size_t id=0;id<initial.pieces.size();++id) {
                        const auto& p=initial.pieces[id];
                        const auto& shape=trial.shapes.at(p.tile);
                        if(shape.kind!=Kind::Shore && !OpenWater(shape))continue;
                        bool touched=false;for(const auto& frame:shape.frames)touched|=changed.count({p.x+frame.x,p.y+frame.y})!=0;
                        if(!touched)continue;
                        if(p.complete) {removed.push_back({p.x,p.y,p.tile,p.datum,true});removedIds.push_back(static_cast<int>(id));}
                        else for(const auto& frame:shape.frames) {
                            const XY at{p.x+frame.x,p.y+frame.y};
                            const auto cell=trial.cells.find(at);
                            if(cell!=trial.cells.end() && cell->second.tile==p.tile && cell->second.sub==frame.sub)fragments.insert(at);
                        }
                    }
                    Snapshot cleared;if(!StageReplacement(trial,removed,{},cleared))return false;
                    for(const auto at:fragments) {
                        auto& cell=cleared.cells.at(at);cell.tile=greenTileIndex_;cell.sub=cell.ramp=0;cell.level=datum;cell.sand=true;
                    }
                    for(int id:removedIds) {
                        const auto& p=initial.pieces[id];const auto& shape=trial.shapes.at(p.tile);
                        for(const auto& frame:shape.frames) {
                            const XY at{p.x+frame.x,p.y+frame.y};auto& cell=cleared.cells.at(at);
                            const bool dry=shape.kind==Kind::Shore && frame.terrain==14;
                            cell.tile=dry?greenTileIndex_:waterTileIndex_+8+CoordHash(at.first,at.second,seed)%5;
                            cell.sub=cell.ramp=0;cell.sand=dry;
                        }
                    }
                    for(const auto& entry:intendedLevels) {
                        auto& cell=cleared.cells.at(entry.first);cell.tile=0;cell.sub=cell.ramp=0;cell.level=entry.second;cell.sand=false;
                    }
                    Snapshot staged;if(!StageReplacement(cleared,{},placed,staged)) {std::printf("ISLAND-STEP-%d stage-reject pieces=%zu\n",number,placed.size());return false;}
                    std::printf("ISLAND-STEP-%d PIECES",number);
                    for(const auto& piece:stage) {
                        const auto& art=arts[piece.art];std::printf(" [%s%d@%d,%d in%d]",
                            art.shape.kind==Kind::WaterCliff?"WC":art.shape.kind==Kind::Cliff?"C":"R",
                            art.shape.slot,piece.p.x,piece.p.y,piece.in);
                    }
                    std::printf("\n");
                    auto merged=trial;for(const auto& entry:staged.cells)merged.cells.at(entry.first)=entry.second;
                    wchar_t path[32768]={};swprintf_s(path,L"MapGenerator\\Release\\IslandSlopeBalance\\frozen-v1\\island-step-%d.state",number);
                    FILE* out=nullptr;const errno_t openError=_wfopen_s(&out,path,L"wt");
                    if(openError || !out){std::printf("ISLAND-STEP-%d open-reject=%d path=%ls\n",number,static_cast<int>(openError),path);return false;}
                    fwprintf(out,L"%d %d %d\n",size_.mapWidth,size_.mapHeight,baseLevel_);
                    for(const auto& entry:merged.cells) {
                        const auto& cell=entry.second;const auto xy=entry.first;
                        fwprintf(out,L"%d %d %d %d %d %d %d 0 %d %d\n",xy.first,xy.second,cell.tile,cell.sub,
                            cell.level,cell.ramp,cell.locked?1:0,cell.overlay,cell.overlayData);
                    }
                    const bool saved=ferror(out)==0;fclose(out);if(!saved)std::printf("ISLAND-STEP-%d write-reject\n",number);return saved;
                };
                const auto& preview=starts.front().path;size_t rampIndex=0;
                while(rampIndex<preview.size() && !arts[preview[rampIndex].art].ramp)++rampIndex;
                if(rampIndex<preview.size()) {
                    std::vector<Piece> first{preview[rampIndex]};const bool firstSaved=capture(first,1);
                    std::vector<Piece> second=first;
                    for(size_t distance=1;distance<preview.size();++distance) {
                        if(rampIndex>=distance && arts[preview[rampIndex-distance].art].shape.kind==Kind::Cliff) {
                            second.insert(second.begin(),preview[rampIndex-distance]);break;
                        }
                    }
                    for(size_t index=rampIndex+1;index<preview.size();++index)
                        if(arts[preview[index].art].shape.kind==Kind::Cliff) {second.push_back(preview[index]);break;}
                    const bool secondSaved=capture(second,2),thirdSaved=capture(preview,3);
                    std::printf("ISLAND-STEPS ramp=%d cliffs=%d transitions=%d cliff-seed=%zu complete-seed=%zu\n",
                        firstSaved?1:0,secondSaved?1:0,thirdSaved?1:0,second.size(),preview.size());
                    capturedIslandSteps=true;
                }
            }
            int spent=0;
            for(size_t seedIndex=0;seedIndex<starts.size() && !committed;++seedIndex) {
                const int remaining=phaseBudget-spent;if(remaining<=0)break;
                budget=remaining/static_cast<int>(starts.size()-seedIndex);
                const int initialBudget=budget;
                path=starts[seedIndex].path;occupied.clear();frontRampSeed=false;
                int rampCount=0,wetCount=0,material=0,winding=0;
                for(size_t n=0;n<path.size();++n) {
                    const auto& piece=path[n];const auto& item=arts[piece.art];
                    const auto& input=item.shape.ports[piece.in];const auto& output=item.shape.ports[piece.in^1];
                    for(const auto& f:item.shape.frames)occupied.emplace(piece.p.x+f.x,piece.p.y+f.y);
                    rampCount+=item.ramp;wetCount+=item.shape.kind==Kind::WaterCliff;
                    frontRampSeed|=item.ramp && RampSide(item)==1;
                    if(!n)material=CliffMaterial(item.shape,input);
                    const int outgoingMaterial=CliffMaterial(item.shape,output);
                    material=output.side==2?0:outgoingMaterial?outgoingMaterial:material;
                    const int hx=output.dir%2?0:(output.side==1?-1:1),hy=output.dir%2?(output.side==1?-1:1):0;
                    winding=DX[output.dir]*hy-DY[output.dir]*hx;
                }
                if(walk(walk,winding,rampCount,material,wetCount)){committed=true;++built;break;}
                spent+=initialBudget-budget;
            }
            if(fastPass)fastSpent[rootKey]=(std::min)(allowance,spent);
            if(profileDedup && islandTarget && (a.ramp || (a.shape.kind==Kind::WaterCliff && a.shape.slot>=24 && a.shape.slot<=27)))
                std::printf("ISLAND-ROOT kind=%d side=%d slot=%d xy=%d,%d seeds=%zu seed-pieces=%zu phase=%d variation=%d work=%d loops=%d join=%d audit=%d access=%d\n",
                    static_cast<int>(a.shape.kind),RampSide(a),a.shape.slot,root.p.p.x,root.p.p.y,starts.size(),starts.front().path.size(),searchPhase,variation,
                    spent,loops-priorLoops,badJoin-priorJoin,badAudit-priorAudit,badAccess-priorAccess);
        }
        DiagLog("COASTAL-SEARCH desired=%zu components=%d edge=%zu roots=%zu work=%d depth=%d loops=%d no-ramp=%d floor=%d cross=%d blocked=%d small=%d max-area=%d join=%d audit=%d access=%d committed=%d",
            desired.size(),components,edge.size(),roots.size(),totalWork,maxDepth,loops,noRamp,badFloor,crossed,blockedFloor,smallFloor,maxFloor,badJoin,badAudit,badAccess,committed?1:0);
        if(profileDedup)std::printf("COAST-DEDUP island=%d phase=%d variation=%d work=%d dominated=%d submits=%d duplicates=%d joins=%d committed=%d\n",islandTarget?1:0,searchPhase,variation,totalWork,dominated,loops,duplicates,joinCalls,committed?1:0);
        if(committed) {
            // A new snapshot is necessary before another coastal transaction.
            // Independent subsequent calls can continue along the same coast.
            return built+(quota>built?BuildCoastalCliffs(quota-built,islandX,islandY,islandMinimumLand,beforeIsland):0);
        }
    }
    if(!islandTarget && deferred.score<1000000 && RepairCoastJoints(deferred.scene)
        && commit(deferred.scene,deferred.placed,deferred.floor,deferred.datum,deferred.seed,deferred.ramps)) {
        DiagLog("COASTAL-DEFERRED repaired score=%d",deferred.score);
        return 1+(quota>1?BuildCoastalCliffs(quota-1):0);
    }
    DiagLog("COASTAL-CLIFFS built=%d attempts=%d",built,attempts);return built;
}

bool RandomMapGenerator::GenerateCoastalSea()
{
    const int land=static_cast<int>(config_.landType),water=waterAmount_;
    if((land!=3 && land!=4) || water<70)return false;
    struct Saved {MapCell* c;MapCell value;WorkCell work;};std::vector<Saved> cells;
    int minU=10000,maxU=-10000,minV=10000,maxV=-10000;
    CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(auto* c=it.Next()) {
        const int x=c->MapCoords&0xffff,y=static_cast<uint32_t>(c->MapCoords)>>16;
        minU=(std::min)(minU,x-y);maxU=(std::max)(maxU,x-y);minV=(std::min)(minV,x+y);maxV=(std::max)(maxV,x+y);
        cells.push_back({c,*c,WorkAt(x,y)});
    }
    const auto original=CaptureTerrainConnections();
    const auto originalDecor=decorativeTerrain_;
    const auto originalLakes=naturalLakeCodes_;
    // Optional immutable checkpoints separate raw lake growth, shoreline
    // stamping and shore recovery when diagnosing a rejected sea outline.
    wchar_t seaCapture[32768]={};
    const bool captureSea=GetEnvironmentVariableW(L"RMG_CAPTURE_SEA_STAGES",seaCapture,static_cast<DWORD>(std::size(seaCapture)))>0;
    const auto saveSeaStage=[&](const char* stage,int attempt,const Snapshot* staged=nullptr) {
        if(!captureSea)return;
        CreateDirectoryW(seaCapture,nullptr);
        const std::string label=std::to_string(attempt)+"-"+stage;
        const std::wstring path=std::wstring(seaCapture)+L"/"+std::wstring(label.begin(),label.end())+L".state";
        if(GetFileAttributesW(path.c_str())!=INVALID_FILE_ATTRIBUTES)return;
        const auto live=staged?Snapshot{}:CaptureTerrainConnections();const auto& scene=staged?*staged:live;
        std::ofstream out(path.c_str());out<<size_.mapWidth<<' '<<size_.mapHeight<<' '<<baseLevel_<<'\n';
        for(const auto& e:scene.cells) {
            const auto& c=e.second;const auto at=e.first;const int mark=at.first+size_.workSide*at.second;
            out<<at.first<<' '<<at.second<<' '<<c.tile<<' '<<c.sub<<' '<<c.level<<' '<<c.ramp<<' '<<c.locked<<' '
                <<(decorativeTerrain_.empty()?0:int(decorativeTerrain_[mark]))<<' '<<c.overlay<<' '<<c.overlayData<<'\n';
        }
    };
    saveSeaStage("original-rivers",-1,&original);
    const auto random=rng_;const int oldUsed=usedWaterCells_,seaCode=genCode_;const unsigned salt=config_.mapRngSeed^0x5EA100u;
    const int seaSide=CoordHash(land,globalOptions_.seed04C,salt)%4;
    const int layout=CoordHash(land,globalOptions_.seed04C,salt^0xA21u)%4;
    const std::vector<std::pair<double,double>> seeds=layout==1?std::vector<std::pair<double,double>>{{-1,-.35},{1,.35},{-1,.45},{1,-.45}}
        :layout==2?std::vector<std::pair<double,double>>{{-1,-1},{1,1},{-1,1},{1,-1}}
        :layout==3?std::vector<std::pair<double,double>>{{1,0},{.05,-1},{.05,1},{1,-.6}}
        :std::vector<std::pair<double,double>>{{1,-.4},{1,.45},{1,0}};
    int target=static_cast<int>(cells.size()*MapGenControls::WaterFraction(water));
    const int side=size_.workSide;bool smooth=false,lastCandidate=false;const int rivers=plannedRiverPaths_;
    // Try seeded sea outlines first, then enable full shore recovery if
    // needed. Every accepted candidate must satisfy the audit and water goal.
    for(int attempt=0;attempt<16 && !smooth;++attempt) {
        const bool recover=attempt>=8;
        if(attempt==8 && lastCandidate) {
            // The last rejected native outline is still staged. Try closing
            // its local shore defects before paying for another lake growth.
            connectionRefineValid_[0]=connectionRefineValid_[1]=false;
            DecorateWaterTiles();RefineConnectedTiles(true,false);
            if(AuditTerrainConnections().HardErrors()==0) {
                int wet=0;for(const auto& p:cells)wet+=IsWaterTile(p.c);
                const int desired=static_cast<int>(cells.size()*MapGenControls::WaterFraction(water));
                if(std::abs(wet-desired)<=static_cast<int>(cells.size()/100)) {smooth=true;break;}
                target+=desired-wet;
            }
        }
        lastCandidate=false;
        if(recover) {
            decorativeTerrain_=originalDecor;naturalLakeCodes_=originalLakes;
            connectionRefineValid_[0]=connectionRefineValid_[1]=false;
        }
        rng_=random;for(int draw=0;draw<(attempt%8)*31;++draw)rng_.Next();usedWaterCells_=oldUsed;genCode_=seaCode;
        for(const auto& p:cells) {
            *p.c=p.value;const int x=p.c->MapCoords&0xffff,y=static_cast<uint32_t>(p.c->MapCoords)>>16;WorkAt(x,y)=p.work;
            const auto* frame=TileCellAttrAt(p.c->IsoTileTypeIndex,p.c->Height);
            const bool wet=IsWaterTile(p.c) || (IsShoreTile(p.c) && frame && frame->terrainType!=14);
            p.c->IsoTileTypeIndex=wet?waterTileIndex_:0;p.c->Height=p.c->SlopeIndex=0;p.c->Level=baseLevel_;
            WorkAt(x,y).data[14]=wet?genCode_:0;
        }
        bool grown=true;int currentWater=0;for(const auto& p:cells)currentWater+=IsWaterTile(p.c);
        double frontierGain=1.5;
        for(size_t body=0;body<seeds.size()+3;++body) {
            const int remaining=target-currentWater;if(remaining<=75)break;
            const int slots=body<seeds.size()?static_cast<int>(seeds.size()-body):1;
            const int area=static_cast<int>(remaining/slots/frontierGain);
            if(area<=75)break;
            // A previous lake can leave tiny dry pockets. Start each new
            // lobe in the main remaining land mass, rather than growing one
            // of those enclosed pockets and rolling back the whole sea.
            std::vector<uint8_t> free(static_cast<size_t>(side)*side),mainland(free.size());
            for(const auto& p:cells)if(IsPlaceholderTile(p.c))free[(p.c->MapCoords&0xffff)+side*(static_cast<uint32_t>(p.c->MapCoords)>>16)]=1;
            for(const auto& p:cells) {
                const int x=p.c->MapCoords&0xffff,y=static_cast<uint32_t>(p.c->MapCoords)>>16;if(!free[x+side*y])continue;
                std::vector<XY> group{{x,y}};free[x+side*y]=0;
                for(size_t q=0;q<group.size();++q)for(int d=0;d<4;++d) {
                    const int xx=group[q].first+DX[d],yy=group[q].second+DY[d];if(!GetCellAt(xx,yy) || !free[xx+side*yy])continue;
                    free[xx+side*yy]=0;group.emplace_back(xx,yy);
                }
                if(group.size()>=static_cast<size_t>((std::max)(80,area/4)))for(const auto xy:group)mainland[xy.first+side*xy.second]=1;
            }
            const double normal=seeds[body%seeds.size()].first,along=seeds[body%seeds.size()].second;
            const double u=seaSide<2?normal*(seaSide%2?-1:1):along;
            const double v=seaSide<2?along:normal*(seaSide%2?-1:1);
            const double targetU=(u*(maxU-minU)+minU+maxU)*.5,targetV=(v*(maxV-minV)+minV+maxV)*.5;
            const double tx=(targetU+targetV)*.5,ty=(targetV-targetU)*.5;
            int packed=0;double closest=1e12;
            for(const auto& p:cells) {
                const int x=p.c->MapCoords&0xffff,y=static_cast<uint32_t>(p.c->MapCoords)>>16;
                if(!mainland[x+side*y])continue;
                const double rank=(x-tx)*(x-tx)+(y-ty)*(y-ty);
                if(rank<closest){closest=rank;packed=p.c->MapCoords;}
            }
            // Use the lake's actual seeded heap growth, frontier jitter and
            // map clipping. Several edge lakes merge into each selected sea
            // front before a single native shore pass tiles their union.
            if(!packed || !GenerateLake(&packed,area)){grown=false;break;}
            const int before=currentWater;currentWater=0;for(const auto& p:cells)currentWater+=IsWaterTile(p.c);
            frontierGain=(std::max)(1.0,(std::min)(2.0,(currentWater-before)/double(area)));
        }
        DiagLog("SEA-GROW layout=%d attempt=%d raw=%d target=%d grown=%d",layout,attempt,currentWater,target,grown?1:0);
        if(!grown)continue;
        std::vector<uint8_t> raw(static_cast<size_t>(side)*side);
        for(const auto& p:cells)raw[(p.c->MapCoords&0xffff)+side*(static_cast<uint32_t>(p.c->MapCoords)>>16)]=IsWaterTile(p.c);
        saveSeaStage("raw-growth",attempt);
        smooth=SmoothWaterBody(genCode_,0,true);
        saveSeaStage("shore-stamped",attempt);
        if(smooth)smooth=ExpandWaterBody(seaCode,1,0,0,512,512,0,0);
        if(smooth)for(const auto& p:cells) {
            auto* c=p.c;const int x=c->MapCoords&0xffff,y=static_cast<uint32_t>(c->MapCoords)>>16;
            if(WorkAt(x,y).data[14]==seaCode && IsPlaceholderTile(c))c->IsoTileTypeIndex=greenTileIndex_;
        }
        saveSeaStage("expanded-green",attempt);
        auto scene=CaptureTerrainConnections();
        // Open water is still the undecorated per-cell raster here. Audit it
        // as single-cell water; the next pipeline stage supplies TMP images.
        for(auto& e:scene.cells)if(e.second.tile==waterTileIndex_ && !e.second.sub)e.second.tile=waterTileIndex_+8+CoordHash(e.first.first,e.first.second,salt)%5;
        RestoreRiverShores(original,scene,raw,side,baseLevel_,waterTileIndex_+8);
        saveSeaStage("restored-river-shores",attempt,&scene);
        // Shore smoothing may reclaim a thin water patch as placeholders;
        // the green fringe conversion must not leave an uncoasted dry island.
        // A real island touches its native shore and is excluded by this proof.
        ClearUnsupportedWaterGround(scene);
        saveSeaStage("water-ground-cleared",attempt,&scene);
        const int desiredWater=static_cast<int>(cells.size()*MapGenControls::WaterFraction(water));
        int candidateWater=0;for(const auto& e:scene.cells)candidateWater+=e.second.tile>=waterTileIndex_ && e.second.tile<waterTileIndex_+14;
        if(std::abs(candidateWater-desiredWater)>static_cast<int>(cells.size()/100)) {
            target+=desiredWater-candidateWater;smooth=false;continue;
        }
        const auto proof=MapGenConnections::Check(scene);
        if(!attempt && proof.HardErrors() && s_bDiagLogEnabled) {
            const auto save=[&](const Snapshot& s,const char* name) {
                const std::string prefix=name;const std::wstring path=s_diagDir_+std::wstring(prefix.begin(),prefix.end())+std::to_wstring(config_.mapRngSeed)+L".state";
                if(GetFileAttributesW(path.c_str())!=INVALID_FILE_ATTRIBUTES)return;
                std::ofstream out(path.c_str());out<<size_.mapWidth<<' '<<size_.mapHeight<<' '<<baseLevel_<<'\n';
                for(const auto& e:s.cells){const auto& c=e.second;out<<e.first.first<<' '<<e.first.second<<' '<<c.tile<<' '<<c.sub<<' '<<c.level<<' '<<c.ramp<<' '<<c.locked<<" 0 "<<c.overlay<<' '<<c.overlayData<<'\n';}
            };
            save(scene,"native-sea-rejected-");auto before=original;
            for(auto& e:before.cells)if(e.second.tile==waterTileIndex_ && !e.second.sub)e.second.tile=waterTileIndex_+8;
            save(before,"native-rivers-before-");
        }
        for(const auto& i:proof.issues)if(i.hard)DiagLog("SEA-REJECT attempt=%d code=%s xy=%d,%d tile=%d other=%d",attempt,i.code.c_str(),i.x,i.y,i.tile,i.otherTile);
        const bool repaired=proof.HardErrors() && RepairCoastJoints(scene);
        saveSeaStage("shore-repaired",attempt,&scene);
        for(const auto& e:scene.cells) {
            auto* c=GetCellAt(e.first.first,e.first.second);const auto& v=e.second;
            if(c->IsoTileTypeIndex==waterTileIndex_ && v.tile>=waterTileIndex_+8 && v.tile<waterTileIndex_+13 && !v.sub)continue;
            c->IsoTileTypeIndex=v.tile;c->Height=static_cast<uint8_t>(v.sub);c->Level=v.level;c->SlopeIndex=static_cast<uint8_t>(v.ramp);
        }
        lastCandidate=true;
        bool valid=proof.HardErrors()==0 || repaired;
        if(!valid && (smooth || recover)) {
            // Finish the native river/lake shore repair before rejecting a
            // merge. Water images must be complete for that shared pass.
            connectionRefineValid_[0]=connectionRefineValid_[1]=false;
            DecorateWaterTiles();RefineConnectedTiles(true,false);
            valid=AuditTerrainConnections().HardErrors()==0;
        }
        // Individual placement failures are acceptable only when the
        // resulting coast passes the complete native audit or repair.
        smooth=valid;
        if(smooth) {
            int wet=0;for(const auto& p:cells)wet+=IsWaterTile(p.c);
            const int desired=static_cast<int>(cells.size()*MapGenControls::WaterFraction(water));
            if(std::abs(wet-desired)>static_cast<int>(cells.size()/100)) {
                target+=desired-wet;smooth=false;
            }
        }
    }
    if(!smooth) {
        for(const auto& p:cells){*p.c=p.value;WorkAt(p.c->MapCoords&0xffff,static_cast<uint32_t>(p.c->MapCoords)>>16)=p.work;}rng_=random;usedWaterCells_=oldUsed;genCode_=seaCode;
        decorativeTerrain_=originalDecor;naturalLakeCodes_=originalLakes;
        DiagLog("COASTAL-SEA rejected smoothing");return false;
    }
    naturalLakeCodes_.push_back(seaCode);++plannedLakes_;++genCode_;
    DiagLog("COASTAL-SEA amount=%d layout=%d side=%d rivers=%d target=%d total=%zu",water,layout,seaSide,rivers,target,cells.size());return true;
}

int RandomMapGenerator::CountLandMasses(int minimumArea) const
{
    const int side=size_.workSide;
    if(minimumArea<=0)minimumArea=(std::max)(64,size_.mapWidth*size_.mapHeight/50);
    std::vector<uint8_t> dry(static_cast<size_t>(side)*side);
    CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto* c=it.Next()) {
        if(IsWaterTile(c))continue;const auto* f=TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
        if(IsShoreTile(c) && f && f->terrainType!=14)continue;
        if(c->IsoTileTypeIndex>=waterCliffsIndex_ && c->IsoTileTypeIndex<waterCliffsIndex_+28 && f && f->heightOffset==0 && f->terrainType!=14)continue;
        dry[(c->MapCoords&0xffff)+side*(static_cast<uint32_t>(c->MapCoords)>>16)]=1;
    }
    int count=0;
    it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto* c=it.Next()) {
        const int x=c->MapCoords&0xffff,y=static_cast<uint32_t>(c->MapCoords)>>16;if(!dry[x+side*y])continue;
        std::vector<XY> group{{x,y}};dry[x+side*y]=0;
        for(size_t q=0;q<group.size();++q)for(int d=0;d<4;++d) {
            const int xx=group[q].first+DX[d],yy=group[q].second+DY[d];if(!GetCellAt(xx,yy) || !dry[xx+side*yy])continue;
            dry[xx+side*yy]=0;group.emplace_back(xx,yy);
        }
        count+=group.size()>=static_cast<size_t>(minimumArea);
    }
    return count;
}
