#include "Selection.h"
#include "ContourEdit.h"
#include "TerrainRules/BoundaryWindows.h"
#include "../MapGenerator/MapGenBridgeTiles.h"
#include "../MapGenerator/MapGenConnectionAudit.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <queue>
#include <tuple>

namespace NewGenerator
{
namespace
{
using Family=BoundaryFamily;
using Mouth=SelectionScene::Mouth;

int Length(Point p) { return std::abs(p.x)+std::abs(p.y); }
int Dot(Point p,Point q) { return p.x*q.x+p.y*q.y; }
Point Offset(Point step,int n) { return {n*step.x,n*step.y}; }

// Centered paths and sided boundaries use the same physical mouth
// convention. Only a sided mouth determines which end starts the arc.
bool Starts(CliffPort p) { return (CliffOutward(p)+1)%4==p.facing; }

struct PlanningSpace {
    const MapDomain& map;
    const CliffRules& rules;
    const SelectionScene& scene;
    const SelectionOptions& tuning;
    std::vector<bool> reserved;
    SelectionPlan plan;
    // A wet wall can enclose a raised island or a pool cut into a
    // plateau. Only collect guide vertices and physical contacts here.
    std::map<std::tuple<int,int,Family>,std::vector<Point>> margins;
    std::map<CliffPort,CliffPort> oppositeBanks;
    struct OpenBank {
        CliffPort first,last;
        Point across;
    };
    std::map<const BridgeSpan*,OpenBank> openBanks;
    std::set<CliffPort> shoreEnds,headReturns,innerHeads;
    std::map<Point,int> landingLevels;
    std::map<CliffPort,CliffPort> crossingEnds;
    std::vector<std::size_t> approachRims;
    std::set<Point> perimeterBanks;
    std::map<int,std::set<Point>> perimeter; // vertices on the physical diamond, by editable area

    using Socket=std::tuple<Family,int,CliffPort>;
    struct Step { Socket next; std::size_t index; bool retained; };
    std::map<Socket,Step> graph;
    std::set<Socket> linkedEnds;

    void AddRun(Family family,int datum,CliffPort from,CliffPort to,std::size_t index,bool retained) {
        const Socket next{family,datum,to};
        graph.emplace(Socket{family,datum,from},Step{next,index,retained});
        linkedEnds.insert(next);
    }

    // A stroke split by the crop has one editable socket and one
    // continuation. Walk the actual retained connections from the latter
    // to the cut. This also works on the next edit of a long drawn bank.
    struct Cut {
        int datum;
        std::size_t rim;
        std::vector<RimEdge> edges;
        bool opposite=false;
    };
    std::vector<Point> wetWindows;
    std::vector<Contour> cropRims;
    std::vector<Cut> cuts;
    std::map<Socket,std::size_t> cutAt;
    std::map<std::size_t,std::size_t> cutOfRun;

    void IndexRetained() {
        const auto canCross=[](Family family) {
            const auto& profile=ProfileFor(family);
            return !profile.heightStep && profile.fillWater[BoundaryProfile::LeftLayer];
        };
        bool hasBanks=false;
        for (std::size_t i=0;i<scene.pieces.size();++i) {
            const auto& piece=scene.pieces[i];
            if (!piece.boundary) continue;
            hasBanks|=canCross(*piece.boundary);
            auto [a,b]=piece.shape->ports;
            if (Starts(a)) std::swap(a,b);
            AddRun(*piece.boundary,piece.datum,Across(At(a,piece.origin)),At(b,piece.origin),i,true);
        }
        if (!hasBanks) return;
        const auto outer=[&](Point p){return map.Contains(p) && scene.exterior[map.Index(p)];};
        struct Crossing {
            Socket socket;
            std::size_t owner;
            bool enters;
            Point wet;
        };
        // Order the *selected* outline. A hole never supplies a cut,
        // even when a retained image happens to cross the hole.
        std::vector<RimEdge> outline;
        for (int y=1;y<map.Extent();++y) {
            const auto [first,last]=map.AxisRange(y);
            for (int x=first;x<=last;++x) {
                const Point p{x,y};
                if (!scene.selected[map.Index(p)]) continue;
                for (int side=0;side<4;++side) {
                    const auto near=p+Direction[side];
                    if (!map.Contains(near) || !scene.selected[map.Index(near)]) outline.push_back({p,side});
                }
            }
        }
        auto rims=TryOrderRegionRims(std::move(outline));
        if (!rims) return;
        using Station=std::pair<std::size_t,std::size_t>;
        std::map<Point,std::vector<Station>> border;
        std::vector<std::map<std::size_t,Crossing>> marks(rims->size());
        for (std::size_t r=0;r<rims->size();++r) {
            const auto& edges=(*rims)[r].Edges();
            for (std::size_t i=0;i<edges.size();++i) {
                const auto e=edges[i];
                if (!outer(e.Low())) continue;
                border[e.high].emplace_back(r,i);
                border[e.Low()].emplace_back(r,i);
            }
        }
        if (border.empty()) return;
        for (const auto& [start,first] : graph) {
            if (linkedEnds.contains(start) || !canCross(std::get<0>(start))) continue;
            auto end=start;
            std::vector<std::size_t> run;
            while (graph.contains(end) && run.size()<graph.size()) {
                const auto& link=graph.at(end);
                run.push_back(link.index);
                end=link.next;
            }
            if (graph.contains(end)) continue;
            const auto touches=[&](std::size_t id) {
                const auto& piece=scene.pieces[id];
                return std::ranges::any_of(piece.shape->frames,[&](const auto& frame) {
                    const auto p=piece.origin+frame.offset;
                    return map.Contains(p) && scene.selected[map.Index(p)];
                });
            };
            // With adjacent, non-overlapping windows the retained port
            // itself is just outside. Its reciprocal cell is inside.
            const auto selected=[&](Point p){return map.Contains(p) && scene.selected[map.Index(p)];};
            if (!selected(std::get<2>(start).cell) && !selected(Across(std::get<2>(end)).cell) &&
                std::ranges::none_of(run,touches)) continue;
            const auto owner=std::ranges::min(run);
            std::optional<Point> crossed;
            const auto mark=[&](const Socket& key,bool enters) {
                const auto p=std::get<2>(key);
                const auto out=enters ? Across(p) : p;
                const auto mate=Across(out).cell;
                if (map.Contains(mate) ? !outer(mate) : selected(out.cell)) return;
                for (const auto id : run) {
                    const auto& piece=scene.pieces[id];
                    std::optional<std::pair<int,Station>> best;
                    for (const auto& f : piece.shape->frames) {
                        const auto at=piece.origin+f.offset;
                        const auto it=border.find(at);
                        if (it==border.end()) continue;
                        for (const auto& where : it->second) {
                            const auto e=(*rims)[where.first].Edges()[where.second];
                            const int gap=Length(e.high-out.cell)+Length(e.Low()-out.cell);
                            if (!best || gap<best->first) best={{gap,where}};
                        }
                    }
                    if (!best) continue;
                    const auto [r,k]=best->second;
                    // An unbroken stroke already traversing this crop is
                    // a repair on subsequent edits, even without a mate.
                    if (crossed) wetWindows.push_back(*crossed);
                    crossed=(*rims)[r].Edges()[k].high;
                    const auto& ports=piece.shape->ports;
                    const auto tangent=ports[Starts(ports.front())==enters];
                    marks[r].emplace(k,Crossing{key,owner,enters,Direction[CliffOutward(tangent)]});
                    break;
                }
            };
            mark(start,true);
            std::ranges::reverse(run);
            mark(end,false);
        }
        // Walking clockwise, an incoming oriented stroke opens the wet
        // interval and an outgoing one closes it. Two cuts on opposing
        // sides must stay open. A single inlet can close inside the mask.
        for (std::size_t r=0;r<marks.size();++r) {
            const auto& order=marks[r];
            if (order.size()<2) continue;
            const auto& edges=(*rims)[r].Edges();
            const auto first=cuts.size();
            for (auto it=order.begin();it!=order.end();++it) {
                const auto next=std::next(it)==order.end() ? order.begin() : std::next(it);
                const auto& a=it->second;
                const auto& b=next->second;
                const auto delta=edges[next->first].high-edges[it->first].high;
                // A crop of one lake corner has two inward sockets, too.
                // Only opposing wet normals identify two distinct banks.
                if (!a.enters || b.enters || std::get<1>(a.socket)!=std::get<1>(b.socket) ||
                    Dot(a.wet,b.wet)>=0 || Dot(delta,a.wet)<=0 || Dot(delta,b.wet)>=0) continue;
                std::vector<RimEdge> aperture;
                for (auto k=it->first;k!=next->first;k=(k+1)%edges.size()) {
                    const auto e=edges[k];
                    if (!outer(e.Low())) { aperture.clear(); break; }
                    aperture.push_back(e);
                }
                if (aperture.empty()) continue;
                const auto index=cuts.size();
                cuts.push_back({std::get<1>(a.socket),r,std::move(aperture)});
                cutAt[a.socket]=cutAt[b.socket]=index;
                cutOfRun[a.owner]=cutOfRun[b.owner]=index;
            }
            const auto chord=[](const Cut& c){return c.edges.back().End()-c.edges.front().Start();};
            for (auto i=first;i<cuts.size();++i) for (auto j=i+1;j<cuts.size();++j)
                if (cuts[i].datum==cuts[j].datum && Dot(chord(cuts[i]),chord(cuts[j]))<=0)
                    cuts[i].opposite=cuts[j].opposite=true;
        }
        if (!cuts.empty()) cropRims=std::move(*rims);
    }

    // Between two physical exits the crop may omit the very point of
    // the diamond. Follow this same rim back to the other bank, keeping
    // its corners for winding and the cropped spans for final fill.
    std::vector<RimEdge> ExitSection(const Cut& cut,Point from,Point to) const {
        const auto& rim=cropRims[cut.rim].Edges();
        const auto station=[&](Point tip) {
            std::size_t best=rim.size();
            int distance=0;
            for (std::size_t i=0;i<rim.size();++i) {
                const auto e=rim[i];
                if (map.Contains(e.Low())) continue;
                const auto gap=Length(e.Start()+e.Start()-Point{1,1}-tip);
                if (best==rim.size() || gap<distance) { best=i; distance=gap; }
            }
            return best;
        };
        const auto a=station(from),b=station(to);
        std::vector<RimEdge> section;
        for (auto i=a;i!=b;i=(i+1)%rim.size()) {
            const auto e=rim[i];
            if (e==cut.edges.front() || (map.Contains(e.Low()) && !scene.exterior[map.Index(e.Low())])) return {};
            section.push_back(e);
        }
        return section;
    }

    void IndexPerimeter() {
        for (std::size_t id=0;id<scene.areas.size();++id) for (auto p : scene.areas[id]) {
            if (!map.Bounds().PerimeterCell(p) || !Free(p)) continue;
            for (const auto d : {Point{},Point{1,0},Point{0,1},Point{1,1}}) {
                const auto v=p+d;
                if (!map.Contains(v) || !map.Contains(v-Point{1,0}) ||
                    !map.Contains(v-Point{0,1}) || !map.Contains(v-Point{1,1}))
                    perimeter[static_cast<int>(id)].insert(v);
            }
        }
    }

    bool Free(Point p) const {
        return map.Contains(p) && scene.components[map.Index(p)]>=0 && !reserved[map.Index(p)];
    }
    static bool Encloses(const Contour& guide,Point p) {
        const auto& edges=guide.Edges();
        if (edges.empty()) return false;
        const auto center=p+p+Point{1,1};
        const auto first=edges.front().Start(),last=edges.back().End();
        int inside=WindingStep(last+last,first+first,center);
        for (const auto e : edges) inside+=WindingStep(e.Start()+e.Start(),e.End()+e.End(),center);
        return inside!=0;
    }
    int Level(Point p) const {
        if (const auto it=landingLevels.find(p);it!=landingLevels.end()) return it->second;
        // A newly enclosed shelf can carry a road from the upper end
        // of a retained ramp. Query the guide; the paved surface is
        // still independently checked before writing any road frames.
        // A pool's outer wall carries the two high bridge approaches.
        // Unrelated hills added later are not part of the landing.
        for (auto index : approachRims) {
            const auto& guide=plan.boundaries[index].guide;
            if (Encloses(guide,p)) return guide.low+guide.heightStep;
        }
        for (const auto& arc : plan.boundaries) {
            if (!arc.mouths || arc.perimeterEnd>=0 || !arc.guide.heightStep) continue;
            const auto [a,b]=*arc.mouths;
            if (a.facing!=(b.facing^2) || Dot(b.cell-a.cell,GridStep(a.facing))>=0) continue;
            if (Encloses(arc.guide,p)) return arc.guide.low+arc.guide.heightStep;
        }
        return scene.cells[map.Index(p)].elevation;
    }
    bool Flat(Point p,int level) const {
        return Free(p) && Level(p)==level;
    }
    void Hold(Point p) {
        if (map.Contains(p)) reserved[map.Index(p)]=true;
    }
    // The two incident rows of an enclosing shore must stay between
    // the wet wall and the crop. A previously planned bank needs its
    // own dry apron, even when both sketches share one selection.
    std::set<Point> OtherBanks() const {
        std::set<Point> banks;
        for (const auto& arc : plan.boundaries) if (ProfileFor(arc.guide).needsFlatApron) {
            for (const auto edge : arc.guide.Edges()) {
                banks.insert(edge.high);
                banks.insert(edge.Low());
                for (auto step : Direction) banks.insert(edge.high+step);
            }
        }
        return banks;
    }
    bool InsideBankLimit(Point p,const std::set<Point>& banks) const {
        if (!map.Contains(p)) return true;
        const auto i=map.Index(p);
        return !scene.exterior[i] && !scene.occupied[i] && !banks.contains(p);
    }
    // Routes need room for the selected bank image, its dry apron and
    // the path's own shoulders. Only guides and actual retained frames
    // are known here. Final placement checks the physical apron again.
    void HoldShoreApproaches() {
        const auto margin=[&](Point at,int reach) {
            for (int y=-reach;y<=reach;++y) for (int x=-reach;x<=reach;++x) {
                const auto p=at+Point{x,y};
                if (!scene.waterLandings.contains(p) && !landingLevels.contains(p)) Hold(p);
            }
        };
        for (const auto& piece : scene.pieces) {
            if (!piece.boundary || !ProfileFor(*piece.boundary).needsFlatApron) continue;
            for (const auto& f : piece.shape->frames)
                margin(piece.origin+f.offset,FlatApronReach);
        }
        for (const auto& arc : plan.boundaries) {
            const auto& profile=ProfileFor(arc.guide);
            if (!profile.needsFlatApron) continue;
            for (auto e : arc.guide.Edges())
                margin(e.high,FlatApronReach+profile.curve.minimumShoulder);
        }
    }

    bool Lane(Point center,int facing,const PathProfile& profile,int level,bool clip=false) const {
        if (!map.Contains(center)) return false;
        for (auto delta : rules.CrossSection(profile.family,GridStep(facing))) {
            const auto p=center+delta;
            if (clip && !map.Contains(p)) continue;
            if (!Free(p) || std::abs(Level(p)-level)>1) return false;
        }
        return true;
    }

    // Opposite sides of a passage use the same phase in world space.
    // A steeply offset passage needs intermediate stations even at zero
    // wave, otherwise both shortest walks can turn across the same end.
    using Passage=std::optional<std::pair<std::size_t,std::size_t>>;
    std::vector<Point> Bow(Point a,Point b,Point axis,int shoulder,int bendCost=0,Passage passage={}) const {
        const int span=Dot(b-a,axis);
        const Point side{-axis.y,axis.x};
        const int drift=Dot(b-a,side);
        if (Length(axis)!=1 || span<std::max((passage ? 3 : 6)*shoulder,4*bendCost) ||
            (!passage && (tuning.wave<=0 || 2*std::abs(drift)>span))) return {};
        auto key=a+b;
        double reach=11.;
        if (passage) {
            key={};
            for (auto id : {passage->first,passage->second}) {
                if (id==cuts.size()) continue; // only one measured opening
                const auto& cut=cuts[id].edges;
                const auto first=cut.front().Start(),last=cut.back().End();
                key=key+first+last;
                const int width=std::abs(Dot(last-first,side));
                reach=std::min(reach,width/3.);
            }
            // Leave shoulder space along the chord for an island around
            // a protected object. Do not sample the eventual wet surface.
            const int clearance=2*shoulder+1;
            const int radius=clearance+int(std::ceil(reach));
            for (int i=shoulder;i+shoulder<=span;++i) {
                const double t=double(i)/span;
                const int shift=int(std::lround(drift*t*t*(3.-2.*t)));
                const auto base=a+Offset(axis,i)+Offset(side,shift);
                for (int k=-radius;k<=radius;++k) {
                    const auto p=base+Offset(side,k);
                    if (!map.Contains(p)) continue;
                    const auto j=map.Index(p);
                    if (!scene.exterior[j] && !scene.editable[j] && !scene.cells[j].tile)
                        reach=std::min(reach,double(std::max(0,std::abs(k)-clearance)));
                }
            }
        }
        const auto salt=CoordinateHash(key.x,key.y,tuning.seed);
        const bool reverse=!bendCost && span>=42 && (salt&2);
        const double wave=std::min(11.,span*.26)*(.84+.02*((salt>>4)%17))*tuning.wave/100.;
        const double size=passage ? std::min({wave,reach,span/(reverse ? 13. : 6.)}) : wave;
        if ((!passage && size<1.) || (bendCost && size<2*shoulder)) return {};
        const bool flip=passage && !reverse && axis.x+axis.y<0;
        const double peak=(bool(salt&1)!=flip) ? size : -size;
        std::vector<Point> line;
        line.reserve(span+1);
        for (int i=0;i<=span;++i) {
            const double t=double(i)/span;
            const double w=std::sin(std::numbers::pi*t);
            // Zero lateral velocity at both contacts. The longer S bend
            // has two extrema and crosses the chord once.
            const double swing=reverse ? 2.6*w*w*std::cos(std::numbers::pi*t) : w*w;
            const int offset=int(std::lround(drift*t*t*(3.-2.*t)+peak*swing));
            const auto center=a+Offset(axis,i)+Offset(side,offset);
            if (i>=shoulder && span-i>=shoulder)
                for (int k=-shoulder;k<=shoulder;++k)
                    if (!Free(center+Offset(side,k))) return {};
            line.push_back(center);
        }
        return line;
    }

    // Round a free return at guide time. Keep the first and last
    // approach axial and use the same native solver for every side.
    std::vector<Point> RoundReturn(Point first,Point last,const std::vector<Point>& turns,bool swingAllowed=true) const {
        std::vector<Point> via;
        const auto unit=[](Point d) {return Point{(d.x>0)-(d.x<0),(d.y>0)-(d.y<0)};};
        const auto add=[&](Point p) {
            if (via.empty() || via.back()!=p) via.push_back(p);
        };
        for (std::size_t i=0;i<turns.size();++i) {
            const auto pivot=turns[i];
            const auto a=pivot-(i ? turns[i-1] : first);
            const auto b=(i+1<turns.size() ? turns[i+1] : last)-pivot;
            const auto u=unit(a),v=unit(b);
            const auto salt=CoordinateHash(pivot.x,pivot.y,tuning.seed);
            const int width=std::min(Length(a),Length(b));
            const int radius=std::min(width/3,2+int(salt%3)+tuning.wave/30);
            if (radius<2 || Length(u)!=1 || Length(v)!=1 || Dot(u,v)) { add(pivot); continue; }
            const auto in=pivot-Point{radius*u.x,radius*u.y};
            const auto out=pivot+Point{radius*v.x,radius*v.y};
            const int cut=(radius+1)/3;
            const auto mid=pivot+Point{cut*(v.x-u.x),cut*(v.y-u.y)};
            if (!Free(in) || !Free(out) || !Free(mid)) { add(pivot); continue; }
            const auto course=swingAllowed && i && Length(a)>=4*MaximumBoundaryDirectionLength ?
                Bow(pivot-a,pivot,u,2*CliffPortApproach) : std::vector<Point>{};
            if (!course.empty()) {
                // The two end radii belong to the corner construction.
                for (int k=radius+CliffPortApproach;k+radius+CliffPortApproach<int(course.size());k+=CliffPortApproach)
                    add(course[k]);
            } else if (swingAllowed && i && Length(a)>=14) {
                const int swing=(salt&4 ? 1 : -1)*(1+int(salt%2)*tuning.wave/50);
                const auto q=pivot-Point{a.x/2,a.y/2}+Point{swing*u.y,-swing*u.x};
                // q is a vertex, not the centre of the cell on the
                // inside. A flourish needs both incident faces in the
                // mask, even along its north and west edges.
                if (Free(q) && Free(q+u) && Free(q-u) && Free(q-Point{1,0}) &&
                    Free(q-Point{0,1}) && Free(q-Point{1,1})) add(q);
            }
            add(in); add(mid); add(out);
        }
        return via;
    }

    // A cubic with the two socket tangents controls how far the arc
    // bows out. Sample only waypoints; the usual edge walk still owns
    // the exact guide and all mask / occupancy constraints.
    std::vector<Point> TangentBend(Point a,Point b,Point u,Point v,bool convex) const {
        std::vector<Point> goals;
        const int x=Dot(b-a,u),y=Dot(a-b,v);
        const auto salt=CoordinateHash(a.x+b.x,a.y+b.y,tuning.seed);
        const double handle=(convex ? .49 : .19)+.01*(int(salt%11)-5);
        const int parts=std::clamp((x+y+3)/4,3,12);
        for (int k=1;k<parts;++k) {
            const double t=double(k)/parts,s=1.-t;
            const int dx=int(std::lround(x*(t*t*(1.+2.*s)+3.*s*s*t*handle)));
            const int dy=int(std::lround(y*(t*t*(1.+2.*s)-3.*t*t*s*handle)));
            const auto p=a+Point{u.x*dx-v.x*dy,u.y*dx-v.y*dy};
            if (p==a || p==b || (!goals.empty() && goals.back()==p)) continue;
            // The waypoint is a grid vertex. An interpolated bend only
            // makes sense with elbow room on both sides of every knot.
            // In a narrow, already carved slot the walls themselves
            // determine the bend for the ordinary guide walk.
            for (int y0 : {0,1}) for (int x0 : {0,1})
                if (!Free(p-Point{x0,y0})) return {};
            goals.push_back(p);
        }
        return goals;
    }

    // Complete a short retained bend on the side it encloses. Distances
    // are measured along the actual tangent and the intended interior,
    // so this also covers a concave notch whose two lips share a vertex.
    std::vector<Point> BendReturn(RimEdge first,RimEdge last,Point interior) const {
        const auto start=first.End(),finish=last.Start();
        const auto ahead=start-first.Start(),back=finish-last.End();
        const int x=Dot(finish-start,ahead),y=Dot(finish-start,interior);
        const auto at=[&](int u,int v) {
            return start+Point{u*ahead.x+v*interior.x,u*ahead.y+v*interior.y};
        };
        // A concave missing corner with room ahead of both sockets
        // already faces its destination. It needs no wrapping guide.
        const bool notch=Dot(back,interior)<0;
        if (notch && x>=0 && y>=0) return {};
        const int span=std::clamp(8+(std::abs(x)+std::abs(y))/3,8,14);
        const auto reach=[&](Point p,Point step) {
            int n=0;
            while (n<span && Free(p+step)) {
                p=p+step;
                ++n;
            }
            return std::max(0,n-1);
        };
        const int front=reach(start,ahead),tail=reach(finish,back);
        if (!front || !tail) return {};
        std::vector<Point> turns{at(front,0)};
        if (notch) {
            const int top=reach(at(front,0),interior);
            const int base=y-tail;
            const int left=x-reach(at(x,base),Point{}-ahead);
            turns.insert(turns.end(),{at(front,top),at(left,top),at(left,base),at(x,base)});
        } else {
            turns.insert(turns.end(),{at(front,y+tail),at(x,y+tail)});
        }
        if (!std::ranges::all_of(turns,[&](Point p){return Free(p);})) return {};
        return RoundReturn(start,finish,turns);
    }

    // Measure across the whole mouth as well as down its two flanks.
    // A locked low patch between the flanks must remain outside a high
    // return. A multiplayer marker can rise with it but cannot be wet.
    int ReturnDepth(Point a,Point b,Point step,int limit,const BoundaryProfile& profile,int datum,bool parallel) const {
        const auto span=b-a;
        const auto length=Length(span);
        if (!length || Dot(span,step)) return limit;
        const Point cross{span.x/length,span.y/length};
        const int clearance=profile.ContactWidth();
        // The back of an enclosing guide can bow in between the two
        // flanks. Leave space for both contacts and the apron across
        // the whole span, including the far side of the proposed turn.
        const auto allowTurn=[&](Point p,int room) {
            const int i=Dot(p-a,cross),j=Dot(p-a,step);
            if (i>0 && i<length && j>room) limit=std::min(limit,j-room);
        };
        // Parallel lips turn before the outer wall. Opposed tips wrap
        // around the full retained run, including its earlier splices.
        // A bridge landing likewise belongs inside its own return.
        if (parallel) for (const auto& arc : plan.boundaries) for (auto edge : arc.guide.Edges()) {
            allowTurn(edge.high,clearance);
            allowTurn(edge.Low(),clearance);
        }
        // A dry shelf may lift a marker with it. A headland's low face
        // is water, so leave sight of the landing on the opposite side.
        // Outside the crop the protocol reports a marker as locked ground.
        if (!parallel && profile.heightStep && profile.fillWater[0]) {
            const int crest=datum+profile.heightStep;
            // A native corner may carry high frames beyond the guide.
            // Keep the whole shoulder outside the protected sight line.
            const int shoulder=std::max(clearance,profile.curve.minimumShoulder);
            const int pad=MapGenConnections::StartingViewRadius+
                std::min(MapGenConnections::TerrainViewDistance,crest/2);
            for (int i=1-pad;i<length+pad;++i) for (int j=1-pad;j<=limit+shoulder+pad;++j) {
                const auto p=a+Offset(cross,i)+Offset(step,j);
                if (!map.Contains(p)) continue;
                const auto k=map.Index(p);
                if (!scene.heightOnly[k] && (scene.selected[k] || !scene.occupied[k] || scene.cells[k].tile)) continue;
                MapGenConnections::ForEachStartingViewCell({p.x,p.y},[&](auto at) {
                    const Point q{at.first,at.second};
                    if (!map.Contains(q)) return;
                    MapGenConnections::ForEachTerrainViewHeightLimit(at,scene.cells[map.Index(q)].elevation,crest,
                        [&](MapGenConnections::XY xy,int) {allowTurn({xy.first,xy.second},shoulder);});
                });
            }
        }
        for (int i=1;i<length;++i) for (int j=clearance+1;j<=limit+clearance;++j) {
            const auto p=a+Offset(cross,i)+Offset(step,j);
            if (!map.Contains(p)) continue;
            const auto index=map.Index(p);
            if (!scene.occupied[index] || scene.cells[index].tile ||
                (scene.heightOnly[index] && profile.heightStep)) continue;
            limit=j-clearance;
        }
        return limit;
    }

    // An omitted cell close to an oblique return has no room for
    // a second, inner rim. Project its footprint out of the strip.
    // The ordinary guide walk prefers not to cross that projection.
    // Deep enclaves still get their own rings in PreserveEnclaves.
    std::set<Point> ReturnClearance(Point a,Point b,Point tangent,const BoundaryProfile& profile) const {
        const auto d=b-a;
        const Point normal{-d.y,d.x};
        const auto inside=profile.heightStep ? normal : Point{}-normal;
        if (!d.x || !d.y || Dot(inside,tangent)>=0) return {};
        const int margin=profile.curve.cornerRoom+1;
        std::set<Point> soft;
        for (int x=std::min(a.x,b.x)-margin;x<std::max(a.x,b.x)+margin;++x)
            for (int y=std::min(a.y,b.y)-margin;y<std::max(a.y,b.y)+margin;++y) {
                const Point p{x,y};
                if (!map.Contains(p)) continue;
                const auto i=map.Index(p);
                if (scene.editable[i] || scene.exterior[i] || scene.cells[i].tile ||
                    (profile.heightStep && scene.heightOnly[i])) continue;
                const auto delta=p+p+Point{1,1}-a-a;
                const int gap=Dot(delta,inside),along=Dot(delta,d);
                if (gap<0 || gap>2*margin*Length(d) || along<=0 || along>=2*Dot(d,d)) continue;
                // Start at the two corners on the interior side.
                const auto first=p+Point{int(tangent.x<0),int(tangent.y<0)};
                for (auto vertex : {first,first+Point{std::abs(tangent.y),std::abs(tangent.x)}})
                    while (map.Contains(vertex) && !scene.exterior[map.Index(vertex)] && soft.insert(vertex).second)
                        vertex=vertex+tangent;
            }
        return soft;
    }

    // Both frames of an exposed interface must still fit. A dry
    // marker just behind the wet contact leaves no room for the
    // opposing bank. Keep this stroke intact and available to a later
    // edit, without blocking independent joins in the same selection.
    bool BlockedContact(const Mouth& m) const {
        const auto& profile=ProfileFor(m.family);
        if (!profile.needsBothFaces || !profile.fillWater[0]) return false;
        const auto lip=ApproachEdge(m.port,1);
        for (int i=1;i<profile.ContactWidth();++i) {
            const auto p=lip.Low()+Offset(Direction[lip.outward],i);
            if (!map.Contains(p)) break;
            const auto k=map.Index(p);
            if (scene.cells[k].tile) break;
            if (scene.occupied[k]) return true;
        }
        return false;
    }

    // At the acute end of an oblique return, turn across before
    // joining the diagonal. Otherwise a shortest walk can consume
    // the exit approach in reverse. Work from the sharper end so
    // the same construction applies to either ordering of the tips.
    std::vector<Point> ObliqueReturn(const BoundaryProfile& profile,RimEdge first,RimEdge last,
        Point left,Point right) const {
        const auto tangent=first.End()-first.Start();
        const int skew=Dot(right-left,tangent);
        const bool reverse=skew>0;
        const auto tip=reverse ? right : left;
        const auto far=reverse ? left : right;
        const auto base=reverse ? last.Start() : first.End();
        const auto across=far-tip+Offset(tangent,std::abs(skew));
        const int width=Length(across);
        const int cut=std::min({profile.curve.cornerRoom,std::abs(skew),width/3,Length(tip-base)});
        if (!cut) return {};
        const Point step{across.x/width,across.y/width};
        const auto pivot=tip-Offset(tangent,cut);
        const auto turn=pivot+Offset(step,cut);
        if (!Free(turn)) return {};
        std::vector<Point> goals{pivot,turn};

        // Give a long diagonal some curvature only where there is
        // room on both sides. A protected hole already shapes the arc.
        const auto diagonal=far-turn;
        const int span=std::min(std::abs(diagonal.x),std::abs(diagonal.y));
        const int swing=std::min(span/MaximumBoundaryDirectionLength,profile.curve.StyleOffset(tuning.wave)/2);
        if (swing) {
            const auto bend=turn+Point{diagonal.x/2,diagonal.y/2}-Offset(tangent+step,swing);
            if (Free(bend) && Free(bend-tangent-step) && Free(bend+tangent+step) &&
                ReturnClearance(reverse ? far : turn,reverse ? turn : far,tangent,profile).empty())
                goals.push_back(bend);
        }
        goals.push_back(far);
        if (reverse) std::ranges::reverse(goals);
        return goals;
    }

    bool Boundary(Family family,int datum,CliffPort start,CliffPort finish,bool sameOwner=false,
        bool retainedRun=false,Passage passage={},std::vector<Point> goals={}) {
        const auto& profile=ProfileFor(family);
        if (datum+profile.heightStep>14) return false;
        const auto first=ApproachEdge(start,1),last=ApproachEdge(finish,1);
        const bool pinch=retainedRun && first.Start()==last.End() && first.End()==last.Start();
        const auto u=GridStep(start.facing),v=GridStep(finish.facing);
        const bool returning=u+v==Point{} && Dot(finish.cell-start.cell,u)<int(retainedRun);
        const bool enclosing=sameOwner && returning && profile.heightStep && profile.fillWater[0];
        const bool surrounded=enclosing && innerHeads.contains(start);
        const auto banks=enclosing ? OtherBanks() : std::set<Point>{};
        const auto bankRoom=[&](Point vertex) {
            // Vertex coordinates lie between four cells. Test the same
            // two incident rows that EncloseWetFaces will use, including
            // on a diagonal crop where axis lengths alone are misleading.
            if (!enclosing) return true;
            const int rows=surrounded ? ProfileFor(Family::Shore).ContactWidth()+FlatApronReach : 2;
            for (int y=-1-rows;y<=rows;++y) {
                const int pad=rows-std::max(y,-1-y);
                for (int x=-1-pad;x<=pad;++x)
                    if (const auto p=vertex+Point{x,y}; (surrounded && !map.Contains(p)) || !InsideBankLimit(p,banks)) return false;
            }
            return true;
        };
        const auto legal=[&](RimEdge e) {
            return e.InMap(map) && profile.CoversEdge(Free(e.high),Free(e.Low()))
                && bankRoom(e.Start()) && bankRoom(e.End());
        };
        if (!legal(first) || !legal(last)) return false;
        std::vector<RimEdge> arc{first};
        if (first!=last) {
            if (first.Start()==last.End() && !retainedRun) return false;
            // A single retained assembly often has two outward-facing
            // ends. Give its missing return room for native corners and
            // both landings. Same-direction contacts form a channel.
            if (goals.empty() && !Dot(u,v)) {
                const auto delta=last.Start()-first.End();
                const auto outward=Direction[CliffOutward(start)];
                const auto inside=profile.heightStep ? Point{}-outward : outward;
                if (Dot(delta,u)>=3 && Dot(delta,v)<=-3)
                    goals=TangentBend(first.End(),last.Start(),u,v,Dot(v,inside)<0);
                else if (retainedRun)
                    goals=BendReturn(first,last,inside);
            }
            if (pinch) {
                // The two adjacent tips point out of a narrow notch.
                // Leave the contact immediately on opposite sides.
                const auto across=Direction[first.outward^2];
                const auto center=first.End();
                const auto side=Offset(across,8);
                const auto back=center-Offset(u,12);
                goals=RoundReturn(first.End(),last.Start(),{center+side,back+side,back-side,center-side});
            } else if (sameOwner && (u==v || returning)) {
                const int width=Length(finish.cell-start.cell)+1;
                const int wanted=std::clamp(width+2,8,16);
                const int reach=returning ? std::max(4,wanted/2) : retainedRun ? wanted/2 : wanted;
                const int shift=retainedRun && u==v ? Dot(last.Start()-first.End(),u) : 0;
                const int bank=enclosing ? ProfileFor(Family::Shore).ContactWidth()+FlatApronReach : 0;
                const auto normal=Direction[CliffOutward(start)];
                const auto inside=profile.heightStep ? Point{}-normal : normal;
                // Parallel tips of a slanted stroke may be many cells
                // apart along their common tangent. Measure the entire
                // approach, including that offset, against each side of
                // the mask. The return can run obliquely between turns.
                const auto room=[&](CliffPort port,int extra) {
                    const int limit=reach+std::max(0,extra);
                    int n=0;
                    while (n<limit && legal(ApproachEdge(port,n+2))) ++n;
                    // The far turn needs a landing beyond the last straight
                    // edge, including the opposite contact of a two-sided rim.
                    if (n<limit || !legal(ApproachEdge(port,n+2))) {
                        const int margin=retainedRun || returning ? profile.ContactWidth() : profile.ContactWidth()-1;
                        // Two parallel fixture lips cannot turn through
                        // the only landing between a wall and its bank.
                        if (!retainedRun && !returning && n<margin) return -1;
                        n=std::max(0,n-margin);
                    }
                    return n;
                };
                const int front=room(start,shift),tail=room(finish,-shift);
                if (front<0 || tail<0) return false;
                int extension=returning ? std::min(front,tail) :
                    ReturnDepth(first.End(),last.Start(),u,std::min(front,tail),profile,datum,true);
                // In a diagonal crop a long flank consumes the room for
                // the next bend. Measure both corners, including the bank
                // beyond an island, before setting the common extension.
                if (returning && (profile.fillWater[0] || headReturns.contains(start))) {
                    const auto elbow=[&](Point end,Point step,int extra) {
                        const int reserve=std::max(bank,profile.ContactWidth())+CliffPortApproach+extra;
                        int n=0;
                        while (n<extension && Free(end+Offset(step,n+1)+Offset(inside,reserve))) ++n;
                        return n;
                    };
                    const int delta=Dot(last.Start()-first.End(),inside);
                    extension=std::min(elbow(first.End(),u,std::max(0,delta)),
                                       elbow(last.Start(),v,std::max(0,-delta)));
                }
                const auto left=first.End()+Offset(u,std::min(front,extension+std::max(0,shift)));
                const auto right=last.Start()+Offset(v,std::min(tail,extension+std::max(0,-shift)));
                // A two-lane water bridge has a short parallel throat.
                // Beyond the approach the banks need room to spread out
                // for native inside corners and their dry shoulders.
                if (family==Family::Shore && u==v && width<=2*CliffPortApproach &&
                    extension>=2*CliffPortApproach) {
                    const auto side=Direction[CliffOutward(start)];
                    const int flare=2*CliffPortApproach-width/2;
                    const auto delta=Offset(side,flare);
                    const auto a=first.End()+u,b=last.Start()+v;
                    if (Free(a-delta) && Free(b+delta) && Free(left-delta) && Free(right+delta)) {
                        goals.insert(goals.end(),{a,a-delta,left-delta,right+delta,b+delta,b});
                    }
                }
                if (shift && goals.empty()) goals=ObliqueReturn(profile,first,last,left,right);
                if (goals.empty()) goals.push_back(left);
                bool swingAllowed=true;
                if (returning) {
                    const auto side=inside;
                    // Measure the back of a return from the farther of
                    // its two ends. A long offset must not collapse the
                    // second bend onto the top of a joined ramp.
                    const int shiftAcross=Dot(right-left,side);
                    const int frontOffset=std::max(0,shiftAcross),tailOffset=std::max(0,-shiftAcross);
                    const auto a=left+Offset(side,frontOffset);
                    const auto b=right+Offset(side,tailOffset);
                    int depth=std::min(24,2*wanted);
                    // The two flanks can be clear while another fixed
                    // seat is between them. Turn before that seat, with
                    // space for the contact and its landing.
                    for (auto p : scene.fixtureFrames) {
                        const int at=Dot(p-a,side);
                        if (at<=CliffPortApproach || Dot(p-a,u)*Dot(p-b,u)>0) continue;
                        depth=std::min(depth,std::max(1,at-profile.ContactWidth()-1));
                    }
                    // A diagonal crop shortens one flank before the other.
                    // Measure both independently or a short flank can cut
                    // straight through the return space of an inner arm.
                    const auto freeDepth=ReturnDepth(a,b,side,depth,profile,datum,false);
                    swingAllowed=freeDepth==depth;
                    depth=freeDepth;
                    const auto back=[&](Point p,int extra) {
                        int run=0;
                        const int limit=depth+extra;
                        while (run<limit+bank && Free(p+Offset(side,run+1))) ++run;
                        if (run<limit+bank)
                            run=std::max(0,run-std::max(bank,profile.ContactWidth()));
                        run=std::min(run,limit);
                        while (run && !bankRoom(p+Offset(side,run))) --run;
                        return run;
                    };
                    const int frontRun=back(left,frontOffset),tailRun=back(right,tailOffset);
                    if ((!frontRun || !tailRun) && !headReturns.contains(start)) return false;
                    int frontDepth=frontRun-frontOffset,tailDepth=tailRun-tailOffset;
                    if (surrounded) {
                        // A diagonal limit can admit a very long thin spur
                        // on just one flank. Leave a usable back corner
                        // between both banks, including its outside apron.
                        const int limit=std::min(frontDepth,tailDepth)+profile.ContactWidth();
                        frontDepth=std::min(frontDepth,limit);
                        tailDepth=std::min(tailDepth,limit);
                    }
                    goals.push_back(a+Offset(side,frontDepth));
                    if (std::abs(frontDepth-tailDepth)>=2*CliffPortApproach || headReturns.contains(start)) {
                        const auto mid=a+Offset(u,Dot(b-a,u)/2);
                        const int arm=std::min(CliffPortApproach,Length(b-a)/4);
                        auto roomBehind=headReturns.contains(start) ? depth : (frontDepth+tailDepth)/2;
                        const auto clear=[&](int n) {
                            for (int j=-arm;j<=arm;++j) {
                                const auto pivot=mid+Offset(u,j)+Offset(side,n);
                                for (int k=0;k<=profile.ContactWidth();++k)
                                    if (!Free(pivot+Offset(side,k))) return false;
                            }
                            return true;
                        };
                        while (roomBehind>0 && !clear(roomBehind)) --roomBehind;
                        if (roomBehind>0) {
                            const auto turn=mid+Offset(side,roomBehind);
                            goals.push_back(turn+Offset(u,arm));
                            goals.push_back(turn-Offset(u,arm));
                        }
                    }
                    goals.push_back(b+Offset(side,tailDepth));
                }
                if (returning || goals.size()==1) goals.push_back(right);
                // The two mouths of the narrowest falls share their
                // first corner clearance with the cliff return.
                if (width>2*CliffPortApproach || family==Family::Shore)
                    goals=RoundReturn(first.End(),last.Start(),goals,swingAllowed);
                if (enclosing) std::erase_if(goals,[&](Point p){return !bankRoom(p);});
            }
            if (goals.empty() && !sameOwner && u+v==Point{}) {
                const int shoulder=std::max(profile.curve.minimumShoulder,profile.ContactWidth());
                const auto bow=Bow(first.End(),last.Start(),u,shoulder,0,passage);
                for (std::size_t i=shoulder;i+shoulder<bow.size();i+=shoulder) goals.push_back(bow[i]);
            }
            goals.push_back(last.Start());
            std::set<Point> passed{first.Start()};
            for (auto goal : goals) {
                const auto from=arc.back().End();
                if (from==goal) continue;
                const auto clearance=retainedRun && u==v ?
                    ReturnClearance(from,goal,u,profile) : std::set<Point>{};
                auto between=JoinGuideEnds({from},{goal},[&](const RimEdge& edge) {
                    // Skirting a hole must not switch to the far side
                    // of the retained run by circling around its tips.
                    if (!clearance.empty()) {
                        const Point side{-u.y,u.x};
                        if (Dot(edge.End()-first.End(),side)*Dot(edge.End()-last.Start(),side)>0) return false;
                    }
                    const bool close=pinch && goal==last.Start() && edge.End()==goal;
                    return legal(edge) && (close || !passed.contains(edge.End())) &&
                        edge.Start()!=last.End() && edge.End()!=last.End();
                },clearance);
                if (between.empty()) return false;
                for (const auto e : between) passed.insert(e.Start());
                arc.insert(arc.end(),between.begin(),between.end());
            }
            arc.push_back(last);
        }
        for (const auto edge : arc) { Hold(edge.high); Hold(edge.Low()); }
        plan.boundaries.push_back({Contour(datum,false,std::move(arc),
            profile.fillWater[0] ? unsigned(datum+1) : 0u,profile.heightStep),std::array{start,finish}});
        return true;
    }

    // Only the open end is movable. The guide still starts on the
    // original socket, with the same handedness as an ordinary splice.
    // Stay on the forward side of the tip so paired exits fan out.
    std::optional<SelectedBoundary> ToPerimeter(const Mouth& m,int limit,
        std::optional<std::size_t> opening={}) const {
        const auto a=m.port;
        const auto& profile=ProfileFor(m.family);
        const auto first=ApproachEdge(a,1);
        const auto area=scene.components[map.Index(first.high)];
        const auto it=perimeter.find(area);
        if (it==perimeter.end() || m.datum+profile.heightStep>14) return {};
        const bool forward=Starts(a);
        const auto from=forward ? first.End() : first.Start();
        const auto behind=forward ? first.Start() : first.End();
        const auto along=GridStep(a.facing);
        const auto inside=Offset(Direction[first.outward],profile.heightStep ? -1 : 1);
        const auto legal=[&](RimEdge edge) {
            return edge.InMap(map) && Free(edge.high) && Free(edge.Low()) &&
                scene.components[map.Index(edge.high)]==area;
        };
        if (!legal(first)) return {};
        std::vector<RimEdge> edges;
        if (!it->second.contains(from)) {
            std::set<Point> ends,turns,axial;
            const int shoulder=profile.heightStep && profile.fillWater[0] && limit<map.Extent() ?
                ProfileFor(Family::Shore).ContactWidth() : 0;
            const auto room=[&](Point v) {
                // A wall with an exposed wet foot also needs an opening
                // for the outer bank, even at the last selected row.
                for (int y=-shoulder;y<shoulder;++y) for (int x=-shoulder;x<shoulder;++x) {
                    const auto q=v+Point{x,y};
                    if (map.Contains(q) && scene.exterior[map.Index(q)]) return false;
                }
                return true;
            };
            for (auto v : it->second) {
                const auto delta=v-from;
                const int lead=Dot(delta,along);
                const int depth=Dot(delta,inside);
                if (Length(delta)>limit || depth<0 || !room(v)) continue;
                if (lead>0) {
                    ends.insert(v);
                    if (opening && !depth) axial.insert(v);
                } else if (shoulder && lead>=-shoulder && depth>=2*shoulder) turns.insert(v);
            }
            // Project both sides of a passage along their tangents. The
            // nearest corner of the diamond can be the same for both.
            std::vector<Point> via;
            if (!axial.empty()) {
                const auto goal=std::ranges::min(axial,{},[&](Point p){return Length(p-from);});
                const int clearance=std::max(profile.curve.minimumShoulder,profile.ContactWidth());
                const auto bow=Bow(from,goal-along,along,clearance,0,{{*opening,cuts.size()}});
                for (std::size_t i=clearance;i+clearance<bow.size();i+=clearance) via.push_back(bow[i]);
                ends=std::move(axial);
            }
            if (ends.empty()) ends=std::move(turns);
            if (ends.empty()) return {};
            std::set<Point> tip{from},passed{behind};
            const auto advance=[&](const std::set<Point>& next) {
                if (edges.size()>=static_cast<std::size_t>(limit)) return false;
                auto part=JoinGuideEnds(forward ? tip : next,forward ? next : tip,[&](const auto& edge) {
                    return legal(edge) && !passed.contains(forward ? edge.End() : edge.Start());
                },{},limit-edges.size());
                if (part.empty()) return false;
                for (auto edge : part) passed.insert(forward ? edge.Start() : edge.End());
                edges.insert(forward ? edges.end() : edges.begin(),part.begin(),part.end());
                return true;
            };
            for (auto p : via) {
                if (!advance({p})) return {};
                tip={p};
            }
            if (!advance(ends)) return {};
        }
        if (forward) edges.insert(edges.begin(),first);
        else edges.push_back(first);
        const auto start=forward ? a : Across(PortAtEdge(edges.front(),true));
        const auto finish=forward ? Across(PortAtEdge(edges.back(),false)) : a;
        SelectedBoundary arc{Contour(m.datum,false,std::move(edges),
            profile.fillWater[0] ? unsigned(m.datum+1) : 0u,profile.heightStep),std::array{start,finish}};
        arc.perimeterEnd=forward ? 1 : 0;
        arc.canDeferSurface=true;
        return arc;
    }

    void HoldExit(SelectedBoundary arc) {
        for (const auto edge : arc.guide.Edges()) { Hold(edge.high); Hold(edge.Low()); }
        plan.boundaries.push_back(std::move(arc));
    }

    std::vector<Point> Route(const PathProfile& profile,int level,CliffPort a,CliffPort b) const {
        // This is an axis search only. Width comes from the road
        // catalogue. Turns and all native subcells are solved later.
        const auto start=Across(a).cell,goal=Across(b).cell;
        const int finish=b.facing^2;
        const auto lane=[&](Point at,int facing) {
            return Lane(at,facing,profile,level,!map.Contains(b.cell));
        };
        if (!lane(start,a.facing) || !lane(goal,finish)) return {};
        if (start==goal) return {start};
        // An oblique end of a native curve can point back across its
        // own footprint. Adjacent mouths need no intervening tangent.
        if (Length(goal-start)==1) return {start,goal};
        const auto axis=GridStep(a.facing);
        const auto bow=a.facing==finish ? Bow(start,goal,axis,profile.lanes+2,profile.cellsPerBend) :
            std::vector<Point>{};
        using State=std::pair<Point,int>;
        using Item=std::tuple<int,int,State>;
        std::priority_queue<Item,std::vector<Item>,std::greater<>> pending;
        std::map<State,std::pair<int,State>> reached;
        const auto estimate=[&](Point p) {
            const Point d=goal-p;
            return 10*Length(d)-(profile.directions==8 ? 6*std::min(std::abs(d.x),std::abs(d.y)) : 0);
        };
        const State initial{start,a.facing};
        pending.emplace(estimate(start),0,initial);
        reached.emplace(initial,std::pair{0,initial});
        while (!pending.empty()) {
            const auto [priority,cost,here]=pending.top();
            pending.pop();
            if (reached.at(here).first!=cost) continue;
            const auto [at,heading]=here;
            if (at==goal) {
                std::vector<Point> line;
                for (auto s=here;;s=reached.at(s).second) {
                    line.push_back(s.first);
                    if (s==initial) break;
                }
                std::ranges::reverse(line);
                return line;
            }
            for (int d=0;d<profile.directions;++d) {
                const auto step=GridStep(d);
                const auto q=at+step;
                if (Dot(GridStep(heading),step)<0 || q==start || (q==goal && Dot(step,GridStep(finish))<0)) continue;
                if (!lane(q,d) || (heading!=d && !lane(at,d))) continue;
                if (profile.lanes>1 && heading!=d) {
                    const auto incoming=GridStep(heading);
                    const auto enter=rules.TurnReach(profile.family,Point{}-incoming,step);
                    const auto leave=rules.TurnReach(profile.family,step,Point{}-incoming);
                    if (Length(at-start)<=enter || Length(at-goal)<=leave) continue;
                    bool blocked=false;
                    for (auto u : rules.CrossSection(profile.family,incoming))
                        for (auto v : rules.CrossSection(profile.family,step))
                            if (!Free(at+u+v)) blocked=true;
                    if (blocked) continue;
                }
                const bool diagonal=d>=4;
                if (diagonal && !Flat(at+Point{step.x,0},level) && !Flat(at+Point{0,step.y},level)) continue;
                const auto bend=profile.lanes>1 ? 38 : 8;
                int drift=start.x==goal.x ? q.x!=start.x : start.y==goal.y && q.y!=start.y;
                if (!bow.empty()) {
                    const int station=std::clamp(Dot(q-start,axis),0,int(bow.size())-1);
                    drift=3*std::min(Length(q-bow[station]),profile.lanes+3);
                }
                const int next=cost+(diagonal ? 14 : 10)+bend*((heading!=d)+(q==goal && finish!=d))+drift;
                const State state{q,d};
                auto [it,inserted]=reached.try_emplace(state,next,here);
                if (!inserted && it->second.first<=next) continue;
                it->second={next,here};
                pending.emplace(next+estimate(q),next,state);
            }
        }
        return {};
    }

    bool Road(Family family,int level,CliffPort a,CliffPort b,std::vector<PathEnd> ends={},
        std::span<const Mouth> branches={}) {
        const auto& profile=*CliffRules::Material(family);
        std::set<Point> caps;
        for (const auto& stop : ends) for (const auto& frame : stop.fixed->frames) {
            const auto q=stop.Origin()+frame.offset;
            if (!Flat(q,level) || !caps.insert(q).second) return false;
        }
        for (auto p : caps) Hold(p);
        // A turning approach must leave the neighbouring arms of a
        // junction room for at least their actual native terminal.
        std::set<Point> clearance;
        for (const auto& other : branches) {
            const auto port=other.port;
            if (port==a || port==b) continue;
            const auto stop=Stop(family,Across(port).cell,port.facing^2,level);
            if (!stop) continue;
            for (const auto& f : stop->fixed->frames) clearance.insert(stop->Origin()+f.offset);
        }
        for (auto p : clearance) Hold(p);
        auto guide=Route(profile,level,a,b);
        for (auto p : clearance) reserved[map.Index(p)]=false;
        if (guide.empty()) {
            for (auto p : caps) reserved[map.Index(p)]=false;
            return false;
        }
        plan.paths.push_back({family,level,{a,b},std::move(guide),std::move(ends)});
        plan.paths.back().VisitApproach(rules,[&](Point p) { Hold(p); });
        return true;
    }

    std::optional<PathEnd> Stop(Family family,Point at,int direction,int level) const {
        const auto end=PathEnd::Stop(map,rules.PathFixtures(),family,{at,direction,CliffPort::Center},
            [&](Point p){return Flat(p,level);});
        if (end && std::ranges::all_of(end->fixed->frames,[&](const auto& f) {
            return map.Contains(end->Origin()+f.offset);
        })) return end;
        return {};
    }

    // Use the real lane cross-section, including the visible side lane
    // beyond the last centre cell on a diagonal edge. A cropped selection
    // or an occupied cell never qualifies as a physical exit.
    bool ExitRoad(const Mouth& mouth,int reach,bool allowBend=false) {
        const auto a=mouth.port;
        const auto& profile=*CliffRules::Material(mouth.family);
        const auto step=GridStep(a.facing);
        const auto area=scene.components[map.Index(Across(a).cell)];
        if (!perimeter.contains(area)) return false;
        auto end=PathEnd::ToBoundary(map,a.cell,a.facing,profile.lanes);
        std::vector<Point> guide;
        if (Length(end.terminal-a.cell)<=reach) {
            for (auto p=a.cell+step;p!=end.socket.cell+step;p=p+step) {
                if (std::ranges::any_of(rules.CrossSection(mouth.family,step),[&](Point d) {
                    const auto q=p+d;
                    return map.Contains(q) && (!Free(q) || std::abs(Level(q)-mouth.datum)>1);
                })) { guide.clear(); break; }
                guide.push_back(p);
            }
        }
        // A single arm pointing along the rim may have a usable side
        // exit. Pick a forward landing, then route once in the ordinary
        // lane search. Fixed junctions retain their other arms' space.
        if (guide.empty() && allowBend && mouth.anchor<scene.pieces.size() &&
            scene.pieces[mouth.anchor].shape && !profile.cellsPerBend) {
            std::optional<std::tuple<int,Point,int>> best;
            for (auto v : perimeter.at(area))
                for (auto delta : {Point{},Point{-1,0},Point{0,-1},Point{-1,-1}}) {
                    const auto at=v+delta;
                    if (!map.Bounds().PerimeterCell(at) || !Flat(at,mouth.datum)) continue;
                    const auto advance=at-a.cell;
                    const int lead=Dot(advance,step);
                    if (lead<CliffPortApproach || Length(advance)>std::min(reach,8*CliffPortApproach)) continue;
                    for (int d=0;d<profile.directions;++d) {
                        const auto normal=GridStep(d);
                        const int across=Dot(advance,normal);
                        if (Dot(step,normal) || across<CliffPortApproach || map.Contains(at+normal)) continue;
                        const auto value=std::tuple{Length(advance)+std::abs(lead-across),at,d};
                        if (!best || *best>value) best=value;
                    }
                }
            if (best) {
                const auto [score,at,heading]=*best;
                end=PathEnd::ToBoundary(map,at,heading,profile.lanes);
                guide=Route(profile,mouth.datum,a,Across(end.socket));
            }
        }
        if (guide.empty()) return false;
        plan.paths.push_back({mouth.family,mouth.datum,{a,Across(end.socket)},std::move(guide),{},end});
        plan.paths.back().VisitApproach(rules,[&](Point p){Hold(p);});
        return true;
    }

    bool Extend(const Mouth& mouth,bool branch=false,int minimum=0) {
        const auto& material=*CliffRules::Material(mouth.family);
        const auto from=mouth.port;
        const auto step=GridStep(from.facing);
        std::optional<PathEnd> terminal;
        // Keep outgoing branches local to their junction. A solitary
        // stub may still use the entire selected corridor.
        const int span=std::max(minimum,6+int(CoordinateHash(from.cell.x,from.cell.y,tuning.seed)%7));
        if (ExitRoad(mouth,branch ? std::max(span,2*material.cellsPerBend) : 2*map.Extent(),!branch)) return true;
        for (auto p=from.cell+step;Lane(p,from.facing,material,mouth.datum);p=p+step) {
            if (branch && terminal && Length(p-from.cell)>span) break;
            if (p==from.cell+step) continue;
            if (auto end=Stop(mouth.family,p,from.facing^2,mouth.datum)) {
                // Leave a shoulder behind the actual terminal image on
                // a high landing, especially under a diagonal crop.
                if (terminal && scene.approaches.contains(from) &&
                    std::ranges::any_of(end->fixed->frames,[&](const auto& f) {
                        return !Flat(end->Origin()+f.offset+step,mouth.datum);
                    })) break;
                terminal=end;
            }
        }
        if (terminal) return Road(mouth.family,mouth.datum,from,terminal->Mouth(),{*terminal});
        // A tight branch can end directly on an existing or planned junction.
        // Stage that terminal as a real fixed image, with no zero-length
        // path or artificial gap between its two reciprocal sockets.
        if (!branch && mouth.family!=Family::Highway) return false;
        const auto stop=Stop(mouth.family,from.cell+step,from.facing^2,mouth.datum);
        if (!stop || stop->Mouth()!=Across(from)) return false;
        const auto tip=std::ranges::find_if(scene.mouths,[&](const auto& input){
            return input.port==from && input.family==mouth.family && input.datum==mouth.datum;
        });
        SelectionSeat seat{SelectionSeat::Stop,scene.components[map.Index(stop->Mouth().cell)]};
        if (tip!=scene.mouths.end()) seat.tips.push_back(static_cast<std::size_t>(tip-scene.mouths.begin()));
        else if (std::ranges::none_of(plan.seats,[&](const auto& junction) {
            return std::ranges::any_of(junction.sockets,[&](const auto& s) {
                return s.port==from && s.family==mouth.family && s.level==mouth.datum;
            });
        })) return false;
        seat.sockets.push_back({stop->Mouth(),mouth.family,mouth.datum});
        for (const auto& f : stop->fixed->frames)
            seat.frames.emplace_back(stop->Origin()+f.offset,
                MapCell{stop->fixed->tile,f.subTile,static_cast<std::uint8_t>(mouth.datum),f.slope});
        return Seat(seat);
    }

    bool Seat(const SelectionSeat& seat) {
        for (const auto& [p,c] : seat.frames) if (!Free(p)) return false;
        // Either all the arms have a legal guide or none of the seat
        // participates in paving. Geometry reservations are not tile edits.
        const auto before=reserved;
        const auto paths=plan.paths.size(),boundaries=plan.boundaries.size();
        for (const auto& [p,c] : seat.frames) Hold(p);
        for (std::size_t i=0;i<seat.tips.size();++i) {
            const auto& socket=seat.sockets[i];
            auto a=scene.mouths[seat.tips[i]].port,b=socket.port;
            if (Across(a)==b) continue;
            const auto path=CliffRules::Material(socket.family);
            if (!path && !Starts(a)) std::swap(a,b);
            if (path ? Road(socket.family,socket.level,a,b) : Boundary(socket.family,socket.level,a,b,seat.pairedTransition)) continue;
            plan.paths.erase(plan.paths.begin()+paths,plan.paths.end());
            plan.boundaries.erase(plan.boundaries.begin()+boundaries,plan.boundaries.end());
            reserved=before;
            return false;
        }
        plan.seats.push_back(seat);
        return true;
    }

    // Include prior straight splices and the unobstructed approach at
    // the far end. A retained elbow still uses one bend of that run.
    int HighwayRoom(int level,CliffPort port) const {
        const auto& profile=CliffRules::Highway();
        std::set<CliffPort> seen;
        int room=0;
        while (seen.insert(port).second) {
            const auto run=TraceHighway(map,rules,scene.cells,port,level);
            room+=run.balance;
            if (!run.end) break;
            const auto tail=*run.end;
            const auto link=std::ranges::find_if(plan.paths,[&](const auto& path){
                return path.family==Family::Highway && path.datum==run.level &&
                    (path.mouths[0]==tail || path.mouths[1]==tail);
            });
            if (link==plan.paths.end()) {
                const auto d=GridStep(tail.facing);
                for (auto p=tail.cell+d;Lane(p,tail.facing,profile,run.level);p=p+d) ++room;
                break;
            }
            if (!link->Straight()) break;
            room+=static_cast<int>(link->guide.size());
            if (link->exit || !link->stops.empty()) break;
            port=link->mouths[link->mouths[0]==tail];
            level=run.level;
        }
        return room;
    }

    // A short blocked straight needs four bends to leave its axis and
    // return. Use the two stubs as side streets of a continuous U-shaped
    // highway instead. Its two through ends must fit real stops, and
    // every arm is part of the same atomic edit.
    bool HighwayDetour(int level,CliffPort a,CliffPort b) {
        const auto& profile=CliffRules::Highway();
        const auto u=GridStep(a.facing);
        const int span=Length(b.cell-a.cell);
        const auto advance=Dot(b.cell-a.cell,u);
        if (a.facing!=(b.facing^2) || advance<=0 || span>=4*profile.cellsPerBend) return false;
        const bool offset=advance!=span;
        const int cross=(a.facing+1)%4;
        const int direction=Dot(b.cell-a.cell,GridStep(cross))>0 ? cross : cross^2;
        int station=0;
        if (offset) {
            // Staggered side streets can meet a single transverse road
            // when there is insufficient run for two additional turns.
            // The T arms must also pay for any existing turns upstream.
            if (span-advance<=profile.lanes || advance<2*profile.lanes) return false;
            const int before=HighwayRoom(level,a),after=HighwayRoom(level,b);
            if (before+after+span-1>=2*profile.cellsPerBend) return false;
            const int low=std::max(profile.lanes,-before),high=advance-std::max(profile.lanes,-after);
            if (low>high) return false;
            // Project the full transverse lane and a terminal row past
            // each junction into the mask. A diagonal edge can cut the
            // midpoint even when both stubs have a common clear station.
            const auto across=GridStep(direction);
            const int shoulder=profile.lanes/2+1;
            const int separation=span-advance;
            int distance=advance+1;
            for (int i=low;i<=high;++i) {
                const int shift=std::abs(2*i-advance);
                if (shift>=distance) continue;
                const auto begin=a.cell+Offset(u,i);
                int row=-shoulder;
                for (;row<=separation+shoulder;++row)
                    if (!Lane(begin+Offset(across,row),direction,profile,level)) break;
                if (row<=separation+shoulder) continue;
                station=i;
                distance=shift;
            }
            if (!station) return false;
        } else if (span<4*profile.lanes) return false;
        struct Node {
            Point center;
            const PathFixture* art=nullptr;
            std::array<CliffPort,4> arms{};
        };
        std::array<Node,2> nodes;
        for (int k : {0,1}) {
            const auto mouth=k ? b : a;
            const auto along=GridStep(mouth.facing);
            auto& node=nodes[k];
            if (offset) node.center=mouth.cell+Offset(along,k ? advance-station : station);
            else {
                int reach=0;
                for (auto q=mouth.cell+along;reach<span-1 && Lane(q,mouth.facing,profile,level);q=q+along) ++reach;
                if (reach==span-1 || reach<2*profile.lanes+1) return false;
                node.center=mouth.cell+Offset(along,reach/2);
            }
            for (const auto& art : rules.PathFixtures()) {
                if (art.ports.size()!=3 || art.frames.empty() ||
                    !std::ranges::all_of(art.ports,[&](const auto& p) {
                        return p.family==Family::Highway && p.seam.facing<4 && p.seam.facing!=mouth.facing;
                    })) continue;
                const auto origin=node.center-art.Anchor();
                if (std::ranges::any_of(art.frames,[&](const auto& frame){return !Flat(origin+frame.offset,level);})) continue;
                node.art=&art;
                for (const auto& m : art.ports) node.arms[m.seam.facing]=At(m.seam,origin);
                break;
            }
            if (!node.art) return false;
        }
        const auto saved=reserved;
        const auto paths=plan.paths.size();
        const auto initial=plan.seats.size();
        const auto cancel=[&] {
            reserved=saved;
            plan.paths.erase(plan.paths.begin()+paths,plan.paths.end());
            plan.seats.resize(initial);
            return false;
        };
        for (auto& node : nodes) {
            const auto origin=node.center-node.art->Anchor();
            SelectionSeat seat{SelectionSeat::Crossing,scene.components[map.Index(node.center)]};
            for (const auto& f : node.art->frames) {
                const auto p=origin+f.offset;
                if (!Free(p)) return cancel();
                seat.frames.emplace_back(p,MapCell{node.art->tile,f.subTile,static_cast<std::uint8_t>(level)});
                Hold(p);
            }
            for (const auto& port : node.art->ports)
                seat.sockets.push_back({At(port.seam,origin),Family::Highway,level});
            plan.seats.push_back(std::move(seat));
        }
        if (!Road(Family::Highway,level,a,nodes[0].arms[b.facing]) ||
            !Road(Family::Highway,level,b,nodes[1].arms[a.facing])) return cancel();
        if (offset) {
            if (!Road(Family::Highway,level,nodes[0].arms[direction],nodes[1].arms[direction^2])) return cancel();
            for (int k : {0,1}) {
                const auto arm=nodes[k].arms[k ? direction : direction^2];
                if (!Extend({Family::Highway,arm,level,scene.cells.size()},true)) return cancel();
            }
            return true;
        }
        const auto room=[&](int d) {
            int length=0;
            const auto step=GridStep(d);
            for (auto p=nodes[0].arms[d].cell+step,q=nodes[1].arms[d].cell+step;
                Lane(p,d,profile,level) && Lane(q,d,profile,level);p=p+step,q=q+step) ++length;
            return length;
        };
        const int trunk=room(cross)>=room(cross^2) ? cross : cross^2;
        for (const auto& node : nodes) {
            const auto start=node.arms[trunk^2];
            if (!Extend({Family::Highway,start,level,scene.cells.size()})) return cancel();
        }
        if (!Road(Family::Highway,level,nodes[0].arms[trunk],nodes[1].arms[trunk])) return cancel();
        return true;
    }

    using MouthGroups=std::map<std::tuple<int,Family,int>,std::vector<Mouth>>;

    // A narrow shelf can carry a dry return but not another shoreline
    // behind it. Terminate both wet arms on real transition sockets.
    // The two seats and their public mouths are one planning decision.
    std::optional<std::array<HeadFlank,2>> ShortHead(const std::array<CliffPort,2>& lips,int datum,
        MouthGroups& groups) {
        std::array<HeadFlank,2> flanks;
        std::array<SelectionSeat,2> seats;
        std::set<Point> footprint;
        for (int i : {0,1}) {
            const auto lip=lips[i];
            auto tip=Across(lip);
            const auto ahead=GridStep(lip.facing),back=Direction[CliffOutward(lip)^2];
            // The dry turn needs both a transverse and a longitudinal
            // shoulder. Shorten the straight wet leg on a diagonal cut.
            const int elbow=ProfileFor(Family::Cliff).curve.cornerRoom;
            int distance=CliffPortApproach;
            while (distance>2 && !Free(lip.cell+Offset(ahead,distance+elbow)+Offset(back,elbow))) --distance;
            tip.cell=lip.cell+Offset(ahead,distance);
            auto& seat=seats[i];
            seat.kind=SelectionSeat::Transition;
            seat.area=scene.components[map.Index(Across(lip).cell)];
            for (const auto& shape : rules.Transitions()) {
                const auto arm=[&](Family family){return std::ranges::find(shape.sockets,family,&JunctionSocket::family);};
                const auto wet=arm(Family::WaterCliff),dry=arm(Family::Cliff),shore=arm(Family::Shore);
                if (wet==shape.sockets.end() || dry==shape.sockets.end() || shore==shape.sockets.end() ||
                    wet->port.facing!=tip.facing || wet->port.side!=tip.side || dry->port.facing!=lip.facing) continue;
                const auto origin=tip.cell-wet->port.cell;
                flanks[i]={tip,At(dry->port,origin),At(shore->port,origin)};
                seat.junction=BoundaryJunction{&shape,origin,datum};
                for (const auto& f : shape.frames) {
                    const auto p=origin+f.offset;
                    if (!Free(p) || scene.components[map.Index(p)]!=seat.area || !footprint.insert(p).second) return {};
                    seat.frames.emplace_back(p,MapCell{f.tile,f.subTile,static_cast<std::uint8_t>(datum+f.elevation),f.slope});
                }
                for (const auto& s : shape.sockets) {
                    const auto dest=At(s.port,origin);
                    if (!Free(Across(dest).cell)) return {};
                    seat.sockets.push_back({dest,s.family,datum+s.level});
                }
                break;
            }
            if (!seat.junction) return {};
        }
        for (const auto& seat : seats) {
            for (const auto& [p,c] : seat.frames) Hold(p);
            plan.seats.push_back(seat);
            const auto owner=std::numeric_limits<std::size_t>::max()-plan.seats.size();
            for (const auto& s : seat.sockets)
                groups[{seat.area,s.family,s.level}].push_back({s.family,s.port,s.level,owner});
        }
        return flanks;
    }

    // A headland needs room behind the road landing for both its wall
    // and an enclosing shore. With less space, join the facing banks
    // along the span instead. The low face then encloses the water and
    // one dry contour returns the high approaches to the original floor.
    void IndexCrossings(MouthGroups& groups) {
        std::vector<Mouth> mouths;
        for (const auto& [key,group] : groups) mouths.insert(mouths.end(),group.begin(),group.end());
        const auto pair=[&](CliffPort a,CliffPort b) {
            oppositeBanks.emplace(a,b);
            oppositeBanks.emplace(b,a);
        };
        for (const auto& crossing : scene.crossings) {
            const auto& span=crossing.span;
            // A crossing already spans these two approaches. A second
            // path around (or through) the channel would occupy its bank.
            const auto passage=span.Passage();
            const auto first=At(passage.ports.front().seam,span.first),last=At(passage.ports.back().seam,span.first);
            crossingEnds.emplace(first,last);
            crossingEnds.emplace(last,first);
            if (!span.WetHead(0) || !span.WetHead(span.Length())) continue;
            const int reach=std::max(CliffPortApproach,MapGenBridgeTiles::HighApproachDepth[span.paved])
                +ProfileFor(Family::WaterCliff).curve.cornerRoom+ProfileFor(Family::Shore).ContactWidth();
            std::array<std::array<CliffPort,2>,2> ends;
            std::array<bool,2> tight{};
            bool complete=true;
            for (int side : {0,1}) {
                const auto center=side ? span.last : span.first;
                const int facing=(span.AlongX() ? 1 : 2)^(side*2);
                const auto wall=BridgeSpan::HeadWall({center,facing});
                ends[side]={PortAtEdge(wall.front(),true),PortAtEdge(wall.back(),false)};
                for (auto lip : ends[side]) {
                    complete&=std::ranges::any_of(mouths,[&](const Mouth& m) {
                        return m.family==Family::WaterCliff && m.port==lip && m.datum==span.Floor();
                    });
                    const auto start=Across(lip).cell;
                    for (int i=1;i<=reach;++i) {
                        const auto p=start-Offset(Direction[facing],i);
                        if (map.Contains(p) && scene.exterior[map.Index(p)]) tight[side]=true;
                    }
                }
            }
            if (!complete) continue;
            // Both flanks belong to the same high shelf. Its dry wall
            // turns behind the approach, its wet arms meet the actual
            // lips, and the shore runs around the far end of the span.
            std::array<std::optional<OpenBank>,2> banks;
            const auto attach=[&](int side,const HeadFlank& f,const HeadFlank& g) {
                const auto [a,b]=ends[side];
                pair(a,f.wet);
                pair(b,g.wet);
                pair(f.dry,g.dry);
                headReturns.insert(f.dry);
                headReturns.insert(g.dry);
                auto first=f.shore,last=g.shore;
                if (!Starts(first)) std::swap(first,last);
                banks[side]=OpenBank{first,last,Direction[CliffOutward(a)]};
            };
            for (int side : {0,1}) {
                const auto [a,b]=ends[side];
                const auto f=FindHeadFlank(map,scene,mouths,a,span.Floor());
                const auto g=FindHeadFlank(map,scene,mouths,b,span.Floor());
                if (f && g && !oppositeBanks.contains(f->wet) && !oppositeBanks.contains(g->wet)) attach(side,*f,*g);
            }
            for (int side : {0,1}) if (tight[side] && !banks[side] && banks[1-side])
                if (const auto caps=ShortHead(ends[side],span.Floor(),groups)) attach(side,caps->front(),caps->back());
            if (banks[0] && banks[1]) {
                for (int side : {0,1}) pair(banks[side]->first,banks[1-side]->last);
                continue;
            }
            if (banks[0] || banks[1]) {
                const auto& bank=banks[banks[1].has_value()].value();
                openBanks.emplace(&span,bank);
                const auto& far=ends[banks[0].has_value()];
                innerHeads.insert(far.begin(),far.end());
                shoreEnds.insert(bank.first);
                shoreEnds.insert(bank.last);
                continue;
            }
            if (!tight[0] && !tight[1]) continue;
            for (const auto a : ends[0]) for (const auto b : ends[1]) if (a.facing==b.facing) {
                pair(a,b);
            }
        }
    }

    void Match(std::span<const Mouth> mouths) {
        if (mouths.empty()) return;
        const auto family=mouths.front().family;
        const auto datum=mouths.front().datum;
        const bool path=CliffRules::Material(family)!=nullptr;
        const int area=scene.components[map.Index(Across(mouths.front().port).cell)];
        const bool network=path && scene.roadNetworks.contains({area,datum});
        if (path && std::ranges::all_of(mouths,[&](const auto& m){return m.anchor==mouths.front().anchor;})) {
            for (const auto& mouth : mouths) Extend(mouth,network);
            return;
        }

        // Prioritise short, mutually facing gaps. A long return around
        // one piece is meaningful for a bank but would loop a road stub.
        // An odd socket left by a cropped run must not split an
        // otherwise complete circuit. Consume the balanced contacts
        // first, leaving an excess half-stroke for the map edge.
        std::map<std::size_t,int> count;
        int balance=0;
        if (!path) for (const auto& m : mouths) {
            ++count[m.anchor];
            balance+=Starts(m.port) ? 1 : -1;
        }
        const auto surplus=[&](const Mouth& m) {
            return balance && Starts(m.port)==(balance>0) && count.at(m.anchor)==1 &&
                m.anchor<scene.pieces.size() && scene.pieces[m.anchor].shape;
        };
        using Choice=std::tuple<bool,int,std::size_t,std::size_t>;
        std::vector<Choice> choices;
        for (std::size_t i=0;i<mouths.size();++i) for (std::size_t j=i+1;j<mouths.size();++j) {
            auto a=mouths[i].port,b=mouths[j].port;
            if (!path && Starts(a)==Starts(b)) continue;
            if ((oppositeBanks.contains(a) && oppositeBanks.at(a)!=b) ||
                (oppositeBanks.contains(b) && oppositeBanks.at(b)!=a)) continue;
            if (path && (mouths[i].anchor==mouths[j].anchor ||
                (crossingEnds.contains(a) && crossingEnds.at(a)==b))) continue;
            const auto delta=b.cell-a.cell;
            const auto u=GridStep(a.facing),v=GridStep(b.facing);
            if (network && (u==v || Dot(delta,u)<=0 || Dot(delta,v)>=0)) continue;
            if (network && u+v==Point{} && 2*Dot(delta,u)<std::abs(u.x*delta.y-u.y*delta.x)) continue;
            const int alignment=std::max(0,-Dot(delta,u))+std::max(0,Dot(delta,v));
            // Two banks of a shallow crossing leave the same end in
            // parallel. Closing across the deck would consume its other end.
            const bool bank=family==Family::Shore && mouths[i].anchor==mouths[j].anchor && u==v;
            // The two tips of a short stroke are close in Euclidean
            // space. A return, however, has to wrap the whole stroke.
            // Compare that cost with joining distinct retained strokes.
            const bool stroke=!path && mouths[i].anchor==mouths[j].anchor &&
                mouths[i].anchor<scene.pieces.size() && scene.pieces[mouths[i].anchor].shape;
            const bool wrap=stroke && (alignment || u==v || Length(delta)<=2*CliffPortApproach);
            const bool parallel=!path && u==v && mouths[i].anchor!=mouths[j].anchor;
            const bool apart=parallel && (Dot(delta,Direction[CliffOutward(a)])>0)==(ProfileFor(family).heightStep!=0);
            // Two tips pointing away from one another need a return
            // turn before they can cross to the next run. Charge its
            // transverse travel, otherwise nearly superposed parallel
            // ledges splice diagonally through each other's landings.
            const bool away=!path && u+v==Point{} && Dot(delta,u)<0 && mouths[i].anchor!=mouths[j].anchor;
            const int lateral=std::abs(u.x*delta.y-u.y*delta.x);
            const int drift=network ? lateral+std::abs(v.x*delta.y-v.y*delta.x) : away ? lateral : 0;
            const int size=std::clamp(Length(delta)+3,8,16);
            const int detour=2*std::min(24,2*size)+4*(size/2);
            // A smooth bend across two axes is shorter than its box
            // perimeter. Avoid cutting between adjacent independent bays
            // merely because their northern edges happen to line up.
            const int distance=Length(delta)-(path ? 0 : std::min(std::abs(delta.x),std::abs(delta.y))/2);
            const auto score=distance+3*alignment+drift+(u+v!=Point{} && !bank ? path ? 4 : 2 : 0)
                +(wrap ? detour : 0)+(apart ? detour+16 : parallel ? 12 : 0);
            choices.emplace_back(surplus(mouths[i]) || surplus(mouths[j]),score,i,j);
        }
        std::ranges::sort(choices);
        std::vector<bool> joined(mouths.size());
        // A successful splice turns two retained strokes into a single
        // longer stroke. Its last two tips must enclose the combined run.
        std::set<std::pair<std::size_t,std::size_t>> streets;
        std::map<std::size_t,int> straight;
        std::vector<std::size_t> runs;
        std::map<std::size_t,std::size_t> openings;
        for (const auto& mouth : mouths) {
            runs.push_back(mouth.anchor);
            if (const auto it=cutOfRun.find(mouth.anchor);it!=cutOfRun.end())
                openings.emplace(*it);
        }
        // A direct continuation of either bank takes precedence over a
        // return across an inlet. Otherwise two more distant markers can
        // be joined to each other as a separate pond.
        if (std::ranges::any_of(openings,[&](const auto& entry){return !cuts[entry.second].opposite;})) {
            std::stable_partition(choices.begin(),choices.end(),[&](const Choice& choice) {
                const auto& [cropped,score,i,j]=choice;
                const auto a=mouths[i].port,b=mouths[j].port;
                const auto d=b.cell-a.cell,u=GridStep(a.facing);
                return !cropped && a.facing==(b.facing^2) && Dot(d,u)>0 &&
                    std::abs(d.x*u.y-d.y*u.x)<=Dot(d,u);
            });
        }
        const auto facesEdge=[&](CliffPort p) {
            const auto end=perimeter.find(area);
            if (end==perimeter.end()) return false;
            const auto first=ApproachEdge(p,1);
            const auto origin=Starts(p) ? first.End() : first.Start();
            return std::ranges::any_of(end->second,[&](Point v) {
                return Dot(v-origin,GridStep(p.facing))>0 && Dot(v-origin,Direction[first.outward])>=0;
            });
        };
        // A completed two-sided seat (including a freshly spanned
        // opening) belongs to a rim even when it has no ordinary tile
        // index. Its remaining mouth follows the joined run, too.
        const auto rim=[&](std::size_t owner) {
            if (owner<scene.pieces.size()) return scene.pieces[owner].shape!=nullptr;
            return std::ranges::count(mouths,owner,&Mouth::anchor)==2;
        };
        for (const auto& [cropped,score,i,j] : choices) {
            if (joined[i] || joined[j]) continue;
            // Keep both sides available when there is a second opening
            // or both tips can reach the physical perimeter.
            Passage passage;
            bool inlet=false;
            const auto left=openings.find(runs[i]),right=openings.find(runs[j]);
            if (left!=openings.end() && right!=openings.end()) {
                inlet=left->second==right->second;
                if (inlet) {
                    if (cuts[left->second].opposite || (facesEdge(mouths[i].port) && facesEdge(mouths[j].port))) continue;
                } else passage={{left->second,right->second}};
            } else if (left!=openings.end() || right!=openings.end()) {
                // On the way to a retained intermediate stroke, share
                // this opening's width and phase across the two flanks.
                const auto id=left!=openings.end() ? left->second : right->second;
                passage={{id,cuts.size()}};
            }
            const auto street=std::minmax(mouths[i].anchor,mouths[j].anchor);
            if (network && streets.contains(street)) continue;
            auto a=mouths[i].port,b=mouths[j].port;
            if (!path && !Starts(a)) std::swap(a,b);
            const bool same=runs[i]==runs[j] ||
                (mouths[i].piece>=scene.pieces.size() && mouths[j].piece>=scene.pieces.size() && mouths.size()==2);
            const bool retained=same && (mouths[i].anchor!=mouths[j].anchor ||
                (mouths[i].anchor<scene.pieces.size() && scene.pieces[mouths[i].anchor].shape));
            const bool stroke=retained && mouths[i].anchor==mouths[j].anchor;
            const bool returnRun=retained && a.facing==(b.facing^2) && Dot(b.cell-a.cell,GridStep(a.facing))<=0;
            const bool shelf=headReturns.contains(a);
            const bool banks=shelf || (!path && a.facing==b.facing && mouths[i].anchor!=mouths[j].anchor &&
                mouths[i].anchor<scene.pieces.size() && mouths[j].anchor<scene.pieces.size() &&
                std::abs(Dot(b.cell-a.cell,GridStep(a.facing)))<=2 && Length(b.cell-a.cell)>2*CliffPortApproach);
            const bool wrap=inlet || mouths[i].anchor==mouths[j].anchor || returnRun || banks ||
                (same && !retained);
            if (stroke && perimeter.contains(area)) {
                // Two nearby physical exits can replace a long return.
                // Keep both decisions atomic, never strand its other end.
                const int reach=std::clamp(Length(a.cell-b.cell)+2,8,16)*2;
                auto head=ToPerimeter(mouths[i],reach);
                if (head) {
                    const auto saved=reserved;
                    for (auto edge : head->guide.Edges()) { Hold(edge.high); Hold(edge.Low()); }
                    auto tail=ToPerimeter(mouths[j],reach);
                    reserved=saved;
                    if (tail) {
                        HoldExit(std::move(*head));
                        HoldExit(std::move(*tail));
                        joined[i]=joined[j]=true;
                        continue;
                    }
                }
            }
            if ((family==Family::Highway && HighwayDetour(datum,a,b)) ||
                (path ? Road(family,datum,a,b,{},network ? mouths : std::span<const Mouth>{}) :
                    Boundary(family,datum,a,b,wrap,inlet || stroke || returnRun || banks,passage))) {
                if (shelf) approachRims.push_back(plan.boundaries.size()-1);
                joined[i]=joined[j]=true;
                if (network) streets.insert(street);
                if (network && family==Family::Highway && a.facing==(b.facing^2) &&
                    Dot(b.cell-a.cell,GridStep(a.facing))!=Length(b.cell-a.cell)) {
                    // An offset consumes two bends. Give the through
                    // tails their real run-out before capping either.
                    straight[mouths[i].anchor]=straight[mouths[j].anchor]=2*CliffRules::Highway().cellsPerBend;
                }
                if (!path && !same && rim(runs[i]) && rim(runs[j])) {
                    const auto next=runs[j],root=runs[i];
                    if (openings.contains(next)) openings.emplace(root,openings.at(next));
                    std::ranges::replace(runs,next,root);
                }
            }
        }
        for (std::size_t k=0;k<mouths.size();++k) if (!joined[k]) {
            if (path) {
                if (network || scene.approaches.contains(mouths[k].port)) {
                    const auto& m=mouths[k];
                    int run=straight[m.anchor];
                    if (network && family==Family::Highway && m.piece<scene.pieces.size()) {
                        const auto* shape=scene.pieces[m.piece].shape;
                        if (shape && shape->ports[0].facing!=(shape->ports[1].facing^2))
                            run=std::max(run,CliffRules::Highway().cellsPerBend);
                    }
                    Extend(m,true,run);
                }
                else ExitRoad(mouths[k],2*map.Extent());
            } else {
                std::optional<std::size_t> opening;
                if (const auto it=openings.find(runs[k]);it!=openings.end()) opening=it->second;
                if (auto arc=ToPerimeter(mouths[k],2*map.Extent(),opening)) HoldExit(std::move(*arc));
            }
        }
    }

    // A closed shore or escarpment can surround a read-only patch of
    // ordinary land. Give that land its own oppositely oriented rim.
    // Only the socket polygon and protected footprints enter planning.
    // Paving and side propagation remain common to all rings.
    void PreserveEnclaves(const BoundaryProfile& profile,int datum,std::span<const Point> outline,
        const auto& winding) {
        const bool wet=profile.fillWater[BoundaryProfile::LeftLayer];
        if (wet && profile.heightStep) return;
        const auto [xmin,xmax]=std::ranges::minmax(outline,{},&Point::x);
        const auto [ymin,ymax]=std::ranges::minmax(outline,{},&Point::y);
        const auto inside=[&](Point p) {return wet ? winding(p)<0 : winding(p)>0;};
        const int margin=profile.curve.cornerRoom+1;
        std::vector<RegionSpan> dry;
        for (int y=ymin.y/2;y<=ymax.y/2;++y) for (int x=xmin.x/2;x<=xmax.x/2;++x) {
            const Point p{x,y};
            if (!map.Contains(p)) continue;
            const auto i=map.Index(p);
            if (scene.editable[i] || scene.exterior[i] || (!wet && scene.heightOnly[i]) || scene.cells[i].tile ||
                scene.cells[i].elevation!=datum || !inside(p)) continue;
            for (int d=-margin;d<=margin;++d) {
                const int pad=margin-std::max(0,std::abs(d)-1);
                dry.push_back({p.y+d,p.x-pad,p.x+pad+1});
            }
        }
        if (dry.empty()) return;
        for (const auto& rim : OutlineRegionSpans(UnionRegionSpans(std::move(dry)),wet)) {
            const auto& edges=rim.Edges();
            if (!rim.closed || edges.empty() || !std::ranges::all_of(edges,[&](auto e){
                return Free(e.high) && Free(e.Low()) && inside(e.Low()) && inside(e.high);
            })) continue;
            for (auto e : edges) { Hold(e.high); Hold(e.Low()); }
            plan.boundaries.push_back({Contour(datum,true,edges,wet ? unsigned(datum+1) : 0u,profile.heightStep),{}});
        }
    }

    // An already closed circuit has no free tip to announce a repair.
    // Recover its selected faces from the physical outline. Remember the
    // dry side too, so a newly filled shore can receive its beach apron.
    void FindBareFaces(RetainedRing& ring,const BoundaryProfile& profile,std::span<const Point> outline,
        const auto& winding,std::vector<bool>& repair) const {
        const auto [xmin,xmax]=std::ranges::minmax(outline,{},&Point::x);
        const auto [ymin,ymax]=std::ranges::minmax(outline,{},&Point::y);
        const auto include=[&](Point p,int area) {
            if (ring.areas.contains(area) || p.x*2<xmin.x || p.x*2>xmax.x || p.y*2<ymin.y || p.y*2>ymax.y) return;
            const int turn=winding(p);
            if (!turn) return;
            const int side=turn>0 ? BoundaryProfile::RightLayer : BoundaryProfile::LeftLayer;
            if (!profile.fillWater[side] &&
                scene.cells[map.Index(p)].elevation==ring.datum+side*profile.heightStep) return;
            ring.areas.insert(area);
            repair[area]=true;
        };
        std::set<int> adjacent;
        for (auto id : ring.pieces) {
            const auto& piece=scene.pieces[id];
            for (const auto& f : piece.shape->frames) for (auto d : Direction) {
                const auto near=piece.origin+f.offset+d;
                if (!map.Contains(near)) continue;
                const auto area=scene.components[map.Index(near)];
                if (area<0) continue;
                adjacent.insert(area);
                include(near,area);
            }
        }
        // A crop strictly inside a bare face is still part of the repair.
        // Never start an independent road in the middle of a future lake.
        for (std::size_t area=0;area<scene.areas.size();++area)
            include(scene.areas[area].front(),static_cast<int>(area));
        if (ring.areas.empty()) return;
        for (const auto area : adjacent) {
            repair[area]=true;
            if (profile.needsFlatApron) ring.areas.insert(area);
        }
    }

    // Trace the original images and the proposed joins in their actual
    // order. A pair of selected tips can finish a ring, or it can be the
    // only visible interval of a longer stroke that continues off-mask.
    static auto TurnOf(std::span<const Point> outline) {
        return [outline](Point at) {
            int winding=0;
            auto prev=outline.back();
            for (auto p : outline) {
                winding+=WindingStep(prev,p,at+at);
                prev=p;
            }
            return winding;
        };
    }

    void SurveyRims(std::vector<bool>& repair) {
        // A through channel needs two reciprocal runs. An inlet needs
        // one continuous return to the other side of its own opening.
        // In either case an unpaired socket cannot authorize a wet face.
        struct ThroughRun {
            std::vector<std::size_t> arcs;
            std::vector<Point> outline;
        };
        std::map<std::pair<std::size_t,std::size_t>,ThroughRun> through;
        const auto physical=cuts.size();
        const auto count=plan.boundaries.size();
        for (std::size_t i=0;i<count;++i) {
            const auto& arc=plan.boundaries[i];
            if (!arc.mouths) continue;
            const auto [a,b]=*arc.mouths;
            AddRun(ProfileFor(arc.guide).family,arc.guide.low,a,Across(b),i,false);
        }
        std::set<Socket> seen;
        for (const bool cycle : {false,true}) for (const auto& [root,item] : graph) {
            if (seen.contains(root) || linkedEnds.contains(root)!=cycle) continue;
            const auto [family,datum,port]=root;
            RetainedRing ring{family,datum};
            std::vector<std::size_t> arcs;
            // Use half-cell coordinates throughout, including the short
            // connection from a port centre to a guide vertex.
            std::vector<Point> outline;
            auto key=root;
            while (graph.contains(key) && seen.insert(key).second) {
                const auto& step=graph.at(key);
                outline.push_back(InterfacePoint(std::get<2>(key)));
                if (step.retained) {
                    ring.pieces.push_back(step.index);
                    const auto& p=scene.pieces[step.index];
                    FollowNativeTrace(*p.shape,Starts(p.shape->ports.front()),p.origin,
                        [&](Point at){outline.push_back(at);});
                } else {
                    arcs.push_back(step.index);
                    const auto& edges=plan.boundaries[step.index].guide.Edges();
                    for (auto e : edges) outline.push_back(e.Start()+e.Start()-Point{1,1});
                    outline.push_back(edges.back().End()+edges.back().End()-Point{1,1});
                }
                key=step.next;
            }
            if (ring.pieces.empty()) continue;
            // A crop through the last gap can close the physical ring
            // before the whole interior is editable. Fixture seats, on
            // the other hand, must always have both of their landings.
            if (key==root || (!scene.fixtureFrames.contains(Across(port).cell) &&
                !scene.fixtureFrames.contains(std::get<2>(key).cell)))
                for (auto id : arcs) plan.boundaries[id].canDeferSurface=true;
            if (key!=root) {
                const auto a=cutAt.find(root),b=cutAt.find(key);
                const auto reachesEdge=[&](int side) {
                    if (std::ranges::any_of(arcs,[&](auto i){return plan.boundaries[i].perimeterEnd==side;}))
                        return true;
                    const auto& p=scene.pieces[side ? ring.pieces.back() : ring.pieces.front()];
                    const auto tip=side ? std::get<2>(key) : Across(port);
                    return p.shape->DirectExit(map.Bounds(),p.origin,tip) ||
                        p.shape->EdgeContact(map.Bounds(),p.origin,tip.cell).has_value();
                };
                if ((a!=cutAt.end() || b!=cutAt.end()) &&
                    (a!=cutAt.end() || reachesEdge(0)) && (b!=cutAt.end() || reachesEdge(1))) {
                    const auto from=a==cutAt.end() ? physical : a->second;
                    const auto to=b==cutAt.end() ? physical : b->second;
                    through.emplace(std::pair{from,to},ThroughRun{std::move(arcs),std::move(outline)});
                    continue;
                }
                // A perimeter-backed shelf still has an exposed low
                // face. Its outer bank can run out to the same physical
                // edge, independently of the selected window.
                const auto& profile=ProfileFor(family);
                const auto center=Point{map.Extent(),map.Extent()};
                if (profile.fillWater[0] && !arcs.empty() &&
                    DirectedAreaTerm(outline.back()-outline.front(),center-outline.front())<0 &&
                    std::ranges::any_of(arcs,[&](auto id){return plan.boundaries[id].perimeterEnd>=0;})) {
                    // The editable interior lies on the wet side of the
                    // directed chord. Include the retained run itself in
                    // the offset, even when it is a narrow edge island.
                    for (auto id : ring.pieces) {
                        const auto& input=scene.pieces[id];
                        for (const auto& f : input.shape->frames) perimeterBanks.insert(input.origin+f.offset);
                    }
                    const auto& arc=plan.boundaries[arcs.front()];
                    const auto entry=Across(arc.mouths->at(arc.perimeterEnd==0)).cell;
                    auto& points=margins[{scene.components[map.Index(entry)],datum,Family::Shore}];
                    for (auto p : outline) points.push_back({p.x/2,p.y/2});
                }
                continue;
            }
            const auto turn=TurnOf(outline);
            const auto& profile=ProfileFor(family);
            if (arcs.empty()) {
                FindBareFaces(ring,profile,outline,turn,repair);
                if (ring.areas.empty()) continue;
            } else {
                // All the gaps may be corners, leaving only retained
                // frames in contact with the enclosed floor. Treat all
                // the physical contacts as one ring during final fill.
                for (auto id : arcs) {
                    auto& arc=plan.boundaries[id];
                    arc.ring=plan.rings.size();
                    const auto entry=Across(arc.mouths->front()).cell;
                    ring.areas.insert(scene.components[map.Index(entry)]);
                }
            }
            if (profile.heightStep && profile.fillWater[BoundaryProfile::LeftLayer] && !arcs.empty()) {
                int area=0;
                auto prev=outline.back();
                for (auto p : outline) {
                    area+=DirectedAreaTerm(prev,p);
                    prev=p;
                }
                if (area>0 && ring.areas.size()==1) {
                    auto& points=margins[{*ring.areas.begin(),datum,Family::Shore}];
                    for (auto p : outline) points.push_back({p.x/2,p.y/2});
                }
            }
            plan.rings.push_back(std::move(ring));
            PreserveEnclaves(profile,datum,outline,turn);
        }
        for (const auto& [ends,bank] : through) {
            const auto [a,b]=ends;
            if (a>b || !through.contains({b,a})) continue;
            auto& channel=plan.channels.emplace_back();
            channel.datum=cuts[a].datum;
            if (b==physical)
                channel.cuts[1]=ExitSection(cuts[a],through.at({b,a}).outline.front(),bank.outline.back());
            else if (b!=a) channel.cuts[1]=std::move(cuts[b].edges);
            channel.cuts[0]=std::move(cuts[a].edges);
            wetWindows.push_back(channel.cuts.front().front().high);
            // An intact bank can already separate three different edit
            // components. The water is bounded by both banks even when
            // the previous application finished the last missing socket.
            for (const auto& cut : channel.cuts) for (auto edge : cut) {
                const auto id=scene.components[map.Index(edge.high)];
                if (id>=0) channel.areas.insert(id);
            }
            // Close the directed outline only for face incidence. A
            // protected island between the banks gets the same opposite
            // rim as in an ordinary enclosed body of water.
            std::vector<Point> outline;
            const auto append=[&](const ThroughRun& run,const std::vector<RimEdge>& cut) {
                outline.insert(outline.end(),run.outline.begin(),run.outline.end());
                for (auto it=cut.rbegin();it!=cut.rend();++it)
                    outline.push_back(it->End()+it->End()-Point{1,1});
                if (!cut.empty()) outline.push_back(cut.front().Start()+cut.front().Start()-Point{1,1});
                for (const auto index : run.arcs) {
                    const auto& arc=plan.boundaries[index];
                    const auto entry=Across(arc.mouths->at(arc.perimeterEnd==0)).cell;
                    channel.areas.insert(scene.components[map.Index(entry)]);
                }
            };
            if (a!=b) append(bank,channel.cuts[1]);
            append(through.at({b,a}),channel.cuts[0]);
            PreserveEnclaves(ProfileFor(Family::Shore),channel.datum,outline,TurnOf(outline));
            if (b==physical)
                std::erase_if(channel.cuts[1],[&](RimEdge e){return !e.InMap(map);});
        }
        // Sand and already filled water can isolate the dry side from
        // every editable socket. On reapplying the same mask it is still
        // part of this repair, not a new site for roads or relief.
        if (!wetWindows.empty()) {
            std::vector<bool> seenCells(scene.cells.size());
            for (auto seed : wetWindows) seenCells[map.Index(seed)]=true;
            for (std::size_t i=0;i<wetWindows.size();++i) {
                const auto p=wetWindows[i];
                const auto id=scene.components[map.Index(p)];
                if (id>=0) repair.at(id)=true;
                for (auto d : Direction) {
                    const auto q=p+d;
                    if (!map.Contains(q)) continue;
                    const auto index=map.Index(q);
                    if (scene.selected[index] && !seenCells[index]) {
                        seenCells[index]=true;
                        wetWindows.push_back(q);
                    }
                }
            }
        }
    }

    // The same offset used for a closed coast can have a retained
    // opening. Keep its outer run around the channel, then splice its
    // two shoulders to the true transition mouths in Boundary().
    void JoinOpenBanks(int datum,const std::vector<OpenBank>& banks,const Contour& rim) {
        const auto& edges=rim.Edges();
        const auto n=edges.size();
        // Several crossings can share one body of water. Measure the
        // two cuts local to each opening, then walk the outer contour
        // in order rather than closing through a neighbouring island.
        std::map<std::size_t,CliffPort> breaks;
        for (const auto& [a,b,axis] : banks) {
            const auto front=ApproachEdge(a,1).End(),tail=ApproachEdge(b,1).Start();
            const int cut=std::max(Dot(front,axis),Dot(tail,axis))+CliffPortApproach;
            for (auto port : {a,b}) {
                const bool first=Starts(port);
                const auto tip=first ? front : tail;
                std::optional<std::pair<int,std::size_t>> nearest;
                for (std::size_t i=0;i<n;++i) {
                    const auto p=edges[i].Start();
                    if (Dot(p,axis)!=cut) continue;
                    const auto q=first ? edges[i].End() : edges[(i+n-1)%n].Start();
                    if (Dot(q,axis)<=cut) continue;
                    const auto distance=std::pair{Length(p-tip),i};
                    if (!nearest || distance<*nearest) nearest=distance;
                }
                if (!nearest || !breaks.emplace(nearest->second,port).second) return;
            }
        }
        const auto turn=[&](Point tip,Point step,Point target) {
            return tip+Offset(step,std::max(0,Dot(target-tip,step)));
        };
        for (auto it=breaks.begin();it!=breaks.end();++it) {
            const auto [l,a]=*it;
            if (!Starts(a)) continue;
            const auto [r,b]=*(std::next(it)==breaks.end() ? breaks.begin() : std::next(it));
            if (Starts(b)) return;
            const auto front=ApproachEdge(a,1).End(),tail=ApproachEdge(b,1).Start();
            std::vector<Point> goals{turn(front,GridStep(a.facing),edges[l].Start())};
            for (auto i=l;i!=r;i=(i+1)%n) goals.push_back(edges[i].Start());
            goals.push_back(edges[r].Start());
            goals.push_back(turn(tail,GridStep(b.facing),edges[r].Start()));
            if (!Boundary(Family::Shore,datum,a,b,false,false,{},std::move(goals))) return;
        }
    }

    void EncloseWetFaces() {
        using Key=std::tuple<int,int,Family>;
        std::map<Key,std::vector<OpenBank>> coasts;
        // A bridge links two islands through a fixed channel. Follow
        // their real wall sockets, including the span between the banks.
        for (const auto& crossing : scene.crossings) {
            const auto& span=crossing.span;
            // A broken elevated crossing over dry abutments still
            // needs open water in its gap. The bank may pass under
            // a level deck. A cliff or other fixed frame never may.
            if (span.scenic && !span.WetHead(0)) {
                const auto [first,last]=*span.scenic;
                int area=-1;
                for (int r=first;r<=last && area<0;++r) area=scene.components[map.Index(span.At(r))];
                if (area>=0) {
                    auto& points=margins[{area,span.Floor(),Family::Shore}];
                    for (int r=first;r<=last;++r) points.push_back(span.At(r));
                    for (int r=span.DeckFirst();r<span.DeckPast();++r) {
                        if (r>=first && r<=last) continue;
                        for (int k=-1;k<=1;++k) plan.overhead.emplace(span.At(r,k),span.level);
                    }
                }
            }
            if (!span.WetHead(0) || !span.WetHead(span.Length())) continue;
            std::map<CliffPort,int> lips;
            for (int side : {0,1}) {
                const auto p=side ? span.last : span.first;
                const auto wall=BridgeSpan::HeadWall({p,(span.AlongX() ? 1 : 2)^(side*2)});
                lips.emplace(PortAtEdge(wall.front(),true),side);
                lips.emplace(PortAtEdge(wall.back(),false),side);
            }
            for (const auto& arc : plan.boundaries) {
                if (!arc.mouths || !lips.contains(arc.mouths->front()) || !lips.contains(arc.mouths->back())) continue;
                const auto area=scene.components[map.Index(Across(arc.mouths->front()).cell)];
                const bool pool=lips.at(arc.mouths->front())!=lips.at(arc.mouths->back());
                const Key key{area,span.Floor(),pool ? Family::Cliff : Family::Shore};
                const auto it=openBanks.find(&span);
                auto& points=margins[key];
                for (auto e : arc.guide.Edges()) points.push_back(pool ? e.high : e.Low());
                const int approach=pool ? std::max(CliffPortApproach,MapGenBridgeTiles::HighApproachDepth[span.paved]) : 0;
                for (int r=-approach;r<=span.Length()+approach;++r) points.push_back(span.At(r));
                if (it!=openBanks.end()) {
                    coasts[key].push_back(it->second);
                    for (auto tip : {it->second.first,it->second.last}) points.push_back(ApproachEdge(tip,1).Low());
                }
            }
        }
        const auto banks=OtherBanks();
        for (const auto& [key,points] : margins) {
            const bool open=coasts.contains(key);
            const auto [area,datum,family]=key;
            const auto& profile=ProfileFor(family);
            const int radius=profile.ContactWidth()+profile.curve.minimumShoulder;
            const bool raised=profile.heightStep!=0;
            // Preserve existing water and user-authored banks. A nearby
            // shore or water transition already specifies that boundary.
            const auto hasBank=[&](Point p) {
                if (!map.Contains(p)) return false;
                const auto& c=scene.cells[map.Index(p)];
                const auto* art=rules.DecodeShape(c.tile);
                return !perimeterBanks.contains(p) && !scene.fixtureFrames.contains(p) && c.elevation==datum && (rules.IsWaterFrame(c.tile,c.subTile) ||
                    (art && art->family==Family::Shore));
            };
            if (!open && !raised && std::ranges::any_of(points,[&](Point p) {
                return std::ranges::any_of(Direction,[&](Point d){return hasBank(p+d);});
            })) continue;
            std::vector<RegionSpan> margin;
            for (auto p : points) for (int dy=-radius;dy<=radius;++dy) {
                const int pad=radius-std::max(0,std::abs(dy)-radius/2);
                margin.push_back({p.y+dy,p.x-pad,p.x+pad+1});
            }
            // Clip the outer guide to the selected outline, leaving the
            // outside incident row for a real bank. A cut through the
            // margin must not discard the whole pond. The inner wall
            // and any protected islands still have their own contacts.
            // Keep the off-map closure until the common diamond clip.
            // Cutting it to the last editable row would draw a spurious
            // bank along the map edge, across the wall's exit.
            const auto inside=[&](Point p){return (!open || map.Contains(p)) && InsideBankLimit(p,banks);};
            std::vector<RegionSpan> clipped;
            for (const auto row : UnionRegionSpans(std::move(margin))) {
                int start=row.first;
                for (int x=row.first;x<row.past;++x) {
                    const Point p{x,row.y};
                    if (inside(p) && std::ranges::all_of(Direction,[&](Point d){
                        return inside(p+d) && (!open || std::ranges::all_of(Direction,[&](Point e){
                            return inside(p+d+e);
                        }));
                    })) continue;
                    if (start<x) clipped.push_back({row.y,start,x});
                    start=x+1;
                }
                if (start<row.past) clipped.push_back({row.y,start,row.past});
            }
            for (const auto& rim : OutlineRegionSpans(clipped,raised)) {
                const auto& edges=rim.Edges();
                if (!rim.closed || (raised ? TwiceDirectedArea(edges)<=0 : TwiceDirectedArea(edges)>=0)) continue;
                // A crop or a protected start can sever a piece of the
                // offset. Only a loop enclosing an actual contact belongs
                // to the sketch, regardless of how small that loop is.
                if (std::ranges::none_of(points,[&](Point p){return Encloses(rim,p);})) continue;
                if (open) {
                    std::vector<OpenBank> openings;
                    for (const auto& bank : coasts.at(key))
                        if (Encloses(rim,ApproachEdge(bank.first,1).Low())) openings.push_back(bank);
                    if (!openings.empty()) {
                        JoinOpenBanks(datum,openings,rim);
                        continue;
                    }
                }
                const auto clear=[&](Point p) {
                    return (Free(p) || (!raised && plan.overhead.contains(p))) && scene.components[map.Index(p)]==area;
                };
                for (const auto& arc : ClipContourToMap(map,rim)) {
                    if (!std::ranges::all_of(arc.Edges(),[&](auto e){return clear(e.high) && clear(e.Low());})) continue;
                    for (auto e : arc.Edges()) { Hold(e.high); Hold(e.Low()); }
                    if (raised && arc.closed) approachRims.push_back(plan.boundaries.size());
                    plan.boundaries.push_back({Contour(datum,arc.closed,arc.Edges(),raised ? 0u : unsigned(datum+1),profile.heightStep),{}});
                }
            }
        }
    }

    void HillEntrance(SelectedBoundary& ring,const SelectionOptions& options) const {
        if (!options.connectivity || !options.slopes) return;
        const auto& edges=ring.guide.Edges();
        // A ramp owns a real interval of the closed contour, including
        // both wing ports. Keep a straight approach clear at either end.
        const int n=static_cast<int>(edges.size());
        int best=0;
        for (int start=0;start<n;) {
            const auto& entry=edges[start];
            int past=start+1;
            while (past<n && edges[past].outward==entry.outward) ++past;
            const int length=past-start;
            const auto& library=rules.Ramps(entry.outward);
            const int margin=std::max(1,std::min(CliffPortApproach,(length-7)/2));
            const int lanes=std::min({int(library.size())-1,1+options.slopes/25,length-6-2*margin});
            if (lanes>0 && length>best) {
                const auto& slope=library[lanes];
                const int first=start+(length-6-lanes)/2;
                const int last=first+5+lanes;
                const auto origin=edges[first].high-slope.ports[0].cell;
                const auto free=[&](Point p){return Flat(p+origin,ring.guide.low);};
                if (At(slope.ports[1],origin)==PortAtEdge(edges[last],false) &&
                    free(slope.upperLanding) && free(slope.lowerLanding) &&
                    std::ranges::all_of(slope.frames,[&](const auto& f){return free(f.offset);})) {
                    ring.ramp=PlannedRamp{{&slope,origin,ring.guide.low,entry.outward,
                        plan.boundaries.size()-1,first,last},{}};
                    best=length;
                }
            }
            start=past;
        }
    }

    bool Grow(const SelectionSeat& seat) {
        // Reuse the same oriented socket planner for a proposed body and
        // a body already in the editor. Never stage a disconnected arm.
        const auto before=reserved;
        const auto paths=plan.paths.size(),arcs=plan.boundaries.size();
        for (const auto& [p,c] : seat.frames) if (!Free(p)) return false;
        for (const auto& [p,c] : seat.frames) Hold(p);
        std::map<std::pair<Family,int>,std::vector<Mouth>> groups;
        for (const auto& socket : seat.sockets) {
            groups[{socket.family,socket.level}].push_back(
                {socket.family,socket.port,socket.level,scene.cells.size()});
        }
        for (const auto& [key,group] : groups) Match(group);
        const auto incident=2*(plan.boundaries.size()-arcs)+plan.paths.size()-paths;
        if (incident!=seat.sockets.size()) {
            plan.paths.erase(plan.paths.begin()+paths,plan.paths.end());
            plan.boundaries.erase(plan.boundaries.begin()+arcs,plan.boundaries.end());
            reserved=before;
            return false;
        }
        plan.seats.push_back(seat);
        return true;
    }

    // An intact patch can host an independent closed region. Clearance
    // is measured on the real mask, including islands, holes and objects.
    void Landforms(std::span<const Point> area,const SelectionOptions& options,std::vector<int>& room) {
        if (!options.cliffs && !options.water) return;
        const auto available=[&](Point p,int height){return Flat(p,height);};
        std::queue<Point> queue;
        for (const auto p : area) {
            const auto i=map.Index(p);
            for (int d=0;d<8;++d) if (!available(p+GridStep(d),scene.cells[i].elevation)) {
                room[i]=1;
                queue.push(p);
                break;
            }
        }
        while (!queue.empty()) {
            const auto p=queue.front();
            queue.pop();
            for (int d=0;d<8;++d) {
                const auto q=p+GridStep(d);
                if (!Free(q)) continue;
                const auto j=map.Index(q);
                if (room[j]) continue;
                room[j]=room[map.Index(p)]+1;
                queue.push(q);
            }
        }
        const int density=options.water+options.cliffs;
        int remaining=std::max(1,static_cast<int>(area.size())*density/140000);
        std::vector<Point> sites;
        for (auto p : area) if (room[map.Index(p)]>=7) sites.push_back(p);
        const auto rank=[&](Point p) {
            return std::pair{-room[map.Index(p)],CoordinateHash(p.x,p.y,options.seed)};
        };
        std::ranges::sort(sites,{},rank);
        int lakes=0,hills=0;
        if (!sites.empty()) {
            const auto p=sites.front();
            const auto i=map.Index(p);
            const int clearance=room[i]-1;
            auto feature=OpenSelectionFixture(rules,options,p,scene.components[i],scene.cells[i].elevation,clearance);
            if (feature && Grow(*feature)) {
                const int radius=feature->kind==SelectionSeat::WaterBridge ? 14 : 25;
                for (int y=-radius;y<=radius;++y) for (int x=-radius;x<=radius;++x) Hold(p+Point{x,y});
                if (feature->kind!=SelectionSeat::RoadRamp) ++lakes;
                if (feature->kind!=SelectionSeat::WaterBridge) ++hills;
                remaining=std::max(0,remaining-std::max(1,(2*radius+1)*(2*radius+1)*density/140000));
            }
        }
        for (const auto p : sites) {
            if (remaining==0) break;
            if (!Free(p)) continue;
            const auto salt=CoordinateHash(p.x,p.y,options.seed);
            const auto i=map.Index(p);
            const int level=scene.cells[i].elevation;
            const bool lake=options.water && (level>10 || !options.cliffs ||
                (lakes+hills ? lakes*options.cliffs<hills*options.water : int(salt%density)<options.water));
            if (!lake && level>10) continue;
            const int amount=lake ? options.water : options.cliffs;
            const int radius=std::min(room[i]-1,7+amount/10);
            bool clear=true;
            for (int y=-radius;y<=radius && clear;++y) for (int x=-radius;x<=radius;++x)
                if (!available(p+Point{x,y},level)) {clear=false; break;}
            if (!clear) continue;
            // Leave the native frames and their apron room to depart
            // from the noise guide without leaving the selected square.
            const int span=2*(radius-3);
            auto rings=PlanLandformRims(p,span,span-int(salt%std::max(1,span/4)),salt,lake);
            if (rings.size()!=1 || !rings.front().closed || rings.front().Edges().empty()) continue;
            plan.boundaries.push_back({Contour(level,true,rings.front().Edges(),lake ? unsigned(level+1) : 0u),{}});
            if (!lake) HillEntrance(plan.boundaries.back(),options);
            for (int y=-radius;y<=radius;++y) for (int x=-radius;x<=radius;++x) Hold(p+Point{x,y});
            if (lake) ++lakes; else ++hills;
            --remaining;
        }
    }

    // A fresh component may carry a real junction with stops. Its
    // mouths are authored by one fixture, never by two crossing paths.
    bool NewJunction(std::span<const Point> area,const SelectionOptions& options) {
        const int demand=std::max(options.highways,options.trails);
        if (!demand || !options.connectivity || area.empty()) return false;
        const auto salt=CoordinateHash(area.front().x,area.front().y,options.seed);
        if (int(salt%10000)>=demand*options.connectivity) return false;
        const PathFixture* node=nullptr;
        for (const auto& art : rules.PathFixtures()) {
            if (art.ports.size()<3 || art.frames.empty()) continue;
            int trails=0,roads=0;
            for (const auto& port : art.ports) if (port.seam.facing<4) {
                trails+=port.family==Family::Trail;
                roads+=port.family==Family::Highway;
            }
            if ((roads>0)!=(options.highways>0) || (trails>0)!=(options.trails>0) ||
                roads+trails!=int(art.ports.size())) continue;
            const auto rank=[&](const auto& piece) {
                return std::pair{piece.ports.size(),CoordinateHash(piece.tile,0,salt)};
            };
            if (!node || rank(art)>rank(*node)) node=&art;
        }
        if (!node) return false;
        int x=0,y=0;
        for (auto p : area) { x+=p.x; y+=p.y; }
        const Point center{x/int(area.size()),y/int(area.size())};
        std::vector<Point> sites(area.begin(),area.end());
        const auto rank=[&](Point p) {
            const auto hash=CoordinateHash(p.x,p.y,salt);
            return std::pair{Length(p-center)+int(hash%8),hash};
        };
        std::ranges::sort(sites,{},rank);
        for (const auto site : sites) {
            const auto origin=site-node->Anchor();
            const int level=scene.cells[map.Index(site)].elevation;
            if (!std::ranges::all_of(node->frames,[&](const auto& f){return Flat(origin+f.offset,level);})) continue;
            SelectionSeat seat{SelectionSeat::Crossing,scene.components[map.Index(site)]};
            std::vector<PathEnd> stops;
            for (const auto& arm : node->ports) {
                const auto port=At(arm.seam,origin);
                const auto step=GridStep(port.facing);
                const auto& road=*CliffRules::Material(arm.family);
                const int quantity=arm.family==Family::Trail ? options.trails : options.highways;
                int span=0;
                for (auto p=port.cell+step;Lane(p,port.facing,road,level);p=p+step) ++span;
                const int length=span-(span*(100-quantity))/180;
                std::optional<PathEnd> cap;
                for (int d=length;d>road.lanes && !cap;--d)
                    cap=Stop(arm.family,port.cell+Point{d*step.x,d*step.y},port.facing^2,level);
                if (!cap) break;
                seat.sockets.push_back({port,arm.family,level});
                stops.push_back(*cap);
            }
            if (stops.size()!=node->ports.size()) continue;
            const auto before=reserved;
            const auto first=plan.paths.size();
            for (const auto& f : node->frames) {
                const auto p=origin+f.offset;
                Hold(p);
                seat.frames.emplace_back(p,MapCell{node->tile,f.subTile,static_cast<std::uint8_t>(level),f.slope});
            }
            for (std::size_t k=0;k<stops.size();++k) {
                const auto& s=seat.sockets[k];
                if (Road(s.family,level,s.port,stops[k].Mouth(),{stops[k]})) continue;
                plan.paths.erase(plan.paths.begin()+first,plan.paths.end());
                reserved=before;
                return false;
            }
            plan.seats.push_back(std::move(seat));
            return true;
        }
        return false;
    }

    void NewRoad(std::span<const Point> area,Family family,int density,std::uint32_t seed) {
        if (!density) return;
        const auto& profile=*CliffRules::Material(family);
        struct Run { Point start; int d,level,length; std::uint32_t rank; };
        std::vector<Run> runs;
        for (auto p : area) for (int d : {1,2}) {
            const auto step=GridStep(d);
            const int level=scene.cells[map.Index(p)].elevation;
            if (!Lane(p,d,profile,level) || Lane(p-step,d,profile,level)) continue;
            int length=0;
            for (auto q=p;Lane(q,d,profile,level);q=q+step) ++length;
            if (length>=2*profile.lanes+1) runs.push_back({p,d,level,length,CoordinateHash(p.x,p.y,seed+d)});
        }
        std::ranges::sort(runs,{},[](const Run& a){return std::pair{-a.length,a.rank};});
        for (const auto& run : runs) {
            const auto step=GridStep(run.d);
            const auto at=[&](int offset){return run.start+Point{step.x*offset,step.y*offset};};
            const int inset=(run.length-1)*(100-density)/300;
            std::optional<PathEnd> a,b;
            for (int k=inset;k<run.length/2 && !a;++k) a=Stop(family,at(k),run.d,run.level);
            for (int k=run.length-1-inset;k>run.length/2 && !b;--k) b=Stop(family,at(k),run.d^2,run.level);
            if (a && b && Road(family,run.level,a->Mouth(),b->Mouth(),{*a,*b})) break;
        }
    }
};
}

SelectionPlan PlanSelection(const MapDomain& map,const CliffRules& rules,SelectionScene& scene,const SelectionOptions& options)
{
    PlanningSpace space{map,rules,scene,options,std::vector<bool>(scene.cells.size()),{}};
    for (auto p : scene.deckFloor) space.Hold(p);
    space.IndexPerimeter();
    space.IndexRetained();
    PlanningSpace::MouthGroups groups;
    std::vector<bool> assigned(scene.mouths.size());
    for (const auto& seat : SelectionSeats(map,rules,scene,options)) if (space.Seat(seat)) {
        for (auto k : seat.tips) assigned[k]=true;
        if (seat.tips.empty() && seat.pairedTransition) {
            const auto owner=std::numeric_limits<std::size_t>::max()-space.plan.seats.size();
            for (const auto& s : seat.sockets) groups[{seat.area,s.family,s.level}].push_back({s.family,s.port,s.level,owner});
        }
        if (seat.wings.empty()) continue;
        const auto owner=seat.wings.front();
        for (auto& m : scene.mouths)
            if (std::ranges::find(seat.wings,m.anchor)!=seat.wings.end()) m.anchor=owner;
        // The opposite side of a single drawn wing supplies a new
        // public socket. It belongs to the same rim but is not a
        // second user-supplied tip in the completion statistics.
        if (seat.tips.empty()) for (const auto& s : seat.sockets)
            groups[{seat.area,s.family,s.level}].push_back({s.family,s.port,s.level,owner});
    }
    for (std::size_t i=0;i<scene.mouths.size();++i) {
        if (assigned[i]) continue;
        const auto& m=scene.mouths[i];
        const auto component=scene.components[map.Index(Across(m.port).cell)];
        groups[{component,m.family,m.datum}].push_back(m);
    }
    space.IndexCrossings(groups);
    // Use the same landing clearance in the guide as in the native
    // footprint check. These rows are free for the road phase again.
    std::vector<Point> aisles;
    const auto keepLandings=[&](const auto& landings) {
        for (const auto& [p,z] : landings) if (space.Free(p)) {
            space.landingLevels.emplace(p,z);
            aisles.push_back(p);
            space.Hold(p);
        }
    };
    keepLandings(scene.landings);
    for (const auto& seat : space.plan.seats) keepLandings(seat.landings);
    for (auto& [key,group] : groups) {
        if (CliffRules::Material(std::get<1>(key))) continue;
        std::set<std::size_t> blocked;
        for (const auto& m : group)
            if (m.anchor<scene.pieces.size() && scene.pieces[m.anchor].shape && space.BlockedContact(m))
                blocked.insert(m.anchor);
        std::erase_if(group,[&](const Mouth& m){return blocked.contains(m.anchor) || space.shoreEnds.contains(m.port);});
        space.Match(group);
    }
    space.SurveyRims(scene.repair);
    space.EncloseWetFaces();
    for (auto p : aisles) space.reserved[map.Index(p)]=false;
    space.HoldShoreApproaches();
    for (const auto& [key,group] : groups)
        if (CliffRules::Material(std::get<1>(key))) space.Match(group);
    std::vector<int> room(scene.cells.size());
    for (std::size_t i=0;i<scene.areas.size();++i) {
        if (scene.repair[i]) continue;
        const auto& area=scene.areas[i];
        const bool grade=options.cliffs && options.slopes && (bool(options.trails)!=bool(options.highways));
        const auto paths=space.plan.paths.size();
        if (!grade) space.NewJunction(area,options);
        space.Landforms(area,options,room);
        if (space.plan.paths.size()>paths || (grade && space.NewJunction(area,options))) continue;
        space.NewRoad(area,Family::Highway,options.highways,options.seed);
        space.NewRoad(area,Family::Trail,options.trails,options.seed);
    }
    // Pave straight extensions first so a turn sees the full run on
    // both sides of its retained fragments, regardless of input order.
    std::stable_partition(space.plan.paths.begin(),space.plan.paths.end(),[](const SelectedPath& path) {
        return CliffRules::Material(path.family)->cellsPerBend && path.Straight();
    });
    return std::move(space.plan);
}
}
