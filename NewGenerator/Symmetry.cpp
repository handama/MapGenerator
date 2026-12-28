#include "HeightField.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <limits>
#include <stdexcept>

namespace NewGenerator
{
// An inner bank can surround a residence, a lower terrace or a
// shared shore. The enclosing face and the whole orbit determine
// its mate. A terminal hollow is local and never enters this set.
void MapSymmetry::LinkThroughBanks(const std::map<int,const Contour*>& banks)
{
    std::map<int,int> image;
    for (const auto& [id,rim] : banks) {
        const auto& face=fronts[id];
        const int period=AccessOrder(id);
        const auto p=Map(face.inside,order/period);
        for (const auto& [other,bank] : banks) {
            const auto& peer=fronts[other];
            if (peer.low!=face.low || peer.enclosing!=fronts[face.enclosing].next ||
                period!=AccessOrder(other) || !Covers(std::span(bank,1),p)) continue;
            if (!image.emplace(id,other).second) { image.erase(id); break; }
        }
    }
    for (const auto& [id,rim] : banks) {
        int at=id;
        for (int k=0;k<AccessOrder(id);++k) {
            const auto nextBank=image.find(at);
            if (nextBank==image.end()) { at=-1; break; }
            at=nextBank->second;
        }
        auto& bank=fronts[id];
        if (at==id) bank.next=image.at(id);
        else {
            // Only existing enclosed floors need their own exit.
            // An open sector already drains to the outside bank.
            // Keep the planned outline and give an unmatched floor
            // a local access obligation, like a terminal hollow.
            bank.accessOrder=bank.entrances=1;
        }
    }
}

std::string_view MapSymmetry::Name() const
{
    switch (transform) {
    case Transform::MirrorXY: return "mirror-xy";
    case Transform::MirrorSum: return "mirror-sum";
    case Transform::MirrorX: return "mirror-x";
    case Transform::MirrorY: return "mirror-y";
    case Transform::Center: return "center";
    case Transform::Rotate: return "rotate";
    default: return "none";
    }
}

std::pair<double,double> MapSymmetry::Project(double x,double y,int k) const
{
    k=(k%order+order)%order;
    if (!k) return {x,y};
    switch (transform) {
    case Transform::MirrorXY: return {y,x};
    case Transform::MirrorSum: return {sum-y,sum-x};
    case Transform::MirrorX: return {sum-x,y};
    case Transform::MirrorY: return {x,sum-y};
    default: break;
    }
    // Keep all right angles exact, including the opposite half of six teams.
    if (4*k==order) return {sum-y,x};
    if (2*k==order) return {sum-x,sum-y};
    if (4*k==3*order) return {y,sum-x};
    const double theta=2*std::numbers::pi*k/order,c=std::cos(theta),s=std::sin(theta);
    const double mid=sum*.5,dx=x-mid,dy=y-mid;
    return {mid+c*dx-s*dy,mid+s*dx+c*dy};
}

Point MapSymmetry::Foundation(Point p,int width,int height,int k) const
{
    const double dx=(width-1)*.5,dy=(height-1)*.5;
    const auto [x,y]=Project(p.x+dx,p.y+dy,k);
    return {int(std::lround(x-dx)),int(std::lround(y-dy))};
}

Point MapSymmetry::Plot(Point p,int k) const
{
    // Spawn markers refer to the near central cell of a 6 x 6 core.
    return Foundation(p-Point{2,2},6,6,k)+Point{2,2};
}

Point MapSymmetry::Map(Point p,int k) const { return Foundation(p,1,1,k); }

std::pair<double,double> MapSymmetry::ProjectRim(double x,double y,std::size_t waterRegion,int step) const
{
    if (!waterRegion || riverAxis==Point{}) return Project(x,y,step);
    if (!(step%order)) return {x,y};
    const double a=riverAxis.x,b=riverAxis.y;
    const double projection=2*((x-center.x)*a+(y-center.y)*b)/(a*a+b*b);
    return {2*center.x-x+projection*a,2*center.y-y+projection*b};
}

Point MapSymmetry::RimImage(Point p,std::size_t waterRegion,int step) const
{
    const auto [x,y]=ProjectRim(p.x,p.y,waterRegion,step);
    return {int(std::lround(x)),int(std::lround(y))};
}

// Project the unrounded travel vector. Oblique turns can be exactly
// halfway between two playable axes. Both are legal, turning back or
// crossing the projected approach at right angles is not.
bool MapSymmetry::SameApproach(Point direction,Point peer,int k) const
{
    const double mid=sum*.5;
    const auto [x,y]=Project(mid+direction.x,mid+direction.y,k);
    const double dot=(x-mid)*peer.x+(y-mid)*peer.y;
    const double length2=double(direction.x*direction.x+direction.y*direction.y)*
        (peer.x*peer.x+peer.y*peer.y);
    return dot>0 && 2*dot*dot>=length2*(1-1e-10);
}

int MapSymmetry::Facing(int facing,int k) const
{
    if (!Reflection()) return (facing+(8*((k%order+order)%order)+order)/(2*order))%4;
    const auto d=Map(center+Direction[facing],k)-Map(center,k);
    return int(std::ranges::find(Direction,d)-Direction.begin());
}

namespace
{
// Walk the image of the original directed seam, in order of crossing
// half-grid lines. At oblique angles a corner can double back to a vertex.
// Split there, keeping the main circuit. No surface has been filled.
std::vector<RimEdge> TurnSeam(const MapSymmetry& action,const Contour& source,int k)
{
    std::vector<Point> trace,loop;
    std::map<Point,std::size_t> active;
    long long largest=0;
    const auto visit=[&](Point p) {
        const auto [it,first]=active.emplace(p,trace.size());
        if (first) {
            trace.push_back(p);
            return;
        }
        const auto split=it->second;
        long long area=0;
        for (auto i=split;i<trace.size();++i) {
            const auto a=trace[i],b=i+1<trace.size() ? trace[i+1] : p;
            area+=a.x*b.y-a.y*b.x;
        }
        if (std::abs(area)>largest) {
            largest=std::abs(area);
            loop.assign(trace.begin()+split,trace.end());
            loop.push_back(p);
        }
        while (trace.size()>split+1) {
            active.erase(trace.back());
            trace.pop_back();
        }
    };
    const auto vertex=[&](Point p) {
        const auto [x,y]=action.Project(p.x-.5,p.y-.5,k);
        return std::pair{x+.5,y+.5};
    };
    const auto node=[](std::pair<double,double> v) {
        return Point{int(std::lround(v.first)),int(std::lround(v.second))};
    };
    auto a=vertex(source.Edges().front().Start());
    auto p=node(a);
    visit(p);
    for (const auto& e : source.Edges()) {
        const auto b=vertex(e.End());
        const auto q=node(b);
        // A unit step can cross at most one line in each direction.
        if (p.x!=q.x && p.y!=q.y) {
            const auto tx=((p.x+q.x)*.5-a.first)/(b.first-a.first);
            const auto ty=((p.y+q.y)*.5-a.second)/(b.second-a.second);
            visit(tx<ty ? Point{q.x,p.y} : Point{p.x,q.y});
        }
        if (p!=q) visit(q);
        a=b;
        p=q;
    }
    const auto& path=source.closed ? loop : trace;
    std::vector<RimEdge> edges;
    constexpr std::array<Point,4> origin{{{0,0},{1,0},{1,1},{0,1}}};
    for (std::size_t i=1;i<path.size();++i) {
        const auto d=path[i]-path[i-1];
        const int outward=(int(std::ranges::find(Direction,d)-Direction.begin())+3)%4;
        edges.push_back({path[i-1]-origin[outward],outward});
    }
    return edges;
}
}

// A landmark can lie inside alternating high and low rings at the
// same level. Walk the declared containment tree from the outside in.
// On a valid arrangement two closed rings containing the same point
// are nested, so the first one below the parent is well defined.
std::vector<int> MapSymmetry::Fronts(std::span<const Contour> rims) const
{
    std::vector<int> result(rims.size(),-1);
    if (fronts.empty() && circuitEnds.empty()) return result;
    std::vector<int> owner(fronts.size(),-1);
    std::vector<std::vector<int>> candidates(fronts.size());
    for (int i=0;i<int(rims.size());++i) {
        const auto& rim=rims[i];
        if (!rim.closed || rim.Edges().empty()) continue;
        const auto one=rims.subspan(i,1);
        const bool hill=Covers(one,rim.Edges().front().high);
        for (int j=0;j<int(fronts.size());++j) {
            const auto& p=fronts[j];
            if (p.basin==rim.waterRegion && hill==p.hill && p.low==rim.low && Covers(one,p.inside))
                candidates[j].push_back(i);
        }
    }
    const auto contains=[&](int outer,int inner,bool hill) {
        const auto edge=rims[inner].Edges().front();
        return outer!=inner && Covers(rims.subspan(outer,1),hill ? edge.high : edge.Low());
    };
    for (int j=0;j<int(fronts.size());++j) {
        const auto& p=fronts[j];
        // A terminal hollow belongs to its own shelf even if an outer
        // exchange at the same height surrounds the same landmark.
        const int outer=p.enclosing>=0 ? p.enclosing : p.terminalOf;
        const int parent=outer<0 ? -1 : owner.at(outer);
        // A terrace can end on the map rim while its summit remains
        // closed. Keep an unambiguous witness on that upper shelf.
        if (outer>=0 && parent<0 && candidates[j].size()!=1) continue;
        for (int i : candidates[j]) {
            if (parent>=0 && !contains(parent,i,p.hill)) continue;
            if (owner[j]<0 || contains(i,owner[j],p.hill)) owner[j]=i;
        }
        if (owner[j]<0) continue;
        auto& claim=result[owner[j]];
        claim=claim==-1 ? j : -2;
    }
    for (std::size_t i=0;i<rims.size();++i) if (result[i]<0) {
        const auto& r=rims[i];
        result[i]=-1;
        if (r.closed || r.waterRegion || r.Edges().empty()) continue;
        if (frameOrder && r.low>=4) {
            result[i]=FrameCircuit;
            continue;
        }
        if (circuitEnds.empty()) continue;
        // The raw lip and its native sockets can differ in length.
        // The directed chord between the sockets must cover a lip edge.
        const auto a=r.Edges().back().End(),b=r.Edges().front().Start();
        const auto d=b-a;
        for (const auto& [p,q]:circuitEnds) {
            const auto v=q-p,u=p-a;
            if (u.x*v.y!=u.y*v.x || d.x*v.y!=d.y*v.x) continue;
            if (u.x*v.x+u.y*v.y>=0 && (b.x-q.x)*v.x+(b.y-q.y)*v.y>=0) {
                result[i]=OpenCircuit;
                break;
            }
        }
    }
    return result;
}

// Map directed faces once, before associating any ramp or bridge with
// them. Geometry selects an identity among like roles. There is no
// landing radius: a wide indentation may move a legal seat quite far.
// Never turn an ambiguous nearest match into a partial orbit.
std::vector<std::size_t> MapSymmetry::RimPeers(std::span<const Contour> rims) const
{
    struct Feature {
        double x=0,y=0;
        double radius=0;
        int orientation=0;
    };
    std::vector<Feature> centres;
    for (const auto& rim : rims) {
        if (!rim.closed) { centres.push_back({}); continue; }
        double x=0,y=0,area=0;
        for (const auto& e : rim.Edges()) {
            const auto a=e.Start(),b=e.End();
            const double wedge=a.x*b.y-b.x*a.y;
            x+=(a.x+b.x)*wedge;
            y+=(a.y+b.y)*wedge;
            area+=wedge;
        }
        if (area) centres.push_back({x/(3*area)-.5,y/(3*area)-.5,std::sqrt(std::abs(area)/6.283185307179586),area>0 ? 1 : -1});
        else centres.push_back({});
    }
    const auto role=[&](std::size_t i) {
        const auto& r=rims[i];
        return std::tuple{r.low,r.heightStep,bool(r.waterRegion),r.closed,centres[i].orientation};
    };
    const auto none=rims.size();
    std::vector<std::size_t> nearest(none,none),result(none,none);
    const auto places=Fronts(rims);
    std::vector<std::size_t> byPlace(fronts.size(),none);
    for (std::size_t i=0;i<none;++i) if (places[i]>=0) byPlace[places[i]]=i;
    for (std::size_t i=0;i<none;++i) {
        if (rims[i].Edges().empty()) continue;
        if (places[i]>=0) {
            const int peer=fronts.at(places[i]).next;
            if (peer>=0) nearest[i]=byPlace.at(peer);
            // A default self-linked front may still face a mirrored partner
            // front. Keep the self-link unless a different rim with the same
            // role actually matches the projected centre: concentric shared
            // rims and lone rims legitimately self-map through sectors even
            // when local noise shifts their area centroid by several cells.
            if (nearest[i]==i && rims[i].closed) {
                const int step=order/AccessOrder(places[i]);
                // A rotation fixes its centre. A self-linked ring enclosing
                // that point cannot rotate into a disjoint peer. Another
                // concentric shelf may have a closer centroid after rounding.
                if (!Reflection() && Map(center,step)==center && Covers(rims.subspan(i,1),center)) continue;
                const auto [x,y]=Project(centres[i].x,centres[i].y,step);
                if (std::hypot(x-centres[i].x,y-centres[i].y)>2.) {
                    double best=std::numeric_limits<double>::max();
                    std::size_t found=none;
                    for (std::size_t j=0;j<none;++j) {
                        if (role(j)!=role(i) || rims[j].Edges().empty()) continue;
                        const double error=std::hypot(x-centres[j].x,y-centres[j].y);
                        if (error<best) { best=error; found=j; }
                    }
                    if (found<none && found!=i && best<=std::hypot(x-centres[i].x,y-centres[i].y)) {
                        nearest[i]=found;
                    } else {
                        // Self-map through sectors only when the projected
                        // centroid stays close to the ring itself (a shared
                        // concentric or lightly perturbed ring), not a lone
                        // off-axis ring that merely lacked a partner.
                        const double offset=std::hypot(x-centres[i].x,y-centres[i].y);
                        if (offset>std::max(4.,centres[i].radius/3.)) nearest[i]=none;
                    }
                }
            }
            continue;
        }
        // A meander can carry the average of *both* riverbanks to
        // the same side. Open faces are identified by directed terminal
        // pairs (edge or junction), not by where most of the run lies.
        // Project seam vertices in the cell-centred coordinate system.
        // Two open shores of one independent channel exchange ends
        // after a half-turn, even when more player sectors surround it.
        const bool pair=order>2 && !(order%2) && !rims[i].closed && rims[i].waterRegion &&
            std::ranges::count_if(rims,[&](const auto& r) {
                return !r.closed && r.waterRegion;
            })==2;
        const int step=riverOrder && rims[i].waterRegion ? order/riverOrder :
            pair ? order/2 : order/AccessOrder(places[i]);
        const auto water=rims[i].waterRegion;
        const auto reverse=Reverses(water);
        const auto [x,y]=ProjectRim(centres[i].x,centres[i].y,water,step);
        const auto& source=rims[i].Edges();
        const auto first=source.front().Start(),last=source.back().End();
        const auto gap=[&](Point a,Point b) {
            const auto [u,v]=ProjectRim(a.x-.5,a.y-.5,water,step);
            return std::max(std::abs(u-(b.x-.5)),std::abs(v-(b.y-.5)));
        };
        double best=std::numeric_limits<double>::max();
        for (std::size_t j=0;j<none;++j) {
            if (places[j]!=places[i] || role(i)!=role(j) || rims[j].Edges().empty()) continue;
            const auto& edges=rims[j].Edges();
            const double error=rims[i].closed ? std::hypot(x-centres[j].x,y-centres[j].y) :
                std::max(gap(reverse ? last : first,edges.front().Start()),
                    gap(reverse ? first : last,edges.back().End()));
            if (error<best) { best=error; nearest[i]=j; }
        }
        // A lone opening can win the nearest-endpoint comparison merely
        // because its partner is missing. A genuine self-image must meet
        // its transformed envelope. Include the whole arc: a shared rim
        // can cross the symmetry axis well away from either endpoint.
        if (!rims[i].closed && nearest[i]==i && step%order) {
            for (Point axis:{Point{1,0},Point{0,1},Point{1,1},Point{1,-1}}) {
                const double inf=std::numeric_limits<double>::infinity();
                double lo=inf,hi=-inf,otherLo=inf,otherHi=-inf;
                const auto include=[&](Point p) {
                    const double a=p.x-.5,b=p.y-.5;
                    const auto [u,v]=ProjectRim(a,b,water,step);
                    const auto at=a*axis.x+b*axis.y,image=u*axis.x+v*axis.y;
                    lo=std::min(lo,at); hi=std::max(hi,at);
                    otherLo=std::min(otherLo,image); otherHi=std::max(otherHi,image);
                };
                include(first);
                for (auto e:source) include(e.End());
                if (hi<otherLo || otherHi<lo) { nearest[i]=none; break; }
            }
        }
    }
    for (std::size_t i=0;i<none;++i) {
        auto j=i;
        for (int k=0;k<order && j<none;++k) j=nearest[j];
        if (j==i) result[i]=nearest[i];
    }
    return result;
}

std::vector<Contour> MapSymmetry::Images(std::span<const Contour> rings,int k) const
{
    std::vector<Contour> images;
    images.reserve(rings.size());
    for (const auto& ring : rings) images.push_back(Image(ring,k));
    return images;
}

Contour MapSymmetry::Image(const Contour& ring,int k) const
{
    if (k%order==0 || ring.Edges().empty()) return ring;
    std::vector<RimEdge> edges;
    if ((4*k)%order==0) {
        edges.reserve(ring.Edges().size());
        for (const auto& e : ring.Edges()) edges.push_back({Map(e.high,k),Facing(e.outward,k)});
        if (Reflection()) std::ranges::reverse(edges);
    } else {
        edges=TurnSeam(*this,ring,k);
    }
    return {ring.low,ring.closed,std::move(edges),ring.waterRegion,ring.heightStep};
}
}
