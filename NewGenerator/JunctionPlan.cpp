#include "CurveArrangement.h"
#include "JunctionPlan.h"
#include "BasinPlan.h"
#include "BankLinks.h"
#include "RampPlan.h"
#include "../MapGenerator/MapGenControls.h"
#include "MapFile.h"
#include "MapObjects.h"
#include "FixedSpaceProjection.h"
#include "CurveConnections.h"
#include "TerrainRules/BoundaryRules.h"
#include "TerrainRules/BoundaryWindows.h"
#include "TerrainRules/ScenarioRules.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <execution>
#include <exception>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>

namespace NewGenerator
{
namespace
{
using Spans=std::vector<RegionSpan>;

// The first wet cell on the cross section, its flow and its wet
// width. No template, bank cap, socket or fixed claim belongs here.
struct Mouth {
    Point origin;
    int direction,width;
    bool Horizontal() const { return direction%2==0; }
    bool Front() const { return direction==1 || direction==2; }
    Point XY(int u,int v) const { return origin+(Horizontal() ? Point{u,v} : Point{v,u}); }
    int U(Point p) const { return Horizontal() ? p.x-origin.x : p.y-origin.y; }
    int V(Point p) const { return Horizontal() ? p.y-origin.y : p.x-origin.x; }
    RimEdge Edge(int u) const { return {XY(u,Front() ? -1 : 0),direction}; }
    bool High(int v) const { return (v<0)==Front(); }
    bool Above(Point p) const { return High(V(p)); }

    bool Divides(const WaterBody& river) const {
        const auto high=[&](Point p) { return Above(p); };
        if (!high(river.course.front()) || high(river.course.back()) ||
            !std::ranges::is_partitioned(river.course,high)) return false;
        for (const auto& arm:river.joinedRivers)
            if (std::ranges::any_of(arm,high)) return false;
        if (river.containsLake) {
            // A lake can meet a through river along its bank and have
            // no named terminal. Its actual basin must stay below the
            // lip, just like a terminal mouth retained by the low reach.
            if (river.lakeMouths.empty() && river.lakeBasins.empty()) return false;
            if (std::ranges::any_of(river.lakeMouths,high)) return false;
            for (const auto& rim : river.lakeBasins) for (auto edge : rim.Edges())
                if (high(edge.Low())) return false;
        }
        for (const auto& branch : river.tributaries) {
            if (branch.empty() || (river.equalHeadwaters && !high(branch.front()))) return false;
            for (auto p : branch)
                if (high(p)!=high(branch.front()) || std::abs(V(p))<8) return false;
        }
        return true;
    }
};

struct SectionChoice { Mouth lip; int cost; };

std::optional<Mouth> SelectSection(const MapDomain& map,const WaterBody& river,const Spans& footprint,
    int minWidth,int maxWidth,std::uint32_t seed,bool spring=false,std::optional<Point> at={},
    int reaches=0,std::vector<SectionChoice>* choices=nullptr)
{
    const auto& line=river.course;
    if (line.size()<16 || (!spring && std::ranges::all_of(Direction,[&](Point d) {
        return map.Contains(line.front()+Point{6*d.x,6*d.y}); })))
        return {};
    const auto transposed=TransposeSpans(footprint);
    const auto preferred=reaches ? line.size()*(reaches-1)/reaches : line.size()*(38+seed%25)/100;
    std::optional<Mouth> best;
    int bestCost=std::numeric_limits<int>::max();
    for (std::size_t i=7; i+7<line.size(); ++i) {
        const auto d=line[i+1]-line[i-1];
        const bool horizontal=std::abs(d.y)>std::abs(d.x);
        const int dir=horizontal ? (d.y>0 ? 2 : 0) : (d.x>0 ? 1 : 3);
        const auto& rows=horizontal ? footprint : transposed;
        const int u=horizontal ? line[i].x : line[i].y,v=horizontal ? line[i].y : line[i].x;
        auto section=std::ranges::lower_bound(rows,v,{},&RegionSpan::y);
        if (section==rows.end() || section->y!=v || section->first>u || section->past<=u) continue;
        // The lip is the overlap of the two incident banks. Keep
        // every original edge, including bends right up to the divide.
        const auto prior=std::ranges::lower_bound(rows,v-1,{},&RegionSpan::y);
        if (prior==rows.end() || prior->y!=v-1) continue;
        const int first=std::max(section->first,prior->first);
        const int width=std::min(section->past,prior->past)-first;
        if (width<minWidth || width>maxWidth) continue;
        Mouth mouth{horizontal ? Point{first,v} : Point{v,first},dir,width};
        if (at && (std::abs(mouth.V(*at))>ShoreClearance || mouth.U(*at)<0 || mouth.U(*at)>=width)) continue;
        if (!mouth.Divides(river)) continue;
        // On the lower bank the whole lip must face the upper
        // channel. A wider lower row exposes a strip of water cliff
        // at the drop socket, leaving no independent dry approach.
        const auto& below=mouth.Front() ? *section : *prior;
        if (below.first<first || below.past>first+width) continue;
        int drift=std::abs(section->first-prior->first)+std::abs(section->past-prior->past);
        bool fits=true;
        for (int j=-5; j<5; ++j) {
            auto row=std::ranges::lower_bound(rows,v+j,{},&RegionSpan::y);
            if (row==rows.end() || row->y!=v+j || (row+1!=rows.end() && row[1].y==row->y)
                || !map.Contains(mouth.XY(-11,j)) || !map.Contains(mouth.XY(width+10,j))) { fits=false; break; }
            const auto shift=std::max(std::abs(row->first-section->first),std::abs(row->past-section->past));
            if (shift>std::min(4,width-1)) { fits=false; break; }
            drift+=shift;
        }
        if (!fits) continue;
        // A station is sampled only every few cells. Price the actual
        // displacement so a very straight tip cannot consume two drops'
        // share of the longitudinal room on a stepped channel.
        const auto delta=line[i]-line[preferred];
        const int distance=reaches ? std::abs(delta.x)+std::abs(delta.y) : std::abs(int(i)-int(preferred));
        int cost=(at ? std::abs(mouth.V(*at)) : distance)+3*drift;
        // A shared axial waterfall has two corresponding dry shoulders.
        // Price the displacement of an actual end from its opposite
        // image. At a bend one bank can otherwise consume both shoulders
        // of a short upper reach. Free meanders between lips stay free.
        const auto& symmetry=map.symmetry;
        if (!spring && symmetry.Reflection() && symmetry.Facing(dir)==dir) {
            const auto peer=symmetry.Map(mouth.XY(0,0));
            cost+=std::abs(mouth.U(peer)-(width-1));
        }
        if (choices) choices->push_back({mouth,cost});
        if (cost<bestCost) { best=mouth; bestCost=cost; }
    }
    return best;
}

bool MatchingLips(const MapSymmetry& symmetry,const Mouth& a,const Mouth& b)
{
    const auto d=symmetry.Map(a.Edge(a.width/2).high)-b.Edge(b.width/2).high;
    return symmetry.Facing(a.direction)==b.direction &&
        std::max(std::abs(d.x),std::abs(d.y))<=ShoreClearance;
}

// Compare both complete banks before cutting either one. The best
// local section of one branch may face a bend on the opposite branch.
std::optional<std::array<Mouth,2>> PairedSections(const HeightField& map,WaterBody& river,
    int need,int limit,std::uint32_t seed)
{
    std::array<std::vector<SectionChoice>,2> choices;
    const auto footprint=RegionInterior(river.rims,map.Extent());
    for (auto& arm:choices) {
        SelectSection(map,river,footprint,need,limit,seed,false,{},0,&arm);
        std::swap(river.course,river.joinedRivers.front());
    }
    std::optional<std::array<Mouth,2>> best;
    int cost=std::numeric_limits<int>::max();
    for (const auto& [a,first]:choices[0]) for (const auto& [b,second]:choices[1]) {
        if (!MatchingLips(map.symmetry,a,b)) continue;
        const auto d=map.symmetry.Map(a.Edge(a.width/2).high)-b.Edge(b.width/2).high;
        const int rank=first+second+3*(std::abs(d.x)+std::abs(d.y)+std::abs(a.width-b.width));
        if (rank<cost) { cost=rank; best=std::array{a,b}; }
    }
    return best;
}

// Each socket refers back to its own incident vertex, even if the
// fixture moves. A divider has two vertices, a confluence just one.
struct JointSource {
    std::vector<Point> vertices;
    std::vector<FixedSeam> seams;
    int basin=0;
};
using JointSources=std::map<std::size_t,JointSource>;
struct ContactProjection {
    static constexpr std::size_t Capacity=4;
    std::vector<Point> positions;
    Spans forbidden;
};

BoundaryJunction DropFrame(const Mouth& mouth,const JunctionShape& shape,int datum)
{
    return {&shape,mouth.XY(-1,mouth.Front() ? -shape.depth/2 : 0),datum,{},{}};
}

bool CoversAnchor(const FixedSpace& space,Point shift,std::span<const RimEdge> retained)
{
    return std::ranges::any_of(retained,[&](RimEdge e) {
        return space.body.contains(e.high-shift) || space.body.contains(e.Low()-shift);
    });
}

ContactProjection ProjectDrop(const MapDomain& map,const Mouth& mouth,const JunctionShape& shape,int datum,
    const FixedSpace& required,std::span<const RimEdge> retained,std::span<const BoundaryJunction> joints,
    const CurveArrangement& faces);
void SeatDrop(const MapDomain& map,Mouth& mouth,const JunctionShape& shape,int datum,
    const FixedSpace& required,std::span<const RimEdge> retained,std::span<const BoundaryJunction> joints,
    const CurveArrangement& faces,std::span<const Contour> guides,const JointSources& sources,
    std::span<const Point> positions,std::optional<Point> target);

// The two sides of a drop still belong to the same pair of water owners.
// Each uninterrupted wet interval gets its own pair of three-way ends.
static std::vector<std::vector<RimEdge>> Outlets(std::vector<RimEdge> edges)
{
    if (edges.empty()) return {};
    // Order by the cross section. A downstream step across the
    // island must not change the order or merge separate openings.
    const bool horizontal=edges.front().outward%2==0;
    const auto order=[horizontal](RimEdge e) { return horizontal ? e.high.x : e.high.y; };
    std::ranges::sort(edges,{},order);
    std::vector<std::vector<RimEdge>> result;
    for (auto edge : edges) {
        if (result.empty() || order(edge)!=order(result.back().back())+1) result.emplace_back();
        result.back().push_back(edge);
    }
    return result;
}

static Mouth DropMouth(std::span<const RimEdge> lip)
{
    const auto [wet,dir]=lip.front();
    Mouth mouth{wet,dir,int(lip.size())};
    if (mouth.Front()) mouth.origin=wet+Direction[dir];
    return mouth;
}

static std::vector<Point>& ReceivingChannel(WaterBody& receiver,Point entry)
{
    if (receiver.joinedRivers.empty() || receiver.course.front()==entry) return receiver.course;
    const auto match=std::ranges::find_if(receiver.joinedRivers,[&](const auto& path) {
        return !path.empty() && path.front()==entry;
    });
    if (match==receiver.joinedRivers.end()) throw std::logic_error("drop lost its receiving channel");
    return *match;
}

// Two rigid openings can be individually valid but form one long wall.
// Keep the more constrained one in place. Use the ordinary projection of
// the second for its lateral station, then ask for one downstream turn
// across the dry island. Every reserved offset and incident arm still
// participates in the same contact comparison.
static std::optional<Point> DividerTurn(const MapDomain& map,const Mouth& seated,const Mouth& moving,
    const JunctionShape& shape,int datum,std::span<const RimEdge> retained,ContactProjection& survey)
{
    if (moving.direction!=seated.direction || seated.V(moving.origin)) return {};
    auto& options=survey.positions;
    // The closest point can be a small axial slide that still crowds
    // the island. Measure the first *aligned* seat, even in that case.
    const auto aligned=std::ranges::find_if(options,[&](Point p) { return !seated.V(p); });
    if (aligned==options.end()) return {};
    const int u=seated.U(*aligned);
    const int span=std::max(seated.width,u+moving.width)-std::min(0,u)+2;
    const int ridge=(u>0 ? u-seated.width : -u-moving.width)-2;
    if (span<3*MinimumPlateauSection || ridge<2*CliffPortApproach) return {};
    const auto axis=Direction[moving.direction];
    const auto target=*aligned+Point{axis.x*CliffPortApproach,axis.y*CliffPortApproach};
    const auto offset=target-moving.origin;
    const auto frame=DropFrame(moving,shape,datum).Space();
    if (Covers(survey.forbidden,offset) || !frame.VisibleAt(map.Bounds(),offset) ||
        CoversAnchor(frame,offset,retained)) return {};
    if (std::ranges::find(options,target)==options.end()) {
        // Reserve the nearest physical fit and the straight divider.
        // Take the last remaining projection slot, never a fifth.
        if (options.size()==ContactProjection::Capacity)
            options[options.size()-(aligned==options.end()-1 ? 2 : 1)]=target;
        else options.push_back(target);
    }
    return target;
}

void BindDrops(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    const WallSpace& space,JointSources& sources,const CurveArrangement& faces,std::span<const Contour> guides,
    std::span<const RimEdge> retained={})
{
    for (auto [upper,lower] : water.drops) {
        const auto openings=Outlets(water.DropLine(upper,lower));
        if (openings.empty()) throw std::runtime_error("river lost its drop line");
        const auto primary=std::ranges::max_element(openings,{},&std::vector<RimEdge>::size);
        const int datum=water.regions[lower].level;
        struct Outlet {
            const std::vector<RimEdge>* edges;
            Mouth section;
            const JunctionShape* shape;
            ContactProjection seats;
            int displacement;
            bool constrained=false;
        };
        std::vector<Outlet> order;
        const auto required=space(openings.front().front().outward);
        // A neighbouring bridge or retained wall may already push one
        // opening off the cross section. Give that opening its closest
        // available seat before the free one claims its socket room.
        for (const auto& lip : openings) {
            const auto mouth=DropMouth(lip);
            const auto dir=mouth.direction;
            const auto& shapes=rules.Waterfalls();
            const auto it=std::ranges::find_if(shapes,[&](const JunctionShape& shape) {
                return shape.direction==dir && shape.width==mouth.width+2;
            });
            if (it==shapes.end()) throw std::runtime_error("no native waterfall for the river section");
            auto seats=ProjectDrop(map,mouth,*it,datum,required,retained,water.junctions,faces);
            const auto [dx,dy]=seats.positions.front()-mouth.origin;
            order.push_back({&lip,mouth,&*it,std::move(seats),dx*dx+dy*dy});
        }
        // Two openings can each fit at the source yet occupy one
        // another's approach. Compute the necessary separation on their
        // shared section. Give the less mobile opening first choice.
        for (std::size_t i=1;i<order.size();++i) {
            auto& a=order[i-1];
            auto& b=order[i];
            const auto left=DropFrame(a.section,*a.shape,datum).Space();
            const auto right=DropFrame(b.section,*b.shape,datum).Space();
            const auto axis=a.section.Horizontal() ? Point{1,0} : Point{0,1};
            const auto gap=FixedSpaceProjection::Boundary(FixedSpaceProjection(left).Offsets(right),axis,1);
            if (!gap) continue;
            const auto constrain=[&](Outlet& outlet,const FixedSpace& frame,int sign) {
                const Point shift{sign*axis.x*gap,sign*axis.y*gap};
                outlet.constrained|=Covers(outlet.seats.forbidden,shift) || !frame.VisibleAt(map.Bounds(),shift)
                    || CoversAnchor(frame,shift,retained);
            };
            constrain(a,left,-1);
            constrain(b,right,1);
        }
        std::ranges::stable_sort(order,std::greater<>{},[](const Outlet& o) {
            return std::pair{-int(o.displacement),o.constrained};
        });
        std::optional<Mouth> seated;
        for (auto& entry : order) {
            const auto& lip=*entry.edges;
            const auto& shape=*entry.shape;
            auto mouth=entry.section;
            const int dir=mouth.direction;
            if (&entry!=&order.front())
                entry.seats=ProjectDrop(map,mouth,shape,datum,required,retained,water.junctions,faces);
            const int first=mouth.Front() ? -shape.depth/2 : 0;
            const auto section=mouth;
            auto joint=DropFrame(mouth,shape,datum);
            auto& origin=sources[water.junctions.size()];
            for (const auto& socket : shape.sockets) {
                const bool left=mouth.U(At(socket.port,joint.origin).cell)<0;
                const auto edge=section.Edge(left ? 0 : section.width-1);
                const int side=left ? 0 : section.width;
                origin.vertices.push_back(section.U(edge.Start())==side ? edge.Start() : edge.End());
            }
            for (auto e : lip) origin.seams.push_back({e,datum,datum+4,int(lower+1),int(upper+1)});
            auto target=seated && order.size()==2
                ? DividerTurn(map,*seated,mouth,shape,datum,retained,entry.seats) : std::nullopt;
            // An aligned opening on a short divider does not consume
            // the two turns needed for an offset. Respect the full
            // native approaches and any explicit broad divider bend.
            if (seated && !target && order.size()==2) {
                const auto aligned=std::ranges::find_if(entry.seats.positions,
                    [&](Point p){return !seated->V(p);});
                if (aligned!=entry.seats.positions.end()) target=*aligned;
                else {
                    // Project directly along the divider when the first
                    // mouth also moved normal to the original cross section.
                    const int v=mouth.V(seated->origin);
                    const Point lateral=mouth.Horizontal() ? Point{0,v} : Point{v,0};
                    const Point along=mouth.Horizontal() ? Point{1,0} : Point{0,1};
                    const auto sign=seated->U(mouth.origin)<0 ? -1 : 1;
                    const auto frame=DropFrame(mouth,shape,datum).Space();
                    auto d=lateral;
                    while (frame.VisibleAt(map.Bounds(),d) && Covers(entry.seats.forbidden,d))
                        d=d+Point{along.x*sign,along.y*sign};
                    if (frame.VisibleAt(map.Bounds(),d) && !CoversAnchor(frame,d,retained)) {
                        target=mouth.origin+d;
                        entry.seats.positions.back()=*target;
                    }
                }
            }
            SeatDrop(map,mouth,shape,datum,required,retained,water.junctions,faces,guides,sources,entry.seats.positions,target);
            seated=mouth;
            joint.origin=mouth.XY(-1,first);
            const auto mid=mouth.Edge(mouth.width/2);
            if (&lip==&*primary) {
                auto& inlet=water.regions.at(upper).course.back();
                auto& outlet=ReceivingChannel(water.regions.at(lower),inlet+Direction[dir]);
                inlet=mid.high;
                outlet.front()=mid.Low();
            }
            for (int u=-1; u<=mouth.width; ++u) {
                const bool channel=u>=0 && u<mouth.width;
                if (channel && std::ranges::find(lip,section.Edge(u))==lip.end())
                    throw std::runtime_error("curved river drop line");
                joint.seams.push_back({mouth.Edge(u),datum,datum+4,channel ? int(lower+1) : 0,channel ? int(upper+1) : 0});
            }
            for (int v=first; v<first+shape.depth; ++v) {
                const int level=datum+(mouth.High(v) ? 4 : 0);
                const int owner=int((mouth.High(v) ? upper : lower)+1);
                for (int u : {-1,mouth.width})
                    joint.seams.push_back({{mouth.XY(u,v),(mouth.Horizontal() ? 1 : 2)^(u<0 ? 0 : 2)},level,level,owner,0});
            }
            water.junctions.push_back(std::move(joint));
        }
    }
    water.drops.clear();
}

Spans Intersection(const Spans& a,const Spans& b);

// Divide the directed ring into two paths. The common line closes
// them in opposite senses. The original shoreline is unchanged, even
// when a fixed piece is eventually placed away from this line.
bool DivideReach(const HeightField& map,const Mouth& mouth,WaterBody& lower,WaterBody& upper)
{
    if (!mouth.Divides(lower)) return false;
    std::vector<RimEdge> upstream,downstream;
    Spans overhang;
    for (const auto& ring : lower.rims) for (auto edge : ring.Edges()) {
        const auto p=edge.Low();
        if (mouth.Above(p) && !mouth.Above(edge.high))
            overhang.push_back({p.y,p.x,p.x+1});
        (mouth.Above(p) ? upstream : downstream).push_back(edge);
    }
    for (int u=0; u<mouth.width; ++u) {
        const auto e=mouth.Edge(u);
        upstream.push_back({e.Low(),e.outward^2});
        downstream.push_back(e);
    }
    auto close=[](WaterBody& body,std::vector<RimEdge> edges) {
        auto rings=TryOrderRegionRims(std::move(edges));
        if (!rings || rings->empty() || !std::ranges::all_of(*rings,&Contour::closed)) return false;
        body.rims=std::move(*rings);
        return true;
    };
    if (!close(upper,std::move(upstream)) || !close(lower,std::move(downstream))) return false;
    // The two reaches share exactly the wet lip. When the last high
    // row is wider, its overhang would describe the same edge as both
    // a high shore and a dry cliff in reverse. Turn the incoming bank
    // one row earlier, leaving a dry shoulder outside each socket.
    if (!overhang.empty()) {
        auto dry=OutlineRegionSpans(UnionRegionSpans(std::move(overhang)),true);
        upper.rims=CombineRegionRims(upper.rims,dry,RimOperation::Subtract,false);
        if (upper.rims.empty()) return false;
    }
    const auto high=[&](Point p) { return mouth.Above(p); };
    const auto cut=std::ranges::find_if_not(lower.course,high);
    upper.course.assign(lower.course.begin(),cut);
    lower.course.erase(lower.course.begin(),cut);
    // A sampled point on the approach is not the endpoint of
    // the reach. Both ends meet the same directed cross section.
    const auto seam=mouth.Edge(mouth.width/2);
    if (upper.course.back()!=seam.high) upper.course.push_back(seam.high);
    if (lower.course.front()!=seam.Low()) lower.course.insert(lower.course.begin(),seam.Low());
    upper.level=lower.level+4;
    upper.tributaries.clear();
    upper.joinedRivers.clear();
    upper.lakeMouths.clear();
    upper.containsLake=false;
    upper.lakeBasins.clear();
    upper.seaBasins.clear();
    for (const auto& branch : lower.tributaries) if (high(branch.front())) upper.tributaries.push_back(branch);
    std::erase_if(lower.tributaries,[&](const auto& branch) { return high(branch.front()); });
    std::erase_if(lower.openMouths,[&](const auto& end) { return high(end.first); });
    std::erase_if(upper.openMouths,[&](const auto& end) { return !high(end.first); });
    std::erase_if(lower.bankWidths,[&](const auto& sample) { return high(sample.at); });
    std::erase_if(upper.bankWidths,[&](const auto& sample) { return !high(sample.at); });
    return WaterBodyConnected(map,upper) && WaterBodyConnected(map,lower);
}

// Keep the four banks and the dry crest as ordinary directed curves.
// Only reserve geometric room here. Both mouths will acquire their own
// native frames and port pairs in BindDrops, at the same time as a single lip.
void PlanDropIsland(const HeightField& map,const Mouth& mouth,const Spans& footprint,
    WaterBody& lower,WaterBody& upper,std::uint32_t seed,std::vector<Contour>& sources,
    const Mouth* representative=nullptr,int turn=0)
{
    constexpr int shortest=12; // total width including the outer end caps
    constexpr int margin=3;    // space for a bank frame and two wet cells
    if (mouth.width+2<shortest) return;
    const auto& source=representative ? *representative : mouth;
    const auto shape=CoordinateHash(source.origin.x,source.origin.y,seed^0xd174d5u);
    // The divider determines both openings. Share its width and its
    // lateral offset, measured from the corresponding bank of the lip.
    const bool reverse=representative && mouth.U(map.symmetry.Map(source.Edge(0).high,turn))>
        mouth.U(map.symmetry.Map(source.Edge(source.width-1).high,turn));
    // The two inner caps form the ends of the dry ridge. Intersect the
    // middle-third rule with both actual flanks over the whole approach.
    const int before=mouth.Front() ? 2 : 0,after=2;
    const int begin=-before-3-int((shape>>10)&1), end=after+3+int((shape>>11)&1);
    int firstRow=begin-1,lastRow=end;
    if (representative && map.symmetry.Exact()) {
        // Front and back frames extend different distances into the upper
        // reach. A reversed lip samples row -1-v across its common edge.
        // Intersect the available shoulder widths over all those rows.
        for (int k=1;k<map.symmetry.order;++k) {
            const int direction=map.symmetry.Facing(mouth.direction,k);
            const bool front=direction==1 || direction==2;
            if (front==mouth.Front()) continue;
            firstRow=std::min(firstRow,-1-end);
            lastRow=std::max(lastRow,(front ? 2 : 0)+3+int((shape>>10)&1));
        }
    }
    int left=margin,right=mouth.width-margin;
    for (int v=firstRow; v<=lastRow; ++v) {
        if (!map.Contains(mouth.XY(0,v)) || !map.Contains(mouth.XY(mouth.width-1,v))) return;
        int l=0,r=mouth.width;
        while (l<r && !Covers(footprint,mouth.XY(l,v))) ++l;
        while (r>l && !Covers(footprint,mouth.XY(r-1,v))) --r;
        for (int u=l;u<r;++u) if (!Covers(footprint,mouth.XY(u,v))) return;
        left=std::max(left,l+margin);
        right=std::min(right,r-margin);
    }
    if (right-left<3) return;
    const int ridge=1+int(shape%std::min(5,right-left-2)),dry=ridge+2;
    const int minimum=(mouth.width+2-ridge+2)/3-2;
    left=std::max(left,minimum);
    right=std::min(right,mouth.width-minimum);
    if (right-left<dry) return;
    const int offset=int((shape>>12)%(right-left-dry+1));
    const int start=reverse ? right-dry-offset : left+offset,past=start+dry;
    Spans cut;
    for (int v=begin;v<end;++v) {
        const bool taper=v==begin || v==end-1;
        const bool near=bool((shape>>((v<0)==(mouth.Front()==source.Front()) ? 8 : 9))&1)!=reverse;
        for (int u=start+(taper && near); u<past-(taper && !near); ++u) {
            const auto p=mouth.XY(u,v);
            cut.push_back({p.y,p.x,p.x+1});
        }
    }
    auto island=OutlineRegionSpans(UnionRegionSpans(std::move(cut)),true);
    if (island.size()!=1) return;
    const int axis=start>=mouth.width-past ? start/2 : (past+mouth.width)/2;
    auto above=upper,below=lower;
    auto& downstream=ReceivingChannel(below,above.course.back()+Direction[mouth.direction]);
    for (auto* region : {&above,&below}) {
        region->rims=CombineRegionRims(region->rims,island,RimOperation::Subtract,false);
        // Keep the sampled centreline on the wider branch. Both openings
        // are independently represented by full, directed common seams.
        for (auto& at : region==&above ? above.course : downstream) {
            const int v=mouth.V(at),u=mouth.U(at);
            if (v>=begin && v<end && u>=0 && u<mouth.width) at=mouth.XY(axis,v);
        }
        if (!WaterBodyConnected(map,*region)) return;
    }
    above.course.back()=mouth.Edge(axis).high;
    downstream.front()=mouth.Edge(axis).Low();
    sources.push_back(std::move(island.front()));
    upper=std::move(above);
    lower=std::move(below);
}

Spans Difference(const Spans&,const Spans&);

// A generous shoulder around a reach is not a fixed land claim.
// Give a surveyed start and its cliff approach priority over that
// margin. Keep the bank itself and any fully raised seat intact.
static void FitReachShoulders(Spans& required,const Spans& core,const WaterPlan& water)
{
    const int squared=StartPlot::DiskSquared(water.startArea);
    const int radius=int(std::sqrt(squared));
    Spans excluded;
    for (const auto& slot:water.settlement.slots) {
        const auto [x,y]=slot.target;
        Spans room;
        for (int dy=-radius-CliffPortApproach;dy<=radius+CliffPortApproach;++dy) {
            const int v=std::max(0,std::abs(dy)-CliffPortApproach);
            const int dx=int(std::sqrt(squared-v*v))+CliffPortApproach;
            room.push_back({y+dy,x-dx,x+dx+1});
        }
        if (Intersection(room,required).empty() || Difference(room,required).empty()) continue;
        excluded.insert(excluded.end(),room.begin(),room.end());
    }
    if (excluded.empty()) return;
    excluded=UnionRegionSpans(std::move(excluded));
    Spans bank;
    for (auto s:core) for (int dy=-ShoreClearance;dy<=ShoreClearance;++dy)
        bank.push_back({s.y+dy,s.first-ShoreClearance,s.past+ShoreClearance});
    bank=UnionRegionSpans(std::move(bank));
    required=Difference(required,Difference(excluded,bank));
}

std::vector<Contour> EncloseReach(const HeightField& map,const Mouth& mouth,const WaterBody& upper,int margin,
    std::uint32_t seed,std::span<const Contour> parent,const WaterPlan& water,int owner,bool spring=false,
    const Spans& clearings={})
{
    Spans required;
    Point lo{map.Extent(),map.Extent()},hi{0,0};
    const auto core=RegionInterior(upper.rims,map.Extent());
    // The upper river needs a shoulder on both banks, not the corners
    // of its axis-aligned bounding box. Extend the sampling window only,
    // leaving dry spurs free to merge into the sides of the same valley.
    const int span=margin+std::max(margin,2*ShoreClearance);
    for (const auto s : core) {
        lo={std::min(lo.x,s.first-span),std::min(lo.y,s.y-span)};
        hi={std::max(hi.x,s.past+span),std::max(hi.y,s.y+span+1)};
        for (int j=-margin; j<=margin; ++j) {
            const int side=int(std::ceil(std::sqrt(double(margin*margin-j*j))));
            required.push_back({s.y+j,s.first-side,s.past+side});
        }
    }
    const int plane=mouth.Horizontal() ? mouth.origin.y : mouth.origin.x;
    for (auto& row : required) {
        if (mouth.Horizontal()) {
            if (!mouth.High(row.y-mouth.origin.y)) row.past=row.first;
        } else if (mouth.Front()) row.past=std::min(plane,row.past);
        else row.first=std::max(plane,row.first);
    }
    std::erase_if(required,[](auto s) { return s.first>=s.past; });
    required=UnionRegionSpans(std::move(required));
    if (!parent.empty()) {
        // The shoulders inferred from the river are wider than the water
        // itself. Keep the two cliff faces apart even where the parent's
        // outlet crosses the rounded end of this mandatory growth anchor.
        Spans apron;
        for (const auto& rim : parent) for (auto edge : rim.Edges()) if (edge.InMap(map)) {
            const auto p=edge.Low();
            for (int y=p.y-ShoreClearance; y<=p.y+ShoreClearance; ++y)
                apron.push_back({y,p.x-ShoreClearance,p.x+ShoreClearance+1});
        }
        apron=UnionRegionSpans(std::move(apron));
        if (!Intersection(required,apron).empty()) {
            // Neither the reach nor the bank beside it may give way.
            if (!Intersection(core,apron).empty()) return {};
            required=Difference(required,apron);
        }
    }
    const auto wet=DescribeWaterOwners(map,water);
    const std::array source{CurveRegionSource{1,parent}};
    const CurveRegionValues inside(map.Extent(),source);
    const auto permits=[&](Point p) {
        if (!map.Contains(p)) return true;
        const int region=wet[map.Index(p)];
        return (!region || (region==owner && mouth.Above(p))) && (parent.empty() || inside[map.Index(p)]);
    };
    // Only the mouth and its two approaches are straight. Beyond the
    // approaches, a shoulder can reach downstream beside the lower river.
    // Keep this free growth away from all water and the map perimeter.
    const auto growth=[&](Point p) {
        if (map.Bounds().PerimeterCell(p) || !permits(p) || Covers(clearings,p)) return false;
        if (mouth.Above(p)) return true;
        const int side=std::max(-mouth.U(p),mouth.U(p)-mouth.width+1);
        const int below=mouth.Front() ? mouth.V(p)+1 : -mouth.V(p);
        if (side<margin+below) return false;
        for (int dy=-ShoreClearance;dy<=ShoreClearance;++dy)
            for (int dx=-ShoreClearance;dx<=ShoreClearance;++dx) {
                const auto q=p+Point{dx,dy};
                if (map.Contains(q) && wet[map.Index(q)]) return false;
            }
        return true;
    };
    double length=0;
    for (std::size_t i=1;i<upper.course.size();++i) {
        const auto d=upper.course[i]-upper.course[i-1];
        length+=std::hypot(d.x,d.y);
    }
    const auto shoulder=[&](Point p) {
        double nearest=std::numeric_limits<double>::max();
        for (const auto q : upper.course) {
            const auto d=q-p;
            nearest=std::min(nearest,double(d.x*d.x+d.y*d.y));
        }
        const double radius=margin+mouth.width*.5;
        return -.5*nearest/(radius*radius);
    };
    const int target=RegionArea(map,required)+int(std::lround(2*ShoreClearance*length));
    if (!clearings.empty()) FitReachShoulders(required,core,water);
    auto area=SelectAnchoredPlateau(map,required,lo,hi,seed,parent,ShoreClearance,target,growth,shoulder);
    auto rims=OutlineRegionSpans(area,true);
    // A new, simply connected terrace takes the exterior enclosing the
    // required inlet. The optional noise has no pre-existing hole owners.
    if (rims.size()>1) {
        std::erase_if(rims,[&](const Contour& rim) {
            return !rim.closed || !Difference(core,RegionInterior({rim},map.Extent())).empty();
        });
    }
    if (rims.size()!=1 || !rims.front().closed) return {};
    auto arcs=ClipContourToMap(map,rims.front());
    if (arcs.size()>1) {
        // Optional growth can graze the diagonal map edge. Retire only
        // actual perimeter pockets and keep the required inlet untouched.
        for (const auto& arc : arcs) if (auto pocket=SmallLoopRim(map,arc)) {
            const auto loop=std::span(&*pocket,1);
            const auto spans=RegionInterior({*pocket},map.Extent());
            if (!Intersection(required,spans).empty() || std::ranges::any_of(spans,[&](RegionSpan s) {
                return !map.Contains({s.first,s.y}) || !map.Contains({s.past-1,s.y});
            })) return {};
            const auto op=TwiceDirectedArea(pocket->Edges())<0 ? RimOperation::Join : RimOperation::Subtract;
            rims=CombineRegionRims(rims,loop,op);
        }
        if (rims.size()!=1 || !rims.front().closed) return {};
        arcs=ClipContourToMap(map,rims.front());
    }
    if (arcs.size()!=1 || arcs.front().closed!=spring) return {};
    for (const auto s : RegionInterior(rims,map.Extent()))
        for (int x=s.first; x<s.past; ++x) if (!permits({x,s.y})) return {};
    for (const auto& edge : arcs.front().Edges()) if (!permits(edge.high)) return {};
    return rims;
}

// An upper pair is one proposal. Reserve its dry approaches by extending
// each parent around its own child, leaving the receiver and its two
// original drops intact. The dry quota counts new land only once.
void PlanUpperPair(const HeightField& map,WaterPlan& water,std::vector<RegionGuide>& terraces,
    const BasinSection& basin,int need,int limit,int budget,std::uint32_t seed)
{
    auto shelves=terraces;
    auto bodies=water.regions;
    std::optional<Mouth> first;
    for (std::size_t i=1;i<=2;++i) {
        auto& mid=bodies[i];
        auto head=mid;
        const auto mouth=SelectSection(map,mid,RegionInterior(mid.rims,map.Extent()),need,limit,
            seed,false,(*basin.upstream)[i-1]);
        if (!mouth || (first && !MatchingLips(map.symmetry,*first,*mouth)) ||
            !DivideReach(map,*mouth,mid,head)) return;
        first=mouth;
        auto upper=EncloseReach(map,*mouth,head,11,seed,{},water,int(i+1),false,basin.clearings);
        if (upper.empty()) return;
        auto& parent=shelves[i].rims;
        // Measure the parent bench in grid steps. A square offset
        // projects twice as far along the normal of a diagonal map
        // edge and can introduce a second, isolated edge contact.
        auto room=ExpandRegionRims(map,upper,ShoreClearance,false);
        auto outer=CombineRegionRims(parent,room,RimOperation::Join);
        if (outer.size()!=1 || ClipContourToMap(map,outer.front()).size()!=1) return;
        auto extra=Difference(MapInterior(map,outer),MapInterior(map,parent));
        if (!Intersection(extra,basin.clearings).empty() ||
            !Intersection(extra,water.SurveyExtent(map)).empty()) return;
        budget-=RegionArea(map,extra);
        if (budget<0) return;
        parent=std::move(outer);
        shelves.push_back({i,4,std::move(upper)});
        bodies.push_back(std::move(head));
    }
    if (!CombineRegionRims(ExpandRegionRims(map,shelves[1].rims,ShoreClearance),
            shelves[2].rims,RimOperation::Intersect).empty()) return;
    terraces=std::move(shelves);
    water.regions=std::move(bodies);
    for (std::size_t i=1;i<=2;++i) water.drops.emplace_back(i+2,i);
}

// Cut the same ring from its two ends. The downstream paths run from
// their own lip to the same interior witness. No low bank is duplicated.
void PlanReceivingTerraces(const HeightField& map,WaterPlan& water,std::vector<RegionGuide>& terraces,
    const BasinSection& basin,int need,int limit,int budget,std::uint32_t seed)
{
    auto low=water.regions.at(0);
    std::vector<WaterBody> arms;
    std::vector<RegionGuide> shelves;
    for (auto inlet : basin.inlets) {
        const auto footprint=RegionInterior(low.rims,map.Extent());
        const auto cut=SelectSection(map,low,footprint,need,limit,seed,false,inlet);
        if (!cut || cut->Above(basin.sink))
            throw std::runtime_error("no valid cross section at planned inflow");
        auto high=low;
        if (!DivideReach(map,*cut,low,high))
            throw std::runtime_error("inflow does not divide the receiving reach");
        auto rim=EncloseReach(map,*cut,high,11,seed,{},water,1,false,basin.clearings);
        if (rim.empty()) throw std::runtime_error("upper river has no enclosing terrace");
        budget-=RegionArea(map,MapInterior(map,rim))-RegionArea(map,MapInterior(map,high.rims));
        if (budget<0) throw std::runtime_error("upper terraces exceed dry-land budget");
        if (!shelves.empty() && !CombineRegionRims(ExpandRegionRims(map,rim,ShoreClearance),
                shelves.front().rims,RimOperation::Intersect).empty())
            throw std::runtime_error("upper terraces crowd the receiving reach");
        shelves.push_back({0,4,std::move(rim)});
        arms.push_back(std::move(high));
        std::ranges::reverse(low.course);
    }
    const auto mid=std::ranges::find(low.course,basin.sink);
    if (mid==low.course.end()) throw std::runtime_error("lost receiving station");
    low.joinedRivers.emplace_back(low.course.rbegin(),std::make_reverse_iterator(mid));
    low.course.erase(mid+1,low.course.end());
    water.regions.front()=std::move(low);
    for (auto& arm : arms) {
        water.drops.emplace_back(water.regions.size(),0);
        water.regions.push_back(std::move(arm));
    }
    for (auto& shelf : shelves) terraces.push_back(std::move(shelf));
    if (basin.upstream) PlanUpperPair(map,water,terraces,basin,need,limit,budget,seed);
}

static Spans PlotDisks(const WaterPlan& water,int squared)
{
    Spans clearings;
    const int clear=int(std::sqrt(squared));
    for (const auto& slot:water.settlement.slots) {
        const auto [x,y]=slot.target;
        for (int dy=-clear;dy<=clear;++dy) {
            const int dx=int(std::sqrt(squared-dy*dy));
            clearings.push_back({y+dy,x-dx,x+dx+1});
        }
    }
    return UnionRegionSpans(std::move(clearings));
}

static Spans WaterfallClearings(const WaterPlan& water)
{
    const int clear=MapGenControls::StartingPlotGrowRadius(water.startArea);
    return PlotDisks(water,clear*clear);
}

// The crest of each closed spring must divide just its own head, leaving
// the lake and the other reaches downstream. The shared body and the
// terrace budget change only if the entire family has clear shoulders.
static void PlanSharedSprings(const HeightField& map,WaterPlan& water,std::vector<RegionGuide>& terraces,
    int need,int limit,int budget,std::uint32_t seed)
{
    auto low=water.regions.front();
    std::vector<WaterBody> heads;
    std::vector<RegionGuide> slopes;
    std::optional<Point> first;
    // An open fork and closed springs share the same joint selection.
    // The downstream stem remains part of the first course. Both
    // upstream branches must be isolated before publishing any drop.
    const bool fork=low.equalHeadwaters;
    std::optional<std::array<Mouth,2>> pair;
    if (fork) {
        if (low.tributaries.size()!=1 || !low.joinedRivers.empty()) return;
        low.joinedRivers=std::move(low.tributaries);
        low.equalHeadwaters=false;
        pair=PairedSections(map,low,need,limit,seed);
        if (!pair) return;
    }
    const int margin=ShoreClearance+CliffPortApproach;
    const auto clearings=WaterfallClearings(water);
    for (int k=0;k<=int(low.joinedRivers.size());++k) {
        if (k) std::swap(low.course,low.joinedRivers[k-1]);
        std::optional<Point> near;
        if (first) {
            const int arms=1+int(low.joinedRivers.size());
            const int step=!fork && map.symmetry.order%arms==0 ? map.symmetry.order/arms : 1;
            near=map.symmetry.Map(*first,k*step);
        }
        const auto cut=pair ? std::optional{(*pair)[k]} :
            SelectSection(map,low,RegionInterior(low.rims,map.Extent()),need,limit,seed,true,near);
        if (!cut) return;
        if (!first) first=cut->Edge(cut->width/2).high;
        auto upper=low;
        upper.kind=WaterKind::River;
        if (!DivideReach(map,*cut,low,upper)) return;
        if (k) std::swap(low.course,low.joinedRivers[k-1]);
        auto rim=EncloseReach(map,*cut,upper,margin,seed,{},water,1,!fork,clearings);
        if (rim.empty()) return;
        const auto room=ExpandRegionRims(map,rim,ShoreClearance);
        for (auto& shelf:slopes)
            if (!CombineRegionRims(room,shelf.rims,RimOperation::Intersect).empty()) return;
        const auto surface=MapInterior(map,rim);
        if (!Intersection(surface,clearings).empty()) return;
        budget-=RegionArea(map,surface)-RegionArea(map,MapInterior(map,upper.rims));
        if (budget<0) return;
        heads.push_back(std::move(upper));
        slopes.push_back({0,4,std::move(rim)});
    }
    water.regions.front()=std::move(low);
    for (auto& arm:heads) {
        water.drops.emplace_back(water.regions.size(),0);
        water.regions.push_back(std::move(arm));
    }
    for (auto& shelf:slopes) terraces.push_back(std::move(shelf));
}

// The river survey precedes the macro edits of the joined shoreline.
// Recover its current banks inside its own land outline, with the
// original discharge extended into the sea. Detached coastal slivers
// are not part of the source-to-mouth component.
static std::vector<Contour> SpringBanks(const HeightField& map,const WaterBody& sea,const PrimaryIsland& land)
{
    const auto& river=*land.spring;
    auto window=CombineRegionRims(land.rims,river.rims,RimOperation::Join);
    auto wet=CombineRegionRims(window,sea.rims,RimOperation::Intersect,false);
    for (const auto& part : RegionComponents(MapInterior(map,wet)))
        if (Covers(part,river.course.front()) && Covers(part,river.course.back()))
            return OutlineRegionSpans(part,false);
    return {};
}

// An island source has an explicit, closed catchment. Only divide that
// reach, never the entire coast with its other islands and tributaries.
void PlanSpringTerraces(const HeightField& map,WaterPlan& water,std::vector<RegionGuide>& terraces,
    int need,int limit,int density,int budget,std::uint32_t seed)
{
    if (density<20) return;
    std::optional<Mouth> representative;
    for (const auto& land : water.primary) {
        if (!land.spring || land.chord<90) continue;
        auto lower=*land.spring;
        lower.rims=SpringBanks(map,water.regions.front(),land);
        if (lower.rims.empty()) continue;
        auto upper=lower;
        const auto anchor=map.symmetry.Enabled() ? water.primary.front().center : land.center;
        const auto key=CoordinateHash(anchor.x,anchor.y,seed^0x77617472u);
        const auto footprint=RegionInterior(lower.rims,map.Extent());
        auto lip=SelectSection(map,lower,footprint,need,limit,key,true);
        if (!lip || !DivideReach(map,*lip,lower,upper)) continue;
        auto rims=EncloseReach(map,*lip,upper,9,key,land.rims,water,1,true);
        const int used=RegionArea(map,RegionInterior(rims,map.Extent()));
        if (rims.empty() || used>budget) continue;
        auto sea=water.regions.front();
        auto* course=&sea.course;
        if (*course!=land.spring->course) {
            const auto i=std::ranges::find(sea.joinedRivers,land.spring->course);
            if (i==sea.joinedRivers.end()) throw std::logic_error("lost island river identity");
            course=&*i;
        }
        sea.rims=CombineRegionRims(sea.rims,upper.rims,RimOperation::Subtract,false);
        std::vector<Contour> islands;
        if (map.symmetry.Enabled() && !representative) representative=lip;
        PlanDropIsland(map,*lip,footprint,lower,upper,key,islands,
            representative ? &*representative : nullptr,int(water.drops.size()));
        if (!islands.empty()) sea.rims=CombineRegionRims(sea.rims,islands,RimOperation::Subtract,false);
        *course=lower.course;
        if (sea.rims.size()!=water.regions.front().rims.size() || !WaterBodyConnected(map,sea)) continue;
        std::erase_if(sea.bankWidths,[&](const auto& sample) {
            return lip->Above(sample.at) && Covers(land.rims,sample.at);
        });
        water.dropIslands.insert(water.dropIslands.end(),islands.begin(),islands.end());
        water.regions.front()=std::move(sea);
        water.drops.emplace_back(water.regions.size(),0);
        water.regions.push_back(std::move(upper));
        terraces.push_back({0,4,std::move(rims)});
        budget-=used;
    }
}

}

static void ConnectBankArms(HeightField&,WaterPlan&,std::vector<RegionGuide>&,
    std::span<const Contour>,const JointSources&,const CurveArrangement&,std::span<const RimEdge>);

// Intersect the existing valley with the low side of each surveyed
// fall. Its upstream shoulder belongs to the same outer upland as
// the homes. Only commit when every arm has a matching section.
static void SurveyInletDrops(const HeightField& map,WaterPlan& water,std::vector<Contour>& valleys,
    int need,int limit,std::uint32_t seed)
{
    const auto n=water.regions.size();
    if (n!=valleys.size() || n<2 || std::ranges::any_of(water.regions,[](const WaterBody& b) {
        return b.openMouths.size()!=1 || b.lakeMouths.size()!=1;
    })) return;
    auto floors=CombineRegionRims(valleys,OutlineRegionSpans(water.SurveyExtent(map),true),RimOperation::Join);
    if (floors.size()!=n) return;
    auto bodies=water.regions;
    std::vector<Contour> cuts;
    std::optional<Point> first;
    for (std::size_t i=0;i<n;++i) {
        auto& river=bodies[i];
        const auto pool=river.lakeMouths.front();
        const auto host=std::ranges::find_if(floors,[&](const auto& f){return Covers(std::span(&f,1),pool);});
        if (host==floors.end()) return;
        std::optional<Point> image;
        if (first) image=map.symmetry.Reflection() ? map.symmetry.center+(map.symmetry.center-*first) :
            map.symmetry.Map(*first,int(i));
        const auto mouth=SelectSection(map,river,RegionInterior(river.rims,map.Extent()),need,limit,seed,false,image);
        if (!mouth) return;
        if (!first) first=mouth->Edge(mouth->width/2).high;
        auto head=river;
        if (!DivideReach(map,*mouth,river,head)) return;
        auto floor=MapInterior(map,{*host});
        for (auto& row:floor) {
            if (mouth->Horizontal()) {
                if (mouth->High(row.y-mouth->origin.y)) row.past=row.first;
            } else if (mouth->Front()) row.first=std::max(row.first,mouth->origin.x);
            else row.past=std::min(row.past,mouth->origin.x);
        }
        std::erase_if(floor,[](const auto& r){return r.past<=r.first;});
        auto rim=OutlineRegionSpans(floor,true);
        if (rim.size()!=1 || std::ranges::any_of(rim.front().Edges(),[&](auto e){return !e.InMap(map);})) return;
        for (int u=-CliffPortApproach;u<mouth->width+CliffPortApproach;++u)
            if (!Covers(floor,mouth->Edge(u).Low())) return;
        cuts.push_back(std::move(rim.front()));
        bodies.push_back(std::move(head));
    }
    valleys=std::move(cuts);
    water.regions=std::move(bodies);
    for (std::size_t i=0;i<n;++i) water.drops.emplace_back(n+i,i);
}

void PlanDropIslands(const HeightField& map,WaterPlan& water,std::span<const RegionGuide> regions,std::uint32_t seed)
{
    const auto before=water.dropIslands.size();
    for (auto [high,low]:water.drops) {
        const auto lips=Outlets(water.DropLine(high,low));
        if (lips.size()!=1) continue; // preserve a divider already in the drawing
        auto& upper=water.regions.at(high);
        auto& lower=water.regions.at(low);
        auto footprint=RegionInterior(upper.rims,map.Extent());
        const auto tail=RegionInterior(lower.rims,map.Extent());
        footprint.insert(footprint.end(),tail.begin(),tail.end());
        PlanDropIsland(map,DropMouth(lips.front()),UnionRegionSpans(std::move(footprint)),lower,upper,
            seed,water.dropIslands);
    }
    if (before==water.dropIslands.size()) return;
    water.sharedEdges=water.SharedBanks(map,regions);
    RebuildWaterGuides(map,water);
    water.target=water.area;
}

std::vector<RegionGuide> PlanWaterfalls(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    int density,std::uint32_t seed,const WallSpace& projected,const BasinSection* basin,std::vector<Contour>* valleys)
{
    std::vector<RegionGuide> terraces{{0,0,{}}};
    if (!density || water.regions.empty() || rules.Waterfalls().empty()) return terraces;
    const int dry=map.Height()*(2*map.Width()-1)-water.area;
    const int budget=31*dry*density/10000;
    const auto [narrow,wide]=std::ranges::minmax_element(rules.Waterfalls(),{},&JunctionShape::width);
    const auto original=water.regions.size();
    if (valleys && CoordinateHash(map.Width(),map.Height(),seed^0x77617472u)%100<unsigned(density))
        SurveyInletDrops(map,water,*valleys,narrow->width-2,wide->width-2,seed);
    if (basin) {
        PlanReceivingTerraces(map,water,terraces,*basin,narrow->width-2,wide->width-2,budget,seed);
    } else if (water.sharedSprings || (original==1 && water.regions.front().equalHeadwaters &&
        map.symmetry.Reflection() && CoordinateHash(map.Width(),map.Height(),seed^0x77617472u)%100<unsigned(density))) {
        PlanSharedSprings(map,water,terraces,narrow->width-2,wide->width-2,budget,seed);
    } else if (!water.primary.empty() && map.symmetry.Enabled()) {
        // A waterfall changes both a river reach and the adjacent cliff.
        // The indivisible proposal is a complete family of catchments.
        auto draft=water;
        auto shelves=terraces;
        PlanSpringTerraces(map,draft,shelves,narrow->width-2,wide->width-2,density,budget,seed);
        const auto n=std::size_t(map.symmetry.order);
        if (draft.drops.size()==n && shelves.size()==1+n && draft.dropIslands.size()%n==0) {
            const auto center=[&](const RegionGuide& g) {
                Point total{};
                int count=0;
                for (const auto& rim : g.rims) for (auto e : rim.Edges()) {
                    total=total+e.high;
                    ++count;
                }
                return Point{total.x/count,total.y/count};
            };
            bool matched=true;
            for (int k=1;k<map.symmetry.order;++k) {
                const auto d=center(shelves[k+1])-map.symmetry.Map(center(shelves[1]),k);
                if (std::max(std::abs(d.x),std::abs(d.y))>ShoreClearance) matched=false;
            }
            if (matched) {
                water=std::move(draft);
                terraces=std::move(shelves);
            }
        }
    } else if (!water.primary.empty())
        PlanSpringTerraces(map,water,terraces,narrow->width-2,wide->width-2,density,budget,seed);
    const auto clearings=WaterfallClearings(water);
    for (std::size_t i=0; i<original; ++i) {
        const auto& river=water.regions[i];
        if (river.kind!=WaterKind::River || river.reversible || !river.joinedRivers.empty() || river.course.size()<16) continue;
        // A surveyed basin family owns the elevations of its feeders.
        // A one-sided random drop would split one member and leave the
        // other on the common floor. Grouped drops are planned above.
        if (std::ranges::any_of(water.basinGroups,[&](const auto& basins) {
            return std::ranges::find(basins,i)!=basins.end();
        })) continue;
        const auto rank=CoordinateHash(static_cast<int>(i),map.Width(),seed^0x77617472u);
        if (rank%100>=static_cast<unsigned>(density)) continue;
        std::size_t id=i,parent=0;
        const auto& group=map.symmetry;
        const auto onAxis=[&](Point p){return group.Map(p)==p;};
        const bool axial=group.Reflection() && onAxis(river.course.front()) && river.openMouths.size()==2;
        const bool nested=river.course.size()>=40 && density>=65 && (axial || (rank/100)%3==0);
        for (int tier=0; tier<=(nested ? 1 : 0); ++tier) {
            auto lower=water.regions[id], upper=lower;
            const auto footprint=RegionInterior(lower.rims,map.Extent());
            auto mouth=SelectSection(map,lower,footprint,narrow->width-2,wide->width-2,rank+17*tier,
                false,{},axial && nested ? 3-tier : 0);
            if (!mouth || !DivideReach(map,*mouth,lower,upper)) break;
            auto rims=EncloseReach(map,*mouth,upper,nested && !tier ? 23 : 11,
                rank+31*tier,terraces[parent].rims,water,int(id+1),false,clearings);
            if (rims.empty()) break;
            if (!tier && RegionArea(map,RegionInterior(rims,map.Extent()))>budget) break;
            PlanDropIsland(map,*mouth,footprint,lower,upper,seed,water.dropIslands);
            water.drops.emplace_back(water.regions.size(),id);
            terraces.push_back({parent,4,std::move(rims)});
            parent=terraces.size()-1;
            water.regions[id]=std::move(lower);
            id=water.regions.size();
            water.regions.push_back(std::move(upper));
        }
        if (!water.drops.empty()) break;
    }
    if (!water.drops.empty()) {
        if (water.openContacts) water.sharedEdges=water.SharedBanks(map,terraces);
        RebuildWaterGuides(map,water);
        if (!water.openContacts) {
            auto draft=map;
            auto originalArms=ReliefArcs(DescribeRegionLevels(terraces,draft),water);
            originalArms.insert(originalArms.end(),water.shores.begin(),water.shores.end());
            JointSources sources;
            const CurveArrangement faces(draft,originalArms,water.BoundarySeams(),{},water.BoundaryLandmarks(draft));
            BindDrops(draft,water,rules,projected,sources,faces,originalArms);
            water.DeclareContacts(draft,rules);
            ConnectBankArms(draft,water,terraces,originalArms,sources,faces,{});
        }
    }
    return terraces;
}

namespace
{
Spans Difference(const Spans& a,const Spans& b)
{
    Spans result;
    for (auto s : a) {
        auto t=std::ranges::lower_bound(b,s.y,{},&RegionSpan::y);
        for (; t!=b.end() && t->y==s.y && t->first<s.past; ++t) {
            if (s.first<t->first) result.push_back({s.y,s.first,t->first});
            s.first=std::max(s.first,t->past);
        }
        if (s.first<s.past) result.push_back(s);
    }
    return result;
}

Spans Intersection(const Spans& a,const Spans& b)
{
    Spans result;
    auto other=b.begin();
    for (const auto s : a) {
        while (other!=b.end() && (other->y<s.y || (other->y==s.y && other->past<=s.first))) ++other;
        for (auto t=other; t!=b.end() && t->y==s.y && t->first<s.past; ++t)
            result.push_back({s.y,std::max(t->first,s.first),std::min(t->past,s.past)});
    }
    return result;
}

using EdgeSet=std::set<RimEdge>;
EdgeSet SharedRim(const std::vector<Contour>& land,const std::vector<Contour>& water)
{
    EdgeSet shore,result;
    for (const auto& rim : water) shore.insert(rim.Edges().begin(),rim.Edges().end());
    for (const auto& rim : land) for (auto e : rim.Edges()) if (shore.contains(e)) result.insert(e);
    return result;
}

constexpr int ContactReach=5;
constexpr int ContactSpacing=2*ContactReach+2;
// The turn belongs to the three directed guides. It can disappear
// in a later union and owns neither a template nor a reservation.
struct Crossing {
    Point vertex;
    int direction;
    bool leading;

    const JunctionShape& Shape(const CliffRules& rules) const {
        const auto& catalog=rules.Transitions();
        const auto it=std::ranges::find_if(catalog,[&](const JunctionShape& candidate) {
            return candidate.direction==direction && candidate.leading==leading;
        });
        if (it==catalog.end()) throw std::runtime_error("no native transition");
        return *it;
    }
};

std::vector<Crossing> ContactVertices(const std::vector<Contour>& land,const EdgeSet& shared,
    std::span<const Contour> banks,std::string* reason)
{
    const auto reject=[&](const char* cause) {
        if (reason) *reason=cause;
        return std::vector<Crossing>{};
    };
    std::vector<Crossing> result;
    for (const auto& rim : land) {
        const auto& edges=rim.Edges();
        if (!rim.closed || edges.empty()) return reject("invalid initial ring");
        const auto n=edges.size();
        std::vector<std::size_t> stations;
        for (std::size_t i=0; i<n; ++i)
            if (shared.contains(edges[i])!=shared.contains(edges[(i+n-1)%n])) stations.push_back(i);
        if (stations.empty()) {
            if (shared.contains(edges.front())) return reject("no dry return");
            continue;
        }
        // Only the change of ownership matters. Ordinary lengths and the
        // distance between two raw vertices say nothing about the native
        // footprint. Its placement follows after both rings are complete.
        const auto direction=[&](std::size_t i,Point p,bool entering) {
            const auto reach=std::min<std::size_t>(ContactReach,n-1);
            const auto delta=edges[(i+reach)%n].Start()-edges[(i+n-reach)%n].Start();
            const auto vertex=edges[i].Start();
            const auto wet=entering ? edges[(i+reach)%n].Start()-vertex : vertex-edges[(i+n-reach)%n].Start();
            const auto dry=delta-wet;
            const auto tangent=[&](Point along) {
                const int sign=entering ? 1 : -1;
                const bool east=along.y>=3 && sign*dry.x>=2;
                const bool south=-along.x>=3 && sign*dry.y>=2;
                if (east || south) return east && (!south || along.y>-along.x) ? 1 : 2;
                if (along.x>=3 && dry.x>=3) return 0;
                if (along.y<=-3 && dry.y<=-3) return 3;
                return -1;
            };
            int outward=tangent(wet);
            // A bend at the end of the window can return over the
            // incident arm. Its direct approach is still a real tangent.
            for (int distance=int(reach)-1; outward<0 && distance>0; --distance) {
                const auto tip=edges[(i+n+(entering ? distance : -distance))%n].Start();
                outward=tangent(entering ? tip-vertex : vertex-tip);
            }
            // At a perpendicular lake entry the tangent on the dry and
            // submerged portions is identical. Use the third, surviving
            // bank to orient the native junction in that case.
            if (outward<0) for (const auto& bank : banks) {
                const auto& line=bank.Edges();
                const auto at=std::ranges::find(line,p,&RimEdge::Start);
                if (at==line.end()) continue;
                const auto k=at-line.begin(),m=static_cast<std::ptrdiff_t>(line.size());
                const auto r=std::min<std::ptrdiff_t>(ContactReach,m-1);
                outward=tangent(entering ? p-line[(k+m-r)%m].Start() : line[(k+r)%m].Start()-p);
                break;
            }
            // A straight incident cliff still has an unambiguous
            // water side. Its free return can be swept to the native
            // socket when the third arm enters across that cliff.
            if (outward<0) {
                const auto face=edges[i].outward;
                if (face==edges[(i+n-1)%n].outward &&
                    std::ranges::any_of(banks,[&](const auto& bank) {
                        return std::ranges::any_of(bank.Edges(),[&](auto e) {
                            return (e.Start()==p || e.End()==p) && (e.outward%2!=face%2);
                        });
                    })) outward=face;
            }
            return outward;
        };
        for (auto i : stations) {
            const auto p=edges[i].Start();
            const bool entering=shared.contains(edges[i]);
            auto outward=direction(i,p,entering);
            // At a tight bend use the actual incident water-cliff normal.
            if (outward<0) outward=edges[entering ? i : (i+n-1)%n].outward;
            result.push_back({p,outward,(outward<2)==entering});
        }
    }
    return result;
}

BoundaryJunction ConnectVertex(Crossing c,const JunctionShape& shape,int owner,int datum)
{
    const auto p=c.vertex;
    const auto xy=[&](int u,int v) { return p+(shape.direction%2 ? Point{v,u} : Point{u,v}); };
    const auto dir=[&](int d) { return shape.direction%2 ? 3-d : d; };
    const bool back=CliffSide(shape.direction)==2;
    BoundaryJunction junction{&shape,p-shape.vertex,datum,{},{}};
    for (const auto& socket : shape.sockets) {
        // A rear shore ends at the high frame; no shore edge crosses it.
        if (back && socket.family==BoundaryFamily::Shore) continue;
        const RimEdge edge{junction.origin+socket.port.cell,CliffOutward(socket.port)};
        junction.seams.push_back({edge,datum,datum+(socket.family==BoundaryFamily::Shore ? 0 : 4),
            socket.family==BoundaryFamily::Cliff ? 0 : owner,0});
    }
    if (!back && shape.leading) {
        junction.seams.push_back({{xy(0,-1),dir(3)},datum,datum+4,0,0});
        junction.seams.push_back({{xy(-1,-2),dir(2)},datum,datum+4,0,0});
    }
    return junction;
}

}

// Keep only connected parts sharing an actual attachment.
Spans AttachedHigh(const MapDomain& map,const Spans& high,const Spans& anchors,const Spans& strip)
{
    Spans attached;
    for (const auto& rim : OutlineRegionSpans(high,true)) {
        if (!rim.closed || rim.Edges().empty()) return {};
        auto part=RegionInterior({rim},map.Extent());
        if (!Covers(part,rim.Edges().front().high) || !RegionSpansMeet(part,anchors)
            || (!strip.empty() && !RegionSpansMeet(part,strip))) continue;
        attached.insert(attached.end(),part.begin(),part.end());
    }
    return Intersection(high,UnionRegionSpans(std::move(attached)));
}


// Closing a moved sector can detach a tip or surround a pocket. Only
// newly cut rings of the same owner are eligible for the public editor's
// small-loop rule. Existing holes and the other face remain intact.
static void RetireCutTips(const MapDomain& map,std::span<const Contour> original,
    RimSet& rims,const Spans& opposite,const std::vector<bool>& locks)
{
    if (rims.size()<=original.size()) return;
    std::erase_if(rims,[&](const Contour& ring) {
        if (!IsDiscardableClosedLoop(ring)) return false;
        if (std::ranges::any_of(original,[&](const auto& old) {
            return old.Edges()==ring.Edges();
        })) return false;
        const auto part=RegionInterior({ring},map.Extent());
        if (part.empty() || !Intersection(part,opposite).empty()) return false;
        auto fragment=ring;
        return DiscardSmallLoop(map,fragment,locks,nullptr);
    });
}

// Retire only newly enclosed loops incident on both owners. A removed
// loop changes the enclosing bank as a whole, never individual faces.
static void CloseBankReturns(const MapDomain& map,const RimSet& high,RimSet& banks,
    const std::vector<bool>& locks,const RimSet& previous,const RimSet& reserved={})
{
    const auto both=CombineRegionRims(high,banks,RimOperation::Join);
    const auto upper=MapInterior(map,high),lower=MapInterior(map,banks),prior=MapInterior(map,previous);
    for (const auto& ring : both) {
        const auto& edges=ring.Edges();
        if (!IsDiscardableClosedLoop(ring) || TwiceDirectedArea(edges)>=0 ||
            std::ranges::none_of(edges,[&](auto e){return Covers(upper,e.high);}) ||
            std::ranges::none_of(edges,[&](auto e){return Covers(lower,e.high);})) continue;
        if (std::ranges::all_of(edges,[&](auto e) {
            return Covers(prior,e.high) && !Covers(prior,e.Low());
        })) continue;
        const auto hole=std::span(&ring,1);
        if (!CombineRegionRims(hole,both,RimOperation::Intersect).empty() ||
            !CombineRegionRims(hole,reserved,RimOperation::Intersect).empty()) continue;
        auto fragment=ring;
        if (DiscardSmallLoop(map,fragment,locks,nullptr))
            banks=CombineRegionRims(banks,hole,RimOperation::Join,false);
    }
}

// When required land joins an island to another bank their two
// directed boundaries have one successor. Every former ring must
// contribute surviving edges to one ring, and every successor needs
// an origin. A split, a new hole or a lost source is not a union.
static bool JoinedBankRings(std::span<const Contour> before,std::span<const Contour> after,
    const Spans& required)
{
    if (after.size()>=before.size()) return false;
    std::map<RimEdge,std::size_t> edges;
    for (std::size_t i=0; i<after.size(); ++i) for (auto e : after[i].Edges())
        if (!edges.emplace(e,i).second) return false;
    std::map<std::size_t,std::vector<bool>> sources;
    for (const auto& ring : before) {
        std::optional<std::size_t> next;
        bool contact=false;
        for (auto e : ring.Edges()) {
            const auto it=edges.find(e);
            if (it==edges.end()) {
                if (Covers(required,e.Low())) contact=true;
                continue;
            }
            if (next && *next!=it->second) return false;
            next=it->second;
        }
        if (!next) return false;
        sources[*next].push_back(contact);
    }
    if (sources.size()!=after.size()) return false;
    for (const auto& [id,origins] : sources)
        if (origins.size()>1 && std::ranges::find(origins,false)!=origins.end()) return false;
    return true;
}

// Optional edits of a shared bank and later island proposals spend
// the same allowance. Required supports own their footprint separately.
static int WaterAllowance(const WaterPlan& water)
{
    const int reserve=water.target/(water.layout==WaterLayout::Inland ? 20 : 32);
    return water.area-water.target+reserve;
}

// A dry return trapped between a shore and the playable edge has to
// carry both the junction approach and a complete grade. Grow a single
// shoulder from the existing coast before any junction or ramp is fixed.
// The original upland and the water outline both remain inside their
// respective regions. The caller owns the buildable space around it.
static void GiveBankFrontage(const HeightField& map,Spans& high,const std::vector<Spans>& basins,
    const ContactPlanner::Available& open,int budget,const Spans& core,const Spans& required)
{
    constexpr int frontage=MinimumPlateauSection+2*CliffPortApproach;
    const auto wet=[&](Point p) {
        return std::ranges::any_of(basins,[&](const Spans& area){return Covers(area,p);});
    };
    auto enlarged=high;
    Spans released;
    for (const auto& rim : OutlineRegionSpans(high,true)) {
        const auto& edges=rim.Edges();
        if (edges.empty() || !std::ranges::any_of(edges,[&](auto e){return !e.InMap(map);})) continue;
        const auto shore=[&](RimEdge e){return e.InMap(map) && wet(e.Low());};
        const auto dry=[&](RimEdge e){return map.InsideLocalSize(e.high,4) &&
            map.InsideLocalSize(e.Low(),0) && !wet(e.Low());};
        const int n=int(edges.size());
        int usable=0;
        for (auto e : edges) if (dry(e)) ++usable;
        if (!usable) continue;
        // Other long arms of a plateau say nothing about a short return
        // trapped between the coast and the map edge. On a broad shelf
        // the lower floor can take back a corner of the optional shoulder.
        if (usable>=frontage) {
            for (int i=0;i<n;++i) if (shore(edges[i])) for (int sign : {1,-1}) {
                const auto edge=[&](int k) {return edges[(i+sign*k+n)%n];};
                if (!dry(edge(1))) continue;
                int end=1,room=0;
                bool returns=false;
                for (;end<n && edge(end).InMap(map) && !shore(edge(end));++end)
                    if (dry(edge(end))) {
                        if (end==room+1) ++room;
                        else returns=true;
                    }
                if (end==n || shore(edge(end)) || room>=frontage) continue;
                const auto along=Direction[(edges[i].outward+(sign==1 ? 1 : 3))%4];
                const auto in=Direction[edges[i].outward^2];
                // Follow the incident bank to the first complete section
                // on the playable shelf. The boundary must still leave
                // by the same side of the diamond.
                Spans cut;
                bool ready=false;
                for (int k=0;k<n && shore(edge(-k));++k) {
                    const auto start=edge(-k).high;
                    const auto delta=edges[i].high-start;
                    // The section at the far edge bounds the released strip.
                    // It is retained, so it costs no cell of the frontage.
                    if (delta.x*along.x+delta.y*along.y>frontage) break;
                    if (edge(-k).outward!=edges[i].outward) continue;
                    int width=0;
                    auto p=start;
                    for (;map.Contains(p) && Covers(high,p);p=p+in)
                        width+=map.InsideLocalSize(p,4);
                    if (map.Contains(p)) break;
                    if (width>=frontage) {ready=true;break;}
                    for (p=start;map.Contains(p);p=p+in)
                        cut.push_back({p.y,p.x,p.x+1});
                }
                if (!ready) {
                    if (!returns) continue;
                    // When the arm folds out of LocalSize and back,
                    // only the first stretch can serve this landing.
                    // Extend its upper shoulder against the neighbouring
                    // bank, within the same surveyed support.
                    int begin=0,stop=frontage;
                    for (int v=0;v<frontage;++v) {
                        const auto here=edges[i].high-Point{in.x*v,in.y*v};
                        const auto at=[&](int u){return here+Point{along.x*u,along.y*u};};
                        int a=0;
                        while (a<frontage && wet(at(a))) ++a;
                        int b=a;
                        while (b<frontage && map.InsideLocalSize(at(b),4) && !wet(at(b)) &&
                            (Covers(high,at(b)) || open(at(b)))) ++b;
                        if (std::min(b,stop)-std::max(a,begin)<CliffPortApproach) break;
                        for (int u=a;u<b;++u) {
                            const auto q=at(u);
                            enlarged.push_back({q.y,q.x,q.x+1});
                        }
                        begin=a; stop=b;
                    }
                    continue;
                }
                // Include the old exposed tip up to the original exit.
                for (int k=1;k<end;++k) {
                    for (auto p=edge(k).high;map.Contains(p) && Covers(high,p);p=p+in)
                        cut.push_back({p.y,p.x,p.x+1});
                }
                cut=Difference(UnionRegionSpans(std::move(cut)),core);
                if (Intersection(cut,required).empty())
                    released.insert(released.end(),cut.begin(),cut.end());
            }
            continue;
        }
        for (int i=0;i<n;++i) {
            const auto e=edges[i];
            if (!shore(e)) continue;
            const int sign=dry(edges[(i+1)%n]) ? 1 : dry(edges[(i+n-1)%n]) ? -1 : 0;
            if (!sign) continue;
            const auto along=Direction[(e.outward+(sign==1 ? 1 : 3))%4],inward=Direction[e.outward^2];
            // Round both far corners and clip only to the dry space of
            // this proposal. Never project the shoulder across a channel.
            int previousFirst=0,previousPast=1;
            for (int step=0;step<frontage;++step) {
                const auto p=e.high+Point{along.x*step,along.y*step};
                const int depth=MinimumPlateauSection+CliffPortApproach-
                    std::max(0,step+CliffPortApproach-frontage);
                int first=depth,past=0;
                const auto at=[&](int t){return p+Point{inward.x*t,inward.y*t};};
                for (int t=0;t<depth;++t) {
                    const auto q=at(t);
                    if (!map.Contains(q)) break;
                    if (wet(q)) {
                        if (past) break;
                        continue;
                    }
                    if (!Covers(high,q) && !open(q)) break;
                    first=std::min(first,t);
                    past=t+1;
                }
                if (past<=previousFirst || previousPast<=first) break;
                for (int t=first;t<past;++t) {
                    const auto q=at(t);
                    enlarged.push_back({q.y,q.x,q.x+1});
                }
                previousFirst=first;
                previousPast=past;
            }
            break;
        }
    }
    if (enlarged.size()==high.size() && released.empty()) return;
    enlarged=UnionRegionSpans(std::move(enlarged));
    if (!released.empty()) enlarged=Difference(enlarged,UnionRegionSpans(std::move(released)));
    if ((!budget || RegionArea(map,enlarged)<=budget) &&
        RegionComponents(enlarged).size()==RegionComponents(high).size()) high=std::move(enlarged);
}

static std::vector<RegionGuide> IntersectPlateau(const WaterPlan& before,
    const HeightField& map,WaterPlan& water,const CliffRules& rules,
    const Spans& footprint,const Spans& core,int budget,const ContactPlanner::Available& available,
    const Spans& required={},std::string* reason=nullptr,const FixedSpace* fixtures=nullptr,
    std::span<const RimEdge> retained={},const Spans& neighbors={})
{
    const auto reject=[&](const char* cause) {
        if (reason && reason->empty()) *reason=cause;
        return std::vector<RegionGuide>{};
    };
    if (rules.Transitions().empty()) return reject("missing transition inventory");
    std::vector<Spans> basins;
    for (const auto& body : water.regions) basins.push_back(RegionInterior(body.rims,map.Extent()));
    std::vector<std::size_t> touched;
    for (std::size_t i=0; i<basins.size(); ++i)
        if (RegionSpansMeet(footprint,basins[i])) touched.push_back(i);
    if (touched.empty()) return reject("no touched water");
    const bool lake=touched.size()==1 && water.regions[touched.front()].kind==WaterKind::Lake;
    // Decide which side owns the overlap before making any junctions.
    // A voluntary plateau beyond the allowance still meets the existing
    // bank. Intersect once, keeping its attached dry components.
    const bool projectBank=lake && (!required.empty() || !water.enforceDesignTargets ||
        RegionArea(map,Intersection(footprint,basins[touched.front()]))<=WaterAllowance(water));
    Spans high;
    std::map<std::size_t,RimSet> changed;
    // The support may close an inlet of an existing high region. Its
    // own outline is not the boundary that will receive the junctions.
    const bool natural=water.openContacts && !required.empty();
    const bool merging=!neighbors.empty() || (natural && std::ranges::any_of(water.sharedEdges,[&](RimEdge e) {
        return Covers(footprint,e.high) || Covers(footprint,e.Low());
    }));
    const auto combined=[&](Spans side) {
        if (!neighbors.empty()) FitPlateau(side,neighbors,{});
        return side;
    };
    std::vector<bool> locks;
    if (natural) {
        locks=water.FixtureLocks(map);
        locks.resize(std::size_t(map.Extent())*map.Extent());
        ProtectWaterEndpoints(map,water,locks);
        const auto hold=[&](Point p) { if (map.Contains(p)) locks[map.Index(p)]=true; };
        for (auto edge : retained) {hold(edge.high);hold(edge.Low());}
        for (auto p : map.fixtures.All().body) hold(p);
        for (auto [p,z] : map.fixtures.All().landings.Cells()) hold(p);
        if (fixtures) for (auto [p,z] : fixtures->landings.Cells()) hold(p);
    }
    // Intersect whole rings before selecting any junction. A river
    // can separate the two dry sides of a massif. A mandatory support
    // contributes its own contour and can share part of either bank.
    auto outline=OutlineRegionSpans(footprint,true);
    if (!projectBank && !natural) {
        for (auto id : touched)
            outline=CombineRegionRims(outline,water.regions[id].rims,RimOperation::Subtract);
        if (!required.empty())
            outline=CombineRegionRims(outline,OutlineRegionSpans(required,true),RimOperation::Join);
    }
    high=RegionInterior(outline,map.Extent());
    if (!required.empty() && !natural) high=AttachedHigh(map,high,required);
    else if (!core.empty() && !projectBank) high=AttachedHigh(map,high,core);
    if (high.empty()) return reject("no attached high region");
    if (available && Connectivity::Main(water.settlement.connectivity) && !projectBank)
        GiveBankFrontage(map,high,basins,available,budget,core,required);
    if (!Difference(required,high).empty()) return reject("lost supporting footprint");
    outline=OutlineRegionSpans(high,true);
    for (auto id : touched) {
        const auto& body=water.regions[id];
        auto banks=CombineRegionRims(body.rims,outline,RimOperation::Subtract,false);
        if (SharedRim(outline,banks).empty()) continue;
        if (body.level) return reject("different water level");
        changed.emplace(id,std::move(banks));
    }
    if (changed.empty()) return reject("no shared bank");
    auto proposal=water;
    auto rims=std::move(outline);
    const int area=RegionArea(map,high);
    if (rims.empty() || !area) return reject("empty high region");
    if (water.enforceDesignTargets) {
        // An exterior shelf can already exceed the single-hill limit.
        // Only a retained core enclosing the map perimeter can carry
        // that area forward. A new hill cannot grow through the limit.
        if (budget && area>budget) return reject("area");
        const int limit=map.Height()*(2*map.Width()-1)/2;
        if (area>limit) {
            if (RegionArea(map,core)<=limit || !Difference(core,high).empty()) return reject("area");
            for (const auto& rim:MapRims(map)) for (const auto& e:rim.Edges())
                if (!Covers(core,e.high)) return reject("area");
        }
    }
    EdgeSet common;
    for (auto& [id,banks] : changed) {
        // Projecting the opposite bank can temporarily surround
        // ground consumed by the new plateau. Compare the joined
        // edit with the original basin, never its intermediate cut.
        const auto& original=before.regions.at(id).rims;
        const auto side=combined(high);
        const auto joined=neighbors.empty() ? rims : OutlineRegionSpans(side,true);
        if (natural) {
            const auto previous=combined(basins[id]);
            CloseBankReturns(map,joined,banks,locks,OutlineRegionSpans(previous,true));
            if (banks.size()>original.size()) {
                const auto prior=banks;
                RetireCutTips(map,original,banks,side,locks);
                const auto lost=CombineRegionRims(prior,banks,RimOperation::Subtract);
                if (!lost.empty()) std::erase_if(proposal.sharedEdges,[&](RimEdge edge){return Covers(lost,edge.Low());});
            }
        }
        if (!std::ranges::all_of(banks,&Contour::closed) ||
            (banks.size()!=original.size() && !(merging && JoinedBankRings(original,banks,required))))
            return reject("water topology");
        // A second contact can trap an unbuildably thin dry pocket
        // between the same two rims. Require a usable cross section in a
        // new return before committing either of the two raw contacts.
        if (water.enforceDesignTargets && required.empty()) {
            const auto both=CombineRegionRims(joined,banks,RimOperation::Join);
            for (const auto& ring : both) if (TwiceDirectedArea(ring.Edges())<0) {
                bool touchesHigh=false,touchesWater=false;
                for (const auto e : ring.Edges()) {
                    touchesHigh|=Covers(high,e.high);
                    touchesWater|=Covers(basins[id],e.high);
                }
                if (!touchesHigh || !touchesWater) continue;
                const auto gap=RegionInterior({ring},map.Extent());
                const bool open=std::ranges::any_of(gap,[&](RegionSpan row) {
                    for (int x=row.first; x+6<=row.past; ++x) {
                        bool fits=true;
                        for (int dy=1; dy<6 && fits; ++dy)
                            fits=Covers(gap,{x,row.y+dy}) && Covers(gap,{x+5,row.y+dy});
                        if (fits) return true;
                    }
                    return false;
                });
                if (!open) return reject("narrow dry return");
            }
        }
        const auto shared=SharedRim(joined,banks);
        if (shared.empty()) return reject("lost shared bank");
        common.insert(shared.begin(),shared.end());
        proposal.regions[id].rims=std::move(banks);
        if (!WaterBodyConnected(map,proposal.regions[id])) return reject("water connectivity");
    }
    std::vector<RegionGuide> result;
    std::vector<Spans> interiors;
    for (const auto& rim : rims) {
        if (!rim.closed || rim.Edges().empty()) return reject("invalid contact ring");
        auto inside=RegionInterior({rim},map.Extent());
        if (!Covers(inside,rim.Edges().front().high)) continue;
        if (water.enforceDesignTargets && RegionArea(map,inside)<MinimumMainPlateauArea) return reject("small high region");
        if (water.enforceDesignTargets && !SeparatedExits(map,rim,10)) return reject("short open rim");
        result.push_back({0,4,{rim}});
        interiors.push_back(std::move(inside));
    }
    // A hole in an area-targeted massif stays on its owning polygon, not
    // a separate raised fragment with a second copy of the same footprint.
    for (const auto& rim : rims) {
        const auto edge=rim.Edges().front();
        if (Covers(RegionInterior({rim},map.Extent()),edge.high)) continue;
        auto owner=std::ranges::find_if(interiors,[&](const auto& part) { return Covers(part,edge.high); });
        if (owner==interiors.end() || (water.enforceDesignTargets && rim.Edges().size()<12)) return reject("unattached or small hole");
        result[owner-interiors.begin()].rims.push_back(rim);
    }
    if (!required.empty() && result.size()!=1) return reject("disconnected high region");
    if (merging) std::erase_if(proposal.sharedEdges,[&](RimEdge edge) {
        return Covers(high,edge.Low());
    });
    proposal.sharedEdges.insert(common.begin(),common.end());
    proposal.openContacts=true;
    RebuildWaterGuides(map,proposal);
    if (natural) for (auto id : touched) proposal.pendingBankReach.insert(int(id+1));
    if (water.enforceDesignTargets && !merging) for (const auto& arc : proposal.shores) {
        // A short edge exit elsewhere in the basin belongs to the
        // original shore. Judge the new returns here; all arcs are
        // still checked at guide finalization.
        if (!changed.contains(arc.waterRegion-1)) continue;
        if (std::ranges::any_of(water.shores,[&](const auto& old) {
            return old.waterRegion==arc.waterRegion && old.closed==arc.closed &&
                old.heightStep==arc.heightStep && old.Edges()==arc.Edges();
        })) continue;
        if ((!proposal.pendingBankReach.contains(int(arc.waterRegion)) && arc.Edges().size()<10)
            || !MeasureMacroReaches(arc).empty()) return reject("shoreline shape");
    }
    // A standalone edit owns all of its incident guides. Normal
    // generation defers this same transaction until all supports exist.
    if (!water.openContacts) {
        auto draft=map;
        auto owners=std::vector<RegionGuide>{{0,0,{}}};
        owners.insert(owners.end(),result.begin(),result.end());
        try {
            const auto relief=BindBankContacts(draft,proposal,owners,rules,fixtures ? *fixtures : FixedSpace{},
                retained,water.shores);
            if (water.enforceDesignTargets && std::ranges::any_of(relief,[](const Contour& c) {
                return c.Edges().size()<10;
            })) return reject("short cliff arc");
        } catch (const std::runtime_error& error) {
            if (reason) *reason=error.what();
            return {};
        }
        result.assign(std::make_move_iterator(owners.begin()+1),std::make_move_iterator(owners.end()));
    }
    water=std::move(proposal);
    return result;
}

bool MovableContact(const BoundaryJunction& joint,const CliffRules& rules)
{
    return std::ranges::any_of(rules.Transitions(),[&](const auto& shape){return &shape==joint.shape;});
}

void WaterPlan::DeclareContacts(MapDomain& map,const CliffRules&) const
{
    auto next=map.fixtures;
    next.Erase(FixtureId::Junction);
    for (std::size_t i=0; i<junctions.size(); ++i) {
        const auto& joint=junctions[i];
        auto space=joint.Space();
        next.Set({FixtureId::Junction,i},std::move(space));
    }
    map.fixtures=std::move(next);
}

// A translating socket must not take the mouth of an incident road.
// The extra room is not a landing. No map surface is assigned to it.
void DeclareRoadApproaches(FixedSpace& space,const MapDomain& domain,const WaterPlan& water,const FixturePlanes& strips)
{
    space.landings.Include(strips);
    if (strips.empty()) return;
    std::set<Point> banks;
    const auto add=[&](RimEdge e){banks.insert(e.high); banks.insert(e.Low());};
    for (const auto& coast : water.shores) for (auto e : coast.Edges()) add(e);
    for (const auto& joint : water.junctions) for (const auto& seam : joint.seams) add(seam.edge);
    for (const auto& strip : strips.Parts()) {
        std::vector<Point> room;
        for (auto center : strip.footprint) {
            bool touches=false;
            VisitClearanceVicinity(domain,center,[&](Point p){touches|=banks.contains(p);});
            if (touches) VisitClearanceVicinity(domain,center,[&](Point p) {
                if (!space.Blocks(p) && !space.landings.contains(p) && !space.HitsOverhead(p,strip.datum))
                    room.push_back(p);
            });
        }
        space.approaches.Add(strip.datum,std::move(room));
    }
}

// Pure geometry of the translated reservation. The caller owns the
// three regions and checks the exposed interval ends against their arcs.
static void ReserveContactOffsets(Spans& rows,const FixedSpace& space,
    std::span<const BoundaryJunction> joints,const BoundaryJunction* site,
    const std::set<const BoundaryJunction*>* pending)
{
    // Translate the real reservation against each already seated
    // neighbour. An unbound peer moves with its own incident curves.
    for (const auto& other : joints) {
        if (&other==site || (pending && pending->contains(&other))) continue;
        const auto blocked=FixedSpaceProjection(other.Space()).Offsets(space);
        rows.insert(rows.end(),blocked.begin(),blocked.end());
    }
    rows=UnionRegionSpans(std::move(rows));
}

static ContactProjection ContactPositions(const MapDomain& map,Point point,Point normal,int datum,
    const FixedSpace& required,const FixedSpaceProjection& claims,Point along,std::optional<int> stop,
    const FixedSpace& space,const std::set<Point>& frame,const Spans& exterior,std::span<const BoundaryJunction> joints={},
    const BoundaryJunction* site=nullptr,const std::set<const BoundaryJunction*>* pending=nullptr,
    const Spans& ordinary={},const Spans& reserved={},const Spans& preferred={})
{
    auto rows=claims.Offsets(space);
    rows.insert(rows.end(),reserved.begin(),reserved.end());
    FixedSpaceProjection::Exclude(rows,frame,exterior);
    ReserveContactOffsets(rows,space,joints,site,pending);
    // A retained wall keeps its incident approach. A free
    // vertex releases the former apron when it moves. The full
    // reservation against other fixtures was projected above.
    auto footprint=space;
    if (site) {
        if (stop) for (auto [p,z] : space.room.aprons.Cells()) footprint.clearance.insert(p);
        else footprint.clearance.clear();
    }
    // Compare the nearest physical fit with a projection leaving both
    // faces of an ordinary edge free to turn. This is a preference only:
    // the original fit remains eligible, even in a confined opening.
    auto quiet=rows;
    quiet.insert(quiet.end(),preferred.begin(),preferred.end());
    std::set<Point> opening;
    for (const auto& [port,area] : space.portSpace)
        for (auto p : area) VisitClearanceVicinity(map,p,[&](Point q){opening.insert(q);});
    FixedSpaceProjection::Exclude(quiet,opening,claims.occupied);
    for (const auto& other : joints) {
        if (&other==site || (pending && pending->contains(&other))) continue;
        FixedSpaceProjection::Exclude(quiet,opening,FixedSpaceProjection::Rows(other.Space().Claims()));
    }
    if (!ordinary.empty())
        FixedSpaceProjection::Exclude(quiet,space.Claims(),ordinary);
    quiet=UnionRegionSpans(std::move(quiet));
    FixedOffsets offsets{rows,footprint};
    FixedOffsets undisturbed{quiet,footprint};
    std::optional<int> plane;
    for (const auto* part : {&space.body,&space.clearance}) for (auto a : *part)
        if (auto seat=required.landings.Plane(a)) plane=*seat;
    const int side=plane && *plane==datum ? 1 : -1;
    // A projection keeping the existing guides intact can be closer
    // than the nearest frame on the opposite side. Compare the two
    // envelopes together without treating a movable edge as a wall.
    std::vector<Point> positions;
    const auto project=[&](Point axis,int sign) {
        const auto allows=[&](Point d) {
            if (stop && d.x*along.x+d.y*along.y>=*stop) return false;
            return space.VisibleAt(map.Bounds(),d);
        };
        const auto admit=[&](FixedOffsets& candidate) {
            const auto offset=candidate.Project(axis,sign,stop.has_value(),allows,map.Bounds());
            if (!offset) return;
            const auto q=point+*offset;
            if (std::ranges::find(positions,q)==positions.end()) positions.push_back(q);
        };
        admit(offsets);
        if (!opening.empty() || !ordinary.empty() || !preferred.empty()) admit(undisturbed);
    };
    for (int sign : {side,-side}) project(along,sign);
    if (!stop) for (int sign : {-side,side}) project(normal,sign);
    std::ranges::stable_sort(positions,{},[&](Point p) {
        auto [x,y]=p-point;
        return x*x+y*y;
    });
    if (positions.size()>ContactProjection::Capacity) positions.resize(ContactProjection::Capacity);
    return {std::move(positions),std::move(rows)};
}

static std::vector<Point> ContactPositions(const MapDomain& map,const BoundaryJunction& j,std::span<const BoundaryJunction> joints,
    const FixedSpace& required,const FixedSpaceProjection& claims,
    Point along,std::optional<int> stop,const FixedSpace& space,const std::set<const BoundaryJunction*>& pending,
    const Spans& exterior,const Spans& plots,const Spans& ordinary={},Spans reserved={},const Spans& preferred={})
{
    const auto point=j.origin+j.shape->vertex,normal=Direction[j.shape->direction];
    // The open plot is still available to a flat road. A boundary
    // socket, including its approach, must be able to leave the fixture
    // without paving over that plot. Apply this before ranking offsets.
    FixedSpaceProjection::Exclude(reserved,space.Claims(),plots);
    auto frame=space.body;
    for (const auto& socket : j.shape->sockets) {
        const auto first=ApproachEdge(At(socket.port,j.origin),1);
        frame.insert(first.high);
        frame.insert(first.Low());
    }
    return ContactPositions(map,point,normal,j.datum,required,claims,along,stop,space,frame,exterior,joints,&j,&pending,ordinary,reserved,preferred).positions;
}


static std::map<RimEdge,int> SharedBankOwners(const WaterPlan& water)
{
    std::map<RimEdge,int> owners;
    for (std::size_t id=0; id<water.regions.size(); ++id)
        for (const auto& bank : water.regions[id].rims) for (auto e : bank.Edges())
            if (water.sharedEdges.contains(e)) owners.emplace(e,int(id+1));
    return owners;
}

// Both a new footprint and a displaced rim join only peers on
// their own level and parent. Cache interiors for this edit only.
struct PlateauContacts {
    const MapDomain& map;
    const std::vector<RegionGuide>& regions;
    const std::vector<std::size_t>& absorbed;
    std::map<std::size_t,Spans> interiors{};

    const Spans& Inside(std::size_t id) {
        auto [pos,added]=interiors.try_emplace(id);
        if (added) pos->second=RegionInterior(regions[id].rims,map.Extent());
        return pos->second;
    }
    std::vector<std::size_t> Joins(std::size_t parent,int step,const Spans& footprint,std::size_t base=0) {
        std::vector<std::size_t> joins;
        if (base) joins.push_back(base);
        for (std::size_t id=1; id<regions.size(); ++id) {
            const auto& peer=regions[id];
            if (id==base || absorbed[id] || peer.heightDifference!=step
                || RegionRoot(absorbed,peer.parent)!=parent) continue;
            if (RegionSpansMeet(footprint,Inside(id))) joins.push_back(id);
        }
        return joins;
    }
};

static RimSet WithLandings(RimSet outline,const FixedSpace& space)
{
    for (const auto& row : space.landings.Parts()) AppendRims(outline,OutlineCellRegion(row.footprint,true));
    return CombineRegionRims(outline,{},RimOperation::Join);
}

void GuideAvoidance::Passage(RimSet envelope,int datum,int channel)
{
    if (envelope.empty()) return;
    AppendRims(routes_[{datum,datum}],envelope);
    AppendRims(channels_[channel],std::move(envelope));
}

void GuideAvoidance::FlatFixture(RimSet envelope,int datum)
{
    // Both faces of an ordinary edge must be outside the physical
    // frame. Only exposed faces move. A shared landing stays shared.
    const auto& fixed=domain_.fixtures.All();
    std::vector<Point> exposed;
    for (const auto& rim : envelope) for (auto edge : rim.Edges())
        if (fixed.SurfaceBody(edge.high) && domain_.Contains(edge.Low()) && !fixed.InUse(edge.Low()))
            exposed.push_back(edge.Low());
    if (!exposed.empty()) envelope=CombineRegionRims(envelope,OutlineCellRegion(exposed,true),RimOperation::Join);
    Passage(std::move(envelope),datum);
}

void GuideAvoidance::Overhang(RimSet envelope,int ceiling)
{
    // The opening projects onto the tier below the deck, with
    // the same separation between successive contours as a passage.
    // It has no bearing on which shore can pass underneath.
    const int floor=ceiling-ProfileFor(BoundaryFamily::Cliff).heightStep;
    AppendRims(routes_[{floor,floor}],std::move(envelope));
}

void GuideAvoidance::Wall(const FixedSeam& seam,const RimSet& envelope)
{
    auto sides=SplitEnvelope(domain_,envelope,seam.edge);
    Passage(std::move(sides.right),seam.rightLevel,seam.rightWater);
    Passage(std::move(sides.left),seam.leftLevel,seam.leftWater);
}

void GuideAvoidance::Project(const FixedSpace& fixture)
{
    // Dry socket feet constrain the bank, not the terrace height.
    // Respect them before a new shared rim acquires fixed terminals.
    if (const auto dry=WaterPlan::ExposedApron(domain_,fixture); !dry.empty())
        AppendRims(channels_[0],OutlineRegionSpans(FixedSpaceProjection::Rows(dry),true));
    for (const auto& part : fixture.landings.Parts()) {
        auto flat=part.footprint;
        // A landing shared by two fixed structures cannot be moved by
        // either one. An ordinary edge through any incident face would
        // consume the landing itself (the same test as ArcDependencies).
        for (auto p : part.footprint) if (!landings_.emplace(p,part.datum).second) {
            for (auto step : Direction) {
                const auto q=p+step;
                if (domain_.Contains(q) && !domain_.fixtures.All().InUse(q) && !fixture.InUse(q)) flat.push_back(q);
            }
        }
        Passage(OutlineCellRegion(flat,true),part.datum);
    }
    for (const auto& part : fixture.overhead.Parts())
        Overhang(OutlineCellRegion(part.footprint,true),part.datum);
    // The incident contour can use either side of its own opening.
    // Other tiers have to leave the complete declared socket free.
    for (const auto& [port,room] : fixture.portSpace) {
        const RimEdge seam{port.cell,CliffOutward(port)};
        const auto high=fixture.faces.Plane(seam.high),low=fixture.faces.Plane(seam.Low());
        if (!high || !low || *high==*low) continue;
        const std::vector<Point> cells(room.begin(),room.end());
        AppendRims(routes_[std::minmax(*low,*high)],OutlineCellRegion(cells,true));
    }
}

RimSides GuideAvoidance::Tier(int top) const
{
    RimSides tier;
    for (const auto& [range,arcs] : routes_) {
        const auto [low,high]=range;
        const bool above=low>=top;
        if (!above && high>=top) continue;
        // Each intervening contour needs its own edge. On the
        // incident tier the physical outline alone is sufficient.
        const int depth=(above ? low-top : top-4-high)/4;
        AppendRims(above ? tier.right : tier.left,depth
            ? ExpandRegionRims(domain_,CombineRegionRims(arcs,{},RimOperation::Join),depth,false)
            : arcs);
    }
    tier.left=CombineRegionRims(tier.left,{},RimOperation::Join);
    tier.right=CombineRegionRims(tier.right,{},RimOperation::Join);
    const auto overlap=CombineRegionRims(tier.left,tier.right,RimOperation::Intersect);
    if (!overlap.empty()) {
        const auto p=overlap.front().Edges().front().high;
        throw std::runtime_error("opposing intervals overlap at ("+std::to_string(p.x)+","+std::to_string(p.y)+")");
    }
    return tier;
}

static std::vector<int> TerraceLevels(const TerrainPlan& terrain)
{
    std::vector<int> levels(terrain.regions.size(),terrain.levels.BaseLevel());
    for (std::size_t i=1; i<levels.size(); ++i) {
        const auto& r=terrain.regions[i];
        levels[i]=levels[r.parent]+r.heightDifference;
    }
    return levels;
}

// On a repeated level the upper contact may belong to a hill in the
// hollow. Edit that hill first. Cutting its landing out of the hollow
// as well would create a second wall at the very same threshold.
static RimSet FitDepression(const MapDomain& map,std::vector<RegionGuide>& regions,
    std::vector<std::size_t>& absorbed,std::size_t basin,const RimSides& sides)
{
    const auto& hollow=regions[basin];
    std::vector<std::size_t> hills;
    for (std::size_t i=1; i<regions.size(); ++i) {
        auto& r=regions[i];
        if (absorbed[i] || RegionRoot(absorbed,r.parent)!=basin || r.heightDifference<=0) continue;
        hills.push_back(i);
        r.rims=CombineRegionRims(r.rims,sides.left,RimOperation::Subtract);
    }
    if (hills.empty()) return CombineRegionRims(hollow.rims,sides.right,RimOperation::Subtract,false);

    PlateauContacts contacts{map,regions,absorbed};
    for (const auto& part : RegionComponents(MapInterior(map,sides.right))) {
        const auto joins=contacts.Joins(basin,-hollow.heightDifference,part);
        if (joins.empty() || (joins.size()==1 && Difference(part,contacts.Inside(joins.front())).empty())) continue;
        if (!MergePlateaus(map,regions,absorbed,joins,part,0,std::numeric_limits<int>::max(),false))
            throw std::runtime_error("failed internal plateau union");
        contacts.interiors.erase(joins.front());
    }

    RimSet raised=sides.right,internal;
    for (auto id : hills) if (!absorbed[id]) {
        const auto& land=contacts.Inside(id);
        const bool reachesLip=std::ranges::any_of(hollow.rims,[&](const Contour& rim) {
            return std::ranges::any_of(rim.Edges(),[&](RimEdge e){ return Covers(land,e.Low()); });
        });
        if (reachesLip) {
            // The same-level connection is now part of the outer wall.
            AppendRims(raised,regions[id].rims);
            AbsorbRegionSource(regions,absorbed,hollow.parent,id);
        } else AppendRims(internal,regions[id].rims);
    }
    auto cut=CombineRegionRims(raised,internal,RimOperation::Subtract);
    return CombineRegionRims(hollow.rims,cut,RimOperation::Subtract,false);
}

void GuideAvoidance::FollowTerraces(TerrainPlan& draft) const
{
    const auto& map=draft.levels;
    auto& regions=draft.regions;
    if (regions.empty()) regions.push_back({0,0,{}});
    auto levels=TerraceLevels(draft);
    int top=std::ranges::max(levels);
    if (!routes_.empty()) top=std::max(top,routes_.rbegin()->first.first);
    std::vector<std::size_t> absorbed(regions.size());
    for (int z=map.BaseLevel()+4; z<=top; z+=4) {
        auto sides=Tier(z);
        auto outside=MapInterior(map,sides.left);
        // A depression keeps its parent until it joins an exterior cut.
        for (std::size_t i=1; i<regions.size(); ++i) {
            auto& r=regions[i];
            if (absorbed[i] || r.heightDifference>=0 || levels[r.parent]!=z) continue;
            auto rest=FitDepression(map,regions,absorbed,i,sides);
            const auto inside=MapInterior(map,rest);
            // A passage wholly inside a depression has not crossed
            // its rim. Only the part that cuts through can fuse it.
            const auto exposed=Difference(outside,inside);
            if (rest.empty() || RegionSpansMeet(inside,exposed)) {
                // Only its parent loses the hollow's entire area. Adding
                // it to the global low demand would erase the inner
                // hills again when processing positive lifts below.
                auto& outer=regions[r.parent].rims;
                outer=CombineRegionRims(outer,rest,RimOperation::Subtract);
                // Hills left inside the opening still stand on the
                // lower floor, even after the hollow loses its own ID.
                for (auto& child : regions)
                    if (RegionRoot(absorbed,child.parent)==i) child.parent=regions[r.parent].parent;
                AbsorbRegionSource(regions,absorbed,r.parent,i);
            } else {
                sides.left=CombineRegionRims(sides.left,rest,RimOperation::Subtract);
                outside=exposed;
                r.rims=std::move(rest);
            }
        }
        RimSet kept;
        for (std::size_t i=1; i<regions.size(); ++i) {
            auto& r=regions[i];
            if (absorbed[i] || r.heightDifference<=0 || levels[i]!=z) continue;
            r.rims=CombineRegionRims(r.rims,sides.left,RimOperation::Subtract);
            AppendRims(kept,r.rims);
        }
        PlateauContacts contacts{map,regions,absorbed};
        const auto added=CombineRegionRims(sides.right,kept,RimOperation::Subtract);
        for (const auto& side : RegionComponents(MapInterior(map,added))) {
            std::size_t parent=0;
            if (z!=map.BaseLevel()+4) {
                const Point anchor{side.front().first,side.front().y};
                for (std::size_t i=1; i<regions.size(); ++i)
                    if (!absorbed[i] && levels[i]==z-4 && Covers(contacts.Inside(i),anchor)) { parent=i; break; }
                if (!parent || !Difference(side,contacts.Inside(parent)).empty())
                    throw std::runtime_error("detached tier above "+std::to_string(z-4));
            }
            auto joins=contacts.Joins(parent,4,side);
            if (joins.empty()) {
                regions.push_back({parent,4,OutlineRegionSpans(side,true)});
                levels.push_back(z);
                absorbed.push_back(0);
            } else {
                if (!MergePlateaus(map,regions,absorbed,joins,side,0,std::numeric_limits<int>::max(),false))
                    throw std::runtime_error("failed curve union at ("+std::to_string(side.front().first)+","+
                        std::to_string(side.front().y)+")");
                contacts.interiors.erase(joins.front());
            }
        }
    }
    const auto index=CompactRegions(regions,absorbed);
    for (auto& island : draft.water.islands) island.relief=index.at(island.relief);
}

RimSet IsolatedBankReturns(const MapDomain& map,const WaterBody& body,const RimSet& original,
    const RimSet& free,const Spans& contacts,const std::vector<bool>& pins)
{
    if (contacts.empty()) return {};
    const auto source=MapInterior(map,original),remaining=MapInterior(map,body.rims);
    const auto removed=Difference(source,remaining);
    if (removed.empty()) return {};

    // Reconstruct the whole reachable domain from the required channel
    // intervals. A disconnected tip in this domain can still be rejoined.
    const auto space=MapInterior(map,free);
    Spans reached;
    for (const auto& pool : RegionComponents(space)) if (!Intersection(pool,contacts).empty())
        reached.insert(reached.end(),pool.begin(),pool.end());
    const auto reachable=UnionRegionSpans(std::move(reached));
    const auto kept=Intersection(remaining,reachable);
    if (kept.empty()) return {};

    // A new bank tip may be part of a basin. Preserve an actual remnant
    // of the same source component and every basin that the cut touched.
    auto origins=RegionComponents(source);
    for (const auto& basins : {&body.lakeBasins,&body.seaBasins})
        for (auto& part : RegionComponents(MapInterior(map,*basins))) origins.push_back(std::move(part));
    const auto channel=ChannelReturns(map,body,removed,pins);
    RimSet detached;
    for (const auto& part : RegionComponents(remaining)) {
        if (!Intersection(contacts,part).empty() || !Intersection(reachable,part).empty() ||
            !Difference(part,space).empty()) continue;
        auto fragment=OutlineRegionSpans(part,true);
        if (!Difference(part,channel).empty()) {
            if (fragment.size()!=1 || !IsDiscardableClosedLoop(fragment.front()) ||
                !Difference(part,source).empty() || !RegionSpansMeet(part,removed) || body.CarriesReach(part)) continue;
            if (std::ranges::any_of(origins,[&](const Spans& prior) {
                return !Intersection(part,prior).empty() && Intersection(kept,prior).empty();
            })) continue;
            auto tip=fragment.front();
            if (!DiscardSmallLoop(map,tip,pins,nullptr)) continue;
        }
        AppendRims(detached,std::move(fragment));
    }
    return detached;
}

void GuideAvoidance::FollowShores(TerrainPlan& draft,const std::vector<RimSet>& prior) const
{
    auto& [map,regions,relief,water,wet,relays,source]=draft;
    const auto tiers=[&]() {
        const auto levels=TerraceLevels(draft);
        std::map<int,RimSet> rims;
        for (std::size_t i=1; i<regions.size(); ++i)
            AppendRims(rims[std::max(levels[i],levels[regions[i].parent])],regions[i].rims);
        return rims;
    };
    auto terraces=tiers();
    std::vector<RimSet> original;
    std::vector<RimSet> reserved;
    if (const auto occupied=channels_.find(0); occupied!=channels_.end()) {
        const auto envelope=CombineRegionRims(occupied->second,{},RimOperation::Join);
        std::set<Point> footprint;
        for (auto row : MapInterior(map,envelope))
            for (int x=row.first; x<row.past; ++x) footprint.insert({x,row.y});
        ProjectWaterJoins(map,water,wet,footprint,water.FixtureLocks(map));
    }
    int id=0;
    for (auto& body : water.regions) {
        ++id;
        original.push_back(body.rims);
        // A bank ends at a higher rim. Their common, equally directed
        // interval is a water cliff and has only one visible owner.
        auto banks=body.rims;
        if (const auto it=channels_.find(id); it!=channels_.end())
            banks=CombineRegionRims(banks,it->second,RimOperation::Join,false);
        RimSet outside;
        for (const auto& [owner,arcs] : channels_) if (owner!=id) AppendRims(outside,arcs);
        reserved.push_back(CombineRegionRims(outside,{},RimOperation::Join));
        AppendRims(outside,terraces[body.level+4]);
        if (body.level>map.BaseLevel())
            banks=CombineRegionRims(banks,terraces.at(body.level),RimOperation::Intersect,false);
        body.rims=CombineRegionRims(banks,outside,RimOperation::Subtract,false);
    }
    const auto border=MapRims(map);
    GuideAvoidance newArcs(map);
    for (std::size_t i=0; i<water.regions.size(); ++i) {
        auto& body=water.regions[i];
        if (WaterBodyConnected(map,body)) continue;
        // Only occupied intervals can divide the remaining space. A
        // movable contour can follow the eventual common reach.
        RimSet obstacles;
        for (const auto& [owner,arcs] : channels_) if (owner!=int(i+1)) AppendRims(obstacles,arcs);
        for (std::size_t j=0; j<water.regions.size(); ++j) if (j!=i)
            AppendRims(obstacles,CombineRegionRims(water.regions[j].rims,{},RimOperation::Join));
        const auto free=CombineRegionRims(border,obstacles,RimOperation::Subtract);
        const auto channel=channels_.find(int(i+1));
        const auto contacts=channel==channels_.end() ? Spans{} :
            MapInterior(map,CombineRegionRims(channel->second,{},RimOperation::Join));
        auto pins=water.FixtureLocks(map);
        ProtectWaterEndpoints(map,water,pins);
        const auto detached=IsolatedBankReturns(map,body,original[i],free,contacts,pins);
        auto candidate=CombineRegionRims(body.rims,detached,RimOperation::Subtract,false);
        if (!ReconnectRims(map,candidate,free,false)) continue;
        auto addition=CombineRegionRims(candidate,body.rims,RimOperation::Subtract);
        if (!addition.empty()) newArcs.Passage(std::move(addition),body.level,int(i+1));
        body.rims=std::move(candidate);
    }
    if (!newArcs.routes_.empty()) {
        newArcs.FollowTerraces(draft);
        terraces=tiers();
    }
    // A return may only become a closed pocket after the last incident
    // curve has moved. Resolve on the paired final rims, before cutting
    // them at the contacts. Retain the original comparison and claims.
    for (std::size_t i=0; i<water.regions.size(); ++i) {
        auto& body=water.regions[i];
        const auto previous=CombineRegionRims(original[i],prior[i],RimOperation::Join);
        const auto high=CombineRegionRims(terraces[body.level+4],{},RimOperation::Join);
        CloseBankReturns(map,high,body.rims,{},previous,reserved[i]);
    }
}

void GuideAvoidance::Apply(TerrainPlan& draft) const
{
    const auto levels=TerraceLevels(draft);
    std::vector<RimSet> prior(draft.water.regions.size());
    for (std::size_t k=0; k<prior.size(); ++k)
        for (std::size_t i=1; i<levels.size(); ++i)
            if (std::max(levels[i],levels[draft.regions[i].parent])==draft.water.regions[k].level+4)
                AppendRims(prior[k],draft.regions[i].rims);
    FollowTerraces(draft);
    FollowShores(draft,prior);
    auto& [map,regions,relief,water,wet,relays,source]=draft;
    RejoinRegionEdits(map,regions,water,{}, {},{});
    RebuildWaterGuides(map,water);
    relief=DescribeRegionLevels(regions,map);
    wet=DescribeWaterOwners(map,water);
}

// Attach a physical declaration to its incident ends on this revision.
// A changed tangent is not a missing socket.
static void BindContact(std::span<const Contour> original,const CurveArrangement& faces,
    FixtureLayout::Curves& lines,FootprintAvoidance& edit,const BoundaryJunction& joint,
    std::size_t id,const JointSource* source)
{
    std::size_t number=0;
    for (const auto& socket : joint.shape->sockets) {
        const auto port=At(socket.port,joint.origin);
        const auto tip=ApproachEdge(port,1);
        const bool first=PortAtEdge(tip,true)==Across(port);
        // Existing seams already expose a vertex but the ordinary
        // arm need not yet face the socket. Align it in this exchange.
        const auto point=!source ? (first ? tip.Start() : tip.End()) :
            source->vertices.at(number);
        const auto match=faces.Incident(point,socket.family,joint.datum+socket.level,first);
        if (!match) {
            std::string nearby;
            for (auto v : faces.Ends(point)) nearby+=" ["+std::to_string(v.curve)+","+
                std::to_string(int(ProfileFor(original[v.curve]).family))+","+std::to_string(original[v.curve].low)+","+
                std::to_string(v.first)+"]";
            throw std::runtime_error("no incident boundary at ("+
            std::to_string(point.x)+","+std::to_string(point.y)+") family "+std::to_string(int(socket.family))+
            " entering "+std::to_string(first)+" level "+std::to_string(joint.datum+socket.level)+
            (source ? " movable" : " fixed")+nearby);
        }
        const auto i=match->curve;
        lines.at({CurveId::Boundary,i}).links.push_back(
            {{FixtureId::Junction,id},number++,TerminalConnection(i,original[i],port,first)});
        if (!source) continue;
        const auto& origin=*source;
        const int basin=int(original[i].waterRegion);
        if (origin.basin && basin && origin.basin!=basin)
            throw std::runtime_error("terminal faces another boundary owner");
        auto& exchange=edit.seams[i];
        const auto collect=[&](std::span<const FixedSeam> seams,std::vector<RimEdge>& edges) {
            for (const auto& seam : seams) {
                const auto e=seam.edge;
                if (basin && seam.rightWater==basin) edges.push_back({e.Low(),e.outward^2});
                if (seam.leftWater==basin && (seam.rightWater ||
                    seam.rightLevel-seam.leftLevel==original[i].heightStep)) edges.push_back(e);
                if (!basin && seam.leftWater && seam.rightWater &&
                    seam.rightLevel-seam.leftLevel==original[i].heightStep) edges.push_back(e);
            }
        };
        collect(origin.seams,exchange.before);
        collect(joint.seams,exchange.after);
    }
}

static FootprintAvoidance ConnectContacts(MapDomain& map,std::span<const BoundaryJunction> joints,
    std::span<const Contour> original,const JointSources& sources,const CurveArrangement& faces,
    const std::set<std::size_t>& pending={})
{
    auto lines=ReindexPassages(map,original,{},false);
    FootprintAvoidance edit;
    for (std::size_t id=0; id<joints.size(); ++id) {
        if (pending.contains(id)) continue;
        const auto it=sources.find(id);
        BindContact(original,faces,lines,edit,joints[id],id,it==sources.end() ? nullptr : &it->second);
    }
    map.fixtures.Connect(std::move(lines));
    return edit;
}

static void ExtendContacts(MapDomain& draft,std::span<const Contour> guides,const CurveArrangement& faces,
    FootprintAvoidance& edit,const BoundaryJunction& joint,std::size_t index,const JointSource& source,FixedSpace space)
{
    draft.fixtures.Set({FixtureId::Junction,index},std::move(space));
    auto lines=draft.Curves();
    BindContact(guides,faces,lines,edit,joint,index,&source);
    draft.fixtures.Connect(std::move(lines));
}

namespace
{
// The divider already split the source river. Only the fixed body
// and the actual retained contacts constrain its placement. The six
// incident arms carry the change to the three closed owners.
ContactProjection ProjectDrop(const MapDomain& map,const Mouth& mouth,const JunctionShape& shape,int datum,
    const FixedSpace& required,std::span<const RimEdge> retained,std::span<const BoundaryJunction> joints,
    const CurveArrangement& faces)
{
    const auto fixed=DropFrame(mouth,shape,datum).Space();
    const auto along=mouth.Horizontal() ? Point{1,0} : Point{0,1};
    const std::array lips{mouth.Edge(0).Start(),mouth.Edge(0).End(),
        mouth.Edge(mouth.width-1).Start(),mouth.Edge(mouth.width-1).End()};
    auto survey=ContactPositions(map,mouth.origin,Direction[mouth.direction],datum,
        required,FixedSpaceProjection(required),along,{},fixed,fixed.body,faces.Outside(lips),joints);
    std::erase_if(survey.positions,[&](Point p) { return CoversAnchor(fixed,p-mouth.origin,retained); });
    if (survey.positions.empty()) throw std::runtime_error(SpaceConflict{mouth.origin,"occupied divider"}.Describe());
    return survey;
}

void SeatDrop(const MapDomain& map,Mouth& mouth,const JunctionShape& shape,int datum,
    const FixedSpace& required,std::span<const RimEdge> retained,std::span<const BoundaryJunction> joints,
    const CurveArrangement& faces,std::span<const Contour> guides,const JointSources& sources,
    std::span<const Point> positions,std::optional<Point> target)
{
    const auto site=[&]() { return DropFrame(mouth,shape,datum); };
    auto initial=map;
    for (std::size_t k=0; k<joints.size(); ++k)
        initial.fixtures.Set({FixtureId::Junction,k},joints[k].Space());
    const auto edit=ConnectContacts(initial,joints,guides,sources,faces);
    const auto point=mouth.origin;
    std::optional<TerminalFit> best;
    bool crowded=false;
    Point chosen{};
    for (auto candidate : positions) {
        mouth.origin=candidate;
        const auto joint=site();
        auto draft=initial;
        auto next=edit;
        auto space=joint.Space();
        const bool touches=(!target || *target!=candidate) && FixedSpaceProjection::CrowdsTurn(map,space.room,required);
        ExtendContacts(draft,guides,faces,next,joint,joints.size(),sources.at(joints.size()),std::move(space));
        // Compare the existing contact projections as a group. A longer
        // connection can release a bank turn beside the landing of a
        // transverse crossing. Physical reach and incidence still lead.
        const bool miss=target && candidate!=*target,priorMiss=target && chosen!=*target;
        if (auto fit=MeasureTerminals(draft,guides,retained,faces,{},candidate-point,
            best && touches==crowded && miss==priorMiss ? &*best : nullptr,target && !miss)) {
            if (best && best->Rank(crowded,priorMiss)<=fit->Rank(touches,miss)) continue;
            best=std::move(fit);
            crowded=touches;
            chosen=candidate;
        }
    }
    if (!best) throw std::runtime_error("no exposed divider ports");
    mouth.origin=chosen;
    if (const auto conflict=required.Conflict(site().Space())) throw std::runtime_error(conflict.Describe());
}
}

static void RejoinContacts(HeightField& map,WaterPlan& water,std::vector<RegionGuide>& regions,
    std::span<const Contour> original,FootprintAvoidance edit,const CurveArrangement& faces,
    std::span<const RimEdge> retained,const TerminalFit* support=nullptr,
    const std::filesystem::path& directory={})
{
    // A through passage has two live contacts even if this revision
    // has no terminal frames at all.
    if (std::ranges::none_of(map.Curves(),[](const auto& entry) {
        return entry.first.family==CurveId::Boundary && !entry.second.links.empty();
    })) return;
    std::vector<Contour> connected(original.begin(),original.end());
    if (const auto conflict=ReconnectTerminals(map,connected,retained,BorderEdit{faces,edit,support}))
        throw std::runtime_error(conflict.Describe());
    const CurveArrangement next(map,connected,water.BoundarySeams());
    for (auto id : next.JoinedLoops(faces,map.fixtures,connected,retained)) edit.retired.push_back(id);
    if (auto why=next.CheckEnclosures(faces,edit.retired)) {
        if (!directory.empty()) {
            faces.Save(directory/"contact-before.tsv");
            next.Save(directory/"contact-rejected.tsv");
        }
        throw std::runtime_error(why.Describe());
    }
    std::ranges::sort(edit.retired);
    for (auto i : edit.retired | std::views::reverse) connected.erase(connected.begin()+i);
    const auto sides=edit.retired.empty() ? next.CheckSides() :
        CurveArrangement(map,connected,water.BoundarySeams()).CheckSides();
    if (sides) throw std::runtime_error(sides.Describe());
    RejoinRegionEdits(map,regions,water,original,connected,edit);
    water.CheckConnections(map,"terminal edit cuts channel");
}

// Bind all arms using the old directed endpoints, then emit one
// exchange. A changed tangent is not a missing socket.
static void ConnectBankArms(HeightField& map,WaterPlan& water,std::vector<RegionGuide>& regions,
    std::span<const Contour> original,const JointSources& sources,const CurveArrangement& faces,
    std::span<const RimEdge> retained)
{
    if (water.junctions.empty()) return;
    auto edit=ConnectContacts(map,water.junctions,original,sources,faces);
    RejoinContacts(map,water,regions,original,std::move(edit),faces,retained);
}

static std::vector<Contour> ResolveBoundarySources(const MapDomain& map,WaterPlan& water,
    const std::vector<Contour>& original,std::span<const Contour> banks,std::optional<BoundaryRevision> previous)
{
    auto arcs=ReliefArcs(original,water);
    if (!water.junctions.empty()) {
        BindJunctions(map,water.junctions,arcs,water.shores);
        CaptureJunctionSources(water.junctions,arcs,water.shores,original,banks,previous);
    }
    return arcs;
}

static std::vector<Contour> PublishBoundaryLinks(HeightField& map,WaterPlan& water,
    const std::vector<RegionGuide>& regions,std::span<const Contour> sourceBanks,std::span<const Contour> previous)
{
    auto relief=ResolveBoundarySources(map,water,DescribeRegionLevels(regions,map),sourceBanks,
        BoundaryRevision{map.fixtures,previous});
    auto lines=ReindexPassages(map,relief,water.shores,true);
    for (std::size_t id=0; id<water.junctions.size(); ++id) {
        std::size_t port=0;
        for (const auto& c : water.junctions[id].bindings)
            lines.at({CurveId::Boundary,c.contour}).links.push_back({{FixtureId::Junction,id},port++,c});
    }
    map.fixtures.Connect(std::move(lines));
    return relief;
}

std::vector<Contour> ProjectBankContacts(HeightField& map,WaterPlan& water,std::vector<RegionGuide>& regions,
    const CliffRules& rules,const FixedSpace& required,std::span<const RimEdge> retained,
    std::span<const Contour> sourceBanks)
{
    std::set<std::size_t> conflicts;
    TransitionConflict(water,required,&conflicts);
    if (conflicts.empty()) return ReliefArcs(DescribeRegionLevels(regions,map),water);

    auto draft=map;
    auto proposal=water;
    auto owners=regions;
    auto original=ReliefArcs(DescribeRegionLevels(regions,draft),water);
    original.insert(original.end(),water.shores.begin(),water.shores.end());
    std::vector<RimEdge> anchors(retained.begin(),retained.end());
    for (const auto& c : original) for (auto e : c.Edges()) for (auto p : {e.high,e.Low()}) {
        if (!water.anchors.contains(p)) continue;
        anchors.push_back(e);
        break;
    }
    // A previous junction has a different original vertex for each
    // arm. Keep those incidences even when all three tangents change.
    const FixedSpaceProjection claims(required);
    const CurveArrangement faces(draft,original,water.BoundarySeams(),{},water.BoundaryLandmarks(draft));
    // Reuse the same terminal measurement as first placement. A frame
    // can clear an obstacle yet close the only exit of an anchored arm.
    // Keep each unaffected socket in the graph, leaving moving ends free.
    proposal.DeclareContacts(draft,rules);
    for (auto id : conflicts) draft.fixtures.Erase({FixtureId::Junction,id});
    auto changes=ConnectContacts(draft,proposal.junctions,original,{},faces,conflicts);
    TerminalFit prior;
    std::set<const BoundaryJunction*> pending;
    const auto plots=PlotDisks(water,StartPlot::DiskSquared(water.startArea));
    for (auto id : conflicts) pending.insert(&proposal.junctions.at(id));
    for (auto id : conflicts) {
        auto& joint=proposal.junctions.at(id);
        pending.erase(&joint);
        if (!MovableContact(joint,rules)) throw std::runtime_error("fixed water structure blocks contact");
        JointSource origin;
        origin.seams=joint.seams;
        Point tangent{};
        std::optional<int> stop;
        for (const auto& socket : joint.shape->sockets) {
            const auto port=At(socket.port,joint.origin);
            auto tip=ApproachEdge(port,1);
            origin.vertices.push_back(PortAtEdge(tip,true)==Across(port) ? tip.Start() : tip.End());
            if (socket.family!=BoundaryFamily::WaterCliff) continue;
            tangent=Direction[port.facing];
            for (int n=1; water.sharedEdges.contains(tip); ++n,tip.high=tip.high+tangent) {
                if (std::ranges::find(anchors,tip)==anchors.end()) continue;
                stop=n;
                break;
            }
        }
        const auto point=joint.origin+joint.shape->vertex;
        const auto space=joint.Space();
        auto positions=ContactPositions(draft,joint,proposal.junctions,required,claims,tangent,stop,space,pending,faces.Outside(origin.vertices),plots);
        std::erase_if(positions,[&](Point target) {
            const auto delta=target-point;
            return std::ranges::any_of(anchors,[&](auto e) {
                return space.body.contains(e.high-delta) || space.body.contains(e.Low()-delta);
            });
        });
        if (positions.empty()) throw std::runtime_error(SpaceConflict{point,"occupied bank fixture"}.Describe());
        std::optional<TerminalFit> best;
        BoundaryJunction chosen;
        // Positions are sorted by displacement. Independent arm traces
        // either certify a simultaneous fit or leave it to the common
        // exchange. The number of provisional intersections is not the
        // number of disjoint motions needed to resolve them.
        const auto rank=[](const TerminalFit& fit) {
            return std::tuple{fit.unreachable,bool(fit.intersections || fit.separated),fit.offset};
        };
        for (const auto target : positions) {
            const auto delta=target-point;
            auto moved=joint;
            moved.origin=moved.origin+delta;
            for (auto& seam : moved.seams) seam.edge.high=seam.edge.high+delta;
            MapDomain trial=draft;
            auto edit=changes;
            ExtendContacts(trial,original,faces,edit,moved,id,origin,moved.Space());
            auto fit=MeasureTerminals(trial,original,anchors,faces,prior,delta,nullptr);
            if (!fit || (best && rank(*best)<=rank(*fit))) continue;
            best=std::move(fit);
            chosen=std::move(moved);
            if (!best->unreachable && !best->separated && !best->intersections) break;
        }
        if (!best) throw std::runtime_error(SpaceConflict{point,"no exposed bank contacts"}.Describe());
        ExtendContacts(draft,original,faces,changes,chosen,id,origin,chosen.Space());
        joint=std::move(chosen);
        prior=std::move(*best);
    }
    RejoinContacts(draft,proposal,owners,original,std::move(changes),faces,anchors,&prior);
    RebuildWaterGuides(draft,proposal);
    if (auto p=TransitionConflict(proposal,required))
        throw std::runtime_error(SpaceConflict{*p,"relocated bank fixture still occupied"}.Describe());
    auto arcs=PublishBoundaryLinks(draft,proposal,owners,sourceBanks,original);
    map=std::move(draft);
    water=std::move(proposal);
    regions=std::move(owners);
    return arcs;
}

static bool SeparateCoincidentArms(HeightField& map,WaterPlan& water,std::vector<RegionGuide>& regions,
    const FixedSpace& required,std::span<const RimEdge> retained,std::span<const Contour> guides,
    const CurveArrangement& graph)
{
    const auto bends=graph.SeparateTouches([&](const auto& bend) {
        const auto a=graph.Edge(bend.before[0]),b=graph.Edge(bend.before[1]);
        const auto swept=a.high==b.high ? a.high : a.Low();
        // The sweep can release an occupied socket. It cannot change
        // the actual face of a fixed volume or a retained station.
        const auto& curve=guides[graph.Half(bend.before[0]).curve];
        const auto level=curve.low+(a.high==b.high ? 0 : curve.heightStep);
        if (water.anchors.contains(swept) || required.SurfaceUse(swept,level)
            || map.fixtures.All().SurfaceUse(swept,level)) return false;
        for (auto edge : {a,b})
            if (std::ranges::find(retained,edge)!=retained.end()) return false;
        return std::ranges::all_of(bend.after,[&](auto e){return e.InMap(map);});
    });
    if (bends.empty()) return false;
    std::vector<Contour> before,after;
    FootprintAvoidance change;
    for (const auto& bend : bends) {
        change.joined.emplace_back(before.size(),before.size()+1);
        for (int i : {0,1}) {
            const auto h=bend.before[i];
            const auto& source=guides[graph.Half(h).curve];
            const auto copy=[&](RimEdge e){return Contour(source.low,false,{e},source.waterRegion,source.heightStep);};
            before.push_back(copy(graph.Edge(h)));
            after.push_back(copy(bend.after[i]));
        }
    }
    RejoinRegionEdits(map,regions,water,before,after,change);
    return true;
}

struct ContactSite { Crossing turn; int owner; };
using ContactSites=std::vector<std::vector<ContactSite>>;

static ContactSites SurveyContacts(const HeightField& map,const WaterPlan& water,
    const std::vector<RegionGuide>& regions,const CurveArrangement& faces)
{
    ContactSites sites(regions.size());
    // Water and land may have fused or split since the first survey.
    // Resolve ownership directly on the two closed sets of rings.
    const auto owners=SharedBankOwners(water);
    const auto assigned=FixedSeamEdges(water.junctions);
    EdgeSet shared;
    for (std::size_t id=1; id<regions.size(); ++id) {
        for (const auto& rim : regions[id].rims) {
            const auto& edges=rim.Edges();
            std::map<Point,int> ends;
            std::set<Point> clipped;
            for (std::size_t i=0; i<edges.size(); ++i) {
                const auto a=owners.find(edges[(i+edges.size()-1)%edges.size()]),b=owners.find(edges[i]);
                if (b!=owners.end()) shared.insert(edges[i]);
                if ((a!=owners.end())!=(b!=owners.end())) {
                    ends.emplace(edges[i].Start(),(a!=owners.end() ? a : b)->second);
                    const auto prior=i ? edges[i-1] : edges.back();
                    if (!edges[i].InMap(map) || !prior.InMap(map) || assigned.contains(prior) || assigned.contains(edges[i]))
                        clipped.insert(edges[i].Start());
                }
            }
            if (ends.empty()) continue;
            std::string reason;
            // The shore is the third incident tangent, including when
            // a support has absorbed the original dry return.
            std::vector<Contour> joined;
            std::set<int> basinIds;
            for (const auto& [p,owner] : ends) basinIds.insert(owner);
            const auto& single=water.regions.at(*basinIds.begin()-1).rims;
            if (basinIds.size()>1) for (auto owner : basinIds) {
                const auto& bank=water.regions.at(owner-1).rims;
                joined.insert(joined.end(),bank.begin(),bank.end());
            }
            const auto turns=ContactVertices({rim},water.sharedEdges,joined.empty() ? single : joined,&reason);
            if (turns.size()!=ends.size()) {
                const auto p=ends.begin()->first;
                throw std::runtime_error("cannot bind bank at ("+std::to_string(p.x)+","+std::to_string(p.y)+") "+reason);
            }
            for (const auto& turn : turns) {
                // Off-map closing edges are not incident arms. A clipped
                // curve may simply end at the map perimeter.
                if (clipped.contains(turn.vertex) || faces.OnPerimeter(turn.vertex)) continue;
                const auto owner=ends.at(turn.vertex);
                sites[id].push_back({turn,owner});
            }
        }
    }
    if (shared!=water.sharedEdges) throw std::runtime_error("bank contact lost its opposite owner");
    return sites;
}

static std::vector<Contour> AttachBankContacts(HeightField& map,WaterPlan& water,std::vector<RegionGuide>& regions,
    const CliffRules& rules,const FixedSpace& required,std::span<const RimEdge> retained,
    std::span<const Contour> sourceBanks,const std::filesystem::path& directory)
{
    if (!water.openContacts) throw std::logic_error("bank contacts already closed");
    RebuildWaterGuides(map,water);
    const auto current=[&]() {
        auto guides=ReliefArcs(DescribeRegionLevels(regions,map),water);
        guides.insert(guides.end(),water.shores.begin(),water.shores.end());
        // Rebuild this mask with each revision. Sliding may transfer an
        // ordinary stretch of border, but never a surviving outlet.
        auto pins=water.FixtureLocks(map);
        ProtectWaterEndpoints(map,water,pins);
        CurveArrangement graph(map,guides,water.BoundarySeams(),pins,water.BoundaryLandmarks(map));
        return std::pair{std::move(guides),std::move(graph)};
    };
    auto [original,faces]=current();
    if (SeparateCoincidentArms(map,water,regions,required,retained,original,faces))
        std::tie(original,faces)=current();

    auto sites=SurveyContacts(map,water,regions,faces);
    const FixedSpaceProjection claims(required);
    std::map<Point,FixedSpace> spaces,projected;
    std::map<Point,Spans> shifts;
    for (const auto& group : sites) for (const auto& [turn,owner] : group) {
        auto joint=ConnectVertex(turn,turn.Shape(rules),owner,water.regions[owner-1].level);
        const auto p=turn.vertex;
        const auto& space=spaces.emplace(p,joint.Space()).first->second;
        if (required.Fits(space)) continue;
        const auto& rows=shifts.emplace(p,claims.Offsets(space)).first->second;
        const auto shift=FixedOffsets{rows,space}.Nearest([&](Point d) {
            return space.VisibleAt(map.Bounds(),d);
        });
        if (!shift) continue;
        joint.origin=joint.origin+*shift;
        projected.emplace(p,joint.Space());
    }
    const std::set<RimEdge> pins(retained.begin(),retained.end());
    const auto& fixed=map.fixtures.All();
    const auto edit=faces.JoinContacts(map,[&](Point p,Point q,std::size_t id) {
        if (!spaces.contains(p) || !spaces.contains(q)) {
            const auto site=spaces.contains(p) ? p : q;
            if (!shifts.contains(site) || !faces.OnPerimeter(site==p ? q : p)) return false;
            const auto& rows=shifts.at(site);
            return Covers(rows,(site==p ? q : p)-site) && std::ranges::all_of(original[id].Edges(),[&](RimEdge e) {
                return Covers(rows,e.Start()-site);
            });
        }
        const auto& a=spaces.at(p);
        const auto& b=spaces.at(q);
        // A pair can coalesce when its two declarations collide.
        // Independent obstacles at the ends of an otherwise free arc
        // displace the two contacts separately, preserving the arc.
        if (!a.Fits(b)) return true;
        if (projected.contains(p) && projected.contains(q) && !projected.at(p).Fits(projected.at(q))) return true;
        if (!shifts.contains(p) || !shifts.contains(q)) return false;
        // Two contacts inside the same continuous forbidden interval
        // have no independent station left on the common reach.
        const auto taken=[&](Point v) {
            return Covers(shifts.at(p),v-p) && Covers(shifts.at(q),v-q);
        };
        return taken(q) && std::ranges::all_of(original[id].Edges(),[&](auto e){return taken(e.Start());});
    },[&](RimEdge e){return pins.contains(e);},[&](Point p,int level) {
        return required.SurfaceUse(p,level) || fixed.SurfaceUse(p,level) || water.anchors.contains(p);
    },[&](Point vertex,Point p) {
        auto it=spaces.find(vertex);
        return it!=spaces.end() && (it->second.Blocks(p) || it->second.approaches.contains(p))
            && !required.Fits(it->second);
    });
    if (!edit.seams.empty()) {
        RejoinRegionEdits(map,regions,water,original,original,edit);
        std::tie(original,faces)=current();
        sites=SurveyContacts(map,water,regions,faces);
    }

    JointSources sources;
    BindDrops(map,water,rules,[&](int){return required;},sources,faces,original,retained);
    water.DeclareContacts(map,rules);
    auto changes=ConnectContacts(map,water.junctions,original,sources,faces);
    TerminalFit prior;
    std::set<Point> moving;
    for (const auto& group : sites) for (const auto& site : group) moving.insert(site.turn.vertex);
    const auto exterior=[&](Point p) {
        std::vector<Point> cluster{p};
        for (std::size_t k=0; k<cluster.size(); ++k) for (auto arm : faces.Ends(cluster[k])) {
            const auto& edges=original[arm.curve].Edges();
            const auto other=arm.first ? edges.back().End() : edges.front().Start();
            if (!moving.contains(other) || std::ranges::find(cluster,other)!=cluster.end()) continue;
            const auto& line=map.fixtures.Lines().at({CurveId::Boundary,arm.curve});
            if (std::ranges::any_of(line.links,[](const auto& link){return link.arc.Through();}) ||
                std::ranges::any_of(edges,[&](auto edge){return pins.contains(edge);})) continue;
            cluster.push_back(other);
        }
        return faces.Outside(cluster,[&](auto id,auto station) {
            const auto& line=map.fixtures.Lines().at({CurveId::Boundary,id});
            if (pins.contains(original[id].Edges()[station])) return false;
            return std::ranges::none_of(line.links,[&](const auto& item) {
                return item.arc.Through() && int(station)>=item.arc.cut.first && int(station)<=item.arc.cut.last;
            });
        });
    };
    // At the perimeter a short return has only one movable end. Two
    // contacts on the same short bank must also leave a common grade.
    // Survey it once, before either contact claims socket room.
    std::set<std::size_t> exposed;
    if (Connectivity::Main(water.settlement.connectivity))
        for (const auto& group : sites) for (const auto& site : group)
            for (auto arm : faces.Ends(site.turn.vertex)) {
                const auto& rim=original[arm.curve];
                const auto& edges=rim.Edges();
                // At most one span for each end and one for the opening.
                if (rim.waterRegion || edges.size()>3*ContactSpacing) continue;
                const auto far=arm.first ? edges.back().End() : edges.front().Start();
                if (faces.OnPerimeter(far) || moving.contains(far)) exposed.insert(arm.curve);
            }
    std::map<std::size_t,std::vector<GradeOpening>> grades;
    if (!exposed.empty())
        grades=SurveyGradeFrontage(map,original,rules,DescribeWaterOwners(map,water),water.GuideLocks(map),required,exposed);
    // The intersection forbids only those translations which take the
    // last remaining grade. No ramp, cut or walking path is committed.
    const auto blocksAll=[&](Point vertex,const FixedSpace& space,Spans& preferred) {
        Spans reserved;
        for (auto arm : faces.Ends(vertex)) {
            const auto list=grades.find(arm.curve);
            if (list==grades.end()) continue;
            Spans common;
            bool first=true;
            for (const auto& r : list->second) {
                auto blocked=FixedSpaceProjection(r.room).Offsets(space,true);
                // Keep an alternative projection clear of the least displaced
                // grade. A far-side landing may be swept away by the return.
                if (first) preferred.insert(preferred.end(),blocked.begin(),blocked.end());
                common=first ? std::move(blocked) : Intersection(common,blocked);
                first=false;
                if (common.empty()) break;
            }
            reserved.insert(reserved.end(),common.begin(),common.end());
        }
        return reserved;
    };
    // Bank axes are movable. Preserve a surveyed return when it can
    // coexist with the contacts. A reachable attachment still wins if
    // the shore must move, and the later survey checks the actual deck.
    std::vector<BankSocketRoom> banks;
    for (const auto& axis : water.approaches)
        if (!axis.elevated) banks.push_back(BankSocketRoom::Project(axis));
    const auto takesBank=[&](Point before,Point after) {
        return std::ranges::any_of(banks,[&](const auto& bank) {
            return bank.CrowdsReturn(before,after);
        });
    };
    // An island's contacts occupy a contiguous range in the record,
    // independent of when they acquire their frame.
    const auto base=water.junctions.size();
    std::vector<const ContactSite*> order;
    for (std::size_t id=1; id<sites.size(); ++id) if (!sites[id].empty()) {
        for (auto& island : water.islands) if (island.relief==id) {
            island.firstJunction=base+order.size();
            island.junctions=sites[id].size();
        }
        for (const auto& site : sites[id]) order.push_back(&site);
    }
    water.junctions.resize(base+order.size());
    std::set<const BoundaryJunction*> pending;
    // Keep the in-place orientations separate from translated positions.
    // A vertex with none left already needs an exchange. The distance to
    // a pinned socket breaks ties between equally constrained contacts.
    const auto heading=[](Crossing turn,int rotation) {
        const bool enters=(turn.direction<2)==turn.leading;
        turn.direction=(turn.direction+rotation)%4;
        turn.leading=(turn.direction<2)==enters;
        return turn;
    };
    const auto plots=PlotDisks(water,StartPlot::DiskSquared(water.startArea));
    std::vector<std::vector<FixedSpace>> options(order.size());
    for (std::size_t i=base; i<water.junctions.size(); ++i) {
        pending.insert(&water.junctions[i]);
        const auto& [turn,owner]=*order[i-base];
        for (int rotation=0; rotation<4; ++rotation) {
            const auto face=heading(turn,rotation);
            auto space=ConnectVertex(face,face.Shape(rules),owner,water.regions[owner-1].level).Space();
            if (!space.VisibleAt(map.Bounds()) || !required.Fits(space) ||
                !map.fixtures.All().Fits(space)) continue;
            if (std::ranges::any_of(faces.Ends(turn.vertex),[&](auto arm) {
                const auto seats=grades.find(arm.curve);
                return seats!=grades.end() && !seats->second.empty() &&
                    std::ranges::all_of(seats->second,[&](const auto& r) {
                        return !r.Allows(space);
                    });
            })) continue;
            options[i-base].push_back(std::move(space));
        }
    }
    std::vector<int> pressure(order.size());
    for (std::size_t i=0;i<order.size();++i) {
        const auto p=order[i]->turn.vertex;
        for (auto q : required.body) {
            const auto d=q-p;
            pressure[i]+=std::max(0,2*CliffPortApproach-std::max(std::abs(d.x),std::abs(d.y)));
        }
    }
    while (!pending.empty()) {
        const auto nextSite=std::ranges::min_element(pending,{},[&](auto site) {
            const auto p=order[site-water.junctions.data()-base]->turn.vertex;
            const auto i=site-water.junctions.data()-base;
            return std::tuple{options[i].size(),options[i].empty() ? -pressure[i] : 0,
                faces.ContactDistance(p,map.fixtures,pins)};
        });
        const auto index=std::size_t(*nextSite-water.junctions.data());
        const auto& [turn,owner]=*order[index-base];
        const auto datum=water.regions[owner-1].level;
        const auto outside=exterior(turn.vertex);
        // The contact can give up longitudinal room while retaining
        // both landings. Compare their cell centres against its new
        // station on the original chord. A transverse move consumes
        // none of the surveyed bank.
        const auto keepsLandings=[&](const RampPlacement& r,Point position) {
            const auto& rim=original[r.contour].Edges();
            const auto a=rim.front().Start(),b=rim.back().End();
            if (a!=turn.vertex && b!=turn.vertex) return true;
            const auto toward=(a==turn.vertex ? b : a)-turn.vertex;
            const auto step=[&](Point p) { return p.x*toward.x+p.y*toward.y; };
            if (step(position-turn.vertex)<=0) return true;
            const auto ahead=[&](Point p) {
                return 2*step(r.origin+p-position)+toward.x+toward.y>0;
            };
            return ahead(r.shape->upperLanding) && ahead(r.shape->lowerLanding);
        };
        const auto keepsGrade=[&](const GradeOpening& grade,Point position) {
            return keepsLandings(grade.lead,position) && (!grade.peer || keepsLandings(*grade.peer,position));
        };
        Spans bankOffsets;
        for (const auto& bank : banks) bank.ExcludeOffsets(turn.vertex,bankOffsets);
        // A spring, junction or other retained face can be the only
        // witness on the inside of a return, even when the opposite
        // socket is still pending. Include it in the quiet projection
        // from the first placement. The physical projection stays free.
        auto adjacent=faces.Landmarks();
        for (const auto& [ends,edges] : prior.routes) for (auto e : edges) {
            adjacent.insert(e.high);
            adjacent.insert(e.Low());
        }
        // Follow the nonincident stretches of the guide as well as
        // prior attachments. A returning arm can belong to the same
        // contour. Only its local approach moves with the socket.
        std::set<Point> returns;
        for (const auto& line:original) {
            const auto& edges=line.Edges();
            if (edges.empty()) continue;
            const bool start=edges.front().Start()==turn.vertex,end=edges.back().End()==turn.vertex;
            for (std::size_t k=0;k<edges.size();++k) {
                if ((start && k<2*CliffPortApproach) || (end && edges.size()-k<=2*CliffPortApproach)) continue;
                const auto d=edges[k].Start()-turn.vertex;
                if (std::max(std::abs(d.x),std::abs(d.y))<=4*CliffPortApproach)
                    returns.insert(edges[k].Start());
            }
        }
        const auto ordinary=FixedSpaceProjection::Rows(adjacent);
        const JointSource at{std::vector<Point>(turn.Shape(rules).sockets.size(),turn.vertex),{},owner};
        // Price both arcs of a return against the same prospective
        // opposite sockets. Use the original pose only when all four
        // in-place headings still fit. No frame, edge or route is
        // reserved on behalf of that vertex.
        std::optional<std::size_t> opposite;
        if (const auto end=faces.UnboundReturn(turn.vertex,map.fixtures,pins)) for (auto other:pending) {
            const auto j=std::size_t(other-water.junctions.data());
            if (order[j-base]->turn.vertex==*end && options[j-base].size()==4) {
                opposite=j;
                break;
            }
        }
        bool missesReturn=false;
        std::optional<TerminalFit> accepted;
        bool crowded=false;
        BoundaryJunction best{};
        // The vertex can turn. Preserve the cyclic order of its
        // incident faces while projecting each compatible frame.
        const auto& initial=turn.Shape(rules);
        for (int rotation=0; rotation<4; ++rotation) {
            auto shifted=heading(turn,rotation);
            const auto& frame=shifted.Shape(rules);
            const auto joint=ConnectVertex(shifted,frame,owner,datum);
            // Compare headings at the same vertex. Translation moves
            // the contact once; a rotation also moves each socket away
            // from the original direction of its incident arm.
            int turnLength=0;
            for (const auto& socket : initial.sockets) {
                const auto other=std::ranges::find(frame.sockets,socket.family,&JunctionSocket::family);
                if (other==frame.sockets.end()) throw std::logic_error("rotated junction lost a socket");
                const auto a=Across(socket.port).cell-initial.vertex;
                const auto b=Across(other->port).cell-frame.vertex;
                const auto d=b-a;
                // An incident curve uses cardinal edges. Moving a
                // socket diagonally consumes one step on each axis.
                turnLength+=std::abs(d.x)+std::abs(d.y);
            }
            const auto along=Direction[(frame.direction+1)%4];
            // Each projection reads the same immutable graph and
            // edits only its own fixture layout. Reduce in survey order
            // so equal ranks are independent of scheduling.
            const auto space=joint.Space();
            auto preferred=bankOffsets;
            const auto reserved=blocksAll(turn.vertex,space,preferred);
            const auto turns=claims.TurnOffsets(map,space);
            preferred.insert(preferred.end(),turns.begin(),turns.end());
            const auto positions=ContactPositions(map,joint,water.junctions,required,claims,along,{},
                space,pending,outside,plots,ordinary,reserved,preferred);
            struct Projection {
                Point position;
                std::optional<TerminalFit> fit;
                bool touches=false,missesReturn=false;
                std::exception_ptr error;
            };
            std::vector<Projection> projections;
            for (auto position : positions) projections.push_back({position});
            bool reachable=accepted && !accepted->unreachable;
            const auto measure=[&](Projection& entry) {
                try {
                    auto moved=shifted;
                    moved.vertex=entry.position;
                    const auto candidate=ConnectVertex(moved,frame,owner,datum);
                    auto space=candidate.Space();
                    if (required.Conflict(space)) return;
                    for (auto arm : faces.Ends(turn.vertex)) {
                        const auto it=grades.find(arm.curve);
                        if (it==grades.end() || it->second.empty()) continue;
                        if (std::ranges::none_of(it->second,[&](const auto& grade) {
                            return keepsGrade(grade,entry.position) && grade.Allows(space);
                        })) return;
                        if (!it->second.front().Allows(space) ||
                            !keepsGrade(it->second.front(),entry.position)) entry.touches=true;
                    }
                    entry.touches=entry.touches || takesBank(turn.vertex,entry.position) || required.BesideLanding(space) || space.CrowdsContacts(faces.Landmarks()) ||
                        std::ranges::any_of(pending,[&](auto peer) {
                            if (peer==*nextSite) return false;
                            const auto& domain=options[peer-water.junctions.data()-base];
                            return !domain.empty() && std::ranges::none_of(domain,
                                [&](const auto& move){return space.Fits(move);});
                        });
                    MapDomain draft=map;
                    auto next=changes;
                    ExtendContacts(draft,original,faces,next,candidate,index,at,std::move(space));
                    if (opposite) {
                        const auto j=*opposite;
                        const auto& [peer,region]=*order[j-base];
                        const auto& other=peer.Shape(rules);
                        const auto pose=ConnectVertex(peer,other,region,water.regions[region-1].level);
                        auto room=pose.Space();
                        if (draft.fixtures.All().Fits(room)) {
                            const JointSource start{std::vector<Point>(other.sockets.size(),peer.vertex),{},region};
                            ExtendContacts(draft,original,faces,next,pose,j,start,std::move(room));
                        } else entry.missesReturn=true;
                    }
                    entry.fit=MeasureTerminals(draft,original,retained,faces,prior,entry.position-turn.vertex,
                        accepted && crowded==entry.touches && missesReturn==entry.missesReturn ? &*accepted : nullptr,reachable);
                } catch (...) { entry.error=std::current_exception(); }
            };
            // Use the nearest projection to establish whether every arm
            // can join. Remaining workers share only this necessary test.
            auto first=projections.begin();
            if (!reachable && first!=projections.end()) {
                measure(*first);
                reachable=first->fit && !first->fit->unreachable;
                ++first;
            }
            std::for_each(std::execution::par,first,projections.end(),measure);
            for (auto& entry : projections) {
                if (entry.error) std::rethrow_exception(entry.error);
                if (!entry.fit) continue;
                // A contact can clear a landing and still send one of
                // its other arms through the only grade left on that
                // bank. Compare the projected curves, not just the stamp.
                for (auto arm : faces.Ends(turn.vertex)) {
                    const auto it=grades.find(arm.curve);
                    if (it==grades.end() || it->second.empty()) continue;
                    auto moved=shifted;
                    moved.vertex=entry.position;
                    const auto fixture=ConnectVertex(moved,frame,owner,datum).Space();
                    std::set<Point> beside;
                    for (const auto& [key,path] : entry.fit->routes) {
                        const auto id=std::get<0>(key);
                        if (id==arm.curve || std::ranges::none_of(faces.Ends(turn.vertex),
                            [&](auto peer){return id==peer.curve;})) continue;
                        for (auto edge : path) { beside.insert(edge.high); beside.insert(edge.Low()); }
                    }
                    if (std::ranges::none_of(it->second,[&](const GradeOpening& r) {
                        return keepsGrade(r,entry.position) && r.Allows(fixture) && std::ranges::none_of(r.room.body,
                            [&](Point p){return beside.contains(p);});
                    })) ++entry.fit->separated;
                }
                // Side witnesses on one open arm cannot certify the
                // strip swept by the adjacent sockets. Prefer the same
                // quadrant for landmarks in the approach to a junction.
                for (auto p:faces.Landmarks()) {
                    const auto near=[](int x,int a,int b) {
                        return x>=std::min(a,b)-CliffPortApproach && x<std::max(a,b)+CliffPortApproach;
                    };
                    const auto a=turn.vertex,b=entry.position;
                    if (near(p.x,a.x,b.x) && near(p.y,a.y,b.y) &&
                        ((p.x<a.x)!=(p.x<b.x) || (p.y<a.y)!=(p.y<b.y))) ++entry.fit->separated;
                }
                const auto d=entry.position-turn.vertex;
                const auto drift=std::max(std::abs(d.x),std::abs(d.y));
                if (options[index-base].size()==4 && !entry.fit->intersections) for (auto p:returns) {
                    const auto offset=p-entry.position;
                    if (std::max(std::abs(offset.x),std::abs(offset.y))<=CliffPortApproach+1) {
                        ++entry.fit->separated;
                        break;
                    }
                }
                entry.fit->length+=turnLength+std::max(0,drift-CliffPortApproach)*int(faces.Ends(turn.vertex).size());
                // An outside bend is optional. Prefer room for one at
                // equal cost, but don't displace the joint past a usable
                // bank or a nearby arm just to avoid a possible turn.
                if (Covers(turns,entry.position-turn.vertex))
                    entry.fit->length+=FixedSpaceProjection::TurnReach;
                if (accepted && accepted->Rank(crowded,missesReturn)<=entry.fit->Rank(entry.touches,entry.missesReturn)) continue;
                missesReturn=entry.missesReturn;
                crowded=entry.touches;
                shifted.vertex=entry.position;
                best=ConnectVertex(shifted,frame,owner,datum);
                accepted=std::move(entry.fit);
            }
            if (accepted && !crowded && !missesReturn && !accepted->displaced && !accepted->unreachable && !accepted->separated &&
                !accepted->intersections && !accepted->reverse) break;
        }
        if (!accepted) throw std::runtime_error("no physical contact position at ("+
            std::to_string(turn.vertex.x)+","+std::to_string(turn.vertex.y)+")");
        if (best.origin+best.shape->vertex==turn.vertex) moving.erase(turn.vertex);
        auto occupied=best.Space();
        for (auto peer : pending) if (peer!=*nextSite)
            std::erase_if(options[peer-water.junctions.data()-base],
                [&](const auto& space){return !occupied.Fits(space);});
        for (auto& [id,seats] : grades)
            std::erase_if(seats,[&](const auto& r){
                return !keepsGrade(r,best.origin+best.shape->vertex) || !r.Allows(occupied);
            });
        ExtendContacts(map,original,faces,changes,best,index,at,std::move(occupied));
        water.junctions[index]=std::move(best);
        prior=std::move(*accepted);
        pending.erase(nextSite);
    }
    // Freeze the directed station owners before a short connecting arm
    // can be displaced in its entirety between two fixed contacts.
    if (!directory.empty() && !water.junctions.empty()) {
        SaveContours(directory/"incoming-contacts.txt",original);
        map.fixtures.SaveLinks(directory,"incoming");
    }
    RejoinContacts(map,water,regions,original,std::move(changes),faces,retained,&prior,directory);
    water.openContacts=false;
    RebuildWaterGuides(map,water);
    water.pendingBankReach.clear();
    return PublishBoundaryLinks(map,water,regions,sourceBanks,original);
}

std::vector<Contour> BindBankContacts(HeightField& map,WaterPlan& water,std::vector<RegionGuide>& regions,
    const CliffRules& rules,const FixedSpace& required,std::span<const RimEdge> retained,
    std::span<const Contour> sourceBanks,const std::filesystem::path& directory)
{
    // Expose the revised rims, fixtures and both directions of the
    // endpoint index together, only after all three arms are attached.
    auto draft=map;
    auto proposal=water;
    auto owners=regions;
    auto relief=AttachBankContacts(draft,proposal,owners,rules,required,retained,sourceBanks,directory);
    map=std::move(draft);
    water=std::move(proposal);
    regions=std::move(owners);
    return relief;
}

namespace
{
// A single ring needs neither the inland plateau's ramp frontage nor a
// separate dry landing. Mixed islands still need room on both sides.
constexpr int MinimumIslandArea=80;

// A maximal inscribed square on the interval geometry gives a conservative
// placement envelope. Only the preceding scan line is needed. Neither
// surface heights nor a wet/dry tile image are produced here.
struct BasinSeat {
    Point center{};
    int span=0;
};

BasinSeat SurveyBasin(const MapDomain& map,const Spans& spans,std::uint32_t seed,
    std::span<const RegionSpan> core={})
{
    BasinSeat best;
    std::uint32_t rank=0;
    std::vector<int> previous(map.Extent()+1),line(previous.size());
    auto row=spans.begin();
    for (int y=0; y<map.Extent(); ++y) {
        std::ranges::fill(line,0);
        for (; row!=spans.end() && row->y==y; ++row) for (int x=row->first; x<row->past; ++x) {
            const int span=line[x+1]=1+std::min({previous[x],previous[x+1],line[x]});
            if (span<best.span) continue;
            if (std::ranges::any_of(core,[&](auto r) {
                return r.first<x+1-span || r.past>x+1 || r.y<y+1-span || r.y>y;
            })) continue;
            const auto score=CoordinateHash(x,y,seed);
            if (span==best.span && score<=rank) continue;
            rank=score;
            best={{x+1-span/2,y+1-span/2},span};
        }
        std::swap(line,previous);
    }
    return best;
}

// Cut the upper footprint at a low shore. A broad headland also has room
// for two separate coves. The crossings are found from the resulting
// polygons, not prescribed as ports on particular tiles.
Spans ClipIslandCoves(const Spans& island,Point at,int width,int height,std::uint32_t rank)
{
    if (island.empty()) return {};
    const int x=at.x+static_cast<int>((rank>>8)%7)-3;
    const int y=at.y+static_cast<int>((rank>>16)%7)-3;
    const bool separate=std::min(width,height)>=4*ContactSpacing && (rank&1);
    const int reach=ContactSpacing+2;
    const auto side=std::min(width,height)>=3*ContactSpacing ? rank%3 : 0;
    const int endX=at.x+(separate ? 0 : reach/2),endY=at.y+(separate ? 0 : reach/2);
    const int right=std::ranges::max(island,{},&RegionSpan::past).past,bottom=island.back().y+1;
    RimSet coves;
    const auto box=[&](int left,int top,int past,int end) {
        if (left>=past || top>=end) return;
        Spans rows;
        for (int j=top; j<end; ++j) rows.push_back({j,left,past});
        AppendRims(coves,OutlineRegionSpans(rows,true));
    };
    if (!separate && !side) box(x,y,right,bottom);
    else {
        if (separate || side==1) box(x+CliffPortApproach,endY-reach,right,endY);
        if (separate || side==2) box(endX-reach,y+CliffPortApproach,endX,bottom);
    }
    const auto rim=CombineRegionRims(OutlineRegionSpans(island,true),coves,RimOperation::Subtract);
    return RegionInterior(rim,bottom);
}

}

static std::optional<std::size_t> SupportingRegion(const HeightField& map,std::span<const RegionGuide> regions,
    const Spans& footprint,int datum)
{
    if (datum==map.BaseLevel()) return 0;
    std::vector<int> levels(regions.size(),map.BaseLevel());
    for (std::size_t i=1; i<regions.size(); ++i) {
        levels[i]=levels[regions[i].parent]+regions[i].heightDifference;
        if (levels[i]==datum && Difference(footprint,RegionInterior(regions[i].rims,map.Extent())).empty())
            return i;
    }
    return {};
}

const char* AddIsland(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    std::vector<RegionGuide>& relief,std::vector<Contour>& originalBanks,std::size_t id,
    Spans island,Spans high,int budget,int raisedBudget)
{
    const auto& body=water.regions[id];
    const auto basin=RegionInterior(body.rims,map.Extent());
    const auto single=[](const auto& rings) { return rings.size()==1 && rings.front().closed && !rings.front().Edges().empty(); };
    auto outside=OutlineRegionSpans(island,true);
    if (!single(outside) || !Difference(island,basin).empty()) return "outline";
    auto heights=OutlineRegionSpans(high,true);
    if (!high.empty() && !single(heights)) return "high-outline";
    auto common=SharedRim(heights,outside);
    auto proposal=water;
    const auto first=proposal.junctions.size();
    const bool mixed=!common.empty() && common.size()!=outside.front().Edges().size();
    const int area=RegionArea(map,island), raised=RegionArea(map,high);
    if (!area) return "empty island";
    if (water.enforceDesignTargets && (area<MinimumIslandArea || area>budget || raised>raisedBudget
        || (raised && raised!=area && raised<MinimumMainPlateauArea))) return "area";
    if (mixed) {
        const auto low=Difference(island,high);
        const auto lobes=OutlineRegionSpans(low,true);
        if (lobes.empty()) return "missing-lowland";
        for (const auto& rim : lobes)
            if (!rim.closed || (water.enforceDesignTargets &&
                RegionArea(map,RegionInterior({rim},map.Extent()))<MinimumMainPlateauArea)) return "lowland-area";
    }
    const auto parent=SupportingRegion(map,relief,island,body.level);
    if (!parent) return "support";
    auto& rim=outside.front();
    // A detached ring needs water on the other side of every edge.
    // Opposing dry edges cancel in an area count but not in a curve.
    for (const auto& edge : rim.Edges())
        if (map.Contains(edge.Low()) && !Covers(basin,edge.Low())) return "island touches bank";
    rim.low=body.level;
    rim.waterRegion=id+1;
    rim.heightStep=0;
    // A site reaching the perimeter is a bay in the water owner,
    // not a second ring with the opposite hidden closure. Take the
    // directed difference once. The site's own source stays intact.
    if (std::ranges::any_of(rim.Edges(),[&](RimEdge e){return !map.Contains(e.Low());})) {
        auto rings=CombineRegionRims(body.rims,outside,RimOperation::Subtract,false);
        if (rings.empty()) return "open bank at map edge";
        proposal.regions[id].rims=std::move(rings);
        std::erase_if(common,[&](RimEdge e){return !map.Contains(e.Low());});
    } else proposal.regions[id].rims.push_back(rim);
    if (!WaterBodyConnected(map,proposal.regions[id])) return "water connectivity";
    proposal.sharedEdges.insert(common.begin(),common.end());
    if (mixed) proposal.openContacts=true;
    RebuildWaterGuides(map,proposal);
    if (water.area-proposal.area!=area) return "balance";
    // Only the appended ring belongs to this proposal. Clip its arms
    // exactly as in RebuildWaterGuides. Existing shores keep their own
    // source contracts and still participate in final guide validation.
    const auto arms=proposal.GuideArcs(ClipContourToMap(map,rim,id+1));
    for (const auto& arc : arms)
        if (water.enforceDesignTargets && (!MeasureMacroReaches(arc).empty() ||
            (!arc.closed && arc.Edges().size()<10))) return "shore-reach";
    if (mixed) {
        heights.front().low=body.level;
        const auto arcs=ReliefArcs(heights,proposal);
        if (arcs.empty() || (water.enforceDesignTargets &&
            std::ranges::any_of(arcs,[](const auto& c) { return c.Edges().size()<10; }))) return "dry-reach";
    }
    proposal.islands.push_back({id+1,raised ? relief.size() : 0,originalBanks.size(),first,
        proposal.junctions.size()-first,body.level,area,raised,rim});
    if (mixed && !water.openContacts) {
        auto draft=map;
        auto banks=originalBanks;
        banks.push_back(rim);
        auto owners=relief;
        owners.push_back({*parent,4,std::move(heights)});
        try { BindBankContacts(draft,proposal,owners,rules,{}, {},banks); }
        catch (const std::runtime_error&) { return "island socket connection"; }
        relief=std::move(owners);
    } else if (raised) relief.push_back({*parent,4,std::move(heights)});
    originalBanks.push_back(rim);
    water=std::move(proposal);
    return nullptr;
}

bool IslandSpace::Contains(Point p) const { return Covers(room,p); }

// Keep the actual low cell of every existing wall. A proposal using
// that cell must join the bank instead of appending a separate ring.
void IslandSpace::KeepBankFaces(const MapDomain& map,const WaterBody& body)
{
    std::set<Point> faces;
    for (const auto& rim : body.rims) for (auto e : rim.Edges())
        if (map.Contains(e.high)) faces.insert(e.Low());
    room=Difference(room,FixedSpaceProjection::Rows(faces));
}

// When a complete natural window fits, center growth in the available
// room, keeping the path anchors. Otherwise leave the offer free to join
// a bank through the same contact planner as a mixed plateau.
void IslandSpace::FitWindow(const MapDomain& map,std::span<const RegionSpan> core,
    Point& low,Point& high,std::uint32_t seed) const
{
    if (room.empty()) return;
    Spans window;
    for (int y=low.y; y<high.y; ++y) window.push_back({y,low.x,high.x});
    if (Difference(window,room).empty()) return;
    const auto seat=SurveyBasin(map,room,seed,core);
    if (!seat.span) return;
    const int size=std::max(12,seat.span);
    const Point extent{std::min(high.x-low.x,size),std::min(high.y-low.y,size)};
    const auto fit=[&](int start,int width,int center) {
        const int edge=center-(seat.span+1)/2;
        // For a smaller basin keep it inside the envelope. Shoreline
        // contacts remain eligible outside the inscribed square.
        const int other=edge+seat.span-width;
        return std::clamp(start,std::min(edge,other),std::max(edge,other));
    };
    low={fit(low.x,extent.x,seat.center.x),fit(low.y,extent.y,seat.center.y)};
    high=low+extent;
}

IslandSpace IslandRoom(const HeightField& map,const WaterPlan& water,std::size_t id,IslandRange range,
    const std::set<RimEdge>& retained)
{
    const auto& body=water.regions[id];
    const bool sea=range==IslandRange::LakesAndSea && body.kind==WaterKind::Coast;
    auto spans=RegionInterior(body.rims,map.Extent());
    if (range!=IslandRange::ConnectedWater && body.kind!=WaterKind::Lake &&
        !(sea && body.seaBasins.empty() && body.course.empty())) {
        auto basins=sea ? CombineRegionRims(body.lakeBasins,body.seaBasins,RimOperation::Join) : body.lakeBasins;
        if (basins.empty()) return {};
        spans=MapInterior(map,CombineRegionRims(body.rims,basins,RimOperation::Intersect));
    }
    std::set<Point> excluded;
    // An independent island cannot claim the water face of an existing
    // shared cliff. A plateau that needs that face belongs to bank union.
    for (const auto& edge : retained) {
        const auto p=edge.Low();
        excluded.insert(p);
    }
    const auto protect=[&](const auto& course) {
        for (const auto p : course) {
            if (range!=IslandRange::Lakes && p!=course.front() && p!=course.back()) continue;
            if (body.EndsInBasin(p) || (range==IslandRange::ConnectedWater && !body.HoldsEndpoint(map,p))) continue;
            excluded.insert(p);
        }
    };
    protect(body.course);
    for (const auto& path : body.tributaries) protect(path);
    for (const auto& path : body.joinedRivers) protect(path);
    for (const auto& j : water.junctions) for (const auto& frame : j.shape->frames) {
        const auto p=j.origin+frame.offset;
        excluded.insert(p);
    }
    auto room=Difference(spans,FixedSpaceProjection::Rows(excluded));
    const auto hostArea=RegionArea(map,room);
    int used=0;
    for (const auto& island : water.islands)
        if (!island.originalShore && island.host==id+1) used+=island.area;
    const int budget=std::min((hostArea+used)/8-used,WaterAllowance(water));
    return {std::move(room),budget};
}

// Project mandatory faces onto a bank within the growth window or
// the declared lower approach. Keep the bank's own elevation. Where
// that is a shared cliff it must already lie within the proposed high.
struct BankContact {
    Spans base;
    bool raised=false;
};

static BankContact BankReturn(const HeightField& map,const WaterPlan& water,const Spans& required,
    PlateauWindow window,int datum,const Spans& proposal,std::size_t owner=0)
{
    int distance=std::numeric_limits<int>::max();
    Point from{},to{};
    BankContact contact;
    for (const auto& shore : water.shores) for (auto edge : shore.Edges()) {
        const auto p=edge.high;
        if (!map.Contains(p) || shore.low!=datum || (owner && shore.waterRegion!=owner)) continue;
        const bool wall=water.sharedEdges.contains(edge);
        if (map.Level(p)!=datum+(wall ? 4 : 0)) continue;
        const bool outside=p.x<window.low.x || p.y<window.low.y || p.x>=window.high.x || p.y>=window.high.y;
        // A mandatory plateau can reach another terrace in its own
        // growth window. Its lower rows and all earlier walls stay free.
        const bool editable=water.openContacts && window.requiredContact && window.fixtures;
        if (wall && !editable && !Covers(proposal,p)) continue;
        if (std::ranges::find(window.retained,edge)!=window.retained.end()) continue;
        for (auto row : required) {
            const Point q{std::clamp(p.x,row.first,row.past-1),row.y};
            const int gap=std::abs(p.x-q.x)+std::abs(p.y-q.y);
            if (gap>distance || (gap==distance && (!editable || !wall || contact.raised))) continue;
            if (outside && (wall || (gap>1 && !Covers(window.lowerAccess,p)))) continue;
            // This strip is raised only when joining an upper wall.
            // A dry return may pass under the deck and through its
            // own low frames. The bank edit retains all earlier seams.
            if (wall) {
                bool inside=true;
                for (int y=std::min(p.y,q.y); y<=std::max(p.y,q.y); ++y)
                    for (int x=std::min(p.x,q.x); x<=std::max(p.x,q.x); ++x) {
                        const Point at{x,y};
                        if (Covers(proposal,at)) continue;
                        if (!editable) { if (at!=p) inside=false; continue; }
                        if (window.fixtures->body.contains(at) || window.fixtures->sockets.contains(at) ||
                            std::ranges::any_of(window.retained,[&](auto e) {return at==e.Low();})) inside=false;
                    }
                if (!inside) continue;
            }
            contact.raised=wall;
            distance=gap;
            from=p;
            to=q;
        }
    }
    if (distance!=std::numeric_limits<int>::max())
        for (int y=std::min(from.y,to.y); y<=std::max(from.y,to.y); ++y)
            contact.base.push_back({y,std::min(from.x,to.x),std::max(from.x,to.x)+1});
    return contact;
}

// Keep the independent dry part of the same proposal when a pair of
// transitions does not fit. A land cliff owns the high and low cells
// of each of its edges. Only its mandatory faces can displace a bank.
Spans DryBankReturn(const HeightField& map,const WaterPlan& water,const Spans& required,std::size_t owner)
{
    const auto& body=water.regions.at(owner-1);
    const PlateauWindow window{{},{map.Extent(),map.Extent()}};
    return BankReturn(map,water,required,window,body.level,{},owner).base;
}

// The return is the exposed outline of a proposal, its actual seat
// and the approach arms of its sockets. No side is painted in advance.
struct BankReturnSpace {
    std::set<Point> outline,seat,arms;

    void IncludeArms(const MapDomain& map,const FixedSpace* fixtures) {
        if (fixtures) for (const auto& [p,z] : fixtures->approaches.Cells())
            if (map.Contains(p) && !seat.contains(p)) arms.insert(p);
    }
};

struct BoundArms {
    CurveFootprints faces,objects;
};
enum class BankRoot { Flat, Raised, Contact };

static BoundArms BindReturnFaces(const HeightField& map,const WaterPlan& water,const CurveRegionValues& owners,
    const Spans& high,const Spans& base,const BankReturnSpace& space,BankRoot kind)
{
    // A return rooted on one bank can sweep right through a narrow
    // channel. Carry its original arc so the public editor can displace
    // the opposite bank as well.
    std::map<int,std::set<std::size_t>> sources;
    std::map<std::size_t,std::vector<RimEdge>> roots;
    for (std::size_t i=0; i<water.shores.size(); ++i) {
        const auto& shore=water.shores[i];
        if (kind!=BankRoot::Contact && bool(shore.heightStep)!=(kind==BankRoot::Raised)) continue;
        for (auto e : shore.Edges()) if (Covers(high,e.high) || Covers(base,e.high)) {
            if (kind==BankRoot::Contact && !space.outline.contains(e.Low())) continue;
            roots[i].push_back(e);
            sources[int(shore.waterRegion)].insert(i);
        } else if (space.seat.contains(e.high) || space.arms.contains(e.high)) {
            // Keep the existing face under the seat as a local root.
            // The seat alone cannot select a different bank.
            roots[i].push_back(e);
        }
    }
    // When a footprint reaches both banks, keep the larger dry
    // attachment. Its original bank advances across the channel and
    // the opposite bank yields through the same paired-face sweep.
    for (auto& [owner,arcs] : sources) if (arcs.size()>1) {
        const auto dry=Difference(high,RegionInterior(water.regions.at(owner-1).rims,map.Extent()));
        const auto attachment=[&](std::size_t id) {
            Spans strip;
            for (const auto& edge : roots.at(id)) if (Covers(dry,edge.high))
                strip.push_back({edge.high.y,edge.high.x,edge.high.x+1});
            const auto part=AttachedHigh(map,dry,UnionRegionSpans(std::move(strip)));
            // Equal attachments keep the same original edge even when
            // the input contours arrive in a different order.
            return std::pair{RegionArea(map,part),std::ranges::min(roots.at(id))};
        };
        // If the proposal already connects several existing rims on
        // the same side, the whole patch can unite them. A single
        // incoming arm would incorrectly displace its own far end.
        std::set<std::size_t> attached;
        for (auto id : arcs)
            if (std::ranges::any_of(roots.at(id),[&](RimEdge e) {
                return Covers(high,e.high) && Covers(high,e.Low());
            })) attached.insert(id);
        if (attached.size()>1) {
            const auto& body=water.regions.at(owner-1);
            const auto rest=CombineRegionRims(body.rims,OutlineRegionSpans(high,true),RimOperation::Subtract,false);
            if (!ConnectedInLocalSize(map,rest,body.level)) attached.clear();
        }
        if (attached.size()>1) arcs=std::move(attached);
        else {
            const auto primary=*std::ranges::max_element(arcs,{},attachment);
            arcs={primary};
        }
    }
    // Where the proposal rests on one bank and an actual seat
    // rests on another, the required ground belongs to both. Let
    // the common footprint editor join them if the opposite layer
    // remains connected. An arm reaching past a seat is not a root.
    for (const auto& [id,edges] : roots) {
        const auto& rim=water.shores[id];
        const auto owner=sources.find(int(rim.waterRegion));
        if (owner==sources.end() || owner->second.size()!=1 || owner->second.contains(id)) continue;
        if (!rim.closed && !water.shores[*owner->second.begin()].closed) continue;
        if (std::ranges::any_of(edges,[&](RimEdge e) {
            return space.seat.contains(e.high);
        })) owner->second.insert(id);
    }
    BoundArms bound;
    // An entire contact patch belongs to one incoming arm. If two
    // arms of the same region already support it, either may yield.
    const auto attach=[&](std::set<Point> remaining,bool flat,bool arm) {
        while (!remaining.empty()) {
            auto strip=TakeFootprintComponent(remaining);
            std::set<std::size_t> arcs;
            std::set<int> basins;
            const auto collect=[&](Point p) {
                const auto owner=owners[map.Index(p)];
                if (!owner) return;
                basins.insert(owner);
                if (const auto near=sources.find(owner); near!=sources.end())
                    arcs.insert(near->second.begin(),near->second.end());
            };
            for (auto p : strip) {
                if (flat) VisitClearanceVicinity(map,p,collect);
                else collect(p);
            }
            if (arcs.empty() && sources.size()==1 && basins.empty()) arcs=sources.begin()->second;
            std::optional<ArcAnchor> anchor;
            if (arcs.size()==1) {
                const auto id=*arcs.begin();
                const auto root=*std::ranges::min_element(roots.at(id),{},[&](RimEdge edge) {
                    int distance=map.Extent()*2;
                    for (auto p : strip) {
                        const auto d=edge.Low()-p;
                        distance=std::min(distance,std::abs(d.x)+std::abs(d.y));
                    }
                    return std::pair{distance,edge};
                });
                anchor=ArcAnchor{id,BoundaryProfile::RightLayer,ArcAnchor::Arm,root};
            } else if (!arcs.empty()) {
                anchor=ArcAnchor{*arcs.begin(),BoundaryProfile::RightLayer,ArcAnchor::Region};
            } else if (!basins.empty() && kind==BankRoot::Flat) {
                anchor=BankSide(water.shores,*basins.begin(),BoundaryProfile::RightLayer);
            }
            // An arm wholly inland keeps its own contact and cannot
            // pull a shore across an intervening terrace.
            if (arm && std::ranges::none_of(strip,[&](Point p) {
                if (owners[map.Index(p)]) return true;
                return std::ranges::any_of(Direction,[&](Point step) {
                    return map.Contains(p+step) && owners[map.Index(p+step)];
                });
            })) continue;
            if (!anchor && kind==BankRoot::Contact) continue;
            (flat ? bound.objects : bound.faces).push_back({std::move(strip),anchor});
        }
    };
    attach(space.outline,false,false);
    attach(space.seat,true,false);
    attach(space.arms,true,true);
    return bound;
}

// Clip the physical exposure against the current rims. Every result
// belongs to this one intersection query, never to an editable surface.
struct BankOverlap {
    Spans outside;
    std::vector<Spans> contacts;

    BankOverlap(const MapDomain& map,const WaterPlan& water,const std::set<Point>& footprint)
        : outside(FixedSpaceProjection::Rows(footprint))
    {
        for (const auto& body : water.regions) {
            if (outside.empty()) break;
            auto cut=Intersection(outside,RegionInterior(body.rims,map.Extent()));
            if (cut.empty()) continue;
            outside=Difference(outside,cut);
            contacts.push_back(std::move(cut));
        }
    }
};

static BankOverlap SeatOverlap(const MapDomain& map,const WaterPlan& water,const BankReturnSpace& space)
{
    std::set<Point> exposure;
    for (const auto* part : {&space.seat,&space.arms}) for (auto at : *part)
        VisitClearanceVicinity(map,at,[&](Point p){exposure.insert(p);});
    return {map,water,exposure};
}

// Keep the actual candidate contours, including holes. No cell carries
// a proposed water owner or a prescribed ground elevation.
static std::map<int,RimSet> SeparatedWaterCuts(const MapDomain& map,const WaterPlan& water,
    std::span<const RegionSpan> required,const FixedSpace* fixtures=nullptr)
{
    auto solid=OutlineRegionSpans(required,true);
    if (fixtures) {
        std::vector<Point> parts(fixtures->body.begin(),fixtures->body.end());
        for (const auto& arm : fixtures->approaches.Parts()) for (auto p : arm.footprint)
            VisitClearanceVicinity(map,p,[&](Point q){parts.push_back(q);});
        solid=CombineRegionRims(solid,OutlineCellRegion(parts,true),RimOperation::Join);
    }
    std::map<int,RimSet> cuts;
    int id=0;
    for (const auto& body : water.regions) {
        ++id;
        if (CombineRegionRims(body.rims,solid,RimOperation::Intersect).empty()) continue;
        auto rest=CombineRegionRims(body.rims,solid,RimOperation::Subtract,false);
        if (!ConnectedInLocalSize(map,rest,body.level)) cuts.emplace(id,std::move(rest));
    }
    return cuts;
}

bool CutsWaterConnection(const TerrainPlan& plan,std::span<const RegionSpan> required)
{
    return !SeparatedWaterCuts(plan.levels,plan.water,required).empty();
}

// Several fixtures sharing one dry return can jointly seal an inlet
// even when each individual socket fits. Project only their mandatory
// ground, before placing the interval or growing an optional outline.
bool KeepsInletsConnected(const HeightField& map,const WaterPlan& water,const CurveRegionValues& wet,
    std::span<const RegionSpan> required,const FixedSpace& fixtures)
{
    for (auto& [id,rest] : SeparatedWaterCuts(map,water,required,&fixtures)) {
        const auto& body=water.regions.at(id-1);
        const auto envelope=WithLandings(OutlineRegionSpans(required,true),fixtures);
        const auto high=MapInterior(map,envelope);
        BankReturnSpace space;
        for (auto row : high) for (int x=row.first; x<row.past; ++x) space.outline.insert({x,row.y});
        for (const auto& rim : OutlineRegionSpans(high,true)) for (auto e : rim.Edges())
            if (map.Contains(e.Low())) space.outline.insert(e.Low());
        for (auto p : fixtures.body) if (map.Contains(p) && !Covers(high,p)) space.seat.insert(p);
        space.IncludeArms(map,&fixtures);
        auto roots=SeatOverlap(map,water,space).outside;
        roots.insert(roots.end(),high.begin(),high.end());
        const auto bound=BindReturnFaces(map,water,wet,UnionRegionSpans(std::move(roots)),{},space,BankRoot::Flat);
        RimSet returns;
        for (const auto& arc : DisplacedArcs(map,water.shores,bound.objects,&wet,bound.faces)) {
            if (arc.anchor->side==BoundaryProfile::LeftLayer &&
                water.shores[arc.anchor->curve].waterRegion==std::size_t(id))
                AppendRims(returns,OutlineCellRegion(arc.body,true));
        }
        if (!returns.empty()) {
            const auto outside=CombineRegionRims(envelope,body.rims,RimOperation::Join);
            auto extended=CombineRegionRims(returns,outside,RimOperation::Subtract);
            rest=CombineRegionRims(rest,extended,RimOperation::Join,false);
            if (ConnectedInLocalSize(map,rest,body.level)) continue;
        }
        int parts=0;
        bool detached=false;
        // Keep both open arms eligible for a joint channel shift. Only
        // a new interior wet component requires another location.
        for (const auto& rim : rest) {
            if (IsDiscardableClosedLoop(rim)) continue;
            if (!Covers(RegionInterior({rim},map.Extent()),rim.Edges().front().Low())) continue;
            ++parts;
            detached|=std::ranges::all_of(rim.Edges(),[&](RimEdge e){return map.Contains(e.high);});
            if (parts>1 && detached) return false;
        }
    }
    return true;
}

void BindSeatClearance(const HeightField& map,const WaterPlan& water,const CurveRegionValues& owners,
    const std::set<Point>& exposure,std::span<const Contour> rims,
    const std::set<Point>& flat,CurveFootprints& faces)
{
    const auto offset=rims.size()-water.shores.size();
    auto overlap=BankOverlap(map,water,exposure);
    const auto excluded=FixedSpaceProjection::Rows(flat);
    std::vector<Spans> patches;
    for (const auto& cut : overlap.contacts)
        for (auto& part : RegionComponents(Difference(cut,excluded))) patches.push_back(std::move(part));
    if (patches.empty()) return;
    const auto& roots=overlap.outside;
    // Keep each existing attachment on its actual directed edge.
    std::set<Point> incident;
    for (std::size_t i=0; i<water.shores.size(); ++i) for (auto e : water.shores[i].Edges()) {
        if (flat.contains(e.high) || !Covers(roots,e.high) || !incident.insert(e.high).second) continue;
        // A shore can still be separate from a coincident tier before
        // their common seam is bound. Retain the actual outside face.
        const auto right=BoundaryProfile::RightLayer;
        const auto& rim=water.shores[i];
        ArcAnchor arm{offset+i,right,ArcAnchor::Through,e};
        if (ProfileFor(rim).SurfaceForSide(rim,right)!=ReadBoundaryCell(map,owners,e.high)) {
            if (const auto exposed=FindArm(rims,e,right)) arm.curve=exposed->curve;
        }
        ContactArea(faces,arm).push_back(e.high);
    }
    // Two separated contacts on the same basin must keep independent
    // roots, even when one is on a raised bank.
    for (const auto& part : patches) {
        BankReturnSpace patch;
        for (auto row : part) for (int x=row.first; x<row.past; ++x) patch.outline.insert({x,row.y});
        auto bound=BindReturnFaces(map,water,owners,roots,{},patch,BankRoot::Contact);
        for (auto& arc : bound.faces) {
            arc.anchor->curve+=offset;
            arc.anchor->kind=ArcAnchor::Through;
            faces.push_back(std::move(arc));
        }
    }
}

// A dry seat can move the opposite bank without touching it. Survey
// the same low frames and induced faces as the public clearance edit,
// before a station is fixed. The contours and all locks remain intact.
bool ClearsRetainedBanks(const HeightField& map,const WaterPlan& water,const CurveRegionValues& wet,
    const CliffRules& rules,const FixedTerrainPiece& piece,std::span<const RimEdge> retained,const FixedSpace* fixtures)
{
    if (wet.empty()) return true;
    const auto held=[&](Point p) {
        return std::ranges::any_of(retained,[&](RimEdge e){ return e.high==p || e.Low()==p; });
    };
    BankReturnSpace space;
    for (auto f : piece.frames) if (!f.elevation) space.seat.insert(piece.origin+f.offset);
    space.IncludeArms(map,fixtures);
    const auto seat=SeatOverlap(map,water,space);
    if (seat.contacts.empty()) return true;
    for (const auto& patch : seat.contacts) for (auto edge : retained)
        if (Covers(patch,edge.high) || Covers(patch,edge.Low())) return false;
    const auto bound=BindReturnFaces(map,water,wet,seat.outside,{},space,BankRoot::Flat);
    const auto shifted=DisplacedArcs(map,water.shores,bound.objects,&wet,{});
    // The moving bank may not bisect a separate flat socket approach.
    // Compare its actual swept arc with the whole retained footprint.
    for (const auto& contact : bound.objects) for (auto p : contact.body) space.arms.erase(p);
    while (!space.arms.empty()) {
        const auto arm=TakeFootprintComponent(space.arms);
        for (const auto& arc : shifted) {
            const auto count=std::ranges::count_if(arm,[&](Point p) {
                return std::ranges::find(arc.body,p)!=arc.body.end();
            });
            if (count && std::size_t(count)<arm.size()) return false;
        }
    }
    for (const auto& arc : shifted) {
        if (std::ranges::any_of(arc.body,held)) return false;
        if (arc.anchor->side!=BoundaryProfile::LeftLayer) continue;
        // The far bank can move a provisional joint as a whole, but
        // cannot break a separate inland wall by moving just its foot.
        for (auto p : arc.body) {
            if (map.Level(p)==piece.datum) continue;
            if (std::ranges::none_of(Direction,[&](Point d) {
                const auto q=p+d;
                return map.Contains(q) && !wet[map.Index(q)] && map.Level(q)==piece.datum;
            })) continue;
            const auto joint=water.junctionOwner.find(p);
            if (joint==water.junctionOwner.end() || !MovableContact(water.junctions.at(joint->second),rules)) return false;
            for (auto q : arc.body) if (map.Level(q)!=piece.datum) {
                const auto owner=water.junctionOwner.find(q);
                if (owner==water.junctionOwner.end() || joint->second!=owner->second) return false;
            }
        }
    }
    return true;
}

std::optional<Point> ProjectBankFootprint(HeightField& ground,WaterPlan& water,
    std::vector<RegionGuide>& regions,std::vector<std::size_t>& absorbed,CurveRegionValues& owners,
    std::span<const CurveFootprint> objects,const std::vector<bool>& locks,std::span<const CurveFootprint> faces)
{
    auto original=water.shores;
    // Bank source indices refer to the leading shore arcs. Include
    // the live relief as well: a held face can move a cliff before
    // it reaches any ordinary shore, or move both owners at once.
    auto relief=ReliefArcs(DescribeRegionLevels(regions,ground),water);
    for (auto& rim : relief) original.push_back(std::move(rim));
    auto arcs=original;
    const auto edit=AvoidObstacles(ground,arcs,objects,locks,&owners,faces,MapEnds(arcs));
    if (!edit.blocked.empty()) return edit.blocked.front();
    RejoinRegionEdits(ground,regions,water,original,arcs,edit,absorbed);
    return {};
}

static Spans SeparatePlateau(const HeightField& map,WaterPlan& water,Spans high,
    const Spans& required,int datum,std::string& reason,PlateauWindow window,BankContact contact,
    const CliffRules& rules,std::vector<RegionGuide>& regions,std::vector<std::size_t>& absorbed)
{
    const auto proposal=high;
    auto outline=OutlineRegionSpans(proposal,true);
    RimSet shoulders;
    for (const auto& body : water.regions) {
        if (!RegionSpansMeet(proposal,RegionInterior(body.rims,map.Extent()))) continue;
        outline=CombineRegionRims(outline,body.rims,RimOperation::Subtract);
        AppendRims(shoulders,ExpandRegionRims(map,body.rims,1,false));
    }
    high=RegionInterior(outline,map.Extent());
    // A standalone land cliff cannot take the low face of another
    // cliff as its dry apron. If the two low faces coincide, that same
    // water cliff supplies the return. Retain both original high sides.
    std::vector<Point> joint;
    const bool rooted=RegionSpansMeet(high,required);
    for (const auto& e : water.sharedEdges) {
        // A return already attached to a dry bank must not acquire
        // the opposite wall merely because its low face is nearby.
        if (rooted && !Covers(proposal,e.high)) continue;
        if (map.Level(e.high)!=datum+4 || std::ranges::find(window.retained,e)!=window.retained.end()) continue;
        if (!Covers(required,e.Low()) && !Covers(required,e.Low()+Direction[e.outward])) continue;
        joint.insert(joint.end(),{e.high,e.Low()});
    }
    if (!joint.empty()) contact={MapInterior(map,OutlineCellRegion(joint,true)),true};
    const auto& base=contact.base;
    if (contact.raised || !rooted) {
        if (base.empty()) contact=BankReturn(map,water,required,window,datum,proposal);
        if (base.empty()) { reason+="; no bank within proposal"; return {}; }
    }
    const auto dry=contact.raised ? CombineRegionRims(outline,OutlineRegionSpans(base,true),RimOperation::Join) : outline;
    auto fitted=CombineRegionRims(outline,shoulders,RimOperation::Subtract);
    if (contact.raised) fitted=CombineRegionRims(fitted,OutlineRegionSpans(base,true),RimOperation::Join);
    fitted=CombineRegionRims(fitted,OutlineRegionSpans(required,true),RimOperation::Join);
    high=AttachedHigh(map,RegionInterior(fitted,map.Extent()),required);
    auto rims=OutlineRegionSpans(high,true);
    if (rims.empty() || !std::ranges::all_of(rims,&Contour::closed) || !Difference(required,high).empty()) return {};
    if (rims.size()>1) {
        // Preserve a wet interior as an inner boundary of the same high.
        // Only a clipped, originally dry return may be restored. Never
        // bridge an exclusion or join disconnected outer components.
        int outer=0;
        RimSet enclosed;
        for (const auto& rim : rims) {
            if (TwiceDirectedArea(rim.Edges())>0) { ++outer; continue; }
            const auto hole=std::span(&rim,1);
            if (!CombineRegionRims(hole,OutlineRegionSpans(proposal,true),RimOperation::Subtract).empty()) return {};
            if (CombineRegionRims(hole,dry,RimOperation::Subtract).empty()) enclosed.push_back(rim);
        }
        if (outer!=1) return {};
        rims=CombineRegionRims(rims,enclosed,RimOperation::Join);
        high=RegionInterior(rims,map.Extent());
    }

    auto owners=DescribeWaterOwners(map,water);
    // When the anchors already meet an existing water cliff, its
    // shared wall moves as one edge. The subsequent union absorbs the
    // new high part into that very same terrace.
    const bool shared=std::ranges::any_of(water.sharedEdges,[&](RimEdge e) {
        return Covers(high,e.high) && Covers(high,e.Low()) && map.Level(e.high)==datum+4;
    });
    BankReturnSpace space;
    const auto claim=[&](Point p) {
        if (map.Contains(p) && (owners[map.Index(p)] || (!shared && map.Level(p)==datum))) space.outline.insert(p);
    };
    for (auto row : required) for (int x=row.first; x<row.past; ++x) claim({x,row.y});
    for (auto row : base) for (int x=row.first; x<row.past; ++x) claim({x,row.y});
    if (!shared) {
        for (const auto& rim : rims) for (auto e : rim.Edges()) claim(e.Low());
        // A fixed footprint is an object, not a boundary seam. The
        // common editor supplies the two native faces around it.
        for (auto p : window.dryFoot) if (map.Contains(p)) space.seat.insert(p);
        space.IncludeArms(map,window.fixtures);
    }
    if (space.outline.empty() && space.seat.empty() && space.arms.empty()) return high;
    // A return can enclose a small inlet between two adjacent faces.
    // Include only closed remnants at the changed interface, subject to
    // the same lock and connectivity checks as the original request.
    std::vector<Point> sweep;
    for (const auto* part : {&space.outline,&space.seat,&space.arms})
        sweep.insert(sweep.end(),part->begin(),part->end());
    const auto cut=OutlineCellRegion(sweep,true);
    const auto held=MapInterior(map,cut);
    RimSet returns;
    auto pinned=water.FixtureLocks(map);
    pinned.resize(map.Extent()*map.Extent());
    ProtectWaterEndpoints(map,water,pinned);
    for (auto e : window.retained) for (auto p : {e.high,e.Low()})
        if (map.Contains(p)) pinned[map.Index(p)]=true;
    for (const auto& body : water.regions) {
        if (CombineRegionRims(body.rims,cut,RimOperation::Intersect).empty()) continue;
        for (const auto& ring : CombineRegionRims(body.rims,cut,RimOperation::Subtract,false)) {
            if (!IsDiscardableClosedLoop(ring) || TwiceDirectedArea(ring.Edges())>=0) continue;
            const auto inside=RegionInterior({ring},map.Extent());
            if (!RegionSpansMeet(inside,held)) continue;
            auto fragment=ring;
            if (DiscardSmallLoop(map,fragment,pinned,nullptr)) returns.push_back(ring);
        }
    }
    // A detached loop on a shared bank has one new boundary for both
    // owners. Its projection only describes the swept part of the arm.
    if (!returns.empty()) {
        for (auto row : MapInterior(map,returns)) for (int x=row.first; x<row.past; ++x) claim({x,row.y});
        if (shared) {
            rims=CombineRegionRims(rims,returns,RimOperation::Join);
            high=RegionInterior(rims,map.Extent());
        }
    }

    // A separate dry return now has its exact low faces. Relocate
    // tentative junctions before their new positions are locked. The
    // caller publishes both owners only with an accepted proposal.
    auto draft=map;
    const auto bind=[&] {
        return BindReturnFaces(draft,water,owners,high,base,space,shared ? BankRoot::Raised : BankRoot::Flat);
    };
    auto bound=bind();
    if (window.requiredContact && !shared && !water.junctionOwner.empty()) {
        FixedSpace approach;
        approach.body=space.seat;
        approach.clearance=space.outline;
        approach.clearance.insert(space.arms.begin(),space.arms.end());
        for (const auto& arc : DisplacedArcs(map,water.shores,bound.objects,&owners,bound.faces))
            approach.clearance.insert(arc.body.begin(),arc.body.end());
        if (TransitionConflict(water,approach)) {
            ProjectBankContacts(draft,water,regions,rules,approach,window.retained,water.shores);
            DescribeRegionLevels(regions,draft);
            owners=DescribeWaterOwners(draft,water);
            bound=bind();
        }
    }
    auto locks=water.FixtureLocks(map);
    locks.resize(map.Extent()*map.Extent());
    const auto protect=[&](Point p) { if (map.Contains(p)) locks[map.Index(p)]=true; };
    ProtectWaterEndpoints(map,water,locks);
    for (auto edge : window.retained) { protect(edge.high); protect(edge.Low()); }
    // A shared bank has two owners, not two independent locks.
    // Move both rings together while retaining fixed sockets, water
    // endpoints and all previously committed wall faces.
    if (const auto p=ProjectBankFootprint(draft,water,regions,absorbed,owners,bound.objects,locks,bound.faces)) {
        reason+="; blocked shore ("+std::to_string(p->x)+","+std::to_string(p->y)+")";
        return {};
    }
    for (const auto& body : water.regions) {
        auto wet=RegionInterior(body.rims,map.Extent());
        if (!Intersection(high,wet).empty() || !Intersection(base,wet).empty()) {
            reason+="; incomplete shore displacement";
            return {};
        }
        if (!WaterBodyConnected(map,body)) { reason+="; water connectivity"; return {}; }
        for (const auto& rim : rims) for (auto e : rim.Edges())
            if (Covers(wet,e.Low()) && !water.sharedEdges.contains(e)) return {};
    }
    return high;
}

// The same connection operation also joins a divided channel during
// route planning. Only its new arc enters the common footprint editor.
static CurveFootprints OuterContactFaces(const HeightField& map,const WaterPlan& water,const Spans& high)
{
    CurveFootprints faces;
    for (auto& [id,parts] : SeparatedWaterCuts(map,water,high)) {
        const auto& body=water.regions.at(id-1);
        auto pins=water.FixtureLocks(map);
        ProtectWaterEndpoints(map,water,pins);
        RetireCutTips(map,body.rims,parts,high,pins);
        if (ConnectedInLocalSize(map,parts,body.level)) continue;
        const auto side=BankSide(water.shores,id,BoundaryProfile::LeftLayer);
        if (!side) continue;
        auto obstacles=WithLandings(OutlineRegionSpans(high,true),map.fixtures.All());
        for (const auto& other : water.regions) if (&other!=&body)
            AppendRims(obstacles,CombineRegionRims(other.rims,{},RimOperation::Join));
        const auto free=CombineRegionRims(MapRims(map),obstacles,RimOperation::Subtract);
        if (!ReconnectRims(map,parts,free,false)) continue;
        const auto joined=CombineRegionRims(parts,body.rims,RimOperation::Subtract);
        for (const auto& part : RegionComponents(MapInterior(map,joined))) {
            std::vector<Point> contact;
            for (auto row : part) for (int x=row.first; x<row.past; ++x) contact.push_back({x,row.y});
            faces.push_back({std::move(contact),side});
        }
    }
    return faces;
}

std::vector<RegionGuide> IntersectPlateau(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    const Spans& footprint,const Spans& core,int budget,const Spans& required,std::string* reason,const FixedSpace* fixtures)
{
    return IntersectPlateau(water,map,water,rules,footprint,core,budget,{},required,reason,fixtures);
}

// Apply an anchored plateau to the current region geometry. The contour,
// not the request's center, determines whether and how it meets a bank.
PlateauProposal AddPlateau(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    std::vector<RegionGuide>& regions,std::vector<std::size_t>& absorbed,std::vector<Contour>& originalBanks,
    Spans footprint,const Spans& required,int datum,int budget,PlateauWindow window)
{
    const auto parent=SupportingRegion(map,regions,footprint,datum);
    if (!parent) return "missing supporting tier";
    const int available=*parent || !water.enforceDesignTargets ? std::numeric_limits<int>::max() : budget;
    const auto next=regions.size();
    bool contact=false;
    BankContact projection;
    for (std::size_t i=0; i<water.regions.size(); ++i) {
        const auto basin=RegionInterior(water.regions[i].rims,map.Extent());
        if (!RegionSpansMeet(footprint,basin)) continue;
        if (Difference(footprint,basin).empty()) {
            auto space=IslandRoom(map,water,i,IslandRange::ConnectedWater,water.sharedEdges);
            space.KeepBankFaces(map,water.regions[i]);
            // A declared low approach can already touch a dry bank,
            // even when the entire raised core is still in the channel.
            const bool attached=!window.lowerAccess.empty() &&
                std::ranges::any_of(window.lowerAccess,[&](RegionSpan row) {
                    for (int x=row.first; x<row.past; ++x) {
                        const Point p{x,row.y};
                        if (map.Contains(p) && !Covers(basin,p)) return true;
                    }
                    return false;
                });
            if (attached || !Difference(footprint,space.room).empty()) {
                // A footprint taking an existing bank face must join
                // that bank instead of declaring an independent island.
                projection=BankReturn(map,water,required,window,datum,footprint);
                if (projection.base.empty()) return "island outside permitted basin";
                if (water.openContacts && projection.raised)
                    FitPlateau(footprint,projection.base,{});
                contact=true;
                continue;
            }
            if (const auto fault=AddIsland(map,water,rules,regions,originalBanks,i,footprint,footprint,std::numeric_limits<int>::max(),available))
                return std::string("island support rejected: ")+fault;
            absorbed.resize(regions.size());
            return RaisedPlateau{next,std::move(footprint)};
        }
        contact=true;
    }
    // IntersectPlateau publishes a new bank on success. Keep that bank
    // private until the corresponding upland union is accepted as well.
    std::optional<WaterPlan> banks;
    std::optional<std::vector<RegionGuide>> projected;
    std::vector<std::size_t> pending;
    if (contact) {
        std::string reason;
        banks.emplace(water);
        if (water.openContacts) {
            auto wet=DescribeWaterOwners(map,water);
            auto outside=OuterContactFaces(map,water,footprint);
            if (!outside.empty()) {
                auto view=map;
                auto locks=water.FixtureLocks(map);
                locks.resize(map.Extent()*map.Extent());
                ProtectWaterEndpoints(map,water,locks);
                for (auto e : window.retained) for (auto p : {e.high,e.Low()}) if (map.Contains(p)) locks[map.Index(p)]=true;
                pending=absorbed;
                if (const auto p=ProjectBankFootprint(view,*banks,projected.emplace(regions),pending,wet,{},locks,outside))
                    return std::string("opposite contact blocked at (")+std::to_string(p->x)+","+std::to_string(p->y)+")";
            }
        }
        PlateauContacts neighbors{map,projected ? *projected : regions,projected ? pending : absorbed};
        Spans joining;
        for (auto id : neighbors.Joins(RegionRoot(neighbors.absorbed,*parent),4,footprint))
            FitPlateau(joining,neighbors.Inside(id),{});
        auto parts=IntersectPlateau(water,map,*banks,rules,footprint,{},available,{},required,&reason,window.fixtures,window.retained,joining);
        if (parts.empty()) {
            if (!projected) { projected.emplace(regions); pending=absorbed; }
            footprint=SeparatePlateau(map,*banks,std::move(footprint),required,datum,reason,window,std::move(projection),
                rules,*projected,pending);
            if (footprint.empty()) return "no continuous bank contact for support: "+reason;
        } else footprint=RegionInterior(parts.front().rims,map.Extent());
    }
    auto& owners=projected ? *projected : regions;
    auto& merged=projected ? pending : absorbed;
    const auto base=RegionRoot(merged,*parent);
    const auto publish=[&]() {
        if (projected) {
            regions=std::move(*projected);
            absorbed=std::move(pending);
        }
        if (banks) water=std::move(*banks);
    };
    PlateauContacts contacts{map,owners,merged};
    const auto joins=contacts.Joins(base,4,footprint);
    auto added=footprint;
    // An incident arm can have moved as part of this proposal.
    // Account from the original owner in that case.
    for (auto id : joins)
        added=Difference(added,projected ? RegionInterior(regions[id].rims,map.Extent()) : contacts.Inside(id));
    // A depression owns its own negative ring. Extending the outer
    // plateau alone cannot claim a landing inside that ring. Remove
    // only the mandatory area, preserving all remaining components.
    std::map<std::size_t,std::vector<Contour>> returns;
    for (std::size_t i=1; i<owners.size(); ++i) {
        if (merged[i] || owners[i].heightDifference>=0) continue;
        const auto parentId=RegionRoot(merged,owners[i].parent);
        if (std::ranges::find(joins,parentId)==joins.end()) continue;
        const auto inside=RegionInterior(owners[i].rims,map.Extent());
        const auto reclaimed=Intersection(inside,required);
        if (reclaimed.empty()) continue;
        auto rings=CombineRegionRims(owners[i].rims,OutlineRegionSpans(required,true),RimOperation::Subtract,false);
        if (!std::ranges::all_of(rings,&Contour::closed)) return "open inner return";
        returns.emplace(i,std::move(rings));
        added.insert(added.end(),reclaimed.begin(),reclaimed.end());
    }
    if (!returns.empty()) added=UnionRegionSpans(std::move(added));
    // A dry proposal has not changed any owner yet. Measure the union
    // delta, not its enclosing rectangle or its nominal footprint.
    if (RegionArea(map,added)>available) return "raised land budget exceeded";
    if (!joins.empty()) {
        if (!MergePlateaus(map,owners,merged,joins,std::move(footprint),0,available))
            return "cannot merge raised region";
        for (auto& [id,rims] : returns) {
            if (rims.empty()) merged[id]=joins.front();
            owners[id].rims=std::move(rims);
        }
        publish();
        return RaisedPlateau{joins.front(),std::move(added)};
    }
    auto edges=OutlineRegionSpans(footprint,true);
    if (edges.empty()) throw std::runtime_error("open support region");
    owners.push_back({base,4,std::move(edges)});
    merged.resize(owners.size());
    publish();
    return RaisedPlateau{next,std::move(added)};
}

int IslandSpan(int area)
{
    return static_cast<int>(std::sqrt(std::max(0,area)/.74));
}

int CompactIslandArea(int share,std::uint32_t rank)
{
    const int maximum=std::clamp(share,MinimumIslandArea,SmallIslandArea);
    return MinimumIslandArea+static_cast<int>((rank/100)%(maximum-MinimumIslandArea+1));
}

int CompactIslandTarget(int width,int height,int share,int draw)
{
    // Reserve the overhang of the last whole sample, as in free islands.
    const int lastSample=((width+2)/3)*((height+2)/3);
    return std::clamp(draw,MinimumIslandArea,
        std::max(MinimumIslandArea,std::min(share,SmallIslandArea)-lastSample+1));
}

// A matching set of small islands needs a usable interior at every
// site. Keep the most compact rectangle covering the minimum area as
// the growth anchor. Only the surrounding shore is free to thin out.
Spans IslandInterior(Point low,Point high,std::uint32_t seed)
{
    int width=int(std::sqrt(MinimumIslandArea));
    int height=(MinimumIslandArea+width-1)/width;
    if (seed&1u) std::swap(width,height);
    const auto centred=[](int gap) {
        // Centre on a boundary of the two-cell coarse noise lattice.
        return (gap/2)&~1;
    };
    const int x=low.x+centred(high.x-low.x-width),y=low.y+centred(high.y-low.y-height);
    Spans room;
    for (int i=0;i<height;++i) room.push_back({y+i,x,x+width});
    return room;
}

void FitPlateau(std::vector<RegionSpan>& area,std::span<const RegionSpan> required,std::vector<RegionSpan> low)
{
    area=Difference(area,UnionRegionSpans(std::move(low)));
    area.insert(area.end(),required.begin(),required.end());
    area=UnionRegionSpans(std::move(area));
}

bool ShapeIslandGuide(const HeightField& map,std::vector<RegionSpan>& island,Point start,Point end,
    std::uint32_t seed,const std::vector<bool>& locked,const RegionContains& allowed)
{
    // Give the entire noise outline the same macro shaping as a
    // plateau before any material changes or fixed sockets split it.
    auto outer=OutlineRegionSpans(island,true);
    if (outer.size()!=1 || !outer.front().closed) return false;
    if (!MeasureMacroReaches(outer.front()).empty()) {
        auto view=map;
        auto curves=DescribeRegionLevels({{0,0,{}},{0,4,outer}},view);
        if (curves.size()!=1 || !curves.front().closed) return false;
        ContourEditor(view,curves.front(),locked).ShapeMacroGuide(seed,[&](const RimEdge& e) {
            const auto p=e.high;
            return p.x>=start.x && p.y>=start.y && p.x<end.x && p.y<end.y && (!allowed || allowed(p));
        });
        island=RegionInterior(curves,map.Extent());
    }
    return true;
}

void RegisterLakeObjectives(const HeightField& map,WaterPlan& water,
    std::span<const RegionGuide> relief,std::span<const Contour> originalBanks)
{
    // An original dry bank can host an objective without a terrain edit.
    // Only use a ring that still belongs to the same basin and level.
    for (std::size_t i=0;i<originalBanks.size();++i) {
        const auto& rim=originalBanks[i];
        if (!rim.closed || !rim.waterRegion || rim.waterRegion>water.regions.size() ||
            TwiceDirectedArea(rim.Edges())<=0) continue;
        if (std::ranges::any_of(water.islands,[&](const auto& other){return other.bank==i;})) continue;
        const auto& lake=water.regions[rim.waterRegion-1];
        if (lake.kind!=WaterKind::Lake || rim.low!=lake.level) continue;
        const auto inside=MapInterior(map,{rim});
        const auto area=RegionArea(map,inside);
        if (area<MinimumConnectedRegionArea || !SupportingRegion(map,relief,inside,lake.level)) continue;
        const auto basin=MapInterior(map,lake.rims);
        if (!std::ranges::all_of(rim.Edges(),[&](const auto& e){return Covers(basin,e.Low());})) continue;
        // A contained inland lake would make this an annulus, outside
        // the single-rim contract used for isolated foundations.
        if (std::ranges::any_of(water.regions,[&](const auto& body) {
            return !Intersection(inside,MapInterior(map,body.rims)).empty();
        })) continue;
        water.islands.push_back({rim.waterRegion,0,i,water.junctions.size(),0,rim.low,area,0,rim,{},true});
    }
}

void PlanLakeIslands(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    std::vector<RegionGuide>& relief,std::vector<Contour>& originalBanks,int density,std::uint32_t seed)
{
    // Stay within the host water allocation and leave room for the normal
    // shoreline projection. Island relief is charged against dry coverage.
    const int total=map.Height()*(2*map.Width()-1);
    int raisedBudget=(total-water.area)*density/100;
    for (std::size_t i=1; i<relief.size(); ++i)
        if (!relief[i].parent) raisedBudget-=RegionArea(map,RegionInterior(relief[i].rims,map.Extent()));
    raisedBudget=std::max(0,raisedBudget);
    for (std::size_t id=0; id<water.regions.size(); ++id) {
        auto [room,budget]=IslandRoom(map,water,id,IslandRange::Lakes,water.sharedEdges);
        if (budget<MinimumIslandArea) continue;
        std::vector<std::size_t> hosts;
        if (map.symmetry.Enabled()) {
            const auto family=std::ranges::find_if(water.basinGroups,[&](const auto& group) {
                return !group.empty() && group.front()==id;
            });
            if (family==water.basinGroups.end()) continue;
            hosts=*family;
            for (auto other : hosts) if (other!=id)
                budget=std::min(budget,IslandRoom(map,water,other,IslandRange::Lakes).budget);
            budget=std::min(budget,WaterAllowance(water)/int(hosts.size()));
            if (budget<MinimumIslandArea) continue;
        }
        const auto salt=CoordinateHash(static_cast<int>(id),map.Width(),seed^0x69736c65u);
        const bool central=hosts.size()==1;
        if (central && !Covers(room,map.symmetry.center)) continue;
        // An isolated objective has no reserved route back to land. If
        // the shared allowance would create another mainland, distribute
        // it over the sectors of the same lake. Survey one common sector
        // with room for every image, including its bank apron.
        const auto& action=map.symmetry;
        const bool shared=central && action.Exact() && Connectivity::Main(water.settlement.connectivity)
            && budget>=map.MainlandArea() && budget>=action.order*MinimumIslandArea;
        if (shared) {
            Spans sector;
            for (auto row:room) {
                int first=row.first;
                for (int x=row.first;x<row.past;++x) {
                    const Point p{x,row.y};
                    bool inside=true;
                    for (int k=1;k<action.order && inside;++k) {
                        const auto q=action.Map(p,k);
                        inside=std::tuple{p.x+p.y,p}<std::tuple{q.x+q.y,q} && Covers(room,q);
                    }
                    if (inside) continue;
                    if (first<x) sector.push_back({row.y,first,x});
                    first=x+1;
                }
                if (first<row.past) sector.push_back({row.y,first,row.past});
            }
            room=std::move(sector);
            hosts.assign(action.order,id);
            budget/=action.order;
        }
        const int count=central ? 1 : 1+static_cast<int>(salt%std::min(3,1+budget/(4*MinimumMainPlateauArea)));
        for (int index=0; index<count && budget>=MinimumIslandArea; ++index) {
            const auto rank=CoordinateHash(index,static_cast<int>(id),salt);
            const auto seat=SurveyBasin(map,room,rank);
            // A pair of native approaches and the local terminal window
            // stay entirely inside this basin, including on a merged river.
            const int available=seat.span-2*(ContactReach+CliffPortApproach);
            const int share=budget/(count-index);
            if (available<12 || share<MinimumIslandArea) break;
            // Draw an area independently of the shape. Small islands use the
            // common noise selector's area target even in a very large lake.
            // The three-by-three minimum noise lattice remains intact.
            const auto size=CoordinateHash(static_cast<int>(id),index,rank^0x73697a65u);
            const bool small=share<=SmallIslandArea || (!central && size%100<30);
            const int draw=central ? std::min(share,available*available/2) :
                small ? CompactIslandArea(share,size) : share;
            if (draw<MinimumIslandArea) break;
            const int span=std::clamp(IslandSpan(draw),12,available);
            const int skew=static_cast<int>(rank%5)*span/20;
            const int width=std::max(12,span-(rank&8 ? skew : 0)),height=std::max(12,span-(rank&8 ? 0 : skew));
            const auto at=central && !shared ? map.symmetry.center : seat.center;
            const Point start{at.x-width/2,at.y-height/2},end=start+Point{width,height};
            // A compact envelope spans three noise samples on each axis.
            // Allow for the final whole sample crossing the area target.
            const int target=shared ? draw : small ? CompactIslandTarget(width,height,share,draw) : 0;
            const bool objective=(small || shared) && hosts.size()>1 && !index;
            const auto core=objective ? IslandInterior(start,end,rank) : Spans{};
            auto island=central && !shared ? MapInterior(map,PlanCentralRims(map,draw,ShoreClearance,rank,false))
                : SelectAnchoredPlateau(map,core,start,end,rank,{},0,target,{},{},objective ? share : 0);
            if (island.empty()) continue;
            if (!ShapeIslandGuide(map,island,start,end,rank)) continue;
            Spans high;
            // Keep an accessible shore for a possible neutral building.
            // Additional islands can still carry a full cliff circuit.
            if (!central && !objective && raisedBudget>=MinimumIslandArea && (rank>>8)%100<static_cast<unsigned>(density)) {
                const auto type=(rank>>16)%5;
                if (std::min(width,height)<2*ContactSpacing || !type) high=island;
                else if (type==1) {
                    const auto parent=OutlineRegionSpans(island,true);
                    high=SelectAnchoredPlateau(map,{},start,end,rank^0x7065616bu,parent,CliffPortApproach+1);
                } else high=ClipIslandCoves(island,at,width,height,rank);
            }
            IslandSurvey survey{id+1,at,width,height,budget,target,RegionArea(map,island),RegionArea(map,high),"accepted"};
            if (hosts.size()>1) {
                auto draft=water;
                auto layers=relief;
                auto banks=originalBanks;
                const auto outer=OutlineRegionSpans(island,true),inner=OutlineRegionSpans(high,true);
                int spent=0,cost=0;
                for (int k=0;k<int(hosts.size());++k) {
                    const auto base=MapInterior(map,map.symmetry.Images(outer,k));
                    const auto raised=MapInterior(map,map.symmetry.Images(inner,k));
                    const auto reason=AddIsland(map,draft,rules,layers,banks,hosts[k],base,raised,
                        budget,raisedBudget/int(hosts.size()));
                    if (reason) {
                        survey.result=reason;
                        break;
                    }
                    if (objective) {
                        // A turn rotates the centre of the foundation,
                        // not its NW origin. Keep room for one exterior
                        // door on each possible orientation.
                        const auto smallest=std::ranges::min(TechTypes,{},[](const TechType& t) {
                            return std::max(t.width,t.height);
                        });
                        const int side=std::max(smallest.width,smallest.height)+2;
                        const Point first{(core.front().first+core.front().past-side)/2,
                            (core.front().y+core.back().y+1-side)/2};
                        const auto corner=map.symmetry.Foundation(first,side,side,k);
                        auto& lot=draft.islands.back().lot;
                        for (int y=0;y<side;++y) for (int x=0;x<side;++x) {
                            const auto p=corner+Point{x,y};
                            if (Covers(base,p) && map.InsideLocalSize(p,draft.islands.back().level)) lot.push_back(p);
                        }
                        if (int(lot.size())!=side*side) {
                            survey.result="incomplete foundation";
                            break;
                        }
                    }
                    auto other=survey;
                    other.host=hosts[k]+1;
                    other.center=map.symmetry.Map(at,k);
                    other.area=draft.islands.back().area;
                    other.raised=draft.islands.back().raised;
                    draft.islandSurvey.push_back(other);
                    spent=std::max(spent,other.area);
                    cost+=other.raised;
                }
                if (draft.islands.size()!=water.islands.size()+hosts.size() ||
                    draft.islandSurvey.size()!=water.islandSurvey.size()+hosts.size()) {
                    water.islandSurvey.push_back(survey);
                    continue;
                }
                water=std::move(draft);
                relief=std::move(layers);
                originalBanks=std::move(banks);
                budget-=spent;
                raisedBudget-=cost;
                room=Difference(room,island);
                continue;
            }
            const auto reason=AddIsland(map,water,rules,relief,originalBanks,id,std::move(island),std::move(high),budget,raisedBudget);
            if (reason) survey.result=reason;
            water.islandSurvey.push_back(survey);
            if (reason) continue;
            budget-=water.islands.back().area;
            raisedBudget-=water.islands.back().raised;
            room=Difference(room,RegionInterior({water.islands.back().rim},map.Extent()));
        }
    }
}


// A ridge and a shoreline can share a boundary instead of paying for
// two parallel lines with a useless strip of land between them. Survey
// the corresponding shores simultaneously. The actual datum, dry/wet
// ownership and three-way junctions still belong to IntersectPlateau.
static void ComposeWaterfronts(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    std::span<ContactPlanner::Face> faces,double share,const ContactPlanner::Available& available,
    const ContactPlanner::Influence& uplift)
{
    const auto& group=map.symmetry;
    const int n=group.order;
    const int reach=ShoreClearance+2*CliffPortApproach;
    const int minimum=ContactSpacing/2+CliffPortApproach;
    const auto squared=[](Point d){return d.x*d.x+d.y*d.y;};
    std::vector<Spans> dry;
    for (const auto& face:faces) dry.push_back(MapInterior(map,face.rims));
    Spans wet;
    for (const auto& body:water.regions) {
        auto spans=MapInterior(map,body.rims);
        wet.insert(wet.end(),spans.begin(),spans.end());
    }
    wet=UnionRegionSpans(std::move(wet));
    // When the entire dry complement already belongs to one raised
    // support, the two sides can use the very same directed water edge.
    // Do not close a separate pass or absorb an unrelated dry district.
    if (share==1. && faces.size()==1 && water.sharedEdges.empty() &&
        !water.shores.empty() && water.junctions.empty() && water.drops.empty() &&
        std::ranges::all_of(water.regions,[](const auto& b) {
            return b.kind==WaterKind::River && b.openMouths.size()>=2 && b.level==0;
        })) {
        auto support=CombineRegionRims(MapRims(map),OutlineRegionSpans(wet,true),RimOperation::Subtract);
        const auto high=MapInterior(map,support);
        const auto extension=Difference(high,dry[0]);
        const auto apron=water.SurveyExtent(map,WaterPlan::Apron::Valley);
        if (Difference(dry[0],high).empty() && Difference(extension,apron).empty() &&
            std::ranges::all_of(extension,[&](RegionSpan row) {
                for (int x=row.first;x<row.past;++x) if (!available({x,row.y})) return false;
                return true;
            })) {
            faces[0].rims=std::move(support);
            for (const auto& bank:water.shores)
                water.sharedEdges.insert(bank.Edges().begin(),bank.Edges().end());
            RebuildWaterGuides(map,water);
            return;
        }
    }
    // A receiving lake budgets separate shoulders for each incoming
    // course. A transition at a mouth can otherwise cut off an inlet.
    for (const auto& body:water.regions) if (!body.joinedRivers.empty())
        share=std::min(share,1./(1.+body.joinedRivers.size()));

    // Keep the shortest central crossing within the long reaches open.
    // Reserve two approach areas on the drawing, never a walking path.
    // The bridge planner still chooses the actual deck and both heads.
    std::vector<Point> landings;
    if (share==1. && Connectivity::Main(water.settlement.connectivity) &&
        water.primary.empty() && water.regions.size()==1 && water.regions[0].openMouths.size()==2) {
        const auto& river=water.regions[0];
        int bestGap=INT_MAX;
        for (auto station:river.course) for (int axis=0;axis<2;++axis) {
            const auto d=Direction[axis];
            auto a=station,b=station;
            while (Covers(wet,a)) a=a-d;
            while (Covers(wet,b)) b=b+d;
            if (a==b || !map.FitsInteriorShelf(a,0,4) || !map.FitsInteriorShelf(b,0,4)) continue;
            const int gap=squared(b-a)+squared(a-group.center)+squared(b-group.center);
            if (gap<bestGap) {
                bestGap=gap;
                landings={a,b};
            }
        }
        const auto pair=landings;
        for (int k=1;k<n;++k) for (auto p:pair) landings.push_back(group.Map(p,k));
    }
    const auto allowed=[&](Point p) {
        return available(p) && std::ranges::none_of(landings,[&](Point q) {
            constexpr int r=BankApproach::Apron+BankApproach::HalfWidth;
            return squared(q-p)<=r*r;
        });
    };
    // A wet inner rim has two owners but only one curve. When the
    // entire low strip belongs to one exterior plateau, the existing
    // lake itself is the cut. There are no material transitions to
    // place and no dry route to the bottom to declare.
    if (share==1. && faces.size()==1 && faces[0].rims.size()==2 &&
        water.regions.size()==1 && water.shores.size()==1 &&
        water.shores[0].closed && !water.shores[0].low && !water.shores[0].heightStep &&
        water.regions[0].kind==WaterKind::Lake && water.regions[0].rims.size()==1 &&
        water.regions[0].course.empty() && water.sharedEdges.empty()) {
        const auto& rim=water.shores.front();
        const auto cut=CombineRegionRims(MapRims(map),water.regions.front().rims,RimOperation::Subtract);
        auto high=MapInterior(map,cut);
        const auto extension=Difference(high,dry[0]);
        const auto free=[&](RegionSpan r) {
            for (int x=r.first;x<r.past;++x) if (!allowed({x,r.y})) return false;
            return true;
        };
        if (cut.size()==2 && Difference(dry[0],high).empty() &&
            std::ranges::all_of(extension,free) &&
            std::ranges::any_of(faces[0].rims,[&](const Contour& c) {
                return std::ranges::none_of(c.Edges(),[&](auto e){return e.InMap(map);});
            })) {
            faces[0].rims=cut;
            water.sharedEdges.insert(rim.Edges().begin(),rim.Edges().end());
            RebuildWaterGuides(map,water);
            return;
        }
    }
    std::vector<std::size_t> next(water.regions.size()+1);
    for (const auto& family:water.basinGroups) for (std::size_t j=0;j<family.size();++j)
        next[family[j]+1]=family[(j+1)%family.size()]+1;

    struct Seat {
        Point bank,root;
        std::size_t basin;
        int gap,width;
        double strength;
        int arc,station;
    };
    std::vector<std::vector<Seat>> choices(faces.size());
    // Index admissible stations by their actual directed shoreline.
    // A bend may leave the chord entirely, or bring a second bank close.
    std::vector<std::vector<std::pair<int,int>>> along(water.shores.size());
    for (int arc=0;arc<int(water.shores.size());++arc) {
        const auto& shore=water.shores[arc];
        if (shore.low || !shore.waterRegion) continue;
        // Two returns attach the very same directed interval to a dry
        // face and a bank. Both owners must agree on which end is first
        // in every image. Proximity alone cannot make a rotation carry
        // a reflected pair of junction sockets.
        if (group.Enabled() && group.Reverses(0)!=group.Reverses(shore.waterRegion)) continue;
        const auto& edges=shore.Edges();
        const int length=int(edges.size());
        const int span=length/(shore.closed ? n : 1);
        const bool continuous=share==1.;
        const int target=continuous ? minimum :
            std::clamp(int(share*(span-2*ContactSpacing)/3),minimum,4*reach);
        if (continuous) along[arc].resize(length,{-1,-1});
        // A short shore between two reserved approaches cannot supply
        // the same section as a long, uninterrupted reach.
        std::vector<int> stops;
        if (!shore.closed) stops.push_back(-1);
        const EdgeSet outline(edges.begin(),edges.end());
        for (int i=0;i<length;++i) {
            const auto e=edges[i];
            // Station spacing alone misses a hairpin: the opposite
            // shore can lie inside the return fan of the transition.
            const auto d=e.Low()-e.high;
            bool pinched=false;
            for (int depth=1;depth<CliffPortApproach;++depth) {
                const auto q=e.high+Point{depth*d.x,depth*d.y};
                if (outline.contains({q+d,e.outward^2})) pinched=true;
            }
            if (pinched || !allowed(e.high) || water.sharedEdges.contains(e)) stops.push_back(i);
        }
        if (!shore.closed) stops.push_back(length);
        for (int index=0;index<length;++index) {
            const auto e=edges[index];
            const auto p=e.high;
            int width=target;
            if (!stops.empty()) {
                auto it=std::ranges::lower_bound(stops,index);
                const int before=it==stops.begin() ? stops.back()-length : *std::prev(it);
                const int after=it==stops.end() ? stops.front()+length : *it;
                width=std::min(target,(std::min(index-before,after-index)-ContactSpacing)*2/3);
                if (width<minimum) continue;
            }
            const double pressure=share<1. ? uplift(p) : 1.+std::max(0.,uplift(p));
            if (pressure<=0.) continue;
            int best=reach*reach+1,owner=-1;
            Point nearest{};
            for (int i=0;i<int(dry.size());++i) {
                const auto& rows=dry[i];
                for (auto it=std::ranges::lower_bound(rows,p.y-reach,{},&RegionSpan::y);
                    it!=rows.end() && it->y<=p.y+reach;++it) {
                    const Point q{std::clamp(p.x,it->first,it->past-1),it->y};
                    const int distance=squared(p-q);
                    if (distance>=best) continue;
                    best=distance;
                    nearest=q;
                    owner=i;
                }
            }
            if (owner<0) continue;
            if (continuous) {
                // Leave the full transition fan between a run and any
                // exclusion, including those slightly inland at bends.
                const Point at{(p.x+nearest.x)/2,(p.y+nearest.y)/2};
                const int r2=squared(at-p)+width*width;
                const int radius=int(std::sqrt(r2));
                bool room=true;
                for (int y=-radius;y<=radius && room;++y) {
                    const int half=int(std::sqrt(r2-y*y));
                    for (int x=-half;x<=half;++x) {
                        const auto q=at+Point{x,y};
                        if (!Covers(wet,q) && !Covers(dry[owner],q) && !allowed(q)) { room=false; break; }
                    }
                }
                if (!room) continue;
                along[arc][index]={owner,int(choices[owner].size())};
            }
            choices[owner].push_back({p,nearest,shore.waterRegion,best,width,pressure*width/target,arc,index});
        }
    }

    // Choose one joint incidence, prioritising the weakest image. It
    // must be the same shore at each turn, with room for two returns.
    struct Incidence { int id; Seat seat; };
    std::vector<Incidence> selected;
    const bool pairedReturns=share==1. && Connectivity::Main(water.settlement.connectivity);
    const int dryChord=2*(minimum+ContactSpacing+BankApproach::ArmRows);
    int bestClearance=-1;
    double best=0.;
    for (int i=0;i<int(faces.size());++i) {
        int representative=i;
        for (int k=1,j=faces[i].next;k<n;++k,j=faces[j].next)
            representative=std::min(representative,j);
        if (i!=representative) continue;
        for (auto source:choices[i]) {
            std::vector<Incidence> row;
            double rank=std::numeric_limits<double>::infinity();
            int j=i;
            auto basin=source.basin;
            for (int k=0;k<n;++k,j=faces[j].next) {
                auto aim=group.Map(source.bank,k);
                const Seat* hit=nullptr;
                int gap=ShoreClearance*ShoreClearance+1;
                for (const auto& seat:choices[j]) {
                    if (basin && seat.basin!=basin) continue;
                    const int d=squared(aim-seat.bank);
                    if (d<gap) { gap=d; hit=&seat; }
                }
                if (!hit || std::ranges::any_of(row,[&](const Incidence& old) {
                    // Opposite dry faces have independent returns. The
                    // shared channel itself retains both port approaches.
                    const int separation=old.id==j ? 2*reach : 2*CliffPortApproach;
                    return squared(old.seat.bank-hit->bank)<separation*separation;
                })) break;
                rank=std::min(rank,hit->strength/(1.+std::sqrt(hit->gap)+std::sqrt(gap)));
                row.push_back({j,*hit});
                basin=next[hit->basin];
            }
            if (int(row.size())!=n) continue;
            int room=dryChord*dryChord;
            if (pairedReturns) for (const auto& a:row) for (const auto& b:row)
                if (a.id==b.id && a.seat.arc!=b.seat.arc)
                    room=std::min(room,squared(a.seat.bank-b.seat.bank));
            if (std::pair{room,rank}>std::pair{bestClearance,best}) {
                selected=std::move(row);
                best=rank;
                bestClearance=room;
            }
        }
    }
    if (selected.empty()) return;

    // Each end of a common dry return needs its own approach. Check
    // the physical chord too, since a long winding bank may put the
    // two transitions close together on opposite sides of a ramp.
    int width=4*reach;
    for (const auto& [id,site]:selected) {
        width=std::min(width,site.width);
        for (const auto& other:selected) if (id==other.id && site.bank!=other.seat.bank)
            width=std::min(width,int(std::sqrt(squared(site.bank-other.seat.bank))-2*ContactSpacing)/2);
    }
    width=std::max(width,minimum);
    // Extend only the original dry shoulders. The section through a
    // landing reaches the chosen shore at full width. The opposing bank,
    // other plateaus, homes and regional openings remain untouched.
    auto stations=selected;
    if (share==1.) {
        // Grow the whole family together in both directions. A mirror
        // reverses station order. Stop a run at the first unsupported
        // station of any member; do not span the gap with a chord.
        for (int sign:{-1,1}) {
            int limit=INT_MAX;
            for (const auto& [id,site]:selected) {
                const auto& arc=water.shores[site.arc];
                const int length=int(arc.Edges().size());
                int run=length;
                for (auto& peer:selected) if (peer.seat.arc==site.arc && peer.seat.station!=site.station) {
                    const int d=std::abs(site.station-peer.seat.station);
                    run=std::min(run,arc.closed ? std::min(d,length-d) : d);
                }
                // The common dry return must retain both ports, a
                // usable ramp approach and the two round end caps.
                const int dryReturn=2*(ContactSpacing+width+BankApproach::ArmRows);
                limit=std::min(limit,(run-dryReturn)/2);
            }
            for (int d=1;d<=limit;++d) {
                const auto first=stations.size();
                for (int k=0;k<n;++k) {
                    const auto& [id,site]=selected[k];
                    const auto& chain=along[site.arc];
                    const int length=int(chain.size());
                    int index=site.station+(group.Reflection() && k ? -sign : sign)*d;
                    if (water.shores[site.arc].closed) index=(index+length)%length;
                    if (index<0 || index>=length || chain[index].first!=id) break;
                    const auto& proposal=choices[id][chain[index].second];
                    // Two different banks can terminate on the same dry
                    // front. Station distances on either bank alone miss
                    // their common return. Keep both caps and one approach
                    // per end clear while extending the whole family.
                    if (pairedReturns) {
                        if (std::ranges::any_of(stations,[&](const Incidence& old) {
                            return old.id==id && old.seat.arc!=site.arc &&
                                squared(old.seat.bank-proposal.bank)<dryChord*dryChord;
                        })) break;
                    }
                    stations.push_back({id,proposal});
                }
                if (stations.size()!=first+n) { stations.resize(first); break; }
            }
        }
    }
    const int targetWidth=width;
    std::vector<Spans> shoulders;
    for (auto [id,site]:stations) {
        const Point at{(site.root.x+site.bank.x)/2,(site.root.y+site.bank.y)/2};
        const int r2=squared(at-site.bank)+targetWidth*targetWidth;
        const int radius=int(std::sqrt(r2));
        Spans shoulder;
        for (int y=-radius;y<=radius;++y) {
            const int half=int(std::sqrt(r2-y*y));
            shoulder.push_back({at.y+y,at.x-half,at.x+half+1});
        }
        // On a meander the disk can also reach the other bank, or
        // uncover a detached point behind a bend. Only the component
        // containing both witnesses belongs to this face.
        const auto parts=RegionComponents(Difference(shoulder,wet));
        const auto own=std::ranges::find_if(parts,[&](const auto& part) {
            return Covers(part,site.bank) && Covers(part,site.root);
        });
        if (own==parts.end()) return;
        auto added=Difference(*own,dry[id]);
        // Off-axis clearings can meet the side of a wide landing.
        // Bound the common width by the nearest such constraint.
        for (auto row:added) for (int x=row.first;x<row.past;++x)
            if (!allowed({x,row.y})) {
                const int cap=squared(Point{x,row.y}-at)-squared(at-site.bank)-1;
                if (cap<minimum*minimum) return;
                width=std::min(width,int(std::sqrt(cap)));
            }
        shoulders.push_back(std::move(added));
    }
    std::map<int,Spans> additions;
    for (std::size_t k=0;k<stations.size();++k) {
        auto [id,site]=stations[k];
        const Point at{(site.root.x+site.bank.x)/2,(site.root.y+site.bank.y)/2};
        const int r2=squared(at-site.bank)+width*width;
        auto& growth=additions[id];
        for (auto row:shoulders[k]) {
            const int dy=row.y-at.y;
            if (dy*dy>r2) continue;
            const int half=int(std::sqrt(r2-dy*dy));
            row.first=std::max(row.first,at.x-half);
            row.past=std::min(row.past,at.x+half+1);
            if (row.first<row.past) growth.push_back(row);
        }
    }
    auto draft=water;
    std::map<int,std::vector<Contour>> revised;
    for (auto& [i,extra]:additions) {
        auto extended=dry[i];
        extended.insert(extended.end(),extra.begin(),extra.end());
        extended=UnionRegionSpans(std::move(extended));
        // A curved shoulder may close a tiny dry notch in the original
        // ledge. Only retire new, wholly available loops. Never cross a
        // shoreline, an existing hollow or a protected landing.
        for (const auto& rim:OutlineRegionSpans(extended,true)) {
            if (TwiceDirectedArea(rim.Edges())>=0 || !IsDiscardableClosedLoop(rim)) continue;
            if (std::ranges::any_of(faces[i].rims,[&](const Contour& old) {
                return old.Edges()==rim.Edges();
            })) continue;
            const auto pocket=MapInterior(map,{rim});
            if (!Intersection(pocket,wet).empty()) return;
            for (auto row:pocket) for (int x=row.first;x<row.past;++x)
                if (!allowed({x,row.y})) return;
            extended.insert(extended.end(),pocket.begin(),pocket.end());
            extended=UnionRegionSpans(std::move(extended));
        }
        for (int j=0;j<int(dry.size());++j) if (i!=j && RegionSpansMeet(extended,dry[j])) return;
        for (const auto& [j,other]:additions) if (i<j && RegionSpansMeet(extended,UnionRegionSpans(other))) return;
        auto parts=IntersectPlateau(map,draft,rules,extended,dry[i],0);
        if (parts.size()!=1 || parts.front().rims.size()!=faces[i].rims.size() || draft.area!=water.area) return;
        auto& surface=parts.front().rims;
        int runs=0;
        for (const auto& rim:surface) {
            const auto& edges=rim.Edges();
            for (std::size_t j=0;j<edges.size();++j)
                if (draft.sharedEdges.contains(edges[j]) && !draft.sharedEdges.contains(edges[(j+1)%edges.size()])) ++runs;
        }
        if (runs!=std::ranges::count(selected,i,&Incidence::id)) return;
        revised.emplace(i,std::move(surface));
    }
    for (auto& [i,rims]:revised) faces[i].rims=std::move(rims);
    water=std::move(draft);
}

bool PlanIslandBase(const HeightField& map,WaterPlan& water,std::vector<RegionGuide>& regions)
{
    // The ocean can have moved since the island allotment. Use its
    // current directed banks, never the earlier island envelopes.
    if (regions.size()!=1 || water.primary.size()!=1 || water.shores.empty() ||
        !water.approaches.empty() || !water.sharedEdges.empty() || !water.junctions.empty() ||
        !water.drops.empty()) return false;
    // The cliff foot consumes a contact row along the low side,
    // including corner contacts. Price it on the guide, preserving
    // both the original water target and the number of named banks.
    const int foot=ProfileFor(BoundaryFamily::WaterCliff).ContactWidth();
    auto support=MapRims(map);
    std::vector<std::vector<Contour>> basins;
    for (const auto& body : water.regions) {
        if (body.level) return false;
        auto outline=ExpandRegionRims(map,body.rims,foot,true);
        // Offsetting a narrow cape can detach dry pockets. Only the
        // surveyed island has a shore here. Keep a split disqualifying
        // if the detached bank could itself support a shore.
        if (outline.size()>body.rims.size()) {
            const auto minimum=2*ShoreClearance*ShoreClearance;
            std::erase_if(outline,[&](const Contour& rim) {
                const auto area=TwiceDirectedArea(rim.Edges());
                return area<0 && -area<minimum &&
                    !Covers(std::span(&rim,1),water.primary.front().center);
            });
        }
        if (outline.size()!=body.rims.size()) return false;
        basins.push_back(CombineRegionRims(outline,{},RimOperation::Join,false));
        support=CombineRegionRims(support,basins.back(),RimOperation::Subtract);
    }
    if (support.size()!=water.shores.size()) return false;
    if (std::ranges::count_if(support,[](const auto& c){return TwiceDirectedArea(c.Edges())>0;})!=1)
        return false;
    for (const auto& bank : water.shores) {
        if (!bank.closed || bank.low || bank.heightStep) return false;
        for (const auto& edge : bank.Edges())
            if (!edge.InMap(map)) return false;
    }
    for (const auto& slot : water.settlement.slots)
        if (!Covers(support,slot.target)) return false;
    for (const auto& rim : support)
        water.sharedEdges.insert(rim.Edges().begin(),rim.Edges().end());
    for (std::size_t i=0;i<basins.size();++i) water.regions[i].rims=std::move(basins[i]);
    regions.push_back({0,4,std::move(support)});
    RebuildWaterGuides(map,water);
    return true;
}

ContactPlanner PlanContacts(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    std::span<const RegionGuide> terraces,int cliffDensity)
{
    ContactPlanner planner;
    planner.envelope=[&] { return water.SurveyExtent(map); };
    if (cliffDensity && water.primary.empty()) for (const auto& bank:water.shores) {
        if (!bank.waterRegion) continue;
        const auto& body=water.regions.at(bank.waterRegion-1);
        if (body.kind!=WaterKind::River || body.level!=map.BaseLevel()) continue;
        // Sample the shore after unions and fall splits. Interior crossings
        // must not leave a ghost ridge through the confluence.
        const auto& edges=bank.Edges();
        for (std::size_t j=0;j<edges.size();j+=3)
            if (edges[j].InMap(map)) planner.riverBanks.push_back(edges[j].high);
    }
    planner.clearings=water.GrowthRoom(map,terraces,cliffDensity,planner.lowApproaches);
    // Several unrelated islands can also face an inner sea. Only a
    // continuous belt or its two residential halves share an upland.
    planner.coastalBelt=!water.primary.empty() && water.primary.front().sound &&
        (water.layout==WaterLayout::Continent || (water.layout==WaterLayout::TeamContinent &&
        std::ranges::count_if(water.primary,[](const auto& island) { return island.players>0; })==2));
    planner.waterCoverage=[&] {
        WaterCoverage wet;
        for (const auto& body : water.regions)
            wet.Add(body.level-map.BaseLevel(),RegionArea(map,MapInterior(map,body.rims)));
        return wet;
    };
    if (rules.Transitions().empty() || std::ranges::none_of(water.regions,[](const auto& b) { return !b.level; }))
        return planner;
    if (water.openContacts) {
        planner.shared=[&](RimEdge edge) { return water.sharedEdges.contains(edge); };
        planner.coast=[&](auto faces,double share,const auto& allowed,const auto& preference) {
            ComposeWaterfronts(map,water,rules,faces,share,allowed,preference);
        };
    }
    planner.intersect=[&](const Spans& footprint,const Spans& core,int budget,const ContactPlanner::Available& open) {
        return IntersectPlateau(water,map,water,rules,footprint,core,budget,open);
    };
    return planner;
}

std::vector<Contour> ReliefArcs(std::vector<Contour> relief,const WaterPlan& water)
{
    auto arcs=water.GuideArcs(std::move(relief));
    std::erase_if(arcs,[&](const Contour& c) {
        return !water.sharedEdges.empty() && std::ranges::all_of(c.Edges(),[&](auto edge) {
            return water.sharedEdges.contains(edge);
        });
    });
    return arcs;
}

std::vector<Contour> BindRegionGuides(const MapDomain& map,WaterPlan& water,
    const std::vector<Contour>& original,std::span<const Contour> banks)
{
    return ResolveBoundarySources(map,water,original,banks,{});
}

void SaveJunctions(const std::filesystem::path& directory,const MapDomain& map,std::span<const BoundaryJunction> junctions)
{
    std::ofstream ports(directory/"junction-ports.tsv"),seams(directory/"junction-seams.tsv"),frames(directory/"junction-frames.tsv");
    std::ofstream arcs(directory/"junction-arcs.tsv");
    arcs.exceptions(std::ios::failbit|std::ios::badbit);
    arcs << "junction\tsocket\tcontour\tbank\tguide\tstation\tlength\tfirst\tpast\tapproach\n";
    ports.exceptions(std::ios::failbit|std::ios::badbit);
    seams.exceptions(std::ios::failbit|std::ios::badbit);
    frames.exceptions(std::ios::failbit|std::ios::badbit);
    ports << "junction\tx\ty\tfacing\tside\tlevel\tfamily\tcontour\tstart\twidth\tdirection\n";
    seams << "junction\tx\ty\toutward\tleft-level\tright-level\tleft-owner\tright-owner\n";
    frames << "junction\tx\ty\ttile\tsubTile\tlevel\tterrain\n";
    for (std::size_t i=0; i<junctions.size(); ++i) {
        const auto& j=junctions[i];
        for (std::size_t k=0; k<j.bindings.size(); ++k) {
            const auto& c=j.bindings[k];
            const auto p=c.ports[c.Uses(1)];
            const auto& a=j.sources.at(k);
            arcs << i << '\t' << k << '\t' << c.contour << '\t' << a.bank << '\t' << a.guide << '\t'
                << a.station << '\t' << a.length << '\t' << a.first << '\t' << a.past << '\t' << c.approach << '\n';
            ports << i << '\t' << p.cell.x << '\t' << p.cell.y << '\t' << p.facing << '\t' << p.side << '\t' << c.datum
                << '\t' << static_cast<int>(j.shape->sockets[k].family) << '\t' << c.contour << '\t' << c.Uses(1)
                << '\t' << j.shape->width << '\t' << j.shape->direction << '\n';
        }
        for (const auto& [edge,a,b,c,d] : j.seams)
            seams << i << '\t' << edge.high.x << '\t' << edge.high.y << '\t' << edge.outward << '\t' << a << '\t'
                << b << '\t' << c << '\t' << d << '\n';
        for (const auto& f : j.shape->frames) if (map.Contains(j.origin+f.offset))
            frames << i << '\t' << j.origin.x+f.offset.x << '\t' << j.origin.y+f.offset.y << '\t' << f.tile << '\t'
                << int(f.subTile) << '\t' << j.datum+f.elevation << '\t' << int(f.terrain) << '\n';
    }
}
}
