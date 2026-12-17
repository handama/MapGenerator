#include "PathCurve.h"
#include "CurveConnections.h"
#include "GroundBridge.h"
#include <algorithm>

#include <cmath>
#include <fstream>
#include <limits>
#include <numbers>

namespace NewGenerator
{
namespace
{
struct Sector {
    int x=0,y=0,cells=0;

    void Include(Point p) { x+=p.x; y+=p.y; ++cells; }
    Point Center() const { return {(x+cells/2)/cells,(y+cells/2)/cells}; }
};

// The input grid specifies a set of fixed axes independently of
// elevations, districts, route identities and the later road graph.
template<class Visit>
void VisitGridAxes(const MapDomain& domain,const PathDensity& density,Visit visit)
{
    const int pitch=density.gridPitch;
    if (!pitch) return;
    for (int axis : {0,1}) {
        // Stagger the two families by half a pitch at the diagonal edge.
        const int start=axis ? pitch : pitch/2;
        for (int t=start; t<domain.Extent(); t+=pitch) {
            const auto [first,last]=domain.AxisRange(t);
            if (first>last) continue;
            const bool highway=((t-start)/pitch)%2!=0;
            if (!(highway ? density.Highways() : density.Trails())) continue;
            visit(axis,t,first,last,highway ? CliffRules::Highway() : CliffRules::Trail());
        }
    }
}
int ChannelAt(Point p,const MapDomain& map,const CurveRegionValues& wet,const WaterPlan& water)
{
    if (!map.Contains(p)) return 0;
    const int id=wet[map.Index(p)];
    if (!id) return 0;
    const auto& body=water.regions[id-1];
    return body.bankWidths.empty() || Covers(body.lakeBasins,p) || Covers(body.seaBasins,p) ? 0 : id;
}

// Decide on original guide intersections, before either structure
// selection or road cuts. An interval crossing a basin between two
// dry nodes remains a complete link, including its water crossings.
struct AxisLine {
    std::span<const Point> guide;
    bool highway;
    std::size_t source;
    std::map<int,int> contacts{};
    int Axis() const { return guide.front().x!=guide.back().x; }
    void Declare(FixedSpace& space,const MapDomain& domain,const CurveRegionValues& wet,
        const CliffRules& rules,int station) const {
        const auto step=Direction[Axis()^2],p=guide[station];
        if (BridgeSpan::DeclareCrossing(space,domain,wet,p,step)) return;
        const auto& profile=highway ? CliffRules::Highway() : CliffRules::Trail();
        for (auto offset : rules.CrossSection(profile.family,step))
            if (domain.Contains(p+offset)) space.Occupy(p+offset);
    }
};

// Test only the shared fall line and its two banks. A side lane
// consuming part of the lip need not lose a link if a native mouth
// still fits on a continuous part of the original line.
std::optional<int> CoveredDrop(const AxisLine& line,int first,int last,const MapDomain& map,
    const CurveRegionValues& wet,const CliffRules& rules,std::span<const RimEdge> lip)
{
    if (lip.empty()) return {};
    const auto start=line.guide[first],step=line.guide[first+1]-start;
    const auto hit=[&](Point p) {
        const auto offset=p-start;
        const int at=first+step.x*offset.x+step.y*offset.y;
        if (at<first || at>last) return -1;
        FixedSpace row;
        line.Declare(row,map,wet,rules,at);
        return row.body.contains(p) ? at : -1;
    };
    const auto origin=*std::ranges::min_element(lip,{},[](auto e){return e.high.x+e.high.y;});
    const auto along=origin.outward%2 ? Point{0,1} : Point{1,0};
    int width=0,room=0;
    std::optional<int> contact;
    auto p=origin.high-along;
    for (int i=-1; i<=int(lip.size()); ++i,p=p+along) {
        const int at=std::max(hit(p),hit(p+Direction[origin.outward]));
        if (at<0) room=std::max(room,++width);
        else {
            width=0;
            if (i>=0 && i<int(lip.size())) contact=at;
        }
    }
    if (contact) for (const auto& shape : rules.Waterfalls())
        if (shape.direction==origin.outward && shape.width<=room) return {};
    return contact;
}

struct WaterContact {
    Point at,sample;
    int owner;
    bool river;
    std::array<int,2> line;
    std::set<Point> footprint;
    int through=-1;
};

using JunctionFootprint=std::function<std::set<Point>(std::size_t,std::size_t,Point,int)>;

// If the actual mouth and its bank consume the complete crossing,
// the two axes compete for that water even with a dry centre.
Point CrossingSample(Point at,const std::set<Point>& footprint,const auto& waterAt,
    const HeightField& map,const WaterPlan& water)
{
    for (auto step : Direction) {
        Point p=at+step;
        while (footprint.contains(p) && !waterAt(p)) p=p+step;
        if (!footprint.contains(p)) continue;
        const auto first=p;
        while (footprint.contains(p) && waterAt(p)) p=p+step;
        // From a raised bank the abutment occupies the rows before
        // the first overlay. Descending to a low bridge takes more.
        if (map.Level(at)>water.regions[waterAt(first)-1].level)
            for (int j=0; j<BridgeSpan::HeadDepth && waterAt(p); ++j) p=p+step;
        if (!waterAt(p)) return first;
    }
    return at;
}

struct GridLink {
    int line;
    CurveCut cut;
    int width=0,preferred=0;
    std::vector<int> crossings{};
};

// An open deck must still attach to a complete bank. Use the
// physical outlet and the last row of the actual mouth.
bool OpenBankFits(std::span<const Point> guide,int end,int junction,const WaterContact& site,
    const MapDomain& map,const auto& waterAt,int& landing)
{
    const int sign=end>junction ? 1 : -1;
    while (end!=junction && !map.Contains(guide[end])) end-=sign;
    if (!waterAt(guide[end])) return true;
    landing=junction;
    while (landing!=end && site.footprint.contains(guide[landing+sign])) landing+=sign;
    if (landing==end) return false;
    const auto d=guide[landing+sign]-guide[landing];
    return std::abs(end-landing)>BridgeSpan::HeadDepth || BridgeSpan::LowBankFits(map,guide[landing],d);
}

std::set<const GridLink*> SelectGridArms(std::span<const AxisLine> axes,std::span<const GridLink> links,
    std::span<WaterContact> sites,const HeightField& map,const CurveRegionValues& wet,
    const WaterPlan& water,const JunctionFootprint& landing)
{
    const auto waterAt=[&](Point p){return map.Contains(p) ? wet[map.Index(p)] : 0;};
    std::vector<std::set<const GridLink*>> incident(sites.size());
    const auto ends=[&](const GridLink& link,const auto& visit) {
        const auto& contacts=axes[link.line].contacts;
        for (const int end : {link.cut.first,link.cut.last})
            if (auto it=contacts.find(end);it!=contacts.end()) visit(it->second);
    };
    std::set<const GridLink*> retained;
    for (const auto& link : links) {
        if (std::ranges::any_of(link.crossings,[&](int id){return sites[id].through>=0;})) continue;
        for (int id : link.crossings) sites[id].through=axes[link.line].Axis();
        retained.insert(&link);
        ends(link,[&](int id){incident[id].insert(&link);});
    }
    // A lost arm changes the native junction and therefore the length
    // of the crossing it consumes. Follow only the affected endpoints.
    // Each site can lose its third arm just once.
    std::set<int> branches;
    if (landing) for (int id=0; id<int(sites.size()); ++id)
        if (incident[id].size()==3) branches.insert(id);
    while (!branches.empty()) {
        const auto id=*branches.begin();
        branches.erase(branches.begin());
        auto& site=sites[id];
        const auto arms=incident[id];
        if (arms.size()!=3) continue;
        const int trunk=std::ranges::count(arms,site.line[1],&GridLink::line)==2;
        const auto& main=axes[site.line[trunk]];
        const auto& side=axes[site.line[1-trunk]];
        const auto* arm=*std::ranges::find(arms,site.line[1-trunk],&GridLink::line);
        const auto sign=side.guide[arm->cut.first]==site.at ? 1 : -1;
        auto footprint=landing(main.source,side.source,site.at,sign);
        const auto sample=CrossingSample(site.at,footprint,waterAt,map,water);
        if (sample==site.at) continue;
        // Keep the original decision witness unless this contact has
        // actually acquired a different crossing in the retained graph.
        site.footprint=std::move(footprint);
        site.sample=sample;
        site.owner=waterAt(sample);
        site.river=ChannelAt(site.sample,map,wet,water)!=0;
        if (site.river) site.through=trunk;
        // A water contact cannot terminate an axis. Remove a whole
        // link up to the next dry vertex, even across other wet sites.
        std::vector<const GridLink*> remove{arm};
        if (!site.river) remove.assign(arms.begin(),arms.end());
        while (!remove.empty()) {
            const auto* lost=remove.back();
            remove.pop_back();
            if (!retained.erase(lost)) continue;
            for (int k : lost->crossings) sites[k].through=-1;
            ends(*lost,[&](int k) {
                incident[k].erase(lost);
                if (incident[k].size()==3) branches.insert(k);
                if (sites[k].through==axes[lost->line].Axis()) {
                    sites[k].through=-1;
                    remove.insert(remove.end(),incident[k].begin(),incident[k].end());
                }
            });
        }
    }
    return retained;
}

std::vector<std::vector<CurveCut>> SelectLinks(std::span<AxisLine> axes,const HeightField& map,
    const CurveRegionValues& wet,const WaterPlan& water,const CliffRules& rules,
    const std::filesystem::path& directory={},
    std::set<Point>* through=nullptr,const JunctionFootprint& landing={})
{
    const auto waterAt=[&](Point p){return map.Contains(p) ? wet[map.Index(p)] : 0;};
    std::vector<WaterContact> sites;
    for (int i=0; i<int(axes.size()); ++i) for (int j=0; j<i; ++j) {
        if (axes[i].Axis()==axes[j].Axis()) continue;
        const int a=axes[i].Axis() ? j : i,b=axes[i].Axis() ? i : j;
        const auto u=axes[a].guide,v=axes[b].guide;
        const Point at{u.front().x,v.front().y};
        if (!map.Contains(at)) continue;
        const auto x=std::ranges::find(u,at),y=std::ranges::find(v,at);
        if (x==u.end() || y==v.end() || x==u.begin() || y==v.begin() || x+1==u.end() || y+1==v.end()) continue;
        const int key=int(sites.size());
        axes[a].contacts.emplace(int(x-u.begin()),key);
        axes[b].contacts.emplace(int(y-v.begin()),key);
        std::set<Point> footprint;
        if (!waterAt(at) && landing) footprint=landing(axes[a].source,axes[b].source,at,0);
        const auto sample=CrossingSample(at,footprint,waterAt,map,water);
        sites.push_back({at,sample,waterAt(sample),ChannelAt(sample,map,wet,water)!=0,{a,b},std::move(footprint)});
    }

    std::ofstream declined;
    if (!directory.empty()) {
        declined.open(directory/"declined-links.tsv");
        declined<<"original\tfirst\tlast\treason\tstation\n";
    }
    std::vector<std::vector<RimEdge>> drops;
    for (auto [upper,lower] : water.drops) drops.push_back(water.DropLine(upper,lower));
    // Decide a whole link between two dry nodes at once. A bridge
    // cannot change levels partway across an uninterrupted channel.
    std::vector<GridLink> links;
    for (int i=0; i<int(axes.size()); ++i) {
        const auto& line=axes[i];
        const auto guide=line.guide;
        const int end=int(guide.size())-1;
        GridLink link{i,{0,0}};
        const auto finish=[&](int last) {
            link.cut.last=last;
            const int start=link.cut.first;
            if (start==last || std::ranges::any_of(link.crossings,[&](int id){return !sites[id].river;})) return;
            const auto refuse=[&](const char* reason,int at) {
                if (declined.is_open()) declined<<line.source<<'\t'<<start<<'\t'<<last<<'\t'<<reason<<'\t'<<at<<'\n';
            };
            int prev=0;
            for (int j=start; j<=last; ++j) {
                const int owner=waterAt(guide[j]);
                if (prev && owner && water.regions[prev-1].level!=water.regions[owner-1].level)
                    return refuse("drop",j);
                prev=owner;
            }
            for (const auto& lip : drops)
                if (auto at=CoveredDrop(line,start,last,map,wet,rules,lip)) return refuse("drop-lane",*at);
            if (landing && ((start==0)!=(last==end))) {
                const int at=start ? start : last;
                int seat;
                if (!OpenBankFits(guide,start ? end : 0,at,sites[line.contacts.at(at)],map,waterAt,seat))
                    return refuse("outlet",seat);
            }
            links.push_back(std::move(link));
        };
        for (const auto& [station,id] : line.contacts) {
            const auto& node=sites[id];
            if (!node.owner) {
                finish(station);
                link={i,{station,station}};
                continue;
            }
            link.crossings.push_back(id);
            if (line.highway && !axes[node.line[1-line.Axis()]].highway) ++link.preferred;
            if (node.river) for (int sign : {-1,1})
                for (int j=station+sign; j>=0 && j<int(guide.size())
                    && ChannelAt(guide[j],map,wet,water)==node.owner; j+=sign) ++link.width;
        }
        finish(end);
    }
    // The uninterrupted highway wins. Among its peers prefer the
    // link that serves more mixed contacts, then the shorter crossing.
    std::ranges::stable_sort(links,{},[&](const GridLink& link) {
        const auto& line=axes[link.line];
        return std::tuple{!line.highway,-link.preferred,link.width,line.Axis()};
    });
    const auto retained=SelectGridArms(axes,links,sites,map,wet,water,landing);
    std::vector<std::vector<CurveCut>> result(axes.size());
    for (const auto* link : retained) result[link->line].push_back(link->cut);
    for (auto& pieces : result) {
        std::ranges::sort(pieces,{},&CurveCut::first);
        std::size_t size=0;
        for (auto cut : pieces) {
            if (size && pieces[size-1].last==cut.first) pieces[size-1].last=cut.last;
            else pieces[size++]=cut;
        }
        pieces.resize(size);
    }
    std::ofstream log,claims;
    if (!directory.empty()) {
        log.open(directory/"water-nodes.tsv");
        log<<"x\ty\towner\twater\ty-axis\tx-axis\tkept\tsample-x\tsample-y\n";
        claims.open(directory/"requested-mouths.tsv");
        claims<<"x\ty\tcell-x\tcell-y\n";
    }
    for (const auto& site : sites) {
        if (through && site.through>=0) through->insert(site.at);
        if (!log.is_open()) continue;
        log<<site.at.x<<'\t'<<site.at.y<<'\t'<<site.owner<<'\t'
            <<(!site.owner ? "dry" : site.river ? "river" : "basin")<<'\t'<<axes[site.line[0]].source<<'\t'<<axes[site.line[1]].source
            <<'\t'<<(!site.owner ? "both" : site.through<0 ? "none" : site.through ? "x" : "y")
            <<'\t'<<site.sample.x<<'\t'<<site.sample.y<<'\n';
        for (auto p : site.footprint)
            claims<<site.at.x<<'\t'<<site.at.y<<'\t'<<p.x<<'\t'<<p.y<<'\n';
    }
    return result;
}

}

std::set<Point> PathGraph::RetainGridLinks(const HeightField& domain,const CurveRegionValues& wet,const WaterPlan& water,
    const CliffRules& rules,const std::filesystem::path& directory)
{
    std::set<Point> through;
    std::vector<AxisLine> axes;
    for (const auto& [id,link] : districts_) if (link.straight) {
        const auto& path=Part(id);
        axes.push_back({path.Guide(),path.Profile().family==BoundaryFamily::Highway,id});
    }
    if (axes.size()>=2 && !water.regions.empty()) {
        const auto landing=[&](std::size_t i,std::size_t j,Point at,int sign) {
            if (sign) return BranchFootprint(domain,rules,i,j,at,sign);
            auto site=ContactOf(Part(i),Part(j),rules.PathFixtures());
            return site ? std::move(site->footprint) : std::set<Point>{};
        };
        const auto cuts=SelectLinks(axes,domain,wet,water,rules,directory,&through,landing);
        std::map<std::size_t,std::vector<CurveCut>> changes;
        for (std::size_t i=0; i<axes.size(); ++i) {
            const auto& pieces=cuts[i];
            if (pieces.size()!=1 || pieces.front().first || pieces.front().last+1!=int(axes[i].guide.size()))
                changes.emplace(axes[i].source,pieces);
        }
        if (!changes.empty()) RetainLinks(domain,rules,changes,directory);
    }
    return through;
}

FixedSpace FixedAxisSpace(const HeightField& domain,const PathDensity& density,const CliffRules& rules,
    const WaterPlan& water,std::optional<int> outward)
{
    FixedSpace space;
    if (!density.gridPitch || water.regions.empty()) return space;
    const auto wet=DescribeWaterOwners(domain,water);
    std::vector<std::vector<Point>> guides;
    std::vector<AxisLine> axes;
    VisitGridAxes(domain,density,[&](int axis,int t,int first,int last,const PathProfile& profile) {
        auto& line=guides.emplace_back();
        for (int i=first; i<=last; ++i) line.push_back(axis ? Point{i,t} : Point{t,i});
        axes.push_back({line,profile.family==BoundaryFamily::Highway,axes.size()});
    });
    const auto links=SelectLinks(axes,domain,wet,water,rules);
    for (std::size_t k=0; k<axes.size(); ++k) {
        const int axis=axes[k].Axis();
        const auto& profile=axes[k].highway ? CliffRules::Highway() : CliffRules::Trail();
        // A transverse wall moves along the axis. Its approach is the
        // lateral projection of the actual grade, independent of where
        // the wall is seated. No longitudinal interval is locked.
        std::set<int> across;
        if (outward && (*outward&1)==axis) {
            const auto& shape=rules.PathRamp(profile.family,*outward);
            for (const auto& frame : shape.frames) {
                const auto offset=frame.offset-shape.upperLanding;
                across.insert(axis ? offset.y : offset.x);
            }
        }
        for (auto piece : links[k]) for (int i=piece.first; i<=piece.last; ++i) {
            const auto p=axes[k].guide[i];
            for (auto u : across) {
                const auto q=p+(axis ? Point{0,u} : Point{u,0});
                if (domain.Contains(q)) space.Occupy(q);
            }
            axes[k].Declare(space,domain,wet,rules,i);
        }
    }
    return space;
}

// Partition the actual diamond around its center. Each demand projects a
// sector's center to both boundaries along its main axis. No surface, native
// pieces, or candidate chain is available here.
void AddDistrictDemands(const MapDomain& domain,PathDensity density,std::uint32_t seed,
    std::vector<PathDemand>& demands)
{
    if (!density.Highways() && !density.Trails() && !density.walking) return;
    // A crossing serves two sides. Without players, use the four map sides.
    const int pairs=density.players ? (density.players+1)/2 : 2;
    const int count=pairs*2;
    std::vector<Sector> sectors(count);
    const auto angle=CoordinateHash(domain.Width(),domain.Height(),seed)*0x1p-32;
    const double center=domain.Extent()/2.+.25;
    for (int y=0; y<domain.Extent(); ++y) for (int x=0; x<domain.Extent(); ++x) {
        if (!domain.Contains({x,y})) continue;
        const double pos=std::atan2(y-center,x-center)/(2*std::numbers::pi)-angle;
        const int index=int(std::floor(pos*count));
        sectors[(index%count+count)%count].Include({x,y});
    }
    // The transverse coordinate belongs to the whole through route.
    // Project both materials together before deriving their two exits.
    // Survey rays and explicitly supplied terminals have no movable axis.
    constexpr int minimumSpacing=10;
    const auto first=demands.size();
    const auto request=[&](int offset,int amount,const PathProfile& profile,bool walking=false) {
        for (int i=0; i*100<pairs*amount; ++i) {
            const int source=offset+i;
            const auto& area=sectors[source];
            const auto p=area.Center();
            const double dx=p.x-center,dy=p.y-center;
            const int outward=std::abs(dx)>std::abs(dy) ? (dx>0 ? 1 : 3) : (dy>0 ? 2 : 0);
            DistrictLink link{source,count,area.cells,p};
            link.ends[0].facing=outward;
            demands.push_back({link,profile,walking});
        }
    };
    if (density.gridPitch) {
        std::vector<std::pair<DistrictLink,PathProfile>> rays;
        VisitGridAxes(domain,density,[&](int axis,int t,int low,int high,PathProfile profile) {
            const int mid=(low+high+1)/2;
            DistrictLink link{int(rays.size()),0,high-low+1,axis ? Point{mid,t} : Point{t,mid}};
            link.ends[0].facing=axis;
            link.straight=true;
            profile.fit=GuideFit::Follow;
            rays.emplace_back(link,profile);
        });
        for (auto family : {BoundaryFamily::Highway,BoundaryFamily::Trail}) for (auto [ray,profile] : rays) {
            if (profile.family!=family) continue;
            ray.count=int(rays.size());
            demands.push_back({ray,profile});
        }
        request(0,density.walking,CliffRules::Trail(),true);
    } else {
        request(0,density.Highways(),CliffRules::Highway());
        request(0,density.walking,CliffRules::Trail(),true);
        request(pairs,density.Trails(),CliffRules::Trail());
    }
    const auto automatic=std::span(demands).subspan(first);
    for (int axis : {0,1}) {
        std::vector<DistrictLink*> parallel;
        for (auto& demand : automatic) {
            auto& link=std::get<DistrictLink>(demand.source);
            if (!link.straight && !demand.access && (link.ends[0].facing&1)==axis) parallel.push_back(&link);
        }
        const auto coordinate=[&](DistrictLink* link) -> int& {
            return axis ? link->center.y : link->center.x;
        };
        std::ranges::stable_sort(parallel,{},coordinate);
        std::vector<CurveCut> positions;
        for (auto* link : parallel) positions.push_back({coordinate(link),coordinate(link)+minimumSpacing});
        SeparateCurveIntervals(positions,domain.Extent()+minimumSpacing,[&](std::size_t i,CurveCut cut) {
            auto p=parallel[i]->center;
            (axis ? p.y : p.x)=cut.first;
            return domain.Contains(p);
        });
        for (std::size_t i=0; i<parallel.size(); ++i) coordinate(parallel[i])=positions[i].first;
    }
    for (auto& demand : automatic) {
        auto& link=std::get<DistrictLink>(demand.source);
        for (int k=0; k<2; ++k) {
            const auto facing=link.ends[0].facing^(k*2);
            const auto end=PathEnd::ToBoundary(domain,link.center,facing,demand.profile.lanes);
            link.ends[k]={end.terminal,facing,CliffPort::Center};
        }
    }
}

std::vector<Point> PathGraph::ShiftLeg(std::span<const Point> b,int start,int finish,Point from,Point to)
{
    std::vector<Point> edited(b.begin(),b.begin()+start);
    const auto append=[&](Point p,int) { edited.push_back(p); };
    if (start) VisitGridLegs(b[start],from,true,append);
    VisitGridLegs(from,to,true,append);
    if (finish+1<int(b.size())) {
        VisitGridLegs(to,b[finish],true,append);
        edited.insert(edited.end(),b.begin()+finish,b.end());
    } else edited.push_back(to);
    return edited;
}

namespace
{
struct RiverReach {
    int first,last,owner,width;
    int Length() const { return last-first+1; }
};

// RiverCourse records the two opposite banks of each section together.
// Measure normal to that course, including on a tributary or a bend.
// Lake and sea lobes keep their own bridge rules after water bodies merge.
std::vector<RiverReach> AlongRiver(std::span<const Point> line,const MapDomain& map,
    const CurveRegionValues& wet,const WaterPlan& water)
{
    std::vector<RiverReach> runs;
    for (int i=0; i<int(line.size());) {
        const int start=i,id=ChannelAt(line[i++],map,wet,water);
        if (!id) continue;
        while (i<int(line.size()) && ChannelAt(line[i],map,wet,water)==id) ++i;
        const auto center=line[start]+line[i-1];
        const auto& banks=water.regions[id-1].bankWidths;
        int best=std::numeric_limits<int>::max(),width=0;
        for (std::size_t n=1; n<banks.size(); n+=2) {
            const auto d=banks[n-1].at+banks[n].at-center;
            const int distance=d.x*d.x+d.y*d.y;
            if (distance<best) { best=distance; width=banks[n].width; }
        }
        if (width && i-start>=2*width) runs.push_back({start,i-1,id,width});
    }
    return runs;
}
// The same occupied cells constrain both the original leg and its
// translation. A low bridge is three lanes even on a trail. At a wet
// cliff use the native head, including its two cliff sockets.
std::vector<RiverReach> TransitionContacts(const PathCurve& path,std::span<const Point> line,
    const HeightField& map,const CurveRegionValues& wet,const WaterPlan& water,const CliffRules& rules)
{
    std::vector<RiverReach> runs;
    if (water.junctionOwner.empty()) return runs;
    const auto reserved=[&](Point p) { return water.junctionOwner.contains(p); };
    const auto flooded=[&](Point p){return map.Contains(p) && wet[map.Index(p)];};
    for (int i=1; i<int(line.size()); ++i) {
        const auto a=line[i-1],b=line[i],step=b-a;
        if (!map.Contains(a) || !map.Contains(b)) continue;
        bool conflict=false;
        const auto claim=[&](Point p){ conflict|=reserved(p); };
        const bool crossing=flooded(a) || flooded(b);
        for (auto p : {a,b}) VisitCrossSection(p,step,crossing ? 3 : path.Profile().lanes,claim);
        if (map.Level(a)!=map.Level(b)) {
            const bool down=map.Level(a)>map.Level(b);
            // The first low row of a wet valley can be dry. Both ends
            // of the same reach still need their complete head frames.
            bool waterReach=crossing;
            for (int j=down ? i : i-1; !waterReach && j>=0 && j<int(line.size())
                && map.Contains(line[j]) && map.Level(line[j])==map.Level(down ? b : a); j+=down ? 1 : -1)
                waterReach=flooded(line[j]);
            const auto out=down ? step : Point{}-step;
            const auto dir=std::ranges::find(Direction,out);
            if (waterReach && dir!=Direction.end()) {
                const RimEdge bank{down ? a : b,int(dir-Direction.begin())};
                if (const auto head=BridgeSpan::HeadAt(rules,bank,map.Level(bank.Low()),
                    path.Profile().family==BoundaryFamily::Highway,flooded(bank.Low()))) {
                    FixedSpace space;
                    BridgeSpan::ReserveHead(space,bank,*head);
                    conflict|=TransitionConflict(water,space).has_value();
                }
            }
        }
        if (!conflict) continue;
        if (!runs.empty() && runs.back().last>=i-1) runs.back().last=i;
        else runs.push_back({i-1,i,0,0});
    }
    return runs;
}

// Relative positions of a straight axis between two parallel lips. When
// the shelf is too narrow, centre the section instead of excluding it.
struct LateralRoom {
    int first,last;
    int Preferred() const {
        return first>last ? (first+last)/2 : std::clamp(0,first,last);
    }
};

// Project all contact requests onto one straight ray. Same-side requests
// share the largest displacement. Opposing lips centre the ray between
// the two limiting positions, without charging for terrain crossings.
struct Displacement {
    int low=0,high=0,count=0;
    void Include(int n) {
        if (!n) return;
        low=std::min(low,n);
        high=std::max(high,n);
        ++count;
    }
    int Preferred() const { return low && high ? (low+high)/2 : low+high; }
};

// Look across the guide, never ahead along the route. A perpendicular
// crossing alone therefore does not displace the line.
struct LateralSection {
    const HeightField& map;
    const CurveRegionValues& wet;
    Point axis;

    int Lateral(Point p) const { return axis.x ? p.y : p.x; }
    Point Shift(int n) const { return axis.x ? Point{0,n} : Point{n,0}; }
    bool Dry(Point p) const { return map.Contains(p) && (wet.empty() || !wet[map.Index(p)]); }
    bool Same(Point p,Point q) const { return Dry(q) && map.Level(q)==map.Level(p); }

    LateralRoom Room(Point p,int lo,int hi) const {
        int a=0,b=0;
        while (Same(p,p+Shift(a-1))) --a;
        while (Same(p,p+Shift(b+1))) ++b;
        return {a-lo,b-hi};
    }
    LateralRoom Envelope(Point p,const auto& cells) const {
        LateralRoom extent{};
        for (auto q : cells) VisitClearanceVicinity(map,q,[&](Point r) {
            const int t=Lateral(r-p);
            extent.first=std::min(extent.first,t);
            extent.last=std::max(extent.last,t);
        });
        return extent;
    }
    Displacement Parallel(std::span<const Point> guide,int lanes,Point offset={}) const {
        Displacement result;
        const auto origin=guide[guide.size()/2]+offset;
        std::vector<Point> strip;
        VisitCrossSection(origin,axis,lanes,[&](Point q){strip.push_back(q);});
        const auto [lo,hi]=Envelope(origin,strip);
        for (auto at : guide) {
            const auto p=at+offset;
            if (!Dry(p)) continue;
            const auto n=Room(p,lo,hi).Preferred();
            if (!n) continue;
            const auto edge=p+Shift(n>0 ? lo : hi);
            const auto along=[&](Point q) {
                return Same(p,q) && map.Contains(q+(edge-p)) && !Same(p,q+(edge-p));
            };
            if (map.Contains(edge) && !Same(p,edge) && (along(p-axis) || along(p+axis))) result.Include(n);
        }
        return result;
    }
};
}

// Translate free district rays while both outlets are still negotiable.
// A footprint supplies a preferred displacement only. No crossing, grade
// or bank is assigned, and an unsatisfied request leaves the ray usable.
void PathGraph::CenterDistricts(const HeightField& map,const CurveRegionValues& wet,const WaterPlan& water,
    const CliffRules& rules,const std::filesystem::path& directory)
{
    if (districts_.empty()) return;
    std::ofstream log;
    if (!directory.empty()) {
        log.open(directory/"district-shifts.tsv");
        log<<"section\tx\ty\tdx\tdy\tparallel\tcontacts\tpreferred\n";
    }
    std::vector<std::size_t> order;
    for (const auto& [id,link] : districts_) order.push_back(id);
    std::ranges::stable_sort(order,std::greater<>(),[&](auto i){ return Part(i).Profile().lanes; });
    for (auto id : order) {
        auto& path=Part(id);
        const auto guide=path.Guide();
        const auto axis=GridStep(path.Entry().facing^2);
        const LateralSection section{map,wet,axis};
        const auto origin=districts_.at(id).center;
        const int start=section.Lateral(origin);
        LateralRoom limits{-start,map.Extent()-1-start};
        Displacement contacts;
        struct Site { Point p; int lo,hi,room; };
        std::vector<Site> sites;
        std::vector<int> neighbors;
        std::vector<ContactSpace> crossings;
        const auto parallel=section.Parallel(guide,path.Profile().lanes);
        for (const auto& other : sections_) {
            if (other.Id()==id) continue;
            if (!section.Lateral(GridStep(other.Entry().facing))) {
                const int gap=section.Lateral(other.Entry().cell)-start;
                neighbors.push_back(gap);
                const int width=(path.Profile().lanes+other.Profile().lanes)/2;
                if (gap>0) limits.last=std::min(limits.last,std::max(0,gap-width));
                if (gap<0) limits.first=std::max(limits.first,std::min(0,gap+width));
                continue;
            }
            auto m=ContactOf(path,other,rules.PathFixtures());
            if (!m || !map.Contains(m->at)) continue;
            const auto [lo,hi]=section.Envelope(m->at,m->footprint);
            auto p=m->at;
            crossings.push_back(std::move(*m));
            int offset=0;
            if (!section.Dry(p)) {
                // A river cannot carry a junction island. Only a bank
                // touching the contact can ask this axis for a translation.
                if (!ChannelAt(p,map,wet,water)) continue;
                int a=0,b=0;
                while (a>=lo && !section.Dry(p+section.Shift(a))) --a;
                while (b<=hi && !section.Dry(p+section.Shift(b))) ++b;
                if (a<lo && b>hi) continue;
                offset=b>hi || (a>=lo && -a<b) ? a : b;
                p=p+section.Shift(offset);
            }
            auto shelf=section.Room(p,lo,hi);
            if (!offset) sites.push_back({p,lo,hi,std::min({0,-shelf.first,shelf.last})});
            // A succession of narrow terraces is one ascent. If
            // neither approach fits on this shelf, follow its rising
            // edge to the first shelf wide enough for the same socket.
            // Levels strictly increase. An exposed summit leaves the
            // original contact free to move later with the local guide.
            if (!offset) {
                auto at=p;
                auto room=shelf;
                while (room.first>0 || room.last<0) {
                    const int left=room.first+lo-1,right=room.last+hi+1;
                    const bool narrow=room.first>room.last;
                    const auto higher=[&](int n) {
                        const auto q=at+section.Shift(n);
                        return section.Dry(q) && map.Level(q)>map.Level(at);
                    };
                    const bool a=(narrow || room.first>0) && higher(left);
                    const bool b=(narrow || room.last<0) && higher(right);
                    if (!a && !b) break;
                    at=at+section.Shift(a && (!b || -left<=right) ? left : right);
                    room=section.Room(at,lo,hi);
                    if (room.first<=room.last) {
                        offset=section.Lateral(at-p);
                        shelf=room;
                        break;
                    }
                }
            }
            const int target=offset+shelf.Preferred();
            contacts.Include(target);
        }
        // The original position is always available. A shift can also
        // reach a wider shelf on the far side of a lip. Protect contact
        // space on both sides instead of clamping to the original shelf.
        const int preferred=(contacts.count ? contacts : parallel).Preferred();
        std::array position{CurveCut{start+preferred,start+preferred}};
        SeparateCurveIntervals(position,map.Extent(),[&](std::size_t,CurveCut cut) {
            const int n=cut.first-start;
            if (!n) return true;
            if (n<limits.first || n>limits.last || !map.Contains(origin+section.Shift(n))) return false;
            if (n<std::min(0,preferred) || n>std::max(0,preferred)) return false;
            for (const auto& site : sites) {
                const auto p=site.p+section.Shift(n);
                if (!section.Dry(p)) return false;
                const auto here=section.Room(p,site.lo,site.hi);
                if (std::min(-here.first,here.last)<site.room) return false;
            }
            // Two potential forks need the entire cross section,
            // including approaches on the perpendicular route. The
            // original rays stay available if no common plane exists.
            for (int gap : neighbors) {
                const int to=gap-n;
                if (std::abs(to)>MergeDistance || std::abs(to)>=std::abs(gap)) continue;
                for (const auto& contact : crossings) {
                    const auto p=contact.at+section.Shift(n);
                    if (!section.Dry(p)) return false;
                    for (int i : {n,gap}) {
                        for (auto cell : contact.footprint) {
                            bool clear=true;
                            VisitClearanceVicinity(map,cell+section.Shift(i),[&](Point q){ clear&=section.Same(p,q); });
                            if (!clear) return false;
                        }
                    }
                }
            }
            return true;
        });
        const int delta=position.front().first-start;
        const auto move=section.Shift(delta);
        const auto center=origin+move;
        if (log.is_open()) log<<id<<'\t'<<origin.x<<'\t'<<origin.y<<'\t'<<move.x<<'\t'<<move.y<<'\t'
            <<parallel.count<<'\t'<<contacts.count<<'\t'<<preferred<<'\n';
        if (move==Point{}) continue;
        for (int k : {0,1}) path.ends_[k]=PathEnd::ToBoundary(map,center,path.Ends()[k].socket.facing,path.Profile().lanes);
        path.guide_=PathCurve::OpenGuide(path.Entry(),path.Exit());
        path.level_=map.Level(path.Ends()[0].terminal);
        path.finishLevel_=map.Level(path.Ends()[1].terminal);
    }
    if (!directory.empty()) Save(map,directory,"inland-");
}

// The bend and its first seam rows form a single footprint for both
// compulsory dry turns and preferred open ground.
static void VisitTurn(const PathCurve& path,const CliffRules& rules,Point p,Point u,Point v,
    const std::function<void(Point)>& visit)
{
    path.VisitFootprint(rules,visit,std::array{p+u,p,p+v});
    for (auto ray : {u,v}) {
        const int run=rules.TurnReach(path.Profile().family,ray,ray==u ? v : u);
        auto at=p;
        for (int i=0; i<=run; ++i) {
            at=at+ray;
            VisitCrossSection(at,ray,path.Profile().lanes,visit);
        }
    }
}
// Only a preference for the existing interval projection. Keep the
// actual cut domain unchanged if the two approaches have no open site.
PathGraph::BendSpace::BendSpace(const HeightField& ground,const CurveRegionValues& water,
    const CliffRules& catalog,std::span<const PathCurve> routes) : map(ground),wet(water),rules(catalog)
{
    Refresh(routes);
}

void PathGraph::BendSpace::Refresh(std::span<const PathCurve> routes)
{
    near.clear();
    for (const auto& path : routes) path.VisitFootprint(rules,[&](Point p) {
        auto [it,added]=near.emplace(p,path.Id());
        if (!added && it->second!=path.Id()) it->second=std::numeric_limits<std::size_t>::max();
    });
}

void PathGraph::BendSpace::Aim(const PathCurve& line,Point shift,CurveCut reach,
    std::span<CurveCut> bends,bool join) const
{
    const auto guide=line.Guide();
    const Point across{(shift.x>0)-(shift.x<0),(shift.y>0)-(shift.y<0)};
    const auto open=[&](Point p,Point u,Point v) {
        if (!map.Contains(p) || (!wet.empty() && wet[map.Index(p)])) return false;
        bool clear=true;
        const auto check=[&](Point at) {
            if (!clear) return;
            if (!map.Contains(at)) { clear=false; return; }
            VisitClearanceVicinity(map,at,[&](Point q) {
                if (map.Level(q)!=map.Level(p) || (!wet.empty() && wet[map.Index(q)])) clear=false;
                if (auto it=near.find(q);it!=near.end() && it->second!=line.Id()) clear=false;
            });
        };
        VisitTurn(line,rules,p,u,v,check);
        return clear;
    };
    for (int k : {0,1}) {
        const int step=k ? 1 : -1;
        // Prefer the first open site on the adjoining terrace. Do not
        // extend a detour over another rim just to find a wider turn.
        std::optional<int> level;
        bool outer=false;
        for (int i=bends[k].first; i>reach.first && i<reach.last; i+=step) {
            const auto p=guide[i],u=guide[i+step]-p;
            if (!map.Contains(p+shift)) break;
            if (!map.Contains(p) || (!wet.empty() && wet[map.Index(p)])) {
                if (level) break;
                continue;
            }
            if (level && *level!=map.Level(p)) break;
            level=map.Level(p);
            if (!open(p,u,across)) continue;
            if (!outer) bends[k]={i,i};
            outer=true;
            if (join || open(p+shift,Point{}-u,Point{}-across)) {
                bends[k]={i,i};
                break;
            }
        }
    }
}



// Shift a straight district leg before spans are committed. Project
// the departure and the return with the same interval editor
// used by junction projections. Shared legs are cut by PlanLinks.
void PathGraph::DivertRivers(const HeightField& domain,const CurveRegionValues& wet,const WaterPlan& water,
    const CliffRules& rules,const std::filesystem::path& directory)
{
    if (wet.empty()) return;
    BendSpace space(domain,wet,rules,Sections());
    std::ofstream trace;
    if (!directory.empty()) {
        trace.open(directory/"river-turns.tsv");
        trace<<"section\towner\tfrom-x\tfrom-y\tto-x\tto-y\tlength\twidth\tstart-x\tstart-y\tfinish-x\tfinish-y\tdx\tdy\tresult\n";
    }
    const auto dry=[&](Point p) {
        return domain.Contains(p) && !wet[domain.Index(p)] && !water.junctionOwner.contains(p);
    };
    for (const auto& [id,goal] : districts_) {
        auto& path=Part(id);
        auto runs=AlongRiver(path.Guide(),domain,wet,water);
        const auto occupied=TransitionContacts(path,path.Guide(),domain,wet,water,rules);
        runs.insert(runs.end(),occupied.begin(),occupied.end());
        std::ranges::sort(runs,{},&RiverReach::first);
        if (runs.empty()) continue;
        // Work from the end so all earlier station numbers stay valid.
        const auto family=path.Profile().family;
        int past=int(path.Guide().size())-1;
        for (int j=int(runs.size()); j>0;) {
            const int end=j;
            const auto line=path.Guide();
            const auto axis=line[1]-line.front();
            const auto side=Point{axis.y,axis.x};
            const auto corner=[&](Point p,Point u,Point v) {
                bool fits=true;
                VisitTurn(path,rules,p,u,v,[&](Point q) { if (!dry(q)) fits=false; });
                return fits;
            };
            int last=runs[--j].last;
            // A pair of occupied intervals with no dry corner between
            // them belongs to one translation, regardless of the owner.
            const auto separate=[&](int a,int b) {
                bool returned=false;
                for (int i=a+1; i<b; ++i) {
                    for (auto v : {side,Point{}-side}) {
                        if (returned && corner(line[i],Point{}-axis,v)) return true;
                        if (corner(line[i],axis,v)) returned=true;
                    }
                }
                return false;
            };
            while (j && ((runs[j].owner && runs[j-1].owner==runs[j].owner)
                || !separate(runs[j-1].last,runs[j].first))) {
                --j;
                last=std::max(last,runs[j].last);
            }
            const int first=runs[j].first;
            const int begin=j ? runs[j-1].last+1 : 0;
            const auto report=[&](int a,int b,Point shift,const char* status) {
                if (!trace.is_open()) return;
                for (const auto& run : std::span(runs).subspan(j,end-j)) {
                    const auto p=line[run.first],q=line[run.last];
                    trace<<id<<'\t'<<run.owner<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<q.x<<'\t'<<q.y<<'\t'
                        <<run.Length()<<'\t'<<run.width<<'\t'<<line[a].x<<'\t'<<line[a].y<<'\t'
                        <<line[b].x<<'\t'<<line[b].y<<'\t'<<shift.x<<'\t'<<shift.y<<'\t'<<status<<std::endl;
                }
            };
            // Each side can have different native turn offsets.
            std::array<std::array<std::set<int>,2>,2> departures;
            for (int sign : {0,1}) for (int k : {0,1}) {
                const auto u=k ? axis : Point{}-axis;
                const auto v=sign ? side : Point{}-side;
                const int outer=rules.TurnReach(family,u,v);
                const int inner=rules.TurnReach(family,Point{}-u,Point{}-v);
                const int low=k ? last+inner : begin+outer;
                const int high=k ? past-outer : first-inner;
                for (int i=low+1; i<high; ++i)
                    if (corner(line[i],u,v)) departures[sign][k].insert(i);
            }
            struct Translation {
                int a,b;
                PathEnd left,right;
                bool repeated,across,crowded;
            };
            std::map<int,Translation> cuts;
            // The two transverse arms also belong to the guide. A
            // right-angle crossing can avoid a second entry into the
            // same river on the displaced longitudinal leg.
            const auto group=std::span(runs).subspan(j,end-j);
            const auto river=std::ranges::find_if(group,[](const RiverReach& r){return r.owner!=0;});
            std::array<std::optional<int>,2> acrossRiver;
            std::optional<int> openCrossing;
            const int origin=side.x ? line[first].x : line[first].y;
            std::array target{CurveCut{origin,origin}};
            std::vector<Point> arm;
            const auto available=[&](std::size_t,CurveCut position) {
                const int offset=position.first-origin;
                if (!offset) return false;
                const auto v=offset>0 ? side : Point{}-side;
                const Point shift{offset*side.x,offset*side.y};
                std::array bends{CurveCut{first-1,first-1},CurveCut{last+1,last+1}};
                space.Aim(path,shift,{begin,past},bends);
                if (!TrySeparateCurveIntervals(bends,int(line.size()),[&](std::size_t k,CurveCut cut) {
                    const int i=cut.first;
                    const auto& exits=departures[offset>0][k];
                    const auto u=k ? axis : Point{}-axis;
                    // A free district outlet can translate only if the
                    // original bank has no room to return to that outlet.
                    if (exits.empty())
                        return !path.Ends()[k].fixed && (k ? i==past && past+1==int(line.size()) : !i && !begin);
                    if (!exits.contains(i)) return false;
                    if (std::abs(offset)<=rules.TurnReach(family,v,u)+rules.TurnReach(family,Point{}-v,Point{}-u)) return false;
                    const auto turn=line[i]+shift;
                    if (!corner(turn,Point{}-u,Point{}-v)) return false;
                    // The bend determines its whole approach, not just
                    // the two corners. Restrict this interval before the
                    // common projection selects the departure and return.
                    arm.clear();
                    const auto append=[&](Point p,int) { arm.push_back(p); };
                    VisitGridLegs(line[i],turn,true,append);
                    if (!AlongRiver(arm,domain,wet,water).empty()) return false;
                    if (water.junctionOwner.empty()) return true;
                    const auto endOfArm=line[k ? last : first]+shift;
                    VisitGridLegs(turn,endOfArm,true,append);
                    arm.push_back(endOfArm);
                    return TransitionContacts(path,arm,domain,wet,water,rules).empty();
                })) return false;
                const int a=bends[0].first,b=bends[1].first;
                const bool left=a==0,right=b+1==int(line.size());
                const auto reference=line[left ? (right ? (a+b)/2 : b) : a]+shift;
                if (!domain.Contains(reference)) return false;
                const auto end=[&](int k) {
                    return PathEnd::ToBoundary(domain,reference,path.Ends()[k].socket.facing,path.Profile().lanes);
                };
                const auto start=left ? end(0) : path.Ends()[0];
                const auto finish=right ? end(1) : path.Ends()[1];
                const auto moved=ShiftLeg(line,a,b,left ? start.socket.cell : line[a]+shift,
                    right ? finish.socket.cell : line[b]+shift);
                const auto leg=std::span(moved).subspan(a,moved.size()-a-(line.size()-b)+1);
                if (!AlongRiver(leg,domain,wet,water).empty()
                    || !TransitionContacts(path,leg,domain,wet,water,rules).empty()) return false;
                int crossings=0;
                bool transverse=true;
                if (river!=group.end()) {
                    bool inside=false;
                    for (std::size_t i=0; i<leg.size(); ++i) {
                        const bool on=domain.Contains(leg[i]) && wet[domain.Index(leg[i])];
                        if (on && !inside) ++crossings;
                        if (on) {
                            // A distant lake or another branch is not
                            // a transverse crossing of this channel.
                            if (!i || ChannelAt(leg[i],domain,wet,water)!=river->owner) transverse=false;
                            else if (const auto step=leg[i]-leg[i-1]; step==axis || step==Point{}-axis)
                                transverse=false;
                        }
                        inside=on;
                    }
                    auto& across=acrossRiver[offset>0];
                    if (transverse && crossings==1 && (!across || std::abs(offset)<std::abs(*across)))
                        across=offset;
                }
                // A clear pair of corners may still sweep a new
                // junction across a shore or a second route. Inspect
                // the two transverse arms, not the length of the bridge.
                bool crowded=false;
                const auto contact=[&](Point p,int) {
                    if (crowded || !domain.Contains(p)) return;
                    const auto hit=space.near.find(p);
                    if (hit==space.near.end() || hit->second==id) return;
                    VisitClearanceVicinity(domain,p,[&](Point q) {
                        const auto other=space.near.find(q);
                        if (wet[domain.Index(q)] || domain.Level(q)!=domain.Level(p)
                            || (other!=space.near.end() && other->second!=id && other->second!=hit->second))
                            crowded=true;
                    });
                };
                if (!left) VisitGridLegs(line[a],line[a]+shift,true,contact);
                if (!right) VisitGridLegs(line[b],line[b]+shift,true,contact);
                if (!crowded && crossings==1 && (!openCrossing || std::abs(offset)<std::abs(*openCrossing)))
                    openCrossing=offset;
                cuts.emplace(offset,Translation{a,b,start,finish,crossings>1,transverse && crossings==1,crowded});
                return true;
            };
            if (!TrySeparateCurveIntervals(target,domain.Extent(),available)) {
                report(first,last,{},"blocked");
                const auto p=line[first];
                throw std::runtime_error((runs[j].owner ? "no river turn at (" : "no free turn around transition at (")+std::to_string(p.x)+","+std::to_string(p.y)+") section "+std::to_string(id));
            }
            int offset=target.front().first-origin;
            // Both shores can offer a single transverse crossing.
            // Compare the required offsets after the same normal
            // projection, within the already available translations.
            const LateralSection section{domain,wet,axis};
            const auto project=[&](int n) {
                const auto& leg=cuts.at(n);
                const auto run=line.subspan(leg.a,leg.b-leg.a+1);
                const auto room=section.Parallel(run,path.Profile().lanes,{n*side.x,n*side.y});
                const int wanted=n+room.Preferred()*(side.x+side.y);
                const auto it=cuts.find(wanted);
                if (it==cuts.end() || (leg.across && !it->second.across)
                    || (!leg.crowded && it->second.crowded)) return n;
                return it->second.repeated && !leg.repeated ? n : wanted;
            };
            std::optional<int> single;
            for (auto n : acrossRiver) if (n) {
                const int proposed=project(*n);
                if (!single || std::abs(proposed)<std::abs(*single)) single=proposed;
            }
            offset=cuts.at(offset).repeated && single ? *single : project(offset);
            if (cuts.at(offset).crowded && openCrossing && std::abs(*openCrossing)<std::abs(offset))
                offset=project(*openCrossing);
            const int projected=offset;
            // A parallel route may already provide the projected leg.
            // Only align the guide here. ShareSection still has to bind
            // both three-way mouths after physical spans are frozen.
            int distance=MergeDistance+1;
            for (const auto& host : sections_) {
                if (host.Id()>=id || !districts_.contains(host.Id()) || host.Profile().lanes<path.Profile().lanes) continue;
                const auto guide=host.Guide();
                const auto d=guide.front()-line.front();
                const int lateral=d.x*side.x+d.y*side.y;
                const int gap=std::abs(lateral-projected);
                if (gap>=distance || !cuts.contains(lateral)) continue;
                const auto& choice=cuts.at(lateral);
                if (!choice.a || choice.b+1==int(line.size()) || (single && choice.repeated)) continue;
                const Point delta{lateral*side.x,lateral*side.y};
                const auto a=std::ranges::find(guide,line[choice.a]+delta);
                const auto b=std::ranges::find(guide,line[choice.b]+delta);
                if (a==guide.end() || b==guide.end() || std::abs(b-a)!=choice.b-choice.a) continue;
                offset=lateral;
                distance=gap;
            }
            const Point shift{offset*side.x,offset*side.y};
            const auto& [a,b,left,right,repeated,across,crowded]=cuts.at(offset);
            const bool lastOutlet=b+1==int(line.size());
            report(a,b,shift,distance<=MergeDistance ? "align" : "turn");
            path.guide_=ShiftLeg(line,a,b,a ? line[a]+shift : left.socket.cell,
                lastOutlet ? right.socket.cell : line[b]+shift);
            if (!a) {
                path.ends_[0]=left;
                path.level_=domain.Level(left.terminal);
            }
            if (lastOutlet) {
                path.ends_[1]=right;
                path.finishLevel_=domain.Level(right.terminal);
            }
            space.Refresh(Sections());
            past=a;
        }
    }
    if (!directory.empty()) Save(domain,directory,"river-");
}

}
