#include "RegionalPlan.h"
#include "FreeHighways.h"
#include "ContourEdit.h"
#include "MapObjects.h"
#include "WaterPlan.h"
#include "RiverCourse.h"
#include "StudioRandom.h"
#include "GroundBridge.h"
#include "BankLinks.h"
#include "../MapGenerator/MapGenHillSurface.h"
#include "../MapGenerator/MapGenMacroTerrain.h"

#include <bit>
#include <cmath>
#include <fstream>
#include <numbers>
#include <limits>
#include <map>
#include <random>
#include <ranges>
#include <unordered_map>
#include <stdexcept>

namespace NewGenerator
{
namespace
{
using Rows=std::vector<RegionSpan>;
constexpr double Pi=std::numbers::pi;

struct Vec {
    double x,y;
    Point Cell() const { return {int(std::lround(x)),int(std::lround(y))}; }
    double Length() const { return std::hypot(x,y); }
    Vec Side() const { return {-y,x}; }
};

Vec operator+(Vec p,Vec q) { return {p.x+q.x,p.y+q.y}; }
Vec operator-(Vec p,Vec q) { return {p.x-q.x,p.y-q.y}; }
Vec operator*(Vec p,double k) { return {p.x*k,p.y*k}; }
Vec Unit(Vec p) { return p*(1/std::max(1.e-8,p.Length())); }
Vec Position(Point p) { return {double(p.x),double(p.y)}; }
Vec Polar(double a) { return {std::cos(a),std::sin(a)}; }
double Dot(Vec a,Vec b) { return a.x*b.x+a.y*b.y; }

// A soft preference superimposed on the normal noise sampler. Multiple
// centres can invite lobes or tilt one side. No circle or tangent here
// becomes an edge. Only the room necessary for an actual home is held.
struct Focus {
    Vec at;
    double width;
};
struct Outlook {
    std::vector<Focus> centres;
    void Add(Vec at,double width) { centres.push_back({at,width}); }
    double operator()(Point p) const {
        double cost=std::numeric_limits<double>::max();
        for (auto [at,w] : centres) {
            const auto d=Position(p)-at;
            cost=std::min(cost,Dot(d,d)/(w*w));
        }
        return -cost*.5;
    }
};

// A waypoint disk is defined by an integer squared distance. Keep it
// exact even when its radius is irrational and a row ends on a cell.
void DiskRows(Rows& rows,Vec origin,double squared)
{
    const double r=std::sqrt(squared);
    for (int y=int(std::ceil(origin.y-r));y<=origin.y+r;++y) {
        const double dy=y-origin.y,w=std::sqrt(std::max(0.,squared-dy*dy));
        const int a=int(std::ceil(origin.x-w)),b=int(std::floor(origin.x+w));
        if (a<=b) rows.push_back({y,a,b+1});
    }
}

void HomeRoom(Rows& rows,Vec origin,double r)
{
    if (r>0) DiskRows(rows,origin,r*r);
}

// Translate an entire return bend away from its sector boundaries.
// The bank widths and the two dry aprons are perpendicular distances,
// while each survey step is along the sector bisector. Measure the
// limiting station before any ribbon is drawn, retaining the meander.
double ReturnBendOffset(double sector,double width,double span,double inside,Vec normal,const auto& sample)
{
    const double room=(std::max(4.,width)+std::numbers::sqrt2*(2*ShoreClearance+1))*.5+1.;
    const auto along=normal.Side();
    const double slope=1./std::tan(sector),origin=room/std::sin(sector);
    double offset=0.;
    for (int i=-int(2*span);i<=int(2*span);++i) {
        const auto p=sample(.5*i);
        const auto minimum=std::max(inside+room,origin+std::abs(Dot(p,along))*slope);
        offset=std::max(offset,minimum-Dot(p,normal));
    }
    return offset;
}

struct Drawing {
    const HeightField& map;
    const MapSymmetry& action;
    const int n,members,players;
    const int area,relief;
    Vec centre;
    double reach,home;
    // A closed basin promises a usable outside. Include both
    // shore clearance and shaping slack before the noise is sampled.
    const int bankRoom=PlayableBankRoom();
    const std::uint32_t shapeSeed;
    std::mt19937 random;
    RegionalPlan plan;
    WaterPlan water;
    std::map<int,Rows> innerBanks;
    mutable std::string rejection;
    Drawing(const HeightField& map,const StartPlan& slots,int area,int density,int wet,std::uint32_t seed)
        : map(map),action(map.symmetry),n(action.order),members(int(slots.slots.size())/n),
          players(n*members),area(area),
          relief(DryPlateauLimits(map,density,seed,wet).target),
          centre{(map.Width()+map.Height())*.5,(map.Width()+map.Height())*.5},
          reach(std::min(map.Width(),map.Height())/std::numbers::sqrt2),
          home(MapGenControls::StartingPlotGrowRadius(area)),shapeSeed(seed),random(seed^0x66616365u) {
        water.target=wet;
        water.settlement.connectivity=slots.connectivity;
        for (auto slot : slots.slots) plan.seats.push_back({slot,-1,0});
    }
    double Draw(double lo,double hi) {
        return lo+(hi-lo)*double(random())/std::mt19937::max();
    }
    unsigned Group(int turn) const { return ((1u<<members)-1)<<(members*turn); }
    unsigned All() const { return (1u<<players)-1; }
    bool Reject(std::string_view reason,Point p) const {
        rejection=std::string(reason)+" at ("+std::to_string(p.x)+","+std::to_string(p.y)+")";
        if (action.Enabled()) throw std::runtime_error(rejection);
        return false;
    }
    int Place(std::string_view name,unsigned owners,Vec witness,Vec front,
        int parent=-1,int rise=0,int entrances=0) {
        const int id=int(plan.places.size());
        plan.places.push_back({name,owners,id,witness.Cell(),front.Cell(),parent,rise,entrances});
        plan.shelves.push_back({0,rise,{}});
        return id;
    }
    void Relate(std::span<const int> places) {
        for (std::size_t i=0;i<places.size();++i)
            plan.places[places[i]].next=places[(i+1)%places.size()];
    }
    void Record(int id,const Outlook& zone) {
        for (auto [at,width] : zone.centres)
            plan.stations.push_back({id,at.Cell(),width});
    }
    std::uint32_t Salt(int id) const {
        const auto& p=plan.places[id].inside;
        return CoordinateHash(p.x,p.y,shapeSeed);
    }
    // The outer part of a grow disk is the erosion allowance for the
    // native edge and its back, outside the mandatory centre disk.
    const double core=std::min(home,std::sqrt(area/(2*Pi))+ShoreClearance+1);
    // Required room, a sampling window and a preference go to the
    // same anchored growth used for junctions and road supports.
    bool Shelf(int id,const Outlook& zone,int target,Rows required,
        const std::function<bool(Point)>& fits={},std::span<const Contour> parent={}) {
        auto rims=DrawShelf(plan.places[id],zone,target,std::move(required),fits,parent);
        if (rims.empty()) return false;
        Record(id,zone);
        plan.shelves[id].rims=std::move(rims);
        return true;
    }
    int FloorLevel(int id) const {
        int z=0;
        for (;id>=0;id=plan.places[id].parent) z+=plan.places[id].step;
        return z;
    }
    std::vector<Contour> DrawShelf(const RegionalPlan::Place& place,const Outlook& zone,
        int target,Rows required,const std::function<bool(Point)>& fits,std::span<const Contour> parent={}) const {
        const int side=map.Extent();
        Point lo{side,side},hi{};
        const auto include=[&](Point p,int r) {
            lo={std::min(lo.x,p.x-r),std::min(lo.y,p.y-r)};
            hi={std::max(hi.x,p.x+r+1),std::max(hi.y,p.y+r+1)};
        };
        for (auto [p,w] : zone.centres) include(p.Cell(),int(std::ceil(1.7*w)));
        for (auto row : required) {
            include({row.first,row.y},ShoreClearance);
            include({row.past-1,row.y},ShoreClearance);
        }
        lo={std::max(0,lo.x),std::max(0,lo.y)};
        hi={std::min(side,hi.x),std::min(side,hi.y)};
        const int base=FloorLevel(place.parent);
        const auto eligible=[&](Point p) {
            return map.FitsInteriorShelf(p,base,base+place.step) && (!fits || fits(p));
        };
        required=UnionRegionSpans(std::move(required));
        // Two floors can share a witness. Keep the terrain noise at
        // different heights independent even when the centre is fixed.
        const bool coincident=place.parent>=0 && base && plan.places[place.parent].inside==place.inside;
        const auto layer=coincident ? CoordinateHash(base,place.step,shapeSeed) : shapeSeed;
        const auto salt=CoordinateHash(place.inside.x,place.inside.y,layer);
        // A single freestanding shelf has the same half-map ceiling as
        // natural relief. Previously separate shelves may still coalesce.
        const int maximum=place.step>0 && !base ? map.Height()*(2*map.Width()-1)/2 : 0;
        if (maximum) target=std::min(target,maximum);
        auto grown=SelectAnchoredPlateau(map,required,lo,hi,salt,parent,ShoreClearance,target,eligible,zone,maximum);
        if (!Covers(grown,place.inside)) return {};
        auto rims=OutlineRegionSpans(grown,place.step>0);
        // As for an upper river terrace, incidental pockets and free
        // fragments own no faces. Keep the one shell covering every
        // declared core, then recheck the full footprint below.
        if (rims.size()>1) std::erase_if(rims,[&](const Contour& ring) {
            if (!ring.closed || !Covers(std::span(&ring,1),place.inside)) return true;
            auto inside=RegionInterior({ring},map.Extent());
            for (auto row : required) for (int x=row.first;x<row.past;++x)
                if (!Covers(inside,{x,row.y})) return true;
            return false;
        });
        if (rims.size()!=1 || !rims.front().closed) return {};
        if (maximum && RegionArea(map,MapInterior(map,rims))>maximum) return {};
        return rims;
    }
    Vec Bearing(const StartPlan& settlement) const {
        if (settlement.longitudinal)
            return Unit(map.Width()>map.Height() ? Vec{-1.,-1.} : Vec{-1.,1.});
        if (n==1) {
            // No prescribed axis. Maximise the narrower of the two bank
            // clearances, using the actual distances of all home sites.
            double best=-1.;
            Vec normal{};
            for (const auto& seat:settlement.slots) {
                const auto a=Position(seat.target)-centre;
                for (const auto& other:settlement.slots) for (int sign:{-1,1}) {
                    const auto delta=a-(Position(other.target)-centre)*sign;
                    if (delta.Length()<1.) continue;
                    const auto axis=Unit(delta).Side();
                    double gap=reach;
                    for (const auto& h:settlement.slots)
                        gap=std::min(gap,std::abs(Dot(Position(h.target)-centre,axis)));
                    if (gap>best) { best=gap; normal=axis; }
                }
            }
            return best>0 ? normal : Polar(0.);
        }
        Vec d{};
        for (int j=0;j<members;++j)
            d=d+Position(settlement.slots[j].target)-Position(settlement.slots[members+j].target);
        if (d.Length()<1.) return Polar(0.);
        if (n==2) return Unit(d);
        Vec axis{};
        for (int j=0;j<members;++j) axis=axis+Position(settlement.slots[j].target)-centre;
        return axis.Length()<1. ? Unit(d) : Unit(axis);
    }
    Vec Turn(Vec point,int k) const {
        const auto [x,y]=action.Project(point.x,point.y,k);
        return {x,y};
    }
    Vec Aim(Vec dir,int k) const { return Turn(centre+dir,k)-centre; }
    void Seat(int k,int j,Vec representative,int id,int level) {
        auto& s=plan.seats[k*members+j];
        s.slot.target=action.Plot((representative-Vec{.5,.5}).Cell(),k);
        s.place=id;
        s.level=level;
        s.slot.preferredLevel=level;
    }

    bool Lake(int id,std::vector<Contour> rims,const Rows& aprons,
        std::span<WaterBody> feeders={}) {
        // One basin can have several coastlines. A counter-wound
        // island is a hole in the same water face, not a second lake.
        // Retain the actual inner banks for contact and island surveys.
        if (std::ranges::count_if(rims,[](const Contour& c) {
            return TwiceDirectedArea(c.Edges())<0;
        })!=1) return Reject("expected one exterior basin rim",plan.places[id].inside);
        WaterBody lake{WaterKind::Lake,{},std::move(rims),{},{},{}};
        lake.level=FloorLevel(plan.places[id].parent);
        // An isolated lake on the uncut shoulder shares its datum.
        const auto& reliefPlan=plan.composition;
        if (!reliefPlan.divides.empty() && reliefPlan.land==4)
            lake.level=4*reliefPlan.tiers;
        // The bridges survey uses basin identity to distinguish a lake
        // crossing from ordinary ocean. Preserve it even without feeders.
        const bool coastal=std::ranges::any_of(lake.rims,[&](const Contour& rim) {
            return std::ranges::any_of(rim.Edges(),[&](auto edge) { return !edge.InMap(map); });
        });
        if (coastal) {
            lake.kind=WaterKind::Coast;
            lake.seaBasins=lake.rims;
        } else if (lake.rims.size()>1) lake.lakeBasins=lake.rims;
        if (!feeders.empty()) {
            lake.containsLake=true;
            lake.lakeBasins=lake.rims;
            for (auto& stream : feeders) {
                if (!Covers(lake.lakeBasins,stream.course.back())) return Reject("mouth outside reservoir",stream.course.back());
                lake.rims=CombineRegionRims(lake.rims,stream.rims,RimOperation::Join,false);
                if (lake.rims.size()>1) CloseNarrowGaps(map,lake.rims);
                if (!Covers(lake.rims,stream.course.front())) return Reject("head outside joined channel",stream.course.front());
                lake.openMouths.merge(stream.openMouths);
                for (auto& branch : stream.tributaries) lake.tributaries.push_back(std::move(branch));
                lake.lakeMouths.push_back(stream.course.back());
                if (lake.course.empty()) lake.course=std::move(stream.course);
                else lake.joinedRivers.push_back(std::move(stream.course));
                lake.bankWidths.insert(lake.bankWidths.end(),stream.bankWidths.begin(),stream.bankWidths.end());
            }
            // As for a river ending in a lake, it is the channel that
            // owns the open arcs. The original pool stays a closed basin.
            if (!lake.openMouths.empty()) lake.kind=WaterKind::River;
        }
        const auto where=plan.places[id].inside;
        if (!WaterBodyConnected(map,lake)) return Reject("disconnected water body",where);
        std::string issue;
        if (!PlanBody(map,water,std::move(lake),aprons,&issue))
            return Reject((issue.empty() ? std::string("open or empty lake") : issue+" in lake")+
                " "+std::to_string(water.regions.size()+1)+" with "+std::to_string(feeders.size())+" feeders",where);
        auto& place=plan.places[id];
        const auto point=RoomCentre(MapInterior(map,water.regions.back().rims),place.inside,1);
        if (!point) return false;
        place.inside=*point;
        place.basin=water.regions.size();
        // The final union can enclose a dry shoulder. Its interior
        // islands belong to this same place. Keep each inner bank's
        // identity through shoreline edits, separately from its water.
        const auto outer=place.inside;
        const auto owners=place.players;
        for (const auto& bank : water.regions.back().rims) if (TwiceDirectedArea(bank.Edges())>0) {
            auto dry=MapInterior(map,{bank});
            const auto at=RoomCentre(dry,outer,1);
            if (!at) return false;
            const auto island=Place("islet",owners,Position(*at),Position(outer),id);
            plan.places[island].basin=water.regions.size();
            innerBanks.emplace(island,std::move(dry));
        }
        return true;
    }

    // An inner bank inherits the image of its enclosing water. In
    // particular two bars inside a single shared lake can exchange,
    // while an island containing the centre may be its own image.
    // Shape changes can move a landmark, so compare the whole face.
    bool RelateInnerBanks() {
        if (!action.Enabled()) return true;
        // The parent basin already advances by one water orbit, which
        // can encompass several player sectors. Move its islands with it.
        const int order=plan.composition.waterOrder ? plan.composition.waterOrder : n;
        const int step=n/order;
        for (const auto& [id,rows]:innerBanks) {
            auto& island=plan.places[id];
            const int basin=plan.places[island.parent].next;
            int best=0,peer=-1;
            for (const auto& [other,inside]:innerBanks) {
                if (plan.places[other].parent!=basin) continue;
                int overlap=0;
                for (auto row:rows) for (int x=row.first;x<row.past;++x)
                    overlap+=Covers(inside,action.Map({x,row.y},step));
                if (overlap>best) { best=overlap; peer=other; }
                else if (overlap==best) peer=-1;
            }
            if (peer<0) return Reject("ambiguous island in corresponding basin",island.inside);
            island.next=peer;
        }
        for (const auto& [id,rows]:innerBanks) {
            int here=id;
            for (int k=0;k<order;++k) here=plan.places[here].next;
            if (here!=id) return Reject("incomplete island family",plan.places[id].inside);
        }
        return true;
    }

    // The plan can have one front per player, a shared front with
    // several homes, or a plain under a number of independent fronts.
    // Build the incidences first. Only their optional correspondence
    // depends on an action on the map.
    struct District {
        unsigned residents,crown;
        Vec hub,tip;
        double width,budget;
        int place=-1,summit=-1;
        Vec side{};
        double pitch=0,shift=0;
    };
    // A strip between adjacent districts owns both lateral limits.
    // Its centreline can bend away from the line between the two
    // homes. The same displacement applies to BOTH sides and to
    // a possible interposed spur. Nothing here selects a walk.
    struct Valley {
        int a,b;
        Vec middle,across,along;
        double opening,offset,reach=0,bend=0,rib=0,flank=0,root=0;
        // A narrow waist can sit opposite the two home disks. Outside
        // that chord both disks recede. Use the released width for
        // a broader headland where ramps have room to land.
        double Width(double u) const {
            if (!rib || !flank || u>=0) return rib;
            const double released=flank-std::sqrt(std::max(0.,flank*flank-u*u));
            return rib+std::clamp(released-std::abs(Shift(u)-offset),0.,root);
        }
        double Shift(double u) const {
            if (!reach) return offset;
            const auto s=std::clamp(u/reach,-1.,1.);
            return offset+bend*s*std::abs(s);
        }
        Vec Station(double u) const { return middle+along*u+across*Shift(u); }
        double Signed(Vec p) const { return Dot(p-middle,across)-Shift(Dot(p-middle,along)); }
        bool Leaves(int district,Vec p) const {
            const auto half=.5*opening+Width(Dot(p-middle,along))-rib;
            if (a==district) return Signed(p)<=-half;
            if (b==district) return Signed(p)>=half;
            return true;
        }
    };
    Valley Between(std::span<const District> districts,int a,int b,double available) {
        const auto from=districts[a].hub,to=districts[b].hub;
        const auto across=Unit(to-from);
        const auto middle=(from+to)*.5;
        const auto tangent=across.Side();
        const auto along=Dot(centre-middle,tangent)<0 ? tangent*(-1.) : tangent;
        const double room=std::max(0.,(to-from).Length()-available);
        const double gap=std::clamp(room*Draw(.25,.7),double(2*ShoreClearance),4*home);
        return {a,b,middle,across,along,gap,std::max(0.,room-gap)*Draw(-.35,.35)};
    }
    // Divide a valley into two approaches where its section can
    // actually contain two clear shoulders and a middle ridge.
    // This is also used between unrelated, unequally sized districts.
    bool Split(Valley& cut,std::span<const District> districts,double spare) {
        const auto& a=districts[cut.a];
        const auto& b=districts[cut.b];
        const int length=std::min(int(home*3),int(spare/(2*ShoreClearance)));
        if (length<3*ShoreClearance) return false;
        const auto radius=[&](const District& d) {
            double r=0;
            for (int i=0;i<players;++i) if (d.residents&(1u<<i)) {
                const double base=(d.crown&(1u<<i)) ? home+2*ShoreClearance+2 : core;
                const auto p=action.Enabled() ? d.hub+d.side*((i%members-.5*(members-1))*d.pitch)
                    : Position(plan.seats[i].slot.target);
                r=std::max(r,base+std::abs(Dot(p-d.hub,cut.across)));
            }
            return r;
        };
        const auto span=(a.hub-b.hub).Length();
        const double left=radius(a),right=radius(b);
        const double spareWidth=span-left-right;
        constexpr double apron=ShoreClearance+1;
        if (spareWidth<2*apron+ShoreClearance) return false;
        cut.rib=std::min(.5*(spareWidth-2*apron),home*.65);
        cut.opening=2*(cut.rib+apron);
        cut.offset=.5*(left-right);
        cut.reach=length;
        cut.flank=std::max(left,right);
        cut.root=std::min(home*.66,length*.3);
        const auto seed=CoordinateHash(cut.middle.Cell().x,cut.middle.Cell().y,shapeSeed);
        cut.bend=(double(seed%1024)/512.-1.)*std::min(home*.55,length*.25);
        return true;
    }
    // Form the dry frontier from shared survey stations. Taper it
    // before the common opening. Test the two ends against other
    // districts and the sea, not just the distance between homes.
    bool Divider(Valley& v,std::span<const District> districts,const Rows& wet,int low) {
        const double width=v.rib;
        Outlook ridge;
        Rows required;
        const auto free=[&](Point p) {
            if (Covers(wet,p)) return false;
            const auto here=Position(p);
            const double t=Dot(here-v.middle,v.along);
            if (t<-v.reach || t>v.reach || std::abs(v.Signed(here))>v.Width(t)) return false;
            for (int i=0;i<int(districts.size());++i) if (i!=v.a && i!=v.b) {
                const auto d=(here-districts[i].hub).Length();
                if (d<std::min((here-districts[v.a].hub).Length(),(here-districts[v.b].hub).Length())+ShoreClearance) return false;
            }
            return true;
        };
        // Survey the available run before deciding how far the
        // ridge reaches. An inlet may swallow just its inner end.
        const auto coreWidth=[&](int t) { return std::min(double(ShoreClearance),v.Width(t)*.6); };
        int first=0,last=0,start=-int(v.reach);
        for (int t=-int(v.reach);t<=v.reach;++t) {
            Rows disk;
            HomeRoom(disk,v.Station(t),coreWidth(t));
            bool fits=true;
            for (auto row : disk) for (int x=row.first;x<row.past;++x) {
                const Point at{x,row.y};
                if (!map.FitsInteriorShelf(at,0,4) || !free(at)) fits=false;
            }
            if (!fits) start=t+1;
            else if (t-start+1>last-first) { first=start; last=t+1; }
        }
        if (last-first<2*ShoreClearance || 2*width*(last-first)<MinimumMainPlateauArea) return false;
        const auto anchor=v.Station((first+last)*.5);
        double volume=0;
        for (int t=first;t<last;++t) {
            const auto p=v.Station(t);
            if ((t-first)%ShoreClearance==0) ridge.Add(p,v.Width(t));
            HomeRoom(required,p,coreWidth(t));
            volume+=2*v.Width(t);
        }
        const auto mask=districts[v.a].residents|districts[v.b].residents;
        const int id=Place("divider",mask,anchor,v.Station(last),low,4,1);
        if (!Shelf(id,ridge,int(volume),std::move(required),free)) return false;
        const auto rows=MapInterior(map,plan.shelves[id].rims);
        // A bent divider's middle station can lie one cell from
        // either flank. Bind the role on the broad dry interior,
        // independently of later shifts in the two adjacent walls.
        const auto coreSite=RoomCentre(rows,anchor.Cell(),2*ShoreClearance+1);
        if (!coreSite || RegionArea(map,rows)<MinimumMainPlateauArea) return false;
        plan.places[id].inside=*coreSite;
        return true;
    }
    // A proposal occupies one interval between neighbours, or an
    // entire orbit of such intervals. An unaccepted proposal owns no
    // faces or budget. It never triggers a second terrain survey.
    void Interpose(std::vector<District>& districts,std::span<Valley> boundaries,
        const Rows& wet,int low) {
        if (boundaries.empty()) return;
        auto offered=std::vector<Valley>(boundaries.begin(),boundaries.end());
        const auto original=plan.places.size(),marks=plan.stations.size();
        const auto draft=[&]() {
            std::vector<int> ridges;
            for (auto& edge : offered) {
                const auto spare=[&](int i) {
                    const auto& district=districts[i];
                    const double r=district.crown ? home+2*ShoreClearance+2 : core;
                    return district.budget-Pi*r*r;
                };
                if (!Split(edge,districts,std::min(spare(edge.a),spare(edge.b)))) return false;
                if (!Divider(edge,districts,wet,low)) return false;
                ridges.push_back(int(plan.places.size())-1);
            }
            Relate(ridges);
            return true;
        };
        if (!draft()) {
            plan.places.resize(original);
            plan.shelves.resize(original);
            plan.stations.resize(marks);
            return;
        }
        for (int j=0;j<int(offered.size());++j) {
            auto& cut=boundaries[j]=offered[j];
            const double cost=RegionArea(map,MapInterior(map,plan.shelves[original+j].rims))*.5;
            for (int id : {cut.a,cut.b}) districts[id].budget-=cost;
        }
    }

    // A private foothold has one opening on the surrounding plain.
    // An upper home has two approaches to that same foothold. If
    // several players live on a shoulder it is drawn and paid for once.
    bool HomeFront(District& d,int index,std::span<const Valley> cuts,int low,const Rows& wet,
        Outlook shoulder={}) {
        const auto point=[&](int i) {
            if (!d.side.Length() || !action.Enabled()) return Position(plan.seats[i].slot.target);
            return d.hub+d.side*((i%members-.5*(members-1))*d.pitch);
        };
        const auto direction=Unit(centre-d.hub);
        const bool shared=(d.residents&(d.residents-1))!=0;
        d.place=Place(shared ? "terrace" : "spur",d.residents,d.hub,d.tip,low,4,1);
        Rows required;
        shoulder.Add(d.tip,d.width*.65);
        for (int i=0;i<players;++i) if (d.residents&(1u<<i)) {
            const auto p=point(i);
            shoulder.Add(p,d.width);
            HomeRoom(required,p,(d.crown&(1u<<i)) ? home+2*ShoreClearance+2 : core);
        }
        if (shared) HomeRoom(required,d.hub,home);
        const auto allowed=[&](Point p) {
            for (const auto& cut : cuts) if (!cut.Leaves(index,Position(p))) return false;
            return !Covers(wet,p);
        };
        if (!Shelf(d.place,shoulder,int(d.budget),std::move(required),allowed)) return false;
        for (int i=0;i<players;++i) if (d.residents&(1u<<i)) {
            auto& seat=plan.seats[i];
            const bool up=d.crown&(1u<<i);
            if (up) {
                const auto p=point(i);
                d.summit=Place("height",1u<<i,p,p+direction*home,d.place,4,2);
                Outlook cap;
                cap.Add(p,home*1.2);
                cap.Add(p+d.side*d.shift,home);
                Rows coreSpace;
                HomeRoom(coreSpace,p,core);
                if (!Shelf(d.summit,cap,int(Pi*home*(home+ShoreClearance)),std::move(coreSpace),
                    {},plan.shelves[d.place].rims)) return false;
            }
            seat.place=up ? d.summit : d.place;
            seat.level=seat.slot.preferredLevel=up ? 8 : 4;
        }
        return true;
    }

    // One watershed for both banks. Choose a direction of flow here.
    // The reach, split, upper terrace and junctions are ordinary
    // water-system proposals. No counterpart lip is manufactured.
    bool FitBankSeats(const WaterPlan& rivers,Vec normal,Vec axis,std::span<const RegionGuide> terraces={}) {
        const auto wet=rivers.SurveyExtent(map);
        // The shared headland between two upper courses cannot be the
        // home bank of just one team. Keep each pair in the two outer
        // districts, including the projected landing on the other side.
        Rows bank;
        if (action.Enabled() && plan.composition.wet==FreeComposition::Fork) {
            const auto floor=OutlineRegionSpans(rivers.SurveyExtent(map,WaterPlan::Apron::Valley),true);
            const auto land=CombineRegionRims(MapRims(map),floor,RimOperation::Subtract);
            double best=0.;
            for (auto& part:RegionComponents(MapInterior(map,land))) {
                double score=0.;
                for (auto row:part) score+=Dot(Position({(row.first+row.past-1)/2,row.y})-centre,normal)*(row.past-row.first);
                if (score>best) { best=score; bank=std::move(part); }
            }
            if (bank.empty()) return false;
        }
        std::vector<Point> options;
        // After a drop is surveyed the two banks may be on different
        // shelves, even along a single river. Consult the directed
        // terrace rims; a buildable disk cannot straddle either lip.
        std::vector<CurveRegionSource> sources;
        std::vector<int> levels{0};
        for (std::size_t i=1;i<terraces.size();++i) {
            const auto& face=terraces[i];
            levels.push_back(levels.at(face.parent)+face.heightDifference);
            sources.push_back({int(i),face.rims});
        }
        const CurveRegionValues shelf(map.Extent(),sources);
        const auto free=[&](Point p) {
            const int id=shelf[map.Index(p)];
            return map.InsideLocalSize(p,levels[id]) && !Covers(wet,p) ? id : -1;
        };
        for (int y=1;y<map.Extent();++y) {
            const auto [first,last]=map.AxisRange(y);
            for (int x=first;x<=last;++x) if (free({x,y})>=0) options.push_back({x,y});
        }
        const auto room=StartingRoom(map,options,int(home*home),free);
        // The plot can grow along the bank. A grow radius is a search
        // bound, whereas the equivalent disk pays for the entire area.
        // Work backwards once to leave a feasible station for every
        // later member, then select the closest paired plots in order.
        const double radius=std::sqrt(area/Pi);
        const auto spacing=2*radius+ShoreClearance;
        const auto station=[&](Point p){return Dot(Position(p)-centre,axis);};
        if (n!=2 || plan.composition.wet==FreeComposition::Reaches || plan.composition.centralArms ||
            (plan.composition.wet==FreeComposition::Fork && !action.Reflection())) {
            // A bank may now contain several player sectors. Check each
            // proposed home and all its images against both banks.
            std::vector<Point> held,orbit(n);
            for (int j=0;j<members;++j) {
                Point best{};
                double cost=std::numeric_limits<double>::infinity();
                for (auto p:options) {
                    const auto delta=Position(p)-Position(plan.seats[j].slot.target);
                    const double distance=Dot(delta,delta);
                    if (distance>=cost) continue;
                    int clear=int(home*home);
                    for (int k=0;k<n;++k) {
                        const auto q=orbit[k]=action.Plot(p,k);
                        if (!map.Contains(q)) { clear=-1; break; }
                        clear=std::min(clear,room[map.Index(q)]);
                        if (clear<area/Pi) break;
                        const auto near=[&](Point a) {
                            const auto d=Position(a)-Position(q);
                            return Dot(d,d)<spacing*spacing;
                        };
                        if (std::ranges::any_of(held,near) || std::any_of(orbit.begin(),orbit.begin()+k,near)) {
                            clear=-1;
                            break;
                        }
                    }
                    // Keep a previously clear seat at the same position.
                    const double score=!terraces.empty() && !distance ? 0. : distance+home*home-clear;
                    if (clear>=area/Pi && score<cost) { best=p; cost=score; }
                }
                if (!std::isfinite(cost)) return Reject("bank orbit "+std::to_string(j+1)+
                    " lacks room for "+std::to_string(members)+" homes",plan.seats[j].slot.target);
                for (int k=0;k<n;++k) {
                    auto& seat=plan.seats[j+k*members];
                    seat.slot.target=action.Plot(best,k);
                    if (!terraces.empty()) {
                        const auto at=seat.slot.target;
                        const int support=shelf[map.Index(at)];
                        seat.level=seat.slot.preferredLevel=levels[support];
                        if (support) {
                            const auto source=std::ranges::find_if(rivers.regions,[&](const auto& r) {
                                return r.level==seat.level && !r.course.empty() && Covers(terraces[support].rims,r.course.back());
                            });
                            if (source==rivers.regions.end()) return Reject("no owner for waterfall bank",at);
                            seat.place=Place("upper-bank",1u<<(j+k*members),Position(at),Position(source->course.back()),
                                seat.place,seat.level);
                            plan.places[seat.place].reach=1+std::size_t(source-rivers.regions.begin());
                        }
                    }
                    held.push_back(seat.slot.target);
                }
            }
            return true;
        }
        std::erase_if(options,[&](Point p) {
            if (Dot(Position(p)-centre,normal)<radius || (!bank.empty() && !Covers(bank,p))) return true;
            const auto q=action.Plot(p);
            return !map.Contains(q) || std::min(room[map.Index(p)],room[map.Index(q)])<area/Pi;
        });
        // A bank can be wider than it is long. Keep the ordered straight
        // row when it fits. Otherwise a stagger still needs the full
        // centre distance, with half a pitch along the axis so that
        // non-neighbours are separated without reserving a path.
        const auto clearPair=[&](Point p,Point q) {
            const auto d=Position(q)-Position(p);
            return station(q)>=station(p)+spacing*.5 && Dot(d,d)>=spacing*spacing;
        };
        const auto end=std::numeric_limits<double>::lowest();
        std::vector<double> last(members,end);
        std::vector<std::vector<Point>> eligible(members);
        for (int i=members-1;i>=0;--i) {
            // At each station the two lateral extremes suffice for the
            // maximum distance to a preceding plot.
            std::map<double,std::pair<Point,Point>,std::greater<>> envelope;
            if (i+1<members) for (auto q : eligible[i+1]) {
                auto& [lo,hi]=envelope.try_emplace(station(q),q,q).first->second;
                if (Dot(Position(q)-Position(lo),normal)<0) lo=q;
                if (Dot(Position(q)-Position(hi),normal)>0) hi=q;
            }
            for (auto p:options) {
                const auto t=station(p);
                if (i+1==members || t+spacing<=last[i+1]) {
                    last[i]=std::max(t,last[i]);
                    eligible[i].push_back(p);
                    continue;
                }
                for (const auto& [u,ends] : envelope) {
                    if (u<t+spacing*.5) break;
                    if (clearPair(p,ends.first) || clearPair(p,ends.second)) {
                        eligible[i].push_back(p);
                        break;
                    }
                }
            }
            if (eligible[i].empty()) return false;
        }
        const bool straight=members && last.front()!=end;
        Point before{};
        for (int i=0;i<members;++i) {
            Point best{};
            double score=std::numeric_limits<double>::max();
            const auto aim=Position(plan.seats[i].slot.target);
            for (auto p : eligible[i]) {
                const auto delta=Position(p)-aim;
                if (straight ? station(p)>last[i] || (i && station(p)<station(before)+spacing)
                             : i && !clearPair(before,p)) continue;
                const auto q=action.Plot(p);
                const auto space=std::min(room[map.Index(p)],room[map.Index(q)]);
                const double d=Dot(delta,delta)+(home*home-space);
                if (d>=score) continue;
                best=p;
                score=d;
            }
            if (score==std::numeric_limits<double>::max()) return false;
            before=best;
            for (int k=0;k<n;++k) plan.seats[i+k*members].slot.target=action.Plot(best,k);
        }
        return true;
    }

    bool Inward(const BasinRecipe& recipe,int highways) {
        WaterBody channel{};
        const auto section=DrawBasin(map,recipe,water.target,shapeSeed,channel);
        std::string issue;
        if (!PlanBody(map,water,std::move(channel),{},&issue))
            return Reject(issue.empty() ? "invalid inflow" : issue+" in inflow",section.sink);
        plan.arrangement="inward";
        if (highways>=50) water.bypasses=static_cast<WaterPlan::Bypasses>(recipe.bypasses);
        plan.basin=recipe;
        // Let a dry bar participate in the same central relief survey as
        // any enclosed island. Its usable footprint comes from the two
        // actual banks after both falls and their terraces are known.
        if (recipe.barRadius)
            plan.composition.pool.innerArea=int(Pi*recipe.barRadius*recipe.barRadius);
        plan.section=section;
        const auto& body=water.regions.front();
        const Vec along=Position(recipe.Axis()),normal=along.Side();
        const int sink=Place("receiver",All(),Position(section.sink),centre);
        std::vector<int> arms,banks;
        const auto middle=std::ranges::find(body.course,section.sink);
        if (middle==body.course.end()) return false;
        for (int k=0;k<2;++k) {
            const int id=Place("inflow",All(),Position(section.inlets[k]),centre,sink);
            arms.push_back(id);
            const auto begin=k ? body.course.end()-1 : body.course.begin();
            const auto lip=std::ranges::find(body.course,section.inlets[k]);
            if (lip==body.course.end()) return false;
            if (highways>=50) plan.crossings.push_back(*(lip+(begin-lip)*recipe.crossing/100));
            for (auto it=begin;;it+=k ? -1 : 1) {
                plan.stations.push_back({id,*it,Breadth(body,*it,recipe.lip)});
                if (it==middle) break;
            }
            const double radius=reach*.62;
            const int bank=Place("bank",Group(k),centre+Aim(normal,k)*radius,centre);
            banks.push_back(bank);
            const double space=std::max(2*home+ShoreClearance,2*(reach-home)/(members+1));
            for (int j=0;j<members;++j)
                Seat(k,j,centre+normal*radius+along*((j-.5*(members-1))*space),bank,0);
        }
        Relate(arms);
        Relate(banks);
        if (!FitBankSeats(water,normal,along) || !SurveyPlots(water.SurveyExtent(map))) return false;
        plan.section->clearings=plan.foreland;
        return true;
    }

    // Account for the two upper rivers before allocating any more
    // relief. A bank is shared by a whole team and approaches the
    // crossing, instead of spending that area on unrelated outcrops.
    bool BankDistricts(const WaterPlan& rivers,std::span<const RegionGuide> existing) {
        Rows held=rivers.SurveyExtent(map);
        int available=relief;
        for (const auto& shelf : existing) if (shelf.heightDifference) {
            available-=RegionArea(map,MapInterior(map,shelf.rims));
            auto room=MapInterior(map,ExpandRegionRims(map,shelf.rims,ShoreClearance));
            held.insert(held.end(),room.begin(),room.end());
        }
        for (const auto& r : rivers.regions) if (r.level)
            available+=RegionArea(map,MapInterior(map,r.rims));
        // Leave room in the relief budget for a summit and its low
        // approaches, only if the surveyed bar still has usable land.
        if (plan.composition.pool.innerArea) {
            const auto shore=rivers.SurveyExtent(map,WaterPlan::Apron::Valley);
            for (const auto& rim:OutlineRegionSpans(shore,true)) {
                const auto one=std::span(&rim,1);
                if (TwiceDirectedArea(rim.Edges())>=0 || !Covers(one,action.center)) continue;
                const int room=RegionArea(map,MapInterior(map,{rim}));
                if (room>=2*MinimumMainPlateauArea)
                    available-=std::min(room,std::max(0,available-int(std::ceil(players*Pi*core*core))));
            }
        }
        if (available<players*Pi*core*core) return false;
        held=UnionRegionSpans(std::move(held));
        std::vector<int> districts;
        for (int k=0;k<n;++k) {
            const auto at=[&](int j){return Position(plan.seats[k*members+j].slot.target);};
            const Vec hub=(at(0)+at(members-1))*.5;
            const auto& targets=plan.crossings;
            const auto road=std::ranges::min_element(targets,{},[&](Point p){return (Position(p)-hub).Length();});
            const Vec tip=hub+Unit((targets.empty() ? centre : Position(*road))-hub)*home;
            const double share=double(available)/n;
            District bank{Group(k),0,hub,tip,std::sqrt(share/(members*Pi)),share};
            if (!HomeFront(bank,k,{},plan.seats[k*members].place,held)) return false;
            plan.places[bank.place].entrances=std::max(2,members);
            districts.push_back(bank.place);
        }
        Relate(districts);
        return SurveyPlots(rivers.SurveyExtent(map));
    }

    Point LastRiverStation(Vec along,Vec offset={}) const {
        auto p=(centre+offset).Cell();
        for (int t=1;;++t) {
            const auto q=(centre+offset+along*t).Cell();
            if (!map.Contains(q)) return p;
            p=q;
        }
    }

    // A complete turn of the banks may comprise several player sectors.
    std::optional<HeightField> WaterSurveyFrame(int order) const {
        if (!action.Enabled() || order>=n) return {};
        HeightField frame(map.Width(),map.Height(),0);
        frame.symmetry={order==2 ? MapSymmetry::Transform::Center :
            MapSymmetry::Transform::Rotate,order,action.sum,action.center};
        return frame;
    }

    // Grow two halves from each interior station until they cross the
    // frame. The frame clips the curve, it does not choose its heading
    // or require the two contacts to be on opposite edges.
    bool RiverNetwork(Vec normal) {
        auto& art=plan.composition;
        StudioRandom flow(shapeSeed,"river-geometry");
        const double spin=flow()<.5 ? -1. : 1.;
        const double phase=2*Pi*flow();
        const double half=reach-home-ShoreClearance;
        const int capacity=std::clamp(std::min(int(water.target/(4*reach*ShoreClearance)),
            int(half/(5*ShoreClearance)-.5)),1,4);
        const int families=n==2 ? 1+int(StudioRandom(shapeSeed,"river-count")()*capacity) : 1;
        // Leave both outer districts deep enough for an entire row of
        // homes even where the meander swings towards the frame.
        const double width=water.target/(4*families*reach);
        const double pitch=std::min(half/(families+.12),
            std::max(4.*ShoreClearance+width,(half-home-width-2*ShoreClearance)/(families-.48)));
        // A diameter and its half-turn are the same unoriented reach.
        // Keep one representative. For a shorter angular sweep generate
        // every image, including those that overlap another image.
        // A subgroup may carry the whole course, or just the inner
        // part where neighbouring arms braid into a common stem.
        const double orderDraw=StudioRandom(shapeSeed,"river-order")();
        const int bundle=n>=8 && n%8==0 && orderDraw<.11 ? 4 :
            n>=8 && n%4==0 && orderDraw>=.22 && orderDraw<.58 ? 2 : 1;
        const int order=n>=6 && n%2==0 && bundle==1 && orderDraw<.22 ? 2 : n;
        // The number of rivers is independent of the number of images.
        // On an unconstrained frame, budget a dry district between two
        // neighbouring channels and leave both outer districts habitable.
        const bool free=!action.Enabled();
        const int slots=std::clamp(std::min(int(water.target/(2*reach*ShoreClearance)),
            int(half/(home+ShoreClearance))),2,8);
        const int runs=free ? 2+int(StudioRandom(shapeSeed,"river-count")()*(slots-1)) : order;
        const int mouths=free ? std::clamp(int(water.target/(6*reach)),3,
            3+int(StudioRandom(shapeSeed,"river-mouths")()*3)) : order;
        const double sector=Pi/mouths;
        const bool diameter=order>2 && order%2==0 &&
            (flow()<.45 || reach*std::sin(sector)<2*home+2*ShoreClearance ||
             water.target<8*n*reach || bundle>1);
        // A circuit joins neighbouring mouths instead of opposite
        // ones. Each outer arm is shared by the two adjoining arcs.
        const bool mirrorCircuit=action.Reflection();
        const bool circuit=(mouths>=3 || mirrorCircuit) && bundle==1 && reach>=4*home &&
            water.target>5*mouths*reach && StudioRandom(shapeSeed,"river-loop")()<.20;
        const int copies=circuit ? mouths : diameter ? order/2 : runs;
        if (!action.Reflection()) {
            normal=Polar(2*Pi*flow());
        } else {
            const auto mirrored=Aim(normal,1);
            if ((normal-mirrored).Length()<1.e-6) normal=normal.Side();
            else normal=Unit(normal-mirrored);
        }
        const auto along=normal.Side();
        art.waterOrder=order/bundle;
        struct Reach { std::vector<GuidePosition> path; double length=0.; };
        std::vector<Reach> curves;
        double total=0.;
        const double bend=spin*(.16+.23*flow());
        const double spread=sector*(.39+.24*flow());
        const double drift=flow();
        StudioRandom outline(shapeSeed,"river-outline");
        const double bulge=.07+.12*outline(),stretch=.68+.65*outline();
        const double pinch=.18+.23*outline(),fork=.24+.39*outline();
        const auto driftCentre=free ? Polar(phase)*(reach*(.04+.10*outline())) : Vec{};
        const auto frame=[&](Vec v) {
            if (!free || map.Width()==map.Height()) return v;
            const double shortSide=std::min(map.Width(),map.Height());
            const double x=(v.x-v.y)*map.Width()/shortSide,y=(v.x+v.y)*map.Height()/shortSide;
            return Vec{(x+y)*.5,(y-x)*.5};
        };
        for (int j=0;j<(circuit ? 1 : families);++j) {
            const double waist=families>1 ? (j+.52)*pitch :
                reach*(order<n ? .72+.07*flow() : n==2 ? .29+.28*flow() : .27+.14*flow());
            const double flare=order<n ? .08+.25*flow() : n<=2 ? -.06+.94*flow() : 1./std::tan(spread);
            const double bias=(flow()-.5)*.38;
            const double freedom=std::clamp((pitch-3*ShoreClearance)/reach,.035,.15);
            const auto sample=[&](double t,int image) {
                const double wave=std::sin(Pi*t);
                if (circuit) {
                    const double radius=.19+.085*drift;
                    const double arc=radius*sector;
                    const double u=std::min(1.,std::abs(t)/arc);
                    // Each branch has a common tangent before the fork.
                    // Modulate the rim in its own angular coordinate so
                    // adjacent sectors agree at both ends of the arc.
                    const double angle=std::copysign(sector*u*(1.5-.5*u*u),t);
                    const double lead=std::max(0.,std::abs(t)-arc);
                    const double r=radius+arc*.19*u*u*u+lead;
                    if (mirrorCircuit) {
                        // normal reverses in the mirror. The axial position
                        // may drift independently between the two junctions.
                        const double x=radius*stretch*std::cos(angle)*
                            (1.-pinch*std::cos(3.*angle+phase));
                        const double split=std::max(0.,lead-.06);
                        const double branch=split*fork*(1.+.24*std::sin(phase+5.*t));
                        return (normal*(x+branch)+along*(r*std::sin(angle)))*reach;
                    }
                    // Taper both displacement and its derivative to
                    // zero at the fork. A lobe of the island must not
                    // push the common stem back towards its dry shoulder.
                    const double taper=1.-u*u;
                    // In the free frame adjacent arcs meet in world angle.
                    // A periodic deformation gives both sides of a fork the
                    // very same stem without copying the opposite bank.
                    const double theta=angle+(free ? 2*image*sector : 0.);
                    const double swell=free ? .19*std::sin(2*theta+phase)+.08*std::sin(3*theta) : 0.;
                    const double contour=1.+swell+taper*taper*bulge*std::cos(mouths*theta+phase);
                    const double heading=theta+bend*std::sin(Pi*r)+.07*std::sin(2*Pi*r+phase)+
                        (free ? .23*std::sin(theta+phase)+.09*std::cos(2*theta+3*r) : 0.);
                    return driftCentre+(normal*std::cos(heading)+along*std::sin(heading))*(reach*r*contour);
                }
                if (diameter) {
                    const double split=std::clamp((std::abs(t)-.18-.16*drift)/.47,0.,1.);
                    // The tangent rotates clockwise in this basis. Bring each
                    // group onto one common bearing, then fan back out.
                    const double offset=bundle==2 ? (image%2 ? -1. : 1.) :
                        2.*(image%bundle)-(bundle-1);
                    const double join=offset*sector*(1.-split*split*(3.-2.*split));
                    const double twist=join+bend*std::sin(Pi*std::abs(t))+.065*std::sin(2*Pi*std::abs(t));
                    return (along*std::cos(twist)+normal*std::sin(twist))*(reach*t);
                }
                const double bow=std::sqrt(.055+t*t)-std::sqrt(.055);
                const double ripple=.035*(std::sin(2*Pi*t+phase)-std::sin(phase));
                if (free) {
                    // Each streamline can cross, diverge or stay on its
                    // own side. MergeRiverPaths decides this from real banks.
                    const double lane=(image-.5*(runs-1))*(1.52*half/runs);
                    const double phi=phase+2*Pi*image/runs;
                    const double sweep=(.11+.16*drift)*std::sin(phi)*t+
                        (.06+.16*std::cos(phi))*bow+.07*std::sin(Pi*t+phi);
                    const double sway=bend*.47*wave+ripple+sweep;
                    return driftCentre+normal*(lane+reach*sway)+along*(reach*t);
                }
                const double sway=families>1 ? freedom*((.55+.28*drift)*spin*wave+
                    .14*std::sin(2*Pi*t+phase)+.16*bias*bow) :
                    flare*bow+bias*t+bend*wave*.46+ripple;
                return normal*(waist+reach*sway)+along*(reach*t);
            };
            // Independent U-shaped reaches share a dry sector edge.
            // The circuit and diameter families intentionally join.
            double offset=0.;
            if (families>1 && !circuit && !diameter) {
                // The inner pair of a parallel fan has the same shared
                // dry sector edge as a return bend. A tight meander can
                // consume the opposing channel's entire centreline.
                offset=ReturnBendOffset(sector,width,map.Extent()*.5,0.,normal,
                    [&](double run){return sample(run/reach,0);});
            } else if (!circuit && !diameter && order>2) {
                // The inner district must fit the same player disks and
                // chord spacing as FitBankSeats, including grid rounding.
                const double plot=std::ceil(std::sqrt(area/Pi));
                const double orbit=(2*plot+ShoreClearance+std::numbers::sqrt2)/(2*std::sin(Pi/n));
                const double room=std::min(orbit+plot,half-home);
                offset=ReturnBendOffset(sector,water.target/(2*copies*reach),map.Extent()*.5,room,normal,
                    [&](double run){return sample(run/reach,0);});
            }
            for (int k=0;k<copies;++k) {
                auto& curve=curves.emplace_back();
                for (int sign:{-1,1}) {
                    if (sign==1) std::ranges::reverse(curve.path);
                    for (int i=sign<0 ? 0 : 1;;++i) {
                        const auto v=centre+frame(Aim(sample(sign*i*.5/reach,k)+normal*offset,k*(n/order)));
                        const GuidePosition p{v.x+.5,v.y+.5};
                        if (!map.Contains(p.Cell())) {
                            if (curve.path.empty()) return Reject("river origin outside frame",p.Cell());
                            curve.path.push_back(p);
                            break;
                        }
                        if (!curve.path.empty()) curve.length+=std::hypot(v.x+.5-curve.path.back().x,v.y+.5-curve.path.back().y);
                        curve.path.push_back(p);
                    }
                }
                total+=curve.length;
            }
        }
        std::vector<WaterBody> paths;
        int budget=water.target;
        for (int i=0;i<int(curves.size());++i) {
            const auto& curve=curves[i];
            const int share=i+1==int(curves.size()) ? budget :
                int(std::round(water.target*curve.length/total));
            budget-=share;
            auto river=SurveyRiverPath(map,curve.path,share,CoordinateHash(free ? i : i/copies,0,shapeSeed));
            if (river.openMouths.size()!=2) return Reject("missing river mouth",curve.path.front().Cell());
            paths.push_back(std::move(river));
        }
        std::erase_if(art.strokes,[](const auto& line) {
            return line.layer==FreeComposition::Stream || line.layer==FreeComposition::Bar;
        });
        auto systems=MergeRiverPaths(map,std::move(paths));
        // Wide through systems can divide the playable land just like
        // an open basin. Survey their complete banks together before
        // shaping any one river. Districts are fitted to the resulting
        // curves, so there are no fixed home sites at this point.
        Rows landings;
        if (Connectivity::Main(water.settlement.connectivity)) {
            const auto waterFrame=WaterSurveyFrame(art.waterOrder);
            water.approaches=PlanMainlandLandings(waterFrame ? *waterFrame : map,systems,landings);
        }
        // Keep macro edits out of the other rivers' actual shoulders.
        // Recompute the clearance of each accepted body from its new rims.
        const auto shoulder=[&](const WaterBody& body) {
            // The established bank owns a diamond and the incoming
            // survey checks a square. Each guide lies one axial step
            // outside its wet cells. A square around both over-locks
            // long diagonal banks, even on the river's own wet side.
            const auto apron=ExpandRegionRims(map,body.rims,ShoreClearance+2,false);
            return MapInterior(map,ExpandRegionRims(map,apron,ShoreClearance));
        };
        std::vector<Rows> margins;
        if (systems.size()>1)
            for (const auto& body:systems) margins.push_back(shoulder(body));
        for (auto& river:systems) {
            const auto start=river.course.front();
            const auto current=water.regions.size();
            Rows reserved=landings;
            for (std::size_t j=0;j<margins.size();++j) if (j!=current)
                reserved.insert(reserved.end(),margins[j].begin(),margins[j].end());
            std::string issue;
            if (!landings.empty() && margins.size()>1) reserved=UnionRegionSpans(std::move(reserved));
            if (!PlanBody(map,water,std::move(river),reserved,&issue))
                return Reject("river network "+issue,start);
            const auto& body=water.regions.back();
            if (current+1<margins.size()) margins[current]=shoulder(body);
            const auto record=[&](const auto& path) {
                const int id=Place("river",All(),Position(path.front()),Position(path.back()));
                auto& line=art.strokes.emplace_back(FreeComposition::Stroke{FreeComposition::Stream,{}});
                for (auto at:path) {
                    const double breadth=Breadth(body,at,water.target/total);
                    plan.stations.push_back({id,at,breadth});
                    line.path.push_back({at.x+.5,at.y+.5,.5*breadth});
                }
            };
            record(body.course);
            for (const auto& path:body.joinedRivers) record(path);
        }
        if (!FitBankSeats(water,normal,along)) return Reject("unavailable river districts",centre.Cell());
        std::vector<int> districts;
        for (int k=0;k<n;++k) {
            const int id=Place("bank",Group(k),Position(plan.seats[k*members].slot.target),centre);
            districts.push_back(id);
            for (int j=0;j<members;++j) plan.seats[k*members+j].place=id;
        }
        Relate(districts);
        plan.arrangement=systems.size()<curves.size() ? "joined-rivers" : "independent-rivers";
        if (circuit && free && std::ranges::any_of(water.regions,[](const WaterBody& r){
            return std::ranges::any_of(r.rims,[](const Contour& rim){return TwiceDirectedArea(rim.Edges())>0;});
        })) art.landmark="river-loop";
        SurveyRiverFloor(circuit,bundle>1 && art.shoreContact && systems.size()==1);
        return SurveyPlots(water.SurveyExtent(map));
    }

    // Survey a common envelope after joining all the arms. A bank
    // containing several homes need not be a copy of another bank.
    void SurveyRiverFloor(bool circuit,bool sharedBed) {
        auto& art=plan.composition;
        const bool linked=Connectivity::Main(water.settlement.connectivity);
        const bool datum=art.land==8;
        if (!relief || circuit || (!sharedBed && (art.waterOrder!=n ||
            (!linked && art.shoreContact!=1. && !datum))) ||
            (!datum && StudioRandom(shapeSeed,"river-incision")()<=.62)) return;
        if (sharedBed) art.shoreContact=1.;
        art.valley.channel=true;
    }

    // Both sides of a through system are ordered from one terminal
    // to the other. Reflection preserves their ends, a half-turn
    // exchanges them. A fork adds a third, shared landing.
    enum class Course { Valley, Fork, Meander };
    bool Channel(Vec normal,int width,Course form,bool fixedBanks) {
        // Convert the studio trunk to the native river's inlet, bend
        // stations and outlet. The river planner owns bank clearances.
        const auto first=std::ranges::find(plan.composition.strokes,FreeComposition::Stream,
            &FreeComposition::Stroke::layer);
        if (first==plan.composition.strokes.end()) throw std::logic_error("missing river spine");
        const auto at=[&](double t) {
            const auto& pt=first->path[std::size_t(std::lround(t*(first->path.size()-1)))];
            return Vec{pt.x,pt.y}-centre;
        };
        auto axis=normal.Side();
        if (form==Course::Meander && !fixedBanks) {
            axis=Unit(at(0));
            normal=axis.Side()*(Dot(normal,axis.Side())<0?-1.:1.);
        } else if (Dot(axis,at(0))<0) axis=axis*(-1.);
        // Use the gaps between the player spokes for a lower-order
        // channel. Stay off the corners where a wide mouth would cross
        // two frame edges, and keep a complete plot on each side.
        const bool interleaved=n>2 && n%2==0;
        if (interleaved) {
            const double step=Pi/4;
            axis=Polar((std::floor(std::atan2(axis.y,axis.x)/step)+.5)*step);
            normal=axis.Side();
        }
        auto source=LastRiverStation(axis);
        const auto mouth=LastRiverStation(axis*(-1.));
        const int river=Place("river",All(),centre,Position(mouth));
        const auto salt=Salt(river);
        std::vector<Point> bends;
        Vec join=centre;
        // Extra water belongs downstream, not in both headwaters.
        const bool broad=plan.composition.estuary && width>reach/3;
        // Size the channel at its widest bridgeable reach before the
        // flare. Reserve room on both banks for settlements and landings.
        const double channelRoom=(Position(LastRiverStation(normal))-centre).Length()-2*(home+bankRoom);
        const int streamBudget=broad ? int(2*reach*std::clamp(channelRoom,double(ShoreClearance),
            double(BridgeSpan::MaximumWoodRows-2*(BankApproach::Setback+CliffPortApproach)))) : water.target;
        if (broad) width=std::max(ShoreClearance,int(streamBudget/(2*reach)));
        int share=0;
        double swing=0;
        if (form==Course::Fork) {
            // One downstream reach, two distinct entrances on the
            // catchment boundary. Keep the central bank wide enough
            // for a pair of independent crossings.
            const auto& arm=(first+plan.composition.waterOrder)->path;
            const auto tip=Vec{arm.back().x,arm.back().y}-centre;
            const auto root=Vec{arm.front().x,arm.front().y}-centre;
            // A fork pointing into a corner can consume the two outer
            // districts. Allow the headwaters to diverge only as far as
            // the remaining transverse plot and shore room permit.
            // For a transverse section parallel to a side of the frame
            // the bank does not narrow upstream. At a corner both
            // supporting lines cut into it at once.
            const double taper=std::abs((normal.x+normal.y)*(normal.x-normal.y));
            const double spreadLimit=broad ? std::lerp(1.,std::clamp(channelRoom/reach,.5,1.),taper) : 1.;
            const double spread=interleaved ? std::tan(2*Pi/std::max(8,n)) :
                std::clamp(std::abs(Dot(tip,normal))/reach,.5,spreadLimit);
            source=LastRiverStation(Unit(axis+normal*spread));
            // Keep an identifiable stem before the receiving water.
            // A large downstream pool must not drown the junction.
            const double upstreamLimit=broad ? double(ShoreClearance) : -home;
            join=centre+axis*(interleaved ? 0. : std::clamp(Dot(root,axis),upstreamLimit,home));
            bends.push_back(join.Cell());
            bends.push_back((join-axis*(reach*.45)).Cell());
            const auto upstream=(join-Position(source)).Length();
            const auto downstream=(join-Position(mouth)).Length();
            const double length=downstream+2*upstream;
            // Match the two inlet sections. Charge the downstream flare
            // against the common quota instead of widening one source.
            const double flare=plan.composition.estuary ? 2. : 1.;
            share=int(std::lround(streamBudget*upstream/(2*upstream+flare*downstream)));
            width=std::max(4,int(std::lround(streamBudget/length)));
        } else if (form==Course::Meander) {
            // One crest and its opposite trough, joined through the
            // middle. Local bends, width and both banks remain free.
            const auto bend=at(.58);
            swing=std::clamp(Dot(bend,normal),-.4*reach,.4*reach);
            if (plan.composition.landmark=="meander")
                swing=std::copysign(std::max(std::abs(swing),.30*reach),swing);
            if (interleaved) {
                const double drift=std::max(0.,(reach-home)*std::sin(Pi/players)-home-ShoreClearance-width*.5);
                swing=std::clamp(swing,-drift,drift);
            }
            const double lengthAxis=(Position(source)-centre).Length();
            const double along=fixedBanks ? .45*lengthAxis : std::clamp(Dot(bend,axis),.25*reach,.65*reach);
            if (fixedBanks) {
                for (const auto& seat:plan.seats) {
                    const double room=std::abs(Dot(Position(seat.slot.target)-centre,normal))-home-ShoreClearance-width;
                    swing=std::copysign(std::min(std::abs(swing),std::max(0.,room)),swing);
                }
            }
            const auto offset=axis*along+normal*swing;
            auto lower=offset;
            auto middle=centre;
            if (!action.Enabled()) {
                StudioRandom stations(shapeSeed,"river-stations");
                lower=axis*(along*(.74+.52*stations()))+normal*(swing*(.61+.61*stations()));
                middle=centre+normal*((stations()-.5)*.21*reach);
            }
            bends={(centre+offset).Cell(),middle.Cell(),(centre-lower).Cell()};
            const double length=(Position(source)-centre-offset).Length()+(centre+offset-middle).Length()+
                (middle-centre+lower).Length()+(Position(mouth)-centre+lower).Length();
            width=std::max(4,int(std::lround(water.target/length)));
        } else {
            // In a reflection the two copies meet on the axis. Preserve
            // their common longitudinal station, not a one-sided bend.
            bends.push_back((centre+axis*std::clamp(Dot(at(.58),axis),-.5*reach,.5*reach)).Cell());
        }
        const auto profile=interleaved ? ValleyProfile::CentralPool :
            form==Course::Meander && action.Enabled() ? ValleyProfile::Reversible :
            plan.composition.estuary ? ValleyProfile::Estuary : ValleyProfile::Outlet;
        RiverMargins margins;
        auto course=PlanRiverReach(map,width,salt,source,mouth,bends,streamBudget-share,profile,
            form==Course::Fork ? RiverDestination::ThroughJunction : RiverDestination::Boundary,
            form==Course::Fork ? &margins.trunk : nullptr);
        if (course.course.empty()) return Reject("empty river from perimeter",source);
        if (form==Course::Fork) {
            const auto point=join.Cell();
            // The two headwaters reflect about the trunk even if the
            // player orbit rotates by a different angle.
            const auto reflect=[&](Point p) {
                if (action.Reflection()) return action.Map(p);
                const auto v=Position(p)-centre;
                return (centre+v-normal*(2.*Dot(v,normal))).Cell();
            };
            const auto across=Position(reflect(source))-centre;
            const auto inlet=action.Enabled() ? across :
                across+normal*((StudioRandom(shapeSeed,"fork-inlet")()-.5)*.42*reach);
            const auto from=LastRiverStation(Unit(inlet));
            // Both sources own their approach to the same surveyed
            // station. End inside the main stem, retaining the terminal
            // tangent and a real overlap under the common bank union.
            const auto opposite=reflect(course.course[std::size_t(
                std::ranges::find(course.course,point)-course.course.begin())/2]);
            const std::array via{action.Enabled() ? opposite : (Position(opposite)+(inlet-across)*.5).Cell()};
            auto branch=PlanRiverReach(map,width,CoordinateHash(from.x,from.y,salt),from,point,
                via,share,interleaved ? ValleyProfile::UpperPool : ValleyProfile::Headwater,RiverDestination::Basin,
                &margins.arm);
            if (branch.course.empty()) return Reject("empty tributary from perimeter",from);
            std::string issue;
            auto joined=JoinTributary(map,course,std::move(branch),width,
                water.target+width*int(reach*.5),TributarySource::MapEdge,&issue,&margins);
            if (!joined) return Reject("invalid tributary junction, "+issue,point);
            course=std::move(*joined);
            const int id=Place("tributary",All(),Position(from),Position(point),river);
            for (auto p : course.tributaries.back()) plan.stations.push_back({id,p,Breadth(course,p,width)});
            Place("confluence",All(),Position(point),Position(mouth),river);
        }
        if (broad) {
            // Sweep a curved shore upstream. Charge only the additional
            // land it covers, never the underlying channel a second time.
            const auto dry=MapInterior(map,CombineRegionRims(MapRims(map),course.rims,RimOperation::Subtract));
            const int need=water.target-RegionArea(map,MapInterior(map,course.rims));
            const double span=map.Extent();
            const double bend=reach*Draw(.08,.24);
            const auto arc=[&](double cross) { return bend*(1.-std::cos(Pi*cross/reach)); };
            std::vector<double> stations;
            for (auto row:dry) for (int x=row.first;x<row.past;++x) {
                const auto delta=Position({x,row.y})-centre;
                stations.push_back(Dot(delta,axis)+arc(Dot(delta,normal)));
            }
            if (need<=0 || need>=int(stations.size())) return Reject("invalid downstream area",mouth);
            auto lip=stations.begin()+need-1;
            std::nth_element(stations.begin(),lip,stations.end());
            std::vector<GuideSection> outlet;
            for (double t=-span;t<=span;++t) {
                const auto station=centre+normal*t+Vec{.5,.5};
                const auto nearBank=station+axis*(*lip-arc(t)),farBank=station-axis*span;
                outlet.push_back({{nearBank.x,nearBank.y},{farBank.x,farBank.y},int((nearBank-farBank).Length())});
            }
            auto shore=SectionRims(map,outlet,salt,false);
            // A shallow cut across a frame corner can leave a detached
            // tip outside LocalSize. Only the mouth-bearing component
            // belongs to this downstream reach.
            auto bays=RegionComponents(MapInterior(map,shore));
            const Point mouthPoint=course.course.back();
            const auto touches=[&](const Rows& bay) {
                return std::ranges::any_of(Direction,[&](Point d){return Covers(bay,mouthPoint+d);});
            };
            auto receiving=std::ranges::find_if(bays,[&](const Rows& bay) {
                return Covers(bay,mouthPoint);
            });
            if (receiving==bays.end()) {
                // Scanline rounding can leave a one-cell seam on the exact
                // centreline point. Only use a bordering bay when its owner is unique.
                const auto adjacent=std::ranges::count_if(bays,touches);
                if (adjacent!=1) return Reject("outlet misses unique receiving shore",mouth);
                receiving=std::ranges::find_if(bays,touches);
            }
            course.seaBasins=bays.size()==1 ? std::move(shore) : OutlineRegionSpans(*receiving,false);
            course.rims=CombineRegionRims(course.rims,course.seaBasins,RimOperation::Join,false);
        }
        course.reversible=action.Enabled() && form==Course::Meander;
        course.equalHeadwaters=action.Enabled() && form==Course::Fork;
        if (broad) {
            // The two banks are the only approaches around an open
            // basin. Keep a playable landing between cliff and water.
            plan.foreland=MapInterior(map,ExpandRegionRims(map,course.rims,ShoreClearance+CliffPortApproach));
        }
        std::string issue;
        Rows landings;
        if (course.openMouths.size()>=2 && Connectivity::Main(water.settlement.connectivity)) {
            const auto waterFrame=WaterSurveyFrame(plan.composition.waterOrder);
            water.approaches=PlanMainlandLandings(waterFrame ? *waterFrame : map,std::span(&course,1),landings);
        }
        if (!PlanBody(map,water,std::move(course),landings,&issue)) return Reject("unsupported channel "+issue,mouth);
        plan.arrangement=form==Course::Fork ? (plan.composition.estuary ? "tidal-confluence" : "confluence") :
            form==Course::Meander ? "meander" : plan.composition.estuary ? "estuary" : "river";
        const auto& body=water.regions.front();
        for (auto p : body.course) plan.stations.push_back({river,p,Breadth(body,p,width)});
        const double spacing=std::min(reach*.62,(2*reach-3*home)/members);
        const double radius=std::min(reach*.62,std::sqrt(std::max(0.,
            std::pow(reach-home-ShoreClearance,2)-std::pow(.5*spacing*(members-1),2))));
        std::vector<int> banks;
        for (int k=0;k<n;++k) {
            const auto midway=centre+Aim(normal,k)*radius;
            const int id=Place("bank",Group(k),midway,centre);
            banks.push_back(id);
            for (int j=0;j<members;++j) {
                if (fixedBanks || n!=2 || (form==Course::Fork && !action.Reflection())) {
                    plan.seats[k*members+j].place=id;
                    continue;
                }
                const double station=(j-.5*(members-1))*spacing;
                const double offset=form==Course::Meander ? swing*std::sin(Pi*station/reach)*.42 :
                    form==Course::Fork ? std::max(0.,station)*.22 : 0.;
                Seat(k,j,centre+normal*(radius+offset)+axis*station,id,0);
            }
        }
        Relate(banks);
        if (!fixedBanks && (form!=Course::Valley || plan.composition.estuary) && !FitBankSeats(water,normal,axis)) return Reject("unavailable bank plots",join.Cell());
        if (n!=2 || (form==Course::Fork && !action.Reflection()))
            for (int k=0;k<n;++k) plan.places[banks[k]].inside=plan.seats[k*members].slot.target;
        if (!action.Enabled()) SurveyRiverFloor(false,false);
        return true;
    }

    // A waterfall already defines its upper platform. Give that
    // same platform a dry shoulder big enough to carry a home on
    // each occupied bank. Its lips, sources and wet footprint stay
    // intact. The two landings may extend different distances.
    bool ReachHomes(const WaterPlan& rivers,std::vector<RegionGuide>& terraces) {
        if (rivers.drops.empty() || terraces.size()<2 || !members) return false;
        // A reflection can share a reach. A half turn exchanges the
        // two inflows, so measure each home from its own downstream lip.
        struct Bank {
            std::size_t reach,shelf;
            Vec lip,up;
            double length;
            Rows old;
            std::vector<Contour> extended;
            double Station(Vec p) const { return Dot(p-lip,up); }
        };
        std::vector<Bank> banks;
        for (const auto& [high,low]:rivers.drops) {
            const auto& inlet=rivers.regions.at(high);
            const auto& outlet=rivers.regions.at(low);
            if (inlet.level!=4 || outlet.level!=0) continue;
            if (inlet.course.empty() || outlet.course.empty()) return false;
            const auto lip=Position(inlet.course.back());
            auto up=Unit(lip-Position(outlet.course.front()));
            if (plan.basin) {
                up=Position(plan.basin->Axis());
                if (Dot(up,lip-centre)<0) up=up*(-1.);
            }
            const auto length=Dot(Position(inlet.course.front())-lip,up);
            if (length<2*home) return false;
            const auto shelf=std::ranges::find_if(terraces,[&](const auto& r) {
                return !r.parent && r.heightDifference==4 && Covers(r.rims,inlet.course.back());
            });
            if (shelf==terraces.end()) return false;
            banks.push_back({high,std::size_t(shelf-terraces.begin()),lip,up,length,
                MapInterior(map,shelf->rims),shelf->rims});
            if (!plan.basin) break;
        }
        if (banks.size()!=std::size_t(plan.basin ? n : 1)) return false;
        const auto index=[&](int k){return plan.basin ? k : 0;};
        int dry=0;
        Rows blocked=rivers.SurveyExtent(map);
        for (std::size_t i=1;i<terraces.size();++i) {
            // Nested tiers already lie inside the parent footprint.
            if (!terraces[i].parent) dry+=RegionArea(map,MapInterior(map,terraces[i].rims));
            if (std::ranges::any_of(banks,[&](const Bank& b){return b.shelf==i;})) continue;
            const auto band=MapInterior(map,ExpandRegionRims(map,terraces[i].rims,ShoreClearance));
            blocked.insert(blocked.end(),band.begin(),band.end());
        }
        for (const auto& body : rivers.regions)
            if (body.level>0) dry-=RegionArea(map,MapInterior(map,body.rims));
        const int balance=relief-dry;
        if (balance<n*Pi*home*home) return false;
        blocked=UnionRegionSpans(std::move(blocked));
        const auto courseAt=[&](const Bank& bank,double u) {
            const auto& course=rivers.regions[bank.reach].course;
            return Position(*std::ranges::min_element(course,{},[&](Point q) {
                return std::abs(bank.Station(Position(q))-u);
            }));
        };
        const auto& first=banks.front();
        // Move a whole group transversely onto the reach. No member
        // changes its order along the bank. The admissible depth of
        // a shoulder depends on the remaining dry area and its width.
        int member=-1;
        double score=std::numeric_limits<double>::max();
        Point plot{};
        // The disk itself reaches one radius toward the bank. Only a
        // residual gap beyond that disk consumes additional strip area.
        const double extend=home+(balance/n-Pi*home*home)/(2*home+ShoreClearance);
        for (int j=0;j<members;++j) {
            const auto original=Position(plan.seats[j].slot.target);
            const double u=std::clamp(first.Station(original),home,first.length-home);
            const auto at=original+first.up*(u-first.Station(original));
            const auto aim=courseAt(first,u);
            const auto axis=Unit(aim-at);
            for (int i=0;i<(aim-at).Length();++i) {
                const auto p=(at+axis*i).Cell();
                const auto d=Position(p)-original;
                const double cost=Dot(d,d);
                if (cost>=score) continue;
                bool fits=true;
                for (int k=0;k<n && fits;++k) {
                    const auto q=Position(action.Plot(p,k));
                    const auto& bank=banks[index(k)];
                    const double pos=bank.Station(q);
                    if (pos<home || pos>bank.length-home) { fits=false; break; }
                    const auto near=courseAt(bank,pos);
                    const auto along=Unit(near-q);
                    if (!Covers(bank.old,(q+along*std::min(extend,(near-q).Length())).Cell())) { fits=false; break; }
                    const auto order=bank.Station(Position(plan.seats[k*members+j].slot.target));
                    for (int r=0;r<members;++r) if (r!=j) {
                        const auto other=Position(plan.seats[k*members+r].slot.target);
                        if ((order-bank.Station(other))*(pos-bank.Station(other))<=0 ||
                            (q-other).Length()<2*home+ShoreClearance) fits=false;
                    }
                    Rows disk;
                    HomeRoom(disk,q,home);
                    for (auto row : disk) for (int x=row.first;x<row.past;++x)
                        if (Covers(blocked,{x,row.y}) || !map.FitsInteriorShelf({x,row.y},0,4)) fits=false;
                }
                if (fits) { member=j; score=cost; plot=p; }
            }
        }
        if (member<0) return false;
        for (int k=0;k<n;++k) plan.seats[k*members+member].slot.target=action.Plot(plot,k);
        // Retain every other home on its original shelf. This is a
        // land-use exclusion, independent of the approach finally used.
        Rows others;
        for (int i=0;i<players;++i) if (i%members!=member)
            HomeRoom(others,Position(plan.seats[i].slot.target),home+ShoreClearance);
        others=UnionRegionSpans(std::move(others));
        std::vector<int> shoulders;
        for (int k=0;k<n;++k) {
            auto& bank=banks[index(k)];
            auto& extended=bank.extended;
            const auto& old=bank.old;
            const auto available=[&](Point p) {
                return map.FitsInteriorShelf(p,0,4) && !Covers(others,p) &&
                    (Covers(old,p) || !Covers(blocked,p));
            };
            const int player=k*members+member;
            auto& h=plan.seats[player];
            const auto homeAt=Position(h.slot.target);
            const double u=bank.Station(homeAt);
            const auto current=courseAt(bank,u);
            const auto delta=current-homeAt;
            const auto dir=Unit(delta);
            const double run=delta.Length();
            if (!run) return false;
            Rows needed;
            Outlook wing;
            bool joined=false;
            for (int step=0;step<=run;++step) {
                const auto at=homeAt+dir*step;
                const double width=std::lerp(home,home*.5,step/run);
                HomeRoom(needed,at,width);
                if (step%ShoreClearance==0) wing.Add(at,width+ShoreClearance);
                if (Covers(old,at.Cell())) { joined=true; break; }
                if (!available(at.Cell())) return false;
            }
            if (!joined) return false;
            needed=UnionRegionSpans(std::move(needed));
            // On the broad side, part of a station may already be
            // covered by the upper reach. Only the exposed dry wing
            // is new terrain. Never pinch another home to make it fit.
            for (const auto r : needed) for (int x=r.first;x<r.past;++x)
                if (!available({x,r.y})) return false;
            const auto target=int(RegionArea(map,needed)+run*ShoreClearance);
            const int pad=int(2*home);
            Point a=homeAt.Cell(),b=current.Cell();
            Point from{std::min(a.x,b.x)-pad,std::min(a.y,b.y)-pad};
            Point to{std::max(a.x,b.x)+pad,std::max(a.y,b.y)+pad};
            const auto rows=SelectAnchoredPlateau(map,needed,from,to,CoordinateHash(a.x,a.y,shapeSeed),
                {},ShoreClearance,target,available,wing);
            const auto lobe=OutlineRegionSpans(rows,true);
            extended=CombineRegionRims(extended,lobe,RimOperation::Join);
            if (extended.size()!=1 || !Covers(extended,a)) return false;
            const int id=Place("upper-bank",1u<<player,homeAt,current,h.place,4,0);
            Record(id,wing);
            plan.places[id].reach=bank.reach+1;
            shoulders.push_back(id);
            h.place=id;
            h.level=h.slot.preferredLevel=4;
        }
        int added=0;
        for (const auto& bank:banks) {
            added+=RegionArea(map,MapInterior(map,bank.extended))-RegionArea(map,bank.old);
            if (plan.basin && ClipContourToMap(map,bank.extended.front()).size()!=1) return false;
        }
        if (added>balance) return false;
        if (banks.size()>1 && !CombineRegionRims(ExpandRegionRims(map,banks.front().extended,ShoreClearance),
                banks.back().extended,RimOperation::Intersect).empty()) return false;
        Relate(shoulders);
        plan.foreland.clear();
        if (!SurveyPlots(rivers.SurveyExtent(map))) return false;
        for (auto& bank:banks) terraces[bank.shelf].rims=std::move(bank.extended);
        return true;
    }

    // Classify the whole terminal pair before drawing uplands. On a
    // level reach the two main banks are distinct districts. Choose
    // the same residents on either side, then let each bend provide
    // its own space and direction to the water.
    // The pair belongs to a common section, even near a tight bend
    // where the opposite bank of the next reach can be closer.
    static double Breadth(const WaterBody& body,Point p,double fallback) {
        double best=std::numeric_limits<double>::max(),width=fallback;
        for (std::size_t i=1;i<body.bankWidths.size();i+=2) {
            const auto& left=body.bankWidths[i-1];
            const auto& right=body.bankWidths[i];
            const auto d=(Position(left.at)+Position(right.at))*.5-Position(p);
            if (Dot(d,d)<best) {
                best=Dot(d,d);
                width=left.width;
            }
        }
        return width;
    }
    // Associate one continuous length of bank with this front. Following
    // station order keeps the spur out of an unrelated arm at a fork.
    Outlook BankShoulder(const WaterBody& river,Vec homeAt,Vec foot,double radius) const {
        const std::vector<Point>* arm=&river.course;
        for (const auto& points : river.tributaries)
            if (std::ranges::find(points,foot.Cell())!=points.end()) arm=&points;
        const auto at=std::ranges::find(*arm,foot.Cell());
        const auto facing=Unit(homeAt-foot);
        Outlook zone;
        for (const int dir : {-1,1}) {
            double along=0;
            auto last=foot;
            for (auto j=at-arm->begin();j>=0 && j<std::ssize(*arm);j+=dir) {
                const auto p=Position((*arm)[j]);
                along+=(p-last).Length();
                if (along>radius || Dot(homeAt-p,facing)<=0) break;
                last=p;
                const double bank=Breadth(river,p.Cell(),0)*.5+ShoreClearance;
                // Wider reaches get a low floodplain, narrows a projecting
                // nose. No hard offset is imposed on the native shore.
                const double span=radius*(1-.5*along/radius)*.5;
                const auto q=p+facing*(bank+std::min(span,bank));
                if ((q-homeAt).Length()<2*radius && (j!=at-arm->begin() || dir>0))
                    zone.Add(q,span);
            }
        }
        return zone;
    }
    // A role owns a complete orbit of raised homes. Reserve low neighbours
    // and the real water envelope before growing the representative shelf.
    bool RoleHeights(const WaterPlan& rivers,bool districts,std::span<const RegionGuide> banks={}) {
        const auto& art=plan.composition;
        const int base=banks.empty() ? 0 : 4;
        if (!action.Exact() || members<2 || !rivers.settlement.connectivity || !rivers.drops.empty())
            return false;
        // Individual home shelves would consume the common datum before
        // the basin survey can cut it. Keep the plots on the upper face.
        if (!base && (art.upperBanks || (art.land==8 && !art.pool.innerArea) ||
            (art.pool.limit && !districts) || !art.divides.empty() ||
            !art.valley.cuts.empty() || std::ranges::any_of(plan.places,[](const auto& p){return p.step!=0;})))
            return false;
        const bool axes=rivers.settlement.formation==StartPlan::Formation::AxesCorners;
        const double draw=StudioRandom(shapeSeed,"home-relief")();
        if (!districts && !axes && draw>.54) return false;
        // A bank already has a separate apron around its cuts. Reserve
        // the full plot plus a cell for disk rounding on that shelf;
        // keep the full inter-plot and shoreline clearances below.
        const double radius=districts ? std::ceil(std::sqrt(area/Pi))+(base ? 1 : 2) : home+3;
        const int cost=int(std::ceil(Pi*radius*radius));
        if (relief<n*cost) return false;
        const int count=districts ? std::clamp(relief/(2*n*cost),1,members/2) :
            (members>=4 && draw<.27 && relief>=2*n*cost ? 2 : 1);
        const int budget=std::min(relief/(count*n),int(cost*(districts ? 2.3 : 1.55)));
        Rows held=rivers.SurveyExtent(map);
        if (base) {
            auto buffer=MapInterior(map,ExpandRegionRims(map,art.valley.cuts,MinimumPlateauSection));
            held.insert(held.end(),buffer.begin(),buffer.end());
            held=UnionRegionSpans(std::move(held));
        }
        // Round off the approach to the playable edge. The core keeps
        // its ordinary skirt, while the outer wings turn inland instead
        // of tracing a straight chord along the LocalSize limit.
        const auto bankFits=[&](Point p,Point center) {
            const auto d=p-center;
            const int coreRadius=int(std::ceil(std::sqrt(double(StartPlot::DiskSquared(area)))));
            const int extra=std::clamp(int(std::hypot(d.x,d.y))-coreRadius,0,MinimumPlateauSection);
            return map.FitsInteriorShelf(p,base,base+4,MinimumPlateauSection+extra);
        };
        // The projected skirt can clip the outside of a growth disk
        // without touching its core. Keep only its common playable rows
        // across the orbit, requiring the full requested area in each.
        const auto commonBankPlot=[&](Rows& room,Point center) {
            Rows disk;
            HomeRoom(disk,Position(center),radius);
            int cells=0;
            for (auto row:disk) {
                const auto fits=[&](int x) {
                    for (int turn=0;turn<n;++turn)
                        if (!bankFits(action.Map({x,row.y},turn),action.Map(center,turn))) return false;
                    return true;
                };
                // Each projected LocalSize is convex along a row.
                while (row.first<row.past && !fits(row.first)) ++row.first;
                while (row.first<row.past && !fits(row.past-1)) --row.past;
                if (row.first<row.past) {
                    cells+=row.past-row.first;
                    room.push_back(row);
                }
            }
            if (cells<area) return false;
            Rows diskCore;
            DiskRows(diskCore,Position(center),StartPlot::DiskSquared(area));
            for (auto row:diskCore) if (!Covers(room,{row.first,row.y}) ||
                !Covers(room,{row.past-1,row.y})) return false;
            return true;
        };
        std::vector<std::pair<double,int>> candidates;
        for (int j=0;j<members;++j) {
            double gap=map.Extent();
            for (int i=j;i<players;i+=members) {
                const auto at=Position(plan.seats[i].slot.target);
                Rows required;
                if (base) {
                    if (!commonBankPlot(required,plan.seats[i].slot.target)) gap=0;
                } else HomeRoom(required,at,radius+1);
                for (auto row:required) for (int x=row.first;x<row.past;++x)
                    if (!map.FitsInteriorShelf({x,row.y},base,base+4) || Covers(held,{x,row.y}) ||
                        (art.landmark=="parallel" && art.PassageDistance({x,row.y},false)<=0.)) gap=0;
                for (int t=0;t<players;++t) if (i!=t)
                    gap=std::min(gap,(at-Position(plan.seats[t].slot.target)).Length());
            }
            if (gap>2*radius+ShoreClearance)
                candidates.emplace_back(axes ? -double(j) : StudioRandom(shapeSeed+j,"home-priority")(),j);
        }
        if (candidates.empty()) return false;
        std::ranges::sort(candidates,std::greater{});
        for (int index=0;index<std::min(count,int(candidates.size()));++index) {
            const int j=candidates[index].second;
            Rows avoid=held;
            for (int i=1;i<players;++i) {
                const int peer=(i+j)%players;
                HomeRoom(avoid,Position(plan.seats[peer].slot.target),radius+ShoreClearance);
            }
            avoid=UnionRegionSpans(std::move(avoid));
            const auto hub=Position(plan.seats[j].slot.target);
            Vec goal=centre;
            if (districts) {
                double distance=map.Extent();
                for (const auto& h:plan.seats) {
                    const auto other=Position(h.slot.target);
                    const auto d=(other-hub).Length();
                    if (d>0 && d<distance) { distance=d; goal=other; }
                }
            }
            const auto tip=hub+Unit(goal-hub)*(radius*(districts ? 1.6 : 1.));
            std::vector<int> group;
            for (int k=0;k<n;++k) {
                const int i=k*members+j;
                auto& seat=plan.seats[i];
                const auto at=Position(seat.slot.target);
                const int id=Place("spur",1u<<i,at,Turn(tip,k),seat.place,4,1);
                Rows room;
                // Plot rotates a 6x6 foundation around its half-cell centre.
                // Pull every image's disk back to the representative before
                // growing it, including the one-cell differences from Map.
                if (base) {
                    if (!commonBankPlot(room,seat.slot.target)) return false;
                } else HomeRoom(room,at,radius);
                std::span<const Contour> support;
                if (base) {
                    for (const auto& bank:banks)
                        if (Covers(bank.rims,seat.slot.target)) { support=bank.rims; break; }
                    if (support.empty()) return false;
                }
                if (!k) {
                    for (int turn=1;turn<n;++turn) {
                        const Point peer=plan.seats[turn*members+j].slot.target;
                        if (base) {
                            Rows image;
                            if (!commonBankPlot(image,action.Map(peer,-turn))) return false;
                            room.insert(room.end(),image.begin(),image.end());
                        } else HomeRoom(room,Position(action.Map(peer,-turn)),radius);
                    }
                    Outlook zone;
                    zone.Add(hub,radius);
                    zone.Add(tip,radius*(districts ? .9 : .65));
                    if (!Shelf(id,zone,budget,room,[&](Point p){
                        // An inland valley can have a common upper
                        // floor without a separate raised Place. Check
                        // the representative at its real datum too.
                        if (Covers(avoid,p)) return false;
                        if (art.landmark=="parallel" && art.PassageDistance(p,false)<=0.) return false;
                        for (int turn=0;turn<n;++turn) {
                            const auto q=action.Map(p,turn);
                            const auto center=plan.seats[turn*members+j].slot.target;
                            if (!(base ? bankFits(q,center) : map.FitsInteriorShelf(q,0,4)) || Covers(held,q))
                                return false;
                        }
                        return true;
                    },support)) return false;
                } else {
                    plan.shelves[id].rims=action.Images(plan.shelves[group.front()].rims,k);
                }
                const auto& rims=plan.shelves[id].rims;
                const auto inside=MapInterior(map,rims);
                for (auto row:room) for (int x=row.first;x<row.past;++x)
                    if (!Covers(inside,{x,row.y})) return false;
                for (auto row:inside) for (int x=row.first;x<row.past;++x)
                    if (!map.FitsInteriorShelf({x,row.y},base,base+4) || Covers(held,{x,row.y}) ||
                        (base && !Covers(support,{x,row.y}))) return false;
                const auto apron=MapInterior(map,ExpandRegionRims(map,rims,ShoreClearance));
                held.insert(held.end(),apron.begin(),apron.end());
                held=UnionRegionSpans(std::move(held));
                seat.level=seat.slot.preferredLevel=base+4;
                seat.place=id;
                group.push_back(id);
            }
            Relate(group);
        }
        return true;
    }

    bool BankHeights(const WaterPlan& rivers) {
        if (rivers.regions.size()!=1 || !rivers.drops.empty() || n!=2) return false;
        const auto& river=rivers.regions.front();
        if (river.course.empty() || relief<=n*Pi*home*home) return false;
        const auto shore=rivers.SurveyExtent(map);
        std::vector<Point> line=river.course;
        for (const auto& arm : river.tributaries) line.insert(line.end(),arm.begin(),arm.end());
        const auto nearest=[&](Vec at) {
            return Position(*std::ranges::min_element(line,{},[&](Point p) {
                const auto d=Position(p)-at;
                return Dot(d,d);
            }));
        };
        // An approach can be on the concave or convex side of a
        // meander. Compare the free breadth at all proposed plots.
        std::vector<std::pair<double,int>> choices;
        for (int j=0;j<members;++j) {
            double minimal=reach;
            for (int k=0;k<n;++k) {
                const auto at=Position(plan.seats[k*members+j].slot.target);
                Rows rows;
                HomeRoom(rows,at,home);
                for (auto row : rows) for (int x=row.first;x<row.past;++x)
                    if (Covers(shore,{x,row.y}) || !map.FitsInteriorShelf({x,row.y},0,4)) minimal=0;
                minimal=std::min(minimal,(nearest(at)-at).Length());
            }
            if (minimal>home) choices.emplace_back(minimal,j);
        }
        if (choices.empty()) return false;
        const int member=std::ranges::max_element(choices)->second;
        const double share=std::min(double(relief)/n,Pi*std::pow(reach/(members+1),2));
        const double radius=std::max(home,std::sqrt(share/Pi));
        Rows open=shore;
        for (int i=0;i<players;++i) if (i%members!=member)
            HomeRoom(open,Position(plan.seats[i].slot.target),home+ShoreClearance);
        open=UnionRegionSpans(std::move(open));
        std::vector<int> terraces;
        for (int k=0;k<n;++k) {
            const int player=k*members+member;
            const int bank=plan.seats[player].place;
            const auto at=Position(plan.seats[player].slot.target);
            const auto approach=nearest(at)-at;
            const auto tip=at+Unit(approach)*std::min(approach.Length()-home,radius);
            District district{1u<<player,0u,at,tip,radius,share};
            if (!HomeFront(district,k,{},bank,open,BankShoulder(river,at,nearest(at),radius))) return false;
            terraces.push_back(district.place);
        }
        Relate(terraces);
        return true;
    }

    // The ordinary planner already owns the team distribution and
    // water systems. Keep their order, rivers and falls. Project each
    // requested home onto the nearest usable dry shoulder and group
    // close allies where one continuous shelf can support both.
    bool Neighbourhoods(const WaterPlan& rivers,std::span<const RegionGuide> terraces) {
        if (players<2 || !relief || rivers.settlement.connectivity<=50) return false;
        Rows excludes=rivers.SurveyExtent(map);
        int remaining=relief;
        for (const auto& t : terraces) if (!t.parent && !t.rims.empty()) {
            remaining-=RegionArea(map,MapInterior(map,t.rims));
            auto land=MapInterior(map,ExpandRegionRims(map,t.rims,ShoreClearance));
            excludes.insert(excludes.end(),land.begin(),land.end());
        }
        const double share=double(remaining)/players;
        if (share<Pi*core*core) return false;
        excludes=UnionRegionSpans(std::move(excludes));
        std::vector<Point> options;
        const auto free=[&](Point p) {
            return map.FitsInteriorShelf(p,0,4) && !Covers(excludes,p) ? 0 : -1;
        };
        for (int y=1;y<map.Extent();++y) {
            const auto [first,last]=map.AxisRange(y);
            for (int x=first;x<=last;++x) if (free({x,y})>=0) options.push_back({x,y});
        }
        const int highRoom=int(home+2*ShoreClearance+2);
        const auto room=StartingRoom(map,options,highRoom*highRoom,free);
        const double radius=std::sqrt(share/Pi);
        const double spacing=2*home+ShoreClearance;
        const auto low=Place("plain",All(),centre,centre);
        std::vector<District> districts;
        for (int i=0;i<players;++i) {
            auto& h=plan.seats[i];
            const auto aim=Position(h.slot.target);
            double best=std::numeric_limits<double>::max();
            Point site{};
            for (auto p : options) {
                if (room[map.Index(p)]<home*home) continue;
                const auto d=Position(p)-aim;
                const double cost=Dot(d,d);
                if (cost>=best) continue;
                bool near=false;
                for (int j=0;j<i;++j) if ((Position(p)-Position(plan.seats[j].slot.target)).Length()<spacing) near=true;
                if (!near) { site=p; best=cost; }
            }
            if (best>std::pow(2*radius,2)) return false;
            h.slot.target=site;
            h.slot.preferredLevel=h.level=0;
            h.place=low;
            const auto at=Position(site);
            const unsigned mask=1u<<i;
            auto ally=districts.end();
            if (h.slot.team) ally=std::ranges::find_if(districts,[&](const District& d) {
                if ((d.hub-at).Length()>2*radius) return false;
                for (int j=0;j<i;++j)
                    if ((d.residents&(1u<<j)) && h.slot.team==plan.seats[j].slot.team) return true;
                return false;
            });
            if (ally!=districts.end()) {
                const auto size=std::popcount(ally->residents);
                const auto joint=(ally->hub*size+at)*(1./(size+1));
                const auto p=joint.Cell();
                if (map.Contains(p) && room[map.Index(p)]>=home*home) {
                    ally->residents|=mask;
                    ally->budget+=share;
                    ally->hub=joint;
                    continue;
                }
            }
            districts.push_back({mask,0,at,{},radius,share});
        }
        // Give each district a front toward an actual neighbour.
        // These spaces are not equal sectors. The nearest neighbour
        // can be much closer on one side and be a teammate on another.
        std::vector<Valley> cuts;
        const int count=int(districts.size());
        for (int a=0;a<count;++a) {
            auto& d=districts[a];
            Vec nearest=centre;
            double distance=std::numeric_limits<double>::max();
            for (int b=0;b<count;++b) if (b!=a) {
                const auto length=(d.hub-districts[b].hub).Length();
                if (length<distance) { distance=length; nearest=districts[b].hub; }
            }
            const auto dir=Unit(nearest-d.hub);
            d.side=dir.Side();
            d.shift=Draw(-home,home);
            d.tip=d.hub+dir*std::min(distance*.45,radius*Draw(.8,1.6))+d.side*(d.shift*.5);
            // An upper platform must fit its own nested margin. With
            // a pair of allies the second player keeps the lower shelf.
            if (share>Pi*highRoom*highRoom && (random()&1))
                for (int j=0;j<players;++j) if (d.residents&(1u<<j)) {
                    const auto p=plan.seats[j].slot.target;
                    if (room[map.Index(p)]<highRoom*highRoom) continue;
                    bool clear=true;
                    for (int m=0;m<players;++m) if (m!=j) {
                        const double needed=(d.residents&(1u<<m)) ? highRoom+home :
                            2*highRoom+2*ShoreClearance;
                        if ((Position(plan.seats[m].slot.target)-Position(p)).Length()<needed) clear=false;
                    }
                    if (clear) { d.crown=1u<<j; break; }
                }
        }
        const auto extent=[&](const District& d,Vec toward) {
            double r=home;
            for (int i=0;i<players;++i) if (d.residents&(1u<<i)) {
                const auto offset=Dot(Position(plan.seats[i].slot.target)-d.hub,toward);
                r=std::max(r,offset+((d.crown&(1u<<i)) ? highRoom : core));
            }
            return r;
        };
        for (int a=0;a<count;++a) for (int b=a+1;b<count;++b) {
            const auto& l=districts[a];
            const auto& r=districts[b];
            const auto axis=Unit(r.hub-l.hub);
            const double x=extent(l,axis),y=extent(r,axis*(-1.));
            const double spare=(r.hub-l.hub).Length()-x-y;
            if (spare<ShoreClearance) return false;
            auto v=Between(districts,a,b,x+y);
            v.opening=std::min(v.opening,spare);
            v.offset+=.5*(x-y);
            cuts.push_back(v);
        }
        std::vector<bool> split(count);
        std::ranges::stable_sort(cuts,{},[&](const Valley& v) {
            return (districts[v.a].hub-districts[v.b].hub).Length();
        });
        for (auto& v : cuts) {
            if (split[v.a] || split[v.b]) continue;
            // The empty disc criterion excludes non-neighbours. A
            // common water face can already separate two districts.
            const double size=(v.middle-districts[v.a].hub).Length();
            if (size>2*radius || std::ranges::any_of(districts,[&](const District& d) {
                return (d.hub-v.middle).Length()+ShoreClearance<size;
            })) continue;
            Interpose(districts,std::span(&v,1),excludes,low);
            if (v.rib) split[v.a]=split[v.b]=true;
        }
        plan.arrangement="frontiers";
        for (int i=0;i<count;++i)
            if (!HomeFront(districts[i],i,cuts,low,excludes)) return false;
        return SurveyPlots(excludes);
    }

    // Give a basin an upstream approach of its own. Only the surveyed
    // reach outside the receiving lake is a candidate for a low bridge.
    bool FeedBasin(int id,Vec source,Vec mouth,Vec dir,int supply,const Rows& plots,
        const std::function<bool(Point)>& eligible) {
        const auto salt=Salt(id);
        const double length=(mouth-source).Length();
        const int width=std::clamp(int(supply/(2*length)),ShoreClearance,2*ShoreClearance);
        auto stream=PlanSpringRiver(map,width,salt,source.Cell(),mouth.Cell());
        if (stream.rims.size()!=1 || stream.course.empty()) return false;
        const auto channel=MapInterior(map,stream.rims);
        for (auto row : channel) for (int x=row.first;x<row.past;++x) {
            Point p{x,row.y};
            if (!map.FitsInteriorShelf(p,0,0,bankRoom) || Covers(plots,p)) return false;
        }
        const auto end=stream.course.back();
        const auto target=supply-RegionArea(map,channel);
        if (target<MinimumConnectedRegionArea) return false;
        const auto radius=std::sqrt(target/Pi);
        Outlook basin;
        basin.Add(mouth,radius);
        basin.Add(mouth+dir*radius+dir.Side()*Draw(-radius,radius),radius*Draw(.7,1.2));
        basin.Add(mouth-dir*radius*.5,radius*.75);
        // The submerged tail belongs to the basin. Count its area once.
        const int shared=int(radius*width);
        Rows anchor;
        HomeRoom(anchor,Position(end),width*.5+1);
        auto& place=plan.places[id];
        place.inside=end;
        auto lake=DrawShelf(place,basin,target+shared,std::move(anchor),eligible,{});
        if (lake.empty() || !Covers(lake,end)) return false;
        Record(id,basin);
        for (auto p : stream.course) plan.stations.push_back({id,p,double(width)});
        return Lake(id,std::move(lake),plots,std::span(&stream,1));
    }

    struct Front {
        unsigned mask=0;
        std::vector<int> residents;
        Vec bearing{},base{};
        int id=-1;
    };
    struct DivideArm {
        Vec direction;
        double extent;
    };
    // The fragments belong either to independent obstacles, or to
    // the same region. Union takes place on the design before any face
    // has requested its access points.
    DivideArm Arm(std::span<const Front> groups,int k,Vec joint) const {
        const auto a=groups[k].bearing,b=groups[(k+1)%groups.size()].bearing;
        const auto dir=groups.size()==2 ? Unit(a-b).Side() : Unit(a+b);
        double end=0;
        while (map.InsideLocalSize((joint+dir*end).Cell(),0)) end+=1.;
        return {dir,end};
    }

    // Water from several valleys reaches a single shared basin. The
    // river arms keep their own width records, while the final union
    // owns the outer bank and any islands. A bridge may cross an arm but
    // not the interior of the receiving lake.
    struct Catchment {
        int volume;
        double length;
        bool tributaries;
        int apron;
        double station=0,spacing=0;
        bool island=false;
        std::vector<Point> inlets{};
        int stride=1;
    };
    // In a symmetric catchment the homes occupy the bisectors of the
    // dry sectors. Price the full row, the two bends and a playable
    // bank before offering a hydraulic layout to the composition draw.
    std::optional<Catchment> SurveyCatchment(Vec axis,int highways) const {
        if (!members || !water.target) return {};
        const double radius=reach-home-bankRoom;
        if (radius<=0.) return {};
        // A shared stream occupies the bisector between neighbouring
        // districts. Keep all seats, but price complete subgroups of
        // streams independently of the order of the player orbit.
        const double run=radius;
        int count=n;
        if (!action.Reflection() && n>=6 && n%2==0) {
            const int capacity=int(water.target*.68/(run*ShoreClearance));
            std::vector<int> orders;
            for (int arms=2;arms<=std::min(n,capacity);++arms)
                if (n%arms==0) orders.push_back(arms);
            if (orders.empty()) return {};
            count=orders[int(StudioRandom(shapeSeed,"catchment-order")()*orders.size())];
        }
        const double depth=water.target*.68/(count*run);
        const double width=std::clamp(std::floor(depth),double(ShoreClearance),3.*ShoreClearance);
        // The outermost home must clear the angled river. Spend only
        // surplus lateral room on the gap between teammates. For a
        // station at angle a the perpendicular clearance is
        // radius * sin(pi/n - a), independent of the river heading.
        const double clearance=home+ShoreClearance+width+SpringBend(run,int(width));
        if (radius<clearance) return {};
        double pitch=2*home+ShoreClearance;
        if (members>1) {
            const double angle=Pi/n-std::asin(clearance/radius);
            pitch=std::min(pitch,std::floor(2*radius*std::sin(angle)/(members-1)));
            if (pitch<2*home) return {};
        }
        const double offset=(members-1)*pitch*.5;
        if (radius<=offset) return {};
        const double station=std::sqrt(radius*radius-offset*offset);
        const double gap=station*std::sin(Pi/n)-offset*std::cos(Pi/n);
        const double room=station-home-bankRoom;
        if (gap<clearance ||
            room<=2*ShoreClearance || water.target<count*run*ShoreClearance+MinimumConnectedRegionArea ||
            water.target>Pi*room*room+count*width*std::max(0.,run-room)) return {};
        StudioRandom layout(shapeSeed,"river-junction");
        const bool split=depth>=1.5*ShoreClearance && layout()<.5;
        const bool island=room>=4*ShoreClearance && run>width+4*ShoreClearance+std::sqrt(water.target/(3*Pi))
            && water.target>=3*Pi*std::pow(3*ShoreClearance,2)
            && layout()<.5;
        Catchment basin{water.target,run,split,0,station,pitch,island};
        basin.stride=n/count;
        if (count<n) return basin;
        // A complete fan of exterior sources separates the districts.
        // Each sector must have two permitted links, a crossable reach
        // and a distinct opening with room for both banks on that edge.
        if (split || plan.composition.drainage==InlandWater::Inland || action.Reflection() ||
            StudioRandom(shapeSeed,"open-headwaters")()<.5) return basin;
        const auto ray=axis*std::cos(Pi/n)+axis.Side()*std::sin(Pi/n);
        const double pool=std::sqrt(water.target/(3*Pi));
        const int apron=BankApproach::DryDepth(highways);
        std::vector<Point> inlets;
        double length=0;
        for (int k=0;k<n;++k) {
            const auto dir=Aim(ray,k);
            auto inlet=LastRiverStation(dir);
            // A diagonal step can pass over the last single row.
            const auto [lo,hi]=map.AxisRange(inlet.y);
            inlet.x=inlet.x-lo<hi-inlet.x ? lo : hi;
            const auto delta=Position(inlet)-centre;
            const double corner=std::max(map.Width()-std::abs(delta.x-delta.y),
                map.Height()-std::abs(delta.x+delta.y));
            const double landing=(delta.Length()+pool)*.5;
            const double span=width/std::max(std::abs(dir.x),std::abs(dir.y));
            if (corner<2*bankRoom+width || landing-pool<apron+2*bankRoom ||
                landing*std::sin(Pi/n)<apron+bankRoom+span*.5 ||
                span+2*(BankApproach::Setback+BankApproach::HalfWidth)>BridgeSpan::MaximumWoodRows)
                return basin;
            length+=delta.Length();
            inlets.push_back(inlet);
        }
        if (water.target*.68>=length*ShoreClearance) {
            basin.inlets=std::move(inlets);
            basin.length=length/n;
        }
        return basin;
    }
    bool Watershed(Vec axis,const Catchment& basin,int cliffs) {
        // When high springs are requested, orient the fan towards the
        // native fall axes. Each sector still has its original owners.
        water.sharedSprings=basin.inlets.empty() && !basin.tributaries &&
            StudioRandom(shapeSeed,"upper-reaches")()<cliffs*.01;
        if (water.sharedSprings && (action.Exact() || 4%(n/basin.stride)==0) && !action.Reflection()) {
            const double interval=Pi/2,offset=Pi/n;
            axis=Polar(interval*std::round((std::atan2(axis.y,axis.x)+offset)/interval)-offset);
        }
        const auto field=Place("districts",All(),centre,centre);
        std::vector<Front> groups;
        std::vector<int> homes;
        Rows plots;
        for (int k=0;k<n;++k) {
            auto& f=groups.emplace_back();
            f.bearing=Aim(axis,k);
            f.base=centre+f.bearing*basin.station;
            f.id=Place("bank",Group(k),f.base,centre,field);
            homes.push_back(f.id);
            for (int j=0;j<members;++j) {
                const auto p=centre+axis*basin.station+axis.Side()*((j-.5*(members-1))*basin.spacing);
                Seat(k,j,p,f.id,0);
                HomeRoom(plots,Position(plan.seats[k*members+j].slot.target),home+ShoreClearance);
            }
        }
        Relate(homes);
        plots=UnionRegionSpans(std::move(plots));
        // Each retained arm uses its original pair of banks. In
        // particular, two opposite arms must not average opposite bases.
        plan.composition.streamStride=basin.stride;
        if (!JoinStreams(groups,field,centre,plots,basin)) return Reject("invalid shared receiving basin",centre.Cell());
        auto& art=plan.composition;
        const auto& body=water.regions.front();
        const auto record=[&](const auto& path) {
            auto& s=art.strokes.emplace_back(FreeComposition::Stroke{FreeComposition::Stream,{}});
            for (auto p:path) s.path.push_back({p.x+.5,p.y+.5,.5*Breadth(body,p,ShoreClearance)});
        };
        record(body.course);
        for (const auto& path:body.joinedRivers) record(path);
        for (const auto& path:body.tributaries) record(path);
        art.hydro=body.tributaries.empty() ? 1 : 2;
        plan.arrangement=!basin.inlets.empty() ? "open-junction" :
            basin.island ? "lake-junction" : art.hydro==2 ? "branched-junction" : "river-junction";
        for (int k=0;k<n;++k)
            plan.trips.push_back({plan.seats[k*members].slot.target,plan.seats[((k+1)%n)*members].slot.target,true});
        return SurveyPlots(water.SurveyExtent(map));
    }
    // A split spring can rejoin its trunk twice, creating an inner bank
    // before the basin is even attached. Select the most constrained fork
    // as a unit, including its island, courses and width survey. A point
    // copied into the other arm alone need not be surrounded by water.
    template<class Fits>
    void CompleteSpringFamily(std::vector<WaterBody>& arms,const std::vector<Contour>& pool,Fits fits) const {
        const int count=int(arms.size());
        if (count<2 || !action.Exact() || n%count || action.Reflection()) return;
        const auto holes=[](const WaterBody& a) {
            return std::ranges::count_if(a.rims,[](const auto& r){return TwiceDirectedArea(r.Edges())>0;});
        };
        const auto source=std::ranges::max_element(arms,{},holes);
        if (!holes(*source) || std::ranges::all_of(arms,[&](const auto& a){return holes(a)==holes(*source);})) return;
        if (std::ranges::any_of(arms,[&](const auto& a){
            return !a.openMouths.empty() || a.tributaries.size()!=source->tributaries.size() ||
                a.course.empty() || !a.joinedRivers.empty() || !a.lakeBasins.empty() || !a.seaBasins.empty();
        })) return;
        std::vector<WaterBody> family;
        for (int i=0;i<count;++i) {
            const int step=(i+count-int(source-arms.begin()))%count*(n/count);
            auto& image=family.emplace_back(*source);
            image.rims=action.Images(source->rims,step);
            for (auto& p:image.course) p=action.Map(p,step);
            for (auto& branch:image.tributaries) for (auto& p:branch) p=action.Map(p,step);
            for (auto& width:image.bankWidths) width.at=action.Map(width.at,step);
            if (!Covers(pool,image.course.back()) || Covers(pool,image.course.front())) return;
            for (auto row:RegionInterior(image.rims,map.Extent()))
                for (int x=row.first;x<row.past;++x) if (!fits(Point{x,row.y})) return;
        }
        arms.swap(family);
    }

    bool JoinStreams(std::span<const Front> groups,int field,Vec joint,const Rows& plots,const Catchment& basin) {
        const int count=int(groups.size())/basin.stride;
        const auto volume=basin.volume,apron=basin.apron;
        const double length=basin.length;
        const bool island=basin.island;
        const bool open=!basin.inlets.empty();
        const int level=FloorLevel(field);
        const int margin=std::max(apron,bankRoom);
        // Divide the available volume by total channel length, including
        // the upstream portions before the confluences.
        const double flow=volume*.68/(length*count);
        const bool forks=basin.tributaries && flow>=ShoreClearance*1.5;
        const int width=std::clamp(int(flow/(forks ? 1.5 : 1.)),ShoreClearance,3*ShoreClearance);
        const double throat=(width+ShoreClearance)/(2*std::sin(Pi/count));
        const int reserve=std::max(int(Pi*throat*throat),volume/3);
        const auto axis=groups[0].bearing;
        const auto pond=Place("reservoir",All(),joint,joint+axis*core,field);
        std::vector<WaterBody> inflow;
        const double r=std::sqrt(reserve/Pi);
        std::vector<Contour> bar;
        double bank=0.;
        if (island) {
            bar=PlanCentralRims(map,reserve/5,ShoreClearance,Salt(pond),false);
            // This bar declares a single dry face. A counter-wound
            // pocket from the noise field would introduce a second,
            // disconnected reservoir with no inlet of its own.
            std::erase_if(bar,[](const Contour& c) { return TwiceDirectedArea(c.Edges())<0; });
            if (bar.empty()) return Reject("empty central bar",joint.Cell());
            for (auto& rim:bar) for (auto e:rim.Edges())
                bank=std::max(bank,(Position(e.high)-joint).Length());
        }
        int demand=volume+(island ? RegionArea(map,MapInterior(map,bar)) : 0);
        Outlook bowl;
        bowl.Add(joint,r);
        double sharedLeft=0.,sharedRight=0.;
        for (int k=0;k<count;++k) {
            const int first=k*basin.stride;
            const auto [dir,end]=Arm(groups,first,joint);
            const double run=open ? (Position(basin.inlets[k])-joint).Length() :
                basin.station ? std::min(length,reach-margin-width-SpringBend(length,width)) :
                std::min(end-2*ShoreClearance-width,length*Draw(.88,1.22));
            // Keep the entire fan of possible channels clear, including
            // the shorter spring and the bend before its confluence.
            // At each section a plot cuts off a chord of that fan. Project
            // its near end back to the shortest allowable head station.
            const double depthMin=.86;
            const double mouth=island ? bank+ShoreClearance+width*.5 : r*.42,drift=.24*r;
            const auto room=[&](Vec ray,double sign) {
                const auto head=joint+ray*run;
                const auto flank=ray.Side()*sign;
                double space=0.;
                for (;space<run*.5;++space)
                    if (!map.FitsInteriorShelf((head+flank*space).Cell(),0,level,margin+width)) break;
                // All lower shelves need the full corner of their
                // square expansion, even on a diagonal approach.
                const double buffer=(basin.station ? home : core)+ShoreClearance+1+width+
                    SpringBend(run,width)+std::numbers::sqrt2*apron;
                for (const auto& seat : plan.seats) {
                    const auto v=Position(seat.slot.target)-joint;
                    const auto a=Dot(v,ray),b=Dot(v,flank);
                    if (b<0 || b>space+buffer || a+buffer<mouth || a-buffer>run) continue;
                    const double first=std::max(mouth,a-buffer),last=std::min(run,a+buffer);
                    for (double u=first;u<=last;++u) {
                        const double edge=b-std::sqrt(std::max(0.,buffer*buffer-(u-a)*(u-a)));
                        if (edge<=drift) return 0.;
                        const double t=std::min(1.,(u-mouth)/(depthMin*run-mouth));
                        if (t>0) space=std::min(space,drift+(edge-drift)/t);
                    }
                }
                return space;
            };
            // A split is a topological decision. Intersect the available
            // fans before drawing any tributary, so a single narrow
            // sector cannot acquire a different number of sources.
            const bool common=basin.station && forks;
            if (common && !k) {
                sharedLeft=sharedRight=run;
                for (int j=0;j<count;++j) {
                    const auto ray=Arm(groups,j*basin.stride,joint).direction;
                    sharedLeft=std::min(sharedLeft,room(ray,-1.));
                    sharedRight=std::min(sharedRight,room(ray,1.));
                }
            }
            const double left=open ? 0. : common ? sharedLeft : room(dir,-1.);
            const double right=open ? 0. : common ? sharedRight : room(dir,1.);
            const double splitRoom=std::max<double>(width,(width+ShoreClearance)*.5);
            const bool split=forks && std::min(left,right)>splitRoom;
            const double turn=right>left ? 1. : -1.;
            const double fork=split ? turn*Draw(splitRoom,std::max(left,right)) :
                Draw(-std::min<double>(width,left),std::min<double>(width,right));
            const auto high=open ? Position(basin.inlets[k]) : joint+dir*run+dir.Side()*fork;
            const auto low=joint+dir*mouth+dir.Side()*Draw(-drift,drift);
            const auto salt=CoordinateHash(high.Cell().x,high.Cell().y,shapeSeed);
            auto stream=open ? PlanRiverReach(map,width,salt,high.Cell(),low.Cell(),{},
                int((run-mouth)*width),ValleyProfile::Local,RiverDestination::Basin) :
                PlanSpringRiver(map,width,salt,high.Cell(),low.Cell());
            if (stream.rims.size()!=1 || stream.course.empty()) return Reject("invalid spring reach",high.Cell());
            if (open && (stream.openMouths.size()!=1 || !stream.openMouths.contains(high.Cell())))
                return Reject("lost river inlet",high.Cell());
            if (split) {
                const double depth=Draw(.34,.62);
                const auto start=joint+dir*(run*Draw(depthMin,1.))+dir.Side()*(-turn*Draw(splitRoom,std::min(left,right)));
                const auto origin=start.Cell();
                const auto meet=stream.course[std::size_t((stream.course.size()-1)*depth)];
                const auto key=CoordinateHash(origin.x,origin.y,shapeSeed);
                auto brook=PlanSpringRiver(map,width,key,origin,meet);
                auto network=JoinTributary(map,stream,std::move(brook),width,volume,TributarySource::Spring);
                if (!network) return Reject("invalid tributary junction",meet);
                stream=std::move(*network);
                demand-=int((start-Position(meet)).Length()*width);
            }
            const auto& a=groups[first];
            const auto& b=groups[(first+1)%groups.size()];
            // These are stations of one shared body, never separate
            // shores requiring a second copy of the centre.
            for (auto row : MapInterior(map,stream.rims)) for (int x=row.first;x<row.past;++x)
                if (Covers(plots,{x,row.y}) || (!open && !map.FitsInteriorShelf({x,row.y},0,level,margin))) {
                    if (action.Enabled()) throw std::runtime_error("stream conflicts with plot or margin at "+std::to_string(x)+","+std::to_string(row.y));
                    return false;
                }
            const auto approach=(a.base+b.base)*.5;
            bowl.Add(low+(low-joint)*.7+Unit(approach-joint)*r*.25,r*Draw(.75,1.1));
            demand-=int(std::max(0.,run-r)*width);
            inflow.push_back(std::move(stream));
        }
        if (demand<MinimumConnectedRegionArea) return Reject("receiving basin below area threshold",joint.Cell());
        Rows anchors;
        HomeRoom(anchors,joint,throat);
        if (island) HomeRoom(anchors,joint,bank+2*ShoreClearance);
        for (const auto& body : inflow) HomeRoom(anchors,Position(body.course.back()),width*.5+1);
        // A shared bowl must not grow up the outside of one tributary
        // and cut across it a second time. Leave shoreline variation
        // around the equal-area radius, including every declared mouth.
        double extent=std::sqrt(demand/Pi)+ShoreClearance;
        for (const auto& row:anchors) for (int x:{row.first,row.past-1})
            extent=std::max(extent,(Position({x,row.y})-joint).Length()+ShoreClearance);
        auto rims=DrawShelf(plan.places[pond],bowl,demand,std::move(anchors),
            [&](Point p){return (!basin.station || count<3 || (Position(p)-joint).Length()<=extent) &&
                !Covers(plots,p) && map.FitsInteriorShelf(p,0,level,margin);});
        if (island) rims=CombineRegionRims(rims,bar,RimOperation::Subtract,false);
        if (rims.empty()) return Reject("empty receiving basin",joint.Cell());
        if (!open && basin.station && forks)
            CompleteSpringFamily(inflow,rims,[&](Point p) {
                return map.Contains(p) && !Covers(plots,p) && map.FitsInteriorShelf(p,0,level,margin);
            });
        for (const auto& stream:inflow) {
            for (const auto& branch:stream.tributaries)
                for (auto p:branch) plan.stations.push_back({pond,p,double(width)});
            for (auto p:stream.course) plan.stations.push_back({pond,p,double(width)});
        }
        if (!Lake(pond,std::move(rims),plots,inflow)) return Reject("invalid receiving shoreline",joint.Cell());
        if (island && Covers(water.regions.back().rims,joint.Cell())) return Reject("central island flooded",joint.Cell());
        Record(pond,bowl);
        water.basinGroups.push_back({water.regions.size()-1});
        return true;
    }

    // One rainfall field drives the distribution, separately from the
    // finer shoreline noise. Reserve space for each shore first, then
    // assign the remaining volume without dropping a rounding remainder.
    static std::vector<int> DivideWater(std::span<const int> minimum,
        std::span<const double> weights,int volume) {
        double sum=0.;
        for (std::size_t k=0;k<weights.size();++k) {
            sum+=weights[k];
            volume-=minimum[k];
        }
        std::vector<int> result(minimum.begin(),minimum.end());
        if (volume<0) throw std::logic_error("insufficient water for the planned banks");
        double part=0.;
        int assigned=0;
        for (std::size_t k=0;k<weights.size();++k) {
            part+=weights[k];
            const int total=int(std::lround(part*volume/sum));
            result[k]+=total-assigned;
            assigned=total;
        }
        return result;
    }

    enum class SummitWater { Shoulder, Centre, Chain };
    // Decode independent choices once. The number of floors actually
    // supported by this map may be less than the requested depth.
    struct RidgeProfile {
        int depth;
        SummitWater summit;
        int side;
        std::uint32_t bands;
        int shoulder;
        std::uint32_t fold;
        static RidgeProfile From(std::uint32_t variation,int fronts) {
            const auto take=[&](unsigned alternatives) {
                const auto result=variation%alternatives;
                variation/=alternatives;
                return int(result);
            };
            const int depth=take(3);
            const auto summit=SummitWater(take(3));
            const int side=take(4);
            const auto bands=std::uint32_t(take(1u<<3));
            const int shoulder=take(fronts);
            return {depth,summit,side,bands,shoulder,variation};
        }
    };
    static int MinimumBasinArea() {
        return std::max(MinimumConnectedRegionArea,int(std::ceil(Pi*ShoreClearance*ShoreClearance)));
    }

    // A band is supported by its actual host. A single basin can take
    // a larger share than one of a chain of smaller lateral catchments.
    std::vector<int> LakeShares(int layers,int count,std::uint32_t bands,bool chain) const {
        std::vector<int> reserved(layers);
        if (water.target<MinimumConnectedRegionArea) return reserved;
        const int minimum=MinimumBasinArea();
        std::vector<double> weights(layers);
        int left=water.target;
        for (int i=layers-1;i>=0;--i,bands>>=1) {
            const int ponds=i==layers-1 && !chain ? 1 : count;
            if (!(bands&1u) || ponds*minimum>left) continue;
            reserved[i]=ponds*minimum;
            left-=reserved[i];
            weights[i]=std::sqrt(double(ponds));
        }
        if (left==water.target) {
            reserved.back()=water.target;
            return reserved;
        }
        return DivideWater(reserved,weights,water.target);
    }

    // A watershed can have one receiving pool, a lake in the shoulder
    // of a spur, or a chain of smaller lakes. The shore is a child of
    // its actual host floor. Its contours, not a painted height mask,
    // provide the room required of the lower levels.
    bool UplandWater(std::span<const Front> groups,Vec joint,const Rows& plots,int host,
        int layers,int volume,const RidgeProfile& profile,Rows& support) {
        const bool below=!support.empty();
        const int count=int(groups.size());
        const int room=ShoreClearance+CliffPortApproach;
        const int margin=room+(layers-1)*(ShoreClearance+1);
        // Each square expansion consumes both X and Y clearance at
        // a diagonal LocalSize edge. The bottom shelf needs its skirt too.
        const int edgeRoom=2*margin+MinimumPlateauSection;
        const auto arm=Arm(groups,profile.shoulder,joint).direction;
        const int level=FloorLevel(host);
        const double arc=std::sin(Pi/count);
        const auto rowRoom=[&](double r) {
            return std::max(core+r,(r+room)/arc);
        };
        const double small=std::sqrt(volume/(Pi*count)),whole=std::sqrt(volume/Pi);
        const bool spread=below || (profile.summit==SummitWater::Chain && volume/count>=MinimumConnectedRegionArea &&
            rowRoom(small)+small+margin<reach);
        const int bodies=spread ? count : 1;
        const int roomForBank=MinimumBasinArea();
        std::vector<int> minimum(bodies,std::min(volume/bodies,roomForBank));
        std::vector<double> runoff;
        for (int k=0;k<bodies;++k) {
            const auto [dir,length]=Arm(groups,k,joint);
            const auto p=joint+dir*rowRoom(small);
            const auto rain=MapGenHills::Noise(p.x/whole,p.y/whole,Salt(host));
            runoff.push_back(length*std::exp2(2*rain));
        }
        const auto volumes=DivideWater(minimum,runoff,volume);
        // Use the same square offset as the supporting contours all
        // the way down. A radial allowance loses the corners of an apron.
        auto exclusions=MapInterior(map,ExpandRegionRims(map,OutlineRegionSpans(plots,true),margin));
        if (below) {
            // The next floor has already supplied its complete apron.
            // A lake can grow beside its actual edge, never beneath it.
            exclusions.insert(exclusions.end(),support.begin(),support.end());
            exclusions=UnionRegionSpans(std::move(exclusions));
        }
        // A receiving pool can use exactly the same confluence as a
        // lowland lake. It needs enough runoff for distinct channels
        // beyond the lake, and enough land for every supporting rim.
        if (!below && profile.summit==SummitWater::Centre) {
            double length=std::min(2*whole,.68*volume/(count*ShoreClearance));
            const double setback=core+ShoreClearance+1+margin*std::numbers::sqrt2;
            for (const auto& s : plan.seats)
                length=std::min(length,(Position(s.slot.target)-joint).Length()-setback);
            if (length>whole+2*ShoreClearance) {
                if (!JoinStreams(groups,host,joint,exclusions,{volume,length,true,margin})) return false;
                support=MapInterior(map,ExpandRegionRims(map,water.regions.back().rims,room));
                return true;
            }
        }
        std::vector<int> sites;
        std::vector<std::size_t> basins;
        const auto obstacles=OutlineRegionSpans(exclusions,true);
        std::map<int,Rows> noRoom;
        for (int i=0;i<bodies;++i) {
            const auto& left=groups[i];
            const auto& right=groups[(i+1)%count];
            const auto radius=std::sqrt(volumes[i]/Pi);
            const bool shoulder=spread || (profile.summit==SummitWater::Shoulder && core+2*radius+margin<reach);
            const auto dist=spread ? rowRoom(radius) : shoulder ? core+radius : Draw(-.38,.38)*radius;
            const auto normal=spread ? Arm(groups,i,joint).direction : arm;
            const auto width=[&](Vec v) {
                return Dot(v,normal)*arc-std::abs(Dot(v,normal.Side()))*std::cos(Pi/count);
            };
            auto at=joint+normal*dist;
            if (below || action.Enabled()) {
                // Select a disk on the spare frontage before drawing its
                // outline. Sharing the same role does not require equal
                // radial distances from the joint.
                const int held=int(std::ceil(radius*.5));
                auto [roomIt,fresh]=noRoom.try_emplace(held);
                if (fresh) roomIt->second=MapInterior(map,ExpandRegionRims(map,obstacles,held));
                const auto& unavailable=roomIt->second;
                const auto goal=at;
                double best=std::numeric_limits<double>::max();
                for (int y=1;y<map.Extent();++y) {
                    const auto [first,last]=map.AxisRange(y);
                    for (int x=first;x<=last;++x) {
                        const Point p{x,y};
                        const auto d=Position(p)-goal;
                        if (Dot(d,d)>=best) continue;
                        const auto v=Position(p)-joint;
                        if ((spread && width(v)<room+held) || (shoulder && v.Length()<core+held) ||
                            !map.FitsInteriorShelf(p,0,level,edgeRoom+int(std::ceil(held*std::numbers::sqrt2))) ||
                            Covers(unavailable,p)) continue;
                        best=Dot(d,d);
                        at=Position(p);
                    }
                }
                if (best==std::numeric_limits<double>::max()) return false;
            }
            const auto bearing=Polar(std::atan2(normal.y,normal.x)+Draw(-1.,1.));
            const auto id=Place("upland-lake",spread ? left.mask|right.mask : All(),at,joint,host);
            sites.push_back(id);
            Outlook basin;
            basin.Add(at,radius);
            for (int sign : {1,-1})
                basin.Add(at+bearing*(radius*Draw(.35,.95)*sign),radius*Draw(.55,1.1));
            const auto fits=[&](Point p) {
                const auto v=Position(p)-joint;
                if (Covers(exclusions,p) || !map.FitsInteriorShelf(p,0,level,edgeRoom) ||
                    (shoulder && v.Length()<core)) return false;
                if (spread && width(v)<room) return false;
                return true;
            };
            Rows centreRoom;
            HomeRoom(centreRoom,at,radius*.5);
            for (auto row : centreRoom) for (int x=row.first;x<row.past;++x)
                if (!fits({x,row.y})) return Reject("upland lake exceeds its supporting shelf",{x,row.y});
            auto rims=DrawShelf(plan.places[id],basin,volumes[i],std::move(centreRoom),fits);
            if (rims.empty() || !Lake(id,std::move(rims),exclusions)) return Reject("invalid upland lake",at.Cell());
            Record(id,basin);
            basins.push_back(water.regions.size()-1);
            auto apron=MapInterior(map,ExpandRegionRims(map,water.regions.back().rims,room));
            support.insert(support.end(),apron.begin(),apron.end());
        }
        if (action.Enabled() && !action.Reflection()) Relate(sites);
        water.basinGroups.push_back(std::move(basins));
        return true;
    }

    // Project a journey from each valley onto each successive dry
    // shelf. These are endpoints for pricing potential connections.
    // No chosen path or ramp position is protected by this survey.
    void SummitTrips(std::span<const Front> groups,Vec joint,std::span<const int> stack) {
        std::vector<Point> from;
        for (const auto& seat : plan.seats) from.push_back(seat.slot.target);
        const auto shores=water.SurveyExtent(map);
        for (std::size_t i=0;i<stack.size();++i) {
            auto rim=plan.shelves[stack[i]].rims;
            if (i+1<stack.size())
                rim=CombineRegionRims(rim,plan.shelves[stack[i+1]].rims,RimOperation::Subtract);
            const auto floor=MapInterior(map,rim);
            const double radius=std::sqrt(RegionArea(map,floor)/Pi);
            const auto dry=[&](Point p){return Covers(floor,p) && !Covers(shores,p);};
            for (const auto& group : groups) {
                const bool summit=i+1==stack.size() && dry(joint.Cell());
                const auto aim=joint+group.bearing*(summit ? 0. : radius*.5);
                std::optional<Point> landing;
                double best=std::numeric_limits<double>::max();
                for (auto row : floor) for (int x=row.first;x<row.past;++x) {
                    const Point p{x,row.y};
                    const auto d=Position(p)-aim;
                    if (Dot(d,d)>=best || !dry(p)) continue;
                    bool inside=true;
                    for (auto q : Direction) for (int step=1;step<=CliffPortApproach;++step)
                        inside&=dry(p+Point{q.x*step,q.y*step});
                    if (inside) { best=Dot(d,d); landing=p; }
                }
                if (!landing) continue;
                // Once the routes have joined, the shared leg is one
                // choice for the whole group, regardless of team size.
                std::set<Point> arrivals;
                for (int player : group.residents) {
                    if (from[player]!=*landing && arrivals.insert(from[player]).second)
                        plan.trips.push_back({from[player],*landing});
                    from[player]=*landing;
                }
            }
        }
    }

    // Nested faces are allocated from the innermost site outward. The
    // contour of a child determines the minimum footprint of its parent.
    bool JoinRidges(std::span<const Front> groups,int field,Vec joint,const Rows& plots,int layers,
        const RidgeProfile& profile) {
        const int count=int(groups.size());
        const auto base=groups.front().base;
        std::vector<int> stack;
        const bool wet=water.target>=MinimumConnectedRegionArea;
        const auto shares=LakeShares(layers,count,profile.bands,profile.summit==SummitWater::Chain);
        const double edge=ShoreClearance+CliffPortApproach;
        const Vec axis=groups.front().bearing;
        int parent=field;
        // A saddle or a basin can sit on any inner floor. A fold at
        // zero leaves the whole stack rising. This choice is independent
        // of which floors receive water and how many arms feed them.
        const int lower=int(profile.fold%layers);
        for (int z=0;z<layers;++z) {
            const int step=z && z==lower ? -4 : 4;
            const auto aim=joint+axis*std::min(reach*.54,(base-joint).Length());
            const auto p=Place(!z ? "range" : step>0 ? "table" : "crater",All(),joint,aim,parent,step,count);
            if (action.Enabled()) plan.places[p].accessOrder=n;
            stack.push_back(p);
            parent=p;
        }
        // A catchment may reach its own arm of this shared ridge.
        // Coordinate the role across teams, then grow the corresponding
        // branches together with the mountain. Lower homes remain bays.
        Rows low,high;
        const int side=profile.side;
        for (const auto& group : groups) {
            const int size=int(group.residents.size());
            const bool promote=size>1 ? side!=1 : count==2 || side==3;
            const int role=side%2 ? size-1 : 0;
            for (int j=0;j<size;++j) {
                auto& homeSeat=plan.seats[group.residents[j]];
                const auto at=Position(homeSeat.slot.target);
                if (promote && j==role) {
                    homeSeat.level=homeSeat.slot.preferredLevel=4;
                    homeSeat.place=stack.front();
                    HomeRoom(high,at,core);
                } else HomeRoom(low,at,core+ShoreClearance+1);
            }
        }
        low=UnionRegionSpans(std::move(low));
        Rows mandatory;
        std::vector<Vec> ends;
        int supply=0;
        for (int i=layers-1;i>=0;--i) {
            const int id=stack[i];
            if (shares[i] && !UplandWater(groups,joint,plots,id,i+1,shares[i],profile,mandatory)) return Reject("invalid upland water",joint.Cell());
            supply+=shares[i];
            const double lake=std::sqrt(supply/Pi);
            const double radius=std::max(core,lake+edge*(layers-i));
            Outlook range;
            range.Add(joint,radius);
            HomeRoom(mandatory,joint,radius*.72);
            // Every higher projection needs room for all the aprons
            // still to come. Excluding only the home itself lets the
            // innermost spur grow into the next support's clearance.
            const int margin=i*(ShoreClearance+1);
            const auto blocked=i ? MapInterior(map,ExpandRegionRims(map,OutlineRegionSpans(plots,true),margin)) : low;
            if (!i) {
                mandatory.insert(mandatory.end(),high.begin(),high.end());
                for (const auto& s : plan.seats) if (s.level) {
                    const auto at=Position(s.slot.target);
                    range.Add(at,home+edge);
                    range.Add((joint+at)*.5,home);
                }
            }
            const int highest=std::max(FloorLevel(id),FloorLevel(plan.places[id].parent));
            const auto available=[&](Point p) {
                return !Covers(blocked,p) && (!i || map.FitsInteriorShelf(p,0,highest,margin));
            };
            // The same catchments influence each level, but a shoulder
            // at one height need not end at the one above it.
            for (int k=0;k<count;++k) {
                const auto [dir,end]=Arm(groups,k,joint);
                const double reachTo=std::min(end-2*edge,reach*Draw(.65,.94));
                const double distance=i ? radius+Draw(.24,.64)*(reachTo-radius) : reachTo;
                const double arm=std::max(edge,std::min(home*1.72,
                    .5*relief/(count*(reachTo-radius*.5))));
                const double bend=Draw(-arm,arm);
                const int stations=std::max(1,int(distance/edge));
                for (int j=1;j<=stations;++j) {
                    const double t=double(j)/stations;
                    const auto point=joint+dir*(t*distance)+dir.Side()*(bend*std::sin(t*Pi));
                    range.Add(point,arm*Draw(.75,1.38));
                    if (!i) {
                        const double width=std::min(arm*.55,edge);
                        bool dry=true;
                        Rows anchor;
                        HomeRoom(anchor,point,width);
                        for (auto row : anchor) for (int x=row.first;x<row.past;++x)
                            dry&=available({x,row.y}) && map.FitsInteriorShelf({x,row.y},0,4);
                        if (dry) mandatory.insert(mandatory.end(),anchor.begin(),anchor.end());
                    }
                }
                if (!i) ends.push_back(joint+dir*(end-edge*.6));
            }
            for (auto row : mandatory) for (int x=row.first;x<row.past;++x)
                if (!available({x,row.y}) || !map.FitsInteriorShelf({x,row.y},0,4)) return Reject("ridge anchor exceeds clearance",{x,row.y});
            // A near-minimum parent would just trace the same offset
            // around the whole child. Give it extra frontage according
            // to the perimeter it supports and the relief budget.
            mandatory=UnionRegionSpans(std::move(mandatory));
            const auto held=RegionArea(map,mandatory);
            // The upper lake or plateau contributes its own spurs, in
            // addition to those coming from the outer valleys. Sample the
            // support line at the same scale as its outside clearance.
            for (const auto& rim : OutlineRegionSpans(mandatory,true)) {
                const auto contour=rim.Edges();
                const int samples=std::max(1,int(contour.size()/(2*edge)));
                for (int j=0;j<samples;++j) {
                    const auto p=contour[contour.size()*j/samples].high;
                    const auto rain=MapGenHills::Noise(p.x/(2*edge),p.y/(2*edge),Salt(id));
                    range.Add(Position(p),edge*std::exp2(rain));
                }
            }
            const double frontage=2*std::sqrt(Pi*held);
            const int apron=int(frontage*edge);
            const int target=i ? std::max(int(Pi*radius*radius*Draw(1.25,2.12)),
                std::min(held+apron,(relief+water.area)/(i+1))) : relief+water.area;
            // The exact offset is a minimum. If several children already
            // occupy the target, leave enough room for the noise sampler
            // to choose an exposed shoulder instead of tracing the offset.
            const int gross=std::max(target,held+int(frontage*MinimumPlateauSection));
            if (!Shelf(id,range,gross,std::move(mandatory),available)) {
                if (action.Enabled()) throw std::runtime_error("cannot join ridge tier "+std::to_string(i+1)+" of "+std::to_string(layers));
                return false;
            }
            const auto& rim=plan.shelves[id].rims;
            if (i) mandatory=MapInterior(map,ExpandRegionRims(map,rim,ShoreClearance+1));
        }
        SummitTrips(groups,joint,stack);
        for (auto point : ends) HomeRoom(plan.foreland,point,edge);
        plan.arrangement=wet ? "upland-basin" : "connected-ridges";
        return true;
    }

    // Choose the fronts first. The gap between successive fronts is a
    // separator. Its inside tip defines the approach to the common ground
    // and its outer end leaves an independent, longer way around.
    bool MeetingGround(const StartPlan& settlement,Vec axis) {
        std::vector<Front> groups;
        Vec joint=centre;
        if (action.Enabled()) {
            for (int k=0;k<n;++k) {
                auto& group=groups.emplace_back();
                group.mask=Group(k);
                group.bearing=Aim(axis,k);
                for (int j=0;j<members;++j) group.residents.push_back(k*members+j);
            }
        } else {
            // Keep the settlement's order and affiliation. Independent
            // fronts can differ in size, distance and angular separation.
            std::map<int,int> teams;
            Vec mean{};
            for (int i=0;i<players;++i) {
                const auto& s=settlement.slots[i];
                const auto at=Position(s.target);
                mean=mean+at;
                auto [it,fresh]=teams.try_emplace(s.team ? s.team : -1-i,int(groups.size()));
                if (fresh) groups.emplace_back();
                auto& group=groups[it->second];
                group.mask|=1u<<i;
                group.residents.push_back(i);
                group.base=group.base+at;
            }
            if (groups.size()<2) return false;
            joint=centre+(mean*(1./players)-centre)*.5;
            Vec reference{};
            for (auto& f : groups) f.bearing=Unit(f.base*(1./f.residents.size())-joint);
            std::ranges::sort(groups,{},[](const auto& f){return std::atan2(f.bearing.y,f.bearing.x);});
            const double pitch=2*Pi/groups.size();
            for (int k=0;k<int(groups.size());++k) {
                const auto p=groups[k].bearing;
                reference=reference+Polar(std::atan2(p.y,p.x)-pitch*k);
            }
            const double phase=std::atan2(reference.y,reference.x);
            for (int k=0;k<int(groups.size());++k) {
                auto& v=groups[k].bearing;
                const auto ideal=Polar(phase+pitch*k);
                const double correction=std::clamp(Dot(v,ideal.Side()),-pitch*.17,pitch*.17);
                v=Unit(ideal+ideal.Side()*correction);
            }
        }
        const int count=int(groups.size());
        const auto wet=water.target>=MinimumConnectedRegionArea;
        const auto draw=CoordinateHash(players,n,shapeSeed^0x6a6f696eu);
        const auto clearance=ShoreClearance+CliffPortApproach;
        // Choose a relation while the drawing is still free. A joined
        // watershed needs a common support for every higher face, and a
        // shared basin must be wide enough to receive all of its arms.
        const double pool=std::sqrt(water.target/Pi);
        const bool flooded=wet && (draw%3==0 || plan.composition.landmark=="catchment") &&
            water.target>count*reach*ShoreClearance;
        const bool raised=
            !flooded && draw%3==2 && relief>count*reach*ShoreClearance*2 &&
            std::max(core,pool)+clearance*2+core<reach*.69;
        const auto pitch=2*core+(raised ? 2 : 1)*ShoreClearance;
        const int middle=Place(flooded || raised ? "districts" : "meeting",All(),joint,joint);
        const auto pass=ShoreClearance+CliffPortApproach;
        const auto inner=std::max<double>(pass,ShoreClearance/std::sin(Pi/count));
        double approach=reach*(raised ? Draw(.62,.72) : Draw(.49,.64));
        const int share=relief/count;
        const int allowance=wet ? water.target/count : int(share*.55);
        const int upland=share-(wet ? 0 : allowance);
        std::vector<int> homes,arms;
        std::vector<std::size_t> ponds;
        Rows plots;
        if (!raised && !flooded) HomeRoom(plots,joint,inner);
        const bool lifted=!raised && std::ranges::all_of(groups,[&](const auto& f){
            return upland>Pi*core*core*f.residents.size();
        });
        if (!wet && !lifted && !raised) return false;
        for (int k=0;k<count;++k) {
            auto& f=groups[k];
            const int seats=int(f.residents.size());
            const double radius=action.Enabled() ? approach : approach*Draw(.88,1.2);
            f.base=joint+f.bearing*radius;
            f.id=Place(lifted ? "headland" : "bank",f.mask,f.base,joint,middle,lifted ? 4 : 0,lifted ? 2 : 0);
            homes.push_back(f.id);
            for (int j=0;j<seats;++j) {
                const double step=(j-(seats-1)*.5)*pitch;
                auto& h=plan.seats[f.residents[j]];
                const Vec point=joint+f.bearing*radius+f.bearing.Side()*step;
                if (action.Enabled()) Seat(k,j,centre+axis*radius+axis.Side()*step,f.id,lifted ? 4 : 0);
                else {
                    h.slot.target=(point-Vec{.5,.5}).Cell();
                    h.slot.preferredLevel=h.level=lifted ? 4 : 0;
                    h.place=f.id;
                }
                HomeRoom(plots,Position(h.slot.target),core+ShoreClearance+1);
            }
        }
        if (action.Enabled()) Relate(homes);
        plots=UnionRegionSpans(std::move(plots));
        if (raised) {
            const auto profile=RidgeProfile::From(draw/3,count);
            const double room=approach-core-2*ShoreClearance;
            int layers=1;
            while (layers<=profile.depth && std::max(core,pool)+clearance*(layers+1)<room &&
                Pi*std::pow(pool+clearance*(layers+1),2)<relief*.60) ++layers;
            return JoinRidges(groups,middle,joint,plots,layers,profile);
        }
        Rows taken;
        const bool feeders=wet && allowance>=reach*ShoreClearance*1.5 &&
            CoordinateHash(players,count,shapeSeed^0x6368616eu)%2;
        std::vector<Vec> flanks;
        if (flooded && !JoinStreams(groups,middle,joint,plots,{water.target,reach*.72,(draw/3)%3==0,0})) return false;
        for (int k=0;k<count;++k) {
            const auto& left=groups[k];
            const auto& right=groups[(k+1)%count];
            const auto [dir,end]=Arm(groups,k,joint);
            flanks.push_back(joint+dir*(end-pass*.5));
            if (flooded) continue;
            // Leave space for a flanking route inside the playable map.
            const double length=std::min<double>((end-inner-2*pass)*Draw(.82,1.),allowance/(1.6*ShoreClearance));
            if (length<=2*home) return false;
            const double half=std::min(home,std::max(double(ShoreClearance),allowance/(2*length)));
            const double bias=Draw(-1.,1.)*std::min(half*1.6,(reach-approach)*.4);
            const auto position=[&](double t) {
                return joint+dir*(inner+half+t*(length-2*half))+dir.Side()*(bias*std::sin(Pi*t));
            };
            const auto at=position(.54);
            const auto id=Place(wet ? "sound" : "barrier",left.mask|right.mask,at,position(0.),middle,
                wet ? 0 : 4,wet ? 0 : 1);
            arms.push_back(id);
            Rows spine;
            Outlook front;
            const double width=std::max(half,allowance/(2*length));
            const int intervals=int(std::ceil(length/ShoreClearance));
            for (int s=0;s<=intervals;++s) {
                const double t=double(s)/intervals;
                const auto p=position(t);
                const double spread=.68+.64*t;
                HomeRoom(spine,p,std::min(half*.61*spread,home*.54));
                front.Add(p,width*spread*Draw(.9,1.18));
            }
            const auto available=[&](Point p) {
                if (!map.FitsInteriorShelf(p,0,wet ? 0 : 4,wet ? bankRoom : MinimumPlateauSection) ||
                    Covers(plots,p) || Covers(taken,p)) return false;
                const auto v=Position(p)-joint;
                const auto forward=Dot(dir,v);
                if (forward<=0 || forward>end-pass) return false;
                for (auto q : {left.bearing,right.bearing})
                    if (Dot(q.Side(),v)*(Dot(q.Side(),dir)>0 ? 1 : -1)<pass) return false;
                return true;
            };
            if (feeders) {
                const double radius=std::sqrt(allowance/(2*Pi));
                const auto source=joint+dir*(inner+ShoreClearance+CliffPortApproach);
                const auto mouth=joint+dir*(inner+length-radius)+dir.Side()*bias;
                if (!FeedBasin(id,source,mouth,dir,allowance,plots,available)) return false;
                ponds.push_back(water.regions.size()-1);
            } else {
                // The spine is a minimum width of separating terrain. It
                // carries no path or material. Grow the outline before using
                // its real shore or escarpment as the limit for the next arm.
                Rows clipped;
                for (auto row : UnionRegionSpans(std::move(spine))) {
                    int x=row.first;
                    while (x<row.past) {
                        while (x<row.past && !available({x,row.y})) ++x;
                        const int first=x;
                        while (x<row.past && available({x,row.y})) ++x;
                        if (x>first) clipped.push_back({row.y,first,x});
                    }
                }
                spine=std::move(clipped);
                if (spine.empty()) return false;
                auto rims=DrawShelf(plan.places[id],front,allowance,std::move(spine),available,{});
                if (rims.empty()) return false;
                Record(id,front);
                if (wet) {
                    if (!Lake(id,std::move(rims),plots)) return false;
                    ponds.push_back(water.regions.size()-1);
                } else plan.shelves[id].rims=std::move(rims);
            }
            const auto& outline=wet ? water.regions.back().rims : plan.shelves[id].rims;
            auto envelope=MapInterior(map,ExpandRegionRims(map,outline,wet ? 2*ShoreClearance+1 : ShoreClearance+1));
            taken.insert(taken.end(),envelope.begin(),envelope.end());
            taken=UnionRegionSpans(std::move(taken));
        }
        if (action.Enabled() && !action.Reflection()) Relate(arms);
        if (wet) {
            if (!ponds.empty()) water.basinGroups.push_back(std::move(ponds));
            taken=water.SurveyExtent(map);
        }
        Rows protectedEnds;
        HomeRoom(protectedEnds,joint,inner);
        for (auto p : flanks) HomeRoom(protectedEnds,p,pass);
        plan.foreland=UnionRegionSpans(std::move(protectedEnds));
        for (int k=0;k<count;++k) {
            const auto& f=groups[k];
            Outlook base;
            Rows room;
            const auto width=std::sqrt(upland/(Pi*f.residents.size()));
            const auto aim=action.Reflection() && k ? (k+count-1)%count : k;
            const auto dry=flanks[aim];
            for (int player : f.residents) {
                const auto p=plan.seats[player].slot.target;
                // The first entrance serves the flank. An additional one
                // competes on savings to the meeting ground and neighbours.
                if (lifted) plan.trips.push_back({p,dry.Cell()});
                if (!flooded) plan.trips.push_back({p,joint.Cell(),lifted});
                else plan.trips.push_back({p,flanks[(aim+count-1)%count].Cell(),lifted});
                HomeRoom(room,Position(p),core);
                base.Add(Position(p),width);
                base.Add(Position(p)+f.bearing*Draw(-width,width)+f.bearing.Side()*Draw(-width,width),width*.86);
            }
            if (!lifted) continue;
            const auto free=[&](Point p) {
                if (Covers(taken,p) || Covers(plan.foreland,p)) return false;
                const auto v=Position(p)-joint;
                for (int j=0;j<count;++j) if (k!=j &&
                    Dot(v,groups[j].bearing)>Dot(v,f.bearing)) return false;
                return true;
            };
            for (auto row : room) for (int x=row.first;x<row.past;++x)
                if (!free({x,row.y}) || !map.FitsInteriorShelf({x,row.y},0,4)) {
                    return false;
                }
            if (!Shelf(f.id,base,upland,std::move(room),free)) return false;
            auto extra=MapInterior(map,ExpandRegionRims(map,plan.shelves[f.id].rims,ShoreClearance+1));
            taken.insert(taken.end(),extra.begin(),extra.end());
            taken=UnionRegionSpans(std::move(taken));
        }
        // A bridge across an arm has value even when both shores can
        // reach one another by walking around the head of the inlet.
        for (int i=0;i<count;++i) {
            auto a=groups[i].residents.front();
            auto b=groups[(i+1)%count].residents.front();
            if (i==1 && count==2) break;
            plan.trips.push_back({plan.seats[a].slot.target,plan.seats[b].slot.target,true});
        }
        plan.arrangement=flooded ? "joined-waters" : feeders ? "lake-streams" : wet ? "estuaries" : "passes";
        return true;
    }

    // Use water which did not fit inside the broad basins for tributaries
    // on the same composition. Match an entire set of mouths *before*
    // changing a bank. In particular a three-way rotation may use different
    // native axes, but may not turn only one of its arms into a river.
    std::vector<std::vector<WaterBody>> FeederArms(const FreeComposition::Bands& lakes,
        const std::vector<Rows>& limits,const Rows& reserved,int connectivity) const {
        std::vector<std::vector<WaterBody>> result(lakes.size());
        const auto& art=plan.composition;
        if (art.waterOrder!=n || !Connectivity::Main(connectivity) || (art.hydro!=2 && art.wet!=FreeComposition::Reaches)) return result;
        const int spare=(water.target-art.surveys.front().grouped)/n;
        // A spring widens above the crossing, and the two banks fan out
        // again at the mouth. Leave a full straight reach between them.
        constexpr int fan=CliffPortApproach;
        constexpr int throat=2*CliffPortApproach+2;
        const int minimum=2*fan+throat;
        const int maximum=std::min(spare/4,int(reach*.4));
        if (maximum<minimum) return result;
        struct Arm {
            int lake;
            Point lip,dir,side;
            double score;
            int run=0;
            Point at(int t,int offset=0) const {
                return lip+Point{t*dir.x+offset*side.x,t*dir.y+offset*side.y};
            }
        };
        std::vector<std::vector<Arm>> sites(lakes.size());
        for (int i=0;i<int(lakes.size());++i) {
            const auto& rims=lakes[i].rims;
            if (rims.size()!=1) continue;
            const auto basin=MapInterior(map,rims);
            const auto fits=[&](Arm& a) {
                // Seat the mouth inside the receiving body, with the same
                // lateral clearance as the flared end of the reach.
                for (int depth=1;depth<=ShoreClearance;++depth) {
                    const int radius=std::min(depth-1,fan/2);
                    for (int j=-radius;j<=1+radius;++j)
                        if (!Covers(basin,a.at(-depth,j))) return false;
                }
                for (int t=0;t<=maximum;++t) {
                    for (int s=-2;s<=3;++s) {
                        const auto p=a.at(t,s);
                        // The short reach carries its own width samples.
                        // Leave one extra source half-width for its curve
                        // on top of the full native shore clearance.
                        if (!map.FitsInteriorShelf(p,0,0,ShoreClearance+fan) || Covers(reserved,p) ||
                            art.PassageDistance(p,true)<=0.) return a.run>=minimum;
                        if ((t>=fan || s==0 || s==1) && Covers(basin,p)) return a.run>=minimum;
                        for (int j=0;j<int(limits.size());++j)
                            if (j!=i && Covers(limits[j],p)) return a.run>=minimum;
                    }
                    a.run=t;
                }
                return true;
            };
            for (auto edge:rims.front().Edges()) {
                Arm a{i,edge.high,Direction[edge.outward^2],Direction[(edge.outward+1)%4],0.};
                if (!fits(a)) continue;
                // Compare how much of the source and channel is on an
                // existing stream stroke rather than cutting into a ridge.
                for (int t=0;t<=minimum;t+=fan)
                    a.score+=art.Score(a.at(t),true)-std::max(0.,art.Score(a.at(t),false));
                sites[i].push_back(a);
            }
        }
        double best=-std::numeric_limits<double>::infinity();
        std::vector<Arm> family;
        for (const auto& list:sites) for (const auto& a:list) {
            std::vector<Arm> group{a};
            double value=a.score;
            int length=a.run;
            int j=a.lake;
            for (int k=1;k<n;++k) {
                j=lakes[j].next;
                const auto goal=action.Map(a.at(fan),k);
                const Arm* match=nullptr;
                double loss=std::numeric_limits<double>::infinity();
                for (const auto& b:sites[j]) {
                    if (!action.SameApproach(a.dir,b.dir,k)) continue;
                    const double gap=(Position(b.at(fan))-Position(goal)).Length();
                    // An oblique orbit can round a direction by 45°.
                    // Compare corresponding bank aprons, not the width
                    // of the short fan at one native channel mouth.
                    if (gap>ShoreClearance || gap>=loss) continue;
                    const bool separate=std::ranges::all_of(group,[&](const Arm& c) {
                        // Orthogonal bounding intervals of the two full
                        // reaches must leave both banks their native aprons.
                        const auto p=b.at(std::min(length,b.run)),q=c.at(std::min(length,b.run));
                        for (auto f:{&Point::x,&Point::y})
                            if (std::max(std::min(p.*f,b.lip.*f),std::min(q.*f,c.lip.*f))-
                                std::min(std::max(p.*f,b.lip.*f),std::max(q.*f,c.lip.*f))>
                                2*(fan+1)+(b.lake==c.lake ? 0 : 2*ShoreClearance)) return true;
                        return false;
                    });
                    if (separate) {loss=gap; match=&b;}
                }
                if (!match) break;
                group.push_back(*match);
                length=std::min(length,match->run);
                value+=match->score-loss/length;
            }
            value+=double(length)/maximum;
            if (int(group.size())==n && value>best) {
                best=value;
                family=std::move(group);
                for (auto& b:family) b.run=length;
            }
        }
        for (const auto& arm:family) {
            const int length=arm.run;
            auto& river=result[arm.lake].emplace_back();
            river.kind=WaterKind::River;
            std::vector<GuideSection> sections;
            const GuidePosition along{double(arm.dir.x),double(arm.dir.y)};
            const GuidePosition across{double(arm.side.x),double(arm.side.y)};
            // End the section a full flare inside the surveyed basin,
            // leaving room on the far side of the junction as well.
            for (int t=length;t>=-fan;--t) {
                const auto cell=arm.at(t);
                const auto axis=GuidePosition{cell.x+.5,cell.y+.5}+across*.5+along*.5;
                const double taper=std::clamp(1.-double(std::min(t,length-t))/fan,0.,1.);
                const double width=1.+taper*taper*(3.-2.*taper)*2.;
                sections.push_back({axis-across*width,axis+across*width,int(std::lround(2*width))});
                river.course.push_back(cell);
                river.bankWidths.push_back({sections.back().left.Cell(),sections.back().width});
                river.bankWidths.push_back({sections.back().right.Cell(),sections.back().width});
            }
            river.rims=SectionRims(map,sections,shapeSeed,false);
            // Follow the inlet to the locally deepest part of the lake.
            // An axial extension alone can hit a curving opposite bank.
            const auto& rim=lakes[arm.lake].rims.front();
            int bestDepth=fan,bestSide=0,bestRoom=-1;
            // Both the distance travelled into the lake and the space
            // beyond the sample count toward the clearance survey.
            for (int depth=fan;depth<=2*ShoreClearance && bestRoom<ShoreClearance*ShoreClearance;++depth) {
                const int drift=std::min(fan,depth-fan);
                for (int side=-drift;side<=drift;++side) {
                    const auto p=arm.at(-depth,side);
                    if (!Covers(lakes[arm.lake].rims,p)) continue;
                    int room=ShoreClearance*ShoreClearance;
                    for (auto edge:rim.Edges()) {
                        const auto delta=edge.high-p;
                        room=std::min(room,delta.x*delta.x+delta.y*delta.y);
                    }
                    if (room<=bestRoom) continue;
                    bool inside=true;
                    for (int t=fan+1;t<depth && inside;++t)
                        inside=Covers(lakes[arm.lake].rims,arm.at(-t,side*(t-fan)/(depth-fan)));
                    if (inside) {
                        bestDepth=depth;
                        bestSide=side;
                        bestRoom=room;
                    }
                }
            }
            for (int depth=fan+1;depth<=bestDepth;++depth) {
                const auto p=arm.at(-depth,bestSide*(depth-fan)/(bestDepth-fan));
                river.course.push_back(p);
            }
        }
        return result;
    }

    // With an oblique rotation the playable corners have no equivalent
    // sector. When the drawing fills the shared disc, let the ridges bid
    // for a foothold before the water level is chosen. These clearings
    // apply to water only. Relief still selects the actual cliff rims.
    void RidgeRoom(Rows& space) const {
        if (!water.forelandRadius || water.forelandRadius>=home ||
            relief<n*MinimumMainPlateauArea || !plan.composition.passages.empty()) return;
        const auto& art=plan.composition;
        const double shelfRadius=std::sqrt(MinimumMainPlateauArea/Pi)+CliffPortApproach;
        const double buffer=shelfRadius+ShoreClearance;
        const double spacing=buffer/std::sin(Pi/n);
        const double radius=reach-MinimumPlateauSection-shelfRadius;
        double best=-std::numeric_limits<double>::infinity();
        std::vector<Point> chosen;
        // One representative per orbit suffices. Compare actual native
        // centres, including the rounded images at the other bearings.
        for (int y=1;y<map.Extent();++y) {
            const auto [a,b]=map.AxisRange(y);
            for (int x=a;x<=b;++x) {
                const auto delta=Position({x,y})-centre;
                const double length=delta.Length();
                if (length<spacing || length>radius || delta.y<0 || std::atan2(delta.y,delta.x)>=2*Pi/n) continue;
                std::vector<Point> group;
                double rank=0.;
                for (int k=0;k<n;++k) {
                    const auto p=action.Map({x,y},k);
                    if (!map.FitsInteriorShelf(p,0,4,MinimumPlateauSection+int(std::ceil(shelfRadius))) ||
                        std::ranges::any_of(plan.seats,[&](const auto& h) {
                            return (Position(p)-Position(h.slot.target)).Length()<shelfRadius+water.forelandRadius;
                        })) break;
                    group.push_back(p);
                    rank+=art.Score(p,false)-art.Score(p,true);
                }
                if (int(group.size())==n && rank>best) {
                    best=rank;
                    chosen=std::move(group);
                }
            }
        }
        for (auto p:chosen) HomeRoom(space,Position(p),buffer);
    }

    // Seat one shared depression or two nested banks in the common
    // footprint. Price the wet band, not the disk that encloses it.
    // This choice precedes BOTH the passage axes and the water guides.
    void SurveyPool() {
        auto& art=plan.composition;
        if (!water.target) return;
        const double plot=std::sqrt(area/Pi);
        double limit=reach-bankRoom;
        for (const auto& h:plan.seats)
            limit=std::min(limit,(Position(h.slot.target)-centre).Length()-plot-bankRoom);
        const double radius=std::sqrt(water.target/Pi);
        if (limit<radius+CliffPortApproach) return;
        StudioRandom profile(shapeSeed,"rim-profile");
        // Only propose facets which close after the prescribed turn.
        // A mirror retains a facet normal along its axis.
        const int sides=profile.choose({0,0,6,8});
        const int facets=!sides || action.Reflection() ? sides : ((sides+n-1)/n)*n;
        const double allowance=facets ? std::cos(Pi/facets) : 1.;
        int island=0;
        {
            const double maxOuter=std::max(0.,(limit-CliffPortApproach)*allowance);
            const double channel=ShoreClearance+CliffPortApproach;
            const double inner=std::min({radius*(.6+.35*profile()),
                std::sqrt(std::max(0.,maxOuter*maxOuter-radius*radius)),
                (radius*radius-channel*channel)/(2*channel)});
            if (inner>=2*ShoreClearance) island=int(Pi*inner*inner);
        }
        const auto axis=action.Map(action.center+Point{1,0})-action.center;
        const double angle=action.Reflection() ? std::atan2(double(axis.y),double(axis.x))*.5 : Pi*profile();
        art.pool={island,facets,limit,angle};
    }

    // An inhabited inner bank needs room for one member of every
    // team. Size the two coastlines and both rows of homes together.
    // The difference of the two disk areas still pays the water quota.
    bool SplitRingHomes(Vec axis,int connectivity) {
        auto& pool=plan.composition.pool;
        // This arrangement promises exactly one inner and one outer home
        // per team. Two seats in a sector no longer imply one team.
        if (!pool.innerArea || members!=2 || plan.seats.front().slot.team!=1 ||
            plan.seats[1].slot.team!=1 || plan.seats.back().slot.team!=n ||
            action.Reflection() || !Connectivity::Main(connectivity) ||
            StudioRandom(shapeSeed,"ring-residents")()>=.5) return false;
        const double margin=home+bankRoom;
        const double innerHome=home/std::sin(Pi/n)+CliffPortApproach;
        const double outerHome=reach-margin;
        const double minRadius=innerHome+margin;
        const double maxRadius=outerHome-margin;
        const double minWidth=ShoreClearance+CliffPortApproach;
        const double maxWidth=BridgeSpan::MaximumWoodRows-2*(BankApproach::Setback+CliffPortApproach)-1;
        const double wet=water.target/Pi;
        if (maxRadius<=minRadius || maxWidth<minWidth) return false;
        const double low=std::max(minRadius,(wet-maxWidth*maxWidth)/(2*maxWidth));
        const double high=std::min(std::sqrt(std::max(0.,maxRadius*maxRadius-wet)),
            (wet-minWidth*minWidth)/(2*minWidth));
        if (high<low) return false;
        const double radius=std::lerp(low,high,StudioRandom(shapeSeed,"ring-radius")());
        pool.innerArea=int(Pi*radius*radius);
        pool.sides=0;
        pool.limit=std::sqrt(wet+radius*radius)+CliffPortApproach;
        const double near=radius-margin;
        for (int k=0;k<n;++k) {
            const auto a=centre+axis*near,b=centre+axis*outerHome;
            Seat(k,0,a,-1,0);
            Seat(k,1,b,-1,0);
            plan.trips.push_back({plan.seats[k*members].slot.target,plan.seats[k*members+1].slot.target,true});
        }
        return true;
    }

    // Value the dry cross section before assigning a water body.
    // Length, headroom at the player plots and the open side of a
    // reflected team district all constrain the same longitudinal axis.
    // All turns share a pitch and a continuous interval of admissible
    // phases. A home excludes an arc on each sampled station circle.
    // Intersect those constraints before choosing either sign of relief.
    bool PlanDivides(int cliffs) {
        auto& art=plan.composition;
        StudioRandom pick(shapeSeed,"winding-divides");
        // A positive wall may present either side to a free shoreline.
        // A through valley or waterfall already owns its cross section.
        const bool low=water.target ? !art.shoreContact : StudioRandom(shapeSeed,"divide-sign")()<.5;
        const bool coastal=water.target>0 && !low;
        if (water.target && (art.pool.limit ||
            art.wet==FreeComposition::Through || art.wet==FreeComposition::Fork ||
            art.wet==FreeComposition::Inflow || art.wet==FreeComposition::Watershed)) return false;
        if (!members || n<2 || action.Reflection() || pick()>=cliffs/300.) return false;
        const double period=2*Pi/n;
        const int depth=1+int(StudioRandom(shapeSeed,"divide-depth")()*art.tiers);
        const double head=MinimumPlateauSection*(1.+pick()*.4);
        constexpr double landing=MinimumPlateauSection+CliffPortApproach;
        const double half=head+(depth-1)*landing;
        const double pitch=art.armPitch;
        const double factor=std::hypot(1.,pitch);
        // A lower bound on separation, including the radial offset
        // between adjacent turns' closest stations.
        const double apron=(depth+1)*CliffPortApproach+head;
        const double inner=apron*factor/std::sin(period*.5);
        // All terminal caps share one radial budget. CheckDividerBypasses
        // crosses the outside window from the cap centre out to `span` and
        // sideways to ±span. Every corner of that outer rectangle must lie
        // inside the common LocalSize clearance at the bypass elevation.
        // Sample every direction so the budget does not depend on `phase`
        // (LocalSize is rectangular in screen axes and not 45°-symmetric).
        const int base=low ? 4*depth : 0;
        const double span=half+2*MinimumPlateauSection;
        const auto windowFits=[&](double centreRadius) {
            for (int deg=0;deg<360;deg+=2) {
                const double a=deg*(Pi/180.);
                const Vec dir{std::cos(a),std::sin(a)};
                const Vec side{-std::sin(a),std::cos(a)};
                for (const double across : {-span,0.,span})
                    for (const double ahead : {0.,span}) {
                        const auto p=(centre+dir*(centreRadius+ahead)+side*across).Cell();
                        if (!map.InsideLocalSize(p,base)) return false;
                    }
            }
            return true;
        };
        int loR=0, hiR=int(std::ceil(reach));
        while (loR<hiR) {
            const int mid=(loR+hiR+1)/2;
            if (windowFits(mid)) loR=mid; else hiR=mid-1;
        }
        // A native cliff back can shadow the outer strip beyond the cap.
        // Include the diagonal projection in the common bypass clearance.
        const double outer=loR-MinimumPlateauSection-(low ? 0. : std::hypot(BackProbe.x,BackProbe.y));
        if (outer-inner<half+2*head) return false;
        const int steps=int(std::ceil((outer-inner)*factor));
        const auto section=[&](int tier,int i) {
            const int outside=depth-1-tier;
            // At a shoreline the transition fan is another usable
            // landing. Give its supporting tier a continuous approach
            // back to the head. Upper ledges retain the narrow profile.
            const double bank=coastal && tier==0 ? MinimumPlateauSection : 0.;
            // A depressed stem has two inward-facing cliff footprints.
            // Reserve a continuous floor between them for its approach.
            const double core=low ? .5*MinimumPlateauSection : CliffPortApproach-1.75;
            const double stem=core+(CliffPortApproach-1)*outside+bank;
            return i==steps ? head+outside*landing : stem;
        };
        const auto radius=[&](int i){return inner+(outer-inner)*i/steps;};
        double volume=Pi*half*half;
        for (int i=0;i<steps;++i) volume+=2*section(0,i);
        if (volume*n>relief) return false;
        // Offset every nested wall from the same meandering spine.
        // Moving each rim independently would pinch out the ledge.
        // A narrow stem has no room to break a long alignment afterwards.
        // Bend the shared axis before excluding homes, tapering the lateral
        // offset to zero at the inner tip and the outer landing.
        const double stemLength=(outer-inner)*factor;
        constexpr double wavelength=MapGenMacroTerrain::MaximumSimpleReach;
        const double bendPhase=StudioRandom(shapeSeed,"divide-bend-phase")()*2*Pi;
        const auto twist=[&](double r) {
            const double s=(r-inner)*factor;
            const double station=s/(2*MinimumPlateauSection);
            const double bend=MapGenHills::Noise(station,.5,shapeSeed);
            const double taper=std::min({1.,s/landing,(stemLength-s)/landing});
            // Tangential motion only contributes 1 / factor along the
            // normal to a spiral. Measure the bend across the stem, just
            // as we measure wavelength along its length.
            const double offset=CliffPortApproach*factor*taper*std::sin(2*Pi*s/wavelength+bendPhase);
            return pitch*std::log(r/inner)+std::atan2(head*art.grain*bend+offset,r);
        };
        std::vector<std::pair<double,double>> blocked;
        for (auto& seat:plan.seats) {
            const auto p=Position(seat.slot.target)-centre;
            const double d=p.Length();
            for (int i=0;i<=steps;++i) {
                const double room=std::sqrt(area/Pi)+CliffPortApproach+1+section(0,i);
                const double r=radius(i);
                if (std::abs(d-r)>=room) continue;
                if (d+r<=room) return false;
                const double spread=std::acos(std::clamp((d*d+r*r-room*room)/(2*d*r),-1.,1.));
                if (2*spread>=period) return false;
                const double a=std::remainder(std::atan2(p.y,p.x)-twist(r),period);
                for (double mid:{a-period,a,a+period})
                    if (mid+spread>0 && mid-spread<period)
                        blocked.emplace_back(std::max(0.,mid-spread),std::min(period,mid+spread));
            }
        }
        blocked.emplace_back(period,period);
        std::ranges::sort(blocked);
        double end=0.,phase=0.,gap=0.;
        for (auto [a,b]:blocked) {
            if (a-end>gap) { gap=a-end; phase=(a+end)*.5; }
            end=std::max(end,b);
        }
        if (!gap) return false;

        if (water.target) {
            const auto room=map.Height()*(2*map.Width()-1)-players*area-water.target;
            const double buffer=2*(steps+Pi*half)*ShoreClearance+Pi*ShoreClearance*ShoreClearance;
            if (n*(volume+buffer)>room) return false;
        }
        auto drainage=std::move(art.strokes);
        art.strokes.clear();
        art.narrowDivide=true;
        art.land=low ? 4 : 2;
        art.tiers=depth;
        if (!coastal) art.shoreContact=0.;
        art.growth=0;
        art.divides.resize(depth);
        for (int tier=0;tier<depth;++tier) for (int k=0;k<n;++k) {
            auto& rims=art.divides[tier];
            Rows sections;
            auto& stroke=art.strokes.emplace_back(FreeComposition::Stroke{
                low ? FreeComposition::Valley : FreeComposition::Ridge,{},tier});
            Vec previous{};
            std::size_t first=0,past=0;
            for (int i=0;i<=steps;++i) {
                const double r=radius(i);
                const auto p=centre+Aim(Polar(phase+twist(r)),k)*r;
                // Only the outer head needs a landing. Along the stem
                // reserve the two cliff footprints, not a plateau.
                const double width=section(tier,i);
                const auto start=sections.size();
                HomeRoom(sections,p,width);
                const auto finish=sections.size();
                // Stations are spaced along the unbent spiral. A lateral
                // bend can put successive cross sections more than a stem
                // diameter apart. Sweep that chord if the two actual disks
                // have no common cell or edge (a corner is insufficient).
                bool joined=!i;
                for (auto a=first;a<past && !joined;++a) for (auto b=start;b<finish;++b) {
                    const auto& left=sections[a];
                    const auto& right=sections[b];
                    const int dy=std::abs(left.y-right.y);
                    if (dy<=1 && std::max(left.first,right.first)+dy<=std::min(left.past,right.past)) {
                        joined=true;
                        break;
                    }
                }
                if (!joined) {
                    const auto delta=p-previous;
                    const int count=int(std::ceil(delta.Length()));
                    for (int j=1;j<count;++j)
                        HomeRoom(sections,previous+delta*(double(j)/count),std::min(section(tier,i-1),width));
                }
                previous=p;
                first=start;
                past=finish;
                if (i%CliffPortApproach==0 || i==steps) stroke.path.push_back({p.x,p.y,width});
            }
            auto outline=OutlineRegionSpans(UnionRegionSpans(std::move(sections)),true);
            // A swept divider declares one solid face. At the tangent
            // between the stem and the cap a counter-wound pocket has
            // no owner. Preserve every outer component and never swallow
            // a reserved home when selecting the exterior.
            if (outline.size()>1) std::erase_if(outline,[&](const Contour& rim) {
                if (!rim.closed || TwiceDirectedArea(rim.Edges())>=0) return false;
                return std::ranges::none_of(plan.seats,[&](const auto& seat) {
                    return Covers(std::span(&rim,1),seat.slot.target);
                });
            });
            if (outline.size()!=1) throw std::logic_error("narrow divide lost a bank");
            rims.push_back(std::move(outline.front()));
        }
        if (water.target) for (auto& line:drainage)
            if (line.layer==FreeComposition::Stream || line.layer==FreeComposition::Bar)
                art.strokes.push_back(std::move(line));
        return true;
    }

    struct ValleySection {
        Vec axis;
        double extent,radius,divide,peak,wetGap;
        bool paired,open,inlet,flanks;
    };
    std::optional<ValleySection> SurveyValley(const StartPlan& settlement,int cliffs,int highways) const {
        const auto& art=plan.composition;
        if (!members || cliffs<=25 || !Connectivity::Main(settlement.connectivity) ||
            art.pool.limit || art.wet==FreeComposition::Through || art.wet==FreeComposition::Fork ||
            art.wet==FreeComposition::Inflow || art.wet==FreeComposition::Watershed) return {};
        StudioRandom pick(shapeSeed,"valley-section");
        const double c=cliffs*.01;
        if (pick()>(art.land==4 ? 1. : c/(1.+c))) return {};
        const auto normal=Bearing(settlement);
        // A straight native road can follow the shared divide. A point
        // rotation admits both axes; a mirror fixes the valley direction.
        const auto ax=std::abs(normal.x)>=std::abs(normal.y) ? Vec{0,1} : Vec{1,0};
        const auto axis=n>2 ? normal*std::cos(Pi/n)+normal.Side()*std::sin(Pi/n) :
            n==1 || action.Reflection() ? normal.Side() : (highways>=50 || pick()<.5 ? ax : normal.Side());
        const double plot=std::sqrt(area/Pi)+CliffPortApproach;
        double available=reach;
        // Measure against the whole orbit of rays. In an odd order a
        // ray's negative half does not belong to the same valley.
        for (int k=0;k<(n>2 ? n : 1);++k) {
            const auto ray=Aim(axis,k);
            for (const auto& seat:plan.seats) {
                const auto p=Position(seat.slot.target)-centre;
                if (n>2 && Dot(p,ray)<0) continue;
                available=std::min(available,std::abs(Dot(p,ray.Side()))-plot);
            }
        }
        // The rounded heads need a strip of playable upland beyond
        // them. Count their projection on both sides of the diamond.
        double dx=0.,dy=0.;
        for (int k=0;k<n;++k) {
            const auto ray=Aim(axis,k);
            dx=std::max(dx,std::abs(ray.x-ray.y));
            dy=std::max(dy,std::abs(ray.x+ray.y));
        }
        const auto halfLength=[&](double r) {
            const double margin=std::numbers::sqrt2*(r+MinimumPlateauSection);
            const double x=dx>0 ? (map.Width()-margin)/dx : reach*2;
            const double y=dy>0 ? (map.Height()-margin)/dy : reach*2;
            return std::min(x,y)+r;
        };
        constexpr int minRadius=ShoreClearance+MinimumPlateauSection;
        const double wide=std::min(available/(1.+.35*art.grain),halfLength(minRadius)/3.);
        if (wide<minRadius || halfLength(minRadius)<4*minRadius) return {};
        // A high saddle needs a second shelf between the two valley
        // lips. Budget its section and both setbacks before sizing
        // either river. A road can ascend this shelf with the terrain.
        const double shoulder=std::clamp((cliffs-50)/50.,0.,1.)*
            (MinimumPlateauSection+CliffPortApproach);
        const double gap=CliffPortApproach+CliffRules::Highway().lanes/2+MinimumPlateauSection;
        const bool saddle=n>1 && pick()<.5;
        // A land saddle lies between two extended arms. Keep room
        // for at least a diameter of travel between their round heads.
        const double reachLimit=saddle ? std::max(double(minRadius),(halfLength(wide)-gap)/4.) : wide;
        // A paired cross-valley highway needs both high shoulders
        // within a legal span. Price it before drawing the lower floor.
        const bool flanks=action.transform==MapSymmetry::Transform::Center &&
            HighwayCapacity(map,highways)>=2 && std::min(std::abs(axis.x),std::abs(axis.y))<1.e-8 &&
            StudioRandom(shapeSeed,"valley-crossings")()<.5;
        const double spanRoom=(BridgeSpan::MaximumHighLength-1)*.5;
        const double radius=std::lerp(double(minRadius),std::min({wide,reachLimit,
            flanks ? spanRoom : wide}),std::sqrt(c)*(.5+.5*pick()));
        StudioRandom ends(shapeSeed,"valley-ends");
        // An ordinary layout can have two independent banks even though
        // it has just one transformation. Require residents on both sides.
        const auto side=[&](const RegionalPlan::Home& h) {
            return Dot(Position(h.slot.target)-centre,axis.Side());
        };
        const bool open=n==1 ? cliffs>=50 && !water.target &&
            std::ranges::any_of(plan.seats,[&](const auto& h){return side(h)>0;}) &&
            std::ranges::any_of(plan.seats,[&](const auto& h){return side(h)<0;}) :
            ends()<.65 && (n==2 || map.Width()==map.Height());
        double end=halfLength(radius);
        if (!open) {
            // A closed tip promises a return on the raised, playable
            // side. Reserve the whole rounded head against all four
            // projected LocalSize edges, including the thinner top.
            const double clearance=radius+MinimumPlateauSection+CliffPortApproach;
            for (int k=0;k<n;++k) {
                const auto ray=Aim(axis,k);
                for (int x:{-1,1}) for (int y:{-1,1}) {
                    const auto lip=centre+Vec{double(x),double(y)}*(clearance/std::numbers::sqrt2);
                    while (end>radius && !map.InsideLocalSize((lip+ray*(end-radius)).Cell(),4))
                        end-=1.;
                }
            }
        }
        // Keep a traversable neck between successive round tips.
        const double divide=saddle ? (radius+gap+shoulder)/std::sin(Pi/n)-radius : 0.;
        if (divide+2*radius>=end) return {};
        const double peakRoom=radius-2*MinimumPlateauSection;
        const double peak=n>1 && !saddle && peakRoom>=MinimumPlateauSection && pick()<.5 ?
            std::min(.45*radius,peakRoom) : 0.;
        // Two opposed lips each need the real bank apron. A remnant
        // also owns the clearance outside its furthest possible rim.
        const double maxLip=radius-ShoreClearance;
        const double inner=std::max({divide+ShoreClearance,(maxLip+bankRoom)/(n==1 ? 1. : std::sin(Pi/n))-maxLip,
            peak ? radius-MinimumPlateauSection+CliffPortApproach+bankRoom : 0.});
        const double usable=end-ShoreClearance;
        const double maxWet=std::min(radius-ShoreClearance,usable);
        const double pairSpan=usable-inner;
        // Choose the extent of the dry floor independently of the
        // length of the channel. Closed arms have a return at the far
        // end. Open arms share the actual boundary of the diamond.
        const double edge=1./std::max(dx/map.Width(),dy/map.Height());
        const double run=edge-inner;
        const bool river=open && run>=BankApproach::SameReachSpacing+2*MinimumPlateauSection &&
            water.target>=n*std::max(4*run,Pi*std::pow(ShoreClearance+BankApproach::HalfWidth,2)+
                4*BankApproach::SameReachSpacing) && water.target<=2*n*maxWet*run && ends()<.75;
        const double pairRadius=std::min(maxWet,pairSpan*.5);
        const bool paired=river || (n>1 && water.target && (n>2 || divide || peak || pick()<.5) &&
            pairSpan>=2*MinimumPlateauSection && water.target>=n*MinimumMainPlateauArea &&
            water.target<=2*n*pairRadius*(pairSpan-pairRadius*(1.-Pi/4.)));
        if (water.target && !paired && (n>2 || divide || peak || water.target<MinimumMainPlateauArea ||
            water.target>2*maxWet*(2*usable-maxWet*(2.-Pi/2.)))) return {};
        return ValleySection{axis,end,radius,divide,peak,inner,paired,open,river,flanks};
    }

    bool CutValley(const ValleySection& section,int highways) {
        auto& art=plan.composition;
        auto& cut=art.valley;
        const auto [axis,extent,radius,divide,peak,inner,paired,open,inlet,flanks]=section;
        const auto normal=axis.Side();
        cut.divided=divide>0;
        art.upperBanks=open && !divide;
        plan.arrangement=divide ? (inlet ? "river-saddle" : "land-saddle") :
            peak ? "valley-remnant" : inlet ? "river-valley" : water.target ? "partial-riverbed" : "dry-valley";
        art.strokes.clear();
        art.land=4; // valleys
        art.growth=divide ? 2 : peak ? 4 : 0;
        art.tiers=1;
        // Only separated banks have an independent shore-facing side.
        if (!art.upperBanks || !inlet) art.shoreContact=0.;
        art.wet=inlet ? FreeComposition::Reaches : water.target ? FreeComposition::Lakes : FreeComposition::Dry;
        art.hydro=0;
        const double crossing=flanks ? std::round((divide+extent)*.5) : 0.;
        if (n==2 && highways>=50 && std::min(std::abs(normal.x),std::abs(normal.y))<1.e-8) {
            const auto width=double(CliffRules::Highway().lanes/2+CliffPortApproach);
            for (int sign:{-1,1}) {
                const auto at=centre+axis*(sign*crossing);
                art.passages.push_back({at.x,at.y,normal.x,normal.y,width,true});
                if (!flanks) break;
            }
        }
        // Sweep rounded sections of the same spine. The slow bend is
        // shared. Each bank has its own finer noise. A dry divide ends
        // both strokes; a water gap only ends the two wet strokes.
        const double endStation=open ? (Position(LastRiverStation(axis))-centre).Length() : extent;
        const auto path=[&](double a,double b,double width,FreeComposition::Layer layer,int turn=0) {
            const auto ray=Aim(axis,turn);
            const bool wet=layer==FreeComposition::Stream;
            auto& stroke=art.strokes.emplace_back(FreeComposition::Stroke{layer,{}});
            Rows spans;
            const double range=std::max(0.,b-a-2*width);
            const int steps=std::max(1,int(std::ceil(range)));
            for (int i=0;i<=steps;++i) {
                const double t=.5*(a+b)+range*(double(i)/steps-.5);
                const double u=std::abs(t)/radius;
                const double bend=MapGenHills::Noise(u*.5,.5,shapeSeed);
                // Continue the same cross section through the edge.
                // A rippled rim tangent to the diamond otherwise leaves
                // detached tips between two adjacent exits.
                const double edgeGain=!wet ?
                    std::clamp((endStation-std::abs(t)-radius)/radius,0.,1.) : 1.;
                const double swing=action.Reflection() ? 0. : std::copysign(1.,t)*std::min(1.,u)*bend*edgeGain;
                const auto p=centre+ray*t+ray.Side()*(.3*radius*art.grain*swing);
                const double change=MapGenHills::Noise(u*1.5,t/extent,CoordinateHash(turn,int(layer),shapeSeed));
                const auto d=p-centre;
                const double room=std::min(map.Width()-std::abs(d.x-d.y),map.Height()-std::abs(d.x+d.y))
                    /std::numbers::sqrt2-MinimumPlateauSection-(wet ? ShoreClearance : 0);
                const double limit=open && !wet ? width*2 : room;
                // The pool centre is a surveyed river mouth. Its
                // minimum wet section must survive the local bank noise.
                const double r=std::min({t-a,b-t,limit,width*(1.+.5*art.grain*change*edgeGain)});
                if (flanks && !wet) {
                    // Constrain the whole approach, including adjacent
                    // sections whose rounded shoulders reach the lane.
                    const double approach=CliffPortApproach+CliffRules::Highway().lanes/2;
                    const double lateral=std::max(0.,std::abs(std::abs(t)-crossing)-approach);
                    const double half=(BridgeSpan::MaximumHighLength-2)*.5-
                        std::abs(Dot(p-centre,normal));
                    HomeRoom(spans,p,std::min(r,std::hypot(lateral,half)));
                } else HomeRoom(spans,p,r);
                if (i%CliffPortApproach==0 || i==steps) stroke.path.push_back({p.x,p.y,r});
            }
            if (wet && inlet) HomeRoom(spans,Position((centre+ray*(.5*(a+b))).Cell()),width);
            if (open && !wet) {
                for (auto& row:spans) {
                    const auto [lo,hi]=map.AxisRange(row.y);
                    row.first=std::max(row.first,lo);
                    row.past=std::min(row.past,hi+1);
                }
                std::erase_if(spans,[](auto row){return row.first>=row.past;});
            }
            return OutlineRegionSpans(UnionRegionSpans(std::move(spans)),!wet);
        };
        const double end=open ? endStation+2*radius : extent;
        const int arms=n>2 ? n : divide ? 2 : 1;
        for (int k=0;k<arms;++k) {
            const bool backward=n==2 && k;
            const double a=n>2 ? (divide ? divide : -radius) : divide && !k ? divide : -end;
            const double far=open && n>2 ? (Position(LastRiverStation(Aim(axis,k)))-centre).Length()+2*radius : end;
            auto floor=path(a,backward ? -divide : far,radius,FreeComposition::Valley,n>2 ? k : 0);
            if (floor.size()!=1) return Reject("disconnected valley floor",centre.Cell());
            if (!divide && k) cut.cuts=CombineRegionRims(cut.cuts,floor,RimOperation::Join);
            else cut.cuts.push_back(std::move(floor.front()));
        }
        // This union describes a single floor. Opposing rounded arms
        // can enclose sub-resolution gaps at a tangent. A real remnant
        // is surveyed separately below, with its own bank and approaches.
        if (!divide && arms>1) std::erase_if(cut.cuts,[](const auto& rim) {
            const auto a=TwiceDirectedArea(rim.Edges());
            return a<0 && -a<2*MinimumConnectedRegionArea;
        });
        if (int(cut.cuts.size())!=(divide ? n : 1)) {
            std::string detail="changed valley incidence";
            for (const auto& loop:cut.cuts) {
                const auto p=loop.Edges().front().high;
                detail+=" "+std::to_string(TwiceDirectedArea(loop.Edges()))+"@"+std::to_string(p.x)+","+std::to_string(p.y);
            }
            return Reject(detail,centre.Cell());
        }
        if (water.target) {
            const double outer=extent-ShoreClearance;
            const int count=paired ? n : 1;
            const double capacity=inlet ? endStation-inner : paired ? outer-inner : 2*outer;
            const double areaPer=double(water.target)/count;
            // Invert the area of a capsule, including both end caps.
            // Low quotas shorten the wet reach before narrowing its bed.
            const double length=std::min(capacity,std::max(2*std::sqrt(areaPer/Pi),
                areaPer/(2*MinimumPlateauSection)+(2.-Pi/2.)*MinimumPlateauSection));
            const double width=areaPer/(length+std::sqrt(std::max(0.,length*length-(4-Pi)*areaPer)));
            const double station=inlet ? .5*(inner+endStation) : paired ? std::lerp(inner+length*.5,outer-length*.5,Draw(0.,1.)) : 0.;
            std::vector<int> basins;
            std::vector<std::size_t> group;
            for (int k=0;k<count;++k) {
                const bool backward=n==2 && k;
                const auto direction=n>2 ? Aim(axis,k) : axis*(backward ? -1. : 1.);
                const int id=Place("basin",All(),centre+direction*station,centre);
                if (inlet) {
                    // Let the native river survey own the full open reach.
                    // Its terminal pool and its banks share one water budget.
                    const auto source=LastRiverStation(direction);
                    const double run=(Position(source)-centre).Length()-inner;
                    // The terminal pool must retain the mouth after
                    // the legal bank displacement, not only on the draft.
                    // The receiving mouth is a square, while the survey
                    // uses a circular pool. Account for its corners even
                    // when a bank approaches on a diagonal.
                    const double cap=std::max(ShoreClearance+std::ceil(std::numbers::sqrt2*BankApproach::HalfWidth),
                        std::min(std::sqrt(areaPer/Pi)*.5,radius-ShoreClearance));
                    // A narrow water budget shortens the river from
                    // the valley end, preserving its external inlet.
                    const double lengthWet=std::min(run-cap,cap+std::max(0.,areaPer-Pi*cap*cap)/4.);
                    const double offset=inner+run-lengthWet;
                    const auto mouth=(centre+direction*offset).Cell();
                    const double freeRun=std::max(1.,lengthWet-cap);
                    const int span=std::max(4,int(std::lround((areaPer-Pi*cap*cap)/freeRun)));
                    const int budget=int(std::max(4.*lengthWet,areaPer-Pi*cap*cap+span*cap));
                    auto stream=PlanRiverReach(map,span,shapeSeed,source,mouth,{},budget,
                        ValleyProfile::Local,RiverDestination::Basin);
                    if (stream.course.empty() || stream.openMouths.empty())
                        return Reject("incomplete valley inlet",source);
                    const double at=backward ? -offset : offset;
                    auto lake=path(at-cap,at+cap,cap,FreeComposition::Stream,n>2 ? k : 0);
                    if (!Lake(id,std::move(lake),{},std::span(&stream,1))) return Reject("invalid valley inlet",source);
                } else {
                    const double t=backward ? -station : station;
                    auto lake=path(t-length*.5,t+length*.5,width,FreeComposition::Stream,n>2 ? k : 0);
                    if (!Lake(id,std::move(lake),{})) return Reject("invalid valley pool",plan.places[id].inside);
                }
                basins.push_back(id);
                if (count==1 || !action.Reflection()) group.push_back(plan.places[id].basin-1);
                else water.basinGroups.push_back({plan.places[id].basin-1});
            }
            if (!group.empty()) { Relate(basins); water.basinGroups.push_back(std::move(group)); }
        }
        auto wetRoom=water.SurveyExtent(map);
        if (peak) {
            // Survey the whole orbit against both the actual banks and
            // river aprons. A summit needs a walkable belt around it.
            double station=0.;
            const double belt=MinimumPlateauSection+CliffPortApproach;
            const double clearance=peak+belt;
            if (n>2 && extent>2*clearance) {
                const auto dry=CombineRegionRims(cut.cuts,OutlineRegionSpans(wetRoom,true),RimOperation::Subtract);
                const double start=clearance/std::sin(Pi/n);
                std::vector<double> sites;
                for (double t=std::ceil(start);t+clearance<=extent;t+=1.) {
                    bool inside=true;
                    for (int k=0;k<n && inside;++k) {
                        const auto here=(centre+Aim(axis,k)*t).Cell();
                        if (!Covers(dry,here)) { inside=false; break; }
                        for (const auto& rim:dry) for (const auto& edge:rim.Edges()) {
                            const auto delta=edge.high-here;
                            if (delta.x*delta.x+delta.y*delta.y<clearance*clearance) { inside=false; break; }
                        }
                    }
                    if (inside) sites.push_back(t);
                }
                // Give the common summit and the family of independent
                // summits weight in proportion to usable axial space.
                const double choice=StudioRandom(shapeSeed,"valley-summits")()*(sites.size()+clearance);
                if (choice<sites.size()) station=sites[std::size_t(choice)];
            }
            for (int k=0;k<(station ? n : 1);++k) {
                const auto anchor=(centre+Aim(axis,k)*station).Cell();
                const auto offset=anchor-action.center;
                auto local=PlanCentralRims(map,int(Pi*peak*peak),MinimumPlateauSection,
                    station ? CoordinateHash(k,n,shapeSeed) : shapeSeed,false,{},
                    [&](Point p){return (station ? peak+CliffPortApproach : radius-MinimumPlateauSection)-
                        (Position(p)-centre).Length();});
                if (local.size()!=1) return Reject("invalid valley remnant",anchor);
                auto edges=local.front().Edges();
                for (auto& e:edges) e.high=e.high+offset;
                cut.remnant.emplace_back(0,true,std::move(edges));
            }
        }
        return SurveyPlots(wetRoom);
    }

    bool Compose(const StartPlan& settlement,std::uint32_t seed,int highways,int wet,int cliffs,
        const std::optional<BasinRecipe>& basin,std::string_view& requested,int wave,bool forced) {
        auto& art=plan.composition;
        const auto ticket=water.target ? settlement.drainage : InlandWater::None;
        art.drainage=ticket;
        StudioRandom feature(seed,"large-composition");
        const bool emphasis=feature()<1./6 && reach>=65 && !forced &&
            Connectivity::Main(settlement.connectivity);
        if (!action.Enabled()) {
            if (!members || players!=int(settlement.slots.size()) || reach<home*2+ShoreClearance*2) return false;
            // A high connectivity target permits a common catchment. It
            // must still leave a share of fans to the independent arms.
            const bool fanBasin=ticket==InlandWater::Fan && StudioRandom(seed,"fan-layout")()<.5;
            if (fanBasin && players>=3 && water.target>players*ShoreClearance*reach &&
                water.target<=.72*reach*reach) art.landmark="catchment";
            const bool meeting=(!water.target || fanBasin || ticket==InlandWater::Inland) &&
                (players>=3 || (players==2 && highways<50)) &&
                settlement.connectivity>50 && reach>home*4+ShoreClearance*4 &&
                relief>players*Pi*core*core && (water.target==0 || water.target>=players*ShoreClearance*reach ||
                CoordinateHash(players,n,seed^0x6a6f696eu)%3==2) &&
                (plan.composition.landmark=="catchment" || CoordinateHash(players,n,seed^0x67617465u)%3==0);
            if (meeting && !emphasis) {
                art.Draw(map,seed,cliffs,0,wave,players,0,false,false,1.,0.);
                art.wet=water.target ? FreeComposition::Watershed : FreeComposition::Dry;
                requested=FreeComposition::waters[art.wet];
                return MeetingGround(settlement,{1.,0.}) && SurveyPlots(water.SurveyExtent(map));
            }
            art.landmark="none";
        }
        const auto axis=members ? Bearing(settlement) : Vec{1.,0.};
        const bool fixed=!forced && settlement.formation!=StartPlan::Formation::Free;
        plan.formation=fixed ? settlement.FormationName() : "free";
        plan.roles=members;
        // An existing formation is an aim, not a veto. Only keep a
        // fixed row untouched when both actual banks have enough room.
        const double halfWidth=water.target*.5/std::max(1.,std::numbers::sqrt2*std::max(map.Width(),map.Height()));
        const bool channel=settlement.longitudinal && std::ranges::all_of(plan.seats,[&](const auto& seat){
            return std::abs(Dot(Position(seat.slot.target)-centre,axis))>home+ShoreClearance+halfWidth+3;
        });
        auto catchment=action.Enabled() && (ticket==InlandWater::Fan || ticket==InlandWater::Inland) ?
            SurveyCatchment(axis,highways) : std::nullopt;
        if (ticket==InlandWater::Fan && catchment && n/catchment->stride<3) catchment.reset();
        if (!fixed && ticket==InlandWater::Lake) SurveyPool();
        if (ticket==InlandWater::Fan && members && !forced) {
            if (catchment) art.landmark="catchment";
            else if (!action.Enabled() && water.target>=3*reach*MinimumPlateauSection &&
                     water.target<=.72*reach*reach) {
                const bool four=water.target>=4*reach*MinimumPlateauSection && StudioRandom(seed,"fan-size")()<.5;
                art.landmark=four ? "four-arms" : "three-arms";
                art.centralArms=four ? 4 : 3;
            }
            else if ((n==2 || n%4==0) && water.target>=4*reach*MinimumPlateauSection &&
                     water.target<=.72*reach*reach) {
                art.landmark="four-arms";
                art.centralArms=4;
            }
        }
        if (!fixed && members && emphasis) {
            if (ticket==InlandWater::Single && !action.Reflection() && halfWidth>=2 && halfWidth<=reach/6)
                art.landmark="meander";
            else if ((!action.Enabled() || action.transform==MapSymmetry::Transform::Center) &&
                       !water.target && reach>=100 && action.sum%2==0 && HighwayCapacity(map,highways)>=3)
                art.landmark="parallel";
            else if (cliffs>=65 && !water.target && n<=2)
                art.landmark="ridge";
        }
        auto heading=art.centralArms ? Position(plan.seats.front().slot.target)-centre : axis;
        if (art.landmark=="four-arms" && action.Enabled() && !action.Reflection()) {
            // Fold the actual home clearances into one quarter-turn.
            // Putting an inlet behind a home leaves an isolated coastal
            // pool when the protected plot is subtracted from its stem.
            std::vector<std::pair<double,double>> blocked;
            for (const auto& seat:plan.seats) {
                auto v=Position(seat.slot.target)-centre;
                v.x*=reach*std::numbers::sqrt2/map.Width();
                v.y*=reach*std::numbers::sqrt2/map.Height();
                const auto a=std::atan2(v.y,v.x);
                const auto r=std::asin(std::min(1.,(home+ShoreClearance)/v.Length()));
                for (int i=-3;i<=3;++i)
                    blocked.emplace_back(a+i*Pi/2-r,a+i*Pi/2+r);
            }
            std::ranges::sort(blocked);
            double last=0.,widest=0.;
            for (auto [a,b]:blocked) {
                if (last>=Pi/2) break;
                if (a-last>widest) {
                    widest=a-last;
                    heading=Polar((a+last)*.5-Pi/8);
                }
                last=std::max(last,b);
            }
            if (widest*reach<MinimumPlateauSection) heading=axis;
        }
        art.Draw(map,seed,cliffs,wet,wave,int(settlement.slots.size()),
            false,basin.has_value(),forced,heading.x,heading.y,catchment.has_value(),home);
        art.roads=FreeHighwayStyle(seed,highways);
        if (art.landmark=="parallel")
            art.roads=StudioRandom(seed,"range-road")()<.5 ? "parallel" : "graded-parallel";
        const bool splitRing=action.Enabled() && SplitRingHomes(axis,settlement.connectivity);
        if (art.pool.limit) water.forelandRadius=int(std::ceil(std::sqrt(area/Pi)));
        // A common centre can belong to neighbouring pairs. Align each
        // lobe with their bisector, without rotating the home or ramp orbit.
        if (art.pool.limit && members>0 && n>=4 && n%2==0 &&
            StudioRandom(seed,"paired-centre")()<.5) {
            const auto a=Unit(Position(plan.seats[0].slot.target)-centre);
            const auto b=Unit(Position(plan.seats[members].slot.target)-centre);
            art.pool.sides=n/2;
            art.pool.angle=std::atan2(a.y+b.y,a.x+b.x);
            art.pool.paired=true;
        }
        const bool featured=art.landmark!="none";
        const bool divider=!fixed && !featured && art.wet!=FreeComposition::Reaches && PlanDivides(cliffs);
        const bool valleyRoom=action.Enabled() || !water.target || ticket==InlandWater::Inland;
        const auto section=!valleyRoom || fixed || featured || divider || art.armPitch ||
            art.wet==FreeComposition::Reaches ? std::nullopt : SurveyValley(settlement,cliffs,highways);
        if (!section) art.PlanPassages(map,settlement,highways,water.target);
        requested=FreeComposition::waters[art.wet];
        plan.arrangement=art.centralArms ? "radial-lake" : divider ? (art.land==4 ? "narrow-troughs" : "narrow-ridges") :
            art.armPitch ? (water.target ? "spiral-waters" : "spiral-relief") : requested;
        if (art.wet==FreeComposition::Watershed) return Watershed(axis,*catchment,cliffs);
        if (ticket==InlandWater::Parallel && art.wet==FreeComposition::Reaches && members &&
            reach>=45. && water.target>=std::max(16,4*n)*reach && water.target<=.90*reach*reach)
            return RiverNetwork(axis);
        if (art.wet==FreeComposition::Inflow) return Inward(*basin,highways);
        if (art.wet==FreeComposition::Through || art.wet==FreeComposition::Fork) {
            const double span=std::max(std::abs(axis.x+axis.y)/map.Width(),std::abs(axis.x-axis.y)/map.Height());
            const auto course=art.wet==FreeComposition::Fork ? Course::Fork :
                action.Reflection() ? Course::Valley : Course::Meander;
            const bool hold=fixed && channel && course!=Course::Fork && !art.estuary;
            if (!Channel(axis,int(std::lround(water.target*span*.5)),course,hold)) return false;
            if (hold && !action.Reflection() && members>=2 && highways>=50) {
                // Sample the actual trunk between the outer and inner
                // pairs. The road planner checks both dry approaches.
                const auto& line=water.regions.front().course;
                const auto along=axis.Side();
                const auto station=[&](Point p){return Dot(Position(p)-centre,along);};
                const double pitch=std::abs(station(plan.seats[1].slot.target)-station(plan.seats[0].slot.target));
                const double offset=std::max(.5*pitch,std::abs(station(plan.seats[0].slot.target))-.5*pitch);
                for (int sign:{-1,1}) plan.crossings.push_back(*std::ranges::min_element(line,{},[&](Point p){
                    return std::abs(station(p)-sign*offset);
                }));
            }
            return SurveyPlots(water.SurveyExtent(map));
        }
        Rows space;
        std::vector<int> homes;
        for (int k=0;k<n && members;++k) {
            const auto at=Position(plan.seats[k*members].slot.target);
            homes.push_back(Place("bank",Group(k),at,centre));
            for (int j=0;j<members;++j) plan.seats[k*members+j].place=homes.back();
        }
        Relate(homes);
        if (!members) {
            const int field=Place("plain",All(),centre,centre);
            for (auto& seat:plan.seats) seat.place=field;
        }
        if (section) {
            // The two actual sides of an open cut can have different
            // numbers of homes. They retain distinct bank owners.
            // A symmetry orbit identifies matching seats, not a bank.
            // Individual members of one sector can straddle the valley.
            if (n==2 && members && section->open && !section->divide) {
                const auto side=[&](Point p) { return Dot(Position(p)-centre,section->axis.Side())>0; };
                const auto first=side(plan.seats.front().slot.target);
                if (first!=side(plan.seats[members].slot.target)) {
                    for (auto i:homes) plan.places[i].players=0;
                    for (int i=0;i<players;++i) {
                        auto& seat=plan.seats[i];
                        seat.place=homes[side(seat.slot.target)!=first];
                        plan.places[seat.place].players|=1u<<i;
                    }
                }
            }
            if (!action.Enabled() && section->open) {
                plan.places[homes.front()].players=0;
                const auto opposite=Place("bank",0,centre,centre);
                for (int i=0;i<players;++i) {
                    auto& seat=plan.seats[i];
                    if (Dot(Position(seat.slot.target)-centre,section->axis.Side())>0) seat.place=opposite;
                    auto& bank=plan.places[seat.place];
                    if (!bank.players) bank.inside=seat.slot.target;
                    bank.players|=1u<<i;
                }
            }
            requested="valley";
            return CutValley(*section,highways);
        }
        if (art.pool.limit) {
            const bool ring=art.pool.innerArea>0;
            plan.arrangement=splitRing ? "settled-annulus" : ring ? "annulus" : art.land==8 ? "caldera" : "central-lake";
            auto banks=art.PoolRims(map,water.target,seed^0x77617472u);
            const int lake=Place("lake",All(),centre,centre);
            for (auto& seat:plan.seats)
                HomeRoom(space,Position(seat.slot.target),water.forelandRadius+ShoreClearance);
            if (!Lake(lake,std::move(banks),UnionRegionSpans(std::move(space)))) return false;
            const auto& body=water.regions.front();
            if (innerBanks.size()!=std::size_t(ring) || Covers(body.rims,action.center)==ring)
                return Reject("lost central shore circuit",action.center);
            water.basinGroups.push_back({0});
            const auto rows=MapInterior(map,body.rims);
            int overlap=0;
            for (auto r:rows) for (int x=r.first;x<r.past;++x)
                overlap+=Covers(rows,action.Map({x,r.y}));
            art.surveys.push_back({true,0,water.target,int(Pi*art.pool.limit*art.pool.limit),
                water.area,water.area,water.area,{{plan.places[lake].inside,water.area,water.area,overlap,0,0}}});
            return SurveyPlots(water.SurveyExtent(map));
        }
        // At a shared ring the foreland grows along the shore. Budget
        // the full plot area in the equivalent disk plus the bank apron;
        // the larger search radius is not an exclusion zone for water.
        const bool quarter=n==4 && map.Width()!=map.Height();
        const auto shoreRoom=art.perimeter>0. || !action.Exact() || quarter ? std::sqrt(area/Pi) : home;
        const bool roleRoom=settlement.formation==StartPlan::Formation::AxesCorners ||
            settlement.formation==StartPlan::Formation::Opposed;
        const bool fitAfter=art.centralArms && members;
        if (!fitAfter) for (auto& seat:plan.seats)
            HomeRoom(space,Position(seat.slot.target),shoreRoom+ShoreClearance+
                (roleRoom && relief>=n*Pi*(home+3)*(home+3) && settlement.connectivity ? 6 : 0));
        if (!action.Exact() && !plan.seats.empty() && relief>0) {
            const double radius=std::max(0.,reach-MinimumPlateauSection);
            const double spare=(Pi*radius*radius-water.target-relief)/plan.seats.size();
            // The equal-area disk measures usable ground. A native cliff
            // also consumes its landing strip inside the guide, and its
            // back faces must stay clear of the shared mineral anchors.
            const int buildable=int(std::ceil(std::sqrt(area/Pi)));
            water.forelandRadius=std::min(int(home),std::max(buildable+CliffPortApproach,
                int(std::ceil(std::sqrt(std::max(double(area),spare)/Pi)))));
            if (!fitAfter) RidgeRoom(space);
        }
        if (art.wet==FreeComposition::Dry) return SurveyPlots({});
        if (divider) {
            const auto apron=ExpandRegionRims(map,art.divides.front(),ShoreClearance);
            const auto held=MapInterior(map,apron);
            space.insert(space.end(),held.begin(),held.end());
            // The end of each divider needs both a native bank apron
            // and a dry shoulder. The long sides can still meet water.
            for (std::size_t k=0;k<art.divides.front().size();++k) {
                const auto cap=art.strokes[k].path.back();
                HomeRoom(space,{cap.x,cap.y},cap.r+ShoreClearance+MinimumPlateauSection);
            }
        }
        space=UnionRegionSpans(std::move(space));
        // A free basin is a closed figure in the drawing plane. Its
        // visible bank may stop at the map edge. Interior-only pools
        // and raised lakes still have their own surrounding shelf.
        const bool wholeOrbit=(action.Exact() || art.waterOrder<n) && (art.waterOrder<=2 || map.Width()==map.Height());
        const auto eligible=[&](Point p) {
            // An oblique image of a frame edge usually lies strictly
            // inside the diamond. Keep the bank apron in the common
            // frame so that shaping and confirmation can still close
            // every image without cutting an arc at the perimeter.
            return (wholeOrbit || (map.Contains(p) && std::ranges::all_of(Direction,
                [&](Point d){return map.Contains(p+Point{d.x*ShoreClearance,d.y*ShoreClearance});}))) &&
                !Covers(space,p);
        };
        // Budget feeder cross sections before broad basin growth. Do not
        // ask every lake to fill the sector and then try to add a river.
        const bool feeds=art.waterOrder==n && Connectivity::Main(settlement.connectivity) &&
            (art.hydro==2 || art.wet==FreeComposition::Reaches);
        const int reachArea=4*(4*CliffPortApproach+2)*n;
        constexpr int bankSpan=2*ShoreClearance+MinimumPlateauSection;
        const int allowance=feeds && art.passages.empty() &&
            water.target>=reachArea+n*bankSpan*bankSpan ? reachArea : 0;
        // Only the water contour survey uses the subgroup. All dry
        // clearance disks and later structural surveys keep the full orbit.
        const auto waterFrame=WaterSurveyFrame(art.waterOrder);
        auto lakes=art.Boundaries(waterFrame ? *waterFrame : map,seed^0x77617472u,water.target-allowance,true,0,eligible);
        if (lakes.empty()) {
            const auto& s=art.surveys.back();
            std::string detail;
            for (const auto& face:s.faces)
                detail+=" "+std::to_string(face.area)+"/"+std::to_string(face.overlap)+"->"+std::to_string(face.next);
            return Reject("no supported "+std::string(requested)+" contour, faces"+detail+", target="+std::to_string(s.target)+", room="+std::to_string(s.room)+
                " selected="+std::to_string(s.selected)+" spaced="+std::to_string(s.spaced),centre.Cell());
        }
        // Two projected basins can leave very different dry caps at a
        // diamond corner. Carry the complete playable cap to the other
        // basin before surveying landings. Never split a wet component.
        const auto& frame=waterFrame ? *waterFrame : map;
        const auto& turn=frame.symmetry;
        if (turn.Enabled() && turn.Exact()) for (int i=0;i<int(lakes.size());++i) {
            const auto& source=lakes[i];
            if (source.next==i || source.next<0 || source.next>=int(lakes.size())) continue;
            auto dry=CombineRegionRims(MapRims(map),source.rims,RimOperation::Subtract);
            for (const auto& rim:dry) {
                const int size=TwiceDirectedArea(rim.Edges())/2;
                if (size<MinimumConnectedRegionArea || size>4*MinimumMainPlateauArea ||
                    std::ranges::all_of(rim.Edges(),[&](RimEdge e){return e.InMap(map);})) continue;
                const auto rows=MapInterior(map,{rim});
                int j=i;
                for (int k=1;k<turn.order;++k) {
                    j=lakes[j].next;
                    if(j<0 || j>=int(lakes.size()) || j==i) break;
                    auto& target=lakes[j].rims;
                    int covered=0;
                    Rows projected;
                    for(auto r:rows) for(int x=r.first;x<r.past;++x) {
                        const auto q=turn.Map({x,r.y},k);
                        if (!map.Contains(q)) continue;
                        covered+=Covers(target,q);
                        projected.push_back({q.y,q.x,q.x+1});
                        for(auto d:Direction) if(!map.Contains(Point{x,r.y}+d)) {
                            const auto p=turn.Map(Point{x,r.y}+d,k);
                            projected.push_back({p.y,p.x,p.x+1});
                        }
                    }
                    if (covered*2<size) continue;
                    auto cap=OutlineRegionSpans(UnionRegionSpans(std::move(projected)),true);
                    auto edited=CombineRegionRims(target,cap,RimOperation::Subtract,false);
                    if (edited.size()==target.size()) target=std::move(edited);
                }
            }
        }
        if (action.Enabled() || Connectivity::Main(settlement.connectivity)) {
            std::vector<Point> positions;
            for (const auto& seat:plan.seats) positions.push_back(seat.slot.target);
            // Mouths, relay centres and both approach tips turn together
            // with the water. The homes above still use the full orbit.
            water.approaches=PlanMainlandLandings(waterFrame ? *waterFrame : map,lakes,space,positions,
                Connectivity::Main(settlement.connectivity));
        }
        // Shore styling is part of the same survey as the drawing.
        // It may round a bay into its shoulder but it must not swing
        // through the strip of a designed passage. No traffic route or
        // tile is committed here: only the temporary shaping view uses it.
        if (!art.passages.empty()) {
            const auto half=CliffRules::Highway().lanes/2;
            const double inset=art.passages.front().width-half;
            for (int y=1;y<map.Extent();++y) {
                const auto [lo,hi]=map.AxisRange(y);
                int first=-1;
                for (int x=lo;x<=hi+1;++x) {
                    const bool gap=x<=hi && art.PassageDistance({x,y},true)<=-inset;
                    if (gap && first<0) first=x;
                    if (!gap && first>=0) { space.push_back({y,first,x}); first=-1; }
                }
            }
            space=UnionRegionSpans(std::move(space));
        }
        // All the strokes were drawn together. The shared bank clearance
        // must hold while any one of them is shaped, even when its peer
        // has not yet been submitted. Use the same Minkowski sum as the
        // placement survey (diamond around the other bank, square around
        // this one). Keep the space free on both sides of the passage.
        const auto clearance=[&](const std::vector<Contour>& rims) {
            Rows guard;
            for (const auto& rim:rims) for (auto e:rim.Edges())
                // The editor protects the cell that would change sides.
                // The clearance survey measures the *dry* neighbour one
                // edge beyond that cell. Include this edge in the sum.
                for (int dy=-2*ShoreClearance-1;dy<=2*ShoreClearance+1;++dy) {
                    const int w=2*ShoreClearance+1-std::max(0,std::abs(dy)-ShoreClearance);
                    guard.push_back({e.high.y+dy,e.high.x-w,e.high.x+w+1});
                }
            return UnionRegionSpans(std::move(guard));
        };
        std::vector<Rows> limits(lakes.size());
        if (lakes.size()>1)
            for (std::size_t i=0;i<lakes.size();++i) limits[i]=clearance(lakes[i].rims);
        auto springs=FeederArms(lakes,limits,space,settlement.connectivity);
        for (std::size_t i=0;i<springs.size();++i) for (const auto& arm:springs[i]) {
            auto extra=clearance(arm.rims);
            limits[i].insert(limits[i].end(),extra.begin(),extra.end());
            limits[i]=UnionRegionSpans(std::move(limits[i]));
        }
        std::vector<int> basins;
        for (auto& band:lakes) {
            const auto at=RoomCentre(MapInterior(map,band.rims),centre.Cell(),1);
            if (!at) return false;
            const int id=Place("basin",All(),Position(*at),centre);
            Rows occupied=space;
            for (std::size_t i=0;i<lakes.size();++i) if (i!=basins.size())
                occupied.insert(occupied.end(),limits[i].begin(),limits[i].end());
            auto& feeders=springs[basins.size()];
            for (const auto& stream:feeders) for (auto p:stream.course)
                plan.stations.push_back({id,p,Breadth(stream,p,2)});
            if (!Lake(id,std::move(band.rims),occupied,feeders)) return Reject("invalid free water contour",*at);
            if (lakes.size()>1) limits[basins.size()]=clearance(water.regions.back().rims);
            basins.push_back(id);
        }
        for (int i=0;i<int(lakes.size());++i)
            plan.places[basins[i]].next=basins.at(lakes[i].next);
        for (auto a:basins) {
            std::vector<std::size_t> group;
            int b=a;
            do {
                group.push_back(plan.places[b].basin-1);
                b=plan.places[b].next;
            } while (b>a);
            if (b==a) water.basinGroups.push_back(std::move(group));
        }
        if (fitAfter) {
            if (!FitBankSeats(water,axis,axis.Side())) return Reject("unavailable radial banks",centre.Cell());
            for (int k=0;k<n;++k) plan.places[homes[k]].inside=plan.seats[k*members].slot.target;
        }
        for (int k=0;k<n && n>1;++k)
            plan.trips.push_back({plan.seats[k*members].slot.target,plan.seats[((k+1)%n)*members].slot.target,true});
        return SurveyPlots(water.SurveyExtent(map));
    }
    // Check inclusion before the draft enters the ordinary contact
    // survey. Region interiors are intervals of directed curves.
    bool SurveyPlots(const Rows& wet) {
        // This is a derived view of the current seats. A later bank
        // district may refine their level after the water-only survey.
        // Never compare that new survey with the same homes' old disks.
        plan.plots.clear();
        // SurveyExtent already includes the full shore clearance.
        // Adjacent intervals are legal. Reject actual intersection.
        const auto reserved=[&](const auto& rims) {
            if (wet.empty()) return false;
            for (auto row : MapInterior(map,rims))
                for (int x=row.first;x<row.past;++x) if (Covers(wet,{x,row.y})) return true;
            return false;
        };
        for (int i=0;i<int(plan.places.size());++i) {
            auto& p=plan.places[i];
            auto& rims=plan.shelves[i].rims;
            if (p.basin && p.parent>=0 && plan.places[p.parent].step) {
                const auto& lake=water.regions.at(p.basin-1);
                const auto waterRoom=ExpandRegionRims(map,lake.rims,ShoreClearance);
                if (!CombineRegionRims(waterRoom,plan.shelves[p.parent].rims,RimOperation::Subtract).empty())
                    return Reject("lake exceeds parent",p.inside);
            }
            if (rims.empty()) continue;
            if (p.parent>=0 && plan.places[p.parent].step) {
                const auto& boundary=plan.shelves[p.parent].rims;
                auto grown=ExpandRegionRims(map,rims,ShoreClearance);
                if (!CombineRegionRims(grown,boundary,RimOperation::Subtract).empty()) return Reject("shelf exceeds parent",p.inside);
            } else if (reserved(rims)) {
                auto above=rims;
                for (int j=i+1;j<int(plan.places.size());++j)
                    if (plan.places[j].parent==i && plan.places[j].step<0)
                        above=CombineRegionRims(above,plan.shelves[j].rims,RimOperation::Subtract);
                // An elevated lake occupies its parent shelf by design.
                // Only its own room can be subtracted from that parent.
                for (const auto& lake : plan.places) if (lake.basin) {
                    int host=lake.parent;
                    while (host>i) host=plan.places[host].parent;
                    if (host!=i) continue;
                    const auto& body=water.regions.at(lake.basin-1);
                    auto held=ExpandRegionRims(map,body.rims,ShoreClearance+1);
                    above=CombineRegionRims(above,held,RimOperation::Subtract);
                }
                if (reserved(above)) return Reject("shelf overlaps bank",p.inside);
            }
        }
        // The grow radius is a search limit. On oblique rotations the
        // corners beyond the common inscribed disc cannot pay for a
        // symmetric ridge. Share the disc's surplus among the homes before
        // reserving extra buffer. The core and actual plot area stay fixed.
        const double foreland=water.forelandRadius ? water.forelandRadius : home;
        for (auto& h : plan.seats) {
            const auto p=h.slot.target;
            if (!map.InsideLocalSize(p,h.level) || Covers(wet,p)) return Reject("home outside bank",p);
            if (h.level && !plan.places[h.place].reach && !Covers(plan.shelves[h.place].rims,p)) return Reject("home outside shelf",p);
            HomeRoom(plan.foreland,Position(p),foreland);
            const auto first=plan.plots.size();
            DiskRows(plan.plots,Position(p),StartPlot::DiskSquared(area));
            for (std::size_t i=first;i<plan.plots.size();++i) {
                const auto row=plan.plots[i];
                for (std::size_t j=0;j<first;++j) {
                    const auto previous=plan.plots[j];
                    if (row.y==previous.y && row.first<previous.past && previous.first<row.past)
                        return Reject("overlapping home cores",p);
                }
            }
        }
        plan.plots=UnionRegionSpans(std::move(plan.plots));
        plan.foreland=UnionRegionSpans(std::move(plan.foreland));
        return true;
    }
};
}

using SectionStation=RegionalPlan::SectionStation;

// Coastal supports may have merged during dry growth. Resolve both IDs
// against the same region list used by the relief accounting snapshot.
void RegionalPlan::SaveSections(const std::filesystem::path& stages,std::span<const RegionGuide> regions) const
{
    if (surveys.empty()) return;
    std::ofstream report(stages/"local-sections.tsv");
    report<<"parent\tchild\trise\tshared\tx\ty\tradius\tpaired-request\n";
    for (const auto& s:surveys) {
        const auto head=std::ranges::max_element(s.line,{},&SectionStation::radius)->p;
        const auto child=std::ranges::find_if(regions,[&](const RegionGuide& r) {
            return r.parent && r.heightDifference==s.rise && Covers(r.rims,head);
        });
        if (child==regions.end()) throw std::logic_error("missing section in relief plan");
        for (auto a:s.line)
            report<<child->parent<<'\t'<<(child-regions.begin())<<'\t'<<s.rise<<'\t'<<s.shared
                <<'\t'<<a.p.x<<'\t'<<a.p.y<<'\t'<<a.radius<<'\t'<<s.paired<<'\n';
    }
}

// Parameterise the inner ledge by the selected arc of its parent.
// Use the free spine's width profile, but select positions jointly
// inside the new boundary, including re-entrant bays. Counterparts share station order and
// widths, but use their own actual bank and corners.
static std::vector<SectionStation> FollowSectionArc(const MapDomain& map,const Contour& parent,
    std::vector<SectionStation> line,int clearance,
    const std::function<bool(RimEdge)>& selected)
{
    const auto& edges=parent.Edges();
    const int count=int(edges.size());
    int first=0,length=0;
    for (int i=0;i<count;++i) {
        if (!selected(edges[i]) || selected(edges[(i+count-1)%count])) continue;
        int size=1;
        while (size<count && selected(edges[(i+size)%count])) ++size;
        if (size>length) { first=i; length=size; }
    }
    if (!length) return line;
    // The joins at both ends still need space for the turn from the wet
    // wall into the dry wall and shore. Keep the tip off that fan.
    const int margin=std::min(ShoreClearance,length/4);
    first=(first+margin)%count;
    length-=2*margin;
    const auto bank=[&](double t) {
        return Position(edges[(first+int(std::round(t*(length-1))))%count].high);
    };
    const auto pairCost=[&](double t) {
        return (Position(line.front().p)-bank(t)).Length()+(Position(line.back().p)-bank(1-t)).Length();
    };
    const bool reverse=pairCost(1)<pairCost(0);
    // Each station needs a disk inside the support. Distances come
    // directly from the directed rim, not from a filled height map.
    struct Site { Point p; int room; };
    std::vector<Site> sites;
    const auto square=[](Point d) { return d.x*d.x+d.y*d.y; };
    const int stride=std::max(CliffPortApproach,(length+int(line.size())-1)/int(line.size()));
    for (auto row:MapInterior(map,{parent})) for (int x=row.first;x<row.past;++x) {
        const Point p{x,row.y};
        int room=INT_MAX;
        for (auto e:edges) room=std::min(room,square(e.Low()-p));
        if (room>clearance*clearance) sites.push_back({p,room});
    }
    // Dynamic programming in station order prevents independent normal
    // projections from jumping across a notch or folding around a cape.
    struct Label { double cost; int previous; };
    std::vector<std::vector<Label>> layers;
    constexpr auto inf=std::numeric_limits<double>::infinity();
    std::unordered_map<int,int> index;
    const auto key=[&](Point p){return p.y*map.Extent()+p.x;};
    for (int j=0;j<int(sites.size());++j) index[key(sites[j].p)]=j;
    for (int i=0;i<int(line.size());++i) {
        const double t=double(i)/(line.size()-1);
        const auto aim=bank(reverse ? 1-t : t).Cell();
        const double inset=line[i].radius+clearance;
        auto& labels=layers.emplace_back(sites.size(),Label{inf,-1});
        for (int j=0;j<int(sites.size());++j) {
            const auto [p,room]=sites[j];
            if (room<inset*inset) continue;
            const double distance=square(p-aim);
            if (!i) { labels[j]={distance,-1}; continue; }
            const int range=std::min(stride,int(line[i].radius+line[i-1].radius)-1);
            for (int dy=-range;dy<=range;++dy) for (int dx=-range;dx<=range;++dx) {
                const int step=dx*dx+dy*dy;
                if (step>range*range) continue;
                const Point q{p.x+dx,p.y+dy};
                if (!map.Contains(q)) continue;
                auto it=index.find(key(q));
                if (it==index.end()) continue;
                const double cost=layers[i-1][it->second].cost+distance+step;
                if (cost<labels[j].cost) labels[j]={cost,it->second};
            }
        }
    }
    const auto end=std::ranges::min_element(layers.back(),{},&Label::cost);
    if (end==layers.back().end() || !std::isfinite(end->cost))
        throw std::logic_error("no continuous section on supporting rim");
    int j=int(end-layers.back().begin());
    for (int i=int(line.size())-1;i>=0;--i) {
        line[i].p=sites[j].p;
        j=layers[i][j].previous;
    }
    return line;
}

// Extend the surveyed landing toward one continuous part of its support.
// The same offset applies on both sides of a dry/wet material transition.
static std::vector<Contour> PairedFlank(const MapDomain& map,const std::vector<Contour>& support,
    const std::vector<SectionStation>& line,bool existing,const std::function<bool(RimEdge)>& eligible)
{
    constexpr int gap=2; // native adjacent walls, measured from the low side
    Rows sweep,excluded;
    for (auto a:line) HomeRoom(sweep,Position(a.p),a.radius);
    std::vector<Point> bank;
    for (const auto& rim:support) {
        const auto& edges=rim.Edges();
        const int size=int(edges.size());
        int start=0,length=0,run=0;
        // Only the facing arc can share the narrow parallel ledge.
        // Its return may fold back beside the tapered end or cross a
        // junction. Leave the full approach on those other arms even
        // when they are far apart in station order.
        std::vector<bool> facing;
        facing.reserve(size);
        for (auto e:edges) {
            facing.push_back(eligible(e));
            HomeRoom(excluded,Position(e.Low()),facing.back() ? gap : gap+CliffPortApproach);
        }
        for (int i=0;i<2*size && run<size;++i) {
            run=facing[i%size] ? run+1 : 0;
            if (run>length) { length=run; start=i-run+1; }
        }
        if (length>int(bank.size())) {
            bank.clear();
            for (int j=0;j<length;++j) bank.push_back(edges[(start+j)%size].high);
        }
    }
    // Taper into the two returns. Keep only the connected sweep containing
    // the surveyed landing, even where a cape folds back on itself.
    for (int i=0;i<int(bank.size());++i) {
        const int reach=std::min({MinimumPlateauSection,i,int(bank.size())-1-i});
        if (reach>gap) HomeRoom(sweep,Position(bank[i]),reach);
    }
    // On a pre-existing platform the station survey has reserved an
    // extra ledge around each disk. Use only its bank-facing portion.
    if (existing && !bank.empty()) for (auto a:line) {
        const auto origin=Position(a.p);
        const auto distance=[&](Point p){return (Position(p)-origin).Length();};
        const auto q=*std::ranges::min_element(bank,{},distance);
        if (distance(q)>a.radius+2*MinimumPlateauSection) continue;
        const auto forward=Unit(Position(q)-origin);
        for (int j=1;j<=MinimumPlateauSection;++j) HomeRoom(sweep,origin+forward*j,a.radius);
    }
    auto envelope=OutlineRegionSpans(UnionRegionSpans(std::move(sweep)),true);
    auto apron=OutlineRegionSpans(UnionRegionSpans(std::move(excluded)),true);
    auto clipped=CombineRegionRims(envelope,support,RimOperation::Intersect);
    auto wall=CombineRegionRims(clipped,apron,RimOperation::Subtract);
    const auto head=std::ranges::max_element(line,{},&SectionStation::radius)->p;
    for (const auto& part:RegionComponents(MapInterior(map,wall))) {
        if (!Covers(part,head)) continue;
        auto rings=OutlineRegionSpans(part,true);
        if (rings.size()==1) return rings;
        // Interior apron pockets or a pinch vertex split one connected flank
        // into extra outlines. Redrawing the outer ring is only valid when the
        // filled interior stays inside `part` (which already excludes the apron).
        if (rings.empty()) return {};
        const auto outer=std::ranges::max_element(rings,[](const Contour& a,const Contour& b){
            return std::abs(TwiceDirectedArea(a.Edges()))<std::abs(TwiceDirectedArea(b.Edges()));
        });
        const auto solid=MapInterior(map,std::vector<Contour>{*outer});
        for (const auto& row:solid) {
            bool contained=false;
            for (const auto& allowed:part) {
                if (allowed.y<row.y) continue;
                if (allowed.y>row.y) break;
                if (allowed.first<=row.first && row.past<=allowed.past) { contained=true; break; }
            }
            if (!contained) return {};
        }
        auto single=solid.empty()?std::vector<Contour>{}:OutlineRegionSpans(solid,true);
        if (single.size()==1 && Covers(single,head)) return single;
        return {};
    }
    return {};
}

// Survey a narrow section with an independent local datum. The outer
// shelf and the signed inner face share stations, including the landing.
// Only the directed rims survive the survey.
void RegionalPlan::PlanSections(HeightField& map,WaterPlan& water,ContactPlanner& contacts,
    std::vector<RegionGuide>& regions,int density,std::uint32_t seed)
{
    surveys.clear();
    if (!density) return;
    const bool anchored=HasPrimaryRelief();
    // A street with planned bends needs its approach even when the
    // original relief is free. Local sections share this clearance.
    const bool preserveApproaches=anchored || std::ranges::any_of(composition.passages,
        [](const auto& p){return p.arterial && p.reach>0.;});
    StudioRandom choose(seed,"local-sections");
    StudioRandom flank(seed,"paired-flank");
    if (choose()>=density/150.) return;
    auto& group=map.symmetry;
    const int n=group.order;
    const int quota=DryPlateauLimits(map,density,seed,water.area).target;
    const double home=std::sqrt(water.startArea/Pi)+CliffPortApproach;
    Rows avoid=contacts.clearings;
    Rows protectedRoom=contacts.clearings;
    // Existing supports are usable on the inside. Keep the ledge
    // clear on both sides of every rim, including punched-out holes.
    const auto original=regions.size();
    std::vector<Rows> support(original);
    for (std::size_t id=1;id<original;++id) {
        const auto& rims=regions[id].rims;
        if (regions[id].parent || regions[id].heightDifference!=4) {
            auto room=MapInterior(map,rims);
            avoid.insert(avoid.end(),room.begin(),room.end());
            protectedRoom.insert(protectedRoom.end(),room.begin(),room.end());
        } else support[id]=MapInterior(map,rims);
        for (const auto& rim:rims) for (auto e:rim.Edges())
            avoid.push_back({e.high.y,e.high.x,e.high.x+1});
    }
    for (const auto& slot:water.settlement.slots) for (auto rows:{&avoid,&protectedRoom})
        HomeRoom(*rows,Position(slot.target),home);
    avoid=UnionRegionSpans(std::move(avoid));
    Rows blocked=avoid;
    if (contacts.envelope) {
        const auto banks=contacts.envelope();
        blocked.insert(blocked.end(),banks.begin(),banks.end());
        protectedRoom.insert(protectedRoom.end(),banks.begin(),banks.end());
    }
    protectedRoom=UnionRegionSpans(std::move(protectedRoom));
    blocked=UnionRegionSpans(std::move(blocked));
    const auto fits=[&](Point p,int r,const Rows& room,bool checkMap=true) {
        if (checkMap && !map.FitsInteriorShelf(p,0,8,r+CliffPortApproach)) return false;
        auto it=std::ranges::lower_bound(room,p.y-r,{},&RegionSpan::y);
        for (;it!=room.end() && it->y<=p.y+r;++it) {
            const int dx=p.x-std::clamp(p.x,it->first,it->past-1),dy=p.y-it->y;
            if (dx*dx+dy*dy<=r*r) return false;
        }
        return true;
    };
    const auto image=[&](Point p,int k) { return k ? group.Map(p,k) : p; };
    const int spacing=CliffPortApproach;
    const double side=std::min(map.Width(),map.Height());
    const auto owner=[&](Point p) {
        for (std::size_t id=1;id<original;++id) if (Covers(support[id],p)) return id;
        return std::size_t{};
    };
    int budget=quota-MeasureRelief(map,regions,water.area).base;
    const bool cut=choose()<.5;
    // An unrelated second district can carry the opposite relief.
    const bool coast=!anchored && contacts.coast && !water.shores.empty();
    const int count=!coast && n==1 && side>=12*MinimumPlateauSection && choose()<density/100. ? 2 : 1;
    for (int district=0;district<count;++district) {
        // A pre-existing cut already owns the low floor. Further
        // relief on its shoulder must stay above it.
        const bool pit=!anchored && (cut!=(district!=0));
        const int ledge=MinimumPlateauSection+(pit ? 1 : 0);
        const bool paired=!pit && flank()<density/100.;
        const int neck=pit ? MinimumPlateauSection : CliffPortApproach;
        const double landing=MinimumPlateauSection*(1.2+choose()*.65);
        const double centre=choose()*.6+.2;
        const double length=std::min(side*(.28+.32*choose()),double(quota)/n/(2*(ledge+neck)));
        if (length<4*MinimumPlateauSection) break;
        using Station=SectionStation;
        std::vector<Station> best;
        double score=0;
        const auto available=[&](RimEdge e) {
            return e.InMap(map) && fits(e.high,ledge,protectedRoom) &&
                (!preserveApproaches || composition.PassageDistance(e.high,false)>ledge);
        };
        Rows nearby;
        if (paired) {
            for (std::size_t id=1;id<original;++id) if (!support[id].empty())
                for (const auto& rim:regions[id].rims) for (auto e:rim.Edges())
                    if (available(e)) nearby.push_back({e.high.y,e.high.x,e.high.x+1});
            nearby=UnionRegionSpans(std::move(nearby));
        }
        const auto survey=[&](Vec at,Vec direction,bool along=false) {
            const auto normal=direction.Side();
            const double bend=choose()*2-1;
            std::vector<Station> line;
            int streak=0,longest=0;
            for (int j=0;j<=length;j+=spacing) {
                const double t=j/length;
                const double bump=std::max(0.,1.-std::abs(t-centre)*length/(2*landing));
                const double radius=neck+(landing-neck)*bump;
                const double offset=along ? radius-landing+spacing : bend*neck*std::sin(2*Pi*t);
                const auto p=(at+direction*(j-length*.5)+normal*offset).Cell();
                const int r=int(std::ceil(radius))+ledge;
                bool ok=true;
                for (int k=0;k<n && ok;++k) {
                    const auto q=image(p,k);
                    // At the landing allow an approach beyond the
                    // ledge. Between separate hills retain both returns.
                    const int apron=owner(q) ? (bump>0 ? CliffPortApproach : 0) : MinimumPlateauSection;
                    ok=fits(q,r,blocked) && (!apron || fits(q,r+apron,avoid)) &&
                        (!preserveApproaches || composition.PassageDistance(q,false)>r);
                    for (int m=0;m<k && ok;++m) {
                        if ((Position(q)-Position(image(p,m))).Length()<2*r+spacing) ok=false;
                        for (auto a:line) if ((Position(q)-Position(image(a.p,m))).Length()<
                            r+a.radius+ledge+spacing ||
                            (Position(image(p,m))-Position(image(a.p,k))).Length()<
                            r+a.radius+ledge+spacing) { ok=false; break; }
                    }
                }
                if (ok) {
                    const bool raised=owner(p)!=0;
                    if (!raised && (anchored || budget<(2*r+4*MinimumPlateauSection)*2*r*n)) ok=false;
                    for (int k=1;k<n && ok;++k) ok=bool(owner(image(p,k)))==raised;
                }
                if (!ok) { line.clear(); streak=longest=0; continue; }
                line.push_back({p,radius});
                if (paired && owner(p)) {
                    bool nearAll=true;
                    for (int k=0;k<n && nearAll;++k)
                        nearAll=!fits(image(p,k),int(radius)+2*ledge,nearby,false);
                    streak=nearAll ? streak+1 : 0;
                    longest=std::max(streak,longest);
                }
                if (line.size()*spacing<4*MinimumPlateauSection) continue;
                const double room=std::ranges::max_element(line,{},&Station::radius)->radius;
                if (room<MinimumPlateauSection+1) continue;
                const double value=(line.size()+longest)*spacing+2*room+choose()*MinimumPlateauSection;
                if (value>score) { best=line; score=value; }
            }
        };
        if (coast) {
            for (const auto& rim:water.shores) {
                if (rim.low || !rim.waterRegion) continue;
                const auto& edges=rim.Edges();
                const int size=int(edges.size()),span=2*MinimumPlateauSection;
                for (int i=span;i<size-span;i+=spacing) {
                    const auto tangent=Unit(Position(edges[i+span].high)-Position(edges[i-span].high));
                    if (tangent.Length()<.5) continue;
                    auto inward=tangent.Side();
                    if (Dot(inward,Position(edges[i].high)-Position(edges[i].Low()))<0) inward=inward*(-1);
                    const auto bank=Position(edges[i].high);
                    const double setback=ledge+landing+ShoreClearance+spacing;
                    survey(bank+inward*setback,tangent);
                }
            }
        } else {
            if (paired) for (std::size_t id=1;id<original;++id) if (!support[id].empty()) {
                for (const auto& rim:regions[id].rims) {
                    const auto& edges=rim.Edges();
                    const int size=int(edges.size()),span=2*ledge;
                    for (int i=0;size>2*span && i<size;i+=ledge) {
                        const auto e=edges[i];
                        if (!available(e)) continue;
                        const auto tangent=Unit(Position(edges[(i+span)%size].high)-Position(edges[(i+size-span)%size].high));
                        if (tangent.Length()<.5) continue;
                        auto inward=tangent.Side();
                        if (Dot(inward,Position(e.high)-Position(e.Low()))<0) inward=inward*(-1);
                        const auto at=Position(e.high)+inward*(ledge+landing);
                        if (owner(at.Cell())==id) survey(at,Dot(inward,tangent.Side())>0 ? tangent : tangent*(-1),true);
                    }
                }
            }
            const int stride=ledge+neck;
            for (int y=stride;y<map.Extent();y+=stride) for (int x=stride;x<map.Extent();x+=stride)
                if (fits({x,y},stride,blocked)) survey(Position({x,y}),Polar(choose()*Pi));
        }
        if (best.empty()) continue;
        std::vector<ContactPlanner::Face> bases;
        std::vector<std::vector<Contour>> nested;
        Rows reserve;
        int area=0;
        for (int k=0;k<n;++k) {
            Rows outer,inner;
            for (auto a:best) {
                const auto p=Position(image(a.p,k));
                HomeRoom(outer,p,a.radius+ledge);
                HomeRoom(inner,p,a.radius);
                HomeRoom(reserve,p,a.radius+ledge+MinimumPlateauSection);
            }
            outer=UnionRegionSpans(std::move(outer));
            area+=RegionArea(map,outer);
            bases.push_back({OutlineRegionSpans(outer,true),(k+1)%n});
            nested.push_back(OutlineRegionSpans(UnionRegionSpans(std::move(inner)),!pit));
        }
        const bool reuse=owner(best.front().p)!=0;
        if ((!reuse && area>budget) || std::ranges::any_of(bases,[](const auto& b){return b.rims.size()!=1;}) ||
            std::ranges::any_of(nested,[](const auto& b){return b.size()!=1;})) continue;
        const WaterPlan waterBeforeCoast=water;
        const auto rollbackCoast=[&](){ water=waterBeforeCoast; };
        if (!reuse && coast) contacts.coast(bases,.5,[&](Point p){
            return map.FitsInteriorShelf(p,0,4) && !Covers(avoid,p) && !owner(p);
        },[](Point){return 1.;});
        // Claim a new coastal base only as part of a real joint shore.
        // Otherwise the free coast remains owned by the water planner.
        if (coast && !reuse && std::ranges::none_of(bases,[&](const auto& face) {
            return std::ranges::any_of(face.rims.front().Edges(),contacts.shared);
        })) { rollbackCoast(); continue; }
        if (regions.empty()) regions.push_back({0,0,{}});
        const auto parent=regions.size();
        const auto normal=Unit(Position(best.back().p)-Position(best.front().p)).Side()*(flank()<.5 ? 1 : -1);
        // Pre-validate paired flank rings after contacts.coast and the normal
        // side draw so their order and side effects match ordinary candidates.
        // Rejecting an inconsistent district here is a candidate filter on
        // the single district pass, not a retry.
        std::vector<std::vector<Station>> paths;
        bool valid=true;
        for (int k=0;k<n;++k) {
            auto line=best;
            for (auto& a:line) a.p=image(a.p,k);
            if (!reuse && coast) {
                line=FollowSectionArc(map,bases[k].rims.front(),std::move(line),
                    pit ? MinimumPlateauSection : CliffPortApproach+1,contacts.shared);
                Rows inside;
                for (auto a:line) HomeRoom(inside,Position(a.p),a.radius);
                inside=UnionRegionSpans(std::move(inside));
                nested[k]=OutlineRegionSpans(inside,!pit);
                // Overlapping station disks describe one solid section.
                // When the spine bends back toward itself their union can
                // enclose a small void. Keep the envelope only after
                // proving the stations form one connected component.
                if (nested[k].size()>1 && RegionComponents(inside).size()==1) {
                    std::erase_if(nested[k],[&](const Contour& rim) {
                        return !Covers(std::span{&rim,1},line.front().p);
                    });
                }
                if (nested[k].size()!=1) {
                    if (paired) { valid=false; break; }
                    throw std::logic_error("disconnected inner ledge");
                }
            }
            if (paired) {
                const auto p=best.front().p;
                const Vec facing=k ? Unit(Position(image((Position(p)+normal*ledge).Cell(),k))-Position(image(p,k))) : normal;
                const auto& host=reuse ? regions[owner(line.front().p)].rims : bases[k].rims;
                auto wall=PairedFlank(map,host,line,reuse,[&](RimEdge e) {
                    if (!reuse && coast) return contacts.shared(e);
                    if (!e.InMap(map)) return false;
                    if (reuse && !available(e)) return false;
                    for (const auto& a:line) {
                        const auto delta=Position(e.high)-Position(a.p);
                        if ((reuse || Dot(delta,facing)>0) && delta.Length()<=a.radius+2*ledge) return true;
                    }
                    return false;
                });
                if (wall.size()!=1) { valid=false; break; }
                nested[k]=std::move(wall);
            }
            paths.push_back(std::move(line));
        }
        if (!valid || paths.size()!=std::size_t(n)) { rollbackCoast(); continue; }
        for (int tier=reuse ? 1 : 0;tier<2;++tier) {
            const int first=int(group.fronts.size());
            for (int k=0;k<n;++k) {
                const auto at=std::ranges::max_element(paths[k],{},&Station::radius)->p;
                const bool up=!tier || !pit;
                if (group.Enabled()) group.fronts.push_back({at,at,first+(k+1)%n,tier && up ? 4 : 0,1,up});
                const auto base=reuse ? owner(at) : parent+k;
                regions.push_back({tier ? base : 0,up ? 4 : -4,std::move(tier ? nested[k] : bases[k].rims)});
                if (tier) {
                    int shared=0;
                    if (contacts.shared) for (auto& rim:regions[base].rims)
                        shared+=int(std::ranges::count_if(rim.Edges(),contacts.shared));
                    surveys.push_back({up ? 4 : -4,shared,paired,std::move(paths[k])});
                }
            }
        }
        if (!reuse) budget-=area;
        if (coast) {
            contacts.clearings.insert(contacts.clearings.end(),reserve.begin(),reserve.end());
            contacts.clearings=UnionRegionSpans(std::move(contacts.clearings));
        }
        for (auto rows:{&blocked,&avoid,&protectedRoom}) {
            rows->insert(rows->end(),reserve.begin(),reserve.end());
            *rows=UnionRegionSpans(std::move(*rows));
        }
    }
}

bool ComposeInland(const HeightField& map,StartPlan& settlement,int area,int density,
    std::uint32_t seed,WaterPlan& water,RegionalPlan& drawing,int highways,int waterDensity)
{
    Drawing draft(map,settlement,area,density,water.target,seed);
    const auto offer=BasinRecipe::Choose(map,water.target,int(settlement.slots.size()),settlement.connectivity,
        density,seed,drawing.basin.has_value());
    if (drawing.basin && !offer)
        throw std::runtime_error("basin plan requires two sides, center symmetry, size >=144, compatible water, cliffs >=60 and connectivity >=80");
    if (!draft.Compose(settlement,seed,highways,waterDensity,density,drawing.basin ? drawing.basin : offer,
        drawing.selection.requested,drawing.wave,drawing.basin.has_value())) {
        drawing.selection.rejection=draft.rejection.empty() ? "insufficient room for layout" : draft.rejection;
        return false;
    }
    if (!draft.RelateInnerBanks()) {
        drawing.selection.rejection="unrelated inner banks";
        return false;
    }
    // With no crossings a high home cannot reach a lower shelf. Keep
    // low homes and depressions eligible. Leave other heights to the
    // normal dry-face planner around the starting catchments.
    if (!settlement.connectivity && std::ranges::any_of(draft.plan.seats,
        [](const auto& h){return h.level>0;})) {
        drawing.selection.rejection="raised home without access";
        return false;
    }
    draft.plan.selection=std::move(drawing.selection);
    drawing=std::move(draft.plan);
    water=std::move(draft.water);
    for (std::size_t i=0;i<water.regions.size();++i) water.regions[i].system=i+1;
    for (std::size_t i=0;i<drawing.seats.size();++i) settlement.slots[i]=drawing.seats[i].slot;
    return true;
}

void RegionalPlan::BindSurveyedSeats(const WaterPlan& water)
{
    const bool assigned=water.primary.empty() && seats.size()==water.settlement.slots.size();
    if (!assigned) seats.clear();
    plots.clear();
    // The initial dry survey can separate two close, unassigned homes.
    // Keep their district roles and update every endpoint once, here,
    // before any road or dry relief is planned.
    std::map<Point,Point> moved;
    for (std::size_t i=0;i<water.settlement.slots.size();++i) {
        const auto& slot=water.settlement.slots[i];
        if (assigned) {
            auto& seat=seats[i];
            if (seat.slot.target!=slot.target) moved.emplace(seat.slot.target,slot.target);
            seat.slot=slot;
            if (slot.preferredLevel>=0) seat.level=slot.preferredLevel;
        } else seats.push_back({slot,slot.island-1,std::max(0,slot.preferredLevel)});
        // A fixed centre cannot move away from a prospective landing.
        // Protect its compulsory pad. The rest grows on the committed shelf.
        if (slot.fixed) {
            for (int y=-2;y<=3;++y) plots.push_back({slot.target.y+y,slot.target.x-2,slot.target.x+4});
        } else DiskRows(plots,Position(slot.target),StartPlot::DiskSquared(water.startArea));
    }
    if (!moved.empty()) for (auto& trip:trips) for (auto p:{&trip.from,&trip.to})
        if (auto it=moved.find(*p);it!=moved.end()) *p=it->second;
    plots=UnionRegionSpans(std::move(plots));
}

void RegionalPlan::PlanNeighbourhoods(const HeightField& map,WaterPlan& water,
    std::vector<RegionGuide>& terraces,int density,std::uint32_t seed)
{
    if (!water.primary.empty() || water.settlement.slots.size()<2 || !density) return;
    if (!map.symmetry.Enabled() && composition.land==8 && places.empty() && water.drops.empty()) return;
    Drawing draft(map,water.settlement,water.startArea,density,water.area,seed);
    if (basin) {
        if (basin->bankHomes) {
            draft.plan=*this;
            const bool onReach=draft.members>1 && water.drops.size()>2;
            if (onReach ? draft.ReachHomes(water,terraces) : draft.BankDistricts(water,terraces))
                *this=std::move(draft.plan);
        }
        for (std::size_t i=0;i<seats.size();++i) water.settlement.slots[i]=seats[i].slot;
        // A traveller from a raised home needs TWO changes of level.
        // Expose the intervening low floor as a destination so that
        // both ramps can earn access before either one has been built.
        const auto axis=Position(basin->Axis());
        for (auto crossing : crossings) for (int side : {-1,1}) {
            const auto across=axis.Side()*side;
            const auto origin=Position(crossing);
            const auto near=std::ranges::min_element(seats,{},[&](const Home& h) {
                const auto delta=Position(h.slot.target)-origin;
                return Dot(delta,across)>0 ? delta.Length() : std::numeric_limits<double>::max();
            });
            const auto start=near->slot.target;
            std::optional<Point> bank,gap;
            for (int t=1;t<map.Extent();++t) {
                const auto p=(origin+across*t).Cell();
                if (!map.Contains(p) || Dot(Position(start)-Position(p),across)<=0) break;
                if (std::ranges::any_of(water.regions,[&](const auto& r){return Covers(r.rims,p);})) continue;
                const bool high=std::ranges::any_of(terraces,[&](const auto& r){
                    return r.heightDifference && Covers(r.rims,p);
                });
                if (high) bank=p;
                else if (bank) {
                    const auto q=(Position(p)+across*CliffPortApproach).Cell();
                    if (map.InsideLocalSize(q,0) && !std::ranges::any_of(shelves,[&](const auto& r){
                        return !r.rims.empty() && Covers(r.rims,q);
                    })) gap=q;
                    break;
                }
            }
            if (!bank) continue;
            if (near->level && gap) {
                trips.push_back({start,*gap});
                trips.push_back({*gap,*bank});
            }
            trips.push_back({start,*bank,bool(near->level)});
        }
        return;
    } else if (!map.symmetry.Enabled() && !water.drops.empty() && terraces.size()>1 &&
               (places.empty() || places.front().kind=="river")) {
        // The upper reaches have now acquired real contours. Settle
        // against those shelves before reserving any dry growth or roads.
        if (!places.empty()) draft.plan=*this;
        else {
            draft.plan.composition=composition;
            draft.plan.selection=selection;
            draft.plan.arrangement=arrangement;
            const int id=draft.Place("bank",draft.All(),draft.centre,draft.centre);
            for (auto& seat:draft.plan.seats) seat.place=id;
        }
        draft.plan.foreland.clear();
        const auto normal=draft.Bearing(water.settlement);
        if (!draft.FitBankSeats(water,normal,normal.Side(),terraces) ||
            !draft.SurveyPlots(water.SurveyExtent(map))) throw std::runtime_error(draft.rejection);
    } else if (map.symmetry.Enabled() || (!selection.requested.empty() && !places.empty() && water.drops.empty())) {
        if (terraces.size()>1 || seats.size()!=water.settlement.slots.size() || places.empty()) return;
        draft.plan=*this;
        if (!draft.RoleHeights(water,density>=50 && Connectivity::Main(water.settlement.connectivity))) return;
    } else if (!places.empty() && places.front().kind=="river") {
        draft.plan=*this;
        if (water.drops.empty()) {
            if (!draft.BankHeights(water)) return;
        } else if (!draft.ReachHomes(water,terraces)) return;
    } else {
        draft.plan.composition=composition;
        draft.plan.selection=selection;
        draft.plan.arrangement=arrangement;
        if (!places.empty() || !draft.Neighbourhoods(water,terraces)) return;
    }
    *this=std::move(draft.plan);
    for (std::size_t i=0;i<seats.size();++i) water.settlement.slots[i]=seats[i].slot;
}

void RegionalPlan::PlanJourneys(HeightField& map,WaterPlan& water,std::vector<RegionGuide>& terraces,
    int density,std::uint32_t seed)
{
    if (!water.primary.empty() || seats.size()<2 || !density || !water.settlement.connectivity) return;
    // On a free layout the centres become known during the dry survey.
    // Give these homes the same anchored shelf contract as an exact orbit.
    if (!map.symmetry.Enabled() && composition.land!=8 && places.empty() && terraces.size()<=1 && density>=50 &&
        Connectivity::Main(water.settlement.connectivity)) {
        Drawing draft(map,water.settlement,water.startArea,density,water.area,seed);
        draft.plan=*this;
        if (draft.RoleHeights(water,true)) {
            *this=std::move(draft.plan);
            for (std::size_t i=0;i<seats.size();++i) water.settlement.slots[i]=seats[i].slot;
            Insert(terraces,map.symmetry);
        }
    }
    // Empty diameter disks identify neighbours without assuming a ring
    // or ordered teams. Only the endpoints are goals, never a fixed path.
    for (std::size_t i=0;i<seats.size();++i) for (std::size_t j=0;j<i;++j) {
        const auto a=seats[i].slot.target,b=seats[j].slot.target;
        if (a==b || std::ranges::any_of(seats,[&](const Home& seat) {
            const auto p=Position(seat.slot.target);
            return Dot(p-Position(a),p-Position(b))<0;
        })) continue;
        if (std::ranges::none_of(trips,[&](const TravelGoal& t) {
            return (t.from==a && t.to==b) || (t.from==b && t.to==a);
        })) trips.push_back({a,b});
    }
    map.trips=trips;
    if (map.residences.empty()) for (auto& seat:seats) map.residences.push_back(seat.slot.target);
}

void RegionalPlan::PlanBankHomes(HeightField& map,WaterPlan& water,std::vector<RegionGuide>& banks,
    int density,std::uint32_t seed)
{
    if (density<50 || composition.valley.cuts.empty() ||
        seats.empty() || seats.size()!=water.settlement.slots.size()) return;
    Drawing draft(map,water.settlement,water.startArea,density,water.area,seed);
    draft.plan=*this;
    if (!draft.RoleHeights(water,true,banks)) return;
    const auto first=places.size();
    *this=std::move(draft.plan);
    const int front=int(map.symmetry.fronts.size());
    for (auto id=first;id<places.size();++id) {
        const auto& p=places[id];
        auto& shelf=shelves[id];
        for (std::size_t i=1;i<banks.size();++i) if (!banks[i].parent && Covers(banks[i].rims,p.inside)) {
            shelf.parent=i;
            break;
        }
        if (!shelf.parent) throw std::logic_error("missing supporting bank for home");
        banks.push_back(std::move(shelf));
        map.symmetry.fronts.push_back({p.inside,p.front,front+p.next-int(first),4,p.entrances,true,
            0,p.accessOrder,-1,-1,int(id)});
    }
    for (std::size_t i=0;i<seats.size();++i) water.settlement.slots[i]=seats[i].slot;
}

void RegionalPlan::Insert(std::vector<RegionGuide>& terraces,MapSymmetry& action)
{
    if (shelves.empty()) return;
    if (terraces.empty()) terraces.push_back({0,0,{}});
    std::vector<std::size_t> owner(places.size());
    std::vector<int> level(places.size()),front(places.size(),-1);
    for (int i=0;i<int(places.size());++i) {
        const auto& p=places[i];
        if (p.basin) {
            front[i]=int(action.fronts.size());
            const bool island=p.parent>=0 && places[p.parent].basin==p.basin;
            level[i]=p.parent<0 ? (!composition.divides.empty() && composition.land==4 ? 4*composition.tiers : 0) :
                level[p.parent];
            action.fronts.push_back({p.inside,p.front,-1,level[i],0,island,p.basin,0,-1,island ? front[p.parent] : -1,i});
            continue;
        }
        if (!p.step) continue;
        const int base=p.parent<0 ? 0 : level[p.parent];
        level[i]=base+p.step;
        if (p.reach) continue;
        shelves[i].parent=p.parent<0 ? 0 : owner[p.parent];
        owner[i]=terraces.size();
        terraces.push_back(std::move(shelves[i]));
        front[i]=int(action.fronts.size());
        const int enclosing=p.parent<0 || places[p.parent].basin ? -1 : front[p.parent];
        action.fronts.push_back({p.inside,p.front,-1,std::min(level[i],base),p.entrances,p.step>0,
            0,p.accessOrder,-1,enclosing,i});
    }
    for (int i=0;i<int(places.size());++i)
        if (front[i]>=0) action.fronts[front[i]].next=front[places[i].next];
}

void RegionalPlan::Save(const std::filesystem::path& stages) const
{
    std::ofstream(stages/"large-composition.tsv")<<"proposal\tcentral-arms\n"
        <<composition.landmark<<'\t'<<composition.centralArms<<'\n';
    if (!selection.requested.empty()) {
        std::ofstream out(stages/"layout.tsv");
        out<<"planner\twater-layout\tarrangement\n";
        out<<"free\t"<<selection.requested<<'\t'<<arrangement<<'\n';
        composition.Save(stages);
        if (!selection.rejection.empty())
            std::ofstream(stages/"layout-rejection.txt")<<selection.rejection<<'\n';
    }
    if (basin) basin->Save(stages/"basin.plan");
    if (!crossings.empty()) {
        std::ofstream out(stages/"regional-crossings.tsv");
        out<<"x\ty\n";
        for (auto p : crossings) out<<p.x<<'\t'<<p.y<<'\n';
    }
    if (places.empty() && seats.empty()) return;
    if (roles) {
        std::ofstream out(stages/"seat-roles.tsv");
        out<<"player\tformation\tsector\trole\tx\ty\tlevel\n";
        for (int i=0;i<int(seats.size());++i) {
            const auto& h=seats[i];
            out<<i<<'\t'<<formation<<'\t'<<i/roles<<'\t'<<i%roles<<'\t'<<h.slot.target.x<<'\t'<<h.slot.target.y<<'\t'<<h.level<<'\n';
        }
    }
    if (!trips.empty()) {
        std::ofstream demands(stages/"regional-trips.tsv");
        demands<<"from-x\tfrom-y\tto-x\tto-y\tshortcut\n";
        for (auto [a,b,shortcut] : trips)
            demands<<a.x<<'\t'<<a.y<<'\t'<<b.x<<'\t'<<b.y<<'\t'<<shortcut<<'\n';
    }
    if (!upperRoute.empty()) {
        std::ofstream links(stages/"regional-route.tsv");
        links<<"visit\tx\ty\n";
        for (std::size_t i=0;i<upperRoute.size();++i)
            links<<i<<'\t'<<upperRoute[i].x<<'\t'<<upperRoute[i].y<<'\n';
    }
    std::ofstream plotsLog(stages/"plot-clearance.tsv");
    plotsLog<<"y\tfirst\tpast\n";
    for (const auto row : plots) plotsLog<<row.y<<'\t'<<row.first<<'\t'<<row.past<<'\n';
    std::ofstream sites(stages/"regional-places.tsv"),rows(stages/"regional-spines.tsv"),homes(stages/"regional-seats.tsv");
    sites<<"arrangement\tplace\tkind\tplayers\tnext\tparent\tstep\tx\ty\tfront-x\tfront-y\tentrances\taccess-order\tbasin\treach\n";
    for (std::size_t i=0;i<places.size();++i) {
        const auto& p=places[i];
        sites<<arrangement<<'\t'<<i<<'\t'<<p.kind<<'\t'<<p.players<<'\t'<<p.next<<'\t'<<p.parent<<'\t'<<p.step
            <<'\t'<<p.inside.x<<'\t'<<p.inside.y<<'\t'<<p.front.x<<'\t'<<p.front.y<<'\t'<<p.entrances<<'\t'<<p.accessOrder<<'\t'<<p.basin<<'\t'<<p.reach<<'\n';
    }
    rows<<"place\tx\ty\twidth\n";
    for (auto s : stations)
        rows<<s.place<<'\t'<<s.at.x<<'\t'<<s.at.y<<'\t'<<s.width<<'\n';
    homes<<"player\tx\ty\tteam\tplace\tlevel\n";
    for (std::size_t i=0;i<seats.size();++i) {
        const auto& h=seats[i];
        homes<<i<<'\t'<<h.slot.target.x<<'\t'<<h.slot.target.y<<'\t'<<h.slot.team<<'\t'<<h.place<<'\t'<<h.level<<'\n';
    }
}
}
