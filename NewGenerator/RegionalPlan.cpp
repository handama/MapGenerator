#include "RegionalPlan.h"
#include "ContourEdit.h"
#include "MapObjects.h"
#include "WaterPlan.h"
#include "RiverCourse.h"
#include "GroundBridge.h"
#include "../MapGenerator/MapGenHillSurface.h"

#include <bit>
#include <cmath>
#include <fstream>
#include <numbers>
#include <limits>
#include <random>
#include <ranges>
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
    Drawing(const HeightField& map,const StartPlan& slots,int area,int density,int wet,std::uint32_t seed)
        : map(map),action(map.symmetry),n(action.order),members(int(slots.slots.size())/n),
          players(n*members),area(area),
          relief(DryPlateauLimits(map,density,seed,wet).target),
          centre{(map.Width()+map.Height())*.5,(map.Width()+map.Height())*.5},
          reach(std::min(map.Width(),map.Height())/std::numbers::sqrt2),
          home(MapGenControls::StartingPlotGrowRadius(area)),shapeSeed(seed),random(seed^0x66616365u) {
        water.target=wet;
        for (auto slot : slots.slots) plan.seats.push_back({slot,-1,0});
    }
    double Draw(double lo,double hi) {
        return lo+(hi-lo)*double(random())/std::mt19937::max();
    }
    unsigned Group(int turn) const { return ((1u<<members)-1)<<(members*turn); }
    unsigned All() const { return (1u<<players)-1; }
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
        })!=1) return false;
        WaterBody lake{WaterKind::Lake,{},std::move(rims),{},{},{}};
        lake.level=FloorLevel(plan.places[id].parent);
        if (!feeders.empty()) {
            lake.containsLake=true;
            lake.lakeBasins=lake.rims;
            for (auto& stream : feeders) {
                if (!Covers(lake.lakeBasins,stream.course.back())) return false;
                lake.rims=CombineRegionRims(lake.rims,stream.rims,RimOperation::Join,false);
                if (lake.rims.size()>1) CloseNarrowGaps(map,lake.rims);
                if (!Covers(lake.rims,stream.course.front())) return false;
                for (auto& branch : stream.tributaries) lake.tributaries.push_back(std::move(branch));
                lake.lakeMouths.push_back(stream.course.back());
                if (lake.course.empty()) lake.course=std::move(stream.course);
                else lake.joinedRivers.push_back(std::move(stream.course));
                lake.bankWidths.insert(lake.bankWidths.end(),stream.bankWidths.begin(),stream.bankWidths.end());
            }
        }
        if (!WaterBodyConnected(map,lake) || !PlanBody(map,water,std::move(lake),aprons)) return false;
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
            const auto at=RoomCentre(MapInterior(map,{bank}),outer,1);
            if (!at) return false;
            const auto island=Place("islet",owners,Position(*at),Position(outer),id);
            plan.places[island].basin=water.regions.size();
        }
        return true;
    }

    bool Basin(Vec focus,Vec axis,double stretch,const Rows& aprons={}) {
        if (water.target<MinimumConnectedRegionArea) return true;
        const double r=std::sqrt(water.target/Pi);
        const int id=Place("basin",All(),focus,focus);
        Outlook zone;
        zone.Add(focus,r);
        for (const auto dir : {-1,1})
            zone.Add(focus+axis*(dir*stretch*r)+axis.Side()*Draw(-.42,.42)*r,r*Draw(.45,.98));
        Record(id,zone);
        auto rims=PlanBroadLakeRims(map,focus.Cell(),int(std::ceil(4*r)),water.target,-1,
            Salt(id),[&](Point p){return map.FitsInteriorShelf(p,0,0,bankRoom) && !Covers(aprons,p);},zone);
        if (!Lake(id,std::move(rims),aprons)) return false;
        water.basinGroups.push_back({water.regions.size()-1});
        return true;
    }

    // A low home can be served by a surrounding district instead of
    // the outer plain. Budget the excavated area once and keep enough
    // of its real shoulder on the enclosing shelf for a landing.
    bool LowHome(int id,Vec p,Vec gate,Vec lean,double radius,Rows& support,
        int& gross,const std::function<bool(Point)>& allowed) {
        Outlook bowl;
        bowl.Add(p,radius);
        bowl.Add(gate+lean,home);
        Rows seat;
        HomeRoom(seat,p,core);
        if (!Shelf(id,bowl,int(Pi*radius*radius),std::move(seat),allowed)) return false;
        const auto& hollow=plan.shelves[id].rims;
        const auto shoulder=MapInterior(map,ExpandRegionRims(map,hollow,ShoreClearance+1));
        support.insert(support.end(),shoulder.begin(),shoulder.end());
        gross+=RegionArea(map,MapInterior(map,hollow));
        return true;
    }

    // Two recessed homes open onto one high ground. The crossing
    // can run through the middle or pass to one side of a common bay.
    bool Hollows(Vec axis,double lake) {
        const auto side=axis.Side()*(random()%2 ? -1. : 1.);
        const bool inlet=lake>0;
        plan.arrangement=inlet ? "head-of-bay" : "shared-saddle";
        const double radius=home+ShoreClearance;
        const double span=std::min(reach-radius-3*ShoreClearance,reach*Draw(.4,.58));
        const auto origin=centre+side*(inlet ? std::min(.16*reach,lake*.25) : 0.);
        const auto bend=origin+side*(inlet ? -radius-lake*.55 : Draw(-radius,radius));
        const int field=Place("saddle",All(),bend,bend+side*radius,-1,4);
        Outlook ridge;
        ridge.Add(bend,radius*1.5);
        Rows shelf;
        int net=relief;
        std::vector<int> family;
        for (int k=0;k<n;++k) {
            const auto dir=Aim(axis,k);
            const auto p=origin+dir*span;
            const auto gate=p+Unit(bend-p)*radius;
            const int id=Place("hollow",Group(k),p,gate,field,-4,1);
            family.push_back(id);
            if (!LowHome(id,p,gate,side*Draw(-home,home),radius,shelf,net,[&](Point at) {
                return Dot(Position(at)-origin,dir)>=ShoreClearance*2 &&
                    (Position(at)-p).Length()<radius+home;
            })) return false;
            ridge.Add(p,radius*1.65);
            Seat(k,0,origin+axis*span,id,0);
        }
        Relate(family);
        // Put a bay BETWEEN the two homes before the shoulder grows.
        // The headland on its far side has to turn around the actual
        // water. An outside lake would not constrain the crossing.
        const double waist=inlet ? home : std::max(home,span-radius);
        HomeRoom(shelf,bend,waist);
        if (!inlet) return Shelf(field,ridge,net,std::move(shelf));
        for (int k=0;k<n;++k) {
            const auto back=origin+Aim(axis,k)*span-side*radius;
            ridge.Add((back+bend)*.5,radius);
        }
        const auto outline=OutlineRegionSpans(UnionRegionSpans(shelf),true);
        const auto land=MapInterior(map,ExpandRegionRims(map,outline,ShoreClearance+1));
        const auto sea=origin+side*(lake*.6);
        if (!Basin(sea,side,1.,land)) return false;
        const auto wet=water.SurveyExtent(map);
        return Shelf(field,ridge,net,std::move(shelf),[&](Point q) { return !Covers(wet,q); });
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
    bool HomeFront(District& d,int index,std::span<const Valley> cuts,int low,const Rows& wet) {
        const auto point=[&](int i) {
            if (!d.side.Length() || !action.Enabled()) return Position(plan.seats[i].slot.target);
            return d.hub+d.side*((i%members-.5*(members-1))*d.pitch);
        };
        const auto direction=Unit(centre-d.hub);
        const bool shared=(d.residents&(d.residents-1))!=0;
        d.place=Place(shared ? "terrace" : "spur",d.residents,d.hub,d.tip,low,4,1);
        Outlook shoulder;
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

    // The axis sets the order of the home fronts. The valley on each
    // side, local bank and number of inhabitants set the individual
    // faces. No contour is constructed by rotating an earlier contour.
    bool Terraces(Vec axis,double lake) {
        const double share=double(relief)/n;
        const double minSpacing=2*home+ShoreClearance;
        const double pitch=members==1 ? 0. : std::max(minSpacing,std::min(3.*home,
            (reach*1.3*std::sin(Pi/n)-minSpacing-2*ShoreClearance)/(members-1)));
        const double extent=pitch*(members-1);
        const double maxRadius=std::sqrt(std::max(0.,std::pow(reach-home-ShoreClearance,2)-extent*extent*.25));
        const double radius=std::min(maxRadius,
            std::max(reach*Draw(.53,.73),lake+home+2*ShoreClearance));
        if (radius<home || (n>2 && radius*std::sin(Pi/n)<.5*extent+core+ShoreClearance)) return false;
        std::vector<District> districts;
        for (int k=0;k<n;++k)
            districts.push_back({Group(k),0u,centre+Aim(axis,k)*radius,{},0.,share});
        std::vector<Valley> cuts;
        for (int k=0;k<n;++k) {
            cuts.push_back(Between(districts,k,(k+1)%n,extent+minSpacing));
            if (n==2) break;
        }
        const bool raised=share>Pi*home*home+extent*home*2;
        const double upper=home+2*ShoreClearance;
        const bool crown=raised && share>Pi*upper*upper+extent*home*2 &&
            radius-lake>upper && (random()&1);
        const auto side=axis.Side();
        Rows aprons;
        for (int k=0;k<n;++k) for (int j=0;j<members;++j) {
            const auto p=Turn(centre+axis*radius+side*(pitch*j-extent*.5),k);
            const double open=home+ShoreClearance*(crown && j==members/2 ? 5 : 2);
            HomeRoom(aprons,p,open);
        }
        // With an even number of allies, the shared shoulder lies
        // between their two homes. It needs its own dry clearance.
        if (raised && members%2==0) for (int k=0;k<n;++k)
            HomeRoom(aprons,centre+Aim(axis,k)*radius,home+2*ShoreClearance);
        if (!Basin(centre,Polar(Draw(0.,Pi)),Draw(.25,.83),UnionRegionSpans(std::move(aprons)))) return false;
        const auto wet=water.SurveyExtent(map);
        const auto low=Place(lake>0 ? "lakeside" : "plain",All(),centre,centre);
        const double width=std::max(home,std::sqrt(share/Pi+extent*extent/(Pi*Pi))-extent/Pi);
        plan.arrangement=crown ? "nested-fronts" : members>1 ? "allied-fronts" : raised ? "spurs" : "lowland";
        for (int k=0;k<n;++k) {
            auto& d=districts[k];
            const auto dir=Aim(axis,k),across=Aim(side,k);
            const double span=std::max(0.,std::min(radius-lake-ShoreClearance,width*Draw(.85,1.45)));
            d.tip=d.hub-dir*span+across*(Draw(-.58,.58)*width);
            d.width=width;
            d.crown=crown ? 1u<<(k*members+members/2) : 0u;
            d.side=across;
            d.pitch=pitch;
            if (crown) d.shift=Draw(-home,home);
            for (int j=0;j<members;++j)
                Seat(k,j,centre+axis*radius+side*(pitch*j-extent*.5),low,0);
        }
        if (!raised) return true;
        if (n>2 && crown) Interpose(districts,cuts,wet,low);
        std::vector<int> homes,tops;
        for (int k=0;k<n;++k) {
            auto& d=districts[k];
            if (!HomeFront(d,k,cuts,low,wet)) return false;
            homes.push_back(d.place);
            if (crown) tops.push_back(d.summit);
        }
        Relate(homes);
        Relate(tops);
        return true;
    }

    // A common outer face and an inner depression. These are both
    // singletons. The cadence of the headlands around the water may
    // differ from the number of spawn points around the outer face.
    bool Circuit(Vec axis,double lake) {
        plan.arrangement="ring";
        const double bank=ShoreClearance+2;
        const double inner=lake+2*bank;
        const double radius=std::min(reach-home-bank*2,inner+home+bank);
        const auto headlands=n%2==0 && n>=6 ? n/2 : n;
        const double phase=std::atan2(axis.y,axis.x)+Pi/n;
        Rows reserved,land;
        Outlook upper,lower;
        const auto ridge=Place("circuit",All(),centre+axis*radius,centre,-1,4);
        const auto hollow=Place("hollow",All(),centre,centre+Polar(phase)*inner,ridge,-4);
        // Each inner headland is shared by adjacent outside fronts.
        plan.places[hollow].accessOrder=headlands;
        for (int k=0;k<n;++k) {
            const auto p=Turn(centre+axis*radius,k);
            upper.Add(p,home*1.65);
            HomeRoom(reserved,p,home+bank*1.6);
            HomeRoom(land,p,core);
            Seat(k,0,centre+axis*radius,ridge,4);
        }
        for (int j=0;j<headlands;++j) {
            const auto dir=Polar(phase+2*Pi*j/headlands);
            upper.Add(centre+dir*(radius+home*Draw(0.,.65)),home*Draw(1.,2.));
            lower.Add(centre+dir*(inner*.7),home*Draw(.78,1.18));
        }
        reserved=UnionRegionSpans(std::move(reserved));
        if (!Basin(centre,Polar(phase),Draw(.12,.42),reserved)) return false;
        Rows basin;
        HomeRoom(basin,centre,lake*.55);
        for (const auto& body : water.regions) {
            auto extra=RegionInterior(ExpandRegionRims(map,body.rims,ShoreClearance+2),map.Extent());
            basin.insert(basin.end(),extra.begin(),extra.end());
        }
        lower.Add(centre,inner);
        if (!Shelf(hollow,lower,int(Pi*inner*inner),std::move(basin),
            [&](Point q){return !Covers(reserved,q);} )) return false;
        const auto& pit=plan.shelves[hollow].rims;
        const auto shoulder=RegionInterior(ExpandRegionRims(map,pit,ShoreClearance*2),map.Extent());
        land.insert(land.end(),shoulder.begin(),shoulder.end());
        const int footprint=RegionArea(map,MapInterior(map,pit))+relief;
        return Shelf(ridge,upper,footprint,std::move(land));
    }

    // How many separate fronts still fit at this station? If a full
    // turn crowds the next neighbour, combine adjacent catchments.
    // Equal groups preserve the order of players around the terrain.
    int FrontCount(double radius,double width,int limit) const {
        for (int q=std::min(n,limit);q>1;--q)
            if (n%q==0 && 2*radius*std::sin(Pi/q)>=width) return q;
        return 1;
    }

    // Separate water only where the adjacent fronts have room. The
    // fingers of one common upland meet between the inlets. A basin
    // uses the actual slack between two neighbouring catchments.
    // A lobe dipping into the upland must have a low side leading
    // outward. Its fan is a limit on the growth of this shelf only.
    // It does not specify a walk, an embankment, or a final coastline.
    struct OutletFan {
        Vec at,away;
        double opening;
        bool Contains(Vec q) const {
            const auto d=q-at;
            const auto run=Dot(d,away);
            return run>=0 && std::abs(Dot(d,away.Side()))<=ShoreClearance+opening*run;
        }
    };
    bool Recesses(Vec axis,double radius,int shoulders,Rows aprons,std::vector<OutletFan>& exits) {
        if (water.target<MinimumMainPlateauArea) return true;
        // Keep the deep clefts between separate shoulders. When
        // several valleys feed just one shoulder, the outer chord
        // determines how far apart their mouths can still sit.
        const int period=shoulders==1 ? n : shoulders;
        const int arms=FrontCount(radius,2*(home+ShoreClearance),
            std::min(period,water.target/MinimumConnectedRegionArea));
        const int count=action.Reflection() ? 1 : arms;
        const int amount=water.target/count;
        if (amount<MinimumConnectedRegionArea) return false;
        const int step=n/arms;
        const double size=std::sqrt(amount/Pi);
        const double bearing=std::atan2(axis.y,axis.x)+(2*step-1)*Pi/n;
        aprons=UnionRegionSpans(std::move(aprons));
        std::vector<int> inlets;
        std::vector<std::size_t> basins;
        for (int k=0;k<count;++k) {
            const auto dir=Polar(bearing+2*Pi*k/arms);
            // Wide mouths can reach into the long ends of a rectangular
            // board. Keep the head of the inlet near the common shoulder.
            const double margin=1./std::max(std::abs(dir.x+dir.y)/map.Height(),
                std::abs(dir.x-dir.y)/map.Width());
            // Only when the inner front has merged, project the reserved
            // upper rims onto this ray. The far end of the swept disk
            // fits the main lobe without sealing the common shoulder.
            // The tip can still grow into the gap.
            double beyond=0;
            if (count>shoulders) for (auto r : aprons) for (int x=r.first;x<r.past;++x) {
                const auto p=Position({x,r.y})-centre;
                const auto side=Dot(p,dir.Side());
                if (std::abs(side)>=size) continue;
                beyond=std::max(beyond,Dot(p,dir)+std::sqrt(size*size-side*side));
            }
            const double depth=std::min(margin-size-ShoreClearance,
                std::max(beyond,radius*Draw(.76,1.02)+(step-1)*.5*size));
            const auto at=centre+dir*depth;
            const auto tip=centre+dir*std::max(home+ShoreClearance,depth-size*1.55)
                +dir.Side()*(size*Draw(-.45,.45));
            const auto left=(k+1)*step-1;
            const auto id=Place("inlet",count==1 ? All() : Group(left)|Group((left+1)%n),at,tip);
            inlets.push_back(id);
            Outlook basin;
            basin.Add(at,size);
            basin.Add(tip,size*Draw(.42,.73));
            basin.Add(at+dir*(size*.86),size*Draw(.64,1.2));
            Record(id,basin);
            const auto room=[&](Point p) {
                if (!map.FitsInteriorShelf(p,0,0,bankRoom) || Covers(aprons,p)) return false;
                const auto d=Position(p)-centre;
                if (count==1) return Dot(d,dir)>0;
                return Dot(d,dir)*std::sin(Pi/arms)-std::abs(Dot(d,dir.Side()))*std::cos(Pi/arms)>ShoreClearance;
            };
            auto rims=PlanBroadLakeRims(map,at.Cell(),int(std::ceil(size*5)),amount,-1,Salt(id),room,basin);
            if (!Lake(id,std::move(rims),aprons)) return false;
            const auto shore=Position(plan.places[id].inside);
            exits.push_back({shore,dir,std::min(size,radius)/(radius+size)});
            basins.push_back(water.regions.size()-1);
        }
        Relate(inlets);
        water.basinGroups.push_back(std::move(basins));
        return true;
    }

    // Keep reducing the number of independent fronts as the arms
    // approach one another. A summit can carry several shoulders.
    // Its ends reach outward into the same land as the player fronts.
    bool UpperValleys(int field,std::span<const int> shoulders,double inner,double radius,Rows& held) {
        const int arms=int(shoulders.size());
        const double spacing=core+ShoreClearance;
        const double meet=inner*Draw(.42,.94);
        int count=FrontCount(meet,2*spacing,n);
        while (count>1 && (count>arms || arms%count)) --count;
        const int group=arms/count;
        const int each=n/arms;
        const double width=std::min(.5*(radius-inner),core);
        const double depth=std::min(width-ShoreClearance,inner*.25);
        if (depth<ShoreClearance) return true;
        Rows homes;
        for (const auto& seat : plan.seats)
            HomeRoom(homes,Position(seat.slot.target),spacing);
        homes=UnionRegionSpans(std::move(homes));
        std::vector<int> peaks;
        for (int g=0;g<count;++g) {
            unsigned owners=0;
            Vec mean{};
            for (int k=g*group;k<(g+1)*group;++k) {
                const auto& fork=plan.places[shoulders[k]];
                owners|=fork.players;
                mean=mean+Position(fork.inside)-centre;
            }
            const auto dir=Unit(mean);
            const auto hub=count==1 ? centre : centre+dir*meet;
            const int id=Place("crest",owners,hub,centre,field,4);
            plan.places[id].accessOrder=count;
            peaks.push_back(id);
            Outlook ridge;
            Rows coreSpace;
            ridge.Add(hub,width*1.25);
            HomeRoom(coreSpace,hub,depth);
            double budget=Pi*width*width;
            for (int k=g*group;k<(g+1)*group;++k) {
                const auto bend=Position(plan.places[shoulders[k]].inside);
                const auto away=Unit(bend-centre);
                const auto arm=bend+away*(Draw(-.3,.55)*depth);
                const double spread=width*Draw(.76,1.22);
                ridge.Add(arm,spread);
                ridge.Add((hub+arm)*.5+away.Side()*Draw(-depth,depth),spread*.9);
                // Let one side protrude through the gap between neighbours.
                if (each>1) ridge.Add(arm+away*(width*Draw(.42,1.5)),spread*.81);
                HomeRoom(coreSpace,arm,depth);
                budget+=2*spread*(arm-hub).Length();
            }
            const auto free=[&](Point p) {
                if (Covers(homes,p)) return false;
                if (count==1) return true;
                const auto d=Position(p)-centre;
                return Dot(d,dir)*std::sin(Pi/count)-std::abs(Dot(d,dir.Side()))*std::cos(Pi/count)>ShoreClearance;
            };
            if (!Shelf(id,ridge,int(budget),std::move(coreSpace),free)) return false;
            auto band=MapInterior(map,ExpandRegionRims(map,plan.shelves[id].rims,ShoreClearance));
            held.insert(held.end(),band.begin(),band.end());
        }
        Relate(peaks);
        return true;
    }

    // A turn repeats a district. Its residents can occupy different
    // floors. The outermost seat and the inner ridgeline must both fit;
    // measure the available chord before committing to this allocation.
    double TeamPitch() const { return 2*(core+ShoreClearance)+ShoreClearance; }
    double TeamReach() const {
        const double spread=(members-1)*TeamPitch()*.5;
        const double inset=reach-core-2*ShoreClearance;
        return std::sqrt(std::max(0.,inset*inset-spread*spread));
    }
    bool TeamRoom() const {
        const auto radius=TeamReach();
        const double edge=radius*std::sin(Pi/n)-(members-1)*.5*TeamPitch()*std::cos(Pi/n);
        return radius>2*home && edge>core+ShoreClearance;
    }

    // The shallow side of a home ridge and the central saddle need
    // not be one uninterrupted floor. A transverse depression can be
    // reached from either, passed around the nose or crossed above.
    // Its two ends borrow their bearings from the neighbouring homes.
    // Grow the equivalent places independently and reserve their
    // enclosing shoulders as a unit before drawing the parent rim.
    void CrossValleys(int field,Vec axis,double radius,Rows& held,int& gross) {
        const double span=radius*.5-core;
        if (span<2*MinimumPlateauSection) return;
        const double width=std::min(home,span*.5);
        const double length=std::min(width*2.,.5*TeamPitch());
        const auto wave=Draw(-1.,1.)*width;
        const auto aim=centre+axis*(core+width)+axis.Side()*wave;
        const auto lean=Draw(-width,width);
        Rows exclude;
        HomeRoom(exclude,centre,core);
        for (const auto& seat : plan.seats)
            HomeRoom(exclude,Position(seat.slot.target),core+ShoreClearance);
        for (std::size_t i=0;i<plan.places.size();++i) {
            if (plan.places[i].parent!=field || plan.shelves[i].rims.empty()) continue;
            const auto apron=MapInterior(map,ExpandRegionRims(map,plan.shelves[i].rims,ShoreClearance+1));
            exclude.insert(exclude.end(),apron.begin(),apron.end());
        }
        exclude=UnionRegionSpans(std::move(exclude));
        const auto free=[&](Point p) {
            return map.FitsInteriorShelf(p,0,4,2*ShoreClearance) && !Covers(exclude,p);
        };
        // Erode by the full central seat of the valley. Pick one
        // common region with clearance at every related location;
        // otherwise a spur near just one home could close its peer.
        Rows available,window;
        HomeRoom(window,aim,width+MinimumPlateauSection);
        for (auto row : window) for (int x=row.first;x<row.past;++x) {
            const Point p{x,row.y};
            const auto d=Position(p)-centre;
            if (Dot(d,axis)*std::sin(Pi/n)-std::abs(Dot(d,axis.Side()))*std::cos(Pi/n)<=ShoreClearance) continue;
            if (std::ranges::all_of(std::views::iota(0,n),[&](int k){return free(action.Map(p,k));}))
                available.push_back({row.y,x,x+1});
        }
        const auto focus=RoomCentre(UnionRegionSpans(std::move(available)),aim.Cell(),2*MinimumPlateauSection+1);
        if (!focus) return;
        const auto centreline=Position(*focus);
        struct ValleyArm {
            RegionalPlan::Place place;
            Outlook shape;
            std::vector<Contour> rims;
        };
        std::vector<ValleyArm> drawn;
        for (int k=0;k<n;++k) {
            const auto dir=Aim(axis,k);
            const auto here=Turn(centreline,k);
            const auto hub=here.Cell();
            const auto fits=[&](Point p) {
                const auto delta=Position(p)-centre;
                return Dot(delta,dir)*std::sin(Pi/n)-std::abs(Dot(delta,dir.Side()))*std::cos(Pi/n)>ShoreClearance &&
                    free(p);
            };
            Outlook channel;
            channel.Add(here,width);
            for (int s : {-1,1})
                channel.Add(here+dir.Side()*(s*length)+dir*(s*lean),width*Draw(.65,1.15));
            RegionalPlan::Place place{"cross-valley",Group(k),-1,hub,centre.Cell(),field,-4,2};
            Rows required;
            HomeRoom(required,Position(hub),MinimumPlateauSection);
            const int budget=int(Pi*width*width+2*length*width);
            auto rims=DrawShelf(place,channel,budget,std::move(required),fits);
            const auto rows=MapInterior(map,rims);
            if (RegionArea(map,rows)<MinimumMainPlateauArea) return;
            for (auto row : rows) for (int x=row.first;x<row.past;++x)
                if (!fits({x,row.y})) return;
            drawn.push_back({place,std::move(channel),std::move(rims)});
        }
        std::vector<int> valleys;
        for (auto& arm : drawn) {
            int id=int(plan.places.size());
            valleys.push_back(id);
            plan.places.push_back(arm.place);
            Record(id,arm.shape);
            const auto band=MapInterior(map,ExpandRegionRims(map,arm.rims,ShoreClearance+1));
            held.insert(held.end(),band.begin(),band.end());
            gross+=RegionArea(map,MapInterior(map,arm.rims));
            plan.shelves.push_back({0,-4,std::move(arm.rims)});
        }
        Relate(valleys);
    }

    bool Watershed(Vec axis) {
        const double drawn=std::min(reach-home*1.6,reach*Draw(.54,.72));
        const auto pitch=TeamPitch();
        const double spread=(members-1)*pitch*.5;
        const double apart=(spread*std::cos(Pi/n)+core+ShoreClearance)/std::sin(Pi/n);
        const double radius=members==1 ? drawn : std::clamp(drawn,apart,TeamReach());
        const auto inner=radius*.5;
        const double room=home+ShoreClearance;
        const int arms=FrontCount(inner,2*room,n);
        const int step=n/arms;
        const double spacing=2*Pi/n;
        const double angle=std::atan2(axis.y,axis.x);
        const double rim=core+std::numbers::sqrt2*ShoreClearance;
        const bool raised=relief>n*Pi*rim*rim && radius>2*rim &&
            radius*std::sin(Pi/n)>rim+ShoreClearance;
        // Choose an exposed flank once. Its opposite keeps the crest,
        // with allies on the common shelf between those two roles.
        const int flank=members>1 && (!raised || members>2 || random()%2) ?
            int(random()%2)*(members-1) : -1;
        const int crown=raised && (flank<0 || members>2) ?
            (flank==members-1 ? (members-1)/2 : members/2) : -1;
        std::vector<Vec> positions;
        for (int j=0;j<members;++j) {
            const double t=pitch*j-spread;
            // Arc the line towards the centre when there is room to do
            // so without entering the neighbouring district.
            const double advance=members==1 ? 0 : std::min(radius-apart,home*Draw(0.,1.));
            positions.push_back(centre+axis*(radius-advance)+axis.Side()*t);
        }
        Rows held;
        Outlook spine;
        const int field=Place("watershed",All(),centre,centre,-1,4);
        const double width=std::max(home,std::min(radius*.56,std::sqrt(relief/Pi)*.5));
        spine.Add(centre,width);
        HomeRoom(held,centre,core);
        std::vector<int> shoulders,peaks;
        for (int i=0;i<arms;++i) {
            unsigned catchment=0;
            for (int j=0;j<step;++j) catchment|=Group(i*step+j);
            const auto a=angle+(i*step+(step-1)*.5)*spacing;
            // One catchment belongs to all districts. Its shoulder cannot
            // pull every front towards a single arbitrary player.
            const auto bend=centre+Polar(a+spacing*Draw(-.18,.18))*(arms==1 ? 0 : inner);
            shoulders.push_back(Place("shoulder",catchment,bend,centre,field));
            spine.Add(bend,width*Draw(.85,1.34));
            HomeRoom(held,bend,core);
        }
        Relate(shoulders);
        // A low seat with room for its own shoulder has a distinct
        // floor. Otherwise it opens directly onto the outer plain.
        // Decide once for the whole circuit of equivalent seats.
        const bool sheltered=flank>=0 && crown>=0 && members>2 &&
            relief>players*Pi*room*room &&
            std::ranges::all_of(std::views::iota(0,n),[&](int k) {
                return map.FitsInteriorShelf(Turn(positions[flank],k).Cell(),0,4,
                    int(std::ceil(core))+3*ShoreClearance);
            });
        int gross=relief;
        std::vector<int> foothills;
        std::vector<OutletFan> exits;
        Rows foot;
        for (int k=0;k<n;++k) for (int j=0;j<members;++j) {
            const auto p=Turn(positions[j],k);
            const auto contact=Position(plan.places[shoulders[k/step]].inside);
            const auto facing=Unit(contact-p);
            const auto resident=1u<<(k*members+j);
            if (j==flank) {
                const int id=sheltered ? Place("hollow",resident,p,contact,field,-4,members-1)
                    : Place("foothill",resident,p,contact);
                foothills.push_back(id);
                if (sheltered) {
                    spine.Add(p,room*1.25);
                    spine.Add((p+contact)*.5,room);
                    const auto lateral=Aim(axis,k).Side();
                    const auto fits=[&](Point q) {
                        return map.FitsInteriorShelf(q,0,4,2*ShoreClearance+1) &&
                            std::abs(Dot(Position(q)-p,lateral))<pitch-core-ShoreClearance &&
                            (Position(q)-p).Length()<pitch-ShoreClearance;
                    };
                    if (!LowHome(id,p,p+facing*home,lateral*Draw(-home,home),room,held,gross,fits)) return false;
                } else {
                    HomeRoom(foot,p,room);
                    exits.push_back({p,Unit(p-centre),home/radius});
                }
                Seat(k,j,positions[j],id,0);
                continue;
            }
            spine.Add(p,room*1.25);
            spine.Add((p+contact)*.5,room);
            if (j!=crown) {
                HomeRoom(held,p,core);
                Seat(k,j,positions[j],field,4);
                continue;
            }
            const int id=Place("height",resident,p,p+facing*home,field,4,2);
            peaks.push_back(id);
            Rows roomAtTop;
            HomeRoom(roomAtTop,p,core);
            Outlook summit;
            summit.Add(p,home);
            summit.Add(p+facing*home,home*.76);
            const auto roomForPeak=[&](Point q) {
                const auto d=Position(q)-centre;
                const auto dir=Aim(axis,k);
                if (members>1 && std::abs(Dot(Position(q)-p,dir.Side()))>pitch-core-ShoreClearance)
                    return false;
                return Dot(d,dir)*std::sin(Pi/n)-std::abs(Dot(d,dir.Side()))*std::cos(Pi/n)>ShoreClearance &&
                    d.Length()<reach-2*ShoreClearance;
            };
            if (!Shelf(id,summit,int(Pi*home*room),std::move(roomAtTop),roomForPeak)) return false;
            // Include the true upper rim and all of its oblique corners.
            auto band=MapInterior(map,ExpandRegionRims(map,plan.shelves[id].rims,ShoreClearance));
            held.insert(held.end(),band.begin(),band.end());
            Seat(k,j,positions[j],id,8);
        }
        Relate(peaks);
        Relate(foothills);
        if (!sheltered && !foothills.empty()) {
            auto& front=plan.places[field];
            front.front=plan.places[foothills.front()].inside;
            front.accessOrder=n;
        }
        if (crown>=0 && members>1 && arms==n) CrossValleys(field,axis,radius,held,gross);
        if (crown<0 && arms>1 && step>1 && !UpperValleys(field,shoulders,inner,radius,held)) return false;
        foot=UnionRegionSpans(std::move(foot));
        auto reserved=held;
        reserved.insert(reserved.end(),foot.begin(),foot.end());
        auto footprint=OutlineRegionSpans(UnionRegionSpans(std::move(reserved)),true);
        auto reserve=MapInterior(map,ExpandRegionRims(map,footprint,ShoreClearance+1));
        if (!Recesses(axis,radius,arms,std::move(reserve),exits)) return false;
        const auto wet=water.SurveyExtent(map);
        const auto eligible=[&](Point p){
            return !Covers(wet,p) && !Covers(foot,p) &&
                std::ranges::none_of(exits,[&](const auto& v){return v.Contains(Position(p));});
        };
        if (!Shelf(field,spine,gross,std::move(held),eligible)) return false;
        for (auto id : foothills)
            if (Covers(plan.shelves[field].rims,plan.places[id].inside)!=sheltered) return false;
        plan.arrangement=members>1 ? "allied-watershed" : "watershed";
        return true;
    }

    // The axis can be a watershed instead of a watercourse. Plan the
    // two sides together, then spend the length of the axis just once:
    // headland at one end, a lower saddle and optionally a bay below.
    struct CrossSection {
        double separation,pitch;
    };
    std::optional<CrossSection> DivideRoom() const {
        // A long axis can carry several allies on each side. Fit
        // both rows by their real end plots, independent of team size.
        const double bank=home+ShoreClearance;
        const double run=reach-bank;
        const double half=(members-1)*.5;
        const double span=half*(2*home+ShoreClearance);
        if (run<=span) return {};
        const double separation=std::min(reach*.66,std::sqrt(run*run-span*span));
        if (separation<core+2*ShoreClearance) return {};
        const double space=std::sqrt(std::max(0.,run*run-separation*separation));
        return CrossSection{separation,half>0 ? std::min(3*home,space/half) : 0.};
    }
    bool Divide(Vec normal,CrossSection room) {
        const Vec along=normal.Side()*(random()%2 ? 1. : -1.);
        const double bank=home+ShoreClearance;
        const bool wet=water.target>=MinimumConnectedRegionArea;
        const double end=1./std::max(std::abs(along.x+along.y)/map.Height(),
            std::abs(along.x-along.y)/map.Width());
        const auto [separation,pitch]=room;
        const double shoulder=std::min(separation-core-ShoreClearance,std::sqrt(relief/Pi)*.58);
        if (shoulder<ShoreClearance) return false;
        const Vec saddle=centre+along*(wet ? bank*.55 : 0.);
        const Vec high=centre+along*std::min(end-2*bank,end*Draw(.44,.66));
        const int field=Place("divide",All(),saddle,centre,-1,4);
        Rows aprons,held;
        std::vector<int> banks;
        for (int k=0;k<2;++k) {
            const auto at=centre+Aim(normal,k)*separation;
            const int id=Place("bank",Group(k),at,saddle);
            banks.push_back(id);
            for (int j=0;j<members;++j) {
                const auto offset=along*(pitch*(j-.5*(members-1)));
                HomeRoom(aprons,at+offset,core+ShoreClearance);
                Seat(k,j,centre+normal*separation+offset,id,0);
            }
        }
        Relate(banks);
        aprons=UnionRegionSpans(std::move(aprons));
        Outlook ridge;
        const auto crown=high+normal*(shoulder*Draw(-.46,.46));
        const auto tip=wet ? centre : centre-along*(end*Draw(.56,.78));
        ridge.Add(crown,shoulder*Draw(1.05,1.45));
        ridge.Add((crown+saddle)*.5,shoulder);
        ridge.Add(saddle,shoulder);
        ridge.Add((saddle+tip)*.5,shoulder*Draw(.6,1.12));
        ridge.Add(tip,shoulder);
        HomeRoom(held,saddle,std::min(shoulder,core));
        HomeRoom(held,tip,core);
        // Build any summit first so its complete setback, including
        // corners, participates in the shared dry and wet survey.
        if (shoulder>=bank && relief>Pi*bank*bank*2 && (high-centre).Length()>2*bank) {
            const int upper=Place("crest",All(),crown,saddle,field,4);
            Outlook cap;
            cap.Add(crown,bank);
            cap.Add(crown-along*home,home);
            cap.Add(crown+along*home+normal*(home*Draw(-1.,1.)),home);
            Rows top;
            HomeRoom(top,crown,core);
            const auto fits=[&](Point p){return !Covers(aprons,p);};
            if (!Shelf(upper,cap,int(Pi*home*bank),std::move(top),fits)) return false;
            auto band=MapInterior(map,ExpandRegionRims(map,plan.shelves[upper].rims,ShoreClearance));
            held.insert(held.end(),band.begin(),band.end());
        } else HomeRoom(held,crown,core);
        if (wet) {
            auto keep=MapInterior(map,ExpandRegionRims(map,OutlineRegionSpans(UnionRegionSpans(held),true),
                ShoreClearance+1));
            keep.insert(keep.end(),aprons.begin(),aprons.end());
            const double r=std::sqrt(water.target/Pi);
            const auto bay=centre-along*std::min(end-bank,std::max(end*.45,end-r-bank*.5));
            if (!Basin(bay,normal,Draw(.73,1.42),UnionRegionSpans(std::move(keep)))) return false;
        }
        const auto waterRoom=water.SurveyExtent(map);
        const auto clear=[&](Point p){return !Covers(aprons,p) && !Covers(waterRoom,p);};
        const double span=2*shoulder*(high-tip).Length()+Pi*shoulder*shoulder;
        if (!Shelf(field,ridge,std::min(relief,int(span)),std::move(held),clear)) return false;
        plan.arrangement=wet ? "ridge-and-bay" : "divide";
        return true;
    }

    // One watershed for both banks. Choose a direction of flow here.
    // The reach, split, upper terrace and junctions are ordinary
    // water-system proposals. No counterpart lip is manufactured.
    bool FitBankSeats(Vec normal,Vec axis) {
        const auto wet=water.SurveyExtent(map);
        std::vector<Point> options;
        const auto free=[&](Point p) { return map.InsideLocalSize(p,0) && !Covers(wet,p) ? 0 : -1; };
        for (int y=1;y<map.Extent();++y) {
            const auto [first,last]=map.AxisRange(y);
            for (int x=first;x<=last;++x) if (free({x,y})>=0) options.push_back({x,y});
        }
        const auto room=StartingRoom(map,options,int(home*home),free);
        const auto spacing=2*home+ShoreClearance;
        double before=-std::numeric_limits<double>::max();
        for (int i=0;i<members;++i) {
            Point best{};
            double score=std::numeric_limits<double>::max();
            const auto aim=Position(plan.seats[i].slot.target);
            for (auto p : options) {
                const auto delta=Position(p)-aim;
                const double d=Dot(delta,delta);
                if (d>=score || room[map.Index(p)]<home*home) continue;
                if (Dot(Position(p)-centre,normal)<home || Dot(Position(p)-centre,axis)<before+spacing) continue;
                const auto q=action.Plot(p);
                if (!map.Contains(q) || room[map.Index(q)]<home*home) continue;
                best=p;
                score=d;
            }
            if (score>reach*reach) return false;
            before=Dot(Position(best)-centre,axis);
            for (int k=0;k<n;++k) plan.seats[i+k*members].slot.target=action.Plot(best,k);
        }
        return true;
    }

    // Both sides of a through system are ordered from one terminal
    // to the other. Reflection preserves their ends, a half-turn
    // exchanges them. A fork adds a third, shared landing.
    enum class Course { Valley, Fork, Meander };
    bool Channel(Vec normal,int width,Course form) {
        const auto axis=normal.Side()*(random()%2 ? 1. : -1.);
        const auto end=[&](Vec along) {
            auto p=centre.Cell();
            for (int t=1;;++t) {
                const auto q=(centre+along*t).Cell();
                if (!map.Contains(q)) return p;
                p=q;
            }
        };
        auto source=end(axis);
        const auto mouth=end(axis*(-1.));
        const int river=Place("river",All(),centre,Position(mouth));
        const auto salt=Salt(river);
        std::vector<Point> bends;
        Vec join=centre;
        int share=0;
        double swing=0;
        if (form==Course::Fork) {
            // One downstream reach, two distinct entrances on the
            // catchment boundary. Keep the central bank wide enough
            // for a pair of independent crossings.
            source=end(Unit(axis+normal*Draw(.55,1.05)));
            join=centre+axis*Draw(-home,home);
            bends.push_back(join.Cell());
            bends.push_back((join-axis*(reach*.45)).Cell());
            const double length=(join-Position(mouth)).Length()+2*(join-Position(source)).Length();
            share=int(std::lround(water.target*(join-Position(source)).Length()/length));
            width=std::max(4,int(std::lround(water.target/length)));
        } else if (form==Course::Meander) {
            // One crest and its opposite trough, joined through the
            // middle. Local bends, width and both banks remain free.
            swing=reach*Draw(.26,.40)*(random()%2 ? 1. : -1.);
            const double along=(Position(source)-centre).Length()*Draw(.36,.54);
            const auto offset=axis*along+normal*swing;
            bends={(centre+offset).Cell(),centre.Cell(),(centre-offset).Cell()};
            const double length=2*((Position(source)-centre-offset).Length()+offset.Length());
            width=std::max(4,int(std::lround(water.target/length)));
        }
        auto course=PlanRiverReach(map,width,salt,source,mouth,bends,
            form==Course::Valley ? 0 : water.target-share);
        if (course.course.empty()) return false;
        if (form==Course::Fork) {
            const auto point=*std::ranges::min_element(course.course,{},[&](Point p) {
                return (Position(p)-join).Length();
            });
            const auto from=action.Map(source);
            const std::array via{((Position(from)+join)*.5).Cell()};
            auto branch=PlanWindingTributary(map,width,CoordinateHash(from.x,from.y,salt),
                from,point,course.course,via,share);
            auto joined=JoinTributary(map,course,std::move(branch),width,
                water.target+width*int(reach*.5));
            if (!joined) return false;
            course=std::move(*joined);
            const int id=Place("tributary",All(),Position(from),Position(point),river);
            for (auto p : course.tributaries.back()) plan.stations.push_back({id,p,double(width)});
            Place("confluence",All(),Position(point),Position(mouth),river);
        }
        course.reversible=form==Course::Meander;
        course.equalHeadwaters=form==Course::Fork;
        if (!PlanBody(map,water,std::move(course))) return false;
        plan.arrangement=form==Course::Fork ? "confluence" : form==Course::Meander ? "meander" : "river";
        for (auto p : water.regions.front().course) plan.stations.push_back({river,p,double(width)});
        const double spacing=std::min(reach*.62,(2*reach-3*home)/members);
        const double radius=std::min(reach*.62,std::sqrt(std::max(0.,
            std::pow(reach-home-ShoreClearance,2)-std::pow(.5*spacing*(members-1),2))));
        std::vector<int> banks;
        for (int k=0;k<n;++k) {
            const auto midway=centre+Aim(normal,k)*radius;
            const int id=Place("bank",Group(k),midway,centre);
            banks.push_back(id);
            for (int j=0;j<members;++j) {
                const double station=(j-.5*(members-1))*spacing;
                const double offset=form==Course::Meander ? swing*std::sin(Pi*station/reach)*.42 :
                    form==Course::Fork ? std::max(0.,station)*.22 : 0.;
                Seat(k,j,centre+normal*(radius+offset)+axis*station,id,0);
            }
        }
        Relate(banks);
        if (form!=Course::Valley && !FitBankSeats(normal,axis)) return false;
        return true;
    }

    // A waterfall already defines its upper platform. Give that
    // same platform a dry shoulder big enough to carry a home on
    // each occupied bank. Its lips, sources and wet footprint stay
    // intact. The two landings may extend different distances.
    bool ReachHomes(const WaterPlan& rivers,std::vector<RegionGuide>& terraces) {
        if (rivers.drops.empty() || terraces.size()<2 || !members) return false;
        const auto [high,low]=rivers.drops.front();
        const auto& inlet=rivers.regions.at(high);
        const auto& outlet=rivers.regions.at(low);
        if (inlet.course.empty() || outlet.course.empty() || inlet.level!=4 || outlet.level!=0) return false;
        const auto lip=Position(inlet.course.back());
        const auto up=Unit(lip-Position(outlet.course.front()));
        const auto station=[&](Vec p) { return Dot(p-lip,up); };
        const double length=station(Position(inlet.course.front()));
        if (length<2*home) return false;
        const auto& base=terraces[1].rims;
        const auto old=MapInterior(map,base);
        // Charge the dry quota once, as in PlanDryGuides. The upper
        // water occupies part of the same footprint.
        int dry=RegionArea(map,old);
        for (const auto& body : rivers.regions)
            if (body.level>0) dry-=RegionArea(map,MapInterior(map,body.rims));
        const int balance=relief-dry;
        if (balance<n*Pi*home*home) return false;
        Rows blocked=rivers.SurveyExtent(map);
        for (std::size_t i=2;i<terraces.size();++i) {
            const auto band=MapInterior(map,ExpandRegionRims(map,terraces[i].rims,ShoreClearance));
            blocked.insert(blocked.end(),band.begin(),band.end());
        }
        blocked=UnionRegionSpans(std::move(blocked));
        const auto courseAt=[&](double u) {
            return Position(*std::ranges::min_element(inlet.course,{},[&](Point q) {
                return std::abs(station(Position(q))-u);
            }));
        };
        // Move a whole group transversely onto the reach. No member
        // changes its order along the bank. The admissible depth of
        // a shoulder depends on the remaining dry area and its width.
        int member=-1;
        double score=std::numeric_limits<double>::max();
        Point plot{};
        const double extend=(balance/n-Pi*home*home)/(2*home+ShoreClearance);
        for (int j=0;j<members;++j) {
            const auto original=Position(plan.seats[j].slot.target);
            const double u=std::clamp(station(original),home,length-home);
            const auto at=original+up*(u-station(original));
            const auto aim=courseAt(u);
            const auto axis=Unit(aim-at);
            for (int i=0;i<(aim-at).Length();++i) {
                const auto p=(at+axis*i).Cell();
                const auto d=Position(p)-original;
                const double cost=Dot(d,d);
                if (cost>=score) continue;
                bool fits=true;
                for (int k=0;k<n && fits;++k) {
                    const auto q=Position(action.Plot(p,k));
                    const double pos=station(q);
                    if (pos<home || pos>length-home) { fits=false; break; }
                    const auto near=courseAt(pos);
                    const auto along=Unit(near-q);
                    if (!Covers(old,(q+along*std::min(extend,(near-q).Length())).Cell())) { fits=false; break; }
                    for (int r=0;r<members;++r) if (r!=j) {
                        const auto other=Position(plan.seats[k*members+r].slot.target);
                        if ((station(original)-station(other))*(pos-station(other))<=0 ||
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
        const auto available=[&](Point p) {
            return map.FitsInteriorShelf(p,0,4) && !Covers(others,p) &&
                (Covers(old,p) || !Covers(blocked,p));
        };
        auto extended=base;
        std::vector<int> shoulders;
        for (int k=0;k<n;++k) {
            const int player=k*members+member;
            auto& h=plan.seats[player];
            const auto homeAt=Position(h.slot.target);
            const double u=station(homeAt);
            const auto current=courseAt(u);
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
            plan.places[id].reach=high+1;
            shoulders.push_back(id);
            h.place=id;
            h.level=h.slot.preferredLevel=4;
        }
        if (RegionArea(map,MapInterior(map,extended))-RegionArea(map,old)>balance) return false;
        Relate(shoulders);
        plan.foreland.clear();
        plan.plots.clear();
        if (!SurveyPlots(rivers.SurveyExtent(map))) return false;
        terraces[1].rims=std::move(extended);
        return true;
    }

    // Classify the whole terminal pair before drawing uplands. On a
    // level reach the two main banks are distinct districts. Choose
    // the same residents on either side, then let each bend provide
    // its own space and direction to the water.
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
            if (!HomeFront(district,k,{},bank,open)) return false;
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

    // Two ways to reach the opposite district. Ramps serve the common
    // bottom, while a sequence of separate crests can carry a high route.
    // Grow land around the visits, leaving space for the intervening
    // valleys. Road stationing and the actual bank pairs are still open.
    bool HighGround(Vec axis,double lake) {
        plan.arrangement="high-pass";
        const Vec along=std::abs(axis.x)>=std::abs(axis.y) ? Vec{1,0} : Vec{0,1};
        const auto across=along.Side()*(random()%2 ? -1. : 1.);
        const double clearance=ShoreClearance+CliffPortApproach;
        const double elbow=clearance+2*CliffRules::Highway().lanes;
        const double gap=std::min<double>(BridgeSpan::MaximumHighLength-2,
            std::max(2*clearance,2*(lake+ShoreClearance)));
        const auto offset=std::ceil(elbow+gap*.5);
        const double leading=std::max(core+clearance,elbow*1.5);
        const double run=std::ceil(elbow+leading+Draw(ShoreClearance*2,clearance*2));
        const double pitch=2*core+ShoreClearance;
        const Vec turn=centre+across*offset;
        const Vec landing=turn-along*run;
        const auto setback=Draw(0.,core*.5);
        const int low=Place("valley",All(),centre-along*run*.5,centre);
        std::array<int,2> bases{},summits{};
        const int crown=int(Pi*elbow*elbow*Draw(1.15,1.65));
        const int plateau=(relief-2*crown)/2;
        if (plateau<core*core*Pi*members) return false;
        struct Patch {
            Vec anchor;
            Outlook zone;
            Rows room;
            int id,target;
            double radius;
        };
        std::vector<Patch> crests;
        Rows shoulders;
        for (int k=0;k<2;++k) {
            const auto cap=Turn(turn,k);
            const auto p=Turn(landing,k);
            const auto side=Aim(across,k),dir=Aim(along,k);
            summits[k]=Place("spur",Group(k),cap,p,low,4,1);
            bases[k]=Place("upland",Group(k),p,cap,low,4,2);
            Patch spur{cap,{},{},summits[k],crown,elbow};
            spur.zone.Add(cap,elbow);
            spur.zone.Add(cap+(side+dir*Draw(-1.,1.))*elbow,elbow*Draw(.72,1.24));
            HomeRoom(spur.room,cap,elbow);
            crests.push_back(std::move(spur));

            Patch base{p,{},{},bases[k],plateau,leading};
            const double width=std::sqrt(plateau/(members*Pi));
            HomeRoom(base.room,p,leading);
            base.zone.Add(p,width);
            for (int j=0;j<members;++j) {
                const auto site=landing-across*(pitch*j)-along*setback;
                const auto at=Turn(site,k);
                Seat(k,j,site,bases[k],4);
                HomeRoom(base.room,at,core);
                base.zone.Add(at,width);
                base.zone.Add(at-dir*width+side*Draw(-width,width),width*Draw(.55,1.12));
            }
            crests.push_back(std::move(base));
        }
        Relate(bases);
        Relate(summits);
        for (int i : {bases[0],summits[0],summits[1],bases[1]}) plan.upperRoute.push_back(plan.places[i].inside);

        // The lake is free to extend along the valley under the upper
        // crossing. Each adjoining shoulder owns its dry approach.
        for (const auto& patch : crests) {
            const auto rims=OutlineRegionSpans(UnionRegionSpans(patch.room),true);
            const auto band=MapInterior(map,ExpandRegionRims(map,rims,ShoreClearance+1));
            shoulders.insert(shoulders.end(),band.begin(),band.end());
        }
        if (!Basin(centre,along,Draw(.85,1.65),UnionRegionSpans(std::move(shoulders)))) return false;
        auto used=water.SurveyExtent(map);
        for (const auto& patch : crests) {
            // Future shoulders and the closest approaches to them remain
            // available. The other side of a spur can grow freely.
            const auto eligible=[&](Point p) {
                if (Covers(used,p)) return false;
                const auto v=Position(p);
                for (const auto& other : crests) if (&patch!=&other) {
                    const auto between=other.anchor-patch.anchor;
                    const double separation=between.Length();
                    const double projection=Dot(v-patch.anchor,between)/separation;
                    const auto here=patch.radius;
                    const auto there=other.radius;
                    if (projection<=here) continue;
                    const double lateral=Dot(v-patch.anchor,between.Side())/separation;
                    if (std::abs(lateral)<2*clearance && projection*2+there-here+ShoreClearance>separation) return false;
                }
                return true;
            };
            for (auto row : patch.room) for (int x=row.first;x<row.past;++x) {
                Point q{x,row.y};
                if (!map.FitsInteriorShelf(q,0,4) || !eligible(q)) return false;
            }
            if (!Shelf(patch.id,patch.zone,patch.target,patch.room,eligible)) return false;
            const auto band=MapInterior(map,ExpandRegionRims(map,plan.shelves[patch.id].rims,ShoreClearance+1));
            used.insert(used.end(),band.begin(),band.end());
            used=UnionRegionSpans(std::move(used));
        }
        // Keep room between the visited faces against unassigned new
        // massifs. No ground path is allocated or protected here.
        for (std::size_t i=1;i<plan.upperRoute.size();++i) {
            const Vec a=Position(plan.upperRoute[i-1]),b=Position(plan.upperRoute[i]);
            HomeRoom(plan.foreland,(a+b)*.5,(b-a).Length()*.5);
        }
        return true;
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
    };
    bool JoinStreams(std::span<const Front> groups,int field,Vec joint,const Rows& plots,Catchment basin) {
        const int count=int(groups.size());
        const auto [volume,length,tributaries,apron]=basin;
        const int level=FloorLevel(field);
        const int margin=std::max(apron,bankRoom);
        // Divide the available volume by total channel length, including
        // the upstream portions before the confluences.
        const double flow=volume*.68/(length*count);
        const bool forks=tributaries && flow>=ShoreClearance*1.5;
        const int width=std::clamp(int(flow/(forks ? 1.5 : 1.)),ShoreClearance,3*ShoreClearance);
        const double throat=(width+ShoreClearance)/(2*std::sin(Pi/count));
        const int reserve=std::max(int(Pi*throat*throat),volume/3);
        const auto axis=groups[0].bearing;
        const auto pond=Place("reservoir",All(),joint,joint+axis*core,field);
        std::vector<WaterBody> inflow;
        const double r=std::sqrt(reserve/Pi);
        int demand=volume;
        Outlook bowl;
        bowl.Add(joint,r);
        for (int k=0;k<count;++k) {
            const auto [dir,end]=Arm(groups,k,joint);
            const double run=std::min(end-2*ShoreClearance-width,length*Draw(.88,1.22));
            // Keep the entire fan of possible channels clear, including
            // the shorter spring and the bend before its confluence.
            // At each section a plot cuts off a chord of that fan. Project
            // its near end back to the shortest allowable head station.
            const double depthMin=.86;
            const double mouth=r*.42,drift=.24*r;
            const auto room=[&](double sign) {
                const auto head=joint+dir*run;
                const auto flank=dir.Side()*sign;
                double space=0.;
                for (;space<run*.5;++space)
                    if (!map.FitsInteriorShelf((head+flank*space).Cell(),0,level,margin+width)) break;
                // All lower shelves need the full corner of their
                // square expansion, even on a diagonal approach.
                const double buffer=core+ShoreClearance+1+width+SpringBend(run,width)+std::numbers::sqrt2*apron;
                for (const auto& seat : plan.seats) {
                    const auto v=Position(seat.slot.target)-joint;
                    const auto a=Dot(v,dir),b=Dot(v,flank);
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
            const double left=forks ? room(-1.) : 0.,right=forks ? room(1.) : 0.;
            const double splitRoom=std::max<double>(width,(width+ShoreClearance)*.5);
            const bool split=std::min(left,right)>splitRoom;
            const double turn=right>left ? 1. : -1.;
            const double fork=split ? turn*Draw(splitRoom,std::max(left,right)) : Draw(-width,width);
            const auto high=joint+dir*run+dir.Side()*fork;
            const auto low=joint+dir*mouth+dir.Side()*Draw(-drift,drift);
            const auto salt=CoordinateHash(high.Cell().x,high.Cell().y,shapeSeed);
            auto stream=PlanSpringRiver(map,width,salt,high.Cell(),low.Cell());
            if (stream.rims.size()!=1 || stream.course.empty()) return false;
            if (split) {
                const double depth=Draw(.34,.62);
                const auto start=joint+dir*(run*Draw(depthMin,1.))+dir.Side()*(-turn*Draw(splitRoom,std::min(left,right)));
                const auto origin=start.Cell();
                const auto meet=stream.course[std::size_t((stream.course.size()-1)*depth)];
                const auto key=CoordinateHash(origin.x,origin.y,shapeSeed);
                auto brook=PlanSpringRiver(map,width,key,origin,meet);
                auto network=JoinTributary(map,stream,std::move(brook),width,volume,TributarySource::Spring);
                if (!network) return false;
                stream=std::move(*network);
                demand-=int((start-Position(meet)).Length()*width);
                for (auto p : stream.tributaries.back()) plan.stations.push_back({pond,p,double(width)});
            }
            const auto& a=groups[k];
            const auto& b=groups[(k+1)%count];
            // These are stations of one shared body, never separate
            // shores requiring a second copy of the centre.
            for (auto p : stream.course) plan.stations.push_back({pond,p,double(width)});
            for (auto row : MapInterior(map,stream.rims)) for (int x=row.first;x<row.past;++x)
                if (Covers(plots,{x,row.y}) || !map.FitsInteriorShelf({x,row.y},0,level,margin)) return false;
            const auto approach=(a.base+b.base)*.5;
            bowl.Add(low+(low-joint)*.7+Unit(approach-joint)*r*.25,r*Draw(.75,1.1));
            demand-=int(std::max(0.,run-r)*width);
            inflow.push_back(std::move(stream));
        }
        if (demand<MinimumConnectedRegionArea) return false;
        Rows anchors;
        HomeRoom(anchors,joint,throat);
        for (const auto& body : inflow) HomeRoom(anchors,Position(body.course.back()),width*.5+1);
        auto rims=DrawShelf(plan.places[pond],bowl,demand,std::move(anchors),
            [&](Point p){return !Covers(plots,p) && map.FitsInteriorShelf(p,0,level,margin);});
        if (rims.empty() || !Lake(pond,std::move(rims),plots,inflow)) return false;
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
        const auto obstacles=below ? OutlineRegionSpans(exclusions,true) : std::vector<Contour>{};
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
            if (below) {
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
                        if (width(v)<room+held || v.Length()<core+held ||
                            !map.FitsInteriorShelf(p,0,level,margin+held) || Covers(unavailable,p)) continue;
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
                if (Covers(exclusions,p) || !map.FitsInteriorShelf(p,0,level,margin) ||
                    (shoulder && v.Length()<core)) return false;
                if (spread && width(v)<room) return false;
                return true;
            };
            Rows centreRoom;
            HomeRoom(centreRoom,at,radius*.5);
            for (auto row : centreRoom) for (int x=row.first;x<row.past;++x)
                if (!fits({x,row.y})) return false;
            auto rims=DrawShelf(plan.places[id],basin,volumes[i],std::move(centreRoom),fits);
            if (rims.empty() || !Lake(id,std::move(rims),exclusions)) return false;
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
            if (shares[i] && !UplandWater(groups,joint,plots,id,i+1,shares[i],profile,mandatory)) return false;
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
                if (!available({x,row.y}) || !map.FitsInteriorShelf({x,row.y},0,4)) return false;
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
            if (!Shelf(id,range,gross,std::move(mandatory),available)) return false;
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
        const bool flooded=wet && draw%3==0 && water.target>count*reach*ShoreClearance;
        const bool raised=draw%3==2 && relief>count*reach*ShoreClearance*2 &&
            std::max(core,pool)+clearance*2+core<reach*.69;
        const auto pitch=2*core+(raised ? 2 : 1)*ShoreClearance;
        const int middle=Place(flooded || raised ? "districts" : "meeting",All(),joint,joint);
        const auto pass=ShoreClearance+CliffPortApproach;
        const auto inner=std::max<double>(pass,ShoreClearance/std::sin(Pi/count));
        const double approach=reach*(raised ? Draw(.62,.72) : Draw(.49,.64));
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
                if (!free({x,row.y}) || !map.FitsInteriorShelf({x,row.y},0,4)) return false;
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

    bool Compose(const StartPlan& settlement,std::uint32_t seed,int highways) {
        if (!members || players!=int(settlement.slots.size()) || reach<home*2+ShoreClearance*2) return false;
        const bool independent=!action.Enabled();
        const auto axis=independent ? Vec{1.,0.} : Bearing(settlement);
        const bool meeting=(players>=3 || (players==2 && highways<50)) &&
            settlement.connectivity>50 && reach>home*4+ShoreClearance*4 &&
            relief>players*Pi*core*core && (water.target==0 || water.target>=players*ShoreClearance*reach ||
            CoordinateHash(players,n,seed^0x6a6f696eu)%3==2) &&
            CoordinateHash(players,n,seed^0x67617465u)%3==0;
        if (meeting) return MeetingGround(settlement,axis) && SurveyPlots(water.SurveyExtent(map));
        if (independent) return false;
        const double lake=std::sqrt(water.target/Pi);
        if (reach-lake<2*home+ShoreClearance) return false;
        const double pocket=home+ShoreClearance;
        const double shoulder=pocket+2*ShoreClearance;
        const bool bowls=n==2 && members==1 && reach>2*shoulder+home &&
            relief>2*Pi*(shoulder*shoulder-pocket*pocket) && lake<reach*.46 &&
            (lake==0 || action.Reflection()) && (random()%3!=0);
        const double bank=ShoreClearance+2;
        const double inner=lake+bank*2,outer=inner+2*home+bank;
        const int choice=CoordinateHash(players,n,seed^0x63697263u)%3;
        const bool circuit=n>=3 && members==1 && lake>home*.5 &&
            reach>=outer+bank*1.5 && relief>=Pi*(outer*outer-inner*inner) &&
            choice==0;
        const bool linked=members==1 ? choice==1 || !water.target :
            TeamRoom() && (!water.target || (CoordinateHash(players,n,seed^0x7465616du)&1));
        const bool watershed=!bowls && linked &&
            relief>(players+1)*Pi*home*home && lake<reach*.56;
        const double span=std::max(std::abs(axis.x+axis.y)/map.Width(),std::abs(axis.x-axis.y)/map.Height());
        const int stream=int(std::lround(water.target*span*.5));
        const auto flow=CoordinateHash(players,n,seed^0x77617665u);
        const bool through=n==2 && stream>=4 && stream<=18 &&
            settlement.connectivity>=WaterPlan::FullConnectivity && (action.Reflection() || flow%3==0);
        const Course route=!action.Reflection() ? Course::Meander :
            stream>=8 && members>=2 && flow%3==0 ? Course::Fork : Course::Valley;
        const auto divide=action.Reflection() && choice==2 && reach>3*pocket &&
            relief>Pi*pocket*pocket*2 ? DivideRoom() : std::nullopt;
        const bool overpass=highways>=50 && action.transform==MapSymmetry::Transform::Center &&
            settlement.connectivity>=WaterPlan::FullConnectivity && lake<=home+ShoreClearance &&
            (members-1)*(2*core+ShoreClearance)<reach-home*2 &&
            relief>2*Pi*(members*core*core+home*home*2) && reach>=home*3+ShoreClearance*8 &&
            CoordinateHash(players,n,seed^0x62726964u)%3==0;
        if (overpass) {
            if (!HighGround(axis,lake)) return false;
        } else if (divide) {
            if (!Divide(axis,*divide)) return false;
        } else if (through) {
            if (!Channel(axis,stream,route)) return false;
        } else if (watershed) {
            if (!Watershed(axis)) return false;
        } else if (circuit) {
            if (!Circuit(axis,lake)) return false;
        } else if (!(bowls ? Hollows(axis,lake) : Terraces(axis,lake))) return false;

        return SurveyPlots(water.SurveyExtent(map));
    }
    // Check inclusion before the draft enters the ordinary contact
    // survey. Region interiors are intervals of directed curves.
    bool SurveyPlots(const Rows& wet) {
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
                    return false;
            }
            if (rims.empty()) continue;
            if (p.parent>=0 && plan.places[p.parent].step) {
                const auto& boundary=plan.shelves[p.parent].rims;
                auto grown=ExpandRegionRims(map,rims,ShoreClearance);
                if (!CombineRegionRims(grown,boundary,RimOperation::Subtract).empty()) return false;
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
                if (reserved(above)) return false;
            }
        }
        for (auto& h : plan.seats) {
            const auto p=h.slot.target;
            if (!map.InsideLocalSize(p,h.level) || Covers(wet,p)) return false;
            if (h.level && !plan.places[h.place].reach && !Covers(plan.shelves[h.place].rims,p)) return false;
            HomeRoom(plan.foreland,Position(p),home);
            DiskRows(plan.plots,Position(p),StartPlot::DiskSquared(area));
        }
        plan.plots=UnionRegionSpans(std::move(plan.plots));
        plan.foreland=UnionRegionSpans(std::move(plan.foreland));
        return true;
    }
};
}

bool ComposeInland(const HeightField& map,StartPlan& settlement,int area,int density,
    std::uint32_t seed,WaterPlan& water,RegionalPlan& drawing,int highways)
{
    Drawing draft(map,settlement,area,density,water.target,seed);
    if (!draft.Compose(settlement,seed,highways)) return false;
    drawing=std::move(draft.plan);
    water=std::move(draft.water);
    for (std::size_t i=0;i<water.regions.size();++i) water.regions[i].system=i+1;
    for (std::size_t i=0;i<drawing.seats.size();++i) settlement.slots[i]=drawing.seats[i].slot;
    return true;
}

void RegionalPlan::PlanNeighbourhoods(const HeightField& map,WaterPlan& water,
    std::vector<RegionGuide>& terraces,int density,std::uint32_t seed)
{
    if (!water.primary.empty() || water.settlement.slots.size()<2 || !density) return;
    Drawing draft(map,water.settlement,water.startArea,density,water.area,seed);
    if (!places.empty() && places.front().kind=="river") {
        draft.plan=*this;
        if (water.drops.empty()) {
            if (!draft.BankHeights(water)) return;
        } else if (!draft.ReachHomes(water,terraces)) return;
    } else if (map.symmetry.Enabled() || !places.empty() || !draft.Neighbourhoods(water,terraces)) return;
    *this=std::move(draft.plan);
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
            level[i]=p.parent<0 ? 0 : level[p.parent];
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
    if (places.empty()) return;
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
