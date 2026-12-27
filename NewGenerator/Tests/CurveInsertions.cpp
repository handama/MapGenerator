#include "CurveArrangement.h"
#include "ApproachSupports.h"
// Exercise the public edit with geometric fixtures only. No road, slope,
// bridge, native tile catalogue, selection context or map cells.
#include "CurveConnections.h"
#include "WaterPlan.h"
#include "TerrainRules/BoundaryRules.h"
#include "TerrainRules/BoundaryWindows.h"
#include "TerrainRules/InteriorConnectivity.h"
#include "TerrainRules/BendRate.h"

#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace NewGenerator;
namespace
{
void Check(bool value,const char* reason)
{
    if (!value) throw std::runtime_error(reason);
}

struct Section {
    int rotation;
    Point At(int x,int y) const {
        const auto u=Direction[(rotation+1)%4],v=Direction[(rotation+2)%4];
        return {105+x*u.x+y*v.x,105+x*u.y+y*v.y};
    }
    RimEdge Edge(int x,int y,bool inside) const {
        return {At(x-int(!inside),y),(rotation+(inside ? 3 : 1))%4};
    }
    Contour Outline(int inset,bool inside) const {
        std::vector<RegionSpan> rows;
        for (int y=-18+inset; y<19-inset; ++y) rows.push_back({y,y-10+inset,y+15-inset});
        const auto shape=OutlineRegionSpans(rows,inside);
        Check(shape.size()==1,"invalid starting ring");
        std::vector<RimEdge> edges;
        for (auto e : shape.front().Edges())
            edges.push_back({At(e.high.x,e.high.y),(e.outward+rotation)%4});
        return {0,true,std::move(edges)};
    }
};

// At the step, the old endpoint directly behind the requested port and
// the vertex beside it have the same distance. Only one keeps the arm.
void CornerProjection(int turn,bool inside,bool lock,bool stairs)
{
    const Section s{turn};
    std::vector<RegionSpan> rows;
    // A long insert spans two opposing bends. Its end tangents
    // lie beyond the short, central, parallel source arc.
    for (int y=-10; y<=10; ++y) {
        const int x=stairs ? (y<-2 ? 4 : y>=2 ? -4 : 0) : (y<-1 ? 1 : 0);
        rows.push_back({y,x,13});
    }
    const auto outline=OutlineRegionSpans(rows,inside);
    std::vector<RimEdge> source;
    for (auto edge : outline.front().Edges())
        source.push_back({s.At(edge.high.x,edge.high.y),(edge.outward+turn)%4});
    HeightField field(104,104);
    CurveRegionValues wet;
    std::vector<Contour> rims{{0,true,std::move(source)}};
    if (inside) rims=DescribeRegionLevels({{},RegionGuide{0,4,rims}},field);
    else {
        rims.front().waterRegion=1;
        rims.front().heightStep=0;
        wet=CurveRegionValues(field.Extent(),std::array{CurveRegionSource{1,rims}});
    }
    const auto original=rims.front().Edges();
    const auto hit=std::ranges::find(original,s.Edge(0,0,inside));
    Check(hit!=original.end(),"missing source step");
    std::vector<RimEdge> seam;
    const int half=stairs ? 4 : 2;
    for (int k=-half; k<=half; ++k) seam.push_back(s.Edge(0,inside ? -k : k,inside));
    const auto [first,last]=ProjectInsertionEnds(rims.front(),int(hit-original.begin()),seam);
    const auto cut=AnchorCurveInsertion(std::span(original),first,last,true);
    Check(cut.has_value(),"lost step binding");
    CurveInsertion insert{{0,0,*cut,{PortAtEdge(seam.front(),true),PortAtEdge(seam.back(),false)}},seam,{}};
    for (auto e : seam) for (auto p : {e.high,e.Low()}) insert.reservation.push_back(p);
    std::vector<bool> locks(field.Extent()*field.Extent());
    if (lock) locks[field.Index(s.At(0,-half))]=true;
    if (stairs) for (int y=1; y<=3; ++y)
        insert.sides[inside ? 0 : 1].landings.push_back(s.At(-3,y));
    Check(ConnectCurveInsertions(field,rims,std::span(&insert,1),CliffPortApproach,locks,&wet)!=lock,
        "wrong corner connection");
    const auto& edges=rims.front().Edges();
    if (lock) Check(edges==original,"moved locked step");
    else for (int k=0; k<int(seam.size()); ++k)
        Check(edges[(insert.connection.cut.first+k)%edges.size()]==seam[k],"moved step port");
    Check(!field.HasFilledLevels(),"painted corner during insert");
}

// The upper face of an already seated wall is inside the clearance
// radius of its *own* lower landing. Moving a distant cut must not
// expand that landing a second time or free its actual side.
void RetainedSeat(int turn,bool inside,bool wrongSide,bool reverse)
{
    const Section s{turn};
    std::vector<RegionSpan> rows;
    for (int y=-16; y<=16; ++y) rows.push_back({y,0,13});
    const auto outline=OutlineRegionSpans(rows,inside);
    std::vector<RimEdge> source;
    for (auto edge : outline.front().Edges())
        source.push_back({s.At(edge.high.x,edge.high.y),(edge.outward+turn)%4});
    HeightField field(104,104);
    CurveRegionValues wet;
    std::vector<Contour> rims{{0,true,std::move(source)}};
    if (inside) rims=DescribeRegionLevels({{},RegionGuide{0,4,rims}},field);
    else {
        rims.front().waterRegion=1;
        rims.front().heightStep=0;
        wet=CurveRegionValues(field.Extent(),std::array{CurveRegionSource{1,rims}});
    }
    const auto before=rims.front().Edges();
    const auto seat=[&](int y,int x) {
        std::vector<RimEdge> seam;
        for (int k=-1; k<=1; ++k) seam.push_back(s.Edge(x,inside ? y-k : y+k,inside));
        const auto cut=AnchorCurveInsertion(std::span(before),s.Edge(0,inside ? y+1 : y-1,inside),
            s.Edge(0,inside ? y-1 : y+1,inside),true);
        Check(cut.has_value(),"lost seated cut");
        CurveInsertion item{{0,0,*cut,{PortAtEdge(seam.front(),true),PortAtEdge(seam.back(),false)}},seam,{}};
        for (auto e : seam) for (auto p : {e.high,e.Low()}) item.reservation.push_back(p);
        return item;
    };
    auto old=seat(8,0);
    old.replacement.clear();
    old.retainLandings=true;
    const auto foot=s.At(-2,8);
    old.sides[int(!inside)^int(wrongSide)].landings.push_back(foot);
    std::vector<bool> locks(field.Extent()*field.Extent());
    for (const auto p : old.reservation) locks[field.Index(p)]=true;
    std::array inserts{old,seat(-8,-2)};
    if (reverse) std::ranges::reverse(inserts);
    std::string why;
    const bool ok=ConnectCurveInsertions(field,rims,inserts,CliffPortApproach,locks,&wet,nullptr,&why);
    Check(ok!=wrongSide,"incorrect retained landing outcome");
    if (!ok) {
        Check(why.find("retained landing mismatch")!=std::string::npos,"wrong rejection of retained landing");
        Check(rims.front().Edges()==before,"partially committed rejected seat");
    } else {
        const auto& held=inserts[std::size_t(reverse)];
        const auto& edges=rims.front().Edges();
        Check(edges!=before && edges[held.connection.cut.first]==s.Edge(0,inside ? 9 : 7,inside),
            "distant edit lost old port");
        Check(held.sides[int(!inside)].landings==std::vector{foot},"lost retained declaration");
        auto moved=held;
        moved.Translate(Direction[turn]);
        Check(!moved.retainLandings,"translated a stale landing certificate");
    }
}

enum class Surface { Dry, WaterCliff, Bank };
void Trial(Surface family,int turn,int count,bool open,bool lock,bool reverse)
{
    const bool inside=family!=Surface::Bank;
    const Section s{turn};
    HeightField field(104,104);
    CurveRegionValues water;
    std::vector<RegionGuide> layers(1);
    for (int i=0; i<count; ++i) layers.push_back({std::size_t(i),4,{s.Outline(2*i,inside)}});
    std::vector<Contour> rims;
    if (inside) rims=DescribeRegionLevels(layers,field);
    else rims=layers[1].rims;
    std::ranges::sort(rims,{},&Contour::low);
    if (family!=Surface::Dry) {
        auto& face=rims.front();
        face.waterRegion=1;
        face.heightStep=inside ? 4 : 0;
        std::vector<Contour> wet{face};
        if (inside) wet.push_back(s.Outline(-10,false));
        water=CurveRegionValues(field.Extent(),std::array{CurveRegionSource{1,wet}});
    }
    const auto value=[&](Point p) {
        return BoundarySurfaceCell{field.Level(p),water.empty() ? 0 : water[field.Index(p)]};
    };
    std::vector<CurveInsertion> inserts;
    for (std::size_t i=0; i<rims.size(); ++i) {
        auto& rim=rims[i];
        const auto crossed=s.Edge(-10+2*int(i),0,inside);
        auto path=rim.Edges();
        const auto anchor=std::ranges::find(path,crossed);
        Check(anchor!=path.end(),"source absent");
        std::rotate(path.begin(),anchor,path.end());
        if (open) {
            std::rotate(path.begin(),path.begin()+path.size()/2,path.end());
            path.pop_back();
        }
        rim=Contour{rim.low,!open,std::move(path),rim.waterRegion,rim.heightStep};
        int n=static_cast<int>(std::ranges::find(rim.Edges(),crossed)-rim.Edges().begin());
        const int offset=-12+5*int(i);
        std::vector<RimEdge> contact;
        for (int k=-3; k<=3; ++k) contact.push_back(s.Edge(offset,inside ? -k : k,inside));
        if (!open) {
            // Choose a numbering seam strictly inside the projected interval.
            const auto a=ProjectInsertionEnds(rim,n,contact).first;
            auto rotate=rim.Edges();
            const auto first=std::ranges::find(rotate,a);
            std::rotate(rotate.begin(),first+1,rotate.end());
            rim=Contour{rim.low,true,std::move(rotate),rim.waterRegion,rim.heightStep};
            n=static_cast<int>(std::ranges::find(rim.Edges(),crossed)-rim.Edges().begin());
        }
        const auto [a,b]=ProjectInsertionEnds(rim,n,contact);
        const auto cut=AnchorCurveInsertion(std::span(rim.Edges()),a,b,rim.closed);
        Check(cut.has_value() && (open || cut->last>=int(rim.Edges().size())),"lost wrapping interval");
        CurveInsertion item{{i,rim.low,*cut,{PortAtEdge(contact.front(),true),PortAtEdge(contact.back(),false)}},contact,{},{}};
        for (auto e : contact) for (auto p : {e.high,e.Low()}) item.reservation.push_back(p);
        inserts.push_back(std::move(item));
    }
    if (reverse) std::ranges::reverse(inserts);
    std::vector<bool> locks(field.Extent()*field.Extent());
    if (lock) {
        const auto& last=inserts.back();
        const auto& rim=rims[last.connection.contour];
        bool pinned=false;
        for (auto e : last.replacement) for (int side : {0,1}) {
            const auto p=side ? e.high : e.Low();
            if (pinned || value(p)==ProfileFor(rim).SurfaceForSide(rim,side)) continue;
            locks[field.Index(p)]=pinned=true;
        }
        Check(pinned,"no moved contact to lock");
    }
    const auto old=rims;
    const auto requests=inserts;
    const auto initial=field;
    const auto wet=water;
    const bool accepted=ConnectCurveInsertions(field,rims,inserts,CliffPortApproach,locks,&water);
    Check(accepted!=lock,"wrong transaction outcome");
    Check(!field.HasFilledLevels(),"filled ordinary terrain during a cut");
    if (lock) {
        for (std::size_t i=0; i<old.size(); ++i) {
            Check(old[i].Edges()==rims[i].Edges(),"changed a rejected arc");
            const auto a=inserts[i].connection.cut,b=requests[i].connection.cut;
            Check(a.first==b.first && a.last==b.last,"rejected cut changed earlier bindings");
        }
        for (int y=0; y<field.Extent(); ++y) for (int x=0; x<field.Extent(); ++x) {
            const Point p{x,y};
            if (field.Contains(p)) Check(value(p)==BoundarySurfaceCell{initial.Level(p),wet.empty()?0:wet[field.Index(p)]},
                "rejected cut changed a region");
        }
        return;
    }
    for (const auto& request : inserts) {
        const auto& link=request.connection;
        const auto& rim=rims[link.contour];
        ConfirmCurveConnection(field,rim,link);
        const auto& edges=rim.Edges();
        Check(rim.closed==!open,"changed topology");
        if (open) Check(edges.front()==old[link.contour].Edges().front() && edges.back()==old[link.contour].Edges().back(),
            "changed open endpoints");
        else Check(edges.back().End()==edges.front().Start(),"broken loop");
        for (std::size_t i=0; i<request.replacement.size(); ++i)
            Check(request.replacement[i]==edges[(i+link.cut.first)%edges.size()],"fixed seam moved");
        for (std::size_t i=0; i<edges.size(); ++i) {
            if (i) Check(edges[i-1].End()==edges[i].Start(),"broken directed arc");
            for (int side : {0,1}) Check(value(side ? edges[i].high : edges[i].Low())==ProfileFor(rim).SurfaceForSide(rim,side),
                "wrong side of moved edge");
        }
    }
}

// Force a dry face to meet an initially distinct water boundary.
// The water owner does not receive an edit of its own.
void NewSharedEdge(int turn,bool waterMoves)
{
    HeightField field(104,104);
    const Section axis{turn};
    const auto rectangle=[&](int low,int high,bool inside) {
        std::vector<RegionSpan> strip;
        for (int y=low; y<=high; ++y) for (int x=-18; x<=18; ++x) {
            const auto p=axis.At(x,y);
            strip.push_back({p.y,p.x,p.x+1});
        }
        return OutlineRegionSpans(UnionRegionSpans(std::move(strip)),inside);
    };
    std::vector<RegionGuide> regions{{},{0,4,rectangle(-24,-2,true)}};
    WaterPlan plan;
    plan.openContacts=true;
    plan.regions.push_back({WaterKind::Lake,{},rectangle(2,24,false)});
    RebuildWaterGuides(field,plan);
    // Each parent is edited independently. Its stationary peer is
    // first visible when both owners publish the geometry.
    auto wet=DescribeWaterOwners(field,plan);
    auto rims=waterMoves ? plan.shores : DescribeRegionLevels(regions,field);
    const auto original=rims;
    CurveFootprints claims{{{},ArcAnchor{0,int(!waterMoves),ArcAnchor::Region}}};
    for (int x=-3; x<=3; ++x) for (int y=-1; y<2; ++y)
        claims.front().body.push_back(axis.At(x,y));
    const std::vector<bool> locks(field.Extent()*field.Extent());
    const auto edit=AvoidObstacles(field,rims,{},locks,waterMoves ? &wet : nullptr,claims);
    Check(edit.blocked.empty() && !field.HasFilledLevels(),"common boundary was not editable");
    RejoinRegionEdits(field,regions,plan,original,rims,edit);
    const RimEdge seam{axis.At(0,waterMoves ? -2 : 1),(turn+2)%4};
    Check(plan.sharedEdges.contains(seam),"new shared wall has no owner");
    int contacts=0;
    for (const auto& c : plan.shores) for (auto edge : c.Edges()) if (edge==seam) {
        Check(c.waterRegion==1 && c.heightStep==4,"new shared wall still has a flat shore");
        ++contacts;
    }
    Check(contacts==1,"new shared wall is missing or duplicated");
}

// A cut moves along an existing ring. Both arcs change, but the
// covered edge set must be identical regardless of the reporting order.
void TransferEdge(bool shore,bool reverse)
{
    HeightField field(84,84);
    std::vector<RegionSpan> rows;
    for (int y=70; y<=90; ++y) rows.push_back({y,74,95});
    const auto ring=OutlineRegionSpans(rows,!shore);
    const auto& edges=ring.front().Edges();
    WaterPlan water;
    std::vector<RegionGuide> regions{{}};
    if (shore) {
        water.regions.push_back({WaterKind::Lake,{},ring});
        RebuildWaterGuides(field,water);
    } else regions.push_back({0,4,ring});
    const auto arcs=[&](int n) {
        std::array<Contour,2> result{Contour{0,false,{edges.begin(),edges.begin()+n},shore},
            Contour{0,false,{edges.begin()+n,edges.end()},shore}};
        if (reverse) std::ranges::reverse(result);
        return result;
    };
    RejoinRegionEdits(field,regions,water,arcs(12),arcs(16),{});
    const auto& closed=shore ? water.regions.front().rims : regions.back().rims;
    Check(closed.size()==1 && closed.front().closed &&
        std::ranges::is_permutation(closed.front().Edges(),edges),"lost transferred edges");
}

std::vector<Contour> FixtureRim(HeightField& field,CurveRegionValues& wet,std::vector<RegionSpan> rows,bool island,std::size_t count=1)
{
    auto rims=OutlineRegionSpans(UnionRegionSpans(std::move(rows)),true);
    Check(rims.size()==count,"unexpected source curve count");
    if (island) {
        std::vector<RegionSpan> lake;
        for (int y=70; y<140; ++y) lake.push_back({y,70,140});
        auto basin=OutlineRegionSpans(lake,false);
        for (auto& rim : rims) {
            rim.waterRegion=1;
            rim.heightStep=0;
            basin.push_back(rim);
        }
        wet=CurveRegionValues(field.Extent(),std::array{CurveRegionSource{1,basin}});
    } else rims=DescribeRegionLevels({{},RegionGuide{0,4,rims}},field);
    return rims;
}

// Extending a socket by two cells must not attach it to the distant
// shoulder after the source arm folds back. Mirror to test either end.
void FoldedArm(int turn,bool island,bool mirror)
{
    const Section axis{turn};
    const auto at=[&](int x,int y) {return axis.At(mirror ? -x : x,y);};
    const auto edge=[&](int x,int y) {return RimEdge{at(x,y),turn};};
    std::vector<RegionSpan> rows;
    for (int y=0;y<26;++y) for (int x=-8;x<(y<6 ? 5 : y<18 ? 3 : 15);++x) {
        const auto p=at(x,y);
        rows.push_back({p.y,p.x,p.x+1});
    }
    HeightField field(104,104);
    CurveRegionValues wet;
    auto rims=FixtureRim(field,wet,std::move(rows),island);
    const auto& before=rims.front().Edges();
    const auto cut=AnchorCurveInsertion(std::span(before),edge(mirror ? 4 : -3,0),edge(mirror ? -3 : 4,0),true);
    Check(cut.has_value(),"missing source lip");
    std::vector<RimEdge> wall;
    for (int k=0;k<10;++k) wall.push_back(edge(mirror ? 6-k : k-3,0));
    CurveInsertion item{{0,0,*cut,{PortAtEdge(wall.front(),true),PortAtEdge(wall.back(),false)}},wall,{}};
    for (auto e : wall) for (auto p : {e.high,e.Low()}) item.reservation.push_back(p);
    Check(ConnectCurveInsertions(field,rims,std::span(&item,1),CliffPortApproach,{},&wet),
        "cannot extend a lip beside a returning arm");
    const auto& after=rims.front().Edges();
    for (int x=6;x<=13;++x)
        Check(std::ranges::find(after,edge(x,18))!=after.end(),"socket followed a distant folded arm");
    Check(!field.HasFilledLevels(),"painted a folded arm during insertion");
}

// A single occupied patch can reach two previously independent
// outlines. Only their common contact may change. The same geometry
// in a lake joins dry islands while leaving the surrounding water open.
void MeetAtFootprint(int turn,bool island,bool reverse,bool pin)
{
    HeightField field(104,104);
    const Section axis{turn};
    std::vector<RegionGuide> regions{{}};
    std::vector<Contour> outlines;
    for (int sign : {-1,1}) {
        std::vector<RegionSpan> rows;
        for (int y=-7; y<=7; ++y) for (int x=3; x<=16; ++x) {
            const auto p=axis.At(sign*x,y);
            rows.push_back({p.y,p.x,p.x+1});
        }
        auto block=OutlineRegionSpans(UnionRegionSpans(std::move(rows)),true);
        regions.push_back({0,4,block});
        outlines.push_back(block.front());
    }
    WaterPlan plan;
    CurveRegionValues wet;
    std::vector<Contour> rims;
    if (island) {
        std::vector<RegionSpan> rows;
        for (int y=70; y<=140; ++y) rows.push_back({y,70,141});
        auto basin=OutlineRegionSpans(rows,false);
        basin.insert(basin.end(),outlines.begin(),outlines.end());
        plan.regions.push_back({WaterKind::Lake,{},basin});
        RebuildWaterGuides(field,plan);
        wet=DescribeWaterOwners(field,plan);
        rims=plan.shores;
    } else rims=DescribeRegionLevels(regions,field);
    if (reverse) std::ranges::reverse(rims);
    CurveFootprints cells{{{},ArcAnchor{0,int(1),ArcAnchor::Region}}};
    for (int lane=-1; lane<=1; ++lane)
        for (int k=-3; k<=3; ++k) cells.front().body.push_back(axis.At(k,lane));
    const auto before=rims;
    std::vector<bool> locks(field.Extent()*field.Extent());
    const auto center=axis.At(0,0);
    if (pin) locks[field.Index(center)]=true;
    const auto move=AvoidObstacles(field,rims,cells,locks,&wet);
    Check(!field.HasFilledLevels(),"painted joint footprint");
    if (pin) {
        Check(!move.blocked.empty() && move.moved.empty() && rims.size()==before.size(),"joined across lock");
        for (std::size_t i=0; i<rims.size(); ++i)
            Check(rims[i].Edges()==before[i].Edges(),"changed protected outline");
        return;
    }
    Check(move.blocked.empty() && rims.size()+1==before.size(),"no union at shared footprint");
    if (!island) {
        auto pending=regions;
        std::vector<std::size_t> absorbed(pending.size());
        RejoinRegionEdits(field,pending,plan,before,rims,move,absorbed);
        Check(pending.size()==regions.size() && RegionRoot(absorbed,1)==RegionRoot(absorbed,2)
            && pending[2].rims.empty(),"lost draft source before publication");
        const auto indices=CompactRegions(pending,absorbed);
        Check(indices.at(1)==indices.at(2) && pending.size()==2 && pending[1].sourceCount==2,
            "wrong draft remapping");
    }
    RejoinRegionEdits(field,regions,plan,before,rims,move);
    HeightField restored(104,104);
    if (!island) DescribeRegionLevels(regions,restored);
    auto owners=DescribeWaterOwners(restored,plan);
    for (auto p : cells.front().body) Check(island ? !owners[restored.Index(p)] : restored.Level(p)==4,
        "published owner lost part of the footprint");
    for (int sign : {-1,1}) {
        const auto p=axis.At(sign*15,5);
        Check(island ? !owners[restored.Index(p)] : restored.Level(p)==4,"lost old lobe");
    }
    if (island) Check(WaterBodyConnected(field,plan.regions.front()),"disconnected surrounding lake");
    else Check(regions.size()==2 && regions[1].sourceCount==2,"lost plateau sources");
}

// Two existing seats belong to one narrow ridge or island. A third
// footprint cuts the neck. Both pieces must keep their own exact seams.
void SeparatedSeats(int turn,bool island,bool reverse,bool locked)
{
    const Section axis{turn};
    HeightField field(104,104);
    std::vector<RegionSpan> rows;
    for (int x=-21; x<=21; ++x) {
        const int height=std::abs(x)<5 ? 1 : 9;
        for (int y=-height; y<=height; ++y) {
            const auto p=axis.At(x,y);
            rows.push_back({p.y,p.x,p.x+1});
        }
    }
    CurveRegionValues wet;
    auto rims=FixtureRim(field,wet,std::move(rows),island);
    const auto before=rims.front().Edges();
    std::vector<CurveInsertion> fixed;
    for (int sign : {-1,1}) {
        const auto mid=axis.At(sign*12,-9);
        const auto socket=std::ranges::find(before,RimEdge{mid,turn});
        Check(socket!=before.end(),"missing seat");
        const int n=int(before.size()),first=(int(socket-before.begin())+n-2)%n;
        std::vector<RimEdge> seam;
        for (int i=0; i<5; ++i) seam.push_back(before[(first+i)%n]);
        fixed.push_back({{0,0,{first,first+4},{PortAtEdge(seam.front(),true),PortAtEdge(seam.back(),false)}},seam,{}});
    }
    const auto neck=axis.At(0,0);
    fixed.front().sides[0].support.push_back(neck);
    for (int y=-2; y<=2; ++y) fixed.front().sides[0].landings.push_back(axis.At(0,y));
    if (reverse) std::ranges::reverse(fixed);
    std::vector<bool> locks(field.Extent()*field.Extent());
    locks[field.Index(neck)]=locked;
    FootprintAvoidance edits;
    std::string reason;
    const bool accepted=ConnectCurveInsertions(field,rims,fixed,CliffPortApproach,locks,&wet,nullptr,&reason,{},&edits);
    Check(accepted!=locked,"incorrect split at the approach");
    Check(!field.HasFilledLevels(),"painted the approach");
    if (locked) {
        Check(rims.size()==1 && rims.front().Edges()==before && edits.splitFrom.empty()
            && (island ? !wet[field.Index(neck)] : field.Level(neck)==4),"lost locked neck");
        return;
    }
    Check(rims.size()==2 && edits.splitFrom==std::vector<std::size_t>{0}
        && fixed[0].connection.contour!=fixed[1].connection.contour,"lost local owners");
    for (const auto& part : fixed) {
        const auto& c=part.connection;
        const auto& rim=rims.at(c.contour);
        Check(rim.closed && std::ranges::find(rim.Edges(),part.replacement.front())!=rim.Edges().end(),
            "separated seat lost original arc");
        ConfirmCurveConnection(field,rim,c);
        for (std::size_t i=0; i<part.replacement.size(); ++i)
            Check(rim.Edges()[(c.cut.first+i)%rim.Edges().size()]==part.replacement[i],"seam changed");
    }
    Check(island ? wet[field.Index(neck)]==1 : field.Level(neck)==0,"uncleared neck");
}

// The centre of a gap moves over a second rim. At the tangents one
// sweep can vacate a side that the other sweep takes over, without a
// fixed face at that cell. The actual seams are still mandatory.
enum class FrameCase { Free, Own, Single, Peer };
void MovingGap(int turn,bool island,bool reverse,bool locked,FrameCase frame=FrameCase::Free)
{
    HeightField field(104,104);
    const Section axis{turn};
    std::vector<RegionSpan> area;
    for (int x=-19; x<=21; ++x) if (x<=-3 || x>=2)
        for (int y=-16; y<=16; ++y) {
            const auto at=axis.At(x,y);
            area.push_back({at.y,at.x,at.x+1});
        }
    CurveRegionValues wet;
    auto rims=FixtureRim(field,wet,std::move(area),island,2);
    const auto original=rims;
    std::vector<CurveInsertion> fixed;
    for (int i : {0,1}) {
        const int x=i ? 2 : -3, normal=(turn+(i ? 3 : 1))%4;
        const RimEdge cross{axis.At(x,0),normal};
        const auto owner=std::ranges::find_if(rims,[&](const auto& rim) {
            return std::ranges::find(rim.Edges(),cross)!=rim.Edges().end();
        });
        Check(owner!=rims.end(),"missing gap contact");
        std::vector<RimEdge> wall;
        for (int k=-2; k<=2; ++k) wall.push_back({axis.At(x+7,i ? -k : k),normal});
        const int n=int(std::ranges::find(owner->Edges(),cross)-owner->Edges().begin());
        const auto [a,b]=ProjectInsertionEnds(*owner,n,wall);
        const auto cut=AnchorCurveInsertion(std::span(owner->Edges()),a,b,true);
        Check(cut.has_value(),"unbound moving gap");
        fixed.push_back({{std::size_t(owner-rims.begin()),0,*cut,
            {PortAtEdge(wall.front(),true),PortAtEdge(wall.back(),false)}},wall,{}});
        fixed.back().sides[0].support.push_back(wall[2].Low());
    }
    if (frame!=FrameCase::Free) {
        const auto& piece=fixed.front();
        const auto at=piece.replacement[2].Low();
        FixedSpace mount;
        if (frame!=FrameCase::Peer) mount.Occupy(at);
        mount.ReservePorts(piece.connection,island ? 0 : 4);
        if (frame==FrameCase::Single) mount.portSpace.erase(piece.connection.ports.back());
        field.fixtures.Set({FixtureId::Ramp,0},mount);
        if (frame==FrameCase::Peer) {
            FixedSpace peer;
            peer.Occupy(at);
            field.fixtures.Set({FixtureId::Bridge,0},peer);
        }
    }
    if (reverse) std::ranges::reverse(fixed);
    std::vector<bool> locks(field.Extent()*field.Extent());
    locks[field.Index(axis.At(6,0))]=locked;
    FootprintAvoidance edit;
    std::string reason;
    const bool ok=ConnectCurveInsertions(field,rims,fixed,CliffPortApproach,locks,&wet,nullptr,&reason,{},&edit);
    const bool blocked=locked || frame==FrameCase::Single || frame==FrameCase::Peer;
    if (ok==blocked) throw std::runtime_error("moving gap"+reason);
    Check(!field.HasFilledLevels(),"painted the moving gap");
    Check(rims.size()==2,"merged the opposing faces");
    if (blocked) {
        for (int i : {0,1}) Check(rims[i].Edges()==original[i].Edges(),"failed movement changed a rim");
        return;
    }
    for (const auto& part : fixed) ConfirmCurveConnection(field,rims.at(part.connection.contour),part.connection);
    for (int x=-10; x<=12; ++x) {
        const auto p=axis.At(x,0);
        Check((island ? wet[field.Index(p)]!=0 : field.Level(p)==0)==(x>4 && x<9),"gap sides out of order");
    }
}

// On a folded rim a socket can be exactly incident on a much later
// vertex. A previously placed contact on the intervening arm must survive.
void FoldedContact(int turn,bool island,bool reverse)
{
    const Section axis{turn};
    HeightField field(104,104);
    std::vector<RegionSpan> rows;
    for (int x=-14; x<=19; ++x) for (int y=-10; y<=10; ++y) {
        if (x>0 && x<7 && (y<0 || y>=2)) continue;
        const auto p=axis.At(x,y);
        rows.push_back({p.y,p.x,p.x+1});
    }
    CurveRegionValues wet;
    auto rims=FixtureRim(field,wet,std::move(rows),island);
    const auto& rim=rims.front();
    const auto& source=rim.Edges();
    std::vector<CurveInsertion> fixed;
    for (int i : {0,1}) {
        std::vector<RimEdge> wall;
        for (int k=0; k<5; ++k)
            wall.push_back(i ? RimEdge{axis.At(11+k,-10),turn} : RimEdge{axis.At(0,k-3),(turn+1)%4});
        const auto at=std::ranges::find(source,wall[2])-source.begin();
        Check(at<std::ssize(source),"missing crossing on folded arm");
        const CurveCut cut=i ? CurveCut{int(at)-2,int(at)+2} : CurveCut{int(at),int(at)};
        fixed.push_back({{0,0,cut,{PortAtEdge(wall.front(),true),PortAtEdge(wall.back(),false)}},wall,{}});
    }
    if (reverse) std::ranges::reverse(fixed);
    const auto bounds=SeparateCurvePorts(rims,std::array{fixed[0].connection,fixed[1].connection});
    auto& arm=fixed[reverse];
    const auto station=arm.connection.cut.first;
    const auto [a,b]=ProjectInsertionEnds(rim,station,arm.replacement,bounds[reverse].window);
    const auto cut=AnchorCurveInsertion(std::span(source),a,b,true);
    Check(cut.has_value(),"unbound folded contact");
    arm.connection.cut=*cut;
    const auto held=fixed[!reverse].connection.cut;
    for (int k=cut->first; k<=cut->last; ++k) {
        const auto n=k%int(source.size());
        Check(n<held.first || n>held.last,"projection crossed an earlier contact");
    }
    arm.sides[0].support.push_back(axis.At(1,0));
    FootprintAvoidance edit;
    std::string reason;
    if (!ConnectCurveInsertions(field,rims,fixed,CliffPortApproach,{},&wet,nullptr,&reason,{},&edit))
        throw std::runtime_error("lost folded arm"+reason);
    for (const auto& part : fixed)
        ConfirmCurveConnection(field,rims.at(part.connection.contour),part.connection);
    Check(!field.HasFilledLevels(),"painted during arm projection");
}

// A corner can touch the projected mouth with just one of its
// two faces. Only a complete forward edge can carry an ordinary arm.
void CornerMouth(int turn,bool island,bool reverse)
{
    const Section axis{turn};
    HeightField field(104,104);
    std::vector<RegionSpan> rows;
    for (int x=-16; x<=15; ++x) {
        const int last=x<=-6 ? 12 : x<0 ? 3 : 0;
        for (int y=-14; y<=last; ++y) {
            const auto p=axis.At(x,y);
            rows.push_back({p.y,p.x,p.x+1});
        }
    }
    CurveRegionValues wet;
    auto rims=FixtureRim(field,wet,std::move(rows),island);
    const auto& rim=rims.front();
    std::vector<CurveInsertion> cuts;
    for (int j : {0,1}) {
        std::vector<RimEdge> seam;
        for (int k=0; k<5; ++k) seam.push_back({j ? axis.At(-6,2+k) : axis.At(4-k,0),(turn+2-j)%4});
        const auto station=std::ranges::find(rim.Edges(),seam[2])-rim.Edges().begin();
        Check(station<std::ssize(rim.Edges()),"missing corner arm");
        const auto [a,b]=ProjectInsertionEnds(rim,int(station),seam);
        const auto cut=AnchorCurveInsertion(std::span(rim.Edges()),a,b,rim.closed);
        Check(cut.has_value(),"missing original corner interval");
        auto& piece=cuts.emplace_back(CurveInsertion{{0,0,*cut,
            {PortAtEdge(seam.front(),true),PortAtEdge(seam.back(),false)}},seam,{}});
        for (auto e : seam) piece.sides[0].support.push_back(e.Low());
    }
    if (reverse) std::ranges::reverse(cuts);
    Check(ConnectCurveInsertions(field,rims,cuts,CliffPortApproach,{},&wet),"cannot join corner");
    const auto& edges=rims.front().Edges();
    const auto& a=cuts[reverse].connection;
    const auto& b=cuts[!reverse].connection;
    const auto distance=b.cut.first-a.cut.last-1;
    const auto delta=edges[b.cut.first].Start()-edges[a.cut.last%edges.size()].End();
    Check((distance+int(edges.size()))%int(edges.size())==std::abs(delta.x)+std::abs(delta.y),
        "arm folds back behind a socket");
    Check(!field.HasFilledLevels(),"corner edit filled the map");
}

void PerimeterTip(bool shore,bool locked)
{
    HeightField field(84,84);
    std::vector<RegionSpan> rows;
    for (int y=100; y<=160; ++y) rows.push_back({y,90,121});
    const auto ring=OutlineRegionSpans(rows,!shore);
    WaterPlan water;
    std::vector<RegionGuide> regions{{}};
    if (shore) {
        water.regions.push_back({WaterKind::Lake,{},ring});
        RebuildWaterGuides(field,water);
    } else regions.push_back({0,4,ring});
    auto wet=DescribeWaterOwners(field,water);
    auto curves=shore ? water.shores : DescribeRegionLevels(regions,field);
    const auto before=curves;
    const Point tip{119,133};
    std::vector<bool> locks(field.Extent()*field.Extent());
    locks[field.Index(tip)]=locked;
    CurveFootprints strip{{{},ArcAnchor{0,int(shore),ArcAnchor::Region}}};
    for (int y=126; y<=134; ++y) for (int x=118; x<=(y<=132 ? 120 : 118); ++x)
        strip.front().body.push_back({x,y});
    auto edit=AvoidObstacles(field,std::span(curves),{},locks,&wet,strip,{0});
    if (locked) {
        Check(!edit.blocked.empty() && curves.front().Edges()==before.front().Edges(),"moved pinned tip");
        return;
    }
    Check(edit.blocked.empty() && edit.moved.size()==strip.front().body.size()+1,"incorrect open-tip sweep");
    RejoinRegionEdits(field,regions,water,before,curves,edit);
    const auto& closed=shore ? water.regions.front().rims : regions.back().rims;
    Check(closed.size()==1 && closed.front().closed,"lost tip closure");
    const auto visible=ClipContourToMap(field,closed.front());
    Check(visible.size()==1 && visible.front().Edges()==curves.front().Edges(),"wrong retained tip arm");
    Check(!field.HasFilledLevels() && !field.Level(tip) && (!shore || !wet[field.Index(tip)]),"tip not cleared");
}

void CheckPerimeter(const HeightField& field,const std::vector<RegionGuide>& regions,const WaterPlan& water,
    std::span<const Contour> curves,const CurveRegionValues& wet,bool shore)
{
    const auto& closed=shore ? water.regions.front().rims : regions.back().rims;
    Check(closed.size()==1 && closed.front().closed,"lost clipping closure");
    const auto visible=ClipContourToMap(field,closed.front());
    Check(visible.size()==1 && visible.front().Edges()==curves.front().Edges(),"wrong visible arc");
    auto restored=field;
    DescribeRegionLevels(regions,restored);
    auto owner=DescribeWaterOwners(restored,water);
    for (int y=0; y<field.Extent(); ++y) for (int x=0; x<field.Extent(); ++x) {
        const Point p{x,y};
        if (!field.Contains(p)) continue;
        Check(restored.Level(p)==field.Level(p) && (!shore || owner[field.Index(p)]==wet[field.Index(p)]),
            "rejoined region differs from swept faces");
    }
}

// The original closure is wholly inside the map. Extend an ordinary
// occupied strip to the last cell, keeping ownership of the hidden arc.
void ReachPerimeter(bool shore,int side,bool pin,bool bound)
{
    HeightField field(84,84);
    const auto dir=Direction[side];
    auto end=Point{84+30*dir.y,84-30*dir.x};
    while (field.Contains(end+dir)) end=end+dir;
    const auto at=[&](int row,int lane) {
        return end+Point{-row*dir.x+lane*dir.y,-row*dir.y-lane*dir.x};
    };
    std::vector<Point> land;
    for (int row=11; row<=29; ++row) for (int lane=-6; lane<=6; ++lane) land.push_back(at(row,lane));
    auto ring=OutlineCellRegion(land,!shore);
    WaterPlan water;
    std::vector<RegionGuide> regions{{}};
    if (shore) {
        water.regions.push_back({WaterKind::Lake,{},ring});
        RebuildWaterGuides(field,water);
    } else regions.push_back({0,4,ring});
    auto wet=DescribeWaterOwners(field,water);
    auto curves=shore ? water.shores : DescribeRegionLevels(regions,field);
    Check(curves.size()==1 && curves.front().closed && !field.Level(end) && (!shore || !wet[field.Index(end)]),
        "original outline already touches perimeter");
    const auto before=curves;
    std::vector<bool> locks(field.Extent()*field.Extent());
    locks[field.Index(end)]=pin;
    CurveFootprints strip{{{},ArcAnchor{0,int(!shore),ArcAnchor::Region}}};
    for (int row=0; row<=12; ++row) for (int lane=-1; lane<=1; ++lane)
        if (field.Contains(at(row,lane))) strip.front().body.push_back(at(row,lane));
    const auto free=MapEnds(curves);
    const auto edit=bound ? AvoidObstacles(field,std::span(curves),strip,locks,&wet,{},free)
                          : AvoidObstacles(field,curves,strip,locks,&wet,{},free);
    if (pin || bound) {
        Check(!edit.blocked.empty() && edit.moved.empty() && curves.front().closed
            && curves.front().Edges()==before.front().Edges(),"opened pinned or bound region");
        return;
    }
    Check(edit.blocked.empty() && curves.size()==1 && !curves.front().closed
        && !edit.perimeter.at(0).empty(),"closed region failed to reach the map edge");
    RejoinRegionEdits(field,regions,water,before,curves,edit);
    CheckPerimeter(field,regions,water,curves,wet,shore);
    for (auto p : strip.front().body)
        Check(field.Level(p)==(shore ? 0 : 4) && (!shore || wet[field.Index(p)]==1),"unserved strip at perimeter");
    Check(!field.HasFilledLevels(),"filled perimeter prematurely");
}

// Moving either terminal must retain the same directed crossing. The
// middle obstacle and an independently owned reservation have no anchors.
void TerminalGuide(int turn,Surface family,bool conflict,bool through)
{
    HeightField map(104,104);
    Section axis{turn};
    const bool high=family!=Surface::Bank;
    const int sign=high ? -1 : 1;
    std::vector<RimEdge> source;
    for (int i=-15; i<=15; ++i) source.push_back(axis.Edge(0,i*sign,high));
    if (source.front().End()!=source[1].Start()) std::ranges::reverse(source);
    Check(source.front().End()==source[1].Start(),"invalid open guide");
    std::array arms{Contour{0,false,source,std::size_t(family!=Surface::Dry),high ? 4 : 0}};
    const auto displacement=axis.At(-3,0)-axis.At(0,0);
    auto a=source.front(),b=source.back();
    a.high=a.high+displacement;
    b.high=b.high-displacement;
    const auto start=Across(PortAtEdge(a,true)),finish=Across(PortAtEdge(b,false));
    const FixtureId from{FixtureId::Junction,0},to{FixtureId::Junction,1},other{FixtureId::Ramp,0};
    FixedSpace first,last,obstacle;
    first.ReservePort(start,high ? 4 : 0,0);
    last.ReservePort(finish,high ? 4 : 0,0);
    obstacle.Occupy(source[7].high);
    const auto peer=source[23].high;
    obstacle.ReserveMouth(Across(PortAtEdge(source[23],false)),1);
    map.fixtures.Set(from,first);
    map.fixtures.Set(to,last);
    if (conflict) {
        // A solid frame on the mate must fail even before attachment.
        // An independent unjoined mouth on that same cell reaches the
        // guide exchange and must reject it without changing the guide.
        auto frame=obstacle;
        frame.Occupy(a.high);
        bool rejected=false;
        try { map.fixtures.Set(other,std::move(frame)); }
        catch (const std::runtime_error& e) {
            rejected=SpaceConflict{a.high,"fixed socket covered by frame"}.Describe()==e.what();
        }
        Check(rejected && !map.fixtures.Items().contains(other) && source==arms[0].Edges(),
            "registered a frame on a terminal mate");
        obstacle.ReserveMouth(Across(PortAtEdge(a,false)),1);
    }
    map.fixtures.Set(other,obstacle);
    CurveRecord record{int(source.size()),false};
    record.links.push_back({from,0,TerminalConnection(0,arms[0],start,true)});
    record.links.push_back({to,0,TerminalConnection(0,arms[0],finish,false)});
    const auto joint=source[15];
    std::vector<RimEdge> seam;
    if (through) {
        const FixtureId owner{FixtureId::Bridge,1};
        FixedSpace frame;
        for (int i=14; i<=16; ++i) {
            auto e=source[i];
            e.high=e.high-displacement;
            seam.push_back(e);
            frame.Occupy(e.high);
        }
        const CurveConnection cut{0,0,{15,15},{PortAtEdge(seam.front(),true),PortAtEdge(seam.back(),false)}};
        frame.ReservePorts(cut,high ? 4 : 0);
        map.fixtures.Set(owner,std::move(frame));
        record.links.push_back({owner,0,cut,false,CurveBinding::Projection{joint,seam}});
    }
    map.fixtures.Connect({{{CurveId::Boundary,0},record}});
    if (through) Check(map.fixtures.Items().at({FixtureId::Bridge,1}).ports.size()==2,"projection lost its two sockets");
    const auto why=ReconnectTerminals(map,arms,std::array{joint});
    const auto& changed=arms[0].Edges();
    if (conflict) {
        Check(why && source==changed,"occupied endpoint did not reject the whole edit");
        return;
    }
    if (why) throw std::runtime_error(why.Describe());
    Check(changed.front()==a && changed.back()==b && (through ? !std::ranges::search(changed,seam).empty() : std::ranges::find(changed,joint)!=changed.end()),
        "lost the real terminals or displaced a retained crossing");
    std::set<Point> vertices{changed.front().Start()};
    for (const auto& e : changed) {
        Check(vertices.insert(e.End()).second,"self-touching reattached guide");
        Check(e.high!=peer && e.Low()!=peer && !obstacle.Blocks(e.high) && !obstacle.Blocks(e.Low()),
            "routing ignored another fixture or its unconnected socket");
    }
    Check(std::ranges::adjacent_find(changed,[](RimEdge u,RimEdge v){return u.End()!=v.Start();})==changed.end(),
        "disconnected terminal guide");
}

// Both ends of this guide reach the rim. Keep one on a physical
// socket and block the exit of the other, without choosing a new exit.
void SlideToEdge(bool shore,bool first)
{
    HeightField field(84,84);
    std::vector<RegionSpan> rows;
    for (int y=49; y<=90; ++y) rows.push_back({y,20,75});
    const auto ring=OutlineRegionSpans(rows,!shore);
    WaterPlan water;
    std::vector<RegionGuide> regions{{}};
    if (shore) {
        water.regions.push_back({WaterKind::Lake,{},ring});
        RebuildWaterGuides(field,water);
    } else regions.push_back({0,4,ring});
    auto curves=shore ? water.shores : DescribeRegionLevels(regions,field);
    const auto original=curves;
    const auto& line=original.at(0);
    Check(curves.size()==1 && !line.closed,"expected exposed ends");
    const auto& edges=line.Edges();
    const auto tip=first ? edges.front() : edges.back();
    const auto fixed=first ? edges.back() : edges.front();
    // A protected endpoint can be held by a water requirement alone.
    // It must stop the slide across that perimeter edge, in either
    // direction, while leaving the opposite unoccupied exit available.
    const auto origin=first ? tip.Start() : tip.End();
    const auto slides=[&](const std::vector<bool>& pins) {
        const CurveArrangement graph(field,original,{},pins);
        return graph.BorderMoves(origin,0,0,edges.size(),{},{});
    };
    const auto options=slides({});
    std::set<Point> rays;
    for (const auto& [end,step] : options) if (step.Start()==origin) rays.insert(end);
    Check(rays.size()==2,"expected a free slide in each direction");
    for (auto end : rays) {
        const auto edge=options.at(end);
        const auto at=field.Contains(edge.high) ? edge.high : edge.Low();
        std::vector<bool> pins(field.Extent()*field.Extent());
        pins[field.Index(at)]=true;
        const auto kept=slides(pins);
        Check(!kept.contains(end),"perimeter slide crossed a protected outlet");
        for (auto other : rays) if (other!=end) {
            const auto mate=options.at(other);
            if (mate.high!=at && mate.Low()!=at)
                Check(kept.contains(other),"a held border also froze the opposite slide");
        }
    }
    const auto port=Across(PortAtEdge(fixed,!first));
    const FixtureId owner{FixtureId::Junction,0};
    FixedSpace contact,obstacle;
    contact.ReservePort(port,shore ? 0 : 4,0);
    obstacle.Occupy(tip.high);
    obstacle.Occupy(tip.Low());
    field.fixtures.Set(owner,std::move(contact));
    field.fixtures.Set({FixtureId::Ramp,0},std::move(obstacle));
    CurveRecord record{int(edges.size()),false};
    record.links.push_back({owner,0,TerminalConnection(0,line,port,!first)});
    field.fixtures.Connect({{{CurveId::Boundary,0},record}});
    const CurveArrangement graph(field,original);
    const auto exposed=first ? tip.Start() : tip.End();
    const auto span=Across(port).cell-exposed;
    Check(graph.ContactDistance(exposed,field.fixtures,{})==std::abs(span.x)+std::abs(span.y),
        "missed opposite physical socket without a pinned guide edge");
    FootprintAvoidance delta;
    if (auto why=ReconnectTerminals(field,curves,{},BorderEdit{graph,delta}))
        throw std::runtime_error(why.Describe());
    const auto& changed=curves.front().Edges();
    Check((first ? changed.back() : changed.front())==fixed && !delta.perimeter.at(0).empty(),
        "moved physical end or kept blocked exit");
    Check(std::ranges::none_of(changed,[&](RimEdge e){return e.high==tip.high || e.Low()==tip.high ||
        e.high==tip.Low() || e.Low()==tip.Low();}),
        "open arc crosses fixed body");
    RejoinRegionEdits(field,regions,water,original,curves,delta);
    const auto& closed=shore ? water.regions.front().rims : regions.back().rims;
    Check(closed.size()==1 && closed.front().closed,"unclosed perimeter after slide");
    const auto visible=ClipContourToMap(field,closed.front());
    Check(visible.size()==1 && visible.front().Edges()==changed,"slid end differs from visible boundary");
}

void EnclosedLoop(bool shore)
{
    HeightField map(64,64);
    const auto rectangle=[&](int a,int b,bool hole) {
        std::vector<RegionSpan> rows;
        for (int y=a; y<b; ++y) rows.push_back({y,a,b});
        auto edges=OutlineRegionSpans(rows,shore==hole).at(0).Edges();
        return Contour(0,true,std::move(edges),shore ? 1 : 0);
    };
    std::vector original{rectangle(45,80,false),rectangle(64,67,true),rectangle(52,55,true)};
    FixtureLayout::Curves lines;
    for (std::size_t i=0; i<original.size(); ++i)
        lines[{CurveId::Boundary,i}]={int(original[i].Edges().size()),true};
    map.fixtures.Connect(std::move(lines));
    const CurveArrangement before(map,original);
    Check(!before.CheckSides(),"contradictory nested sides before edit");
    auto changed=original;
    changed.front()=rectangle(45,60,false);
    const CurveArrangement after(map,changed);
    Check(bool(after.CheckSides()),"missed a complete sweep over an island");
    Check(after.JoinedLoops(before,map.fixtures,changed,std::array{original[1].Edges().front()}).empty(),
        "absorbed a retained crossing");
    const auto merged=after.JoinedLoops(before,map.fixtures,changed,{});
    Check(merged==std::vector<std::size_t>{1},"lost an independent inner cycle");
    changed.erase(changed.begin()+merged.front());
    Check(!CurveArrangement(map,changed).CheckSides(),"disputed face after loop union");

    // The two containing regions have the same labels. Moving all rings
    // is legal. Swapping the contents only is a topological change.
    std::vector pairs{rectangle(38,51,false),rectangle(42,46,true),
        rectangle(58,69,false),rectangle(62,65,true)};
    const CurveArrangement nested(map,pairs);
    // Both components carry identical labels. Share a retained contact
    // only with curves bounding its actual face, never its namesake.
    const Point rimSeat{40,43},insideHole{43,43},secondSeat{60,60};
    const CurveArrangement marked(map,pairs,{},{},{rimSeat,insideHole,secondSeat});
    const auto sees=[&](std::size_t i,Point p) {
        const auto points=marked.Witnesses(i);
        return std::ranges::find(points,p)!=points.end();
    };
    Check(sees(0,rimSeat) && sees(1,rimSeat) && !sees(2,rimSeat) && !sees(3,rimSeat) &&
        sees(1,insideHole) && sees(2,secondSeat) && !sees(0,secondSeat),
        "contact propagated outside its incident face");
    Check(marked.Landmarks().size()==3 && nested.Landmarks().empty(),
        "shared a station marker between revisions");
    // Compare the sparse ray test with the independent scanline fill.
    // Include the corners and both cells adjacent to each line.
    const auto& edges=pairs[0].Edges();
    for (std::size_t start=0; start<edges.size(); ++start) {
        const auto piece=std::span(edges).subspan(start);
        const auto chord=ProjectGuideEnds({},piece.front().Start(),piece.back().End());
        const auto swept=SweptArcSides(piece,chord);
        for (int y=37; y<=51; ++y) for (int x=37; x<=51; ++x) {
            const Point p{x,y};
            Check((ArcWinding(piece,p)!=ArcWinding(chord,p))==swept.contains(p),
                "sparse ray disagrees with the closed swept face");
        }
    }
    // A socket can land closer to the opposite end of a return.
    // Exercise all station origins and both directions of the boundary.
    const std::array mark{insideHole};
    for (std::size_t start=0; start<edges.size(); ++start) {
        std::vector<RimEdge> full;
        for (std::size_t i=0; i+1<edges.size(); ++i)
            full.push_back(edges[(start+i)%edges.size()]);
        const auto a=full.front().Start(),b=full.back().End();
        const auto chord=ProjectGuideEnds({},a,b);
        Check(PreservesFacePoints(full,full,a,b,mark) && !PreservesFacePoints(full,chord,a,b,mark) &&
            !PreservesFacePoints(full,{},a,a,mark),"a near station consumed the return");
        // Moving the two tips by an edge changes the absolute ray
        // count when a tip straddles the ray. Their transfer cancels it.
        const auto moved=std::span(full).subspan(1,full.size()-2);
        Check(PreservesFacePoints(full,moved,moved.front().Start(),moved.back().End(),mark),
            "a transferred terminal was mistaken for an inverted face");
    }
    const std::array vertex{pairs[1].Edges().front().Start()};
    const auto free=nested.Outside(vertex,[](auto,auto){return true;});
    const auto held=nested.Outside(vertex,[](auto id,auto){return id!=2;});
    Check(!Covers(free,{63,63}) && Covers(held,{63,63}),
        "mobile projection stopped at a free intermediate face or crossed a fixed one");

    std::set<Point> projected;
    for (auto edge : pairs[0].Edges()) projected.insert(edge.Start());
    const auto open=[](RimEdge){return true;};
    Check(!CurveArrangement::Barriers(map,projected).Connected({43,43},{60,60},{},open),
        "a measured arm cut off another terminal unnoticed");
    projected.erase({44,38}); // expose a straight passage, not just a diagonal touch
    Check(CurveArrangement::Barriers(map,projected).Connected({43,43},{60,60},{},open),
        "ordinary passage remained blocked after its guide moved");
    std::vector moved{rectangle(58,69,false),rectangle(62,65,true),
        rectangle(75,88,false),rectangle(80,83,true)};
    const CurveArrangement translated(map,moved);
    Check(!nested.CheckSides() && !translated.CheckSides() && !translated.CheckEnclosures(nested,{}),
        "enclosure tied to the original coordinates");
    std::swap(moved[1],moved[3]);
    const CurveArrangement exchanged(map,moved);
    Check(!exchanged.CheckSides() && exchanged.CheckEnclosures(nested,{}),
        "same labels hid an exchange between enclosing cycles");
    Check(!translated.CheckPaving(nested) && exchanged.CheckPaving(nested),
        "paving forgot a containing face or pinned a movable ring");
    // The second station still belongs to a shelf with the right label,
    // but translation put it in the first shelf instead of the second.
    const CurveArrangement oneMark(map,pairs,{},{},{secondSeat});
    auto wider=pairs;
    wider[2]=rectangle(57,70,false);
    Check(!CurveArrangement(map,wider).CheckPaving(oneMark) && translated.CheckPaving(oneMark),
        "paving pinned an entire curve or switched a named station between equally labelled faces");

    // Same physical polygon and sides, but a different split across
    // the two confirmed sockets. Looking only at face labels misses it.
    const auto split=[&](std::size_t cut) {
        std::vector<Contour> pieces;
        pieces.emplace_back(0,false,std::vector<RimEdge>(edges.begin(),edges.begin()+cut),shore ? 1 : 0);
        pieces.emplace_back(0,false,std::vector<RimEdge>(edges.begin()+cut,edges.end()),shore ? 1 : 0);
        return CurveArrangement(map,pieces);
    };
    const auto seated=split(9),slipped=split(10);
    Check(!slipped.CheckSides() && !slipped.CheckEnclosures(seated,{}) &&
        !seated.CheckPaving(seated) && slipped.CheckPaving(seated),"unregistered port movement");

    // Touching a re-entrant corner folds an inner ring into the
    // outer boundary walk. Sliding it free must not lose the hole.
    std::vector<RegionSpan> notch;
    for (int y=40;y<70;++y) notch.push_back({y,40,y<50 ? 70 : 50});
    const Contour shell(0,true,OutlineRegionSpans(notch,!shore).front().Edges(),shore ? 1 : 0);
    const std::array tangent{shell,rectangle(43,50,true)};
    const std::array inset{shell,rectangle(42,49,true)};
    const CurveArrangement pinch(map,tangent),clearance(map,inset);
    Check(!pinch.CheckSides() && !clearance.CheckSides(),"invalid test notch");
    Check(!pinch.CheckPaving(clearance) && !clearance.CheckPaving(pinch),
        "failed to smooth the incidental contact with a hole");
    Check(pinch.Witnesses(0).size()==1 && pinch.Witnesses(0).front()==Point{46,46} &&
        pinch.Witnesses(1).empty(),"contact hid a ring in a single boundary walk");
    // The same hole split across two open arcs is still visible
    // from its containing face. Neither contributor is its own obstacle.
    const auto hole=rectangle(48,55,true).Edges();
    std::vector<Contour> splitHole{rectangle(40,61,false)};
    for (auto i : {0u,1u}) {
        const auto count=hole.size()/2;
        splitHole.emplace_back(0,false,std::vector<RimEdge>(hole.begin()+i*count,
            hole.begin()+(i+1)*count),shore ? 1 : 0);
    }
    const CurveArrangement compound(map,splitHole);
    Check(!compound.CheckSides() && compound.Witnesses(0).size()==1 &&
        compound.Witnesses(0).front()==Point{51,51} && compound.Witnesses(1).empty() &&
        compound.Witnesses(2).empty(),"compound hole lost or constrained its own arms");
    // A tangent contact is not a junction. Both branches can be
    // separated without reversing the cyclic order of any ports.
    const std::array touching{rectangle(40,54,false),rectangle(54,68,false)};
    const std::array separate{rectangle(40,54,false),rectangle(55,69,false)};
    Check(!CurveArrangement(map,separate).CheckPaving(CurveArrangement(map,touching)),
        "kept an incidental corner contact as a permanent joint");
    auto removed=separate;
    removed[0]=Contour(0,true,{},shore ? 1 : 0);
    Check(bool(CurveArrangement(map,removed).CheckPaving(CurveArrangement(map,separate))),
        "removed a non-optional ring");
    auto raised=separate;
    for (auto& c : raised) c.low+=4;
    Check(bool(CurveArrangement(map,raised).CheckPaving(CurveArrangement(map,separate))),
        "silently relabelled a whole component");

    const auto strips=[&](int displacement) {
        std::vector<Contour> arms;
        for (int row : {39,74}) {
            std::vector<RegionSpan> cells;
            for (int y=row; y<row+9; ++y) cells.push_back({y+displacement,1,128});
            const auto arcs=ClipContourToMap(map,OutlineRegionSpans(cells,!shore).front(),shore ? 1 : 0);
            Check(arcs.size()==2,"expected a full band across the map");
            arms.insert(arms.end(),arcs.begin(),arcs.end());
        }
        return arms;
    };
    const CurveArrangement across(map,strips(0));
    auto shifted=strips(1);
    Check(!CurveArrangement(map,shifted).CheckPaving(across),"pinned a free terminal on the map rim");
    std::swap(shifted[0],shifted[2]);
    const CurveArrangement switched(map,shifted);
    Check(!switched.CheckSides() && !switched.CheckEnclosures(across,{}) &&
        switched.CheckPaving(across),"perimeter order lost with unchanged faces");

    // A sibling with the lower index stays put. Diagnostics must
    // identify the displaced ring, not the first hole in the old face.
    std::vector group{rectangle(38,54,false),rectangle(40,43,true),rectangle(47,51,true),
        rectangle(59,73,false)};
    const CurveArrangement siblings(map,group);
    const auto changedAt=group[2].Edges().front().Start();
    group[2]=rectangle(61,65,true);
    const auto why=CurveArrangement(map,group).CheckEnclosures(siblings,{});
    Check(why && why.cell==changedAt,"wrong sibling identified after enclosure split");
}

void RejoinedEnds(bool shore,bool advance)
{
    HeightField field(84,84);
    std::vector<RegionSpan> rows;
    for (int y=49; y<=90; ++y) rows.push_back({y,20,75});
    const auto ring=OutlineRegionSpans(rows,!shore);
    WaterPlan water;
    std::vector<RegionGuide> regions{{}};
    if (shore) {
        water.regions.push_back({WaterKind::Lake,{},ring});
        RebuildWaterGuides(field,water);
    } else regions.push_back({0,4,ring});
    auto wet=DescribeWaterOwners(field,water);
    auto curves=shore ? water.shores : DescribeRegionLevels(regions,field);
    const auto before=curves;
    CurveFootprints requests{{{},ArcAnchor{0,int(advance!=shore),ArcAnchor::Region}}};
    for (int x=37; x<=42; ++x) requests.front().body.push_back({x,advance ? 48 : 49});
    const auto edit=AvoidObstacles(field,curves,requests,{},&wet,{},{0});
    Check(edit.blocked.empty() && !edit.moved.empty() && !edit.perimeter.at(0).empty(),"missing perimeter");
    RejoinRegionEdits(field,regions,water,before,curves,edit);
    CheckPerimeter(field,regions,water,curves,wet,shore);
}
}

static void CheckApproachSupports()
{
    struct Port { std::vector<std::vector<int>> footprints; };
    // Overlap at the far end removes one row in B, then one row in A.
    // D/E cannot be disjoint: their preference must stay local to D/E.
    const std::array seats{Port{{{1},{2}}},Port{{{1,3},{2,4}}},Port{{{3}}},
        Port{{{9}}},Port{{{9}}}};
    const ApproachSupports table{std::span<const Port>(seats)};
    for (bool joined : {false,true,false}) {
        auto live=table.Empty();
        for (std::size_t i=0;i<seats.size();++i) if (i!=2 || !joined)
            for (std::size_t a=0;a<seats[i].footprints.size();++a) table.Enable(live,i,a);
        table.Filter(live);
        Check(table.Has(live,0,0) && table.Has(live,0,1)==joined &&
            table.Has(live,1,0)==joined && table.Has(live,1,1),
            "stale approach support after assignment or withdrawal");
        Check(table.Has(live,3,0) && table.Has(live,4,0),"one shared piece vetoed both mouths");
    }
    std::array wide{Port{{{1},{2}}},Port{}};
    for (int i=0;i<64;++i) wide[1].footprints.push_back({1});
    wide[1].footprints.push_back({2});
    const ApproachSupports blocks{std::span<const Port>(wide)};
    auto live=blocks.Empty();
    blocks.Enable(live,0,0);
    for (int i=0;i<65;++i) blocks.Enable(live,1,i);
    blocks.Filter(live);
    for (int i=0;i<65;++i) Check(blocks.Has(live,1,i)==(i==64),"lost cross-word support");
}

static void CheckPrefixOccupancy()
{
    struct Port { std::vector<std::vector<int>> footprints; };
    // No common frame on port 0. Two different pieces can still close
    // its last alternative. Duplicate cells and options on a word
    // boundary must have identical withdrawal semantics.
    std::array<Port,3> seats{Port{{{0,1},{2,3},{4,5}}},Port{},Port{{{4},{5}}}};
    for (int a=0;a<130;++a) seats[1].footprints.push_back({a%5,(a+1)%5,a%5});
    const auto view=std::span<const Port>(seats);
    ApproachSupports table{view};
    table.IndexCells(view,[](int cell){return cell;});
    int prefixes=0;
    for (bool joined : {false,true}) {
        auto initial=table.Empty();
        for (int i=0;i<3;++i) if (!joined || i!=2)
            for (std::size_t a=0;a<seats[i].footprints.size();++a)
                if (i || a!=2) table.Enable(initial,i,a);
        ApproachSupports::Occupancy active(table,initial);
        const auto verify=[&](int used) {
            bool expected=true;
            for (int i=0;i<3;++i) if (!joined || i!=2) {
                bool possible=false;
                for (std::size_t a=0;a<seats[i].footprints.size();++a)
                    possible|=table.Has(initial,i,a) && std::ranges::none_of(seats[i].footprints[a],
                        [&](int p){return used&(1<<p);});
                expected&=possible;
            }
            Check(active.Feasible()==expected,"temporary frames changed independent port support");
            ++prefixes;
        };
        const auto visit=[&](const auto& self,int used) -> void {
            verify(used);
            for (int i=0;i<6;++i) if (!(used&(1<<i))) {
                active.Push();
                active.Take(i);
                self(self,used|(1<<i));
                active.Pop();
                verify(used);
            }
        };
        visit(visit,0);
        active.Push();
        active.Take(0);
        active.Take(3);
        verify(9);
        active.Pop();
        verify(0);
    }
    std::cout<<prefixes<<" temporary footprint updates matched direct enumeration"<<std::endl;

    // The return side of an artificial cut is the only port in its
    // table. A distant second arc can consume the last class without
    // occupying the nominal mouth. Backing it out must restore all words.
    const auto ring=view.subspan(1,1);
    ApproachSupports incoming{ring};
    incoming.IndexCells(ring,[](int cell){return cell;});
    auto available=incoming.Empty();
    for (std::size_t i=0;i<ring[0].footprints.size();++i) incoming.Enable(available,0,i);
    ApproachSupports::Occupancy closure(incoming,available);
    closure.Push();
    closure.Take(0);
    closure.Take(2);
    Check(closure.Feasible(),"an unoccupied return was lost");
    for (int p : {3,4}) {
        closure.Push();
        closure.Take(p);
        Check(!closure.Feasible(),"a later arc closed the remaining return");
        closure.Pop();
        Check(closure.Feasible(),"undo did not restore the return");
    }
    closure.Pop();
    closure.Push();
    closure.Take(3);
    closure.Take(4);
    Check(closure.Feasible(),"an earlier cut leaked into the next arc");
    closure.Pop();
    std::cout<<"single return, nested withdrawals and cross-word restoration passed"<<std::endl;
}


static void CheckJointOccupancy()
{
    struct Seat { std::size_t owner; std::vector<std::vector<int>> footprints; };
    // Ports 0 and 1 already conflict. Their shortage cannot be caused
    // by an edit on the other side of the map. Ports 2 and 3 still
    // have a joint assignment and must keep it across a deferred check.
    const std::array seats{Seat{0,{{1}}},Seat{1,{{1}}},Seat{2,{{5},{6}}},Seat{3,{{6},{7}}},
        Seat{4,{{8},{9}}},Seat{5,{{9},{10}}},Seat{6,{{5,7}}}};
    const auto view=std::span<const Seat>(seats);
    ApproachSupports table(view,&Seat::owner);
    table.IndexCells(view,[](int i){return i;});
    auto rows=table.Empty();
    // The last port is already joined. Its rows are intentionally absent.
    for (std::size_t i=0;i+1<seats.size();++i)
        for (std::size_t j=0;j<seats[i].footprints.size();++j) table.Enable(rows,i,j);
    ApproachSupports::Occupancy current(table,rows);
    Check(current.Feasible(),"an old shortage vetoed an independent edit");
    current.Push();
    current.Take(5);
    current.Take(7);
    current.Push();
    current.Take(8);
    Check(!current.Feasible(),"a second push erased a pending joint check");
    current.Pop();
    Check(!current.Feasible(),"a partial rewind erased a pending joint check");
    current.Pop();
    Check(current.Feasible(),"rewind did not restore the previous completion");
    current.Push();
    current.Take(5);
    current.Take(8);
    Check(current.Feasible(),"independent components lost compatible options");
    current.Push();
    current.Take(10);
    Check(!current.Feasible(),"missed a conflict in the second component");
    current.Pop();
    Check(current.Feasible(),"rewind contaminated a sibling branch");
    current.Pop();
    current.Push();
    current.Take(1);
    Check(!current.Feasible(),"old conflict disabled individual seat protection");
    current.Pop();
}

static void CheckCyclicSupports()
{
    struct Port { std::vector<std::vector<int>> footprints{{},{}}; };
    // All binary relations on the three edges of a triangle, omitting
    // universal edges (those break the cycle). A shared synthetic cell
    // forbids exactly one pair. A fourth, pendant port tests propagation
    // from the cyclic core back into an ordinary tree.
    int cases=0;
    for (int ab=1;ab<16;++ab) for (int bc=1;bc<16;++bc) for (int ca=1;ca<16;++ca) {
        std::array<Port,4> seats;
        const std::array masks{ab,bc,ca};
        const auto conflict=[&](int i,int a,int j,int b,int cell) {
            seats[i].footprints[a].push_back(cell);
            seats[j].footprints[b].push_back(cell);
        };
        for (int i=0;i<3;++i) for (int bit=0;bit<4;++bit) if (masks[i]&(1<<bit))
            conflict(i,bit/2,(i+1)%3,bit%2,4*i+bit);
        conflict(0,0,3,1,12);
        conflict(0,1,3,0,13);
        const ApproachSupports table{std::span<const Port>(seats)};
        auto live=table.Empty();
        for (int i=0;i<4;++i) for (int a : {0,1}) table.Enable(live,i,a);
        auto expected=table.Empty();
        for (int a : {0,1}) for (int b : {0,1}) for (int c : {0,1}) {
            if ((ab>>(2*a+b)&1) || (bc>>(2*b+c)&1) || (ca>>(2*c+a)&1)) continue;
            table.Enable(expected,0,a);
            table.Enable(expected,1,b);
            table.Enable(expected,2,c);
            table.Enable(expected,3,a);
        }
        // Absence of disjoint assignments does not rule out a shared tile.
        if (expected==table.Empty()) expected=live;
        table.Filter(live);
        Check(live==expected,"cycle filtering disagrees with exhaustive assignments");
        ++cases;
    }
    std::cout<<cases<<" cyclic port networks matched exhaustive support"<<std::endl;
}

static void CheckDenseSupports()
{
    struct Port { std::vector<std::vector<int>> footprints; };
    // Ten ports can permute the same ten mates. Every row has support
    // without materialising the 10! complete assignments. The last two
    // masks straddle the word boundary and share identical footprints.
    std::array<Port,10> ports;
    for (auto& port:ports) for (int i=0;i<70;++i) port.footprints.push_back({i%10});
    const ApproachSupports table{std::span<const Port>(ports)};
    for (int locked:{0,1,2,0}) {
        auto live=table.Empty(),expected=table.Empty();
        for (int i=0;i<10;++i) for (int a=0;a<70;++a) {
            if (i<locked && a%10!=i) continue;
            table.Enable(live,i,a);
            if (i<locked || a%10>=locked) table.Enable(expected,i,a);
        }
        table.Filter(live);
        Check(live==expected,"a supported class was lost in a dense approach block");
    }
}

static void CheckCoupledSupports()
{
    struct Port { std::vector<std::vector<int>> footprints; };
    // Four mutually adjacent ports share three cells. Only the last
    // port can leave the triangle. Fixing a single other port leaves
    // a two-colour triangle which arc consistency alone cannot resolve.
    std::array<Port,4> seats;
    for (auto& port : seats) port.footprints={{0},{1},{2}};
    seats.back().footprints.push_back({3});
    const ApproachSupports table{std::span<const Port>(seats)};
    int cases=0;
    const auto compare=[&](const std::array<int,4>& masks) {
        auto live=table.Empty(),expected=table.Empty();
        std::array<int,4> assignment{};
        for (int i=0;i<4;++i) for (int a=0;a<4;++a) if (masks[i]&(1<<a)) table.Enable(live,i,a);
        const auto enumerate=[&](const auto& self,int at,int used) -> void {
            if (at==4) {
                for (int i=0;i<4;++i) if (masks[i]) table.Enable(expected,i,assignment[i]);
                return;
            }
            if (!masks[at]) return self(self,at+1,used);
            for (int a=0;a<4;++a) if ((masks[at]&~used)&(1<<a)) {
                assignment[at]=a;
                self(self,at+1,used|(1<<a));
            }
        };
        enumerate(enumerate,0,0);
        // A component with no disjoint solution may share a piece.
        // Its local fallback is exercised separately in CheckApproachSupports.
        if (expected==table.Empty()) return;
        table.Filter(live);
        Check(live==expected,"coupled cycles retained a row without a complete assignment");
        ++cases;
    };
    for (int a=0;a<8;++a) for (int b=0;b<8;++b) for (int c=0;c<8;++c) for (int d=0;d<16;++d)
        compare({a,b,c,d});

    // An articulation, a pendant port, and many equivalent sockets
    // spanning several words. Neither a branch nor a withdrawal may
    // leak information into the next window.
    std::vector<Port> chain;
    constexpr int links=12;
    for (int i=0;i<links;++i) {
        const int start=4*i;
        for (int j=0;j<3;++j) chain.push_back({{{start},{start+1},{start+2}}});
        auto& mouth=chain.emplace_back();
        mouth.footprints.resize(130,{start});
        mouth.footprints[64]={start+2};
        mouth.footprints[65]={start+3};
        mouth.footprints[129]={start+3};
        if (i) {
            chain[start].footprints[0].push_back(-i);
            chain[start-1].footprints[64].push_back(-i);
        }
    }
    chain.push_back({{{4*links-1},{4*links}}});
    const ApproachSupports coupled{std::span<const Port>(chain)};
    for (bool joined : {false,true,false}) {
        auto live=coupled.Empty();
        for (std::size_t i=0;i<chain.size();++i) if (!joined || i%4!=1)
            for (std::size_t a=0;a<chain[i].footprints.size();++a) coupled.Enable(live,i,a);
        coupled.Filter(live);
        for (int i=3;i<4*links;i+=4) for (int a=0;a<130;++a)
            Check(coupled.Has(live,i,a)==(joined || a==65 || a==129),"lost equivalent port support across cycles");
        Check(coupled.Has(live,4*links,0)==joined && coupled.Has(live,4*links,1),"pendant port lost cycle update");
    }
    std::cout<<cases<<" coupled port domains matched exhaustive support"<<std::endl;
}

// Reference flood on a 4 by 4 board. Each candidate can cover any
// combination of cells, including either endpoint and the cached proof.
void CheckPassages()
{
    MapDomain domain(12,12);
    const auto cell=[](int k) { return Point{10+k%4,10+k/4}; };
    PendingPassages base(domain);
    for (int y=9;y<=14;++y) for (int x=9;x<=14;++x)
        if (x==9 || y==9 || x==14 || y==14) base.Block({x,y});
    const std::array hint{cell(0),cell(5),cell(10),cell(15)};
    base.Add(7,1,{{{cell(0)},{cell(15)}}},hint);
    Check(base.Active(),"no initial passage");
    for (unsigned mask=0;mask<(1u<<16);++mask) {
        unsigned reached=0,front=1&~mask;
        while (front!=reached) {
            reached=front;
            const auto row=front | ((front&0x7777)<<1) | ((front&0xeeee)>>1);
            front=(row | (row<<4) | (row>>4)) & ~mask & 0xffff;
        }
        std::vector<Point> cells;
        for (int i=0;i<16;++i) if (mask & (1u<<i)) cells.push_back(cell(i));
        auto board=base;
        const auto blocked=board.Take(cells);
        Check(blocked.has_value()==!(front&0x8000),"pending passage disagrees with flood");
        if (blocked) Check(*blocked==7 && !board.Take(std::span(hint).subspan(1,2)),"rejected footprint leaked");
    }
    // Reroute the first proof and then invalidate the other link.
    // The rejected cells must remain available for both links.
    auto board=base;
    board.Add(8,1,{{{cell(3)},{cell(12)}}},{});
    Check(board.Take(std::array{cell(5),cell(3),cell(3)})==8,"wrong separated pair");
    Check(!board.Take(std::array{cell(1),cell(4)}),"prior proof pinned a particular route");
    Check(board.Take(std::array{cell(5)})==7,"forgot earlier accepted footprint");
    board.Remove(7);
    Check(!board.Take(std::array{cell(5)}),"retired pair still constrained a connection");
    board.Remove(8);
    Check(!board.Active(),"stale passage");
}

void CheckBendRate()
{
    const BendRate rule{7};
    Check(rule.Fits(14,2) && !rule.Fits(13,2),"through length threshold");
    for (bool reverse:{false,true}) {
        const BendRate clipped{30,{},std::nullopt,{!reverse,reverse}};
        Check(clipped.FitsVisible(4,1,true,true) && clipped.FitsVisible(4,1,!reverse,reverse) &&
            !clipped.FitsVisible(4,1,reverse,!reverse) && !clipped.FitsVisible(29,1,false,false) &&
            clipped.FitsVisible(30,1,false,false) && clipped.FitsVisible(1,0,false,false),
            "clipped centreline borrowed the length of a disconnected continuation");
    }
    const BendRate through{7,{4,2},8};
    Check(through.AllowsTurns(2) && !through.AllowsTurns(3) && rule.AllowsTurns(3),
        "fixed mouths must not earn bends by extending the run");
    for (int d=0;d<4;++d) {
        Section s{d};
        const auto socket=[&](int x,int y) { return CliffPort{s.At(x,y),(d+3)%4}; };
        // At the same two turns, a short aligned suffix still needs
        // to leave and return to its axis to make up the deficit.
        Check(rule.Required(4,2,socket(0,0),socket(10,0))==std::pair{2,0},"direct run lost");
        Check(rule.Required(3,2,socket(0,0),socket(10,0))==std::pair{6,29},"unpaid deficit");
        Check(rule.Required(0,0,socket(0,0),socket(10,4))==std::pair{2,0},"offset run lost");
        Check(rule.Required(0,0,socket(0,0),socket(-5,0)).first==4,"backwards run");
    }
}

static_assert(OnClosedSegment({3,5},{7,9},{5,7}) && OnClosedSegment({7,9},{3,5},{5,7}));
static_assert(OnClosedSegment({2,3},{2,3},{2,3}) && !OnClosedSegment({2,3},{2,3},{3,3}));
static_assert(!OnClosedSegment({3,5},{7,9},{1,3}) && !OnClosedSegment({3,5},{7,9},{4,7}));
static_assert(WindingStep({5,1},{5,4},{3,3})==1 && WindingStep({5,4},{5,1},{3,3})==-1);
static_assert(WindingStep({5,1},{5,3},{3,3})+WindingStep({5,3},{5,4},{3,3})==1);

// Two independent arms surveyed between the same pair of fixtures.
// The 20-edge shared run is from 20261218-161810/0002, before the
// exchange separates the arms. Swap the departures to force a crossing.
void CheckContactOrder()
{
    for (int turn=0;turn<4;++turn) for (bool reverseA : {false,true}) for (bool reverseB : {false,true}) {
        const auto arm=[&](int enter,int leave,bool reversed) {
            const auto make=[](Point p,int d) { return RimEdge{p-RimEdge{{},d}.Start(),d}; };
            const auto rotate=[&](int d) { return (d+turn)%4; };
            Point p{273,165};
            RimEdge entry{{},rotate(enter)};
            entry.high=p-entry.End();
            std::vector<RimEdge> result{entry};
            for (char c : std::string_view("11111122221122222222")) {
                result.push_back(make(p,rotate(c-'0')));
                p=result.back().End();
            }
            result.push_back(make(p,rotate(leave)));
            if (reversed) {
                std::ranges::reverse(result);
                for (auto& e : result) e={e.Low(),e.outward^2};
            }
            return result;
        };
        const auto a=arm(0,3,reverseA),b=arm(1,2,reverseB);
        Check(OrderedGuideContact(a,b) && OrderedGuideContact(b,a),"parallel guides counted as crossing");
        Check(!OrderedGuideContact(arm(0,2,reverseA),arm(1,3,reverseB)),"interleaved guides declared parallel");
        Check(!OrderedGuideContact(a,arm(0,2,reverseB)) && !OrderedGuideContact(a,arm(1,3,reverseB)),
            "missing a distinct entrance or departure");
        Check(!OrderedGuideContact(a,std::span(b).subspan(1)) && !OrderedGuideContact(std::span(a).first(2),b),
            "a partial trace or a single vertex was allowed to determine lane order");
    }
    TerminalFit parallel,detour;
    parallel.intersections=parallel.ordered=1;
    detour.length=1;
    Check(parallel.Rank()<detour.Rank(),"a shared strip forced a longer projection");
    parallel.ordered=0;
    Check(detour.Rank()<parallel.Rank(),"a shorter path overrode a crossing");
    TerminalFit mixed=parallel;
    ++mixed.intersections;
    ++mixed.ordered;
    parallel.length=100;
    Check(parallel.Rank()<mixed.Rank(),"a partial ordering certified a projection with an unresolved crossing");
    std::cout<<"16 shared contact rotations and directions, opposite exits and incomplete traces passed"<<std::endl;
}

void CheckOrderedReturns()
{
    const MapDomain map(100,100);
    int slideCases=0,contactCases=0;
    for (int turn=0;turn<4;++turn) for (bool reverse : {false,true}) {
        const Section chart{turn};
        const auto make=[&](std::string_view word) {
            Point v{1,1};
            std::vector<RimEdge> path;
            for (auto c : word) {
                const int direction=c-'0';
                RimEdge e{v-RimEdge{{},direction}.Start(),direction};
                v=e.End();
                path.push_back({chart.At(e.high.x,e.high.y),(direction+turn)%4});
            }
            if (reverse) {
                std::ranges::reverse(path);
                for (auto& e : path) e=RimEdge{e.Low(),e.outward^2};
            }
            return path;
        };
        if (!reverse) {
            // Three routes between the same two junctions. Land at +4
            // above the centre line, water below, level land outside.
            auto middle=make("0000");
            std::ranges::reverse(middle);
            for (auto& e : middle) e={e.Low(),e.outward^2};
            const std::array arms{Contour(0,false,make("33000011")),
                Contour(0,false,std::move(middle),1,4),Contour(0,false,make("11000033"),1)};
            const CurveArrangement theta(map,arms);
            Check(!theta.CheckSides() && theta.Witnesses(0).size()==1 &&
                theta.Witnesses(1).size()==2 && theta.Witnesses(2).size()==1 &&
                theta.Witnesses(0).front()!=theta.Witnesses(2).front(),
                "lost the bounded faces between three parallel arms");
            // Subdividing the short return removes the common endpoint
            // pair but must not turn the enclosing arm into a shortcut.
            const auto& seam=arms[1].Edges();
            const auto half=seam.begin()+seam.size()/2;
            const std::array divided{arms[0],
                Contour(0,false,std::vector<RimEdge>(seam.begin(),half),1,4),
                Contour(0,false,std::vector<RimEdge>(half,seam.end()),1,4),arms[2]};
            const CurveArrangement split(map,divided);
            Check(!split.CheckSides() && std::ranges::equal(split.Witnesses(0),theta.Witnesses(0))
                && std::ranges::equal(split.Witnesses(3),theta.Witnesses(2)),
                "subdivision lost an enclosing arm on a dry or wet face");
        }
        const auto ab=make("30011122303"),ba=make("10122333001");
        const auto a=ba.front().Start(),b=ba.back().End();
        Check(a==ab.front().Start() && b==ab.back().End() &&
            ContinuousGuide(ab,false) && ContinuousGuide(ba,false),"bad two-hole witness");
        const auto left=chart.At(1,0),right=chart.At(1,2);
        const std::array marks{right,left,right};
        for (auto p : marks) Check(ArcWinding(ab,p)==ArcWinding(ba,p),
            "two-hole example differs in signed winding");
        Check(!PreservesFacePoints(ba,ab,a,b,marks) &&
            ChangedFacePoints(ba,ab,marks).size()==2,"commuted two obstacle crossings");
        // Visiting a cut twice in opposite directions is harmless if
        // nothing separates the visits. Rotate through coincident rows.
        FaceCuts cuts(marks);
        FaceCuts::Word before,after;
        cuts.Append(before,ba);
        after=before;
        for (auto i=ba.size();i;--i) cuts.Append(after,ba[i-1].End(),ba[i-1].Start());
        Check(after.empty(),"reverse traversal did not cancel crossings");
        const auto middle=std::span(ba).subspan(1,ba.size()-2);
        Check(PreservesFacePoints(ba,middle,middle.front().Start(),middle.back().End(),marks),
            "tip transfer changed the ordered word");

        // Both paths are open. Contact cost alone prefers AB because
        // only BA touches this third movable point. Its arrival at b
        // must not eliminate BA from the frontier.
        const auto available=[&](RimEdge e) {
            return std::ranges::find(ab,e)!=ab.end() || std::ranges::find(ba,e)!=ba.end();
        };
        const auto middleOnly=ba[6].Start();
        const std::set<Point> moving{a,b,middleOnly};
        const BorderSlides slides;
        const GuideIncidence incidence{moving,slides,{right,left}};
        const auto result=TraceNativeArc(map,ba,ba,{},available,{},&incidence);
        Check(result==ba,"wrong order won at the common endpoint");
        const auto wrong=[&](RimEdge e){return std::ranges::find(ab,e)!=ab.end();};
        Check(TraceNativeArc(map,ba,ba,{},wrong,{},&incidence).empty(),
            "accepted the only route despite its wrong crossing order");

        // At the common socket the cheaper walk winds once in the
        // opposite direction. A two-cycle identifies it with the
        // original walk even when the final acceptance compares words.
        const auto source=make("10032"),opposite=make("3001123");
        const auto u=source.front().Start(),v=source.back().End();
        const auto interior=chart.At(2,1);
        const auto x=ArcWinding(source,interior),y=ArcWinding(opposite,interior);
        Check(u==opposite.front().Start() && v==opposite.back().End() &&
            std::abs(x-y)==2 && ContinuousGuide(source,false) && ContinuousGuide(opposite,false),
            "invalid opposite-winding pair");
        const std::set<Point> contacts{u,v,source[reverse ? 3 : 2].Start()};
        const GuideIncidence single{contacts,slides,{interior}};
        const auto other=[&](RimEdge e) { return std::ranges::find(opposite,e)!=opposite.end(); };
        const auto either=[&](RimEdge e) { return other(e) || std::ranges::find(source,e)!=source.end(); };
        Check(TraceNativeArc(map,source,source,{},either,{},&single)==source,
            "opposite windings shared a search state");
        Check(TraceNativeArc(map,source,source,{},other,{},&single).empty(),
            "accepted an opposite winding");

        // The search itself can visit each vertex exactly once, but its
        // retained suffix visits (2,3) a second time after the loop. The
        // two paths have identical winding; only the full splice exposes it.
        const auto shore=make("00011221"),wrapped=make("11030121");
        const auto mark=chart.At(2,2);
        const std::set<Point> stationary;
        const GuideIncidence cut{stationary,slides,{mark}};
        Check(ArcWinding(shore,mark)==ArcWinding(wrapped,mark) &&
            !ContinuousGuide(wrapped,false),"invalid shared-tail fixture");
        const auto exposed=[&](RimEdge e) {return std::ranges::find(wrapped,e)!=wrapped.end();};
        Check(TraceNativeArc(map,shore,shore,{},exposed,{},&cut).empty(),
            "accepted a self-intersection in the retained suffix");

        // The gap isolates the final two edges. Only a slide can reach
        // the other arm. Reversal exchanges the multiple prefix and
        // suffix vertices. The longer detour outgrows the reverse survey.
        const std::string lead(9,'0');
        const auto line=make(lead+"000");
        const auto gap=line[reverse ? 2 : lead.size()];
        const auto end=reverse ? line.front().Start() : line.back().End();
        const int facing=(turn+3)%4;
        const RimEdge transfer{end-RimEdge{{},facing}.Start(),facing};
        BorderSlides exits;
        exits[reverse ? 0 : 1].emplace(transfer.End(),transfer);
        const GuideIncidence sliding{stationary,exits,{chart.At(8,4)}};
        for (int depth : {0,1,10}) {
            std::vector<RimEdge> expected;
            if (depth) expected=make(lead+std::string(depth,'3')+"000"+std::string(depth-1,'1'));
            const auto supported=[&](RimEdge e) {
                return (e!=gap && std::ranges::find(line,e)!=line.end()) ||
                    std::ranges::find(expected,e)!=expected.end();
            };
            Check(TraceNativeArc(map,line,line,{},supported,{},&sliding)==expected,
                !depth ? "crossed a sealed gap" : depth==1 ? "lost the only slide" : "lost a long slide detour");
            ++slideCases;
        }

        // Competing paths must pay once per continuous contact, not
        // per vertex. A longer detour wins exactly when it moves fewer
        // runs. Even the cheaper path can require more than one run.
        const auto via=make("3"+lead+"0001");
        const auto eitherArm=[&](RimEdge e) {
            return std::ranges::find(line,e)!=line.end() || std::ranges::find(via,e)!=via.end();
        };
        for (int direct : {1,2,3}) for (int around : {1,2}) {
            std::set<Point> active;
            for (int i=0;i<direct;++i) active.insert(line[2+3*i].Start());
            for (int i=0;i<around;++i) for (int j=0;j<3;++j) active.insert(via[2+5*i+j].Start());
            const GuideIncidence alternatives{active,slides,{chart.At(8,4)}};
            const auto route=TraceNativeArc(map,line,line,{},eitherArm,{},&alternatives);
            Check(route==(direct<=around ? line : via),"mispriced a continuous or separated movable contact");
            ++contactCases;
        }
    }
    std::cout<<"PASS ordered returns in both directions and all rotations"<<std::endl;
    std::cout<<"PASS "<<contactCases<<" simultaneous and separated movable contacts"<<std::endl;
    std::cout<<"PASS "<<slideCases<<" directed splices with sealed ends, slides and long detours"<<std::endl;
}

RimEdge EdgeBetween(Point from,Point to)
{
    constexpr std::array<Point,4> corners{{{0,0},{1,0},{1,1},{0,1}}};
    for (int outward=0; outward<4; ++outward) {
        const RimEdge edge{from-corners[outward],outward};
        if (edge.Start()==from && edge.End()==to) return edge;
    }
    throw std::runtime_error("non-adjacent corner step");
}

std::vector<RimEdge> CornerPath(std::initializer_list<Point> points)
{
    std::vector<RimEdge> path;
    Point previous{};
    bool first=true;
    for (Point at : points) {
        if (!first) {
            const auto leg=ProjectGuideEnds({},previous,at);
            path.insert(path.end(),leg.begin(),leg.end());
        }
        previous=at;
        first=false;
    }
    return path;
}

void CheckTraceGuideLoops()
{
    // MapDomain coordinates are isometric: a 96x96 diamond spans x+y in [97,288).
    // All fixtures below lie well inside its interior (around (100,100)).
    const MapDomain map(96,96);
    const auto reverseArc=[](std::vector<RimEdge> arc) {
        std::ranges::reverse(arc);
        for (auto& edge : arc) edge={edge.Low(),edge.outward^2};
        return arc;
    };
    const auto parity=[](const std::vector<RimEdge>& edges,Point p) {
        int w=0; for (auto e : edges) w+=RayCrossing(e,p);
        return std::abs(w)%2;
    };

    for (bool shore : {false,true}) {
        // 16x12 rectangle ring starting at (96,96) along the top edge to the right.
        std::vector<RegionSpan> rows;
        for (int y=96; y<108; ++y) rows.push_back({y,96,112});
        const auto ring=OutlineRegionSpans(rows,true).at(0).Edges();
        Check(ring.size()==56 && ContinuousGuide(ring,true) && ring.front().Start()==Point{96,96},
            "closed ring fixture is not a 16x12 rectangle at (96,96)");
        const bool areaSign=TwiceDirectedArea(ring)>0;
        const Point witness=SweptArcSides({},ring).begin()->first;

        // Detour inward around two removed top edges (100,96)->(102,96) via y=97.
        const auto detourLeg=std::vector<RimEdge>{EdgeBetween({100,96},{100,97}),
            EdgeBetween({100,97},{101,97}),EdgeBetween({101,97},{102,97}),EdgeBetween({102,97},{102,96})};
        std::vector<RimEdge> detourArc;
        for (auto e : ring) {
            if (e.Start()==Point{100,96}) detourArc.insert(detourArc.end(),detourLeg.begin(),detourLeg.end());
            if (e.Start().y==96 && e.Start().x>=100 && e.Start().x<102) continue;
            detourArc.push_back(e);
        }
        Check(ContinuousGuide(detourArc,true) && (TwiceDirectedArea(detourArc)>0)==areaSign,
            "closed detour fixture is invalid");

        // 1. Closed loop forced to detour around an obstacle: guide is the intact ring, but two
        // top edges are absent from supports, forcing TraceGuide search and immutable-parent splicing.
        std::set<RimEdge> pool(ring.begin(),ring.end());
        pool.erase(EdgeBetween({100,96},{101,96}));
        pool.erase(EdgeBetween({101,96},{102,96}));
        pool.insert(detourLeg.begin(),detourLeg.end());
        const auto traced=TraceNativeArc(map,ring,ring,{},[&](RimEdge e){return pool.contains(e);},{});
        Check(!traced.empty() && ContinuousGuide(traced,true) && (TwiceDirectedArea(traced)>0)==areaSign &&
            ArcWinding(traced,witness)==ArcWinding(ring,witness),
            shore ? "shore loop failed closed detour" : "cliff loop failed closed detour");

        // A wider forced detour must also close simply on its last edge only.
        std::set<RimEdge> widePool(pool.begin(),pool.end());
        const auto wideBypass=CornerPath({{98,96},{98,100},{104,100},{104,96}});
        for (auto e : ring) if (e.Start().y==96 && e.Start().x>=98 && e.Start().x<104) widePool.erase(e);
        for (auto e : wideBypass) widePool.insert(e);
        const auto wideTraced=TraceNativeArc(map,ring,ring,{},[&](RimEdge e){return widePool.contains(e);},{});
        Check(!wideTraced.empty() && ContinuousGuide(wideTraced,true) &&
            (TwiceDirectedArea(wideTraced)>0)==areaSign,"forced wider closed detour failed to close simply");

        // 2. A closed walk that revisits the seed mid-route must be rejected by backtracking.
        // Construct pool where the ONLY closed walk reaching goal parity traverses K (S->A),
        // then P1 (A->S, revisiting seed S mid-route), then P2 (S->S loop with zero witness crossing).
        // Search from (96,96) returns to it once after P1, then loops around P2 and returns again.
        const Point S=ring.front().Start();
        const auto K=CornerPath({{96,96},{76,96},{76,100},{88,100}});
        const auto P1=CornerPath({{88,100},{116,100},{116,88},{96,88},{96,96}});
        Check(parity(K,witness)==1 && parity(P1,witness)==0,
            "mid-route revisit fixture has wrong parity");

        const auto vertsOf=[](std::span<const RimEdge> es) {
            std::set<Point> v; for (auto e : es) { v.insert(e.Start()); v.insert(e.End()); } return v;
        };
        const auto edgesBoth=[](std::span<const RimEdge> es) {
            std::set<RimEdge> s; for (auto e : es) { s.insert(e); s.insert(EdgeBetween(e.End(),e.Start())); } return s;
        };
        const auto bfsLeg=[&](Point from,Point to,const std::set<Point>& banned,const std::set<RimEdge>& banE) {
            std::map<Point,Point> prev; std::set<Point> seen{from}; std::vector<Point> q{from};
            for (std::size_t i=0;i<q.size() && !seen.contains(to);++i) {
                for (int d=0; d<4; ++d) {
                    const Point v=q[i]+Direction[d];
                    if (v.x<60 || v.x>140 || v.y<60 || v.y>140 || (v!=to && banned.contains(v))) continue;
                    const RimEdge e=EdgeBetween(q[i],v), rev=EdgeBetween(v,q[i]);
                    if (banE.contains(e) || banE.contains(rev)) continue;
                    if (seen.insert(v).second) { prev[v]=q[i]; q.push_back(v); }
                }
            }
            if (!seen.contains(to)) return std::vector<RimEdge>{};
            std::vector<RimEdge> out; Point cur=to;
            while (cur!=from) { Point p=prev[cur]; out.push_back(EdgeBetween(p,cur)); cur=p; }
            std::ranges::reverse(out); return out;
        };
        std::vector<RimEdge> P2;
        bool foundP2=false;
        auto allBan=vertsOf(K);
        for (auto p : vertsOf(P1)) if (p!=S) allBan.insert(p);
        allBan.erase(S);
        auto banE=edgesBoth(K);
        for (auto e : edgesBoth(P1)) banE.insert(e);
        for (int dx=-10; dx<=10 && !foundP2; ++dx) for (int dy=-10; dy<=10 && !foundP2; ++dy) {
            const Point u=S+Point{dx,dy};
            if (dx==0 && dy==0 || allBan.contains(u)) continue;
            const auto leg1=bfsLeg(S,u,allBan,banE);
            if (leg1.empty() || leg1.size()>10) continue;
            auto localV=vertsOf(leg1); localV.erase(S); localV.erase(u);
            auto bothLeg1=edgesBoth(leg1);
            auto leg2=bfsLeg(u,S,localV,bothLeg1);
            if (leg2.empty()) continue;
            auto cand=leg1; cand.insert(cand.end(),leg2.begin(),leg2.end());
            if (ContinuousGuide(cand,true) && parity(cand,witness)==0) { P2=cand; foundP2=true; }
        }
        Check(foundP2,"failed to build zero-crossing P2 loop");
        std::vector<RimEdge> nonSimpleOnly=K;
        nonSimpleOnly.insert(nonSimpleOnly.end(),P1.begin(),P1.end());
        nonSimpleOnly.insert(nonSimpleOnly.end(),P2.begin(),P2.end());
        const std::set<RimEdge> nonSimplePool(nonSimpleOnly.begin(),nonSimpleOnly.end());
        Check(nonSimplePool.size()==nonSimpleOnly.size(),"non-simple pool has duplicate edges");
        const auto midSeedRoute=TraceNativeArc(map,ring,ring,{},[&](RimEdge e){return nonSimplePool.contains(e);},{});
        Check(midSeedRoute.empty(),"closed walk revisiting seed mid-route was accepted");

        // Adding one genuine simple detour loop around the witness to the pool must now succeed,
        // proving the empty result above came from simplicity rejection rather than broken winding.
        std::set<RimEdge> withSimple=nonSimplePool;
        for (auto e : detourArc) withSimple.insert(e);
        const auto rescued=TraceNativeArc(map,ring,ring,{},[&](RimEdge e){return withSimple.contains(e);},{});
        Check(!rescued.empty() && ContinuousGuide(rescued,true),"simple closed alternative was not found beside non-simple pool");

        // 3. Open arc repeating an interior vertex: pool edges come from one non-simple walk
        // W = A (U->M) + L (simple loop M->...->M) + B (M->V). Only walks traversing L have
        // goalWinding (parity 0 on the witness ray), and skipping L yields the simple A+B with
        // opposite parity. Therefore accepting any route would require repeating M mid-route.
        {
            const Point U{60,140}, M{88,120}, witnessPoint{80,124};
            const auto L=CornerPath({{88,120},{76,120},{76,128},{88,128},{88,120}});
            Check(ContinuousGuide(L,true) && parity(L,witnessPoint)==1,
                "open loop parity fixture invalid");

            // Deterministic simple leg A from U to M avoiding all L vertices except M, with parity(A)=1.
            struct SearchItem { Point p; int flip; };
            std::set<std::pair<Point,int>> seen;
            std::map<std::pair<Point,int>,std::pair<std::pair<Point,int>,RimEdge>> prev;
            std::vector<SearchItem> queue{{{U.x,U.y},0}};
            std::pair<Point,int> goal{U,-1};
            const auto lVerts=vertsOf(L);
            for (std::size_t qi=0; qi<queue.size(); ++qi) {
                const auto cur=queue[qi];
                const std::pair<Point,int> cs{cur.p,cur.flip};
                if (cur.p==M && cur.flip==1) { goal=cs; break; }
                for (int d=0; d<4; ++d) {
                    const Point v=cur.p+Direction[d];
                    if (v.x<50 || v.x>110 || v.y<100 || v.y>150 || (v!=M && lVerts.contains(v))) continue;
                    const RimEdge e=EdgeBetween(cur.p,v);
                    const std::pair<Point,int> ns{v,(cur.flip+std::abs(RayCrossing(e,witnessPoint)))%2};
                    if (seen.insert(ns).second) { prev[ns]={cs,e}; queue.push_back({v,ns.second}); }
                }
            }
            Check(goal.second==1,"failed to construct parity-1 leg A");
            std::vector<RimEdge> reversedA;
            while (goal!=std::pair<Point,int>{U,0}) {
                reversedA.push_back(prev.at(goal).second);
                goal=prev.at(goal).first;
            }
            std::ranges::reverse(reversedA);
            const auto B=CornerPath({{88,120},{108,120},{108,108},{120,108}});

            std::vector<RimEdge> nonSimpleOpen=reversedA;
            nonSimpleOpen.insert(nonSimpleOpen.end(),L.begin(),L.end());
            nonSimpleOpen.insert(nonSimpleOpen.end(),B.begin(),B.end());
            Check(nonSimpleOpen.front().Start()==U && nonSimpleOpen.back().End()==Point{120,108} &&
                parity(nonSimpleOpen,witnessPoint)==0,"open non-simple walk fixture invalid");

            const std::set<RimEdge> openPool(nonSimpleOpen.begin(),nonSimpleOpen.end());
            const std::set<Point> noMovable;
            const BorderSlides noSlides;
            const GuideIncidence openInc{noMovable,noSlides,{witnessPoint}};
            const auto openGuide=CornerPath({{60,140},{130,140},{130,108},{120,108}});
            const auto openResult=TraceNativeArc(map,openGuide,openGuide,{},
                [&](RimEdge e){return openPool.contains(e);},{},&openInc);
            Check(openResult.empty(),
                shore ? "shore open arc repeated interior vertex M" : "cliff open arc repeated interior vertex M");
        }

        // 4. Native-frame projection (cliff and shore) on the closed detour.
        static CliffFrame lowFrame{},highFrame{};
        lowFrame.elevation=0; lowFrame.slope=0; lowFrame.terrain=14; lowFrame.dryNeighborFaces=0xF;
        highFrame.elevation=4; highFrame.slope=0; highFrame.terrain=1; highFrame.dryNeighborFaces=0xF;
        const auto contour=Contour(0,false,ring,shore ? 1u : 0u,shore ? 0 : 4);
        const auto size=map.Extent()*map.Extent();
        TerrainDraft fixed{};
        fixed.cells.resize(size);
        for (auto mask : {&fixed.keyFrames,&fixed.clearLandings,&fixed.walkableFrames,&fixed.boundaryFrames})
            mask->resize(size);
        BoundaryFrames art;
        std::map<Point,BoundaryFrameClaim> claims;
        for (auto edge : detourArc) {
            claims[edge.high]={&highFrame,0,BoundaryProfile::RightLayer,nullptr,nullptr};
            claims[edge.Low()]={&lowFrame,0,BoundaryProfile::LeftLayer,nullptr,nullptr};
        }
        for (const auto& [p,c] : claims) { art.cells[p]=c; art.pathOrder.push_back(p); }
        const auto remaining=[](Point) -> BoundaryFrameClaim { return {}; };

        std::array<Contour,1> contours{contour};
        RetainedArc retained;
        std::string rejection;
        const auto projected=ProjectNativeArc(map,fixed,contours,0,ring,detourArc,art,remaining,retained,&rejection);
        Check(bool(projected),(std::string("ProjectNativeArc rejected closed detour (")+(shore?"shore":"cliff")+"): "+rejection).c_str());
        if (projected) {
            Check(ContinuousGuide(projected->edges,true) && (TwiceDirectedArea(projected->edges)>0)==areaSign,
                "ProjectNativeArc detour changed loop orientation");
        }

        // 5. Closed detour with reversed orientation must be rejected in both entry paths.
        const auto reversed=reverseArc(detourArc);
        std::set<RimEdge> reversedPool(reversed.begin(),reversed.end());
        Check(TraceNativeArc(map,ring,detourArc,{},[&](RimEdge e){return reversedPool.contains(e);},{}).empty(),
            "TraceNativeArc accepted reversed closed loop orientation");
        Check(!ProjectNativeArc(map,fixed,contours,0,ring,reversed,art,remaining,retained,&rejection),
            "ProjectNativeArc accepted reversed closed loop");

        // 6. Closed loop that fails to preserve the original interior face winding must be rejected.
        // D is a simple loop at S that does not wind around `witness` (parity 0 vs goal 1).
        const auto D=CornerPath({{96,96},{96,88},{116,88},{116,96},{96,96}});
        Check(parity(D,witness)==0,"enclosure-change fixture parity should be 0");
        const std::set<RimEdge> dPool(D.begin(),D.end());
        Check(TraceNativeArc(map,ring,D,{},[&](RimEdge e){return dPool.contains(e);},{}).empty(),
            "closed loop changing enclosing face winding was accepted");
    }

    // Node cap semantics on TraceNativeArc:
    {
        std::vector<RegionSpan> rows;
        for (int y=96; y<100; ++y) rows.push_back({y,96,108});
        const auto ring=OutlineRegionSpans(rows,true).at(0).Edges();
        std::vector<RimEdge> guide(ring.begin()+6,ring.begin()+20);
        bool capped=true;
        const auto noSupport=[](RimEdge){ return false; };
        Check(TraceNativeArc(map,ring,guide,{},noSupport,{},nullptr,&capped,64).empty() && !capped,
            "natural exhaustion reported capped=true");

        // Cap small enough to fill on a wide open frontier before reaching target: must report capped.
        const auto longGuide=CornerPath({{96,80},{120,80},{120,112}});
        const auto wideOpen=[&map](RimEdge e) {
            const auto s=e.Start();
            return s.x>=88 && s.x<=128 && s.y>=72 && s.y<=120 && e.InMap(map);
        };
        const auto partial=[&longGuide,wideOpen](RimEdge e) {
            if (e==longGuide[longGuide.size()/2]) return false;
            return wideOpen(e);
        };
        const auto cappedResult=TraceNativeArc(map,longGuide,longGuide,{},partial,{},nullptr,&capped,16);
        Check(cappedResult.empty() && capped,"cap at 16 nodes on a wide frontier was not reported");

        // Cap at node creation vs pop: straight guide along (100,80)->(100,90) with one edge detoured via x=101.
        // Sentinel node 0 plus seed node 1 already exist; 8 more nodes fill pool to 9 and enqueue the terminal
        // that closes the route. A queue-pop cap would abort before inspecting that terminal; creation cap finds it.
        std::vector<RimEdge> corridorGuide;
        for (int y=80; y<90; ++y) corridorGuide.push_back(EdgeBetween({100,y},{100,y+1}));
        std::set<RimEdge> corridorPool(corridorGuide.begin(),corridorGuide.end());
        corridorPool.erase(EdgeBetween({100,84},{100,85}));
        for (auto e : {EdgeBetween({100,84},{101,84}),EdgeBetween({101,84},{101,85}),EdgeBetween({101,85},{100,85})})
            corridorPool.insert(e);
        const auto atLimit=TraceNativeArc(map,corridorGuide,corridorGuide,{},
            [&](RimEdge e){return corridorPool.contains(e);},{},nullptr,&capped,9);
        Check(!atLimit.empty() && ContinuousGuide(atLimit,false) && !capped,
            "terminal already queued at the node limit was dropped");
        const auto belowLimit=TraceNativeArc(map,corridorGuide,corridorGuide,{},
            [&](RimEdge e){return corridorPool.contains(e);},{},nullptr,&capped,8);
        Check(belowLimit.empty() && capped,"pool filling before terminal enqueue did not report capped");
    }
    std::cout<<"PASS TraceGuide loop detours, self-touch rejection, native projection and cap semantics"<<std::endl;
}


// Test-only reference: enumerate every simple path on the small two-hole
// fixture and keep those whose ordered crossing word equals the guide.
// The search must never lose the only legal path to a cheaper wrong-order
// arrival, whichever rotation or direction the fixture takes.
void CheckTraceWordReference()
{
    const MapDomain map(100,100);
    int valid=0;
    for (int turn=0;turn<4;++turn) for (bool reverse : {false,true}) {
        const Section chart{turn};
        const auto make=[&](std::string_view word) {
            Point v{1,1};
            std::vector<RimEdge> path;
            for (auto c : word) {
                const int direction=c-'0';
                RimEdge e{v-RimEdge{{},direction}.Start(),direction};
                v=e.End();
                path.push_back({chart.At(e.high.x,e.high.y),(direction+turn)%4});
            }
            if (reverse) {
                std::ranges::reverse(path);
                for (auto& e : path) e=RimEdge{e.Low(),e.outward^2};
            }
            return path;
        };
        const auto ab=make("30011122303"),ba=make("10122333001");
        const auto a=ba.front().Start(),b=ba.back().End();
        const auto left=chart.At(1,0),right=chart.At(1,2);
        const auto middleOnly=ba[6].Start();
        const std::set<Point> moving{a,b,middleOnly};
        const BorderSlides slides;
        const GuideIncidence incidence{moving,slides,{right,left}};
        std::map<Point,std::vector<RimEdge>> out;
        for (const auto& e : ab) out[e.Start()].push_back(e);
        for (const auto& e : ba) out[e.Start()].push_back(e);
        const std::array marks{right,left};
        FaceCuts cuts(marks);
        FaceCuts::Word reference;
        cuts.Append(reference,ba);
        std::vector<std::vector<RimEdge>> legal;
        std::vector<RimEdge> path;
        std::set<Point> seen{a};
        std::function<void(Point)> dfs=[&](Point at) {
            if (at==b) {
                FaceCuts::Word word;
                cuts.Append(word,path);
                if (word==reference) legal.push_back(path);
                return;
            }
            if (path.size()>=24) return;
            const auto it=out.find(at);
            if (it==out.end()) return;
            for (const auto& e : it->second) {
                if (!seen.insert(e.End()).second) continue;
                path.push_back(e);
                dfs(e.End());
                path.pop_back();
                seen.erase(e.End());
            }
        };
        dfs(a);
        Check(!legal.empty(),"brute force found no legal path");
        const auto available=[&](RimEdge e) {
            return std::ranges::find(ab,e)!=ab.end() || std::ranges::find(ba,e)!=ba.end();
        };
        TraceStatus status=TraceStatus::NodeBudgetExhausted;
        const auto result=TraceNativeArc(map,ba,ba,{},available,{},&incidence,nullptr,1500000,&status);
        Check(std::ranges::find(legal,result)!=legal.end(),"search lost the legal ordered word");
        Check(status==TraceStatus::Found,"legal ordered word did not report Found");
        const auto wrong=[&](RimEdge e){return std::ranges::find(ab,e)!=ab.end();};
        TraceStatus wrongStatus=TraceStatus::Found;
        Check(TraceNativeArc(map,ba,ba,{},wrong,{},&incidence,nullptr,1500000,&wrongStatus).empty() &&
            wrongStatus==TraceStatus::FrontierExhausted,"wrong-order search did not report exhaustion");
        TraceStatus cappedStatus=TraceStatus::FrontierExhausted;
        bool capped=false;
        Check(TraceNativeArc(map,ba,ba,{},available,{},&incidence,&capped,1,&cappedStatus).empty() &&
            capped && cappedStatus==TraceStatus::NodeBudgetExhausted,"node budget status lost");
        ++valid;
    }
    std::cout<<"PASS "<<valid<<" two-hole ordered-word reference enumerations"<<std::endl;
}

static void CheckSealedFaces()
{
    HeightField map(40,40);
    for (int d=0;d<4;++d) {
        const RimEdge seam{{40,40},d},reverse{seam.Low(),d^2};
        const auto turn=(d+1)%4;
        const RimEdge corner{seam.Low(),turn};
        const std::array marks{seam.high,corner.Low()};
        const std::array guide{seam};
        const auto blocked=[&](RimEdge e) {
            return e==seam || e==reverse || e==corner || e==RimEdge{corner.Low(),turn^2};
        };
        const auto open=[&](RimEdge e){return !blocked(e);};
        Check(SealedFaceSeparation(map,guide,marks,open),"missed separation across a bent fixed footprint");
        Check(!SealedFaceSeparation(map,std::array{seam,reverse},marks,open),"opposite crossings did not cancel");
        for (auto gap : {corner,RimEdge{corner.Low(),turn^2}}) {
            Check(!SealedFaceSeparation(map,guide,marks,[&](RimEdge e){return e==gap || open(e);}),
                "one-way support treated as a sealed seam");
        }
        Check(!SealedFaceSeparation(map,guide,std::array{seam.Low(),corner.Low()},open),
            "fixed footprint rejected two faces on the same side");
    }
    std::cout<<"PASS sealed faces, open directions and cancelling crossings"<<std::endl;
}

int main()
try {
    CheckSealedFaces();
    CheckPassages();
    CheckBendRate();
    CheckContactOrder();
    CheckOrderedReturns();
    CheckTraceWordReference();
    CheckTraceGuideLoops();
    for (int turn=0;turn<4;++turn) for (bool island : {false,true}) for (bool mirror : {false,true})
        FoldedArm(turn,island,mirror);
    std::cout<<"16 folded-arm insertions on cliffs and island shores passed"<<std::endl;
    for (int turn=0; turn<4; ++turn) for (bool inside : {false,true})
        for (bool wrong : {false,true}) for (bool reverse : {false,true})
            RetainedSeat(turn,inside,wrong,reverse);
    std::cout<<"32 seated landings, moved cuts, wrong sides and rollback passed"<<std::endl;
    CheckApproachSupports();
    CheckPrefixOccupancy();
    CheckJointOccupancy();
    CheckCyclicSupports();
    CheckCoupledSupports();
    CheckDenseSupports();
    std::cout<<"live approach tables, withdrawal and cross-word support passed"<<std::endl;
    for (int d=0;d<4;++d) for (bool reverse : {false,true}) {
        const RimEdge edge{{25,25},d};
        // A vertical difference and a region change can share a unit
        // edge while keeping separate identities and a hidden middle face.
        std::array rims{Contour{0,false,{edge}},Contour{0,false,{edge},7}};
        if (reverse) std::ranges::reverse(rims);
        const auto high=FindArm(rims,edge,BoundaryProfile::RightLayer);
        const auto low=FindArm(rims,edge,BoundaryProfile::LeftLayer);
        Check(high && low && high->curve==std::size_t(reverse) && low->curve==std::size_t(!reverse)
            && high->root==edge && low->root==edge,"internal coincident face escaped a fixed wall");
        const std::array dry{Contour{4,false,{edge}},Contour{0,false,{edge}}};
        Check(FindArm(dry,edge,BoundaryProfile::RightLayer)->curve==0 &&
            FindArm(dry,edge,BoundaryProfile::LeftLayer)->curve==1,"lost a stacked dry face");
    }
    std::cout<<"coincident region transitions, both orders and four orientations passed"<<std::endl;
    for (auto family : {Surface::Dry,Surface::WaterCliff,Surface::Bank})
        for (int turn=0; turn<4; ++turn) for (bool blocked : {false,true})
            for (bool through : {false,true}) TerminalGuide(turn,family,blocked,through);
    std::cout<<"48 displaced terminal arms, retained crossings, through walls and blocking frames passed"<<std::endl;
    for (int turn=0; turn<4; ++turn) for (bool island : {false,true})
        for (bool reverse : {false,true}) for (bool pin : {false,true}) MeetAtFootprint(turn,island,reverse,pin);
    std::cout<<"32 shared footprint unions passed"<<std::endl;
    for (int turn=0; turn<4; ++turn) for (bool island : {false,true})
        for (bool reverse : {false,true}) CornerMouth(turn,island,reverse);
    std::cout<<"16 corner mouths passed"<<std::endl;
    for (int turn=0; turn<4; ++turn) for (bool island : {false,true})
        for (bool reverse : {false,true}) FoldedContact(turn,island,reverse);
    std::cout<<"16 folded contact projections passed"<<std::endl;
    for (int turn=0; turn<4; ++turn) for (bool island : {false,true})
        for (bool reverse : {false,true}) for (bool pin : {false,true})
            MovingGap(turn,island,reverse,pin);
    std::cout<<"32 translated gap projections passed"<<std::endl;
    for (bool island : {false,true}) for (int turn=0; turn<4; ++turn)
        for (auto frame : {FrameCase::Own,FrameCase::Single,FrameCase::Peer})
            MovingGap(turn,island,turn%2,false,frame);
    std::cout<<"24 frame attachments, missing sockets and foreign owners passed"<<std::endl;
    for (int turn=0; turn<4; ++turn) for (bool island : {false,true})
        for (bool reverse : {false,true}) for (bool locked : {false,true})
            SeparatedSeats(turn,island,reverse,locked);
    std::cout<<"32 ridge and island insertion splits passed"<<std::endl;
    for (int turn=0; turn<4; ++turn) for (bool move : {false,true}) NewSharedEdge(turn,move);
    std::cout<<"8 contacts formed against a stationary ring passed"<<std::endl;
    for (bool shore : {false,true}) for (bool reverse : {false,true}) TransferEdge(shore,reverse);
    for (bool shore : {false,true}) for (int side=0; side<4; ++side)
        for (bool pin : {false,true}) for (bool bound : {false,true}) ReachPerimeter(shore,side,pin,bound);
    std::cout<<"32 new perimeter contacts, wet/dry and pinned/bound passed"<<std::endl;
    for (bool shore : {false,true}) for (bool first : {false,true}) SlideToEdge(shore,first);
    std::cout<<"both open ends slid on a shore and a cliff with the opposite socket retained"<<std::endl;
    for (bool shore : {false,true}) EnclosedLoop(shore);
    std::cout<<"enclosed loops, port order, labelled faces and corner separations passed"<<std::endl;
    for (bool shore : {false,true}) for (bool advance : {false,true}) RejoinedEnds(shore,advance);
    for (bool shore : {false,true}) for (bool locked : {false,true}) PerimeterTip(shore,locked);
    const HeightField map(84,84);
    for (int i=0; i<4; ++i) {
        const auto normal=Direction[i],along=Direction[(i+1)%4];
        const Point mid{84,84};
        auto at=mid;
        while (map.Contains(at+normal+along)) at=at+normal+along;
        // The last visible frame keeps its native address. An overhang
        // outside the physical map cannot reserve space in the next edit.
        const auto beyond=at+normal+along;
        auto draft=map;
        FixedSpace tip,empty;
        tip.Occupy(at);
        tip.Occupy(beyond);
        tip.tops.Add(4,{at,beyond});
        tip.clearance.insert(beyond+along+normal);
        Check(!empty.PlacementConflict(draft,tip),"partially visible frame rejected");
        draft.fixtures.Set({FixtureId::Ramp,0},tip);
        const auto& visible=draft.fixtures.All();
        Check(visible.body==std::set{at} && visible.tops.Meets(at,4) &&
            !visible.tops.contains(beyond) && visible.clearance.empty(),"overhang reserved outside the map");
        Check(bool(visible.PlacementConflict(draft,tip)),"missed visible overlap at border");
        tip.body.erase(at);
        Check(bool(empty.PlacementConflict(draft,tip)) && map.fixtures.Items().empty(),
            "invisible fixture or leaked edge edit");
        for (int n : {0,1}) {
            const auto p=n ? at-normal : at;
            FixedSpace space;
            space.ReservePort(PortAtEdge({p-along,i},false),4,0);
            Check(space.HasSocketRoom(map)==map.Contains(p+normal),"missed outer face of fixed socket");
        }
    }
    std::cout<<"rejoined both sides of open shore and cliff passed\n";
    // Changing the support medium cannot grow a three-lane footprint.
    // Touching is allowed. Overlap is not, in either insertion order.
    for (bool water : {false,true}) for (bool other : {false,true})
        for (auto d : Direction) for (int gap : {-1,0,1,2,3,4,5,6,7}) {
            const Point at{60,60};
            FixedSpace line,object,prior;
            std::array<RampFrame,3> frames{};
        for (int k=-1; k<=1; ++k) {
            frames[k+1].offset=Point{k*d.x,k*d.y};
            line.Occupy(at+frames[k+1].offset);
        }
        line.mounted.push_back({at,frames,0,water});
            const auto cell=at+Point{(gap+2)*d.x,(gap+2)*d.y};
            object.Occupy(cell);
        object.mounted.push_back({cell,std::span(frames).subspan(1,1),0,other});
            prior.Add(line);
            const bool allowed=gap>=0;
            Check(prior.Fits(object)==allowed && object.Fits(prior)==allowed
                && prior.Free(cell,0)==allowed,"asymmetric land/water occupancy");
            Check(prior.body.size()==3 && std::ranges::count_if(prior.body,[&](Point p) {
            return prior.MountAt(p) && prior.MountAt(p)->onWater;
        })==(water ? 3 : 0),"grew physical body");
        }
    {
        FixedSpace support,network;
        const std::array native{RampFrame{}};
        support.Occupy({4,4});
        support.mounted.push_back({{4,4},native,0,true});
        network.Add(support);
        Check(network.MountAt({4,4}) && network.MountAt({4,4})->onWater && network.Free({6,4},4)
            && network.Free({6,4},0) && network.Free({6,5},4),"attachment acquired a distance claim");
        network.landings.Add(4,{{6,4}});
        Check(network.Free({6,4},4) && !network.Free({6,4},0),"landing lost its plane");
        network.Occupy({6,4});
        Check(!network.Free({6,4},4),"attachment overwrote fixed body");
    }
    // A fixed interval consumes five stations between its two landing rows.
    // The nearer contact owns its station, but never at the cost of a
    // neighbour's last feasible position.
    for (bool reverse : {false,true}) {
        std::array<CurveCut,2> cuts{{{4,9},{7,12}}};
        const std::array<std::size_t,2> order{std::size_t(reverse),std::size_t(!reverse)};
        Check(TrySeparateCurveIntervals(cuts,16,{},order),"feasible contacts rejected");
        Check(cuts[0].last==cuts[1].first && cuts[0].first==(reverse ? 2 : 4),"wrong priority");
        cuts={{{4,9},{7,12}}};
        Check(TrySeparateCurveIntervals(cuts,16,[](auto i,CurveCut c){ return i==0 || c.first==8; },order)
            && cuts[0].first==3 && cuts[1].first==8,"last feasible seat taken");
        Check(!TrySeparateCurveIntervals(cuts,16,[](auto i,CurveCut c){ return i==0 ? c.first>3 : c.first<9; },order),
            "accepted conflicting domains");
    }
    // The second station comes back around a bend. A free
    // interval is not sufficient if its footprint meets the first.
    for (bool reverse : {false,true}) {
        const std::array<Point,8> bend{{{0,0},{1,0},{2,0},{2,1},{1,1},{0,1},{0,2},{0,3}}};
        const std::array<std::size_t,2> order{std::size_t(reverse),std::size_t(!reverse)};
        const auto separate=[&](std::size_t,CurveCut a,std::size_t,CurveCut b) {
            const auto d=bend[a.first]-bend[b.first];
            return std::max(std::abs(d.x),std::abs(d.y))>=2;
        };
        for (bool mobile : {true,false}) {
            std::array<CurveCut,2> cuts{{{0,1},{5,6}}};
            const auto free=[&](std::size_t i,CurveCut cut) {
                return i==0 ? !cut.first : cut.first>=5 && (mobile || cut.first==5);
            };
            Check(TrySeparateCurveIntervals(cuts,int(bend.size()),free,order,{},separate)==mobile,
                "invalid physical interval projection around a bend");
            if (mobile) Check(separate(0,cuts[0],1,cuts[1]) && cuts[0].first==0,
                "priority consumed the only compatible pair");
        }
    }
    // Exhaust every pair of binary transition tables on a three-layer
    // chain. The two ends can each have support in the middle without
    // having the SAME support after one of them has been pinned.
    for (int mask=0;mask<256;++mask) {
        const auto free=[](std::size_t i,CurveCut c) { return c.first/3==int(i) && c.first%3<2; };
        const auto pair=[&](std::size_t i,CurveCut a,std::size_t j,CurveCut b) {
            return j!=i+1 || (mask & (1<<(4*i+2*(a.first%3)+b.first%3)));
        };
        bool exists=false;
        for (int x : {0,1}) for (int y : {3,4}) for (int z : {6,7})
            exists|=pair(0,{x,x},1,{y,y}) && pair(1,{y,y},2,{z,z});
        std::array<std::size_t,3> order{0,1,2};
        do {
            std::array<CurveCut,3> seats{{{0,0},{3,3},{7,7}}};
            Check(TrySeparateCurveIntervals(seats,8,free,order,{},pair)==exists,
                "priority lost a supported chain");
            if (exists) Check(pair(0,seats[0],1,seats[1]) && pair(1,seats[1],2,seats[2]),
                "unsupported transition on selected chain");
        } while (std::ranges::next_permutation(order).found);
    }
    std::cout<<"1536 ordered projections matched exhaustive chain feasibility"<<std::endl;
    {
        const std::array gaps{CurveGap{4}};
        std::array<CurveCut,2> seats{{{0,1},{5,6}}};
        const auto free=[](std::size_t i,CurveCut c) {
            return i ? c.first==3 || c.first==5 : c.first==0 || c.first==2;
        };
        const auto pair=[](std::size_t,CurveCut a,std::size_t,CurveCut b) {return b.first==a.first+3;};
        Check(TrySeparateCurveIntervals(seats,7,free,{},gaps,pair) && seats[1].first-seats[0].last==2,
            "incompatible extrema turned soft spacing into a hard failure");
        seats={{{3,5},{2,4}}};
        Check(!TrySeparateCurveIntervals(seats,7,[](auto,auto){return false;}) &&
            seats[0].first==3 && seats[1].first==2,"failed projection changed its source");
    }
    // Explicit spacing requests remain independent of the surface.
    constexpr int requestedGap=6;
    for (int room=0;room<=requestedGap+1;++room) for (bool reverse : {false,true}) {
        const int length=2+5+room;
        std::array<CurveCut,2> seats{CurveCut{0,2},CurveCut{2,7}};
        const std::array gaps{CurveGap{requestedGap}};
        const std::array<std::size_t,2> order{reverse?1u:0u,reverse?0u:1u};
        Check(TrySeparateCurveIntervals(seats,length+1,{},order,gaps),"projection dropped a feasible seat");
        Check(seats[1].first-seats[0].last==std::min(room,requestedGap)
            && seats[0].last-seats[0].first==2 && seats[1].last-seats[1].first==5,
            "lost remaining separation or resized a physical interval");
    }
    // A sweep reaches the facing arm while a third seat needs a
    // specified gap. The moving pair keeps its width when possible.
    for (bool reverse : {false,true}) for (bool pinned : {false,true}) {
        constexpr int end=20;
        const auto reflect=[&](CurveCut c) { return reverse ? CurveCut{end-c.last,end-c.first} : c; };
        const auto id=[&](std::size_t i) {return reverse ? 2-i : i;};
        std::array<CurveCut,3> cuts;
        cuts[id(0)]=reflect({4,6});
        cuts[id(1)]=reflect({7,9});
        cuts[id(2)]=reflect({12,17});
        std::array<CurveGap,2> gaps{};
        gaps[reverse].carry=true;
        gaps[!reverse].requested=requestedGap;
        const std::array order{id(2),id(1),id(0)};
        const auto free=[&](std::size_t i,CurveCut c) {
            Check(c.last-c.first==(id(i)==2 ? 5 : 2),"gap became a physical footprint");
            return id(i)!=0 || !pinned || reflect(c).first==4;
        };
        Check(TrySeparateCurveIntervals(cuts,end+1,free,order,gaps),"available spacing rejected");
        const auto a=reflect(cuts[id(0)]),b=reflect(cuts[id(1)]),c=reflect(cuts[id(2)]);
        Check(c.first-b.last==requestedGap && b.first>=a.last,"lost declared gap");
        Check(pinned ? a.first==4 && c.first==14 : c.first==12 && b.first-a.last==1,
            "wrong priority or lost facing arm");
        cuts[id(0)]=reflect({4,6});
        Check(!TrySeparateCurveIntervals(cuts,18,[&](std::size_t,CurveCut){ return false; },order,gaps),
            "a proposed gap overrode a blocked seat");
    }
    for (int d=0; d<4; ++d) for (int levels : {0,1,2,3}) {
        const auto delta=Direction[d];
        const CliffPort p{{100,100},d,0};
        FixedSpace a;
        a.ReservePort(p,4,0,RampWingWidths);
        Check(a.approaches.size()==13,"wrong ramp wing area");
        for (int row=1; row<=3; ++row) for (int col=-3; col<=3; ++col) {
            const auto cell=p.cell+Point{row*delta.x-col*delta.y,row*delta.y+col*delta.x};
            const bool reserved=std::abs(col)<=(row==3 ? 1 : 2);
            FixedSpace obstacle;
            obstacle.body.insert(cell);
            Check(a.approaches.contains(cell)==reserved && a.AllowsApproaches(obstacle)!=reserved
                && obstacle.AllowsApproaches(a)!=reserved,"wrong ramp wing shape");
        }
        for (int free : {-1,0}) {
            FixedSpace b;
            const int run=2*int(RampWingWidths.size())+free+1;
            b.ReservePort({p.cell+Point{run*delta.x,run*delta.y},d^2,0},4*(levels+1),4*levels,RampWingWidths);
            const bool allowed=!levels || free==0;
            Check(a.AllowsApproaches(b)==allowed && b.AllowsApproaches(a)==allowed,"wrong port clearance");
        }
    }
    int failures=0,cases=0;
    for (int turn=0; turn<4; ++turn) for (bool inside : {false,true}) for (bool lock : {false,true})
        for (bool stairs : {false,true}) {
            ++cases;
            try { CornerProjection(turn,inside,lock,stairs); }
            catch (const std::exception& e) {
                ++failures;
                std::cout<<"FAIL corner stairs="<<stairs<<" turn="<<turn<<" cliff="<<inside<<" lock="<<lock<<" "<<e.what()<<'\n';
            }
        }
    for (auto surface : {Surface::Dry,Surface::WaterCliff,Surface::Bank})
        for (int count : {1,3}) if (count==1 || surface!=Surface::Bank)
            for (int turn=0; turn<4; ++turn) for (bool open : {false,true})
                for (bool lock : {false,true}) for (bool reverse : {false,true}) if (!reverse || count>1) {
                    ++cases;
                    try { Trial(surface,turn,count,open,lock,reverse); }
                    catch (const std::exception& e) {
                        ++failures;
                        std::cout<<"FAIL surface="<<int(surface)<<" count="<<count<<" turn="<<turn
                            <<" open="<<open<<" lock="<<lock<<" reverse="<<reverse<<" "<<e.what()<<'\n';
                    }
                }
    std::cout<<cases<<" cases, "<<failures<<" failures\n";
    return failures!=0;
} catch (const std::exception& e) {
    std::cerr<<e.what()<<std::endl;
    return 1;
}
