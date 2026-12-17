#include "CurveArrangement.h"
// Exercise the public edit with geometric fixtures only. No road, slope,
// bridge, native tile catalogue, selection context or map cells.
#include "CurveConnections.h"
#include "WaterPlan.h"
#include "TerrainRules/BoundaryRules.h"

#include <algorithm>
#include <iostream>
#include <stdexcept>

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

int main()
try {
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
    std::cout<<"enclosed loops, retained contacts and merged faces passed"<<std::endl;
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
