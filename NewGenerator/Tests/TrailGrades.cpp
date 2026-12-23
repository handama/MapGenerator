#include "TerrainRules/TrailGrade.h"
#include "TerrainRules/RampGeometry.h"
#include "TerrainRules/ShoreBeach.h"
#include "ContourSolver.h"

#include <algorithm>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string_view>

using namespace NewGenerator;

namespace
{
void Check(bool ok,const char* what)
{
    if (!ok) throw std::runtime_error(what);
}

RampShape Frozen(const CliffRules& rules,const std::filesystem::path& path,Point inlet,Point outlet,
    Point lower,Point upper)
{
    RampShape shape;
    shape.ports={CliffPort{inlet,1,1},CliffPort{outlet,3,1}};
    shape.lowerLanding=lower;
    shape.upperLanding=upper;
    shape.lanes=inlet.x-outlet.x-5;
    shape.stagger=outlet.y-inlet.y;
    std::ifstream rows(path);
    std::string header;
    std::getline(rows,header);
    Point at{};
    int tile,sub,z,slope,wing;
    while (rows>>at.x>>at.y>>tile>>sub>>z>>slope>>wing) {
        const auto tmp=rules.Surface(tile,sub);
        Check(tmp.slope==slope,"frozen source disagrees with native slope");
        // Strip every trace of road ownership before solving. The sample
        // supplies its geometry, never its route or matching tile numbers.
        shape.frames.push_back({at,wing ? tile : rules.TreadTile(slope),
            static_cast<std::uint8_t>(wing ? sub : 0),static_cast<std::uint8_t>(z),
            static_cast<std::uint8_t>(slope),wing!=0,static_cast<std::uint8_t>(wing ? tmp.terrain : 13)});
    }
    Check(rows.eof() && !shape.frames.empty(),"incomplete frozen ramp");
    Check(TraceRampTread(rules,shape),"broken initial frozen ramp");
    return shape;
}

void CheckGeometry(const CliffRules& rules,const RampShape& old,const RampShape& grade)
{
    Check(old.ports==grade.ports && old.frames.size()==grade.frames.size(),"changed boundary");
    Check(grade.passage && grade.passage->ports.size()==2,"missing through passage");
    const auto& strip=*grade.passage;
    Check(grade.walk.front()==grade.upperLanding && grade.walk.back()==grade.lowerLanding,"broken landing walk");
    const auto ends=ReadTrailGrade(rules,grade.frames,0,4);
    Check(ends[0]==strip.ports[0].seam && ends[1]==strip.ports[1].seam,"published sockets disagree");
    std::map<Point,const RampFrame*> frames;
    for (std::size_t i=0;i<old.frames.size();++i) {
        const auto& a=old.frames[i];
        const auto& b=grade.frames[i];
        Check(a.offset==b.offset && (!a.wing || a==b),"moved or changed wing");
        Check(frames.emplace(b.offset,&b).second,"overlapping grade");
    }
    for (const auto& a : old.frames) if (!a.wing) for (int side=0;side<4;++side) {
        const auto& b=*frames.at(a.offset);
        const auto edge=RampEdge(b.elevation,b.slope,side);
        const auto next=frames.find(a.offset+Direction[side]);
        if (next==frames.end() || next->second->wing)
            Check(edge==RampEdge(a.elevation,a.slope,side),"changed exposed profile");
        if (next!=frames.end() && next->second->terrain!=15)
            Check(edge==RampEdge(next->second->elevation,next->second->slope,side^2),"broken tread edge");
    }
    std::map<std::pair<int,Point>,int> pieces;
    for (const auto& frame : strip.frames) {
        const auto tile=strip.TileAt(frame.offset);
        const auto* part=rules.DecodeTrailComponent(tile);
        Check(part && frames.at(frame.offset)->tile==tile,"unknown grade part");
        const auto it=std::ranges::find(part->frames,frame.subTile,&CliffFrame::subTile);
        Check(it!=part->frames.end(),"invalid sub-tile");
        ++pieces[{tile,frame.offset-it->offset}];
    }
    std::array<int,4> rises{};
    for (const auto& [key,count] : pieces) {
        const auto* part=rules.DecodeTrailComponent(key.first);
        Check(count==int(part->frames.size()),"partial component");
        if (part->rise) ++rises.at(frames.at(key.second+part->frames.front().offset)->elevation);
    }
    Check(rises==std::array{1,1,1,1},"a slope row must rise exactly once per tier");
}

void CoordinatedAccess(const CliffRules& rules,int face)
{
    const auto& ramp=rules.Ramps(face).at(8);
    const auto down=Direction[face],side=Direction[(face+1)%4];
    const auto upper=ramp.upperLanding,lower=ramp.lowerLanding;
    const auto low=lower+side+side,high=upper+side+side;
    TrailGradeSpace space;
    space.approach=[&](CliffPort p,int z) { return Across(p).cell==(z ? high : low); };
    TrailGradeReport report;
    const auto ordinary=SolveTrailGrade(rules,ramp,space,report);
    Check(ordinary && ordinary->lowerLanding==low && ordinary->upperLanding==high,
        "ordinary crossing did not use the available sockets");
    space.preserveRampAccess=true;
    const auto grade=SolveTrailGrade(rules,ramp,space,report);
    Check(grade && grade->walk.size()==6 && grade->upperLanding==upper && grade->lowerLanding==lower,
        "offset road changed structural access");
    CheckGeometry(rules,ramp,*grade);
    const auto ends=ReadTrailGrade(rules,grade->frames,0,4);
    Check(ends==ReadTrailGrade(rules,ordinary->frames,0,4),"different road mouths for identical surfaces");
    Check(Across(ends[0]).cell==low && Across(ends[1]).cell==high,"lost offset trail sockets");
    Check(grade->treadClearance.size()==6,"need both complete rows and the two original landings");
    for (auto p : {lower,upper,low,high})
        Check(std::ranges::count(grade->treadClearance,std::pair{p,p==upper || p==high ? 4 : 0})==1,
            "lost a structural or trail landing");

    // The road still fits when a central cell is clipped, but reaching
    // the two original landings would now take two additional steps.
    const auto clipped=upper+down+down;
    space.playable=[&](Point p,int,int){return p!=clipped;};
    Check(!SolveTrailGrade(rules,ramp,space,report),"a longer coordinated walk was accepted");

    // With a lateral step already required, its position is free. A
    // different walk around the very same obstruction has the same cost.
    auto staggered=ramp;
    staggered.upperLanding=upper-side;
    staggered.walk={upper-side,upper-side+down,upper+down,clipped,clipped+down,lower-down,lower};
    const auto alternate=SolveTrailGrade(rules,staggered,space,report);
    Check(alternate && alternate->walk.size()==staggered.walk.size() &&
        std::ranges::find(alternate->walk,clipped)==alternate->walk.end(),"locked the old interior walk");
    CheckGeometry(rules,staggered,*alternate);
    space.playable={};
    space.landing=[&](Point at,int){return at!=upper;};
    Check(!SolveTrailGrade(rules,ramp,space,report),"road displaced a blocked structural landing");
}

void ShiftedRows(const CliffRules& rules,int face)
{
    // Two opposite shoulders from 0028. With the same wing positions,
    // the six-lane body has four one-cell offsets and two usable lanes.
    const auto& flat=rules.Ramps(face).at(6);
    for (int sign:{-1,1}) {
        auto [a,b]=flat.ports;
        const auto step=Direction[face];
        b.cell=b.cell+Point{4*sign*step.x,4*sign*step.y};
        auto ramp=ParallelRamp(rules,a,b,0.,{},RampGrade{0,0.,2});
        Check(ramp && ramp->lanes==6 && std::abs(ramp->stagger)==4,"lost staggered opening");
        TrailGradeReport report;
        const auto crossing=SolveTrailGrade(rules,*ramp,{},report);
        Check(crossing.has_value(),"split the two remaining lanes");
        CheckGeometry(rules,*ramp,*crossing);
    }
}

void LocalGradeSpacing(const CliffRules& rules,int face)
{
    // A paired trail crosses one side of the four-lane opening in 0045.
    // Only the crest can expand here. Even a single remaining free vertex
    // column can turn that rise. Wider openings also admit a flat shelf.
    for (int lanes : {4,8}) {
        const auto& original=rules.Ramps(face).at(lanes);
        const auto side=face%2 ? Point{0,-1} : Point{-1,0};
        const auto high=original.upperLanding,low=original.lowerLanding;
        const std::array anchors{high,low,high+side,low+side};
        const auto crest=[&](Point p) {
            const auto d=p-high,down=Direction[face];
            return d.x*down.x+d.y*down.y<=0;
        };
        auto ramp=TerraceRamp(rules,original,anchors,RampGrade{2969550069u,.68,2},
            [&](Point p,int z) { return z==4 && crest(p); });
        Check(ramp && !ramp->wave && ramp->ports==original.ports,"grade moved the wing axis");
        for (const auto& f : original.frames) if (f.wing)
            Check(std::ranges::find(ramp->frames,f)!=ramp->frames.end(),"grade changed a wing");
        bool corner=false,shelf=false;
        for (const auto& f : ramp->frames) if (!f.wing) {
            const auto old=std::ranges::find(original.frames,f.offset,&RampFrame::offset);
            Check(old!=original.frames.end() || crest(f.offset),"grade expanded past the blocked toe");
            corner|=f.slope>4;
            shelf|=!f.slope && f.elevation==3;
        }
        Check(corner && (lanes==4 || shelf),"unbroken rows remained beside the crossing");
        ramp->upperLanding=high;
        ramp->lowerLanding=low;
        TrailGradeSpace space;
        space.preserveRampAccess=true;
        TrailGradeReport report;
        const auto solved=SolveTrailGrade(rules,*ramp,space,report);
        Check(solved && !report.changedVertices && solved->walk.size()==6,"lost the reserved two-lane grade");
        CheckGeometry(rules,*ramp,*solved);
    }
}

void CompactTurnSpacing(const CliffRules& rules)
{
    // 20261222-191801 / 0021, first turn. Neither arm has the length
    // needed for a lateral wave. The low outside of the bend is free.
    const CliffPort a{{112,193},0,1},b{{106,198},3,1};
    const auto start=a.cell+rules.Wing(a).center,end=b.cell+rules.Wing(b).center;
    auto original=GuidedRamp(rules,a,b,{start,{start.x,end.y},end},1);
    Check(original && TraceRampTread(rules,*original),"missing the compact 0021 turn");
    const std::array landings{Point{110,196},Point{115,196}};
    const auto toe=[](Point,int level) { return level==0; };
    constexpr std::uint32_t seed=3952158268u; // grade seed at (112,193)
    Check(!TerraceRamp(rules,*original,landings,{seed,0.},toe),"zero wave altered the turn");
    Check(!TerraceRamp(rules,*original,landings,{seed,1.},[](Point,int){return false;}),
        "expanded into a blocked bank");
    std::size_t previous=original->frames.size();
    for (const double wave : {.25,1.}) {
        const auto ramp=TerraceRamp(rules,*original,landings,{seed,wave},toe);
        Check(ramp && ramp->frames.size()>previous,"higher wave did not extend the short outside bank");
        previous=ramp->frames.size();
        Check(ramp->ports==original->ports && ramp->turn==90 && ramp->treadLine==original->treadLine,
            "moved a fixed end or the traced 2/3 contour");
        std::map<Point,const RampFrame*> frames;
        for (const auto& f : ramp->frames) {
            Check(frames.emplace(f.offset,&f).second,"overlapping turn");
            Check(std::ranges::find(landings,f.offset)==landings.end(),"covered a fixed landing");
        }
        for (const auto& f : original->frames) if (f.wing)
            Check(f==*frames.at(f.offset),"changed the compact wing");
        for (const auto& f : ramp->frames) if (!f.wing) for (int side=0;side<4;++side) {
            const auto edge=RampEdge(f.elevation,f.slope,side);
            const auto other=frames.find(f.offset+Direction[side]);
            if (other==frames.end())
                Check(edge==std::pair{0,0} || edge==std::pair{4,4},"exposed a shelf edge");
            else if (other->second->terrain!=15)
                Check(edge==RampEdge(other->second->elevation,other->second->slope,side^2),
                    "shelf cracked at a shared edge");
        }
    }
}

void OrdinarySlope(const CliffRules& rules)
{
    // No cliff, ramp template, fixed wings or four-level assumption.
    // A single low vertex on the second shelf interrupts the crossing.
    const auto z=[](int x,int y) {
        const int height[]{2,3,3,4,4,4,5};
        return height[y]-int(x==2 && y==4);
    };
    TrailSlope patch{{},{},2,5,{Point{1,-1},Point{1,6}}};
    for (int y=0;y<6;++y) for (int x=0;x<4;++x)
        patch.editable.push_back({{x,y},{z(x,y),z(x+1,y),z(x+1,y+1),z(x,y+1)}});
    TrailGradeSpace space;
    space.approach=[&](CliffPort port,int h) {
        return Across(port).cell==patch.preferredLandings[h==patch.high];
    };
    TrailGradeReport report;
    const auto solved=SolveTrailSurface(rules,patch,space,report);
    Check(solved && report.changedVertices==1 && report.changedCells==4 && report.flatParts==3,
        "ordinary slope did not preserve the original shelf");
    const auto ends=ReadTrailGrade(rules,solved->frames,2,5);
    for (int i=0;i<2;++i)
        Check(Across(ends[i]).cell==patch.preferredLandings[i],"ordinary slope lost its landing");
    patch.anchors={{{1,1},2},{{2,1},3}};
    Check(!SolveTrailSurface(rules,patch,space,report),"conflicting locked cross-section accepted");
    TrailSlope row{{{{0,0},{2,2,3,3}},{{1,0},{2,2,3,3}}},{},2,3,{Point{0,-1},Point{0,1}}};
    const auto single=SolveTrailSurface(rules,row,{},report);
    Check(single && single->passage.frames.size()==2 && single->walk.size()==3 &&
        single->clearance.size()==4 && report.landings==std::array{1,1},"a one-row grade needs two mouths");
    for (int i=0;i<2;++i) for (int x=0;x<2;++x) {
        const auto p=std::pair{Point{x,2*i-1},2+i};
        Check(std::ranges::count(single->clearance,p)==1,"lost one bank on a one-row grade");
    }
    std::cout<<"PASS single rising row with distinct lower and upper landings\n";
    std::cout<<"PASS wingless 2..5 surface, three shelves, one changed vertex, conflicting anchors rejected\n";
    // The only step occupies the first or last row. The two entrances
    // are offset, so both bends have to sit on the same end platform.
    for (bool turnAtTop : {false,true}) {
        TrailSlope shelf{{},{},2,3,{Point{2,6},Point{0,-1}}};
        const auto level=[&](int y) { return 2+int(turnAtTop ? y<6 : y==0); };
        for (int y=0;y<6;++y) for (int x=0;x<4;++x)
            shelf.editable.push_back({{x,y},{level(y),level(y),level(y+1),level(y+1)}});
        TrailGradeSpace land;
        land.approach=[&](CliffPort port,int h) {
            return Across(port).cell==shelf.preferredLandings[h==shelf.high];
        };
        const auto walk=SolveTrailSurface(rules,shelf,land,report);
        Check(walk && !report.changedVertices && report.bends==2,"missed offset one-level landing");
        const auto mouths=ReadTrailGrade(rules,walk->frames,2,3);
        for (int i=0;i<2;++i)
            Check(Across(mouths[i]).cell==shelf.preferredLandings[i],"changed offset landing");
        auto clipped=walk->frames;
        std::erase_if(clipped,[&](const auto& f){return f.offset.y==(turnAtTop ? 0 : 5);});
        bool rejected=false;
        try { ReadTrailGrade(rules,clipped,2,3); }
        catch (const std::runtime_error&) { rejected=true; }
        Check(rejected,"decoded a bend without an external landing row");
        land.landing=[](Point p,int) { return p!=Point{1,-1}; };
        Check(!SolveTrailSurface(rules,shelf,land,report),"ignored upper landing's second lane");
        land.landing={};
        shelf.editable.pop_back(); // remove (3,5), the outer half of the incoming row
        Check(!SolveTrailSurface(rules,shelf,land,report),"cut across a missing lower corner");
    }
    std::cout<<"PASS one-level slopes with both turns on the low or high shelf, incomplete mouths rejected\n";
}

void OpposedLandings(const CliffRules& rules)
{
    // A U-shaped sheet rises once along its base. Both public rows face
    // the opening. The first and last lane share a cell for gap=1, and
    // their flat landing shelves share an edge for gap=2.
    std::vector<RampFrame> wide;
    for (int gap : {3,2,1}) {
        const int right=3+gap;
        TrailSlope u{{},{},2,3,{Point{3,1},Point{right-1,1}}};
        for (int y=0;y<6;++y) for (int x=0;x<right+3;++x) {
            if (y<4 && x>=3 && x<right) continue;
            const int a=2+(x>=4),b=2+(x+1>=4);
            u.editable.push_back({{x,y},{a,b,b,a}});
        }
        TrailGradeSpace space;
        space.approach=[&](CliffPort p,int z) {
            return p.cell==(z==2 ? Point{2,1} : Point{right,1}) &&
                Across(p).cell==u.preferredLandings[z==3];
        };
        TrailGradeReport report;
        const auto grade=SolveTrailSurface(rules,u,space,report);
        Check(report.available==std::array{1,1},"opposed landing test lost an individual mouth");
        if (gap==3) {
            Check(grade && !report.changedVertices && report.bends==4 && grade->walk.size()==17,
                "lost separated landing shelves");
            wide=grade->frames;
            ReadTrailGrade(rules,wide,2,3);
            continue;
        }
        Check(!grade,"assigned different heights to the same landing vertex");
        // Rebuild the old physical counterexample independently of the
        // solver by removing one or two straight rows on the high shelf.
        auto narrow=wide;
        const int cut=3-gap;
        std::erase_if(narrow,[&](const auto& f){return f.offset.x>=4 && f.offset.x<4+cut;});
        for (auto& f : narrow) if (f.offset.x>=4+cut) f.offset.x-=cut;
        bool rejected=false;
        try { ReadTrailGrade(rules,narrow,2,3); }
        catch (const std::runtime_error& e) {
            rejected=std::string_view(e.what()).find("incompatible landing heights")!=std::string_view::npos;
        }
        Check(rejected,"decoded different heights at the same landing vertex");
    }
    std::cout<<"PASS opposed landing shelves reject shared cells and edges, keep a separate rising row\n";
}

void RejectDamage(const CliffRules& rules,const RampShape& shape)
{
    const auto reject=[&](Point at,auto change) {
        auto damaged=shape.frames;
        const auto it=std::ranges::find(damaged,at,&RampFrame::offset);
        Check(it!=damaged.end(),"missing test cell");
        change(damaged,it);
        try {
            ReadTrailGrade(rules,damaged,0,4);
        } catch (const std::runtime_error&) { return; }
        throw std::runtime_error("corrupt component passed independent readback");
    };
    reject({77,44},[](auto&,auto it){ it->subTile=0; });
    reject({76,46},[](auto&,auto it){ ++it->elevation; });
    reject({78,44},[](auto&,auto it){ ++it->elevation; });
    reject({76,42},[](auto& frames,auto it){ frames.erase(it); });
    std::cout<<"PASS rejected repeated sub-tile, raised platform, bad shoulder and missing diagonal\n";
}

void ShoreContact(const CliffRules& rules,const std::filesystem::path& file)
{
    // 174257/0009, seed 63395289. The staged ramp and native shore
    // each have four valid subframes. Only one pair touches diagonally.
    const MapDomain map(200,200);
    const auto size=map.Extent()*map.Extent();
    TerrainDraft fixed{};
    fixed.cells.resize(size);
    for (auto* mask : {&fixed.keyFrames,&fixed.clearLandings,&fixed.walkableFrames,
        &fixed.supportsShoreApron,&fixed.boundaryFrames}) mask->resize(size);
    std::ifstream rows(file);
    std::string kind;
    int contour,tile,sub;
    Point p{};
    std::vector<std::pair<Point,CliffFrame>> shore;
    std::vector<Point> trail;
    while (rows>>p.x>>p.y>>contour>>kind>>tile>>sub) {
        const auto tmp=rules.Surface(tile,sub);
        Check(tmp.terrain>=0 && !tmp.slope,"missing native shore fixture material");
        if (kind=="ramp") {
            const auto i=map.Index(p);
            fixed.cells[i]={tile,std::uint8_t(sub),0,0};
            fixed.keyFrames[i]=fixed.walkableFrames[i]=fixed.boundaryFrames[i]=true;
            trail.push_back(p);
        } else {
            const auto* shape=rules.DecodeShape(tile);
            Check(kind=="shore" && shape,"bad native shore frame");
            const auto f=std::ranges::find(shape->frames,sub,&CliffFrame::subTile);
            Check(f!=shape->frames.end() && !f->elevation,"bad shore sub-tile");
            shore.emplace_back(p,*f);
        }
    }
    Check(rows.eof() && trail.size()==4 && shore.size()==4,"incomplete shore contact fixture");
    for (const auto& [at,frame] : shore)
        Check(HasFlatApron(map,rules,fixed,at,0,frame)!=(at==Point{222,37}),"incorrect diagonal road/shore clearance");
    // The same footprint remains a boundary. Restoring an ordinary
    // flat shelf removes the road claim and leaves all four shores legal.
    for (auto cell : trail) fixed.cells[map.Index(cell)]={};
    for (const auto& [at,frame] : shore)
        Check(HasFlatApron(map,rules,fixed,at,0,frame),"ordinary ramp shelf was treated as a trail");
    std::cout<<"PASS 0009 (221,38) rejects the diagonal shore, accepts three neighbours and ordinary shelf\n";
}
}

int wmain(int argc,wchar_t** argv)
try {
    Check(argc==4,"expected theater ini, tile directory and fixtures");
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,false,{false,true});
    const std::filesystem::path fixtures=argv[3];
    TrailGradeReport report;
    for (int face=0;face<4;++face) {
        const auto& slope=rules.Ramps(face).at(2);
        const auto result=SolveTrailGrade(rules,slope,{},report);
        Check(result.has_value() && !report.changedVertices,"lost a two-lane slope");
        CheckGeometry(rules,slope,*result);
        Check(!SolveTrailGrade(rules,rules.Ramps(face).at(1),{},report),"one lane cannot own two subcells");
        CoordinatedAccess(rules,face);
        ShiftedRows(rules,face);
        LocalGradeSpacing(rules,face);
    }
    std::cout<<"PASS four native axes and narrow counterexamples\n";
    std::cout<<"PASS two crossing lanes with four lateral steps in both directions\n";
    std::cout<<"PASS independent road rows and equal-cost alternate walks on four coordinated ramps\n";
    std::cout<<"PASS local crest breaks on four and eight lanes with a blocked toe and two trail lanes\n";
    CompactTurnSpacing(rules);
    std::cout<<"PASS 0021 compact turn, increasing outer shelf depth with fixed axis, wings and landings\n";
    OrdinarySlope(rules);
    OpposedLandings(rules);
    ShoreContact(rules,fixtures/"TrailShore0009.tsv");
    const auto example=Frozen(rules,fixtures/"TrailGradeExample.tsv",{83,41},{69,45},{76,48},{74,38});
    TrailGradeSpace space;
    space.approach=[&](CliffPort port,int z) {
        return Across(port).cell==(z ? example.upperLanding : example.lowerLanding);
    };
    const auto mixed=SolveTrailGrade(rules,example,space,report);
    Check(mixed.has_value(),"missed the teaching-map grade");
    CheckGeometry(rules,example,*mixed);
    Check(!report.changedVertices && report.bends==2 && report.flatParts==4 &&
        mixed->passage->frames.size()==20 && mixed->walk.size()==13,"lost a platform, turn or diagonal contact");
    std::cout<<"PASS example (76,44), four rising rows, two bends, 12 walk steps\n";
    RejectDamage(rules,*mixed);
    space.landing=[](Point p,int) { return p!=Point{77,48}; };
    Check(!SolveTrailGrade(rules,example,space,report),"blocked outer landing was ignored");
    const auto wide=Frozen(rules,fixtures/"TrailGrade0003.tsv",{177,96},{163,98},{167,100},{166,95});
    const auto solved=SolveTrailGrade(rules,wide,{},report);
    Check(solved.has_value(),"missed frozen 0003 wide tread");
    CheckGeometry(rules,wide,*solved);
    Check(report.changedVertices && report.flatParts,"did not reshape the 0003 slope");
    std::cout<<"PASS 0003 (170,99), low="<<solved->lowerLanding.x<<','<<solved->lowerLanding.y
        <<" upper="<<solved->upperLanding.x<<','<<solved->upperLanding.y<<" flat="<<report.flatParts
        <<" changed="<<report.changedVertices<<" vertices, "<<report.changedCells<<" cells\n";
    return 0;
} catch (const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
