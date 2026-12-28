// One area sector touches the near side of the diamond at exactly one
// station. Its opposite is one row short. A real open frontage is a control.
#include "FrameContacts.h"
#include "ContourEdit.h"
#include <iostream>
#include <stdexcept>

using namespace NewGenerator;

namespace {
void Frame(int width,int height,int offset,int angle,int reach,bool nested)
{
    HeightField map(width,height);
    const int sum=width+height;
    const auto a=Direction[angle],b=Direction[(angle+1)%4],side=a-b;
    const auto local=[&](int i,int j){return Point{a.x*i+b.x*j,a.y*i+b.y*j};};
    auto at=Point{sum/2,sum/2}+local(offset,-offset);
    while (map.Contains(at-a-b)) at=at-a-b;
    if (map.Contains(at-a)) at=at-a;
    if (map.Contains(at-b)) at=at-b;
    if (!map.Contains(at) || map.Contains(at-a) || map.Contains(at-b)) throw std::logic_error("bad corner");
    std::set<Point> top;
    for (int i=-reach;i<=14;++i) for (int j=-reach;j<=14;++j) {
        auto p=at+local(i,j);
        if (map.Contains(p)) top.insert(p);
    }
    const auto initial=top.size();
    for (auto p:TangentFrameTips(map,[&](Point q){return top.contains(q);},nested)) top.erase(p);
    std::vector<RegionSpan> spans;
    for (auto p:top) spans.push_back({p.y,p.x,p.x+1});
    const auto rings=OutlineRegionSpans(UnionRegionSpans(std::move(spans)),true);
    if (rings.size()!=1) throw std::runtime_error("split shelf");
    const auto arcs=ClipContourToMap(map,rings.front());
    CurveFootprints seams;
    ExposeBoundaryContacts(map,arcs,{}, {},seams);
    if (!reach && !seams.empty()) throw std::runtime_error("clearance reopens the tip");
    if (arcs.size()!=1 || arcs.front().closed!=(reach==0) || top.size()+(reach ? 0 : 3)!=initial ||
        (reach && !top.contains(at+side))) throw std::runtime_error("unpaired frame contact");
}

// Open bow clipped at both ends. The extra stair on the final
// shoulder used to cause a split even with both planes out of play.
bool Bow(int turn,int offset,int length,int z,bool occupied)
{
    HeightField map(130,130);
    const int left=(turn+1)%4,right=(turn+2)%4;
    const Point a=Direction[left],b=Direction[right];
    auto p=map.symmetry.center+Point{offset*(a.x-b.x),offset*(a.y-b.y)};
    while (map.Contains(p-a-b)) p=p-a-b;
    if (map.Contains(p-a)) p=p-a;
    if (map.Contains(p-b)) p=p-b;
    std::vector<RimEdge> edges;
    for (int i=0;i<length;++i) {edges.push_back({p,left});p=p+b;}
    p=p-b;
    for (int i=0;i<length;++i) {edges.push_back({p,right});p=p-a;}
    p=p+b;
    edges.push_back({p,left});edges.push_back({p,right});
    const bool visible=std::ranges::any_of(edges,[&](RimEdge e) {
        return map.InsideLocalSize(e.high,z+4) || map.InsideLocalSize(e.Low(),z);
    });
    const std::array rims{Contour{z,false,edges}};
    std::vector<bool> locked(map.Extent()*map.Extent());
    if (occupied) locked[map.Index(edges[length].high)]=true;
    CurveFootprints seams;
    ExposeBoundaryContacts(map,rims,locked,{},seams);
    const bool outside=!map.InsideLocalSize(p,z+4);
    if (seams.empty()==(outside && (visible || occupied))) throw std::runtime_error("wrong contact on bow");
    return !visible;
}

// Action images of a notch terminate on different sides of the map
// vertex. Their interior shoulders can differ, the openings cannot.
void Corner(MapSymmetry::Transform transform,int side,int overhang,bool split)
{
    using T=MapSymmetry::Transform;
    HeightField map(100,100);
    map.symmetry={transform,transform==T::Rotate ? 4 : 2,200,{100,100}};
    const MapSymmetry angles{T::Rotate,4,200,{100,100}};
    const auto& action=map.symmetry;
    const auto point=[&](int x,int y,int k){return action.Map(angles.Map({100+x,y},side),k);};
    std::set<Point> high;
    for (int k=0;k<action.order;++k) for (int y=0;y<22;++y)
        for (int x=-22;x<((k && split) ? overhang : -overhang);++x) {
            const auto p=point(x,y,k);
            if (map.Contains(p)) high.insert(p);
        }
    const auto original=high;
    for (auto p:TangentFrameTips(map,[&](Point q){return high.contains(q);})) high.erase(p);
    if (!split && high!=original) throw std::runtime_error("moved aligned corner");
    for (int k=0;k<action.order;++k) {
        if (high.contains(point(0,3,k))) throw std::runtime_error("opening passed corner");
        if (!high.contains(point(-10,15,k))) throw std::runtime_error("lost shoulder");
    }
}

// A tangent spur retreats at the short edge. The longer edge has an
// extra row with no direct peer; it must not retain a second opening.
void Notch(int turn,int step,int depth)
{
    using T=MapSymmetry::Transform;
    HeightField map(100,100);
    const MapSymmetry angles{T::Rotate,4,200,{100,100}};
    map.symmetry=angles;
    std::set<Point> high;
    for (int k=0;k<4;++k) for (int y=0;y<=24;++y) for (int x=-24;x<=24;++x) {
        const auto p=angles.Map({100+x,y},turn+k);
        if (!map.Contains(p)) continue;
        const bool longSide=p.x+p.y>=200;
        const bool cap=y<depth && longSide;
        const bool spike=x==step && y==step+1;
        if (cap || spike || y>=20 || x<std::min(y-1,2*y-step-2)) high.insert(p);
    }
    for (auto p:TangentFrameTips(map,[&](Point q){return high.contains(q);})) high.erase(p);
    std::vector<RegionSpan> rows;
    for (auto p:high) rows.push_back({p.y,p.x,p.x+1});
    for (const auto& ring:OutlineRegionSpans(UnionRegionSpans(std::move(rows)),true)) {
        const auto arcs=ClipContourToMap(map,ring);
        if (arcs.size()!=2) throw std::runtime_error("split corner opening");
    }
}

void Vertex(int side,int offset,bool gap,bool paired)
{
    HeightField map(120,104);
    if (paired) {
        map.symmetry.order=2;
        map.symmetry.transform=MapSymmetry::Transform::Center;
    }
    const auto a=Direction[side],b=Direction[(side+1)%4],t=a-b;
    auto p=map.symmetry.center+Point{offset*t.x,offset*t.y};
    while (map.Contains(p-a-b)) p=p-a-b;
    if (!map.Contains(p-a)) p=p+a;
    if (!map.Contains(p-b)) p=p+b;
    if (map.Contains(p-a-b) || !map.Contains(p-a) || !map.Contains(p-b)) throw std::logic_error("vertex");
    std::set<Point> high;
    for (int k=0;k<map.symmetry.order;++k)
        for (int i=-15;i<=15;++i) for (int j=-15;j<=15;++j) {
            const auto q=map.symmetry.Map(p+Point{i*a.x+j*b.x,i*a.y+j*b.y},k);
            if (map.Contains(q) && std::abs(i-j)>(gap ? 2 : 0)) high.insert(q);
        }
    const auto old=high;
    for (auto cut:TangentFrameTips(map,[&](Point q){return high.contains(q);})) high.erase(cut);
    if (gap && high!=old) throw std::runtime_error("moved separated ends");
    if (!gap && high.contains(p-a) && high.contains(p-b)) throw std::runtime_error("shared exterior vertex");
    if (!high.contains(p+a+a+a) || !high.contains(p+b+b+b)) throw std::runtime_error("lost wide sides");
}

// The hidden skirt of a shelf can connect two lobes for the outline
// while leaving a gap exactly at the edge of the playable diamond.
void Skirt(int turn,int offset,int length,int condition,bool paired,int setback=0,int lip=8,int level=4,bool footing=false)
{
    HeightField map(120,104);
    if (paired) {
        map.symmetry.transform=MapSymmetry::Transform::Center;
        map.symmetry.order=2;
    }
    const auto a=Direction[turn],b=Direction[(turn+1)%4],t=a-b;
    auto center=map.symmetry.center+Point{t.x*offset,t.y*offset};
    const auto live=[&](Point p) {return map.InsideLocalSize(p,level);};
    while (live(center-a-b)) center=center-a-b;
    if (live(center-a)) center=center-a;
    if (!live(center) || live(center-a) || live(center-b)) throw std::logic_error("skirt frame");
    std::set<Point> high,blocked,required;
    const auto image=[&](std::set<Point>& cells,Point p) {
        cells.insert(p);
        if (paired) cells.insert(map.symmetry.Map(p));
    };
    for (int j=-length-9;j<=length+9;++j) {
        const auto q=center+Point{t.x*j,t.y*j};
        const bool mouth=std::abs(j)<=length;
        for (int k=-setback-2;k<MinimumPlateauSection+2;++k) {
            const int steps=(k-(k&1))/2;
            const auto p=q+Point{(a.x+b.x)*steps,(a.y+b.y)*steps}+((k&1) ? a : Point{});
            if ((mouth && ((condition!=1 && k < -setback) || (condition==2 && k<2))) ||
                (!mouth && (j>length || k<lip))) image(high,p);
            if (mouth && k>=-setback && k<MinimumPlateauSection) image(required,p);
        }
    }
    if (condition==3) blocked.insert(paired ? map.symmetry.Map(center+a) : center+a);
    const auto added=PlayableFrameSkirts(map,map.symmetry,level,[&](Point p){return high.contains(p);},
        [&](Point p){return map.Contains(p) && !blocked.contains(p);});
    const std::set<Point> actual(added.begin(),added.end());
    if (condition ? !actual.empty() : actual!=required)
        throw std::runtime_error("skirt gap, forbidden growth or unmatched image");
    if (footing) {
        // Build the original parent by dilating only the two existing
        // shoulders and their hidden strip. The new section is absent.
        std::set<Point> base,expected;
        const auto square=[&](Point at,std::set<Point>& out) {
            for (int y=-MinimumPlateauSection;y<=MinimumPlateauSection;++y)
                for (int x=-MinimumPlateauSection;x<=MinimumPlateauSection;++x)
                    out.insert(at+Point{x,y});
        };
        for (auto p:high) square(p,base);
        if (!condition) for (auto p:required) square(p,expected);
        for (auto p:base) expected.erase(p);
        if (!condition && expected.empty()) throw std::logic_error("parent already present");
        const auto foot=center+Point{8*(a.x+b.x),8*(a.y+b.y)};
        const auto veto=paired ? map.symmetry.Map(foot) : foot;
        if (condition==3 && base.contains(veto)) throw std::logic_error("veto buried in parent");
        const auto footings=FrameSkirtFootings(map,map.symmetry,level,
            [&](Point p){return high.contains(p);},[&](Point p){return base.contains(p);},
            [&](Point p){return condition!=3 || p!=veto;});
        if (std::set<Point>(footings.begin(),footings.end())!=expected)
            throw std::runtime_error("partial support, reservation or incorrect parent inset");
    }
}

// The long diagonal has one spare physical row. Vary the
// corresponding exposed frontage and break its continuity, support
// or symmetry to verify that the whole proposal is conditional.
bool Front(int width,int order,int shift,int count,int control)
{
    const HeightField map(width,width);
    const MapSymmetry action{order==4 ? MapSymmetry::Transform::Rotate : MapSymmetry::Transform::Center,
        order,2*width,{width,width}};
    const int x=width*5/4+shift;
    const Point first{x,3*width-x};
    std::set<Point> high,expected;
    for (int k=0;k<order;++k) for (int j=0;j<count;++j) {
        const auto p=first+Point{j,-j};
        for (auto d:{Point{0,-1},Point{-1,0}}) {
            const auto q=action.Map(p+d,k);
            if (!map.Contains(q)) throw std::logic_error("off-map control");
            high.insert(q);
        }
        expected.insert(p);
    }
    const auto middle=first+Point{count/2,-count/2};
    if (control==1) high.erase(action.Map(middle+Point{0,-1},1));
    if (control==3) high.erase(first+Point{-1,0});
    const auto occupied=[&](Point p){return high.contains(p);};
    const auto free=[&](Point p){return control!=2 || p!=middle;};
    auto result=CompleteFrameFronts(map,action,4,occupied,free);
    if (control==1 || control==2 || count+1<MinimumPlateauSection) expected.clear();
    if (control==3) {
        expected.erase(first);
        if (count<MinimumPlateauSection) expected.clear();
    }
    if (std::set<Point>(result.begin(),result.end())!=expected)
        throw std::runtime_error("unexpected extended frontage");
    high.insert(result.begin(),result.end());
    if (!result.empty() && !CompleteFrameFronts(map,action,4,occupied,free).empty())
        throw std::runtime_error("secondary extension");
    return !result.empty();
}

// Quotient by reversal before testing. Each word is the occupancy
// of an outer frontage with independently known inward support.
// A split lip has a full section even if none of its holes does.
bool SplitFront(int order,const std::string& lip,int control)
{
    constexpr int width=140;
    const HeightField map(width,width);
    const MapSymmetry action{order==4 ? MapSymmetry::Transform::Rotate : MapSymmetry::Transform::Center,
        order,2*width,{width,width}};
    const auto at=[&](int j){return Point{168+j,252-j};};
    std::set<Point> high,missing;
    const int first=int(lip.find('.'));
    const auto stop=lip.find('#',first);
    for (int j=0;j<int(lip.size());++j) {
        if (lip[j]=='#') high.insert(at(j));
        else if (control==0 || j>=int(stop)) missing.insert(at(j));
        for (int k=0;k<order;++k) for (auto d:{Point{-1,0},Point{0,-1}})
            high.insert(action.Map(at(j)+d,k));
    }
    const auto occupied=[&](Point p){return high.contains(p);};
    const auto free=[&](Point p){return control!=1 || p!=at(first);};
    const auto result=CompleteFrameFronts(map,action,8,occupied,free);
    if (std::set<Point>(result.begin(),result.end())!=missing || result.size()!=missing.size()) return false;
    high.insert(result.begin(),result.end());
    return CompleteFrameFronts(map,action,8,occupied,free).empty();
}

int SplitFronts()
{
    int bad=0;
    for (int gaps:{1,2,3,4}) {
        int count=0,passed=0,reserved=0,paired=0;
        for (int n=MinimumPlateauSection-1;n<=10;++n) for (int bits=1;bits<(1<<(n-2));++bits) {
            std::string lip(n,'#');
            for (int j=0;j<n-2;++j) if (bits&(1<<j)) lip[j+1]='.';
            if (lip>std::string(lip.rbegin(),lip.rend())) continue;
            int islands=0;
            for (int j=1;j<n;++j) islands+=lip[j]=='#' && lip[j-1]=='.';
            if (islands!=gaps) continue;
            ++count;
            passed+=SplitFront(2,lip,0);
            reserved+=SplitFront(2,lip,1);
            paired+=SplitFront(4,lip,0) && SplitFront(4,lip,1);
        }
        bad+=3*count-passed-reserved-paired;
        std::cout<<"split front gaps "<<gaps<<" patterns "<<count<<" joined "<<passed
            <<" keep reservation "<<reserved<<" quarter-turn pair "<<paired<<"\n";
    }
    return bad;
}

// Shallow prongs split one continuous upper shelf on the short side
// of the diamond. Test the rotation in both orders and keep broad lips,
// a matching extension, and an incomplete inward ledge as controls.
bool TangentRun(int width,int order,int shift,int stations,int control)
{
    HeightField map(width,width);
    const MapSymmetry action{order==4 ? MapSymmetry::Transform::Rotate : MapSymmetry::Transform::Center,
        order,2*width,{width,width}};
    const Point tip{width*3/4+shift,width/4+1-shift};
    std::set<Point> top,expected;
    for (int k=0;k<order;++k) for (int i=0;i<stations;++i) {
        const auto p=tip+Point{i,-i};
        for (int d=0;d<=10;++d) for (int t=0;t<=d;++t) {
            const Point q=action.Map(p+Point{t,d-t},k);
            top.insert(q);
            if (d<2) expected.insert(q);
        }
        if (control==1) for (auto direction:{Point{1,0},Point{0,1}}) {
            auto q=action.Map(p-direction,k);
            if (map.Contains(q)) top.insert(q);
        }
    }
    if (control==2) top.erase(action.Map(tip+Point{0,2},1));
    const auto high=[&](Point p){return top.contains(p);};
    const auto cut=UnevenFrameContacts(map,action,high);
    if (control || stations>=MinimumPlateauSection) expected.clear();
    if (std::set<Point>(cut.begin(),cut.end())!=expected)
        throw std::runtime_error("wrong angular contact");
    for (auto p:cut) top.erase(p);
    if (!UnevenFrameContacts(map,action,high).empty()) throw std::runtime_error("new secondary contact");
    return !cut.empty();
}

// The long diagonal includes one additional row. A tiny second lip
// reaches its parent only along that row. Neither a playable component
// nor a matched set of four isolated tips is eligible for removal.
int Detached(int width,int offset,int low,int depth,bool extended,bool land)
{
    HeightField map(width,width);
    const MapSymmetry turn{MapSymmetry::Transform::Rotate,4,2*width,{width,width}};
    std::set<Point> high;
    for (int k=0;k<4;++k) for (int i=-2;i<=12;++i)
        for (int j=extended ? -1 : 0;j<=(i>=8 || land ? 24 : depth);++j) {
            if (j>=0 && i>2 && i<8) continue;
            high.insert(turn.Map({width+offset+i,offset+i+1+j},k));
        }
    const auto actual=DetachedFrameTips(map,turn,[&](Point p){return high.contains(p);},low);
    std::set<Point> expected;
    if (extended && !land) for (int k=0;k<4;++k) {
        // Each short side has exactly one rectangular detached patch.
        // The far row links it to the 24-deep ramp on the long side.
        if (map.Contains(turn.Map({width+offset,offset},k))) continue;
        std::set<Point> lip;
        bool visible=false;
        for (int i=-2;i<=2;++i) for (int j=0;j<=depth;++j) {
            const auto p=turn.Map({width+offset+i,offset+i+1+j},k);
            lip.insert(p);
            visible|=map.InsideLocalSize(p,low) || map.InsideLocalSize(p,low+4);
            for (auto d:Direction) visible|=map.InsideLocalSize(p+d,low);
        }
        if (!visible) expected.insert(lip.begin(),lip.end());
    }
    if (std::set<Point>(actual.begin(),actual.end())!=expected)
        throw std::runtime_error("lost a live frame landing or left a detached tip");
    return !actual.empty();
}
}

int main()
{
    int trimmed=0,controls=0;
    for (int n:{96,140,200}) for (int offset:{24,31,40}) for (int z:{0,4,8})
        for (int depth:{1,3,5,7,10}) for (bool extended:{false,true}) for (bool land:{false,true}) {
            if (Detached(n,offset,z,depth,extended,land)) ++trimmed; else ++controls;
        }
    if (!trimmed || !controls) return 1;
    std::cout<<"detached tips "<<trimmed<<" trimmed, "<<controls<<" controls\n";
    int passed=0,missed=0;
    for (int width:{96,121}) for (int height:{92,111}) for (int offset:{-12,0,13})
        for (int angle=0;angle<4;++angle) for (int reach:{0,3,8}) for (bool nested:{false,true}) {
            try {Frame(width,height,offset,angle,reach,nested);++passed;}
            catch (const std::exception& e) {
                ++missed;
                std::cout<<"FAIL frame "<<width<<"x"<<height<<" offset "<<offset<<" turn "<<angle
                    <<" reach "<<reach<<" "<<e.what()<<"\n";
            }
        }
    std::cout<<"frame variants "<<passed<<" passed, "<<missed<<" failed\n";
    int bowls=0,exterior=0;
    for (int turn=0;turn<4;++turn) for (int offset:{-27,-3,14,26})
        for (int length:{3,4,5,6,10,14,20}) for (int z:{0,4,8}) for (bool occupied:{false,true}) {
            try {exterior+=Bow(turn,offset,length,z,occupied);++bowls;}
            catch (const std::exception& e) {
                std::cout<<"FAIL bow "<<turn<<" "<<offset<<" "<<length<<" "<<z<<" "<<occupied<<" "<<e.what()<<"\n";
                return 1;
            }
        }
    if (!exterior || exterior==bowls) return 1;
    std::cout<<"frame bows "<<bowls<<" including "<<exterior<<" fully exterior\n";
    int skirts=0,wrong=0;
    for (int angle=0;angle<4;++angle) for (int offset:{-11,0,13}) for (int width:{1,4,9})
        for (int condition=0;condition<4;++condition) for (bool paired:{false,true}) {
            try {Skirt(angle,offset,width,condition,paired);++skirts;}
            catch (const std::exception& e) {
                if (++wrong<=4) std::cout<<"FAIL skirt "<<angle<<" "<<offset<<" "<<width
                    <<" "<<condition<<" "<<paired<<" "<<e.what()<<"\n";
            }
        }
    for (int side=0;side<4;++side) for (int half:{1,4,9}) for (int setback:{2,4})
        for (int lip:{2,4,8}) for (int condition=0;condition<4;++condition) for (bool paired:{false,true}) {
            try { Skirt(side,5,half,condition,paired,setback,lip); ++skirts; }
            catch (const std::exception& e) {
                if (++wrong<=4) std::cout<<"FAIL recessed frame "<<side<<" "<<setback<<" "<<lip<<" "
                    <<condition<<" "<<paired<<" "<<e.what()<<'\n';
            }
        }
    int nested=0;
    for (int side:{0,1,2}) for (int z:{8,12}) for (int half:{8,13,21})
        for (int condition:{0,1,3}) for (bool paired:{false,true}) {
            const int reach=side==1 ? 12 : 4;
            try { Skirt(side,3,half,condition,paired,reach,8,z,true); ++nested; }
            catch (const std::exception& e) {
                if (++wrong<=6) std::cout<<"FAIL upper frame "<<side<<" "<<z<<" "<<half<<" "
                    <<condition<<" "<<paired<<" "<<e.what()<<'\n';
            }
        }
    std::cout<<"upper frame and supporting shelf "<<nested<<" passed\n";
    std::cout<<"skirt variants "<<skirts<<" passed, "<<wrong<<" failed\n";
    using T=MapSymmetry::Transform;
    int corners=0,vertices=0,bad=0;
    for (int side=0;side<4;++side) for (bool split:{false,true}) {
        for (auto action:{T::Center,T::Rotate,T::MirrorXY,T::MirrorSum}) for (int shift:{1,3,7})
            try {Corner(action,side,shift,split); ++corners;}
            catch (const std::exception& e) {
                if (++bad<=4) std::cout<<"FAIL corner "<<side<<" "<<shift<<" "<<e.what()<<"\n";
            }
        for (int offset:{-21,0,18}) for (bool paired:{false,true})
            try {Vertex(side,offset,split,paired); ++vertices;}
            catch (const std::exception& e) {
                if (++bad<=4) std::cout<<"FAIL vertex "<<side<<" "<<offset<<" "<<e.what()<<"\n";
            }
    }
    bad+=SplitFronts();
    int extended=0,unchanged=0;
    for (int width:{96,120,188}) for (int order:{2,4}) for (int shift:{-6,0,4})
        for (int length=3;length<=10;++length) for (int control=0;control<4;++control) {
            try { if (Front(width,order,shift,length,control)) ++extended; else ++unchanged; }
            catch (const std::exception& e) {
                if (++bad<=4) std::cout<<"FAIL front "<<width<<" "<<order<<" "<<shift<<" "<<length
                    <<" "<<control<<" "<<e.what()<<"\n";
            }
        }
    std::cout<<"frame fronts "<<extended<<" extended "<<unchanged<<" controls\n";
    int cut=0,kept=0;
    for (int width:{96,120,188}) for (int order:{2,4}) for (int offset:{-8,0,5})
        for (int run=1;run<=MinimumPlateauSection+1;++run) for (int control:{0,1,2}) {
            try { if (TangentRun(width,order,offset,run,control)) ++cut; else ++kept; }
            catch (const std::exception& e) {
                if (++bad<=4) std::cout<<"FAIL frame run "<<width<<" "<<order<<" "<<offset<<" "<<run
                    <<" "<<control<<" "<<e.what()<<"\n";
            }
        }
    std::cout<<"frame runs "<<cut<<" trimmed "<<kept<<" controls\n";
    int notches=0;
    for (int turn=0;turn<4;++turn) for (int step:{4,5,6,7}) for (int depth:{9,11})
        try { Notch(turn,step,depth); ++notches; }
        catch (const std::exception& e) {
            if (++bad<=4) std::cout<<"FAIL notch "<<turn<<" "<<step<<" "<<e.what()<<"\n";
        }
    std::cout<<"frame notches "<<notches<<" passed\n";
    std::cout<<"frame corners "<<corners<<" vertices "<<vertices<<" failed "<<bad<<"\n";
    return missed!=0 || wrong!=0 || bad!=0;
}
