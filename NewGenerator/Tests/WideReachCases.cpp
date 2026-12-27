// Reconstruct two playable banks separated by a wide reach. Check the
// final land and the actual three lanes, independently of station ranking.
#include "BankLinks.cpp"
#include <iostream>
using namespace NewGenerator;
namespace {
void Require(bool ok,const char* what)
{
    if (!ok) throw std::logic_error(what);
}

void Wide(int width,bool vertical,int shear,int offset,bool symmetric,bool join)
{
    const int extent=186;
    HeightField field(extent,extent);
    if (symmetric) field.symmetry={MapSymmetry::Transform::Center,2,2*extent,{extent,extent}};
    std::vector<RegionSpan> river;
    for (int y=1;y<field.Extent();++y) {
        const auto [first,last]=field.AxisRange(y);
        int start=-1;
        for (int x=first;x<=last;++x) {
            const int t=(vertical ? y : x)-extent;
            const int s=(vertical ? x : y)-extent-offset-shear*(t/5);
            const bool wet=s>-(width/2) && s<width-width/2;
            if (wet && start<0) start=x;
            if (!wet && start>=0) {river.push_back({y,start,x});start=-1;}
        }
        if (start>=0) river.push_back({y,start,last+1});
    }
    std::vector<ContactPlanner::Face> faces{{OutlineRegionSpans(river,false),-1}};
    std::vector<RegionSpan> held;
    const auto spans=PlanMainlandLandings(field,faces,held,{},join);
    const auto& rims=faces.front().rims;
    if (!join) {
        Require(spans.empty() && rims.size()==1,"unrequested crossing");
        return;
    }
    Require(spans.size()>=3 && rims.size()>=3,"missing relay chain");
    const CurveRegionValues water(field.Extent(),std::array{CurveRegionSource{1,rims}});
    const auto dry=[&](Point p){return field.InsideLocalSize(p,0) && !water[field.Index(p)];};
    std::set<Point> reached;
    std::vector<Point> queue;
    const auto first=vertical ? Point{extent-133,extent} : Point{extent,extent-133};
    const auto last=Point{2*extent,2*extent}-first;
    const auto add=[&](Point p){if (dry(p) && reached.insert(p).second) queue.push_back(p);};
    std::map<Point,std::vector<Point>> arcs;
    for (const auto& axis:spans) {
        const BridgeSpan shot{axis.a,axis.b,0,false,false};
        Require(shot.Length()==axis.length && axis.length<=SingleWaterGap,"long deck");
        for (int lane=-1;lane<=1;++lane) {
            for (int d=0;d<=BankApproach::Apron;++d) {
                Require(dry(shot.At(-d,lane)),"first apron");
                Require(dry(shot.At(axis.length+d,lane)),"second apron");
            }
            const auto a=shot.At(0,lane),b=shot.At(shot.Length(),lane);
            arcs[a].push_back(b);
            arcs[b].push_back(a);
        }
        if (symmetric) {
            const auto a=field.symmetry.Map(axis.a),b=field.symmetry.Map(axis.b);
            Require(std::ranges::any_of(spans,[&](const auto& link) {
                return link.a==b && link.b==a;
            }),"asymmetric chain");
        }
    }
    add(first);
    for (std::size_t i=0;i<queue.size();++i) {
        const auto p=queue[i];
        for (auto d:Direction) add(p+d);
        if (auto it=arcs.find(p);it!=arcs.end()) for (auto q:it->second) add(q);
    }
    Require(reached.contains(last),"broken crossing");
}
}

int main()
{
    int passed=0,failed=0;
    for (int length=117;length<512;++length) for (bool exchanged:{false,true}) {
        const auto locations=RelayStations(length,exchanged);
        int count=0;
        for (int n=1;n<20;++n) {
            if (exchanged && length%2 && n%2) continue;
            const int water=length-2*n*(BankRelay::Radius-1);
            if (water>=(n+1)*(2*ShoreClearance+1) && water<=(n+1)*SingleWaterGap) {count=n;break;}
        }
        Require(int(locations.size())==count,"station count");
        int prev=0;
        for (int j=0;j<count;++j) {
            const int distance=locations[j]-BankRelay::Radius+1-prev;
            Require(distance>=2*ShoreClearance+1 && distance<=SingleWaterGap,"station interval");
            if (exchanged) Require(locations[j]+locations[count-1-j]==length,"reverse image");
            prev=locations[j]+BankRelay::Radius-1;
        }
        if (count) Require(length-prev>=2*ShoreClearance+1 && length-prev<=SingleWaterGap,"final interval");
    }
    std::cout<<"station limits 790 passed\n";
    for (int width:{122,123,132,135,140,143,158,167,174,185,188,193,204,209,210})
        for (bool vertical:{false,true}) for (int shear:{-1,0,1})
        for (int offset:{-9,0,13}) for (bool join:{false,true}) {
            if (!offset && width%2) continue;
            try { Wide(width,vertical,shear,offset,offset==0,join);++passed; }
            catch (const std::exception& e) {
                if (++failed<=8) std::cerr<<width<<" "<<vertical<<" "<<shear<<" "<<offset<<" "<<join<<" "<<e.what()<<"\n";
            }
        }
    std::cout<<"wide reaches "<<passed<<" passed, "<<failed<<" failed\n";
    return failed!=0;
}
