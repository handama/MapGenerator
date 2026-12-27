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

// Both narrows connect the same two mainlands. A tree of individual
// sites takes only one, even though neither site can be built alone.
void Paired(int width,int distance,int drift,bool vertical,bool join)
{
    constexpr int half=120;
    HeightField field(half,half);
    field.symmetry={MapSymmetry::Transform::Center,2,half*2,{half,half}};
    std::vector<RegionSpan> river;
    for (int y=1;y<field.Extent();++y) {
        const auto [first,last]=field.AxisRange(y);
        int begin=-1;
        for (int x=first;x<=last;++x) {
            const int t=(vertical ? y : x)-half;
            const int across=(vertical ? x : y)-half-drift*(t/13);
            const int delta=std::clamp(std::abs(std::abs(t)-distance)-5,0,18);
            const int gap=width+2*delta;
            // The two endpoints of an odd span are exchanged by a half-turn.
            const bool wet=2*std::abs(across)<gap-1 ||
                (gap%2 && t && 2*across==(t>0 ? 1 : -1)*(gap-1));
            if (wet && begin<0) begin=x;
            if (!wet && begin>=0) { river.push_back({y,begin,x});begin=-1; }
        }
        if (begin>=0) river.push_back({y,begin,last+1});
    }
    std::vector<ContactPlanner::Face> faces{{OutlineRegionSpans(river,false),-1}};
    std::vector<RegionSpan> held;
    const auto spans=PlanMainlandLandings(field,faces,held,{},join);
    Require(spans.size()==(join ? 2u : 0u),"incomplete pair");
    if (!join) {Require(held.empty(),"unrequested cap");return;}
    const auto& a=spans.front();
    const auto& b=spans.back();
    Require(a.a==field.symmetry.Map(b.b) && a.b==field.symmetry.Map(b.a),"asymmetric cap");
    const CurveRegionValues water(field.Extent(),std::array{CurveRegionSource{1,faces.front().rims}});
    for (const auto& site:spans) {
        const BridgeSpan shot{site.a,site.b,0,false,false};
        Require(shot.Length()==site.length && site.length<=SingleWaterGap,"excess water");
        for (int lane=-1;lane<=1;++lane) {
            for (int d=-BankApproach::Apron;d<=site.length+BankApproach::Apron;++d) {
                const auto p=shot.At(d,lane);
                Require(field.InsideLocalSize(p,0),"approach outside LocalSize");
                Require(bool(water[field.Index(p)])==(d>0 && d<site.length),"broken lane");
            }
        }
    }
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

// Two islands approach a surveyed crossing from opposite sides. A
// centre that slides inward sees a monotonically smaller clearance.
// If even the first possible pair collides, no symmetric chain fits.
void PinchedChannels()
{
    constexpr int n=124,half=56;
    constexpr int low=BankRelay::Radius-1+2*ShoreClearance+1;
    constexpr int guard=BankRelay::Radius+ShoreClearance;
    int joined=0,separate=0,shifted=0;
    for (bool vertical:{false,true}) for (int start:{32,34,36,38,40,42,44,46})
        for (int height:{11,12,13,14,15,16,17}) {
            HeightField field(n,n);
            field.symmetry={MapSymmetry::Transform::Center,2,2*n,{n,n}};
            const auto at=[&](int x,int y) {
                return vertical ? Point{n+y,n+x-half} : Point{n+x-half,n+y};
            };
            std::vector<RegionSpan> river;
            for (int i=1;i<2*half;++i) for (int j=-35;j<=35;++j) {
                if (i>=start && i<=2*half-start && std::abs(j)>=height && std::abs(j)<height+6) continue;
                const auto p=at(i,j);
                river.push_back({p.y,p.x,p.x+1});
            }
            const auto rims=OutlineRegionSpans(UnionRegionSpans(std::move(river)),false);
            const CurveRegionValues wet(field.Extent(),std::array{CurveRegionSource{1,rims}});
            const auto open=[&](int x) {
                const int d=std::max(0,start-x);
                return d*d+height*height>guard*guard;
            };
            const std::array axes{BankApproach{at(0,0),at(2*half,0),1,2,2*half,0}};
            Labels groups{0,1,2};
            std::vector<BankApproach> sites;
            std::vector<Point> centres;
            JoinWideReaches(field,wet,axes,groups,sites,centres);
            if (!open(low)) {
                Require(groups[1]!=groups[2] && sites.empty() && centres.empty(),"joined through island");
                ++separate;
                continue;
            }
            Require(groups[1]==groups[2] && sites.size()==3 && centres.size()==2,"missed two relay windows");
            Require(field.symmetry.Map(centres[0])==centres[1],"asymmetric relay pair");
            const auto station=vertical ? centres.front().y-n+half : centres.front().x-n+half;
            Require(station>=low && open(station),"misplaced relay");
            ++joined;
            shifted+=!open(RelayStations(2*half,true).front());
            std::map<int,BankNetwork::Rows> caps;
            ProjectLandings(sites,false,caps,centres,2);
            for (const auto& site:sites) {
                const BridgeSpan span{site.a,site.b,0,false,false};
                Require(span.Length()==site.length && site.length<=SingleWaterGap,"span exceeds deck");
                for (int lane=-1;lane<=1;++lane) for (int j=1;j<site.length;++j)
                    Require(wet[field.Index(span.At(j,lane))]==1,"deck over original island");
            }
        }
    Require(joined && separate && shifted,"missing channel controls");
    std::cout<<"pinched channels "<<joined<<" joined, "<<separate<<" separated, "<<shifted<<" moved\n";
}

// Compare the projected centres with exhaustive placements on a
// short diagnostic axis. The two recesses need not line up. A valid
// exchanged crossing must use exactly the reflected set of stations.
void StationWindows()
{
    constexpr int r=BankRelay::Radius-1,lo=2*ShoreClearance+1;
    int joined=0,blocked=0,changed=0;
    for (int length:{87,99,104,111,112,119,126,136,145})
        for (int a:{22,24,26,32,42}) for (int b:{23,25,30,39}) for (int gap:{0,2,5})
            for (bool exchange:{false,true}) for (bool centre:{false,true}) {
                const auto clear=[&](int s) {
                    return (s>=a && s<=a+gap) || (length-s>=b && length-s<=b+gap) ||
                        (centre && std::abs(2*s-length)<=gap);
                };
                std::vector<int> cells;
                for (int s=lo+r;s<=length-lo-r;++s) if (clear(s)) cells.push_back(s);
                auto valid=[&](std::span<const int> stations) {
                    if (stations.empty()) return false;
                    int start=0;
                    for (int s:stations) {
                        const int leg=s-r-start;
                        if (leg<lo || leg>MainlandReach || !clear(s)) return false;
                        if (exchange && std::ranges::find(stations,length-s)==stations.end()) return false;
                        start=s+r;
                    }
                    return length-start>=lo && length-start<=MainlandReach;
                };
                std::vector<int> trial;
                const auto possible=[&](auto&& self,std::size_t first)->bool {
                    if (valid(trial)) return true;
                    for (auto i=first;i<cells.size();++i) {
                        if (!trial.empty() && cells[i]-trial.back()<2*r+lo) continue;
                        trial.push_back(cells[i]);
                        if (self(self,i+1)) return true;
                        trial.pop_back();
                    }
                    return false;
                };
                const auto stations=FitRelayStations(length,exchange,clear);
                if (possible(possible,0)) {
                    Require(valid(stations),"missed a legal relay chain");
                    ++joined;
                    changed+=!valid(RelayStations(length,exchange));
                } else {
                    Require(stations.empty(),"joined across an impossible landing");
                    ++blocked;
                }
            }
    Require(joined && blocked && changed,"no station contrast");
    std::cout<<"landing intervals "<<joined<<" joined, "<<blocked<<" separated, "<<changed<<" moved\n";
}

// One new shoulder may close a shallow pocket. A different bank,
// an established water body, or the minimum area changes the result.
void LandingPockets()
{
    int count=0;
    for (int w:{1,2,3,5,7,8,10,12}) for (int h:{1,2,3,5,7,10}) for (int side=0;side<4;++side)
        for (int mode=0;mode<3;++mode) {
            BankNetwork network;
            network.land.resize(2);
            BankNetwork::Rows wet;
            for (int y=100;y<100+h;++y) wet.push_back({y,100,100+w});
            const auto rims=OutlineRegionSpans(wet,false);
            Require(rims.size()==1,"pocket outline");
            std::map<int,BankNetwork::Rows> caps;
            for (auto e:rims.front().Edges()) {
                const auto p=e.high;
                const RegionSpan cell{p.y,p.x,p.x+1};
                if (e.outward==side) caps[1].push_back(cell);
                if (e.outward!=side || mode==1)
                    network.land[mode==2 && e.outward==(side^2)].push_back(cell);
            }
            for (auto& bank:network.land) bank=UnionRegionSpans(std::move(bank));
            const auto noses=OutlineRegionSpans(UnionRegionSpans(caps.at(1)),true);
            const bool absorbed=EnclosedByLanding(rims.front(),noses,network,caps);
            Require(absorbed==(mode==0 && w*h<MinimumConnectedRegionArea),"merged water pocket with wrong bank");
            ++count;
        }
    std::cout<<"landing pockets "<<count<<" passed\n";
}
}

int main()
{
    try {
        StationWindows();
    PinchedChannels();
        LandingPockets();
    } catch (const std::exception& e) {
        std::cout<<"FAIL landing "<<e.what()<<'\n';
        return 1;
    }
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
    for (int width:{21,22,23,24,26,27,30,33,34,37,40,43}) for (int distance:{24,33,41})
        for (int drift:{-1,0,1}) for (bool vertical:{false,true}) for (bool join:{false,true}) {
            try {Paired(width,distance,drift,vertical,join);++passed;}
            catch (const std::exception& e) {
                if (++failed<=8) std::cerr<<width<<" "<<distance<<" "<<drift<<" "<<vertical<<" "<<join<<" "<<e.what()<<"\n";
            }
        }
    std::cout<<"paired narrows "<<passed<<" passed, "<<failed<<" failed\n";
    if (failed) return 1;
    passed=0;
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
