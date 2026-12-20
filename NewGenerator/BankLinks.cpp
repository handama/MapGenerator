#include "BankLinks.h"
#include "GroundBridge.h"

#include <bit>
#include <fstream>
#include <numeric>
#include <stdexcept>

namespace NewGenerator
{
BankNetwork BankNetwork::Survey(const MapDomain& map,const WaterPlan& water,
    const std::function<BoundarySurfaceCell(Point)>& surface)
{
    BankNetwork network;
    if (!water.primary.empty()) {
        for (std::size_t i=0;i<water.primary.size();++i) {
            network.land.push_back(RegionInterior(water.primary[i].rims,map.Extent()));
            network.group.push_back(water.settlement.coasts.at(i).link);
        }
    } else if (water.settlement.connectivity>50 && !water.regions.empty()) {
        Rows floor;
        for (int y=1;y<map.Extent();++y) {
            const auto [lo,hi]=map.AxisRange(y);
            int first=lo;
            for (int x=lo;x<=hi;++x) {
                const auto cell=surface({x,y});
                if (!cell.waterOwner && map.InsideLocalSize({x,y},cell.level)) continue;
                if (first<x) floor.push_back({y,first,x});
                first=x+1;
            }
            if (first<=hi) floor.push_back({y,first,hi+1});
        }
        const auto local=map.LocalSize();
        const int minimum=std::max(400,(2*local.width-1)*local.height/28);
        for (auto& part : RegionComponents(floor)) if (RegionArea(map,part)>=minimum) {
            network.land.push_back(std::move(part));
            network.group.push_back(1);
        }
    }
    return network;
}

// Remove the coastal envelope from a geographic component. Large
// interiors separated by that erosion are vulnerable to a narrowing
// mouth. They are not separate islands: the walk graph decides which
// pairs are connected before the first curve edit.
std::vector<std::vector<Point>> BankNetwork::Interiors(const MapDomain& map) const
{
    std::vector<std::vector<Point>> result;
    if (land.empty()) return result;
    std::vector<int> depth(map.Extent()*map.Extent());
    for (const auto& part : land) {
        const auto each=[&](auto visit) {
            for (auto row : part) for (int x=row.first;x<row.past;++x) visit(Point{x,row.y});
        };
        each([&](Point p){depth[map.Index(p)]=-1;});
        std::vector<Point> queue;
        each([&](Point p){
            if (std::ranges::any_of(Direction,[&](Point d){
                return !map.Contains(p+d) || !depth[map.Index(p+d)];
            })) {
                depth[map.Index(p)]=1;
                queue.push_back(p);
            }
        });
        for (std::size_t i=0;i<queue.size();++i) for (auto d : Direction) {
            const auto p=queue[i]+d;
            if (!map.Contains(p)) continue;
            auto& value=depth[map.Index(p)];
            if (value!=-1) continue;
            value=depth[map.Index(queue[i])]+1;
            queue.push_back(p);
        }

        const auto first=result.size();
        for (const auto origin : queue) {
            if (depth[map.Index(origin)]<ShoreClearance) continue;
            std::vector<Point> core{origin};
            depth[map.Index(origin)]*=-1;
            for (std::size_t i=0;i<core.size();++i) for (auto d : Direction) {
                const auto next=core[i]+d;
                auto& value=depth[map.Index(next)];
                if (value<ShoreClearance) continue;
                value*=-1;
                core.push_back(next);
            }
            if (core.size()>=MinimumMainPlateauArea) result.push_back(std::move(core));
        }
        if (result.size()==first+1) result.pop_back();
        for (auto i=first;i<result.size();++i)
            std::ranges::sort(result[i],{},[&](Point p){return std::pair{depth[map.Index(p)],p};});
        each([&](Point p){depth[map.Index(p)]=0;});
    }
    return result;
}

std::vector<std::size_t> BankNetwork::Representatives(const MapDomain& map,std::span<const std::size_t> labels) const
{
    std::vector<std::size_t> representatives;
    for (const auto& rows : land) {
        std::map<std::size_t,int> sizes;
        for (auto row : rows) for (int x=row.first;x<row.past;++x) {
            const auto id=labels[map.Index({x,row.y})];
            if (id) ++sizes[id];
        }
        representatives.push_back(sizes.empty() ? 0 :
            std::ranges::max_element(sizes,{},[](auto entry){return entry.second;})->first);
    }
    return representatives;
}

std::size_t BankNetwork::Check(const MapDomain& map,std::span<const std::size_t> labels,
    const std::filesystem::path& report) const
{
    if (land.empty()) return 0;
    const auto ids=Representatives(map,labels);
    std::ofstream log;
    if (!report.empty()) {
        log.exceptions(std::ios::failbit|std::ios::badbit);
        log.open(report);
        log<<"bank\tlink\tarea\tx\ty\tcomponent\tflats\n";
    }
    std::map<int,std::size_t> required;
    std::map<std::size_t,int> independent;
    std::string fault;
    for (std::size_t k=0;k<land.size();++k) {
        const auto id=ids[k];
        int flats=0;
        Point at{};
        for (auto row : land[k]) for (int x=row.first;x<row.past;++x) {
            const auto region=labels[map.Index({x,row.y})];
            if (!region) continue;
            if (region==id && !flats++) at={x,row.y};
            if (!independent.try_emplace(region,group[k]).second && independent.at(region)!=group[k]
                && fault.empty())
                fault="walking route joined separate coasts at ("+std::to_string(x)+","+std::to_string(row.y)+")";
        }
        if (log.is_open()) log<<k+1<<'\t'<<group[k]<<'\t'<<RegionArea(map,land[k])<<'\t'<<at.x<<'\t'
            <<at.y<<'\t'<<id<<'\t'<<flats<<'\n';
        if ((!id || (!required.try_emplace(group[k],id).second && required.at(group[k])!=id)) && fault.empty())
            fault="missing mainland connection to bank "+std::to_string(k+1)+" at ("+
                std::to_string(at.x)+","+std::to_string(at.y)+")";
    }
    if (!fault.empty()) throw std::runtime_error(fault);
    return required.size()==1 ? required.begin()->second : 0;
}

namespace
{
using Labels=std::vector<int>;

struct CrossingForest {
    std::vector<BankApproach> sites;
    int exposed=0,totalSpan=0;
    CrossingForest(const Labels& link,std::span<const BankApproach> choices) {
        Labels parent(link.size());
        std::iota(parent.begin(),parent.end(),0);
        const auto root=[&](int n){while (parent[n]!=n) n=parent[n]; return n;};
        for (const auto& site : choices) {
            if (link[site.from]!=link[site.to]) continue;
            const int u=root(site.from),v=root(site.to);
            if (u==v || std::ranges::any_of(sites,[&](const auto& prior){
                return prior.Overlaps(site.a,site.b,BankApproach::Apron);
            })) continue;
            sites.push_back(site);
            parent[u]=v;
            exposed+=BankApproach::HalfWidth-site.slack;
            totalSpan+=site.length;
        }
    }
};

// Coasts, not bridges, are assigned to teams here. Every balanced partition
// is visited once. A link must have a real three-lane projection, including
// both dry approaches. A narrow range of usable axes is easy to lose to a
// moving bank, so prefer a forest with spare room before spatial tie breaks.
void AssignReachableTeams(WaterPlan& plan,std::span<const BankApproach> choices)
{
    auto& starts=plan.settlement;
    const int count=int(starts.coasts.size());
    Labels preferred(1);
    for (const auto& coast : starts.coasts) preferred.push_back(coast.link);
    auto best=preferred;
    CrossingForest forest(best,choices);
    if (plan.layout==WaterLayout::Archipelago && starts.connectivity<WaterPlan::FullConnectivity) {
        const int teams=MapGenControls::StartingTeamCount(starts.mode,count);
        if (!teams || count%teams) throw std::logic_error("unbalanced island team contract");
        const int groupSize=count/teams;
        const auto rank=[&](const Labels& assignment,const CrossingForest& tree) {
            int moved=0,distance=0;
            for (int i=1;i<=count;++i) for (int j=1;j<i;++j) {
                const bool same=assignment[i]==assignment[j];
                moved+=same!=(preferred[i]==preferred[j]);
                if (same) {
                    const auto d=plan.primary[i-1].center-plan.primary[j-1].center;
                    distance+=std::abs(d.x)+std::abs(d.y);
                }
            }
            return std::tuple{count-teams-int(tree.sites.size()),tree.exposed,moved,distance,tree.totalSpan};
        };
        auto score=rank(best,forest);
        if (std::get<0>(score) || std::get<1>(score)) {
            Labels trial(count+1);
            const auto assign=[&](const auto& self,unsigned remaining,int team)->void {
                if (!remaining) {
                    if (trial==preferred) return;
                    CrossingForest candidate(trial,choices);
                    const auto cost=rank(trial,candidate);
                    if (cost<score) {
                        score=cost;
                        best=trial;
                        forest=std::move(candidate);
                    }
                    return;
                }
                // Fix the lowest available index. Permuting the names of
                // the remaining teams cannot improve the crossing graph.
                const unsigned first=remaining&(~remaining+1u);
                for (auto group=remaining;group;group=(group-1)&remaining) {
                    if (!(group&first) || std::popcount(group)!=groupSize) continue;
                    for (int i=0;i<count;++i) if (group&(1u<<i)) trial[i+1]=team;
                    self(self,remaining^group,team+1);
                }
            };
            assign(assign,(1u<<count)-1,1);
        }
        for (int i=1;i<=count;++i) starts.coasts[i-1].team=starts.coasts[i-1].link=best[i];
        for (auto& player : starts.slots) player.team=best.at(player.island);
    }
    plan.approaches=std::move(forest.sites);
}
}

// A prospective seat has three lanes and two deep, dry aprons. It is
// measured from the directed coast before relief or highways can consume
// the last crossing. This reserves bridge geometry only. The final span
// and any walking route are still selected against the actual banks.
void WaterPlan::SurveyApproaches(const HeightField& map)
{
    if (!settlement.JoinsIslands()) return;
    const auto wet=DescribeWaterOwners(map,*this);
    std::vector<CurveRegionSource> origins;
    for (const auto& land : primary) origins.push_back({int(origins.size()+1),land.rims});
    const CurveRegionValues coast(map.Extent(),origins);
    const auto source=[&](Point p) {
        if (!map.InsideLocalSize(p,0) || wet[map.Index(p)]) return 0;
        return coast[map.Index(p)];
    };
    std::vector<BankApproach> choices;
    const int reach=BankApproach::Apron;
    for (const auto& rim : shores) for (auto edge : rim.Edges()) {
        const auto a=edge.high,step=Direction[edge.outward];
        const int from=source(a);
        if (!from || step.x+step.y<0) continue;
        auto b=a+step;
        if (!map.Contains(b) || !wet[map.Index(b)]) continue;
        while (map.Contains(b) && wet[map.Index(b)]) b=b+step;
        if (!map.Contains(b)) continue;
        const int to=source(b);
        if (!to || from==to) continue;
        const auto gap=b-a;
        BridgeSpan span{a,b,0,false,false};
        bool fits=true;
        for (int lane=-1;lane<=1 && fits;++lane) {
            // The two side lanes can reach the shore one or two rows
            // later. A full bank must remain beyond that displacement.
            for (int j=BridgeSpan::HeadDepth;j<=reach;++j)
                if (source(span.At(-j,lane))!=from || source(span.At(span.Length()+j,lane))!=to)
                    fits=false;
            for (int j=1;j<span.Length();++j) {
                const auto p=span.At(j,lane);
                if (!map.Contains(p)) { fits=false; break; }
                const int id=source(p);
                if (id && id!=from && id!=to) { fits=false; break; }
            }
        }
        if (fits) choices.push_back({a,b,from,to,gap.x+gap.y});
    }
    const auto seat=[](const BankApproach& item,int offset=0){
        const bool across=item.a.y==item.b.y;
        return std::tuple{item.from,item.to,across,(across ? item.a.y : item.a.x)+offset};
    };
    std::set<std::tuple<int,int,bool,int>> lanes;
    for (const auto& item : choices) lanes.insert(seat(item));
    for (auto& item : choices) for (int i=1;i<=BankApproach::HalfWidth;++i) {
        if (!lanes.contains(seat(item,-i)) || !lanes.contains(seat(item,i))) break;
        item.slack=i;
    }
    std::ranges::sort(choices,{},[](const auto& item){return std::tuple{-item.slack,item.length,item.a};});
    AssignReachableTeams(*this,choices);
}

bool BankApproach::Overlaps(Point first,Point last,int margin) const
{
    const int x=margin+(a.x==b.x ? HalfWidth : Apron);
    const int y=margin+(a.y==b.y ? HalfWidth : Apron);
    return first.x<=b.x+x && last.x>=a.x-x && first.y<=b.y+y && last.y>=a.y-y;
}
}
