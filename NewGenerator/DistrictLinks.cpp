#include "PathCurve.h"
#include "CurveConnections.h"
#include "GroundBridge.h"
#include <algorithm>

#include <cmath>
#include <limits>

namespace NewGenerator
{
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
}
