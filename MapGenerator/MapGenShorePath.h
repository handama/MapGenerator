#pragma once
#include "MapGenHillSurface.h"
#include "MapGenLandformOutline.h"
#include "MapGenPathStyle.h"
#include <algorithm>
#include <array>
#include <cstdint>
#include <cmath>
#include <functional>
#include <initializer_list>
#include <map>
#include <queue>
#include <set>
#include <tuple>
#include <utility>
#include <vector>

namespace MapGenShorePath {
using XY=std::pair<int,int>;
using Point=std::pair<double,double>;
static constexpr int DX[4]={0,1,0,-1},DY[4]={-1,0,1,0};
struct Stats {int arcs=0,goals=0,offsets=0,corners=0,runs=0,commits=0,accepted=0,returns=0,lateral=0,shortened=0;};
struct Controls {
    bool cliffs=false;
    bool smoothShoreBends=true;
    bool repairStyleRuns=false;
    bool prioritizeRepeatedGeometry=false;
    bool preserveBendWidth=false;
    bool examplesOnly=false;
    bool reviewDirection=false;
    bool includeAlternateShoulders=false;
    bool includeRiverBankExamples=false;
    bool balanceCliffSites=false;
    int maximumSlot=40,maxChanges=10,totalBudget=14000,arcBudget=800,returnChance=20;
    double maxDeviation=4.5;
    double maxDirectionRun=0;
    double maxPatternRun=0;
    int maxGeometryRun=0;
    std::vector<int> slots;
    std::vector<XY> styleAnchors;
    std::vector<XY> narrowReturnAnchors;
    std::vector<XY> pathSearchAnchors;
    std::map<XY,double> rampSpanningRuns;
    // Complete pieces that anchor the contour can count towards a run
    // even if this edit cannot replace them.
    std::function<bool(int)> contextPiece;
    std::function<double(const std::set<XY>&)> deviationLimit;
    std::function<bool(int,int,int,const std::set<XY>&)> placementFits;
};
inline double DistanceToLine(Point at,const std::vector<Point>& line) {
    double best=1e20;
    for(size_t i=1;i<line.size();++i) {
        const double x=line[i].first-line[i-1].first,y=line[i].second-line[i-1].second;
        const double length=x*x+y*y;
        const double t=length?(std::max)(0.0,(std::min)(1.0,((at.first-line[i-1].first)*x+(at.second-line[i-1].second)*y)/length)):0;
        best=(std::min)(best,std::hypot(at.first-line[i-1].first-t*x,at.second-line[i-1].second-t*y));
    }
    return best;
}
inline bool Inside(const std::vector<Point>& p,double x,double y) {
    bool yes=false;
    for(size_t i=0,j=p.size()-1;i<p.size();j=i++)if((p[i].second>y)!=(p[j].second>y)
        && x<(p[j].first-p[i].first)*(y-p[i].second)/(p[j].second-p[i].second)+p[i].first)yes=!yes;
    return yes;
}
template<class Piece,class Shapes,class Next,class Holds,class Eligible,class Commit>
int Refine(const std::vector<Piece>& pieces,const Shapes& shapes,Next next,Holds holds,Eligible eligible,Commit commit,uint32_t seed,Stats* stats=nullptr,const Controls& control={})
{
    const auto offset=[&](int slot){return !control.cliffs && MapGenPathStyle::IsShoreOffset(slot);};
    const bool smoothBends = !control.cliffs && control.smoothShoreBends;
    // Let the early example pass shorten a measured pocket without also
    // turning on the general shoreline curve search.
    const bool shortenReturns = smoothBends || (!control.cliffs && control.examplesOnly
        && !control.narrowReturnAnchors.empty());
    std::vector<int> geometry(shapes.size());
    std::vector<uint8_t> corners, offsets;
    std::map<std::vector<int>,int> families;
    for(int slot=1;slot<=control.maximumSlot && slot<static_cast<int>(shapes.size());++slot) {
        auto signature = MapGenPathStyle::NativeGeometry(shapes[slot].link.ends, shapes[slot].frames);
        const auto entry = families.emplace(std::move(signature),static_cast<int>(families.size()));
        geometry[slot] = entry.first->second;
        if (entry.second) {
            const auto& ends = shapes[slot].link.ends;
            corners.push_back(control.cliffs ? MapGenPathStyle::CliffCorner(ends[0],ends[1])
                : MapGenPathStyle::ChangesCourse(ends[0],ends[1]));
            offsets.push_back(offset(slot));
        }
    }
    MapGenPathStyle::DirectionCatalogue angles;
    for(size_t slot=1;slot<shapes.size();++slot)if(!shapes[slot].frames.empty()) {
        const auto& a=shapes[slot].link.ends[0];const auto& b=shapes[slot].link.ends[1];
        const Point v{b.x+.5*DX[b.dir]-a.x-.5*DX[a.dir],b.y+.5*DY[b.dir]-a.y-.5*DY[a.dir]};
        angles.Add(v);angles.Add({-v.first,-v.second});
    }
    angles.Prepare();
    const auto portPoint = [&](const Piece& piece, int end) -> Point {
        const auto& port = shapes[piece.slot].link.ends[end];
        return {piece.x + port.x + .5 * DX[port.dir], piece.y + port.y + .5 * DY[port.dir]};
    };
    const auto polygonOf=[&](const std::vector<Piece>& p,const std::vector<int>& inputs) {
            std::vector<Point> points;
            if(p.empty())return points;
            points.push_back(portPoint(p.front(), inputs.front()));
            for(size_t k=0;k<p.size();++k) points.push_back(portPoint(p[k], inputs[k]^1));
            return points;
        };
    const auto typesOf=[&](const std::vector<Piece>& p) {
        std::vector<int> result;result.reserve(p.size());for(const auto& piece:p)result.push_back(geometry[piece.slot]);return result;
    };
    const auto measure=[&](const std::vector<Piece>& p,const std::vector<int>& inputs) {
        return MapGenPathStyle::AnalyzeNative(polygonOf(p,inputs),angles,typesOf(p));
    };
    const auto& directionLimits = control.reviewDirection ? MapGenPathStyle::ShoreReview : MapGenPathStyle::ShoreFit;
    const auto excess = [&](const auto& path, const auto& inputs, size_t first = 0, size_t last = size_t(-1)) {
        const auto line = polygonOf(path,inputs);
        return MapGenPathStyle::RunExcess(line,typesOf(path),control.maxDirectionRun,control.maxGeometryRun,
            first,last,control.maxPatternRun,control.cliffs,&corners,&offsets)
            + (control.repairStyleRuns ? MapGenPathStyle::SustainedDirectionExcess(line,first,last,directionLimits) : 0);
    };
    // Both native catalogues use four directions and two sides. Keep the
    // catalogue order within each bucket so equal-cost offers stay stable.
    struct OrientedSlot { int slot, in; };
    std::array<std::vector<OrientedSlot>, 8> byInput, byOutput;
    const auto portIndex = [](int direction, int side) { return direction * 2 + side - 1; };
    static const std::vector<int> shoreSlots{5,6,13,14,21,22,29,30,1,4,7,9,12,15,17,20,23,25,28,31,33,35,37,39};
    const auto& slots = control.slots.empty() ? shoreSlots : control.slots;
    for (int slot : slots) {
        if (shapes[slot].frames.empty()) continue;
        for (int in = 0; in < 2; ++in) {
            const auto& a = shapes[slot].link.ends[in];
            const auto& b = shapes[slot].link.ends[in ^ 1];
            byInput[portIndex(a.dir, a.side)].push_back({slot, in});
            byOutput[portIndex(b.dir, b.side)].push_back({slot, in});
        }
    }
    const bool balanceShoreSites = !control.cliffs && control.repairStyleRuns;
    // Reuse successful native routes at another shoreline window with the
    // same end ports. Only store relative tile origins. The new window
    // still checks each frame, its bank and the actual style improvement.
    using MotifKey = std::tuple<int,int,int,int,int,int,bool>;
    struct MotifStep { int x, y, slot, in; };
    using Motifs = std::map<MotifKey,std::vector<std::vector<MotifStep>>>;
    Motifs motifs, riverExamples, bankShoulders;
    if (balanceShoreSites) {
        const auto registerMotif = [&](std::initializer_list<std::pair<int,int>> entries, Motifs* examples = nullptr) {
            if (std::any_of(entries.begin(),entries.end(),[&](const auto& item) {
                return item.first >= static_cast<int>(shapes.size()) || shapes[item.first].frames.empty();
            })) return;
            const auto [slot,entry] = *entries.begin();
            const auto from = shapes[slot].link.ends[entry];
            auto expectedPort = from, to = from;
            std::vector<MotifStep> steps;
            for (const auto [part,in] : entries) {
                const auto& ports = shapes[part].link.ends;
                if (ports[in].dir != expectedPort.dir || ports[in].side != expectedPort.side) return;
                const int x = expectedPort.x-ports[in].x, y = expectedPort.y-ports[in].y;
                steps.push_back({x-from.x,y-from.y,part,in});
                to = ports[in^1];
                to.x += x;
                to.y += y;
                expectedPort = to;
                expectedPort.x += DX[to.dir];
                expectedPort.y += DY[to.dir];
                expectedPort.dir ^= 2;
            }
            const int dx = to.x-from.x, dy = to.y-from.y;
            auto& catalogue = examples ? *examples : motifs;
            catalogue[{dx,dy,from.dir,from.side,to.dir,to.side,false}].push_back(steps);
            std::reverse(steps.begin(),steps.end());
            for (auto& step : steps) {
                step.x -= dx;
                step.y -= dy;
                step.in ^= 1;
            }
            catalogue[{-dx,-dy,to.dir,to.side,from.dir,from.side,false}].push_back(std::move(steps));
        };
        // These short native chains from the river-valley and shore
        // diversity examples have the same end ports as two equal offset
        // pieces. The vertical SH14 substitute uses the catalogue's
        // matching north/south art. A live edit still proves every frame.
        registerMotif({{2,0},{39,0},{31,0}});
        registerMotif({{7,0},{33,0},{1,0}});
        registerMotif({{1,0},{7,0},{34,0}});
        registerMotif({{8,1},{33,1},{9,0}});
        registerMotif({{10,0},{35,0},{15,1}});
        registerMotif({{18,0},{37,0},{24,1}});
        registerMotif({{37,0},{24,1},{18,0}});
        registerMotif({{15,1},{36,0},{19,0}});
        registerMotif({{26,0},{31,0},{40,0}});
        registerMotif({{37,1},{23,0},{25,0}});
        // These asymmetric returns from the shore examples fit the same
        // ends when repeated offsets would otherwise flatten the bank.
        registerMotif({{29,0},{30,0},{37,1},{19,1}});
        registerMotif({{5,0},{40,0},{32,0},{6,0},{40,0}});
        registerMotif({{24,1},{21,0},{37,0},{40,1},{31,1}});
        registerMotif({{26,1},{30,1},{26,1},{29,1},{25,1}});
        if (control.includeAlternateShoulders) {
            // The same end ports admit the elbow at either end of the
            // straight strip. The dry collar can obstruct one shoulder.
            registerMotif({{39,0},{31,0},{1,0}});
            registerMotif({{1,0},{7,0},{33,0}});
            registerMotif({{35,0},{15,1},{9,0}});
            registerMotif({{17,0},{15,1},{35,0}});
            registerMotif({{31,0},{39,0},{25,0}});
            // Include the neighbouring straight and use one-cell frames
            // where the short bend would leave three equal wide pieces.
            registerMotif({{12,0},{10,0},{12,0},{10,0},{35,0},{15,1}});
            registerMotif({{10,0},{12,0},{10,0},{12,0},{35,0},{15,1}});
            // The valley references put paired offsets at different ends
            // of a horizontal strip so its middle can stay on dry ground.
            registerMotif({{21,0},{22,0},{17,0}});
            registerMotif({{22,0},{17,0},{21,0}});
            registerMotif({{22,0},{18,0},{21,0}});
        }
        // The longer example stretches use a lateral return between the
        // same straight ports. Offer the complete bend at its natural size.
        registerMotif({{39,0},{31,0},{6,0},{6,0}});
        registerMotif({{6,0},{2,0},{39,0},{31,0},{6,0}});
        registerMotif({{2,0},{39,0},{31,0},{6,0},{6,0},{3,0}});
        registerMotif({{14,0},{14,0},{7,1},{34,1}});
        registerMotif({{9,0},{14,0},{14,0},{7,1},{34,1}});
        registerMotif({{14,0},{8,1},{33,1},{9,0},{13,0},{14,0},{14,0}});
        registerMotif({{35,0},{22,0},{15,1},{14,0},{8,1},{6,1},{1,1},{33,1},{11,0},{14,0}});
        registerMotif({{9,0},{8,1},{4,1},{33,1},{10,0}});
        registerMotif({{13,0},{9,0},{8,1},{4,1},{33,1},{10,0}});
        registerMotif({{32,0},{40,0},{37,1},{20,1},{23,0},{26,0},{29,0}});
        // Alternating corner runs can look straight across many tiles.
        // These chains span the same ports but turn at unequal intervals.
        registerMotif({{34,0},{6,0},{8,0},{12,1}});
        registerMotif({{33,1},{12,0},{8,1},{6,1}});
        registerMotif({{33,1},{12,0},{8,1},{6,1},{34,1},{7,1}});
        registerMotif({{3,1},{34,1},{13,0},{9,0},{8,1},{4,1}});
        registerMotif({{10,0},{35,0},{17,0},{22,0},{16,1},{12,0}});
        registerMotif({{14,0},{10,0},{35,0},{22,0},{19,0},{21,0},{16,1},{14,0},{10,0}});
        registerMotif({{19,0},{37,0},{30,1},{29,1},{24,1},{19,0}});
        registerMotif({{21,0},{38,0},{24,1},{37,0},{28,1},{24,1}});
        registerMotif({{21,0},{21,0},{19,0},{37,0},{30,1},{29,1},{24,1}});
        registerMotif({{27,0},{37,1},{20,1},{21,1},{20,1},{23,0},{28,0}});
        registerMotif({{2,0},{4,0},{39,0},{26,0},{29,0},{32,0}});
        registerMotif({{5,0},{40,0},{30,0},{30,0},{31,0},{2,0},{6,0}});
        registerMotif({{40,0},{30,0},{30,0},{31,0},{2,0},{6,0},{5,0}});
        registerMotif({{30,1},{39,1},{5,1},{6,1},{2,1},{31,1},{30,1}});
        registerMotif({{39,1},{5,1},{6,1},{2,1},{31,1},{30,1},{30,1}});
        registerMotif({{29,1},{39,1},{1,1},{31,1},{29,1}});
        registerMotif({{25,1},{30,1},{39,1},{5,1},{33,1},{8,1},{6,1},{32,1},{29,1},{26,1}});
        // The reference banks also break up identical offsets beside a
        // straight strip or a fixed corner. These alternatives keep the
        // surrounding ports and place the turn on a different shoulder.
        registerMotif({{14,1},{13,1},{9,1}});
        registerMotif({{6,0},{8,0},{33,0},{5,0}});
        registerMotif({{5,0},{7,0},{12,1},{34,0},{1,0}});
        registerMotif({{2,0},{6,0},{5,0}});
        registerMotif({{5,0},{3,0},{6,0}});
        registerMotif({{6,0},{1,0},{5,0}});
        registerMotif({{10,0},{35,0},{17,0}});
        registerMotif({{29,0},{26,0},{30,0}});
        registerMotif({{30,0},{25,0},{29,0}});
        registerMotif({{30,0},{31,0},{2,0}});
        registerMotif({{15,0},{22,1},{35,1},{34,0},{7,0}});
        registerMotif({{29,1},{26,1},{39,1},{4,1}});
        registerMotif({{26,1},{30,1},{39,1},{5,1},{31,1}});
        registerMotif({{4,0},{8,0},{9,1},{13,1}});
        // Low offsets from the valley examples leave a small shoulder
        // where a full inlet would intrude on the dry bank.
        registerMotif({{18,0},{21,0},{22,0}});
        registerMotif({{22,0},{19,0},{21,0}});
        registerMotif({{1,0},{7,0},{34,0},{3,0}});
        registerMotif({{5,0},{4,0},{6,0},{4,0}});
        registerMotif({{5,0},{40,0},{32,0},{6,0}});
        registerMotif({{39,0},{29,0},{31,0},{7,0},{34,0}});
        registerMotif({{14,0},{8,1},{33,1},{9,0},{13,0},{14,0}});
        registerMotif({{13,1},{9,1},{33,0},{8,0}});
        registerMotif({{26,0},{26,0},{31,0},{40,0}});
        if (control.includeRiverBankExamples) {
            // The valley and diversity references break straight banks and
            // repeated offsets with these complete, same-port sequences.
            registerMotif({{21,0},{22,0},{20,0}},&riverExamples);
            registerMotif({{22,0},{20,0},{21,0}},&riverExamples);
            registerMotif({{15,1},{36,0},{19,0},{37,0},{28,1},{23,1},{20,0}},&riverExamples);
            registerMotif({{16,1},{12,0},{35,0},{20,0},{37,0},{24,1}},&riverExamples);
            registerMotif({{24,1},{18,0},{37,0},{23,1}},&riverExamples);
            registerMotif({{37,0},{23,1},{17,0},{20,0}},&riverExamples);
            registerMotif({{17,0},{20,0},{15,1},{36,0},{19,0}},&riverExamples);
            registerMotif({{29,1},{26,1},{23,1},{20,0},{37,0}},&riverExamples);
            registerMotif({{26,1},{23,1},{20,0},{37,0},{40,1},{32,1}},&riverExamples);
            // Transposed reference art covers the three-offset case in
            // both axes. The new footprints still need the live proof.
            registerMotif({{1,0},{39,0},{28,0},{31,0},{1,0}},&riverExamples);
            registerMotif({{9,0},{35,0},{20,0},{15,1},{9,0}},&riverExamples);
        }
        // These joins from the shoreline diversity map include the adjacent
        // shoulder around a pair of SH13 or SH29 offsets. The short fit
        // sometimes cannot move either piece alone. Keep them as fallbacks
        // so existing, unobstructed placements still take their usual art.
        registerMotif({{5,0},{8,0},{11,1},{14,1},{34,0},{7,0}},&bankShoulders);
        registerMotif({{13,1},{9,1},{33,0},{8,0},{14,1}},&bankShoulders);
        registerMotif({{14,1},{13,1},{9,1},{33,0},{8,0}},&bankShoulders);
        registerMotif({{1,1},{31,1},{29,1},{26,1},{30,1}},&bankShoulders);
        registerMotif({{2,1},{31,1},{26,1},{30,1},{29,1}},&bankShoulders);
        registerMotif({{10,0},{35,0},{22,0}},&bankShoulders);
        registerMotif({{22,0},{37,0},{26,1}},&bankShoulders);
        registerMotif({{11,1},{33,0},{1,0},{6,0}},&bankShoulders);
        registerMotif({{7,0},{12,1},{34,0},{1,0},{7,0},{34,0}},&bankShoulders);
        registerMotif({{37,1},{23,0},{25,0},{29,0},{26,0}},&bankShoulders);
        registerMotif({{2,0},{6,0},{5,0},{39,0},{30,0}},&bankShoulders);
        registerMotif({{5,0},{39,0},{30,0},{25,0},{29,0}},&bankShoulders);
        registerMotif({{1,0},{39,0},{29,0},{31,0},{7,0},{34,0}},&bankShoulders);
        registerMotif({{22,0},{38,0},{30,1},{24,1}},&bankShoulders);
        registerMotif({{26,1},{40,1},{1,1}},&bankShoulders);
        registerMotif({{30,1},{39,1},{5,1},{6,1}},&bankShoulders);
        registerMotif({{17,0},{20,0},{15,1},{36,0}},&bankShoulders);
        registerMotif({{22,0},{21,0},{22,0},{20,0}},&bankShoulders);
        if (control.includeAlternateShoulders) {
            // Narrow rivers also use the reverse-facing ends of the
            // valley and shoreline examples. These turns keep the mouth
            // positions and can use the free side of a tight bank.
            registerMotif({{26,1},{26,1},{30,1}},&bankShoulders);
            registerMotif({{29,1},{25,1},{23,1},{37,0}},&bankShoulders);
            registerMotif({{29,1},{24,1},{21,0},{37,0},{40,1},{31,1}},&bankShoulders);
            registerMotif({{24,1},{21,0},{37,0},{40,1},{31,1},{26,1}},&bankShoulders);
            registerMotif({{1,0},{5,0},{4,0},{6,0}},&bankShoulders);
            registerMotif({{6,0},{2,0},{5,0},{4,0}},&bankShoulders);
        }
    }
    struct Arc {
        std::vector<int> ids, in;
        uint32_t rank;
        bool strip = false;
        double penalty = 0;
        int monotonous = 0;
        double excess = 0, returnDepth = 0, rampExcess = 0;
        int shoreRepeat = 0;
        size_t alternativesAtSite = 0;
        bool offsetPair = false;
    };
    const auto endPorts = [&](const Arc& arc) {
        const auto& first = pieces[arc.ids.front()];
        const auto& last = pieces[arc.ids.back()];
        auto start = shapes[first.slot].link.ends[arc.in.front()];
        auto goal = shapes[last.slot].link.ends[arc.in.back() ^ 1];
        start.x += first.x;
        start.y += first.y;
        goal.x += last.x;
        goal.y += last.y;
        return std::pair{start,goal};
    };
    const auto motifBetween = [](const auto& start,const auto& goal,bool shorten) -> MotifKey {
        return {goal.x-start.x,goal.y-start.y,start.dir,start.side,goal.dir,goal.side,shorten};
    };
    const auto offersExample = [&](const Arc& arc) {
        const auto [from,to] = endPorts(arc);
        const auto key = motifBetween(from,to,false);
        return motifs.count(key) != 0 || riverExamples.count(key) != 0 || bankShoulders.count(key) != 0;
    };
    std::vector<Arc> arcs;
    auto anchors = control.styleAnchors;
    std::sort(anchors.begin(),anchors.end());
    auto returnAnchors = control.narrowReturnAnchors;
    std::sort(returnAnchors.begin(),returnAnchors.end());
    auto pathAnchors = control.pathSearchAnchors;
    std::sort(pathAnchors.begin(),pathAnchors.end());
    const auto nearSite = [](const std::vector<XY>& sites,int x,int y,int reach) {
        auto at = std::lower_bound(sites.begin(),sites.end(),x-reach,
            [](XY anchor,int left) { return anchor.first < left; });
        for (; at != sites.end() && at->first <= x+reach; ++at)
            if (std::abs(at->first-x)+std::abs(at->second-y) <= reach) return true;
        return false;
    };
    const auto canSearch = [&](const Arc& arc) {
        if (!control.examplesOnly) return true;
        const auto& middle = pieces[arc.ids[arc.ids.size()/2]];
        return nearSite(pathAnchors, middle.x, middle.y, 3);
    };
    for(size_t i=0;i<pieces.size();++i) {
        const auto rank=MapGenHills::Hash(pieces[i].x,pieces[i].y,seed);
        if(pieces[i].slot>control.maximumSlot || !holds(pieces[i]))continue;
        if (shortenReturns && (!balanceShoreSites || nearSite(returnAnchors,pieces[i].x,pieces[i].y,12)))
        for (int entry = 0; entry < 2; ++entry) {
            // The two unmodified neighbours provide real ports at the mouth.
            // Try all short arcs here because the chord can be much shorter
            // than either bank, and need not overlap a repetition warning.
            const int previous = next(static_cast<int>(i), entry).first;
            if (previous < 0) continue;
            Arc arc{{}, {}, rank};
            std::vector<Point> line{portPoint(pieces[i], entry)};
            int id = static_cast<int>(i), in = entry;
            while (id >= 0 && id != previous && arc.ids.size() < MapGenPathStyle::ShoreReturnMaxPieces) {
                if (pieces[id].slot > control.maximumSlot || !holds(pieces[id])) break;
                arc.ids.push_back(id);
                arc.in.push_back(in);
                line.push_back(portPoint(pieces[id], in ^ 1));
                const auto following = next(id, in ^ 1);
                id = following.first;
                in = following.second;
                if (id < 0 || id == previous) break;
                arc.returnDepth = MapGenPathStyle::ShoreReturnDepth(line, 0, arc.ids.size());
                if (arc.returnDepth <= 0) continue;
                const auto& middle = pieces[arc.ids[arc.ids.size()/2]];
                if ((!balanceShoreSites || nearSite(returnAnchors,middle.x,middle.y,3))
                    && (canSearch(arc) || offersExample(arc))) arcs.push_back(arc);
            }
        }
        if (control.repairStyleRuns) {
            const auto& start=pieces[i];
            if (!nearSite(anchors,start.x,start.y,control.cliffs ? 8 : 12)) continue;
            for (int entry=0;entry<2;++entry) {
                Arc arc{{},{},rank};
                int id=static_cast<int>(i), in=entry;
                bool meetsRun = control.cliffs;
                const int span = control.cliffs ? 7 : 12;
                for (int n=0;n<span && id>=0;++n) {
                    if (pieces[id].slot > control.maximumSlot || !holds(pieces[id])
                        || std::find(arc.ids.begin(),arc.ids.end(),id)!=arc.ids.end()) break;
                    arc.ids.push_back(id);
                    arc.in.push_back(in);
                    const auto& p = pieces[id];
                    meetsRun = meetsRun || nearSite(anchors,p.x,p.y,3);
                    // Except at selected sites, skip arcs with no example
                    // that can meet both ports before surveying their ground.
                    if (n >= 1 && meetsRun && (canSearch(arc) || offersExample(arc))) arcs.push_back(arc);
                    const auto following=next(id,in^1);
                    id=following.first;in=following.second;
                }
            }
            continue;
        }
        Arc strip{{},{},rank,true};int stripId=static_cast<int>(i),stripIn=rank&1;
        for(int k=0;k<8 && stripId>=0;++k) {
            const auto&p=pieces[stripId];if(p.slot>control.maximumSlot || !holds(p))break;
            const auto&a=shapes[p.slot].link.ends[stripIn],b=shapes[p.slot].link.ends[stripIn^1];
            if((a.dir^2)!=b.dir || a.side!=b.side || offset(p.slot))break;
            strip.ids.push_back(stripId);strip.in.push_back(stripIn);const auto n=next(stripId,stripIn^1);stripId=n.first;stripIn=n.second;
        }
        if(strip.ids.size()>=3)arcs.push_back(std::move(strip));
        if(rank%2 && !control.maxDirectionRun)continue;
        Arc a{{},{},rank};int id=static_cast<int>(i),in=rank&1;
        const int count=4+static_cast<int>((rank>>8)%5);
        for(int k=0;k<count && id>=0;++k) {
            if(pieces[id].slot>control.maximumSlot || !holds(pieces[id]) || std::find(a.ids.begin(),a.ids.end(),id)!=a.ids.end())break;
            a.ids.push_back(id);a.in.push_back(in);const auto n=next(id,in^1);id=n.first;in=n.second;
        }
        if(a.ids.size()>=3)arcs.push_back(std::move(a));
    }
    std::set<std::pair<bool, std::vector<int>>> distinct;
    arcs.erase(std::remove_if(arcs.begin(),arcs.end(),[&](const Arc& arc){
        auto ids=arc.ids;
        if (!control.repairStyleRuns || arc.returnDepth > 0) std::sort(ids.begin(),ids.end());
        return !distinct.emplace(arc.returnDepth > 0, std::move(ids)).second;
    }),arcs.end());
    for(auto& arc:arcs) {
        std::vector<Piece> old;for(int id:arc.ids)old.push_back(pieces[id]);
        if (!control.rampSpanningRuns.empty()) {
            for (const auto& piece : old) {
                const auto ramp = control.rampSpanningRuns.find({piece.x,piece.y});
                if (ramp != control.rampSpanningRuns.end())
                    arc.rampExcess = (std::max)(arc.rampExcess,ramp->second);
            }
        }
        arc.offsetPair = balanceShoreSites && !arc.returnDepth && old.size() == 2
            && offset(old.front().slot) && geometry[old.front().slot] == geometry[old.back().slot];
        const auto style=measure(old,arc.in);
        arc.penalty=style.penalty;arc.monotonous=style.monotonous;
        arc.excess = (std::max)(excess(old, arc.in),arc.rampExcess);
        if (control.prioritizeRepeatedGeometry
            && style.longestGeometryCount > MapGenPathStyle::NativeShoreGeometryLimit)
            arc.shoreRepeat = static_cast<int>(style.longestGeometryCount);
    }
    std::sort(arcs.begin(),arcs.end(),[](const Arc&a,const Arc&b){
        if(a.shoreRepeat!=b.shoreRepeat)return a.shoreRepeat>b.shoreRepeat;
        if(a.returnDepth!=b.returnDepth)return a.returnDepth>b.returnDepth;
        if(a.offsetPair!=b.offsetPair)return a.offsetPair>b.offsetPair;
        if(a.excess!=b.excess)return a.excess>b.excess;
        if(a.monotonous!=b.monotonous)return a.monotonous>b.monotonous;
        if(a.penalty!=b.penalty)return a.penalty>b.penalty;
        return a.strip!=b.strip?a.strip>b.strip:a.rank<b.rank;
    });
    if (balanceShoreSites || control.balanceCliffSites) {
        // Adjacent choices usually trace the same bend with shifted endpoints.
        // Give each measured site a first route before retrying that bend.
        // Preserve the existing score order between sites and within a site.
        std::map<std::pair<bool,XY>,size_t> offered;
        for (auto& arc : arcs) {
            const bool isReturn = arc.returnDepth > 0;
            const auto& sites = isReturn ? returnAnchors : anchors;
            const auto& middle = pieces[arc.ids[arc.ids.size()/2]];
            XY site{middle.x,middle.y};
            int best = 7;
            auto at = std::lower_bound(sites.begin(),sites.end(),middle.x-best,
                [](XY anchor,int left) { return anchor.first < left; });
            for (; at != sites.end() && at->first <= middle.x+best; ++at) {
                const int distance = std::abs(at->first-middle.x)+std::abs(at->second-middle.y);
                if (distance < best) {
                    best = distance;
                    site = *at;
                }
            }
            arc.alternativesAtSite = offered[{isReturn,site}]++;
        }
        std::stable_sort(arcs.begin(),arcs.end(),[](const Arc& a,const Arc& b) {
            return a.alternativesAtSite < b.alternativesAtSite;
        });
    }
    int changed=0,totalBudget=control.totalBudget,stripChanges=0;
    // On long island coasts, spend some work widening bays and leave the
    // remaining budget for the audited straight and repeated corner runs.
    const bool cappedReturns = control.preserveBendWidth && control.repairStyleRuns;
    int returnBudget = cappedReturns ? control.totalBudget / 4 : control.totalBudget;
    for(const auto& arc:arcs) {
        if(changed>=control.maxChanges || totalBudget<=0)break;
        const bool shorten = arc.returnDepth > 0;
        if (shorten && returnBudget <= 0) continue;
        if(!control.cliffs && arc.strip && stripChanges>=4)continue;
        std::set<XY> oldCells;int oldOffsets=0;bool current=true;
        for(int id:arc.ids) {
            const auto&p=pieces[id];if(!holds(p)){current=false;break;}oldOffsets+=offset(p.slot);
            for(const auto&f:shapes[p.slot].frames)oldCells.emplace(p.x+f.x,p.y+f.y);
        }
        if(!current || oldCells.empty())continue;
        const auto& first=pieces[arc.ids.front()];
        const auto [start,goal] = endPorts(arc);
        const Point begin{start.x+.5*DX[start.dir],start.y+.5*DY[start.dir]},end{goal.x+.5*DX[goal.dir],goal.y+.5*DY[goal.dir]};
        const double vx=end.first-begin.first,vy=end.second-begin.second,length=std::sqrt(vx*vx+vy*vy);
        const bool shoreRepair = !control.cliffs && control.repairStyleRuns;
        const bool fixedRamp = arc.rampExcess > 0;
        if(!shorten && (length<(fixedRamp?3:control.repairStyleRuns?4:6) || length>(shoreRepair?24:20)))continue;
        const double tx=vx/length,ty=vy/length,nx=-ty,ny=tx,sign=(arc.rank&2)?1.0:-1.0;
        std::vector<Piece> old;
        old.reserve(arc.ids.size());
        for (int id : arc.ids) old.push_back(pieces[id]);
        const auto originalLine=polygonOf(old,arc.in);
        const double maxDeviation = control.deviationLimit ? control.deviationLimit(oldCells) : control.maxDeviation;
        const double freeAmplitude = smoothBends ? (std::min)(length * .22, 1.0 + ((arc.rank >> 10) % 3) * .45)
            : (control.cliffs ? 3.0 : 2.0) + ((arc.rank >> 10) % 3);
        // A repeated stair can already sit inside a one-cell bend. Give a
        // replacement room to make a different silhouette on the same ports.
        const double repairAmplitude = shoreRepair ? (std::min)(2.8, 1.25 + length * .08) : 1.25;
        const double amplitude = (std::min)(maxDeviation, arc.excess > 0 ? repairAmplitude : freeAmplitude);
        const bool wantReturn=!smoothBends && !arc.strip && (arc.rank>>16)%100<static_cast<unsigned>(control.returnChance);
        const auto guidePoint=[&](double u,double v){return Point{begin.first+u*tx+v*nx,begin.second+u*ty+v*ny};};
        std::vector<Point> guide;
        if (shorten) {
            guide = {begin, end};
        } else if (wantReturn) {
            guide = {begin, guidePoint(length*.32,sign*amplitude*.65), guidePoint(length*.17,sign*amplitude),
                guidePoint(length*.72,sign*amplitude*.75), end};
        } else if (length >= 10.0 && control.repairStyleRuns) {
            // Keep both native join points and sample a coherent field
            // inside a measured defect. Signed offsets let the same span
            // bend inward, outward, or both, before rejoining each end.
            constexpr size_t samples = 4;
            const double frequency = 1.4 + length / 16.0;
            const double lane = .23 + ((arc.rank >> 14) % 37) * .071;
            std::array<double, samples> displacement{};
            double scale = .35;
            for (size_t i = 0; i < samples; ++i) {
                const double t = static_cast<double>(i + 1) / (samples + 1);
                const double field = MapGenLandformOutline::BankNoise(frequency * t + lane, lane, arc.rank);
                displacement[i] = 4 * t * (1 - t) * (.18 * sign + field);
                scale = (std::max)(scale, std::abs(displacement[i]));
            }
            guide.reserve(samples + 2);
            guide.push_back(begin);
            for (size_t i = 0; i < samples; ++i) {
                const double along = length * static_cast<double>(i + 1) / (samples + 1);
                guide.push_back(guidePoint(along, amplitude * displacement[i] / scale));
            }
            guide.push_back(end);
        } else {
            const int family = (arc.rank >> 19) % 3;
            const double peak = .30 + ((arc.rank >> 23) % 21) / 100.0;
            guide = {begin, guidePoint(length*peak*.55,sign*amplitude*.65), guidePoint(length*peak,sign*amplitude),
                guidePoint(length*.82,sign*amplitude*.45), end};
            if (family == 1) {
                guide[1] = guidePoint(length*.24,sign*amplitude);
                guide[2] = guidePoint(length*.62,-sign*amplitude*.85);
                guide[3] = guidePoint(length*.84,-sign*amplitude*.45);
            } else if (family == 2) {
                guide[1] = guidePoint(length*.18,sign*amplitude*.25);
                guide[2] = guidePoint(length*.46,sign*amplitude);
                guide[3] = guidePoint(length*.76,sign*amplitude*.9);
            }
        }
        const auto distance=[](Point a,Point b){return std::hypot(a.first-b.first,a.second-b.second);};
        std::vector<Piece> path;
        std::vector<int> incoming;
        int budget=1800,solutions=0;bool accepted=false;
        std::vector<Piece> prefix,suffix;std::vector<int> prefixIn,suffixIn;
        std::set<int> contextUsed(arc.ids.begin(),arc.ids.end());
        const auto pieceLength=[&](const Piece& p,int in) {
            const auto& a=shapes[p.slot].link.ends[in],b=shapes[p.slot].link.ends[in^1];
            return std::hypot(b.x+.5*DX[b.dir]-a.x-.5*DX[a.dir],b.y+.5*DY[b.dir]-a.y-.5*DY[a.dir]);
        };
        auto previous=next(arc.ids.front(),arc.in.front());double prefixLength=0;
        for(int k=0;k<12 && previous.first>=0 && (control.preserveBendWidth || prefixLength<10);++k) {
            const auto& p=pieces[previous.first];
            if(p.slot>control.maximumSlot || !contextUsed.insert(previous.first).second
                || !(control.contextPiece ? control.contextPiece(previous.first) : holds(p)))break;
            const int in=previous.second^1;prefixLength+=pieceLength(p,in);
            prefix.insert(prefix.begin(),p);prefixIn.insert(prefixIn.begin(),in);
            previous=next(previous.first,previous.second^1);
        }
        auto following=next(arc.ids.back(),arc.in.back()^1);double suffixLength=0;
        for(int k=0;k<12 && following.first>=0 && (control.preserveBendWidth || suffixLength<10);++k) {
            const auto& p=pieces[following.first];
            if(p.slot>control.maximumSlot || !contextUsed.insert(following.first).second
                || !(control.contextPiece ? control.contextPiece(following.first) : holds(p)))break;
            suffixLength+=pieceLength(p,following.second);suffix.push_back(p);suffixIn.push_back(following.second);
            following=next(following.first,following.second^1);
        }
        auto oldContext=prefix;auto oldContextIn=prefixIn;
        oldContext.insert(oldContext.end(),old.begin(),old.end());oldContextIn.insert(oldContextIn.end(),arc.in.begin(),arc.in.end());
        oldContext.insert(oldContext.end(),suffix.begin(),suffix.end());oldContextIn.insert(oldContextIn.end(),suffixIn.begin(),suffixIn.end());
        const auto beforeStyle=measure(oldContext,oldContextIn);
        const double beforeExcess = excess(oldContext, oldContextIn, prefix.size(), prefix.size() + old.size());
        // The editable flank can be short even when it belongs to a long
        // run across a fixed ramp. Keep its own score and let the caller
        // measure the combined wall when the replacement is staged.
        if(!shorten && !fixedRamp && control.repairStyleRuns && beforeExcess<=1e-7)continue;
        const auto returnDepth = [&](const std::vector<Point>& line, size_t edited) {
            double depth = 0;
            const size_t first = prefix.size(), last = first + edited;
            for (size_t begin = 0; begin < last; ++begin) {
                const size_t endLimit = (std::min)(line.size() - 1, begin + MapGenPathStyle::ShoreReturnMaxPieces);
                double deepest = 0;
                for (size_t end = (std::max)(begin + 4, first + 1); end <= endLimit; ++end)
                    deepest = (std::max)(deepest, MapGenPathStyle::ShoreReturnDepth(line, begin, end));
                depth += deepest;
            }
            return depth;
        };
        const double beforeReturns = control.preserveBendWidth ? returnDepth(polygonOf(oldContext,oldContextIn),old.size()) : 0;
        if(stats)++stats->arcs;
        const double allowedExcess = fixedRamp ? beforeExcess+arc.rampExcess
            : control.repairStyleRuns ? (std::max)(1e-7,beforeExcess-(shorten?0:1e-7)) : 1e-7;
        auto prefixLine=polygonOf(prefix,prefixIn);if(prefixLine.empty())prefixLine.push_back(begin);
        const double offsetCost = smoothBends ? -2.25 : (oldOffsets < 2 ? -.7 : -.15);
        const double cornerCost = smoothBends ? 2.1 : 1.5;

        const int reach = control.cliffs ? 5 : 4;
        const int cellLeft = oldCells.begin()->first - reach, cellRight = oldCells.rbegin()->first + reach;
        int cellTop = oldCells.begin()->second, cellBottom = cellTop;
        for (const auto& cell : oldCells) {
            cellTop = (std::min)(cellTop, cell.second);
            cellBottom = (std::max)(cellBottom, cell.second);
        }
        cellTop -= reach;
        cellBottom += reach;
        const int cellWidth = cellRight - cellLeft + 1;
        const auto cellIndex = [&](int x, int y) { return x - cellLeft + (y - cellTop) * cellWidth; };
        // Cache the exact Chebyshev neighborhood and test each reachable
        // frame coordinate once per draft. Accepted edits end this search.
        std::vector<uint8_t> eligibleFrames(static_cast<size_t>(cellWidth) * (cellBottom - cellTop + 1));
        for (const auto& cell : oldCells)
            for (int y = cell.second - reach; y <= cell.second + reach; ++y) {
                auto row = eligibleFrames.begin() + cellIndex(cell.first - reach, y);
                std::fill(row, row + 2 * reach + 1, 1);
            }
        const auto frameFits = [&](XY at) {
            if (at.first < cellLeft || at.first > cellRight || at.second < cellTop || at.second > cellBottom)
                return false;
            auto& result = eligibleFrames[cellIndex(at.first, at.second)];
            if (result == 1) result = eligible(at, oldCells) ? 2 : 0;
            return result == 2;
        };
        std::vector<std::vector<uint8_t>> placementCache(shapes.size());
        std::vector<uint8_t> occupied(eligibleFrames.size());
        const auto fits = [&](int slot, int x, int y) {
            const auto& frames = shapes[slot].frames;
            const int xx = x + frames.front().x, yy = y + frames.front().y;
            if (xx < cellLeft || xx > cellRight || yy < cellTop || yy > cellBottom) return false;
            auto& grid = placementCache[slot];
            if (grid.empty()) grid.resize(eligibleFrames.size());
            auto& cached = grid[cellIndex(xx, yy)];
            if (!cached) {
                const bool clear = std::all_of(frames.begin(), frames.end(), [&](const auto& frame) {
                    return frameFits({x + frame.x, y + frame.y});
                }) && (!control.placementFits || control.placementFits(slot, x, y, oldCells));
                cached = clear ? 2 : 1;
            }
            return cached == 2;
        };
        const auto validate=[&]() {
            if(stats)++stats->goals;
            int cornerRun=0, offsets=0, backLegs=0;
            double lateral=0, backwardDistance=0;
            bool previousBack=false;
            for(size_t k=0;k<path.size();++k) {
                const auto&p=path[k];const auto&a=shapes[p.slot].link.ends[incoming[k]],b=shapes[p.slot].link.ends[incoming[k]^1];
                offsets += offset(p.slot);
                cornerRun=(a.dir^2)==b.dir?0:cornerRun+1;if(cornerRun>2){if(stats)++stats->corners;return false;}
                const double x=b.x+.5*DX[b.dir]-a.x-.5*DX[a.dir],y=b.y+.5*DY[b.dir]-a.y-.5*DY[a.dir];
                const double advance = x * tx + y * ty;
                const bool back = advance < -.45;
                if (back) backwardDistance -= advance;
                backLegs += back && !previousBack;
                previousBack = back;
                const double px=p.x+b.x+.5*DX[b.dir]-begin.first,py=p.y+b.y+.5*DY[b.dir]-begin.second;
                lateral=(std::max)(lateral,std::abs(px*nx+py*ny));
            }
            if (shorten) {
                if (lateral > (std::min)(2.5, arc.returnDepth * .55)) return false;
            } else {
                if (backLegs > 1 || lateral < (beforeExcess > 0 || fixedRamp ? .4 : 1.0)) return false;
                if (smoothBends && (backwardDistance > 1.5
                    || (!control.repairStyleRuns && offsets < (std::max)(1, oldOffsets)))) return false;
            }
            for(const auto at:polygonOf(path,incoming))
                if(DistanceToLine(at,originalLine)>maxDeviation)return false;
            // Compare complete context windows across both native joins.
            // A legal native alternative may retain difficult windows; it
            // must improve their geometry rather than pass an absolute cap.
            auto context=prefix;auto contextIn=prefixIn;
            context.insert(context.end(),path.begin(),path.end());contextIn.insert(contextIn.end(),incoming.begin(),incoming.end());
            context.insert(context.end(),suffix.begin(),suffix.end());contextIn.insert(contextIn.end(),suffixIn.begin(),suffixIn.end());
            if(!control.cliffs) {
                const auto types=typesOf(context);
                for(size_t k=2;k<types.size();++k)if(types[k]==types[k-1] && types[k]==types[k-2]
                    && k>=prefix.size() && k-2<prefix.size()+path.size()) {
                    if(stats)++stats->runs;return false;
                }
            }
            const auto afterStyle=measure(context,contextIn);
            const double afterExcess = excess(context, contextIn, prefix.size(), prefix.size() + path.size());
            if(afterExcess>allowedExcess){if(stats)++stats->runs;return false;}
            if (control.preserveBendWidth) {
                const double afterReturns = returnDepth(polygonOf(context,contextIn),path.size());
                if (afterReturns > beforeReturns + 1e-7 || (shorten && afterReturns >= beforeReturns - 1e-7))
                    return false;
            }
            const double beforeMean=beforeStyle.penalty/(std::max)(1,beforeStyle.windows);
            const double afterMean=afterStyle.penalty/(std::max)(1,afterStyle.windows);
            const double beforeRatio=double(beforeStyle.monotonous)/(std::max)(1,beforeStyle.windows);
            const double afterRatio=double(afterStyle.monotonous)/(std::max)(1,afterStyle.windows);
            if(!shorten && !fixedRamp && beforeExcess<1e-7 && (afterRatio>beforeRatio+.025 || (beforeStyle.monotonous>0
                && afterMean>beforeMean*.85-.015))) {
                if(stats)++stats->runs;return false;
            }
            auto polygon=originalLine;const auto line=polygonOf(path,incoming);polygon.insert(polygon.end(),line.rbegin(),line.rend());
            double l=begin.first,r=l,t=begin.second,b=t;
            for(const auto&p:polygon){l=(std::min)(l,p.first);r=(std::max)(r,p.first);t=(std::min)(t,p.second);b=(std::max)(b,p.second);}
            std::set<XY> swept;
            for(int y=static_cast<int>(std::floor(t))-1;y<=static_cast<int>(std::ceil(b))+1;++y)
            for(int x=static_cast<int>(std::floor(l))-1;x<=static_cast<int>(std::ceil(r))+1;++x)
                if(Inside(polygon,x,y))swept.emplace(x,y);
            if(++solutions>10)return false;
            if(stats)++stats->commits;
            const bool valid=commit(arc.ids,path,swept);
            if(valid && stats) {
                stats->offsets += offsets - oldOffsets;
                stats->returns += backLegs > 0;
                stats->lateral += lateral >= 1.75;
                stats->shortened += shorten;
            }
            return valid;
        };
        const MotifKey motifKey = motifBetween(start,goal,shorten);
        if (balanceShoreSites) {
            const auto tryExamples = [&](const Motifs& catalogue) {
                auto known = catalogue.find(motifKey);
                // The same native ends can enclose a shallower return.
                // The narrow-return proof still measures the whole bend.
                if (known == catalogue.end() && shorten) known = catalogue.find(motifBetween(start,goal,false));
                if (known == catalogue.end()) return;
                const auto& alternatives = known->second;
                for (size_t i = 0; i < alternatives.size() && !accepted; ++i) {
                    const auto& steps = alternatives[(arc.rank+i)%alternatives.size()];
                    bool clear = true;
                    for (const auto& step : steps) {
                        Piece p{start.x+step.x,start.y+step.y,step.slot,first.base};
                        if (!fits(p.slot,p.x,p.y)) { clear = false; break; }
                        const auto& frames = shapes[p.slot].frames;
                        if (std::any_of(frames.begin(),frames.end(),[&](const auto& f) {
                            return occupied[cellIndex(p.x+f.x,p.y+f.y)] != 0;
                        })) { clear = false; break; }
                        for (const auto& f : frames) occupied[cellIndex(p.x+f.x,p.y+f.y)] = 1;
                        path.push_back(p);
                        incoming.push_back(step.in);
                    }
                    if (clear) accepted = validate();
                    for (const auto& p : path) for (const auto& f : shapes[p.slot].frames)
                        occupied[cellIndex(p.x+f.x,p.y+f.y)] = 0;
                    path.clear();
                    incoming.clear();
                }
            };
            tryExamples(motifs);
            // Keep the established choices first. The extended river
            // catalogue can save a path search when those images collide.
            if (!accepted && !riverExamples.empty()) tryExamples(riverExamples);
            if (!accepted && !bankShoulders.empty()) tryExamples(bankShoulders);
        }
        if (accepted) {
            ++changed;
            stripChanges += arc.strip;
            if (stats) ++stats->accepted;
            continue;
        }
        if (!canSearch(arc)) continue;
        // Geometry-only reverse reachability is an admissible pruning bound.
        // Collision, art and topology checks still apply to every forward step.
        using State=std::tuple<int,int,int,int>;
        const int left = (std::min)(start.x, goal.x) - 7, right = (std::max)(start.x, goal.x) + 7;
        const int top = (std::min)(start.y, goal.y) - 7, bottom = (std::max)(start.y, goal.y) + 7;
        const int width = right - left + 1;
        const auto stateIndex = [&](int x, int y, int dir, int side) {
            return (x - left + (y - top) * width) * 8 + portIndex(dir, side);
        };
        const auto inBounds = [&](int x, int y) { return x >= left && x <= right && y >= top && y <= bottom; };
        std::vector<int8_t> remaining(static_cast<size_t>(width) * (bottom - top + 1) * 8, -1);
        std::vector<uint8_t> visited(remaining.size());
        const auto remainingSteps = [&](int x, int y, int dir, int side) -> int {
            return inBounds(x, y) ? remaining[stateIndex(x, y, dir, side)] : -1;
        };
        const auto surveyReturn = [&] {
            std::vector<State> queue{{goal.x+DX[goal.dir],goal.y+DY[goal.dir],goal.dir^2,goal.side}};
            remaining[stateIndex(goal.x + DX[goal.dir], goal.y + DY[goal.dir], goal.dir ^ 2, goal.side)] = 0;
            for(size_t q=0;q<queue.size();++q) {
                const auto [x, y, dir, side] = queue[q];
                const int depth = remaining[stateIndex(x, y, dir, side)];
                if(depth>=17)continue;
                for (const auto [slot, in] : byOutput[portIndex(dir ^ 2, side)]) {
                    const auto&a=shapes[slot].link.ends[in],b=shapes[slot].link.ends[in^1];
                    const int ox=x+DX[dir]-b.x,oy=y+DY[dir]-b.y;
                    const int xx = ox + a.x, yy = oy + a.y;
                    if (!inBounds(xx, yy)) continue;
                    auto& distance = remaining[stateIndex(xx, yy, a.dir, a.side)];
                    if (distance >= 0 || !fits(slot, ox, oy)) continue;
                    distance = static_cast<int8_t>(depth + 1);
                    queue.emplace_back(xx, yy, a.dir, a.side);
                }
            }
        };
        surveyReturn();
        struct Option { Piece p; int in, phase; double rank; };
        std::array<std::vector<Option>, 19> optionsAtDepth;
        auto partial = prefixLine;
        auto partialTypes = typesOf(prefix);
        auto partialDistance = MapGenPathStyle::Detail::Distances(partial);
        const auto append = [&](Point point, int type) {
            const auto offset = MapGenPathStyle::Detail::Minus(point, partial.back());
            partialDistance.push_back(partialDistance.back() + MapGenPathStyle::Detail::Length(offset));
            partial.push_back(point);
            partialTypes.push_back(type);
        };
        const auto remove = [&] {
            partialDistance.pop_back();
            partial.pop_back();
            partialTypes.pop_back();
        };
        const auto grow=[&](auto&&self,int x,int y,int dir,int side,int phase,int cornerRun,bool stripOnly)->void {
            if(accepted || --budget<0 || --totalBudget<0 || solutions>10)return;
            if(path.size()>18)return;
            const int reachable = remainingSteps(x, y, dir, side);
            if (reachable < 0 || reachable + path.size() > 19) return;
            auto& options = optionsAtDepth[path.size()];
            options.clear();
            for (const auto [slot, in] : byInput[portIndex(dir, side)]) {
                const auto&a=shapes[slot].link.ends[in];
                // Alternating offsets can turn a coast without the square
                // jog produced by a pair of corner pieces.
                if (!path.empty() && offset(slot) && offset(path.back().slot)
                    && ((!smoothBends && !control.repairStyleRuns) || geometry[slot] == geometry[path.back().slot])) continue;
                if(!control.cliffs) {
                    int repeated=0;
                    for(auto prior=path.rbegin();prior!=path.rend() && geometry[prior->slot]==geometry[slot];++prior)++repeated;
                    if(repeated==static_cast<int>(path.size()))for(auto prior=prefix.rbegin();prior!=prefix.rend()
                        && geometry[prior->slot]==geometry[slot];++prior)++repeated;
                    if(repeated>=2)continue;
                }
                const auto& out=shapes[slot].link.ends[in^1];
                if(stripOnly && (out.dir!=goal.dir || a.side!=out.side || (a.dir^2)!=out.dir))continue;
                const int consecutiveTurns=(a.dir^2)==out.dir?0:cornerRun+1;if(consecutiveTurns>2)continue;
                Piece p{x-a.x,y-a.y,slot,first.base};bool clear=true;
                if(!fits(slot,p.x,p.y))continue;
                for(const auto&f:shapes[slot].frames) {
                    if (occupied[cellIndex(p.x + f.x, p.y + f.y)]) { clear = false; break; }
                }
                if(!clear)continue;
                const auto&e=shapes[slot].link.ends[in^1];const Point at{p.x+e.x+.5*DX[e.dir],p.y+e.y+.5*DY[e.dir]};
                const int nextReach = remainingSteps(p.x + e.x + DX[e.dir], p.y + e.y + DY[e.dir], e.dir ^ 2, e.side);
                if (nextReach < 0 || nextReach + path.size() + 1 > 19) continue;
                if(stripOnly && ((at.first-end.first)*DX[goal.dir]+(at.second-end.second)*DY[goal.dir])>0)continue;
                int nextPhase=phase;while(nextPhase+1<static_cast<int>(guide.size()) && distance(at,guide[nextPhase])<2.3)++nextPhase;
                append(at, geometry[slot]);
                const bool legal = MapGenPathStyle::RunExcess(partial, partialTypes, control.maxDirectionRun,
                    control.maxGeometryRun, prefix.size(), size_t(-1), 0, control.cliffs, &corners) <= allowedExcess;
                const auto nativeTail = legal ? MapGenPathStyle::TailNativeMeasure(partial, partialDistance, angles, partialTypes)
                                              : MapGenPathStyle::Window{};
                remove();
                if (!legal) continue;
                int types[4] = {geometry[slot]};
                int distinct = 1;
                for (size_t k = path.size() > 5 ? path.size() - 5 : 0; k < path.size() && distinct < 4; ++k) {
                    const int type = geometry[path[k].slot];
                    if (std::find(types, types + distinct, type) == types + distinct) types[distinct++] = type;
                }
                const double typePenalty = (4 - distinct) * .25;
                const double shapeCost = offset(slot) ? offsetCost : ((a.dir ^ 2) == e.dir ? .4 : cornerCost);
                const double guideCost = shorten ? DistanceToLine(at, guide) : distance(at, guide[nextPhase]);
                const double score=guideCost*3+distance(at,end)*.35+typePenalty
                    +nativeTail.penalty*(smoothBends ? 5.0 : 9.0)-nativeTail.angleCoverage*(smoothBends ? 1.0 : 2.0)
                    +shapeCost
                    +(!path.empty() && geometry[path.back().slot]==geometry[slot]?3:0)
                    +nextReach*.2
                    +(MapGenHills::Hash(p.x,p.y,arc.rank+slot)%100)*.004;
                options.push_back({p,in,nextPhase,score});
            }
            std::sort(options.begin(),options.end(),[](const Option&a,const Option&b){return a.rank<b.rank;});
            for(const auto&o:options) {
                const auto&p=o.p;const auto&e=shapes[p.slot].link.ends[o.in^1];
                const auto&input=shapes[p.slot].link.ends[o.in];
                const int state = stateIndex(p.x + e.x + DX[e.dir], p.y + e.y + DY[e.dir], e.dir ^ 2, e.side);
                if (visited[state]) continue;
                visited[state] = 1;
                for (const auto& f : shapes[p.slot].frames)
                    occupied[cellIndex(p.x + f.x, p.y + f.y)] = 1;
                path.push_back(p);incoming.push_back(o.in);
                append(portPoint(p, o.in ^ 1), geometry[p.slot]);
                if(p.x+e.x==goal.x && p.y+e.y==goal.y && e.dir==goal.dir && e.side==goal.side
                    && path.size()>=(shorten?2u:control.repairStyleRuns?3u:4u)) {
                    accepted = validate();
                    if (accepted && balanceShoreSites) {
                        auto& alternatives = motifs[motifKey];
                        if (alternatives.size() < 4) {
                            std::vector<MotifStep> steps;
                            steps.reserve(path.size());
                            for (size_t i = 0; i < path.size(); ++i)
                                steps.push_back({path[i].x-start.x,path[i].y-start.y,path[i].slot,incoming[i]});
                            alternatives.push_back(std::move(steps));
                        }
                    }
                }
                else self(self,p.x+e.x+DX[e.dir],p.y+e.y+DY[e.dir],e.dir^2,e.side,o.phase,
                          (input.dir^2)==e.dir?0:cornerRun+1,stripOnly);
                path.pop_back();incoming.pop_back();
                remove();
                for (const auto& f : shapes[p.slot].frames)
                    occupied[cellIndex(p.x + f.x, p.y + f.y)] = 0;
                visited[state] = 0;
                if(accepted || budget<=0 || totalBudget<=0)break;
            }
        };
        // Long straight coasts need the same broad bends as mixed arcs.
        // Offset-only strips cannot turn through a native corner at all.
        const int beforeBudget = totalBudget;
        if(totalBudget>control.totalBudget/4) {
            budget = shorten && cappedReturns ? (std::min)(control.arcBudget, returnBudget) : control.arcBudget;
            grow(grow,start.x,start.y,start.dir,start.side,1,0,false);
        }
        if (shorten && cappedReturns) returnBudget -= beforeBudget - totalBudget;
        if(!accepted && (start.dir^2)==goal.dir && start.side==goal.side && (!shorten || returnBudget > 0)) {
            budget = shorten && cappedReturns ? (std::min)(control.arcBudget/2, returnBudget) : control.arcBudget/2;
            const int beforeStrip = totalBudget;
            grow(grow,start.x,start.y,start.dir,start.side,1,0,true);
            if (shorten && cappedReturns) returnBudget -= beforeStrip - totalBudget;
        }
        changed+=accepted;
        stripChanges+=accepted && arc.strip;
        if(stats)stats->accepted+=accepted;
    }
    return changed;
}
}
