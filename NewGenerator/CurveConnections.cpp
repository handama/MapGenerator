#include "CurveConnections.h"

#include <algorithm>
#include <stdexcept>

namespace NewGenerator
{
CliffPort PortAtEdge(const RimEdge& edge,bool entering)
{
    return {edge.high,(edge.outward+(entering ? 3 : 1))%4,CliffSide(edge.outward)};
}

RimEdge ApproachEdge(CliffPort port,int distance)
{
    const auto step=Direction[port.facing];
    return {port.cell+Point{step.x*distance,step.y*distance},CliffOutward(port)};
}

CurveCut LocateFixedCurveCut(const Contour& contour,const std::array<CliffPort,2>& ports)
{
    const auto at=[&](int end) {
        const auto port=ports[end];
        return std::ranges::find(contour.edges,RimEdge{port.cell,CliffOutward(port)});
    };
    const auto entry=at(0),exit=at(1);
    if (entry==contour.edges.end() || exit==contour.edges.end())
        throw std::runtime_error("projected curve changed a fixed interval");
    const int first=static_cast<int>(entry-contour.edges.begin()),last=static_cast<int>(exit-contour.edges.begin());
    if (last<first && !contour.closed) throw std::runtime_error("fixed interval reversed on an open curve");
    return {first,last+(last<first ? static_cast<int>(contour.edges.size()) : 0)};
}

void ConfirmCurveConnection(const HeightField& ground,const Contour& contour,const CurveConnection& connection,
    std::span<const RimEdge> replacement)
{
    const auto [first,last]=connection.cut;
    const int count=static_cast<int>(contour.edges.size());
    if (connection.datum!=contour.low || first<0 || first>=count || last<first || last-first>=count
        || (!contour.closed && (first==0 || last>=count-1)))
        throw std::runtime_error("invalid original curve interval for a fixed insertion");
    const auto& entry=replacement.empty() ? contour.edges[first] : replacement.front();
    const auto& exit=replacement.empty() ? contour.edges[last%count] : replacement.back();
    if (connection.ports[0]!=PortAtEdge(entry,true) || connection.ports[1]!=PortAtEdge(exit,false))
        throw std::runtime_error("curve interval does not match both fixed ports");
    if (!ground.Contains(connection.ports[0].cell) || !ground.Contains(connection.ports[1].cell))
        throw std::runtime_error("fixed curve port is outside the map");
}

void BindCurveConnections(std::span<const Contour> guides,std::span<Contour> contours,std::span<CurveConnection> connections)
{
    if (connections.empty()) return;
    using Key=std::pair<std::size_t,RimEdge>;
    std::map<Key,std::size_t> anchors;
    std::vector<int> lengths(connections.size());
    std::vector<RimEdge> ends;
    ends.reserve(connections.size());
    for (std::size_t i=0; i<connections.size(); ++i) {
        auto& binding=connections[i];
        const auto& source=guides[binding.contour].edges;
        const auto [first,last]=binding.cut;
        if (!anchors.emplace(Key{binding.contour,source.at(first)},i).second)
            throw std::runtime_error("two fixed insertions claim the same original anchor");
        ends.push_back(source[last%source.size()]);
        lengths[i]=last-first;
        binding.cut.first=-1;
    }
    for (std::size_t id=0; id<contours.size(); ++id) {
        auto& contour=contours[id];
        auto& edges=contour.edges;
        const int count=static_cast<int>(edges.size());
        int rotate=0;
        std::vector<std::size_t> found;
        for (int i=0; i<count; ++i) {
            const auto match=anchors.find({id,edges[i]});
            if (match==anchors.end()) continue;
            const auto index=match->second;
            auto& binding=connections[index];
            binding.cut={i,i+lengths[index]};
            if (edges[binding.cut.last%count]!=ends[index])
                throw std::runtime_error("the original curve cut no longer preserves its two anchors");
            if (contour.closed && (!i || binding.cut.last>=count)) rotate=(binding.cut.last+1)%count;
            found.push_back(index);
        }
        if (!rotate) continue;
        std::rotate(edges.begin(),edges.begin()+rotate,edges.end());
        for (const auto i : found) {
            auto& cut=connections[i].cut;
            cut.first=(cut.first+count-rotate)%count;
            cut.last=cut.first+lengths[i];
        }
    }
    for (const auto& binding : connections)
        if (binding.cut.first<=0 || binding.cut.last>=static_cast<int>(contours[binding.contour].edges.size()))
            throw std::runtime_error("cannot locate both original anchors of a fixed insertion");
}

bool ConnectCurveInsertions(HeightField& ground,std::span<Contour> contours,std::span<CurveInsertion> inserts,
    int approach,const std::vector<bool>& protectedCells,CurveRegionValues* wet,WalkConnectivity* walking)
{
    const auto matches=[&](const ClearanceCell& cell) {
        return ground.Contains(cell.at) && ground.Level(cell.at)==cell.level
            && (!wet || wet->empty() || (*wet)[ground.Index(cell.at)]==cell.waterOwner);
    };
    auto protectedFootprint=protectedCells;
    protectedFootprint.resize(static_cast<std::size_t>(ground.Extent())*ground.Extent());
    std::vector<ClearanceCell> landings;
    for (const auto& insert : inserts)
        landings.insert(landings.end(),insert.landingClearance.begin(),insert.landingClearance.end());
    for (auto& insert : inserts) {
        if (insert.replacement.empty()) continue;
        auto locked=protectedFootprint;
        std::vector<CurveCut> cuts;
        std::vector<CurveConnection*> owners;
        std::size_t selected=0;
        for (auto& other : inserts) {
            if (&other!=&insert) for (const auto at : other.reservation)
                if (ground.Contains(at)) locked[ground.Index(at)]=true;
            if (other.connection.contour!=insert.connection.contour) continue;
            if (&other==&insert) selected=cuts.size();
            cuts.push_back(other.connection.cut);
            owners.push_back(&other.connection);
        }
        auto& contour=contours[insert.connection.contour];
        if (!ContourEditor(ground,contour,locked,wet,walking).ConnectCut(cuts,selected,insert.replacement,approach)) return false;
        for (std::size_t i=0; i<cuts.size(); ++i) owners[i]->cut=cuts[i];
    }
    if (landings.empty()) return true;
    for (const auto& insert : inserts) for (const auto at : insert.reservation)
        if (ground.Contains(at)) protectedFootprint[ground.Index(at)]=true;
    MakeContourRoom(ground,contours,landings,protectedFootprint,approach,{},wet,walking);
    if (!std::ranges::all_of(landings,matches)) return false;
    for (auto& insert : inserts) if (!insert.replacement.empty())
        insert.connection.cut=LocateFixedCurveCut(contours[insert.connection.contour],insert.connection.ports);
    return true;
}
}
