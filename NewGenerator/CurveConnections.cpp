#include "CurveConnections.h"

#include "TerrainRules/BoundaryRules.h"
#include <algorithm>
#include <map>
#include <set>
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
        return std::ranges::find(contour.Edges(),RimEdge{port.cell,CliffOutward(port)});
    };
    const auto entry=at(0),exit=at(1);
    if (entry==contour.Edges().end() || exit==contour.Edges().end())
        throw std::runtime_error("projected curve changed a fixed interval");
    const int first=static_cast<int>(entry-contour.Edges().begin()),last=static_cast<int>(exit-contour.Edges().begin());
    if (last<first && !contour.closed) throw std::runtime_error("fixed interval reversed on an open curve");
    return {first,last+(last<first ? static_cast<int>(contour.Edges().size()) : 0)};
}

void ConfirmCurveConnection(const MapDomain& ground,const Contour& contour,const CurveConnection& connection)
{
    const auto [first,last]=connection.cut;
    const int count=static_cast<int>(contour.Edges().size());
    if (!connection.Through()) {
        const bool start=connection.end==CurveConnection::End::Start;
        const auto port=connection.ports[start];
        if (contour.closed || !count || connection.datum!=contour.low || !ground.Contains(port.cell)
            || Across(port)!=PortAtEdge(start ? contour.Edges().front() : contour.Edges().back(),start))
            throw std::runtime_error("fixed terminal no longer matches its curve endpoint");
        return;
    }
    if (connection.datum!=contour.low || first<0 || first>=count || last<first || last-first>=count
        || (!contour.closed && (first==0 || last>=count-1)))
        throw std::runtime_error("invalid original curve interval for a fixed insertion");
    const auto& entry=contour.Edges()[first];
    const auto& exit=contour.Edges()[last%count];
    if (connection.ports[0]!=PortAtEdge(entry,true) || connection.ports[1]!=PortAtEdge(exit,false))
        throw std::runtime_error("curve interval does not match both fixed ports");
    if (!ground.Contains(connection.ports[0].cell) || !ground.Contains(connection.ports[1].cell))
        throw std::runtime_error("fixed curve port is outside the map");
}

std::vector<Contour> CutFixedSeams(std::vector<Contour> contours,std::span<const BoundaryJunction> junctions)
{
    if (junctions.empty()) return contours;
    std::set<RimEdge> seams;
    for (const auto& junction : junctions) for (const auto& seam : junction.seams) {
        seams.insert(seam.edge);
        seams.insert({seam.edge.Low(),seam.edge.outward^2});
    }
    std::vector<Contour> result;
    for (auto& contour : contours) {
        const auto& edges=contour.Edges();
        const auto cut=std::ranges::find_if(edges,[&](auto edge) { return seams.contains(edge); });
        if (cut==edges.end()) { result.push_back(std::move(contour)); continue; }
        const auto start=contour.closed ? static_cast<std::size_t>(cut-edges.begin()) : 0;
        std::vector<RimEdge> path;
        for (std::size_t i=0; i<edges.size(); ++i) {
            const auto edge=edges[(i+start)%edges.size()];
            if (seams.contains(edge)) {
                if (!path.empty()) result.emplace_back(contour.low,false,std::move(path),contour.waterRegion,contour.heightStep);
                path.clear();
            } else path.push_back(edge);
        }
        if (!path.empty()) result.emplace_back(contour.low,false,std::move(path),contour.waterRegion,contour.heightStep);
    }
    return result;
}

void CaptureJunctionSources(std::span<BoundaryJunction> junctions,std::span<const Contour> relief,
    std::span<const Contour> shores,std::span<const Contour> originalRelief,std::span<const Contour> originalBanks)
{
    using Station=std::pair<std::size_t,std::size_t>;
    std::map<RimEdge,Station> original[2];
    std::set<RimEdge> retained;
    for (auto curves : {relief,shores}) for (const auto& c : curves)
        retained.insert(c.Edges().begin(),c.Edges().end());
    for (bool bank : {false,true}) {
        const auto guides=bank ? originalBanks : originalRelief;
        for (std::size_t i=0; i<guides.size(); ++i) {
            const auto& edges=guides[i].Edges();
            for (std::size_t k=0; k<edges.size(); ++k) original[bank].emplace(edges[k],Station{i,k});
        }
    }
    for (auto& j : junctions) {
        j.sources.clear();
        for (const auto& c : j.bindings) {
            const bool wet=c.contour>=relief.size();
            const auto& path=(wet ? shores[c.contour-relief.size()] : relief[c.contour]).Edges();
            const bool start=c.Uses(1);
            // A shared arc inherits the river bank, or the encroaching lake cliff.
            // Follow the incident path away from the socket to its first surviving edge.
            for (std::size_t i=0; i<path.size(); ++i) {
                const auto& edge=path[start ? i : path.size()-1-i];
                const bool bank=wet && original[1].contains(edge);
                const auto hit=original[bank].find(edge);
                if (hit==original[bank].end()) continue;
                const auto [guide,k]=hit->second;
                const auto& parent=(bank ? originalBanks : originalRelief)[guide];
                const auto& edges=parent.Edges();
                const auto n=edges.size();
                std::size_t count=0;
                while (count+1<n) {
                    if (!parent.closed && (start ? k==count : k+1+count==n)) break;
                    if (retained.contains(edges[(start ? k+n-count-1 : k+1+count)%n])) break;
                    ++count;
                }
                const auto first=start ? (k+n-count)%n : k+1;
                j.sources.push_back({bank,guide,k,n,first,first+count});
                break;
            }
        }
        if (j.sources.size()!=j.bindings.size())
            throw std::runtime_error("terminal lost every anchor on its original guide");
    }
}

void BindJunctions(const MapDomain& domain,std::span<BoundaryJunction> junctions,
    std::span<const Contour> relief,std::span<const Contour> shores)
{
    if (junctions.empty()) return;
    using Key=std::tuple<BoundaryFamily,int,CliffPort>;
    std::map<Key,CurveConnection> open;
    for (std::size_t i=0; i<relief.size()+shores.size(); ++i) {
        const auto& c=i<relief.size() ? relief[i] : shores[i-relief.size()];
        if (c.closed || c.Edges().empty()) continue;
        for (const bool start : {true,false}) {
            const auto port=Across(PortAtEdge(start ? c.Edges().front() : c.Edges().back(),start));
            const auto family=ProfileFor(c).family;
            const int station=start ? -1 : static_cast<int>(c.Edges().size());
            CurveConnection connection{i,c.low,{station,station},{port,port}};
            connection.straightApproach=1;
            connection.end=start ? CurveConnection::End::Start : CurveConnection::End::Finish;
            if (!open.emplace(Key{family,c.low,port},connection).second)
                throw std::runtime_error("two curves claim one terminal");
        }
    }
    for (auto& junction : junctions) {
        std::vector<CurveConnection> bindings;
        for (const auto& socket : junction.shape->sockets) {
            const auto port=At(socket.port,junction.origin);
            const auto match=open.find({socket.family,junction.datum+socket.level,port});
            if (match==open.end()) throw std::runtime_error("unbound native terminal at ("+
                std::to_string(port.cell.x)+","+std::to_string(port.cell.y)+")");
            const auto id=match->second.contour;
            ConfirmCurveConnection(domain,id<relief.size() ? relief[id] : shores[id-relief.size()],match->second);
            bindings.push_back(match->second);
            open.erase(match);
        }
        junction.bindings=std::move(bindings);
    }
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
        const auto& source=guides[binding.contour].Edges();
        const auto [first,last]=binding.cut;
        if (!anchors.emplace(Key{binding.contour,source.at(first)},i).second)
            throw std::runtime_error("two fixed insertions claim the same original anchor");
        ends.push_back(source[last%source.size()]);
        lengths[i]=last-first;
        binding.cut.first=-1;
    }
    for (std::size_t id=0; id<contours.size(); ++id) {
        auto& contour=contours[id];
        auto& edges=contour.edges_;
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
        if (binding.cut.first<=0 || binding.cut.last>=static_cast<int>(contours[binding.contour].Edges().size()))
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
