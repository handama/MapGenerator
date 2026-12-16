#include "CurveConnections.h"
#include "../MapGenerator/MapGenConnectionAudit.h"

#include "TerrainRules/BoundaryRules.h"
#include "TerrainRules/BoundaryWindows.h"
#include "TerrainRules/WalkConnectivity.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <limits>
#include <set>
#include <stdexcept>

namespace NewGenerator
{
std::vector<CurveStretch> CurveRecord::Stretches() const
{
    std::array<CurveEnd,2> ends{CurveEnd{freeEnds[0]},CurveEnd{freeEnds[1]}};
    std::vector<std::size_t> cuts;
    for (std::size_t i=0; i<links.size(); ++i) {
        const auto& link=links[i];
        if (link.arc.Through()) {
            const auto [first,last]=link.arc.cut;
            if (first<0 || first>=stations || first>last || last-first>=stations || (!closed && last>=stations))
                throw std::logic_error("invalid fixed interval on curve");
            cuts.push_back(i);
        } else {
            auto& end=ends[link.arc.Uses(0)];
            if (closed || end.binding) throw std::logic_error("invalid or duplicate curve terminal");
            end={link.stop ? CurveEnd::Stop : CurveEnd::Connected,i};
        }
    }
    if (cuts.empty()) {
        if (closed) return {};
        return {{0,stations,ends}};
    }
    std::ranges::sort(cuts,{},[&](std::size_t i){return links[i].arc.cut.first;});
    std::vector<CurveStretch> result;
    auto start=ends[0];
    int first=0;
    if (closed) {
        first=links[cuts.back()].arc.cut.last+1-stations;
        start={CurveEnd::Connected,cuts.back()};
    }
    for (auto i : cuts) {
        const auto& cut=links[i].arc.cut;
        if (first>cut.first) throw std::logic_error("overlapping fixed intervals on curve");
        const CurveEnd end{CurveEnd::Connected,i};
        result.push_back({first,cut.first,{start,end}});
        first=cut.last+1;
        start=end;
    }
    if (!closed) result.push_back({first,stations,{start,ends[1]}});
    return result;
}

struct FixtureLayout::Data {
    Entries entries;
    Curves curves;
    void Disconnect(FixtureId id) {
        auto& fixture=entries.at(id);
        if (fixture.ports.empty()) return;
        std::set<CurveId> touched;
        for (const auto& [socket,tip] : fixture.ports) touched.insert(tip.curve);
        for (auto key : touched) {
            auto& line=curves.at(key);
            std::erase_if(line.links,[&](const CurveBinding& link) {
                if (link.owner!=id) return false;
                if (!link.arc.Through()) line.freeEnds[link.arc.Uses(0)]=CurveEnd::Pending;
                return true;
            });
            for (std::size_t i=0; i<line.links.size(); ++i) {
                const auto& link=line.links[i];
                for (int side : {0,1}) if (link.arc.Uses(side))
                    entries.at(link.owner).ports.at({key.family,link.Socket(side)}).binding=i;
            }
        }
        fixture.ports.clear();
    }
    std::optional<FixedSpace> combined,established;
    std::optional<FixtureObstacles> obstacles;
    // Completed passes only. Live and withdrawn pieces use their own
    // native footprint index until the whole pass is accepted.
    std::set<SocketJoin> joined;
};

const FixtureLayout::Entries& FixtureLayout::Items() const
{
    static const Entries empty;
    return data_ ? data_->entries : empty;
}

const FixtureLayout::Curves& FixtureLayout::Lines() const
{
    static const Curves empty;
    return data_ ? data_->curves : empty;
}

void FixtureLayout::Connect(Curves curves)
{
    // Assemble and validate both directions before publishing either.
    std::map<FixtureId,decltype(FixedFixture::ports)> inverse;
    for (const auto& [key,line] : curves) {
        line.Stretches();
        for (std::size_t i=0; i<line.links.size(); ++i) {
            const auto& link=line.links[i];
            if (!Items().contains(link.owner)) throw std::logic_error("curve endpoint has no declared fixture");
            if (link.arc.contour!=key.index) throw std::logic_error("fixture belongs to a different curve");
            for (int side : {0,1}) if (link.arc.Uses(side)) {
                const FixtureSocket socket{key.family,link.Socket(side)};
                if (!inverse[link.owner].emplace(socket,CurveTip{key,i,side}).second)
                    throw std::logic_error("two curve endpoints use one fixture port");
            }
        }
    }
    auto& data=Write();
    data.curves=std::move(curves);
    for (auto& [id,fixture] : data.entries) {
        fixture.ports.clear();
        const auto found=inverse.find(id);
        if (found!=inverse.end()) fixture.ports.swap(found->second);
    }
}

FixtureObstacles::FixtureObstacles(const FixtureLayout& layout)
{
    std::map<SocketKey,CurveId> assigned;
    for (const auto& [line,record] : layout.Lines()) for (const auto& link : record.links)
        for (int end : {0,1}) if (link.arc.Uses(end)) {
            const auto seam=link.arc.ports[end];
            const SocketKey key{link.owner,seam};
            auto [it,added]=connected_.emplace(std::pair{line,Across(seam)},key);
            if (!added && it->second!=key) throw std::logic_error("ambiguous fixed curve terminal");
            if (!assigned.emplace(key,line).second) throw std::logic_error("ambiguous fixed socket");
        }
    for (const auto& [id,object] : layout.Items()) {
        for (auto p : object.body) if (!object.overlays.contains(p)) {
            auto& frame=coverage_[p];
            if (frame.solid) frame.owner.reset();
            else frame.owner=id;
            frame.solid=true;
            frame.socketFace=object.socketFaces.contains(p);
        }
        for (const auto& [port,room] : object.portSpace) {
            declared_.insert({id,port});
            Claim use{{id,port},{}};
            if (auto it=assigned.find(use.key); it!=assigned.end()) {
                use.line=it->second;
                if (layout.Joined({*use.line,use.key})) continue;
            }
            for (auto p : room) coverage_[p].users.push_back(use);
        }
    }
}

bool FixtureObstacles::OwnsFrame(Point p,const std::array<CliffPort,2>& sockets) const
{
    const auto it=coverage_.find(p);
    if (it==coverage_.end() || !it->second.owner || sockets[0]==sockets[1]) return false;
    const auto owner=*it->second.owner;
    return declared_.contains({owner,sockets[0]}) && declared_.contains({owner,sockets[1]});
}

std::optional<SocketKey> FixtureObstacles::Socket(CurveId line,CliffPort mate) const
{
    const auto it=connected_.find({line,mate});
    if (it==connected_.end()) return {};
    return it->second;
}

ArcAccess FixtureObstacles::Between(CurveId line,CliffPort first,CliffPort last) const
{
    return {{Socket(line,first),Socket(line,last)}};
}

bool FixtureLayout::Joined(const SocketJoin& contact) const
{
    if (!data_) return false;
    if (data_->joined.contains(contact)) return true;
    // Two actual sockets meeting across one seam have no ordinary
    // first piece. Removing either binding reopens the other.
    const auto it=Lines().find(contact.line);
    if (it==Lines().end()) return false;
    const auto opposite=Across(contact.key.port);
    for (const auto& link : it->second.links) for (int end : {0,1})
        if (link.arc.Uses(end) && link.arc.ports[end]==opposite &&
            Items().at(link.owner).body.contains(opposite.cell)) return true;
    return false;
}

void FixtureLayout::CommitJoins(std::span<const SocketJoin> contacts)
{
    auto& data=Write();
    data.joined.insert(contacts.begin(),contacts.end());
}

const FixtureObstacles& FixtureLayout::Obstacles() const
{
    static const FixtureObstacles empty(FixtureLayout{});
    if (!data_) return empty;
    if (!data_->obstacles) data_->obstacles.emplace(*this);
    return *data_->obstacles;
}

const FixedSpace& FixtureLayout::All() const { return Collect(true); }
const FixedSpace& FixtureLayout::Established() const { return Collect(false); }

// A temporary edit mask is always projected from the live fixture. Port
// clearances are queried by socket and expire on joining, never baked here.
void MapDomain::ProtectFootprints(FixtureId::Kind kind,std::vector<bool>& occupied) const
{
    const auto add=[&](Point p) {
        if (Contains(p)) occupied[Index(p)]=true;
    };
    occupied.resize(static_cast<std::size_t>(Extent())*Extent());
    for (const auto& [owner,space] : fixtures.Items()) if (owner.kind==kind) {
        for (auto p : space.body) add(p);
        for (auto p : space.apron) add(p);
    }
}

FixedSpace FixtureLayout::GroundSpace() const
{
    auto projection=All();
    for (auto [p,z] : projection.overhead.Cells()) projection.clearance.insert(p);
    return projection;
}

const FixedSpace& FixtureLayout::Collect(bool includeSites) const
{
    static const FixedSpace empty;
    if (!data_) return empty;
    auto& result=includeSites ? data_->combined : data_->established;
    if (!result) {
        FixedSpace claims;
        for (const auto& [id,space] : data_->entries)
            if (includeSites || id.kind!=FixtureId::Crossing) claims.Add(space);
        result.emplace(std::move(claims));
    }
    return *result;
}

FixtureLayout::Data& FixtureLayout::Write()
{
    if (!data_) data_=std::make_shared<Data>();
    else if (data_.use_count()!=1) {
        auto next=std::make_shared<Data>();
        next->entries=data_->entries;
        next->curves=data_->curves;
        next->joined=data_->joined;
        data_=std::move(next);
    }
    data_->obstacles.reset();
    data_->combined.reset();
    data_->established.reset();
    return *data_;
}

void FixtureLayout::Set(FixtureId id,FixedSpace space)
{
    // Exclusive frames and attached ports have one owner. Validate
    // before replacing the declaration so a failure is atomic.
    for (const auto& [peer,other] : Items()) {
        if (id==peer) continue;
        // An overpass is a separate plane. A native frame, in
        // contrast, has exactly one owner on the tile layer.
        const auto& a=space.body;
        const auto& b=other.body;
        const auto& occupied=a.size()<b.size() ? b : a;
        for (auto p : a.size()<b.size() ? a : b) if (occupied.contains(p))
            throw std::runtime_error(SpaceConflict{p,"duplicate fixed body"}.Describe());
        const auto& landings=space.landings.size()<=other.landings.size() ? space.landings : other.landings;
        const auto& peerLandings=&landings==&space.landings ? other.landings : space.landings;
        for (auto [p,z] : landings.Cells()) {
            if (auto level=peerLandings.Plane(p); level && *level!=z)
                throw std::runtime_error(SpaceConflict{p,"incompatible landing heights"}.Describe());
        }
    }
    auto& data=Write();
    if (data.entries.contains(id)) data.Disconnect(id);
    data.entries.insert_or_assign(id,FixedFixture{std::move(space)});
}

void FixtureLayout::Erase(FixtureId id)
{
    if (!Items().contains(id)) return;
    auto& data=Write();
    data.Disconnect(id);
    data.entries.erase(id);
}

void FixtureLayout::Erase(FixtureId::Kind kind)
{
    if (std::ranges::none_of(Items(),[&](const auto& entry){return entry.first.kind==kind;})) return;
    auto& data=Write();
    for (const auto& [id,fixture] : data.entries) if (id.kind==kind) data.Disconnect(id);
    std::erase_if(data.entries,[&](const auto& item){return item.first.kind==kind;});
}

std::string_view FixtureId::Name() const
{
    constexpr std::array FixtureNames{"crossing","support","bridge","junction","ramp","node","water-bridge","island-head","return-grade"};
    return FixtureNames.at(kind);
}

void FixtureLayout::SaveLinks(const std::filesystem::path& directory,std::string_view stage) const
{
    const auto prefix=std::string(stage)+"-";
    std::ofstream curves,ports;
    for (auto out : {&curves,&ports}) out->exceptions(std::ios::failbit|std::ios::badbit);
    curves.open(directory/(prefix+"curve-ends.tsv"));
    ports.open(directory/(prefix+"fixture-ports.tsv"));
    constexpr std::array families{"boundary","path"};
    constexpr std::array kinds{"edge","stop","connected","pending"};
    curves<<"family\tcurve\tstations\tclosed\tfirst\tpast\tend\tstatus\tkind\tsource\tpart\tport\tx\ty\tfacing\tside\n";
    for (const auto& [id,line] : Lines()) {
        const auto prefixRow=[&] {
            curves<<families.at(id.family)<<'\t'<<id.index<<'\t'<<line.stations<<'\t'<<line.closed<<'\t';
        };
        const auto stretches=line.Stretches();
        if (stretches.empty()) {
            prefixRow();
            curves<<0<<'\t'<<line.stations<<"\t-1\tloop\t\t\t\t\t\t\t\t\n";
        }
        for (const auto& arc : stretches) for (int end : {0,1}) {
            const auto& tip=arc.ends[end];
            prefixRow();
            curves<<arc.first<<'\t'<<arc.past<<'\t'<<end<<'\t'<<kinds.at(tip.kind);
            if (tip.binding) {
                const auto& link=line.links.at(*tip.binding);
                const auto port=link.arc.ports[end^1];
                curves<<'\t'<<link.owner.Name()<<'\t'<<link.owner.source<<'\t'<<link.owner.part
                    <<'\t'<<link.Socket(end^1)<<'\t'<<port.cell.x<<'\t'<<port.cell.y<<'\t'<<port.facing<<'\t'<<port.side;
            } else curves<<"\t\t\t\t\t\t\t\t";
            curves<<'\n';
        }
    }
    ports<<"kind\tsource\tpart\tfamily\tport\tcurve\tend\tfirst\tlast\tx\ty\tfacing\tside\tjoined\treserved\n";
    for (const auto& [id,item] : Items()) for (const auto& [socket,tip] : item.ports) {
        const auto& link=Lines().at(tip.curve).links.at(tip.binding);
        const auto p=link.arc.ports[tip.side];
        const bool joined=Joined({tip.curve,{id,p}});
        const auto room=item.portSpace.find(p);
        const auto remaining=joined || room==item.portSpace.end() ? 0 : room->second.size();
        ports<<id.Name()<<'\t'<<id.source<<'\t'<<id.part<<'\t'<<families.at(socket.family)
            <<'\t'<<socket.port<<'\t'<<tip.curve.index<<'\t'<<(tip.side^1)<<'\t'<<link.arc.cut.first<<'\t'<<link.arc.cut.last
            <<'\t'<<p.cell.x<<'\t'<<p.cell.y<<'\t'<<p.facing<<'\t'<<p.side<<'\t'<<joined<<'\t'<<remaining<<'\n';
    }
}

void FixtureLayout::Save(const std::filesystem::path& file) const
{
    std::ofstream out;
    out.exceptions(std::ios::badbit|std::ios::failbit);
    out.open(file);
    out<<"kind\tsource\tpart\trole\tx\ty\tlevel\twater\n";
    for (const auto& [id,space] : Items()) {
        const auto write=[&](Point p,const char* role,int z=-1,int wet=-1) {
            out<<id.Name()<<'\t'<<id.source<<'\t'<<id.part<<'\t'<<role<<'\t'
                <<p.x<<'\t'<<p.y<<'\t'<<z<<'\t'<<wet<<'\n';
        };
        for (auto p : space.body) write(p,"body");
        for (auto p : space.clearance) write(p,"clearance");
        for (auto p : space.apron) write(p,"apron");
        for (auto p : space.sockets) write(p,"socket");
        for (auto p : space.socketPeers) write(p,"peer");
        for (auto [p,z] : space.approaches.Cells()) write(p,"approach",z);
        for (auto [p,z] : space.landings.Cells()) write(p,"landing",z);
        for (auto [p,z] : space.faces.Cells()) write(p,"face",z);
        for (auto [p,z] : space.overhead.Cells()) write(p,"deck",z);
        for (auto [p,z] : space.tops.Cells()) write(p,"top",z);
        for (auto [p,z] : space.room.upper.Cells()) write(p,"socket-top",z);
        for (auto [p,z] : space.room.aprons.Cells()) write(p,"socket-apron",z);
        for (auto [p,z] : space.room.dryFeet.Cells()) write(p,"socket-dry",z);
        for (const auto& piece : space.mounted) write(piece.origin,"mount",piece.datum,-1);
        for (const auto& wall : space.walls) for (const auto& edge : wall.through) {
            write(edge.high,"wall-right",wall.datum+ProfileFor(wall.family).heightStep,0);
            write(edge.Low(),"wall-left",wall.datum,wall.Wet());
        }
    }
}

CliffPort PortAtEdge(const RimEdge& edge,bool entering)
{
    return {edge.high,(edge.outward+(entering ? 3 : 1))%4,CliffSide(edge.outward)};
}

RimEdge ApproachEdge(CliffPort port,int distance)
{
    const auto step=Direction[port.facing];
    return {port.cell+Point{step.x*distance,step.y*distance},CliffOutward(port)};
}

void FixturePlanes::Add(int datum,std::vector<Point> footprint)
{
    if (footprint.empty()) return;
    std::ranges::sort(footprint);
    footprint.erase(std::unique(footprint.begin(),footprint.end()),footprint.end());
    for (auto p : footprint) owners_.emplace(p,parts_.size());
    parts_.push_back({datum,std::move(footprint)});
}

void FixturePlanes::AddFrames(Point origin,int datum,std::span<const RampFrame> frames)
{
    AddSections(origin,frames,[&](const auto& f) { return datum+f.elevation; });
}

void FixturePlanes::Include(const FixturePlanes& other)
{
    const auto offset=parts_.size();
    parts_.insert(parts_.end(),other.parts_.begin(),other.parts_.end());
    for (auto [p,i] : other.owners_) owners_.emplace(p,i+offset);
}

std::optional<int> FixturePlanes::Plane(Point p) const
{
    std::optional<int> top;
    const auto [begin,end]=owners_.equal_range(p);
    for (auto it=begin; it!=end; ++it) {
        const int z=parts_[it->second].datum;
        if (!top || z>*top) top=z;
    }
    return top;
}

bool FixturePlanes::Meets(Point p,int datum) const
{
    const auto [begin,end]=owners_.equal_range(p);
    for (auto it=begin; it!=end; ++it) if (parts_[it->second].datum==datum) return true;
    return false;
}

bool FixturePlanes::Reaches(Point p,int datum) const
{
    const auto [begin,end]=owners_.equal_range(p);
    for (auto it=begin; it!=end; ++it) if (parts_[it->second].datum<=datum) return true;
    return false;
}

FixedSpace BoundaryJunction::Space() const
{
    FixedSpace space;
    for (const auto& frame : shape->frames) {
        const auto p=origin+frame.offset;
        space.Occupy(p);
    }
    space.faces.AddFrames(origin,datum,shape->frames);
    for (auto q : shape->channel) {
        const auto p=origin+q;
        if (!space.body.contains(p)) space.socketFaces.insert(p);
        space.Occupy(p);
    }
    shape->VisitReservation(origin,[&](Point p){ if (!space.body.contains(p)) space.clearance.insert(p); });
    for (const auto& socket : shape->sockets) {
        const auto& profile=ProfileFor(socket.family);
        const auto low=datum+socket.level;
        space.ReservePort(At(socket.port,origin),low+profile.heightStep,low,{},
            profile.needsFlatApron,0,profile.fillWater[BoundaryProfile::LeftLayer]);
    }
    return space;
}

bool SocketRoom::Conflicts(int landing,int apron)
{
    return MapGenConnections::RoadNeedsShoreSetback(landing,apron,true);
}

void FixedSpace::ReserveMouth(CliffPort mouth,int width)
{
    auto& area=portSpace[mouth];
    VisitCrossSection(Across(mouth).cell,GridStep(mouth.facing),width,[&](Point p){area.insert(p);});
}

void FixedSpace::ReserveMouths(const PathFixture& shape,Point origin)
{
    for (const auto& mouth : shape.ports)
        ReserveMouth(At(mouth.seam,origin),CliffRules::Material(mouth.family)->lanes);
}

void FixedSpace::ReservePort(CliffPort port,int high,int low,std::span<const int> widths,bool flatApron,int straight,bool wetFoot)
{
    auto& area=portSpace[port];
    std::vector<Point> reach,upper,feet,lipRoom;
    const auto include=[&](Point p) {
        area.insert(p);
        reach.push_back(p);
    };
    // Only the socket is fixed across the seam. The next directed
    // edge may turn immediately, so its low side is not known here.
    const RimEdge edge{port.cell,CliffOutward(port)};
    sockets.insert(Across(port).cell);
    tops.Add(high,{Across(port).cell});
    socketPeers.insert(ApproachEdge(port,1).Low());
    // A through wall or a native frame can already own this seam.
    if (!faces.Meets(edge.high,high)) faces.Add(high,{edge.high});
    if (!faces.Meets(edge.Low(),low)) faces.Add(low,{edge.Low()});
    include(Across(port).cell);
    // Project only the upper side of the declared socket room.
    // This adds no cells to the footprint and fixes no ground heights.
    // The ordinary arm begins at the end of a declared straight join.
    // Only its real socket is fixed. The join can still use any native mate.
    const int rows=straight+(widths.empty() ? CliffPortApproach : static_cast<int>(widths.size()));
    for (int n=1; n<=rows; ++n) {
        const auto arm=ApproachEdge(port,n);
        const auto inward=arm.high-arm.Low();
        upper.push_back(arm.high);
        if (n<=straight) for (auto p : {arm.high,arm.Low()})
            if (!body.contains(p)) clearance.insert(p);
        if (n<=straight || widths.empty()) {
            include(arm.high);
            include(arm.Low());
            if (high>low && !wetFoot) feet.push_back(arm.Low());
            if (high>low)
                for (auto p=arm.high+inward; clearance.contains(p); p=p+inward)
                    upper.push_back(p);
        } else VisitCrossSection(arm.high,GridStep(port.facing),widths[n-straight-1],[&](Point p) {
            include(p);
            const auto d=p-arm.high;
            const auto side=d.x*inward.x+d.y*inward.y;
            if (high>low && side>0) upper.push_back(p);
            if (high>low && side<0 && !wetFoot) feet.push_back(p);
        });
    }
    if (flatApron) {
        const auto lip=ApproachEdge(port,rows+1);
        for (auto p : {lip.high,lip.Low()}) {
            area.insert(p);
            lipRoom.push_back(p);
        }
    }
    approaches.Add(low,std::move(reach));
    room.upper.Add(high,std::move(upper));
    room.dryFeet.Add(low,std::move(feet));
    room.aprons.Add(high,std::move(lipRoom));
}

std::string SpaceConflict::Describe() const
{
    if (!reason) return {};
    return std::string(reason)+" at ("+std::to_string(cell.x)+","+std::to_string(cell.y)+")";
}

SpaceConflict FixedSpace::Conflict(Point p,int level) const
{
    if (body.contains(p)) return {p,"fixed body"};
    if (clearance.contains(p)) return {p,"reserved space"};
    if (sockets.contains(p)) return {p,"fixed socket"};
    if (!Matches(p,level)) return {p,"incompatible landing or face height"};
    if (overhead.Meets(p,level)) return {p,"deck on the same level"};
    return {};
}

SpaceConflict FixedSpace::Conflict(const FixedSpace& other) const
{
    for (const auto* area : {&other.body,&other.clearance,&other.sockets}) for (auto p : *area) {
        if (body.contains(p)) return {p,"fixed body"};
        if (clearance.contains(p)) return {p,"reserved space"};
        if (landings.contains(p)) return {p,"fixed landing"};
        if (area!=&other.sockets && sockets.contains(p)) return {p,"fixed socket"};
    }
    for (auto [p,z] : other.faces.Cells()) if (!Matches(p,z)) return {p,"incompatible face height"};
    for (auto [p,z] : other.landings.Cells()) if (auto why=Conflict(p,z)) return why;
    for (auto [p,z] : other.overhead.Cells()) if (overhead.Meets(p,z)) return {p,"intersecting decks"};
    const auto crosses=[](const FixedSpace& fixed,const FixedSpace& peer) -> SpaceConflict {
        if (!peer.overhead.empty()) {
            for (auto [p,z] : fixed.faces.Cells()) if (peer.HitsOverhead(p,z)) return {p,"fixed face reaches deck"};
            for (auto [p,z] : fixed.room.upper.Cells()) if (peer.HitsOverhead(p,z)) return {p,"socket reaches deck"};
        }
        for (auto [p,z] : fixed.room.aprons.Cells()) {
            const auto level=peer.landings.Plane(p);
            if (level && SocketRoom::Conflicts(*level,z)) return {p,"socket apron meets landing"};
        }
        return {};
    };
    if (auto c=crosses(*this,other)) return c;
    if (auto c=crosses(other,*this)) return c;
    return {};
}

SpaceConflict FixedSpace::ApproachConflict(const FixedSpace& other) const
{
    for (const auto* area : {&other.body,&other.clearance}) for (auto p : *area)
        if (approaches.contains(p)) return {p,"reserved port approach"};
    for (auto [p,z] : other.approaches.Cells()) {
        if (Blocks(p)) return {p,"occupied port approach"};
        const auto level=approaches.Plane(p);
        if (level && *level!=z) return {p,"incompatible port approach heights"};
    }
    // The two surfaces are fixed on this normal. Only the intervening
    // shore has to fit. Aligned wet feet and other levels can still share.
    const auto separate=[](const FixedSpace& held,const SocketRoom& next) -> SpaceConflict {
        if (held.walls.empty() || next.dryFeet.empty()) return {};
        const auto width=ProfileFor(BoundaryFamily::Shore).ContactWidth();
        for (const auto& wall : held.walls) if (wall.Wet()) for (auto edge : wall.through) {
            const auto step=Direction[edge.outward];
            auto p=edge.Low();
            for (int n=0; n<width; ++n) {
                p=p+step;
                if (next.dryFeet.Meets(p,wall.datum))
                    return {p,"no room for the intervening contact"};
            }
        }
        return {};
    };
    if (auto why=separate(*this,other.room)) return why;
    if (auto why=separate(other,room)) return why;
    return {};
}

int FixedSpace::Distance(Point p) const
{
    int best=std::numeric_limits<int>::max();
    const auto test=[&](Point q) { best=std::min(best,std::max(std::abs(p.x-q.x),std::abs(p.y-q.y))); };
    for (auto q : body) test(q);
    for (auto q : clearance) test(q);
    for (auto q : sockets) test(q);
    for (auto [q,z] : landings.Cells()) test(q);
    return best;
}

// Use the source interval left after projecting both real endpoints.
// An intervening corner belongs to both arms if those projections meet.
static bool ArmsMeet(const Contour& curve,const CurveConnection& left,const CurveConnection& right,bool bound=false)
{
    const auto& edges=curve.Edges();
    const int count=int(edges.size());
    const auto length=[](Point p) { return std::abs(p.x)+std::abs(p.y); };
    const int wrap=curve.closed && right.cut.first<left.cut.first ? count : 0;
    const int free=right.cut.first+wrap-left.cut.last-1;
    if (free<=length(left.ports[1].cell-edges[left.cut.last%count].high)
                +length(right.ports[0].cell-edges[right.cut.first].high)) return true;
    if (!bound) return false;
    // A long source arc may still lie entirely behind the two mouths.
    // Keeping either tail in that case folds the joint back through a
    // fixed wall. Both faces of a surviving edge must be clear of
    // both mouths for the original arm to continue between them.
    const auto a=left.ports[1],b=right.ports[0];
    const auto u=GridStep(a.facing),v=GridStep(b.facing);
    if (u.x*v.x+u.y*v.y!=0) return false;
    const auto forward=[](Point p,CliffPort port) {
        const auto step=GridStep(port.facing),d=p-Across(port).cell;
        return d.x*step.x+d.y*step.y>=0;
    };
    for (int k=left.cut.last+1; k<right.cut.first+wrap; ++k) {
        const auto edge=edges[k%count];
        const auto clears=[&](CliffPort port) {
            return forward(edge.high,port) && forward(edge.Low(),port);
        };
        if (clears(a) && clears(b)) return false;
    }
    return true;
}

std::vector<CurveProjection> SeparateCurvePorts(std::span<const Contour> curves,
    std::span<const CurveConnection> contacts)
{
    std::map<std::size_t,std::vector<std::size_t>> order;
    for (std::size_t i=0; i<contacts.size(); ++i) order[contacts[i].contour].push_back(i);
    std::vector<CurveProjection> projection(contacts.size());
    for (auto& [id,indices] : order) {
        const auto& curve=curves[id];
        const auto& edges=curve.Edges();
        std::ranges::sort(indices,{},[&](auto i) { return contacts[i].cut.first; });
        const int count=int(edges.size());
        for (auto i : indices) projection[i].window=curve.closed
            ? CurveCut{contacts[i].cut.last+1-count,contacts[i].cut.first+count}
            : CurveCut{0,count};
        if (indices.size()<2) continue;
        if (curve.closed) indices.push_back(indices.front());
        for (std::size_t k=1; k<indices.size(); ++k) {
            const auto a=indices[k-1],b=indices[k];
            const auto& left=contacts[a];
            const auto& right=contacts[b];
            const int wrap=k+1==indices.size() && curve.closed ? count : 0;
            // No insertion may consume the next source contact, including
            // when the closest point lies on the far side of a closed rim.
            projection[a].window.last=right.cut.first+wrap;
            projection[b].window.first=left.cut.last+1-wrap;
            const auto p=left.ports[1],q=right.ports[0];
            const auto u=GridStep(p.facing),v=GridStep(q.facing^2);
            const auto legs=GridLegLengths(ApproachEdge(p,1).End(),u,ApproachEdge(q,1).Start(),v);
            if (!legs) continue;
            if (!ArmsMeet(curve,left,right)) continue;
            // Include the two adjoining sockets when the projected cuts
            // meet. Neither can lie inside the other fixed piece.
            const auto [x,y]=*legs;
            if (y<0) projection[a].offset=projection[a].offset+Point{v.x*y,v.y*y};
            if (x<0) projection[b].offset=projection[b].offset-Point{u.x*x,u.y*x};
        }
    }
    return projection;
}

bool TrySeparateCurveIntervals(std::span<CurveCut> intervals,int stations,
    const std::function<bool(std::size_t,CurveCut)>& available,std::span<const std::size_t> priority,
    std::span<const CurveGap> gaps,const CurvePairFit& compatible)
{
    if (!gaps.empty() && gaps.size()+1!=intervals.size()) throw std::logic_error("missing interval gap");
    auto remaining=intervals;
    // Subtract the accumulated physical lengths. The remaining origins
    // must be nondecreasing. Pool only overlapping blocks (isotonic projection).
    struct Block {
        int sum,count;
        double Mean() const { return double(sum)/count; }
    };
    std::vector<Block> blocks;
    int used=0;
    for (const auto cut : intervals) {
        auto block=Block{cut.first-used,1};
        used+=cut.last-cut.first;
        while (!blocks.empty() && blocks.back().Mean()>block.Mean()) {
            block.sum+=blocks.back().sum;
            block.count+=blocks.back().count;
            blocks.pop_back();
        }
        blocks.push_back(block);
    }
    if (used>=stations) throw std::runtime_error("fixed intervals exceed the guide between the two terminals");
    int offset=0;
    if (priority.empty()) for (const auto block : blocks) {
        const int start=std::clamp(static_cast<int>(std::lround(block.Mean())),0,stations-1-used);
        for (auto& cut : remaining.first(block.count)) {
            const int length=cut.last-cut.first;
            cut={start+offset,start+offset+length};
            offset+=length;
        }
        remaining=remaining.subspan(block.count);
    }
    if (priority.empty() && gaps.empty() && !compatible) {
        if (!available) return true;
        std::size_t i=0;
        while (i<intervals.size() && available(i,intervals[i])) ++i;
        if (i==intervals.size()) return true;
    } else if (!priority.empty() && priority.size()!=intervals.size()) throw std::logic_error("missing interval priority");

    // Feasible station sets are ordered. Propagate earliest and latest
    // starts across unpinned neighbours before committing any priority.
    std::vector<std::vector<int>> starts(intervals.size());
    const auto cutAt=[&](std::size_t i,int p) {
        return CurveCut{p,p+intervals[i].last-intervals[i].first};
    };
    const auto fits=[&](std::size_t i,CurveCut a,std::size_t j,CurveCut b) {
        return i<j ? a.last<=b.first && compatible(i,a,j,b)
                   : b.last<=a.first && compatible(j,b,i,a);
    };
    const auto retainPairs=[&](std::size_t i,std::size_t j) {
        std::erase_if(starts[i],[&](int a) {
            return std::ranges::none_of(starts[j],[&](int b){return fits(i,cutAt(i,a),j,cutAt(j,b));});
        });
    };
    int last=stations-1;
    for (auto j=intervals.size(); j-->0;) {
        const int length=intervals[j].last-intervals[j].first;
        auto& domain=starts[j];
        for (int k=0; k<=last-length; ++k)
            if (!available || available(j,cutAt(j,k))) domain.push_back(k);
        if (compatible && j+1<intervals.size()) retainPairs(j,j+1);
        if (domain.empty()) return false;
        last=domain.back();
    }
    // With a caller-specified order the later end may be
    // selected first. Propagate the opposite way as well.
    if (compatible && !priority.empty()) for (std::size_t j=1; j<intervals.size(); ++j) {
        retainPairs(j,j-1);
        if (starts[j].empty()) return false;
    }
    // Keep as much of a proposed gap as the remaining seats permit.
    // Physical domains never include this space. Only the subsequent
    // fixed-space check can approve the actual separation.
    std::vector<int> advance,shift(intervals.size());
    for (auto cut : intervals) advance.push_back(cut.last-cut.first);
    int next=0;
    for (std::size_t i=0; i<gaps.size(); ++i) {
        const auto it=std::ranges::lower_bound(starts[i],next);
        if (it==starts[i].end()) return false;
        const int room=starts[i+1].back()-*it-advance[i];
        if (gaps[i].requested>0) advance[i]+=std::min(gaps[i].requested,room);
        next=*it+advance[i];
    }
    std::vector<bool> pinned(intervals.size());
    for (std::size_t rank=0; rank<intervals.size(); ++rank) {
        const auto j=priority.empty() ? rank : priority[rank];
        if (j>=intervals.size() || pinned[j]) throw std::logic_error("invalid interval priority");
        int first=0,past=stations-1;
        for (std::size_t k=0; k<j; ++k) {
            auto it=std::ranges::lower_bound(starts[k],first);
            if (it==starts[k].end()) return false;
            first=*it+advance[k];
        }
        for (auto k=intervals.size(); k-->j+1;) {
            auto it=std::ranges::upper_bound(starts[k],past-advance[k]);
            if (it==starts[k].begin()) return false;
            past=*--it;
        }
        auto& cut=intervals[j];
        const int n=cut.last-cut.first;
        auto& domain=starts[j];
        if (compatible) for (std::size_t k=0; k<pinned.size(); ++k) if (pinned[k])
            retainPairs(j,k);
        auto lo=std::ranges::lower_bound(domain,first),hi=std::ranges::upper_bound(domain,past-advance[j]);
        if (lo>=hi) return false;
        int target=cut.first;
        if (j && j-1<gaps.size() && gaps[j-1].carry && cut.first<=intervals[j-1].last)
            target+=std::max(0,shift[j-1]);
        if (j<gaps.size() && gaps[j].carry && cut.last>=intervals[j+1].first)
            target+=std::min(0,shift[j+1]);
        auto at=std::lower_bound(lo,hi,target);
        if (at==hi || (at!=lo && target-at[-1]<=*at-target)) --at;
        shift[j]=*at-cut.first;
        cut={*at,*at+n};
        domain.assign(1,cut.first);
        pinned[j]=true;
    }
    return true;
}

void SeparateCurveIntervals(std::span<CurveCut> intervals,int stations,
    const std::function<bool(std::size_t,CurveCut)>& available)
{
    if (!TrySeparateCurveIntervals(intervals,stations,available))
        throw std::runtime_error("fixed footprint obstructs the available guide");
}

CurveCut LocateFixedCurveCut(const Contour& contour,const std::array<CliffPort,2>& ports)
{
    const auto edge=[](CliffPort port) { return RimEdge{port.cell,CliffOutward(port)}; };
    const auto cut=AnchorCurveInsertion(std::span(contour.Edges()),edge(ports[0]),edge(ports[1]),contour.closed);
    if (!cut) throw std::runtime_error("projected curve changed a fixed interval");
    return *cut;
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

std::set<RimEdge> FixedSeamEdges(std::span<const BoundaryJunction> junctions)
{
    std::set<RimEdge> seams;
    for (const auto& junction : junctions) for (const auto& seam : junction.seams) {
        seams.insert(seam.edge);
        seams.insert({seam.edge.Low(),seam.edge.outward^2});
    }
    return seams;
}

std::vector<Contour> CutFixedSeams(std::vector<Contour> contours,std::span<const BoundaryJunction> junctions,
    const std::set<RimEdge>* shared,std::set<RimEdge> seams)
{
    if (junctions.empty() && seams.empty() && (!shared || shared->empty())) return contours;
    seams.merge(FixedSeamEdges(junctions));
    std::vector<Contour> result;
    for (auto& contour : contours) {
        const auto& edges=contour.Edges();
        const auto split=[&](std::size_t i) {
            if (!shared || (!i && !contour.closed)) return false;
            return shared->contains(edges[i])!=shared->contains(edges[i ? i-1 : edges.size()-1]);
        };
        std::size_t cut=0;
        while (cut<edges.size() && !seams.contains(edges[cut]) && !split(cut)) ++cut;
        if (cut==edges.size()) { result.push_back(std::move(contour)); continue; }
        const auto start=contour.closed ? cut : 0;
        std::vector<RimEdge> path;
        const auto flush=[&]() {
            if (!path.empty()) result.emplace_back(contour.low,false,std::move(path),contour.waterRegion,contour.heightStep);
            path.clear();
        };
        for (std::size_t i=0; i<edges.size(); ++i) {
            const auto j=(i+start)%edges.size();
            if (seams.contains(edges[j])) { flush(); continue; }
            if (split(j)) flush();
            path.push_back(edges[j]);
        }
        flush();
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

FixtureLayout::Curves ReindexPassages(const MapDomain& map,std::span<const Contour> relief,
    std::span<const Contour> banks,bool resolve)
{
    FixtureLayout::Curves lines;
    const auto boundary=[&](std::size_t i)->const Contour& {
        return i<relief.size() ? relief[i] : banks[i-relief.size()];
    };
    std::map<RimEdge,std::pair<std::size_t,int>> stations;
    for (std::size_t i=0; i<relief.size()+banks.size(); ++i) {
        const auto& guide=boundary(i);
        const auto& e=guide.Edges();
        lines[{CurveId::Boundary,i}]={int(e.size()),guide.closed};
        for (std::size_t k=0; k<e.size(); ++k) stations.emplace(e[k],std::pair{i,int(k)});
    }
    for (const auto& [key,line] : map.Curves()) {
        if (key.family!=CurveId::Boundary) { lines.emplace(key,line); continue; }
        for (auto link : line.links) if (link.arc.Through()) {
            auto& arc=link.arc;
            // A planned seam may be displaced. Use the whole directed
            // run to recognize it, never just one coincident endpoint.
            const auto& port=arc.ports.front();
            const auto hit=stations.find({port.cell,CliffOutward(port)});
            if (resolve && link.projection && hit!=stations.end()) {
                const auto& seam=link.projection->seam;
                const auto [id,k]=hit->second;
                const auto& guide=boundary(id);
                const auto& edges=guide.Edges();
                std::size_t index=k;
                if (seam.size()<=edges.size() && (guide.closed || k+seam.size()<=edges.size()) &&
                    std::ranges::all_of(seam,[&](auto e){return edges[index++%edges.size()]==e;}))
                    link.projection.reset();
            }
            if (link.projection) {
                const auto at=stations.find(link.projection->source);
                if (at==stations.end()) throw std::runtime_error("edit lost a fixed crossing");
                arc.contour=at->second.first;
                arc.cut={at->second.second,at->second.second};
            } else {
                if (hit==stations.end()) throw std::runtime_error("edit lost a fixed wall");
                arc.contour=hit->second.first;
                const auto& guide=boundary(arc.contour);
                arc.cut=LocateFixedCurveCut(guide,arc.ports);
                ConfirmCurveConnection(map,guide,arc);
            }
            lines.at({CurveId::Boundary,arc.contour}).links.push_back(std::move(link));
        }
    }
    return lines;
}

CurveConnection TerminalConnection(std::size_t id,const Contour& line,CliffPort port,bool first)
{
    const int station=first ? -1 : static_cast<int>(line.Edges().size());
    CurveConnection connection{id,line.low,{station,station},{port,port}};
    connection.straightApproach=1;
    connection.end=first ? CurveConnection::End::Start : CurveConnection::End::Finish;
    return connection;
}

SpaceConflict ReconnectTerminals(const MapDomain& domain,std::span<Contour> guides,
    std::span<const RimEdge> retained)
{
    const auto& obstacles=domain.fixtures.Obstacles();
    const auto& physical=domain.fixtures.All();
    std::set<RimEdge> pins(retained.begin(),retained.end());
    std::map<std::size_t,ArcAccess> ends;
    std::map<RimEdge,const CurveBinding*> cuts;
    for (const auto& [key,record] : domain.fixtures.Lines()) if (key.family==CurveId::Boundary) {
        if (key.index>=guides.size()) throw std::logic_error("missing incident boundary");
        for (const auto& link : record.links) {
            if (!link.arc.Through()) {
                const int side=link.arc.Uses(1) ? 0 : 1;
                ends[key.index].ends[side]=SocketKey{link.owner,link.arc.ports[1-side]};
            }
            if (!link.projection) continue;
            const auto& [source,seam]=*link.projection;
            if (seam.empty() || !link.arc.Through() ||
                PortAtEdge(seam.front(),true)!=link.arc.ports[0] || PortAtEdge(seam.back(),false)!=link.arc.ports[1])
                throw std::logic_error("invalid through seam");
            if (!cuts.emplace(source,&link).second) throw std::logic_error("duplicate through crossing");
            pins.erase(source);
        }
    }
    // A neighbouring ordinary arm crossing a new fixture has to yield
    // in the same exchange, even if neither of its ends has moved.
    for (std::size_t i=0; i<guides.size(); ++i) {
        if (guides[i].closed || ends.contains(i)) continue;
        if (std::ranges::any_of(guides[i].Edges(),[&](RimEdge e) {
            for (auto p : {e.high,e.Low()}) if (obstacles.Blocks(p) || physical.landings.contains(p)) return true;
            return false;
        })) ends[i]={};
    }
    std::set<Point> vertices;
    const auto hold=[&](RimEdge e) { vertices.insert(e.Start()); vertices.insert(e.End()); };
    for (std::size_t i=0; i<guides.size(); ++i) {
        const bool moving=ends.contains(i);
        for (auto e : guides[i].Edges()) if (!moving || pins.contains(e)) hold(e);
    }
    // Make room for constrained terminals before fitting the ordinary
    // neighbours. A provisional arm cannot obstruct a fixed endpoint.
    std::vector<std::size_t> order;
    for (const auto& [id,access] : ends) order.push_back(id);
    std::ranges::stable_sort(order,std::greater<>{},[&](auto i) {
        const auto& assigned=ends.at(i).ends;
        return int(bool(assigned[0]))+int(bool(assigned[1]));
    });
    std::map<std::size_t,std::vector<RimEdge>> changed;
    for (auto id : order) {
        const auto& access=ends.at(id);
        const auto source=std::span(guides[id].Edges());
        if (guides[id].closed || source.empty()) throw std::logic_error("terminal requires an open arc");
        std::array<RimEdge,2> tip{source.front(),source.back()};
        for (int k : {0,1}) if (access.ends[k]) {
            const auto [owner,port]=*access.ends[k];
            if (!domain.fixtures.Items().at(owner).portSpace.contains(port))
                throw std::logic_error("undeclared terminal");
            tip[k]=ApproachEdge(port,1);
            if (Across(port)!=PortAtEdge(tip[k],k==0))
                return {port.cell,"terminal faces away from the directed arc"};
            if (!tip[k].InMap(domain)) return {port.cell,"terminal outside map"};
        }
        auto& path=changed[id];
        path.push_back(tip[0]);
        std::size_t first=0,held=0;
        // Fixed crossings divide a long guide into independent intervals.
        // Never bypass a retained edge in order to reconnect an endpoint.
        auto start=access.ends[0];
        const auto join=[&](RimEdge end,std::size_t past,std::optional<SocketKey> finish) {
            const ArcAccess active{{start,finish}};
            const auto begin=path.back();
            // A through wall splits the access rights as well as the
            // geometry. A distant terminal on the same guide stays held.
            for (int k : {0,1}) if (active.ends[k] && active.ends[k]==access.ends[k])
                for (auto p : {tip[k].high,tip[k].Low()}) if (obstacles.Blocks(p,active)) return false;
            if (begin==end) return true;
            if (begin.End()!=end.Start()) {
                const auto original=source.subspan(first,past-first);
                auto guide=AttachNativeGuide(original,begin.End(),end.Start());
                if (guide.empty()) return false;
                const auto accepts=[&](RimEdge e) {
                    if (!e.InMap(domain) || e.End()==begin.Start() || e.Start()==end.End()) return false;
                    const auto free=[&](Point p) {
                        return !obstacles.Blocks(p,active) && !physical.landings.contains(p);
                    };
                    const bool high=free(e.high),low=free(e.Low());
                    if (high && low) return true;
                    if (!ProfileFor(guides[id]).CoversEdge(high,low)) return false;
                    // A bend at the seam can share the end face supplied
                    // by the native wall. The open face must be available.
                    // Never borrow a side from an unrelated frame.
                    for (int k : {0,1}) if (active.ends[k]) {
                        const auto& socket=*active.ends[k];
                        const RimEdge root{socket.port.cell,CliffOutward(socket.port)};
                        if ((k ? e.End()!=root.Start() : e.Start()!=root.End())) continue;
                        const auto side=high ? root.Low() : root.high;
                        if ((high ? e.Low() : e.high)==side && domain.fixtures.Items().at(socket.owner).body.contains(side))
                            return true;
                    }
                    return false;
                };
                auto arc=TraceNativeArc(domain,original,guide,{},accepts,vertices);
                if (arc.empty()) return false;
                path.insert(path.end(),arc.begin(),arc.end());
            }
            path.push_back(end);
            return true;
        };
        for (std::size_t i=0; i<source.size(); ++i) {
            if (auto cut=cuts.find(source[i]); cut!=cuts.end()) {
                const auto& link=*cut->second;
                const auto& seam=link.projection->seam;
                if (!join(seam.front(),i,SocketKey{link.owner,link.arc.ports[0]}))
                    return {seam.front().high,"occupied guide before through socket"};
                path.insert(path.end(),seam.begin()+1,seam.end());
                start=SocketKey{link.owner,link.arc.ports[1]};
            } else if (pins.contains(source[i])) {
                if (!join(source[i],i,{})) return {source[i].high,"occupied guide before retained crossing"};
                start.reset();
            } else continue;
            for (std::size_t k=held; k<path.size(); ++k) hold(path[k]);
            held=path.size();
            first=i+1;
        }
        if (!join(tip[1],source.size(),access.ends[1])) return {tip[1].high,"occupied guide before terminal"};
        for (std::size_t k=held; k<path.size(); ++k) hold(path[k]);
    }
    for (auto& [id,path] : changed) {
        auto& c=guides[id];
        c=Contour(c.low,false,std::move(path),c.waterRegion,c.heightStep);
    }
    return {};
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
            const auto connection=TerminalConnection(i,c,port,start);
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
        if (!anchors.emplace(Key{binding.contour,source.at(first)},i).second) {
            const auto p=source.at(first).high;
            throw std::runtime_error("two fixed insertions claim the same original anchor at ("+
                std::to_string(p.x)+","+std::to_string(p.y)+") contour "+std::to_string(binding.contour));
        }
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


namespace
{
// Match an arm on the source of this insertion. Stop at a turn away
// from the port, an open end or another cut. Never jump to a nearer rim.
template<typename Emit>
int FollowArm(const Contour& contour,std::span<const CurveInsertion> inserts,
    const CurveInsertion& insert,bool before,Emit emit)
{
    const auto& edges=contour.Edges();
    const int count=static_cast<int>(edges.size());
    const auto& binding=insert.connection;
    const int sign=before ? -1 : 1;
    const int origin=before ? binding.cut.first : binding.cut.last;
    int station=origin;
    auto contact=before ? insert.replacement.front() : insert.replacement.back();
    const auto along=Direction[binding.ports[before ? 0 : 1].facing];
    const auto advance=[&]() -> std::optional<Point> {
        for (int n=0; n<count; ++n,station+=sign) {
            if (!contour.closed && (station<=0 || station+1>=count)) break;
            const int index=(station%count+count)%count;
            for (const auto& other : inserts) if (&other!=&insert && other.connection.contour==binding.contour) {
                const auto cut=other.connection.cut;
                int remaining=sign*((before ? cut.last : cut.first)%count-index);
                if (remaining<0 && contour.closed) remaining+=count;
                // Only follow the source arm while this end is nearest.
                // A crossing beyond the next end belongs to its return.
                if (remaining>=0 && remaining<=sign*(station-origin)) return {};
            }
            const auto& edge=edges[index];
            const auto gap=edge.high-contact.high;
            const int ahead=gap.x*along.x+gap.y*along.y;
            if (ahead>0) break;
            if (!ahead && edge.outward==contact.outward) return gap;
        }
        return {};
    };
    const auto gap=advance();
    if (!gap) return origin;
    int anchor=station;
    // Match both tangents over the actual lateral displacement. This
    // adjusts guide contacts only, with no extra straight piece or buffer.
    const int length=std::abs(gap->x)+std::abs(gap->y);
    for (int i=1; i<length; ++i) {
        contact.high=contact.high+along;
        const auto delta=advance();
        if (!delta) break;
        const double t=double(i)/length, weight=t*t*(3-2*t);
        const Point offset{int(std::lround(delta->x*weight)),int(std::lround(delta->y*weight))};
        const RimEdge projected{contact.high+offset,contact.outward};
        // The matched source arm may have doubled back behind another
        // arm of this same curve. Never drag an optional tangent across
        // the returning side of the bend.
        const auto normal=Direction[contact.outward];
        const auto lengthAlong=[&](Point p) {
            const auto d=p-projected.high;
            return d.x*normal.x+d.y*normal.y;
        };
        const int gapToSource=lengthAlong(contact.high+*delta);
        if (std::ranges::any_of(edges,[&](RimEdge edge) {
            const auto d=edge.high-projected.high;
            if (edge.outward!=(contact.outward^2) || d.x*along.x+d.y*along.y) return false;
            const auto n=lengthAlong(edge.high);
            return n>std::min(0,gapToSource) && n<=std::max(0,gapToSource);
        })) break;
        if (!emit(projected)) break;
        anchor=station;
    }
    return anchor;
}

// Build both sides of each edit from the same original guide. Adjacent
// cuts whose projections meet own the bend between them together.
using InsertionGroup=std::vector<const CurveInsertion*>;
using SourceEdges=std::set<std::pair<const Contour*,RimEdge>>;

// Two projected arms can meet at a single vertex. In that case
// following both concave corners leaves the displaced patch detached
// from its source. Turn one free elbow over the other two sides of
// its cell. Neither fixed seam nor the ends of the arms move.
template<class Tangent>
void JoinSweptCorners(std::span<RimEdge> edges,Tangent tangent)
{
    struct Turn { std::vector<RimEdge*> in,out; };
    std::map<Point,Turn> turns;
    for (auto& e : edges) {
        turns[e.Start()].out.push_back(&e);
        turns[e.End()].in.push_back(&e);
    }
    for (auto& [vertex,turn] : turns) {
        if (turn.in.size()!=2 || turn.out.size()!=2) continue;
        for (auto* a : turn.in) {
            if (a->End()!=vertex) continue;
            auto it=std::ranges::find_if(turn.out,[&](auto* b){
                return b->Start()==vertex && a->Low()==b->Low() && a->outward%2!=b->outward%2;
            });
            if (it==turn.out.end()) continue;
            auto* b=*it;
            const RimEdge first{a->Low(),b->outward},last{a->Low(),a->outward};
            if (turns.contains(first.End()) || !tangent(first) || !tangent(last)) continue;
            *a=first;
            *b=last;
            break;
        }
    }
}

template<class Tangent>
std::map<Point,int> SweepInsertions(const Contour& rim,std::span<const CurveInsertion> inserts,
    InsertionGroup& group,SourceEdges& sources,Tangent tangent)
{
    const auto& edges=rim.Edges();
    const int count=int(edges.size());
    std::ranges::sort(group,{},[](auto p){return p->connection.cut.first;});
    std::vector<RimEdge> before,after;
    const auto source=[&](int first,int past) {
        for (int i=first; i<past; ++i) {
            const auto& edge=edges[(i%count+count)%count];
            before.push_back(edge);
            sources.emplace(&rim,edge);
        }
    };
    const auto append=[&](const auto& join) {
        after.insert(after.end(),join.begin()+1,join.end()-1);
    };
    const auto follow=[&](const CurveInsertion& item,bool inlet) {
        // A matched arm can run past a bend of the original cut.
        // Include the entire source up to the matched tangent.
        std::vector<Point> vertices;
        const int anchor=FollowArm(rim,inserts,item,inlet,[&](RimEdge edge) {
            if (!tangent(edge)) return false;
            vertices.push_back(inlet ? edge.End() : edge.Start());
            vertices.push_back(inlet ? edge.Start() : edge.End());
            return true;
        });
        const auto cut=item.connection.cut;
        if (inlet) {
            source(anchor,cut.first);
            std::ranges::reverse(vertices);
            append(RimBetweenPorts(edges[((anchor-1)%count+count)%count],item.replacement.front(),vertices));
        } else {
            source(cut.last+1,anchor+1);
            append(RimBetweenPorts(item.replacement.back(),edges[(anchor+1)%count],vertices));
        }
    };
    for (std::size_t i=0; i<group.size(); ++i) {
        const auto& item=*group[i];
        const auto& c=item.connection;
        source(c.cut.first,c.cut.last+1);
        after.insert(after.end(),item.replacement.begin(),item.replacement.end());
        const auto& next=*group[(i+1)%group.size()];
        if (!rim.closed && i+1==group.size()) {
            if (c.cut.last+1<count) follow(item,false);
            if (next.connection.cut.first) follow(next,true);
            continue;
        }
        const auto a=item.replacement.back(),b=next.replacement.front();
        const auto u=a.End()-a.Start(),v=b.End()-b.Start();
        const auto legs=GridLegLengths(a.End(),u,b.Start(),v);
        if (group.size()>1 && legs && legs->first>=0 && legs->second>=0 && ArmsMeet(rim,c,next.connection,true)) {
            const auto corner=a.End()+Point{u.x*legs->first,u.y*legs->first};
            source(c.cut.last+1,next.connection.cut.first+(i+1==group.size() ? count : 0));
            append(RimBetweenPorts(a,b,std::array{corner}));
        } else {
            follow(item,false);
            follow(next,true);
        }
    }
    JoinSweptCorners(after,tangent);
    return SweptArcSides(before,after);
}

bool RejectInsertion(std::string* conflict,const char* reason,Point p)
{
    if (conflict) *conflict=" at ("+std::to_string(p.x)+","+std::to_string(p.y)+") "+reason;
    return false;
}

struct InsertionReport {
    std::string* conflict;
    const std::set<std::size_t>& freeMapEnds;
    FootprintAvoidance& edit;
    bool owned;
    bool Reject(const char* reason,Point p) const { return RejectInsertion(conflict,reason,p); }
};

// A cut can sweep across another interface. Resolve the swept portions
// together, before any one reservation makes another's old position fixed.
bool SeatIntersections(HeightField& ground,std::vector<Contour>& contours,std::span<CurveInsertion> inserts,
    std::span<const CurveFootprint> landings,const std::vector<bool>& locked,CurveRegionValues* wet,
    bool& coupled,InsertionReport report)
{
    const auto at=[&](Point p) {
        return BoundarySurfaceCell{ground.Level(p),wet && !wet->empty() ? (*wet)[ground.Index(p)] : 0};
    };
    const auto incident=[&](const ArcAnchor& arm) {
        const auto& source=contours[arm.curve];
        return ProfileFor(source).SurfaceForSide(source,arm.side);
    };
    struct Contact { ArcAnchor arm; Point inward; };
    std::map<Point,Contact> contacts;
    std::set<std::pair<std::size_t,int>> anchors;
    CurveFootprints faces;
    for (const auto& insert : inserts) {
        const auto& c=insert.connection;
        if (c.contour>=contours.size()) return false;
        const auto& rim=contours[c.contour];
        const auto& source=rim.Edges();
        const int count=static_cast<int>(source.size());
        if (!count || c.cut.first<0 || c.cut.first>=count || c.cut.last<c.cut.first || c.cut.last-c.cut.first>=count
            || (!rim.closed && c.cut.last>=count)) return false;
        if (insert.replacement.empty()) continue;
        // Two cuts sharing a source vertex leave no ordinary arm to
        // reconnect independently. Move their two interfaces together.
        for (int i : {c.cut.first,c.cut.last+1})
            coupled|=!anchors.emplace(c.contour,rim.closed ? i%count : i).second;
        if (PortAtEdge(insert.replacement.front(),true)!=c.ports[0] || PortAtEdge(insert.replacement.back(),false)!=c.ports[1])
            return false;
        for (const auto& edge : insert.replacement) {
            if (!edge.InMap(ground)) return false;
            const auto& profile=ProfileFor(rim);
            // When the native seam reaches another face, move both
            // incident arms in one transaction, with no prior painting.
            coupled|=profile.SurfaceLayer(rim,at(edge.high))!=BoundaryProfile::RightLayer ||
                profile.SurfaceLayer(rim,at(edge.Low()))!=BoundaryProfile::LeftLayer;
        }
        for (int side : {0,1}) for (auto p : insert.sides[side].support) {
            if (!ground.Contains(p)) return report.Reject("support outside map",p);
            coupled|=ProfileFor(rim).SurfaceLayer(rim,at(p))!=side;
        }
        // Translating an interval moves both ends together. Only a
        // contraction of the projected span can fold both arms inwards.
        const auto first=source[c.cut.first].high-c.ports[0].cell;
        const auto last=source[c.cut.last%count].high-c.ports[1].cell;
        const auto inward=[](Point delta,CliffPort port) {
            const auto along=GridStep(port.facing);
            return delta.x*along.x+delta.y*along.y<0;
        };
        coupled|=first!=last && inward(first,c.ports[0]) && inward(last,c.ports[1]);
    }
    if (!coupled) return true;
    const auto add=[&](const Contour& rim,RimEdge edge,const CurveConnection* native=nullptr) {
        std::array<std::pair<Point,Contact>,2> sides;
        for (const int side : {BoundaryProfile::LeftLayer,BoundaryProfile::RightLayer}) {
            const auto p=side ? edge.high : edge.Low();
            const auto value=ProfileFor(rim).SurfaceForSide(rim,side);
            const auto normal=Direction[side ? edge.outward^2 : edge.outward];
            if (!ground.Contains(p)) return false;
            // The tangent beyond the port is optional. Stop it at a
            // protected surface without changing either side of the edge.
            if (!native && locked[ground.Index(p)] && at(p)!=value) return false;
            if (const auto it=contacts.find(p); it!=contacts.end() && incident(it->second.arm)!=value) return false;
            ArcAnchor arm{std::size_t(&rim-contours.data()),side};
            if (native && native->Through()) arm.sockets=native->ports;
            sides[side]={p,Contact{arm,normal}};
        }
        // An optional tangent helps trace the sweep, but has no
        // fixed native faces of its own. The adjoining rim may turn.
        if (native) contacts.insert(sides.begin(),sides.end());
        return true;
    };
    // A reserved open end has already been cut at a real
    // socket. Its two incident faces stop a neighbouring sweep
    // just as the two faces of a newly inserted fixture do.
    for (const auto& rim : contours) if (!rim.closed && !rim.Edges().empty()) {
        for (const auto& edge : {rim.Edges().front(),rim.Edges().back()}) {
            if (!ground.Contains(edge.high) || !ground.Contains(edge.Low()) ||
                !locked[ground.Index(edge.high)] || !locked[ground.Index(edge.Low())]) continue;
            for (int side : {0,1}) {
                const auto p=side ? edge.high : edge.Low();
                ContactArea(faces,{std::size_t(&rim-contours.data()),side,ArcAnchor::Region}).push_back(p);
            }
        }
    }
    SourceEdges sources;
    for (const auto& insert : inserts) if (!insert.replacement.empty()) {
        const auto& c=insert.connection;
        const auto& rim=contours[c.contour];
        for (auto edge : insert.replacement)
            if (!add(rim,edge,&c)) return report.Reject("incompatible fixed faces",edge.high);
    }
    for (const auto& insert : inserts) for (int side : {0,1}) {
        const auto& support=insert.sides[side].support;
        if (support.empty()) continue;
        ArcAnchor arm{insert.connection.contour,side};
        if (insert.connection.Through()) arm.sockets=insert.connection.ports;
        faces.push_back({support,arm});
    }
    std::map<Point,std::vector<ArcAnchor>> swept;
    const auto claim=[&](Point p,const Contour& rim,int side) {
        swept[p].push_back({std::size_t(&rim-contours.data()),side});
    };
    std::map<std::size_t,InsertionGroup> groups;
    for (const auto& item : inserts) if (!item.replacement.empty())
        groups[item.connection.contour].push_back(&item);
    for (auto& [id,group] : groups) {
        const auto& rim=contours[id];
        const auto changes=SweepInsertions(rim,inserts,group,sources,[&](RimEdge e){ return add(rim,e); });
        for (auto [p,side] : changes) claim(p,rim,side);
    }
    for (const auto& [p,contact] : contacts) {
        const auto& [arm,step]=contact;
        const auto* rim=&contours[arm.curve];
        const auto side=arm.side;
        const auto& profile=ProfileFor(*rim);
        ContactArea(faces,arm).push_back(p);
        if (profile.AdjacentSide(*rim,at(p))==side) continue;
        // Stop at the original side or the next displaced interface.
        // An unrelated island cannot supply the missing side.
        auto q=p+step;
        while (ground.Contains(q) && !contacts.contains(q) && profile.AdjacentSide(*rim,at(q))!=side) q=q+step;
        if (!ground.Contains(q)) continue;
        // A normal parallel to a returning arm can meet a distant wall
        // on the same tier. Only a displaced source edge authorizes a
        // strip. The winding above already accounts for turns of the cut.
        const auto outward=side ? Point{}-step : step;
        const RimEdge original{side ? q : q-step,int(std::ranges::find(Direction,outward)-Direction.begin())};
        if (!sources.contains({rim,original})) continue;
        for (auto t=p+step; t!=q; t=t+step) claim(t,*rim,side);
    }
    // Several swept strips can cross the same cell. If one displaces
    // the surface of another, that surface is an intermediate layer.
    // Actual seams and landings remain independent hard requirements.
    std::set<Point> bound;
    for (const auto& f : faces) bound.insert(f.body.begin(),f.body.end());
    for (const auto& f : landings) bound.insert(f.body.begin(),f.body.end());
    const auto displaced=[&](ArcAnchor arm) {arm.side^=1; return incident(arm);};
    for (const auto& [p,claims] : swept) {
        if (!ground.Contains(p) || bound.contains(p) || locked[ground.Index(p)]) continue;
        bool carried=false;
        const auto carry=[&](const ArcAnchor& arm) {
            ContactArea(faces,arm).push_back(p);
            carried=true;
        };
        for (const auto& arm : claims)
            if (std::ranges::find(claims,incident(arm),displaced)==claims.end()) carry(arm);
        if (carried) continue;
        // A translating gap can sweep across both sides. Follow its
        // incoming arm through the transfer at their actual overlap.
        if (std::ranges::is_permutation(claims,claims,{},incident,displaced))
            for (const auto& arm : claims) if (incident(arm)==at(p)) carry(arm);
        if (!carried) return report.Reject("cyclic arm transfer",p);
    }
    const auto original=contours.size();
    auto& edit=report.edit;
    edit=report.owned ? AvoidObstacles(ground,contours,landings,locked,wet,faces,report.freeMapEnds)
        : AvoidObstacles(ground,std::span(contours),landings,locked,wet,faces,report.freeMapEnds);
    if (!edit.blocked.empty()) {
        const auto p=edit.blocked.front();
        const auto result=report.Reject("blocked displacement",p);
        if (report.conflict) {
            if (edit.lockedDepth.contains(p)) *report.conflict+=" protected";
            if (const auto it=contacts.find(p); it!=contacts.end())
                *report.conflict+=" contact="+std::to_string(it->second.arm.curve);
            for (const auto& f : faces) if (f.anchor && std::ranges::find(f.body,p)!=f.body.end())
                *report.conflict+=" arm="+std::to_string(f.anchor->curve)+" side="+std::to_string(f.anchor->side);
        }
        return result;
    }
    return BindEditedInsertions(original,contours,inserts,edit,report.conflict);
}

bool AttachInsertions(HeightField& ground,std::vector<Contour>& contours,std::span<CurveInsertion> inserts,
    int approach,const std::vector<bool>& protectedCells,CurveRegionValues* wet,InsertionReport report)
{
    auto protectedFootprint=protectedCells;
    protectedFootprint.resize(static_cast<std::size_t>(ground.Extent())*ground.Extent());
    CurveFootprints landings;
    for (const auto& insert : inserts) for (int side : {0,1}) {
        const auto& row=insert.sides[side].landings;
        if (!row.empty()) landings.push_back({row,ArcAnchor{insert.connection.contour,side,ArcAnchor::Region}});
    }
    bool coupled=false;
    if (!SeatIntersections(ground,contours,inserts,landings,protectedFootprint,wet,coupled,report)) return false;
    if (coupled) return true;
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
        if (!ContourEditor(ground,contour,locked,wet).ConnectCut(cuts,selected,insert.replacement,approach))
            return report.Reject("cannot attach cut",insert.connection.ports[0].cell);
        for (std::size_t i=0; i<cuts.size(); ++i) owners[i]->cut=cuts[i];
    }
    if (landings.empty()) return true;
    for (const auto& insert : inserts) for (const auto at : insert.reservation)
        if (ground.Contains(at)) protectedFootprint[ground.Index(at)]=true;
    MakeContourRoom(ground,contours,landings,protectedFootprint,approach,{},wet);
    for (const auto& landing : landings) {
        const auto& rim=contours[landing.anchor->curve];
        for (auto p : landing.body)
            if (!ground.Contains(p) ||
                ProfileFor(rim).SurfaceLayer(rim,{ground.Level(p),wet && !wet->empty() ? (*wet)[ground.Index(p)] : 0})!=landing.anchor->side)
                return report.Reject("landing mismatch",p);
    }
    for (auto& insert : inserts) if (!insert.replacement.empty())
        insert.connection.cut=LocateFixedCurveCut(contours[insert.connection.contour],insert.connection.ports);
    return true;
}
}

bool BindEditedInsertions(std::size_t original,std::span<const Contour> contours,
    std::span<CurveInsertion> inserts,const FootprintAvoidance& edit,std::string* conflict)
{
    // A through cut can separate sockets that shared one source.
    // Both real ports of each piece must survive on the same child.
    std::vector<std::size_t> group(original);
    for (std::size_t i=0; i<original; ++i) group[i]=i;
    for (auto [a,b] : edit.joined) {
        const auto old=group[b],now=group[a];
        std::ranges::replace(group,old,now);
    }
    std::vector<std::vector<std::size_t>> children(original);
    std::size_t next=0;
    for (std::size_t id=0; id<original+edit.splitFrom.size(); ++id) {
        if (std::ranges::binary_search(edit.retired,id)) continue;
        children[group[id<original ? id : edit.splitFrom[id-original]]].push_back(next++);
    }
    for (auto& insert : inserts) {
        auto& c=insert.connection;
        const auto& path=insert.replacement;
        std::optional<CurveCut> cut;
        for (auto id : children[group[c.contour]]) {
            const auto& rim=contours[id];
            cut=AnchorCurveInsertion(std::span(rim.Edges()),RimEdge{c.ports[0].cell,CliffOutward(c.ports[0])},
                RimEdge{c.ports[1].cell,CliffOutward(c.ports[1])},rim.closed);
            if (cut) {
                c.contour=id;
                break;
            }
        }
        if (!cut) return RejectInsertion(conflict,"lost original cut",c.ports[0].cell);
        const auto& rim=contours[c.contour];
        if (!path.empty()) {
            if (cut->last-cut->first+1!=static_cast<int>(path.size())) return RejectInsertion(conflict,"fixed length changed",path.front().high);
            for (int i=cut->first; i<=cut->last; ++i) if (rim.Edges()[i%rim.Edges().size()]!=path[i-cut->first])
                return RejectInsertion(conflict,"fixed edge changed",path[i-cut->first].high);
        }
        c.cut=*cut;
    }
    return true;
}
bool ConnectCurveInsertions(HeightField& ground,std::vector<Contour>& contours,std::span<CurveInsertion> inserts,
    int approach,const std::vector<bool>& protectedCells,CurveRegionValues* wet,WalkConnectivity* walking,
    std::string* conflict,const std::set<std::size_t>& freeMapEnds,FootprintAvoidance* changes)
{
    if (inserts.empty()) return true;
    auto draft=ground;
    auto water=wet ? *wet : CurveRegionValues{};
    std::vector<Contour> arcs(contours.begin(),contours.end());
    std::vector<CurveInsertion> pending(inserts.begin(),inserts.end());
    FootprintAvoidance edit;
    if (!AttachInsertions(draft,arcs,pending,approach,protectedCells,wet ? &water : nullptr,
        {conflict,freeMapEnds,edit,changes!=nullptr})) return false;
    if (walking && walking->Active()) {
        WalkConnectivity::Changes changed,previous;
        const auto record=[&](Point p) {
            if (draft.Contains(p)) walking->AddGroundChange(changed,p,
                {draft.Level(p),water.empty() ? 0 : water[draft.Index(p)]});
        };
        if (!edit.moved.empty()) {
            for (const auto& move : edit.moved) record(move.at);
        } else for (std::size_t i=0; i<arcs.size(); ++i) {
            if (arcs[i].Edges()==contours[i].Edges()) continue;
            for (const auto& [p,side] : SweptArcSides(contours[i].Edges(),arcs[i].Edges())) record(p);
        }
        if (walking->Accept(changed,previous)) return false;
    }
    ground=std::move(draft);
    if (wet) *wet=std::move(water);
    contours=std::move(arcs);
    if (changes) *changes=std::move(edit);
    for (std::size_t i=0; i<inserts.size(); ++i) inserts[i].connection=pending[i].connection;
    return true;
}
}
