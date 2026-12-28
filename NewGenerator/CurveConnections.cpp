#include "FixedSpaceProjection.h"
#include "CurveConnections.h"
#include "CurveArrangement.h"
#include "../MapGenerator/MapGenConnectionAudit.h"

#include "TerrainRules/BoundaryRules.h"
#include "TerrainRules/BoundaryWindows.h"
#include "TerrainRules/WalkConnectivity.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <queue>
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
    std::optional<MapBounds> bounds;
    Entries entries;
    Curves curves;
    std::shared_ptr<const FixturePlanes> strips;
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

FixtureLayout::FixtureLayout(MapBounds bounds)
{
    Write().bounds=bounds;
}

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

const FixturePlanes& FixtureLayout::Strips() const
{
    static const FixturePlanes empty;
    return data_ && data_->strips ? *data_->strips : empty;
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
    // Boundary edits frequently replace the socket index without
    // changing any interval footprint. Share the derived index exactly
    // while its immutable inputs are the same.
    const auto strips=[](const Curves& lines) {
        return lines | std::views::values | std::views::transform(&CurveRecord::strip)
            | std::views::filter([](const auto& strip) {return bool(strip);});
    };
    if (!std::ranges::equal(strips(curves),strips(data.curves))) {
        auto index=std::make_shared<FixturePlanes>();
        for (const auto& strip : strips(curves)) index->Include(*strip);
        data.strips=std::move(index);
    }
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
        for (auto [p,z] : object.landings.Cells()) coverage_[p].landing=true;
        for (auto p : object.overlays) coverage_[p].overlay=true;
        for (auto [p,z] : object.overhead.Cells()) {
            auto& ceiling=coverage_[p].ceiling;
            if (!ceiling || *ceiling>z) ceiling=z;
        }
        for (auto p : object.body) if (object.SurfaceBody(p)) {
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
        next->bounds=data_->bounds;
        next->entries=data_->entries;
        next->curves=data_->curves;
        next->joined=data_->joined;
        next->strips=data_->strips;
        data_=std::move(next);
    }
    data_->obstacles.reset();
    data_->combined.reset();
    data_->established.reset();
    return *data_;
}

// The socket itself is compulsory. A wide arm can turn around a
// shadow on either shoulder. Check the declared upper corner as a
// group, without imposing a heading or locking the following curve.
static SpaceConflict SocketShadow(const FixedSpace& holder,const FixedSpace& receiver)
{
    if (holder.sockets.empty()) return {};
    for (auto [q,limit] : receiver.landingViews)
        if (holder.sockets.contains(q) && holder.tops.Plane(q).value_or(-1)>=limit)
            return {q,"fixed socket covers a bridge landing"};
    std::vector<std::pair<Point,int>> shaded;
    for (const auto& [p,z] : receiver.treads) for (auto offset : BackProbes) {
        const auto q=p+offset;
        if (holder.sockets.contains(q) && CastsCliffShadow(z,holder.tops.Plane(q).value_or(-1)))
            return {q,"fixed socket shadows a required tread"};
        if (CastsCliffShadow(z,holder.room.upper.Plane(q).value_or(-1))) shaded.emplace_back(q,z);
    }
    if (shaded.size()>=3) for (const auto& [port,area] : holder.portSpace) {
        if (!port.side || !holder.body.contains(port.cell)) continue;
        const auto edge=ApproachEdge(port,1);
        const auto inward=edge.high-edge.Low();
        if (!holder.body.contains(port.cell-inward)) continue;
        const auto top=holder.tops.Plane(edge.high);
        if (!top) continue;
        const auto closed=[&](Point q) {
            return area.contains(q) && holder.room.upper.Meets(q,*top) &&
                std::ranges::any_of(shaded,[&](const auto& contact) {
                    return contact.first==q && CastsCliffShadow(contact.second,*top);
                });
        };
        const auto next=ApproachEdge(port,2).high;
        if (closed(next) && closed(edge.high+inward) && closed(next+inward))
            return {edge.high,"no upper turn clear of required treads"};
    }
    for (const auto& part : receiver.exposed) for (Point p : part.footprint) {
        MapGenConnections::XY hit;
        if (MapGenConnections::TerrainViewBlocked({p.x,p.y},part.datum,[&](auto xy) {
            const Point q{xy.first,xy.second};
            return holder.sockets.contains(q) ? holder.tops.Plane(q).value_or(-1) : -1;
        },&hit)) return {{hit.first,hit.second},"fixed socket blocks required view"};
    }
    return {};
}

SpaceConflict FixedSpace::OccludedSocket(const FixedSpace& other) const
{
    if (auto why=SocketShadow(*this,other)) return why;
    for (Point p : sockets) {
        if (!other.SurfaceBody(p)) continue;
        // Directly mated native ports have no intervening ordinary frame.
        for (const auto& [port,reservation] : portSpace) {
            const auto mate=Across(port);
            if (mate.cell==p && !other.portSpace.contains(mate)) return {p,"fixed socket covered by frame"};
        }
    }
    return {};
}

void FixtureLayout::RequireContact(const SocketKey& socket,Point at)
{
    const auto& space=Items().at(socket.owner).portSpace;
    const auto room=space.find(socket.port);
    if (room==space.end())
        throw std::logic_error(SpaceConflict{socket.port.cell,"missing fixed socket reservation"}.Describe()+
            " owner="+std::string(socket.owner.Name())+"["+std::to_string(socket.owner.source)+"]");
    if (!room->second.contains(at)) Write().entries.at(socket.owner).portSpace.at(socket.port).insert(at);
}

void FixtureLayout::Set(FixtureId id,FixedSpace space)
{
    if (data_ && data_->bounds) space.Clip(*data_->bounds);
    // Exclusive frames and attached ports have one owner. Validate
    // before replacing the declaration so a failure is atomic.
    for (const auto& [peer,other] : Items()) {
        if (id==peer) continue;
        // An overpass is a separate plane. A native frame, in
        // contrast, has exactly one owner on the tile layer.
        const auto& a=space.body;
        const auto& b=other.body;
        const auto& occupied=a.size()<b.size() ? b : a;
        for (auto p : a.size()<b.size() ? a : b) if (occupied.contains(p)) {
            const auto owner=[](FixtureId key) {
                return std::string(key.Name())+"["+std::to_string(key.source)+","+
                    std::to_string(key.part)+"]";
            };
            throw std::runtime_error(SpaceConflict{p,"duplicate fixed body"}.Describe()+
                " owner="+owner(id)+" conflicts-with="+owner(peer));
        }
        if (auto why=other.OccludedSocket(space)) throw std::runtime_error(why.Describe());
        if (auto why=space.OccludedSocket(other)) throw std::runtime_error(why.Describe());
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
    // Two arms can share a cell on the same plane. Retain each
    // complete arm, but index each physical (position, datum) once.
    for (auto p : footprint) if (!Meets(p,datum)) owners_.emplace(p,parts_.size());
    parts_.push_back({datum,std::move(footprint)});
}

void FixturePlanes::Clip(MapBounds bounds)
{
    const auto outside=[&](Point p){return !bounds.Contains(p);};
    if (std::ranges::none_of(owners_,outside,[](const auto& pair){return pair.first;})) return;
    FixturePlanes visible;
    for (auto& part : parts_) {
        std::erase_if(part.footprint,outside);
        visible.Add(part.datum,std::move(part.footprint));
    }
    *this=std::move(visible);
}

void FixturePlanes::AddFrames(Point origin,int datum,std::span<const RampFrame> frames)
{
    AddSections(origin,frames,[&](const auto& f) { return datum+f.elevation; });
}

void FixturePlanes::Include(const FixturePlanes& other)
{
    const auto offset=parts_.size();
    parts_.insert(parts_.end(),other.parts_.begin(),other.parts_.end());
    for (auto [p,i] : other.owners_) if (!Meets(p,parts_[i+offset].datum)) owners_.emplace(p,i+offset);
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
    for (const auto& frame : shape->frames) space.OccupyFrame(origin,frame);
    space.faces.AddFrames(origin,datum,shape->frames);
    for (auto q : shape->channel) {
        const auto p=origin+q;
        if (!space.body.contains(p)) space.socketFaces.insert(p);
        space.Occupy(p);
    }
    for (const auto& socket : shape->sockets) {
        const auto& profile=ProfileFor(socket.family);
        const auto low=datum+socket.level;
        space.ReservePort(At(socket.port,origin),low+profile.heightStep,low,{},
            profile.needsFlatApron,0,profile.fillWater[BoundaryProfile::LeftLayer]);
    }
    // Reserve the arms of the declared sockets, in their actual
    // directions. Their outer aprons already carry their own planes.
    for (auto [p,z] : space.approaches.Cells())
        if (!space.body.contains(p)) space.clearance.insert(p);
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
        // The first face straddles a socket. The foot beside a raised
        // seam is part of the same vertical volume as its upper lip.
        // This is a clearance claim, never a change of the lower face.
        if (high>low && n==1) upper.push_back(arm.Low());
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
        room.flatArms.insert(reach.begin(),reach.end());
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
            for (auto p : fixed.uneven) if (peer.overhead.contains(p)) return {p,"uneven bridge floor"};
            for (auto [p,z] : fixed.faces.Cells()) if (peer.HitsOverhead(p,z)) return {p,"fixed face reaches deck"};
            for (auto [p,z] : fixed.room.upper.Cells()) if (peer.HitsOverhead(p,z)) return {p,"socket reaches deck"};
        }
        for (auto [p,z] : fixed.room.aprons.Cells()) {
            const auto level=peer.landings.Plane(p);
            if (level && SocketRoom::Conflicts(*level,z)) return {p,"socket apron meets landing"};
            if (peer.SurfaceBody(p)) return {p,"socket apron meets fixed frame"};
            if (peer.approaches.Meets(p,z)) return {p,"socket apron meets another approach"};
        }
        return {};
    };
    if (auto c=crosses(*this,other)) return c;
    if (auto c=crosses(other,*this)) return c;
    return {};
}

std::set<Point> SocketRoom::ApronEnvelope() const
{
    return ApronEnvelope(FlatApronReach);
}

std::set<Point> SocketRoom::ApronEnvelope(int reach) const
{
    std::set<Point> cells;
    for (auto at : flatArms)
        for (int dy=-reach;dy<=reach;++dy)
            for (int dx=-reach;dx<=reach;++dx)
                cells.insert(at+Point{dx,dy});
    return cells;
}

bool FixedSpace::CrowdsApron(const FixedSpace& proposal) const
{
    return std::ranges::any_of(proposal.room.ApronEnvelope(),[&](Point p){return SurfaceBody(p);});
}

// A landing beside the mouth can limit its turns. This preference
// never forbids a shared landing straight ahead of the socket.
bool FixedSpace::BesideLanding(const FixedSpace& proposal) const
{
    if (CrowdsApron(proposal)) return true;
    // A turn under the deck may be clear on the tile plane yet open
    // onto the wrong side of a pier. Price its first mate and both
    // shoulders before comparing the lengths of the incident guides.
    if (!overhead.empty()) for (const auto& [port,area] : proposal.portSpace) {
        const auto mate=Across(port).cell;
        for (int y=-1;y<=1;++y) for (int x=-1;x<=1;++x)
            if (overhead.contains(mate+Point{x,y})) return true;
    }
    for (const auto& [port,area] : proposal.portSpace) if (port.side) {
        // A contact with a flat apron must also turn beside the actual
        // bodies. A visible corner can touch the first frame even if
        // no landing lies there. This is only a seating preference.
        const auto apronCells=std::ranges::count_if(area,[&](Point p){return proposal.room.aprons.contains(p);});
        if (apronCells) {
            const auto mate=Across(port).cell;
            for (int dy=-1; dy<=1; ++dy) for (int dx=-1; dx<=1; ++dx) {
                const auto p=mate+Point{dx,dy};
                if (SurfaceBody(p) || landings.contains(p)) return true;
            }
        }
        const auto normal=Direction[CliffOutward(port)];
        // Rank a turn across its actual contact width. A narrower
        // return is still admissible when the joint cannot rotate.
        const int width=1+static_cast<int>(apronCells);
        for (auto p : area) if (proposal.approaches.contains(p)) {
            auto a=p,b=p;
            for (int n=0; n<width; ++n) {
                a=a+normal;
                b=b-normal;
                if (landings.contains(a) || landings.contains(b)) return true;
            }
        }
    }
    return false;
}

// A transverse run may cut off an unrelated socket without overlapping
// its body. Prefer a free edge between the rooms if this reach has one.
// Mates share their approach, and parallel arms can run alongside.
bool FixedSpace::MeetsOtherApproach(const MapDomain& domain,const FixedSpace& proposal,const Mates* mates) const
{
    // Prefer a continuing seam if the same placement domain has one.
    // A terminal on the perimeter still counts as a feasible seat.
    if (std::ranges::any_of(proposal.sockets,[&](Point p){return !domain.Contains(p);})) return true;
    // A boundary socket may end at the rim. If it must continue,
    // prefer a seat whose receiving edge can turn before leaving it.
    for (const auto& [port,area] : proposal.portSpace) if (port.side) {
        const auto mate=Across(port).cell;
        if (domain.Bounds().PerimeterCell(mate) && !domain.Contains(mate+GridStep(port.facing))) return true;
    }
    // An exposed lip may project over a lower landing even when
    // the two actual footprints are disjoint. Use only declared
    // receiving sockets and landing planes, in either placement order.
    const auto shades=[](const FixedSpace& holder,const FixedSpace& receiver) {
        if (holder.sockets.empty()) return false;
        for (const auto& part : receiver.landings.Parts()) for (Point p : part.footprint)
            if (MapGenConnections::TerrainViewBlocked({p.x,p.y},part.datum,[&](auto xy) {
                const Point q{xy.first,xy.second};
                return holder.sockets.contains(q) ? holder.tops.Plane(q).value_or(-1) : -1;
            })) return true;
        return false;
    };
    if (shades(*this,proposal) || shades(proposal,*this)) return true;
    if (approaches.empty()) return false;
    for (const auto& [port,area] : proposal.portSpace) if (port.side) {
        bool touch=false;
        for (auto p : area) {
            VisitClearanceVicinity(domain,p,[&](Point q) {
                if (touch || !approaches.contains(q)) return;
                for (const auto& [next,held] : portSpace) {
                    if (!next.side || next.facing%2==port.facing%2 || !held.contains(q)) continue;
                    if (mates) {
                        if (std::ranges::any_of(*mates,[&](const auto& pair) {
                            const auto& [a,b]=pair;
                            return (port==a && next==b) || (port==b && next==a);
                        })) continue;
                    } else {
                        // Before binding, only a shared edge between
                        // different lower faces calls for a transition.
                        const auto a=ApproachEdge(port,1),b=ApproachEdge(next,1);
                        if (proposal.room.dryFeet.contains(a.Low())==room.dryFeet.contains(b.Low())) continue;
                    }
                    touch=true;
                    return;
                }
            },mates ? 2 : 1);
            if (touch) return true;
        }
    }
    return false;
}

SpaceConflict FixedSpace::ApproachConflict(const FixedSpace& other,const Mates* mates) const
{
    if (auto why=SocketShadow(*this,other)) return why;
    if (auto why=SocketShadow(other,*this)) return why;
    for (const auto* area : {&other.body,&other.clearance}) for (auto p : *area)
        if (approaches.contains(p)) return {p,"reserved port approach"};
    for (auto [p,z] : other.approaches.Cells()) {
        if (Blocks(p)) return {p,"occupied port approach"};
        const auto level=approaches.Plane(p);
        if (level && (*level!=z || room.upper.Plane(p).value_or(*level)!=other.room.upper.Plane(p).value_or(z)))
            return {p,"incompatible port approach heights"};
    }
    // Trace each side of an open seam out to a neighbouring landing.
    // If there is no intervening edge with two free faces, the landing
    // lies on that same side. A compatible landing remains shareable.
    const auto meet=[](const FixedSpace& held,const FixedSpace& peer)->SpaceConflict {
        if (held.landings.empty() && held.faces.empty()) return {};
        int low=std::numeric_limits<int>::max(),high=std::numeric_limits<int>::lowest();
        for (auto planes : {&held.landings,&held.faces}) for (const auto& part : planes->Parts()) {
            low=std::min(low,part.datum);
            high=std::max(high,part.datum);
        }
        const auto rise=ProfileFor(BoundaryFamily::Cliff).heightStep;
        for (const auto& [port,area] : peer.portSpace) if (port.side) {
            const auto e=ApproachEdge(port,1);
            for (const auto& side : {e,RimEdge{e.Low(),e.outward^2}}) {
                const auto datum=side.high==e.high ? peer.room.upper.Plane(side.high) : peer.room.dryFeet.Plane(side.high);
                if (!datum) continue;
                const auto step=side.high-side.Low();
                const auto span=std::max(high-*datum,*datum-low);
                for (auto p=side.high;;p=p+step) {
                    const int change=FixturePlanes::InteriorEdges(side.high,p)*rise;
                    if (change>=span) break;
                    if (auto level=held.landings.Plane(p);level && std::abs(*level-*datum)>change)
                        return {p,"landing across an exposed port face"};
                    if (auto z=held.faces.Plane(p);z && held.SurfaceBody(p) && std::abs(*z-*datum)>change)
                        return {p,"frame across an exposed port face"};
                }
            }
        }
        return {};
    };
    if (auto why=meet(*this,other)) return why;
    if (auto why=meet(other,*this)) return why;
    // Corners may overlap, but both cells just across a port cannot
    // belong to unrelated approaches. Only the two contacts of the
    // same ordinary stretch may use one another's reservation.
    const auto closed=[&](const FixedSpace& held,const FixedSpace& peer)->SpaceConflict {
        if (peer.approaches.empty()) return {};
        for (const auto& [port,room] : held.portSpace) {
            if (!port.side) continue;
            const auto e=ApproachEdge(port,1);
            if (!peer.approaches.contains(e.high) || !peer.approaches.contains(e.Low())) continue;
            bool high=false,low=false;
            for (const auto& [next,area] : peer.portSpace) {
                if (!next.side || (!area.contains(e.high) && !area.contains(e.Low()))) continue;
                // Before neighbouring stations are assigned the only
                // visible joint is a direct mate or the same opening.
                if (!mates && (Across(port)==next || e==ApproachEdge(next,1))) continue;
                if (mates && std::ranges::any_of(*mates,[&](const auto& pair){
                    const auto& [a,b]=pair;
                    return (port==a && next==b) || (port==b && next==a);
                })) continue;
                high|=area.contains(e.high);
                low|=area.contains(e.Low());
                if (high && low) return {e.high,"socket enclosed by unrelated approaches"};
            }
        }
        return {};
    };
    if (auto why=closed(*this,other)) return why;
    if (auto why=closed(other,*this)) return why;
    // The two surfaces are fixed on this normal. Only the intervening
    // shore has to fit. Aligned wet feet and other levels can still share.
    const auto separate=[](const FixedSpace& held,const FixedSpace& next) -> SpaceConflict {
        if (held.walls.empty() || (next.room.dryFeet.empty() && next.landings.empty())) return {};
        const auto width=ProfileFor(BoundaryFamily::Shore).ContactWidth();
        for (const auto& wall : held.walls) if (wall.Wet()) for (auto edge : wall.through) {
            const auto step=Direction[edge.outward];
            auto p=edge.Low();
            for (int n=0; n<width; ++n) {
                p=p+step;
                if (next.room.dryFeet.Meets(p,wall.datum) || next.landings.Meets(p,wall.datum))
                    return {p,"no room for the intervening contact"};
            }
        }
        return {};
    };
    if (auto why=separate(*this,other)) return why;
    if (auto why=separate(other,*this)) return why;
    return {};
}

// The shape and its original ports never change. Only the physical
// claims used by other pieces are intersected with the map diamond.
void FixedSpace::Clip(MapBounds bounds)
{
    const auto outside=[&](Point p){return !bounds.Contains(p);};
    if (!body.empty()) {
        std::erase_if(body,outside);
        if (body.empty()) throw std::logic_error("fixture has no visible frame");
    }
    for (auto* part : {&overlays,&uneven,&clearance,&socketFaces,&apron,&room.flatArms}) std::erase_if(*part,outside);
    for (auto& [port,area] : portSpace) std::erase_if(area,outside);
    for (auto& part : exposed) std::erase_if(part.footprint,outside);
    std::erase_if(treads,[&](const auto& step) { return outside(step.first); });
    std::erase_if(landingViews,[&](const auto& ray) { return outside(ray.first); });
    // Overhead is the full cross section of a span, like a wall or a
    // socket. It describes clearance and never writes a ground frame.
    for (auto* plane : {&landings,&faces,&tops,&approaches,&room.upper,&room.aprons,&room.dryFeet})
        plane->Clip(bounds);
}

SpaceConflict FixedSpace::SocketConflict(const MapDomain& domain) const
{
    for (const auto& [port,area] : portSpace) if (port.side) {
        const auto next=ApproachEdge(port,1);
        // A declared through edge has two incident faces. Its outer
        // socket may already terminate on the physical perimeter.
        if (ApproachEdge(port,0).InMap(domain) && !domain.Contains(next.high)) continue;
        for (const auto p : {next.high,next.Low()})
            if (!domain.Contains(p)) return {p,"socket outside map"};
    }
    return {};
}

bool FixedSpace::VisibleAt(MapBounds bounds,Point offset) const
{
    const auto visible=[&](Point p){return bounds.Contains(p+offset);};
    return (body.empty() || std::ranges::any_of(body,visible)) &&
        std::ranges::all_of(sockets,visible) && std::ranges::all_of(socketPeers,visible);
}

SpaceConflict FixedSpace::PlacementConflict(const MapDomain& map,const FixedSpace& proposal,const Mates* mates) const
{
    if (auto why=Conflict(proposal)) return why;
    if (auto why=ApproachConflict(proposal,mates)) return why;
    if (auto why=proposal.SocketConflict(map)) return why;
    if (!proposal.body.empty() && std::ranges::none_of(proposal.body,[&](Point p){return map.Contains(p);}))
        return {*proposal.body.begin(),"body outside map"};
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

FixedSpace::Mates CurveProjection::Mates(const CurveConnection& seat,std::span<const CurveConnection> current) const
{
    FixedSpace::Mates result{};
    for (int side : {0,1}) if (const auto peer=neighbours[side])
        result[side]={seat.ports[side],current[*peer].ports[side^1]};
    return result;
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
            projection[a].neighbours[1]=b;
            projection[b].neighbours[0]=a;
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

void CurveInsertion::Translate(Point d)
{
    if (d!=Point{}) retainLandings=false;
    for (int i : {0,1}) if (connection.Uses(i)) {
        auto& port=connection.ports[i];
        port.cell=port.cell+d;
    }
    for (auto& edge : replacement) edge.high=edge.high+d;
    for (auto& p : reservation) p=p+d;
    for (auto& side : sides) {
        for (auto& p : side.landings) p=p+d;
        for (auto& p : side.support) p=p+d;
    }
}

Point AlignCurveApproaches(std::span<const Contour> curves,
    std::span<const CurveInsertion> inserts,const FixedSpace& fixed)
{
    Point shift{};
    for (const auto& insert : inserts) {
        const auto& c=insert.connection;
        const auto& curve=curves[c.contour];
        if (curve.closed || !c.Through() || !c.straightApproach
            || curve.Edges().empty() || insert.replacement.empty()) continue;
        for (const bool first : {true,false}) {
            const auto& end=first ? curve.Edges().front() : curve.Edges().back();
            const auto terminal=Across(PortAtEdge(end,first));
            const auto arm=c.ports[first ? 0 : 1];
            if ((terminal.facing^2)!=arm.facing || !fixed.portSpace.contains(terminal)) continue;
            // Only the declared straight join has passed the terminal.
            // A contour already turning back beyond the fixture is free.
            const auto d=GridStep(terminal.facing);
            const auto& near=first ? insert.replacement.front() : insert.replacement.back();
            const auto span=first ? end.End()-near.Start() : end.Start()-near.End();
            const int overlap=span.x*d.x+span.y*d.y;
            if (overlap<=0 || overlap>c.straightApproach) continue;
            int& axis=d.x ? shift.x : shift.y;
            const int delta=(d.x ? d.x : d.y)*overlap;
            if (axis*delta<0) return {};
            if (std::abs(delta)>std::abs(axis)) axis=delta;
        }
    }
    return shift;
}

static bool ProjectCurveIntervals(std::span<CurveCut> intervals,int stations,const CurveSeatTest& available,
    std::span<const std::size_t> priority,std::span<const CurveGap> gaps,const CurvePairFit& compatible,
    const CurveSeatPreference& touches)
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
        while (i<intervals.size() && available(i,intervals[i]) && (!touches || !touches(i,intervals[i]))) ++i;
        if (i==intervals.size()) return true;
    } else if (!priority.empty() && priority.size()!=intervals.size()) throw std::logic_error("missing interval priority");

    // One layer per interval, one node per available origin. An edge
    // joins ordered, physically compatible neighbours. Keep the layers
    // sorted and generate edges lazily: long clear reaches are dense.
    std::vector<std::vector<int>> starts(intervals.size());
    std::vector<int> advance,shift(intervals.size());
    for (auto cut : intervals) advance.push_back(cut.last-cut.first);
    const auto cutAt=[&](std::size_t i,int p) {
        return CurveCut{p,p+intervals[i].last-intervals[i].first};
    };
    const auto fits=[&](std::size_t i,int a,std::size_t j,int b) {
        return !compatible || (i<j ? compatible(i,cutAt(i,a),j,cutAt(j,b))
                                   : compatible(j,cutAt(j,b),i,cutAt(i,a)));
    };
    // Revise i against its neighbour j. Sorted bounds alone are an
    // exact support test for the ordinary non-overlap constraint.
    const auto revise=[&](std::size_t i,std::size_t j) {
        auto& domain=starts[i];
        const auto& peer=starts[j];
        const auto before=domain.size();
        if (i<j) {
            domain.erase(std::ranges::upper_bound(domain,peer.back()-advance[i]),domain.end());
            if (compatible) std::erase_if(domain,[&](int a) {
                const auto first=std::ranges::lower_bound(peer,a+advance[i]);
                return std::none_of(first,peer.end(),[&](int b){ return fits(i,a,j,b); });
            });
        } else {
            domain.erase(domain.begin(),std::ranges::lower_bound(domain,peer.front()+advance[j]));
            if (compatible) std::erase_if(domain,[&](int a) {
                auto past=std::ranges::upper_bound(peer,a-advance[j]);
                while (past!=peer.begin()) if (fits(i,a,j,*--past)) return false;
                return true;
            });
        }
        return domain.size()!=before;
    };

    // First establish reachability to the end, then from the start.
    // A requested gap may only use room witnessed by a real edge between
    // a reachable prefix and a viable suffix, never two unrelated extrema.
    int last=stations-1;
    for (auto j=intervals.size(); j-->0;) {
        auto& domain=starts[j];
        for (int k=0; k<=last-advance[j]; ++k)
            if (!available || available(j,cutAt(j,k))) domain.push_back(k);
        if (compatible && j+1<intervals.size()) revise(j,j+1);
        if (domain.empty()) return false;
        last=domain.back();
    }
    std::size_t strengthened=0;
    for (std::size_t j=1; j<intervals.size(); ++j) {
        const auto i=j-1;
        if (!gaps.empty() && gaps[i].requested>0) {
            int room=0;
            for (int a : starts[i]) {
                if (starts[j].back()-a-advance[i]<=room) break;
                for (auto it=starts[j].rbegin(); it!=starts[j].rend() && *it-a-advance[i]>room; ++it) {
                    if (!fits(i,a,j,*it)) continue;
                    room=std::min(gaps[i].requested,*it-a-advance[i]);
                    break;
                }
                if (room==gaps[i].requested) break;
            }
            if (room) {
                advance[i]+=room;
                strengthened=j;
            }
        }
        revise(j,i);
        if (starts[j].empty()) return false;
    }
    for (auto j=strengthened;j>0;--j) {
        revise(j-1,j);
        if (starts[j-1].empty()) return false;
    }
    // A preference reads a fixed declaration for this projection. A
    // neighbouring origin can support many candidates, so evaluate
    // its (sometimes expensive) approach geometry at most once.
    std::vector<std::vector<std::optional<CurveSeatCost>>> preferences(intervals.size());
    const auto preference=[&](std::size_t i,int pos) {
        auto& layer=preferences[i];
        if (layer.empty()) layer.resize(stations);
        auto& value=layer[pos];
        if (!value) value=touches(i,cutAt(i,pos));
        return *value;
    };
    std::vector<bool> pinned(intervals.size());
    for (std::size_t rank=0; rank<intervals.size(); ++rank) {
        const auto j=priority.empty() ? rank : priority[rank];
        if (j>=intervals.size() || pinned[j]) throw std::logic_error("invalid interval priority");
        auto& cut=intervals[j];
        const int n=cut.last-cut.first;
        auto& domain=starts[j];
        // Extra non-neighbour checks are not part of the chain proof.
        if (compatible) for (std::size_t k=0; k<pinned.size(); ++k)
            if (pinned[k] && (k+1<j || j+1<k))
                std::erase_if(domain,[&](int p){return !fits(j,p,k,starts[k].front());});
        if (domain.empty()) return false;
        auto lo=domain.begin(),hi=domain.end();
        int target=cut.first;
        if (j && j-1<gaps.size() && gaps[j-1].carry && cut.first<=intervals[j-1].last)
            target+=std::max(0,shift[j-1]);
        if (j<gaps.size() && gaps[j].carry && cut.last>=intervals[j+1].first)
            target+=std::min(0,shift[j+1]);
        auto at=std::lower_bound(lo,hi,target);
        if (at==hi || (at!=lo && target-at[-1]<=*at-target)) --at;
        // A contact can be clear itself yet force the next port to
        // the very last (clipped or crowded) seat. Rank the two adjacent
        // domains before fixing this station. Do not remove any seat.
        if (touches) {
            const auto crowded=[&](int pos) {
                auto count=preference(j,pos);
                for (int dir : {-1,1}) {
                    if (dir<0 ? !j : j+1==starts.size()) continue;
                    const auto k=dir<0 ? j-1 : j+1;
                    if (pinned[k]) continue;
                    const auto& other=starts[k];
                    auto begin=other.begin(),end=other.end();
                    if (dir<0) end=std::ranges::upper_bound(other,pos-advance[k]);
                    else begin=std::ranges::lower_bound(other,pos+advance[j]);
                    std::optional<CurveSeatCost> best;
                    for (auto it=begin; it!=end; ++it) {
                        if (!fits(j,pos,k,*it)) continue;
                        const auto cost=preference(k,*it);
                        if (!best || cost<*best) best=cost;
                        if (!cost) break;
                    }
                    count.Include(best.value_or(CurveSeatCost{1,0}));
                }
                return count;
            };
            if (crowded(*at)) {
                const auto key=[&](int p) { return std::pair{crowded(p),std::abs(p-target)}; };
                at=std::ranges::min_element(lo,hi,{},key);
            }
        }
        shift[j]=*at-cut.first;
        cut={*at,*at+n};
        domain.assign(1,cut.first);
        pinned[j]=true;
        // A pin can invalidate distant supports on either side. A layer
        // that did not shrink terminates that propagation direction.
        for (auto k=j;k>0 && revise(k-1,k);--k)
            if (starts[k-1].empty()) return false;
        for (auto k=j;k+1<starts.size() && revise(k+1,k);++k)
            if (starts[k+1].empty()) return false;
    }
    return true;
}

bool TrySeparateCurveIntervals(std::span<CurveCut> intervals,int stations,const CurveSeatTest& available,
    std::span<const std::size_t> priority,std::span<const CurveGap> gaps,const CurvePairFit& compatible,
    const CurveSeatPreference& touches)
{
    std::vector<CurveCut> draft(intervals.begin(),intervals.end());
    if (!ProjectCurveIntervals(draft,stations,available,priority,gaps,compatible,touches)) return false;
    std::ranges::copy(draft,intervals.begin());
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
        {
            const auto describe=[](CliffPort p) {
                return "("+std::to_string(p.cell.x)+","+std::to_string(p.cell.y)+") facing "+std::to_string(p.facing);
            };
            const auto actual=count ? describe(PortAtEdge(start ? contour.Edges().front() : contour.Edges().back(),start)) : "empty";
            throw std::runtime_error("fixed terminal no longer matches its curve endpoint on contour "+
                std::to_string(connection.contour)+(start ? " start" : " end")+", expected "+
                describe(Across(port))+", found "+actual);
        }
        return;
    }
    if (connection.datum!=contour.low || first<0 || first>=count || last<first || last-first>=count
        || (!contour.closed && (last>=count
            || (!first && ground.Contains(Across(connection.ports[0]).cell))
            || (last==count-1 && ground.Contains(Across(connection.ports[1]).cell)))))
        throw std::runtime_error("invalid original curve interval for a fixed insertion");
    const auto& entry=contour.Edges()[first];
    const auto& exit=contour.Edges()[last%count];
    const auto check=[&](int i,int station,CliffPort actual) {
        const auto wanted=connection.ports[i];
        if (wanted==actual) return;
        const auto point=[](Point p) { return "("+std::to_string(p.x)+","+std::to_string(p.y)+")"; };
        throw std::runtime_error("curve interval does not match both fixed ports on contour "+
            std::to_string(connection.contour)+" at "+std::to_string(station)+" of "+std::to_string(count)+
            ", expected "+point(wanted.cell)+", found "+point(actual.cell));
    };
    check(0,first,PortAtEdge(entry,true));
    check(1,last,PortAtEdge(exit,false));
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
    std::span<const Contour> shores,std::span<const Contour> originalRelief,std::span<const Contour> originalBanks,
    std::optional<BoundaryRevision> before)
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
    for (std::size_t id=0; id<junctions.size(); ++id) {
        auto& j=junctions[id];
        j.sources.clear();
        for (const auto& c : j.bindings) {
            const auto number=j.sources.size();
            const bool wet=c.contour>=relief.size(),start=c.Uses(1);
            const auto& path=(wet ? shores[c.contour-relief.size()] : relief[c.contour]).Edges();
            const auto fromPort=[&](const auto& edges,std::size_t i) {
                return edges[start ? i : edges.size()-1-i];
            };
            // Resolve the actual incoming arm by its port, before the
            // new revision replaces both indexes. A free arm may be
            // translated completely between two displaced terminals.
            std::optional<Station> incoming;
            if (before && wet) {
                const auto& joint=before->layout.Items().at({FixtureId::Junction,id});
                const auto& tip=joint.ports.at({CurveId::Boundary,number});
                const auto& old=before->lines[tip.curve.index];
                if (!old.waterRegion || tip.side!=int(start))
                    throw std::logic_error("changed incoming terminal side");
                for (std::size_t i=0; i<old.Edges().size(); ++i) {
                    const auto e=fromPort(old.Edges(),i);
                    if (auto hit=original[1].find(e); hit!=original[1].end()) {
                        incoming=hit->second;
                        break;
                    }
                }
            }
            // Once the input socket has identified this arm, only the
            // rebound arm can retain its stations. Another reach can pass
            // through the same cell at a different water level.
            const auto survives=[&](RimEdge edge) {
                return incoming ? std::ranges::find(path,edge)!=path.end() : retained.contains(edge);
            };
            // Retain a surviving station of this parent where possible.
            // An exposed shared wall may instead derive from the high rim.
            for (std::size_t i=0; i<path.size(); ++i) {
                const auto edge=fromPort(path,i);
                const bool bank=wet && original[1].contains(edge);
                const auto hit=original[bank].find(edge);
                if (hit==original[bank].end() || (incoming && (!bank || hit->second.first!=incoming->first))) continue;
                const auto [guide,k]=hit->second;
                const auto& parent=(bank ? originalBanks : originalRelief)[guide];
                const auto& edges=parent.Edges();
                const auto n=edges.size();
                std::size_t count=0;
                while (count+1<n) {
                    if (!parent.closed && (start ? k==count : k+1+count==n)) break;
                    if (survives(edges[(start ? k+n-count-1 : k+1+count)%n])) break;
                    ++count;
                }
                const auto first=start ? (k+n-count)%n : k+1;
                j.sources.push_back({bank,guide,k,n,first,first+count});
                break;
            }
            if (number!=j.sources.size()) continue;
            if (!incoming) throw std::runtime_error("terminal lost every anchor on its original guide");
            const auto [guide,k]=*incoming;
            const auto& parent=originalBanks[guide];
            const auto& edges=parent.Edges();
            const auto n=edges.size();
            std::size_t count=1;
            while (count<n && (parent.closed || (start ? k+count<n : k>=count)) &&
                !survives(edges[(start ? k+count : k+n-count)%n])) ++count;
            const auto first=start ? k : (k+n+1-count)%n;
            j.sources.push_back({true,guide,k,n,first,first+count});
        }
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
    connection.end=first ? CurveConnection::End::Start : CurveConnection::End::Finish;
    return connection;
}

std::optional<Point> FixedSpace::InwardLanding(RimEdge edge) const
{
    if (!overlays.contains(edge.high) && !overlays.contains(edge.Low())) return {};
    auto p=edge.high;
    while (overlays.contains(p)) p=p-Direction[edge.outward];
    if (landings.contains(p)) return p;
    return {};
}

// The first and last edges are the two unshared arms. Orient the
// other trace along the common run. Around the two ends of its strip
// the same lane order is read in opposite cyclic directions.
bool OrderedGuideContact(std::span<const RimEdge> run,std::span<const RimEdge> other)
{
    if (run.size()<3 || other.size()<run.size()) return false;
    const auto start=run[1].Start();
    const auto at=std::ranges::find(other,start,&RimEdge::Start);
    if (at==other.end() || at==other.begin()) return false;
    const auto n=std::ptrdiff_t(run.size());
    const auto k=at-other.begin();
    const bool forward=*at==run[1];
    if (forward ? k+n-1>std::ptrdiff_t(other.size()) : k<n-1) return false;
    const auto edge=[&](std::ptrdiff_t i) {
        if (forward) return other[k+i-1];
        const auto e=other[k-i];
        return RimEdge{e.Low(),e.outward^2};
    };
    for (std::ptrdiff_t i=1;i<n-1;++i) if (edge(i)!=run[i]) return false;
    const auto order=[](int base,int left,int right) {
        const int a=(left-base+4)%4,b=(right-base+4)%4;
        return a && b ? a-b : 0;
    };
    const int in=order(run[1].outward,run.front().outward^2,edge(0).outward^2);
    const int out=order(run[n-2].outward^2,run.back().outward,edge(n-1).outward);
    return in*out<0;
}

namespace
{
bool SupportsGuideEdge(const FixtureLayout& layout,const Contour& curve,
    const ArcAccess& active,RimEdge e)
{
    const auto& profile=ProfileFor(curve);
    const auto& fixed=layout.Obstacles();
    if (profile.heightStep) {
        if (fixed.HoldsTier(e.high) && fixed.HoldsTier(e.Low()))
            for (const auto& [id,object] : layout.Items())
                if (object.HoldsTier(e.high) && object.HoldsTier(e.Low())) return false;
    }
    if (fixed.ReachesCeiling(e.high,curve.low+profile.heightStep) || fixed.ReachesCeiling(e.Low(),curve.low)) return false;
    const auto free=[&](Point p) {
        return !layout.Strips().contains(p) && !fixed.GuideBlocked(p,active);
    };
    const bool high=free(e.high),low=free(e.Low());
    if (high && low) return true;
    if (!profile.CoversEdge(high,low)) return false;
    // A turn at a socket may share its own native end face.
    for (int side : {0,1}) if (active.ends[side]) {
        const auto& socket=*active.ends[side];
        const RimEdge root{socket.port.cell,CliffOutward(socket.port)};
        if (side ? e.End()!=root.Start() : e.Start()!=root.End()) continue;
        const auto face=high ? root.Low() : root.high;
        if ((high ? e.Low() : e.high)==face && layout.Items().at(socket.owner).body.contains(face))
            return true;
    }
    return false;
}

// Winding is measured from the original contact, before the nearest
// station projection can cross the mouth of a return. Transfer the tips
// in the same order as PreservesFacePoints. This is a reference for the
// directed trace, not a path to install or a second search.
std::vector<RimEdge> ProjectArm(std::span<const RimEdge> source,std::span<const RimEdge> preferred,
    Point a,Point b,std::span<const Point> marks)
{
    auto guide=ProjectGuideEnds(preferred,a,b);
    if (PreservesFacePoints(source,guide,a,b,marks)) return guide;
    guide=ProjectGuideEnds({},a,source.front().Start());
    guide.insert(guide.end(),source.begin(),source.end());
    const auto tail=ProjectGuideEnds({},source.back().End(),b);
    guide.insert(guide.end(),tail.begin(),tail.end());
    return guide;
}

// A movable piece ends at the next real contact. The same exchange
// handles an ordinary neighbour without contacts, including a loop.
struct GuideArm {
    std::size_t line;
    ArcAccess access;
    std::vector<RimEdge> source,route;
    std::optional<RimEdge> first,last;
    bool ring=false;
    BorderSlides slides;
    std::optional<RimEdge> anchor;
    std::array<std::optional<Point>,2> pending{};
    Point Tip(int side) const { return side ? last->Start() : first->End(); }
    // A junction can rotate its socket across the lip of a tight
    // return. Keeping the old hook behind the frame would force its
    // other arms to wrap around the socket too. Splice the preference
    // on the approach side. Keep the source and winding witnesses.
    std::vector<RimEdge> Project(Point a,Point b,const CurveArrangement* graph) const {
        std::span<const RimEdge> part=source;
        if (graph && !anchor) for (int side : {0,1}) {
            if (part.empty() || !access.ends[side]) continue;
            const auto end=side ? part.back().End() : part.front().Start();
            if (graph->Ends(end).size()<2) continue;
            const auto tip=Tip(side);
            const auto axis=tip-(side ? last->End() : first->Start());
            int behind=0;
            for (std::size_t i=0;i<part.size();++i) {
                const auto v=(side ? part[part.size()-1-i].Start() : part[i].End())-tip;
                if (std::max(std::abs(v.x),std::abs(v.y))>2*CliffPortApproach+1) break;
                const int along=v.x*axis.x+v.y*axis.y;
                behind=std::max(behind,-along);
                if (along<0) continue;
                if (behind>=CliffPortApproach && std::abs(v.x*axis.y-v.y*axis.x)>=CliffPortApproach)
                    part=side ? part.first(part.size()-1-i) : part.subspan(i+1);
                break;
            }
        }
        std::vector<Point> landmarks;
        if (graph && !source.empty() && (a!=source.front().Start() || b!=source.back().End()))
            for (auto p:graph->Witnesses(line)) if (graph->Landmarks().contains(p)) landmarks.push_back(p);
        return ProjectArm(source,part,a,b,landmarks);
    }
    // A slide has a separate directed transfer along the perimeter.
    // The free-guide search includes it in its prefix/suffix winding.
    bool PreservesFaces(std::span<const RimEdge> path,const CurveArrangement* graph) const {
        return !graph || !slides[0].empty() || !slides[1].empty() ||
            PreservesFacePoints(source,path,Tip(0),Tip(1),graph->Witnesses(line));
    }
    // Along a movable perimeter an exposed arm may end on the fixed
    // vertex itself. The perimeter edit still owns the displaced arc.
    bool Joined(Point a,Point b) const {
        return a==b || (slides[1].empty() && slides[0].contains(b))
            || (slides[0].empty() && slides[1].contains(a));
    }
};

struct GuidePiece {
    std::vector<RimEdge> fixed;
    std::optional<std::size_t> arm;
};

class GuideExchange {
public:
    GuideExchange(const MapDomain& domain,std::span<const Contour> guides,bool measuring=false) :
        domain_(domain),guides_(guides),measuring_(measuring),pieces_(guides.size()) {}

    SpaceConflict Read(std::span<const RimEdge> retained,const CurveArrangement* graph);
    std::optional<TerminalFit> Measure(const TerminalFit& previous,Point shift,const TerminalFit* best,
        bool requireReachable) const;

    void Anchor(std::size_t id,std::vector<RimEdge> edges) {
        for (auto e : edges) {
            fixed_.insert(e.Start());
            fixed_.insert(e.End());
        }
        if (!measuring_) pieces_[id].push_back({std::move(edges)});
    }

    void Link(GuideArm arm,bool active) {
        if (measuring_) {
            if (!arm.ring) arms_.push_back(std::move(arm));
            return;
        }
        const auto k=arms_.size();
        auto& list=pieces_[arm.line];
        if (list.empty()) list.push_back({});
        list.back().arm=k;
        if (active) {
            edited_.insert(arm.line);
            order_.push_back(k);
        } else {
            arm.route=arm.source;
            Index(k,arm.route);
        }
        arms_.push_back(std::move(arm));
    }

    SpaceConflict Apply(std::span<Contour> destination,std::optional<BorderEdit> border) {
        graph_=border ? &border->graph : nullptr;
        support_=border ? border->support : nullptr;
        // A socket already owns its fixed first edge before its
        // ordinary arm is traced. A neighbouring curve crossing that
        // edge must yield even if the new arm goes the other way.
        for (std::size_t k=0; k<arms_.size(); ++k) {
            const auto& arm=arms_[k];
            if (arm.route.empty()) continue;
            const auto touches=[&](Point v) {
                if (!arm.ring && (v==arm.Tip(0) || v==arm.Tip(1))) return false;
                return fixed_.contains(v);
            };
            if (std::ranges::none_of(arm.route,[&](auto e){return touches(e.Start()) || touches(e.End());})) continue;
            Release(k);
            order_.push_back(k);
        }
        // A short arm between two fixed contacts has fewer ways
        // around a disputed lane. Connect those before long returns.
        std::ranges::stable_sort(order_,{},[&](auto k) {
            const auto& arm=arms_[k];
            const auto& ends=arm.access.ends;
            const int fixed=int(bool(ends[0]))+int(bool(ends[1]));
            const auto span=support_ && support_->intersections && fixed==2 ? arm.source.size() : 0;
            bool wraps=false;
            if (span && arm.first && arm.last) {
                const auto delta=arm.Tip(0)-arm.Tip(1);
                wraps=span>std::size_t(4*(std::abs(delta.x)+std::abs(delta.y)+CliffPortApproach));
            }
            return std::tuple{-fixed,!wraps,span};
        });
        for (auto k : order_) if (auto why=Connect(k,0)) return why;
        // Nothing has been exposed to the map. Assemble the new owners
        // only after every displaced arm has regained both contacts.
        std::map<std::size_t,Contour> joined;
        for (auto id : edited_) {
            auto& c=guides_[id];
            std::vector<RimEdge> result;
            const auto append=[&](const auto& part) {
                const bool shared=!result.empty() && !part.empty() && result.back()==part.front();
                result.insert(result.end(),part.begin()+int(shared),part.end());
            };
            for (const auto& piece : pieces_[id]) {
                append(piece.fixed);
                if (piece.arm) append(arms_[*piece.arm].route);
            }
            if (result.empty() || !ContinuousGuide(result,c.closed))
                return {c.Edges().front().high,"invalid rejoined guide"};
            joined.emplace(id,Contour(c.low,c.closed,std::move(result),c.waterRegion,c.heightStep));
        }
        // Only this final assignment publishes a moved end. The hidden
        // closure follows the real perimeter in the orientation of the arc.
        if (border) for (const auto& arm : arms_) for (int side : {0,1}) {
            const auto& slide=arm.slides[side];
            if (slide.empty() || !joined.contains(arm.line)) continue;
            const auto tip=[&](const Contour& curve) {
                return side ? curve.Edges().back().End() : curve.Edges().front().Start();
            };
            const auto from=tip(guides_[arm.line]);
            auto p=tip(joined.at(arm.line));
            while (p!=from) {
                const auto e=slide.at(p);
                border->changes.perimeter[arm.line].push_back(side ? RimEdge{e.Low(),e.outward^2} : e);
                p=e.Start();
            }
        }
        if (border) for (auto id : absorbed_) {
            const auto& loop=guides_[id];
            border->changes.retired.push_back(id);
            destination[id]=Contour(loop.low,true,{},loop.waterRegion,loop.heightStep);
        }
        for (auto& [id,c] : joined) destination[id]=std::move(c);
        return {};
    }

private:
    const MapDomain& domain_;
    std::span<const Contour> guides_;
    const bool measuring_;
    std::vector<std::vector<GuidePiece>> pieces_;
    std::vector<GuideArm> arms_;
    std::vector<std::size_t> order_;
    std::set<std::size_t> edited_,absorbed_;
    std::set<Point> fixed_,moving_;
    std::map<Point,std::set<std::size_t>> at_;

    void Index(std::size_t k,std::span<const RimEdge> path) {
        for (auto edge : path) for (auto v : {edge.Start(),edge.End()}) {
            at_[v].insert(k);
            moving_.insert(v);
        }
    }

    void Release(std::size_t k) {
        for (auto edge : arms_[k].route) for (auto v : {edge.Start(),edge.End()}) {
            auto it=at_.find(v);
            if (it!=at_.end() && it->second.erase(k) && it->second.empty()) {
                at_.erase(it);
                moving_.erase(v);
            }
        }
    }

    const CurveArrangement* graph_=nullptr;
    const TerminalFit* support_=nullptr;

    // A shortcut may pass over several nested cycles without touching
    // their boundaries. Preserving only one leaves the others unprotected.
    std::vector<Point> ReturnWitnesses(const GuideArm& arm,std::span<const RimEdge> guide) const {
        std::vector<Point> result;
        const auto& fixed=domain_.fixtures.All();
        if (!fixed.mounted.empty()) for (auto edge : arm.source)
            for (auto p : {edge.high,edge.Low()}) if (fixed.MountAt(p)) result.push_back(p);
        if (!graph_ || guide.empty()) return result;
        const auto witnesses=graph_->Witnesses(arm.line);
        // A movable map end can slide along the border, not across an
        // interior landmark. GuideCover accounts for the swept border.
        if (!arm.slides[0].empty() || !arm.slides[1].empty()) {
            for (auto p:witnesses) if (graph_->Landmarks().contains(p)) result.push_back(p);
            return result;
        }
        if (witnesses.empty()) return result;
        // Rank the terminals against every incident face. With only the
        // chord witnesses, an unmarked arm falls back to a shortest join
        // even when its detour would cross an island. Keep every witness
        // when both terminals are fixed. A moving end can still exchange
        // faces with its neighbours, subject to the explicit landmarks.
        if (measuring_ || (arm.access.ends[0] && arm.access.ends[1])) {
            result.insert(result.end(),witnesses.begin(),witnesses.end());
            return result;
        }
        const auto shortcut=ProjectGuideEnds({},guide.front().Start(),guide.back().End());
        const auto changed=ChangedFacePoints(guide,shortcut,witnesses);
        result.insert(result.end(),changed.begin(),changed.end());
        for (auto p : witnesses) if (graph_->Landmarks().contains(p) &&
            std::ranges::find(result,p)==result.end()) result.push_back(p);
        return result;
    }

    // A ring with no contacts can lose every exposed edge to a
    // reserved approach. Keep the complete directed loop in its face.
    bool MoveRing(std::size_t k) {
        auto& arm=arms_[k];
        if (!graph_) return false;
        const auto& source=arm.source;
        const auto outer=graph_->OutsideLoop(arm.line,TwiceDirectedArea(source)>0);
        if (!outer) return false;
        const auto& fixtures=domain_.fixtures;
        const auto& all=fixtures.All();
        FixedSpace shape;
        std::set<Point> outline,vertices;
        for (auto [p,side] : SweptArcSides({},source)) {
            if (all.SurfaceBody(p) || all.landings.contains(p) || fixtures.Strips().contains(p)) return false;
            shape.clearance.insert(p);
        }
        if (shape.clearance.empty()) return false;
        for (auto edge : source) {
            vertices.insert(edge.Start());
            outline.insert(edge.high);
            outline.insert(edge.Low());
        }
        std::set<Point> used;
        fixtures.Obstacles().VisitBlocked([&](Point p){used.insert(p);});
        for (auto [p,z] : fixtures.Strips().Cells()) used.insert(p);
        auto occupied=fixed_;
        occupied.insert(moving_.begin(),moving_.end());
        FixedSpaceProjection::Spans rows;
        const auto exclude=[&](const auto& cells,const auto& other) {
            FixedSpaceProjection::Exclude(rows,cells,FixedSpaceProjection::Rows(other));
        };
        exclude(outline,used);
        exclude(vertices,occupied);
        FixedSpaceProjection::Exclude(rows,shape.clearance,*outer);
        rows=UnionRegionSpans(std::move(rows));
        // A planned face uses its interior witness to find its opposite
        // entrance. A rigid slide that leaves that point outside would
        // silently turn both fronts into unrelated singletons. Let the
        // ordinary exposed-arc exchange reshape the ring in that case.
        std::optional<Point> landmark;
        const auto& action=domain_.symmetry;
        if (!action.fronts.empty()) {
            const int front=action.Fronts(guides_).at(arm.line);
            if (front>=0) landmark=action.fronts[front].inside;
        }
        const auto shift=FixedOffsets{rows,shape}.Nearest([&](Point d) {
            if (landmark && !shape.clearance.contains(*landmark-d)) return false;
            // A rigid move has no open arc on which to enforce winding.
            // Keep both membership and exclusion for every retained
            // landmark, including those on neighbouring water bodies.
            for (auto p : graph_->Landmarks())
                if (shape.clearance.contains(p)!=shape.clearance.contains(p-d)) return false;
            for (auto e : source) {
                e.high=e.high+d;
                if (!e.InMap(domain_) || !SupportsGuideEdge(fixtures,guides_[arm.line],arm.access,e)) return false;
            }
            return true;
        });
        if (!shift) return false;
        arm.route=source;
        for (auto& e : arm.route) e.high=e.high+*shift;
        edited_.insert(arm.line);
        Index(k,arm.route);
        return true;
    }

    // A translated ring is already connected. Otherwise expose the
    // middle of a continuous free section for the ordinary arm solver.
    bool ExposeRing(std::size_t k,std::vector<RimEdge>& guide,std::optional<RimEdge>& pivot,
        const auto& accepts) {
        const auto& original=arms_[k].source;
        const auto n=guide.size();
        const auto exposed=[&](RimEdge e) {
            return accepts(e) && !fixed_.contains(e.Start()) && !fixed_.contains(e.End());
        };
        std::size_t center=0;
        const auto select=[&](const auto& project) {
            std::size_t length=0,best=0;
            std::optional<RimEdge> last;
            for (std::size_t i=0; i<2*n; ++i) {
                auto e=project(guide[i%n]);
                if (!e || !last || last->End()!=e->Start()) length=0;
                last=e;
                if (e && ++length>best) {
                    best=length;
                    center=(i-length/2)%n;
                    if (length==n) break;
                }
            }
            if (best) pivot=project(guide[center]);
        };
        // A free loop can translate inside its parent. A single
        // exposed edge is not evidence that the rest can close there.
        if (!std::ranges::all_of(original,exposed) && MoveRing(k)) return true;
        select([&](RimEdge e){return exposed(e) ? std::optional{e} : std::nullopt;});
        if (!pivot) {
            // Even when no original edge is exposed the same loop
            // can yield inwards. Move the cut, not the whole face.
            const auto inside=SweptArcSides({},original);
            select([&](RimEdge e) -> std::optional<RimEdge> {
                const bool right=inside.contains(e.high);
                const auto step=right ? e.high-e.Low() : e.Low()-e.high;
                for (;;) {
                    e.high=e.high+step;
                    if (!inside.contains(right ? e.high : e.Low())) return {};
                    if (exposed(e)) return e;
                }
            });
            if (!pivot) return false;
        }
        std::rotate(guide.begin(),guide.begin()+center,guide.end());
        guide.erase(guide.begin());
        if (*pivot!=original[center]) guide=ProjectGuideEnds(guide,pivot->End(),pivot->Start());
        return true;
    }

    // Overlap alone is not a separator. Test the remaining ports in the
    // dual layout before replacing a preferred course by a shorter one.
    // Each query releases only the two incident sockets, never the
    // interior vertices of the splice that is being evaluated.
    bool Separates(const std::set<std::size_t>& peers,const std::set<Point>& held) const {
        auto occupied=fixed_;
        occupied.insert(held.begin(),held.end());
        const auto dual=CurveArrangement::Barriers(domain_,occupied);
        for (auto j : peers) {
            const auto& arm=arms_[j];
            if (arm.ring || !arm.slides[0].empty() || !arm.slides[1].empty()) continue;
            const auto a=arm.Tip(0),b=arm.Tip(1);
            std::vector<Point> release;
            for (int i : {0,1}) {
                for (int d=0;d<4;++d) release.push_back(arm.Tip(i)-RimEdge{{},d}.Start());
                if (const auto& end=arm.access.ends[i]) {
                    const auto& room=domain_.fixtures.Items().at(end->owner).portSpace.at(end->port);
                    release.insert(release.end(),room.begin(),room.end());
                }
            }
            const auto available=[&](Point v){return v==a || v==b || !occupied.contains(v);};
            if (!dual.Connected(a,b,release,[&](RimEdge e) {
                return e.InMap(domain_) && available(e.Start()) && available(e.End()) &&
                    SupportsGuideEdge(domain_.fixtures,guides_[arm.line],arm.access,e);
            })) return true;
        }
        return false;
    }

    // The terminal survey has already measured paths in one common
    // layout. Where the preferred splice displaces another arm, project
    // that connected set together instead of committing a shortcut that
    // can seal a neighbour inside a loop. Uncontested guides are untouched.
    bool JointRouteCached(std::size_t k) {
        if (!support_ || !graph_) return false;
        std::vector<std::size_t> group{k};
        std::vector<const std::vector<RimEdge>*> routes;
        std::set<Point> occupied;
        for (std::size_t i=0;i<group.size();++i) {
            const auto& arm=arms_[group[i]];
            if (arm.ring || arm.anchor || !arm.slides[0].empty() || !arm.slides[1].empty()) return false;
            const auto it=support_->routes.find({arm.line,*arm.first,*arm.last});
            if (it==support_->routes.end()) return false;
            const auto& path=it->second;
            const auto a=arm.Tip(0),b=arm.Tip(1);
            if (path.empty() || a==b || path.front().Start()!=a || path.back().End()!=b ||
                !arm.PreservesFaces(path,graph_)) return false;
            // A measured detour can already take the correct side of a
            // retained seam. Check its actual winding before reusing it.
            const auto guide=arm.Project(a,b,graph_);
            if (!PreservesFacePoints(guide,path,a,b,ReturnWitnesses(arm,guide))) return false;
            auto cursor=a;
            for (auto e : path) {
                if (e.Start()!=cursor || !e.InMap(domain_) || e.End()==arm.first->Start() ||
                    e.Start()==arm.last->End() || !SupportsGuideEdge(domain_.fixtures,guides_[arm.line],arm.access,e))
                    return false;
                cursor=e.End();
                if (cursor==b) continue;
                if (fixed_.contains(cursor) || graph_->OnPerimeter(cursor) || !occupied.insert(cursor).second)
                    return false;
                // Close over other live arms only if their actual
                // vertices are needed by the proposed assignment.
                if (auto hit=at_.find(cursor);hit!=at_.end()) for (auto other : hit->second)
                    if (std::ranges::find(group,other)==group.end()) group.push_back(other);
            }
            routes.push_back(&path);
        }
        // Nothing moves until every affected interval has a witness
        // with the same ports, no repeated vertices and no conflicts.
        for (auto id : group) if (id!=k) Release(id);
        for (std::size_t i=0;i<group.size();++i) {
            auto& arm=arms_[group[i]];
            arm.route=*routes[i];
            edited_.insert(arm.line);
            Index(group[i],arm.route);
        }
        return true;
    }

    bool JointRouteTrace(std::size_t k,const std::set<std::size_t>& peers,const std::set<Point>& held) {
        if (held.empty()) return false;
        std::vector<std::size_t> group{k};
        for (auto id : peers) {
            if (id==k) continue;
            const auto& other=arms_[id];
            if (other.ring || other.anchor || other.slides[0].size() || other.slides[1].size()) return false;
            group.push_back(id);
        }
        const auto& arm=arms_[k];
        if (arm.ring || arm.anchor || arm.slides[0].size() || arm.slides[1].size()) return false;

        const auto edgeOk=[&](std::size_t id,RimEdge e) {
            const auto& a=arms_[id];
            if (!e.InMap(domain_)) return false;
            if (a.first && e.End()==a.first->Start()) return false;
            if (a.last && e.Start()==a.last->End()) return false;
            return SupportsGuideEdge(domain_.fixtures,guides_[a.line],a.access,e);
        };

        // Vertices of arms outside this exchange cannot yield. A shared
        // vertex stays fixed if even one of its owners is outside the group.
        auto retained=fixed_;
        for (const auto& [point,owners] : at_)
            if (std::ranges::any_of(owners,[&](auto id) { return id!=k && !peers.contains(id); }))
                retained.insert(point);

        // Estimate a corridor between each peer's terminals, minimizing
        // crossings of the proposed arm. This hint sees fixed obstacles only.
        // Actual routes below must also avoid all retained vertices.
        std::set<Point> avoid;
        for (std::size_t j : peers) {
            const auto start=arms_[j].Tip(0),goal=arms_[j].Tip(1);
            if (start==goal) return false;
            using Cost=std::pair<int,int>;
            const auto h=[&](Point p){return std::abs(p.x-goal.x)+std::abs(p.y-goal.y);};
            std::priority_queue<std::tuple<int,int,int,int>,std::vector<std::tuple<int,int,int,int>>,std::greater<>> open;
            std::map<Point,Cost> dist;
            std::map<Point,Point> prev;
            dist[start]={0,0};
            open.emplace(0,h(start),start.x,start.y);
            bool found=false;
            while (!open.empty()) {
                const auto [crossings,estimate,x,y]=open.top(); open.pop();
                const Point u{x,y};
                const auto current=dist.at(u);
                if (crossings!=current.first || estimate-h(u)!=current.second) continue;
                if (u==goal) { found=true; break; }
                for (int facing=0;facing<4;++facing) {
                    const RimEdge edge{u-RimEdge{{},facing}.Start(),facing};
                    const Point t=edge.End();
                    if ((t!=goal && fixed_.contains(t)) || !edgeOk(j,edge)) continue;
                    const Cost next{crossings+(held.contains(t)?1:0),current.second+1};
                    const auto it=dist.find(t);
                    if (it!=dist.end() && it->second<=next) continue;
                    dist[t]=next;
                    prev[t]=u;
                    open.emplace(next.first,next.second+h(t),t.x,t.y);
                }
            }
            if (!found) return false;
            for (Point at=goal;;at=prev.at(at)) {
                avoid.insert(at);
                if (at==start) break;
            }
        }
        avoid.erase(arm.Tip(0));
        avoid.erase(arm.Tip(1));

        // Verify the actual returned paths, including their face witnesses.
        // Finding a second abstract connection would not certify these paths.
        std::vector<std::vector<RimEdge>> newRoutes(group.size());
        const std::set<Point> movable;
        for (std::size_t m=0;m<group.size();++m) {
            const auto id=group[m];
            const auto& current=arms_[id];
            const auto a=current.Tip(0),b=current.Tip(1);
            const auto guide=current.Project(a,b,graph_);
            GuideIncidence incidence{movable,current.slides,ReturnWitnesses(current,guide)};
            auto blocked=retained;
            if (!m) blocked.insert(avoid.begin(),avoid.end());
            auto& path=newRoutes[m];
            path=TraceNativeArc(domain_,current.source,guide,{},[&](RimEdge e){return edgeOk(id,e);},blocked,&incidence);
            if (path.empty() || path.front().Start()!=a || path.back().End()!=b ||
                !current.PreservesFaces(path,graph_) || !PreservesFacePoints(guide,path,a,b,incidence.witnesses)) return false;
            for (const auto& e : path)
                if (e.End()!=b && !retained.insert(e.End()).second) return false;
        }
        for (auto id : group) Release(id);
        for (std::size_t m=0;m<group.size();++m) {
            auto& target=arms_[group[m]];
            target.route=std::move(newRoutes[m]);
            edited_.insert(target.line);
            Index(group[m],target.route);
        }
        return true;
    }

    bool JointRoute(std::size_t k,const std::set<std::size_t>& peers,const std::set<Point>& held) {
        return JointRouteCached(k) || JointRouteTrace(k,peers,held);
    }

    SpaceConflict Connect(std::size_t k,int depth) {
        auto& arm=arms_[k];
        const auto& active=arm.access;
        const auto& original=arm.source;
        const auto& curve=guides_[arm.line];
        const auto accepts=[&](RimEdge e) {
            if (!e.InMap(domain_)) return false;
            if (!arm.ring && ((arm.slides[0].empty() && e.End()==arm.first->Start()) ||
                (arm.slides[1].empty() && e.Start()==arm.last->End()))) return false;
            return SupportsGuideEdge(domain_.fixtures,curve,active,e);
        };
        auto guide=original;
        std::optional<RimEdge> pivot;
        if (arm.ring) {
            // Cut the cycle in an exposed run. The pivot and its
            // incident inner face move together; the stored first edge
            // is not a contact. Use the same splice as an open arm.
            if (!ExposeRing(k,guide,pivot,accepts))
                return {guide.front().high,"no exposed edge on displaced ring"};
            if (!pivot) return {};
            if (guide.empty()) return {pivot->high,"missing return on displaced ring"};
        } else {
            const auto a=arm.slides[0].empty() ? arm.first->End() : arm.first->Start();
            const auto b=arm.slides[1].empty() ? arm.last->Start() : arm.last->End();
            if (arm.Joined(a,b)) {
                arm.route.clear();
                edited_.insert(arm.line);
                return {};
            }
            guide=arm.Project(a,b,graph_);
            if (guide.empty()) return {a,"empty connection between distinct terminals"};
        }
        const auto a=guide.front().Start(),b=guide.back().End();
        auto seam=arm.anchor;
        if (pivot) {
            seam=pivot;
            const auto interior=SweptArcSides({},original);
            if (!interior.contains(pivot->high)) seam=RimEdge{pivot->Low(),pivot->outward^2};
            // Use the opposite exposed section of the same interior
            // when the bend between them must be withdrawn.
            const auto inward=seam->high-seam->Low();
            for (auto p=seam->high+inward; interior.contains(p); p=p+inward) {
                const auto available=[&](int d) {
                    const RimEdge e{p,d};
                    // A witness on the far side of a live arm would force
                    // this ring to drag the arm past its own interior. Stop
                    // the witness here; the route itself remains movable.
                    return !fixed_.contains(e.Start()) && !moving_.contains(e.Start()) && accepts(e);
                };
                if (!std::ranges::all_of(std::views::iota(0,4),available)) break;
                seam->high=p;
            }
        }
        auto witnesses=ReturnWitnesses(arm,guide);
        // A winding return has a measured route through the moving arms.
        // Keep its full winding and let the usual peer exchange give way
        // at movable contacts. Fixed seats still participate in tracing.
        bool measured=false;
        if (!depth && support_ && support_->intersections && !arm.ring && !seam &&
            arm.slides[0].empty() && arm.slides[1].empty() &&
            original.size()>std::size_t(4*(std::abs(a.x-b.x)+std::abs(a.y-b.y)+CliffPortApproach))) {
            const auto it=support_->routes.find({arm.line,*arm.first,*arm.last});
            if (it!=support_->routes.end() && !it->second.empty() && it->second.front().Start()==a &&
                it->second.back().End()==b && arm.PreservesFaces(it->second,graph_) &&
                PreservesFacePoints(guide,it->second,a,b,witnesses)) {
                guide=it->second;
                measured=true;
            }
        }
        const std::set<Point> none;
        GuideIncidence incidence{measured ? none : moving_,arm.slides,std::move(witnesses)};
        if (seam) incidence.witnesses.push_back(seam->high);
        bool searchCapped=false;
        arm.route=TraceNativeArc(domain_,original,guide,{},[&](RimEdge edge) {
            return (!pivot || edge.Start()!=a || edge.End()!=b) && accepts(edge);
        },fixed_,&incidence,&searchCapped);
        if (pivot && !arm.route.empty()) arm.route.insert(arm.route.begin(),*pivot);
        if (arm.route.empty()) return {b,searchCapped ? "native curve search capped before a passage was found"
            : arm.ring ? "open return on displaced ring"
            : "no clear passage between fixed contacts"};
        edited_.insert(arm.line);

        std::set<std::size_t> peers;
        std::set<Point> held;
        for (auto edge : arm.route) for (auto v : {edge.Start(),edge.End()}) {
            if (!arm.ring && ((v==a && arm.slides[0].empty()) || (v==b && arm.slides[1].empty()))) continue;
            if (auto it=at_.find(v);it!=at_.end()) peers.insert(it->second.begin(),it->second.end());
            if (!fixed_.contains(v)) held.insert(v);
        }
        if (!peers.empty() && support_ && Separates(peers,held) && JointRoute(k,peers,held)) return {};
        fixed_.insert(held.begin(),held.end());
        if (!peers.empty() && depth>=5) return {b,"curve displacement depth exceeded"};
        for (auto other : peers) Release(other);
        for (auto other : peers) if (auto why=Connect(other,depth+1)) return why;
        for (auto vertex : held) fixed_.erase(vertex);
        Index(k,arm.route);
        return {};
    }
};

// Across a concave corner the two diagonal cells share just one
// neighbour on their own side of the curve. A projection onto the
// LocalSize edge can leave both cells playable and still lose that
// neighbour. Count new cuts before choosing the orientation of a joint.
static int ClippedCorners(const MapDomain& map,const Contour& curve,std::span<const RimEdge> path)
{
    const auto& profile=ProfileFor(curve);
    const auto right=profile.SurfaceForSide(curve,BoundaryProfile::RightLayer);
    const auto left=profile.SurfaceForSide(curve,BoundaryProfile::LeftLayer);
    const auto clipped=[&](Point a,Point b,Point other,BoundarySurfaceCell side) {
        return !side.waterOwner && !map.InsideLocalSize(a+b-other,side.level) &&
            map.InsideLocalSize(a,side.level) && map.InsideLocalSize(b,side.level);
    };
    int cuts=0;
    for (std::size_t i=1;i<path.size();++i) {
        const auto& a=path[i-1];
        const auto& b=path[i];
        if (a.outward==b.outward) continue;
        if (a.Low()==b.Low()) cuts+=clipped(a.high,b.high,a.Low(),right);
        if (a.high==b.high) cuts+=clipped(a.Low(),b.Low(),a.high,left);
    }
    return cuts;
}

std::optional<TerminalFit> GuideExchange::Measure(const TerminalFit& previous,Point shift,const TerminalFit* best,
    bool requireReachable) const
{
    // A fixed strip or an obstacle blocks both orientations of an
    // incident edge, except where a socket can use its own reserved
    // room or turn across its own face. Remove every such cell from
    // this fast rejection index. It is local to one fixture layout.
    std::vector<unsigned char> closed;
    const auto indexBarriers=[&] {
        closed.resize(std::size_t(domain_.Extent())*domain_.Extent());
        const auto mark=[&](Point p,bool blocked) {
            if (domain_.Contains(p)) closed[domain_.Index(p)]=blocked;
        };
        const auto& layout=domain_.fixtures;
        layout.Obstacles().VisitBlocked([&](Point p){mark(p,true);});
        for (auto [p,level] : layout.Strips().Cells()) mark(p,true);
        for (const auto& item : arms_) for (const auto& end : item.access.ends) if (end) {
            const RimEdge root{end->port.cell,CliffOutward(end->port)};
            mark(root.high,false);
            mark(root.Low(),false);
            const auto& ports=layout.Items().at(end->owner).portSpace;
            if (auto it=ports.find(end->port);it!=ports.end())
                for (auto p : it->second) mark(p,false);
        }
    };
    // Reachability ranks before crossings and displacement. One sealed
    // arm rules out this projection even if a sibling can take a detour.
    const bool mustReach=requireReachable || (best && !best->unreachable);
    if (graph_ && mustReach) for (const auto& arm : arms_) {
        if (arm.pending[0] || arm.pending[1] || !arm.slides[0].empty() || !arm.slides[1].empty()) continue;
        const auto a=arm.Tip(0),b=arm.Tip(1);
        if (arm.Joined(a,b) || previous.routes.contains({arm.line,*arm.first,*arm.last})) continue;
        const auto guide=arm.Project(a,b,graph_);
        // Test the same witnesses as the directed trace, including
        // the anchor on the old arc and any mounted strip it follows.
        auto marks=ReturnWitnesses(arm,guide);
        if (arm.anchor) marks.push_back(arm.anchor->high);
        if (marks.size()<2) continue;
        if (closed.empty()) indexBarriers();
        if (SealedFaceSeparation(domain_,guide,marks,[&](RimEdge e) {
            if (closed[domain_.Index(e.high)] || closed[domain_.Index(e.Low())]) return false;
            return (e.End()==b || !fixed_.contains(e.End())) &&
                SupportsGuideEdge(domain_.fixtures,guides_[arm.line],arm.access,e);
        })) return {};
    }
    TerminalFit fit{};
    fit.displaced=shift!=Point{};
    // Translation moves a rigid footprint on both axes at once.
    // Only steps traced along a boundary are axial.
    fit.length=std::max(std::abs(shift.x),std::abs(shift.y));
    fit.offset=shift.x*shift.x+shift.y*shift.y;
    // Use the same movable contacts in both guide queries. An
    // earlier witness may yield, but a free detour is preferred.
    std::set<Point> visits;
    // Two independently measured arms between the same contacts may
    // coincide without swapping sides. This only affects how we rank
    // projections. Keep all hits for the disjoint-guide checks below.
    using Pair=std::pair<FixtureId,FixtureId>;
    std::map<Pair,std::span<const RimEdge>> previousArm;
    std::map<Point,int> repeated;
    std::vector<std::span<const RimEdge>> ordered;
    // When an incumbent already connects every arm without conflict,
    // a candidate must match those properties before length can win.
    // The Manhattan chord is a lower bound only for fixed endpoints.
    const bool clean=best && !best->unreachable && !best->intersections && !best->separated;
    const auto chord=[](const GuideArm& arm) -> std::size_t {
        if (!arm.slides[0].empty() || !arm.slides[1].empty()) return 0;
        const auto a=arm.pending[0].value_or(arm.Tip(0)),b=arm.pending[1].value_or(arm.Tip(1));
        if (!arm.pending[0] && !arm.pending[1] && arm.Joined(a,b)) return 0;
        return std::abs(a.x-b.x)+std::abs(a.y-b.y);
    };
    std::size_t remaining=0;
    if (clean) for (const auto& arm : arms_) remaining+=chord(arm);
    for (const auto& arm : arms_) {
        if (clean) {
            if (fit.length+fit.reverse+remaining>best->length+best->reverse ||
                fit.unreachable || fit.separated || fit.intersections>ordered.size()) return {};
            remaining-=chord(arm);
        }
        const auto a=arm.slides[0].empty() ? arm.Tip(0) : arm.first->Start();
        const auto b=arm.slides[1].empty() ? arm.Tip(1) : arm.last->End();
        // A pending junction supplies a direction, not a required
        // waypoint. Follow the arm up to its first return. A chord
        // joining two vertices across a bend can point backwards.
        const auto from=arm.pending[0].value_or(a),to=arm.pending[1].value_or(b);
        const auto delta=to-from;
        for (int i : {0,1}) if (const auto& tip=arm.access.ends[i]) {
            const auto v=GridStep(tip->port.facing);
            auto toward=i ? from-to : delta;
            if (arm.pending[1-i]) for (std::size_t j=0; j<arm.source.size(); ++j) {
                const auto& edge=arm.source[i ? arm.source.size()-1-j : j];
                const auto step=i ? edge.Start()-edge.End() : edge.End()-edge.Start();
                if (step.x*toward.x+step.y*toward.y>=0) continue;
                toward=i ? edge.End()-b : edge.Start()-a;
                break;
            }
            const int along=toward.x*v.x+toward.y*v.y;
            // Facing away from the chord may require a return along
            // the lip. The measured route determines separation. Charge
            // the approach below without declaring a connected arm cut.
            if (along>=0) continue;
            // Estimate the return through the socket's own declared
            // approach. No extra straight run or space is required.
            const auto& room=domain_.fixtures.Items().at(tip->owner).portSpace.at(tip->port);
            int reach=0;
            for (auto p : room) {
                const auto step=p-tip->port.cell;
                reach=std::max(reach,step.x*v.x+step.y*v.y);
            }
            // Reversing this projection travels both out and back.
            const bool parallel=arm.access.ends[1-i] && std::ranges::any_of(arms_,[&](const auto& peer){
                if (&arm==&peer || !peer.access.ends[0] || !peer.access.ends[1]) return false;
                return std::minmax(peer.access.ends[0]->owner,peer.access.ends[1]->owner)==
                    std::minmax(arm.access.ends[0]->owner,arm.access.ends[1]->owner);
            });
            fit.reverse+=(parallel ? 4 : 2)*reach;
            // A pending arm has no measured return yet. Facing away
            // under a fixed crossing would take its approach through
            // the deck twice. Prefer the open side until the opposite
            // contact supplies a real route and proves the return fits.
            if (arm.pending[1-i] && std::ranges::any_of(room,[&](Point p) {
                return domain_.fixtures.All().overhead.contains(p);
            })) ++fit.separated;
        }
        if (arm.pending[0] || arm.pending[1]) {
            fit.length+=std::abs(delta.x)+std::abs(delta.y);
            // A movable vertex has not chosen its frame yet. The other
            // end still needs an exit from its last retained edge.
            for (int i : {0,1}) if (!arm.pending[i] && arm.slides[i].empty()) {
                const auto v=arm.Tip(i);
                bool open=false;
                for (int d=0; d<4; ++d) {
                    RimEdge e{{},d};
                    e.high=v-(i ? e.End() : e.Start());
                    if (!e.InMap(domain_) || fixed_.contains(i ? e.Start() : e.End())) continue;
                    if (SupportsGuideEdge(domain_.fixtures,guides_[arm.line],arm.access,e)) {
                        open=true;
                        break;
                    }
                }
                if (!open) ++fit.separated;
            }
            continue;
        }
        if (arm.Joined(a,b)) {
            if (!arm.PreservesFaces({},graph_)) ++fit.separated;
            continue;
        }
        const auto& curve=guides_[arm.line];
        const auto accepts=[&](RimEdge e) {
            return e.InMap(domain_) && (e.End()==b || !fixed_.contains(e.End()))
                && SupportsGuideEdge(domain_.fixtures,curve,arm.access,e);
        };
        // Only the ordinary guide is measured. Its two fixed endpoints
        // and the side of any retained seam are the same as at commit.
        const TerminalFit::Ends key{arm.line,*arm.first,*arm.last};
        auto distance=[&]() {
            if (auto kept=previous.routes.find(key); kept!=previous.routes.end()
                && std::ranges::all_of(kept->second,accepts)) return kept->second;
            // Comparing the length of a chord in another face with a
            // real attachment biases the chosen orientation. Use the
            // same return class here and in Connect, even when the two
            // ports can reach one another without crossing a fixed edge.
            const bool sliding=!arm.slides[0].empty() || !arm.slides[1].empty();
            const bool marked=graph_ && !graph_->Witnesses(arm.line).empty();
            std::vector<RimEdge> guide;
            if (arm.anchor || sliding || marked) guide=arm.Project(a,b,graph_);
            auto marks=ReturnWitnesses(arm,guide);
            if (marks.empty() && !arm.anchor && !sliding) {
                // A fixed socket with no admissible last edge cannot
                // be reached even by traversing the whole map.
                bool open=false;
                for (int facing=0;facing<4;++facing) {
                    const RimEdge edge{b-RimEdge{{},facing}.End(),facing};
                    if (edge.Start()!=a && (fixed_.contains(edge.Start()) ||
                        (clean && visits.contains(edge.Start())))) continue;
                    if (accepts(edge)) { open=true; break; }
                }
                if (!open) return std::vector<RimEdge>{};
                return JoinGuideEnds({a},{b},[&](RimEdge e) {
                    if (clean && e.End()!=b && visits.contains(e.End())) return false;
                    return accepts(e);
                },visits,clean ? std::optional<std::size_t>(best->length+best->reverse-fit.length-remaining) : std::nullopt);
            }
            GuideIncidence incidence{visits,arm.slides,std::move(marks)};
            if (arm.anchor) incidence.witnesses.push_back(arm.anchor->high);
            if (guide.empty()) guide=arm.Project(a,b,graph_);
            return TraceNativeArc(domain_,arm.source,guide,{},accepts,fixed_,&incidence);
        }();
        // Unreachable arms rank first. Further arms cannot repair a disconnected one.
        if (mustReach && distance.empty()) return {};
        fit.unreachable+=distance.empty();
        // The nearest station can be on the far arm of a return.
        // A shortcut may then look valid relative to its projection
        // while the projection itself has swept over a whole island.
        if (!distance.empty() && !arm.PreservesFaces(distance,graph_)) ++fit.separated;
        if (const auto cuts=ClippedCorners(domain_,curve,distance);
            cuts && cuts>ClippedCorners(domain_,curve,arm.source)) ++fit.separated;
        fit.length+=distance.size();
        // A displaced perimeter endpoint can run past the original
        // terminal of a different arm. That can invert the intervening
        // face even when their visible guide segments are disjoint.
        if (graph_ && !distance.empty()) for (int side : {0,1}) {
            const auto& slide=arm.slides[side];
            if (slide.empty()) continue;
            auto at=side ? distance.back().End() : distance.front().Start();
            while (slide.contains(at)) {
                if (!graph_->Ends(at).empty()) { ++fit.intersections; break; }
                at=slide.at(at).Start();
            }
        }
        // As in TraceGuide, following a contacted run affects a
        // single continuous piece, regardless of its length.
        const auto& path=fit.routes.emplace(key,std::move(distance)).first->second;
        std::span<const RimEdge> peer;
        if (arm.access.ends[0] && arm.access.ends[1]) {
            const auto& x=arm.access.ends[0]->owner;
            const auto& y=arm.access.ends[1]->owner;
            if (x!=y) {
                const auto [it,first]=previousArm.emplace(std::minmax(x,y),path);
                if (!first) peer=it->second;
            }
        }
        std::optional<std::size_t> first;
        for (std::size_t i=0;i<path.size();++i) {
            const auto p=path[i].End();
            if (p!=b && !visits.insert(p).second) {
                if (!first) { first=i; ++fit.intersections; }
                ++repeated[p];
            } else if (first) {
                const auto run=std::span(path).subspan(*first,i-*first+1);
                if (!peer.empty() && OrderedGuideContact(run,peer)) ordered.push_back(run);
                first.reset();
            }
        }
    }
    // A third strand at any point needs a full order, so it cannot
    // be certified by this two-strand test.
    for (auto run : ordered) if (std::ranges::all_of(run.first(run.size()-1),[&](auto e) {
        return repeated.at(e.End())==1;
    })) ++fit.ordered;
    if (best && best->Rank()<=fit.Rank()) return {};
    if (std::ranges::none_of(arms_,[](const GuideArm& arm) {
        return arm.pending[0] || arm.pending[1];
    })) return fit;

    // A pending vertex moves as a unit. Its other arms remain incident
    // even before the vertex has acquired a physical frame.
    std::optional<CurveArrangement> dual;
    struct Tip {
        Point point;
        std::optional<SocketKey> key;
        const Contour& curve;
        int side;
    };
    std::map<Point,std::vector<Tip>> meetings;
    const auto check=[&](const Tip& a,const Tip& b) {
        if (a.point==b.point) return;
        std::vector<Point> release;
        for (auto* tip : {&a,&b}) if (tip->key) {
            const auto& [owner,port]=*tip->key;
            const auto& room=domain_.fixtures.Items().at(owner).portSpace.at(port);
            release.insert(release.end(),room.begin(),room.end());
            release.push_back(port.cell);
            release.push_back(Across(port).cell);
        }
        // A retained edge may itself lie on a span. Release only
        // the footprint incident to this endpoint, not other spans.
        for (auto* tip : {&a,&b}) if (!tip->curve.heightStep) {
            const auto contains=[&](const auto& item) {
                for (int d=0; d<4; ++d)
                    if (item.HoldsTier(tip->point-RimEdge{{},d}.Start())) return true;
                return false;
            };
            if (!contains(domain_.fixtures.Obstacles())) continue;
            for (const auto& [id,item] : domain_.fixtures.Items()) if (contains(item)) {
                release.insert(release.end(),item.overlays.begin(),item.overlays.end());
                for (auto [p,z] : item.overhead.Cells()) release.push_back(p);
            }
        }
        const auto clear=[&](RimEdge e) {
            const auto pass=[&](const Tip& from,const Tip& to) {
                ArcAccess access;
                access.ends[from.side]=from.key;
                access.ends[from.side^1]=to.key;
                return SupportsGuideEdge(domain_.fixtures,from.curve,access,e);
            };
            return e.InMap(domain_) && !visits.contains(e.Start()) && !visits.contains(e.End())
                && (pass(a,b) || pass(b,a));
        };
        if (!dual) dual=CurveArrangement::Barriers(domain_,visits);
        if (!dual->Connected(a.point,b.point,release,clear)) ++fit.separated;
    };
    for (const auto& arm : arms_) {
        const auto tip=[&](int i) {
            return Tip{arm.Tip(i),arm.access.ends[i],guides_[arm.line],i};
        };
        // For two known ends we already measured the full guide,
        // including its winding and the exact edge support.
        if (arm.pending[0] && !arm.pending[1]) meetings[*arm.pending[0]].push_back(tip(1));
        else if (arm.pending[1] && !arm.pending[0]) meetings[*arm.pending[1]].push_back(tip(0));
    }
    for (const auto& [p,incident] : meetings)
        for (std::size_t i=0; i<incident.size(); ++i)
            for (std::size_t j=0; j<i; ++j) check(incident[j],incident[i]);
    if (best && best->Rank()<=fit.Rank()) return {};
    return fit;
}

SpaceConflict GuideExchange::Read(std::span<const RimEdge> retained,const CurveArrangement* graph)
{
    graph_=graph;
    const auto& domain=domain_;
    const auto guides=guides_;
    const auto& obstacles=domain.fixtures.Obstacles();
    const std::set<RimEdge> pins(retained.begin(),retained.end());
    // Through seams replace their source stations immediately. Their
    // new sides can also cut an incidental detached tip, before any
    // ordinary connector has had a chance to encounter it.
    std::set<Point> seams;
    if (graph && !measuring_) for (const auto& [key,line] : domain.fixtures.Lines())
        if (key.family==CurveId::Boundary) for (const auto& link : line.links)
            if (link.projection) for (auto e : link.projection->seam) {
                seams.insert(e.high);
                seams.insert(e.Low());
            }
    // Only a displaced mouth may yield its old position to another
    // arm. An intact terminal still separates the two border intervals
    // even if that guide participates in an edit farther inland.
    std::set<Point> movingEnds;
    std::set<std::size_t> freeLoops;
    if (graph) for (std::size_t id=0; id<guides.size(); ++id) {
        const auto& guide=guides[id];
        if (guide.Edges().empty()) continue;
        const auto& line=domain.fixtures.Lines().at({CurveId::Boundary,id});
        if (guide.closed) {
            if (line.links.empty() && std::ranges::none_of(guide.Edges(),[&](auto e){return pins.contains(e);}))
                freeLoops.insert(id);
            continue;
        }
        if (line.links.empty()) continue;
        const auto runs=line.Stretches();
        if (runs.empty()) continue;
        for (int i : {0,1}) {
            const auto& end=i ? runs.back().ends[1] : runs.front().ends[0];
            const auto e=i ? guide.Edges().back() : guide.Edges().front();
            const auto p=i ? e.End() : e.Start();
            if (end.kind==CurveEnd::Edge && !end.binding && !pins.contains(e) &&
                graph->OnPerimeter(p) && graph->Ends(p).size()==1 &&
                (seams.contains(e.high) || seams.contains(e.Low()) ||
                 obstacles.Blocks(e.high,{}) || obstacles.Blocks(e.Low(),{}))) movingEnds.insert(p);
        }
    }
    for (std::size_t id=0; id<guides.size(); ++id) {
        const auto& guide=guides[id];
        const auto& source=guide.Edges();
        const auto& line=domain.fixtures.Lines().at({CurveId::Boundary,id});
        const auto spans=line.Stretches();
        const int n=int(source.size());
        if (!n || line.stations!=n || line.closed!=guide.closed)
            throw std::logic_error("inconsistent boundary stations");
        const auto at=[&](int i){return source[(i+n)%n];};
        // Only an actual binding moves an arm here. All other arms
        // participate in the index and can yield to a new attachment.
        const bool active=!line.links.empty();
        // An ordinary arm is split only at a real passage or a retained
        // edge. The reciprocal registry already gives their station order,
        // including the unwrapped first interval on a ring.
        struct Contact {
            int first,past;
            std::vector<RimEdge> edges;
            std::optional<SocketKey> before,after;
            bool terminal=false;
            std::map<Point,RimEdge> slide;
            std::optional<Point> pending;
            bool border=false;
        };
        std::vector<Contact> contacts;
        const auto end=[&](const CurveEnd& tip,bool first) -> SpaceConflict {
            const auto* binding=tip.binding ? &line.links[*tip.binding] : nullptr;
            if (binding && binding->arc.Through()) {
                const auto& arc=binding->arc;
                const auto& [a,b]=arc.cut;
                std::vector<RimEdge> seam;
                if (binding->projection) {
                    if (binding->projection->source!=at(a)) throw std::logic_error("wrong projected crossing");
                    seam=binding->projection->seam;
                } else for (int i=a; i<=b; ++i) seam.push_back(at(i));
                if (seam.empty() || PortAtEdge(seam.front(),true)!=arc.ports[0] ||
                    PortAtEdge(seam.back(),false)!=arc.ports[1]) throw std::logic_error("invalid passage ports");
                contacts.push_back({a,b+1,std::move(seam),SocketKey{binding->owner,arc.ports[0]},
                    SocketKey{binding->owner,arc.ports[1]}});
                return {};
            }
            auto edge=first ? source.front() : source.back();
            std::optional<SocketKey> socket;
            if (binding) {
                const auto port=binding->arc.ports[first ? 1 : 0];
                socket=SocketKey{binding->owner,port};
                if (!domain.fixtures.Items().at(binding->owner).portSpace.contains(port))
                    throw std::logic_error("undeclared terminal");
                edge=ApproachEdge(port,1);
                if (Across(port)!=PortAtEdge(edge,first)) return {port.cell,"terminal faces away from guide"};
                if (!edge.InMap(domain)) return {port.cell,"terminal outside map"};
            }
            const int index=first ? 0 : n;
            auto& c=contacts.emplace_back(Contact{index,index,{edge},first ? std::nullopt : socket,
                first ? socket : std::nullopt,true});
            if (!binding && graph && !pins.contains(edge)) {
                const auto p=first ? edge.Start() : edge.End();
                if (graph->Ends(p).size()>1) c.pending=p;
                else c.border=tip.kind==CurveEnd::Edge;
            }
            return {};
        };
        const auto remember=[&](int first,int past) {
            for (int i=first; i<past; ++i) if (pins.contains(at(i))) {
                const int k=(i+n)%n;
                contacts.push_back({k,k+1,{at(i)}});
            }
        };
        if (spans.empty()) remember(0,n);
        else {
            if (!guide.closed) if (auto why=end(spans.front().ends[0],true)) return why;
            for (const auto& span : spans) {
                remember(span.first,span.past);
                if (auto why=end(span.ends[1],false)) return why;
            }
        }
        if (contacts.empty()) {
            if (!seams.empty() && !active && IsDiscardableClosedLoop(guide) &&
                std::ranges::any_of(SweptArcSides(source,{}),[&](const auto& cell){return seams.contains(cell.first);}) &&
                graph->OutsideLoop(id,TwiceDirectedArea(source)>0)) {
                absorbed_.insert(id);
                continue;
            }
            Link({id,{},{source},{},{},{},true},active);
            continue;
        }
        if (contacts.size()>1 && !guide.closed) {
            auto& first=contacts.front();
            auto& last=contacts.back();
            if (first.border) first.slide=graph->BorderMoves(source.front().Start(),id,0,contacts[1].first,movingEnds,freeLoops);
            if (last.border) last.slide=graph->BorderMoves(source.back().End(),id,contacts[contacts.size()-2].past,n,movingEnds,freeLoops);
        }
        for (std::size_t j=0; j<contacts.size(); ++j) {
            const auto& previous=contacts[j];
            if (!measuring_ || !previous.terminal || previous.before || previous.after)
                Anchor(id,previous.slide.empty() ? previous.edges : std::vector<RimEdge>{});
            if (j+1==contacts.size() && !guide.closed) break;
            const auto& next=contacts[(j+1)%contacts.size()];
            const auto a=previous.edges.back(),b=next.edges.front();
            const ArcAccess rights{{previous.after,next.before}};
            for (int side : {0,1}) if (rights.ends[side] && (side ? next : previous).terminal) {
                const auto face=side ? b : a;
                for (auto p : {face.high,face.Low()}) if (obstacles.Blocks(p,rights))
                    return {p,"terminal contact meets another fixed claim"};
            }
            // Zero exposed edges do not remove a pending arm. A
            // displaced junction must still reach the physical socket
            // which currently coincides with its old survey edge.
            const bool mobile=measuring_ && (previous.pending || next.pending);
            if (!mobile && a==b && !guide.closed && previous.slide.empty() && next.slide.empty()) continue;
            std::vector<RimEdge> part;
            int past=next.first;
            if (guide.closed && (past<previous.past || contacts.size()==1)) past+=n;
            for (int i=previous.past; i<past; ++i) part.push_back(at(i));
            if (!part.empty() && part.front()==a && !previous.after && previous.slide.empty()) part.erase(part.begin());
            if (!part.empty() && part.back()==b && !next.before && next.slide.empty()) part.pop_back();
            const auto landmark=[&](const Contact& contact) -> std::optional<RimEdge> {
                if (contact.terminal || contact.before || contact.after) return {};
                const auto e=contact.edges.front();
                for (const auto& [owner,space] : domain.fixtures.Items())
                    if (const auto p=space.InwardLanding(e)) return RimEdge{*p,e.outward};
                return {};
            };
            auto anchor=landmark(previous);
            if (!anchor) anchor=landmark(next);
            if (!anchor && guide.closed) anchor=previous.edges[previous.edges.size()/2];
            Link({id,rights,std::move(part),{},a,b,false,{previous.slide,next.slide},anchor,
                {previous.pending,next.pending}},active);
        }
    }
    return {};
}
}

std::optional<TerminalFit> MeasureTerminals(const MapDomain& domain,std::span<const Contour> guides,
    std::span<const RimEdge> retained,const CurveArrangement& graph,
    const TerminalFit& previous,Point shift,const TerminalFit* best,bool requireReachable)
{
    GuideExchange exchange(domain,guides,true);
    if (exchange.Read(retained,&graph)) return {};
    return exchange.Measure(previous,shift,best,requireReachable);
}

SpaceConflict ReconnectTerminals(const MapDomain& domain,std::span<Contour> guides,
    std::span<const RimEdge> retained,std::optional<BorderEdit> border)
{
    GuideExchange edit(domain,guides);
    if (auto why=edit.Read(retained,border ? &border->graph : nullptr)) return why;
    return edit.Apply(guides,border);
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
        if (binding.cut.first<0 || binding.cut.last>=static_cast<int>(contours[binding.contour].Edges().size()))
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
        std::optional<Point> fold;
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
            // A short jog may recover its original projection within
            // the socket approach. Once the returning arm leaves that
            // neighbourhood a later crossing is on another bend.
            if (!fold && edge.outward==(contact.outward^2)) fold=before ? edge.End() : edge.Start();
            if (fold) {
                const auto delta=(before ? edge.Start() : edge.End())-*fold;
                if (std::max(std::abs(delta.x),std::abs(delta.y))>binding.approach) break;
                if (delta.x*along.x+delta.y*along.y>=0) fold.reset();
            }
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
    struct Contact { ArcAnchor arm; Point inward; const CurveConnection* source; };
    std::map<Point,Contact> contacts;
    CurveFootprints faces;
    bool invalid=false;
    coupled=InsertionCoupled(ground,contours,inserts,wet,invalid);
    if (invalid) {
        for (const auto& insert : inserts) {
            const auto& c=insert.connection;
            if (c.contour>=contours.size()) return false;
            const auto& rim=contours[c.contour];
            const auto& source=rim.Edges();
            const int count=static_cast<int>(source.size());
            if (!count || c.cut.first<0 || c.cut.first>=count || c.cut.last<c.cut.first || c.cut.last-c.cut.first>=count
                || (!rim.closed && c.cut.last>=count)) return report.Reject("out of bounds cut",c.ports[0].cell);
            if (insert.replacement.empty()) continue;
            for (const auto& edge : insert.replacement)
                if (!edge.InMap(ground)) return report.Reject("hidden edge",edge.high);
            for (int side : {0,1}) for (auto p : insert.sides[side].support)
                if (!ground.Contains(p)) return report.Reject("support outside map",p);
        }
        return false;
    }
    if (!coupled) return true;
    const auto add=[&](const Contour& rim,RimEdge edge,const CurveConnection* native=nullptr) {
        std::array<std::pair<Point,Contact>,2> sides;
        // An existing shared edge keeps its two exposed incident faces.
        // A translated edge still belongs to its moving source, even if
        // another contour currently crosses the destination.
        const bool seated=native && std::ranges::find(rim.Edges(),edge)!=rim.Edges().end();
        for (const int side : {BoundaryProfile::LeftLayer,BoundaryProfile::RightLayer}) {
            const auto p=side ? edge.high : edge.Low();
            const auto normal=Direction[side ? edge.outward^2 : edge.outward];
            if (!ground.Contains(p)) return false;
            ArcAnchor arm{std::size_t(&rim-contours.data()),side};
            if (seated && incident(arm)!=at(p)) {
                const auto exposed=FindArm(contours,edge,side);
                if (exposed && incident(*exposed)==at(p)) arm=*exposed;
            }
            const auto value=incident(arm);
            // The tangent beyond the port is optional. Stop it at a
            // protected surface without changing either side of the edge.
            if (!native && locked[ground.Index(p)] && at(p)!=value) return false;
            if (const auto it=contacts.find(p); it!=contacts.end() && incident(it->second.arm)!=value) return false;
            if (native && native->Through()) arm.sockets=native->ports;
            sides[side]={p,Contact{arm,normal,native}};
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
        // A frame can extend beyond the through row. Carry each exposed
        // face only through connected support on that same incident side.
        // Disconnected cells still belong to the original declaration.
        std::set<Point> remaining(support.begin(),support.end());
        for (auto p : support) {
            const auto it=contacts.find(p);
            if (it==contacts.end() || it->second.source!=&insert.connection ||
                it->second.arm.side!=side || it->second.arm.curve==arm.curve || !remaining.erase(p)) continue;
            const auto value=incident(it->second.arm);
            auto& body=ContactArea(faces,it->second.arm);
            const auto first=body.size();
            body.push_back(p);
            for (auto k=first;k<body.size();++k) for (auto step : Direction) {
                const auto q=body[k]+step;
                if (remaining.contains(q) && at(q)==value) {
                    remaining.erase(q);
                    body.push_back(q);
                }
            }
        }
        if (!remaining.empty()) faces.push_back({{remaining.begin(),remaining.end()},arm});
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
        // A published seam already has both of its arms. Regenerating
        // tangents here would sweep over an actual turn at the socket.
        const auto& edges=rim.Edges();
        if (std::ranges::all_of(group,[&](const auto* item) {
            const auto& cut=item->connection.cut;
            if (cut.last-cut.first+1!=int(item->replacement.size())) return false;
            for (int i=cut.first; i<=cut.last; ++i)
                if (edges[i%edges.size()]!=item->replacement[i-cut.first]) return false;
            return true;
        })) continue;
        const auto changes=SweepInsertions(rim,inserts,group,sources,[&](RimEdge e){ return add(rim,e); });
        for (auto [p,side] : changes) claim(p,rim,side);
    }
    for (const auto& [p,contact] : contacts) {
        const auto& arm=contact.arm;
        const auto step=contact.inward;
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

// An unchanged landing is pinned at its incident surface. Validate it
// again after rebinding, since a coupled edit may change the owning rim.
bool CheckRetainedLandings(const HeightField& ground,std::span<const Contour> contours,
    std::span<const CurveInsertion> inserts,const CurveRegionValues* wet,std::string* conflict)
{
    for (const auto& insert : inserts) if (insert.retainLandings) {
        const auto& c=insert.connection;
        if (c.contour>=contours.size() || !insert.replacement.empty())
            return RejectInsertion(conflict,"unbound retained landing",c.ports[0].cell);
        const auto& rim=contours[c.contour];
        for (int side : {0,1}) for (const auto p : insert.sides[side].landings)
            if (!ground.Contains(p) || ProfileFor(rim).SurfaceLayer(rim,
                {ground.Level(p),wet && !wet->empty() ? (*wet)[ground.Index(p)] : 0})!=side)
                return RejectInsertion(conflict,"retained landing mismatch",p);
    }
    return true;
}

bool AttachInsertions(HeightField& ground,std::vector<Contour>& contours,std::span<CurveInsertion> inserts,
    int approach,const std::vector<bool>& protectedCells,CurveRegionValues* wet,InsertionReport report)
{
    auto protectedFootprint=protectedCells;
    protectedFootprint.resize(static_cast<std::size_t>(ground.Extent())*ground.Extent());
    if (!CheckRetainedLandings(ground,contours,inserts,wet,report.conflict)) return false;
    CurveFootprints landings;
    for (const auto& insert : inserts) for (int side : {0,1}) {
        const auto& row=insert.sides[side].landings;
        if (insert.retainLandings) {
            for (const auto p : row) protectedFootprint[ground.Index(p)]=true;
        } else if (!row.empty()) landings.push_back({row,ArcAnchor{insert.connection.contour,side,ArcAnchor::Region}});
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
bool InsertionCoupled(const HeightField& ground,std::span<const Contour> contours,
    std::span<const CurveInsertion> inserts,const CurveRegionValues* wet,bool& invalid,int* reason)
{
    invalid=false;
    bool coupled=false;
    if (reason) *reason=0;
    const auto at=[&](Point p) {
        return BoundarySurfaceCell{ground.Level(p),wet && !wet->empty() ? (*wet)[ground.Index(p)] : 0};
    };
    std::set<std::pair<std::size_t,int>> anchors;
    for (const auto& insert : inserts) {
        const auto& c=insert.connection;
        if (c.contour>=contours.size()) { invalid=true; return false; }
        const auto& rim=contours[c.contour];
        const auto& source=rim.Edges();
        const int count=static_cast<int>(source.size());
        if (!count || c.cut.first<0 || c.cut.first>=count || c.cut.last<c.cut.first || c.cut.last-c.cut.first>=count
            || (!rim.closed && c.cut.last>=count)) { invalid=true; return false; }
        if (insert.replacement.empty()) continue;
        for (int i : {c.cut.first,c.cut.last+1})
            if (!anchors.emplace(c.contour,rim.closed ? i%count : i).second) {
                coupled=true;
                if (reason) *reason|=1;
            }
        if (PortAtEdge(insert.replacement.front(),true)!=c.ports[0] || PortAtEdge(insert.replacement.back(),false)!=c.ports[1]) {
            if (reason) *reason|=2;
            return coupled;
        }
        const auto offset=insert.replacement.front().high-source[c.cut.first].high;
        bool translation=inserts.size()==1 && c.Through() && offset!=Point{} &&
            int(insert.replacement.size())==c.cut.last-c.cut.first+1;
        for (int i=c.cut.first; translation && i<=c.cut.last; ++i) {
            auto edge=source[i%count];
            edge.high=edge.high+offset;
            translation=edge==insert.replacement[i-c.cut.first];
        }
        for (const auto& edge : insert.replacement) {
            if (!edge.InMap(ground)) { invalid=true; return false; }
            const auto& profile=ProfileFor(rim);
            const auto high=profile.SurfaceLayer(rim,at(edge.high)),low=profile.SurfaceLayer(rim,at(edge.Low()));
            const bool mismatch=translation ? high<0 || low<0 :
                high!=BoundaryProfile::RightLayer || low!=BoundaryProfile::LeftLayer;
            if (mismatch) {
                coupled=true;
                if (reason) *reason|=4;
            }
        }
        for (int side : {0,1}) for (auto p : insert.sides[side].support) {
            if (!ground.Contains(p)) { invalid=true; return false; }
            if (ProfileFor(rim).SurfaceLayer(rim,at(p))!=side) {
                coupled=true;
                if (reason) *reason|=8;
            }
        }
        const auto first=source[c.cut.first].high-c.ports[0].cell;
        const auto last=source[c.cut.last%count].high-c.ports[1].cell;
        const auto inward=[](Point delta,CliffPort port) {
            const auto along=GridStep(port.facing);
            return delta.x*along.x+delta.y*along.y<0;
        };
        if (first!=last && inward(first,c.ports[0]) && inward(last,c.ports[1])) {
            coupled=true;
            if (reason) *reason|=16;
        }
    }
    return coupled;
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
    if (!CheckRetainedLandings(draft,arcs,pending,wet ? &water : nullptr,conflict)) return false;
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
