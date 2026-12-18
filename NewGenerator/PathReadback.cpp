#include "GroundBridge.h"
#include "ContourSolver.h"

#include <algorithm>
#include <fstream>
#include <map>
#include <set>
#include <stdexcept>

namespace NewGenerator
{
// Recover native instances from the published tile and sub-tile numbers.
// Only the bound terminals are supplied. Recover every intermediate joint independently.
void VerifyPath(const MapDomain& domain,const CliffRules& rules,std::span<const MapCell> decoded,
    const PathGraph& paths,const std::filesystem::path& directory,std::span<const RampPlacement> ramps)
{
    // Decode the structure before the incident strips. A bad landing cell
    // should be located at the damaged seam, not an adjacent frame of its TMP.
    auto spans=ReadBridgeSpans(domain,rules,decoded);
    struct Instance {
        const CliffShape* shape;
        Point origin;
        int tile, datum;
    };
    std::map<std::pair<int,Point>,Instance> instances;
    struct Mouth {
        PathEnd end;
        int datum;
    };
    std::map<CliffPort,Mouth> mouths;
    std::set<Point> fixed;
    for (int y=0; y<domain.Extent(); ++y) for (int x=0; x<domain.Extent(); ++x) {
        const Point at{x,y};
        if (!domain.Contains(at)) continue;
        const auto& cell=decoded[domain.Index(at)];
        if (const auto* fixture=rules.DecodeFixture(cell.tile)) {
            if (fixed.contains(at)) continue;
            // A single image can span several rows using the same sub-tile.
            // The first visible occurrence in map order establishes the origin.
            const auto frame=std::ranges::find(fixture->frames,cell.subTile,&CliffFrame::subTile);
            if (frame==fixture->frames.end()) throw std::runtime_error("invalid path fixture sub-tile");
            const auto origin=at-frame->offset;
            const auto datum=cell.elevation-frame->elevation;
            for (std::size_t i=0; i<fixture->ports.size(); ++i) {
                const auto port=At(fixture->ports[i].seam,origin);
                const auto socket=Across(port);
                if (!domain.Contains(port.cell)) throw std::runtime_error("missing path fixture mouth");
                if (!mouths.emplace(socket,Mouth{{port.cell,socket,fixture,i},datum+fixture->ports[i].elevation}).second)
                    throw std::runtime_error("overlapping path fixture mouths");
            }
            if (fixture->IsGrade()) {
                // Decode the strip independently, then check the actual surrounding
                // slope. Its wings can be offset or much wider than the road art.
                const auto seam=At(fixture->ports.front().seam,origin);
                const auto ramp=std::ranges::find_if(ramps,[&](const RampPlacement& r) {
                    const auto& image=r.shape->passage;
                    return image && image->tile==fixture->tile && r.datum==datum &&
                        At(image->ports.front().seam,r.origin)==seam;
                });
                if (ramp==ramps.end()) throw std::runtime_error("unplanned ramp strip");
                const auto& strip=*ramp->shape->passage;
                for (std::size_t i=0;i<fixture->ports.size();++i) {
                    const auto seamAt=At(fixture->ports[i].seam,origin);
                    if (At(strip.ports.at(i).seam,ramp->origin)!=seamAt ||
                        strip.ports[i].elevation!=fixture->ports[i].elevation)
                        throw std::runtime_error("shifted ramp mouth");
                    // PathEnd identity includes the owner of the two sockets.
                    mouths.at(Across(seamAt)).end.fixed=&strip;
                }
                for (const auto& wing : ramp->shape->frames) {
                    const auto p=ramp->origin+wing.offset;
                    if (!domain.Contains(p)) throw std::runtime_error("missing ramp wing");
                    const auto& actual=decoded[domain.Index(p)];
                    if (actual.tile!=wing.tile || actual.subTile!=wing.subTile || actual.elevation!=datum+wing.elevation)
                        throw std::runtime_error("incomplete ramp frame at ("+std::to_string(p.x)+","+std::to_string(p.y)+")");
                }
            }
            for (const auto& f : fixture->frames) {
                const auto p=origin+f.offset;
                if (!domain.Contains(p)) continue;
                const auto& actual=decoded[domain.Index(p)];
                if (!fixed.insert(p).second || actual.tile!=fixture->tile || actual.subTile!=f.subTile || actual.elevation!=datum+f.elevation) {
                    const std::string name=fixture->IsStop() ? "terminal" : fixture->IsGrade() ? "ramp" : "junction";
                    throw std::runtime_error("incomplete "+name+" at ("+std::to_string(p.x)+","+std::to_string(p.y)+")");
                }
            }
            continue;
        }
        const auto* shape=rules.DecodeShape(cell.tile);
        if (!shape || !CliffRules::Material(shape->family)) continue;
        const auto frame=std::ranges::find(shape->frames,cell.subTile,&CliffFrame::subTile);
        if (frame==shape->frames.end()) throw std::runtime_error("invalid path sub-tile");
        const auto origin=at-frame->offset;
        instances.try_emplace(std::pair{cell.tile,origin},shape,origin,cell.tile,cell.elevation-frame->elevation);
    }
    std::map<CliffPort,const Instance*> sockets;
    for (const auto& [key,piece] : instances) {
        for (const auto port : piece.shape->ports)
            if (!sockets.emplace(At(port,piece.origin),&piece).second)
                throw std::runtime_error("duplicate published path socket");
        for (const auto& frame : piece.shape->frames) {
            const auto at=piece.origin+frame.offset;
            if (!domain.Contains(at)) continue;
            const auto& actual=decoded[domain.Index(at)];
            if (actual.tile!=piece.tile || actual.subTile!=frame.subTile || actual.elevation!=piece.datum+frame.elevation)
                throw std::runtime_error("incomplete path footprint at ("+std::to_string(at.x)+","+std::to_string(at.y)+")");
        }
    }
    // Recover bridge access from the two actual end rows and the
    // published ordinary sockets, including the off-center trail positions.
    for (const auto& stamp : paths.FixedNodes()) if (stamp.shape->IsSpan()) {
        const auto& image=*stamp.shape;
        const auto match=std::ranges::find(spans,stamp.origin,&BridgeSpan::first);
        if (match==spans.end() || match->paved!=(image.ports.front().family==BoundaryFamily::Highway))
            throw std::runtime_error("missing published bridge");
        if (image.exitsMap!=(match->exitSide>=0) || (image.exitsMap &&
            stamp.origin+image.Anchor()!=(match->exitSide ? match->last : match->first)))
            throw std::runtime_error("published bridge missed its map exit");
        for (std::size_t i=0; i<image.ports.size(); ++i) {
            const int row=match->Open(0) ? match->Length() :
                image.ports[i].seam.facing==FacingFromOctant(match->Landing(0).dir) ? 0 : match->Length();
            const auto bank=match->Landing(row);
            CheckLanding(bank,domain,rules,decoded);
            int count=0;
            for (int lane=-1; lane<=1; ++lane) {
                const auto [x,y]=bank.ApronCell(lane);
                const CliffPort socket{{x,y},FacingFromOctant(bank.dir)^2,CliffPort::Center};
                const auto road=sockets.find(socket);
                if (road==sockets.end() || !match->Accepts(row,socket,road->second->datum)) continue;
                if (!mouths.emplace(socket,Mouth{{Across(socket).cell,socket,&image,i},match->level}).second)
                    throw std::runtime_error("duplicate bridge mouth");
                ++count;
            }
            if (count!=1) throw std::runtime_error("missing or ambiguous bridge socket at ("
                +std::to_string(bank.x)+","+std::to_string(bank.y)+")");
        }
        spans.erase(match);
    }
    for (const auto* link : paths.AccessLinks()) if (link->passage.ports.empty())
        if (std::erase(spans,link->span)!=1) throw std::runtime_error("missing access crossing");
    if (!spans.empty()) throw std::runtime_error("unclaimed published bridge");
    // Derive open ends from the actual visible image. A clipped internal
    // joint must still carry a visible section on both sides of the seam.
    std::map<CliffPort,PathEnd> ends;
    for (const auto& [socket,piece] : sockets) {
        if (const auto peer=sockets.find(Across(socket)); peer!=sockets.end()) {
            if (!VisibleCrossSection(domain,socket,piece->shape->portWidth)
                || piece->shape->family!=peer->second->shape->family || piece->datum!=peer->second->datum)
                throw std::runtime_error("incompatible published path seam");
            continue;
        }
        if (const auto stop=mouths.find(socket); stop!=mouths.end()) {
            if (stop->second.end.Material()!=piece->shape->family || stop->second.datum!=piece->datum)
                throw std::runtime_error("incompatible published terminal");
            ends.emplace(socket,stop->second.end);
            mouths.erase(stop);
            continue;
        }
        ends.emplace(socket,PathEnd::AtBoundary(domain,socket,*piece->shape,piece->origin));
    }
    if (!mouths.empty()) {
        const auto& missing=mouths.begin()->second.end;
        const std::string name=missing.IsStop() ? "stop" : "junction mouth";
        throw std::runtime_error("unconnected native "+name+" at ("+std::to_string(missing.terminal.x)+","
            +std::to_string(missing.terminal.y)+") facing "+std::to_string(missing.Mouth().facing));
    }
    std::set<const Instance*> seen;
    std::ofstream log;
    if (!directory.empty()) {
        log.exceptions(std::ios::badbit|std::ios::failbit);
        log.open(directory/"readback-path.tsv");
        log<<"tile\torigin-x\torigin-y\tentry-x2\tentry-y2\texit-x2\texit-y2\tlevel\tsection\n";
    }
    std::vector<PathSection> recovered;
    PathTraces traces;
    const auto paved=paths.PavedSections();
    if (paved.size()!=paths.Sections().size()) throw std::runtime_error("incomplete paved path bindings");
    const PathIncidence expected(paved);
    for (const auto& route : paths.Sections()) {
        const auto& bound=expected.Section(route.Id()).ends;
        const auto first=sockets.find(bound[0].socket);
        if (first==sockets.end()) throw std::runtime_error("missing published path entry");
        auto entry=first->first;
        const auto start=ends.find(entry);
        const bool cycle=start==ends.end();
        std::array<PathEnd,2> observed{};
        observed[0]=cycle ? PathEnd{entry.cell,entry} : start->second;
        const auto level=first->second->datum;
        const auto& profile=*CliffRules::Material(first->second->shape->family);
        if (cycle!=route.Closed() || level!=route.Level() || profile.family!=route.Profile().family)
            throw std::runtime_error("published path disagrees with confirmed type, topology or level");
        // Verify a closed circuit around the midpoint of the targets in half-cell units.
        const auto center=route.Guide().front()+route.Guide()[route.Guide().size()/2];
        int winding=0;
        auto& trace=traces[route.Id()];
        trace.push_back(InterfacePoint(entry));
        for (;;) {
            const auto found=sockets.find(entry);
            if (found==sockets.end() || !seen.insert(found->second).second)
                throw std::runtime_error("missing or repeated published path connection at ("+
                    std::to_string(entry.cell.x)+","+std::to_string(entry.cell.y)+")");
            const auto& piece=*found->second;
            const auto& ports=piece.shape->ports;
            const int near=At(ports[0],piece.origin)==entry ? 0 : 1;
            const auto exit=At(ports[near^1],piece.origin);
            const auto a=InterfacePoint(entry), b=InterfacePoint(exit);
            auto previous=a;
            FollowNativeTrace(*piece.shape,near,piece.origin,[&](Point at) {
                trace.push_back(at);
                if (!cycle) return;
                winding+=WindingStep(previous,at,center);
                previous=at;
            });
            if (log.is_open()) log<<piece.tile<<'\t'<<piece.origin.x<<'\t'<<piece.origin.y<<'\t'
                <<a.x<<'\t'<<a.y<<'\t'<<b.x<<'\t'<<b.y<<'\t'<<piece.datum<<'\t'<<route.Id()<<'\n';
            if (const auto end=ends.find(exit); end!=ends.end()) {
                observed[1]=end->second;
                break;
            }
            entry=Across(exit);
            if (entry==first->first) {
                observed[1]={exit.cell,exit};
                break;
            }
        }
        if (route.Closed() && std::abs(winding)!=1)
            throw std::runtime_error("published circuit missed its enclosed target");
        // A fixed three-lane outlet names the last in-map centre cell.
        // The outermost image can contain only a side lane. Recover that
        // centre only when the next physical image on this strip owns it.
        for (int i : {0,1}) {
            auto& end=observed[i];
            if (cycle || end.fixed || route.Movable(i) || domain.Contains(end.socket.cell)) continue;
            const auto rimCenter=end.socket.cell+GridStep(end.socket.facing^2);
            if (!domain.Bounds().PerimeterCell(rimCenter)) continue;
            const auto* tip=sockets.at(end.socket);
            const auto& ports=tip->shape->ports;
            const int inner=At(ports[0],tip->origin)==end.socket ? 1 : 0;
            const auto mate=sockets.find(Across(At(ports[inner],tip->origin)));
            if (mate==sockets.end() || mate->first.cell!=rimCenter) continue;
            const auto* adjacent=mate->second;
            if (std::ranges::find(adjacent->shape->frames,rimCenter-adjacent->origin,&CliffFrame::offset)
                    !=adjacent->shape->frames.end())
                end.terminal=rimCenter;
        }
        if (observed!=bound) throw std::runtime_error("published ends disagree with the confirmed path");
        recovered.push_back({route.Id(),observed,level,profile,route.Section().nodes,{}});
    }
    if (seen.size()!=instances.size())
        throw std::runtime_error("published path missed its terminal or left unused pieces");
    // Multiple transits are possible at one fixture. Recover all directed
    // exits from the decoded mouths before asking for a particular movement.
    std::map<CliffPort,PathIncidence::Tip> starting;
    for (const auto& part : recovered) for (int end=0; end<2; ++end)
        starting.emplace(part.ends[end].socket,PathIncidence::Tip{part.id,end});
    const PathIncidence actual(recovered);
    if (actual.connected!=expected.connected || actual.sameMaterial!=expected.sameMaterial)
        throw std::runtime_error("published path components differ from confirmed network");
    std::vector<PathRoute> routes;
    std::set<std::size_t> used;
    for (const auto& request : paths.Routes()) {
        auto& chain=routes.emplace_back();
        if (request.empty()) continue;
        const auto start=request.front();
        auto current=starting.at(expected.Section(start.section).ends[start.Begin()].socket);
        for (const auto& use : request) {
            if (!chain.empty()) {
                const auto out=expected.Section(use.section).ends[use.Begin()].port;
                const auto next=actual.moves.find({actual.Section(current.section).ends[current.end^1].socket,out});
                if (next==actual.moves.end()) throw std::runtime_error("missing published junction transit");
                current=next->second;
            }
            if (current.section!=use.section || current.end!=use.Begin())
                throw std::runtime_error("published route disagrees with confirmed direction");
            used.insert(current.section);
            chain.push_back({current.section,current.end!=0});
        }
    }
    if (used.size()!=recovered.size())
        throw std::runtime_error("published routes disagree with confirmed references");
    if (!directory.empty()) paths.SavePathSections(domain,directory,"",recovered,routes,traces);
}
}
