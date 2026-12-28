#include "Selection.h"
#include "SelectionFinishing.h"
#include "SelectionBridges.h"
#include "MapFile.h"
#include "TerrainRules/OrdinarySurface.h"
#include "TerrainRules/RampGeometry.h"
#include "TerrainRules/ShoreBeach.h"
#include "Gameplay.h"

#include <algorithm>
#include <fstream>
#include <set>
#include <stdexcept>

namespace NewGenerator
{
namespace
{
using Family=BoundaryFamily;
constexpr int MaxLevel=14;

void VisitMap(const MapDomain& map,const auto& visit)
{
    for (int y=1;y<map.Extent();++y) {
        const auto [lo,hi]=map.AxisRange(y);
        for (int x=lo;x<=hi;++x) visit(Point{x,y},map.Index({x,y}));
    }
}

bool SameImage(const MapCell& a,const MapCell& b)
{
    return a.tile==b.tile && a.subTile==b.subTile && a.elevation==b.elevation;
}

MapCell NativeImage(int tile,int datum,const CliffFrame& frame)
{
    return {tile,frame.subTile,static_cast<std::uint8_t>(datum+frame.elevation),frame.slope};
}

void IndexPieces(const MapDomain& map,const CliffRules& rules,SelectionScene& scene)
{
    // A sub-tile is not a terminal. Reassemble the complete TMP in file
    // coordinates, including holes in its rectangle and raised frames.
    using Key=std::tuple<Point,int,int>;
    std::set<Key> seen;
    auto& sharedWalls=scene.sharedWalls;
    for (std::size_t i=0;i<rules.ShapeCount();++i) {
        const auto& shape=rules.Shape(i);
        if (shape.family==Family::WaterCliff)
            sharedWalls.insert(shape.tileVariants.begin(),shape.tileVariants.end());
    }
    struct Candidate {
        SelectionScene::Piece piece;
        std::vector<std::pair<Point,MapCell>> missing;
    };
    std::vector<Candidate> candidates;
    std::vector<int> claims(scene.cells.size());
    for (const auto& [q,image] : scene.fragments) ++claims[map.Index(q)];
    VisitMap(map,[&](Point p,std::size_t i) {
        const auto& cell=scene.cells[i];
        if (!cell.tile || scene.fixtureFrames.contains(p)) return;
        const auto* shape=cell.slope ? rules.DecodeGradeRow(cell.tile) : rules.DecodeShape(cell.tile);
        const auto* fixture=shape ? nullptr : rules.DecodeFixture(cell.tile);
        if (!shape && (!fixture || !fixture->componentTiles.empty())) return;
        const auto& frames=shape ? shape->frames : fixture->frames;
        const auto part=std::ranges::find(frames,cell.subTile,&CliffFrame::subTile);
        if (part==frames.end()) return;
        const auto origin=p-part->offset;
        const int datum=cell.elevation-part->elevation;
        if (datum<0 || !seen.emplace(origin,cell.tile,datum).second) return;
        Candidate item{{origin,cell.tile,datum,shape,fixture},{}};
        for (const auto& frame : frames) {
            const auto q=origin+frame.offset;
            if (!map.Contains(q)) continue;
            const auto index=map.Index(q);
            const auto expected=NativeImage(cell.tile,datum,frame);
            if (SameImage(scene.cells[index],expected)) continue;
            // A retained frame fixes its siblings exactly. Never infer a
            // placement through a different image or a hole in the mask.
            if (!scene.editable[index] || expected.elevation>MaxLevel) return;
            item.missing.emplace_back(q,expected);
        }
        for (const auto& [q,image] : item.missing) ++claims[map.Index(q)];
        candidates.push_back(std::move(item));
    });

    std::vector<SelectionScene::Mouth> ports=scene.attachments;
    for (const auto& [piece,missing] : candidates) {
        if (std::ranges::any_of(missing,[&](const auto& frame) {return claims[map.Index(frame.first)]!=1;})) continue;
        scene.fragments.insert(scene.fragments.end(),missing.begin(),missing.end());
        const auto id=scene.pieces.size();
        scene.pieces.push_back(piece);
        const auto add=[&](CliffPort port,Family family,int datum) {
            if (map.Contains(port.cell)) ports.push_back({family,port,datum,id});
        };
        if (piece.fixture) {
            for (const auto& mouth : piece.fixture->ports)
                add(At(mouth.seam,piece.origin),mouth.family,piece.datum+mouth.elevation);
            continue;
        }
        auto family=piece.shape->family;
        // Rear faces can share their art with ordinary cliffs. Resolve
        // their lower side from adjacent native water, not the tile ID.
        if (family==Family::Cliff && sharedWalls.contains(piece.tile)) {
            for (const auto local : piece.shape->ports) {
                const auto port=At(local,piece.origin);
                const auto mate=Across(port);
                if (map.Contains(mate.cell)) {
                    const auto& cell=scene.cells[map.Index(mate.cell)];
                    const auto* next=rules.DecodeShape(cell.tile);
                    // The reciprocal port can sit on the upper lip at
                    // datum + 4. Compare the TMP origin's datum instead.
                    if (next && next->family==Family::WaterCliff) {
                        const auto frame=std::ranges::find(next->frames,cell.subTile,&CliffFrame::subTile);
                        if (frame!=next->frames.end() && cell.elevation-frame->elevation==piece.datum &&
                            std::ranges::any_of(next->ports,[&](auto p){return At(p,mate.cell-frame->offset)==mate;}))
                            family=Family::WaterCliff;
                    }
                }
                const auto low=ApproachEdge(port,0).Low();
                if (!map.Contains(low)) continue;
                const auto& face=scene.cells[map.Index(low)];
                const auto* neighbor=rules.DecodeShape(face.tile);
                const int terrain=rules.Surface(face.tile,face.subTile).terrain;
                if (face.elevation==piece.datum && (rules.IsWaterFrame(face.tile,face.subTile)
                    || terrain==9 || terrain==10 || (neighbor && neighbor->family==Family::WaterCliff)))
                    family=Family::WaterCliff;
            }
        }
        if (!CliffRules::Material(family)) scene.pieces.back().boundary=family;
        for (auto port : piece.shape->ports) {
            int datum=piece.datum;
            const auto slope=piece.shape->frames.front().slope;
            if (slope) {
                if (port.facing>=4) continue;
                const auto [a,b]=RampEdge(datum,slope,port.facing);
                if (a!=b) continue;
                datum=a;
            }
            add(At(port,piece.origin),family,datum);
        }
    }
    const auto recovered=scene.fragments.size();
    const auto attachments=scene.attachments.size();
    // Identify the native floor first. A single missing sub-tile may
    // also carry a missing bridge overlay in a separate layer.
    PlanSelectionBridges(map,rules,scene);
    PlanSelectionCrossings(map,rules,scene,ports);
    ports.insert(ports.end(),scene.attachments.begin()+attachments,scene.attachments.end());
    for (auto j=recovered;j<scene.fragments.size();++j)
        ++claims[map.Index(scene.fragments[j].first)];
    for (const auto& crossing : scene.crossings)
        for (const auto& [p,c] : crossing.mounts) ++claims[map.Index(p)];
    // A native road or wall socket has precedence over a one-cell
    // ground repair. Do not propagate a guessed surface into other holes.
    std::set<Point> approaches;
    for (const auto& m : ports) approaches.insert(Across(m.port).cell);
    const auto retained=[&](Point p) -> std::optional<std::pair<int,int>> {
        if (!map.Contains(p)) return {};
        const auto i=map.Index(p);
        const auto& c=scene.cells[i];
        if (scene.editable[i] || c.elevation>MaxLevel) return {};
        const auto surface=rules.Surface(c.tile,c.subTile);
        if (!surface.Wheel() || (!c.slope && !surface.BuildableGround())) return {};
        return std::pair{c.elevation,c.slope};
    };
    VisitMap(map,[&](Point p,std::size_t i) {
        if (!scene.editable[i] || claims[i] || approaches.contains(p)) return;
        for (auto d : Direction) if (map.Contains(p+d) && scene.editable[map.Index(p+d)]) return;
        if (const auto f=MissingTread(rules,p,retained)) {
            scene.fragments.emplace_back(p,MapCell{f->tile,f->subTile,f->elevation,f->slope});
            ++claims[i];
        }
    });
    using Socket=std::tuple<Family,CliffPort,int>;
    std::set<Socket> open;
    std::map<Socket,std::size_t> sockets;
    for (const auto& m : ports) sockets.emplace(Socket{m.family,m.port,m.datum},m.piece);
    // An already laid approach moves the free end away from its
    // junction. Walk reciprocal ports back to the first fixed image;
    // proximity alone cannot attach an unrelated neighbouring run.
    const auto anchor=[&](const SelectionScene::Mouth& m) {
        auto end=m.port;
        auto piece=m.piece;
        auto first=piece;
        for (std::size_t left=scene.pieces.size();left && piece<scene.pieces.size();--left) {
            const auto& owner=scene.pieces[piece];
            if (!owner.shape) return piece;
            const auto& pair=owner.shape->ports;
            const auto other=At(pair[At(pair[0],owner.origin)==end],owner.origin);
            end=Across(other);
            const auto next=sockets.find({m.family,end,m.datum});
            // Both ends of an open retained rim are the same run even
            // when the user placed several images before invoking us.
            if (next==sockets.end() || next->second==piece)
                return CliffRules::Material(m.family) ? m.piece : first;
            piece=next->second;
            first=std::min(first,piece);
            if (piece==m.piece) return m.piece;
        }
        return piece<scene.pieces.size() ? m.piece : piece;
    };
    for (const auto& m : ports) {
        const auto next=Across(m.port);
        if (!map.Contains(next.cell) || sockets.contains({m.family,next,m.datum})) continue;
        const auto i=map.Index(next.cell);
        if (!scene.editable[i] || claims[i]) continue;
        if (CliffRules::Material(m.family) && std::abs(m.datum-scene.cells[i].elevation)>1 &&
            !scene.fixtureFrames.contains(m.port.cell)) continue;
        if (open.emplace(m.family,m.port,m.datum).second) {
            scene.mouths.push_back(m);
            scene.mouths.back().anchor=anchor(m);
        }
    }
}

void Partition(const MapDomain& map,SelectionScene& scene)
{
    // Distinguish a cropped mask from an enclosed read-only hole. Only
    // the former can continue into a later selection. Use edge adjacency,
    // the same connectivity as the final surface fill.
    scene.exterior.resize(scene.cells.size());
    std::vector<Point> outside;
    VisitMap(map,[&](Point at,std::size_t i) {
        if (!scene.selected[i] && std::ranges::any_of(Direction,[&](Point d){return !map.Contains(at+d);})) {
            scene.exterior[i]=true;
            outside.push_back(at);
        }
    });
    for (std::size_t k=0;k<outside.size();++k) for (auto step : Direction) {
        const auto p=outside[k]+step;
        if (!map.Contains(p)) continue;
        const auto i=map.Index(p);
        if (scene.selected[i] || scene.exterior[i]) continue;
        scene.exterior[i]=true;
        outside.push_back(p);
    }
    auto& labels=scene.components;
    labels.assign(scene.cells.size(),-1);
    for (const auto& [p,image] : scene.fragments) labels[map.Index(p)]=-2;
    for (const auto& crossing : scene.crossings)
        for (const auto& [p,c] : crossing.mounts) labels[map.Index(p)]=-2;
    VisitMap(map,[&](Point at,std::size_t i) {
        if (!scene.editable[i] || labels[i]!=-1) return;
        const int id=static_cast<int>(scene.areas.size());
        auto& area=scene.areas.emplace_back();
        area.push_back(at);
        labels[i]=id;
        for (std::size_t k=0;k<area.size();++k) for (int d=0;d<8;++d) {
            const auto near=area[k]+GridStep(d);
            if (!map.Contains(near)) continue;
            const auto j=map.Index(near);
            if (labels[j]!=-1 || (!scene.editable[j] && !scene.heightOnly[j])) continue;
            // A waypoint joins the fill domain, never the set of open
            // sockets, road lanes or native paving locations.
            labels[j]=scene.heightOnly[j] ? -3 : id;
            area.push_back(near);
        }
    });
    scene.repair.resize(scene.areas.size());
    // A finished assembly can have no open sockets. Its roads, banks
    // and walls may partition the selection into several clear areas.
    // They remain part of the edit on a second Apply; an independent
    // empty selection can still receive new terrain.
    const auto retain=[&](Point p) {
        if (!map.Contains(p) || !scene.selected[map.Index(p)]) return;
        for (auto d : Direction) if (map.Contains(p+d)) {
            const int id=labels[map.Index(p+d)];
            if (id>=0) scene.repair[id]=true;
        }
    };
    for (auto p : scene.fixtureFrames) retain(p);
    for (const auto& piece : scene.pieces) {
        const auto& frames=piece.shape ? piece.shape->frames : piece.fixture->frames;
        for (const auto& f : frames) retain(piece.origin+f.offset);
    }
    for (const auto& wing : scene.wings) if (map.Contains(wing.tread)) {
        const int id=labels[map.Index(wing.tread)];
        if (id>=0) scene.repair[id]=true;
    }
    std::map<std::pair<int,int>,std::map<std::size_t,int>> approaches;
    for (const auto& mouth : scene.mouths) {
        const int area=labels[map.Index(Across(mouth.port).cell)];
        scene.repair.at(area)=true;
        if (CliffRules::Material(mouth.family)) ++approaches[{area,mouth.datum}][mouth.anchor];
    }
    // Several independent nodes with multiple free arms are a road
    // sketch. Single spokes facing a missing crossing are a different
    // situation: their original common junction must be recovered.
    for (const auto& [key,nodes] : approaches) if (nodes.size()>1 &&
        std::ranges::any_of(nodes,[](const auto& node){return node.second>1;}))
        scene.roadNetworks.insert(key);
    for (const auto& [at,image] : scene.fragments) for (auto d : Direction) {
        if (!map.Contains(at+d)) continue;
        const int id=labels[map.Index(at+d)];
        if (id>=0) scene.repair[id]=true;
    }
}
}

SelectionScene ReadSelection(const MapDomain& map,const CliffRules& rules,const std::filesystem::path& source)
{
    std::ifstream in(source);
    std::string magic;
    int version,width,height,count;
    if (!(in>>magic>>version>>width>>height>>count) || magic!="FA2SP_SELECTION" || (version!=1 && version!=2) ||
        width!=map.Width() || height!=map.Height() || count!=(2*width-1)*height)
        throw std::runtime_error("invalid selection version, dimensions or cell count");
    const auto size=static_cast<std::size_t>(map.Extent())*map.Extent();
    SelectionScene scene;
    scene.cells.resize(size);
    scene.selected.resize(size);
    scene.occupied.resize(size);
    scene.heightOnly.resize(size);
    scene.writable.resize(size);
    scene.editable.resize(size);
    std::vector<bool> seen(size);
    for (int line=0;line<count;++line) {
        Point p;
        int tile,sub,level,overlay,data,selected,occupied;
        if (!(in>>p.x>>p.y>>tile>>sub>>level>>overlay>>data>>selected>>occupied) ||
            p.x<=0 || p.y<=0 || p.x>=map.Extent() || p.y>=map.Extent() ||
            !map.Contains(p) || seen[map.Index(p)] || unsigned(tile)>65535 || unsigned(sub)>255 ||
            unsigned(level)>255 || overlay< -1 || overlay>65535 || unsigned(data)>255 ||
            unsigned(selected)>1 || unsigned(occupied)>unsigned(version))
            throw std::runtime_error("invalid or duplicate selection cell "+std::to_string(line+1));
        const auto i=map.Index(p);
        seen[i]=true;
        if (tile==65535) tile=0;
        // Only validated single-cell floor styles are paint. Walkability
        // alone would incorrectly unlock road, bridge and shore frames.
        const bool floor=!sub && (!tile || (rules.MaterialOf(tile)!=Cover::Clear && rules.IsFlatGround(tile,sub)));
        if (occupied==2 && (!selected || !floor || overlay>=0 || level>MaxLevel))
            throw std::runtime_error("height-only permissions require selected flat ground");
        scene.heightOnly[i]=occupied==2;
        const bool packed=overlay>=0 && overlay<255;
        scene.cells[i]={tile,static_cast<std::uint8_t>(sub),static_cast<std::uint8_t>(level),
            static_cast<std::uint8_t>(rules.Surface(tile,sub).slope),static_cast<std::uint8_t>(packed ? overlay : 255),
            static_cast<std::uint8_t>(packed ? data : 0)};
        scene.selected[i]=selected!=0;
        // An editor-only overlay cannot be identified in the byte plane.
        // Keep its clearance occupied for landings and elevated spans.
        scene.occupied[i]=occupied!=0 || overlay>=255;
        scene.writable[i]=selected && !occupied && overlay<0 && level<=MaxLevel;
        scene.editable[i]=scene.writable[i] && floor;
    }
    if (!(in>>std::ws).eof()) throw std::runtime_error("unexpected extra selection data");
    return scene;
}

namespace
{
bool PhysicalSocket(const MapDomain& map,const CliffRules& rules,const SelectionScene& scene,std::span<const MapCell> cells,
    CliffPort socket,Family family,int datum)
{
    if (!map.Contains(socket.cell)) return false;
    const auto& c=cells[map.Index(socket.cell)];
    const auto* shape=c.slope ? rules.DecodeGradeRow(c.tile) : rules.DecodeShape(c.tile);
    // A narrow approach may end directly on another fixed road piece.
    // Check both native sockets even when no paving row lies between them.
    if (!shape && !c.slope && CliffRules::Material(family)) {
        const auto* fixture=rules.DecodeFixture(c.tile);
        if (!fixture || !fixture->componentTiles.empty()) return false;
        const auto frame=std::ranges::find(fixture->frames,c.subTile,&CliffFrame::subTile);
        if (frame==fixture->frames.end()) return false;
        const auto origin=socket.cell-frame->offset;
        return std::ranges::any_of(fixture->ports,[&](const auto& m) {
            return m.family==family && At(m.seam,origin)==socket &&
                c.elevation-frame->elevation+m.elevation==datum;
        });
    }
    if (!shape) return false;
    const auto frame=std::ranges::find(shape->frames,c.subTile,&CliffFrame::subTile);
    if (frame==shape->frames.end()) return false;
    const auto origin=socket.cell-frame->offset;
    if (shape->family!=family && !(family==Family::WaterCliff && shape->family==Family::Cliff &&
        scene.sharedWalls.contains(c.tile))) return false;
    if (std::ranges::none_of(shape->ports,[&](CliffPort p){return At(p,origin)==socket;})) return false;
    if (!c.slope) return c.elevation-frame->elevation==datum;
    if (socket.facing>=4) return false;
    const auto [a,b]=RampEdge(c.elevation,c.slope,socket.facing);
    return a==datum && b==datum;
}

}

// Each half of a cut highway contributes its real through length minus
// its existing bends. Trace the opposite exit at intersections, never
// borrowing an unrelated side branch to pay for a new turn.
HighwayRun TraceHighway(const MapDomain& map,const CliffRules& rules,std::span<const MapCell> cells,
    CliffPort port,int level)
{
    HighwayRun run;
    auto& credit=run.balance;
    std::set<CliffPort> seen;
    while (map.Contains(port.cell) && seen.insert(port).second) {
        const auto& c=cells[map.Index(port.cell)];
        const auto* shape=rules.DecodeShape(c.tile);
        const auto* fixture=shape ? nullptr : rules.DecodeFixture(c.tile);
        if ((!shape || shape->family!=Family::Highway) && !fixture) break;
        const auto& frames=shape ? shape->frames : fixture->frames;
        const auto f=std::ranges::find(frames,c.subTile,&CliffFrame::subTile);
        if (f==frames.end()) break;
        const auto origin=port.cell-f->offset;
        const int datum=c.elevation-f->elevation;
        CliffPort other;
        if (shape) {
            const auto& ends=shape->ports;
            if (datum!=level || (At(ends[0],origin)!=port && At(ends[1],origin)!=port)) break;
            other=At(ends[At(ends[0],origin)==port],origin);
            if (other.facing!=(port.facing^2)) credit-=CliffRules::Highway().cellsPerBend;
        } else {
            const auto& ends=fixture->ports;
            if (std::ranges::none_of(ends,[&](const auto& m) {
                return m.family==Family::Highway && At(m.seam,origin)==port && datum+m.elevation==level;
            })) break;
            const auto through=std::ranges::find_if(ends,[&](const auto& m) {
                return m.family==Family::Highway && m.seam.facing==(port.facing^2);
            });
            if (through==ends.end()) {
                const auto d=origin+fixture->Anchor()-port.cell;
                credit+=1+std::abs(d.x)+std::abs(d.y);
                run.end.reset();
                break;
            }
            other=At(through->seam,origin);
            level=datum+through->elevation;
        }
        const auto d=other.cell-port.cell;
        credit+=1+std::abs(d.x)+std::abs(d.y);
        run.end=other;
        port=Across(other);
    }
    run.level=level;
    return run;
}

namespace
{
void CommitSelectionSeats(const MapDomain& map,const CliffRules& rules,SelectionScene& scene,
    const SelectionPlan& plan,SelectionResult& result,const std::filesystem::path& stages)
{
    if (plan.seats.empty() && scene.crossings.empty()) return;
    std::set<int> blocked;
    for (const auto& seat : plan.seats) {
        for (std::size_t k=0;k<seat.sockets.size();++k) {
            const auto& socket=seat.sockets[k];
            if (seat.tips.empty()) {
                if (!PhysicalSocket(map,rules,scene,result.cells,Across(socket.port),socket.family,socket.level))
                    blocked.insert(seat.area);
                continue;
            }
            const auto& tip=scene.mouths[seat.tips[k]];
            if (Across(tip.port)==socket.port) continue;
            if (!PhysicalSocket(map,rules,scene,result.cells,Across(socket.port),socket.family,socket.level) ||
                !PhysicalSocket(map,rules,scene,result.cells,Across(tip.port),socket.family,socket.level))
                blocked.insert(seat.area);
        }
        for (const auto& [p,z] : seat.landings) {
            const auto& c=result.cells[map.Index(p)];
            if (c.elevation!=z || c.slope) blocked.insert(seat.area);
        }
    }
    CommitSelectionBridges(map,rules,scene,result,blocked);
    // The fixture and all its branches form one connected edit. An
    // unseated arm may never publish an isolated junction or waterfall.
    for (int area : blocked)
        for (auto p : scene.areas[area]) result.cells[map.Index(p)]=scene.cells[map.Index(p)];
    result.joined=0;
    if (!blocked.empty()) {
        result.paths=std::ranges::count_if(plan.paths,[&](const auto& path) {
            return PhysicalSocket(map,rules,scene,result.cells,Across(path.mouths[0]),path.family,path.datum)
                && (path.exit || PhysicalSocket(map,rules,scene,result.cells,Across(path.mouths[1]),path.family,path.datum));
        });
        for (const auto& arc : plan.boundaries) if (arc.guide.closed) {
            const auto id=scene.components[map.Index(arc.guide.Edges().front().high)];
            if (blocked.contains(id)) {
                if (result.landforms) --result.landforms;
                if (arc.ramp && result.fixtures) --result.fixtures;
            }
        }
    }
    std::set<std::size_t> direct;
    std::ofstream out;
    if (!stages.empty()) {
        out.open(stages/"selection-fixtures.tsv");
        out<<"kind\tarea\tports\tx\ty\ttile\tsub\tlevel\tcommitted\n";
    }
    for (const auto& seat : plan.seats) {
        const bool committed=!blocked.contains(seat.area);
        if (committed) {
            ++result.fixtures;
            direct.insert(seat.tips.begin(),seat.tips.end());
        }
        if (out.is_open()) for (const auto& [p,image] : seat.frames)
            out<<int(seat.kind)<<'\t'<<seat.area<<'\t'<<seat.sockets.size()<<'\t'<<p.x<<'\t'<<p.y<<'\t'
               <<image.tile<<'\t'<<int(image.subTile)<<'\t'<<int(image.elevation)<<'\t'<<committed<<'\n';
    }
    for (std::size_t k=0;k<scene.mouths.size();++k) {
        const auto& m=scene.mouths[k];
        if (direct.contains(k) || PhysicalSocket(map,rules,scene,result.cells,Across(m.port),m.family,m.datum))
            ++result.joined;
    }
}

// A narrow mouth can use its entire first row for bank contacts.
// Preserve room beyond the flare only when the return is deep enough
// for both approaches. The native rim still determines what fills it.
std::optional<Point> ChannelLanding(const MapDomain& map,const SelectionScene& scene,
    const SelectionPlan& plan,Point lip,Point step,int shoulder)
{
    const auto free=[&](Point p) {
        return map.Contains(p) && scene.components[map.Index(p)]>=0 && !scene.heightOnly[map.Index(p)];
    };
    const auto contact=[&](Point p) {
        return std::ranges::any_of(plan.boundaries,[&](const auto& arc) {
            return ProfileFor(arc.guide).needsBothFaces &&
                std::ranges::any_of(arc.guide.Edges(),[&](auto e){return e.high==p || e.Low()==p;});
        });
    };
    if (!free(lip)) return {};
    if (!contact(lip)) return lip;

    // Find the first transverse crossing of the axis of the opening.
    const auto station=[&](Point p) {
        const auto v=p-lip;
        return v.x*step.y==v.y*step.x ? v.x*step.x+v.y*step.y : -1;
    };
    int depth=map.Extent();
    for (const auto& arc : plan.boundaries) for (auto e : arc.guide.Edges()) {
        const int a=station(e.high),b=station(e.Low());
        if (a>=0 && b>=0) depth=std::min(depth,std::max(a,b));
    }
    if (depth==map.Extent() || depth<=2*shoulder) return {};
    for (int i=0;i<depth/2;++i) {
        lip=lip+step;
        if (!free(lip)) return {};
    }
    if (contact(lip)) return {};
    return lip;
}
}

void CheckSelectionResult(const MapDomain& map,const CliffRules& rules,const SelectionScene& scene,SelectionResult& result)
{
    std::set<std::tuple<Point,int,int>> checked;
    VisitMap(map,[&](Point p,std::size_t i) {
        const auto& old=scene.cells[i];
        const auto& cell=result.cells[i];
        const bool same=SameImage(old,cell);
        if (same && old.overlay==cell.overlay && old.overlayData==cell.overlayData) return;
        const bool lift=scene.heightOnly[i] && cell.tile==old.tile && !cell.subTile && !cell.slope
            && cell.overlay==old.overlay && cell.overlayData==old.overlayData;
        if ((!scene.editable[i] && !(same && scene.writable[i]) && !lift) || cell.elevation>MaxLevel)
            throw std::runtime_error("selection attempted to replace a retained frame");
        ++result.changed;
        if (same || !cell.tile) return;
        const auto* shape=cell.slope ? rules.DecodeGradeRow(cell.tile) : rules.DecodeShape(cell.tile);
        const auto* fixture=shape ? nullptr : rules.DecodeFixture(cell.tile);
        if (!shape && !fixture) return;
        const auto& frames=shape ? shape->frames : fixture->frames;
        const auto part=std::ranges::find(frames,cell.subTile,&CliffFrame::subTile);
        if (part==frames.end()) throw std::runtime_error("selection has an unknown sub-tile");
        const auto origin=p-part->offset;
        const int datum=cell.elevation-part->elevation;
        if (!checked.emplace(origin,cell.tile,datum).second) return;
        for (const auto& frame : frames) {
            const auto q=origin+frame.offset;
            if (map.Contains(q) && !SameImage(result.cells[map.Index(q)],NativeImage(cell.tile,datum,frame)))
                throw std::runtime_error("selection has a broken native footprint");
        }
    });
    CheckSelectionBridges(map,rules,scene,result.cells);
    const auto check=[&](Point p) {
        if (!map.Contains(p) || !scene.editable[map.Index(p)])
            throw std::runtime_error("selection object outside editable floor");
    };
    for (const auto& [p,name] : result.objects.terrain) check(p);
    for (const auto& building : result.objects.structures) check(building.at);
}

SelectionResult TerrainGeneration::CompleteSelection(const MapDomain& map,const CliffRules& rules,
    const SelectionOptions& options,const std::function<void(const char*)>& next)
{
    const auto& stages=options.stages;
    next("read-selection");
    auto scene=ReadSelection(map,rules,options.source);
    if (!stages.empty()) SaveMapState(stages/"selection-input.state",map,scene.cells);
    // Route on the same ground for a bare sketch and a painted one. Keep
    // each original LAT image so unused ground retains its exact material.
    std::vector<std::pair<std::size_t,int>> paint;
    VisitMap(map,[&](Point,std::size_t i) {
        auto& cell=scene.cells[i];
        if ((scene.editable[i] || scene.heightOnly[i]) && cell.tile) {
            paint.emplace_back(i,cell.tile);
            cell.tile=0;
        }
    });
    IndexSelectionFixtures(map,rules,scene);
    IndexPieces(map,rules,scene);
    Partition(map,scene);
    SelectionResult result;
    result.open=scene.mouths.size();
    next("plan-selection-guides");
    auto plan=PlanSelection(map,rules,scene,options);
    if (!stages.empty()) {
        std::ofstream out(stages/"selection-ports.tsv");
        out<<"family\tx\ty\tfacing\tside\tdatum\tpiece\tanchor\n";
        for (const auto& [family,port,datum,piece,anchor] : scene.mouths)
            out<<int(family)<<'\t'<<port.cell.x<<'\t'<<port.cell.y<<'\t'<<port.facing<<'\t'<<port.side
                <<'\t'<<datum<<'\t'<<piece<<'\t'<<anchor<<'\n';
        std::vector<Contour> rims;
        for (const auto& arc : plan.boundaries) rims.push_back(arc.guide);
        SaveContours(stages/"selection-guides.tsv",rims);
        std::ofstream openings(stages/"selection-ramps.tsv");
        openings<<"contour\tfirst\tlast\tx\ty\tdatum\toutward\tlanes\n";
        for (const auto& edge : plan.boundaries) if (edge.ramp) {
            const auto& r=*edge.ramp;
            openings<<r.contour<<'\t'<<r.first<<'\t'<<r.last<<'\t'<<r.origin.x<<'\t'<<r.origin.y<<'\t'
                <<r.datum<<'\t'<<r.outward<<'\t'<<r.shape->lanes<<'\n';
        }
        std::ofstream road(stages/"selection-routes.tsv");
        road<<"path\tx\ty\n";
        for (std::size_t k=0;k<plan.paths.size();++k)
            for (auto p : plan.paths[k].guide) road<<k<<'\t'<<p.x<<'\t'<<p.y<<'\n';
    }
    next("lock-selection-frames");
    std::vector<PlannedRamp> openings;
    for (const auto& edge : plan.boundaries) if (edge.ramp) openings.push_back(*edge.ramp);
    auto fixed=StageKeyTerrain(map,openings,{});
    for (const auto& end : scene.mouths) if (end.piece<scene.pieces.size()) {
        const auto& owner=scene.pieces[end.piece];
        fixed.retainedArt.emplace(std::tuple{end.family,end.port,end.datum},owner.tile);
    }
    for (std::size_t i=0;i<scene.cells.size();++i) if (!fixed.keyFrames[i]) fixed.cells[i]=scene.cells[i];
    for (const auto& [p,image] : scene.fragments) fixed.cells[map.Index(p)]=image;
    for (const auto& crossing : scene.crossings)
        for (const auto& [p,image] : crossing.mounts) fixed.cells[map.Index(p)]=image;
    result.restored=scene.fragments.size();
    VisitMap(map,[&](Point p,std::size_t i) {
        if (scene.components[i]>=0) return;
        fixed.keyFrames[i]=true;
        // An isolated protected floor cannot be swept across by a
        // projected bend. Record its position in the same frame as the
        // fixture contacts so a narrow window chooses the correct side.
        if (scene.selected[i] && scene.occupied[i] && !scene.cells[i].tile &&
            std::ranges::none_of(std::array{Direction[0],Direction[3]},[&](Point d) {
                return map.Contains(p+d) && scene.occupied[map.Index(p+d)];
            })) fixed.faceWitnesses.push_back(p);
        const auto& c=fixed.cells[i];
        const auto* shape=rules.DecodeShape(c.tile);
        fixed.boundaryFrames[i]=scene.fixtureFrames.contains(p) || (shape && !CliffRules::Material(shape->family));
        const bool flat=rules.IsFlatGround(c.tile,c.subTile);
        fixed.walkableFrames[i]=flat || scene.waterPassages.contains(p) || (shape && shape->family==Family::Shore);
        fixed.supportsShoreApron[i]=fixed.walkableFrames[i];
    });
    for (const auto& joint : scene.junctions) for (const auto& frame : joint.shape->frames) {
        const auto i=map.Index(joint.origin+frame.offset);
        fixed.supportsShoreApron[i]=true;
        fixed.walkableFrames[i]=false;
    }
    fixed.boundaryClearance.resize(scene.cells.size());
    for (auto p : scene.deckFloor) fixed.boundaryClearance[map.Index(p)]=true;
    if (!plan.overhead.empty()) {
        fixed.overhead.resize(scene.cells.size());
        for (const auto& [p,z] : plan.overhead) {
            fixed.boundaryClearance[map.Index(p)]=false;
            fixed.overhead[map.Index(p)]=static_cast<std::uint8_t>(z);
        }
    }
    for (const auto& seat : plan.seats) {
        for (const auto& [p,image] : seat.frames) {
            const auto i=map.Index(p);
            if (fixed.keyFrames[i]) throw std::logic_error("overlapping selection fixtures");
            fixed.keyFrames[i]=true;
            fixed.cells[i]=image;
            const bool road=seat.kind==SelectionSeat::Crossing || seat.kind==SelectionSeat::Stop;
            fixed.boundaryFrames[i]=!road;
            fixed.supportsShoreApron[i]=seat.kind==SelectionSeat::WaterBridge ||
                seat.kind==SelectionSeat::Transition || seat.kind==SelectionSeat::Fall;
            fixed.walkableFrames[i]=road || seat.kind==SelectionSeat::WaterBridge;
            if (seat.kind==SelectionSeat::WaterBridge) scene.waterPassages.insert(p);
        }
        if (seat.junction) scene.junctions.push_back(*seat.junction);
        if (seat.kind==SelectionSeat::WaterBridge)
            for (const auto& [p,z] : seat.landings) scene.waterLandings.insert(p);
        scene.landings.insert(scene.landings.end(),seat.landings.begin(),seat.landings.end());
    }
    // The bridge must land on level ground. Its dry landings can
    // carry beach sand just like a WaterBridgePlacement in a full map.
    for (const auto& [p,z] : scene.landings) if (map.Contains(p)) {
        if (scene.waterLandings.contains(p)) fixed.clearLandings[map.Index(p)]=true;
        else fixed.boundaryClearance[map.Index(p)]=true;
    }
    // A channel has a physical opening between its two parallel
    // bank sockets. Keep the middle of each open lip free of native
    // walls, even when the outer rim can cut a corner. The actual
    // closed boundaries still determine the level and material.
    for (const auto& joint : scene.junctions) {
        if (joint.shape->channel.empty()) continue;
        for (const auto& a : joint.shape->sockets) for (const auto& b : joint.shape->sockets) {
            if (a.port.cell>=b.port.cell || a.family!=b.family || a.level!=b.level ||
                a.port.facing!=b.port.facing) continue;
            const auto d=GridStep(a.port.facing);
            const auto span=b.port.cell-a.port.cell;
            const Point middle=a.port.cell+Point{span.x/2,span.y/2};
            if (!joint.shape->channel.contains(middle)) continue;
            const auto active=[&](CliffPort port) {
                return std::ranges::any_of(plan.boundaries,[&](const auto& item) {
                    return item.mouths && std::ranges::find(*item.mouths,At(port,joint.origin))!=item.mouths->end();
                });
            };
            if (!active(a.port) || !active(b.port)) continue;
            const auto at=ChannelLanding(map,scene,plan,joint.origin+middle+d,d,ProfileFor(a.family).ContactWidth());
            if (!at) continue;
            // A lip can touch a bank on either side. Requiring a
            // buildable plot would also exclude every adjacent shore.
            fixed.clearLandings[map.Index(*at)]=true;
            scene.waterLandings.insert(*at);
            fixed.faceWitnesses.push_back(*at);
        }
    }
    // Where an immovable outside footprint pins a wall opposite a
    // two-sided bank, keep its single remaining shoulder unoccupied.
    // This is a clearance between facing sockets, independent of fill.
    std::set<RimEdge> pinched;
    for (const auto& item : plan.boundaries) if (item.guide.heightStep) {
        for (const auto& edge : item.guide.Edges()) {
            if (!edge.InMap(map) || !scene.occupied[map.Index(edge.Low())]) continue;
            const auto d=Direction[edge.outward];
            pinched.insert({edge.high-d-d,edge.outward^2});
        }
    }
    if (!pinched.empty()) for (const auto& item : plan.boundaries) {
        if (!ProfileFor(item.guide).needsFlatApron) continue;
        for (const auto& edge : item.guide.Edges()) if (pinched.contains(edge)) {
            const auto p=edge.high-Direction[edge.outward];
            if (map.Contains(p) && scene.components[map.Index(p)]>=0) {
                fixed.clearLandings[map.Index(p)]=true;
                scene.waterLandings.insert(p);
                fixed.faceWitnesses.push_back(p);
            }
        }
    }
    // Reserve route widths until the sided curves have committed.
    for (const auto& path : plan.paths) {
        const auto reserve=[&](Point p) {
            if (map.Contains(p)) fixed.clearLandings[map.Index(p)]=true;
        };
        path.VisitApproach(rules,reserve);
        for (const auto& end : path.stops)
            for (const auto& frame : end.fixed->frames) reserve(end.Origin()+frame.offset);
    }
    result.cells=fixed.cells;
    if (!stages.empty()) SaveMapState(stages/"selection-fixed.state",map,result.cells);
    next("pave-selection-boundaries");
    CompleteBoundaries(map,rules,options,scene,plan,fixed,result);
    if (!stages.empty()) SaveMapState(stages/"selection-boundaries.state",map,result.cells);
    next("pave-selection-paths");
    for (const auto& piece : scene.pieces) if (piece.shape && piece.shape->family==Family::Shore)
        ReserveNativeApron(map,*piece.shape,piece.origin,piece.datum,result.cells,fixed.boundaryClearance);
    auto setback=fixed.boundaryClearance;
    // Ramp approaches and bridge landings are dedicated passages.
    for (const auto& [p,z] : scene.landings) if (map.Contains(p)) setback[map.Index(p)]=false;
    for (std::size_t k=0;k<plan.paths.size();++k) {
        const auto& path=plan.paths[k];
        const auto& profile=*CliffRules::Material(path.family);
        std::array<int,2> retained{};
        if (profile.cellsPerBend) for (int side : {0,1}) {
            if (side && path.exit) continue;
            retained[side]=TraceHighway(map,rules,result.cells,path.mouths[side],path.datum).balance;
            for (const auto& end : path.stops) if (end.Mouth()==path.mouths[side]) ++retained[side];
        }
        // A short straight can continue an existing bend before the
        // opposite arm has been paved. Charge the inherited deficit up
        // to this entire length; it still cannot finance a new bend.
        if (profile.cellsPerBend && path.Straight())
            retained[0]=std::max(retained[0],-int(path.guide.size())-retained[1]);
        path.VisitApproach(rules,[&](Point p) {
            if (map.Contains(p)) fixed.clearLandings[map.Index(p)]=false;
        });
        auto domain=map;
        const auto graph=PathGraph::BetweenSockets(domain,profile,path.datum,path.mouths,path.guide,retained,path.exit);
        auto locked=fixed;
        auto candidate=result.cells;
        const auto area=scene.components[map.Index(path.guide.front())];
        for (std::size_t i=0;i<locked.cells.size();++i) {
            if (scene.components[i]!=area || setback[i] || std::abs(candidate[i].elevation-path.datum)>1)
                locked.keyFrames[i]=true;
        }
        for (const auto& end : path.stops) for (const auto& frame : end.fixed->frames) {
            const auto i=map.Index(end.Origin()+frame.offset);
            locked.keyFrames[i]=true;
            locked.cells[i]=candidate[i]=NativeImage(end.fixed->tile,path.datum,frame);
        }
        try {
            PavePaths(domain,rules,locked,graph,candidate,options.seed,{},0,"complete-path",options.wave);
            OrdinarySurface::JoinRoadGrades(domain,rules,result.cells,candidate);
            result.cells=std::move(candidate);
            result.joined+=2-path.stops.size()-path.exit.has_value();
            ++result.paths;
        } catch (const std::runtime_error& error) {
            if (!stages.empty()) {
                std::ofstream out(stages/("selection-path-"+std::to_string(k)+"-blocked.txt"));
                out<<error.what()<<'\n';
            }
        }
    }
    next("commit-selection");
    CommitSelectionSeats(map,rules,scene,plan,result,stages);
    // Preserve the solved height on both sides of a cliff. Restore paint
    // before decoration and compare against the real input on readback.
    for (const auto& [i,tile] : paint) {
        scene.cells[i].tile=tile;
        auto& cell=result.cells[i];
        if (!cell.tile && !cell.subTile && !cell.slope) cell.tile=tile;
    }
    if (!stages.empty()) SaveMapState(stages/"selection-structure.state",map,result.cells);
    // A repair island belongs to its unfinished structures, including
    // those that could not be joined. Keep unrelated decoration out.
    // Previously placed shores also own the flat ground immediately
    // behind their dry edges. Never put relief, trees or ore on it.
    auto vacant=scene.editable;
    for (std::size_t i=0;i<vacant.size();++i) {
        const int id=scene.components[i];
        vacant[i]=id>=0 && !scene.repair[id] && !fixed.keyFrames[i] && !fixed.clearLandings[i]
            && !fixed.OpenGround(i) && !result.cells[i].tile;
    }
    next("grade-selection");
    if (options.slopes && std::ranges::find(vacant,true)!=vacant.end()) {
        // Keep original corners and the new structural edges pinned. The
        // ordinary shared-corner solver can only see unused selected floor.
        std::vector<int> access(result.cells.size(),MapDomain::Outside),owner(result.cells.size(),-1);
        for (std::size_t i=0;i<vacant.size();++i) {
            if (vacant[i] && result.cells[i].elevation<=12) access[i]=result.cells[i].elevation;
        }
        auto relief=OrdinarySurface::DeclareRelief(map,options.slopes,options.wave,options.seed,{});
        relief.CommitRelief(map,rules,fixed,{},nullptr,{},{},{},owner,result.cells,access,{});
        relief.VerifyRelief(map,rules,result.cells);
    }
    next("finish-selection");
    result.objects=FinishSelection(map,rules,options.play,vacant,result.cells,options.seed);
    next("check-selection");
    CheckSelectionResult(map,rules,scene,result);
    if (!stages.empty()) {
        SaveMapState(stages/"finished.state",map,result.cells);
        std::ofstream out(stages/"selection-summary.tsv");
        out<<"open\tjoined\tfixtures\tlandforms\tpaths\trestored\tchanged\n"
            <<result.open<<'\t'<<result.joined<<'\t'<<result.fixtures<<'\t'<<result.landforms<<'\t'
            <<result.paths<<'\t'<<result.restored<<'\t'<<result.changed<<'\n';
    }
    return result;
}
}
