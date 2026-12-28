#include "Selection.h"
#include "TerrainRules/RampGeometry.h"
#include "TerrainRules/TrailGrade.h"

#include <algorithm>
#include <limits>
#include <tuple>

namespace NewGenerator
{
namespace
{
using Family=BoundaryFamily;
using Kind=SelectionSeat::Kind;
using Mouth=SelectionScene::Mouth;

struct Template {
    Kind kind;
    std::vector<RampFrame> frames;
    std::vector<JunctionSocket> sockets;
    std::vector<std::pair<Point,int>> landings;
    const JunctionShape* junction=nullptr;
    bool directOnly=false;
    void Add(int tile,std::span<const CliffFrame> source) {
        for (const auto& f : source)
            frames.push_back({f.offset,tile,f.subTile,f.elevation,f.slope,false,f.terrain});
    }
};

std::vector<Template> Catalogue(const CliffRules& rules)
{
    std::vector<Template> library;
    const auto ramp=[&](const RampShape& shape) {
        Template item{shape.passage ? Kind::RoadRamp : Kind::Ramp,shape.frames,{},shape.treadClearance};
        for (auto port : shape.ports) item.sockets.push_back({port,Family::Cliff,0});
        if (shape.passage) for (const auto& end : shape.passage->ports)
            item.sockets.push_back({end.seam,end.family,end.elevation});
        item.landings.emplace_back(shape.upperLanding,4);
        item.landings.emplace_back(shape.lowerLanding,0);
        library.push_back(std::move(item));
    };
    for (int d=0;d<4;++d) for (const auto& shape : rules.Ramps(d)) ramp(shape);
    for (const auto& shape : rules.PathRamps()) ramp(shape);
    for (const auto& shape : rules.PathFixtures()) {
        if (shape.frames.empty() || (!shape.IsStop() && shape.ports.size()<3)) continue;
        Template item{shape.IsStop() ? Kind::Stop : Kind::Crossing};
        item.Add(shape.tile,shape.frames);
        for (const auto& port : shape.ports) item.sockets.push_back({port.seam,port.family,port.elevation});
        library.push_back(std::move(item));
    }
    for (const auto& shape : rules.Transitions())
        library.push_back({Kind::Transition,shape.frames,shape.sockets,{},&shape});
    // A low sill has no raised face to distinguish it from a tall cap
    // at a distance. Accept its actual image or three immediate mates.
    for (const auto& shape : rules.LowTransitions())
        library.push_back({Kind::Transition,shape.frames,shape.sockets,{},&shape,true});
    for (const auto& shape : rules.Waterfalls())
        library.push_back({Kind::Fall,shape.frames,shape.sockets,{},&shape});
    for (const auto& shape : rules.WaterBridges()) {
        Template item{Kind::WaterBridge};
        item.Add(shape.tile,shape.frames);
        for (const auto& bank : shape.ports) for (const auto port : bank)
            item.sockets.push_back({port,Family::Shore,0});
        for (int lane : {0,1}) for (int depth : {-1,4})
            item.landings.emplace_back(shape.Offset(lane,depth),0);
        library.push_back(std::move(item));
    }
    // A loose bridge head or pier is a single native image. A surviving
    // subframe identifies the rest, including ruined pier variants, but
    // does not on its own determine a span, its length or its material.
    const auto support=[&](std::span<const RampFrame> frames) {
        if (!frames.empty()) library.push_back({Kind::Support,{frames.begin(),frames.end()}});
    };
    for (const auto& head : rules.BridgeHeads()) support(head.frames);
    for (bool alongX : {false,true}) {
        support(rules.BridgePier(alongX));
        for (int variant : {0,1}) support(rules.WreckPier(alongX,variant));
    }
    return library;
}

MapCell Image(const RampFrame& part,int datum)
{
    return {part.tile,part.subTile,static_cast<std::uint8_t>(datum+part.elevation),part.slope};
}

bool Matches(const MapCell& cell,const RampFrame& frame,int datum)
{
    return cell.tile==frame.tile && cell.subTile==frame.subTile && cell.elevation==datum+frame.elevation;
}

bool Compatible(Family a,Family b)
{
    return a==b || ((a==Family::Cliff || a==Family::WaterCliff) &&
                    (b==Family::Cliff || b==Family::WaterCliff));
}
}

void IndexSelectionFixtures(const MapDomain& map,const CliffRules& rules,SelectionScene& scene)
{
    // A wing, lip or junction can be made of several different TMPs.
    // Search from real subframes, not bounding rectangles. Ordinary road
    // nodes and stops are also single-image fixtures handled by IndexPieces.
    using Part=std::pair<int,int>;
    std::map<Part,std::vector<Point>> images;
    for (int y=1;y<map.Extent();++y) {
        const auto [first,last]=map.AxisRange(y);
        for (int x=first;x<=last;++x) {
            const auto& c=scene.cells[map.Index({x,y})];
            if (c.tile) images[{c.tile,c.subTile}].push_back({x,y});
        }
    }
    std::set<Point> taken;
    for (const auto& [p,c] : scene.fragments) taken.insert(p);
    std::size_t id=scene.cells.size();
    auto library=Catalogue(rules);
    for (const auto& image : rules.SupportImages())
        if (!image.empty()) library.push_back({Kind::Support,image,{}});
    // On a bent or staggered ramp each wing has a known silhouette
    // even when the entire tread is not one of the catalogue images.
    // Index it after the complete assemblies. A single-wing template
    // may repair a retained wing, never start a new ramp on its own.
    for (int facing=0;facing<4;++facing) for (int side : {1,2}) {
        const CliffPort relative{{},facing,side};
        const auto& wing=rules.Wing(relative);
        if (!wing.frames.empty())
            library.push_back({Kind::Wing,wing.frames,{{relative,Family::Cliff,0}}});
    }
    // A retained subframe fixes the origin and level of its native image.
    // A missing *whole* constituent also needs evidence from the other
    // half of the fixture and its incident seams. This prevents e.g. a
    // lone grade row from manufacturing a pair of ramp wings.
    struct Placement {
        const Template* item;
        Point origin;
        int datum,contacts,known;
        std::vector<std::pair<Point,MapCell>> missing;
        bool bracketed=false;
    };
    std::vector<Placement> fits;
    for (const auto& item : library) {
        if (item.kind==Kind::Crossing || item.kind==Kind::Stop || item.frames.empty()) continue;
        std::set<std::pair<Point,int>> tried;
        for (const auto& key : item.frames) {
            if (!key.tile || ((item.kind==Kind::Ramp || item.kind==Kind::RoadRamp) && !key.wing)) continue;
            const auto it=images.find({key.tile,key.subTile});
            if (it==images.end()) continue;
            for (auto start : it->second) {
                // A centre strip is just as specific as a terminal cap.
                // A cropped strip must never become a free generation site.
                if (item.kind==Kind::Fall) scene.fixtureFrames.insert(start);
                const auto origin=start-key.offset;
                const int datum=scene.cells[map.Index(start)].elevation-key.elevation;
                if (datum<0 || !tried.emplace(origin,datum).second) continue;
                Placement fit{&item,origin,datum};
                bool road=false,firstCap=false,lastCap=false;
                for (const auto& f : item.frames) {
                    const auto p=origin+f.offset;
                    if (!map.Contains(p) || taken.contains(p)) break;
                    const auto i=map.Index(p);
                    if (Matches(scene.cells[i],f,datum)) {
                        road|=!f.wing;
                        firstCap|=f.tile==item.frames.front().tile;
                        lastCap|=f.tile==item.frames.back().tile;
                        ++fit.known;
                    } else if (scene.editable[i] && datum+f.elevation<=14)
                        fit.missing.emplace_back(p,Image(f,datum));
                    else break;
                }
                if (fit.known+fit.missing.size()!=item.frames.size() || (item.kind==Kind::RoadRamp && !road)) continue;
                // The two different native waterfall end caps determine
                // the channel width even if the entire middle was erased.
                // Prefer that pair to two speculative minimum-width falls.
                fit.bracketed=item.kind==Kind::Fall && firstCap && lastCap;
                if (!fit.missing.empty() && (item.kind==Kind::Ramp || item.kind==Kind::RoadRamp)) {
                    // One surviving wing does not locate its opposite.
                    // An empty tread is planned from the pair of real
                    // ends below, including any approach from a road.
                    if (!road && std::ranges::any_of(item.frames,[](const auto& f){return !f.wing;})) continue;
                    const auto known=[&](const JunctionSocket& s) {
                        if (s.family!=Family::Cliff) return true;
                        return std::ranges::any_of(rules.Wing(s.port).frames,[&](const auto& f) {
                            const auto p=origin+s.port.cell+f.offset;
                            return map.Contains(p) && Matches(scene.cells[map.Index(p)],f,datum);
                        });
                    };
                    if (!std::ranges::all_of(item.sockets,known)) continue;
                    fit.bracketed=true;
                }
                bool shore=false;
                for (const auto& socket : item.sockets) {
                    const auto at=Across(At(socket.port,origin));
                    if (!map.Contains(at.cell)) continue;
                    const auto& cell=scene.cells[map.Index(at.cell)];
                    const auto* shape=rules.DecodeShape(cell.tile);
                    if (!shape || !Compatible(shape->family,socket.family)) continue;
                    const auto part=std::ranges::find(shape->frames,cell.subTile,&CliffFrame::subTile);
                    if (part==shape->frames.end() || cell.elevation-part->elevation!=datum+socket.level) continue;
                    if (std::ranges::none_of(shape->ports,[&](auto p){return At(p,at.cell-part->offset)==at;})) continue;
                    ++fit.contacts;
                    shore|=socket.family==Family::Shore;
                }
                // Rear transition art is shared with an ordinary wall.
                // Require its actual shore before claiming a third port.
                if (item.kind==Kind::Transition && rules.DecodeShape(key.tile) && !shore) continue;
                if (item.kind!=Kind::Support && item.kind!=Kind::Wing && item.kind!=Kind::Fall &&
                    !item.directOnly && !fit.bracketed && !fit.missing.empty() &&
                    !fit.contacts && 2u*fit.known<item.frames.size()) continue;
                fits.push_back(std::move(fit));
            }
        }
    }
    std::ranges::stable_sort(fits,{},[](const Placement& p) {
        return std::tuple{p.item->kind==Kind::Wing,!p.missing.empty(),!p.bracketed,-p.contacts,-p.known,p.missing.size()};
    });
    for (const auto& placement : fits) {
        const auto& [item,origin,datum,contacts,known,missing,bracketed]=placement;
        if (std::ranges::any_of(item->frames,[&](const auto& f){return taken.contains(origin+f.offset);})) continue;
        if (!missing.empty()) {
            // Prefer the shortest complete native assembly consistent
            // with all the retained parts. Do not guess between two
            // distinct alignments with the same footprint cost.
            const auto equal=[&](const Placement& other) {
                if (&other==&placement || other.bracketed!=bracketed || other.known!=known || other.contacts!=contacts ||
                    other.missing.size()!=missing.size() || other.item->kind!=item->kind) return false;
                return std::ranges::any_of(missing,[&](const auto& entry) {
                    return std::ranges::any_of(other.missing,[&](const auto& f){return entry.first==f.first;});
                });
            };
            if (std::ranges::any_of(fits,equal)) continue;
            scene.fragments.insert(scene.fragments.end(),missing.begin(),missing.end());
        }
        for (const auto& part : item->frames) {
            taken.insert(origin+part.offset);
            scene.fixtureFrames.insert(origin+part.offset);
            if (item->kind==Kind::WaterBridge) scene.waterPassages.insert(origin+part.offset);
        }
        if (item->kind==Kind::Wing) {
            const auto wall=At(item->sockets.front().port,origin);
            const auto tread=wall.cell+rules.Wing(wall).center+GridStep(wall.facing^2);
            scene.wings.push_back({wall,tread,datum,id});
        }
        if (item->junction) scene.junctions.push_back({item->junction,origin,datum});
        for (const auto& port : item->sockets)
            scene.attachments.push_back({port.family,At(port.port,origin),datum+port.level,id});
        for (const auto& [p,level] : item->landings) {
            scene.landings.emplace_back(origin+p,datum+level);
            if (item->kind==Kind::WaterBridge) scene.waterLandings.insert(origin+p);
        }
        ++id;
    }
}

std::optional<SelectionSeat> OpenSelectionFixture(const CliffRules& rules,const SelectionOptions& options,
    Point center,int area,int level,int clearance)
{
    // A free site owns space for both sides before any ordinary curves
    // are paved. These reaches are local to the proposed structure;
    // they do not limit which selections may be submitted.
    const auto salt=CoordinateHash(center.x,center.y,options.seed);
    const auto wants=[&](int percent,int channel) {
        return int(CoordinateHash(center.x,center.y,salt+channel)%100)<percent;
    };
    const bool hill=level<=10 && wants(options.cliffs,1);
    const bool water=wants(options.water,2);
    const bool passage=wants(options.connectivity,3);
    const bool paved=wants(options.highways,4);
    Kind kind;
    if (hill && water && clearance>=25) kind=Kind::Fall;
    else if (hill && passage && options.slopes && clearance>=25 && (paved || wants(options.trails,5)))
        kind=Kind::RoadRamp;
    else if (water && passage && clearance>=14) kind=Kind::WaterBridge;
    else return {};

    const auto library=Catalogue(rules);
    std::vector<const Template*> matches;
    for (const auto& t : library) {
        if (t.kind!=kind) continue;
        if (kind==Kind::Fall && t.junction->width>4+options.water/12) continue;
        if (kind==Kind::RoadRamp && std::ranges::none_of(t.sockets,[&](const auto& socket) {
            return socket.family==(paved ? Family::Highway : Family::Trail);
        })) continue;
        matches.push_back(&t);
    }
    if (matches.empty()) return {};
    const auto& t=*matches[salt%matches.size()];
    auto min=t.frames.front().offset,max=min;
    for (const auto& frame : t.frames) {
        min.x=std::min(min.x,frame.offset.x); max.x=std::max(max.x,frame.offset.x);
        min.y=std::min(min.y,frame.offset.y); max.y=std::max(max.y,frame.offset.y);
    }
    Point origin=center-Point{(min.x+max.x)/2,(min.y+max.y)/2};
    if (kind!=Kind::WaterBridge) {
        const auto down=Direction[CliffOutward(t.sockets.front().port)];
        origin=origin+Point{4*down.x,4*down.y};
    }
    SelectionSeat seat{kind,area};
    if (t.junction) seat.junction=BoundaryJunction{t.junction,origin,level};
    for (const auto& f : t.frames) seat.frames.emplace_back(origin+f.offset,Image(f,level));
    for (const auto& s : t.sockets) seat.sockets.push_back({At(s.port,origin),s.family,level+s.level});
    for (const auto& [at,z] : t.landings) seat.landings.emplace_back(at+origin,z+level);
    return seat;
}

std::optional<HeadFlank> FindHeadFlank(const MapDomain& map,const SelectionScene& scene,
    std::span<const SelectionScene::Mouth> mouths,CliffPort lip,int datum)
{
    const auto area=scene.components[map.Index(Across(lip).cell)];
    const auto along=GridStep(lip.facing);
    const auto out=CliffOutward(lip);
    std::optional<HeadFlank> result;
    int best=std::numeric_limits<int>::max();
    for (const auto& m : mouths) {
        if (m.datum!=datum || m.family!=Family::WaterCliff || m.port.facing!=(lip.facing^2) ||
            CliffOutward(m.port)!=out || scene.components[map.Index(Across(m.port).cell)]!=area) continue;
        const auto d=m.port.cell-lip.cell;
        const int reach=d.x*along.x+d.y*along.y,offset=std::abs(d.x*along.y-d.y*along.x);
        if (reach<=0 || offset>reach || reach+offset>=best) continue;
        std::optional<CliffPort> dry,shore;
        for (const auto& arm : mouths) {
            if (arm.anchor!=m.anchor || arm.datum!=datum || scene.components[map.Index(Across(arm.port).cell)]!=area) continue;
            if (arm.family==Family::Cliff && arm.port.facing==(out^2)) dry=arm.port;
            if (arm.family==Family::Shore && arm.port.facing==lip.facing && CliffOutward(arm.port)==out) shore=arm.port;
        }
        if (!dry || !shore) continue;
        best=reach+offset;
        result=HeadFlank{m.port,*dry,*shore};
    }
    return result;
}

std::vector<SelectionSeat> SelectionSeats(const MapDomain& map,const CliffRules& rules,
    const SelectionScene& scene,const SelectionOptions& options)
{
    if (scene.mouths.empty() && scene.wings.empty()) return {};
    // Project each real interface into its editable component. Intersect
    // the translated rays of every required socket. No native paving or
    // ground fill is performed while choosing a seat.
    struct Contact { std::size_t tip; int distance; };
    std::map<CliffPort,Contact> rays;
    for (std::size_t k=0;k<scene.mouths.size();++k) {
        const auto& end=scene.mouths[k];
        auto at=Across(end.port);
        for (int distance=0;map.Contains(at.cell) && scene.components[map.Index(at.cell)]>=0;++distance) {
            auto [it,added]=rays.emplace(at,Contact{k,distance});
            if (!added && distance<it->second.distance) it->second={k,distance};
            at.cell=at.cell+GridStep(end.port.facing);
        }
    }
    using Price=std::tuple<int,int,int,int,int>;
    std::vector<std::pair<Price,SelectionSeat>> choices;
    auto shapes=Catalogue(rules);
    // Each end may be a wall facing the missing wing, or a wing
    // facing the missing tread. Retained wings are already connected
    // outside the opening and do not count as exposed public sockets.
    struct End {
        CliffPort wing;
        int datum,area;
        const SelectionScene::WingEnd* retained=nullptr;
        const SelectionScene::WingEnd* partner=nullptr;
        int lanes=0;
    };
    std::vector<End> gradeEnds;
    for (const auto& m : scene.mouths) if (m.family==Family::Cliff) {
        const auto wing=Across(m.port);
        gradeEnds.push_back({wing,m.datum,scene.components[map.Index(wing.cell)]});
    }
    for (const auto& w : scene.wings) {
        // A player may have already laid the first tread, or one or
        // more complete columns beside the wing. Follow that grade to
        // its editable opening. All intervening frames must still match
        // the eventual native ramp, including their actual slopes.
        auto p=w.tread;
        const auto along=GridStep(w.wall.facing^2);
        End end{w.wall,w.datum,-1,&w};
        for (int k=0;k<MaximumRampRun && map.Contains(p);++k,p=p+along) {
            const auto index=map.Index(p);
            const int area=scene.components[index];
            if (area>=0) {
                end.area=area;
                break;
            }
            const auto& c=scene.cells[index];
            if (!c.slope || c.elevation<w.datum || c.elevation>=w.datum+4) break;
        }
        gradeEnds.push_back(end);
    }
    // A lone wing fixes the orientation and rise but not a width.
    // Translate the native opposite sockets into the same opening.
    // A real second wing, even in a tight cut, takes precedence.
    const auto ends=gradeEnds.size();
    for (std::size_t k=0;k<ends;++k) {
        const auto end=gradeEnds[k];
        // A second wing somewhere in this component need not be a
        // mate. Keep a provisional option for each free flank. The
        // real two-ended candidates claim their owners first below.
        if (!end.retained || end.area<0) continue;
        if (std::ranges::none_of(scene.mouths,[&](const auto& m){return m.anchor==end.retained->owner;})) continue;
        for (const auto& shape : rules.Ramps(CliffOutward(end.wing))) for (int side : {0,1}) {
            const auto from=shape.ports[side];
            if (!shape.lanes || from.facing!=end.wing.facing || from.side!=end.wing.side) continue;
            const auto other=At(shape.ports[side^1],end.wing.cell-from.cell);
            const auto out=Across(other).cell;
            if (map.Contains(out) && scene.components[map.Index(out)]==end.area)
                gradeEnds.push_back({other,end.datum,end.area,nullptr,end.retained,shape.lanes});
        }
    }
    const std::map<Point,MapCell> recovered(scene.fragments.begin(),scene.fragments.end());
    const auto cellAt=[&](Point p) -> const MapCell& {
        const auto it=recovered.find(p);
        return it==recovered.end() ? scene.cells[map.Index(p)] : it->second;
    };
    const auto beginsGrade=[](CliffPort p) {
        const auto partner=Across(p);
        return (CliffOutward(partner)+1)%4==partner.facing;
    };
    std::map<std::size_t,std::set<std::size_t>> opposites;
    for (const auto& a : gradeEnds) {
        if (!beginsGrade(a.wing) || a.datum+4>14) continue;
        const auto inlet=a.wing;
        const int area=a.area;
        auto inArea=[&](Point p) { return area>=0 && map.Contains(p) && scene.components[map.Index(p)]==area; };
        for (const auto& b : gradeEnds) {
            if (a.datum!=b.datum || beginsGrade(b.wing)) continue;
            const bool shared=area>=0 && area==b.area;
            if (!shared && (!a.retained || !b.retained || (area<0 && b.area<0))) continue;
            if ((a.partner && a.partner!=b.retained) || (b.partner && b.partner!=a.retained)) continue;
            const auto outlet=b.wing;
            const auto d=outlet.cell-inlet.cell;
            // Same maximum inter-wing run as the main ramp planner.
            if (std::abs(d.x)+std::abs(d.y)>MaximumRampRun) continue;
            const auto base=[&](Point p) {
                return map.Contains(p) ? cellAt(p).elevation-a.datum : MapDomain::Outside;
            };
            // A cleared tread bounded by both surviving walls still
            // has its relative bases. Distinguish this from a free
            // site where only the ends (not the profile) are known.
            const auto knownWing=[&](CliffPort port) {
                return std::ranges::all_of(rules.Wing(port).frames,[&](const auto& f) {
                    const auto p=port.cell+f.offset;
                    return base(p)==f.elevation && (inArea(p) || Matches(cellAt(p),f,a.datum));
                });
            };
            const auto value=[&](Point p) { return inArea(p) ? base(p) : MapDomain::Outside; };
            ClearedRamp opening;
            if (shared && knownWing(inlet) && knownWing(outlet)) {
                std::vector<JunctionSocket> approaches;
                for (const auto& m : scene.mouths) if (m.family==Family::Trail &&
                    (m.datum==a.datum || m.datum==a.datum+4) && inArea(Across(m.port).cell))
                    approaches.push_back({Across(m.port),m.family,m.datum-a.datum});
                opening=LocateClearedRamp(rules,inlet,outlet,value,approaches);
            }
            auto ramp=opening.footprint.empty() ? ConnectRampWings(rules,inlet,outlet,value) :
                RestoreRampTread(rules,inlet,outlet,opening.footprint,base);
            if (!ramp) continue;
            // Preserve both physical endpoints even if a protected cell
            // cuts the run. Such a pair cannot be replaced by two short
            // synthetic openings on either side of the obstacle.
            if (a.retained && b.retained) {
                opposites[a.retained->owner].insert(b.retained->owner);
                opposites[b.retained->owner].insert(a.retained->owner);
            }
            if (!shared) continue;
            // The low and high public mouths, not the direction
            // of the wall, determine a composite trail crossing.
            if (opening.trail) {
                TrailGradeSpace space;
                space.approach=[&](CliffPort p,int z) {return p==(*opening.trail)[z!=0];};
                space.landing=[&](Point p,int z) {
                    if (base(p)!=z) return false;
                    const auto i=map.Index(p);
                    return !scene.occupied[i] && scene.cells[i].overlay==255 && !scene.cells[i].slope;
                };
                TrailGradeReport report;
                ramp=SolveTrailGrade(rules,*ramp,space,report);
                if (!ramp) continue;
            }
            SelectionSeat seat{ramp->passage ? Kind::RoadRamp : Kind::Ramp,area};
            const auto mate=[&](CliffPort port,Family family,int z) {
                const auto target=rays.find(port);
                if (target==rays.end() || target->second.distance) return false;
                const auto& m=scene.mouths[target->second.tip];
                if (m.family!=family || m.datum!=z) return false;
                seat.sockets.push_back({port,family,z});
                seat.tips.push_back(target->second.tip);
                return true;
            };
            const auto bind=[&](const End& end) {
                if (end.retained) seat.wings.push_back(end.retained->owner);
                else if (end.partner) seat.sockets.push_back({end.wing,Family::Cliff,end.datum});
                else return mate(end.wing,Family::Cliff,end.datum);
                return true;
            };
            if (!bind(a) || !bind(b)) continue;
            if (ramp->passage && !std::ranges::all_of(ramp->passage->ports,[&](const auto& m) {
                return mate(m.seam,m.family,a.datum+m.elevation);
            })) continue;
            std::set<Point> body;
            bool low=false,high=false,valid=true,evidence=true;
            for (const auto& f : ramp->frames) {
                const auto p=f.offset;
                body.insert(p);
                if (inArea(p)) {
                    evidence&=base(p)==f.elevation;
                    seat.frames.emplace_back(p,Image(f,a.datum));
                } else if (!map.Contains(p) ||
                    !Matches(cellAt(p),f,a.datum)) valid=false;
            }
            // A retained wing specifies a real grade even on untouched
            // flat ground. Density controls only the choice of a new one.
            const bool drawn=a.retained || b.retained;
            if (!valid || seat.frames.empty() ||
                (!drawn && !evidence && (!options.slopes || !options.connectivity))) continue;
            // A tree or ore on the read-only shoulder must not block a
            // restored grade. Only the actual trail mouths require clear
            // landings. These were checked by the crossing solver above.
            for (const auto& f : ramp->frames) if (!f.wing) for (int side=0;side<4;++side) {
                const auto p=f.offset+Direction[side];
                if (body.contains(p)) continue;
                const auto [u,v]=RampEdge(f.elevation,f.slope,side);
                // Reserve the dry landing. Its level comes from the real
                // closed contour and is verified again before committing.
                if (u!=v || (u!=0 && u!=4) || (base(p)!=u && !(drawn && inArea(p)))) {
                    valid=false;
                    continue;
                }
                const auto& c=scene.cells[map.Index(p)];
                if (c.slope || (!rules.IsFlatGround(c.tile,c.subTile) &&
                    !rules.Surface(c.tile,c.subTile).BuildableGround()) ||
                    (!evidence && (scene.occupied[map.Index(p)] || c.overlay!=255))) valid=false;
                low|=u==0;
                high|=u==4;
                seat.landings.emplace_back(p,a.datum+u);
            }
            if (valid && low && high) {
                const int count=ramp->passage ? 4 : 2;
                const bool inferred=a.partner || b.partner;
                const int distance=inferred ? std::abs(a.lanes+b.lanes-CliffPortApproach) :
                    drawn ? static_cast<int>(seat.frames.size()) : 0;
                choices.emplace_back(Price{inferred ? 0 : -count,distance,-count,0,-int(evidence)},std::move(seat));
            }
        }
    }
    for (const auto& shape : shapes) {
        if (shape.sockets.empty() || shape.sockets.size()>scene.mouths.size()) continue;
        const auto& first=shape.sockets.front();
        for (const auto& [port,contact] : rays) {
            const auto& source=scene.mouths[contact.tip];
            if (first.port.facing!=port.facing || first.port.side!=port.side ||
                !Compatible(first.family,source.family)) continue;
            const Point origin=port.cell-first.port.cell;
            const int level=source.datum-first.level;
            if (level<0) continue;
            const int area=scene.components[map.Index(port.cell)];
            if (shape.kind==Kind::Stop) {
                if (contact.distance || scene.areas[area].size()!=shape.frames.size()) continue;
                // A short connector can have exactly the same footprint
                // as a cap. Do not close one mouth over the other one.
                if (std::ranges::any_of(scene.mouths,[&](const auto& m) {
                    return &m!=&source && m.family==source.family && m.datum==source.datum &&
                        scene.components[map.Index(Across(m.port).cell)]==area;
                })) continue;
            }
            const auto clear=[&](Point p) { return map.Contains(p) && scene.components[map.Index(p)]==area; };
            SelectionSeat seat{shape.kind,area};
            if (shape.junction) seat.junction=BoundaryJunction{shape.junction,origin,level};
            int directly=0,total=0,offset=0;
            for (const auto& socket : shape.sockets) {
                const auto at=At(socket.port,origin);
                const auto target=rays.find(at);
                if (target==rays.end() || !clear(at.cell)) break;
                const auto& reach=target->second;
                const auto& other=scene.mouths[reach.tip];
                if (other.datum!=level+socket.level || !Compatible(other.family,socket.family) ||
                    std::ranges::find(seat.tips,reach.tip)!=seat.tips.end()) break;
                // Only a rear cliff with common native art can serve a
                // water-cliff socket without material-specific evidence.
                if (other.family!=socket.family) {
                    if (other.piece>=scene.pieces.size()) break;
                    const auto& piece=scene.pieces[other.piece];
                    if (!piece.shape || piece.shape->family!=Family::Cliff || !scene.sharedWalls.contains(piece.tile)) break;
                }
                seat.sockets.push_back({at,socket.family,level+socket.level});
                seat.tips.push_back(reach.tip);
                directly+=!reach.distance;
                total+=reach.distance;
                offset=std::max(offset,reach.distance);
            }
            if (seat.sockets.size()!=shape.sockets.size() || (shape.directOnly && total)) continue;
            bool evidence=true;
            for (const auto& f : shape.frames) {
                const auto at=origin+f.offset;
                if (!clear(at) || level+f.elevation>14) break;
                evidence&=scene.cells[map.Index(at)].elevation==level+f.elevation;
                seat.frames.emplace_back(at,Image(f,level));
            }
            if (seat.frames.size()!=shape.frames.size()) continue;
            if (shape.kind==Kind::Ramp && !evidence && (!options.slopes || !options.connectivity)) continue;
            for (const auto& [delta,z] : shape.landings) {
                const auto p=origin+delta;
                if (!map.Contains(p)) break;
                const auto& ground=scene.cells[map.Index(p)];
                if (scene.occupied[map.Index(p)] || ground.overlay!=255 || ground.elevation!=level+z || ground.slope ||
                    (!rules.IsFlatGround(ground.tile,ground.subTile) && !rules.Surface(ground.tile,ground.subTile).BuildableGround())) break;
                seat.landings.emplace_back(p,level+z);
            }
            if (seat.landings.size()!=shape.landings.size()) continue;
            // A continuation cannot enter its own fixture. Lock its
            // mouth and its first real landing before allocating arms.
            bool valid=true;
            for (const auto& socket : seat.sockets) {
                const auto p=Across(socket.port).cell;
                if (std::ranges::any_of(seat.frames,[&](const auto& f){return f.first==p;})) valid=false;
            }
            if (!valid) continue;
            choices.emplace_back(Price{-int(seat.sockets.size()),total,-directly,offset,0},std::move(seat));
        }
    }
    // A transition has three different outgoing families. An ordinary
    // wet run continues its wall, but cannot terminate the two other
    // arms. In that case seat the complementary cap at the far socket
    // of the run and leave the near socket for ordinary rim matching.
    const auto starts=[](CliffPort p){return (CliffOutward(p)+1)%4==p.facing;};
    struct WetRun { std::optional<std::size_t> entry,exit; };
    for (std::size_t k=0;k<scene.mouths.size();++k) {
        const auto& wet=scene.mouths[k];
        if (wet.family!=Family::WaterCliff || wet.anchor<scene.pieces.size()) continue;
        const auto area=scene.components[map.Index(Across(wet.port).cell)];
        const auto free=[&](Point p){return map.Contains(p) && scene.components[map.Index(p)]==area;};
        std::map<Family,std::size_t> tips;
        const auto tangent=GridStep(wet.port.facing);
        std::map<std::size_t,WetRun> runs;
        bool paired=false;
        for (std::size_t j=0;j<scene.mouths.size();++j) {
            const auto& other=scene.mouths[j];
            if (other.datum!=wet.datum || !free(Across(other.port).cell)) continue;
            if (other.anchor==wet.anchor) {
                tips.emplace(other.family,j);
                continue;
            }
            if (other.family!=Family::WaterCliff) continue;
            const bool entry=starts(other.port)!=starts(wet.port);
            if (other.anchor<scene.pieces.size()) {
                auto& run=runs[other.anchor];
                (entry ? run.entry : run.exit)=j;
            } else if (entry) {
                // Do not consume a bridge head or a detached wet wall
                // as the missing shore end of another fixture.
                const auto delta=other.port.cell-wet.port.cell;
                const auto back=GridStep(other.port.facing);
                if (delta.x*tangent.x+delta.y*tangent.y>=0 &&
                    delta.x*back.x+delta.y*back.y<=0 &&
                    std::ranges::any_of(scene.mouths,[&](const Mouth& m){
                        return m.anchor==other.anchor && m.family==Family::Shore && m.datum==wet.datum;
                    })) paired=true;
            }
        }
        if (paired || tips.size()!=3 || !tips.contains(Family::Cliff) || !tips.contains(Family::Shore)) continue;
        int farthest=-1;
        for (const auto& [owner,run] : runs) {
            if (!run.entry || !run.exit) continue;
            const auto near=scene.mouths[*run.entry].port;
            const auto delta=near.cell-wet.port.cell;
            const auto back=GridStep(near.facing);
            const int forward=delta.x*tangent.x+delta.y*tangent.y;
            if (forward<0 || delta.x*back.x+delta.y*back.y>0 || forward<=farthest) continue;
            tips[Family::WaterCliff]=*run.exit;
            farthest=forward;
        }
        auto tip=scene.mouths[tips.at(Family::WaterCliff)].port;
        // Where a known abutment lies between the two caps, continue
        // from its other lip. Expose the new sockets for collective
        // matching: none is a direct splice across the head or deck.
        int flankDistance=0;
        if (farthest<0) for (const auto& crossing : scene.crossings) {
            const auto& span=crossing.span;
            if (span.Floor()!=wet.datum || !span.WetHead(0) || !span.WetHead(span.Length())) continue;
            for (int side : {0,1}) {
                const auto wall=BridgeSpan::HeadWall({side ? span.last : span.first,(span.AlongX() ? 1 : 2)^(side*2)});
                const std::array lips{PortAtEdge(wall.front(),true),PortAtEdge(wall.back(),false)};
                for (int i : {0,1}) {
                    if (!free(Across(lips[i]).cell) || !free(Across(lips[1-i]).cell)) continue;
                    const auto anchor=FindHeadFlank(map,scene,scene.mouths,lips[i],wet.datum);
                    if (!anchor || anchor->wet!=wet.port) continue;
                    const auto d=lips[i].cell-wet.port.cell;
                    const auto length=d.x*tangent.x+d.y*tangent.y;
                    if (flankDistance && length>=flankDistance) continue;
                    flankDistance=length;
                    tip=lips[1-i];
                }
            }
        }
        const auto step=GridStep(tip.facing);
        int span=flankDistance ? flankDistance : 1;
        if (farthest<0 && !flankDistance) {
            int reach=0;
            for (auto p=tip.cell+step;free(p);p=p+step) ++reach;
            span=std::min(2*MaximumBoundaryDirectionLength+1,reach/2);
            if (span<2*CliffPortApproach+1) continue;
        }
        auto mate=Across(tip);
        mate.cell=tip.cell+Point{span*step.x,span*step.y};
        for (const auto& shape : rules.Transitions()) {
            const auto end=std::ranges::find(shape.sockets,Family::WaterCliff,&JunctionSocket::family);
            if (end==shape.sockets.end() || end->port.facing!=mate.facing || end->port.side!=mate.side) continue;
            const auto origin=mate.cell-end->port.cell;
            SelectionSeat seat{Kind::Transition,area};
            seat.junction=BoundaryJunction{&shape,origin,wet.datum};
            seat.pairedTransition=true;
            for (const auto& socket : shape.sockets) {
                const auto id=tips.at(socket.family);
                const auto& src=scene.mouths[id];
                const auto dest=At(socket.port,origin);
                if (starts(src.port)==starts(dest) || (Across(dest)!=src.port && !free(Across(dest).cell))) break;
                seat.sockets.push_back({dest,socket.family,wet.datum+socket.level});
                seat.tips.push_back(id);
            }
            if (seat.tips.size()!=shape.sockets.size()) continue;
            if (flankDistance) seat.tips.clear();
            for (const auto& f : shape.frames) {
                if (!free(origin+f.offset) || wet.datum+f.elevation>14) break;
                seat.frames.emplace_back(origin+f.offset,Image(f,wet.datum));
            }
            if (seat.frames.size()==shape.frames.size())
                choices.emplace_back(Price{-3,3*span,0,span,0},std::move(seat));
        }
    }
    // On a curved approach the distant tangent need not hit the
    // intersection. Locate junctions in the common free component and
    // assign each socket a distinct incident arm. Minimise lateral
    // displacement at both ends, using the actual incoming road width.
    std::map<std::pair<int,int>,std::vector<std::size_t>> roads;
    for (std::size_t k=0;k<scene.mouths.size();++k) {
        const auto& tip=scene.mouths[k];
        if (!CliffRules::Material(tip.family)) continue;
        roads[{scene.components[map.Index(Across(tip.port).cell)],tip.datum}].push_back(k);
    }
    for (const auto& [region,tips] : roads) {
        if (tips.size()<3 || scene.roadNetworks.contains(region)) continue;
        const auto [area,level]=region;
        const auto free=[&](Point p) {
            return map.Contains(p) && scene.components[map.Index(p)]==area && scene.cells[map.Index(p)].elevation==level;
        };
        std::map<std::vector<std::size_t>,std::pair<Price,SelectionSeat>> best;
        for (const auto& shape : shapes) {
            if (shape.kind!=Kind::Crossing || tips.size()<shape.sockets.size()) continue;
            if (std::ranges::any_of(shape.sockets,[&](const auto& s){
                return std::ranges::none_of(tips,[&](auto t){return scene.mouths[t].family==s.family;});
            })) continue;
            for (auto anchor : scene.areas[area]) {
                const auto origin=anchor-shape.frames.front().offset;
                if (!std::ranges::all_of(shape.frames,[&](const auto& f){return free(origin+f.offset);})) continue;
                SelectionSeat seat{Kind::Crossing,area};
                int direct=0,total=0,longest=0;
                for (const auto& socket : shape.sockets) {
                    const auto port=At(socket.port,origin);
                    const auto out=GridStep(port.facing);
                    const auto next=Across(port).cell;
                    const auto row=rules.CrossSection(socket.family,out);
                    const bool clear=std::ranges::all_of(row,[&](Point d){return free(next+d);});
                    // The guaranteed row can narrow to one cell at
                    // a bend. For a straight approach count both edges
                    // of the actual junction face when judging space.
                    std::vector<Point> edge;
                    for (const auto& f : shape.frames) {
                        const auto delta=f.offset-socket.port.cell;
                        if (!delta.x && !delta.y) edge.push_back(delta);
                        else if (delta.x*out.x+delta.y*out.y==0 &&
                            std::abs(delta.x)+std::abs(delta.y)==1) edge.push_back(delta);
                    }
                    int cost=std::numeric_limits<int>::max();
                    std::size_t pick=scene.mouths.size();
                    for (auto k : tips) {
                        const auto& end=scene.mouths[k];
                        if (end.family!=socket.family || std::ranges::find(seat.tips,k)!=seat.tips.end()) continue;
                        if (Across(end.port)==port) { cost=0; pick=k; break; }
                        if (!clear) continue;
                        const auto approach=GridStep(end.port.facing);
                        const auto d=end.port.cell-port.cell;
                        const int forward=d.x*out.x+d.y*out.y,backward=-d.x*approach.x-d.y*approach.y;
                        if (forward<2 || backward<1) continue;
                        const int bend=std::abs(d.x*out.y-d.y*out.x);
                        const int drift=std::abs(d.x*approach.y-d.y*approach.x);
                        if (bend>forward || drift>backward+1) continue;
                        // A road that must bend immediately at a narrow
                        // mouth often loses its second native shoulder.
                        // Prefer a clear approach up to its first turn.
                        int pinch=0;
                        const auto legs=GridLegLengths(port.cell,out,end.port.cell,Point{}-approach);
                        const int run=legs ? legs->first : forward;
                        for (int r=1;r<std::min(run,forward);++r) {
                            const auto at=port.cell+Point{r*out.x,r*out.y};
                            for (auto q : edge) if (!free(at+q)) ++pinch;
                        }
                        const int price=std::abs(d.x)+std::abs(d.y)+3*bend+drift+pinch*8;
                        if (price<cost) { cost=price; pick=k; }
                    }
                    if (pick==scene.mouths.size()) break;
                    seat.tips.push_back(pick);
                    seat.sockets.push_back({port,socket.family,level});
                    direct+=!cost;
                    total+=cost;
                    longest=std::max(longest,cost);
                }
                if (seat.tips.size()!=shape.sockets.size()) continue;
                const auto rank=Price{-int(seat.tips.size()),total,-direct,longest,0};
                auto key=seat.tips;
                std::ranges::sort(key);
                const auto found=best.find(key);
                if (found!=best.end() && found->second.first<=rank) continue;
                for (const auto& f : shape.frames) seat.frames.emplace_back(origin+f.offset,Image(f,level));
                best.insert_or_assign(std::move(key),std::pair{rank,std::move(seat)});
            }
        }
        for (auto& [tipsKey,candidate] : best) choices.push_back(std::move(candidate));
    }
    std::ranges::stable_sort(choices,{},[](const auto& candidate){return candidate.first;});
    std::vector<SelectionSeat> seats;
    std::vector<bool> used(scene.mouths.size());
    std::set<std::size_t> flanks;
    std::set<Point> taken;
    for (auto& [price,seat] : choices) {
        if (seat.wings.size()==1 && seat.tips.empty() &&
            std::ranges::any_of(opposites[seat.wings.front()],[&](auto id){return !flanks.contains(id);})) continue;
        if (std::ranges::any_of(seat.tips,[&](auto i){return used[i];}) ||
            std::ranges::any_of(seat.wings,[&](auto id){return flanks.contains(id);}) ||
            std::ranges::any_of(seat.landings,[&](const auto& p){return taken.contains(p.first);}) ||
            std::ranges::any_of(seat.frames,[&](const auto& f){return taken.contains(f.first);})) continue;
        for (auto i : seat.tips) used[i]=true;
        flanks.insert(seat.wings.begin(),seat.wings.end());
        for (const auto& [p,c] : seat.frames) taken.insert(p);
        for (const auto& [p,z] : seat.landings) taken.insert(p);
        seats.push_back(std::move(seat));
    }
    return seats;
}
}
