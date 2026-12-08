#include "pch.h"
#include "MapGen.h"
#include "MapGenTiming.h"
#include "MapGenLandformOutline.h"
#include "MapGenPathStyle.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <initializer_list>
#include <limits>
#include <map>
#include <set>
#include <tuple>
#include <utility>
#include <vector>

namespace
{
    using namespace MapGenConnections;

    enum class IslandSide { East, South, West, North, None };

    int IslandRampSlope(IslandSide side)
    {
        switch (side) {
        case IslandSide::East: return 3;
        case IslandSide::South: return 4;
        case IslandSide::West: return 1;
        case IslandSide::North: return 2;
        default: return 0;
        }
    }

    constexpr Kind C = Kind::Cliff, W = Kind::WaterCliff, S = Kind::Shore, R = Kind::Ramp;

    struct IslandPiece { int x, y; Kind kind; int slot; };
    struct IslandRecipe {
        IslandSide rampSide;
        std::initializer_list<IslandPiece> pieces;
        std::initializer_list<const char*> floor;
        std::initializer_list<int> growthSections;
        int treadLanes;
    };

#include "MapGenIslandPlans.inl"

    struct IslandPlan {
        IslandSide shelfSide = IslandSide::None;
        XY center{};
        TerrainCells::Entries edits;
        std::vector<XY> waterRoom;
        int land = 0;
        bool narrowShore = false;
        bool hasClearing = false;
        bool contoursWithinLimit = true;
    };

    struct IslandArt {
        int cliff, waterCliff, shore, ramp, water, tread;

        int Tile(Kind kind, int slot) const {
            const int base = kind == C ? cliff : kind == W ? waterCliff : kind == S ? shore : ramp;
            return base < 0 ? -1 : base + slot - 1;
        }
    };

    Snapshot OpenIslandCanvas(const Snapshot& catalogue, int water, int width, int height)
    {
        Snapshot scene = catalogue;
        TerrainCells::Entries cells;
        constexpr int margin = 3;
        cells.reserve(static_cast<size_t>(width + 2 * margin) * (height + 2 * margin));
        for (int x = -margin; x < width + margin; ++x)
            for (int y = -margin; y < height + margin; ++y)
                cells.push_back({{x, y}, {water}});
        scene.cells.Assign(std::move(cells));
        scene.baseLevel = 0;
        scene.mapWidth = scene.mapHeight = 0;
        scene.foundations.clear();
        scene.bridgeRepairHuts.clear();
        scene.terrainObjects.reset();
        return scene;
    }

    bool LayIslandPiece(Snapshot& scene, int water, const Placement& piece)
    {
        const auto shape = scene.shapes.find(piece.tile);
        if (shape == scene.shapes.end() || shape->second.frames.empty()) return false;
        for (const auto& frame : shape->second.frames) {
            const auto cell = scene.cells.find({piece.x + frame.x, piece.y + frame.y});
            if (cell == scene.cells.end() || cell->second.tile != water || cell->second.level || frame.z > 4)
                return false;
            cell->second = {piece.tile, frame.sub, frame.z, frame.ramp};
        }
        return true;
    }

    bool LayIslandPiece(Snapshot& scene, const IslandArt& art, const IslandPiece& piece)
    {
        return LayIslandPiece(scene, art.water, {piece.x,piece.y,art.Tile(piece.kind,piece.slot)});
    }

    bool HasIslandRampAccess(const Snapshot& scene)
    {
        std::set<XY> examined;
        for (const auto& entry : scene.cells) {
            const auto& cell = entry.second;
            if (cell.level != 4 || scene.shapes.count(cell.tile) || examined.count(entry.first)) continue;
            const auto route = LandRouteParents(scene, entry.first);
            int upper = 0;
            bool beach = false, ramp = false;
            for (const auto& at : route) {
                examined.insert(at.first);
                const auto& ground = scene.cells.at(at.first);
                const auto shape = scene.shapes.find(ground.tile);
                upper += ground.level == 4 && shape == scene.shapes.end();
                if (shape == scene.shapes.end()) continue;
                ramp |= shape->second.kind == R;
                // The route finder excludes the wet frames of shore art.
                beach |= shape->second.kind == S && !ground.level;
            }
            if (upper >= 80 && ramp && beach) return true;
        }
        return false;
    }

    bool IslandRampContoursFit(const Snapshot& scene, const Audit& proof)
    {
        const auto runs=CliffDirectionRuns(scene,proof);
        return std::none_of(runs.begin(),runs.end(),[&](const NativeDirectionRun& run) {
            return std::any_of(run.steps.begin(),run.steps.end(),[&](const NativeDirectionStep& step) {
                return scene.shapes.at(step.piece.tile).kind==Kind::Ramp;
            });
        });
    }

    IslandPlan FinishIslandPlan(const Snapshot& scene, const IslandArt& art, IslandSide rampSide, const Audit& proof,
                                int waterMargin = 1)
    {
        IslandPlan plan;
        if (proof.HardErrors() || (rampSide != IslandSide::None
            && (!NativeCliffRampsSpaced(scene,proof,scene.baseLevel,MapGenControls::MinAdjacentCliffRampSpacing)
                || !HasIslandRampAccess(scene)))) return plan;
        int left = 100, top = 100, right = -100, bottom = -100;
        std::set<XY> waterRoom;
        for (const auto& entry : scene.cells) {
            const auto& cell = entry.second;
            if (cell.tile == art.water && !cell.level) continue;
            const auto& at = entry.first;
            if (ExposedGroundTouchesWater(scene, at, cell)) return {};
            const auto shape = scene.shapes.find(cell.tile);
            if (shape == scene.shapes.end()) {
                ++plan.land;
                if (!plan.hasClearing && !cell.tile && !cell.level) {
                    const auto clear = [&](int dx,int dy) {
                        const auto next = scene.cells.find({at.first+dx,at.second+dy});
                        return next != scene.cells.end() && !next->second.tile && !next->second.level;
                    };
                    plan.hasClearing = clear(1,0) && clear(0,1) && clear(1,1);
                }
            }
            else if (shape->second.kind == S) {
                const auto& shore = shape->second;
                plan.narrowShore |= shore.width == 1 || shore.height == 1;
                plan.land += std::any_of(shore.frames.begin(), shore.frames.end(),
                    [&](const Frame& f) { return f.sub == cell.sub && f.terrain == 14; });
            }
            plan.edits.push_back(entry);
            left = (std::min)(left, at.first);
            right = (std::max)(right, at.first);
            top = (std::min)(top, at.second);
            bottom = (std::max)(bottom, at.second);
            // The collar separates shores and leaves a four-connected
            // route around the island, with more room for larger islands.
            for (int dy = -waterMargin; dy <= waterMargin; ++dy)
                for (int dx = -waterMargin; dx <= waterMargin; ++dx)
                    waterRoom.emplace(at.first + dx, at.second + dy);
        }
        plan.center = {(left + right) / 2, (top + bottom) / 2};
        // A base recipe may grow into a legal ring. Check the actual
        // shoreline and the ramp together with its attached cliff walls
        // before the finished variant reserves landings and coast.
        if(art.water>0)
            plan.contoursWithinLimit=WaterShoreDirectionRuns(scene,proof,false).empty();
        if (plan.contoursWithinLimit && rampSide!=IslandSide::None)
            plan.contoursWithinLimit=IslandRampContoursFit(scene,proof);
        plan.waterRoom.assign(waterRoom.begin(), waterRoom.end());
        const auto radius = [&](XY at) {
            return (std::max)(std::abs(at.first - plan.center.first), std::abs(at.second - plan.center.second));
        };
        std::stable_sort(plan.waterRoom.begin(), plan.waterRoom.end(), [&](XY a, XY b) { return radius(a) > radius(b); });
        return plan;
    }

    // Recipe extensions copy the material at the seam. A larger island
    // can acquire a real interior even when the seed was entirely beach.
    // Establish the native beach collar before proving the new ring, so
    // the remaining flat floor is available to the existing content pass.
    void SetIslandInterior(Snapshot& scene)
    {
        const auto beach = ShoreBeachCells(scene);
        for (auto& [at,cell] : scene.cells) {
            if (cell.tile != scene.beachTile || cell.level || beach.count(at)) continue;
            cell.tile = 0;
            cell.sand = false;
        }
    }

    bool HasAllowedShoreOutline(const Snapshot& scene, const IslandPlan& plan, const Audit& proof)
    {
        std::set<XY> dry;
        for (const auto& [at, cell] : plan.edits) {
            if (IsDryIslandCell(scene,cell)) dry.insert(at);
        }
        if (dry.empty()) return false;

        // Wet shore frames and diagonal contacts can leave separate dry
        // pieces inside one native shoreline recipe.
        const auto first = *dry.begin();
        dry.erase(dry.begin());
        std::vector<XY> island{first};
        XY low = first, high = first;
        for (size_t i = 0; i < island.size(); ++i) {
            const auto [x,y] = island[i];
            low = {(std::min)(low.first,x),(std::min)(low.second,y)};
            high = {(std::max)(high.first,x),(std::max)(high.second,y)};
            for (const auto at : {XY{x+1,y},XY{x-1,y},XY{x,y+1},XY{x,y-1}})
                if (dry.erase(at)) island.push_back(at);
        }
        if (!dry.empty()) return false;
        const int width = high.first-low.first+1, height = high.second-low.second+1;
        // One decorative bump must not turn an otherwise rectangular
        // silhouette into a passing island. Allow at most one uncovered
        // cell per sixteen in the two-rectangle approximation.
        if (island.size() < static_cast<size_t>(width*height))
            return island.size() < 12 || !MapGenLandformOutline::FitsTwoRectangles(
                island,low.first,low.second,width,height,static_cast<int>(island.size()/16));
        if (width != 2 || height != 2) return false;

        // Keep the smallest native island: four corners meeting directly,
        // without a straight shore tile between them.
        int corners = 0;
        for (const auto& piece : proof.pieces) {
            const auto& shape = scene.shapes.at(piece.tile);
            if (shape.kind != S) continue;
            const int slot = shape.slot;
            if (!piece.complete || slot < 7 || slot > 32 || (slot % 8 != 7 && slot % 8 != 0)) return false;
            ++corners;
        }
        return corners == 4;
    }

    bool LeavesOpenWater(const Snapshot& scene)
    {
        const auto components = LabelWaterSurface(scene,0);
        // The recipe has an uninterrupted water collar. A second component
        // here would strand part of the original lake inside the island.
        return std::none_of(components.begin(),components.end(),[](int component) { return component > 1; });
    }

    Snapshot LayIslandRecipe(const Snapshot& catalogue, const IslandArt& art, const IslandRecipe& recipe)
    {
        const int width = static_cast<int>(std::strlen(*recipe.floor.begin()));
        const int height = static_cast<int>(recipe.floor.size());
        auto scene = OpenIslandCanvas(catalogue, art.water, width, height);
        for (const auto& piece : recipe.pieces)
            if (!LayIslandPiece(scene, art, piece)) return {};
        const int slope = IslandRampSlope(recipe.rampSide);
        int y = 0;
        for (const char* row : recipe.floor) {
            for (int x = 0; row[x]; ++x) {
                if (row[x] == '.') continue;
                auto& cell = scene.cells.at({x, y});
                if (cell.tile != art.water) return {};
                const char ground = row[x];
                if (ground >= '0' && ground <= '3') {
                    if (!slope || art.tread < 0) return {};
                    cell = {art.tread+slope-1,0,ground-'0',slope};
                } else {
                    cell = {ground == 'b' ? scene.beachTile : 0,0,ground == 'H' ? 4 : 0,0,false,ground == 'b'};
                }
            }
            ++y;
        }
        return scene;
    }

    struct IslandSlice {
        bool alongX;
        int cut, added;
        int slope = 0;
        XY rampOrigin{};
        int treadLanes = 0;
        int mouths = 2;

        int Station(XY at) const { return alongX ? at.first : at.second; }
        int Lane(XY at) const { return alongX ? at.second : at.first; }
        XY At(int station, int lane) const { return alongX ? XY{station,lane} : XY{lane,station}; }
    };

    // Extend the contour at a cross-section. All native images stay whole.
    // If a corner straddles the section, retain its perpendicular mate and
    // add the straight continuations before checking any candidate floor.
    Snapshot ExtendIslandSection(const Snapshot& source, const IslandArt& art, const Audit& audit,
                                 const IslandSlice& section)
    {
        const int forward = section.alongX ? 1 : 2;
        const auto station = [&](int x, int y) { return section.Station({x,y}); };
        const auto shifted = [&](XY at, int cells) {
            return section.At(section.Station(at)+cells,section.Lane(at));
        };
        constexpr int dx[] = {0,1,0,-1}, dy[] = {-1,0,1,0};
        using Key = std::tuple<int,int,int,int,Domain>;
        const auto key = [](const Port& p) { return Key{p.x,p.y,p.dir,p.side,p.domain}; };
        struct End { Port port; size_t owner; };
        struct Image { Placement placement; int advance; };
        std::map<Key,End> ends;
        std::map<XY,size_t> owners;
        std::vector<Image> images;
        for (const auto& p : audit.pieces) {
            const auto& shape = source.shapes.at(p.tile);
            if (shape.kind == Kind::Water) continue;
            if (!p.complete) return {};
            int min = section.cut, max = section.cut-1;
            for (const auto& f : shape.frames) {
                const int at = station(p.x+f.x,p.y+f.y);
                min = (std::min)(min,at);
                max = (std::max)(max,at);
                owners.emplace(XY{p.x+f.x,p.y+f.y},images.size());
            }
            int move = station(p.x,p.y) >= section.cut ? section.added : 0;
            if (min < section.cut && max >= section.cut) {
                if (shape.kind == Kind::Ramp) return {};
                int pinned = -1;
                for (const auto& port : shape.ports) if (port.dir%2 != forward%2) {
                    const int side = station(p.x+port.x,p.y+port.y) >= section.cut ? section.added : 0;
                    if (pinned >= 0 && side != pinned) return {};
                    pinned = side;
                }
                if (pinned >= 0) move = pinned;
            }
            for (auto port : shape.ports) {
                port.x += p.x;
                port.y += p.y;
                ends.emplace(key(port),End{port,images.size()});
            }
            images.push_back({p,move});
        }

        const auto artOf = [&](size_t id) -> const Shape& { return source.shapes.at(images[id].placement.tile); };
        const auto oldRamp = NativeCliffRamp(art.ramp,art.tread,section.slope,section.treadLanes);
        const auto openingPart = [&](const Placement& p) {
            return std::any_of(oldRamp.flanks.begin(),oldRamp.flanks.end(),[&](const Placement& flank) {
                return p.x == section.rampOrigin.first+flank.x && p.y == section.rampOrigin.second+flank.y
                    && p.tile == flank.tile;
            });
        };
        int openingParts = 0;
        std::vector<Placement> placements;
        for (const auto& image : images) {
            auto p = image.placement;
            if (openingPart(p)) { ++openingParts; continue; }
            std::tie(p.x,p.y) = shifted({p.x,p.y},image.advance);
            placements.push_back(p);
        }
        if (openingParts != static_cast<int>(oldRamp.flanks.size())) return {};

        const auto straight = [&](const Port& from, int count, Kind kind) {
            if (count < 0) return false;
            if (!count) return true;
            for (const auto& item : source.shapes) {
                const auto& shape = item.second;
                if (shape.kind != kind || shape.ports.size() != 2 || shape.frames.empty()) continue;
                for (int input : {0,1}) {
                    const auto& in = shape.ports[input];
                    const auto& out = shape.ports[input^1];
                    if (in.dir != (forward^2) || out.dir != forward || in.x != out.x || in.y != out.y
                        || in.side != from.side || out.side != from.side
                        || in.domain != from.domain || out.domain != from.domain) continue;
                    // Each copy occupies one station along the extended wall.
                    const int column = station(in.x,in.y);
                    if (std::any_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& f) {
                        return station(f.x,f.y) != column;
                    })) continue;
                    for (int step = 1; step <= count; ++step) {
                        const auto at = shifted({from.x-in.x,from.y-in.y},step);
                        placements.push_back({at.first,at.second,shape.tile});
                    }
                    return true;
                }
            }
            return false;
        };
        for (const auto& item : ends) {
            const auto& end = item.second;
            const auto p = end.port;
            const int advance = images[end.owner].advance;
            const XY peer{p.x+dx[p.dir],p.y+dy[p.dir]};
            const auto other = ends.find({peer.first,peer.second,p.dir^2,p.side,p.domain});
            if (other != ends.end()) {
                const size_t id = other->second.owner;
                const int distance = images[id].advance-advance;
                if (!distance) continue;
                if (p.dir%2 != forward%2) return {};
                if (p.dir != forward || (openingPart(images[end.owner].placement) && openingPart(images[id].placement))) continue;
                auto begin = p;
                std::tie(begin.x,begin.y) = shifted({p.x,p.y},advance);
                const bool wet = p.domain == Domain::Cliff && (CliffMaterial(artOf(end.owner),p) == 2
                    || CliffMaterial(artOf(id),other->second.port) == 2);
                if (!straight(begin,distance,p.domain == Domain::Shore ? S : wet ? W : C)) return {};
                continue;
            }
            if (p.domain != Domain::Shore) continue;
            const auto back = owners.find(peer);
            if (back == owners.end() || !ShoreCanEndAtBack(artOf(back->second),images[back->second].placement,p)) continue;
            const int neighbor = images[back->second].advance;
            if (neighbor == advance) continue;
            if (p.dir%2 != forward%2) return {};
            const bool forwardShore = p.dir == forward;
            const auto start = forwardShore ? shifted({p.x,p.y},advance) : shifted(peer,neighbor);
            if (!straight({start.first,start.second,forward,p.side,0,Domain::Shore},
                forwardShore ? neighbor-advance : advance-neighbor,S)) return {};
        }

        TerrainCells::Entries tread;
        if (section.slope) {
            const int count = section.mouths;
            // A single widened opening carries the new columns as tread.
            // A longer section with several openings also needs wall
            // between the flanks of neighbouring ramps.
            const int lanes = count == 1 ? section.treadLanes+section.added : 2;
            const auto kit = NativeCliffRamp(art.ramp,art.tread,section.slope,lanes);
            const int span = section.added+section.treadLanes-lanes;
            const int flankWidth = lanes+6;
            if (count > 1 && span/(count-1) <= flankWidth) return {};
            for (int i = 0; i < count; ++i) {
                const int offset = count > 1 ? i*span/(count-1) : 0;
                const auto origin = shifted(section.rampOrigin,offset);
                bool joined = i+1 == count;
                for (auto p : kit.flanks) {
                    p.x += origin.first;
                    p.y += origin.second;
                    placements.push_back(p);
                    if (i+1 == count) continue;
                    for (auto port : source.shapes.at(p.tile).ports) if (port.dir == forward) {
                        port.x += p.x;
                        port.y += p.y;
                        const int separation = (i+1)*span/(count-1)-offset-flankWidth;
                        joined = straight(port,separation,C);
                    }
                }
                if (!joined) return {};
                for (const auto& f : kit.tread)
                    tread.push_back({{origin.first+f.x,origin.second+f.y},{kit.treadTile,0,f.z,f.ramp}});
            }
        }

        int width = 0, height = 0;
        for (const auto& entry : source.cells) {
            width = (std::max)(width,entry.first.first+1);
            height = (std::max)(height,entry.first.second+1);
        }
        auto draft = OpenIslandCanvas(source,art.water,width+(section.alongX ? section.added : 0),
            height+(section.alongX ? 0 : section.added));
        for (const auto& p : placements)
            if (!LayIslandPiece(draft,art.water,p)) return {};
        const auto fill = [&](XY at,const Cell& cell) {
            const auto found = draft.cells.find(at);
            if (found != draft.cells.end() && found->second.tile == art.water) found->second = cell;
        };
        for (const auto& entry : tread) fill(entry.first,entry.second);
        for (const auto& entry : source.cells) if (!source.shapes.count(entry.second.tile))
            fill(shifted(entry.first,section.Station(entry.first) >= section.cut ? section.added : 0),entry.second);

        const auto surface = [&](const Cell& cell) {
            const auto shape = source.shapes.find(cell.tile);
            if (shape == source.shapes.end() || shape->second.kind == Kind::Water) return cell;
            const auto& frames = shape->second.frames;
            const auto frame = std::find_if(frames.begin(),frames.end(),[&](const Frame& f) { return f.sub == cell.sub; });
            if (frame == frames.end() || !IsDryIslandCell(source,cell)) return Cell{art.water};
            return Cell{frame->terrain == 14 ? source.beachTile : 0,0,cell.level,cell.ramp,false,frame->terrain == 14};
        };
        for (int lane = 0; lane < (section.alongX ? height : width); ++lane) {
            const auto& a = source.cells.at(section.At(section.cut-1,lane));
            const auto& b = source.cells.at(section.At(section.cut,lane));
            const auto one = surface(a), two = surface(b);
            const bool aNative = source.shapes.count(a.tile) && a.tile != art.water;
            const bool bNative = source.shapes.count(b.tile) && b.tile != art.water;
            const bool alike = std::tie(one.tile,one.level,one.ramp) == std::tie(two.tile,two.level,two.ramp);
            const Cell ground = alike || !aNative ? one : two;
            if ((!alike && aNative == bNative) || ground.ramp || ground.tile == art.water) continue;
            for (int step = 0; step < section.added; ++step) fill(section.At(section.cut+step,lane),ground);
        }
        if (section.slope) {
            // Sparse flank artwork leaves flat cells in the interior of
            // each aperture. Preserve the appropriate crest and low apron.
            const int origin = section.Lane(section.rampOrigin);
            for (int step = 0; step < section.added; ++step) {
                const auto put = [&](int row, Cell cell) { fill(section.At(section.cut+step,origin+row),cell); };
                if (section.slope >= 3) {
                    put(0,{0,0,4});
                    put(3,{source.beachTile,0,0,0,false,true});
                } else {
                    put(0,{source.beachTile,0,0,0,false,true});
                    put(1,{source.beachTile,0,0,0,false,true});
                    put(3,{0,0,4});
                }
            }
        }
        return draft;
    }

    Snapshot LayShoreIslandBase(const Snapshot& catalogue, const IslandArt& art, int width, int height)
    {
        auto scene = OpenIslandCanvas(catalogue, art.water, width, height);
        const IslandPiece corners[] = {{0, 0, S, 23}, {width - 2, 0, S, 15},
            {0, height - 2, S, 31}, {width - 2, height - 2, S, 7}};
        for (const auto& piece : corners)
            if (!LayIslandPiece(scene, art, piece)) return {};
        for (int x = 2; x < width - 2;) {
            const bool narrow = width - 2 - x == 1;
            if (!LayIslandPiece(scene, art, {x, 0, S, narrow ? 20 : 17})
                || !LayIslandPiece(scene, art, {x, height - 2, S, narrow ? 4 : 1})) return {};
            x += narrow ? 1 : 2;
        }
        for (int y = 2; y < height - 2;) {
            const bool narrow = height - 2 - y == 1;
            if (!LayIslandPiece(scene, art, {0, y, S, narrow ? 28 : 25})
                || !LayIslandPiece(scene, art, {width - 2, y, S, narrow ? 12 : 9})) return {};
            y += narrow ? 1 : 2;
        }
        for (int y = 2; y < height - 2; ++y)
            for (int x = 2; x < width - 2; ++x) {
                const bool beach = x == 2 || x == width-3 || y == 2 || y == height-3;
                scene.cells.at({x, y}) = {beach ? scene.beachTile : 0, 0, 0, 0, false, beach};
            }
        return scene;
    }

    struct ShoreSide {
        int straight, narrow, out, in;
        XY tangent;
    };
    constexpr ShoreSide IslandShelfSides[] = {
        {9, 12, 14, 13, {0, 1}}, {1, 4, 5, 6, {1, 0}},
        {25, 28, 30, 29, {0, 1}}, {17, 20, 21, 22, {1, 0}}
    };

    // A pair of offset shores can replace a straight run of the same length.
    // The original end ports stay in place while the middle beach moves out
    // by one cell. None of the upper cliff or ramp tiles take part in this edit.
    Snapshot ExtendIslandShelf(const Snapshot& scene, const IslandArt& art, const Audit& proof, unsigned direction,
                               int depth = 1)
    {
        const auto& side = IslandShelfSides[direction];
        const auto isStraight = [&](const Placement& p) {
            const auto& shape = scene.shapes.at(p.tile);
            return p.complete && shape.kind == S && shape.slot >= side.straight && shape.slot <= side.narrow;
        };
        const auto end = [&](const Placement& p, int index) {
            const auto& port = scene.shapes.at(p.tile).ports[index];
            return XY{p.x + port.x, p.y + port.y};
        };
        const auto after = [&](const Placement& p) {
            const auto last = end(p, 1);
            return XY{last.first + side.tangent.first, last.second + side.tangent.second};
        };
        for (const auto& first : proof.pieces) {
            if (!isStraight(first)) continue;
            std::vector<Placement> remove{first};
            const XY start = end(first, 0);
            XY finish = after(first);
            int length = 0;
            while (remove.size() <= static_cast<size_t>(4*depth)) {
                length = finish.first - start.first + finish.second - start.second;
                if (length >= 4*depth) break;
                const auto next = std::find_if(proof.pieces.begin(), proof.pieces.end(), [&](const Placement& p) {
                    return isStraight(p) && end(p, 0) == finish;
                });
                if (next == proof.pieces.end()) break;
                remove.push_back(*next);
                finish = after(*next);
            }
            if (length < 4*depth) continue;
            auto entry = scene.shapes.at(first.tile).ports.front();
            entry.x = start.first;
            entry.y = start.second;
            entry.datum = first.datum;
            const auto add = IslandShelfBend(scene,art.shore,side.straight,entry,length,depth);
            if (add.empty()) continue;
            Snapshot changed;
            if (!StageReplacement(scene, remove, add, changed)) continue;
            auto checked = Check(changed);
            if (checked.Count("shore_land_side") && FillShoreLandSides(changed, &checked)) checked = Check(changed);
            if (!checked.HardErrors()) return changed;
        }
        return {};
    }

    Audit PrepareRaisedIsland(Snapshot& scene, const IslandArt& art, IslandSide rampSide, unsigned salt)
    {
        auto proof = Check(scene);
        if (ClearUnsupportedWaterGround(scene,&proof)) proof = Check(scene);
        if (proof.Count("shore_land_side") && FillShoreLandSides(scene,&proof)) proof = Check(scene);
        if (rampSide != IslandSide::None && proof.Count("ramp_shore_clearance")) {
            auto widened = ExtendIslandShelf(scene,art,proof,static_cast<unsigned>(rampSide));
            if (!widened.cells.empty()) scene = std::move(widened);
            else if (!RefitIslandRampShore(scene,proof,salt)) return proof;
            proof = Check(scene);
        }
        return proof;
    }

    bool VaryIslandTread(Snapshot& scene, Audit& proof, const IslandArt& art,
        int slope, int lanes, XY origin, unsigned seed, std::vector<Frame>* shapedTread=nullptr)
    {
        if (proof.HardErrors() || lanes < 2) return false;
        const auto straight = NativeCliffRamp(art.ramp,art.tread,slope,lanes);
        if (straight.tread.empty()) return false;
        const auto at = [&](const Frame& f) { return XY{origin.first+f.x,origin.second+f.y}; };
        auto cleared = scene;
        for (const auto& frame : straight.tread) {
            const auto cell = cleared.cells.find(at(frame));
            if (cell == cleared.cells.end() || cell->second.tile != straight.treadTile
                || cell->second.level != frame.z || cell->second.ramp != frame.ramp) return false;
            cell->second = {0,0,frame.z < 2 ? 0 : 4};
        }
        // Coast and landings can have different room on either side of the
        // same fixed wings. Start with the shared winding grade in broad
        // footprints, then use the shorter stairstep and offset variants.
        const int first=seed%2 ? 1 : -1;
        for (const int proposal : {0,1,2,3,4}) {
            if (proposal && lanes<3) break;
            const auto revised=NativeCliffRamp(art.ramp,art.tread,slope,lanes,0,
                proposal ? (proposal&1 ? first : -first) : 0,proposal>=3,proposal ? 0 : (seed|1u));
            if (revised.tread.empty()) continue;
            auto trial=cleared;
            bool fits=true;
            for (const auto& frame : revised.tread) {
                const auto cell=trial.cells.find(at(frame));
                if (cell==trial.cells.end() || cell->second.locked || cell->second.overlay>=0
                    || cell->second.tile==art.water || trial.shapes.count(cell->second.tile)) {
                    fits=false;
                    break;
                }
                cell->second={art.tread+frame.ramp-1,0,frame.z,frame.ramp};
            }
            if (!fits) continue;
            auto after=Check(trial);
            if (after.HardErrors() || !IslandRampContoursFit(trial,after) || !PreservesLandAccess(scene,trial)) continue;
            scene=std::move(trial);
            proof=std::move(after);
            if (shapedTread) *shapedTread=revised.tread;
            return true;
        }
        return false;
    }

    IslandPlan DryIslandTerrace(const Snapshot& source, const IslandArt& art, const Audit& proof)
    {
        // A dry plateau keeps the same crest and exits. Only the wet
        // faces change, and the existing island supplies the lower ground.
        using Rim = std::pair<std::vector<std::tuple<int,int,int,int>>,
                              std::vector<std::tuple<int,int,int,int,int>>>;
        const auto rim = [](const Shape& shape) {
            Rim result;
            for (const auto& f : shape.frames)
                if (f.z > 0) result.first.emplace_back(f.x,f.y,f.z,f.ramp);
            for (const auto& port : shape.ports)
                if (port.domain == Domain::Cliff)
                    result.second.emplace_back(port.x,port.y,port.dir,port.side,port.datum);
            std::sort(result.first.begin(),result.first.end());
            std::sort(result.second.begin(),result.second.end());
            return result;
        };
        std::map<int,int> dryTiles;
        auto dry = source;
        for (auto& entry : dry.cells) entry.second = {};
        for (auto piece : proof.pieces) {
            const auto& shape = source.shapes.at(piece.tile);
            if (shape.kind == Kind::Water || shape.kind == S) continue;
            if (!piece.complete) return {};
            if (shape.kind == W) {
                const auto tile = dryTiles.emplace(piece.tile,-1);
                if (tile.second) {
                    const auto expected = rim(shape);
                    for (const auto& candidate : source.shapes) {
                        if (candidate.second.kind != C || rim(candidate.second) != expected) continue;
                        tile.first->second = candidate.first;
                        if (candidate.second.slot == shape.slot) break;
                    }
                    if (tile.first->second < 0) return {};
                }
                piece.tile = tile.first->second;
            }
            if (!LayIslandPiece(dry,0,piece)) return {};
        }
        for (const auto& entry : source.cells) {
            const auto& cell = entry.second;
            if (!cell.level && !cell.ramp) continue;
            if (source.shapes.count(cell.tile)) continue;
            auto& result = dry.cells.at(entry.first);
            if (!result.tile) result = cell;
        }
        auto land = art;
        land.water = 0;
        return FinishIslandPlan(dry,land,IslandSide::None,Check(dry));
    }

    std::pair<int,int> IslandFloor(const Snapshot& scene)
    {
        int crest = 0, land = 0;
        for (const auto& entry : scene.cells) {
            const auto& cell = entry.second;
            crest += cell.level == 4 && !cell.ramp && !scene.shapes.count(cell.tile);
            land += IsDryIslandCell(scene,cell);
        }
        return {crest,land};
    }

    IslandPlan CompileLargeLakeCliff(const Snapshot& catalogue, const IslandArt& art,
                                    const IslandRecipe& recipe, int target, uint32_t seed)
    {
        auto base = LayIslandRecipe(catalogue, art, recipe);
        if (base.cells.empty()) return {};
        const auto audit = Check(base);
        const int slope = IslandRampSlope(recipe.rampSide);
        const auto kit = NativeCliffRamp(art.ramp, art.tread, slope, recipe.treadLanes);
        if (kit.flanks.empty()) return {};
        const auto flank = std::find_if(audit.pieces.begin(), audit.pieces.end(), [&](const Placement& p) {
            return p.complete && p.tile == kit.flanks.front().tile;
        });
        if (flank == audit.pieces.end()) return {};
        const bool alongX = slope % 2 == 0;
        // Widen the crest and its access first. Spread the remaining land
        // across the other axis so a large island does not become a strip.
        const IslandSlice mouth{alongX, (alongX ? flank->x : flank->y) + 3,
            5+MapGenControls::MinAdjacentCliffRampSpacing-recipe.treadLanes,
            slope, {flank->x, flank->y}, recipe.treadLanes, 2};
        auto wide = ExtendIslandSection(base, art, audit, mouth);
        if (wide.cells.empty()) return {};
        auto wideProof = PrepareRaisedIsland(wide, art, recipe.rampSide, seed);
        const int land = IslandFloor(wide).second;
        const auto finish = [&](Snapshot& scene, Audit& proof) {
            AuditShoreCoverage(scene, proof);
            if (proof.HardErrors() || !LeavesOpenWater(scene)) return IslandPlan{};
            return FinishIslandPlan(scene, art, recipe.rampSide, proof, 4);
        };
        if (land >= target) return finish(wide, wideProof);
        for (const int section : recipe.growthSections) {
            const auto row = ExtendIslandSection(wide, art, wideProof, {!alongX, section, 1});
            if (row.cells.empty()) continue;
            const int rowLand = IslandFloor(row).second - land;
            if (rowLand <= 0) continue;
            const int added = 1 + (target - land - 1) / rowLand;
            auto expanded = ExtendIslandSection(wide, art, wideProof, {!alongX, section, added});
            if (expanded.cells.empty()) continue;
            auto proof = PrepareRaisedIsland(expanded, art, recipe.rampSide, seed);
            if (auto plan = finish(expanded, proof); !plan.edits.empty()) return plan;
        }
        return {};
    }

    // Distance to the nearest blocked cell at this water level. The two
    // raster passes replace rescanning each square around every candidate.
    std::vector<uint8_t> WaterClearance(const std::vector<uint8_t>& water, int side)
    {
        std::vector<uint8_t> distance(water.size());
        for (size_t i = 0; i < water.size(); ++i)
            if (water[i]) distance[i] = 64;
        const auto relax = [&](int x, int y, int direction) {
            const int at = x + side * y;
            if (!water[at]) return;
            for (const auto delta : {XY{-direction, -direction}, XY{0, -direction},
                                     XY{direction, -direction}, XY{-direction, 0}}) {
                const int px = x + delta.first, py = y + delta.second;
                const int next = px + side * py;
                const int clearance = px >= 0 && py >= 0 && px < side && py < side && water[next] == water[at]
                    ? 1 + distance[next] : 1;
                distance[at] = static_cast<uint8_t>((std::min)(static_cast<int>(distance[at]), clearance));
            }
        };
        for (int y = 0; y < side; ++y) for (int x = 0; x < side; ++x) relax(x, y, 1);
        for (int y = side - 1; y >= 0; --y) for (int x = side - 1; x >= 0; --x) relax(x, y, -1);
        return distance;
    }
}

std::vector<Placement> MapGenConnections::IslandShelfBend(const Snapshot& scene, int shoreBase, int straightSlot,
    Port first, int length, int offset)
{
    const auto side = std::find_if(std::begin(IslandShelfSides),std::end(IslandShelfSides),[&](const ShoreSide& s) {
        return s.straight == straightSlot;
    });
    const int steps = std::abs(offset);
    if (side == std::end(IslandShelfSides) || !steps || length < 4*steps) return {};
    std::vector<Placement> pieces;
    XY port{first.x,first.y};
    const auto stamp = [&](int slot) {
        const int tile = shoreBase+slot-1;
        const auto art = scene.shapes.find(tile);
        if (art == scene.shapes.end() || art->second.ports.size() != 2 || art->second.frames.empty()) return false;
        const auto& in = art->second.ports.front();
        const auto& out = art->second.ports.back();
        if (in.dir != first.dir || in.side != first.side || out.dir != (first.dir^2) || out.side != first.side)
            return false;
        const Placement piece{port.first-in.x,port.second-in.y,tile,first.datum,true};
        pieces.push_back(piece);
        port = {piece.x+out.x+side->tangent.first,piece.y+out.y+side->tangent.second};
        return true;
    };
    for (int i = 0; i < steps; ++i) if (!stamp(offset > 0 ? side->out : side->in)) return {};
    for (int across = length-4*steps; across > 0; across -= 2)
        if (!stamp(across == 1 ? side->narrow : side->straight)) return {};
    for (int i = 0; i < steps; ++i) if (!stamp(offset > 0 ? side->in : side->out)) return {};
    const XY target{first.x+length*side->tangent.first,first.y+length*side->tangent.second};
    if (port != target) return {};
    return pieces;
}

std::vector<RandomMapGenerator::IslandRampCoast> RandomMapGenerator::LakeCliffIslandRampCoasts(
    const Snapshot& catalogue) const
{
    const IslandArt art{shoreTileIndex_,waterCliffsIndex_,shorePieces_,slopeSetPiecesIndex_,WaterFillTile(),rampBaseIndex_};
    constexpr XY steps[] = {{0,-1},{1,0},{0,1},{-1,0}};
    using Key = std::tuple<int,int,int,int,Domain>;
    const auto key = [](const Port& port) { return Key{port.x,port.y,port.dir,port.side,port.domain}; };
    const auto across = [&](Port port) {
        const auto step = steps[port.dir];
        port.x += step.first;
        port.y += step.second;
        port.dir ^= 2;
        return key(port);
    };
    std::vector<IslandRampCoast> coasts;
    const auto extract = [&](const Snapshot& scene,const Audit& audit,int slope,int lanes,
        const std::vector<Frame>* shapedTread=nullptr) {
        const auto kit = NativeCliffRamp(art.ramp,art.tread,slope,lanes);
        if (kit.flanks.empty()) return;
        const auto& tread=shapedTread ? *shapedTread : kit.tread;
        using PortRef = std::pair<size_t,size_t>;
        std::map<Key,PortRef> ports;
        std::map<XY,size_t> owner;
        std::vector<std::vector<Port>> translated(audit.pieces.size());
        for (size_t i = 0; i < audit.pieces.size(); ++i) {
            const auto& piece = audit.pieces[i];
            const auto& shape = scene.shapes.at(piece.tile);
            if (!piece.complete || shape.kind == Kind::Water) continue;
            for (const auto& frame : shape.frames) owner.emplace(XY{piece.x+frame.x,piece.y+frame.y},i);
            for (auto port : shape.ports) {
                port.x += piece.x;
                port.y += piece.y;
                ports.emplace(key(port),PortRef{i,translated[i].size()});
                translated[i].push_back(port);
            }
        }
        const auto first = std::find_if(audit.pieces.begin(),audit.pieces.end(),[&](const Placement& p) {
            return p.complete && p.tile == kit.flanks.front().tile;
        });
        if (first == audit.pieces.end()) return;
        const XY origin{first->x-kit.flanks.front().x,first->y-kit.flanks.front().y};
        const auto offset = [&](XY at) { return XY{at.first+origin.first,at.second+origin.second}; };
        constexpr size_t Missing = static_cast<size_t>(-1);
        size_t outgoing = Missing, incoming = Missing;
        std::set<size_t> selected, anchor;
        const int outward = (slope+2)%4;
        for (const auto& part : kit.flanks) {
            const auto at = offset({part.x,part.y});
            const auto& shape = scene.shapes.at(part.tile);
            const auto& frame = shape.frames.front();
            const auto found = owner.find({at.first+frame.x,at.second+frame.y});
            if (found == owner.end() || audit.pieces[found->second].tile != part.tile) return;
            selected.insert(found->second);
            if (translated[found->second].empty()) continue;
            (translated[found->second].front().dir == (outward+1)%4 ? outgoing : incoming) = found->second;
        }
        if (outgoing == Missing || incoming == Missing) return;

        // The dry floor determines which shore belongs to this descent.
        // Closed lake recipes may end at a mixed transition or against
        // the high frame of a shared cliff back.
        std::vector<XY> floor;
        std::set<XY> seen;
        std::vector<size_t> shores;
        const auto takeShore = [&](size_t id) {
            if (selected.insert(id).second) shores.push_back(id);
        };
        const auto offerGround = [&](XY at) {
            const auto found = scene.cells.find(at);
            if (found == scene.cells.end()) return;
            const auto& cell = found->second;
            if (cell.level || cell.ramp || !IsDryIslandCell(scene,cell)) return;
            const auto native = owner.find(at);
            if (native != owner.end()) {
                if (scene.shapes.at(audit.pieces[native->second].tile).kind != Kind::Shore) return;
                takeShore(native->second);
            }
            if (seen.insert(at).second) floor.push_back(at);
        };
        // Rear island ramps carry their two treads inside the sparse
        // flank images. Front recipes can also insert ordinary treads.
        std::vector<XY> toe;
        for (const auto id : selected) {
            const auto& part = audit.pieces[id];
            for (const auto& f : scene.shapes.at(part.tile).frames)
                if (f.ramp == slope && !f.z) toe.emplace_back(part.x+f.x,part.y+f.y);
        }
        for (const auto& f : tread)
            if (!f.z && RampEdgeLevels(f.z,f.ramp,outward)==std::pair{0,0})
                toe.push_back(offset({f.x,f.y}));
        std::sort(toe.begin(),toe.end());
        toe.erase(std::unique(toe.begin(),toe.end()),toe.end());
        const auto downhill = steps[outward];
        if (!shapedTread) toe.erase(std::remove_if(toe.begin(),toe.end(),[&](XY at) {
            for (int rise=1; rise<4; ++rise) {
                const auto cell = scene.cells.find({at.first-rise*downhill.first,at.second-rise*downhill.second});
                if (cell == scene.cells.end() || cell->second.level != rise || cell->second.ramp != slope) return true;
            }
            return false;
        }),toe.end());
        if (toe.size() < 2) return;
        const auto middle = toe[(toe.size()-1)/2];
        const XY crest{middle.first-4*downhill.first-origin.first,middle.second-4*downhill.second-origin.second};
        for (const auto at : toe) offerGround({at.first+downhill.first,at.second+downhill.second});
        if (floor.empty()) return;
        for (size_t i = 0; i < floor.size(); ++i) for (const auto d : steps)
            offerGround({floor[i].first+d.first,floor[i].second+d.second});
        if (shores.empty()) return;
        for (size_t i = 0; i < shores.size(); ++i) for (const auto& port : translated[shores[i]]) {
            const auto linked = ports.find(across(port));
            if (linked != ports.end()) {
                const auto id = linked->second.first;
                if (scene.shapes.at(audit.pieces[id].tile).kind == Kind::Shore) takeShore(id);
                else anchor.insert(id);
                continue;
            }
            const auto peer = owner.find({port.x+steps[port.dir].first,port.y+steps[port.dir].second});
            if (peer == owner.end()) return;
            const auto& wall = audit.pieces[peer->second];
            if (!ShoreCanEndAtBack(scene.shapes.at(wall.tile),wall,port)) return;
            anchor.insert(peer->second);
        }

        struct RimStep { size_t piece; Port in,out; };
        std::vector<RimStep> rim{{outgoing,{},translated[outgoing].front()}};
        while (rim.back().piece != incoming) {
            const auto next = ports.find(across(rim.back().out));
            if (next == ports.end() || rim.size() >= audit.pieces.size()) return;
            const auto id = next->second.first;
            const auto& entered = translated[id][next->second.second];
            if (id == incoming) {
                rim.push_back({id,entered,{}});
                break;
            }
            const auto& ends = translated[id];
            const auto acrossImage = std::find_if(ends.begin(),ends.end(),[&](const Port& port) {
                return port.domain == Domain::Cliff && key(port) != key(entered);
            });
            if (acrossImage == ends.end()) return;
            rim.push_back({id,entered,*acrossImage});
        }
        // Cut away the longest part of the island that has no shore
        // terminal. It will be replaced by the large island's own rim.
        size_t left = 0, right = 0, prior = 0;
        const size_t needed = anchor.size();
        size_t covered = 0;
        for (size_t i = 0; i < rim.size(); ++i) {
            const bool terminal = anchor.count(rim[i].piece) != 0;
            covered += terminal;
            if (!terminal && i+1 != rim.size()) continue;
            if (i-prior > right-left) { left = prior; right = i; }
            prior = i;
        }
        if (covered != needed || right-left < 3) return;

        IslandRampCoast coast{slope,lanes,crest};
        coast.wall.push_back(rim[right].in);
        for (size_t i = right; i+1 < rim.size(); ++i) {
            selected.insert(rim[i].piece);
            coast.wall.push_back(rim[i].out);
        }
        for (size_t i = 0; i <= left; ++i) {
            selected.insert(rim[i].piece);
            coast.wall.push_back(rim[i].out);
        }

        std::set<XY> footprint, crestSupport;
        const auto keepApron = [&](XY at,int level) {
            const auto cell = scene.cells.find(at);
            if (level == 0 && cell != scene.cells.end() && cell->second.level == level
                && !cell->second.ramp && IsDryIslandCell(scene,cell->second)) seen.insert(at);
        };
        for (const auto id : selected) {
            const auto& piece = audit.pieces[id];
            const auto& shape = scene.shapes.at(piece.tile);
            // The native shore and dry face can also depend on ground
            // behind a flank that cannot be reached from the actual toe.
            ForEachDryShoreNeighbor(shape,piece,keepApron);
            ForEachDryCliffApronCell(shape,piece,keepApron);
            for (const auto& frame : shape.frames) {
                const XY at{piece.x+frame.x,piece.y+frame.y};
                footprint.insert(at);
                if (shape.kind == Kind::Shore || frame.z != 4) continue;
                for (int dx = -1; dx <= 1; ++dx) for (int dy = -1; dy <= 1; ++dy)
                    crestSupport.emplace(at.first+dx,at.second+dy);
            }
        }
        // The fitted tread can occupy different stations from its starting
        // flat template. Carry every actual grade frame into the island.
        for (const auto& f : tread) footprint.insert(offset({f.x,f.y}));
        for (const auto& entry : scene.cells) {
            const auto& at = entry.first;
            const auto& cell = entry.second;
            const bool flat = cell.tile != art.water && !cell.ramp && !scene.shapes.count(cell.tile);
            if (!footprint.count(at) && !(flat && (cell.level == 0 ? seen.count(at) : crestSupport.count(at)))) continue;
            coast.cells.push_back({{at.first-origin.first,at.second-origin.second},cell});
        }
        for (auto& port : coast.wall) {
            port.x -= origin.first;
            port.y -= origin.second;
        }
        // A borrowed mouth loses part of the source island's rim. Prove
        // the actual +2 tread on the exported footprint, independently
        // of whatever wall will meet it on the destination coast.
        auto mouth = Crop(scene,0,0,-1,-1);
        mouth.cells.Assign(coast.cells);
        std::vector<Placement> wings;
        for (const size_t id : selected) {
            auto piece = audit.pieces[id];
            if (scene.shapes.at(piece.tile).kind != Kind::Ramp) continue;
            piece.x -= origin.first;
            piece.y -= origin.second;
            wings.push_back(piece);
        }
        const auto traces = NativeRampTreadPaths(mouth,wings);
        if (traces.empty()) return;
        for (const auto& trace : traces) {
            std::vector<std::pair<double,double>> line;
            line.reserve(trace.size());
            for (const auto [x,y] : trace) line.emplace_back(x*.5,y*.5);
            bool tooStraight = false;
            MapGenPathStyle::ForEachDirectionRun(line,[&](size_t first,size_t end,double) {
                const auto cells = std::count_if(trace.begin()+first,trace.begin()+end+1,[](XY at) {
                    return !((at.first | at.second)&1);
                });
                tooStraight |= cells > MapGenPathStyle::NativeCliffDirectionLimit;
            });
            if (tooStraight) return;
        }
        coasts.push_back(std::move(coast));
    };

    std::array<int,4> variants{}, wideVariants{};
    for (const auto& recipe : raisedIslandRecipes) {
        const int slope = IslandRampSlope(recipe.rampSide);
        if (!slope) continue;
        auto scene = LayIslandRecipe(catalogue,art,recipe);
        if (scene.cells.empty()) continue;
        auto proof = PrepareRaisedIsland(scene,art,recipe.rampSide,config_.mapRngSeed);
        if (proof.HardErrors()) continue;
        const size_t before = coasts.size();
        const auto kit = NativeCliffRamp(art.ramp,art.tread,slope,recipe.treadLanes);
        const auto root = std::find_if(proof.pieces.begin(),proof.pieces.end(),[&](const Placement& p) {
            return p.complete && !kit.flanks.empty() && p.tile==kit.flanks.front().tile;
        });
        // Keep the normal template for further native footprint fitting.
        // Export the shaped grade first when it already works at this width.
        if (root!=proof.pieces.end()) {
            auto shaped=scene;
            auto shapedProof=proof;
            std::vector<Frame> tread;
            if (VaryIslandTread(shaped,shapedProof,art,slope,recipe.treadLanes,{root->x,root->y},
                config_.mapRngSeed,&tread)) extract(shaped,shapedProof,slope,recipe.treadLanes,&tread);
        }
        if (IslandRampContoursFit(scene,proof)) extract(scene,proof,slope,recipe.treadLanes);
        for (unsigned direction = 0; direction < 4; ++direction) {
            const auto shelf = ExtendIslandShelf(scene,art,proof,direction);
            if (shelf.cells.empty()) continue;
            const auto shelfProof=Check(shelf);
            if (!shelfProof.HardErrors() && IslandRampContoursFit(shelf,shelfProof))
                extract(shelf,shelfProof,slope,recipe.treadLanes);
        }
        variants[slope-1] += static_cast<int>(coasts.size()-before);
        if (root == proof.pieces.end()) continue;
        const auto& flank = *root;
        const bool alongX = slope%2 == 0;
        const size_t beforeWide = coasts.size();
        // Widen across the tread, with the same native shore and cliff
        // extension used when enlarging a lake island. Check the whole
        // prototype before borrowing its ramp, shore and transition art.
        for (const int lanes : {1,2,3,5}) {
            if (lanes <= recipe.treadLanes) continue;
            const IslandSlice section{alongX,(alongX ? flank.x : flank.y)+3,lanes-recipe.treadLanes,
                slope,{flank.x,flank.y},recipe.treadLanes,1};
            auto wide = ExtendIslandSection(scene,art,proof,section);
            if (wide.cells.empty()) continue;
            auto wideProof = PrepareRaisedIsland(wide,art,recipe.rampSide,config_.mapRngSeed);
            if (wideProof.HardErrors()) continue;
            std::vector<Frame> shapedTread;
            if (VaryIslandTread(wide,wideProof,art,slope,lanes,{flank.x,flank.y},config_.mapRngSeed,&shapedTread))
                extract(wide,wideProof,slope,lanes,&shapedTread);
            else if (IslandRampContoursFit(wide,wideProof)) extract(wide,wideProof,slope,lanes);
        }
        wideVariants[slope-1] += static_cast<int>(coasts.size()-beforeWide);
    }
    DiagLog("LAKE-RAMP-COASTS west=%d north=%d east=%d south=%d",variants[0],variants[1],variants[2],variants[3]);
    DiagLog("LAKE-WIDE-RAMP-COASTS west=%d north=%d east=%d south=%d",wideVariants[0],wideVariants[1],wideVariants[2],wideVariants[3]);
    return coasts;
}

bool RandomMapGenerator::FitNativeStartingIsland(const Snapshot& canvas, int island, int players, IslandRelief relief,
    int minimumFloor, int minimumLand, MapGenConnections::XY center, unsigned seed, StartingIslandSpacing spacing,
    const std::function<bool(const Snapshot&, bool needsAudit)>& accept)
{
    using namespace MapGenConnections;
    enum { Prepare, BuildPrototype, RankSites, CheckSite, PackSites, AddRamps, AcceptSite, StepCount };
    static constexpr const char* labels[StepCount] = {
        "prepare", "build-prototype", "rank-sites", "audit-site", "pack-crest", "add-ramps", "prove-site"
    };
    using Timing = MapGenTiming::Breakdown<StepCount>;
    Timing timing("native-island-fit",MapGenTiming::NextDetailId(),labels);
    timing.Begin(Prepare);
    const bool wet = relief == IslandRelief::WaterCliffs;
    const IslandArt art{shoreTileIndex_,waterCliffsIndex_,shorePieces_,slopeSetPiecesIndex_,WaterFillTile(),rampBaseIndex_};
    if (art.cliff < 0 || art.waterCliff < 0 || art.shore < 0 || art.ramp < 0 || rampBaseIndex_ < 0) return false;

    // For a wet rim, the caller has retired whole images of this
    // island's old shore. A dry terrace stays inside the existing coast.
    auto siteTerrain = canvas;
    if (wet) for (auto& entry : siteTerrain.cells) {
        auto& cell = entry.second;
        const auto at = entry.first;
        const int index = at.first+size_.workSide*at.second;
        if (SourceIslandAt(at,0) != island || cell.level != baseLevel_ || cell.locked || cell.ramp
            || cell.overlay >= 0 || cell.waterfallPlane || canvas.shapes.count(cell.tile)
            || canvas.roadShapes.count(cell.tile) || IsReservedWaterfallApron(at.first,at.second)
            || (!riverChannelMask_.empty() && riverChannelMask_[index])) continue;
        cell = {art.water,0,baseLevel_};
    }
    std::vector<XY> exposedShoreToes;
    std::vector<XY> strandedSand;
    std::vector<XY> bayBanks;
    if (wet) {
        for (const auto at : plannedIslandBayBanks_)
            if (SourceIslandAt(at,0) == island && siteTerrain.cells.count(at)) bayBanks.push_back(at);
        auto proof = Check(siteTerrain);
        // Retiring the former shoreline can leave its green apron alone
        // in the water. Normalize the retired coast once, before testing
        // thousands of translations against the same piece of old ground.
        if (proof.Count("water_ground_residue")) {
            auto cleaned = siteTerrain;
            if (ClearUnsupportedWaterGround(cleaned,&proof)) {
                for (auto& entry : siteTerrain.cells) {
                    const auto& replacement = cleaned.cells.at(entry.first);
                    if (entry.second.tile == replacement.tile) continue;
                    const auto at = entry.first;
                    const int owner = SourceIslandAt(at,0);
                    if ((owner && owner != island) || entry.second.waterfallPlane
                        || IsReservedWaterfallApron(at.first,at.second)) continue;
                    entry.second = replacement;
                }
                proof = Check(siteTerrain);
            }
        }
        // A shore shared with a protected channel may survive the old
        // island's removal. A translated native rim can only repair that
        // dry side by covering its newly submerged cell. Existing shore
        // images themselves are outside the available footprint below.
        for (const auto& issue : proof.issues) {
            if (issue.code == "shore_land_side" && issue.piece >= 0 && proof.pieces[issue.piece].complete)
                exposedShoreToes.emplace_back(issue.x,issue.y);
            if (issue.code == "shore_sand_in_water") strandedSand.emplace_back(issue.x,issue.y);
        }
    }
    const auto availableUncached = [&](XY at) {
        const auto found = siteTerrain.cells.find(at);
        if (found == siteTerrain.cells.end()) return false;
        const auto& cell = found->second;
        if (cell.level != baseLevel_ || cell.locked || cell.ramp || cell.overlay >= 0
            || cell.waterfallPlane || IsReservedWaterfallApron(at.first,at.second)) return false;
        const int index = at.first+size_.workSide*at.second;
        if (!riverChannelMask_.empty() && riverChannelMask_[index]) return false;
        const int owner = SourceIslandAt(at,0);
        if (!wet) return owner == island && !canvas.shapes.count(cell.tile) && !canvas.roadShapes.count(cell.tile);
        if ((owner && owner != island) || cell.tile != art.water) return false;
        return islandSeaLanes_.empty() || !islandSeaLanes_[index];
    };
    // siteTerrain, ownership and the reservation masks are unchanged while
    // this native fit surveys translated templates. Reuse the exact result:
    // the same cells are visited while building centers, indexing the room,
    // and constructing wet exits. Do not cache out-of-grid coordinates.
    std::vector<int8_t> availability(GetWorkCellCount(),-1);
    const auto available = [&](XY at) {
        if (at.first < 0 || at.second < 0 || at.first >= size_.workSide || at.second >= size_.workSide)
            return availableUncached(at);
        auto& cached = availability[at.first+size_.workSide*at.second];
        if (cached < 0) cached = availableUncached(at) ? 1 : 0;
        return cached != 0;
    };

    // Index contiguous available cells once. Each whole template takes
    // one lookup per column strip at any proposed location.
    int left = size_.workSide, right = 0, top = size_.workSide, bottom = 0;
    std::vector<XY> centers;
    for (const auto& entry : siteTerrain.cells) {
        const auto at = entry.first;
        left = (std::min)(left,at.first); right = (std::max)(right,at.first);
        top = (std::min)(top,at.second); bottom = (std::max)(bottom,at.second);
        if (SourceIslandAt(at,0) == island && available(at)) centers.push_back(at);
    }
    if (centers.empty()) return false;
    const int height = bottom-top+1;
    const auto index = [&](XY at) { return static_cast<size_t>(at.first-left)*height+at.second-top; };
    std::vector<int> room(static_cast<size_t>(right-left+1)*height,0);
    const auto prefixIndex = [&](XY at) {
        return static_cast<size_t>(at.first-left)*(height+1)+at.second-top;
    };
    std::vector<int> islandPrefix;
    std::vector<uint8_t> blockedWaterFeet;
    if (wet) {
        islandPrefix.resize(static_cast<size_t>(right-left+1)*(height+1));
        blockedWaterFeet.resize(room.size());
    }
    for (const auto& entry : siteTerrain.cells) {
        const auto at = entry.first;
        if (available(at)) room[index(at)] = 1;
        if (wet) {
            islandPrefix[prefixIndex(at)+1] = SourceIslandAt(at,0) == island;
            if (entry.second.level == baseLevel_) {
                const auto shape = siteTerrain.shapes.find(entry.second.tile);
                blockedWaterFeet[index(at)] = shape == siteTerrain.shapes.end()
                    || (shape->second.kind == Kind::Shore && IsDryIslandCell(siteTerrain,entry.second));
            }
        }
    }
    for (int x = left; x <= right; ++x) {
        for (int y = bottom-1; y >= top; --y) {
            auto& run = room[index({x,y})];
            if (run) run += room[index({x,y+1})];
        }
        if (wet) for (int y = top; y <= bottom; ++y) {
            const auto at = prefixIndex({x,y});
            islandPrefix[at+1] += islandPrefix[at];
        }
    }
    const auto inSurvey = [&](XY at) {
        return at.first >= left && at.first <= right && at.second >= top && at.second <= bottom;
    };
    constexpr int upperLimit = (std::numeric_limits<int>::max)();
    constexpr int lowerLimit = (std::numeric_limits<int>::min)();
    constexpr LandAccessWindow emptyBounds{upperLimit,upperLimit,lowerLimit,lowerLimit};
    const auto include = [](LandAccessWindow& bounds, XY at) {
        bounds.left = (std::min)(bounds.left,at.first);
        bounds.top = (std::min)(bounds.top,at.second);
        bounds.right = (std::max)(bounds.right,at.first);
        bounds.bottom = (std::max)(bounds.bottom,at.second);
    };
    const bool checkSpan = !wet && spacing.minimum > 0;
    auto existingCrest = emptyBounds;
    bool hasExistingCrest = false;
    std::vector<XY> originalRaisedCells;
    for (const auto& entry : siteTerrain.cells) {
        if (entry.second.level != baseLevel_+4) continue;
        originalRaisedCells.push_back(entry.first);
        if (!checkSpan) continue;
        hasExistingCrest |= IsBuildableStartingSurface(siteTerrain,entry.second);
        if (SourceIslandAt(entry.first,0) == island)
            include(existingCrest,entry.first);
    }

    const auto placePlan = [&](const IslandPlan& plan, XY origin) {
        auto draft = siteTerrain;
        for (const auto& entry : plan.edits) {
            auto cell = entry.second;
            cell.level += baseLevel_;
            draft.cells.at({origin.first+entry.first.first,origin.second+entry.first.second}) = cell;
        }
        return draft;
    };
    Audit bank;
    std::map<XY,size_t> shoreImages;
    bool surveyedBank = false;
    int rampSurveys = 2;
    // A translated template only changes the cells it stamps. A pre-existing
    // exposed dry edge outside that footprint will fail every full audit.
    std::optional<std::vector<std::pair<XY,XY>>> inheritedFlatEdges;
    const auto flatEdges = [&]() -> const std::vector<std::pair<XY,XY>>& {
        if (inheritedFlatEdges) return *inheritedFlatEdges;
        auto& edges = inheritedFlatEdges.emplace();
        for (const auto& [at,cell] : siteTerrain.cells) {
            if (cell.ramp) continue;
            for (const XY next : {XY{at.first+1,at.second},XY{at.first,at.second+1}}) {
                const auto peer = siteTerrain.cells.find(next);
                if (peer != siteTerrain.cells.end() && IsUnpaintedHeightEdge(siteTerrain,cell,peer->second))
                    edges.emplace_back(at,next);
            }
        }
        return edges;
    };
    const auto addWetExits = [&](const IslandPlan& dryRim, XY origin, int target) {
        auto shelf = canvas;
        std::vector<XY> temporary;
        for (auto& entry : shelf.cells) {
            const auto at = entry.first;
            auto& cell = entry.second;
            if (cell.tile != art.water || !available(at) || SourceIslandAt(at,2) != island) continue;
            cell = {0,0,baseLevel_};
            temporary.push_back(at);
        }
        auto terraced = shelf;
        // Use the dry version of the same native rim. The established
        // ramp fitter can cut it against real ground before the sea returns.
        for (const auto& entry : dryRim.edits) {
            const XY at{origin.first+entry.first.first,origin.second+entry.first.second};
            if (!available(at)) return Snapshot{};
            auto cell = entry.second;
            cell.level += baseLevel_;
            terraced.cells.at(at) = cell;
        }
        const int old = CountPrimaryIslandRamps(terraced,island);
        const int exits = FitPrimaryIslandRamps(shelf,terraced,island,target,true,false);
        if (exits <= old) return Snapshot{};
        for (const auto at : temporary) {
            auto& cell = terraced.cells.at(at);
            if (!cell.tile && cell.level == baseLevel_ && !cell.ramp) cell = {art.water,0,baseLevel_};
        }
        bool retryWithDifferentSeed = false;
        if (!StagePrimaryIslandWetCoast(canvas,terraced,island,seed,{},retryWithDifferentSeed,false)) return Snapshot{};
        DiagLog("PRIMARY-ISLAND-NATIVE-EXITS id=%d before=%d after=%d target=%d",island,old,exits,target);
        return terraced;
    };
    const auto tryPlan = [&](const IslandPlan& plan, int slope, int section, int upper,
                             bool canRefitBank = false, const IslandPlan* dryRim = nullptr) {
        const Timing::Step survey(timing,RankSites);
        constexpr XY adjacent[] = {{1,0},{-1,0},{0,1},{0,-1}};
        const auto planCell = [&](XY at) -> const Cell* {
            const auto part = std::lower_bound(plan.edits.begin(),plan.edits.end(),at,
                [](const TerrainCells::Entry& entry,XY key) { return entry.first < key; });
            return part != plan.edits.end() && part->first == at ? &part->second : nullptr;
        };
        bool openInteriorEdge = false;
        std::vector<std::pair<XY,Cell>> flatBoundary;
        for (const auto& [at,cell] : plan.edits) {
            if (cell.ramp) continue;
            for (const XY step : adjacent) {
                const XY next{at.first+step.first,at.second+step.second};
                if (const auto* peer = planCell(next)) {
                    if (next>at && IsUnpaintedHeightEdge(siteTerrain,cell,*peer)) openInteriorEdge = true;
                    continue;
                }
                Cell shifted = cell;
                shifted.level += baseLevel_;
                flatBoundary.emplace_back(next,shifted);
            }
        }
        // Use the same native-edge test as the whole-map checker over the
        // template interior, the join to old ground, and unchanged old ledges.
        const auto leavesOpenEdge = [&](XY origin) {
            if (openInteriorEdge) return true;
            for (const auto& [a,b] : flatEdges())
                if (!planCell({a.first-origin.first,a.second-origin.second})
                    && !planCell({b.first-origin.first,b.second-origin.second})) return true;
            for (const auto& [at,inside] : flatBoundary) {
                const auto peer = siteTerrain.cells.find({at.first+origin.first,at.second+origin.second});
                if (peer != siteTerrain.cells.end() && IsUnpaintedHeightEdge(siteTerrain,inside,peer->second))
                    return true;
            }
            return false;
        };
        const int target = MapGenControls::StartingIslandExits(upper);
        const bool canAddWetRamps = wet && dryRim && !dryRim->edits.empty() && target > 2;
        bool hasSeveralDirections = true;
        if (wet) {
            auto prototype = Crop(canvas,0,0,-1,-1);
            prototype.mapWidth = prototype.mapHeight = prototype.baseLevel = 0;
            prototype.cells.Assign(plan.edits);
            const auto mouths = MeasurePrimaryIslandRamps(prototype,0);
            hasSeveralDirections = (mouths.directions & (mouths.directions-1)) != 0;
            // Translating a fixed rim cannot give its one ramp another
            // direction. Index positions only if another ramp can be fitted.
            if (!hasSeveralDirections && (!canAddWetRamps || !rampSurveys)) return false;
        }
        struct Strip { XY start; int length; };
        std::vector<Strip> footprint;
        std::vector<Strip> dryFootprint;
        std::vector<Strip> crest;
        std::vector<XY> buildableCrest;
        std::vector<XY> templateRaisedCells;
        auto terraceBounds = emptyBounds;
        const auto extend = [](std::vector<Strip>& strips, XY at) {
            if (!strips.empty() && strips.back().start.first == at.first
                && strips.back().start.second+strips.back().length == at.second)
                ++strips.back().length;
            else
                strips.push_back({at,1});
        };
        for (const auto& entry : plan.edits) {
            extend(footprint,entry.first);
            if (entry.second.level == 4) templateRaisedCells.push_back(entry.first);
            if (checkSpan && entry.second.level == 4) {
                include(terraceBounds,entry.first);
                if (!hasExistingCrest && IsBuildableStartingSurface(canvas,entry.second))
                    buildableCrest.push_back(entry.first);
            }
            if (!wet) continue;
            const auto& cell = entry.second;
            if (IsDryIslandCell(canvas,cell)) extend(dryFootprint,entry.first);
            if (cell.level == 4 && !cell.ramp && !canvas.shapes.count(cell.tile)) extend(crest,entry.first);
        }
        bool shapeTooTight = false;
        if (checkSpan && !hasExistingCrest) {
            // For an isolated template, translating the crest cannot give
            // two teams more separation. Each team must occupy this many
            // distinct base cells. The extreme sums along an axis bound the
            // distance between their field centroids. Allow for the actual
            // packer's maximum shift from each plot center to its centroid.
            const size_t groupCells = static_cast<size_t>(spacing.playersPerGroup)*config_.startingArea;
            if (buildableCrest.size() >= groupCells*2) {
                const double centerError = 2*MapGenControls::StartingPlotCenterOffsetBound(config_.startingArea);
                std::vector<int> projection(buildableCrest.size());
                const auto gapAlong = [&](int dx, int dy) {
                    std::transform(buildableCrest.begin(),buildableCrest.end(),projection.begin(),[&](XY p) {
                        return dx*p.first+dy*p.second;
                    });
                    std::sort(projection.begin(),projection.end());
                    int64_t gap = 0;
                    for (size_t i = 0; i < groupCells; ++i)
                        gap += projection[projection.size()-1-i]-projection[i];
                    return static_cast<double>(gap)/groupCells/std::hypot(dx,dy)+centerError;
                };
                const double bound = (std::min)(std::hypot(gapAlong(1,0),gapAlong(0,1)),
                    std::hypot(gapAlong(1,1),gapAlong(1,-1)));
                shapeTooTight = bound+1e-6 < spacing.minimum;
                if (shapeTooTight) DiagLog("PRIMARY-ISLAND-NATIVE spacing-bound=%.2f required=%.2f",bound,spacing.minimum);
            } else {
                shapeTooTight = true;
            }
        }
        std::stable_sort(footprint.begin(),footprint.end(),[](const Strip& a,const Strip& b) {
            return a.length > b.length;
        });
        // A fitting pose can measure its original land one strip at a
        // time, regardless of the number of cells in the template.
        const auto countOnIsland = [&](const std::vector<Strip>& strips, XY origin) {
            int count = 0;
            for (const auto& run : strips) {
                const auto start = prefixIndex({run.start.first+origin.first,run.start.second+origin.second});
                count += islandPrefix[start+run.length]-islandPrefix[start];
            }
            return count;
        };
        const auto tooNarrowForStarts = [&](XY origin) {
            if (!checkSpan || terraceBounds.left > terraceBounds.right) return false;
            auto bounds = existingCrest;
            include(bounds,{origin.first+terraceBounds.left,origin.second+terraceBounds.top});
            include(bounds,{origin.first+terraceBounds.right,origin.second+terraceBounds.bottom});
            return std::hypot(bounds.right-bounds.left,bounds.bottom-bounds.top)+1e-6 < spacing.minimum;
        };
        std::set<XY> waterCliffNeighbors;
        if (wet) for (const auto& entry : plan.edits) {
            const auto art = canvas.shapes.find(entry.second.tile);
            if (entry.second.level != 0 || art == canvas.shapes.end()
                || art->second.kind != Kind::WaterCliff || art->second.slot > 22) continue;
            // The native template has already been checked in open water.
            // A translated low face must retain its water contact outside
            // the template wherever the old coast supplies the surface.
            for (const auto d : adjacent) {
                const XY at{entry.first.first+d.first,entry.first.second+d.second};
                if (!planCell(at)) waterCliffNeighbors.insert(at);
            }
        }
        // All dry terrace sites keep the old coast. For wet cliffs,
        // prefer the viable pose that retains the most original land.
        struct Site { XY offset; int overlap; int movement; int sector; };
        std::vector<Site> sites;
        for (const auto at : centers) {
            const XY origin{at.first-plan.center.first,at.second-plan.center.second};
            const bool coversExposedShore = std::all_of(exposedShoreToes.begin(),exposedShoreToes.end(),[&](XY toe) {
                const auto* fill = planCell({toe.first-origin.first,toe.second-origin.second});
                return fill && (fill->tile != art.water || fill->level != 0);
            });
            if (!coversExposedShore) continue;
            if (std::any_of(strandedSand.begin(),strandedSand.end(),[&](XY sand) {
                const XY local{sand.first-origin.first,sand.second-origin.second};
                return !planCell(local) && std::none_of(std::begin(adjacent),std::end(adjacent),[&](XY d) {
                    return planCell({local.first+d.first,local.second+d.second}) != nullptr;
                });
            })) continue;
            const bool fits = std::all_of(footprint.begin(),footprint.end(),[&](const Strip& run) {
                const XY start{run.start.first+origin.first,run.start.second+origin.second};
                return inSurvey(start) && room[index(start)] >= run.length;
            });
            if (!fits) continue;
            // A translated wet rim can leave an old bay's water well
            // out at sea by removing its dry side. Check those few land
            // cells before painting or packing the translated template.
            if (!std::all_of(bayBanks.begin(),bayBanks.end(),[&](XY at) {
                const auto* part = planCell({at.first-origin.first,at.second-origin.second});
                if (!part) return IsDryIslandCell(siteTerrain,siteTerrain.cells.at(at));
                Cell raised = *part;
                raised.level += baseLevel_;
                return IsDryIslandCell(siteTerrain,raised);
            })) continue;
            const bool keepsWaterFeet = std::none_of(waterCliffNeighbors.begin(),waterCliffNeighbors.end(),[&](XY local) {
                const XY at{local.first+origin.first,local.second+origin.second};
                return inSurvey(at) && blockedWaterFeet[index(at)];
            });
            if (!keepsWaterFeet) continue;
            if (wet && countOnIsland(crest,origin) < players*config_.startingArea) continue;
            const int overlap = wet ? countOnIsland(dryFootprint,origin) : 0;
            const int dx = at.first-center.first, dy = at.second-center.second;
            const auto side = [](int offset) { return 1+(offset > 0)-(offset < 0); };
            sites.push_back({origin,overlap,std::abs(dx)+std::abs(dy),3*side(dx)+side(dy)});
        }
        if (sites.empty()) {
            if (canRefitBank) {
                // Consider only narrow overlaps of complete native shore
                // images. A different mainland or structural obstacle is
                // outside the scope of this lower-bank adjustment.
                constexpr int MaxOverlappingCells = 24;
                constexpr size_t MaxBankPoses = 3;
                // Both crest proportions see the same unmodified bank.
                if (!surveyedBank) {
                    bank = Check(canvas);
                    for (size_t id = 0; id < bank.pieces.size(); ++id) {
                        const auto& piece = bank.pieces[id];
                        const auto& shape = canvas.shapes.at(piece.tile);
                        if (!piece.complete || piece.datum != baseLevel_ || shape.kind != Kind::Shore) continue;
                        for (const auto& f : shape.frames) shoreImages.emplace(XY{piece.x+f.x,piece.y+f.y},id);
                    }
                    surveyedBank = true;
                }
                struct BankSite { XY origin; int cells; int distance; std::vector<Placement> images; };
                std::vector<BankSite> bankSites;
                for (const auto at : centers) {
                    const XY origin{at.first-plan.center.first,at.second-plan.center.second};
                    std::set<size_t> displaced;
                    int cells = 0;
                    for (const auto& f : plan.edits) {
                        const XY p{origin.first+f.first.first,origin.second+f.first.second};
                        if (inSurvey(p) && room[index(p)]) continue;
                        const auto owner = shoreImages.find(p);
                        if (owner == shoreImages.end() || SourceIslandAt(p,1) != island || ++cells > MaxOverlappingCells) {
                            displaced.clear();
                            break;
                        }
                        displaced.insert(owner->second);
                    }
                    if (displaced.empty()) continue;
                    BankSite site{origin,cells,std::abs(at.first-center.first)+std::abs(at.second-center.second),{}};
                    for (const auto owner : displaced) site.images.push_back(bank.pieces[owner]);
                    bankSites.push_back(std::move(site));
                }
                std::stable_sort(bankSites.begin(),bankSites.end(),[](const BankSite& a,const BankSite& b) {
                    return std::tie(a.cells,a.distance) < std::tie(b.cells,b.distance);
                });
                if (bankSites.size() > MaxBankPoses) bankSites.resize(MaxBankPoses);
                for (const auto& site : bankSites) {
                    auto draft = placePlan(plan,site.origin);
                    if (!RefitDryTerraceShore(canvas,draft,site.images,island,seed)
                        || !FitsPrimaryIslandStarts(draft,island,players,relief,minimumLand) || !accept(draft,false)) continue;
                    DiagLog("PRIMARY-ISLAND-NATIVE-BANK id=%d floor=%d shifted=%d",island,upper,site.cells);
                    return true;
                }
            }
            DiagLog("PRIMARY-ISLAND-NATIVE id=%d slope=%d section=%d floor=%d rejected=site wet=%d",
                island,slope,section,upper,wet);
            return false;
        }
        std::stable_sort(sites.begin(),sites.end(),[](const Site& a,const Site& b) {
            return a.overlap != b.overlap ? a.overlap > b.overlap : a.movement < b.movement;
        });
        // Offer the best coast in each direction. Moving a good
        // footprint toward a different bank changes its bridge options;
        // checking every neighboring offset repeats the same proposal.
        std::array<bool,9> offered{};
        // The rectangular dry fallback has the same upper floor at every
        // fitting translation. Until it yields a full pack, sample changes
        // in position on the scale of a plot instead of shifting the same
        // cramped floor by a cell at a time. If none fits, the caller can
        // try another crest orientation or proportion.
        const bool surveyCrest = canRefitBank && players > 1 && originalRaisedCells.empty();
        const int surveyStep = MapGenControls::StartingPlotGrowRadius(config_.startingArea)/2;
        std::vector<XY> packingFailures;
        bool packedCrest = false;
        size_t audits = 0, rejectedGeometry = 0, rejectedCapacity = 0, openEdges = 0;
        std::string faultCode;
        const auto rejectsOpenEdge = [&](XY offset) {
            if (!leavesOpenEdge(offset)) return false;
            if (!rejectedGeometry) faultCode = "unpainted_height_edge";
            ++rejectedGeometry;
            ++openEdges;
            return true;
        };
        for (const auto& site : sites) {
            if (shapeTooTight && (!rampSurveys || target <= 2)) break;
            if (!hasSeveralDirections && !rampSurveys) break;
            if (wet && offered[site.sector]) continue;
            if ((!rampSurveys || target <= 2) && tooNarrowForStarts(site.offset)) continue;
            if (surveyCrest && !packedCrest && std::any_of(packingFailures.begin(),packingFailures.end(),[&](XY failed) {
                return (std::max)(std::abs(failed.first-site.offset.first),
                    std::abs(failed.second-site.offset.second)) < surveyStep;
            })) continue;
            // A dry floor survey that records packing failures must keep its
            // original order. On other eager paths reject the impossible pose
            // before copying the terrain or constructing its full native graph.
            const bool checkedBeforeStamp = wet || (!surveyCrest && rampSurveys>0 && target>2);
            if (checkedBeforeStamp && rejectsOpenEdge(site.offset)) continue;
            auto draft = placePlan(plan,site.offset);
            const auto ramps = MeasurePrimaryIslandRamps(draft,island);
            const bool usable = ramps.MeetsWidth() && ramps.MeetsDistribution();
            const bool addWetRamps = canAddWetRamps && ramps.count < target;
            const bool canAddRamps = rampSurveys > 0 && target > 2 && (!wet || addWetRamps);
            // Packing player plots and checking all ports cannot make
            // a one-sided native ramp layout viable. Only survey those
            // translations if there is still an actual ramp fit to try.
            if (!usable && !canAddRamps) continue;
            // Wet poses reserve a sector after passing these local gates.
            // A dry pose can defer the audit until its packed starts and
            // routes pass. Ramp fitting still needs a checked input.
            const bool eagerAudit = wet || canAddRamps;
            const auto hasIssues = [&] {
                const Timing::Step measured(timing,CheckSite);
                ++audits;
                return HasHardTerrainIssues(draft);
            };
            const auto failsProof = [&] {
                if (!eagerAudit) return false;
                if (!checkedBeforeStamp && rejectsOpenEdge(site.offset)) return true;
                if (!hasIssues()) return false;
                if (!rejectedGeometry && s_bDiagLogEnabled) {
                    const auto proof = Check(draft);
                    const auto issue = std::find_if(proof.issues.begin(),proof.issues.end(),[](const Issue& i) { return i.hard; });
                    faultCode = issue->code;
                }
                ++rejectedGeometry;
                return true;
            };
            const auto fitsStarts = [&] {
                const Timing::Step measured(timing,PackSites);
                // These two ordered lists contain every possible crest
                // cell after translation. A ramp or shore re-fit can add
                // other edits and still takes the full survey below.
                auto raised = originalRaisedCells;
                raised.reserve(raised.size()+templateRaisedCells.size());
                for (const auto at : templateRaisedCells)
                    raised.emplace_back(site.offset.first+at.first,site.offset.second+at.second);
                std::inplace_merge(raised.begin(),raised.begin()+originalRaisedCells.size(),raised.end());
                raised.erase(std::unique(raised.begin(),raised.end()),raised.end());
                return FitsPrimaryIslandStarts(draft,island,players,relief,minimumLand,&raised);
            };
            // A translated dry terrace cannot become a starting area if
            // its level floor cannot hold every plot. Qualify the floor
            // before reconstructing the rest of the map's native images.
            if (wet && failsProof()) continue;
            // A tight crest can only be useful if a ramp retrofit changes
            // its floor. Reserve the limited retrofit surveys for actual
            // edits and run the packer on their completed geometry.
            if (!shapeTooTight) {
                if (!fitsStarts()) {
                    if (surveyCrest && !packedCrest) packingFailures.push_back(site.offset);
                    ++rejectedCapacity;
                    continue;
                }
                packedCrest = true;
            }
            if (!wet && failsProof()) continue;
            offered[site.sector] = true;
            if (canAddRamps && addWetRamps) {
                const Timing::Step measured(timing,AddRamps);
                --rampSurveys;
                auto more = addWetExits(*dryRim,site.offset,target);
                if (!more.cells.empty() && !Check(more).HardErrors()
                    && FitsPrimaryIslandStarts(more,island,players,relief,minimumLand) && accept(more,false)) return true;
            }
            if (canAddRamps && !wet) {
                const Timing::Step measured(timing,AddRamps);
                --rampSurveys;
                auto more = draft;
                const int exits = FitPrimaryIslandRamps(canvas,more,island,target,false,false);
                if (exits > ramps.count && FitsPrimaryIslandStarts(more,island,players,relief,minimumLand)
                    && accept(more,false)) return true;
            }
            if (!usable || shapeTooTight) continue;
            {
                const Timing::Step measured(timing,AcceptSite);
                if (!accept(draft,!eagerAudit)) continue;
            }
            DiagLog("PRIMARY-ISLAND-NATIVE id=%d slope=%d floor=%d original=%d wet=%d",
                island,slope,upper,site.overlap,wet);
            return true;
        }
        DiagLog("PRIMARY-ISLAND-NATIVE-SURVEY id=%d slope=%d section=%d sites=%zu audits=%zu geometry=%zu capacity=%zu open-edges=%zu first=%s",
            island,slope,section,sites.size(),audits,rejectedGeometry,rejectedCapacity,openEdges,faultCode.empty() ? "none" : faultCode.c_str());
        return false;
    };

    timing.Begin(BuildPrototype);
    const auto roll = CoordHash(center.first,center.second,seed^0x4CA073u);
    std::vector<const IslandRecipe*> recipes;
    for (const auto& recipe : raisedIslandRecipes)
        if (recipe.growthSections.size()) recipes.push_back(&recipe);
    if (recipes.empty()) return false;
    std::rotate(recipes.begin(),recipes.begin()+roll%recipes.size(),recipes.end());
    for (const auto* recipe : recipes) {
        auto base = LayIslandRecipe(canvas,art,*recipe);
        if (base.cells.empty()) continue;
        auto audit = Check(base);
        const int slope = IslandRampSlope(recipe->rampSide);
        const auto kit = NativeCliffRamp(art.ramp,rampBaseIndex_,slope,recipe->treadLanes);
        const auto flank = std::find_if(audit.pieces.begin(),audit.pieces.end(),[&](const Placement& p) {
            return p.complete && p.tile == kit.flanks.front().tile;
        });
        if (flank == audit.pieces.end()) continue;
        const bool alongX = slope%2 == 0;
        const int extraWidth = 5+MapGenControls::MinAdjacentCliffRampSpacing-recipe->treadLanes;
        const IslandSlice mouth{alongX,(alongX ? flank->x : flank->y)+3,extraWidth+static_cast<int>(roll%3),
            slope,{flank->x,flank->y},recipe->treadLanes,2};
        auto exits = ExtendIslandSection(base,art,audit,mouth);
        if (exits.cells.empty()) continue;
        const auto trySections = [&](const Snapshot& basis) {
            const auto basisAudit = Check(basis);
            const auto floor = IslandFloor(basis);
            for (const int section : recipe->growthSections) {
                auto strip = ExtendIslandSection(basis,art,basisAudit,{!alongX,section,1});
                if (strip.cells.empty()) continue;
                const auto nextFloor = IslandFloor(strip);
                const int gain = nextFloor.first-floor.first, dryGain = nextFloor.second-floor.second;
                if (gain <= 0 || dryGain <= 0) continue;
                const int rows = (std::max)({1,(minimumFloor-floor.first+gain-1)/gain,
                    wet ? (minimumLand-floor.second+dryGain-1)/dryGain : 0});
                if (rows >= size_.workSide) continue;
                auto expanded = ExtendIslandSection(basis,art,basisAudit,{!alongX,section,rows});
                if (expanded.cells.empty()) continue;
                auto proof = wet ? PrepareRaisedIsland(expanded,art,recipe->rampSide,roll) : Check(expanded);
                if (wet) AuditShoreCoverage(expanded,proof);
                if (wet && proof.HardErrors()) {
                    const auto fault = std::find_if(proof.issues.begin(),proof.issues.end(),[](const Issue& i) { return i.hard; });
                    DiagLog("PRIMARY-ISLAND-NATIVE id=%d slope=%d section=%d rows=%d rejected=%s",
                        island,slope,section,rows,fault->code.c_str());
                    continue;
                }
                if (wet) {
                    // Measure the actual cliff coast and retained dry floor
                    // before surveying sites for the complete native ring.
                    const auto crest = std::find_if(expanded.cells.begin(),expanded.cells.end(),[&](const auto& entry) {
                        return entry.second.level == 4 && !entry.second.ramp && !expanded.shapes.count(entry.second.tile);
                    });
                    if (crest == expanded.cells.end()) continue;
                    const auto coast = MeasureIslandCoast(expanded,crest->first);
                    if (!coast.FitsRaisedCoast(minimumLand)) {
                        DiagLog("PRIMARY-ISLAND-NATIVE id=%d slope=%d section=%d rejected=shape-coast cliff=%d/%d wet=%d dry=%d land=%d minimum=%d",
                            island,slope,section,coast.cliffEdges,coast.edges,coast.wetCliffEdges,coast.dryCliffFeet,coast.dryCells,minimumLand);
                        continue;
                    }
                }
                const auto dry = !wet || minimumLand >= 1800 ? DryIslandTerrace(expanded,art,proof) : IslandPlan{};
                const auto plan = wet ? FinishIslandPlan(expanded,art,recipe->rampSide,proof) : dry;
                if (plan.edits.empty() || !plan.contoursWithinLimit) continue;
                const int upper = static_cast<int>(std::count_if(plan.edits.begin(),plan.edits.end(),[&](const auto& entry) {
                    return entry.second.level == 4 && !entry.second.ramp && !expanded.shapes.count(entry.second.tile);
                }));
                if (upper >= minimumFloor && tryPlan(plan,slope,section,upper,false,wet ? &dry : nullptr)) return true;
            }
            return false;
        };
        if (wet && minimumLand >= 1800) {
            // Distribute additional land across both axes. Extending one
            // cross-section for all the new area makes opposite long walls.
            const int spread = (std::min)(14,static_cast<int>(std::sqrt(minimumLand))/4);
            auto wider = ExtendIslandSection(exits,art,Check(exits),{alongX,mouth.cut+mouth.added/2,spread});
            if (!wider.cells.empty() && trySections(wider)) return true;
        }
        if (trySections(exits)) return true;
    }
    if (!wet) {
        // Close two independent ramp mouths with the same native returns
        // used for highway highlands. Keep the regular island coast where
        // it has room for the new wall and its low ground.
        const int span = static_cast<int>(std::ceil(std::sqrt(minimumFloor)));
        const int halfWidth = (span+3)/2+1;
        const int required = players*MapGenControls::StartingCrestArea(config_.startingArea);
        for (const bool compact : {false,true}) {
            // Where a start takes a large share of the island, its two
            // ramps may fit beside a shorter crest with wider shoulders.
            if (compact && required <= sourceIslandSizes_[island]/3) break;
            for (const bool alongX : {(roll&1u) == 0,(roll&1u) != 0}) {
                // The east-west assembly needs one more station for its flanks.
                const auto axis = alongX ? 'X' : 'Y';
                int length = span+(alongX ? 5 : 4)-(compact ? 2 : 0);
                for (int sizing = 0; sizing < 2; ++sizing) {
                    std::map<XY,Cell> terrace;
                    if (!BuildDryCliffTerrace(canvas,alongX,length,terrace,-1,nullptr,halfWidth,-1,compact)) {
                        DiagLog("PRIMARY-ISLAND-TERRACE id=%d axis=%c rejected=native-wall",island,axis);
                        break;
                    }
                    const int upper = static_cast<int>(std::count_if(terrace.begin(),terrace.end(),[&](const auto& entry) {
                        return entry.second.level == 4 && IsBuildableStartingSurface(canvas,entry.second);
                    }));
                    if (upper >= required) {
                        IslandPlan plan;
                        plan.center = alongX ? XY{length/2,0} : XY{0,length/2};
                        plan.edits.assign(terrace.begin(),terrace.end());
                        if (tryPlan(plan,alongX ? 3 : 4,-1,upper,true)) return true;
                        break;
                    }
                    // Size the second prototype from the floor the native
                    // ramp assemblies actually left on this orientation.
                    DiagLog("PRIMARY-ISLAND-TERRACE id=%d axis=%c floor=%d required=%d",island,axis,upper,required);
                    const int rowWidth = (std::max)(1,2*halfWidth-6);
                    length += (required-upper+rowWidth-1)/rowWidth;
                }
            }
        }
    }
    return false;
}

void RandomMapGenerator::PlaceWaterCliffs(bool islandsOnly)
{
    using MapGenConnections::XY;
    if(!cellSlots_ || !workCells_ || !globalOptions_.cliffDensity || waterCliffsIndex_<0 || waterTileIndex_<0)return;
    const auto* art=TileCellAttrAt(waterCliffsIndex_,0);if(!art || !art->hasFrame)return;
#if RMG_DEV
    wchar_t capturePath[32768]={};
    if(GetEnvironmentVariableW(L"RMG_CAPTURE_PRE_WATER",capturePath,static_cast<DWORD>(std::size(capturePath)))>0) {
        std::ofstream out(capturePath,std::ios::binary);
        const auto write=[&](const auto& value){out.write(reinterpret_cast<const char*>(&value),sizeof(value));};
        write(uint32_t(0x57434631));write(uint32_t(sizeof(R250Random)));write(baseLevel_);write(genCode_);write(size_.workSide);write(random25Flag_);write(rng_);
        out.write(reinterpret_cast<const char*>(workCells_),size_.workSide*size_.workSide*sizeof(WorkCell));
        std::vector<MapCell> cells;CellIterator capture;capture.Reset(cellSlots_,size_.mapWidth,slotStride_);
        while(const auto* cell=capture.Next())cells.push_back(*cell);
        write(uint32_t(cells.size()));out.write(reinterpret_cast<const char*>(cells.data()),cells.size()*sizeof(MapCell));
        write(uint32_t(decorativeTerrain_.size()));out.write(reinterpret_cast<const char*>(decorativeTerrain_.data()),decorativeTerrain_.size());
        write(uint32_t(riverChannelMask_.size()));out.write(reinterpret_cast<const char*>(riverChannelMask_.data()),riverChannelMask_.size());
        write(uint32_t(terrainObjects_.size()));write(uint32_t(startingPoints_.size()));write(uint32_t(placedBridges_.size()));
        const auto scene=CaptureTerrainConnections();const std::wstring statePath=std::wstring(capturePath)+L".state";std::ofstream state(statePath.c_str());
        state<<size_.mapWidth<<' '<<size_.mapHeight<<' '<<baseLevel_<<'\n';
        for(const auto& entry:scene.cells) {
            const auto& c=entry.second;const auto xy=entry.first;const int mark=xy.first+size_.workSide*xy.second;
            state<<xy.first<<' '<<xy.second<<' '<<c.tile<<' '<<c.sub<<' '<<c.level<<' '<<c.ramp<<' '<<c.locked<<' '
                <<(decorativeTerrain_.empty()?0:int(decorativeTerrain_[mark]))<<' '<<c.overlay<<' '<<c.overlayData<<'\n';
        }
        std::printf("WATER-CAPTURE cells=%zu objects=%zu starts=%zu bridges=%zu binary=%d state=%d\n",cells.size(),terrainObjects_.size(),startingPoints_.size(),placedBridges_.size(),out.good()?1:0,state.good()?1:0);
    }
#endif
    CellIterator scan;
    scan.Reset(cellSlots_, size_.mapWidth, slotStride_);
    bool hasWater = false;
    while (const auto* cell = scan.Next()) {
        if (IsWaterTile(cell)) { hasWater = true; break; }
    }
    if (!hasWater) return;

    const int quota = (std::min)(4, 1 + size_.mapWidth * size_.mapHeight * globalOptions_.cliffDensity / 500000);
    // Mainland contacts reserve their bridge approaches before islands use
    // open water. Region assembly has already done that when it calls us.
    int contacts = 0;
    if (!islandsOnly) {
        PlanWaterBridgeBanks(true);
        contacts = BuildCoastalCliffs(quota);
    }
    const int islands = PlaceNativeIslands(quota, true, islandsOnly);
    DiagLog("WATER-CLIFF contacts=%d islands=%d", contacts, islands);
}

int RandomMapGenerator::PlaceNativeIslands(int quota, bool raised, bool standingWaterOnly, NativeIslandPass pass)
{
    using namespace MapGenConnections;
    if (quota <= 0 || shorePieces_ < 0 || waterTileIndex_ < 0) return 0;
    if (standingWaterOnly && (waterSourceCodes_.empty() || (seaWaterCode_ < 0 && lakeSourceCodes_.empty()))) return 0;
    MapGenTiming::Steps timing(raised ? "raised-islands" : "shore-islands");
    const int side = size_.workSide;
    const size_t area = static_cast<size_t>(side) * side;
    const bool offshore = UsesIslandWaterLayout(config_.landType);
    const bool largeLakePass = pass == NativeIslandPass::LargeLake;
    const IslandArt art{shoreTileIndex_, waterCliffsIndex_, shorePieces_, slopeSetPiecesIndex_, WaterFillTile(), rampBaseIndex_};
    std::vector<uint8_t> objects(area), water(area), collar(area);
    for (const auto& object : terrainObjects_) {
        for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
            const int x = object.coords.X + dx, y = object.coords.Y + dy;
            if (x >= 0 && y >= 0 && x < side && y < side) objects[x + side * y] = 1;
        }
    }
    // Production normally supplies single-cell filler before smoothing.
    // A previously textured map can also use complete ordinary water images.
    bool hasWaterImages = false;
    CellIterator cells;
    cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const auto* cell = cells.Next()) {
        const int x = cell->MapCoords & 0xffff;
        const int y = static_cast<uint32_t>(cell->MapCoords) >> 16;
        const int at = x + side * y;
        const int slot = cell->IsoTileTypeIndex - waterTileIndex_ + 1;
        if (slot < 1 || slot > 13 || slot == 7 || slot == 8 || cell->SlopeIndex
            || cell->OverlayTypeIndex >= 0 || cell->Level > kMaxTerrainLevel - (raised ? 4 : 0)
            || (cell->AltFlags & AltCellFlags_ContainsBuilding)) continue;
        const CellStruct coords{static_cast<int16_t>(x), static_cast<int16_t>(y)};
        if (offshore && !raised && !IsWithinUsableArea(coords, false)) continue;
        // Only edited cells need to be paintable. The existing water in
        // the collar can border the playable area or carry a protection bit.
        const auto level = static_cast<uint8_t>(cell->Level + 1);
        collar[at] = level;
        if (objects[at] || WorkAt(x, y).Byte(71)
            || (!decorativeTerrain_.empty() && decorativeTerrain_[at])
            || (!islandSeaLanes_.empty() && islandSeaLanes_[at])
            || (at < static_cast<int>(riverChannelMask_.size()) && riverChannelMask_[at])
            || IsHighWoodBridgeClearance(x, y) || IsWoodBridgeLanding(x, y)
            || IsStartClearArea(x, y) || !IsWithinUsableArea(coords, true)) continue;
        water[at] = level;
        hasWaterImages |= cell->IsoTileTypeIndex != art.water || cell->Height != 0;
    }
    const auto clearance = WaterClearance(water, side);
    struct LakeSpace { int water = 0, room = 0; };
    std::map<int, LakeSpace> lakes;
    if (!offshore && (raised || largeLakePass) && waterSourceCodes_.size() == area)
        for (const int code : lakeSourceCodes_) lakes.try_emplace(code);
    struct Site { XY center; int datum, room; uint32_t rank; };
    std::vector<Site> sites;
    const uint32_t salt = CoordHash(config_.mapRngSeed, globalOptions_.seed04C, raised ? 0x57A7E2u : 0xDEC07u);
    for (int y = 0; y < side; ++y) for (int x = 0; x < side; ++x) {
        const int at = x + side * y;
        if (!lakes.empty() && water[at]) {
            const auto lake = lakes.find(waterSourceCodes_[at]);
            if (lake != lakes.end()) {
                ++lake->second.water;
                lake->second.room = (std::max)(lake->second.room, static_cast<int>(clearance[at]));
            }
        }
        if (clearance[at] < (raised ? 5 : 4)) continue;
        if (standingWaterOnly) {
            const int source = waterSourceCodes_[at];
            if ((seaWaterCode_ < 0 || source != seaWaterCode_)
                && std::find(lakeSourceCodes_.begin(), lakeSourceCodes_.end(), source) == lakeSourceCodes_.end()) continue;
        }
        sites.push_back({{x, y}, water[at] - 1, clearance[at], CoordHash(x, y, salt)});
    }
    int largeLake = -1, lakeArea = 0;
    for (const auto& [code, space] : lakes)
        if (space.water >= 9000 && space.room >= 18 && space.water > lakeArea) {
            largeLake = code;
            lakeArea = space.water;
        }
    const auto onLargeLake = [&](const Site& site) {
        return largeLake > 0 && waterSourceCodes_[site.center.first + side * site.center.second] == largeLake;
    };
    timing.Mark("index-water");
    if (sites.empty()) return 0;
    if (largeLakePass) {
        if (largeLake <= 0 || !playableLakeIslands_.empty()) return 0;
        sites.erase(std::remove_if(sites.begin(), sites.end(), [&](const Site& site) {
            return site.room < 19 || !onLargeLake(site);
        }), sites.end());
        std::sort(sites.begin(), sites.end(), [](const Site& a, const Site& b) {
            return a.room != b.room ? a.room > b.room : a.rank < b.rank;
        });
        const int target = std::clamp(lakeArea / 120, 175, 300);
        const int largeQuota = (std::min)(quota, 1 + lakeArea / 25000);
        std::vector<XY> placed;
        int attempts = 0;
        for (const auto& site : sites) {
            if (static_cast<int>(placed.size()) == largeQuota || attempts == 8) break;
            const auto [x, y] = site.center;
            if (std::any_of(placed.begin(), placed.end(), [&](XY other) {
                const int dx = x - other.first, dy = y - other.second;
                return dx * dx + dy * dy < 44 * 44;
            })) continue;
            const int minimumLand = (std::max)(175, target - attempts++ * 10);
            if (!PlaceDecorativeTerrain(x, y, 2, site.rank, minimumLand, false, nullptr, true)) continue;
            placed.push_back(site.center);
            DiagLog("LAKE-ISLAND type=playable source=%d wet=%d center=%d,%d min=%d",
                largeLake, lakeArea, x, y, minimumLand);
        }
        if (!placed.empty()) connectionRefineValid_[0] = connectionRefineValid_[1] = false;
        timing.Mark("place-playable-lake-islands");
        return static_cast<int>(placed.size());
    }
    std::sort(sites.begin(), sites.end(), [&](const Site& a, const Site& b) {
        // Rank broad water first for cliffs, keeping seeded positions on
        // the plain islands. Every plan has its own exact water footprint.
        return raised && a.room != b.room ? a.room > b.room : a.rank < b.rank;
    });

    const auto catalogue = CaptureTerrainCatalogue();
    std::array<std::vector<IslandPlan>, 5> plans;
    std::vector<IslandPlan> seaPlans;
    const auto compileRaised = [&](Snapshot scene, const IslandRecipe& recipe, unsigned variant) {
        if (scene.cells.empty()) return;
        const auto rampSide = recipe.rampSide;
        auto proof = PrepareRaisedIsland(scene,art,rampSide,variant);
        // Use the production cliff contour proof on this recipe before
        // deriving the optional low shelf from its final native ports.
        if (raised && !proof.HardErrors()) {
            RefineCliffContours(scene,proof,CliffContourPass::Repair,LeavesOpenWater);
            if (rampSide!=IslandSide::None && !IslandRampContoursFit(scene,proof))
                RefineCliffContours(scene,proof,CliffContourPass::CliffDirection,LeavesOpenWater);
        }
        if (!LeavesOpenWater(scene)) {
            DiagLog("NATIVE-ISLAND recipe rejected disconnected water ramp-side=%d",static_cast<int>(rampSide));
            return;
        }
        auto plan = FinishIslandPlan(scene, art, rampSide, proof);
        if (plan.edits.empty() && rampSide != IslandSide::None && !proof.HardErrors()) {
            // Some native approaches connect to a crest that is too small
            // to use. Grow the interior across a compatible seam and keep
            // the approach and all of its tile ports intact.
            const bool alongX = IslandRampSlope(rampSide)%2 != 0;
            for (const int cut : recipe.growthSections) {
                auto expanded = ExtendIslandSection(scene,art,proof,{alongX,cut,3+static_cast<int>(variant%3)});
                if (expanded.cells.empty() || !LeavesOpenWater(expanded)) continue;
                auto checked = Check(expanded);
                plan = FinishIslandPlan(expanded,art,rampSide,checked);
                if (!plan.edits.empty()) {
                    scene = std::move(expanded);
                    proof = std::move(checked);
                    break;
                }
            }
        }
        if (plan.edits.empty()) return;
        const bool originalFits=plan.contoursWithinLimit;
        auto& choices = plans[static_cast<int>(rampSide)];
        choices.push_back(std::move(plan));
        if (const int slope = IslandRampSlope(rampSide); raised && slope && recipe.treadLanes < 5) {
            const auto kit = NativeCliffRamp(art.ramp,art.tread,slope,recipe.treadLanes);
            const auto flank = std::find_if(proof.pieces.begin(),proof.pieces.end(),[&](const Placement& p) {
                return p.complete && p.tile == kit.flanks.front().tile;
            });
            if (flank != proof.pieces.end()) {
                const bool alongX = slope%2 == 0;
                const XY origin{flank->x,flank->y};
                if (!originalFits && !IslandRampContoursFit(scene,proof)) {
                    // A touching pair can run out of cliff length at its
                    // shoulder before any shore or road is reserved. Refit
                    // the actual native descent on this island's own crest.
                    const int sign=slope>2 ? 1 : -1;
                    const int edge=sign>0 ? -1 : 4;
                    const XY upper{origin.first+(alongX ? 3 : edge),origin.second+(alongX ? edge : 3)};
                    const CellStruct downhill{static_cast<int16_t>(alongX ? 0 : sign),
                        static_cast<int16_t>(alongX ? sign : 0)};
                    const int first=(variant&1) ? 1 : -1;
                    const auto fitDescent=[&](const Snapshot& prototype) {
                        for (const int shift : {0,first,-first}) {
                        const XY landing{upper.first+shift*alongX,upper.second+shift*!alongX};
                        const auto crest=prototype.cells.find(landing);
                        if (crest==prototype.cells.end() || crest->second.level!=4 || crest->second.ramp) continue;
                        for (const auto [lanes,stagger] : {XY{1,first},XY{1,-first},XY{2,first},XY{2,-first}}) {
                            Snapshot fitted;
                            if (!StageCliffDescentVariant(prototype,landing,downhill,0,fitted,true,nullptr,lanes,stagger)
                                || !LeavesOpenWater(fitted)) continue;
                            auto shaped=FinishIslandPlan(fitted,art,rampSide,Check(fitted));
                            if (shaped.edits.empty() || !shaped.contoursWithinLimit) continue;
                            choices.push_back(std::move(shaped));
                            return true;
                        }
                        }
                        return false;
                    };
                    if (!fitDescent(scene)) {
                        const auto shelf=ExtendIslandShelf(scene,art,proof,static_cast<unsigned>(rampSide));
                        if (!shelf.cells.empty()) fitDescent(shelf);
                    }
                }
                for (const int lanes : {5,3}) {
                    if (lanes<=recipe.treadLanes) continue;
                    const IslandSlice section{alongX,(alongX ? flank->x : flank->y)+3,lanes-recipe.treadLanes,
                        slope,origin,recipe.treadLanes,1};
                    auto wide=ExtendIslandSection(scene,art,proof,section);
                    if (wide.cells.empty()) continue;
                    auto wideProof=PrepareRaisedIsland(wide,art,rampSide,variant);
                    VaryIslandTread(wide,wideProof,art,slope,lanes,origin,variant);
                    auto wider=FinishIslandPlan(wide,art,rampSide,wideProof);
                    if (wider.edits.empty() || !wider.contoursWithinLimit || !LeavesOpenWater(wide)) continue;
                    choices.push_back(std::move(wider));
                    break;
                }
            }
        }
        // Choose a low shelf independently from the ramp direction. A
        // ring only offers edges with matching native straight end ports.
        for (unsigned shift = 0; shift < 4; ++shift) {
            const unsigned direction = (variant + shift) % 4;
            if (direction == static_cast<unsigned>(rampSide)) continue;
            const auto extended = ExtendIslandShelf(scene, art, proof, direction);
            if (extended.cells.empty() || !LeavesOpenWater(extended)) continue;
            auto shaped = FinishIslandPlan(extended, art, rampSide, Check(extended));
            if (shaped.edits.empty()) continue;
            shaped.shelfSide = static_cast<IslandSide>(direction);
            choices.push_back(std::move(shaped));
            break;
        }
    };
    std::array<bool,5> prepared{};
    const auto prepareRaised = [&](IslandSide direction) {
        auto& ready = prepared[static_cast<int>(direction)];
        if (!raised || ready) return;
        ready = true;
        MapGenTiming::Steps recipes("raised-island-recipes",static_cast<int>(direction));
        // A basin normally places two different faces. Compile another
        // direction only if those footprints cannot fit its actual water.
        unsigned recipeIndex = 0;
        for (const auto& recipe : raisedIslandRecipes) {
            if (!offshore && waterAmount_ < 55
                && recipe.rampSide != IslandSide::None) continue;
            const auto variant = salt+recipeIndex++;
            if (recipe.rampSide == direction) compileRaised(LayIslandRecipe(catalogue,art,recipe),recipe,variant);
        }
        recipes.Mark("prepare-direction");
    };
    if (!raised) {
        auto& ordinary = plans[static_cast<int>(IslandSide::None)];
        const auto addShorePlan = [&](const Snapshot& scene, const Audit& proof, std::vector<IslandPlan>& choices) {
            if (scene.cells.empty() || proof.HardErrors() || !LeavesOpenWater(scene)) return false;
            auto plan = FinishIslandPlan(scene,art,IslandSide::None,proof);
            if (!HasAllowedShoreOutline(scene,plan,proof)) return false;
            choices.push_back(std::move(plan));
            return true;
        };
        for (const auto& recipe : shoreIslandRecipes) {
            const auto scene = LayIslandRecipe(catalogue,art,recipe);
            if (!scene.cells.empty()) addShorePlan(scene,Check(scene),offshore ? seaPlans : ordinary);
        }
        const auto smallest = LayShoreIslandBase(catalogue,art,4,4);
        if (!smallest.cells.empty()) addShorePlan(smallest,Check(smallest),offshore ? seaPlans : ordinary);
        if (offshore) {
            // A flat offshore interior can host a foundation or a gem patch.
            // Size the core for that use, then grow independent shelves
            // from whole native runs. A one-cell notch on a rectangle still
            // fails the same silhouette test used by the smaller islands.
            for (int variant = 0; variant < 4; ++variant) {
                const auto rank = CoordHash(variant,0,salt);
                const int width = 12+static_cast<int>(rank%3);
                const int height = 12+static_cast<int>((rank>>8)%3);
                auto scene = LayShoreIslandBase(catalogue,art,width,height);
                if (scene.cells.empty()) continue;
                auto proof = Check(scene);
                for (unsigned step = 0; step < 4; ++step) {
                    const unsigned direction = ((rank>>16)+step)%4;
                    auto shelf = ExtendIslandShelf(scene,art,proof,direction,2);
                    if (shelf.cells.empty()) continue;
                    scene = std::move(shelf);
                    proof = Check(scene);
                    if (step && addShorePlan(scene,proof,ordinary)) break;
                }
                if (!ordinary.empty()) break;
            }
        }
    }
    timing.Mark("prepare-layouts");
    if (decorativeTerrain_.empty()) decorativeTerrain_.resize(area);
    std::vector<std::pair<XY, IslandSide>> placed;
    const auto completeWaterImage = [&](int x, int y, int level, std::vector<MapCell*>& reset) {
        const auto* cell = GetCellAt(x, y);
        if (cell->IsoTileTypeIndex == art.water && !cell->Height) return true;
        const int tile = cell->IsoTileTypeIndex;
        const auto* attr = TileCellAttrAt(tile, cell->Height);
        if (!attr || !attr->hasFrame || attr->cellsInX < 1 || attr->cellsInY < 1) return false;
        const int ax = x - cell->Height % attr->cellsInX, ay = y - cell->Height / attr->cellsInX;
        for (int dy = 0; dy < attr->cellsInY; ++dy) for (int dx = 0; dx < attr->cellsInX; ++dx) {
            const int sub = dx + attr->cellsInX * dy;
            if (!TileCellHasFrame(tile, sub)) continue;
            const int px = ax + dx, py = ay + dy;
            auto* member = GetCellAt(px, py);
            if (!member || member->IsoTileTypeIndex != tile || member->Height != sub
                || water[px + side * py] != level + 1) return false;
            reset.push_back(member);
        }
        return true;
    };
    const auto fits = [&](const Site& site, const IslandPlan& plan, std::vector<MapCell*>& resetWater) {
        const int x = site.center.first - plan.center.first, y = site.center.second - plan.center.second;
        resetWater.clear();
        for (const auto at : plan.waterRoom) {
            const int px = x + at.first, py = y + at.second;
            if (px < 0 || py < 0 || px >= side || py >= side || collar[px + side * py] != site.datum + 1)
                return false;
        }
        for (const auto& edit : plan.edits) {
            const int px = x + edit.first.first, py = y + edit.first.second;
            if (water[px + side * py] != site.datum + 1
                || (hasWaterImages && !completeWaterImage(px, py, site.datum, resetWater))) return false;
        }
        return true;
    };
    const auto growAt = [&](const Site& site, const IslandPlan& base, IslandSide rampSide,
                            const auto& accepts) -> IslandPlan {
        const auto seed = CoordHash(site.center.first,site.center.second,salt ^ 0x6C971u);
        const auto finish = [&](Snapshot scene) {
            if (scene.cells.empty() || !LeavesOpenWater(scene)) return IslandPlan{};
            if (!raised && offshore) SetIslandInterior(scene);
            const auto proof = Check(scene);
            auto plan = FinishIslandPlan(scene,art,rampSide,proof);
            if (plan.edits.empty() || !plan.contoursWithinLimit || (!raised && !HasAllowedShoreOutline(scene,plan,proof)) || !accepts(plan))
                return IslandPlan{};
            return plan;
        };
        if (rampSide == IslandSide::None) {
            const int room = (std::min)(site.room,14);
            auto scene = OpenIslandCanvas(catalogue,art.water,2*room+1,2*room+1);
            const int maxLand = std::clamp((room - 3) * (room - 3),30,106);
            const int minimum = raised ? 18 + static_cast<int>((seed >> 8) % (maxLand - 17))
                : base.land <= 16 ? (std::min)(base.land,12) : base.land;
            if (GrowConnectedMicro(room,room,raised ? 3 : 2,seed,minimum,base.narrowShore,nullptr,false,&scene)) {
                auto plan = finish(std::move(scene));
                if (!plan.edits.empty()) return plan;
            }
        }

        // Larger rings and ramp mouths start from compatible native pieces.
        // Draw the construction axis, seam and added ground separately at
        // each site. Only whole TMP images move, and the open-water margin
        // and the resulting ports are checked before accepting the shape.
        auto [left,top] = base.edits.front().first;
        int right = left, bottom = top;
        for (const auto& [at,cell] : base.edits) {
            left = (std::min)(left,at.first);
            top = (std::min)(top,at.second);
            right = (std::max)(right,at.first);
            bottom = (std::max)(bottom,at.second);
        }
        const int width = right-left+1, height = bottom-top+1;
        auto scene = OpenIslandCanvas(catalogue,art.water,width,height);
        for (const auto& [at,cell] : base.edits)
            scene.cells.at({at.first-left,at.second-top}) = cell;
        const auto proof = Check(scene);
        for (unsigned attempt = 0; attempt < 8; ++attempt) {
            const bool alongX = ((seed+attempt)&1u) == 0;
            const int span = alongX ? width : height;
            if (span < 6) continue;
            const auto roll = CoordHash(attempt,base.land,seed);
            const int cut = 2+static_cast<int>((roll>>8)%(span-4));
            const int added = 1+static_cast<int>((roll>>16)%5);
            auto plan = finish(ExtendIslandSection(scene,art,proof,{alongX,cut,added}));
            if (!plan.edits.empty()) return plan;
        }
        return {};
    };
    const auto commit = [&](const Site& site, const IslandPlan& plan, IslandSide rampSide,
                            const std::vector<MapCell*>& resetWater, bool lakeProof, bool grown) {
        const int x = site.center.first - plan.center.first, y = site.center.second - plan.center.second;
        const int island = 1 + site.center.first + side*site.center.second;
        if (lakeProof) {
            const auto original = CaptureTerrainConnections();
            auto trial = original;
            for (const auto* cell : resetWater) {
                const int px = cell->MapCoords & 0xffff;
                const int py = static_cast<uint32_t>(cell->MapCoords) >> 16;
                auto& waterCell = trial.cells.at({px, py});
                waterCell.tile = art.water;
                waterCell.sub = 0;
            }
            for (const auto& edit : plan.edits) {
                auto& dest = trial.cells.at({x + edit.first.first, y + edit.first.second});
                const auto& source = edit.second;
                dest.tile = source.tile;
                dest.sub = source.sub;
                dest.level = site.datum + source.level;
                dest.ramp = source.ramp;
                dest.sand = source.sand;
            }
            if (!WaterLandformsIntact(trial)
                || !PreservesHardConstraints(original, trial, Check(original), Check(trial))) return false;
        }
        Snapshot shoreArt;
        if (!raised) {
            // Only the chosen ring and its open-water collar take part in
            // the strip fit. Translate first so variants use the final map
            // position, then install the accepted subframes in one write.
            shoreArt = catalogue;
            shoreArt.baseLevel = 0;
            shoreArt.mapWidth = shoreArt.mapHeight = 0;
            shoreArt.localSize = {};
            TerrainCells::Entries window;
            window.reserve(plan.waterRoom.size());
            for (const auto& [px,py] : plan.waterRoom)
                window.emplace_back(XY{x+px,y+py},Cell{art.water});
            shoreArt.cells.Assign(std::move(window));
            for (const auto& [at,cell] : plan.edits)
                shoreArt.cells.at({x+at.first,y+at.second}) = cell;
            if (!FinishIslandShoreStrips(shoreArt)) shoreArt.cells.clear();
        }
        // The native plan was proved in the open-water
        // neighbourhood admitted by fits(). Commit without
        // rerouting or shoreline repair.
        // Convert any replaced water image as a whole so its tails
        // outside the island remain valid single-cell water.
        for (auto* cell : resetWater) {
            cell->IsoTileTypeIndex = art.water;
            cell->Height = 0;
        }
        for (const auto& edit : plan.edits) {
            const int px = x + edit.first.first, py = y + edit.first.second;
            auto* cell = GetCellAt(px, py);
            const auto& terrain = shoreArt.cells.empty() ? edit.second : shoreArt.cells.at({px,py});
            cell->IsoTileTypeIndex = terrain.tile;
            cell->Height = static_cast<uint8_t>(terrain.sub);
            cell->Level = site.datum + terrain.level;
            cell->SlopeIndex = static_cast<uint8_t>(terrain.ramp);
            const int at = px + side * py;
            decorativeTerrain_[at] |= raised ? WaterCliffIslandMark : 3;
            if (offshore && !terrain.ramp && (IsPlaceholderTile(cell) || IsGreenGroundTile(cell)))
                offshoreIslandFloors_.emplace(XY{px,py}, island);
            WorkAt(px, py).Byte(69) = 1;
            WorkAt(px, py).data[16] = -1;
            water[at] = collar[at] = 0;
        }
        placed.emplace_back(site.center, rampSide);
        DiagLog("NATIVE-ISLAND center=%d,%d ramp-side=%d shelf-side=%d land=%d cells=%zu grown=%d",
            site.center.first,site.center.second,static_cast<int>(rampSide),static_cast<int>(plan.shelfSide),
            plan.land,plan.edits.size(),grown);
        return true;
    };
    const auto place = [&](IslandSide rampSide, const std::vector<IslandPlan>& alternatives,
                           const auto& acceptSite, const auto& acceptPlan, bool lakeProof = false) -> int {
        if (alternatives.empty()) return -1;
        std::vector<MapCell*> baseWater, grownWater, compactWater;
        const Site* compactSite = nullptr;
        size_t compactIndex = 0, growthMisses = 0;
        const size_t growthBudget = raised ? 4 : 2;
        for (const auto& site : sites) {
            if (!acceptSite(site)) continue;
            for (size_t i = 0; i < alternatives.size(); ++i) {
                const auto index = (site.rank+i)%alternatives.size();
                const auto& base = alternatives[index];
                if(!base.contoursWithinLimit && growthMisses>=growthBudget) continue;
                if (!acceptPlan(base,index) || !fits(site,base,baseWater)) continue;
                if (lakeProof) {
                    if (base.contoursWithinLimit && commit(site,base,rampSide,baseWater,true,false)) return static_cast<int>(index);
                    continue;
                }
                auto generated = growAt(site,base,rampSide,[&](const IslandPlan& plan) {
                    return acceptPlan(plan,index) && fits(site,plan,grownWater);
                });
                if (!generated.edits.empty()) {
                    commit(site,generated,rampSide,grownWater,false,true);
                    return static_cast<int>(index);
                }
                // Compare another independently seeded proposal when this
                // water pocket can fit only the compact ring. Keep its
                // proof as a fallback if the nearby choices are tight too.
                if (!compactSite && base.contoursWithinLimit) {
                    compactSite = &site;
                    compactIndex = index;
                    compactWater = baseWater;
                }
                ++growthMisses;
                if(!base.contoursWithinLimit) continue;
                break;
            }
            if (growthMisses >= growthBudget) break;
        }
        if (compactSite) {
            commit(*compactSite,alternatives[compactIndex],rampSide,compactWater,false,false);
            return static_cast<int>(compactIndex);
        }
        return -1;
    };
    const auto placeNative = [&](IslandSide rampSide, int minimumLand, bool narrow, int spacing) {
        const auto spaced = [&](const Site& site) {
            return std::none_of(placed.begin(), placed.end(), [&](const auto& previous) {
                const int dx = std::abs(site.center.first - previous.first.first);
                const int dy = std::abs(site.center.second - previous.first.second);
                return raised ? (std::max)(dx, dy) < spacing : dx * dx + dy * dy <= spacing * spacing;
            });
        };
        if (raised && rampSide == IslandSide::None) {
            // Uninhabited raised islands grow their own body. The ramp
            // recipes below serve playable landings with native tread.
            int tried = 0;
            std::vector<MapCell*> waterImages;
            for (const auto& site : sites) {
                if (!spaced(site) || site.room < 6) continue;
                const int room = (std::min)(site.room,16);
                const uint32_t seed = CoordHash(site.center.first,site.center.second,salt ^ 0x6C971u);
                const int capacity = std::clamp((room-3)*(room-3),28,126);
                const int area = 24+static_cast<int>((seed >> 8) % (capacity-23));
                for (int target : {area,(std::max)(24,area*2/3)}) {
                    auto scene = OpenIslandCanvas(catalogue,art.water,2*room+1,2*room+1);
                    if (!GrowConnectedMicro(room,room,3,seed,target,false,nullptr,false,&scene) || !LeavesOpenWater(scene)) continue;
                    auto plan = FinishIslandPlan(scene,art,rampSide,Check(scene));
                    if (plan.edits.empty() || !plan.contoursWithinLimit || plan.land < minimumLand
                        || !fits(site,plan,waterImages)) continue;
                    DiagLog("NATIVE-ISLAND-FIELD center=%d,%d seed=%u room=%d requested-floor=%d",site.center.first,site.center.second,seed,room,target);
                    return commit(site,plan,rampSide,waterImages,false,true);
                }
                if (++tried == 6) break;
            }
            return false;
        }
        prepareRaised(rampSide);
        const auto& alternatives = plans[static_cast<int>(rampSide)];
        return place(rampSide,alternatives,spaced,[&](const IslandPlan& plan, size_t) {
            const bool needsClearing = offshore && !raised && placed.empty() && minimumLand >= 36;
            return plan.land >= minimumLand && (!narrow || plan.narrowShore)
                && (!needsClearing || plan.hasClearing);
        }) >= 0;
    };
    if (raised) {
        if (largeLake > 0) {
            const int target = std::clamp(lakeArea / 63, 390, 550);
            for (const auto& recipe : raisedIslandRecipes) {
                if (!recipe.growthSections.size()) continue;
                auto plan = CompileLargeLakeCliff(catalogue, art, recipe, target, salt);
                if (plan.edits.empty()) continue;
                std::vector<IslandPlan> options;
                options.push_back(std::move(plan));
                if (place(recipe.rampSide, options, [&](const Site& site) {
                    return site.room >= 17 && onLargeLake(site);
                }, [](const IslandPlan&, size_t) { return true; }, true) < 0) continue;
                DiagLog("LAKE-ISLAND type=cliff source=%d wet=%d land=%d",
                    largeLake, lakeArea, options.front().land);
                break;
            }
        }
        const unsigned firstSide = (salt >> 16) % 4;
        const int rampQuota = (std::min)(quota, 2);
        for (int index = static_cast<int>(placed.size()); index < rampQuota; ++index) {
            std::array<unsigned, 4> order{firstSide, (firstSide + 1) % 4, (firstSide + 2) % 4, (firstSide + 3) % 4};
            if (!placed.empty()) {
                const auto previous = static_cast<unsigned>(placed.back().second);
                // Prefer a different axis as well as a different cliff face on
                // the companion. Only the room in the basin can overrule it.
                const unsigned across = 3 - previous;
                order = {across, (previous + 2) % 4, (across + 2) % 4, previous};
            }
            bool found = false;
            for (const unsigned direction : order) {
                found = placeNative(static_cast<IslandSide>(direction), 0, false, 45);
                if (found) break;
            }
            if (!found) break;
        }
        const int fallbackQuota = placed.empty() ? quota : rampQuota;
        const int spacing = placed.empty() ? 24 : 45;
        while (static_cast<int>(placed.size()) < fallbackQuota && placeNative(IslandSide::None, 0, false, spacing)) {}
    } else {
        if (offshore) placeNative(IslandSide::None, 36, false, 30);
        if (!seaPlans.empty()) {
            constexpr int anyLand = (std::numeric_limits<int>::max)();
            const auto placeSeaIsland = [&](int minimumLand, int maximumLand, int closest, int farthest) {
                const int choice = place(IslandSide::None, seaPlans, [&](const Site& site) {
                    const int at = site.center.first + side * site.center.second;
                    if (seaWaterCode_ > 0 && !waterSourceCodes_.empty() && waterSourceCodes_[at] != seaWaterCode_)
                        return false;
                    int distance = (std::numeric_limits<int>::max)();
                    for (const auto& previous : placed) {
                        const int dx = site.center.first - previous.first.first;
                        const int dy = site.center.second - previous.first.second;
                        distance = (std::min)(distance, dx * dx + dy * dy);
                    }
                    return distance >= closest * closest && (!farthest || distance <= farthest * farthest);
                }, [&](const IslandPlan& plan, size_t) {
                    return plan.land >= minimumLand && plan.land <= maximumLand;
                });
                return choice >= 0;
            };

            // A smaller island can accompany the first large island. The
            // remaining sites are scattered using wider, seed-driven spacing.
            const int spread = 29 + static_cast<int>((salt >> 10) % 9);
            if (placed.empty()) placeSeaIsland(27, anyLand, 0, 0);
            if (!placed.empty() && quota >= 3) {
                const int close = 12 + static_cast<int>((salt >> 3) % 5);
                placeSeaIsland(0, 20, close, close + 9);
            }
            while (static_cast<int>(placed.size()) < quota
                && (placeSeaIsland(0, anyLand, spread, 0) || placeSeaIsland(0, anyLand, 16, 0))) {}
            if (static_cast<int>(placed.size()) < quota) {
                auto& ordinary = plans[static_cast<int>(IslandSide::None)];
                for (auto& plan : seaPlans) ordinary.push_back(std::move(plan));
            }
        }
        if (static_cast<int>(placed.size()) < quota) placeNative(IslandSide::None, 6, true, 38);
        for (const int minimum : {12, 8, 4})
            while (static_cast<int>(placed.size()) < quota && placeNative(IslandSide::None, minimum, false, 38)) {}
        decorativeIslands_ += static_cast<int>(placed.size());
    }
    if (!placed.empty()) connectionRefineValid_[0] = connectionRefineValid_[1] = false;
    DiagLog("NATIVE-ISLAND choices east=%zu south=%zu west=%zu north=%zu flat=%zu sites=%zu sea=%zu",
        plans[0].size(), plans[1].size(), plans[2].size(), plans[3].size(), plans[4].size(), sites.size(), seaPlans.size());
    timing.Mark("place-layouts");
    return static_cast<int>(placed.size());
}
