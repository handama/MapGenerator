#include "pch.h"
#include "MapGen.h"
#include "MapGenHighwayGeometry.h"
#include "MapGenWoodBridges.h"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace
{
    using namespace MapGenConnections;
    using namespace MapGenHighways;

    bool OnlyPendingWaterfallWalls(const Audit& audit)
    {
        return std::all_of(audit.issues.begin(),audit.issues.end(),[](const Issue& issue) {
            return !issue.hard || issue.code == "unpainted_height_edge" || issue.code == "cliff_port";
        });
    }

    XY OnLine(bool alongX, int station, int line)
    {
        return alongX ? XY{station,line} : XY{line,station};
    }

    std::vector<int8_t> HighwayShoreLevels(const Snapshot& scene, int side)
    {
        std::vector<int8_t> levels(static_cast<size_t>(side) * side, -1);
        for (const auto& entry : scene.cells) {
            const auto art = scene.shapes.find(entry.second.tile);
            if (art == scene.shapes.end() || art->second.kind != Kind::Shore) continue;
            for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
                const XY at{entry.first.first + dx, entry.first.second + dy};
                if (!scene.cells.count(at)) continue;
                auto& level = levels[at.first + side * at.second];
                level = (std::max)(level, static_cast<int8_t>(entry.second.level));
            }
        }
        return levels;
    }

    bool HighwayNeedsShoreSetback(int roadLevel, int shoreLevel)
    {
        return shoreLevel >= 0 && RoadNeedsShoreSetback(roadLevel, shoreLevel, true);
    }

    bool WetHighwayShore(const Shape& shape, const Cell& cell)
    {
        return std::any_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& f) {
            return f.sub == cell.sub && (f.terrain == 9 || f.terrain == 10);
        });
    }

    struct RoadSurface
    {
        int level = -1;
        int slope = 0;
        bool Flat() const { return level >= 0 && !slope; }
        int Entry() const { return level + (slope >= 3); }
        int Exit() const { return level + (slope == 1 || slope == 2); }
        bool Follows(const RoadSurface& prior, int direction = 1) const
        {
            if (level < 0) return false;
            if (prior.level < 0) return true;
            if (direction < 0)
                return Exit() == prior.Entry() && !HasSharpGradeReversal(prior.Exit(), Exit(), Entry());
            return Entry() == prior.Exit() && !HasSharpGradeReversal(prior.Entry(), Entry(), Exit());
        }
    };

    struct Bridge
    {
        bool alongX, elevated;
        int line, first, last, level, water;
        size_t source; // Index in the corresponding native bridge survey.
    };
    constexpr int BridgeApron = MapGenBridgeTiles::ApproachRows(true);
    constexpr int LowHighwayBridgeSaving = 20;

    template<typename Row>
    bool BridgeApronsFit(const Bridge& bridge, const Row& row)
    {
        for (const int outward : {-1,1}) {
            RoadSurface prior{bridge.level, 0};
            for (int n = 0; n < BridgeApron; ++n) {
                const int station = (outward < 0 ? bridge.first : bridge.last)+outward*n;
                const auto land = row(bridge.alongX,bridge.line,station,n == 0);
                // The native landing stays flat. Rows farther from the deck
                // can climb or descend on a matching three-lane tread.
                if ((!n && !land.Flat()) || !land.Follows(prior, outward)) return false;
                prior = land;
            }
        }
        return true;
    }

    struct Corridor
    {
        bool alongX;
        int line, first, last;
        int rank, grades;
        bool openFirst, openLast;
        std::vector<int> bridges;
        int grade = -1;
        int Size() const { return last - first + 1; }
    };

    struct Junction
    {
        XY center;
        int level;
        const Piece* piece;
    };

    struct HighwayCoverage
    {
        explicit HighwayCoverage(const MapSizeResult& size)
            : left(1-size.mapWidth), right(size.mapWidth-1),
              top(size.mapWidth+1), bottom(size.mapWidth+2*size.mapHeight),
              interior((std::max)(5, (std::min)(size.width, size.height)/4)) {}

        int Depth(bool alongX, int line, int first, int last) const
        {
            // Along an axis, distance into the playable diamond rises and
            // then falls. Its maximum lies at the line's clipped midpoint.
            const int enter = (std::max)(top-line, alongX ? left+line : line-right);
            const int leave = (std::min)(bottom-line, alongX ? right+line : line-left);
            const int peak = (std::min)(last, (std::max)(first, (enter+leave)/2));
            return (std::min)(peak-enter, leave-peak);
        }
        int Depth(const Corridor& c) const { return Depth(c.alongX, c.line, c.first, c.last); }

        // Close the proposed centerline along the map border for a cheap
        // area estimate. The finished pavement is measured in actual cells.
        double SmallerSide(const std::vector<Corridor>& legs) const
        {
            if (legs.empty() || legs.size() > 5) return 0;
            const auto endpoint = [](const Corridor& c, bool first) {
                return OnLine(c.alongX, first ? c.first : c.last, c.line);
            };
            std::vector<XY> points;
            std::array<bool, 5> used{};
            size_t next = 0;
            bool first = true;
            for (; next < legs.size(); ++next) {
                if (legs[next].openFirst || legs[next].openLast) {
                    first = legs[next].openFirst;
                    break;
                }
            }
            if (next == legs.size()) return 0;
            points.push_back(endpoint(legs[next], first));
            for (size_t i = 0; i < legs.size(); ++i) {
                const auto& leg = legs[next];
                used[next] = true;
                points.push_back(endpoint(leg, !first));
                if (i + 1 == legs.size()) {
                    if (!(first ? leg.openLast : leg.openFirst)) return 0;
                    break;
                }
                next = 0;
                for (; next < legs.size(); ++next) {
                    if (used[next]) continue;
                    if (endpoint(legs[next], true) == points.back()) { first = true; break; }
                    if (endpoint(legs[next], false) == points.back()) { first = false; break; }
                }
                if (next == legs.size()) return 0;
            }
            for (auto& xy : points) xy = {xy.first - xy.second, xy.first + xy.second};
            const int l = left-1, r = right+1, t = top-1, b = bottom+1;
            const auto extend = [&](XY at, XY toward) {
                const int u = at.first > toward.first ? 1 : -1;
                const int v = at.second > toward.second ? 1 : -1;
                const int length = (std::min)(u > 0 ? r-at.first : at.first-l, v > 0 ? b-at.second : at.second-t);
                return XY{at.first+u*length, at.second+v*length};
            };
            const XY start = extend(points.front(), points[1]);
            const XY finish = extend(points.back(), points[points.size()-2]);
            const int w = r-l, h = b-t, perimeter = 2*(w+h);
            const auto borderStation = [&](XY p) {
                if (p.second == t) return p.first-l;
                if (p.first == r) return w+p.second-t;
                if (p.second == b) return w+h+r-p.first;
                return 2*w+h+b-p.second;
            };
            const auto cross = [](XY a, XY b) { return 1LL*a.first*b.second - 1LL*a.second*b.first; };
            long long twice = cross(start, points.front()) + cross(points.back(), finish);
            for (size_t i = 1; i < points.size(); ++i) twice += cross(points[i-1], points[i]);
            const int from = borderStation(finish);
            int to = borderStation(start);
            if (to <= from) to += perimeter;
            const std::array<XY, 4> corners{{{l,t}, {r,t}, {r,b}, {l,b}}};
            XY previous = finish;
            for (int cycle = 0; cycle < 2; ++cycle) for (const auto corner : corners) {
                const int station = borderStation(corner) + cycle*perimeter;
                if (from < station && station < to) { twice += cross(previous,corner); previous = corner; }
            }
            twice += cross(previous, start);
            const double share = std::abs(twice) / (2.0*w*h);
            return (std::min)(share, 1.0-share);
        }

        int left, right, top, bottom, interior;
    };

    int HighwayQuota(int width, int height, int density, uint32_t seed)
    {
        const int scaled = static_cast<int>(std::lround((4.4 + (seed & 1)*0.4)
            * std::sqrt(static_cast<double>(width)*height/9600.0)));
        const int capacity = (std::min)(8, (std::max)(1, scaled));
        return (capacity*density + static_cast<int>((seed >> 8)%100))/100;
    }

    template<typename Ground>
    RoadSurface HighwayRow(bool alongX, int line, int station, const Ground& ground)
    {
        const auto center = ground(OnLine(alongX, station, line));
        if (center.slope && center.slope%2 != (alongX ? 1 : 0)) return {};
        for (const int lane : {-1, 1}) {
            const auto edge = ground(OnLine(alongX, station, line+lane));
            if (edge.level != center.level || edge.slope != center.slope) return {};
        }
        return center;
    }

    bool HighwayEndFacesRamp(const Snapshot& scene, bool alongX, int line, int station, int direction)
    {
        for (int lane = -1; lane <= 1; ++lane) {
            const auto cell = scene.cells.find(OnLine(alongX,station+direction,line+lane));
            if (cell == scene.cells.end()) continue;
            const auto art = scene.shapes.find(cell->second.tile);
            if (art != scene.shapes.end() && art->second.kind == Kind::Ramp) return true;
            const int ramp = cell->second.ramp;
            if (ramp > 0 && ramp <= 4 && ramp%2 == (alongX ? 1 : 0)) return true;
        }
        return false;
    }

    template<typename Ground, typename Present>
    int HighwayEdgeReach(bool alongX, int line, int station, int direction, int level,
                         const Ground& ground, const Present& present)
    {
        // The hidden border clips the three lanes at different stations.
        // Uphold the same grade all the way to the physical map boundary.
        for (int step = 1; step <= 3; ++step) {
            const int next = station + direction*step;
            int lanes = 0;
            for (int lane = -1; lane <= 1; ++lane) {
                const auto at = OnLine(alongX, next, line+lane);
                if (!present(at)) continue;
                const auto cell = ground(at);
                if (!cell.Flat() || cell.level != level) return -1;
                ++lanes;
            }
            if (lanes == 0) return step-1;
            if (lanes == 3) break;
        }
        return -1;
    }

    struct RoadEnd
    {
        int station, clip, grades;
        bool Open() const { return clip >= 0; }
        int Last(int direction) const { return station+direction*(std::max)(0,clip); }
    };

    template<typename Row, typename Ground, typename Present>
    RoadEnd FollowHighwayGround(bool alongX, int line, int from, int direction,
                                const Row& row, const Ground& ground, const Present& present)
    {
        RoadEnd end{from,-1,0};
        auto prior = row(alongX,line,from);
        if (prior.level < 0) return end;
        int grades = 0;
        for (int station = from+direction;; station += direction) {
            const auto land = row(alongX,line,station);
            if (!land.Follows(prior, direction)) break;
            prior = land;
            if (land.Flat()) end = {station,-1,grades};
            else ++grades;
        }
        end.clip = HighwayEdgeReach(alongX,line,end.station,direction,row(alongX,line,end.station).level,ground,present);
        return end;
    }

    int HighwayBendSlot(bool east, bool south)
    {
        return south ? (east ? 13 : 10) : (east ? 9 : 12);
    }

    bool TrimAtCrossing(Corridor& c, const Corridor& other, bool keepFirst)
    {
        const int cross = other.line;
        if (c.alongX == other.alongX || c.line < other.first || c.line > other.last
            || cross < c.first || cross > c.last || (keepFirst ? cross-c.first : c.last-cross) < 3) return false;
        if (keepFirst) { c.last = cross; c.openLast = false; }
        else { c.first = cross; c.openFirst = false; }
        return true;
    }

    int HighwayEndpointSpan(const std::vector<Corridor>& legs)
    {
        XY first{};
        bool found = false;
        for (const auto& leg : legs) for (bool start : {true,false}) {
            if (!(start ? leg.openFirst : leg.openLast)) continue;
            const auto end = OnLine(leg.alongX,start ? leg.first : leg.last,leg.line);
            if (found) return std::abs(end.first-first.first)+std::abs(end.second-first.second);
            first = end;
            found = true;
        }
        return 0;
    }

    using RoadEdits = std::map<XY, Cell>;

    void ApplyHighwayBank(Snapshot& terrain, const RoadEdits& formation, XY origin, int datum)
    {
        for (const auto& edit : formation) {
            auto& cell = terrain.cells.at({origin.first+edit.first.first,origin.second+edit.first.second});
            cell.tile = edit.second.tile;
            cell.sub = edit.second.sub;
            cell.level = datum+edit.second.level;
            cell.ramp = edit.second.ramp;
        }
    }

    bool StampHighwayImage(const Snapshot& scene, RoadEdits& edits, int tile, XY origin, int level, bool clip)
    {
        const auto art = scene.roadShapes.find(tile);
        if (art == scene.roadShapes.end()) return false;
        for (const auto& frame : art->second.frames) {
            const XY at{origin.first+frame.x, origin.second+frame.y};
            const auto before = scene.cells.find(at);
            if (before == scene.cells.end()) {
                if (!clip || !OutsideMap(scene, at)) return false;
                continue;
            }
            auto cell = before->second;
            cell.tile = tile; cell.sub = frame.sub; cell.level = level+frame.z; cell.ramp = frame.ramp;
            cell.locked = true;
            if (!edits.emplace(at, cell).second) return false;
        }
        return true;
    }

    struct LakeRelay
    {
        int length;
        RoadEdits cells;
        std::set<XY> collar;
    };

    bool AddRelayImage(LakeRelay& relay, const ShapeCatalogue& family, bool alongX, int tile, int station, int lane, int level = 0)
    {
        const auto art = family.find(tile);
        if (art == family.end() || art->second.frames.empty()) return false;
        const auto origin = OnLine(alongX,station,lane);
        for (const auto& frame : art->second.frames)
            if (!relay.cells.emplace(XY{origin.first+frame.x,origin.second+frame.y},
                Cell{tile,frame.sub,level+frame.z,frame.ramp}).second) return false;
        return true;
    }

    void ReserveRelayCollar(LakeRelay& relay)
    {
        for (auto& edit : relay.cells) {
            edit.second.builtIsland = true;
            for (int y = -1; y <= 1; ++y) for (int x = -1; x <= 1; ++x)
                relay.collar.emplace(edit.first.first+x,edit.first.second+y);
        }
    }

    LakeRelay BuildLakeRelay(const Snapshot& scene, int cliff, int wetCliff, int bridge, int road, bool alongX, int length)
    {
        // Coordinates are relative to the inner bank of the incoming span.
        // The rear head takes side-2 ports and the wet front takes side-1.
        // The two returns use native corners with a different jog on each side.
        struct Wall { int station, lane, tile; };
        const bool bulged = length >= 8;
        const int backPair = cliff+(alongX ? 22 : 34), backSingle = cliff+(alongX ? 25 : 37);
        const int wetTurn = wetCliff+(alongX ? 20 : 0);
        const int facePair = wetCliff+(alongX ? 4 : 14), faceSingle = wetCliff+(alongX ? 7 : 17);
        std::vector<Wall> sides = alongX ? std::vector<Wall>{
            {1,-4,cliff+26}, {3,-4,backPair}, {5,-4,wetTurn},
            {1,3,wetCliff}, {length,4,wetCliff+13}, {length,3,wetCliff+17}
        } : std::vector<Wall>{
            {1,-4,cliff+26}, {3,-4,backPair}, {5,-4,wetTurn},
            {1,3,wetCliff+20}, {3,4,wetCliff+13}, {3,3,cliff+33}, {length,3,wetCliff+13}
        };
        if (bulged) {
            // Move the shoulder inward along longer islands, leaving a
            // different amount of plateau on each side of the road.
            const int bend = length == 8 ? 3 : 5;
            sides = {{1,-4,cliff+26},{bend,-5,cliff+30},{bend+1,-6,cliff+28},
                {bend+2,-6,wetTurn},{bend+3,-4,cliff+(alongX ? 39 : 38)},{length-1,-4,wetTurn},
                {1,3,wetCliff+(alongX ? 0 : 20)},{length,4,wetCliff+13},{length,3,wetCliff+(alongX ? 17 : 7)}};
            if (bend == 5) {
                sides.push_back({3,-4,backPair});
                sides.push_back({9,-4,backSingle});
                // The long island widens twice then returns to the head
                // through a wet elbow. A longer span no longer means a
                // longer copy of the short island's straight face.
                const int wide = wetCliff+(alongX ? 2 : 18);
                sides.insert(sides.end(),{{3,4,wide},{5,5,wide},{7,5,wetCliff+8},
                    {8,4,cliff+33},{9,4,facePair}});
            }
        }
        if (length < 11) {
            const int flank = alongX || bulged ? 4 : 3;
            for (int station = flank == 4 ? 3 : 4; station < length; station += 2)
                sides.push_back({station,flank,station+1 < length ? facePair : faceSingle});
        }
        LakeRelay relay{length, {}, {}};
        for (const auto& wall : sides)
            if (!AddRelayImage(relay,scene.shapes,alongX,wall.tile,wall.station,wall.lane)) return {};
        if (!AddRelayImage(relay,scene.shapes,alongX,bridge+(alongX ? 2 : 5),0,-2)
            || !AddRelayImage(relay,scene.shapes,alongX,bridge+(alongX ? 1 : 4),length,-2)) return {};
        for (int station = 2; station < length; ++station) {
            if (!AddRelayImage(relay,scene.roadShapes,alongX,road+!alongX,station,-1,4)) return {};
            int first = 0, last = 0;
            for (int lane = -7; lane <= 7; ++lane) {
                const auto cell = relay.cells.find(OnLine(alongX, station, lane));
                if (cell == relay.cells.end() || cell->second.level != 4) continue;
                first = (std::min)(first, lane);
                last = (std::max)(last, lane);
            }
            for (int lane = first+1; lane < last; ++lane)
                relay.cells.emplace(OnLine(alongX, station, lane), Cell{0,0,4});
        }
        ReserveRelayCollar(relay);
        return relay;
    }

    constexpr int JunctionLength = 9;
    constexpr int JunctionBranchStation = 5, JunctionBranchDock = 6;
    enum class LakeNode { Straight, Tee, TurnFromFirst, TurnFromLast };

    LakeRelay BuildLakeNode(const Snapshot& scene, int cliff, int wetCliff, int bridge, int road, bool alongX, LakeNode type)
    {
        // The T has a head on each approach. A turn closes one of the two
        // straight faces with the matching native cliff and keeps its road
        // on the upper floor all the way to the perpendicular bridge.
        LakeRelay relay{JunctionLength, {}, {}};
        struct Image { int station, lane, tile; };
        const Image walls[] = {{1,-5,cliff+27},{1,-3,cliff+(alongX ? 37 : 25)},{1,3,wetCliff+(alongX ? 0 : 20)},
            {3,-5,cliff+(alongX ? 25 : 37)},{4,-5,cliff+(alongX ? 22 : 34)},{6,-5,cliff+(alongX ? 24 : 36)},
            {8,-5,wetCliff+(alongX ? 20 : 0)},{8,3,wetCliff+9},{9,-3,wetCliff+(alongX ? 17 : 7)},
            {3,4,bridge+(alongX ? 4 : 1)}};
        for (const auto& wall : walls)
            if (!AddRelayImage(relay,scene.shapes,alongX,wall.tile,wall.station,wall.lane)) return {};
        const auto closeUnusedHead = [&](int station, int pair, int single) {
            return AddRelayImage(relay,scene.shapes,alongX,pair,station,-2)
                && AddRelayImage(relay,scene.shapes,alongX,single,station,0)
                && AddRelayImage(relay,scene.shapes,alongX,pair,station,1);
        };
        if (type != LakeNode::TurnFromLast) {
            if (!AddRelayImage(relay,scene.shapes,alongX,bridge+(alongX ? 2 : 5),0,-2)) return {};
        } else if (!closeUnusedHead(1,cliff+(alongX ? 34 : 22),cliff+(alongX ? 37 : 25))) return {};
        if (type != LakeNode::TurnFromFirst) {
            if (!AddRelayImage(relay,scene.shapes,alongX,bridge+(alongX ? 1 : 4),9,-2)) return {};
        } else if (!closeUnusedHead(9,wetCliff+(alongX ? 14 : 4),wetCliff+(alongX ? 17 : 7))) return {};

        const std::vector<Image> tee = {{2,-1,road+!alongX},{3,-1,road+!alongX},
            {4,-1,road+(alongX ? 5 : 8)},{4,2,road+alongX},{4,3,road+alongX},
            {7,-1,road+!alongX},{8,-1,road+!alongX}};
        std::vector<Image> paving = tee;
        if (type == LakeNode::TurnFromFirst) {
            paving = alongX ? std::vector<Image>{{2,-1,road},{3,-1,road+10},{4,2,road+1},{4,3,road+1}}
                : std::vector<Image>{{2,-1,road+1},{3,-1,road+1},{4,-1,road+9},{4,3,road}};
        }
        if (type == LakeNode::TurnFromLast) {
            paving = {{4,-1,road+13},{4,3,road+alongX},{8,-1,road+!alongX}};
            paving.push_back(alongX ? Image{7,-1,road} : Image{4,2,road});
        }
        for (const auto& row : paving)
            if (!AddRelayImage(relay,scene.roadShapes,alongX,row.tile,row.station,row.lane,4)) return {};
        // Restore the exposed floor of the T when a road leg is absent.
        for (const auto& row : tee) {
            const auto origin = OnLine(alongX,row.station,row.lane);
            for (const auto& frame : scene.roadShapes.at(row.tile).frames)
                relay.cells.emplace(XY{origin.first+frame.x,origin.second+frame.y},Cell{0,0,4});
        }
        const std::vector<int> floor[] = {{-3,-2,2,3},{-4,-3,-2,2,3},{-4,-3,-2},{-4,-3,-2},
            {-4,-3,-2},{-4,-3,-2,2,3},{-4,-3,-2,2}};
        for (int row = 0; row < 7; ++row) for (int lane : floor[row])
            relay.cells.emplace(OnLine(alongX,row+2,lane), Cell{0,0,4});
        ReserveRelayCollar(relay);
        return relay;
    }

    template<typename Refine>
    void ProveRelayContour(LakeRelay& relay, const Snapshot& world, const Refine& refine)
    {
        if (relay.cells.empty()) return;
        const int water = WaterFillTile(world);
        if (water < 0) { relay = {}; return; }
        auto scene = Crop(world,0,0,-1,-1);
        scene.mapWidth = scene.mapHeight = scene.baseLevel = 0;
        scene.terrainObjects.reset();
        scene.foundations.clear();
        scene.bridgeRepairHuts.clear();
        int left = 0, right = 0, top = 0, bottom = 0;
        for (const auto& cell : relay.cells) {
            left = (std::min)(left,cell.first.first);
            right = (std::max)(right,cell.first.first);
            top = (std::min)(top,cell.first.second);
            bottom = (std::max)(bottom,cell.first.second);
        }
        constexpr int collar = 5;
        TerrainCells::Entries cells;
        for (int x = left-collar; x <= right+collar; ++x)
            for (int y = top-collar; y <= bottom+collar; ++y) {
                const XY at{x,y};
                const auto proposed = relay.cells.find(at);
                cells.emplace_back(at,proposed == relay.cells.end() ? Cell{water} : proposed->second);
            }
        scene.cells.Assign(std::move(cells));
        auto audit = Check(scene);
        refine(scene,audit);
        const auto wet = LabelWaterSurface(scene,0);
        const auto runs = CliffStyleRuns(scene,audit);
        if (!runs.empty() || std::any_of(wet.begin(),wet.end(),[](int part) { return part > 1; })) {
            if (!runs.empty())
                RandomMapGenerator::DiagLog("HIGHWAY-RELAY recipe length=%d rejected contour=%d,%d run=%.1f corners=%d",
                    relay.length,runs.front().at.first,runs.front().at.second,runs.front().length,runs.front().repeatedCorners);
            relay = {};
            return;
        }
        relay.cells.clear();
        relay.collar.clear();
        for (const auto& cell : scene.cells)
            if (cell.second.tile != water || cell.second.level != 0) relay.cells.insert(cell);
        ReserveRelayCollar(relay);
    }

    struct LakeSpan { int first, last; };
    struct LakeRelaySite { int station, recipe; };
    struct LakeSpans { std::vector<LakeSpan> spans; std::vector<LakeRelaySite> relays; };
    using LakeRelayRecipes = std::array<LakeRelay,3>;

    LakeRelayRecipes LakeRelayArt(const Snapshot& scene, int cliff, int wetCliff, int bridge, int road, bool alongX)
    {
        return {{BuildLakeRelay(scene,cliff,wetCliff,bridge,road,alongX,6),
                 BuildLakeRelay(scene,cliff,wetCliff,bridge,road,alongX,8),
                 BuildLakeRelay(scene,cliff,wetCliff,bridge,road,alongX,11)}};
    }

    template<typename Fits, typename Variation>
    LakeSpans PlanLakeSpans(int first, int last, const LakeRelayRecipes& islands, const Fits& fits, const Variation& variation)
    {
        constexpr int MaxSpan = MapGenWoodBridges::MaxOverlayCells;
        constexpr int MinSpan = 8;
        if (last-first+1 < MinSpan) return {};
        if (last-first+1 <= MaxSpan) return {{{first,last}}, {}};
        std::vector<std::array<bool,3>> candidates(last-first+1);
        for (int station = first+MinSpan; station <= last-MinSpan; ++station)
            for (size_t i = 0; i < islands.size(); ++i)
                candidates[station-first][i] = !islands[i].cells.empty() && fits(station,islands[i]);

        struct Step {
            int spans = 0, cost = 0;
            int nextIsland = -1, recipe = -1;
        };
        constexpr int NoIsland = std::tuple_size<LakeRelayRecipes>::value;
        std::vector<std::array<Step,NoIsland+1>> routes(last-first+1);
        // Solve the shortest chain of legal spans backwards. An attractive
        // first island cannot take the only available landing for the next one.
        for (int start = last-MinSpan+1; start >= first; --start) {
            auto& options = routes[start-first];
            const int remaining = last-start+1;
            if (remaining <= MaxSpan) {
                options.fill({1,variation(start,remaining,-1),-1,-1});
                continue;
            }
            for (int span = MinSpan; span <= MaxSpan; ++span) {
                const int station = start+span;
                for (size_t i = 0; i < islands.size(); ++i) {
                    const int next = station+islands[i].length+2;
                    if (next > last-MinSpan+1 || !candidates[station-first][i]) continue;
                    const auto& tail = routes[next-first][i];
                    if (!tail.spans) continue;
                    const int cost = tail.cost+variation(start,span,static_cast<int>(i));
                    for (size_t prior = 0; prior < options.size(); ++prior) {
                        // Reuse a silhouette only if other footprints would
                        // cost too much in bridge spacing or span count.
                        const int shapeCost = cost+(prior == i ? 180 : 0);
                        auto& best = options[prior];
                        if (!best.spans || tail.spans+1 < best.spans || (tail.spans+1 == best.spans && shapeCost < best.cost))
                            best = {tail.spans+1,shapeCost,station,static_cast<int>(i)};
                    }
                }
            }
        }
        if (!routes.front()[NoIsland].spans) return {};
        LakeSpans result;
        int start = first;
        int previous = NoIsland;
        for (;;) {
            const auto& step = routes[start-first][previous];
            if (step.nextIsland < 0) break;
            result.spans.push_back({start,step.nextIsland-1});
            result.relays.push_back({step.nextIsland,step.recipe});
            start = step.nextIsland+islands[step.recipe].length+2;
            previous = step.recipe;
        }
        result.spans.push_back({start,last});
        return result;
    }

    bool InHighwaySelection(const std::array<int,4>& selection, XY at)
    {
        return !selection[0] || (at.first >= selection[0] && at.second >= selection[1]
            && at.first <= selection[2] && at.second <= selection[3]);
    }

    bool NoNewHardIssues(const Audit& before, const Audit& after)
    {
        if (!after.HardErrors()) return true;
        if (!before.HardErrors()) return false;
        const auto key = [](const Issue& issue) {
            return std::tie(issue.code, issue.x, issue.y, issue.tile, issue.otherTile, issue.expected, issue.actual);
        };
        for (const auto& issue : after.issues) if (issue.hard
            && std::none_of(before.issues.begin(), before.issues.end(), [&](const auto& prior) {
                return prior.hard && key(prior) == key(issue);
            })) return false;
        return true;
    }

    RoadEdits FitPavedPier(const Snapshot& scene, const Bridge& bridge, int pavedBase)
    {
        if (!bridge.elevated || bridge.last-bridge.first < 13) return {};
        const int tile = pavedBase + MapGenBridgeTiles::PavedPierOffset(bridge.alongX);
        const auto art=scene.shapes.find(tile);
        if (art==scene.shapes.end()) return {};
        const int base = bridge.level - 4;
        const auto openWater=[&](XY at) {
            const auto cell=scene.cells.find(at);
            if (cell==scene.cells.end() || cell->second.level!=base || cell->second.ramp) return false;
            const auto shape=scene.shapes.find(cell->second.tile);
            return shape!=scene.shapes.end() && shape->second.kind==Kind::Water && shape->second.frames.size()==1;
        };
        const int middle=(bridge.first+bridge.last)/2;
        for (const int shift : {0,1,-1,2,-2}) {
            const int station=middle+shift;
            if (station<bridge.first+5 || station>bridge.last-6) continue;
            const auto anchor=OnLine(bridge.alongX,station,bridge.line-2);
            // One unbroken strip of water beside the pier is required from
            // upstream to downstream. The footprint itself needs pure water.
            bool bypass[2]{true,true};
            for (int lane=-3;lane<=3;++lane) {
                bypass[0]&=openWater(OnLine(bridge.alongX,station-1,bridge.line+lane));
                bypass[1]&=openWater(OnLine(bridge.alongX,station+2,bridge.line+lane));
            }
            if (!bypass[0] && !bypass[1]) continue;
            RoadEdits result;
            for (const auto& frame:art->second.frames) {
                const XY at{anchor.first+frame.x,anchor.second+frame.y};
                if (!openWater(at)) break;
                auto c=scene.cells.at(at);
                c.tile=tile;c.sub=frame.sub;c.level=base+frame.z;c.ramp=frame.ramp;c.locked=true;
                // The raised station replaces one Overlay; retain the next
                // station on the lower tread of the two-cell native support.
                if (frame.z) {c.overlay=-1;c.overlayData=0;}
                result.emplace(at,c);
            }
            if (result.size()==art->second.frames.size()) return result;
        }
        return {};
    }

}

struct RandomMapGenerator::HighwayRelayLibrary
{
    std::array<LakeRelayRecipes,2> straight;
};

RandomMapGenerator::HighwayRelayLibrary RandomMapGenerator::PrepareHighwayRelays(const Snapshot& scene) const
{
    HighwayRelayLibrary library;
    for (bool alongX : {false,true}) {
        auto& recipes = library.straight[alongX];
        recipes = LakeRelayArt(scene,shoreTileIndex_,waterCliffsIndex_,bridgeSetIndex_,pavedRoadsIndex_,alongX);
        for (auto& relay : recipes) ProveRelayContour(relay,scene,[&](Snapshot& draft,Audit& proof) {
            RefineCliffContours(draft,proof,CliffContourPass::Repair);
        });
    }
    return library;
}

bool RandomMapGenerator::ClearHighwayCliffShoulders(const std::set<XY>& tread)
{
    // Native cliff corners can occupy cells beyond the height-field edge.
    // Cut small dry projections back from the three-lane tread while the
    // neighboring cliff is still a height field.
    struct Cut { int level, region; };
    std::map<XY,Cut> cuts;
    for (const auto& at : tread) {
        const auto* land = GetCellAt(at.first,at.second);
        if (!land || land->SlopeIndex || !IsPlaceholderTile(land)) continue;
        const int region = WorkAt(at.first,at.second).data[14];
        if (region < 0) continue;
        for (int y = -3; y <= 3; ++y) for (int x = -3; x <= 3; ++x) {
            const XY atBank{at.first+x,at.second+y};
            const auto* bank = GetCellAt(atBank.first,atBank.second);
            if (!bank || bank->Level <= land->Level || bank->SlopeIndex || tread.count(atBank)) continue;
            const bool canCoverTread = std::abs(x) <= 1 && std::abs(y) <= 1;
            if (bank->Level != land->Level+4 || !IsPlaceholderTile(bank) || IsWaterTile(bank)
                || bank->OverlayTypeIndex >= 0 || IsPendingPlateauWaterPathBlocked(atBank.first,atBank.second)) {
                if (canCoverTread) return false;
                continue;
            }
            bool rampShoulder = false;
            for (int d : {North,East,South,West}) {
                const auto* neighbor = GetCellAt(atBank.first+MapGenRoads::DX[d],atBank.second+MapGenRoads::DY[d]);
                if (IsRampArtCell(neighbor)) { rampShoulder = true; break; }
            }
            if (rampShoulder) {
                if (canCoverTread) return false;
                continue;
            }
            const auto cut = cuts.emplace(atBank,Cut{land->Level,region});
            if (!cut.second && cut.first->second.level != land->Level) return false;
        }
    }
    if (cuts.empty()) return true;
    if (cuts.size() > 48) return false;
    for (const auto& cut : cuts) for (int d = 0; d < 8; ++d) {
        const XY at{cut.first.first+MapGenRoads::DX[d],cut.first.second+MapGenRoads::DY[d]};
        const auto* cell = GetCellAt(at.first,at.second);
        if (!cell) continue;
        const auto other = cuts.find(at);
        const int level = other == cuts.end() ? cell->Level : other->second.level;
        if (std::abs(level-cut.second.level) > 4) return false;
    }
    // The ordinary cliff audit can roll back an invalid local height edit.
    // Save the original region marks along with the lowered shoulder cells.
    RampTransaction transaction{cuts.begin()->first.first,cuts.begin()->first.second,-1,{}};
    for (const auto& cut : cuts) {
        const auto& at = cut.first;
        auto* cell = GetCellAt(at.first,at.second);
        auto& work = WorkAt(at.first,at.second);
        transaction.before.push_back({*cell,work});
        cell->Level = cut.second.level;
        work.data[14] = cut.second.region;
        highwayTerrainReservation_.insert(at);
    }
    DiagLog("HIGHWAY-ALIGNMENT cliff-shoulder cells=%zu",cuts.size());
    rampTransactions_.push_back(std::move(transaction));
    return true;
}

bool RandomMapGenerator::PaveStraightHighway(bool alongX, int line, int datum, bool graded)
{
    const auto scene = CaptureTerrainConnections();
    const auto shore = HighwayShoreLevels(scene,size_.workSide);
    RoadEdits road;
    RoadSurface prior;
    int low = datum, high = datum;
    for (int station = 1; station < size_.workSide-1; ++station) {
        RoadSurface row;
        for (int lane = -1; lane <= 1; ++lane) {
            const auto at = OnLine(alongX,station,line+lane);
            if (OutsideMap(scene,at)) continue;
            const auto& cell = scene.cells.at(at);
            if ((!graded && (cell.level != datum || cell.ramp))
                || (graded && !highwayTerrainReservation_.count(at))
                || cell.ramp > 4 || (cell.ramp && cell.ramp%2 != (alongX ? 1 : 0))
                || cell.overlay >= 0 || scene.shapes.count(cell.tile)
                || scene.roadShapes.count(cell.tile)
                || HighwayNeedsShoreSetback(cell.level,shore[at.first+size_.workSide*at.second])) {
                if (graded) DiagLog("HIGHWAY-CORE reserved pavement blocked at=%d,%d tile=%d level=%d ramp=%d",
                    at.first,at.second,cell.tile,cell.level,cell.ramp);
                return false;
            }
            if (row.level >= 0 && (row.level != cell.level || row.slope != cell.ramp)) return false;
            row = {cell.level,cell.ramp};
        }
        if (row.level < 0) continue;
        if (!row.Follows(prior)) return false;
        const int tile = row.slope ? pavedRoadSlopesIndex_+row.slope-1 : pavedRoadsIndex_+!alongX;
        if (!StampHighwayImage(scene,road,tile,OnLine(alongX,station,line-1),row.level,true)) return false;
        low = (std::min)({low,row.Entry(),row.Exit()});
        high = (std::max)({high,row.Entry(),row.Exit()});
        prior = row;
    }
    if (road.empty() || (graded && high-low < 4)) return false;
    for (const auto& entry : road) {
        const auto at = entry.first;
        auto* cell = GetCellAt(at.first,at.second);
        cell->IsoTileTypeIndex = entry.second.tile;
        cell->Height = static_cast<uint8_t>(entry.second.sub);
        cell->Level = entry.second.level;
        cell->SlopeIndex = static_cast<uint8_t>(entry.second.ramp);
        WorkAt(at.first,at.second).Byte(69) = 1;
    }
    return true;
}

void RandomMapGenerator::PlaceHighwayDamage()
{
    if (pavedRoadsIndex_ < 0 || !config_.highwayDensity) return;

    const auto scene = CaptureTerrainConnections();
    const auto occupied = OccupiedLandCells(scene);
    const auto seed = config_.mapRngSeed ^ 0x652B1F2Du;
    constexpr int damageRows = 4; // Both native damage images span four straight rows.
    constexpr int shoulderLane = HighwayWidth / 2 + 1;
    const auto flatWheelGround = [&](XY at, int level) {
        const auto cell = scene.cells.find(at);
        if (cell == scene.cells.end() || cell->second.level != level || cell->second.ramp
            || cell->second.overlay >= 0 || occupied.count(at) || scene.shapes.count(cell->second.tile)
            || MapGenConnections::IsCliffBackCovered(scene,at) || IsStartTerrainReserved(at.first,at.second))
            return false;
        const auto* frame = TileCellAttrAt(cell->second.tile,cell->second.sub);
        if (!frame || !frame->hasFrame) return false;
        const int land = LandTypeFromTerrainType(frame->terrainType);
        return (scene.wheelLandMask & (1u << land)) != 0;
    };

    for (const auto& route : HighwayCenterlineRuns(scene)) {
        const int normal = pavedRoadsIndex_ + !route.alongX;
        const int damaged = pavedRoadsIndex_ + DamagedRoadSlot(route.alongX);
        const auto art = scene.roadShapes.find(damaged);
        if (art == scene.roadShapes.end() || art->second.frames.size() != damageRows * HighwayWidth) continue;
        const bool needsDetour = std::any_of(art->second.frames.begin(),art->second.frames.end(),[&](const Frame& f) {
            return (scene.wheelLandMask & (1u << LandTypeFromTerrainType(f.terrain))) == 0;
        });
        const auto place = [&](int station) {
            const auto origin = OnLine(route.alongX,station,route.line-1);
            const auto entry = scene.cells.find(origin);
            if (entry == scene.cells.end()) return false;
            const int level = entry->second.level;
            for (int row = -1; row <= damageRows; ++row) for (int lane = -1; lane <= 1; ++lane) {
                const auto at = OnLine(route.alongX,station+row,route.line+lane);
                const auto* cell = GetCellAt(at.first,at.second);
                if (!cell || cell->IsoTileTypeIndex != normal || cell->Height != lane+1
                    || cell->Level != level || cell->SlopeIndex || cell->OverlayTypeIndex >= 0
                    || protectedLandRouteCells_.count(at) || occupied.count(at)
                    || IsStartTerrainReserved(at.first,at.second)) return false;
            }
            // The rocky variant blocks a full row. An intact flat shoulder,
            // connected to the pavement at both ends, preserves wheel access.
            if (needsDetour) {
                int side = 0;
                for (const int lane : {-shoulderLane,shoulderLane}) {
                    bool clear = true;
                    for (int row = -1; row <= damageRows && clear; ++row)
                        clear = flatWheelGround(OnLine(route.alongX,station+row,route.line+lane),level);
                    if (clear) { side = lane; break; }
                }
                if (!side) return false;
                for (int row = -1; row <= damageRows; ++row)
                    protectedLandRouteCells_.insert(OnLine(route.alongX,station+row,route.line+side));
            }
            for (const auto& f : art->second.frames) {
                auto* cell = GetCellAt(origin.first+f.x,origin.second+f.y);
                cell->IsoTileTypeIndex = damaged;
                cell->Height = static_cast<uint8_t>(f.sub);
            }
            DiagLog("HIGHWAY-DAMAGE slot=%d at=%d,%d", DamagedRoadSlot(route.alongX),origin.first,origin.second);
            return true;
        };

        // Count centerline rows. Where a bridge, junction or grade occupies
        // the sampled station, look for the nearest legal straight image
        // within the same spacing interval.
        int prior = route.first-1;
        while (prior+MinimumDamageSpacing+damageRows <= route.last) {
            const int first = prior+MinimumDamageSpacing;
            const int last = (std::min)(prior+MaximumDamageSpacing, route.last-damageRows);
            const auto draw = CoordHash(prior,route.line,seed ^ (route.alongX ? 1u : 0u));
            const int target = first+static_cast<int>(draw%static_cast<unsigned>(last-first+1));
            int placed = -1;
            for (int distance = 0; distance <= last-first && placed < 0; ++distance) {
                if (target+distance <= last && place(target+distance)) placed = target+distance;
                else if (distance && target-distance >= first && place(target-distance)) placed = target-distance;
            }
            prior = placed >= 0 ? placed : last;
        }
    }
}

bool RandomMapGenerator::NeedsHighwayCliffCrossing() const
{
    return RequiresCoreHighway()
        && globalOptions_.cliffDensity > 0 && config_.connectivity > 0
        && size_.mapWidth >= 30 && size_.mapHeight >= 36 && TileCellHasFrame(pavedRoadSlopesIndex_,0);
}

bool RandomMapGenerator::StageBridgeSupport(Snapshot& scene, const Placement& head, int length,
    const Audit* pendingWalls) const
{
    const auto art = scene.shapes.find(head.tile);
    if (art == scene.shapes.end()) return false;
    const auto direction = std::find_if(std::begin(MapGenWoodBridges::Heads),std::end(MapGenWoodBridges::Heads),
        [&](const MapGenWoodBridges::Head& h) { return h.slot == art->second.slot; });
    if (direction == std::end(MapGenWoodBridges::Heads) || direction->slot == 2 || direction->slot == 5) return false;
    const bool alongX = direction->dx != 0;
    const bool bridgeAtEnd = direction->dx + direction->dy > 0;
    const auto end = OnLine(alongX,bridgeAtEnd ? length : 0,0);
    const XY origin{head.x+direction->entryX-end.first,head.y+direction->entryY-end.second};
    RoadEdits formation;
    if (!BuildDryCliffTerrace(scene,alongX,length,formation,bridgeAtEnd,&origin,0,head.tile)) return false;
    auto trial = scene;
    ApplyHighwayBank(trial,formation,origin,head.datum);
    const auto proof = Check(trial);
    if ((proof.HardErrors() && (!pendingWalls || !PreservesHardConstraints(scene,trial,*pendingWalls,proof)))
        || !PreservesLandAccess(scene,trial) || !WaterLandformsIntact(trial)) return false;
    scene = std::move(trial);
    return true;
}

void RandomMapGenerator::ReserveDryHighwayBridgeBanks()
{
    if (!NeedsHighwayCliffCrossing() || regionStageAttempt_ || designCoreCliffCrossing_
        || bridgeSetIndex_ < 0 || dryHighwayBridgeCenter_.first >= 0 || !elevatedHighwayGuides_.empty()) return;
    const int side = size_.workSide;
    const HighwayCoverage coverage(size_);
    // Survey the ordinary height field once. A bank can grow toward the
    // gap, but its back belongs to the same large plateau as before.
    std::vector<int8_t> level(static_cast<size_t>(side)*side,-1);
    CellIterator cells;
    cells.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while (const auto* cell = cells.Next()) {
        const XY at{cell->MapCoords&0xffff,static_cast<int>(static_cast<uint32_t>(cell->MapCoords)>>16)};
        if (IsPlaceholderTile(cell) && !cell->SlopeIndex && cell->OverlayTypeIndex < 0
            && !IsPendingPlateauWaterPathBlocked(at.first,at.second) && !highwayTerrainReservation_.count(at))
            level[at.first+side*at.second] = static_cast<int8_t>(cell->Level);
    }
    const auto read = [&](bool alongX, int line, int station) -> int {
        if (line <= 0 || line >= side-1 || station <= 0 || station >= side-1) return -1;
        const auto at = OnLine(alongX,station,line);
        return level[at.first+side*at.second];
    };
    struct Gap { bool alongX; int line, first, last, datum, rank; };
    std::vector<Gap> gaps;
    constexpr int MinGap = 7, MaxGap = MapGenWoodBridges::MaxOverlayCells-4;
    for (bool alongX : {true,false}) for (int line = 6; line < side-6; ++line) {
        for (int first = 12; first < side-12; ++first) {
            const int datum = read(alongX,line,first);
            if (datum < 0 || read(alongX,line,first-1) != datum+4) continue;
            int end = first+1;
            while (end-first <= MaxGap && read(alongX,line,end) == datum) ++end;
            if (end-first < MinGap || end-first > MaxGap || read(alongX,line,end) != datum+4
                || coverage.Depth(alongX,line,first,end) < coverage.interior/2) continue;
            bool clear = true;
            for (int row = first; row < end && clear; ++row)
                for (int lane : {-1,1}) if (read(alongX,line+lane,row) != datum) { clear = false; break; }
            if (!clear) continue;
            int support = 0;
            for (const int direction : {-1,1}) {
                const int crest = direction < 0 ? first-1 : end;
                int natural = 0;
                for (int depth = 2; depth <= 9; ++depth) for (int lane = -4; lane <= 4; ++lane)
                    natural += read(alongX,line+lane,crest+depth*direction) == datum+4;
                if (natural < 44) { clear = false; break; }
                support += natural;
            }
            if (!clear) continue;
            const int rank = support*3 + coverage.Depth(alongX,line,first,end)*4
                - std::abs(end-first-13)*6 + static_cast<int>(CoordHash(first,line,config_.mapRngSeed)%35);
            gaps.push_back({alongX,line,first,end-1,datum,rank});
            first = end-1;
        }
    }
    std::stable_sort(gaps.begin(),gaps.end(),[](const Gap& a,const Gap& b) { return a.rank > b.rank; });
    int attempted = 0;
    for (const auto& gap : gaps) {
        if (++attempted > 12) break;
        std::map<XY,int> formation;
        bool fits = true;
        for (int direction : {-1,1}) {
            const int crest = direction < 0 ? gap.first-1 : gap.last+1;
            for (int row = -2; row <= 5 && fits; ++row) {
                const int station = crest+direction*row;
                // Keep at least one extra cell at each end of the head for
                // the side joints, with room to join the inland plateau.
                const int radius = MapGenWoodBridges::HeadWidth/2+(row > 0 ? 2 : 1);
                for (int lane = -radius; lane <= radius; ++lane) {
                    const auto at = OnLine(gap.alongX,station,gap.line+lane);
                    const int before = read(gap.alongX,gap.line+lane,station);
                    const int height = gap.datum+(row >= 0 ? 4 : 0);
                    if ((before != gap.datum && before != gap.datum+4)
                        || (row >= 0 && CoastalCliffLevelLimit(at.first,at.second) < height)) { fits = false; break; }
                    formation.emplace(at,height);
                }
            }
        }
        if (!fits) continue;
        std::vector<std::pair<MapCell*,int>> edits;
        for (const auto& entry : formation) {
            auto* cell = GetCellAt(entry.first.first,entry.first.second);
            if (cell->Level != entry.second) edits.emplace_back(cell,entry.second);
        }
        if (!RepairCliffLayout(edits) || !std::all_of(edits.begin(),edits.end(),[&](const auto& edit) {
            const auto coords = static_cast<uint32_t>(edit.first->MapCoords);
            return formation.count({static_cast<int>(coords&0xffff),static_cast<int>(coords>>16)}) != 0;
        })) continue;
        for (const auto& edit : edits) edit.first->Level = edit.second;
        for (const auto& entry : formation) dryHighwayBridgeBanks_.insert(entry.first);
        dryHighwayBridgeCenter_ = OnLine(gap.alongX,(gap.first+gap.last)/2,gap.line);
        DiagLog("HIGHWAY-DRY-BANKS reserved at=%d,%d span=%d changed=%zu candidates=%zu",
            dryHighwayBridgeCenter_.first,dryHighwayBridgeCenter_.second,gap.last-gap.first+1,edits.size(),gaps.size());
        return;
    }
    if (!gaps.empty()) DiagLog("HIGHWAY-DRY-BANKS no compatible formation candidates=%zu",gaps.size());
}

bool RandomMapGenerator::PlanCoreHighwayPlateau(const HighwayGuide& guide, int datum,
    std::map<XY,int>& formation, std::array<CoreHighwayRamp, 2>& ramps)
{
    // A recovery alignment goes over an ordinary dry massif. Shape the body
    // with the usual contour generator and reserve only the two ramp mouths
    // and the road crossing from later changes to the height field.
    const int high = datum + 4;
    if (high > kMaxTerrainLevel) return false;
    const int middle = (guide.first+guide.last)/2;
    const uint32_t seed = CoordHash(guide.line,middle,config_.mapRngSeed ^ 0x572D2u);
    const auto flat = [&](XY at) {
        const auto* cell = GetCellAt(at.first,at.second);
        return cell && IsPlaceholderTile(cell) && !cell->SlopeIndex && cell->OverlayTypeIndex < 0
            && (cell->Level == datum || cell->Level == high)
            && !IsPendingPlateauWaterPathBlocked(at.first,at.second);
    };
    const auto coordinates = [](XY at) {
        return CellStruct{static_cast<int16_t>(at.first),static_cast<int16_t>(at.second)};
    };
    int rampBlocked = 0, plateauBlocked = 0, contourBlocked = 0;
    for (int n = 0; n <= 14; ++n) {
        const int center = middle + ((n+1)/2)*5*(n%2 ? -1 : 1);
        const uint32_t shape = CoordHash(center,guide.line,seed);
        const int half = 9 + static_cast<int>(shape % 5);
        const int first = center-half, last = center+half+static_cast<int>((shape >> 9)%5);
        if (first < guide.first+13 || last > guide.last-13) continue;
        const int radius = 16 + static_cast<int>((shape >> 16)%5);
        const int offset = static_cast<int>((shape >> 24)%7)-3;
        const auto position = [&, center](int station, int lane) {
            return OnLine(guide.alongX,center+station,guide.line+lane);
        };
        bool fits = true;
        for (int end : {-1,1}) {
            const auto crest = OnLine(guide.alongX,end < 0 ? first : last,guide.line);
            if (rejectedHighwayGradeSites_.count(crest)) { fits = false; break; }
            const int dx = guide.alongX ? end : 0, dy = guide.alongX ? 0 : end;
            int x, y, width, height;
            RampBuilderBlockRect(crest.first,crest.second,dx,dy,4,x,y,width,height);
            for (int row = y-1; fits && row <= y+height; ++row)
                for (int col = x-1; fits && col <= x+width; ++col)
                    fits = flat({col,row}) && IsWithinUsableArea(coordinates({col,row}),true);
            ramps[end > 0] = {coordinates(crest),coordinates({dx,dy})};
        }
        if (!fits) { ++rampBlocked; continue; }

        auto heights = formation;
        std::vector<std::pair<MapCell*,int>> highGround;
        const auto contour = PlateauContour(radius,radius,1,shape);
        const int stride = 2*radius+3;
        for (int s = -radius; fits && s <= radius; ++s) for (int lane = -radius-3; lane <= radius+3; ++lane) {
            const int lateral = lane-offset;
            // The ramp wings must close against a whole straight cliff
            // beyond the road shoulders, before the plateau can turn.
            const bool core = std::abs(lane) <= 9;
            const bool top = core ? s >= first-center && s <= last-center
                : std::abs(lateral) <= radius && contour[s+radius+1+(lateral+radius+1)*stride] != 0;
            if (!top && !core) continue;
            const auto at = position(s,lane);
            if (!flat(at) || (top && CoastalCliffLevelLimit(at.first,at.second) < high)) {
                // Optional lobes can meet a bay. Keep the native approach
                // rows intact and let the normal contour check trim the rest.
                if (!core) continue;
                fits = false;
                break;
            }
            heights[at] = top ? high : datum;
            if (top) highGround.emplace_back(GetCellAt(at.first,at.second),high);
        }
        if (!fits) { ++plateauBlocked; continue; }

        // Apply the same shape and width checks used by an ordinary plateau.
        // A shore or an uphill level beyond the mouth invalidates this site.
        std::vector<std::pair<MapCell*,int>> proposed;
        for (const auto& entry : heights) {
            const auto at = entry.first;
            auto* cell = GetCellAt(at.first,at.second);
            if (cell->Level != entry.second) proposed.emplace_back(cell,entry.second);
        }
        if (!PlateauWidthFits(highGround) || !RepairCliffLayout(proposed)) { ++contourBlocked; continue; }
        for (const auto& entry : proposed) {
            const auto packed = static_cast<uint32_t>(entry.first->MapCoords);
            heights[{static_cast<int>(packed & 0xffff),static_cast<int>(packed >> 16)}] = entry.second;
        }
        formation = std::move(heights);
        return true;
    }
    if (designCoreCliffCrossing_ && guide.openFirst && guide.openLast)
        DiagLog("HIGHWAY-CORE grade rejected axis=%c line=%d datum=%d ramps=%d plateau=%d contour=%d",
            guide.alongX ? 'X' : 'Y',guide.line,datum,rampBlocked,plateauBlocked,contourBlocked);
    return false;
}

void RandomMapGenerator::ReserveCoreHighway(bool nativeRidgeOnly)
{
    if (!RequiresCoreHighway() || !TileCellHasFrame(pavedRoadsIndex_,0)
        || !TileCellHasFrame(pavedRoadEndsIndex_,0)) return;

    const int side = size_.workSide, datum = baseLevel_;
    const bool cliffCrossing = NeedsHighwayCliffCrossing();
    const auto scene = CaptureTerrainConnections();
    const auto built = FindBalancedHighway(scene);
    if (built.Balanced()) {
        protectPavedHighwayShoulders_ = true;
        // Keep enough level ground for a native cliff's foot and the
        // green shoulder between the cliff and the paved lanes.
        constexpr int shoulderWidth = 5;
        int lowered = 0;
        for (const auto at : built.centerline)
            for (int y = -shoulderWidth; y <= shoulderWidth; ++y)
            for (int x = -shoulderWidth; x <= shoulderWidth; ++x) {
                const XY shoulder{at.first+x,at.second+y};
                const auto cell = scene.cells.find(shoulder);
                if (cell == scene.cells.end() || scene.shapes.count(cell->second.tile)
                    || !highwayTerrainReservation_.insert(shoulder).second) continue;
                // Region seeding can already have lifted a band of ground
                // beside the installed road. Cut it back before cliff art
                // consumes the flat cells that would close its ports.
                auto* ground = GetCellAt(shoulder.first,shoulder.second);
                const int roadLevel = scene.cells.at(at).level;
                if (elevatedHighwayGuides_.empty() && ground->Level > roadLevel && !scene.roadShapes.count(cell->second.tile)) {
                    ground->Level = roadLevel;
                    ++lowered;
                }
            }
        DiagLog("HIGHWAY-CORE protected formation cells=%zu lowered=%d",highwayTerrainReservation_.size(),lowered);
        return;
    }
    const auto index = [side](XY at) { return at.first + side * at.second; };
    const auto present = [&](XY at) { return !OutsideMap(scene, at); };
    const auto shore = HighwayShoreLevels(scene, side);
    std::vector<uint8_t> editable(shore.size()), raised(shore.size());
    for (const auto& entry : scene.cells) {
        const auto at = entry.first;
        const auto& cell = entry.second;
        if (cell.locked || cell.overlay >= 0 || cell.ramp || scene.shapes.count(cell.tile)
            || scene.roadShapes.count(cell.tile) || IsPendingPlateauWaterPathBlocked(at.first, at.second)) continue;
        editable[index(at)] = 1;
        raised[index(at)] = cell.level != datum;
    }
    const auto dry = [&](XY at, bool apron = false) {
        return present(at) && editable[index(at)]
            && (apron || !HighwayNeedsShoreSetback(datum, shore[index(at)]));
    };
    const auto ground = [&](XY at) { return dry(at) ? RoadSurface{datum,0} : RoadSurface{}; };
    const auto row = [&](bool alongX, int line, int station) {
        return HighwayRow(alongX,line,station,ground).Flat();
    };
    const auto lows = SurveyLowBridges();
    std::map<std::tuple<bool,int,int>, Bridge> passages;
    for (size_t i = 0; i < lows.size(); ++i) {
        const auto& low = lows[i];
        if (low.level != datum) continue;
        const bool alongX = low.dx != 0;
        const int line = (alongX ? low.y : low.x) + 1;
        const int start = alongX ? low.x : low.y;
        const Bridge bridge{alongX,false,line,start-1,start+low.length+1,datum,1,i};
        const auto port = [&](bool alongX, int line, int station, bool apron) {
            return HighwayRow(alongX,line,station,[&](XY at) {
                return dry(at,apron) ? RoadSurface{datum,0} : RoadSurface{};
            });
        };
        if (!BridgeApronsFit(bridge,port)) continue;
        const auto apron = OnLine(alongX,bridge.first,line-1);
        const int crossing = bridge.last-bridge.first;
        const int detour = BridgeLandDistance(apron.first,apron.second,alongX,!alongX,crossing,
            crossing+LowHighwayBridgeSaving-1);
        // At this stage a cheap bypass is already visible. Do not reserve
        // a whole road around a bridge that would later fail its benefit test.
        if (detour != -1) continue;
        auto existing = passages.emplace(std::make_tuple(alongX,line,bridge.first),bridge);
        if (!existing.second && bridge.last < existing.first->second.last) existing.first->second = bridge;
    }

    // Survey complete three-cell rows at the formation level. A straight
    // low span can join two such runs without flattening the riverbed.
    std::vector<Corridor> runs;
    for (bool alongX : {false,true}) for (int line = 2; line < side-2; ++line) {
        int first = -1, last = -1;
        std::vector<int> bridges;
        const auto finish = [&] {
            if (first >= 0 && last - first >= 6) {
                const bool openFirst = HighwayEdgeReach(alongX,line,first,-1,datum,ground,present) >= 0;
                const bool openLast = HighwayEdgeReach(alongX,line,last,1,datum,ground,present) >= 0;
                runs.push_back({alongX,line,first,last,0,0,openFirst,openLast,bridges});
            }
            first = last = -1;
            bridges.clear();
        };
        for (int station = 1; station < side-1; ++station) {
            const auto bridge = passages.find({alongX,line,station});
            if (first >= 0 && station - first >= BridgeApron && bridge != passages.end()) {
                bridges.push_back(static_cast<int>(bridge->second.source));
                station = last = bridge->second.last;
                continue;
            }
            if (!row(alongX,line,station)) { finish(); continue; }
            if (first < 0) first = station;
            last = station;
        }
        finish();
    }
    const HighwayCoverage coverage(size_);
    struct RidgeRecipe {
        RoadEdits cells;
        int first, last, left, right;
    };
    struct RidgeSite { const RidgeRecipe* recipe; bool alongX; int line, crest; };
    std::array<std::vector<RidgeRecipe>,2> recipes;
    std::array<std::vector<std::vector<RidgeSite>>,2> ridgeSites;
    if (cliffCrossing) {
        // A summed dry-plane mask lets every road leg ask for a complete
        // ramp-and-wall footprint before junction combinations are ranked.
        const int stride = side+1;
        std::vector<int> blocked(static_cast<size_t>(stride)*stride);
        for (int y = 0; y < side; ++y) for (int x = 0, sum = 0; x < side; ++x) {
            sum += !dry({x,y}) || raised[index({x,y})];
            blocked[x+1+(y+1)*stride] = blocked[x+1+y*stride]+sum;
        }
        const auto fits = [&](XY first, XY last) {
            if (first.first < 0 || first.second < 0 || last.first >= side || last.second >= side) return false;
            const auto at = [&](int x, int y) { return blocked[x+y*stride]; };
            return at(last.first+1,last.second+1)+at(first.first,first.second)
                == at(first.first,last.second+1)+at(last.first+1,first.second);
        };
        for (bool alongX : {false,true}) {
            auto& sites = ridgeSites[alongX];
            sites.resize(side);
            for (int length : {8,12}) {
                // Keep the two extra wall rows beside the native ramp. The
                // ordinary contour still runs across the rest of this massif.
                constexpr int wallRoom = 3;
                RidgeRecipe recipe{{},-4-wallRoom,length+4+wallRoom,0,0};
                if (!BuildDryCliffTerrace(scene,alongX,length,recipe.cells)) continue;
                for (const auto& entry : recipe.cells) {
                    const auto at = entry.first;
                    const int lane = alongX ? at.second : at.first;
                    recipe.left = (std::min)(recipe.left,lane-wallRoom);
                    recipe.right = (std::max)(recipe.right,lane+wallRoom);
                }
                recipes[alongX].push_back(std::move(recipe));
            }
            for (const auto& run : runs) {
                if (run.alongX != alongX) continue;
                for (int crest = run.first+9; crest <= run.last-9; ++crest)
                    for (const auto& recipe : recipes[alongX]) {
                        const auto first = OnLine(alongX,crest+recipe.first,run.line+recipe.left);
                        const auto last = OnLine(alongX,crest+recipe.last,run.line+recipe.right);
                        if (crest+recipe.last <= run.last-3 && fits(first,last))
                            sites[run.line].push_back({&recipe,alongX,run.line,crest});
                    }
            }
        }
    }
    const auto ridgeFor = [&](const std::vector<Corridor>& legs) -> const RidgeSite* {
        if (!cliffCrossing) return nullptr;
        const RidgeSite* match = nullptr;
        int best = 0;
        for (const auto& leg : legs) for (const auto& site : ridgeSites[leg.alongX][leg.line]) {
            if (site.crest+site.recipe->first < leg.first+3 || site.crest+site.recipe->last > leg.last-3) continue;
            const auto origin = OnLine(site.alongX,site.crest,site.line);
            if (std::any_of(rejectedHighwayGradeSites_.begin(),rejectedHighwayGradeSites_.end(),[&](XY rejected) {
                return std::abs(origin.first-rejected.first) <= 6 && std::abs(origin.second-rejected.second) <= 6;
            })) continue;
            const int score = leg.Size()+site.recipe->last-std::abs(2*site.crest-leg.first-leg.last)/3;
            if (score > best) { best = score; match = &site; }
        }
        return match;
    };
    struct Route { std::vector<Corridor> legs; int cost; const RidgeSite* ridge; };
    std::vector<Route> routes;
    const uint32_t salt = config_.mapRngSeed ^ 0x6CA9B3u;
    const auto offer = [&](std::vector<Corridor> legs) {
        const auto ridge = ridgeFor(legs);
        if (nativeRidgeOnly && !ridge) return;
        const double share = coverage.SmallerSide(legs);
        if (share < .30) return;
        int length = 1-static_cast<int>(legs.size());
        int cost = 0;
        for (auto& leg : legs) {
            length += leg.Size();
            leg.bridges.erase(std::remove_if(leg.bridges.begin(),leg.bridges.end(),[&](int id) {
                const auto& bridge = lows[id];
                const int start = leg.alongX ? bridge.x : bridge.y;
                return start + bridge.length < leg.first || start > leg.last;
            }),leg.bridges.end());
            for (int id : leg.bridges) {
                const auto& bridge = lows[id];
                const int start = leg.alongX ? bridge.x : bridge.y;
                if (start-leg.first < BridgeApron || leg.last-start-bridge.length < BridgeApron) return;
            }
            for (int station = leg.first; station <= leg.last; ++station)
                cost += raised[index(OnLine(leg.alongX,station,leg.line))];
        }
        const int bends = static_cast<int>(legs.size())-1;
        if (length < bends * CellsPerBend + 2) return;
        cost = 3*cost + bends*18 + static_cast<int>((.5-share)*220);
        cost += CoordHash(legs[0].line,legs.back().line,salt)%13;
        routes.push_back({std::move(legs),cost,ridge});
    };
    const auto flatCorner = [&](XY at) {
        for (int y = -2; y <= 2; ++y) for (int x = -2; x <= 2; ++x)
            if (!dry({at.first+x, at.second+y})) return false;
        return true;
    };
    const auto offerBentRoutes = [&] {
        for (const auto& middle : runs) {
            std::vector<Corridor> ends;
            for (const auto& edge : runs) {
                if ((!edge.openFirst && !edge.openLast) || edge.alongX == middle.alongX
                    || edge.line < middle.first || edge.line > middle.last
                    || middle.line < edge.first || middle.line > edge.last) continue;
                if (!flatCorner(OnLine(middle.alongX,edge.line,middle.line))) continue;
                for (bool first : {false,true}) {
                    if (!(first ? edge.openFirst : edge.openLast)) continue;
                    auto end = edge;
                    if (!TrimAtCrossing(end,middle,first)) continue;
                    ends.push_back(end);
                    for (bool low : {false,true}) {
                        if (!(low ? middle.openFirst : middle.openLast)) continue;
                        auto leg = middle;
                        if (TrimAtCrossing(leg,end,low)) offer({leg,end});
                    }
                }
            }
            for (const auto& a : ends) for (const auto& b : ends) {
                if (a.line+6 > b.line) continue;
                auto leg = middle;
                if (TrimAtCrossing(leg,a,false) && TrimAtCrossing(leg,b,true)) offer({a,leg,b});
            }
        }
    };
    const auto fitFormation = [&] {
        std::stable_sort(routes.begin(),routes.end(),[](const Route& a,const Route& b) { return a.cost < b.cost; });
        const auto flatApproaches = [&](const Route& route) {
            return std::all_of(route.legs.begin(),route.legs.end(),[&](const Corridor& leg) {
                for (int station = leg.first; station <= leg.last; ++station)
                    for (int lane = -1; lane <= 1; ++lane)
                        if (raised[index(OnLine(leg.alongX,station,leg.line+lane))]) return false;
                return true;
            });
        };
        for (const auto& route : routes) {
            if (!route.ridge) continue;
            const auto& ridge = *route.ridge;
            // The corridor is reserved, but only the ridge changes heights
            // or tiles. A second shelf on the approach needs its own grade.
            if (!flatApproaches(route)) continue;
            const auto origin = OnLine(ridge.alongX,ridge.crest,ridge.line);
            const auto first = OnLine(ridge.alongX,ridge.crest+ridge.recipe->first,ridge.line+ridge.recipe->left);
            const auto last = OnLine(ridge.alongX,ridge.crest+ridge.recipe->last,ridge.line+ridge.recipe->right);
            const bool canRelocate = std::any_of(routes.begin(),routes.end(),[&](const Route& other) {
                if (!other.ridge) return false;
                const auto at = OnLine(other.ridge->alongX,other.ridge->crest,other.ridge->line);
                return (std::abs(at.first-origin.first) > 6 || std::abs(at.second-origin.second) > 6)
                    && flatApproaches(other);
            });
            coreHighwayRidge_ = {origin,first.first,first.second,last.first,last.second,canRelocate};
            if (decorativeTerrain_.empty()) decorativeTerrain_.resize(static_cast<size_t>(side)*side);
            for (const auto& entry : ridge.recipe->cells) {
                const auto offset = entry.first;
                const auto& art = entry.second;
                const XY at{origin.first+offset.first,origin.second+offset.second};
                auto* cell = GetCellAt(at.first,at.second);
                cell->IsoTileTypeIndex = art.tile;
                cell->Height = static_cast<uint8_t>(art.sub);
                cell->Level = datum+art.level;
                cell->SlopeIndex = art.ramp;
                decorativeTerrain_[index(at)] |= 32;
                WorkAt(at.first,at.second).Byte(69) = 1;
            }
            for (int station = ridge.crest+ridge.recipe->first; station <= ridge.crest+ridge.recipe->last; ++station)
                for (int lane = ridge.recipe->left; lane <= ridge.recipe->right; ++lane)
                    highwayTerrainReservation_.insert(OnLine(ridge.alongX,station,ridge.line+lane));
            for (const auto& leg : route.legs) {
                highwayGuides_.push_back({leg.alongX,leg.line,leg.first,leg.last,leg.openFirst,leg.openLast});
                for (int station = leg.first-2; station <= leg.last+2; ++station) for (int lane = -2; lane <= 2; ++lane) {
                    const auto at = OnLine(leg.alongX,station,leg.line+lane);
                    if (dry(at,true)) highwayTerrainReservation_.insert(at);
                }
            }
            protectPavedHighwayShoulders_ = true;
            DiagLog("HIGHWAY-RIDGE reserved axis=%c crest=%d,%d native-cells=%zu route-legs=%zu",
                ridge.alongX?'X':'Y',origin.first,origin.second,ridge.recipe->cells.size(),route.legs.size());
            return true;
        }
        if (nativeRidgeOnly) return false;
        int crossingCandidates = 0;
        for (const auto& route : routes) {
            if (cliffCrossing && ++crossingCandidates > 24) break;
            // A native corner projects beyond the height edge. Reserve two
            // extra rows for the wider corner and toe beside a graded road.
            const int shoulder = cliffCrossing ? 5 : 3;
            std::map<XY,int> formation;
            for (const auto& leg : route.legs) {
                // The physical boundary clips every lateral row at a
                // different station. Carry the full shoulder to that
                // boundary so the last corner has a native mate.
                const int edgeReach = cliffCrossing ? shoulder+1 : 2;
                const int from = leg.first - (leg.openFirst ? edgeReach : 0);
                const int to = leg.last + (leg.openLast ? edgeReach : 0);
                for (int station = from; station <= to; ++station) {
                    for (int lane = -shoulder; lane <= shoulder; ++lane) {
                        const auto at = OnLine(leg.alongX,station,leg.line+lane);
                        if (!dry(at,true)) continue;
                        const int level = datum + (std::abs(lane) == shoulder ? 4 : 0);
                        auto inserted = formation.emplace(at,level);
                        if (!inserted.second) inserted.first->second = (std::min)(level,inserted.first->second);
                    }
                }
            }
            for (auto& edit : formation)
                edit.second = (std::min)(edit.second,scene.cells.at(edit.first).level);
            std::array<CoreHighwayRamp,2> ramps{};
            if (cliffCrossing && std::none_of(route.legs.begin(),route.legs.end(),[&](const Corridor& leg) {
                return PlanCoreHighwayPlateau({leg.alongX,leg.line,leg.first,leg.last,leg.openFirst,leg.openLast},
                    datum,formation,ramps);
            })) continue;
            const auto fits = [&](const auto& entry) {
                const auto at = entry.first;
                for (int d : {North,East,South,West}) {
                    const XY other{at.first+MapGenRoads::DX[d],at.second+MapGenRoads::DY[d]};
                    const auto cell = scene.cells.find(other);
                    if (cell == scene.cells.end()) continue;
                    const auto cut = formation.find(other);
                    const int next = cut == formation.end() ? cell->second.level : cut->second;
                    if (std::abs(next-entry.second) > 4) return false;
                }
                return true;
            };
            if (!std::all_of(formation.begin(),formation.end(),fits)) continue;
            int cut = 0, raised = 0;
            for (const auto& edit : formation) {
                const auto at = edit.first;
                auto* cell = GetCellAt(at.first,at.second);
                cut += cell->Level > edit.second;
                raised += cell->Level < edit.second;
                cell->Level = edit.second;
                highwayTerrainReservation_.insert(at);
            }
            for (const auto& leg : route.legs)
                highwayGuides_.push_back({leg.alongX,leg.line,leg.first,leg.last,leg.openFirst,leg.openLast});
            const auto& first = route.legs.front();
            // A fully dry alignment can be paved while all of its
            // neighbors are still in the height field.
            if (cliffCrossing) {
                coreHighwayRamps_ = ramps;
                protectPavedHighwayShoulders_ = true;
                DiagLog("HIGHWAY-CORE cliff approaches=(%d,%d),(%d,%d) raised=%d",ramps[0].crest.X,ramps[0].crest.Y,
                    ramps[1].crest.X,ramps[1].crest.Y,raised);
            } else if (route.legs.size() == 1 && first.bridges.empty())
                PaveStraightHighway(first.alongX,first.line,datum);
            DiagLog("HIGHWAY-CORE reserved legs=%zu cut=%d formation=%zu survey=%zu",
                route.legs.size(),cut,formation.size(),routes.size());
            return true;
        }
        return false;
    };
    // A straight formation has no junction pads to fit. Try it first
    // before considering the combinations of perpendicular approaches.
    for (const auto& run : runs)
        if (run.openFirst && run.openLast) offer({run});
    if (fitFormation()) return;
    routes.clear();
    offerBentRoutes();
    if (!fitFormation()) DiagLog("HIGHWAY-CORE no grade formation routes=%zu",routes.size());
}

bool RandomMapGenerator::FitPlannedHighwayRamps()
{
    if (!coreHighwayRamps_[0].crest.X) return false;
    const auto random = rng_;
    const auto preview = foundationPreview_;
    const int building = currentBuildingType_;
    const size_t transactions = rampTransactions_.size(), placed = placedRamps_.size();
    const bool required = requiredRamp_;
    requiredRamp_ = true;
    // The reservation belongs to this road. Ordinary ramps must keep out,
    // but the native builder needs access to both reserved approaches.
    auto reservation = std::move(highwayTerrainReservation_);
    highwayTerrainReservation_.clear();
    const bool built = std::all_of(coreHighwayRamps_.begin(),coreHighwayRamps_.end(),[&](const CoreHighwayRamp& ramp) {
        auto* cell = GetCellAt(ramp.crest.X,ramp.crest.Y);
        auto* owner = FindRegionById(WorkAt(ramp.crest.X,ramp.crest.Y).data[14]);
        const bool made = StraightRampAt(owner,cell,-1,false,8,ramp.downhill)
            || RepairRampApproach(owner,cell,-1,ramp.downhill);
        if (!made) rejectedHighwayGradeSites_.emplace(ramp.crest.X,ramp.crest.Y);
        DiagLog("HIGHWAY-CORE fit cliff ramp at=%d,%d built=%d",ramp.crest.X,ramp.crest.Y,made);
        return made;
    });
    highwayTerrainReservation_ = std::move(reservation);
    requiredRamp_ = required;
    if (built) return true;

    for (size_t i = rampTransactions_.size(); i > transactions; --i)
        for (const auto& old : rampTransactions_[i-1].before) {
            const int x = old.cell.MapCoords & 0xffff, y = static_cast<uint32_t>(old.cell.MapCoords) >> 16;
            *GetCellAt(x,y) = old.cell;
            WorkAt(x,y) = old.work;
        }
    rampTransactions_.resize(transactions);
    placedRamps_.resize(placed);
    rng_ = random;
    foundationPreview_ = preview;
    currentBuildingType_ = building;
    highwayGuides_.clear();
    highwayTerrainReservation_.clear();
    protectPavedHighwayShoulders_ = false;
    return false;
}

void RandomMapGenerator::PlanHighwayRamps()
{
    if (FitPlannedHighwayRamps() || !highwayGuides_.empty() || protectPavedHighwayShoulders_) return;
    const bool needsCliff = NeedsHighwayCliffCrossing();
    const int density = MapGenControls::Percent(config_.highwayDensity);
    const uint32_t seed = CoordHash(size_.width, size_.height, config_.mapRngSeed ^ 0x9526u);
    const int quota = HighwayQuota(size_.width, size_.height, density, seed);
    const bool islands = UsesIslandWaterLayout(config_.landType);
    if (!density || !quota || config_.editorSelection[0] || !AllowsHighwayMapExit()
        || (!islands && !config_.connectivity) || pavedRoadSlopesIndex_ < 0
        || !TileCellHasFrame(pavedRoadSlopesIndex_,0)) return;

    const HighwayCoverage coverage(size_);
    const int side = size_.workSide;
    const auto present = [&](XY at) { return GetCellAt(at.first, at.second) != nullptr; };
    const auto surface = [&](XY at) -> RoadSurface {
        const auto* cell = GetCellAt(at.first, at.second);
        if (!cell || cell->SlopeIndex > 4 || IsWaterTile(cell) || IsShoreTile(cell) || cell->OverlayTypeIndex >= 0
            || (cell->AltFlags & AltCellFlags_ContainsBuilding)
            || IsBigRampPiece(cell) || IsPendingPlateauWaterPathBlocked(at.first, at.second)) return {};
        if (IsPlaceholderTile(cell)) return {cell->Level, cell->SlopeIndex};
        const auto* art = TileCellAttrAt(cell->IsoTileTypeIndex, cell->Height);
        if (!art || !art->hasFrame || LandTypeFromTerrainType(art->terrainType) == 3) return {};
        return {cell->Level, cell->SlopeIndex};
    };
    std::vector<RoadSurface> ground(static_cast<size_t>(side)*side);
    std::vector<uint8_t> nearShore(ground.size());
    const auto index = [&](XY at) { return at.first+side*at.second; };
    CellIterator scan;
    scan.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const auto* cell = scan.Next()) {
        const XY at{cell->MapCoords&0xffff, static_cast<uint32_t>(cell->MapCoords)>>16};
        ground[index(at)] = surface(at);
        if (IsShoreTile(cell)) for (int y = -1; y <= 1; ++y) for (int x = -1; x <= 1; ++x) {
            const XY neighbor{at.first+x,at.second+y};
            if (present(neighbor)) nearShore[index(neighbor)] = 1;
        }
    }
    const auto read = [&](XY at) {
        if (at.first < 0 || at.second < 0 || at.first >= side || at.second >= side) return RoadSurface{};
        return ground[index(at)];
    };
    const auto row = [&](bool alongX, int line, int station, bool apron = false) {
        return HighwayRow(alongX, line, station, [&](XY at) {
            const auto cell = read(at);
            return cell.level >= 0 && !apron && nearShore[index(at)] ? RoadSurface{} : cell;
        });
    };

    struct Grade {
        XY high;
        CellStruct downhill;
        int owner, target;
        int x, y, width, height;
        bool direct;
    };
    struct Passage {
        int last, exit, grade, bridge;
    };
    const auto lows = SurveyLowBridges();
    std::vector<Grade> grades;
    std::map<std::tuple<bool,int,int>, Passage> passages;
    for (size_t i = 0; i < lows.size(); ++i) {
        const auto& c = lows[i];
        const int first = c.dx ? c.x : c.y, line = c.dx ? c.y+1 : c.x+1;
        if (!BridgeApronsFit(Bridge{c.dx != 0,false,line,first-1,first+c.length+1,c.level,1,i},row)) continue;
        passages.emplace(std::make_tuple(c.dx != 0, line, first-1),
            Passage{first+c.length+1, c.level, -1, static_cast<int>(i)});
    }

    for (bool alongX : {true, false}) for (int line = 1; line < side-1; ++line)
    for (int station = 8; station < side-8; ++station) {
        const auto high = OnLine(alongX, station, line);
        const auto* cell = GetCellAt(high.first, high.second);
        if (!cell || cell->Level < 4 || cell->SlopeIndex || !IsPlaceholderTile(cell)) continue;
        for (int sign : {-1, 1}) {
            const int dx = alongX ? sign : 0, dy = alongX ? 0 : sign;
            const auto low = OnLine(alongX, station+sign, line);
            const auto* foot = GetCellAt(low.first, low.second);
            if (!foot || foot->Level != cell->Level-4 || foot->SlopeIndex || !IsPlaceholderTile(foot)) continue;
            const int ownerId = WorkAt(high.first, high.second).data[14];
            auto* owner = FindRegionById(ownerId);
            if (!owner || cell->Level != owner->level || !RampPlacementAllowed(high.first, high.second, ownerId, cell->Level)) continue;
            const int target = WorkAt(low.first, low.second).data[14];
            const auto* lower = FindRegionById(target);
            if (!lower || lower->waterFamily || lower->level != foot->Level) continue;
            const auto highRow = row(alongX, line, station-2*sign);
            const auto lowRow = row(alongX, line, station+6*sign);
            if (!highRow.Flat() || highRow.level != cell->Level || !lowRow.Flat() || lowRow.level != foot->Level) continue;
            int x,y,w,h;
            RampBuilderBlockRect(high.first, high.second, dx, dy, 4, x, y, w, h);
            if (!RampBuilderBorderFits(x, y, w, h, cell->Level, foot->Level)) continue;
            const bool direct = RampCorridorFits(high.first, high.second, dx, dy, 4, cell->Level, ownerId, target, true)
                && RampRectClear(owner,x,y,w,h,target);
            if (!direct && !PlanRampApproach(high.first,high.second,dx,dy,cell->Level)) continue;
            // Both sides of the prospective ramp are already part of a dry
            // corridor. Reshape the shoulder only if that corridor is chosen.
            const int first = sign > 0 ? station-2 : station-6;
            const int last = sign > 0 ? station+6 : station+2;
            if (passages.emplace(std::make_tuple(alongX,line,first),
                Passage{last, sign > 0 ? foot->Level : cell->Level, static_cast<int>(grades.size()), -1}).second) {
                grades.push_back({high, {static_cast<int16_t>(dx), static_cast<int16_t>(dy)},
                    ownerId, target, x, y, w, h, direct});
            }
        }
    }
    if (grades.empty()) return;

    struct Run {
        Corridor corridor;
        std::vector<int> grades;
    };
    std::vector<Run> runs;
    for (bool alongX : {true, false}) for (int line = 1; line < side-1; ++line) {
        int first = -1, last = -1, farLanding = -1;
        RoadSurface prior;
        std::vector<int> slopes, bridges;
        const auto finish = [&]() {
            if (first >= 0 && last-first >= 8) {
                const bool openFirst = HighwayEdgeReach(alongX,line,first,-1,row(alongX,line,first).level,read,present) >= 0;
                const bool openLast = HighwayEdgeReach(alongX,line,last,1,row(alongX,line,last).level,read,present) >= 0;
                runs.push_back({{alongX,line,first,last,0,0,openFirst,openLast,bridges},slopes});
            }
            first = last = -1;
            prior = {};
            slopes.clear();
            bridges.clear();
        };
        for (int station = 1; station < side-1; ++station) {
            const auto jump = passages.find({alongX,line,station});
            const bool bridgeEntrance = jump != passages.end() && jump->second.bridge >= 0;
            const auto strip = row(alongX,line,station,bridgeEntrance || station == farLanding);
            if (!strip.Follows(prior)) finish();
            if (strip.level < 0 || (first < 0 && !strip.Flat())) continue;
            if (first < 0) first = station;
            if (strip.Flat()) last = station;
            prior = strip;
            if (!strip.Flat() || jump == passages.end() || station-first < 2) continue;
            const auto& p = jump->second;
            if (p.grade >= 0) slopes.push_back(p.grade);
            else {
                bridges.push_back(p.bridge);
                farLanding = p.last;
            }
            prior = {p.exit, 0};
            station = p.last-1;
        }
        finish();
    }

    struct Route {
        std::vector<Corridor> legs;
        std::vector<int> grades;
        int rank;
    };
    std::vector<Route> routes;
    const auto offer = [&](std::vector<Corridor> legs, const std::vector<int>& proposedGrades) {
        int length = 1-static_cast<int>(legs.size()), depth = 0, exits = 0, crossings = 0;
        std::vector<int> used;
        for (auto& c : legs) {
            length += c.Size();
            depth = (std::max)(depth, coverage.Depth(c));
            exits += c.openFirst+c.openLast;
            for (int id : proposedGrades) {
                const auto& g = grades[id];
                if (c.alongX != (g.downhill.X != 0)
                    || c.line != (c.alongX ? g.high.second : g.high.first)) continue;
                const int station = c.alongX ? g.high.first : g.high.second;
                if (station < c.first-1 || station > c.last+1) continue;
                // A corner needs a flat landing outside the ramp's shoulders.
                if ((!c.openFirst && station-c.first < 7) || (!c.openLast && c.last-station < 7)) return;
                used.push_back(id);
            }
            c.bridges.erase(std::remove_if(c.bridges.begin(),c.bridges.end(),[&](int id) {
                const auto& b = lows[id];
                const int station = c.alongX ? b.x : b.y;
                return station+b.length < c.first || station > c.last;
            }),c.bridges.end());
            for (int id : c.bridges) {
                const auto& b = lows[id];
                const int station = c.alongX ? b.x : b.y;
                if (station-1 < c.first || station+b.length+1 > c.last) return;
                ++crossings;
            }
        }
        if (used.empty() || used.size() > 4 || !exits || depth < coverage.interior
            || length < (std::max)(coverage.interior+10, (static_cast<int>(legs.size())-1)*CellsPerBend)) return;
        const int span = HighwayEndpointSpan(legs);
        if (exits == 2 && (span < 2*coverage.interior || length > span+2*coverage.interior)) return;
        const int reshapes = static_cast<int>(std::count_if(used.begin(), used.end(), [&](int id) { return !grades[id].direct; }));
        const bool core = density > 50 && exits == 2 && coverage.SmallerSide(legs) >= .30;
        if (needsCliff && !core) return;
        routes.push_back({std::move(legs), std::move(used),
            core*20000+exits*2000+length*5+span*8+depth*18+crossings*180-reshapes*25});
    };

    const auto cornerFits = [&](const Corridor& a,const Corridor& b) {
        const auto center = a.alongX ? XY{b.line,a.line} : XY{a.line,b.line};
        const int level = read(center).level;
        for (int x = -2; x <= 2; ++x) for (int y = -2; y <= 2; ++y) {
            const auto at = read({center.first+x,center.second+y});
            if (!at.Flat() || at.level != level) return false;
        }
        return true;
    };
    struct Approach { Corridor leg; const Run* run; };
    const auto edgeApproaches = [&](const Corridor& middle) {
        std::vector<Approach> edges;
        for (const auto& run : runs) {
            const auto& corridor = run.corridor;
            if (corridor.alongX == middle.alongX || (!corridor.openFirst && !corridor.openLast)
                || corridor.line < middle.first || corridor.line > middle.last
                || middle.line < corridor.first || middle.line > corridor.last
                || !cornerFits(middle,corridor)) continue;
            for (bool keepFirst : {true,false}) {
                if (!(keepFirst ? corridor.openFirst : corridor.openLast)) continue;
                auto leg = corridor;
                if (TrimAtCrossing(leg,middle,keepFirst)) edges.push_back({std::move(leg),&run});
            }
        }
        return edges;
    };
    for (const auto& a : runs) {
        const auto& center = a.corridor;
        if (!a.grades.empty()) offer({center},a.grades);
        if ((!needsCliff && quota < 2) || (a.grades.empty() && center.bridges.empty())) continue;
        const auto edges = edgeApproaches(center);
        for (const auto& edge : edges) {
            for (bool keepFirst : {true, false}) {
                auto leg = center;
                if (!(keepFirst ? leg.openFirst : leg.openLast) || !TrimAtCrossing(leg,edge.leg,keepFirst)) continue;
                auto needed = a.grades;
                needed.insert(needed.end(),edge.run->grades.begin(),edge.run->grades.end());
                offer({leg,edge.leg},needed);
            }
        }
        if (!needsCliff && quota < 3) continue;
        for (const auto& first : edges) for (const auto& last : edges) {
            if (last.leg.line-first.leg.line < coverage.interior) continue;
            auto leg = center;
            if (!TrimAtCrossing(leg,first.leg,false) || !TrimAtCrossing(leg,last.leg,true)) continue;
            auto needed = a.grades;
            needed.insert(needed.end(),first.run->grades.begin(),first.run->grades.end());
            needed.insert(needed.end(),last.run->grades.begin(),last.run->grades.end());
            offer({first.leg,leg,last.leg},needed);
        }
    }

    std::stable_sort(routes.begin(), routes.end(), [](const Route& a, const Route& b) { return a.rank > b.rank; });
    DiagLog("HIGHWAY-ALIGNMENTS runs=%zu grades=%zu routes=%zu through=%zu",runs.size(),grades.size(),routes.size(),
        static_cast<size_t>(std::count_if(routes.begin(),routes.end(),[](const Route& r) { return r.rank >= 4000; })));

    // Apply a route's selected cuts together. Record the native builder's
    // local writes so that an unusable descent rolls back the ascent too.
    std::set<std::vector<int>> attempted;
    std::set<int> rejectedGrades;
    for (const auto& route : routes) {
        if (attempted.size() >= 8 || rejectedGrades.size() >= 16) break;
        if (std::any_of(route.grades.begin(),route.grades.end(),[&](int id) { return rejectedGrades.count(id) != 0; })) continue;
        if (!attempted.insert(route.grades).second) continue;
        std::map<XY, RampCellBackup> previous;
        const auto rng = rng_;
        const auto foundation = foundationPreview_;
        const int building = currentBuildingType_;
        const size_t placed = placedRamps_.size(), transactions = rampTransactions_.size();
        bool built = true;
        std::set<XY> edited;
        for (int id : route.grades) {
            const auto& g = grades[id];
            bool overlaps = false;
            for (int y = g.y-1; y <= g.y+g.height; ++y) for (int x = g.x-1; x <= g.x+g.width; ++x) {
                const auto* cell = GetCellAt(x,y);
                if (cell) previous.emplace(XY{x,y},RampCellBackup{*cell,WorkAt(x,y)});
                overlaps |= edited.count({x,y}) != 0;
            }
            auto* owner = FindRegionById(g.owner);
            auto* cell = GetCellAt(g.high.first,g.high.second);
            if ((g.direct && StraightRampAt(owner,cell,g.target,false,8,g.downhill))
                || RepairRampApproach(owner,cell,g.target,g.downhill)) {
                for (const auto& saved : rampTransactions_.back().before)
                    edited.emplace(saved.cell.MapCoords&0xffff,static_cast<uint32_t>(saved.cell.MapCoords)>>16);
                continue;
            }
            DiagLog("HIGHWAY-ALIGNMENT ramp-rejected at=%d,%d dir=%d,%d",g.high.first,g.high.second,g.downhill.X,g.downhill.Y);
            // A different route can reuse this mouth. Cache the rejection
            // only when no earlier ramp changed any of its native supports.
            if (!overlaps) {
                rejectedGrades.insert(id);
                attempted.erase(route.grades);
            }
            built = false;
            break;
        }
        const auto bridgesAt = [&](const Corridor& c, int station) {
            return std::any_of(c.bridges.begin(),c.bridges.end(),[&](int id) {
                const auto& b = lows[id];
                const int first = c.alongX ? b.x : b.y;
                return station >= first && station <= first+b.length;
            });
        };
        const auto acceptTread = [&](const Route& proposal) {
            std::set<XY> tread;
            for (const auto& c : proposal.legs) {
                RoadSurface prior;
                for (int station = c.first; station <= c.last; ++station) {
                    if (bridgesAt(c,station)) continue;
                    const auto next = HighwayRow(c.alongX,c.line,station,surface);
                    if (!next.Follows(prior)) return false;
                    prior = next;
                    for (int lane = -1; lane <= 1; ++lane) tread.insert(OnLine(c.alongX,station,c.line+lane));
                }
            }
            if (HighwayEndpointSpan(proposal.legs) > 0) {
                if (!ClearHighwayCliffShoulders(tread)) return false;
                highwayTerrainReservation_.insert(tread.begin(),tread.end());
            }
            for (const auto& c : proposal.legs) {
                highwayGuides_.push_back({c.alongX,c.line,c.first,c.last,c.openFirst,c.openLast});
                DiagLog("HIGHWAY-ALIGNMENT axis=%c line=%d stations=%d..%d exits=%d",
                    c.alongX ? 'X' : 'Y',c.line,c.first,c.last,c.openFirst+c.openLast);
            }
            for (int id : proposal.grades) {
                const auto& g = grades[id];
                DiagLog("HIGHWAY-RAMP at=%d,%d dir=%d,%d linked-ramps=%zu",
                    g.high.first,g.high.second,g.downhill.X,g.downhill.Y,route.grades.size());
            }
            return true;
        };
        if (built) {
            // Two alignments can share the same grades and turn at different
            // stations. Check those shoulders before cutting another ramp.
            int checked = 0;
            for (const auto& candidate : routes) {
                if (candidate.grades != route.grades) continue;
                if (checked++ == 12) break;
                if (acceptTread(candidate)) return;
            }
        }
        for (const auto& saved : previous) {
            const auto& at = saved.first;
            const auto& old = saved.second;
            *GetCellAt(at.first,at.second) = old.cell;
            WorkAt(at.first,at.second) = old.work;
        }
        placedRamps_.resize(placed);
        rampTransactions_.resize(transactions);
        rng_ = rng;
        foundationPreview_ = foundation;
        currentBuildingType_ = building;
    }
}

std::vector<uint8_t> RandomMapGenerator::PendingWaterfallWallRoom(const Snapshot& scene) const
{
    if (waterfallApron_.empty()) return {};
    const int side = size_.workSide;
    std::vector<uint8_t> room(static_cast<size_t>(side)*side);
    constexpr XY neighbors[] = {{0,-1},{1,0},{0,1},{-1,0}};
    constexpr int landing = MapGenControls::WaterfallBankClearance;
    for (const auto& entry : scene.cells) {
        const auto at = entry.first;
        const auto& cell = entry.second;
        if (cell.ramp || scene.shapes.count(cell.tile) || !IsReservedWaterfallApron(at.first,at.second)) continue;
        for (const auto step : neighbors) {
            const XY low{at.first+step.first,at.second+step.second};
            const auto foot = scene.cells.find(low);
            if (foot == scene.cells.end() || cell.level < foot->second.level+4
                || foot->second.ramp || scene.shapes.count(foot->second.tile)) continue;
            // The water stage fixes this rise before a dry cliff is drawn.
            // Keep its native foot and returns available when surveying an
            // independent bridge formation on the lower grade.
            for (int y = (std::max)(0,low.second-landing); y <= (std::min)(side-1,low.second+landing); ++y)
                for (int x = (std::max)(0,low.first-landing); x <= (std::min)(side-1,low.first+landing); ++x)
                    room[x+side*y] = 1;
        }
    }
    return room;
}

bool RandomMapGenerator::PlaceDryHighwayWithBanks()
{
    if (waterAmount_ >= 70 || !NeedsHighwayCliffCrossing() || bridgeSetIndex_ < 0
        || !ElevatedBridgeBankRows()) return false;
    const uint32_t seed = CoordHash(size_.width,size_.height,config_.mapRngSeed ^ 0x37B5u);
    // Leave other maps to the ordinary plateau and valley survey. An
    // engineered viaduct is one of the possible core routes at high density.
    if (!designCoreCliffCrossing_ && seed%100 >= static_cast<unsigned>(config_.highwayDensity/2)) return false;

    const auto scene = CaptureTerrainConnections();
    const int side = size_.workSide, datum = baseLevel_;
    const HighwayCoverage coverage(size_);
    const auto shores = HighwayShoreLevels(scene,side);
    const auto wallRoom = PendingWaterfallWallRoom(scene);
    std::vector<uint8_t> flat(shores.size(),0);
    for (const auto& entry : scene.cells) {
        const auto at = entry.first;
        const auto& cell = entry.second;
        const auto index = at.first+side*at.second;
        if (cell.level == datum && !cell.locked && !cell.ramp && cell.overlay < 0 && !cell.waterfallPlane
            && !scene.shapes.count(cell.tile) && !scene.roadShapes.count(cell.tile)
            && (wallRoom.empty() || !wallRoom[index]) && !HighwayNeedsShoreSetback(datum,shores[index])) flat[index] = 1;
    }
    const auto present = [&](XY at) { return !OutsideMap(scene,at); };
    const auto dry = [&](XY at) {
        return at.first >= 0 && at.first < side && at.second >= 0 && at.second < side
            && flat[at.first+side*at.second];
    };
    const auto ground = [&](XY at) { return dry(at) ? RoadSurface{datum,0} : RoadSurface{}; };
    const auto roadRow = [&](bool alongX, int line, int station) { return HighwayRow(alongX,line,station,ground); };
    struct Alignment { bool alongX; int line, first, last, rank; };
    std::vector<Alignment> alignments;
    for (bool alongX : {false,true}) for (int line = 5; line < side-5; ++line) {
        int first = 1;
        while (first < side-1 && !roadRow(alongX,line,first).Flat()) ++first;
        if (first >= side-1 || HighwayEdgeReach(alongX,line,first,-1,datum,ground,present) < 0) continue;
        const auto exit = FollowHighwayGround(alongX,line,first,1,roadRow,ground,present);
        if (!exit.Open() || exit.station-first < 54) continue;
        const double share = coverage.SmallerSide({{alongX,line,first,exit.station,0,0,true,true,{}}});
        if (share < .31) continue;
        const int rank = static_cast<int>(share*200)+static_cast<int>(CoordHash(line,first,seed)%51);
        alignments.push_back({alongX,line,first,exit.station,rank});
    }
    std::stable_sort(alignments.begin(),alignments.end(),[](const Alignment& a, const Alignment& b) { return a.rank > b.rank; });
    if (alignments.empty()) {
        DiagLog("HIGHWAY-DRY-BRIDGE no through alignment on the dry plane");
        return false;
    }

    struct Support { RoadEdits cells; int length = 0; };
    std::array<std::array<Support,2>,2> arts;
    for (bool alongX : {false,true}) for (int end = 0; end < 2; ++end) {
        auto& support = arts[alongX][end];
        support.length = 5+static_cast<int>(CoordHash(alongX,end,seed)%7);
        if (!BuildDryCliffTerrace(scene,alongX,support.length,support.cells,1-end)) {
            support.length = 8;
            if (!BuildDryCliffTerrace(scene,alongX,support.length,support.cells,1-end)) support.cells.clear();
        }
    }
    int fitted = 0;
    for (const auto& route : alignments) {
        const auto& firstBank = arts[route.alongX][0];
        const auto& lastBank = arts[route.alongX][1];
        if (firstBank.cells.empty() || lastBank.cells.empty()) continue;
        const int mid = (route.first+route.last)/2;
        const int length = 8+static_cast<int>(CoordHash(route.line,mid,seed)%13);
        const auto position = [&](int station) { return OnLine(route.alongX,station,route.line); };
        const auto fits = [&](const Support& support, XY origin) {
            return std::all_of(support.cells.begin(),support.cells.end(),[&](const RoadEdits::value_type& cell) {
                return dry({origin.first+cell.first.first,origin.second+cell.first.second});
            });
        };
        // Lay out the cliff heads and both downhill approaches on the same
        // surveyed through road. The space below the deck stays at its datum.
        for (int offset : {0,-9,9,-18,18}) {
            const int first = mid+offset-length/2, last = first+length-1;
            const XY start = position(first-3-firstBank.length), finish = position(last+3);
            if (!fits(firstBank,start) || !fits(lastBank,finish)) continue;
            auto draft = scene;
            ApplyHighwayBank(draft,firstBank.cells,start,datum);
            ApplyHighwayBank(draft,lastBank.cells,finish,datum);
            const HighwayBridgePlan plan{draft,scene,{{route.alongX,route.line,first,last}},true};
            if (PlacePreferredElevatedHighway(nullptr,&plan)) {
                DiagLog("HIGHWAY-DRY-BRIDGE planned axis=%c line=%d stations=%d..%d",
                    route.alongX ? 'X' : 'Y',route.line,first,last);
                return true;
            }
            if (++fitted == 6) break;
        }
        if (fitted == 6) break;
    }
    DiagLog("HIGHWAY-DRY-BRIDGE no paired supports alignments=%zu fitted=%d",alignments.size(),fitted);
    return false;
}

bool RandomMapGenerator::PlaceWetHighwayWithBanks()
{
    const bool optionalIslandRoute = PrefersIslandHighwaySplit() && globalOptions_.cliffDensity > 0;
    if (waterSourceCodes_.empty() || bridgeSetIndex_ < 0
        || (!NeedsHighwayCliffCrossing() && !optionalIslandRoute) || !ElevatedBridgeBankRows()) return false;

    const auto scene = CaptureTerrainConnections();
    const auto shore = Check(scene);
    // An upstream waterfall leaves its dry shelves as a height field until
    // native walls are fitted. A separate crossing can use the established
    // low banks as long as it leaves those pending joints unchanged.
    const bool pendingWalls = shore.HardErrors() && !waterfallApron_.empty() && OnlyPendingWaterfallWalls(shore);
    if (shore.HardErrors() && !pendingWalls) {
        DiagLog("HIGHWAY-LAKE deferred for initial terrain hard=%d shore=%d",shore.HardErrors(),shore.Count("shore_port"));
        return false;
    }
    const int side = size_.workSide, datum = baseLevel_;
    const HighwayCoverage coverage(size_);
    const auto wallRoom = PendingWaterfallWallRoom(scene);
    enum class Surface { Blocked, Land, Shore, WetShore, Water, StandingWater };
    std::vector<Surface> surfaces(static_cast<size_t>(side)*side, Surface::Blocked);
    for (const auto& entry : scene.cells) {
        const auto at = entry.first;
        const auto& cell = entry.second;
        if (cell.locked || cell.ramp || cell.overlay >= 0 || cell.level != datum || cell.waterfallPlane) continue;
        const auto shape = scene.shapes.find(cell.tile);
        const int index = at.first+side*at.second;
        if (shape == scene.shapes.end() && !scene.roadShapes.count(cell.tile)
            && (wallRoom.empty() || !wallRoom[index])) surfaces[index] = Surface::Land;
        else if (shape != scene.shapes.end() && shape->second.kind == Kind::Shore)
            surfaces[index] = WetHighwayShore(shape->second,cell) ? Surface::WetShore : Surface::Shore;
        else if (shape != scene.shapes.end() && shape->second.kind == Kind::Water
            && shape->second.frames.size() == 1 && shape->second.slot != 7 && shape->second.slot != 8 && shape->second.slot != 14) {
            const int code = waterSourceCodes_[index];
            const bool standing = code > 0 && (code == seaWaterCode_
                || std::find(lakeSourceCodes_.begin(),lakeSourceCodes_.end(),code) != lakeSourceCodes_.end());
            surfaces[index] = standing ? Surface::StandingWater : Surface::Water;
        }
    }
    const auto read = [&](XY at) {
        if (at.first < 0 || at.second < 0 || at.first >= side || at.second >= side) return Surface::Blocked;
        return surfaces[at.first+side*at.second];
    };
    const auto wet = [](Surface surface) {
        return surface == Surface::WetShore || surface == Surface::Water || surface == Surface::StandingWater;
    };
    struct BankSupport { RoadEdits cells; int length; };
    std::array<std::array<std::vector<BankSupport>,2>,2> supports;
    for (bool axis : {false,true}) for (int end = 0; end < 2; ++end) {
        const int first = 5+static_cast<int>(CoordHash(axis,end,config_.mapRngSeed)%2)*3;
        for (int length : {first,13-first,3,2,12}) {
            BankSupport support{{},length};
            if (BuildDryCliffTerrace(scene,axis,length,support.cells,1-end))
                supports[axis][end].push_back(std::move(support));
        }
    }
    const auto bankOffset = [&](bool alongX, int end, const Placement& head, const BankSupport& support) -> XY {
        const auto& direction = MapGenWoodBridges::Heads[(alongX ? 0 : 2)+end];
        const auto shift = OnLine(alongX,end ? 0 : support.length,0);
        return {head.x+direction.entryX-shift.first,head.y+direction.entryY-shift.second};
    };
    const auto fitsSupport = [&](const BankSupport& support, XY shift) {
        return std::all_of(support.cells.begin(),support.cells.end(),[&](const RoadEdits::value_type& edit) {
            return read({shift.first+edit.first.first,shift.second+edit.first.second}) == Surface::Land;
        });
    };
    struct BankSite { Placement head; int dock; bool native; bool contourRoom; };
    struct WetSpan {
        HighwayRun run{};
        std::array<std::vector<BankSite>,2> banks;
        int rank = 0, nativeBanks = 0;
        bool Fits() const { return run.first < run.last; }
    };
    struct Crossing {
        std::vector<WetSpan> spans;
        int rank = 0, nativeBanks = 0;
        int startingRoom = 0;
    };

    // Survey the same island floor on every alignment. Lines close to a
    // base's center can divide its only level ground between two unusable
    // pockets. Favor the lanes with room for a base beside the bridge
    // approaches, then prove the exact compact footprint on the paved draft.
    std::array<std::vector<int>,2> islandRoom;
    if (config_.landType == RmLandType::Archipelago && config_.playerCount > 0) {
        constexpr int clearance = MapGenWoodBridges::RoadHalfWidth + BridgeApron;
        const int floorTarget = config_.startingArea + config_.startingArea/3;
        for (bool alongX : {false,true}) {
            auto& room = islandRoom[alongX];
            room.assign(side,0);
            for (int island : primaryIslandIds_) {
                std::vector<int> prefix(side+1,0);
                for (const auto& entry : scene.cells) {
                    const auto at = entry.first;
                    if (read(at) != Surface::Land || SourceIslandAt(at,0) != island) continue;
                    const CellStruct coords{static_cast<int16_t>(at.first),static_cast<int16_t>(at.second)};
                    if (IsWithinUsableArea(coords,true)) ++prefix[(alongX ? at.second : at.first)+1];
                }
                for (int line = 0; line < side; ++line) prefix[line+1] += prefix[line];
                for (int line = clearance; line < side-clearance; ++line) {
                    const int before = prefix[line-clearance];
                    const int after = prefix.back()-prefix[line+clearance+1];
                    room[line] += (std::min)(floorTarget,(std::max)(before,after));
                }
            }
        }
    }
    std::vector<Crossing> candidates;
    const auto surveySpan = [&](bool alongX, int line, int edgeFirst, int edgeLast,
                                bool openFirst, bool openLast, bool includeWetShore) -> WetSpan {
        const auto at = [&](int station, int lane = 0) { return OnLine(alongX,station,line+lane); };
        int first = edgeLast, last = edgeFirst, water = 0;
        for (int station = edgeFirst; station <= edgeLast; ++station) {
            const auto cell = read(at(station));
            if (includeWetShore ? !wet(cell) : cell != Surface::StandingWater) continue;
            first = (std::min)(first,station);
            last = station;
            ++water;
        }
        // Several wet beach frames can form most of a narrow river. They are
        // valid under a short deck, but cannot hold a lake relay or serve as
        // the open-water exit beyond the map edge.
        const int minWet = includeWetShore ? 3 : 22;
        const int wetShare = includeWetShore ? 1 : 3;
        if (water < minWet || water*4 < (last-first+1)*wetShare) return {};
        WetSpan candidate{{alongX,line,first,last}};
        bool fits = true;
        int banks = 0, totalRoom = 0;
        for (int end = 0; end < 2 && fits; ++end) {
            const int edge = end ? edgeLast : edgeFirst;
            int& dock = end ? candidate.run.last : candidate.run.first;
            const int intoLake = end ? -1 : 1;
            if ((end ? openLast : openFirst) && std::abs(dock-edge) <= 2
                && PavedBridgeLeavesMap(scene,at(edge),alongX,-intoLake,datum)) {
                dock = edge;
                continue;
            }
            const auto& art = MapGenWoodBridges::Heads[(alongX ? 0 : 2)+end];
            const int tile = bridgeSetIndex_+art.slot-1;
            const auto headArt = scene.shapes.find(tile);
            if (headArt == scene.shapes.end() || headArt->second.frames.empty()) { fits = false; break; }
            const auto& bankArts = supports[alongX][end];
            auto& sites = candidate.banks[end];
            fits = false;
            for (int setback = includeWetShore ? 2 : 4; setback <= 9; ++setback) {
                const int anchor = dock-intoLake*setback;
                const XY origin = at(anchor,-MapGenWoodBridges::HeadWidth/2);
                const int apron = anchor+(end ? 2 : -1);
                const bool mapEdge = end ? openLast : openFirst;
                // Internal banks face each other across a small island.
                // The combined native grades prove their dry approach;
                // a long margin on each side would discard that island.
                const int approachRoom = mapEdge ? 13 : 6;
                if ((apron-edge)*intoLake < approachRoom) continue;
                // Reserve the real five-wide head and its three-lane road.
                // The sides may bend around them where a rectangular bank
                // would cross a beach. The native fitter proves those joins.
                if (std::any_of(headArt->second.frames.begin(),headArt->second.frames.end(),[&](const Frame& frame) {
                    return read({origin.first+frame.x,origin.second+frame.y}) != Surface::Land;
                })) continue;
                bool approach = true;
                for (int station = apron; approach && (station-edge)*intoLake >= 0; station -= intoLake)
                    for (int lane = -MapGenWoodBridges::RoadHalfWidth; lane <= MapGenWoodBridges::RoadHalfWidth; ++lane) {
                        const auto approachCell = at(station,lane);
                        if (!OutsideMap(scene,approachCell) && read(approachCell) != Surface::Land) {
                            approach = false;
                            break;
                        }
                    }
                if (!approach) continue;
                const Placement proposed{origin.first,origin.second,tile,datum,true};
                const bool native = std::any_of(bankArts.begin(),bankArts.end(),[&](const BankSupport& support) {
                    return fitsSupport(support,bankOffset(alongX,end,proposed,support));
                });
                // The two shoulders can narrow independently toward a
                // cove. A full rectangular bank would discard this head
                // even though the bridge and its graded tread fit.
                int dryRoom = 0;
                for (int depth = -3; depth <= 10; ++depth)
                    for (int lane = -4; lane <= 4; ++lane)
                        dryRoom += read(at(apron-depth*intoLake,lane)) == Surface::Land;
                sites.push_back({proposed,anchor+(end ? -1 : 2),native,dryRoom >= 77});
            }
            std::stable_sort(sites.begin(),sites.end(),[](const BankSite& a, const BankSite& b) { return a.native > b.native; });
            fits = !sites.empty();
            if (fits) {
                dock = sites.front().dock;
                candidate.nativeBanks += sites.front().native;
                ++banks;
                totalRoom += (std::min)(22,std::abs(dock-edge));
            }
        }
        if (!fits || !banks || water*4 < (candidate.run.last-candidate.run.first+1)*wetShare) return {};
        for (int station = candidate.run.first; station <= candidate.run.last && fits; ++station)
            for (int lane = -1; lane <= 1; ++lane) if (!OutsideMap(scene,at(station,lane))
                && read(at(station,lane)) == Surface::Blocked) { fits = false; break; }
        if (!fits) return {};
        candidate.rank = 6*totalRoom+2*water;
        return candidate;
    };
    const auto relayLibrary = PrepareHighwayRelays(scene);
    const auto& relayArts = relayLibrary.straight;
    const auto hasSpanChain = [&](const HighwayRun& span) {
        // Dry landings do not add room for relay islands. Reject an alignment
        // that cannot span the original water before fitting either cliff bank.
        const auto chain = PlanLakeSpans(span.first,span.last,relayArts[span.alongX],
            [&](int station, const LakeRelay& art) {
                const auto at = OnLine(span.alongX,station,span.line);
                return !art.cells.empty() && std::all_of(art.collar.begin(),art.collar.end(),[&](XY delta) {
                    const auto surface = read({at.first+delta.first,at.second+delta.second});
                    return surface == Surface::Water || surface == Surface::StandingWater;
                });
            }, [](int,int,int) { return 0; });
        return !chain.spans.empty();
    };
    // An occupied island cannot serve as an artificial water relay. Split
    // at each suitable dry reach, and solve the chain of feasible spans
    // before fitting any contour. The sections between bridge heads keep
    // their dry terrain and carry ordinary roads and native cliff grades.
    for (bool alongX : {false,true}) for (int line = 5; line < side-5; ++line) {
        const auto at = [&](int station, int lane = 0) { return OnLine(alongX,station,line+lane); };
        int first = 1, last = side-2;
        while (first <= last && OutsideMap(scene,at(first))) ++first;
        while (last >= first && OutsideMap(scene,at(last))) --last;
        if (last-first < 45) continue;
        const double share = coverage.SmallerSide({{alongX,line,first,last,0,0,true,true,{}}});
        if (share < .31) continue;
        const int rank = static_cast<int>(share*400) + static_cast<int>(CoordHash(line,first,config_.mapRngSeed)%61);
        const int startingRoom = islandRoom[alongX].empty() ? 0 : islandRoom[alongX][line];
        auto single = surveySpan(alongX,line,first,last,true,true,false);
        bool canSpan = single.Fits() && hasSpanChain(single.run);
        if (!canSpan) {
            // A river-fed basin can be wide enough for a relay even when
            // its source is labelled as river. Prove the actual water
            // collar and let the final deck proof measure its wet span.
            single = surveySpan(alongX,line,first,last,true,true,true);
            canSpan = single.Fits() && hasSpanChain(single.run);
        }
        if (canSpan) {
            const int score = single.rank, nativeBanks = single.nativeBanks;
            candidates.push_back({{std::move(single)},rank+score,nativeBanks,startingRoom});
        }

        std::vector<int> splits{first};
        int dryStart = first;
        bool sawWater = false;
        for (int station = first; station <= last; ++station) {
            if (read(at(station,-1)) == Surface::Land && read(at(station)) == Surface::Land
                && read(at(station,1)) == Surface::Land) continue;
            // Both heads and their descent need room on a real dry reach.
            if (sawWater && station-dryStart >= 21 && last-station >= 8)
                splits.push_back((dryStart+station)/2);
            sawWater |= wet(read(at(station)));
            dryStart = station+1;
        }
        if (splits.size() == 1) continue;
        splits.push_back(last);
        std::vector<Crossing> paths(splits.size());
        paths.front().rank = rank;
        paths.front().startingRoom = startingRoom;
        for (size_t from = 0; from+1 < splits.size(); ++from) {
            const auto& prefix = paths[from];
            if (from && prefix.spans.empty()) continue;
            for (size_t to = from+1; to < splits.size(); ++to) {
                if (!from && to+1 == splits.size()) continue;
                auto span = surveySpan(alongX,line,splits[from],splits[to],!from,to+1 == splits.size(),true);
                if (!span.Fits() || !hasSpanChain(span.run)) continue;
                const int score = prefix.rank + span.rank;
                const int nativeBanks = prefix.nativeBanks + span.nativeBanks;
                auto& path = paths[to];
                if (!path.spans.empty() && std::tie(nativeBanks,score) <= std::tie(path.nativeBanks,path.rank)) continue;
                path = prefix;
                path.spans.push_back(std::move(span));
                path.rank = score;
                path.nativeBanks = nativeBanks;
            }
        }
        if (!paths.back().spans.empty()) candidates.push_back(std::move(paths.back()));
    }
    std::stable_sort(candidates.begin(),candidates.end(),[](const Crossing& a, const Crossing& b) {
        return std::tie(a.startingRoom,a.nativeBanks,a.rank) > std::tie(b.startingRoom,b.nativeBanks,b.rank);
    });
    if (candidates.empty()) {
        DiagLog("HIGHWAY-LAKE no fitting coast along a balanced line");
        return false;
    }
    const auto fitBank = [&](Snapshot& draft, bool alongX, int end, const Placement& head, bool compact) {
        const auto& direction = MapGenWoodBridges::Heads[(alongX ? 0 : 2)+end];
        const XY apron{head.x+direction.entryX,head.y+direction.entryY};
        const auto dry = [&](XY at) {
            if (read(at) != Surface::Land) return false;
            const auto& cell = draft.cells.at(at);
            return cell.level == datum && !cell.locked && !cell.ramp && !scene.shapes.count(cell.tile);
        };
        const auto submit = [&](const BankSupport& support, XY shift) {
            for (const auto& edit : support.cells) {
                const XY at{shift.first+edit.first.first,shift.second+edit.first.second};
                if (!dry(at)) return false;
            }
            auto trial = draft;
            ApplyHighwayBank(trial,support.cells,shift,datum);
            // A complete wall may still be too close to an existing beach.
            // Test its real neighbors before asking the route fitter to pave.
            const auto proof = Check(trial);
            if (proof.HardErrors() && (!pendingWalls || !PreservesHardConstraints(scene,trial,shore,proof))) {
                const auto issue = std::find_if(proof.issues.begin(),proof.issues.end(),[](const Issue& i) { return i.hard; });
                DiagLog("HIGHWAY-LAKE local bank rejected at=%d,%d code=%s cell=%d,%d",
                    apron.first,apron.second,issue->code.c_str(),issue->x,issue->y);
                return false;
            }
            draft = std::move(trial);
            DiagLog("HIGHWAY-LAKE local bank at=%d,%d native-cells=%zu",apron.first,apron.second,support.cells.size());
            return true;
        };
        // Fit the wall and its descent together, before committing to a
        // bridge alignment. Try the reusable shape, then give its returns
        // the real shore as a boundary instead of refitting a whole hill.
        const auto fitCached = [&](bool shortBank) {
            for (const auto& support : supports[alongX][end]) {
                if ((support.length <= BridgeApron) != shortBank) continue;
                const auto shift = bankOffset(alongX,end,head,support);
                if (fitsSupport(support,shift) && submit(support,shift)) return true;
            }
            return false;
        };
        if (compact && fitCached(true)) return true;
        if (fitCached(false) || (!compact && fitCached(true))) return true;
        // A bank pinched by the shore may still have exactly the three
        // flat apron rows required ahead of its first downhill tile.
        const auto current = pendingWalls ? Check(draft) : Audit{};
        for (int length : {BridgeApron-1,BridgeApron,5,8,12}) {
            if (StageBridgeSupport(draft,head,length,pendingWalls ? &current : nullptr)) return true;
        }
        return false;
    };
    std::vector<const Crossing*> available;
    constexpr size_t NativeBankCandidates = 8;
    for (const auto& candidate : candidates) {
        if (available.size() == NativeBankCandidates) break;
        available.push_back(&candidate);
    }
    const auto plan = [&](const Crossing& candidate, bool nativeOnly) {
        auto draft = scene;
        HighwayBridgePlan engineered{draft,scene,{},false,&relayLibrary};
        for (const auto& wet : candidate.spans) {
            auto span = wet.run;
            int built = 0;
            for (int end = 0; end < 2; ++end) {
                const auto& sites = wet.banks[end];
                if (sites.empty()) continue;
                const bool internal = end ? &wet != &candidate.spans.back() : &wet != &candidate.spans.front();
                const bool compact = internal && primaryIslandIds_.size() > 4;
                const auto site = std::find_if(sites.begin(),sites.end(),[&](const BankSite& bank) {
                    auto proposed = span;
                    (end ? proposed.last : proposed.first) = bank.dock;
                    if (!hasSpanChain(proposed)) return false;
                    if (fitBank(draft,span.alongX,end,bank.head,compact)) return true;
                    return !nativeOnly && bank.contourRoom
                        && BuildCoastalCliffs(1,-1,-1,48,nullptr,&bank.head,nullptr,&draft);
                });
                if (site == sites.end()) {
                    DiagLog("HIGHWAY-LAKE no dry support axis=%c line=%d dock=%d internal=%d",
                        span.alongX ? 'X' : 'Y',span.line,end ? span.last : span.first,internal);
                    return false;
                }
                (end ? span.last : span.first) = site->dock;
                ++built;
            }
            if ((span.first != wet.run.first || span.last != wet.run.last) && !hasSpanChain(span)) return false;
            DiagLog("HIGHWAY-LAKE bank plan axis=%c line=%d stations=%d..%d banks=%d native-only=%d",
                span.alongX ? 'X' : 'Y',span.line,span.first,span.last,built,nativeOnly);
            engineered.spans.push_back(span);
        }
        return PlacePreferredElevatedHighway(nullptr,&engineered);
    };
    // Moving a bank by one lane can clear a real shore footprint. Try those
    // nearby native supports before spending a full contour search on a hill.
    for (const auto* candidate : available) if (plan(*candidate,true)) return true;
    if (optionalIslandRoute) return false;
    std::vector<HighwayRun> tried;
    for (const auto* candidate : available) {
        if (tried.size() == 3) break;
        const auto& span = candidate->spans.front().run;
        if (std::any_of(tried.begin(),tried.end(),[&](const HighwayRun& old) {
            return old.alongX == span.alongX && std::abs(old.line-span.line) < 6;
        })) continue;
        tried.push_back(span);
        if (plan(*candidate,false)) return true;
    }
    DiagLog("HIGHWAY-LAKE no engineered route candidates=%zu deck-sites=%zu contour-fits=%zu",
        candidates.size(),available.size(),tried.size());
    return false;
}

bool RandomMapGenerator::PlacePreferredElevatedHighway(const XY* plannedCrossing, const HighwayBridgePlan* engineered,
    HighwayBridgePreview* preview)
{
    const int density = MapGenControls::Percent(config_.highwayDensity);
    const uint32_t seed = CoordHash(size_.width, size_.height, config_.mapRngSeed ^ 0x9526u);
    const int quota = HighwayQuota(size_.width,size_.height,density,seed);
    const bool localTermini = UsesIslandWaterLayout(config_.landType);
    const bool allowMapExit = AllowsHighwayMapExit();
    const bool wantsIslandSplit = PrefersIslandHighwaySplit() && !engineered && !plannedCrossing && !preview;
    const bool allowLake = allowMapExit && !plannedCrossing && !waterSourceCodes_.empty()
        && (engineered ? !engineered->dry : seaWaterCode_ >= 0 || !lakeSourceCodes_.empty());
    // Island-specific termini do not disable native spans. The shared
    // survey enforces the connectivity policy for each pair of landings.
    const bool allowNativeSpan = config_.connectivity && (engineered ? engineered->dry
        : plannedCrossing || (density > 50 && globalOptions_.cliffDensity));
    if (!density || !quota || config_.editorSelection[0]
        || (!allowLake && !allowNativeSpan)
        || bridgeSetIndex_ < 0 || shoreTileIndex_ < 0 || waterCliffsIndex_ < 0
        || pavedRoadsIndex_ < 0 || pavedRoadEndsIndex_ < 0) return false;

    const auto live = engineered || preview ? Snapshot{} : CaptureTerrainConnections();
    const auto& scene = engineered ? engineered->terrain : preview ? preview->terrain : live;
    const auto before = Check(scene);
    // Engineered banks can be surveyed while waterfall shelves are still a
    // height field. The region audit later requires both sets of walls.
    const bool pendingWalls = engineered && before.HardErrors() && !waterfallApron_.empty();
    const auto raw = pendingWalls ? Check(engineered->original) : Audit{};
    const bool canUseRaw = pendingWalls && OnlyPendingWaterfallWalls(raw);
    const auto closesHighway = [&](const Snapshot& draft, const Audit& proof) {
        return !proof.HardErrors()
            || (canUseRaw && PreservesHardConstraints(engineered->original,draft,raw,proof));
    };
    if (!closesHighway(scene,before)) {
        if (engineered) {
            const auto issue = std::find_if(before.issues.begin(),before.issues.end(),[](const Issue& i) { return i.hard; });
            DiagLog("HIGHWAY-ENGINEERED bank proof rejected code=%s at=%d,%d",
                issue->code.c_str(),issue->x,issue->y);
        }
        return false;
    }
    const auto survey = SurveyElevatedBridges(scene, before, true, allowNativeSpan);
    if (survey.sites.empty() || (!allowLake && survey.layouts.empty())) {
        if (engineered) DiagLog("HIGHWAY-ENGINEERED no matching bridge art sites=%zu pairs=%zu",survey.sites.size(),survey.layouts.size());
        return false;
    }
    const auto banks = engineered ? BridgeBankAreas(Snapshot{}) : MeasureBridgeBanks(scene);
    const HighwayCoverage coverage(size_);
    const auto present = [&](XY at) { return scene.cells.count(at) != 0; };
    const Snapshot* approachTerrain = &scene;
    const int workSide = size_.workSide;
    const auto shoreLevels = HighwayShoreLevels(scene, workSide);
    const auto ground = [&](XY at) -> RoadSurface {
        const auto c = approachTerrain->cells.find(at);
        if (c == approachTerrain->cells.end() || c->second.locked || scene.shapes.count(c->second.tile)) return {};
        const int shore = shoreLevels[at.first + workSide * at.second];
        // The dry cut can lower the road toward an unchanged beach. Match
        // the final shore clearance using the proposed road level.
        if (HighwayNeedsShoreSetback(c->second.level, shore)) return {};
        const auto* frame = TileCellAttrAt(c->second.tile, c->second.sub);
        if (!frame || !frame->hasFrame || frame->rampType > 4 || (frame->rampType && pavedRoadSlopesIndex_ < 0)
            || !(scene.wheelLandMask & (1u << LandTypeFromTerrainType(frame->terrainType)))) return {};
        return {c->second.level, frame->rampType};
    };
    const auto row = [&](bool alongX, int line, int station) {
        return HighwayRow(alongX,line,station,ground);
    };
    const auto standingWater = [&](XY at) {
        const int code = waterSourceCodes_[at.first+size_.workSide*at.second];
        return code > 0 && (code == seaWaterCode_
            || std::find(lakeSourceCodes_.begin(), lakeSourceCodes_.end(), code) != lakeSourceCodes_.end());
    };
    const auto cleanWater = [&](XY at, int datum) {
        const auto c = scene.cells.find(at);
        if (c == scene.cells.end() || c->second.locked || c->second.ramp || c->second.waterfallPlane
            || c->second.level != datum) return false;
        const auto shape = scene.shapes.find(c->second.tile);
        return shape != scene.shapes.end() && shape->second.kind == Kind::Water && shape->second.frames.size() == 1
            && shape->second.slot != 7 && shape->second.slot != 8 && shape->second.slot != 14;
    };

    struct ApproachLeg {
        bool alongX;
        int line, first, direction;
        RoadEnd end;
        int Length() const { return std::abs(end.Last(direction)-first)+1; }
    };
    struct Bank {
        const ElevatedBridgeSite* native;
        bool alongX;
        int line, direction, dock, apron;
        std::vector<ApproachLeg> legs;
        std::vector<Junction> turns;
        bool Open() const { return legs.back().end.Open(); }
        int Grades() const {
            int rows = 0;
            for (const auto& leg : legs) rows += leg.end.grades;
            return rows;
        }
        int Length() const {
            int cells = 0;
            for (const auto& leg : legs) cells += leg.Length();
            return cells;
        }
    };
    const auto dryLeg = [&](bool alongX, int line, int first, int direction) {
        auto end = FollowHighwayGround(alongX,line,first,direction,row,ground,present);
        if (!allowMapExit) end.clip = -1;
        return ApproachLeg{alongX,line,first,direction,end};
    };
    const auto findDryExit = [&](Bank& bank, std::vector<ApproachLeg>* cutApproaches = nullptr) {
        if (bank.Open()) return;
        int best = 0;
        std::vector<ApproachLeg> committed;
        std::vector<Junction> turns;
        const auto search = [&](const auto& self, const ApproachLeg& leg) -> void {
            int grades = 0;
            const int towardDock = leg.alongX ? (leg.direction < 0 ? East : West) : (leg.direction < 0 ? South : North);
            for (int station = leg.first; station != leg.end.station+leg.direction; station += leg.direction) {
                const auto land = row(leg.alongX,leg.line,station);
                if (!land.Flat()) { ++grades; continue; }
                const auto center = OnLine(leg.alongX,station,leg.line);
                for (const int direction : {-1,1}) {
                    // A second corner returns to the original heading on
                    // an offset alignment. Do not turn back toward the lake.
                    if (!turns.empty() && direction != -bank.direction) continue;
                    const int slot = HighwayBendSlot((leg.alongX ? -leg.direction : direction) > 0,
                        (leg.alongX ? direction : -leg.direction) > 0);
                    const auto art = scene.roadShapes.find(pavedRoadsIndex_+slot);
                    if (art == scene.roadShapes.end()) continue;
                    const auto& bend = Pieces[slot];
                    const XY origin{center.first-bend.centerX,center.second-bend.centerY};
                    const int dockPortIndex = bend.road[0].direction == towardDock ? 0 : 1;
                    const auto& dockPort = bend.road[dockPortIndex];
                    const auto& edgePort = bend.road[dockPortIndex^1];
                    const int entry = (leg.alongX ? origin.first+dockPort.x : origin.second+dockPort.y)-leg.direction;
                    const int exit = (leg.alongX ? origin.second+edgePort.y : origin.first+edgePort.x)+direction;
                    if ((entry-leg.first)*leg.direction < (turns.empty() ? BridgeApron : 0)) continue;
                    const auto join = row(!leg.alongX,station,exit);
                    if (!join.Flat() || join.level != land.level) continue;
                    if (!std::all_of(art->second.frames.begin(),art->second.frames.end(),[&](const Frame& frame) {
                        const auto surface = ground({origin.first+frame.x,origin.second+frame.y});
                        return surface.Flat() && surface.level == land.level;
                    })) continue;
                    const auto edge = dryLeg(!leg.alongX,station,exit,direction);
                    committed.push_back({leg.alongX,leg.line,leg.first,leg.direction,{entry,-1,grades}});
                    turns.push_back({center,land.level,&bend});
                    if (edge.end.Open()) {
                        int length = edge.Length(), slopeRows = edge.end.grades;
                        for (const auto& beforeTurn : committed) {
                            length += beforeTurn.Length();
                            slopeRows += beforeTurn.end.grades;
                        }
                        const int rank = 500+(slopeRows ? 110 : 0)-70*static_cast<int>(turns.size())-length;
                        if (rank > best) {
                            best = rank;
                            bank.legs = committed;
                            bank.legs.push_back(edge);
                            bank.turns = turns;
                        }
                    } else if (turns.size() == 1) {
                        if (cutApproaches) cutApproaches->push_back(edge);
                        self(self,edge);
                    }
                    committed.pop_back();
                    turns.pop_back();
                }
            }
        };
        // Keep the original cap available if no native through route fits.
        const auto start = bank.legs.front();
        search(search,start);
    };
    std::vector<Bank> landings;
    std::vector<int> landingFor(survey.sites.size(), -1);
    std::vector<bool> pairedSite(survey.sites.size(), false);
    std::vector<bool> valleySite(survey.sites.size(), false);
    const auto usesPlannedSite = [&](const ElevatedBridgeLayout& layout) {
        if (preview) {
            const auto& first = survey.sites[layout.a].head;
            const auto& last = survey.sites[layout.b].head;
            return layout.water && preview->firstHead == XY{first.x,first.y}
                && preview->lastHead == XY{last.x,last.y};
        }
        if (!plannedCrossing) return true;
        if (!layout.water) return false;
        const auto& start = survey.sites[layout.a];
        const auto& h = MapGenWoodBridges::Heads[start.direction];
        const XY center{start.head.x+2+h.dx*layout.length/2, start.head.y+2+h.dy*layout.length/2};
        return std::abs(center.first-plannedCrossing->first) + std::abs(center.second-plannedCrossing->second) <= 2;
    };
    const auto usesDryFormation = [&](XY at) {
        return dryHighwayBridgeCenter_.first >= 0
            && std::abs(at.first-dryHighwayBridgeCenter_.first) + std::abs(at.second-dryHighwayBridgeCenter_.second) <= 4;
    };
    for (const auto& layout : survey.layouts) if (usesPlannedSite(layout)) {
        pairedSite[layout.a] = true;
        pairedSite[layout.b] = true;
        if (layout.banks.first) {
            valleySite[layout.a] = true;
            valleySite[layout.b] = true;
        }
    }
    for (size_t i = 0; i < survey.sites.size(); ++i) {
        if (!allowLake && !pairedSite[i]) continue;
        const auto& site = survey.sites[i];
        const auto& head = MapGenWoodBridges::Heads[site.direction];
        const bool alongX = head.dx != 0;
        const XY entry{site.head.x+head.entryX, site.head.y+head.entryY};
        const int dir = head.dx+head.dy, line = alongX ? entry.second : entry.first;
        const int apron = alongX ? entry.first : entry.second;
        const int anchor = alongX ? site.head.x : site.head.y;
        const int dock = anchor+(dir > 0 ? 2 : -1);
        if (engineered && std::none_of(engineered->spans.begin(),engineered->spans.end(),[&](const HighwayRun& span) {
            return alongX == span.alongX && line == span.line && dock == (dir > 0 ? span.first : span.last);
        })) continue;
        const int level = site.head.datum+4;
        const auto landing = row(alongX,line,apron);
        if (!landing.Flat() || landing.level != level || (!engineered && !valleySite[i] && !banks.Supports(entry))) continue;
        Bank bank{&site,alongX,line,dir,dock,apron,{dryLeg(alongX,line,apron,-dir)},{}};
        if (allowMapExit) findDryExit(bank);
        landingFor[i] = static_cast<int>(landings.size());
        landings.push_back(bank);
    }

    const auto canJoinBanks = [&](const Bank* first, const Bank* last) {
        return !localTermini || !first || !last || AllowsIslandCrossing(
            OnLine(first->alongX,first->apron,first->line),OnLine(last->alongX,last->apron,last->line));
    };
    struct BankConnection { const Bank* exit; const Bank* entry; };
    const auto connector = [&](const Bank* first, const Bank* last) -> ApproachLeg {
        if (!first || !last || first->alongX != last->alongX || first->line != last->line
            || first->direction >= 0 || last->direction <= 0 || last->apron-first->apron < BridgeApron
            || !canJoinBanks(first,last))
            return {};
        auto leg = dryLeg(first->alongX,first->line,first->apron,1);
        if (last->apron > leg.end.station) return {};
        leg.end = {last->apron,-1,leg.end.grades};
        return leg;
    };
    struct Alignment {
        const Bank* firstBank;
        const Bank* lastBank;
        bool alongX;
        int line, first, last, datum, rank;
        const Bank* branch = nullptr;
        LakeNode node = LakeNode::Straight;
        std::vector<BankConnection> connections;
        const ElevatedBridgeLayout* native = nullptr;
    };
    std::vector<Alignment> alignments, secondaryCrossings;
    const auto waterLength = [&](bool alongX, int line, int first, int last, int datum, bool low, bool high,
                                 bool standingOnly = true) {
        int water = 0;
        for (int station = first; station <= last; ++station) for (int lane = -1; lane <= 1; ++lane) {
            const auto at = OnLine(alongX,station,line+lane);
            if (OutsideMap(scene, at)) continue;
            if (cleanWater(at, datum)) {
                if (!lane && (!standingOnly || standingWater(at))) ++water;
                continue;
            }
            const auto c = scene.cells.find(at);
            if (c == scene.cells.end() || c->second.locked || c->second.ramp || c->second.level != datum) return -1;
            const auto shape = scene.shapes.find(c->second.tile);
            if (shape != scene.shapes.end() && shape->second.kind != Kind::Shore
                && !((low && station-first < 2) || (high && last-station < 2))) return -1;
            if (!lane && !standingOnly && shape != scene.shapes.end() && shape->second.kind == Kind::Shore
                && WetHighwayShore(shape->second,c->second)) ++water;
        }
        return water;
    };
    const auto approach = [](const Bank* bank) {
        return bank ? bank->Length()*4+(bank->Open() ? 480 : 0)+(bank->Grades() ? 115 : 0)
            -80*static_cast<int>(bank->turns.size()) : 140;
    };
    const auto offersMainApproach = [&](const Bank* bank) {
        if (engineered || localTermini) return !bank || bank->Length() >= BridgeApron;
        return !bank || bank->Length() > (bank->Open() ? 3 : 8);
    };
    const auto offer = [&](const Bank* low, const Bank* high, int first, int last) {
        const auto& bank = low ? *low : *high;
        const int line = bank.line, datum = bank.native->head.datum;
        if (low && high && (!config_.connectivity || !canJoinBanks(low,high))) return;
        if (engineered && std::none_of(engineered->spans.begin(),engineered->spans.end(),[&](const HighwayRun& span) {
            return bank.alongX == span.alongX && line == span.line && first == span.first && last == span.last;
        })) return;
        const int depth = coverage.Depth(bank.alongX,line,first,last);
        if (last-first < 5) return;
        if ((!low && !PavedBridgeLeavesMap(scene, OnLine(bank.alongX,first,line),bank.alongX,-1,datum))
            || (!high && !PavedBridgeLeavesMap(scene, OnLine(bank.alongX,last,line),bank.alongX,1,datum))) return;
        const int tie = static_cast<int>(CoordHash(line,first,seed)%29);
        const bool localExit = localTermini && !engineered && (!low || !high);
        if (quota >= 2 || engineered || localExit) {
            const int water = waterLength(bank.alongX,line,first,last,datum,low != nullptr,high != nullptr,false);
            const int minWet = engineered ? 3 : 4;
            // A single island can send one road through a short coastal
            // deck. Long basin crossings and map division have their own
            // filters below.
            const bool fitsLocalExit = localExit && offersMainApproach(&bank)
                && water >= minWet && water*4 >= (last-first+1)*3;
            if (fitsLocalExit)
                alignments.push_back({low,high,bank.alongX,line,first,last,datum,
                    water*12 + depth*16 + approach(low) + approach(high) + tie});
            if ((quota >= 2 || engineered) && water >= minWet && water*4 >= last-first+1) {
                secondaryCrossings.push_back({low,high,bank.alongX,line,first,last,datum,
                    water*12 + approach(low) + approach(high) + tie});
                if (engineered && last-first < MapGenWoodBridges::MaxOverlayCells) {
                    alignments.push_back(secondaryCrossings.back());
                    return;
                }
            }
            if (fitsLocalExit) return;
        }
        if (depth < coverage.interior || last-first < 22 || !offersMainApproach(low) || !offersMainApproach(high)) return;
        const int water = waterLength(bank.alongX,line,first,last,datum,low != nullptr,high != nullptr,!engineered);
        const bool paired = engineered && engineered->spans.size() > 1;
        if (water < 19 || water*4 < (last-first+1)*(paired ? 2 : 3)) return;
        const int rank = water*12 + depth*16 + approach(low) + approach(high) + (low && high ? 250 : 0) + tie;
        alignments.push_back({low,high,bank.alongX,line,first,last,datum,rank});
    };
    for (const auto& bank : landings) {
        if (!allowLake) break;
        if (bank.direction > 0) for (const auto& other : landings)
            if (other.direction < 0 && other.alongX == bank.alongX && other.line == bank.line
                && other.native->head.datum == bank.native->head.datum)
                offer(&bank,&other,bank.dock,other.dock);
        int boundary = bank.dock;
        while (present(OnLine(bank.alongX,boundary+bank.direction,bank.line))) boundary += bank.direction;
        if (bank.direction > 0) offer(&bank,nullptr,bank.dock,boundary);
        else offer(nullptr,&bank,boundary,bank.dock);
    }
    for (const auto& layout : survey.layouts) {
        if (!usesPlannedSite(layout) || landingFor[layout.a] < 0 || landingFor[layout.b] < 0) continue;
        const auto& first = landings[landingFor[layout.a]];
        const auto& last = landings[landingFor[layout.b]];
        if (engineered && layout.water) continue;
        const auto middle = OnLine(first.alongX,(first.dock+last.dock)/2,first.line);
        const bool formedDryBank = !layout.water && usesDryFormation(middle);
        // The retained river cliffs can carry short shelves. Their final
        // approaches are fitted below, before deciding which roads to keep.
        if (layout.banks.first || formedDryBank) {
            if (first.Length() < BridgeApron || last.Length() < BridgeApron) continue;
        } else if (!offersMainApproach(&first) || !offersMainApproach(&last)) continue;
        const int depth = coverage.Depth(first.alongX,first.line,first.apron,last.apron);
        if (!localTermini && depth < coverage.interior/2 && !layout.banks.first && !plannedCrossing) continue;
        const auto start = OnLine(first.alongX,first.apron,first.line-1);
        const int crossing = last.apron-first.apron;
        // Reserved dry banks connect two full upper landings at grade.
        // Even a short detour below them requires two separate descents.
        const int saving = formedDryBank ? 5 : MapGenControls::ElevatedHighwayMinimumSaving;
        const int limit = crossing+static_cast<int>(saving)-1;
        const auto finish = OnLine(last.alongX,last.apron,last.line-1);
        const int detour = engineered ? LandTravelDistance(scene,{start},{finish},{},limit)
            : BridgeLandDistance(start.first,start.second,first.alongX,!first.alongX,crossing,limit);
        if (detour != -1) continue;
        Alignment a{&first,&last,first.alongX,first.line,first.dock,last.dock,first.native->head.datum,
            approach(&first) + approach(&last) + depth*16 + layout.water*12};
        if (formedDryBank) a.rank += 480;
        a.native = &layout;
        alignments.push_back(a);
    }
    if (alignments.empty() && (!engineered || secondaryCrossings.empty())
        && (!wantsIslandSplit || secondaryCrossings.empty())) {
        if (engineered) DiagLog("HIGHWAY-ENGINEERED no connected alignment fitted landings=%zu",landings.size());
        return false;
    }
    const auto* preparedRelays = engineered ? engineered->relays : nullptr;
    const auto ownRelays = allowLake && !preparedRelays ? PrepareHighwayRelays(scene) : HighwayRelayLibrary{};
    const auto& relayArts = preparedRelays ? preparedRelays->straight : ownRelays.straight;
    const auto nodeArts = [&](LakeNode node) -> std::array<LakeRelay,2> {
        if (!allowLake || quota < 2 || (!broadLake_ && waterAmount_ < 85)) return {};
        return {{BuildLakeNode(scene,shoreTileIndex_,waterCliffsIndex_,bridgeSetIndex_,pavedRoadsIndex_,false,node),
                 BuildLakeNode(scene,shoreTileIndex_,waterCliffsIndex_,bridgeSetIndex_,pavedRoadsIndex_,true,node)}};
    };
    const auto tees = nodeArts(LakeNode::Tee);
    const auto firstTurns = nodeArts(LakeNode::TurnFromFirst);
    const auto lastTurns = nodeArts(LakeNode::TurnFromLast);
    const auto fitsIsland = [&](const LakeRelay& island, XY origin, int datum) {
        return !island.cells.empty() && std::all_of(island.collar.begin(),island.collar.end(),[&](XY delta) {
            return cleanWater({origin.first+delta.first,origin.second+delta.second},datum);
        });
    };
    constexpr int JunctionSpace = 9;
    if (allowLake && config_.connectivity && !engineered && quota >= 2 && (broadLake_ || waterAmount_ >= 85)) {
        const size_t straightCount = alignments.size();
        for (size_t i = 0; i < straightCount; ++i) {
            const auto route = alignments[i];
            if (route.native) continue;
            for (const auto& branch : landings) {
                if (!offersMainApproach(&branch) || !canJoinBanks(route.firstBank,&branch)
                    || !canJoinBanks(route.lastBank,&branch)) continue;
                if (branch.alongX == route.alongX || branch.direction > 0 || branch.native->head.datum != route.datum) continue;
                const int node = branch.line-JunctionBranchStation;
                const int branchFirst = route.line+JunctionBranchDock;
                if (node-route.first < JunctionSpace || route.last-node-JunctionLength < JunctionSpace
                    || branch.dock-branchFirst < JunctionSpace) continue;
                if (!fitsIsland(tees[route.alongX],OnLine(route.alongX,node,route.line),route.datum)) continue;
                const int water = waterLength(branch.alongX,branch.line,branchFirst,branch.dock,route.datum,false,true);
                if (water < 8 || water*4 < (branch.dock-branchFirst+1)*3) continue;
                auto fork = route;
                fork.branch = &branch;
                fork.node = LakeNode::Tee;
                fork.rank += water*7 + approach(&branch);
                alignments.push_back(fork);
            }
        }
        // Turning allows a route across adjacent shores even when opposite
        // banks have no coincident approach. Both legs lead to mainland.
        for (const auto& bank : landings) for (const auto& branch : landings) {
            if (!offersMainApproach(&bank) || !offersMainApproach(&branch) || !canJoinBanks(&bank,&branch)) continue;
            if (bank.alongX == branch.alongX || branch.direction > 0 || branch.native->head.datum != bank.native->head.datum) continue;
            const bool enterFirst = bank.direction > 0;
            const int node = branch.line-JunctionBranchStation, datum = bank.native->head.datum;
            const int first = enterFirst ? bank.dock : node+JunctionLength+2;
            const int last = enterFirst ? node-1 : bank.dock;
            const int branchFirst = bank.line+JunctionBranchDock;
            if (last-first < JunctionSpace || branch.dock-branchFirst < JunctionSpace) continue;
            const int water = waterLength(bank.alongX,bank.line,first,last,datum,enterFirst,!enterFirst);
            const int cross = waterLength(branch.alongX,branch.line,branchFirst,branch.dock,datum,false,true);
            if (water < 9 || cross < 9 || water*4 < (last-first+1)*3 || cross*4 < (branch.dock-branchFirst+1)*3) continue;
            const auto& island = (enterFirst ? firstTurns : lastTurns)[bank.alongX];
            if (!fitsIsland(island,OnLine(bank.alongX,node,bank.line),datum)) continue;
            const int depth = (std::max)(coverage.Depth(bank.alongX,bank.line,first,last),
                coverage.Depth(branch.alongX,branch.line,branchFirst,branch.dock));
            if (depth < coverage.interior) continue;
            const int rank = (water+cross)*10 + depth*16 + approach(&bank) + approach(&branch);
            alignments.push_back({enterFirst ? &bank : nullptr,enterFirst ? nullptr : &bank,bank.alongX,bank.line,
                enterFirst ? first : branch.line,enterFirst ? branch.line : last,datum,rank,&branch,
                enterFirst ? LakeNode::TurnFromFirst : LakeNode::TurnFromLast});
        }
    }
    // Connect the bank aprons in station order. This records where each
    // water section ends and protects every intervening dry section.
    const auto join = [&](Alignment& route, const Alignment& next) {
        if (!connector(route.lastBank,next.firstBank).direction) return false;
        route.connections.push_back({route.lastBank,next.firstBank});
        route.lastBank = next.lastBank;
        route.last = next.last;
        route.rank += 480 + next.rank;
        return true;
    };
    if (wantsIslandSplit) {
        // Connect two opposite sea exits with the usual multi-span
        // alignment. The dry road alone cannot reach either map edge.
        std::multimap<std::tuple<bool,int,int>,const Alignment*> continuations;
        for (const auto& leg : secondaryCrossings)
            if (leg.firstBank) continuations.emplace(std::make_tuple(leg.alongX,leg.line,leg.datum),&leg);
        for (const auto& entry : secondaryCrossings) {
            if (entry.firstBank || !entry.lastBank) continue;
            const auto matches = continuations.equal_range({entry.alongX,entry.line,entry.datum});
            const auto finish = [&](const Alignment& approach, const Alignment& exit) {
                if (exit.lastBank) return;
                const Corridor centerline{entry.alongX,entry.line,entry.first,exit.last,0,0,true,true,{}};
                if (coverage.SmallerSide({centerline}) < .30) return;
                auto through = approach;
                if (join(through,exit)) alignments.push_back(std::move(through));
            };
            for (auto found = matches.first; found != matches.second; ++found) {
                const auto& leg = *found->second;
                if (!leg.lastBank) {
                    finish(entry,leg);
                    continue;
                }
                // A second island can use the same route when the two
                // native banks of the channel fit this alignment.
                auto across = entry;
                if (!join(across,leg)) continue;
                for (auto exit = matches.first; exit != matches.second; ++exit) finish(across,*exit->second);
            }
        }
    }
    if (engineered && engineered->spans.size() > 1) {
        Alignment complete{};
        for (const auto& span : engineered->spans) {
            const auto found = std::find_if(secondaryCrossings.begin(),secondaryCrossings.end(),[&](const Alignment& leg) {
                return leg.alongX == span.alongX && leg.line == span.line && leg.first == span.first && leg.last == span.last;
            });
            if (found == secondaryCrossings.end()) return false;
            if (&span == &engineered->spans.front()) complete = *found;
            else if (!join(complete,*found)) return false;
        }
        alignments.clear();
        alignments.push_back(std::move(complete));
    } else if (!engineered) {
        const size_t singleCrossings = alignments.size();
        for (size_t i = 0; i < singleCrossings; ++i) {
            const auto route = alignments[i];
            if (route.native || route.node != LakeNode::Straight) continue;
            for (bool extendFirst : {true,false}) {
                const auto* bank = extendFirst ? route.firstBank : route.lastBank;
                if (!bank || bank->Open()) continue;
                const Alignment* best = nullptr;
                for (const auto& next : secondaryCrossings) {
                    if (next.datum != route.datum) continue;
                    const auto* outside = extendFirst ? next.firstBank : next.lastBank;
                    if (!offersMainApproach(outside)) continue;
                    const auto* low = extendFirst ? next.lastBank : bank;
                    const auto* high = extendFirst ? bank : next.firstBank;
                    if ((!best || next.rank > best->rank) && connector(low,high).direction) best = &next;
                }
                if (!best) continue;
                auto linked = extendFirst ? *best : route;
                if (join(linked,extendFirst ? route : *best)) alignments.push_back(std::move(linked));
            }
        }
    }
    const auto bankCount = [](const Alignment& a) {
        return (a.firstBank != nullptr)+(a.lastBank != nullptr)+(a.branch != nullptr);
    };
    const auto exits = [](const Alignment& a) {
        const auto open = [](const Bank* bank) { return !bank || bank->Open(); };
        if (a.node == LakeNode::TurnFromFirst) return open(a.firstBank)+open(a.branch);
        if (a.node == LakeNode::TurnFromLast) return open(a.lastBank)+open(a.branch);
        return open(a.firstBank)+open(a.lastBank)+(a.branch && a.branch->Open());
    };
    const auto spansIsland = [](const Alignment& a) {
        return !a.firstBank && !a.lastBank && !a.branch && !a.connections.empty();
    };
    std::stable_sort(alignments.begin(),alignments.end(),[&](const Alignment& a, const Alignment& b) {
        if (wantsIslandSplit && spansIsland(a) != spansIsland(b)) return spansIsland(a);
        const bool valleyA = a.native && a.native->banks.first;
        const bool valleyB = b.native && b.native->banks.first;
        if (valleyA != valleyB) return valleyA;
        if (bool(a.native) != bool(b.native)) return !a.native;
        if (exits(a) != exits(b)) return exits(a) > exits(b);
        if (bankCount(a) != bankCount(b)) return bankCount(a) > bankCount(b);
        const auto score = [](const Alignment& route) {
            return route.rank - (route.node == LakeNode::Tee && (!route.firstBank || !route.lastBank) ? 400 : 0);
        };
        return score(a) > score(b);
    });
    const auto paired = std::count_if(alignments.begin(),alignments.end(),[](const Alignment& a) { return a.firstBank && a.lastBank && !a.branch; });
    const auto branched = std::count_if(alignments.begin(),alignments.end(),[](const Alignment& a) { return a.node == LakeNode::Tee; });
    const auto bent = std::count_if(alignments.begin(),alignments.end(),[](const Alignment& a) {
        return a.node == LakeNode::TurnFromFirst || a.node == LakeNode::TurnFromLast;
    });
    DiagLog("HIGHWAY-LAKE sites=%zu landings=%zu alignments=%zu paired=%td junctions=%td turns=%td",
        survey.sites.size(),landings.size(),alignments.size(),paired,branched,bent);

    std::array<std::set<std::tuple<bool,int,int,LakeNode,bool>>,5> triedLines;
    std::set<std::tuple<int,int,int,int>> failedDescents;
    for (const auto& route : alignments) {
        const bool drySpan = route.native && !route.native->water;
        auto& tried = triedLines[route.native ? 4 : bankCount(route)];
        const int approachKey = route.native ? route.first/4 : route.branch ? route.branch->line/3 : 0;
        if (tried.size() == 8 || !tried.emplace(route.alongX,route.line,
            approachKey,route.node,!route.connections.empty()).second) continue;
        struct Deck { bool alongX; int line; LakeSpan span; bool openFirst, openLast; };
        struct Island { XY origin; const LakeRelay* art; };
        std::vector<Deck> decks;
        std::vector<Island> islands;
        const auto append = [&](bool alongX, int line, int first, int last, bool openFirst, bool openLast) {
            const auto& relays = relayArts[alongX];
            const auto leg = PlanLakeSpans(first,last,relays,[&](int station, const LakeRelay& island) {
                // A complete water collar preserves navigation around the island.
                return fitsIsland(island,OnLine(alongX,station,line),route.datum);
            }, [&](int station, int span, int recipe) {
                const int target = 10+static_cast<int>(CoordHash(station/7,line,seed)%20);
                const int gap = span-target;
                return gap*gap + static_cast<int>(CoordHash(station,line,seed+recipe)%77);
            });
            for (const auto& span : leg.spans)
                decks.push_back({alongX,line,span,openFirst && span.first == first,openLast && span.last == last});
            for (const auto& relay : leg.relays)
                islands.push_back({OnLine(alongX,relay.station,line),&relays[relay.recipe]});
            return !leg.spans.empty();
        };
        bool connected = false;
        if (route.native) {
            decks.push_back({route.alongX,route.line,{route.first,route.last},false,false});
            connected = true;
        } else if (const auto* branch = route.branch) {
            const int node = branch->line-JunctionBranchStation;
            const auto& art = route.node == LakeNode::Tee ? tees
                : route.node == LakeNode::TurnFromFirst ? firstTurns : lastTurns;
            islands.push_back({OnLine(route.alongX,node,route.line),&art[route.alongX]});
            connected = (route.node == LakeNode::TurnFromLast || append(route.alongX,route.line,route.first,node-1,!route.firstBank,false))
                && (route.node == LakeNode::TurnFromFirst || append(route.alongX,route.line,node+JunctionLength+2,route.last,false,!route.lastBank))
                && append(branch->alongX,branch->line,route.line+JunctionBranchDock,branch->dock,false,false);
        } else {
            int first = route.first;
            bool openFirst = !route.firstBank;
            connected = true;
            for (const auto& connection : route.connections) {
                if (!append(route.alongX,route.line,first,connection.exit->dock,openFirst,false)) {
                    connected = false;
                    break;
                }
                first = connection.entry->dock;
                openFirst = false;
            }
            connected = connected && append(route.alongX,route.line,first,route.last,openFirst,!route.lastBank);
        }
        if (!connected) {
            DiagLog("HIGHWAY-LAKE no span chain axis=%c line=%d water=%d..%d",
                route.alongX ? 'X' : 'Y',route.line,route.first,route.last);
            continue;
        }
        std::array<const Bank*,3> roadBanks{{route.firstBank,route.lastBank,route.branch}};
        std::array<Bank,3> gradedBanks{};
        int bridgeLength = 0;
        for (const auto& deck : decks) bridgeLength += deck.span.last - deck.span.first + 1;
        for (const auto& island : islands) bridgeLength += island.art->length;
        for (const auto& connection : route.connections) bridgeLength += connection.entry->apron-connection.exit->apron+1;
        const int bridgeTurns = route.node == LakeNode::TurnFromFirst || route.node == LakeNode::TurnFromLast;
        const auto withinBendBudget = [&](const Bank* replaced, const Bank* alternative) {
            int length = bridgeLength, turns = bridgeTurns;
            for (const auto* bank : roadBanks) {
                if (!bank) continue;
                if (bank == replaced) bank = alternative;
                length += bank->Length();
                turns += static_cast<int>(bank->turns.size());
            }
            return length >= turns * CellsPerBend;
        };
        Snapshot gradedTerrain;
        if (!localTermini && pavedRoadSlopesIndex_ >= 0) for (size_t i = 0; i < roadBanks.size(); ++i) {
            const auto* bank = roadBanks[i];
            if (!bank || bank->Open()) continue;
            const auto& leg = bank->legs.front();
            const int level = row(leg.alongX,leg.line,leg.end.station).level;
            const auto tryDescent = [&](const ApproachLeg& cut, int station, int line, int landingRows) {
                const CellStruct downhill{static_cast<int16_t>(cut.alongX ? cut.direction : 0),
                    static_cast<int16_t>(cut.alongX ? 0 : cut.direction)};
                const XY start = OnLine(cut.alongX,station,line);
                const auto key = std::make_tuple(start.first,start.second,downhill.X,downhill.Y);
                if (approachTerrain == &scene && failedDescents.count(key)) return false;
                Snapshot proposal;
                if (!StageHighwayDescent(*approachTerrain,start,downhill,landingRows,proposal,true)) {
                    if (approachTerrain == &scene) failedDescents.insert(key);
                    return false;
                }
                const auto* prior = approachTerrain;
                approachTerrain = &proposal;
                auto fitting = *bank;
                fitting.legs = {dryLeg(leg.alongX,leg.line,leg.first,leg.direction)};
                findDryExit(fitting);
                approachTerrain = prior;
                const auto& terminal = fitting.legs.back();
                // The native span can run down to a useful inland approach
                // even if it reaches the rest of the network after paving.
                const bool extendsInland = route.native && !drySpan && fitting.Length() >= bank->Length()+8
                    && !HighwayEndFacesRamp(proposal,terminal.alongX,terminal.line,terminal.end.station,terminal.direction);
                if ((!fitting.Open() && !extendsInland) || fitting.Grades() <= bank->Grades()
                    || !withinBendBudget(bank, &fitting)) return false;
                // A dry cut can sever the native wall connecting a valley to
                // its inland plateau. Reject that cut while other exits are
                // still available, before spending the bridge transaction.
                if (route.native && route.native->banks.first && !WaterLandformsIntact(proposal)) return false;
                gradedTerrain = std::move(proposal);
                approachTerrain = &gradedTerrain;
                gradedBanks[i] = std::move(fitting);
                roadBanks[i] = &gradedBanks[i];
                DiagLog("HIGHWAY-DESCENT fitted at=%d,%d dir=%d,%d",start.first,start.second,downhill.X,downhill.Y);
                return true;
            };
            const auto findLanding = [&](const ApproachLeg& cut, int station, int line, int high) {
                for (int rows = 0; rows < 4; ++rows) {
                    const auto lower = row(cut.alongX,line,station+(5+rows)*cut.direction);
                    if (lower.Flat() && lower.level == high-4) return rows;
                }
                return -1;
            };
            // Try the current axis first. An offset leaves room for both
            // native corners when a wet wall pins one side of the cut.
            // Only slopes with a flat upper and lower landing reach the
            // local cliff repair, even near a clipped map boundary.
            constexpr int offsets[] = {0,-4,4,-5,5,-6,6,-7,7,-8,8};
            constexpr int retreats[] = {0,1,2,3,4,-1,-2,-3,-4,-5,-6,-7,-8};
            int candidates = 0;
            bool fitted = false;
            for (int offset : offsets) {
                if (fitted || candidates >= 12) break;
                const int line = leg.line+offset;
                for (int retreat : retreats) {
                    const int station = leg.end.station-leg.direction*retreat;
                    if ((station-leg.first)*leg.direction < BridgeApron || (offset == 0 && retreat < 0)) continue;
                    const auto upper = row(leg.alongX,line,station);
                    if (!upper.Flat() || upper.level != level) continue;
                    const int landingRows = findLanding(leg,station,line,level);
                    if (landingRows < 0) continue;
                    ++candidates;
                    if ((fitted = tryDescent(leg,station,line,landingRows)) || candidates >= 12) break;
                }
            }
            if (fitted) continue;

            // A bridge may land near the tip of a narrow plateau. Look for
            // its exit on the side of the plateau as well as straight ahead.
            // Only fit a new ramp after proving that its lower road can reach
            // the boundary. The normal road matcher rechecks the entire
            // approach, including the corner, on the staged terrain.
            auto surveyBank = *bank;
            std::vector<ApproachLeg> sides;
            findDryExit(surveyBank,&sides);
            struct SideCut { const ApproachLeg* road; int station, landingRows, reach; };
            std::vector<SideCut> sideCuts;
            for (const auto& side : sides) {
                const auto high = row(side.alongX,side.line,side.end.station);
                for (int retreat = 0; retreat < 4; ++retreat) {
                    const int station = side.end.station-retreat*side.direction;
                    if ((station-side.first)*side.direction < 0) break;
                    const auto upper = row(side.alongX,side.line,station);
                    if (!upper.Flat() || upper.level != high.level) continue;
                    const int landing = findLanding(side,station,side.line,high.level);
                    if (landing < 0) continue;
                    const auto exit = dryLeg(side.alongX,side.line,station+(5+landing)*side.direction,side.direction);
                    if (exit.end.Open()) sideCuts.push_back({&side,station,landing,exit.Length()});
                }
            }
            std::stable_sort(sideCuts.begin(),sideCuts.end(),[](const SideCut& a, const SideCut& b) {
                return a.reach != b.reach ? a.reach > b.reach : a.landingRows < b.landingRows;
            });
            for (size_t j = 0; j < sideCuts.size() && j < 8; ++j) {
                const auto& cut = sideCuts[j];
                if (tryDescent(*cut.road,cut.station,cut.road->line,cut.landingRows)) break;
            }
        }

        // A cap on an open plateau is a possible minor terminus. A cap at
        // an incompatible ramp is an unfinished approach. Reject that
        // alignment now so a nearby exit or a smaller junction can win.
        const auto stopsAtRamp = [&](const Bank& bank) {
            if (bank.Open()) return false;
            const auto& leg = bank.legs.back();
            return HighwayEndFacesRamp(*approachTerrain,leg.alongX,leg.line,leg.end.station,leg.direction);
        };
        if (route.native && !drySpan && !withinBendBudget(nullptr, nullptr)) {
            // A close cliff exit can force several bends onto a short road.
            // Keep the straight approach available if it can end legally on
            // the plateau. The grade and crest checks still apply.
            for (size_t i = 0; i < roadBanks.size(); ++i) {
                const auto* bank = roadBanks[i];
                if (!bank || bank->turns.empty()) continue;
                auto straight = *bank;
                const auto& leg = bank->legs.front();
                straight.legs = {dryLeg(leg.alongX, leg.line, leg.first, leg.direction)};
                straight.turns.clear();
                if (!offersMainApproach(&straight) || stopsAtRamp(straight)) continue;
                gradedBanks[i] = std::move(straight);
                roadBanks[i] = &gradedBanks[i];
                if (withinBendBudget(nullptr, nullptr)) break;
            }
        }
        const auto unfinished = std::find_if(roadBanks.begin(),roadBanks.end(),[&](const Bank* bank) {
            return bank && stopsAtRamp(*bank);
        });
        if (unfinished != roadBanks.end()) {
            const auto& leg = (*unfinished)->legs.back();
            const auto cap = OnLine(leg.alongX,leg.end.station,leg.line);
            DiagLog("HIGHWAY-LAKE approach ends at a ramp at=%d,%d",cap.first,cap.second);
            approachTerrain = &scene;
            continue;
        }

        // An island in a partial network can use a dry viaduct between
        // two local roads. Through routes still need entrances on both banks.
        if (drySpan && !localTermini && (!roadBanks[0]->Open() || !roadBanks[1]->Open())) {
            DiagLog("HIGHWAY-DRY-BRIDGE missing exit axis=%c line=%d first=%d last=%d",
                route.alongX ? 'X' : 'Y',route.line,roadBanks[0]->Open(),roadBanks[1]->Open());
            approachTerrain = &scene;
            continue;
        }
        if (!withinBendBudget(nullptr, nullptr)) { approachTerrain = &scene; continue; }
        if (density > 50 && !route.native && route.firstBank && route.lastBank && route.connections.empty()
            && std::none_of(roadBanks.begin(),roadBanks.end(),[](const Bank* bank) { return bank && bank->Open(); })) {
            // A lake crossing left entirely on two separate summits cannot
            // provide the through route. Keep surveying routes with an exit.
            DiagLog("HIGHWAY-LAKE isolated landings axis=%c line=%d",route.alongX ? 'X' : 'Y',route.line);
            approachTerrain = &scene;
            continue;
        }
        DiagLog("HIGHWAY-LAKE fit axis=%c line=%d water=%d..%d banks=%d,%d branch=%d relays=%zu",
            route.alongX ? 'X' : 'Y',route.line,route.first,route.last,
            route.firstBank != nullptr,route.lastBank != nullptr,route.branch != nullptr,islands.size());

        std::vector<const ElevatedBridgeSite*> sites;
        RoadEdits roads;
        bool fits = true;
        const auto paveApproach = [&](bool alongX, int line, int first, int direction, const RoadEnd& end, int cap) {
            const int last = end.Last(direction);
            for (int station = first;; station += direction) {
                const bool clip = (station-end.station)*direction > 0;
                const auto land = row(alongX,line,clip ? end.station : station);
                int tile = land.slope ? pavedRoadSlopesIndex_+land.slope-1 : pavedRoadsIndex_+!alongX;
                if (station == last && cap >= 0) tile = cap;
                if (land.level < 0 || !StampHighwayImage(*approachTerrain,roads,tile,OnLine(alongX,station,line-1),land.level,clip)) return false;
                if (station == last) return true;
            }
        };
        const auto addHead = [&](const Bank& bank) {
            sites.push_back(bank.native);
        };
        for (const auto& connection : route.connections) {
            const auto leg = connector(connection.exit,connection.entry);
            if (!leg.direction || !paveApproach(leg.alongX,leg.line,leg.first,leg.direction,leg.end,-1)) {
                fits = false;
                break;
            }
            addHead(*connection.exit);
            addHead(*connection.entry);
        }
        for (const auto* bank : roadBanks) {
            if (!bank) continue;
            addHead(*bank);
            const int cap = bank->Open() ? -1 : pavedRoadEndsIndex_+(bank->alongX
                ? (bank->direction > 0 ? 2 : 0) : (bank->direction > 0 ? 1 : 3));
            for (const auto& leg : bank->legs) {
                if (!paveApproach(leg.alongX,leg.line,leg.first,leg.direction,leg.end,cap)) { fits = false; break; }
            }
            for (const auto& turn : bank->turns) {
                const XY origin{turn.center.first-turn.piece->centerX,turn.center.second-turn.piece->centerY};
                if (!StampHighwayImage(*approachTerrain,roads,pavedRoadsIndex_+turn.piece->slot,origin,turn.level,false)) { fits = false; break; }
            }
            if (!fits) break;
        }
        Snapshot trial;
        const bool headsFit = fits && StageElevatedHeads(*approachTerrain,sites,trial);
        approachTerrain = &scene;
        if (!headsFit) {
            DiagLog("HIGHWAY-LAKE bank footprint rejected axis=%c line=%d paving=%d",route.alongX ? 'X' : 'Y',route.line,fits);
            continue;
        }
        for (const auto& edit : roads) trial.cells.at(edit.first) = edit.second;
        for (const auto& island : islands) for (const auto& edit : island.art->cells) {
            auto cell = edit.second;
            cell.level += route.datum;
            trial.cells.at({island.origin.first+edit.first.first,island.origin.second+edit.first.second}) = cell;
        }
        for (const auto& deck : decks) {
            const auto& span = deck.span;
            if (!StageElevatedDeck(trial,OnLine(deck.alongX,span.first,deck.line),deck.alongX,span.last-span.first+1,route.datum,true,
                deck.openFirst,deck.openLast)) { fits = false; break; }
        }
        if (!fits) {
            DiagLog("HIGHWAY-LAKE deck rejected axis=%c line=%d",route.alongX ? 'X' : 'Y',route.line);
            continue;
        }
        auto proof = Check(trial);
        if (!closesHighway(trial,proof)) RepairElevatedBridgeShoulders(trial,proof,sites);
        const bool intact = closesHighway(trial,proof) && WaterLandformsIntact(trial);
        if (!intact || !PreservesLandAccess(scene,trial)) {
            const auto bad = std::find_if(proof.issues.begin(),proof.issues.end(),[](const Issue& issue) { return issue.hard; });
            if (bad != proof.issues.end()) DiagLog("HIGHWAY-LAKE rejected axis=%c line=%d code=%s at=%d,%d",
                route.alongX ? 'X' : 'Y',route.line,bad->code.c_str(),bad->x,bad->y);
            else if (!intact && s_bDiagLogEnabled && route.native && route.native->banks.first)
                PlateauWaterContactsIntact(trial,"highway-preview");
            continue;
        }
        const auto styleRuns = CliffStyleRuns(trial,proof);
        const auto repeated = std::find_if(styleRuns.begin(),styleRuns.end(),[&](const CliffStyleRun& run) {
            return std::any_of(islands.begin(),islands.end(),[&](const Island& island) {
                return island.art->collar.count({run.at.first-island.origin.first,run.at.second-island.origin.second}) != 0;
            });
        });
        if (repeated != styleRuns.end()) {
            DiagLog("HIGHWAY-LAKE relay contour rejected at=%d,%d length=%.1f",repeated->at.first,repeated->at.second,repeated->length);
            continue;
        }

        // A bridge pier uses the same one-per-span geometry as a highway
        // over a river. The raised relay itself stays dry and fully paved.
        int piers = 0;
        for (const auto& deck : decks) {
            const auto& span = deck.span;
            if (route.native && !route.native->water) continue;
            if (CoordHash(span.first,deck.line,seed)%4 == 0) continue;
            const auto pier = FitPavedPier(trial,
                Bridge{deck.alongX,true,deck.line,span.first,span.last,route.datum+4,1,0},bridgeSetIndex_);
            if (pier.empty()) continue;
            auto supported = trial;
            for (const auto& edit : pier) supported.cells.at(edit.first) = edit.second;
            if (Check(supported).HardErrors() || !WaterLandformsIntact(supported)) continue;
            trial = std::move(supported);
            ++piers;
        }
        if (!HighwaySpacingIssue(trial).code.empty()) continue;
        if (wantsIslandSplit && spansIsland(route) && !FindBalancedHighway(trial).Balanced()) continue;
        if (engineered && !FindBalancedHighway(trial,NeedsHighwayCliffCrossing()).Balanced()) {
            DiagLog("HIGHWAY-LAKE engineered banks do not give a through route axis=%c line=%d",
                route.alongX ? 'X' : 'Y',route.line);
            continue;
        }
        if (density > 50 && !highwayGuides_.empty()
            && !FindBalancedHighway(trial,NeedsHighwayCliffCrossing()).Balanced()) {
            const bool blocksCore = std::any_of(highwayTerrainReservation_.begin(), highwayTerrainReservation_.end(),
                [&](XY at) {
                    const auto& old = scene.cells.at(at);
                    const auto& now = trial.cells.at(at);
                    return std::tie(old.tile,old.sub,old.level,old.ramp,old.overlay)
                        != std::tie(now.tile,now.sub,now.level,now.ramp,now.overlay);
                });
            if (blocksCore) continue;
            const auto runs = HighwayCenterlineRuns(trial);
            if (std::any_of(runs.begin(),runs.end(),[&](const HighwayRun& run) {
                return std::any_of(highwayGuides_.begin(),highwayGuides_.end(),[&](const HighwayGuide& guide) {
                    return CrowdsParallelHighway(run,guide);
                });
            })) continue;
        }
        // Island planning needs the exact geometry and approach proof. It
        // reserves these cells now and lets the road pass commit the bridge
        // after the ordinary wall and height-field fitters are finished.
        if (preview) {
            preview->terrain = std::move(trial);
            return true;
        }
        if (engineered && !primaryIslandIds_.empty() && config_.playerCount > 0 && startingAreas_.empty()) {
            // A paved grade can consume the only full building area on a
            // small source island. Prove and reserve all starts on this
            // draft, while another alignment can still be considered.
            CreateStartingPoints(&trial);
            if (startingAreas_.size() != static_cast<size_t>(config_.playerCount)) {
                DiagLog("HIGHWAY-LAKE route leaves no starting area axis=%c line=%d",route.alongX ? 'X' : 'Y',route.line);
                continue;
            }
        }
        if (engineered) {
            // Preserve the complete native wall and its lower shoulders when
            // ordinary relief is fitted after the engineered crossing.
            if (decorativeTerrain_.empty()) decorativeTerrain_.resize(static_cast<size_t>(workSide)*workSide);
            for (const auto& entry : trial.cells) {
                const auto at = entry.first;
                const auto* old = GetCellAt(at.first,at.second);
                const auto& next = entry.second;
                if (old->IsoTileTypeIndex == next.tile && old->Height == next.sub
                    && old->Level == next.level && old->SlopeIndex == next.ramp) continue;
                decorativeTerrain_[at.first+size_.workSide*at.second] |= 32;
                WorkAt(at.first,at.second).Byte(69) = 1;
                highwayTerrainReservation_.insert(at);
                const auto shape = trial.shapes.find(next.tile);
                if (shape == trial.shapes.end()
                    || (shape->second.kind != Kind::Cliff && shape->second.kind != Kind::WaterCliff
                        && shape->second.kind != Kind::Ramp && shape->second.kind != Kind::HighBridge)) continue;
                // The native image owns the adjacent floor on both grades.
                // Keep that small collar level when the ordinary terrain
                // grows to meet the formation's already finished edges.
                constexpr int wallLanding = 2;
                for (int dy = -wallLanding; dy <= wallLanding; ++dy)
                    for (int dx = -wallLanding; dx <= wallLanding; ++dx) {
                        const XY neighbor{at.first+dx,at.second+dy};
                        const auto cell = trial.cells.find(neighbor);
                        if (cell != trial.cells.end() && cell->second.level == next.level && !cell->second.ramp
                            && !trial.shapes.count(cell->second.tile))
                            highwayTerrainReservation_.insert(neighbor);
                    }
            }
        }
        ApplyTerrainConnectionChanges(trial);
        for (const auto& edit : trial.cells) {
            const auto& cell = edit.second;
            const auto& prior = scene.cells.at(edit.first);
            const int x = edit.first.first, y = edit.first.second;
            if (cell.overlay != prior.overlay || cell.overlayData != prior.overlayData) {
                auto* live = GetCellAt(x,y);
                live->OverlayTypeIndex = cell.overlay;
                live->OverlayData = static_cast<uint8_t>(cell.overlayData);
            }
            if (cell.builtIsland) decorativeTerrain_[x+size_.workSide*y] |= WaterCliffIslandMark;
            if (cell.builtIsland || cell.overlay != prior.overlay || roads.count(edit.first)) WorkAt(x,y).Byte(69) = 1;
        }
        for (const auto& deck : decks) {
            const auto& span = deck.span;
            const auto center = OnLine(deck.alongX,(span.first+span.last)/2,deck.line);
            placedBridges_.push_back({static_cast<int16_t>(center.first),static_cast<int16_t>(center.second)});
            if (route.native) DiagLog("HIGHWAY-BRIDGE axis=%c line=%d stations=%d..%d elevated=1 water=%d valley=%d",
                deck.alongX ? 'X' : 'Y',deck.line,span.first,span.last,route.native->water,route.native->banks.first != nullptr);
            else DiagLog("HIGHWAY-LAKE span axis=%c line=%d stations=%d..%d",deck.alongX ? 'X' : 'Y',deck.line,span.first,span.last);
        }
        ProtectWoodBridgeLandings();
        const auto* firstBank = roadBanks[0];
        const auto* lastBank = roadBanks[1];
        const int inlandFirst = firstBank ? firstBank->legs.front().end.station : route.first;
        const int inlandLast = lastBank ? lastBank->legs.front().end.station : route.last;
        elevatedHighwayGuides_.push_back({route.alongX,route.line,inlandFirst,inlandLast,
            firstBank && firstBank->legs.front().end.Open(),lastBank && lastBank->legs.front().end.Open()});
        if (const auto* branch = roadBanks[2]) {
            const auto& end = branch->legs.front().end;
            elevatedHighwayGuides_.push_back({branch->alongX,branch->line,route.line,end.station,false,end.Open()});
            const auto junction = OnLine(route.alongX,branch->line,route.line);
            DiagLog("HIGHWAY-LAKE %s=%d,%d",route.node == LakeNode::Tee ? "junction" : "turn",junction.first,junction.second);
        }
        for (const auto* bank : roadBanks) if (bank) {
            for (size_t i = 1; i < bank->legs.size(); ++i) {
                const auto& leg = bank->legs[i];
                const int start = leg.first, last = leg.end.station;
                elevatedHighwayGuides_.push_back({leg.alongX,leg.line,(std::min)(start,last),(std::max)(start,last),
                    leg.direction < 0 && leg.end.Open(),leg.direction > 0 && leg.end.Open()});
            }
            DiagLog("HIGHWAY-LAKE mainland axis=%c line=%d apron=%d edge=%d turns=%zu slopes=%d",
                bank->alongX ? 'X' : 'Y',bank->line,bank->apron,bank->Open(),bank->turns.size(),bank->Grades());
        }
        for (const auto& island : islands)
            DiagLog("HIGHWAY-LAKE relay at=%d,%d length=%d footprint=%zu",island.origin.first,island.origin.second,
                island.art->length,island.art->cells.size());
        for (const auto& connection : route.connections)
            DiagLog("HIGHWAY-LAKE dry connection axis=%c line=%d aprons=%d..%d",
                route.alongX ? 'X' : 'Y',route.line,connection.exit->apron,connection.entry->apron);
        const auto waterExits = std::count_if(decks.begin(),decks.end(),[](const Deck& deck) { return deck.openFirst || deck.openLast; });
        if (!route.native) DiagLog("HIGHWAY-LAKE built axis=%c line=%d stations=%d..%d spans=%zu relays=%zu piers=%d water-exit=%td mainland=%d",
            route.alongX ? 'X' : 'Y',route.line,inlandFirst,inlandLast,decks.size(),islands.size(),piers,waterExits,bankCount(route));
        return true;
    }
    return false;
}

void RandomMapGenerator::PlaceHighways()
{
    const int density = MapGenControls::Percent(config_.highwayDensity);
    if (!density || !TileCellHasFrame(pavedRoadsIndex_, 0) || !TileCellHasFrame(pavedRoadEndsIndex_, 0)) return;
    const auto& selection = config_.editorSelection;
    const bool allowMapExit = !selection[0] && AllowsHighwayMapExit();
    const uint32_t seed = CoordHash(size_.width, size_.height, config_.mapRngSeed ^ 0x9526u);
    const auto scene = CaptureTerrainConnections();
    const auto before = Check(scene);
    if (before.HardErrors()) return;
    const bool localTermini = UsesIslandWaterLayout(config_.landType);
    const bool needsCliff = NeedsHighwayCliffCrossing();
    const bool choosesCore = RequiresCoreHighway() || PrefersIslandHighwaySplit();
    const bool needsCore = choosesCore && !FindBalancedHighway(scene,needsCliff).Balanced();
    if (localTermini) DiagLog("ISLAND-HIGHWAY policy roll=%u edge=%d split=%d",
        IslandHighwayRoll(),AllowsHighwayMapExit(),PrefersIslandHighwaySplit());
    const int quota = (std::max)(needsCore ? 1 : 0,
        HighwayQuota(size_.width,size_.height,density,seed)-static_cast<int>(elevatedHighwayGuides_.size()));
    auto islandRoutes = localTermini && !selection[0] ? WheelNetwork(scene,OccupiedLandCells(scene))
        : WheelNetwork(Snapshot{});
    const auto islandTargets = localTermini ? IslandConnectionTargets(scene,islandRoutes) : std::vector<std::vector<XY>>{};
    const auto missingLinks = [&](const WheelNetwork& network) {
        int missing = 0;
        for (const auto& group : islandTargets) {
            if (group.size() < 2) continue;
            std::set<int> components;
            int inaccessible = 0;
            for (const auto at : group) {
                const int component = network.Component(at);
                if (component < 0) ++inaccessible;
                else components.insert(component);
            }
            missing += static_cast<int>(components.size()) + inaccessible - 1;
        }
        return missing;
    };
    int missingIslandLinks = missingLinks(islandRoutes);
    if (!quota && !missingIslandLinks) return;
    auto lows = SurveyLowBridges();
    if (missingIslandLinks) {
        const auto planned = SurveyLowBridges(true, LowBridgeApproach::Paved);
        lows.insert(lows.begin(),planned.begin(),planned.end());
    }
    const auto highs = SurveyElevatedBridges(scene, before, true);
    const auto banks = lows.empty() && highs.layouts.empty() ? BridgeBankAreas(Snapshot{}) : MeasureBridgeBanks(scene);
    std::vector<Bridge> bridges;
    for (size_t i = 0; i < lows.size(); ++i) {
        const auto& c = lows[i];
        const int station = c.dx ? c.x : c.y;
        const XY first{c.x+c.dy, c.y+c.dx};
        if (!banks.Supports(first) || !banks.Supports({first.first+c.dx*c.length, first.second+c.dy*c.length})) continue;
        bridges.push_back({c.dx != 0, false, c.dx ? c.y+1 : c.x+1,
            station-1, station+c.length+1, c.level, 1, i});
    }
    for (size_t i = 0; i < highs.layouts.size(); ++i) {
        const auto& plan = highs.layouts[i];
        const auto& from = highs.sites[plan.a];
        const auto& to = highs.sites[plan.b];
        const auto& a = MapGenWoodBridges::Heads[from.direction];
        const auto& b = MapGenWoodBridges::Heads[to.direction];
        const XY first{from.head.x+a.entryX, from.head.y+a.entryY};
        const XY last{to.head.x+b.entryX, to.head.y+b.entryY};
        if (!banks.Supports(first) || !banks.Supports(last)) continue;
        bridges.push_back({a.dx != 0, true, a.dx ? first.second : first.first,
            a.dx ? first.first : first.second, a.dx ? last.first : last.second,
            from.head.datum+4, plan.water, i});
    }
    const auto bridgeRoadRank = [&](int id) {
        const auto& bridge = bridges[id];
        if (!bridge.elevated) return 220;
        if (highs.layouts[bridge.source].banks.first) return 900;
        return bridge.water ? 580 : 500;
    };

    const int side = size_.workSide;
    const auto index = [&](XY p) { return p.first + side*p.second; };
    std::vector<RoadSurface> ground(static_cast<size_t>(side)*side);
    const auto shoreLevels = HighwayShoreLevels(scene, side);
    for (const auto& e : scene.cells) {
        const auto& c = e.second;
        const auto* f = TileCellAttrAt(c.tile, c.sub);
        if (!InHighwaySelection(selection, e.first) || IsStartBuildingApron(e.first.first,e.first.second)
            || c.overlay >= 0 || !f || !f->hasFrame || f->rampType > 4 || scene.shapes.count(c.tile)
            || scene.roadShapes.count(c.tile) || (scene.terrainObjects && scene.terrainObjects->count(e.first))
            || (GetCellAt(e.first.first, e.first.second)->AltFlags & AltCellFlags_ContainsBuilding)
            || !(scene.wheelLandMask & (1u << LandTypeFromTerrainType(f->terrainType)))) continue;
        ground[index(e.first)] = {c.level, f->rampType};
    }
    const auto read = [&](XY at, bool apron = false) {
        const auto id = index(at);
        const int shore = shoreLevels[id];
        return !apron && HighwayNeedsShoreSetback(ground[id].level, shore) ? RoadSurface{} : ground[id];
    };
    const auto row = [&](bool alongX, int line, int station, bool apron = false) -> RoadSurface {
        if (station <= 0 || station >= side-1) return {};
        const auto strip = HighwayRow(alongX, line, station, [&](XY at) { return read(at,apron); });
        return strip.slope && pavedRoadSlopesIndex_ < 0 ? RoadSurface{} : strip;
    };
    std::vector<int8_t> benefit(bridges.size(), -1);
    const auto usefulBridge = [&](size_t id) {
        const auto& b = bridges[id];
        if (benefit[id] >= 0) return benefit[id] != 0;
        const auto apron = OnLine(b.alongX,b.first,b.line-1);
        const int crossing = b.last-b.first;
        // An elevated span earns part of its value by keeping a planned
        // highway at grade. The low crossing still needs the full saving.
        const auto middle = OnLine(b.alongX,(b.first+b.last)/2,b.line);
        const bool formedDryBank = b.elevated && !b.water && dryHighwayBridgeCenter_.first >= 0
            && std::abs(middle.first-dryHighwayBridgeCenter_.first) + std::abs(middle.second-dryHighwayBridgeCenter_.second) <= 4;
        const int minimumSaving = !b.elevated ? LowHighwayBridgeSaving
            : formedDryBank ? 5 : MapGenControls::ElevatedHighwayMinimumSaving;
        const int distance = BridgeLandDistance(apron.first,apron.second,b.alongX,!b.alongX,crossing,crossing+minimumSaving-1);
        const bool useful = distance == -1;
        benefit[id] = useful;
        if (!useful) DiagLog("HIGHWAY-BRIDGE skipped axis=%c line=%d elevated=%d detour=%d crossing=%d",
            b.alongX ? 'X' : 'Y',b.line,b.elevated,distance,crossing);
        return useful;
    };
    const auto bridgeKey = [](const Bridge& b) { return std::make_tuple(b.alongX, b.line, b.first); };
    std::map<std::tuple<bool,int,int>, size_t> jumps;
    constexpr int Apron = BridgeApron;
    for (size_t i = 0; i < bridges.size(); ++i) {
        const auto& b = bridges[i];
        if (b.line <= 0 || b.line >= side-1 || !BridgeApronsFit(b,row)) continue;
        // Elevated sites are scarce. Check their detours before they take
        // priority over other routes. Low sites are plentiful, so defer their
        // route search until one is selected.
        if (b.elevated) {
            const auto& layout = highs.layouts[b.source];
            const auto& head = highs.sites[layout.a].head;
            const int dx = b.alongX, dy = 1-dx;
            if (!BridgeSpanVisible(head.x+2-dy,head.y+2-dx,dx,dy,layout.length,b.level) || !usefulBridge(i)) continue;
        }
        auto prior = jumps.emplace(bridgeKey(b), i);
        if (!prior.second && b.last < bridges[prior.first->second].last) prior.first->second = i;
    }
    const auto highFits = std::count_if(jumps.begin(), jumps.end(), [&](const auto& entry) {
        return bridges[entry.second].elevated;
    });
    const auto wet = std::count_if(highs.layouts.begin(), highs.layouts.end(), [](const auto& layout) { return layout.water > 0; });
    const auto valleys = std::count_if(highs.layouts.begin(), highs.layouts.end(), [](const auto& layout) { return layout.banks.first != nullptr; });
    DiagLog("HIGHWAY-SITES low=%zu high=%zu wet=%td valley=%td fitted=%zu fitted-high=%td",
        lows.size(), highs.layouts.size(), wet, valleys, jumps.size(), highFits);

    const auto edgeReach = [&](bool alongX, int line, int station, int direction) {
        if (!allowMapExit) return -1;
        const auto surface = row(alongX, line, station);
        if (!surface.Flat()) return -1;
        return HighwayEdgeReach(alongX,line,station,direction,surface.level,
            [&](XY at) { return read(at); }, [&](XY at) { return scene.cells.count(at) != 0; });
    };

    const HighwayCoverage coverage(size_);
    const auto installedRoads = HighwayCenterlineRuns(scene);
    const int minimum = (std::max)(13, (std::min)(size_.width, size_.height)/3);
    std::vector<Corridor> available;
    for (bool alongX : {true, false}) for (int line = 1; line < side-1; ++line) {
        int begin = -1, finish = -1, grades = 0, completedGrades = 0;
        RoadSurface prior;
        int farApron = -1;
        std::vector<int> crossed;
        const auto finishRun = [&]() {
            const int length = finish-begin+1;
            const int required = selection[0] ? (crossed.empty() ? minimum : (std::max)(13, minimum-9)) : 9;
            if (begin >= 0 && length >= required
                && (crossed.empty() || finish >= bridges[crossed.back()].last+Apron-1)) {
                const auto middle = OnLine(alongX, (begin+finish)/2, line);
                if (IsWithinUsableArea({static_cast<int16_t>(middle.first), static_cast<int16_t>(middle.second)}, false)) {
                    const int nearEdge = edgeReach(alongX, line, begin, -1);
                    const int farEdge = edgeReach(alongX, line, finish, 1);
                    const int bridgeScore = std::accumulate(crossed.begin(), crossed.end(), 0,
                        [&](int rank, int id) { return rank + bridgeRoadRank(id); });
                    const bool guided = std::any_of(highwayGuides_.begin(),highwayGuides_.end(),[&](const HighwayGuide& guide) {
                        return guide.alongX == alongX && guide.line == line && begin <= guide.last && finish >= guide.first;
                    });
                    const int rank = length*8 + bridgeScore + guided*112 + (std::min)(8, completedGrades)*55
                        + coverage.Depth(alongX,line,begin,finish)*12
                        + static_cast<int>(CoordHash(line, begin, seed ^ (alongX ? 0xAC11u : 0xBA34u))%37);
                    available.push_back({alongX, line, begin, finish, rank, completedGrades, nearEdge >= 0, farEdge >= 0, crossed});
                }
            }
            begin = finish = -1;
            prior = {};
            grades = completedGrades = 0;
            crossed.clear();
        };
        for (int station = 1; station < side-1; ++station) {
            auto sr = row(alongX, line, station, station == farApron);
            const auto jump = jumps.find({alongX, line, station});
            const bool crossing = jump != jumps.end() && begin >= 0 && station-begin+1 >= Apron
                && prior.Exit() == bridges[jump->second].level;
            if (crossing) sr = row(alongX, line, station, true);
            if (sr.level < 0) { finishRun(); continue; }
            if (!sr.Follows(prior)) finishRun();
            if (begin < 0) {
                if (!sr.Flat()) continue;
                begin = station;
            }
            prior = sr;
            if (!sr.Flat()) { ++grades; continue; }
            finish = station;
            completedGrades = grades;
            if (crossing) {
                crossed.push_back(static_cast<int>(jump->second));
                farApron = bridges[jump->second].last;
                station = farApron-1;
            }
        }
        finishRun();
    }
    std::vector<RoadEdits> grades;
    const auto gradeSurface = [&](XY at, const Cell& cell) -> RoadSurface {
        if (HighwayNeedsShoreSetback(cell.level, shoreLevels[index(at)]) || scene.shapes.count(cell.tile) || cell.overlay >= 0
            || cell.ramp > 4) return {};
        return {cell.level, cell.ramp};
    };
    const auto corridorSurface = [&](const Corridor& c, XY at) {
        if (c.grade >= 0) {
            const auto& edits = grades[c.grade];
            const auto edit = edits.find(at);
            if (edit != edits.end()) return gradeSurface(at, edit->second);
        }
        return ground[index(at)];
    };
    if (allowMapExit && pavedRoadSlopesIndex_ >= 0) {
        // Check where the lower road can go before cutting a new cliff ramp.
        // It can reach the edge directly or join a perpendicular approach.
        // Keep each cut with its candidate so unused terrain stays intact.
        std::vector<size_t> shortlist;
        for (size_t i = 0; i < available.size(); ++i) {
            const auto& c = available[i];
            if (c.openFirst && c.openLast) continue;
            if ((needsCliff && needsCore) || std::any_of(c.bridges.begin(), c.bridges.end(), [&](int id) { return bridges[id].elevated; }))
                shortlist.push_back(i);
        }
        std::stable_sort(shortlist.begin(), shortlist.end(), [&](size_t a, size_t b) {
            return available[a].rank > available[b].rank;
        });
        constexpr int FirstLanding = 5, LastLanding = 8;
        int budget = 4;
        std::set<std::tuple<bool,int,int,int>> tried;
        const auto present = [&](XY at) { return scene.cells.count(at) != 0; };
        const auto canJoinApproach = [&](const Corridor& route, int landing, int direction, const RoadEnd& end) {
            if (end.Open()) return true;
            return std::any_of(available.begin(), available.end(), [&](const Corridor& approach) {
                if (approach.alongX == route.alongX || (approach.line - landing) * direction < 2
                    || (end.station - approach.line) * direction < 0) return false;
                return (approach.openFirst && route.line >= approach.first + 3 && route.line <= approach.last)
                    || (approach.openLast && route.line <= approach.last - 3 && route.line >= approach.first);
            });
        };
        for (const size_t i : shortlist) {
            if (budget == 0) break;
            auto route = available[i];
            const auto original = route;
            const auto landingSteps = [&](int direction) {
                const int station = direction < 0 ? original.first : original.last;
                const auto high = row(route.alongX, route.line, station);
                if (!high.Flat()) return 0;
                for (int steps = FirstLanding; steps <= LastLanding; ++steps) {
                    const int landing = station + direction * steps;
                    const auto low = row(route.alongX, route.line, landing);
                    if (!low.Flat() || high.level != low.level + 4) continue;
                    const auto end = FollowHighwayGround(route.alongX, route.line, landing, direction, row,
                        [&](XY at) { return read(at); }, present);
                    return canJoinApproach(route, landing, direction, end) ? steps : 0;
                }
                return 0;
            };
            const int firstSteps = route.openFirst ? 0 : landingSteps(-1);
            const int lastSteps = route.openLast ? 0 : landingSteps(1);
            if ((!route.openFirst && !firstSteps) || (!route.openLast && !lastSteps)) continue;
            Snapshot terrain = scene;
            bool fits = true;
            for (const int direction : {-1, 1}) {
                bool& open = direction < 0 ? route.openFirst : route.openLast;
                int& station = direction < 0 ? route.first : route.last;
                if (open) continue;
                if (budget == 0 || !tried.emplace(route.alongX, route.line, station, direction).second) { fits = false; break; }
                --budget;
                const auto upper = OnLine(route.alongX, station, route.line);
                const CellStruct downhill{static_cast<int16_t>(route.alongX ? direction : 0),
                    static_cast<int16_t>(route.alongX ? 0 : direction)};
                const int steps = direction < 0 ? firstSteps : lastSteps;
                Snapshot draft;
                if (!StageHighwayDescent(terrain, upper, downhill, steps - FirstLanding + 1, draft)) { fits = false; break; }
                const auto surface = [&](XY at) {
                    const auto cell = draft.cells.find(at);
                    return cell != draft.cells.end() ? gradeSurface(at, cell->second) : RoadSurface{};
                };
                const auto fitted = FollowHighwayGround(route.alongX, route.line, station, direction,
                    [&](bool alongX, int line, int at) { return HighwayRow(alongX, line, at, surface); }, surface, present);
                if (!fitted.grades || !canJoinApproach(route, station + direction * steps, direction, fitted)) { fits = false; break; }
                open = fitted.Open();
                station = fitted.station;
                route.grades += fitted.grades;
                terrain = std::move(draft);
            }
            if (!fits) continue;
            RoadEdits edits;
            for (const auto& entry : terrain.cells) {
                const auto& old = scene.cells.at(entry.first);
                const auto& now = entry.second;
                if (std::tie(old.tile, old.sub, old.level, old.ramp) != std::tie(now.tile, now.sub, now.level, now.ramp))
                    edits.emplace(entry.first, now);
            }
            route.grade = static_cast<int>(grades.size());
            grades.push_back(std::move(edits));
            route.rank += (route.Size() - original.Size()) * 8 + 220;
            DiagLog("HIGHWAY-ELEVATED approach cut axis=%c line=%d lands=%d..%d route=%d..%d exits=%d",
                route.alongX ? 'X' : 'Y', route.line, original.first, original.last, route.first, route.last,
                route.openFirst + route.openLast);
            available.push_back(std::move(route));
        }
    }
    std::sort(available.begin(), available.end(), [](const Corridor& a, const Corridor& b) {
        const int aExits = a.openFirst+a.openLast, bExits = b.openFirst+b.openLast;
        return aExits != bExits ? aExits > bExits : a.rank > b.rank;
    });

    const auto junctions = [&](const std::vector<Corridor>& routes, std::vector<Junction>& result) {
        result.clear();
        std::set<XY> occupied;
        struct Run { size_t parent; int length, bends; };
        std::vector<Run> runs;
        for (size_t i = 0; i < routes.size(); ++i) {
            const auto& c = routes[i];
            int length = c.Size();
            for (bool first : {true, false}) {
                if (!(first ? c.openFirst : c.openLast)) continue;
                const int end = first ? c.first : c.last, sign = first ? -1 : 1;
                const int reach = edgeReach(c.alongX,c.line,end,sign);
                for (int n = 1; n <= reach; ++n) length += scene.cells.count(OnLine(c.alongX,end+sign*n,c.line)) != 0;
            }
            runs.push_back({i,length,0});
        }
        const auto root = [&](size_t i) {
            while (runs[i].parent != i) i = runs[i].parent;
            return i;
        };
        for (size_t i = 0; i < routes.size(); ++i) for (size_t j = i+1; j < routes.size(); ++j) {
            const auto& a = routes[i]; const auto& b = routes[j];
            const auto cutsRoad = [&](const Corridor& graded, const Corridor& other) {
                if (graded.grade < 0) return false;
                return std::any_of(grades[graded.grade].begin(), grades[graded.grade].end(), [&](const auto& edit) {
                    const int lane = other.alongX ? edit.first.second : edit.first.first;
                    const int station = other.alongX ? edit.first.first : edit.first.second;
                    return (std::abs(lane - other.line) <= 1 && station >= other.first - 2 && station <= other.last + 2)
                        || (other.grade >= 0 && grades[other.grade].count(edit.first) != 0);
                });
            };
            if (cutsRoad(a, b) || cutsRoad(b, a)) return false;
            if (a.alongX == b.alongX) {
                const int gap = std::abs(a.line-b.line);
                const int overlap = (std::min)(a.last,b.last)-(std::max)(a.first,b.first)+1;
                if ((gap < HighwayWidth && overlap >= -1) || CrowdsParallelHighway(a,b)) return false;
                continue;
            }
            const auto& x = a.alongX ? a : b;
            const auto& y = a.alongX ? b : a;
            if (y.line < x.first-1 || y.line > x.last+1 || x.line < y.first-1 || x.line > y.last+1) continue;
            if (y.line < x.first || y.line > x.last || x.line < y.first || x.line > y.last) return false;
            const auto insideDeck = [&](const Corridor& c, int station) {
                return std::any_of(c.bridges.begin(),c.bridges.end(),[&](int id) {
                    return station > bridges[id].first && station < bridges[id].last;
                });
            };
            // A street crossing belongs on a bank, outside the span of either bridge.
            if (insideDeck(x,y.line) || insideDeck(y,x.line)) return false;
            const bool west = y.line-x.first >= 2, east = x.last-y.line >= 2;
            const bool north = x.line-y.first >= 2, south = y.last-x.line >= 2;
            const int arms = west+east+north+south;
            int slot = -1;
            if (arms == 4) slot = CoordHash(y.line, x.line, seed)%3 == 0 ? 2 : x.Size() >= y.Size() ? 4 : 3;
            if (arms == 3) slot = !north ? 5 : !east ? 6 : !south ? 7 : 8;
            if (arms == 2 && west != east && north != south)
                slot = HighwayBendSlot(east,south);
            const XY at{y.line, x.line};
            const auto surface = ground[index(at)];
            if (slot < 0 || !surface.Flat()) return false;
            const auto& piece = Pieces[slot];
            const auto shape = scene.roadShapes.find(pavedRoadsIndex_+slot);
            if (shape == scene.roadShapes.end()) return false;
            for (const auto& frame : shape->second.frames) {
                const XY p{at.first-piece.centerX+frame.x, at.second-piece.centerY+frame.y};
                if (!scene.cells.count(p)) return false;
                const auto id = index(p);
                if (!ground[id].Flat() || ground[id].level != surface.level
                    || HighwayNeedsShoreSetback(surface.level, shoreLevels[id]) || !occupied.insert(p).second
                    || (a.grade >= 0 && grades[a.grade].count(p)) || (b.grade >= 0 && grades[b.grade].count(p))) return false;
            }
            if (IsBend(piece)) {
                const size_t first = root(i), second = root(j);
                if (first != second) {
                    runs[second].parent = first;
                    runs[first].length += runs[second].length;
                    runs[first].bends += runs[second].bends;
                }
                // The center cell is shared by the two legs of a turn.
                --runs[first].length;
                ++runs[first].bends;
            }
            result.push_back({at, surface.level, &piece});
        }
        for (size_t i = 0; i < runs.size(); ++i)
            if (runs[i].parent == i && runs[i].length < runs[i].bends*CellsPerBend) return false;
        return true;
    };
    const auto keepCrossings = [&](Corridor& c) {
        c.bridges.erase(std::remove_if(c.bridges.begin(),c.bridges.end(),[&](int id) {
            const auto& b = bridges[id];
            return b.first > c.last+2 || b.last < c.first-2;
        }),c.bridges.end());
        return std::all_of(c.bridges.begin(),c.bridges.end(),[&](int id) {
            const auto& b = bridges[id];
            return b.first-c.first >= Apron-1 && c.last-b.last >= Apron-1;
        });
    };
    const auto trim = [&](Corridor& c, const Corridor& other, bool keepFirst) {
        if (!TrimAtCrossing(c,other,keepFirst) || !keepCrossings(c)) return false;
        if (c.grade < 0) return true;
        // The cut belongs to this alignment only while every reshaped
        // road row still lies between its terminals and outside the bend.
        return std::all_of(grades[c.grade].begin(), grades[c.grade].end(), [&](const auto& edit) {
            const int lane = c.alongX ? edit.first.second : edit.first.first;
            const int station = c.alongX ? edit.first.first : edit.first.second;
            if (std::abs(lane - c.line) > 1) return true;
            return station >= c.first + (keepFirst ? 0 : 2) && station <= c.last - (keepFirst ? 2 : 0);
        });
    };

    std::vector<Corridor> chosen;
    std::vector<Junction> nodes;
    const auto add = [&](const std::vector<Corridor>& route, bool mainRoad = false, bool islandLink = false) {
        const size_t previousSize = chosen.size();
        if (!islandLink && (!mainRoad || previousSize) && previousSize+route.size() > static_cast<size_t>(quota)) return false;
        if (std::any_of(route.begin(),route.end(),[&](const Corridor& c) {
            return std::any_of(installedRoads.begin(),installedRoads.end(),[&](const HighwayRun& built) {
                return CrowdsParallelHighway(c,built);
            });
        })) return false;
        chosen.insert(chosen.end(),route.begin(),route.end());
        if (junctions(chosen,nodes) && std::all_of(route.begin(),route.end(),[&](const Corridor& c) {
            return std::all_of(c.bridges.begin(),c.bridges.end(),usefulBridge);
        })) return true;
        chosen.resize(previousSize);
        return false;
    };
    const auto room = [&]() { return static_cast<int>(chosen.size()) < quota; };
    const auto elevatedCrossing = [&](const Corridor& c) {
        return std::any_of(c.bridges.begin(), c.bridges.end(), [&](int id) { return bridges[id].elevated; });
    };
    for (const auto& c : available) if (elevatedCrossing(c))
        DiagLog("HIGHWAY-HIGH-ROUTE axis=%c line=%d length=%d exits=%d grades=%d",
            c.alongX ? 'X' : 'Y',c.line,c.Size(),c.openFirst+c.openLast,c.grades);

    struct HighwayDraft {
        Snapshot terrain;
        std::vector<int> bridges;
        std::vector<XY> crossings;
        int caps, exits, slopes, piers;
        size_t elevated;
    };
    const auto stage = [&](int& failed) -> std::unique_ptr<HighwayDraft> {
        if (!junctions(chosen,nodes)) return {};
        auto trial = scene;
        for (const auto& route : chosen)
            if (route.grade >= 0)
                for (const auto& e : grades[route.grade]) trial.cells.at(e.first) = e.second;
        RoadEdits roads;
        const auto stamp = [&](int tile, XY origin, int level, bool clip) {
            const auto art = trial.roadShapes.find(tile);
            return art != trial.roadShapes.end()
                && std::none_of(art->second.frames.begin(),art->second.frames.end(),[&](const Frame& f) {
                    return IsStartBuildingApron(origin.first+f.x,origin.second+f.y);
                })
                && StampHighwayImage(trial,roads,tile,origin,level,clip);
        };
        bool fit = true;
        for (const auto& node : nodes) fit &= stamp(pavedRoadsIndex_+node.piece->slot,
            {node.center.first-node.piece->centerX, node.center.second-node.piece->centerY}, node.level, false);
        std::vector<int> pavedBridges;
        int caps = 0, exits = 0, slopes = 0;
        for (const auto& c : chosen) {
            pavedBridges.insert(pavedBridges.end(), c.bridges.begin(), c.bridges.end());
            const int extFirst = c.openFirst ? edgeReach(c.alongX, c.line, c.first, -1) : 0;
            const int extLast = c.openLast ? edgeReach(c.alongX, c.line, c.last, 1) : 0;
            exits += c.openFirst+c.openLast;
            for (int station = c.first-extFirst; fit && station <= c.last+extLast; ++station) {
                if (std::any_of(c.bridges.begin(), c.bridges.end(), [&](int id) {
                    return station > bridges[id].first && station < bridges[id].last;
                })) continue;
                int occupied = 0;
                for (int lane = -1; lane <= 1; ++lane)
                    occupied += static_cast<int>(roads.count(OnLine(c.alongX, station, c.line+lane)));
                if (occupied == 3) continue;
                if (occupied) { fit = false; break; }
                const bool clip = station < c.first || station > c.last;
                const int rowIndex = (std::max)(c.first, (std::min)(c.last, station));
                const auto sr = corridorSurface(c, OnLine(c.alongX, rowIndex, c.line));
                int tile = pavedRoadsIndex_ + (c.alongX ? 0 : 1);
                if (sr.slope) {
                    tile = pavedRoadSlopesIndex_+sr.slope-1;
                    ++slopes;
                } else if ((station == c.first && !c.openFirst) || (station == c.last && !c.openLast)) {
                    tile = pavedRoadEndsIndex_ + (c.alongX ? (station == c.first ? 2 : 0) : (station == c.first ? 1 : 3));
                    ++caps;
                }
                fit = stamp(tile, OnLine(c.alongX, station, c.line-1), sr.level, clip);
            }
        }
        int piers = 0;
        std::vector<XY> crossings;
        std::vector<int> elevated;
        if (fit) for (const auto& e : roads) trial.cells.at(e.first) = e.second;
        if (fit) for (int id : pavedBridges) {
            const auto& b = bridges[id];
            const auto center = OnLine(b.alongX, (b.first+b.last)/2, b.line);
            const auto overlap = std::any_of(crossings.begin(), crossings.end(), [&](XY old) {
                return std::abs(center.first-old.first) < 14 && std::abs(center.second-old.second) < 14;
            });
            if (overlap) { failed = id; break; }
            const int dx = b.alongX, dy = 1-dx;
            if (b.elevated) {
                const auto& p = highs.layouts[b.source];
                const auto& a = highs.sites[p.a];
                Snapshot next;
                if (!StageElevatedBridge(trial, a, highs.sites[p.b], p.length, true, next)) {
                    DiagLog("HIGHWAY-BRIDGE footprint occupied axis=%c line=%d",b.alongX ? 'X' : 'Y',b.line);
                    failed = id;
                    break;
                }
                trial = std::move(next);
                elevated.push_back(id);
            } else {
                const auto& low = lows[b.source];
                for (int station = 0; station <= low.length; ++station) for (int lane = 0; lane < 3; ++lane) {
                    const XY at{low.x+dx*station+dy*lane, low.y+dy*station+dx*lane};
                    auto& cell = trial.cells.at(at);
                    if (cell.overlay >= 0) { failed = id; break; }
                    if (cell.locked && !highwayTerrainReservation_.count(at)) {
                        // These two reservations preserve the underlying water
                        // or wheel surface. A low overlay leaves its TMP intact.
                        const auto mark = index(at);
                        const auto* live = GetCellAt(at.first,at.second);
                        const bool seaLane = mark < islandSeaLanes_.size() && islandSeaLanes_[mark]
                            && IsWaterTile(live);
                        const bool islandRoute = localTermini && protectedLandRouteCells_.count(at);
                        if (!(seaLane || islandRoute) || IsHighWoodBridgeClearance(at.first,at.second)
                            || IsWoodBridgeLanding(at.first,at.second) || IsStartClearArea(at.first,at.second)
                            || (live->AltFlags & AltCellFlags_ContainsBuilding)
                            || (scene.terrainObjects && scene.terrainObjects->count(at))) {
                            failed = id;
                            break;
                        }
                    }
                    cell.overlay = MapGenBridgeTiles::LowOverlay(b.alongX, b.alongX ? low.x : low.y, station, low.length, true);
                    cell.overlayData = lane;
                    cell.locked = true;
                }
                if (failed >= 0) break;
            }
            crossings.push_back(center);
        }
        if (fit && failed < 0) {
            auto audit = Check(trial);
            for (int id : elevated) if (audit.HardErrors()) {
                const auto& p = highs.layouts[bridges[id].source];
                RepairElevatedBridgeShoulders(trial, audit, {&highs.sites[p.a], &highs.sites[p.b]});
            }
            const bool confined = !selection[0] || std::all_of(trial.cells.begin(), trial.cells.end(), [&](const auto& e) {
                if (InHighwaySelection(selection, e.first)) return true;
                const auto& a = e.second;
                const auto& b = scene.cells.at(e.first);
                return std::tie(a.tile,a.sub,a.level,a.ramp,a.overlay,a.overlayData)
                    == std::tie(b.tile,b.sub,b.level,b.ramp,b.overlay,b.overlayData);
            });
            const bool crossedCliff = !needsCliff || !needsCore || FindBalancedHighway(trial,true).Balanced();
            if (confined && crossedCliff && NoNewHardIssues(before, audit) && WaterLandformsIntact(trial)
                && HighwaySpacingIssue(trial).code.empty()
                && (elevated.empty() || PreservesLandAccess(scene, trial))) {
                for (int id : elevated) {
                    const auto& b = bridges[id];
                    if (!b.water || CoordHash(b.first, b.line, seed)%4 == 0) continue;
                    const auto pier = FitPavedPier(trial, b, bridgeSetIndex_);
                    if (pier.empty()) continue;
                    auto supported = trial;
                    for (const auto& p : pier) supported.cells.at(p.first) = p.second;
                    if (Check(supported).HardErrors() || !WaterLandformsIntact(supported)) continue;
                    trial = std::move(supported);
                    ++piers;
                }
                return std::unique_ptr<HighwayDraft>(new HighwayDraft{std::move(trial),std::move(pavedBridges),
                    std::move(crossings),caps,exits,slopes,piers,elevated.size()});
            }
            const auto bad = std::find_if(audit.issues.begin(), audit.issues.end(), [](const Issue& issue) { return issue.hard; });
            if (bad != audit.issues.end()) DiagLog("HIGHWAY-PLAN rejected code=%s xy=%d,%d", bad->code.c_str(), bad->x, bad->y);
        }
        return {};
    };
    const auto commit = [&](const HighwayDraft& draft) {
        const auto& trial = draft.terrain;
        for (const auto& e : trial.cells) {
            const auto& old = scene.cells.at(e.first);
            const auto& c = e.second;
            if (std::tie(c.tile,c.sub,c.level,c.ramp,c.overlay,c.overlayData)
                == std::tie(old.tile,old.sub,old.level,old.ramp,old.overlay,old.overlayData)) continue;
            auto* cell = GetCellAt(e.first.first,e.first.second);
            cell->IsoTileTypeIndex = c.tile; cell->Height = static_cast<uint8_t>(c.sub);
            cell->Level = c.level; cell->SlopeIndex = c.ramp; cell->OverlayTypeIndex = c.overlay;
            cell->OverlayData = static_cast<uint8_t>(c.overlayData);
            WorkAt(e.first.first,e.first.second).Byte(69) = 1;
        }
        for (const auto& center : draft.crossings)
            placedBridges_.push_back({static_cast<int16_t>(center.first), static_cast<int16_t>(center.second)});
        if (!draft.crossings.empty()) ProtectWoodBridgeLandings();
        for (int id : draft.bridges) {
            const auto& b = bridges[id];
            const bool valley = b.elevated && highs.layouts[b.source].banks.first;
            DiagLog("HIGHWAY-BRIDGE axis=%c line=%d stations=%d..%d elevated=%d water=%d valley=%d",
                b.alongX ? 'X' : 'Y', b.line, b.first, b.last, b.elevated, b.water, valley);
        }
        for (const auto& c : chosen)
            DiagLog("HIGHWAY-ROUTE axis=%c line=%d stations=%d..%d open=%d,%d fitted-grade=%d",
                c.alongX ? 'X' : 'Y',c.line,c.first,c.last,c.openFirst,c.openLast,c.grade>=0);
        const auto bends = std::count_if(nodes.begin(), nodes.end(), [](const Junction& j) { return IsBend(*j.piece); });
        DiagLog("HIGHWAYS density=%d quota=%d corridors=%zu junctions=%zu bends=%zu exits=%d caps=%d slopes=%d bridges=%zu elevated=%zu piers=%d",
            density, quota, chosen.size(), nodes.size()-bends, bends, draft.exits, draft.caps, draft.slopes, draft.crossings.size(), draft.elevated, draft.piers);
    };

    std::unique_ptr<HighwayDraft> islandDraft;
    if (missingIslandLinks) {
        const auto joinsTargets = [&](const Corridor& route) {
            std::map<int,int> joins;
            const auto root = [&](int id) {
                for (auto next = joins.find(id); next != joins.end(); next = joins.find(id)) id = next->second;
                return id;
            };
            for (const int id : route.bridges) {
                const auto& bridge = bridges[id];
                const int first = islandRoutes.Component(OnLine(bridge.alongX,bridge.first,bridge.line));
                const int last = islandRoutes.Component(OnLine(bridge.alongX,bridge.last,bridge.line));
                if (first >= 0 && last >= 0 && root(first) != root(last)) joins.emplace(root(first),root(last));
            }
            if (joins.empty()) return false;
            for (const auto& group : islandTargets) {
                std::map<int,int> prior;
                for (const auto at : group) {
                    const int component = islandRoutes.Component(at);
                    if (component < 0) continue;
                    const auto seen = prior.emplace(root(component),component);
                    if (!seen.second && seen.first->second != component) return true;
                }
            }
            return false;
        };
        const auto validCaps = [&](const Corridor& route) {
            return (route.openFirst || !HighwayEndFacesRamp(scene,route.alongX,route.line,route.first,-1))
                && (route.openLast || !HighwayEndFacesRamp(scene,route.alongX,route.line,route.last,1));
        };
        const auto landingCap = [&](const Corridor& route, int apron, int direction) {
            for (int station = apron+direction*(Apron-1); station >= route.first && station <= route.last; station += direction) {
                if (row(route.alongX,route.line,station).Flat()
                    && !HighwayEndFacesRamp(scene,route.alongX,route.line,station,direction)) return station;
            }
            return -1;
        };
        std::vector<bool> reserved(bridges.size());
        for (size_t id = 0; id < bridges.size(); ++id) {
            if (bridges[id].elevated) continue;
            const auto& low = lows[bridges[id].source];
            reserved[id] = std::any_of(requiredIslandBridges_.low.begin(),requiredIslandBridges_.low.end(),[&](const LowBridgeSite& plan) {
                return std::tie(plan.x,plan.y,plan.dx,plan.length) == std::tie(low.x,low.y,low.dx,low.length);
            });
        }
        std::vector<Corridor> candidates;
        for (const auto& route : available) {
            if (route.bridges.empty()) continue;
            if (validCaps(route)) candidates.push_back(route);
            // The full road may crowd another bridge's approach. Keep a
            // compact alternative with a native cap beyond each landing.
            for (const int id : route.bridges) {
                const auto& bridge = bridges[id];
                const auto first = landingCap(route,bridge.first,-1);
                const auto last = landingCap(route,bridge.last,1);
                if (first < 0 || last < 0 || (first == route.first && last == route.last && validCaps(route))) continue;
                auto compact = route;
                compact.first = first;
                compact.last = last;
                compact.openFirst = compact.openLast = false;
                compact.rank -= (route.Size()-compact.Size())*8;
                if (keepCrossings(compact)) candidates.push_back(std::move(compact));
            }
        }
        // A proven crossing can still have only three usable rows behind
        // either bank. Try it directly when the long-run survey clipped it.
        for (const auto& jump : jumps) {
            const auto id = static_cast<int>(jump.second);
            const auto& bridge = bridges[id];
            const int first = bridge.first-Apron+1, last = bridge.last+Apron-1;
            if (!row(bridge.alongX,bridge.line,first).Flat() || !row(bridge.alongX,bridge.line,last).Flat()) continue;
            Corridor compact{bridge.alongX,bridge.line,first,last,bridgeRoadRank(id),0,false,false,{id}};
            if (validCaps(compact)) candidates.push_back(std::move(compact));
        }
        const auto priority = [&](const Corridor& route) {
            const auto planned = std::count_if(route.bridges.begin(),route.bridges.end(),[&](int id) { return reserved[id]; });
            return std::make_pair(planned,route.rank);
        };
        std::stable_sort(candidates.begin(),candidates.end(),[&](const Corridor& a, const Corridor& b) {
            return priority(a) > priority(b);
        });
        const int initialMissing = missingIslandLinks;
        while (missingIslandLinks) {
            bool improved = false;
            for (const auto& route : candidates) {
                if (!joinsTargets(route) || !add({route},false,true)) continue;
                int failed = -1;
                if (auto draft = stage(failed)) {
                    auto network = WheelNetwork(draft->terrain,OccupiedLandCells(draft->terrain));
                    const int remaining = missingLinks(network);
                    if (remaining < missingIslandLinks) {
                        missingIslandLinks = remaining;
                        islandRoutes = std::move(network);
                        islandDraft = std::move(draft);
                        improved = true;
                        break;
                    }
                }
                chosen.pop_back();
            }
            if (!improved) break;
        }
        DiagLog("ISLAND-HIGHWAYS required=%d remaining=%d corridors=%zu",initialMissing,missingIslandLinks,chosen.size());
    }
    const size_t islandRoads = chosen.size();

    if (selection[0]) {
        // A selection needs complete caps inside the paste footprint.
        for (const auto& c : available) {
            if (!room()) break;
            add({c});
        }
    } else {
        // The grade planner reserved these corridors before the general
        // cliffs were drawn. Use them first if the finished native surface
        // still supports the entire route and both entrances.
        std::vector<Corridor> reserved;
        int entrances = 0;
        for (const auto& guide : highwayGuides_) {
            const auto source = std::find_if(available.begin(),available.end(),[&](const Corridor& c) {
                return c.grade < 0 && c.alongX == guide.alongX && c.line == guide.line && c.first <= guide.first && c.last >= guide.last
                    && (!guide.openFirst || c.openFirst) && (!guide.openLast || c.openLast);
            });
            if (source == available.end()) {
                DiagLog("HIGHWAY-RESERVATION unavailable axis=%c line=%d span=%d..%d",
                    guide.alongX ? 'X' : 'Y',guide.line,guide.first,guide.last);
                break;
            }
            auto leg = *source;
            if (!guide.openFirst) leg.first = guide.first;
            if (!guide.openLast) leg.last = guide.last;
            leg.openFirst = guide.openFirst;
            leg.openLast = guide.openLast;
            if (!keepCrossings(leg)) break;
            entrances += leg.openFirst+leg.openLast;
            reserved.push_back(std::move(leg));
        }
        // Compare complete alignments before spending any road quota. A long
        // crossing of the interior can earn a turn, a ramp or a native bridge.
        struct Alignment {
            std::vector<Corridor> legs;
            int rank;
            bool core;
        };
        std::vector<Alignment> alignments;
        const auto offer = [&](std::vector<Corridor> legs) {
            int length = 1-static_cast<int>(legs.size()), depth = 0, features = 0, slopes = 0;
            std::vector<XY> crossings;
            for (auto& c : legs) {
                length += c.Size();
                depth = (std::max)(depth, coverage.Depth(c));
                c.grades = 0;
                for (int station = c.first; station <= c.last; ++station)
                    c.grades += corridorSurface(c, OnLine(c.alongX, station, c.line)).slope != 0;
                slopes += c.grades;
                features += (std::min)(8,c.grades)*55;
                for (int id : c.bridges) {
                    const auto& b = bridges[id];
                    const auto at = OnLine(b.alongX,(b.first+b.last)/2,b.line);
                    if (std::any_of(crossings.begin(),crossings.end(),[&](XY other) {
                        return std::abs(at.first-other.first) < 14 && std::abs(at.second-other.second) < 14;
                    })) return;
                    crossings.push_back(at);
                    features += bridgeRoadRank(id);
                }
                const bool gradedGuide = c.grades >= 4
                    && std::any_of(highwayGuides_.begin(),highwayGuides_.end(),[&](const HighwayGuide& guide) {
                        return guide.alongX == c.alongX && guide.line == c.line && guide.first >= c.first-2 && guide.last <= c.last+2;
                    });
                if (gradedGuide) features += 220;
            }
            const int turns = static_cast<int>(legs.size())-1;
            const int span = HighwayEndpointSpan(legs);
            if (depth < coverage.interior || length < (std::max)(minimum, turns*CellsPerBend-2)
                || span < 2*coverage.interior || length > span+2*coverage.interior) return;
            const bool core = needsCore && (!needsCliff || slopes >= 4) && coverage.SmallerSide(legs) >= .30;
            alignments.push_back({std::move(legs),length*7+span*8+depth*15+features-turns*60,core});
        };
        std::array<std::vector<const Corridor*>,2> approaches;
        for (const auto& c : available) {
            if (c.openFirst && c.openLast) offer({c});
            if (c.openFirst || c.openLast) approaches[c.alongX].push_back(&c);
        }
        const auto edgeLegs = [&](const Corridor& across, const Corridor& edge, const auto& use) {
            for (bool keepFirst : {true,false}) {
                if (!(keepFirst ? edge.openFirst : edge.openLast)) continue;
                auto leg = edge;
                if (trim(leg,across,keepFirst)) use(leg);
            }
        };
        if (quota >= 2 || needsCore) for (const auto* x : approaches[1]) for (const auto* y : approaches[0]) {
            edgeLegs(*x,*y,[&](const Corridor& b) {
                edgeLegs(b,*x,[&](const Corridor& a) { offer({a,b}); });
            });
        }
        if (quota >= 3 || needsCore) for (const auto& middle : available) {
            if (!needsCore && middle.bridges.empty() && middle.grades < 4) continue;
            std::vector<Corridor> edges;
            for (const auto* a : approaches[!middle.alongX]) {
                edgeLegs(middle,*a,[&](const Corridor& c) { edges.push_back(c); });
                if (edges.size() >= 12) break;
            }
            for (const auto& a : edges) for (const auto& b : edges) {
                if (a.line >= b.line) continue;
                auto central = middle;
                if (trim(central,a,false) && trim(central,b,true)) offer({a,central,b});
            }
        }
        std::stable_sort(alignments.begin(),alignments.end(),[](const Alignment& a,const Alignment& b) {
            return std::tie(a.core,a.rank) > std::tie(b.core,b.rank);
        });
        for (const auto& route : alignments) {
            if (!route.core || add(route.legs, true)) break;
        }
        if (chosen.empty() && needsCore && entrances == 2 && reserved.size() == highwayGuides_.size()
            && coverage.SmallerSide(reserved) >= .30 && add(reserved, true))
            DiagLog("HIGHWAY-RESERVATION balanced legs=%zu",reserved.size());
        // Optional bridge corridors still use the normal density quota
        // after the route that divides the map has had first choice.
        if (chosen.empty()) for (const auto& route : alignments) {
            if (std::any_of(route.legs.begin(), route.legs.end(), elevatedCrossing) && add(route.legs)) break;
        }
        if (chosen.empty() && entrances == 2 && reserved.size() == highwayGuides_.size()) {
            const bool accepted = add(reserved);
            DiagLog("HIGHWAY-RESERVATION legs=%zu accepted=%d",reserved.size(),accepted);
        }
        for (const auto& route : alignments) {
            if (!room()) break;
            add(route.legs);
        }

        // Connect real entrances or bridge crossings to the chosen network
        // with junctions. A local branch needs no artificial bend allowance.
        for (const auto& c : available) {
            if (!room() || chosen.empty()) break;
            if (c.openFirst == c.openLast) continue;
            const auto existing = chosen;
            for (const auto& other : existing) {
                auto branch = c;
                if (trim(branch,other,branch.openFirst) && (branch.Size() >= minimum || !branch.bridges.empty())
                    && add({branch})) break;
            }
        }
        for (const auto& c : available) {
            if (!room() || chosen.size() < 2) break;
            if (c.bridges.empty() || c.openFirst || c.openLast) continue;
            const auto existing = chosen;
            bool connected = false;
            for (const auto& first : existing) {
                for (const auto& last : existing) {
                    if (first.line >= last.line) continue;
                    auto connector = c;
                    if (!trim(connector,first,false) || !trim(connector,last,true) || connector.bridges.empty()) continue;
                    if (add({connector})) { connected = true; break; }
                }
                if (connected) break;
            }
        }

        // Local island roads may use both native end caps. They still need
        // complete flat approaches and may only cross to a permitted island.
        for (const auto& c : available) {
            if (!room()) break;
            const int cappedMinimum = localTermini && !c.bridges.empty() ? 13 : minimum;
            if ((c.openFirst && c.openLast) || c.Size() < cappedMinimum || c.grade >= 0) continue;
            if (!localTermini && (c.openFirst == c.openLast || coverage.Depth(c) < coverage.interior)) continue;
            if (!localTermini && std::any_of(c.bridges.begin(),c.bridges.end(),[&](int id) {
                return bridges[id].elevated && !bridges[id].water;
            })) continue;
            if (!chosen.empty() && c.bridges.empty() && c.grades < 4) continue;
            if ((!c.openFirst && HighwayEndFacesRamp(scene,c.alongX,c.line,c.first,-1))
                || (!c.openLast && HighwayEndFacesRamp(scene,c.alongX,c.line,c.last,1))) continue;
            if (add({c})) break;
        }
    }
    if (chosen.empty()) return;

    // A rejected optional road must leave the proved island links intact.
    for (int attempt = 0; attempt < 3 && chosen.size() > islandRoads; ++attempt) {
        int failed = -1;
        const auto draft = stage(failed);
        if (draft &&
            (!islandDraft || missingLinks(WheelNetwork(draft->terrain,OccupiedLandCells(draft->terrain))) <= missingIslandLinks)) {
            commit(*draft);
            return;
        }
        if (failed < 0) chosen.pop_back();
        else {
            const auto route = std::find_if(chosen.begin(), chosen.end(), [&](const Corridor& c) {
                return std::find(c.bridges.begin(), c.bridges.end(), failed) != c.bridges.end();
            });
            if (route == chosen.end() || static_cast<size_t>(route-chosen.begin()) < islandRoads) break;
            chosen.erase(route);
        }
        // Removing one arm can leave an interior cap at its original junction.
        // Drop those dependent branches if they no longer meet the network.
        if (!localTermini)
            chosen.erase(std::remove_if(chosen.begin(), chosen.end(), [](const Corridor& c) {
                return !c.openFirst && !c.openLast && c.bridges.empty() && c.grades < 4;
            }), chosen.end());
    }
    if (islandDraft) {
        chosen.resize(islandRoads);
        junctions(chosen,nodes);
        commit(*islandDraft);
        return;
    }
    DiagLog("HIGHWAYS density=%d quota=%d corridors=0 surveyed=%zu crossings=%zu",
        density, quota, available.size(), jumps.size());
}

void RandomMapGenerator::JoinHighwayApproaches()
{
    // Join the paved routes after their bridgeheads are fixed, while
    // later bridges and decoration can still use the finished network.
    if (!config_.highwayDensity || pavedRoadEndsIndex_ < 0 || config_.editorSelection[0]) return;
    auto scene = CaptureTerrainConnections();
    struct Cap { bool alongX; int line, station, direction, level, tile; };
    std::vector<Cap> caps;
    for (const auto& entry : scene.cells) {
        const auto& cell = entry.second;
        if (cell.sub || !InSet(cell.tile,pavedRoadEndsIndex_,4)) continue;
        const auto& piece = Pieces[21+cell.tile-pavedRoadEndsIndex_];
        const auto& port = piece.road.front();
        const bool alongX = port.direction == East || port.direction == West;
        const auto center = XY{entry.first.first+piece.centerX,entry.first.second+piece.centerY};
        caps.push_back({alongX,alongX ? center.second : center.first,alongX ? center.first : center.second,
            port.direction == West || port.direction == North ? 1 : -1,cell.level,cell.tile});
    }
    const auto center = [](const Cap& cap) { return OnLine(cap.alongX,cap.station,cap.line); };
    const auto live = [&](const Cap& cap) { return scene.cells.at(center(cap)).tile == cap.tile; };
    const auto gap = [](XY a, XY b) { return std::abs(a.first-b.first)+std::abs(a.second-b.second); };
    constexpr int JoinReach = 16;

    const auto joinPaving = [&](Snapshot& connected, const RoadEdits& paving) {
        for (const auto& edit : paving) {
            const auto at = edit.first;
            if (edit.second.ramp && IsStartClearArea(at.first,at.second)) return false;
            connected.cells.at(at) = edit.second;
        }
        std::vector<std::pair<size_t,XY>> moves;
        const auto occupied = OccupiedLandCells(connected);
        for (size_t i = 0; i < startingPoints_.size(); ++i) {
            const auto& start = startingPoints_[i];
            const XY before{start.coords.X,start.coords.Y};
            if (HasClearStartingFootprint(connected,occupied,start.coords)) continue;
            if (startAreaMask_.empty() || i >= startingAreas_.size()) return false;

            // The full base is already reserved and flat. A road can cross
            // its edge if the building apron fits nearby in the same base.
            // Resources and exported waypoints use the resulting anchor.
            const int level = scene.cells.at(before).level;
            int bestDistance = JoinReach;
            XY best{};
            for (const auto at : startingAreas_[i]) {
                const int distance = gap(before,at);
                if (distance > kStartClearSize || distance >= bestDistance) continue;
                const CellStruct point{static_cast<int16_t>(at.first),static_cast<int16_t>(at.second)};
                if (connected.cells.at(at).level != level
                    || !HasClearStartingFootprint(connected,occupied,point,nullptr,static_cast<int>(i+1))) continue;
                bestDistance = distance;
                best = at;
            }
            if (bestDistance == JoinReach) {
                DiagLog("HIGHWAY-MERGE no clear apron near player=%d at=%d,%d",start.index,before.first,before.second);
                return false;
            }
            moves.emplace_back(i,best);
        }
        const auto proof = Check(connected);
        if (proof.HardErrors() || !HighwaySpacingIssue(connected).code.empty()
            || !PreservesLandAccess(scene,connected) || !WaterLandformsIntact(connected)) return false;
        ApplyTerrainConnectionChanges(connected);
        for (const auto& move : moves) {
            auto& start = startingPoints_[move.first];
            start.coords = {static_cast<int16_t>(move.second.first),static_cast<int16_t>(move.second.second)};
            waypoints_[start.index] = start.coords;
            DiagLog("HIGHWAY-MERGE moved start player=%d xyz=%d,%d,%d",start.index,
                move.second.first,move.second.second,connected.cells.at(move.second).level);
        }
        for (const auto& edit : paving) WorkAt(edit.first.first,edit.first.second).Byte(69) = 1;
        return true;
    };

    struct EndLink { size_t first, last; int length; };
    std::vector<EndLink> links;
    for (size_t i = 0; i < caps.size(); ++i) for (size_t j = i+1; j < caps.size(); ++j) {
        const int length = gap(center(caps[i]),center(caps[j]));
        if (length > JoinReach || !AllowsIslandCrossing(center(caps[i]),center(caps[j]))) continue;
        links.push_back({i,j,length});
    }
    std::stable_sort(links.begin(),links.end(),[](const EndLink& a, const EndLink& b) { return a.length < b.length; });
    const auto runs = links.empty() ? std::vector<HighwayRun>{} : HighwayCenterlineRuns(scene);
    const auto armLength = [&](const Cap& cap) {
        for (const auto& run : runs)
            if (run.alongX == cap.alongX && run.line == cap.line && run.first <= cap.station && cap.station <= run.last)
                return cap.direction > 0 ? cap.station-run.first : run.last-cap.station;
        return 0;
    };
    const auto shore = links.empty() ? std::vector<int8_t>{} : HighwayShoreLevels(scene,size_.workSide);
    const auto fitLink = [&](const Cap& first, const Cap& last, const std::vector<XY>& route) {
        if (route.size() > 2 && gap(route.front(),route.back())+armLength(first)+armLength(last)
            < static_cast<int>(route.size()-2)*CellsPerBend) return false;
        const auto isCapCell = [](const Cap& cap, XY p, const Cell& cell) {
            const int station = cap.alongX ? p.first : p.second, lane = cap.alongX ? p.second : p.first;
            return cell.tile == cap.tile && station == cap.station && std::abs(lane-cap.line) <= 1;
        };
        const auto ground = [&](XY at) -> RoadSurface {
            const auto found = scene.cells.find(at);
            if (found == scene.cells.end()) return {};
            const auto& cell = found->second;
            if (cell.overlay >= 0 || cell.ramp > 4 || scene.shapes.count(cell.tile)) return {};
            if (isCapCell(first,at,cell) || isCapCell(last,at,cell)) return {cell.level,0};
            const auto* frame = TileCellAttrAt(cell.tile,cell.sub);
            if ((cell.locked && !IsStartClearArea(at.first,at.second)) || !frame || !frame->hasFrame
                || frame->rampType > 4 || scene.roadShapes.count(cell.tile)
                || IsPrimaryIslandReliefReserved(at.first,at.second)
                || (scene.terrainObjects && scene.terrainObjects->count(at))
                || !(scene.wheelLandMask & (1u << LandTypeFromTerrainType(frame->terrainType)))
                || HighwayNeedsShoreSetback(cell.level,shore[at.first+size_.workSide*at.second])) return {};
            return {cell.level,frame->rampType};
        };
        RoadEdits paving;
        for (size_t n = 1; n+1 < route.size(); ++n) {
            const auto at = route[n];
            const auto floor = ground(at);
            if (!floor.Flat()) return false;
            const auto a = route[n-1], b = route[n+1];
            const auto& piece = Pieces[HighwayBendSlot(a.first > at.first || b.first > at.first,
                a.second > at.second || b.second > at.second)];
            const XY origin{at.first-piece.centerX,at.second-piece.centerY};
            const int tile = pavedRoadsIndex_+piece.slot;
            const auto art = scene.roadShapes.find(tile);
            if (art == scene.roadShapes.end()) return false;
            for (const auto& f : art->second.frames) {
                const auto cell = ground({origin.first+f.x,origin.second+f.y});
                if (!cell.Flat() || cell.level != floor.level) return false;
            }
            if (!StampHighwayImage(scene,paving,tile,origin,floor.level,false)) return false;
        }
        // A native turn owns all three lanes at each of its ports. Rows
        // fully inside its footprint are already paved by the turn image.
        for (size_t n = 1; n < route.size(); ++n) {
            const auto a = route[n-1], b = route[n];
            const bool alongX = a.second == b.second;
            const int start = alongX ? a.first : a.second, end = alongX ? b.first : b.second;
            const int line = alongX ? a.second : a.first, step = end > start ? 1 : -1;
            RoadSurface previous;
            for (int station = start; station != end+step; station += step) {
                const auto row = HighwayRow(alongX,line,station,ground);
                if (!row.Follows(previous,step)) return false;
                previous = row;
                int filled = 0;
                for (int lane = -1; lane <= 1; ++lane) filled += paving.count(OnLine(alongX,station,line+lane)) != 0;
                if (filled == HighwayWidth) continue;
                const int tile = row.slope ? pavedRoadSlopesIndex_+row.slope-1 : pavedRoadsIndex_+!alongX;
                if (filled || !StampHighwayImage(scene,paving,tile,OnLine(alongX,station,line-1),row.level,false)) return false;
            }
        }
        // The exact image footprints settle the short joint. Compare the
        // final scene as well so it cannot damage an existing bridge or lane.
        auto connected = scene;
        if (!joinPaving(connected,paving)) return false;
        scene = std::move(connected);
        const auto a = route.front(), b = route.back();
        DiagLog("HIGHWAY-LINK from=%d,%d to=%d,%d bends=%zu cells=%zu",a.first,a.second,b.first,b.second,route.size()-2,paving.size());
        return true;
    };
    const auto projectsForward = [](const Cap& cap, XY at) {
        return ((cap.alongX ? at.first : at.second)-cap.station)*cap.direction > 0;
    };
    for (const auto& link : links) {
        const auto& first = caps[link.first];
        const auto& last = caps[link.last];
        if (!live(first) || !live(last)) continue;
        const auto a = center(first), b = center(last);
        if (first.alongX != last.alongX) {
            const XY bend = first.alongX ? XY{last.line,first.line} : XY{first.line,last.line};
            if (projectsForward(first,bend) && projectsForward(last,bend)) fitLink(first,last,{a,bend,b});
            continue;
        }
        if (first.direction == last.direction || !projectsForward(first,b)) continue;
        if (first.line == last.line) {
            fitLink(first,last,{a,b});
            continue;
        }
        const int span = std::abs(last.station-first.station);
        // A dogleg may fit a few rows to either side of the midpoint.
        // Test the saved native footprints rather than beveling the art.
        for (int shift = 0; shift < span-1; ++shift) {
            const int fromFirst = span/2+(shift%2 ? (shift+1)/2 : -shift/2);
            if (fromFirst <= 0 || fromFirst >= span) continue;
            const int station = first.station+first.direction*fromFirst;
            if (fitLink(first,last,{a,OnLine(first.alongX,station,first.line),
                OnLine(first.alongX,station,last.line),b})) break;
        }
    }

    // Also feed a cap into a nearby through road. The straight approach
    // may reserve a native four-level descent before paving the tee.
    for (const auto& cap : caps) {
        const auto pos = [&](int step, int lane = 0) { return OnLine(cap.alongX,cap.station+step*cap.direction,cap.line+lane); };
        if (scene.cells.at(pos(0)).tile != cap.tile) continue;
        const int straight = pavedRoadsIndex_+!cap.alongX;
        const int cross = pavedRoadsIndex_+cap.alongX;
        const int tee = cap.alongX ? (cap.direction > 0 ? 6 : 8) : (cap.direction > 0 ? 7 : 5);
        const CellStruct downhill{static_cast<int16_t>(cap.alongX ? cap.direction : 0),
            static_cast<int16_t>(cap.alongX ? 0 : cap.direction)};
        const auto join = [&](int distance, int level, int back) {
            DiagLog("HIGHWAY-MERGE evaluate cap=%d,%d distance=%d drop=%d back=%d",pos(0).first,pos(0).second,
                distance,cap.level-level,back);
            auto terrain = scene;
            // Shift the start of a descent along the last straight rows if
            // the original end sits too far into the native cliff footprint.
            if (back > 0) {
                RoadEdits end;
                if (!StampHighwayImage(terrain,end,cap.tile,pos(-back,-1),cap.level,false)) return false;
                for (const auto& edit : end) terrain.cells.at(edit.first) = edit.second;
                for (int row = 1-back; row <= 0; ++row) for (int lane = -1; lane <= 1; ++lane) {
                    auto& cell = terrain.cells.at(pos(row,lane));
                    if (cell.level != cap.level || cell.ramp || cell.overlay >= 0
                        || (cell.tile != straight && cell.tile != cap.tile)) return false;
                    cell.tile = 0;
                    cell.sub = 0;
                    cell.locked = false;
                }
            }
            if (cap.level != level) {
                const int landingRows = (std::min)(3,distance+back-6);
                Snapshot graded;
                if (cap.level != level+4 || landingRows < 0
                    || !StageHighwayDescent(terrain,pos(-back),downhill,landingRows,graded)) {
                    DiagLog("HIGHWAY-MERGE approach unavailable");
                    return false;
                }
                terrain = std::move(graded);
            }
            const auto shore = HighwayShoreLevels(terrain,size_.workSide);
            const auto ground = [&](XY at) -> RoadSurface {
                const auto cell = terrain.cells.find(at);
                if (cell == terrain.cells.end() || cell->second.overlay >= 0 || cell->second.ramp > 4
                    || terrain.shapes.count(cell->second.tile) || terrain.roadShapes.count(cell->second.tile)
                    || (terrain.terrainObjects && terrain.terrainObjects->count(at))
                    || HighwayNeedsShoreSetback(cell->second.level,shore[at.first+size_.workSide*at.second])) return {};
                const auto* liveCell = GetCellAt(at.first,at.second);
                const auto* frame = TileCellAttrAt(cell->second.tile,cell->second.sub);
                if (!liveCell || (liveCell->AltFlags & AltCellFlags_ContainsBuilding) || !frame || !frame->hasFrame
                    || !(terrain.wheelLandMask & (1u << LandTypeFromTerrainType(frame->terrainType)))) return {};
                return {cell->second.level,cell->second.ramp};
            };
            RoadEdits paving;
            const int start = (std::min)(0,-back);
            if (!StampHighwayImage(terrain,paving,straight,pos(start,-1),cap.level,false)) return false;
            RoadSurface previous{cap.level,0};
            for (int step = start+1; step <= distance-2; ++step) {
                const int station = cap.station+step*cap.direction;
                const auto row = HighwayRow(cap.alongX,cap.line,station,ground);
                if (!row.Follows(previous,cap.direction)) {
                    DiagLog("HIGHWAY-MERGE tread discontinuity station=%d level=%d ramp=%d",station,row.level,row.slope);
                    return false;
                }
                const int tile = row.slope ? pavedRoadSlopesIndex_+row.slope-1 : straight;
                if (!StampHighwayImage(terrain,paving,tile,pos(step,-1),row.level,false)) return false;
                previous = row;
            }
            const auto target = pos(distance);
            if (!RoadSurface{level,0}.Follows(previous,cap.direction)
                || !StampHighwayImage(terrain,paving,pavedRoadsIndex_+tee,{target.first-1,target.second-1},level,false)) return false;
            if (!joinPaving(terrain,paving)) return false;
            scene = std::move(terrain);
            DiagLog("HIGHWAY-MERGE cap=%d,%d junction=%d,%d drop=%d",pos(0).first,pos(0).second,
                target.first,target.second,cap.level-level);
            return true;
        };
        for (int distance = 3; distance <= 14; ++distance) {
            const auto target = scene.cells.find(pos(distance));
            if (target == scene.cells.end()) break;
            if (target->second.tile != cross || !AllowsIslandCrossing(pos(0),target->first)) continue;
            const int level = target->second.level;
            bool flatJunction = true;
            for (int row = -1; row <= 1; ++row) for (int lane = -1; lane <= 1; ++lane) {
                const auto cell = scene.cells.find(pos(distance+row,lane));
                flatJunction &= cell != scene.cells.end() && cell->second.tile == cross && cell->second.level == level;
            }
            // A three-lane road appears first at its shoulder. Only the
            // middle row has room for every frame of the native junction.
            if (!flatJunction) continue;
            for (const int back : {0,-1,1,2,3}) {
                if (back && cap.level != level+4) break;
                const auto crest = scene.cells.find(pos(-back));
                if (crest == scene.cells.end() || crest->second.level != cap.level || crest->second.ramp
                    || (back > 0 && crest->second.tile != straight)) continue;
                if (join(distance,level,back)) break;
            }
            break;
        }
    }
}

void RandomMapGenerator::JoinHighwayTrails()
{
    if (config_.highwayDensity <= 0 || config_.roadDensity <= 0 || pavedRoadsIndex_ < 0 || dirtRoadStraightIndex_ < 0) return;
    using MapGenRoads::DX;
    using MapGenRoads::DY;
    const auto scene = CaptureTerrainConnections();
    struct TrailEnd {
        XY mate;
        int direction, level;
        std::vector<XY> cap;
    };
    std::vector<TrailEnd> ends;
    std::set<std::tuple<int,int,int>> seen;
    for (const auto& e : scene.cells) {
        const auto& cell = e.second;
        if (!InSet(cell.tile, dirtRoadStraightIndex_, 66)) continue;
        const auto art = scene.roadShapes.find(cell.tile);
        if (art == scene.roadShapes.end() || art->second.ports.size() != 1) continue;
        const auto& shape = art->second;
        const auto frame = std::find_if(shape.frames.begin(), shape.frames.end(),
            [&](const Frame& f) { return f.sub == cell.sub; });
        if (frame == shape.frames.end()) continue;
        const int x = e.first.first-frame->x, y = e.first.second-frame->y;
        if (!seen.emplace(x, y, cell.tile).second) continue;
        const auto& port = shape.ports.front();
        TrailEnd end{{x+port.x+DX[port.dir], y+port.y+DY[port.dir]},
            (port.dir+4)%8, cell.level-frame->z+port.datum, {}};
        const auto neighbour = scene.cells.find(end.mate);
        if (neighbour == scene.cells.end() || !IsDirtRoadTile(GetCellAt(end.mate.first, end.mate.second))) continue;
        for (const auto& f : shape.frames) {
            const XY at{x+f.x, y+f.y};
            const auto old = scene.cells.find(at);
            if (old == scene.cells.end() || old->second.tile != cell.tile
                || old->second.sub != f.sub || old->second.ramp || old->second.overlay >= 0
                || protectedLandRouteCells_.count(at)) break;
            end.cap.push_back(at);
        }
        if (end.cap.size() == shape.frames.size()) ends.push_back(std::move(end));
    }
    if (ends.empty()) return;

    struct Connection {
        int rank, level;
        const Piece* piece;
        XY anchor;
        std::array<int,2> ends;
    };
    std::vector<Connection> connections;
    for (const auto& e : scene.cells) {
        const auto& main = e.second;
        if (main.sub || !InSet(main.tile, pavedRoadsIndex_, 2)) continue;
        const bool alongX = main.tile == pavedRoadsIndex_;
        const XY center{e.first.first+(alongX ? 0 : 1), e.first.second+(alongX ? 1 : 0)};
        for (int slot = alongX ? 15 : 18; slot < (alongX ? 18 : 21); ++slot) {
            const auto& piece = Pieces[slot];
            const auto found = scene.roadShapes.find(pavedRoadsIndex_+slot);
            if (found == scene.roadShapes.end()) continue;
            const XY anchor{center.first-piece.centerX, center.second-piece.centerY};
            Connection candidate{0,main.level,&piece,anchor,{-1,-1}};
            for (int i = 0; i < piece.trailCount; ++i) {
                const auto& port = piece.trail[i];
                const int x = anchor.first+port.x+DX[port.direction];
                const int y = anchor.second+port.y+DY[port.direction];
                int best = 21;
                for (size_t j = 0; j < ends.size(); ++j) {
                    const auto& end = ends[j];
                    const int dx = end.mate.first-x, dy = end.mate.second-y;
                    const int length = (std::max)(std::abs(dx),std::abs(dy));
                    if (end.level != main.level || length < 1 || length >= best || candidate.ends[0] == static_cast<int>(j)
                        || dx*DX[port.direction]+dy*DY[port.direction] < 0
                        || dx*DX[end.direction]+dy*DY[end.direction] > 4) continue;
                    best = length;
                    candidate.ends[i] = static_cast<int>(j);
                }
                candidate.rank += best;
            }
            if (candidate.ends[piece.trailCount-1] < 0 || candidate.ends[0] < 0) continue;
            const auto& shape = found->second;
            const bool space = std::all_of(shape.frames.begin(), shape.frames.end(), [&](const Frame& f) {
                const XY at{anchor.first+f.x, anchor.second+f.y};
                const auto old = scene.cells.find(at);
                if (old == scene.cells.end() || old->second.level != main.level || old->second.ramp || old->second.overlay >= 0) return false;
                if (f.terrain == 11) return old->second.tile == main.tile;
                return !old->second.locked && !scene.shapes.count(old->second.tile);
            });
            if (space) connections.push_back(candidate);
        }
    }
    std::sort(connections.begin(), connections.end(), [](const Connection& a, const Connection& b) {
        return a.rank != b.rank ? a.rank < b.rank : a.piece->trailCount > b.piece->trailCount;
    });
    const auto point = [](XY p) { return CellStruct{static_cast<int16_t>(p.first), static_cast<int16_t>(p.second)}; };
    const auto approved = Check(scene);
    int attempts = 0;
    for (const auto& c : connections) {
        if (attempts++ >= 8) break;
        TrailJournal journal;
        const auto objects = terrainObjects_;
        const auto change = [&](XY at, int tile, int sub, bool keep) {
            auto* cell = GetCellAt(at.first, at.second);
            auto& mark = WorkAt(at.first, at.second).Byte(69);
            journal.emplace(at, TrailCellBackup{*cell, mark});
            cell->IsoTileTypeIndex = tile;
            cell->Height = static_cast<uint8_t>(sub);
            mark = static_cast<uint8_t>(keep);
        };
        const auto& shape = scene.roadShapes.at(pavedRoadsIndex_+c.piece->slot);
        for (const auto& f : shape.frames) change({c.anchor.first+f.x, c.anchor.second+f.y}, shape.tile, f.sub, true);
        bool joined = true;
        for (int i = 0; joined && i < c.piece->trailCount; ++i) {
            const auto& end = ends[c.ends[i]];
            const auto& port = c.piece->trail[i];
            const XY from{c.anchor.first+port.x+DX[port.direction], c.anchor.second+port.y+DY[port.direction]};
            for (const auto& at : end.cap) change(at, 0, 0, false);
            joined = BuildDirtTrail(point(from), point(end.mate), {-1,-1}, port.direction, c.level,
                end.direction, end.level, &journal);
        }
        if (joined && std::all_of(journal.begin(), journal.end(), [&](const auto& e) {
            return InHighwaySelection(config_.editorSelection, e.first);
        }) && NoNewHardIssues(approved, AuditTerrainConnections())) {
            for (const auto& e : journal)
                if (IsDirtRoadTile(GetCellAt(e.first.first, e.first.second))) protectedLandRouteCells_.insert(e.first);
            for (const auto& f : shape.frames) protectedLandRouteCells_.emplace(c.anchor.first+f.x, c.anchor.second+f.y);
            DiagLog("HIGHWAY-TRAIL at=%d,%d slot=%d connected=%d cells=%zu",
                c.anchor.first, c.anchor.second, c.piece->slot, c.piece->trailCount, journal.size());
            return;
        }
        for (const auto& entry : journal) {
            *GetCellAt(entry.first.first, entry.first.second) = entry.second.cell;
            WorkAt(entry.first.first, entry.first.second).Byte(69) = entry.second.protection;
        }
        terrainObjects_ = objects;
    }
}
