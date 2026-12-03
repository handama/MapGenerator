#include "pch.h"
#include "MapGen.h"
#include "MapGenDryCliffPath.h"
#include "MapGenHighwayGeometry.h"
#include "MapGenShorePath.h"
#include "MapGenTiming.h"
#include "MapGenWoodBridges.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <queue>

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
            return SmallerSide(std::move(points));
        }

        double SmallerSide(std::vector<XY> points) const
        {
            if (points.size() < 2) return 0;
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

    bool HighwayEndFacesCliff(const Snapshot& scene, bool alongX, int line, int station, int direction)
    {
        int blocked = 0;
        for (int lane = -1; lane <= 1; ++lane) {
            const auto cell = scene.cells.find(OnLine(alongX,station+direction,line+lane));
            if (cell == scene.cells.end()) continue;
            const auto art = scene.shapes.find(cell->second.tile);
            if (art != scene.shapes.end() && (art->second.kind == Kind::Cliff || art->second.kind == Kind::WaterCliff))
                blocked += lane == 0 ? 2 : 1;
        }
        return blocked >= 2;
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

    template<class AllowsCell>
    bool StagePavedLowDeck(Snapshot& scene, XY origin, bool alongX, int length, const AllowsCell& allowsCell)
    {
        const int first = alongX ? origin.first : origin.second;
        for (int row = 0; row <= length; ++row) for (int lane = 0; lane < 3; ++lane) {
            const XY at{origin.first + (alongX ? row : lane), origin.second + (alongX ? lane : row)};
            auto found = scene.cells.find(at);
            if (found == scene.cells.end() || found->second.overlay >= 0 || !allowsCell(at, found->second)) return false;
            auto& cell = found->second;
            cell.overlay = MapGenBridgeTiles::LowOverlay(alongX, first, row, length, true);
            cell.overlayData = lane;
            cell.locked = true;
        }
        return true;
    }

    struct LakeRelay
    {
        int length;
        RoadEdits cells;
        std::set<XY> collar;
        int first = 0, last = 0;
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

    void ReserveRelayCollar(LakeRelay& relay, bool alongX)
    {
        for (auto& edit : relay.cells) {
            edit.second.builtIsland = true;
            const int station = alongX ? edit.first.first : edit.first.second;
            relay.first = (std::min)(relay.first,station);
            relay.last = (std::max)(relay.last,station);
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
            const int bend = length < 11 ? 3 : 5;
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
            } else if (length > 8) {
                // The short return has one or two more stations of flat
                // wall before the wet elbow. These intermediate spans
                // give a long chain another genuine crest length without
                // adding a span simply to break repetition.
                sides.push_back({7,-4,length == 9 ? backSingle : backPair});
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
        ReserveRelayCollar(relay,alongX);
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
        ReserveRelayCollar(relay,alongX);
        return relay;
    }

    template<typename Refine>
    void ProveRelayContour(LakeRelay& relay, const Snapshot& world, bool alongX, const Refine& refine)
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
                DiagLog("HIGHWAY-RELAY recipe length=%d rejected contour=%d,%d run=%.1f corners=%d",
                    relay.length,runs.front().at.first,runs.front().at.second,runs.front().length,runs.front().repeatedCorners);
            relay = {};
            return;
        }
        relay.cells.clear();
        relay.collar.clear();
        for (const auto& cell : scene.cells)
            if (cell.second.tile != water || cell.second.level != 0) relay.cells.insert(cell);
        ReserveRelayCollar(relay,alongX);
    }

    template<class WaterRoom, class Hash, class Distinct>
    LakeRelay GrowLakeRelayContour(const Snapshot& scene, const LakeRelay& layout, bool alongX,
                                   XY origin, const WaterRoom& waterRoom, const Hash& hash, const Distinct& distinct)
    {
        const int water = WaterFillTile(scene);
        if (water < 0) return {};
        using MapGenShorePath::DX;
        using MapGenShorePath::DY;
        using MapGenShorePath::Point;
        const auto station = [=](XY at) { return alongX ? at.first : at.second; };
        const auto lane = [=](XY at) { return alongX ? at.second : at.first; };
        const auto clearsWater = [&](XY at) {
            for (int y = -1; y <= 1; ++y) for (int x = -1; x <= 1; ++x)
                if (!waterRoom({origin.first+at.first+x,origin.second+at.second+y})) return false;
            return true;
        };
        const auto isDeck = [&](XY at) {
            return std::abs(lane(at)) <= 1 && (station(at) <= 1 || station(at) >= layout.length);
        };

        RoadEdits fixed;
        std::map<XY,int> heads;
        std::set<std::tuple<int,int,int>> walls;
        for (const auto& [at,cell] : layout.cells) {
            if (cell.ramp) return {};
            const auto art = scene.shapes.find(cell.tile);
            if (scene.roadShapes.count(cell.tile)) fixed.emplace(at,cell);
            if (art == scene.shapes.end() || art->second.ports.size() != 2) continue;
            const auto& shape = art->second;
            if (shape.kind == Kind::HighBridge || shape.kind == Kind::Cliff || shape.kind == Kind::WaterCliff) {
                const auto frame = std::find_if(shape.frames.begin(),shape.frames.end(),
                    [&](const Frame& part) { return part.sub == cell.sub; });
                if (frame == shape.frames.end()) return {};
                const XY anchor{at.first-frame->x,at.second-frame->y};
                if (shape.kind == Kind::HighBridge) {
                    heads.emplace(anchor,cell.tile);
                    fixed.emplace(at,cell);
                } else walls.emplace(anchor.first,anchor.second,cell.tile);
            }
        }
        if (heads.size() != 2) return {};
        std::array<std::array<MicroCliffEnd,2>,2> terminals{};
        size_t end = 0;
        for (const auto& [at,tile] : heads) {
            const auto& ports = scene.shapes.at(tile).ports;
            if (ports.size() != 2) return {};
            auto& pair = terminals[end++];
            for (size_t i = 0; i < pair.size(); ++i) {
                const auto& p = ports[i];
                pair[i] = {at.first+p.x,at.second+p.y,p.dir,p.side};
            }
            if (lane({pair[0].x,pair[0].y}) > lane({pair[1].x,pair[1].y})) std::swap(pair[0],pair[1]);
        }
        std::vector<int> slots;
        for (const auto& [tile,shape] : scene.shapes) {
            if (shape.ports.size() != 2 || shape.slot < 1) continue;
            if ((shape.kind == Kind::Cliff && shape.slot >= 23 && shape.slot <= 40)
                || (shape.kind == Kind::WaterCliff && shape.slot <= 22)) slots.push_back(tile);
        }
        const auto links = [&](int tile) {
            const auto& p = scene.shapes.at(tile).ports;
            return MicroCliffLink{{{p[0].x,p[0].y,p[0].dir,p[0].side},{p[1].x,p[1].y,p[1].dir,p[1].side}}};
        };
        const auto frames = [&](int tile) -> const std::vector<Frame>& { return scene.shapes.at(tile).frames; };
        const auto vertex = [](MicroCliffEnd p) -> Point { return {p.x+.5*DX[p.dir],p.y+.5*DY[p.dir]}; };
        const auto opposite = [](MicroCliffEnd p) -> MicroCliffEnd {
            return {p.x+DX[p.dir],p.y+DY[p.dir],p.dir^2,p.side};
        };
        std::map<decltype(DryCliffPortKey({})),DryCliffStep> oldEnds;
        for (const auto& [x,y,tile] : walls) {
            const auto ends = links(tile);
            for (int in = 0; in < 2; ++in) {
                auto at = ends.ends[in];
                at.x += x;
                at.y += y;
                oldEnds.emplace(DryCliffPortKey(at),DryCliffStep{tile,in,x,y});
            }
        }
        const auto originalFlank = [&](MicroCliffEnd start,MicroCliffEnd goal) {
            std::vector<DryCliffStep> path;
            auto at = opposite(start);
            while (DryCliffPortKey(at) != DryCliffPortKey(goal)) {
                const auto match = oldEnds.find(DryCliffPortKey(at));
                if (match == oldEnds.end() || path.size() >= walls.size()) return std::vector<DryCliffStep>{};
                const auto& piece = match->second;
                path.push_back(piece);
                auto end = links(piece.slot).ends[piece.in^1];
                end.x += piece.x;
                end.y += piece.y;
                at = opposite(end);
            }
            return path;
        };
        auto draft = Crop(scene,0,0,-1,-1);
        draft.mapWidth = draft.mapHeight = draft.baseLevel = 0;
        draft.terrainObjects.reset();
        draft.foundations.clear();
        draft.bridgeRepairHuts.clear();

        constexpr int Room = 11;
        const auto insideDraft = [&](XY at) {
            return station(at) >= -6 && station(at) <= layout.length + 6 && std::abs(lane(at)) <= Room + 3;
        };
        const auto isCliff = [&](int tile) {
            const auto shape = scene.shapes.find(tile);
            return shape != scene.shapes.end()
                && (shape->second.kind == Kind::Cliff || shape->second.kind == Kind::WaterCliff);
        };
        // The floor, water fill and fixed bridge parts normally contribute
        // no cliff images. If a catalogue does, use the stamped draft.
        const bool outlineOwnsCliffs = !isCliff(0) && std::none_of(fixed.begin(), fixed.end(),
            [&](const auto& entry) { return isCliff(entry.second.tile); });
        std::array<std::vector<Placement>, 2> flankCliffs;
        std::array<bool, 2> completeFlanks{};
        Audit outlineCliffs;
        CliffStyleScorer outlineStyle;
        LakeRelay contour{layout.length,{},{}};
        LakeRelay fallback;
        std::array<std::vector<Point>,2> sides;
        auto images = fixed;
        for (int attempt = 0; attempt < 8; ++attempt) {
            // Each flank has its own peak and extent. The native
            // bridgehead ports fix the ends of both curves.
            std::stable_sort(slots.begin(),slots.end(),[&](int a,int b) {
                return hash(a,attempt) < hash(b,attempt);
            });
            const DryCliffPalette palette(slots,links);
            const int depthLimit = layout.length + 16;
            int budget = 2400;
            // Each flank has a fixed curve and water room for this attempt.
            // Test cells once even when many image footprints cover them.
            constexpr int flankWidth = Room - 1;
            std::array<std::vector<int8_t>, 2> allowed;
            for (auto& flank : allowed) flank.assign((layout.length + 5) * flankWidth, -1);
            std::optional<DryCliffGuide> rightGuide;
            bool leftBlocksRight = false;
            const auto fill = [&] {
                // Whole, disjoint cliff images already have the same native
                // ports as the future draft. Check style before filling the
                // polygon and scanning its water and ground cells.
                if (outlineOwnsCliffs && completeFlanks[0] && completeFlanks[1]) {
                    outlineCliffs.pieces = flankCliffs[0];
                    outlineCliffs.pieces.insert(outlineCliffs.pieces.end(), flankCliffs[1].begin(), flankCliffs[1].end());
                    // Match the image anchor order used by the full audit.
                    std::sort(outlineCliffs.pieces.begin(), outlineCliffs.pieces.end(), [](const Placement& a, const Placement& b) {
                        return std::tie(a.x, a.y, a.tile) < std::tie(b.x, b.y, b.tile);
                    });
                    if (!outlineStyle.Score(draft, outlineCliffs).empty()) return false;
                }
                auto outline = sides[0];
                outline.insert(outline.end(),sides[1].rbegin(),sides[1].rend());
                auto result = images;
                for (int i = -3; i <= layout.length+3; ++i) for (int w = -Room; w <= Room; ++w) {
                    const XY at = OnLine(alongX,i,w);
                    if (images.count(at) || !MapGenShorePath::Inside(outline,at.first,at.second)) continue;
                    if (isDeck(at) || !clearsWater(at)) return false;
                    result.emplace(at,Cell{0,0,4});
                }
                const bool novel = distinct(result);
                if (!novel && !fallback.cells.empty()) return false;
                TerrainCells::Entries patch;
                for (int i = -6; i <= layout.length+6; ++i) for (int w = -Room-3; w <= Room+3; ++w) {
                    const XY at = OnLine(alongX,i,w);
                    const auto cell = result.find(at);
                    patch.emplace_back(at,cell == result.end() ? Cell{water} : cell->second);
                }
                draft.cells.Assign(std::move(patch));
                const auto proof = Check(draft);
                if (std::any_of(proof.issues.begin(),proof.issues.end(),[](const Issue& e) {
                    return e.hard && e.code != "wood_bridge_deck";
                }) || !CliffStyleRuns(draft,proof).empty()) return false;
                const auto wet = LabelWaterSurface(draft,0);
                if (std::any_of(wet.begin(),wet.end(),[](int part) { return part > 1; })) return false;
                if (result.size() == layout.cells.size() && std::equal(result.begin(),result.end(),layout.cells.begin(),
                    [](const auto& a,const auto& b) {
                        return a.first == b.first && std::tie(a.second.tile,a.second.sub,a.second.level)
                            == std::tie(b.second.tile,b.second.sub,b.second.level);
                    })) return false;
                if (!novel) {
                    fallback = {layout.length,std::move(result),{}};
                    return false;
                }
                contour.cells = std::move(result);
                return true;
            };
            const auto solve = [&](const auto& self,int flank) -> bool {
                if (flank == 2) return fill();
                const auto start = terminals[0][flank], goal = terminals[1][flank];
                const auto shape = hash(flank,attempt+41);
                const double peak = .22 + ((shape>>5)%57)*.01;
                // Keep both bridgeheads fixed. Vary which flank is wide
                // and where the crest grows along the length of the relay.
                const bool broad = flank == static_cast<int>(hash(attempt,53) & 1u);
                const double width = attempt < 4
                    ? (broad ? 4. + (shape%5) * .86 : .5 + (shape%5) * .5)
                    : .5 + (shape%9) * .5;
                const auto fits = [&](int tile,int x,int y) {
                    return std::all_of(frames(tile).begin(),frames(tile).end(),[&](const Frame& part) {
                        const XY at{x+part.x,y+part.y};
                        const int i = station(at), w = flank ? lane(at) : -lane(at);
                        if (i < -2 || i > layout.length + 2 || w < 2 || w > Room) return false;
                        auto& cell = allowed[flank][(i + 2) * flankWidth + w - 2];
                        if (cell < 0) {
                            const double t = std::clamp((i-1.0)/(layout.length-1),0.0,1.0);
                            const double rise = t < peak ? t/peak : (1-t)/(1-peak);
                            const double profile = 3.25 + width*rise;
                            cell = w >= profile-1.55 && w <= profile+2.35
                                && !fixed.count(at) && clearsWater(at);
                        }
                        return cell && (!flank || !leftBlocksRight || !images.count(at));
                    });
                };
                const auto store = [&](const std::vector<DryCliffStep>& path) {
                    for (const auto& piece : path) for (const auto& part : frames(piece.slot)) {
                        const XY at{piece.x+part.x,piece.y+part.y};
                        if (images.count(at)) return false;
                    }
                    auto& side = sides[flank];
                    side.clear();
                    side.push_back(vertex(start));
                    std::vector<XY> added;
                    auto& cliffs = flankCliffs[flank];
                    cliffs.clear();
                    bool complete = true;
                    for (const auto& piece : path) {
                        const auto& art = scene.shapes.at(piece.slot);
                        cliffs.push_back({piece.x, piece.y, piece.slot, 0});
                        complete &= art.width > 0 && !art.frames.empty();
                        for (const auto& part : art.frames) {
                            const XY at{piece.x+part.x,piece.y+part.y};
                            const auto inserted = images.emplace(at,Cell{piece.slot,part.sub,part.z,part.ramp}).second;
                            complete &= inserted && insideDraft(at);
                            added.push_back(at);
                        }
                        auto port = links(piece.slot).ends[piece.in^1];
                        port.x += piece.x;
                        port.y += piece.y;
                        side.push_back(vertex(port));
                    }
                    side.push_back(vertex(goal));
                    completeFlanks[flank] = complete;
                    // A searched left flank stays at lane <= -2. A retained
                    // flank may cross into the right flank's allowed cells.
                    if (!flank) leftBlocksRight = std::any_of(added.begin(), added.end(),
                        [&](XY at) { return lane(at) >= 2; });
                    const bool accepted = self(self,flank+1);
                    for (const auto at : added) images.erase(at);
                    return accepted;
                };
                // When the lake only has room on one side, keep the
                // opposite native wall and grow the free flank in place.
                if (attempt >= 4 && flank == (attempt%2)) {
                    const auto retained = originalFlank(start,goal);
                    if (!retained.empty()) return store(retained);
                }
                if (budget <= 0) return false;
                // When the chosen left outline cannot occupy any eligible
                // right cell, retry the right search with the same exact guide.
                const DryCliffGuide* guide = nullptr;
                if (flank && !leftBlocksRight) {
                    if (!rightGuide) rightGuide = BuildDryCliffGuide(goal, palette, depthLimit, fits);
                    guide = &*rightGuide;
                }
                return FindDryCliffPath(opposite(start), goal, palette, depthLimit, budget, frames, fits, store, guide);
            };
            if (solve(solve,0)) {
                ReserveRelayCollar(contour,alongX);
                return contour;
            }
        }
        if (!fallback.cells.empty()) ReserveRelayCollar(fallback,alongX);
        return fallback;
    }

    struct LakeSpan { int first, last; };
    struct LakeRelaySite { int station, recipe; };
    struct LakeSpans { std::vector<LakeSpan> spans; std::vector<LakeRelaySite> relays; };
    using LakeRelayRecipes = std::array<LakeRelay,6>;

    struct PlacedLakeRelay {
        XY origin;
        const LakeRelay* layout;
        bool alongX, vary;
        LakeRelay outline{};
        const LakeRelay& Art() const { return outline.cells.empty() ? *layout : outline; }
    };

    template<class WaterRoom, class Hash>
    void ShapePlacedLakeRelays(const Snapshot& scene, std::vector<PlacedLakeRelay>& islands,
                               const WaterRoom& waterRoom, const Hash& hash)
    {
        std::map<XY,int> reserved;
        const auto reserve = [&](const PlacedLakeRelay& island,int change) {
            for (const auto [x,y] : island.Art().collar)
                reserved[{island.origin.first+x,island.origin.second+y}] += change;
        };
        for (const auto& island : islands) reserve(island,1);
        std::vector<MapGenLandformOutline::Silhouette> priorCrests;
        const auto crest = [](const RoadEdits& edits) {
            MapGenLandformOutline::Silhouette result;
            for (const auto& [at,cell] : edits)
                if (cell.level >= 4) result.push_back(at);
            return result;
        };
        for (auto& island : islands) {
            if (!island.vary) {
                priorCrests.push_back(crest(island.Art().cells));
                continue;
            }
            MapGenTiming::Steps timing("water-highway-relay",MapGenTiming::NextDetailId());
            reserve(island,-1);
            const auto siteSeed = hash(island.origin.first,island.origin.second,0x271AEu);
            island.outline = GrowLakeRelayContour(scene,*island.layout,island.alongX,island.origin,
                [&](XY at) {
                    const auto other = reserved.find(at);
                    return (other == reserved.end() || !other->second) && waterRoom(at);
                },[&](int x,int y) { return hash(x,y,siteSeed); },[&](const RoadEdits& edits) {
                    const auto shape = crest(edits);
                    return std::none_of(priorCrests.begin(),priorCrests.end(),[&](const auto& prior) {
                        return MapGenLandformOutline::RepeatsSilhouette(shape,prior);
                    });
                });
            priorCrests.push_back(crest(island.Art().cells));
            reserve(island,1);
            timing.Mark(island.outline.cells.empty() ? "existing-outline" : "generated-outline");
        }
    }

    LakeRelayRecipes LakeRelayArt(const Snapshot& scene, int cliff, int wetCliff, int bridge, int road, bool alongX)
    {
        return {{BuildLakeRelay(scene,cliff,wetCliff,bridge,road,alongX,6),
                 BuildLakeRelay(scene,cliff,wetCliff,bridge,road,alongX,8),
                 BuildLakeRelay(scene,cliff,wetCliff,bridge,road,alongX,11),
                 BuildLakeRelay(scene,cliff,wetCliff,bridge,road,alongX,9),
                 BuildLakeRelay(scene,cliff,wetCliff,bridge,road,alongX,10)}};
    }

    template<typename Fits, typename Variation>
    LakeSpans PlanLakeSpans(int first, int last, const LakeRelayRecipes& islands, const Fits& fits, const Variation& variation)
    {
        constexpr int MaxSpan = MapGenWoodBridges::MaxOverlayCells;
        constexpr int MinSpan = 8;
        if (last-first+1 < MinSpan) return {};
        if (last-first+1 <= MaxSpan) return {{{first,last}}, {}};
        std::vector<std::array<bool,std::tuple_size<LakeRelayRecipes>::value>> candidates(last-first+1);
        for (int station = first+MinSpan; station <= last-MinSpan; ++station)
            for (size_t i = 0; i < islands.size(); ++i)
                candidates[station-first][i] = !islands[i].cells.empty() && fits(station,islands[i]);

        struct Step {
            int spans = 0, cost = 0, repeats = 0;
            int nextIsland = -1, recipe = -1, nextChoice = 0;
        };
        constexpr int NoIsland = std::tuple_size<LakeRelayRecipes>::value;
        using Alternatives = std::array<Step,2>;
        std::vector<std::array<Alternatives,NoIsland+1>> routes(last-first+1);
        const auto offer = [](Alternatives& best,const Step& fit) {
            if (!best[0].spans || fit.spans < best[0].spans) {
                best[1] = best[0].spans == fit.spans+1 ? best[0] : Step{};
                best[0] = fit;
                return;
            }
            const int extra = fit.spans-best[0].spans;
            if (extra <= 1 && (!best[extra].spans || fit.cost < best[extra].cost)) best[extra] = fit;
        };
        // Store the shortest legal chain and the best chain with one
        // additional span. A long crossing can otherwise be forced into
        // the same maximum bridge length and the same island every time.
        for (int start = last-MinSpan+1; start >= first; --start) {
            auto& options = routes[start-first];
            const int remaining = last-start+1;
            if (remaining <= MaxSpan)
                for (auto& prior : options) prior[0] = {1,variation(start,remaining,-1)};
            for (int span = MinSpan; span <= MaxSpan; ++span) {
                const int station = start+span;
                for (size_t i = 0; i < islands.size(); ++i) {
                    const int next = station+islands[i].length+2;
                    if (next > last-MinSpan+1 || !candidates[station-first][i]) continue;
                    const int cost = variation(start,span,static_cast<int>(i));
                    for (int choice = 0; choice < 2; ++choice) {
                        const auto& tail = routes[next-first][i][choice];
                        if (!tail.spans) continue;
                        for (size_t prior = 0; prior < options.size(); ++prior) {
                            if (prior != NoIsland && islands[prior].length+2+span+islands[i].first-islands[prior].last < 3)
                                continue;
                            const int repeated = prior == i;
                            offer(options[prior],{tail.spans+1,tail.cost+cost+240*repeated,tail.repeats+repeated,
                                station,static_cast<int>(i),choice});
                        }
                    }
                }
            }
        }
        const auto& root = routes.front()[NoIsland];
        if (!root[0].spans) return {};
        LakeSpans result;
        int start = first;
        int previous = NoIsland;
        int choice = root[1].spans && root[0].repeats >= 2 && root[1].repeats < root[0].repeats
            && root[1].cost+140 < root[0].cost ? 1 : 0;
        for (;;) {
            const auto& step = routes[start-first][previous][choice];
            if (step.nextIsland < 0) break;
            result.spans.push_back({start,step.nextIsland-1});
            result.relays.push_back({step.nextIsland,step.recipe});
            start = step.nextIsland+islands[step.recipe].length+2;
            previous = step.recipe;
            choice = step.nextChoice;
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

RandomMapGenerator::HighwayRelayLibrary RandomMapGenerator::PrepareHighwayRelays(const Snapshot& scene)
{
    HighwayRelayLibrary library;
    const auto shelvedRelay = [&](bool alongX) -> LakeRelay {
        const int water = MapGenConnections::WaterFillTile(scene);
        if (water < 0 || !TileCellHasFrame(rampBaseIndex_,0)) return {};
        const auto seed = CoordHash(alongX,0,config_.mapRngSeed ^ 0x103A7u);
        const XY origin{50,50};
        const auto at = [&](int station,int lane) {
            const auto xy = OnLine(alongX,station,lane);
            return XY{origin.first+xy.first,origin.second+xy.second};
        };
        std::array<int,7> rejected{};
        for (int choice = 0; choice < 5; ++choice) {
            const int length = 9+static_cast<int>(CoordHash(choice,2,seed)%3);
            Snapshot terrain = Crop(scene,0,0,-1,-1);
            terrain.mapWidth = terrain.mapHeight = terrain.baseLevel = 0;
            terrain.terrainObjects.reset();
            terrain.foundations.clear();
            terrain.bridgeRepairHuts.clear();
            TerrainCells::Entries cells;
            for (int x = origin.first-24; x <= origin.first+length+24; ++x)
                for (int y = origin.second-24; y <= origin.second+length+24; ++y)
                    cells.emplace_back(XY{x,y},Cell{water});
            terrain.cells.Assign(std::move(cells));
            const int bankSide = (CoordHash(choice,6,seed)&1) ? 1 : -1;
            const auto center = at(length/2,bankSide*(2+choice%3));
            if (!GrowConnectedMicro(center.first,center.second,2,CoordHash(choice,1,seed),280,false,nullptr,true,&terrain)) {
                ++rejected[0];
                continue;
            }
            const auto firstApron = at(0,0);
            RoadEdits plateau;
            if (!BuildDryCliffTerrace(terrain,alongX,length,plateau,-1,&firstApron,0,-1,false,true)) {
                ++rejected[1];
                continue;
            }
            ApplyHighwayBank(terrain,plateau,firstApron,0);
            if (Check(terrain).HardErrors()) { ++rejected[2]; continue; }

            Snapshot ramped;
            XY lowLanding{};
            for (int sign : {bankSide,-bankSide}) {
                const CellStruct downhill{static_cast<int16_t>(alongX ? 0 : sign),static_cast<int16_t>(alongX ? sign : 0)};
                for (int offset : {0,-1,1}) for (int lane = 3; lane <= 7 && ramped.cells.empty(); ++lane) {
                    const auto crest = at(length/2+offset,sign*lane);
                    const auto foot = at(length/2+offset,sign*(lane+5));
                    if (terrain.cells.at(crest).level != 4 || terrain.cells.at(foot).level != 0
                        || terrain.shapes.count(terrain.cells.at(foot).tile)) continue;
                    if (StageHighwayDescent(terrain,crest,downhill,1,ramped,true)) lowLanding = foot;
                }
                if (!ramped.cells.empty()) break;
            }
            if (ramped.cells.empty()) { ++rejected[3]; continue; }
            const WheelNetwork slopeAccess(ramped,{},false,false);
            if (slopeAccess.Component(firstApron) < 0 || slopeAccess.Component(firstApron) != slopeAccess.Component(lowLanding)) {
                ++rejected[4];
                continue;
            }

            const auto heads = SurveyElevatedBridges(ramped,Check(ramped),true,false);
            std::vector<const ElevatedBridgeSite*> ends;
            for (int end : {0,1}) {
                const int direction = (alongX ? 0 : 2)+1-end;
                const auto& port = MapGenWoodBridges::Heads[direction];
                const int apron = end ? length : 0;
                const auto expected = at(apron+(end ? 1 : -2),-2);
                const auto head = std::find_if(heads.sites.begin(),heads.sites.end(),[&](const ElevatedBridgeSite& site) {
                    return site.direction == direction && site.head.x == expected.first && site.head.y == expected.second
                        && site.head.tile == bridgeSetIndex_+port.slot-1;
                });
                if (head != heads.sites.end()) ends.push_back(&*head);
            }
            Snapshot finished;
            if (ends.size() != 2 || !StageElevatedHeads(ramped,ends,finished)) { ++rejected[5]; continue; }
            RoadEdits paving;
            bool fits = true;
            for (int i = 0; i <= length && fits; ++i) {
                for (int lane = -1; lane <= 1; ++lane) {
                    const auto& cell = finished.cells.at(at(i,lane));
                    fits &= cell.level == 4 && !cell.ramp && !finished.shapes.count(cell.tile);
                }
                if (fits) fits = StampHighwayImage(finished,paving,pavedRoadsIndex_+!alongX,at(i,-1),4,false);
            }
            if (!fits) { ++rejected[6]; continue; }
            for (const auto& [xy,cell] : paving) finished.cells.at(xy) = cell;
            auto proof = Check(finished);
            // This detached island gets its two decks from the lake crossing
            // transaction. Every other native seam must already close here.
            const auto invalidSeam = [&] {
                return std::find_if(proof.issues.begin(),proof.issues.end(),[](const Issue& error) {
                    return error.hard && error.code != "wood_bridge_deck";
                });
            };
            if (invalidSeam() != proof.issues.end()) RepairElevatedBridgeShoulders(finished,proof,ends);
            if (const auto issue = invalidSeam(); issue != proof.issues.end()) {
                DiagLog("HIGHWAY-RELAY shelf seam axis=%c %s at=%d,%d",alongX ? 'X' : 'Y',issue->code.c_str(),issue->x,issue->y);
                ++rejected[6];
                continue;
            }
            const auto firstHead = at(-2,0);
            LakeRelay result{length+3,{}, {}};
            for (const auto& [xy,cell] : finished.cells) if (cell.tile != water || cell.level != 0)
                result.cells.emplace(XY{xy.first-firstHead.first,xy.second-firstHead.second},cell);
            ReserveRelayCollar(result,alongX);
            DiagLog("HIGHWAY-RELAY shelf recipe axis=%c length=%d cells=%zu",alongX ? 'X' : 'Y',length,result.cells.size());
            return result;
        }
        DiagLog("HIGHWAY-RELAY shelf tests axis=%c shore=%d crest=%d joints=%d ramp=%d wheels=%d heads=%d pave=%d",
            alongX ? 'X' : 'Y',rejected[0],rejected[1],rejected[2],rejected[3],rejected[4],rejected[5],rejected[6]);
        return {};
    };
    for (bool alongX : {false,true}) {
        auto& recipes = library.straight[alongX];
        recipes = LakeRelayArt(scene,shoreTileIndex_,waterCliffsIndex_,bridgeSetIndex_,pavedRoadsIndex_,alongX);
        if (config_.connectivity && (CoordHash(alongX,1,config_.mapRngSeed ^ 0x103A7u)&3) != 0)
            recipes.back() = shelvedRelay(alongX);
        for (auto& relay : recipes) ProveRelayContour(relay,scene,alongX,[&](Snapshot& draft,Audit& proof) {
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
            if (highwayTerrainReservation_.count(atBank)) {
                if (canCoverTread) return false;
                continue;
            }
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

void RandomMapGenerator::PlanHighwayRamps()
{
    if (!highwayGuides_.empty() || protectPavedHighwayShoulders_) return;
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
            if (!RampRectClear(owner,x,y,w,h,target)) continue;
            const bool direct=RampCorridorFits(high.first,high.second,dx,dy,4,cell->Level,ownerId,target,true);
            // Fit a real grade only if this corridor is chosen. Its landing
            // rows must come from the existing high and low terrain.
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
        constexpr size_t MaximumGrades = 2 * (kMaxTerrainLevel / 4);
        if (used.empty() || used.size() > MaximumGrades || !exits || depth < coverage.interior
            || length < (std::max)(coverage.interior+10, (static_cast<int>(legs.size())-1)*CellsPerBend)) return;
        const int span = HighwayEndpointSpan(legs);
        if (exits == 2 && (span < 2*coverage.interior || length > span+2*coverage.interior)) return;
        const int reshapes = static_cast<int>(std::count_if(used.begin(), used.end(), [&](int id) { return !grades[id].direct; }));
        const bool core = density > 50 && exits == 2 && coverage.SmallerSide(legs) >= .30;
        int bottom = kMaxTerrainLevel, top = 0;
        for (int id : used) {
            const int high = read(grades[id].high).level;
            bottom = (std::min)(bottom,high-4);
            top = (std::max)(top,high);
        }
        const int climbs = static_cast<int>(used.size());
        routes.push_back({std::move(legs), std::move(used),
            core*20000+exits*2500+length*5+span*8+depth*18+climbs*190+(top-bottom)*95+crossings*180-reshapes*25});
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
        if ((islands && !needsCliff && quota < 2) || (a.grades.empty() && center.bridges.empty())) continue;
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
        if (islands && !needsCliff && quota < 3) continue;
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
    int acceptedRoutes = 0;
    size_t transactionsTried = 0;
    const auto hasRoom = [&](const Route& proposal) {
        return std::none_of(proposal.legs.begin(),proposal.legs.end(),[&](const Corridor& leg) {
            return std::any_of(highwayGuides_.begin(),highwayGuides_.end(),[&](const HighwayGuide& guide) {
                if (leg.alongX == guide.alongX) {
                    const bool overlaps = leg.first <= guide.last+1 && guide.first <= leg.last+1;
                    return CrowdsParallelHighway(leg,guide) || (overlaps && std::abs(leg.line-guide.line) < HighwayWidth);
                }
                if (guide.line < leg.first+4 || guide.line > leg.last-4
                    || leg.line < guide.first+4 || leg.line > guide.last-4) return false;
                return !cornerFits(leg,{guide.alongX,guide.line,guide.first,guide.last,0,0,guide.openFirst,guide.openLast,{}});
            });
        });
    };
    std::set<std::vector<int>> attempted;
    std::set<int> rejectedGrades;
    for (const auto& route : routes) {
        if (acceptedRoutes >= quota || transactionsTried >= static_cast<size_t>(8+3*(quota-1))
            || rejectedGrades.size() >= static_cast<size_t>(16+2*(quota-1))) break;
        if (!hasRoom(route)) continue;
        if (std::any_of(route.grades.begin(),route.grades.end(),[&](int id) { return rejectedGrades.count(id) != 0; })) continue;
        if (!attempted.insert(route.grades).second) continue;
        ++transactionsTried;
        std::map<XY, RampCellBackup> previous;
        const auto rng = rng_;
        const auto foundation = foundationPreview_;
        const int building = currentBuildingType_;
        const size_t placed = placedRamps_.size(), transactions = rampTransactions_.size();
        bool built = true;
        std::set<XY> edited;
        for (int id : route.grades) {
            const auto& g = grades[id];
            const bool overlaps = std::any_of(edited.begin(),edited.end(),[&](XY at) {
                return std::abs(at.first-g.high.first)<=kRampTrialRadius
                    && std::abs(at.second-g.high.second)<=kRampTrialRadius;
            });
            bool reserved = false;
            for (int y = g.y-1; y <= g.y+g.height; ++y) for (int x = g.x-1; x <= g.x+g.width; ++x) {
                const auto* cell = GetCellAt(x,y);
                if (cell) previous.emplace(XY{x,y},RampCellBackup{*cell,WorkAt(x,y)});
                reserved |= highwayTerrainReservation_.count({x,y}) != 0;
            }
            auto* owner = FindRegionById(g.owner);
            auto* cell = GetCellAt(g.high.first,g.high.second);
            const auto gradeFitsRoad = [&] {
                const bool alongX = g.downhill.X != 0;
                const int sign = alongX ? g.downhill.X : g.downhill.Y;
                const int line = alongX ? g.high.second : g.high.first;
                const int middle = alongX ? g.high.first : g.high.second;
                // The lanes still need continuous native road grades. The
                // flanking cliff art is free to turn or step outside them.
                RoadSurface prior;
                for (int step = -2; step <= 6; ++step) {
                    const auto next = HighwayRow(alongX,line,middle+step*sign,surface);
                    if (!next.Follows(prior,sign)) return false;
                    if (step == -2 && (!next.Flat() || next.level != owner->level)) return false;
                    if (step == 6 && (!next.Flat() || next.level != owner->level-4)) return false;
                    prior = next;
                }
                return true;
            };
            if (!reserved && FitCliffRampAt(owner,cell,g.target,8,g.downhill,gradeFitsRoad)) {
                for (const auto& saved : rampTransactions_.back().before) {
                    const XY at{saved.cell.MapCoords&0xffff,static_cast<uint32_t>(saved.cell.MapCoords)>>16};
                    previous.try_emplace(at,saved);
                    edited.insert(at);
                }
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
            if (!hasRoom(proposal)) return false;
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
                highwayGuides_.push_back({c.alongX,c.line,c.first,c.last,c.openFirst,c.openLast,acceptedRoutes});
                DiagLog("HIGHWAY-ALIGNMENT axis=%c line=%d stations=%d..%d exits=%d route=%d",
                    c.alongX ? 'X' : 'Y',c.line,c.first,c.last,c.openFirst+c.openLast,acceptedRoutes);
            }
            for (int id : proposal.grades) {
                const auto& g = grades[id];
                DiagLog("HIGHWAY-RAMP at=%d,%d dir=%d,%d linked-ramps=%zu",
                    g.high.first,g.high.second,g.downhill.X,g.downhill.Y,route.grades.size());
            }
            return true;
        };
        bool accepted = false;
        if (built) {
            // Two alignments can share the same grades and turn at different
            // stations. Check those shoulders before cutting another ramp.
            int checked = 0;
            for (const auto& candidate : routes) {
                if (candidate.grades != route.grades) continue;
                if (checked++ == 12) break;
                if (acceptTread(candidate)) { accepted = true; break; }
            }
        }
        if (accepted) {
            ++acceptedRoutes;
            continue;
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

void RandomMapGenerator::ProtectEngineeredHighwayTerrain(const Snapshot& formed)
{
    const int side = size_.workSide;
    if (decorativeTerrain_.empty()) decorativeTerrain_.resize(static_cast<size_t>(side)*side);
    for (const auto& [at,next] : formed.cells) {
        const auto* old = GetCellAt(at.first,at.second);
        if (old->IsoTileTypeIndex == next.tile && old->Height == next.sub
            && old->Level == next.level && old->SlopeIndex == next.ramp) continue;
        decorativeTerrain_[at.first+side*at.second] |= 32;
        WorkAt(at.first,at.second).Byte(69) = 1;
        highwayTerrainReservation_.insert(at);
        const auto shape = formed.shapes.find(next.tile);
        const bool nativeBank = shape != formed.shapes.end()
            && (shape->second.kind == Kind::Cliff || shape->second.kind == Kind::WaterCliff
                || shape->second.kind == Kind::Ramp || shape->second.kind == Kind::HighBridge);
        const bool roadGrade = broadLake_ && next.ramp && formed.roadShapes.count(next.tile);
        if (!nativeBank && !roadGrade) continue;
        // Preserve the adjacent floor when ordinary relief grows to the
        // engineered cliff, ramp or bridgehead after the road is fitted.
        const int landing = broadLake_ ? 5 : 2;
        for (int dy = -landing; dy <= landing; ++dy) for (int dx = -landing; dx <= landing; ++dx) {
            const XY neighbor{at.first+dx,at.second+dy};
            const auto cell = formed.cells.find(neighbor);
            if (cell != formed.cells.end() && (broadLake_ || cell->second.level == next.level) && !cell->second.ramp
                && !formed.shapes.count(cell->second.tile)) highwayTerrainReservation_.insert(neighbor);
        }
    }
}

bool RandomMapGenerator::StageDryValleyRelay(const MapGenConnections::Snapshot& scene,
    const ElevatedBridgeSite& first, const ElevatedBridgeSite& last, int preferredBendStation,
    MapGenConnections::Snapshot& staged, std::array<MapGenConnections::XY,2>& centers) const
{
    using namespace MapGenWoodBridges;
    if (bridgeSetIndex_ < 0 || pavedRoadsIndex_ < 0 || first.head.datum != last.head.datum
        || first.direction < 0 || first.direction >= 4 || last.direction < 0 || last.direction >= 4) return false;

    constexpr int MinDeck = 3, MinCrest = 7, MaxCrest = 54;
    constexpr int ApronGap = HeadWidth;
    constexpr std::array<XY,4> directions{{{1,0},{0,1},{-1,0},{0,-1}}};
    constexpr std::array<int,4> portDirections{{East,South,West,North}};
    const auto shift = [&](XY at,int direction,int distance = 1) -> XY {
        const auto [dx,dy] = directions[direction];
        return {at.first+dx*distance,at.second+dy*distance};
    };
    const auto forward = [&](XY a,XY b,int direction) {
        const auto [dx,dy] = directions[direction];
        return dx*(b.first-a.first)+dy*(b.second-a.second);
    };
    const auto station = [](XY at,bool alongX) { return alongX ? at.first : at.second; };
    const auto line = [&](XY at,bool alongX) { return station(at,!alongX); };
    const auto travelDirection = [](const Head& head) { return (head.dx == 0) + (head.dx+head.dy < 0 ? 2 : 0); };
    const auto& nearHead = Heads[first.direction];
    const auto& farHead = Heads[last.direction];
    const XY firstApron = ApproachCell(nearHead,first.head.x,first.head.y,0,0);
    const XY lastApron = ApproachCell(farHead,last.head.x,last.head.y,0,0);
    const int enter = travelDirection(nearHead), leave = travelDirection(farHead)^2;
    const bool alongX = enter%2 == 0;
    const int datum = first.head.datum;

    struct Alignment {
        std::array<XY,4> points;
        std::array<int,3> headings;
        int bends;
    };
    std::vector<Alignment> alignments;
    if (enter == leave) {
        const int length = forward(firstApron,lastApron,enter);
        if (length <= 0) return false;
        const int lateral = line(lastApron,alongX)-line(firstApron,alongX);
        if (!lateral) {
            if (length < 2*ApronGap+2*MinDeck+MinCrest) return false;
            alignments.push_back({{firstApron,lastApron},{enter},0});
        } else {
            const int across = (alongX ? 1 : 0)+(lateral < 0 ? 2 : 0);
            const int requested = (preferredBendStation-station(firstApron,alongX))*(enter < 2 ? 1 : -1);
            const std::array<int,4> elbowStations{{requested,length/2,length/4,length*3/4}};
            for (auto it = elbowStations.begin(); it != elbowStations.end(); ++it) {
                const int offset = *it;
                if (offset <= 0 || offset >= length || std::find(elbowStations.begin(),it,offset) != it) continue;
                const auto elbow = shift(firstApron,enter,offset);
                alignments.push_back({{firstApron,elbow,shift(elbow,across,std::abs(lateral)),lastApron},{enter,across,leave},2});
            }
        }
    } else if (enter%2 != leave%2) {
        const XY elbow = alongX ? XY{lastApron.first,firstApron.second} : XY{firstApron.first,lastApron.second};
        alignments.push_back({{firstApron,elbow,lastApron},{enter,leave},1});
    }
    if (alignments.empty()) return false;

    const auto clearFloor = [&](const Snapshot& ground,XY at) {
        const auto cell = ground.cells.find(at);
        if (cell == ground.cells.end() || cell->second.level != datum || cell->second.locked
            || cell->second.ramp || cell->second.waterfallPlane || cell->second.overlay >= 0
            || ground.shapes.count(cell->second.tile) || ground.roadShapes.count(cell->second.tile)
            || IsStartBuildingApron(at.first,at.second)
            || (ground.terrainObjects && ground.terrainObjects->count(at))) return false;
        const auto* frame = TileCellAttrAt(cell->second.tile,cell->second.sub);
        return frame && frame->hasFrame && !frame->rampType
            && (ground.wheelLandMask & (1u << LandTypeFromTerrainType(frame->terrainType)));
    };
    const auto deckRow = [&](XY apron,int direction,int row) {
        const auto center = shift(apron,direction,row+3);
        std::array<XY,3> lanes{};
        for (int lane = -1; lane <= 1; ++lane)
            lanes[lane+1] = shift(center,(direction+1)%4,lane);
        return lanes;
    };
    const std::vector<const ElevatedBridgeSite*> outsideHeads{&first,&last};
    Snapshot bankTerrain;
    if (!StageElevatedHeads(scene,outsideHeads,bankTerrain)) return false;
    const auto reach = [&](XY apron,int direction,int headTile) {
        int length = 0;
        for (; length < MaxOverlayCells; ++length) {
            const auto lanes = deckRow(apron,direction,length);
            if (!std::all_of(lanes.begin(),lanes.end(),[&](XY at) {
                const auto c = bankTerrain.cells.find(at);
                // The first deck row can share the low toe of its native
                // head. At this point the old cliff has a complete replacement.
                if (!length && c != bankTerrain.cells.end() && c->second.tile == headTile)
                    return c->second.level == datum && !c->second.locked && !c->second.ramp && c->second.overlay < 0;
                return clearFloor(bankTerrain,at);
            })) break;
        }
        return length;
    };
    const int reachA = reach(firstApron,enter,first.head.tile), reachB = reach(lastApron,leave^2,last.head.tile);
    if (reachA < MinDeck || reachB < MinDeck) return false;

    const auto innerHead = [&](const ElevatedBridgeSite& site,XY apron) {
        const auto& art = Heads[site.direction^1];
        return Placement{apron.first-art.entryX,apron.second-art.entryY,bridgeSetIndex_+art.slot-1,datum};
    };
    for (const auto& alignment : alignments) {
        const auto& [points,headings,bends] = alignment;
        std::array<int,3> legs{};
        for (int i = 0; i <= bends; ++i)
            legs[i] = forward(points[i],points[i+1],headings[i]);
        if (std::any_of(legs.begin(),legs.begin()+bends+1,[](int length) { return length <= 0; })) continue;
        const int width = std::accumulate(legs.begin(),legs.end(),0);
        const int firstReach = bends ? (std::min)(reachA,legs[0]-ApronGap-4) : reachA;
        const int lastReach = bends ? (std::min)(reachB,legs[bends]-ApronGap-4) : reachB;
        if (firstReach < MinDeck || lastReach < MinDeck) continue;

        constexpr int MaxShelfFits = 3;
        int shelfFits = 0;
        const int shortest = (std::max)(MinCrest,width-2*ApronGap-firstReach-lastReach);
        const int longest = (std::min)(MaxCrest,width-2*ApronGap-2*MinDeck);
        for (int crestLength = shortest; crestLength <= longest && shelfFits < MaxShelfFits; ++crestLength) {
            const int deckRows = width-2*ApronGap-crestLength;
            const int lo = (std::max)(MinDeck,deckRows-lastReach);
            const int hi = (std::min)(firstReach,deckRows-MinDeck);
            if (lo > hi) continue;
            const int nominal = std::clamp(deckRows/2,lo,hi);
            const int maxOffset = (std::max)(nominal-lo,hi-nominal);
            for (int offset = 0; offset <= maxOffset && shelfFits < MaxShelfFits; ++offset) {
                for (int sign : {-1,1}) {
                    if ((!offset && sign > 0) || shelfFits >= MaxShelfFits) continue;
                    const int lenA = nominal+offset*sign, lenB = deckRows-lenA;
                    if (lenA < lo || lenA > hi) continue;

                    const auto mouthA = shift(firstApron,enter,lenA+ApronGap);
                    const auto mouthB = shift(lastApron,leave^2,lenB+ApronGap);
                    RoadEdits pavement;
                    const auto straight = [&](XY from,XY to,int heading) {
                        const int length = forward(from,to,heading);
                        const bool x = heading%2 == 0;
                        if (length < 0 || line(from,x) != line(to,x)) return false;
                        for (int i = 0; i <= length; ++i) {
                            const auto at = shift(from,heading,i);
                            if (!StampHighwayImage(scene,pavement,pavedRoadsIndex_+!x,shift(at,x ? 3 : 2),datum+4,false))
                                return false;
                        }
                        return true;
                    };
                    const auto fitPavement = [&] {
                        auto next = mouthA;
                        for (int turn = 0; turn < bends; ++turn) {
                            const int back = headings[turn]^2, ahead = headings[turn+1];
                            const auto& bend = Pieces[HighwayBendSlot(back == 0 || ahead == 0,back == 1 || ahead == 1)];
                            const auto pivot = points[turn+1];
                            const XY origin{pivot.first-bend.centerX,pivot.second-bend.centerY};
                            const auto& in = bend.road[bend.road[0].direction == portDirections[back] ? 0 : 1];
                            const auto& out = bend.road[bend.road[0].direction == portDirections[ahead] ? 0 : 1];
                            if (!straight(next,shift({origin.first+in.x,origin.second+in.y},back),headings[turn])
                                || !StampHighwayImage(scene,pavement,pavedRoadsIndex_+bend.slot,origin,datum+4,false))
                                return false;
                            next = shift({origin.first+out.x,origin.second+out.y},ahead);
                        }
                        return straight(next,mouthB,headings[bends]);
                    };
                    if (!fitPavement()) continue;
                    std::vector<XY> crest;
                    crest.reserve(pavement.size());
                    for (const auto& edit : pavement) {
                        if (!clearFloor(scene,edit.first)) break;
                        crest.push_back(edit.first);
                    }
                    if (crest.size() != pavement.size()) continue;

                    std::set<XY> deck;
                    for (int i = 0; i < lenA; ++i) {
                        const auto row = deckRow(firstApron,enter,i);
                        deck.insert(row.begin(),row.end());
                    }
                    for (int i = 0; i < lenB; ++i) {
                        const auto row = deckRow(lastApron,leave^2,i);
                        deck.insert(row.begin(),row.end());
                    }
                    if (deck.size() != static_cast<size_t>(3*deckRows)) continue;
                    ++shelfFits;
                    RoadEdits shelf;
                    if (!BuildDryHighwayRelayShelf(scene,{innerHead(first,mouthA),innerHead(last,mouthB)},
                        crest,deck,shelf)) continue;

                    // Preserve the outside banks. Only the bridgeheads may
                    // replace their original cliff frames.
                    if (std::any_of(shelf.begin(),shelf.end(),[&](const auto& edit) {
                        const auto& old = scene.cells.at(edit.first);
                        const auto& placed = bankTerrain.cells.at(edit.first);
                        return std::tie(old.tile,old.sub,old.level,old.ramp) != std::tie(placed.tile,placed.sub,placed.level,placed.ramp);
                    })) continue;
                    Snapshot trial = bankTerrain;
                    ApplyHighwayBank(trial,shelf,{0,0},0);
                    const auto layDeck = [&](XY apron,int direction,int length) {
                        const auto start = shift(apron,direction,direction < 2 ? 3 : length+2);
                        return StageElevatedDeck(trial,start,direction%2 == 0,length,datum,true);
                    };
                    if (!layDeck(firstApron,enter,lenA) || !layDeck(lastApron,leave^2,lenB)) continue;
                    for (const auto& [at,cell] : pavement) trial.cells.at(at) = cell;

                    auto proof = Check(trial);
                    if (proof.Count("cliff_port") || proof.Count("unpainted_height_edge"))
                        RepairElevatedBridgeShoulders(trial,proof,outsideHeads);
                    // The original route supplies the two paved approaches.
                    const auto failure = std::find_if(proof.issues.begin(),proof.issues.end(),[](const Issue& issue) {
                        return issue.hard && issue.code != "road_port" && issue.code != "highway_bridge_approach";
                    });
                    if (failure != proof.issues.end()) {
                        DiagLog("HIGHWAY-DRY-RELAY local proof %s at=%d,%d",failure->code.c_str(),failure->x,failure->y);
                        continue;
                    }
                    centers = {{shift(firstApron,enter,3+lenA/2),shift(lastApron,leave^2,3+lenB/2)}};
                    staged = std::move(trial);
                    DiagLog("HIGHWAY-DRY-RELAY staged outer=%d,%d..%d,%d shelf=%d,%d..%d,%d spans=%d,%d grade=%d bends=%d crest=%d",
                        firstApron.first,firstApron.second,lastApron.first,lastApron.second,mouthA.first,mouthA.second,mouthB.first,mouthB.second,
                        lenA,lenB,datum+4,bends,crestLength);
                    return true;
                }
            }
        }
    }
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
        HighwayBridgePlan engineered{draft,scene,{},&relayLibrary};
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

bool RandomMapGenerator::PlacePlannedHighway(const Snapshot& original, const ElevatedBridgeSurvey& survey,
    const HighwayOpenEnd* openEnd, bool additionalCrossing, bool requireCore)
{
    const bool canLeaveMap = AllowsHighwayMapExit();
    if (pavedRoadSlopesIndex_ < 0 || (!openEnd && !canLeaveMap)) return false;
    const bool canReplaceValley = config_.connectivity && globalOptions_.cliffDensity;
    enum { BuildGraph, Search, Rank, FitGrades, FitPaving, Verify, Commit };
    constexpr const char* Steps[] = {"build-graph","search","rank","fit-grades","fit-paving","verify","commit"};
    MapGenTiming::Breakdown timing(openEnd ? "highway-extension" : "highway-plan",
        MapGenTiming::NextDetailId(),Steps);
    timing.Begin(BuildGraph);

    // A cap is a native three-cell image. Opening it for a route is an
    // atomic edit on a draft, whether it is the departure or the junction.
    const auto uncoverCap = [&](Snapshot& draft,const HighwayOpenEnd& end) {
        const auto& cap = Pieces[21 + end.tile - pavedRoadEndsIndex_];
        const XY origin{end.at.first-cap.centerX,end.at.second-cap.centerY};
        for (const auto& frame : original.roadShapes.at(end.tile).frames) {
            const auto cell = draft.cells.find({origin.first+frame.x,origin.second+frame.y});
            if (cell == draft.cells.end() || cell->second.tile != end.tile
                || cell->second.sub != frame.sub || cell->second.overlay >= 0) return false;
            cell->second.tile = 0;
            cell->second.sub = 0;
            cell->second.locked = false;
        }
        return true;
    };
    Snapshot uncapped;
    if (openEnd) {
        uncapped = original;
        if (!uncoverCap(uncapped,*openEnd)) return false;
    }
    const auto& scene = openEnd ? uncapped : original;

    const HighwayCoverage coverage(size_);
    constexpr std::array<XY,4> directions{{{1,0},{0,1},{-1,0},{0,-1}}};
    const auto move = [&](XY at, int direction, int distance = 1) -> XY {
        const auto [dx,dy] = directions[direction];
        return {at.first+dx*distance,at.second+dy*distance};
    };
    struct Crossing {
        const ElevatedBridgeLayout* span;
        XY first, last;
        int direction, lastDirection, level;
        const LowBridgeSite* low = nullptr;
        const ElevatedBridgeSite* relayFirst = nullptr;
        const ElevatedBridgeSite* relayLast = nullptr;
        bool available = true;
        bool Water() const { return low || (span && span->water); }
    };
    std::vector<Crossing> crossings;
    for (const auto& span : survey.layouts) {
        using namespace MapGenWoodBridges;
        const auto& a = survey.sites[span.a];
        const auto& b = survey.sites[span.b];
        const auto& end = Heads[a.direction];
        const auto first = ApproachCell(end,a.head.x,a.head.y,0,0);
        const auto last = ApproachCell(Heads[b.direction],b.head.x,b.head.y,0,0);
        const bool alongX = end.dx != 0;
        const int depth = coverage.Depth(alongX,alongX ? first.second : first.first,
            alongX ? first.first : first.second,alongX ? last.first : last.second);
        if (openEnd || depth >= coverage.interior/2) crossings.push_back({&span,first,last,!alongX,2+!alongX,a.head.datum+4});
    }
    if (!requireCore && !openEnd && !additionalCrossing && std::none_of(crossings.begin(),crossings.end(),[](const Crossing& crossing) {
        return !crossing.Water();
    })) return false;

    // A through route can climb onto a shelf on one leg and cross water on
    // another. Put the surveyed low bridges in the same graph as the native
    // openings, instead of giving them an independent road allocation.
    auto lows = (requireCore || openEnd) && GetWaterAmount() > 0
        ? SurveyLowBridges(true,LowBridgeApproach::Paved) : std::vector<LowBridgeSite>{};
    if (openEnd && config_.connectivity && GetWaterAmount() > 0) {
        const auto facing = SurveyLowBridges(true,LowBridgeApproach::Paved,nullptr,nullptr,openEnd);
        for (const auto& site : facing)
            if (std::none_of(lows.begin(),lows.end(),[&](const auto& prior) {
                return std::tie(prior.x,prior.y,prior.dx,prior.dy,prior.length)
                    == std::tie(site.x,site.y,site.dx,site.dy,site.length);
            })) lows.push_back(site);
    }
    for (const auto& low : lows) {
        const bool alongX = low.dx != 0;
        const int line = alongX ? low.y+1 : low.x+1;
        const int station = alongX ? low.x : low.y;
        crossings.push_back({nullptr,OnLine(alongX,station-1,line),OnLine(alongX,station+low.length+1,line),
            !alongX,2+!alongX,low.level,&low});
    }
    if (canReplaceValley && (requireCore || openEnd)) {
        // Opposing highland heads may have no legal single span. Offer a
        // bounded relay link on their shared bearing and fit its plateau
        // and both decks only if the path actually uses this transfer.
        using Mouth = std::pair<XY,const ElevatedBridgeSite*>;
        std::map<std::tuple<int,int,int>,std::array<std::vector<Mouth>,2>> mouths;
        for (const auto& site : survey.sites) {
            if (site.direction >= 4) continue;
            const auto& head = MapGenWoodBridges::Heads[site.direction];
            const auto apron = MapGenWoodBridges::ApproachCell(head,site.head.x,site.head.y,0,0);
            const int axis = head.dx == 0;
            const int line = axis ? apron.first : apron.second;
            const int side = head.dx+head.dy < 0;
            mouths[{axis,line,site.head.datum+4}][side].emplace_back(apron,&site);
        }
        for (const auto& [key,ends] : mouths) {
            const int axis = std::get<0>(key), level = std::get<2>(key);
            for (const auto& [first,nearSite] : ends[0]) {
                const Mouth* best = nullptr;
                int distance = 85;
                for (const auto& farMouth : ends[1]) {
                    const int span = axis ? farMouth.first.second-first.second : farMouth.first.first-first.first;
                    if (span < 23 || span >= distance) continue;
                    if (std::any_of(survey.layouts.begin(),survey.layouts.end(),[&](const auto& layout) {
                        return &survey.sites[layout.a] == nearSite && &survey.sites[layout.b] == farMouth.second;
                    })) continue;
                    distance = span;
                    best = &farMouth;
                }
                if (best) crossings.push_back({nullptr,first,best->first,axis,axis+2,level,nullptr,nearSite,best->second});
            }
        }
    }

    const int side = size_.workSide;
    const int count = side*side;
    const auto inside = [&](XY at) { return at.first >= 0 && at.second >= 0 && at.first < side && at.second < side; };
    const auto index = [=](XY at) { return at.first+side*at.second; };
    const auto node = [&](XY at, int direction) { return index(at)*4+direction; };
    const int routeNodes = count*4;
    const auto point = [=](int n) -> XY { return {(n%routeNodes/4)%side,n%routeNodes/4/side}; };
    std::vector<const Cell*> cells(count,nullptr);
    for (const auto& [at,cell] : scene.cells) cells[index(at)] = &cell;
    const auto cellAt = [&](XY at) -> const Cell* { return inside(at) ? cells[index(at)] : nullptr; };
    const auto present = [&](XY at) { return cellAt(at) != nullptr; };
    const auto shore = HighwayShoreLevels(scene,side);
    const auto readGround = [&](XY at,const Cell& cell,bool bridgeApron = false) -> RoadSurface {
        if (cell.locked || cell.overlay >= 0 || scene.shapes.count(cell.tile) || scene.roadShapes.count(cell.tile)
            || IsStartBuildingApron(at.first,at.second)
            || (scene.terrainObjects && scene.terrainObjects->count(at))
            || (!bridgeApron && HighwayNeedsShoreSetback(cell.level,shore[index(at)]))) return {};
        const auto* frame = TileCellAttrAt(cell.tile,cell.sub);
        if (!frame || !frame->hasFrame || frame->rampType > 4
            || !(scene.wheelLandMask & (1u << LandTypeFromTerrainType(frame->terrainType)))) return {};
        return {cell.level,frame->rampType};
    };
    std::vector<RoadSurface> ground(count);
    for (const auto& [at,cell] : scene.cells) ground[index(at)] = readGround(at,cell);
    const auto surface = [&](XY at) { return inside(at) ? ground[index(at)] : RoadSurface{}; };
    std::array<std::vector<uint8_t>,2> parallelRoom{{std::vector<uint8_t>(count),std::vector<uint8_t>(count)}};
    if (additionalCrossing) for (const auto& run : HighwayCenterlineRuns(scene)) {
        constexpr int clearance = HighwayWidth+ParallelClearCells;
        auto& blocked = parallelRoom[!run.alongX];
        for (int lane = -clearance+1; lane < clearance; ++lane) {
            if (!lane) continue;
            for (int i = run.first; i <= run.last; ++i) {
                const auto at = OnLine(run.alongX,i,run.line+lane);
                if (inside(at)) blocked[index(at)] = 1;
            }
        }
    }
    std::array<std::vector<RoadSurface>,2> rows{{std::vector<RoadSurface>(count),std::vector<RoadSurface>(count)}};
    for (const auto& [at,cell] : scene.cells) for (int axis : {0,1}) {
        const auto i = index(at);
        if (!parallelRoom[axis][i])
            rows[axis][i] = HighwayRow(axis == 0,axis ? at.first : at.second,axis ? at.second : at.first,surface);
    }
    std::map<int,HighwayOpenEnd> joins;
    std::set<XY> joinPositions;
    if (openEnd) for (const auto& [origin,cell] : scene.cells) {
        if (cell.sub || !InSet(cell.tile,pavedRoadEndsIndex_,4)) continue;
        const auto& cap = Pieces[21+cell.tile-pavedRoadEndsIndex_];
        const int outward = (cap.road.front().direction/2+1)%4;
        const XY at{origin.first+cap.centerX,origin.second+cap.centerY};
        const int span = std::abs(at.first-openEnd->at.first)+std::abs(at.second-openEnd->at.second);
        if (span < 2 || span > 80 || !inside(at)) continue;
        const auto& art = original.roadShapes.at(cell.tile);
        if (!std::all_of(art.frames.begin(),art.frames.end(),[&](const Frame& part) {
            const auto* f = cellAt({origin.first+part.x,origin.second+part.y});
            return f && f->tile == cell.tile && f->sub == part.sub && f->level == cell.level && f->overlay < 0;
        })) continue;
        const int arrival = outward ^ 2;
        joins.emplace(node(at,arrival),HighwayOpenEnd{at,outward,cell.tile});
        joinPositions.insert(at);
        rows[arrival%2][index(at)] = {cell.level,0};
    }
    std::set<XY> lowAprons;
    for (const auto& span : crossings) if (span.low) {
        const int axis = span.direction;
        for (const auto at : {span.first,span.last}) {
            if (!inside(at) || parallelRoom[axis][index(at)]) continue;
            const auto apron = HighwayRow(axis == 0,axis ? at.first : at.second,axis ? at.second : at.first,
                [&](XY lane) { const auto* c = cellAt(lane); return c ? readGround(lane,*c,true) : RoadSurface{}; });
            if (!apron.Flat() || apron.level != span.level) continue;
            rows[axis][index(at)] = apron;
            for (int lane = -1; lane <= 1; ++lane) lowAprons.insert(move(at,axis+1,lane));
        }
    }
    const auto row = [&](XY at,int direction) {
        return inside(at) ? rows[direction%2][index(at)] : RoadSurface{};
    };

    struct Opening {
        XY upper;
        int direction, length;
        bool available = true;
    };
    struct Corner { XY origin; int tile, level; };
    struct Transfer { int to, cost, feature; }; // Nonnegative feature is a ramp, below -1 is a corner.
    std::vector<Opening> openings;
    std::vector<Corner> corners;
    std::vector<std::vector<Transfer>> links(count*4);
    std::array<std::vector<int>,4> entries;
    for (const auto& [at,cell] : scene.cells) {
        const auto [x,y] = at;
        const std::array<int,4> depth{{x-y-coverage.left,coverage.right-x+y,x+y-coverage.top,coverage.bottom-x-y}};
        const auto nearest = std::min_element(depth.begin(),depth.end());
        for (int d = 0; d < 4; ++d) {
            const auto here = row(at,d);
            if (!here.Flat()) continue;
            const bool alongX = d%2 == 0;
            const int line = alongX ? y : x, station = alongX ? x : y;
            const int sign = alongX ? directions[d].first : directions[d].second;
            if (canLeaveMap && (openEnd || requireCore || here.level == scene.baseLevel) && *nearest < 5
                && HighwayEdgeReach(alongX,line,station,-sign,here.level,surface,present) >= 0) {
                const int edge = static_cast<int>(nearest-depth.begin());
                const auto [dx,dy] = directions[d];
                const int inward = edge < 2 ? dx-dy : dx+dy;
                if (inward == (edge%2 == 0 ? 1 : -1)) entries[edge].push_back(node(at,d));
            }

            // Each turn jumps from one full road row to the next. The
            // native bend image owns the space between those rows.
            for (int delta : {1,3}) {
                const int next = (d+delta)%4;
                const int in = (d+2)%4;
                const auto& piece = Pieces[HighwayBendSlot(in == 0 || next == 0,in == 1 || next == 1)];
                const XY origin{x-piece.centerX,y-piece.centerY};
                const auto beforeTurn = (in+1)%4*2;
                const auto& inPort = piece.road[piece.road[0].direction == beforeTurn ? 0 : 1];
                const auto& outPort = piece.road[piece.road[0].direction == beforeTurn ? 1 : 0];
                const auto first = move({origin.first+inPort.x,origin.second+inPort.y},in);
                const auto last = move({origin.first+outPort.x,origin.second+outPort.y},next);
                if (row(first,d).level != here.level || !row(first,d).Flat()
                    || row(last,next).level != here.level || !row(last,next).Flat()) continue;
                const int tile = pavedRoadsIndex_+piece.slot;
                const auto art = scene.roadShapes.find(tile);
                if (art == scene.roadShapes.end() || !std::all_of(art->second.frames.begin(),art->second.frames.end(),
                    [&](const Frame& f) {
                        const auto base = surface({origin.first+f.x,origin.second+f.y});
                        return base.Flat() && base.level == here.level;
                    })) continue;
                links[node(first,d)].push_back({node(last,next),CellsPerBend+4,-2-static_cast<int>(corners.size())});
                corners.push_back({origin,tile,here.level});
            }

            if (here.level < 4 || row(move(at,d,-1),d).level != here.level) continue;
            bool wall = false;
            for (int length = 1; length <= (openEnd ? 10 : 8); ++length) {
                const auto next = move(at,d,length);
                const auto nextRow = row(next,d);
                if (length >= 5 && wall && nextRow.Flat() && nextRow.level == here.level-4
                    && row(move(next,d),d).Flat() && row(move(next,d),d).level == nextRow.level) {
                    const int id = static_cast<int>(openings.size());
                    // Among equivalent routes, prefer openings that need
                    // fewer rows rebuilt beyond the native four-step ramp.
                    const int cost = length + 7 + (requireCore ? length-5 : 0);
                    links[node(at,d)].push_back({node(next,d),cost,id});
                    links[node(next,(d+2)%4)].push_back({node(at,(d+2)%4),cost,id});
                    openings.push_back({at,d,length});
                    break;
                }
                bool fits = true;
                for (int lane = -1; lane <= 1; ++lane) {
                    const auto* c = cellAt(move(next,(d+1)%4,lane));
                    if (!c || c->locked || c->overlay >= 0 || c->waterfallPlane
                        || c->level < here.level-4 || c->level > here.level) {
                        fits = false;
                        break;
                    }
                    const auto art = scene.shapes.find(c->tile);
                    if (art == scene.shapes.end()) continue;
                    if (art->second.kind != Kind::Cliff && art->second.kind != Kind::Ramp) {
                        fits = false;
                        break;
                    }
                    wall = true;
                }
                if (!fits) break;
            }
        }
    }

    // Other surveyed decks are available along either approach. A route can
    // cross successive valleys when the native bridgeheads fit on its line.
    const int bridgeFeature = static_cast<int>(openings.size());
    const auto available = [&](int feature) {
        if (feature < 0) return true;
        return feature < bridgeFeature ? openings[feature].available : crossings[feature-bridgeFeature].available;
    };
    for (size_t id = 0; id < crossings.size(); ++id) {
        const auto& deck = crossings[id];
        const int d = deck.direction;
        const auto a = row(deck.first,d), b = row(deck.last,d);
        if (!a.Flat() || !b.Flat() || a.level != deck.level || b.level != deck.level) continue;
        const int length = std::abs(deck.first.first-deck.last.first)+std::abs(deck.first.second-deck.last.second);
        const int cost = length + (deck.relayFirst ? 34 : 2);
        const int feature = bridgeFeature + static_cast<int>(id);
        links[node(deck.first,d)].push_back({node(deck.last,d),cost,feature});
        links[node(deck.last,d+2)].push_back({node(deck.first,d+2),cost,feature});
    }
    // Search from all eligible entries of each map side at once.
    struct PathCell { int distance, prior, feature, crossings, bends, mountain; };
    using Path = std::vector<std::pair<int,int>>;
    constexpr int Unreachable = 10000000;
    std::array<std::vector<PathCell>,4> paths;
    const auto search = [&](size_t edge) {
        auto& path = paths[edge];
        // Keep an approach with a cliff crossing even when a shorter flat
        // route reaches the same row. The ordinary distance alone used to
        // discard the crossing before it could receive a native fit.
        path.assign(routeNodes*(requireCore ? 2 : 1),{Unreachable,-1,-1,0,0,0});
        using Visit = std::pair<int,int>;
        std::priority_queue<Visit,std::vector<Visit>,std::greater<Visit>> queue;
        const auto enter = [&](int start) {
            path[start].distance = 0;
            queue.emplace(0,start);
        };
        if (openEnd) enter(node(openEnd->at,openEnd->direction));
        else for (int start : entries[edge]) enter(start);
        while (!queue.empty()) {
            const auto [distance,current] = queue.top();
            queue.pop();
            if (path[current].distance != distance) continue;
            const auto relax = [&](int to,int cost,int feature) {
                const bool slope = feature == -1 && row(point(to),to%4).slope;
                const bool crossesGrade = feature >= 0 || slope;
                const bool mountain = feature >= 0 && (feature < bridgeFeature || !crossings[feature-bridgeFeature].Water());
                if (requireCore && (current >= routeNodes || mountain || slope)) to += routeNodes;
                if (path[to].distance <= distance+cost) return;
                path[to] = {distance+cost,current,feature,
                    path[current].crossings+crossesGrade,path[current].bends+(feature < -1),path[current].mountain+mountain};
                queue.emplace(distance+cost,to);
            };
            const int d = current%4;
            const auto at = point(current);
            if (joinPositions.count(at)) continue;
            const auto forward = move(at,d);
            if (row(forward,d).Follows(row(at,d),d < 2 ? 1 : -1)) relax(node(forward,d),1,-1);
            for (const auto& link : links[current%routeNodes])
                if (available(link.feature)) relax(link.to,link.cost,link.feature);
        }
    };
    const auto approach = [&](int edge,int endpoint) {
        Path result;
        for (int n = endpoint; n >= 0; n = paths[edge][n].prior)
            result.emplace_back(n,paths[edge][n].feature);
        std::reverse(result.begin(),result.end());
        return result;
    };
    struct Route {
        size_t crossing;
        int edge, score;
        int target = -1, clip = -1, lastEdge = -1;
        bool join = false;
    };
    const auto existingNetworks = joins.empty() ? size_t{0} : HighwayNetworks(original).size();
    std::set<std::pair<size_t,int>> rejected;
    std::set<int> rejectedEnds;
    std::map<int,TerrainCells::Entries> rampFits;
    // An incomplete native image has both a missing frame and a survivor
    // that identifies the original owner. Keep those exact witnesses for
    // subsequent drafts without scanning the rest of the map again.
    std::set<std::tuple<XY, XY, int, int, int>> incompleteImages;
    std::set<std::tuple<XY,XY,int>> unfittedRelays;
    const auto endNode = [&](const Crossing& span,bool farEnd) {
        return farEnd ? node(span.last,span.lastDirection) : node(span.first,span.direction);
    };
    // These are mouths for the exact slopes in the selected route. A
    // continuation from an existing cap can traverse the same dry valley.
    std::map<std::tuple<XY,int,int>,const ElevatedBridgeSite*> dryHeads;
    if (canReplaceValley) for (const auto& site : survey.sites) {
        if (site.direction >= 4) continue;
        const auto& head = MapGenWoodBridges::Heads[site.direction];
        const auto at = MapGenWoodBridges::ApproachCell(head,site.head.x,site.head.y,0,0);
        const int direction = (head.dx == 0) + (head.dx+head.dy < 0 ? 2 : 0);
        dryHeads.emplace(std::make_tuple(at,direction,site.head.datum+4),&site);
    }
    constexpr int RelayFeature = (std::numeric_limits<int>::max)();
    struct ValleyTrial {
        Snapshot terrain;
        Path road;
        std::array<XY,2> centers;
        XY a, b;
        int arm, bends;
    };
    const auto isOpening = [&](int feature) { return feature >= 0 && feature < bridgeFeature; };
    const auto substituteValley = [&](const Path& path,int arm,int failedOpening) -> std::optional<ValleyTrial> {
        if (dryHeads.empty()) return {};
        const auto height = [&](size_t i) { return row(point(path[i].first),path[i].first%4).level; };
        const auto at = [&](size_t i) { return point(path[i].first); };
        struct Cut { size_t high, low; int direction, feature, length; };
        const auto cutAt = [&](size_t i,bool down) -> std::optional<Cut> {
            if (i+1 >= path.size() || !row(at(i),path[i].first%4).Flat()) return {};
            const int feature = path[i+1].second;
            if (isOpening(feature)) {
                const auto& cut = openings[feature];
                const size_t high = down ? i : i+1, low = down ? i+1 : i;
                if (cut.upper == at(high) && height(high) == height(low)+4)
                    return Cut{high,low,cut.direction,feature,cut.length};
                return {};
            }
            // Existing terrain ramps arrive as ordinary graph steps. The
            // same four consecutive slope rows define the original cut.
            constexpr size_t GradeRows = 4;
            const int direction = path[i].first%4;
            if (i+GradeRows+1 >= path.size()) return {};
            for (size_t step = 1; step <= GradeRows; ++step) {
                if (path[i+step].second != -1 || path[i+step].first%4 != direction || !row(at(i+step),direction).slope)
                    return {};
            }
            const size_t end = i+GradeRows+1;
            const size_t high = down ? i : end, low = down ? end : i;
            if (path[end].second != -1 || !row(at(end),direction).Flat() || height(high) != height(low)+4) return {};
            return Cut{high,low,down ? direction : direction^2,-1,1};
        };
        struct Mouth { size_t rowIndex; int towardValley; const ElevatedBridgeSite* site; };
        const auto headFor = [&](const Cut& cut,int side) {
            const auto index = cut.high;
            const XY start = at(index);
            const int level = height(index);
            const int alongRoad = side < 0 ? cut.direction : cut.direction^2;
            for (int distance = 0; distance <= BridgeApron; ++distance) {
                const auto offset = static_cast<ptrdiff_t>(index)+side*distance;
                if (offset < 0 || static_cast<size_t>(offset) >= path.size()) break;
                const size_t i = static_cast<size_t>(offset);
                if (at(i) != move(start,cut.direction,-distance) || height(i) != level
                    || path[i].first%4 != alongRoad) break;
                const auto head = dryHeads.find({at(i),cut.direction,level});
                if (head != dryHeads.end()) return Mouth{i,0,head->second};
            }
            // A ramp kit can start several flat rows before its cliff.
            // Restore those rows along the planned line up to the actual mouth.
            for (int distance = 1; distance < cut.length; ++distance) {
                const auto apron = move(start,cut.direction,distance);
                const auto floor = row(apron,alongRoad);
                if (!floor.Flat() || floor.level != level) break;
                const auto head = dryHeads.find({apron,cut.direction,level});
                if (head != dryHeads.end()) return Mouth{index,distance,head->second};
            }
            return Mouth{index,0,nullptr};
        };
        for (size_t i = 0; i+1 < path.size(); ++i) {
            const auto down = cutAt(i,true);
            if (!down) continue;
            size_t j = down->low;
            while (j+1 < path.size() && path[j+1].second < 0 && height(j+1) == height(down->low)
                && row(at(j+1),path[j+1].first%4).Flat()) ++j;
            const auto up = cutAt(j,false);
            if (!up || height(up->high) != height(down->high)
                || (failedOpening >= 0 && down->feature != failedOpening && up->feature != failedOpening)) continue;
            const auto [a,apronA,headA] = headFor(*down,-1);
            const auto [b,apronB,headB] = headFor(*up,1);
            if (!headA || !headB) {
                DiagLog("HIGHWAY-VALLEY planned cuts at=%d,%d..%d,%d missing-native-mouth=%d,%d",
                    at(down->high).first,at(down->high).second,at(up->high).first,at(up->high).second,!headA,!headB);
                continue;
            }
            const int direction = down->direction;
            const int out = up->direction^2;
            const auto start = move(at(a),direction,apronA), finish = move(at(b),out^2,apronB);
            DiagLog("HIGHWAY-VALLEY planned dip outer=%d,%d..%d,%d low=%d down=%d up=%d",
                start.first,start.second,finish.first,finish.second,height(down->low),down->feature,up->feature);
            if (failedOpening < 0) {
                const auto [left,right] = (std::minmax)(start,finish);
                const auto salt = CoordHash(right.first,right.second,config_.mapRngSeed ^ 0x4D1A95u);
                if (CoordHash(left.first,left.second,salt)%3 != 0) {
                    DiagLog("HIGHWAY-VALLEY keeping slopes at=%d,%d..%d,%d choice=seeded",
                        start.first,start.second,finish.first,finish.second);
                    continue;
                }
            }
            const bool x = direction%2 == 0;
            int bendStation = -1;
            if (direction == out) for (size_t k = down->low+1; k <= j; ++k) {
                if ((path[k].first%2 == 0) == x) continue;
                bendStation = x ? at(k).first : at(k).second;
                break;
            }
            const bool shifted = x ? start.second != finish.second : start.first != finish.first;
            const int bends = direction%2 != out%2 ? 1 : direction == out && shifted ? 2 : 0;
            ValleyTrial trial{{},{},{},start,finish,arm,bends};
            const auto key = std::make_tuple(start,finish,bendStation);
            if (unfittedRelays.count(key)) continue;
            if (!StageDryValleyRelay(scene,*headA,*headB,bendStation,trial.terrain,trial.centers)) {
                unfittedRelays.insert(key);
                DiagLog("HIGHWAY-VALLEY no relay fit at=%d,%d..%d,%d",start.first,start.second,finish.first,finish.second);
                continue;
            }
            trial.road.insert(trial.road.end(),path.begin(),path.begin()+a+1);
            for (int step = 1; step <= apronA; ++step)
                trial.road.emplace_back(node(move(at(a),direction,step),direction),-1);
            trial.road.emplace_back(node(finish,out),RelayFeature);
            for (int step = 1; step <= apronB; ++step)
                trial.road.emplace_back(node(move(finish,out,step),out),-1);
            trial.road.insert(trial.road.end(),path.begin()+b+1,path.end());
            return trial;
        }
        return {};
    };
    const auto findVariant = [&](const Path& first,const Path& last,int failedOpening) {
        auto variant = substituteValley(first,0,failedOpening);
        if (variant) return variant;
        return substituteValley(last,1,failedOpening);
    };
    const auto fitRoute = [&](const auto& self,const Route& route,const Path& firstPath,const Path& lastPath,
        const ValleyTrial* variant,int& missingOpening,bool gradeFallback) -> bool {
        const bool singlePath = openEnd || additionalCrossing || requireCore;
        const auto* crossing = singlePath ? nullptr : &crossings[route.crossing];
        timing.Begin(FitGrades);
        const auto& first = variant && variant->arm == 0 ? variant->road : firstPath;
        const auto& last = variant && variant->arm == 1 ? variant->road : lastPath;
        const auto distance = [](XY a,XY b) { return std::abs(a.first-b.first)+std::abs(a.second-b.second); };
        int length = crossing ? distance(crossing->first,crossing->last)+1 : 1;
        int bends = variant ? variant->bends : 0;
        for (const auto* path : {&first,&last}) for (size_t i = 1; i < path->size(); ++i) {
            length += distance(point((*path)[i-1].first),point((*path)[i].first));
            bends += (*path)[i].second < -1;
        }
        if (!openEnd && (length < bends*CellsPerBend
            || (!additionalCrossing && length < 2*coverage.interior))) return false;
        std::vector<size_t> usedDecks;
        if (crossing) usedDecks.push_back(route.crossing);
        std::vector<int> needed;
        for (const auto* path : {&first,&last}) for (const auto& [n,feature] : *path) {
            if (feature == RelayFeature) continue;
            if (feature >= bridgeFeature) {
                const size_t id = feature-bridgeFeature;
                if (std::find(usedDecks.begin(),usedDecks.end(),id) != usedDecks.end()) return false;
                usedDecks.push_back(id);
            } else if (feature >= 0 && std::find(needed.begin(),needed.end(),feature) == needed.end()) {
                needed.push_back(feature);
            }
        }
        Snapshot graded;
        const Snapshot* supports = variant ? &variant->terrain : &scene;
        for (int id : needed) {
            const auto& opening = openings[id];
            if (!opening.available) {
                missingOpening = id;
                return false;
            }
            auto fit = rampFits.find(id);
            if (fit == rampFits.end()) {
                const auto [dx,dy] = directions[opening.direction];
                Snapshot verified;
                TerrainCells::Entries patch;
                const CellStruct down{static_cast<int16_t>(dx),static_cast<int16_t>(dy)};
                // A bank may fit three traffic lanes without space for a
                // displaced wide flank. The alternate is confined to
                // joining or extending an existing paved route.
                if (!StageHighwayDescent(scene,opening.upper,down,opening.length-5,verified,true,&patch)
                    && (!openEnd || !StageCliffDescentVariant(scene,opening.upper,down,opening.length-5,
                        verified,true,&patch,3,0,0))) {
                    missingOpening = id;
                    return false;
                }
                fit = rampFits.emplace(id,std::move(patch)).first;
            }
            if (supports != &graded) {
                graded = *supports;
                supports = &graded;
            }
            for (const auto& [at,cell] : fit->second) {
                if (variant) {
                    const auto& valley = variant->terrain.cells.at(at);
                    const auto& old = scene.cells.at(at);
                    if (std::tie(valley.tile,valley.sub,valley.level,valley.ramp,valley.overlay)
                        != std::tie(old.tile,old.sub,old.level,old.ramp,old.overlay)) return false;
                }
                graded.cells.at(at) = cell;
            }
        }

        timing.Begin(FitPaving);
        std::vector<const ElevatedBridgeSite*> heads;
        for (size_t id : usedDecks) if (const auto* span = crossings[id].span) {
            heads.push_back(&survey.sites[span->a]);
            heads.push_back(&survey.sites[span->b]);
        }
        Snapshot draft;
        if (heads.empty() && supports == &graded) {
            // StampHighwayImage collects sparse paving separately. All ground
            // queries finish before those entries are written into the draft.
            draft = std::move(graded);
            supports = &draft;
        } else if (heads.empty()) draft = *supports;
        else if (!StageElevatedHeads(*supports,heads,draft)) return false;
        std::vector<XY> relayCenters;
        for (size_t id : usedDecks) {
            const auto& span = crossings[id];
            if (span.low) {
                const auto& low = *span.low;
                if (!StagePavedLowDeck(draft,{low.x,low.y},span.direction == 0,low.length,[&](XY at,const Cell& cell) {
                    return !cell.locked || (!cell.waterfallPlane && IsWetSurface(scene,cell)
                        && !IsHighWoodBridgeClearance(at.first,at.second));
                })) { missingOpening = bridgeFeature+static_cast<int>(id); return false; }
            } else if (span.relayFirst) {
                std::array<XY,2> centers;
                Snapshot relayed;
                if (!StageDryValleyRelay(draft,*span.relayFirst,*span.relayLast,-1,relayed,centers)) {
                    missingOpening = bridgeFeature+static_cast<int>(id);
                    return false;
                }
                draft = std::move(relayed);
                relayCenters.insert(relayCenters.end(),centers.begin(),centers.end());
            } else {
                const auto& a = survey.sites[span.span->a];
                if (!StageElevatedDeck(draft,{a.head.x+2,a.head.y+2},span.direction == 0,span.span->length,a.head.datum,true))
                    return false;
            }
        }
        RoadEdits paving;
        const HighwayOpenEnd* joined = route.join ? &joins.at(route.target) : nullptr;
        if (joined && !uncoverCap(draft,*joined)) return false;
        const auto groundAfter = [&](XY at) -> RoadSurface {
            const bool joinRow = joined && (joined->direction%2 ? at.second == joined->at.second
                && std::abs(at.first-joined->at.first) <= 1 : at.first == joined->at.first
                && std::abs(at.second-joined->at.second) <= 1);
            const auto& terrain = joinRow ? draft.cells : supports->cells;
            const auto c = terrain.find(at);
            return c == terrain.end() ? RoadSurface{} : readGround(at,c->second,joinRow || lowAprons.count(at) != 0);
        };
        const auto pave = [&](XY at,int d,RoadSurface level,bool clip, bool end = false) {
            constexpr int ends[] = {0,3,2,1};
            const int tile = end ? pavedRoadEndsIndex_+ends[d]
                : level.slope ? pavedRoadSlopesIndex_+level.slope-1 : pavedRoadsIndex_+d%2;
            return level.level >= 0 && StampHighwayImage(draft,paving,tile,
                {at.first-(d%2),at.second-(1-d%2)},level.level,clip);
        };
        const auto terrainRow = [&](XY at,int d) {
            return HighwayRow(d%2 == 0,d%2 ? at.first : at.second,d%2 ? at.second : at.first,groundAfter);
        };
        const auto paveApproach = [&](const Path& path) {
            for (size_t i = 0; i < path.size(); ++i) {
                const int n = path[i].first, feature = path[i].second, d = n%4;
                const auto at = point(n);
                const auto land = terrainRow(at,d);
                if (feature == RelayFeature) {
                    const int prior = path[i-1].first;
                    const auto start = terrainRow(point(prior),prior%4);
                    if (!start.Flat() || !land.Flat() || start.level != land.level) return false;
                } else if (feature >= bridgeFeature) {
                    if (!land.Flat() || land.level != crossings[feature-bridgeFeature].level) return false;
                } else if (feature >= 0) {
                    const auto& opening = openings[feature];
                    const auto start = point(path[i-1].first);
                    auto prior = terrainRow(start,d);
                    for (int step = 1; step < opening.length; ++step) {
                        const auto in = move(start,d,step);
                        const auto next = terrainRow(in,d);
                        if (!next.Follows(prior,d < 2 ? 1 : -1) || !pave(in,d,next,false)) return false;
                        prior = next;
                    }
                    if (!land.Follows(prior,d < 2 ? 1 : -1)) return false;
                } else if (feature < -1) {
                    const auto& turn = corners[-2-feature];
                    const auto& art = scene.roadShapes.at(turn.tile);
                    if (!std::all_of(art.frames.begin(),art.frames.end(),[&](const Frame& frame) {
                        const auto base = groundAfter({turn.origin.first+frame.x,turn.origin.second+frame.y});
                        return base.Flat() && base.level == turn.level;
                    }) || !StampHighwayImage(draft,paving,turn.tile,turn.origin,turn.level,false)) return false;
                } else if (i && !land.Follows(terrainRow(point(path[i-1].first),d),d < 2 ? 1 : -1)) return false;
                const bool finalRow = singlePath && i+1 == path.size();
                if (!pave(at,d,land,false,finalRow && route.clip < 0 && !route.join)) return false;
                if (finalRow) for (int step = 1; step <= route.clip; ++step)
                    if (!pave(move(at,d,step),d,land,true)) return false;
                if (!openEnd && !i) {
                    const int sign = d < 2 ? 1 : -1;
                    const int clip = HighwayEdgeReach(d%2 == 0,d%2 ? at.first : at.second,
                        d%2 ? at.second : at.first,-sign,land.level,groundAfter,present);
                    if (clip < 0) return false;
                    for (int step = 1; step <= clip; ++step)
                        if (!pave(move(at,d,-step),d,land,true)) return false;
                }
            }
            return true;
        };
        if (!paveApproach(first) || !paveApproach(last)) {
            DiagLog("HIGHWAY-PLAN approach footprint rejected");
            return false;
        }
        for (const auto& [at,cell] : paving) draft.cells.at(at) = cell;
        timing.Begin(Verify);
        const auto shoulderCanEdit = [&](XY at) {
            return std::any_of(heads.begin(), heads.end(), [&](const auto* site) {
                const auto& head = site->head;
                const auto& art = draft.shapes.at(head.tile);
                constexpr int room = MapGenWoodBridges::ShoulderRepairMargin;
                return at.first >= head.x - room && at.first <= head.x + art.width + room
                    && at.second >= head.y - room && at.second <= head.y + art.height + room;
            });
        };
        for (const auto& [missing, survivor, tile, expectedSub, survivingSub] : incompleteImages) {
            const auto& gap = draft.cells.at(missing);
            const auto& frame = draft.cells.at(survivor);
            if (frame.tile == tile && frame.sub == survivingSub && (gap.tile != tile || gap.sub != expectedSub)
                && !shoulderCanEdit(missing) && !shoulderCanEdit(survivor)) {
                DiagLog("HIGHWAY-PLAN reused incomplete image at=%d,%d", missing.first, missing.second);
                return false;
            }
        }
        // Only bridge shoulders can change during the proof below. A route
        // without heads already has its final spacing. Reject it before
        // building a full native terrain audit for a known failed draft.
        if (heads.empty()) {
            const auto spacing = HighwaySpacingIssue(draft);
            if (!spacing.code.empty()) {
                DiagLog("HIGHWAY-PLAN rejected %s at=%d,%d",spacing.code.c_str(),spacing.x,spacing.y);
                return false;
            }
        }
        std::optional<Audit> proof{Check(draft)};
        if (proof->HardErrors() && !heads.empty()) RepairElevatedBridgeShoulders(draft,*proof,heads);
        const auto spacing = heads.empty() || proof->HardErrors() ? Issue{} : HighwaySpacingIssue(draft);
        // Cached local cuts were each fitted against the same input. Only
        // the combined draft can see the other new outlets and their wall.
        if (!proof->HardErrors() && !NewNativeCliffRampsSpaced(original,draft,*proof,
            MapGenControls::MinAdjacentCliffRampSpacing)) {
            DiagLog("HIGHWAY-PLAN rejected native ramp spacing openings=%zu",needed.size());
            return false;
        }
        if (proof->HardErrors() || !spacing.code.empty() || !WaterLandformsIntact(draft,&proof)
            || !PreservesLandAccess(original,draft)) {
            for (const auto& issue : proof->issues) {
                if (!issue.hard || issue.code != "incomplete_image" || issue.piece < 0) continue;
                const auto& owner = proof->pieces[issue.piece];
                const XY missing{issue.x, issue.y};
                for (const auto& frame : draft.shapes.at(owner.tile).frames) {
                    const XY at{owner.x + frame.x, owner.y + frame.y};
                    const auto cell = draft.cells.find(at);
                    if (cell == draft.cells.end() || cell->second.tile != owner.tile || cell->second.sub != frame.sub)
                        continue;
                    incompleteImages.emplace(missing, at, owner.tile, issue.expected, frame.sub);
                    break;
                }
            }
            const auto failure = std::find_if(proof->issues.begin(),proof->issues.end(),
                [](const Issue& issue) { return issue.hard; });
            if (failure != proof->issues.end()) DiagLog("HIGHWAY-PLAN rejected %s at=%d,%d",
                failure->code.c_str(),failure->x,failure->y);
            else if (!spacing.code.empty()) DiagLog("HIGHWAY-PLAN rejected %s at=%d,%d",
                spacing.code.c_str(),spacing.x,spacing.y);
            return false;
        }
        const auto start = point(first.front().first), finish = point(singlePath ? route.target : last.front().first);
        // Entrances used for rendering and the partition proof can be in
        // the physical margin. Verify access from the first painted row
        // inside LocalSize at each end of the same road.
        const auto playableTerminal = [&](const Path& path, bool reverse) {
            for (size_t i = 0; i < path.size(); ++i) {
                const auto at = point(path[reverse ? path.size()-i-1 : i].first);
                const auto cell = draft.cells.find(at);
                if (cell != draft.cells.end() && InsideLocalSize(draft,at,cell->second)) return at;
            }
            return XY{-1,-1};
        };
        const WheelNetwork travel(draft,OccupiedLandCells(draft),false,false);
        const int component = travel.Component(playableTerminal(first,false));
        const auto playableFinish = singlePath ? playableTerminal(first,true) : playableTerminal(last,false);
        if (component < 0 || travel.Component(playableFinish) != component || std::any_of(usedDecks.begin(),usedDecks.end(),[&](size_t id) {
            const auto& span = crossings[id];
            return travel.Component(span.first) != component || travel.Component(span.last) != component;
        }) || (variant && (travel.Component(variant->a) != component || travel.Component(variant->b) != component)))
            return false;
        const auto division = requireCore ? FindBalancedHighway(draft,true) : HighwayDivision{};
        if (requireCore && !division.Balanced()) return false;
        const auto networks = HighwayNetworks(draft);
        if (route.join && networks.size() >= existingNetworks) return false;
        if (!openEnd && requireCore && networks.size() != 1) {
            DiagLog("HIGHWAY-PLAN rejected disconnected centerline components=%zu",networks.size());
            return false;
        }
        // Finish proving the ordinary route before selecting its local
        // alternative. A failed optional fit leaves this route available.
        if (!variant && canReplaceValley) if (auto option = findVariant(firstPath,lastPath,-1)) {
            int unplaced = -1;
            if (self(self,route,firstPath,lastPath,&*option,unplaced,false)) return true;
        }
        timing.Begin(Commit);
        ApplyTerrainConnectionChanges(draft);
        for (const auto& [at,cell] : draft.cells) {
            const auto& prior = original.cells.at(at);
            if ((variant || !relayCenters.empty()) && draft.roadShapes.count(cell.tile)
                && std::tie(prior.tile,prior.sub) != std::tie(cell.tile,cell.sub)) {
                protectedLandRouteCells_.insert(at);
                WorkAt(at.first,at.second).Byte(69) = 1;
            }
            if (cell.overlay == prior.overlay && cell.overlayData == prior.overlayData) continue;
            auto* live = GetCellAt(at.first,at.second);
            live->OverlayTypeIndex = cell.overlay;
            live->OverlayData = static_cast<uint8_t>(cell.overlayData);
            WorkAt(at.first,at.second).Byte(69) = 1;
        }
        for (size_t id : usedDecks) {
            const auto& span = crossings[id];
            if (span.relayFirst) continue;
            if (span.low) {
                const auto center = move(span.first,span.direction,(span.low->length+2)/2);
                placedBridges_.push_back({static_cast<int16_t>(center.first),static_cast<int16_t>(center.second)});
                DiagLog("HIGHWAY-PLAN low deck apron=%d,%d..%d,%d rows=%d",
                    span.first.first,span.first.second,span.last.first,span.last.second,span.low->length);
                continue;
            }
            const auto& head = survey.sites[span.span->a].head;
            const auto center = move({head.x+2,head.y+2},span.direction,span.span->length/2);
            placedBridges_.push_back({static_cast<int16_t>(center.first),static_cast<int16_t>(center.second)});
            DiagLog("HIGHWAY-PLAN deck apron=%d,%d..%d,%d rows=%d water=%d river-valley=%d",
                span.first.first,span.first.second,span.last.first,span.last.second,span.span->length,
                span.span->water,span.span->banks.first != nullptr);
        }
        if (variant) relayCenters.insert(relayCenters.end(),variant->centers.begin(),variant->centers.end());
        if (!relayCenters.empty()) {
            for (const auto at : relayCenters)
                placedBridges_.push_back({static_cast<int16_t>(at.first),static_cast<int16_t>(at.second)});
            for (const auto& ends : BridgeRepairSpans(draft)) {
                const auto a = ends[0].center, b = ends[1].center;
                if (std::any_of(relayCenters.begin(),relayCenters.end(),[&](XY at) {
                    return at.first >= (std::min)(a.first,b.first) && at.first <= (std::max)(a.first,b.first)
                        && at.second >= (std::min)(a.second,b.second) && at.second <= (std::max)(a.second,b.second);
                })) {
                    protectedLandRouteCells_.insert(a);
                    protectedLandRouteCells_.insert(b);
                }
            }
            if (variant) DiagLog("HIGHWAY-DRY-RELAY built outer=%d,%d..%d,%d bends=%d choice=%s core=%d",
                variant->a.first,variant->a.second,variant->b.first,variant->b.second,variant->bends,
                gradeFallback ? "unavailable-slope" : "seeded", requireCore);
            else DiagLog("HIGHWAY-DRY-RELAY built links=%zu choice=through-route core=%d",relayCenters.size()/2,requireCore);
        }
        if (requireCore) protectedLandRouteCells_.insert(division.centerline.begin(),division.centerline.end());
        ProtectWoodBridgeLandings();
        for (const auto& [at,cell] : paving) {
            protectedLandRouteCells_.insert(at);
            WorkAt(at.first,at.second).Byte(69) = 1;
        }
        for (const auto* site : heads) protectedLandRouteCells_.insert(
            WoodBridgeRepairEnd(site->head,MapGenWoodBridges::Heads[site->direction]).center);
        if (!openEnd) for (const auto* path : {&first,&last}) {
            for (size_t i = 0; i < path->size();) {
                size_t end = i+1;
                const int d = (*path)[i].first%4;
                while (end < path->size() && (*path)[end].second >= -1
                    && (*path)[end].second != RelayFeature) ++end;
                const auto from = point((*path)[i].first), to = point((*path)[end-1].first);
                const bool xAxis = d%2 == 0;
                const int begin = xAxis ? from.first : from.second, stop = xAxis ? to.first : to.second;
                const bool open = i == 0;
                elevatedHighwayGuides_.push_back({xAxis,xAxis ? from.second : from.first,
                    (std::min)(begin,stop),(std::max)(begin,stop),open && d < 2,open && d >= 2});
                i = end;
            }
        }
        if (requireCore) DiagLog("HIGHWAY-CORE planned start=%d,%d end=%d,%d openings=%zu spans=%zu relay=%d area=%d,%d",
            start.first,start.second,finish.first,finish.second,needed.size(),usedDecks.size(),variant != nullptr,
            division.smaller,division.larger);
        else if (singlePath) DiagLog("HIGHWAY-CONTINUE start=%d,%d end=%d,%d exit=%d join=%d openings=%zu spans=%zu length=%d bends=%d",
            start.first,start.second,finish.first,finish.second,route.clip >= 0,route.join,needed.size(),usedDecks.size(),length,bends);
        else DiagLog("HIGHWAY-PLAN native dry crossing start=%d,%d end=%d,%d apron=%d,%d..%d,%d deck=%d rows=%d openings=%zu spans=%zu",
            start.first,start.second,finish.first,finish.second,crossing->first.first,crossing->first.second,
            crossing->last.first,crossing->last.second,crossing->level,crossing->span->length,needed.size(),usedDecks.size());
        for (int id : needed) {
            const auto& opening = openings[id];
            const auto lower = move(opening.upper,opening.direction,opening.length);
            DiagLog("HIGHWAY-PLAN accepted opening upper=%d,%d lower=%d,%d",
                opening.upper.first,opening.upper.second,lower.first,lower.second);
        }
        return true;
    };

    struct Fallback { Route route; Path first, last; int missing; };
    std::vector<Fallback> fallbacks;
    for (int attempt = 0; attempt < 12; ++attempt) {
        timing.Begin(Search);
        for (size_t edge = 0; edge < (openEnd ? 1 : paths.size()); ++edge) {
            const auto& path = paths[edge];
            // Disabling an opening cannot shorten a route. A search tree
            // that never chose one of the removed openings is still valid.
            if (path.empty() || std::any_of(path.begin(),path.end(),[&](const PathCell& cell) {
                return !available(cell.feature);
            })) search(edge);
        }
        timing.Begin(Rank);
        std::vector<Route> routes;
        if (requireCore) {
            std::map<std::tuple<int,int,int>,Route> endpoints;
            for (int edge = 0; edge < 4; ++edge) for (int farEdge = 0; farEdge < 4; ++farEdge) {
                if (edge == farEdge) continue;
                for (int entry : entries[farEdge]) {
                    const XY at = point(entry);
                    const int direction = (entry%4)^2;
                    const int target = node(at,direction)+routeNodes;
                    const auto& end = paths[edge][target];
                    if (end.distance >= Unreachable || (!end.mountain && end.crossings < 4)
                        || rejectedEnds.count(target*4+edge)) continue;
                    const auto path = approach(edge,target);
                    if (path.size() < 2) continue;
                    std::vector<XY> line;
                    for (const auto& step : path) {
                        const auto next = point(step.first);
                        if (!line.empty() && next.first != line.back().first && next.second != line.back().second) {
                            const auto last = line.back();
                            line.push_back(step.first%2 ? XY{next.first,last.second} : XY{last.first,next.second});
                        }
                        line.push_back(next);
                    }
                    const double share = coverage.SmallerSide(std::move(line));
                    if (share < .27) continue;
                    const int station = farEdge < 2 ? at.first+at.second : at.first-at.second+size_.mapWidth;
                    const auto key = std::make_tuple(edge,farEdge,station/(2*BridgeApron));
                    const int score = end.distance+static_cast<int>((.5-share)*coverage.interior*2);
                    const auto found = endpoints.find(key);
                    if (found != endpoints.end() && found->second.score <= score) continue;
                    const bool x = direction%2 == 0;
                    const int sign = direction < 2 ? 1 : -1;
                    const int clip = HighwayEdgeReach(x,x ? at.second : at.first,x ? at.first : at.second,sign,
                        row(at,direction).level,surface,present);
                    if (clip >= 0) endpoints.insert_or_assign(key,Route{0,edge,score,target,clip,farEdge});
                }
            }
            for (const auto& [key,route] : endpoints) routes.push_back(route);
        } else if (openEnd || additionalCrossing) {
            for (const auto& [target,end] : joins) {
                const auto& hit = paths[0][target];
                if (hit.distance >= Unreachable || rejectedEnds.count(target*4)) continue;
                routes.push_back({0,0,hit.distance-50000,target,-1,-1,true});
            }
            std::map<std::tuple<int,int,int,bool,int>,Route> endpoints;
            for (const auto& [at,cell] : scene.cells) for (int direction = 0; direction < 4; ++direction) {
                if (!row(at,direction).Flat() || joinPositions.count(at)) continue;
                const int target = node(at,direction);
                const int sign = direction < 2 ? 1 : -1;
                const int clip = canLeaveMap ? HighwayEdgeReach(direction%2 == 0,direction%2 ? at.first : at.second,
                    direction%2 ? at.second : at.first,sign,cell.level,surface,present) : -1;
                const int u = at.first-at.second, v=at.first+at.second;
                const int depth[4] = {u-coverage.left,coverage.right-u,v-coverage.top,coverage.bottom-v};
                for (int edge = 0; edge < (openEnd ? 1 : 4); ++edge) {
                    const auto& path = paths[edge][target];
                    if (path.distance >= Unreachable || rejectedEnds.count(target*4+edge)) continue;
                    int forward = depth[edge];
                    if (openEnd) {
                        const auto [dx,dy] = directions[openEnd->direction];
                        forward = (at.first-openEnd->at.first)*dx + (at.second-openEnd->at.second)*dy;
                        const int span = std::abs(at.first-openEnd->at.first)+std::abs(at.second-openEnd->at.second);
                        if (forward < 1 || span < BridgeApron || (clip < 0 && (!path.crossings || span < 2*BridgeApron))) continue;
                    } else if (!path.mountain || forward < coverage.interior) continue;
                    const int gain = openEnd ? (std::max)(0,cell.level-scene.cells.at(openEnd->at).level) : 0;
                    // A nearby map exit is a fallback for an existing
                    // cap, not a reason to ignore the climb or bridge the
                    // route could build farther into the same terrain.
                    const int edgeBonus = clip < 0 ? 0 : !openEnd || path.crossings ? 25000 : 24;
                    const int score = path.distance-4*forward-28*path.crossings-18*gain-edgeBonus;
                    const auto key = std::make_tuple(at.first/8,at.second/8,direction,clip >= 0,edge);
                    const auto current = endpoints.find(key);
                    if (current == endpoints.end() || score < current->second.score)
                        endpoints.insert_or_assign(key,Route{0,edge,score,target,clip});
                }
            }
            for (const auto& [key,route] : endpoints) routes.push_back(route);
        } else for (size_t i = 0; i < crossings.size(); ++i) {
            const auto& span = crossings[i];
            if (span.Water()) continue;
            for (int edge = 0; edge < 4; ++edge) {
                const int a = paths[edge][endNode(span,false)].distance;
                if (a >= Unreachable) continue;
                for (int lastEdge = 0; lastEdge < 4; ++lastEdge) {
                    if (lastEdge != (edge^1)
                        || rejected.count({i,edge*4+lastEdge})) continue;
                    const int b = paths[lastEdge][endNode(span,true)].distance;
                    if (b >= Unreachable) continue;
                    const int adjacentPenalty = lastEdge != (edge^1) ? coverage.interior : 0;
                    routes.push_back({i,edge,a+b-75*(span.level-scene.baseLevel)+adjacentPenalty,-1,-1,lastEdge});
                }
            }
        }
        std::stable_sort(routes.begin(),routes.end(),[](const Route& a,const Route& b) { return a.score < b.score; });
        bool recalculate = false;
        int inspected = 0;
        for (const auto& route : routes) {
            if (++inspected > (openEnd || additionalCrossing ? 16 : 8)) break;
            const bool singlePath = openEnd || additionalCrossing || requireCore;
            const auto* crossing = singlePath ? nullptr : &crossings[route.crossing];
            const auto firstPath = approach(route.edge,singlePath ? route.target : endNode(*crossing,false));
            const auto lastPath = singlePath ? Path{} : approach(route.lastEdge,endNode(*crossing,true));
            int missing = -1;
            if (fitRoute(fitRoute,route,firstPath,lastPath,nullptr,missing,false)) return true;
            if (missing >= 0) {
                if (missing >= bridgeFeature) {
                    auto& crossing = crossings[missing-bridgeFeature];
                    recalculate |= crossing.available;
                    crossing.available = false;
                    continue;
                }
                if (canReplaceValley && openEnd) {
                    fallbacks.push_back({route,firstPath,lastPath,missing});
                } else if (canReplaceValley) {
                    if (auto retry = findVariant(firstPath,lastPath,missing)) {
                        int other = -1;
                        if (fitRoute(fitRoute,route,firstPath,lastPath,&*retry,other,true)) return true;
                    }
                }
                auto& opening = openings[missing];
                if (opening.available) {
                    opening.available = false;
                    DiagLog("HIGHWAY-PLAN opening unavailable at=%d,%d dir=%d length=%d",
                        opening.upper.first,opening.upper.second,opening.direction,opening.length);
                    recalculate = true;
                }
                continue;
            }
            if (singlePath) rejectedEnds.insert(route.target*4+route.edge);
            else rejected.emplace(route.crossing,route.edge*4+route.lastEdge);
        }
        if (!recalculate) break;
    }
    // A continuation can have several alignments. An unbuildable earlier
    // slope should not outrank one whose ordinary alignment is already viable.
    for (const auto& fallback : fallbacks) {
        if (auto retry = findVariant(fallback.first,fallback.last,fallback.missing)) {
            int other = -1;
            if (fitRoute(fitRoute,fallback.route,fallback.first,fallback.last,&*retry,other,true)) return true;
        }
    }
    return false;
}

bool RandomMapGenerator::PlacePreferredElevatedHighway(const XY* plannedCrossing, const HighwayBridgePlan* engineered,
    HighwayBridgePreview* preview, bool dryOnly)
{
    const int density = MapGenControls::Percent(config_.highwayDensity);
    const uint32_t seed = CoordHash(size_.width, size_.height, config_.mapRngSeed ^ 0x9526u);
    const int quota = HighwayQuota(size_.width,size_.height,density,seed);
    const bool localTermini = UsesIslandWaterLayout(config_.landType);
    const bool allowMapExit = AllowsHighwayMapExit();
    const bool wantsIslandSplit = PrefersIslandHighwaySplit() && !engineered && !plannedCrossing && !preview;
    const bool allowLake = !dryOnly && allowMapExit && !plannedCrossing && !waterSourceCodes_.empty()
        && (engineered || seaWaterCode_ >= 0 || !lakeSourceCodes_.empty());
    // Island-specific termini do not disable native spans. The shared
    // survey enforces the connectivity policy for each pair of landings.
    const bool allowNativeSpan = !engineered && config_.connectivity
        && (plannedCrossing || (globalOptions_.cliffDensity && (!localTermini || density > 50)));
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
    const bool plansDryRoute = !localTermini && !engineered && !plannedCrossing && !preview;
    if (plansDryRoute && NeedsHighwayCliffCrossing()
        && PlacePlannedHighway(scene,survey,nullptr,false,true)) return true;
    if (survey.sites.empty() || (!allowLake && survey.layouts.empty())) {
        if (engineered) DiagLog("HIGHWAY-ENGINEERED no matching bridge art sites=%zu pairs=%zu",survey.sites.size(),survey.layouts.size());
        return false;
    }
    bool surveyedDryRoute = plansDryRoute && !allowLake;
    if (surveyedDryRoute && PlacePlannedHighway(scene,survey)) return true;
    const auto banks = engineered ? BridgeBankAreas(Snapshot{}) : MeasureBridgeBanks(scene);
    const HighwayCoverage coverage(size_);
    const auto present = [&](XY at) { return scene.cells.count(at) != 0; };
    const Snapshot* approachTerrain = &scene;
    RoadEdits plannedAprons;
    const int workSide = size_.workSide;
    const auto shoreLevels = HighwayShoreLevels(scene, workSide);
    const auto ground = [&](XY at) -> RoadSurface {
        const auto c = approachTerrain->cells.find(at);
        if (c == approachTerrain->cells.end() || (c->second.locked && !plannedAprons.count(at))
            || scene.shapes.count(c->second.tile)) return {};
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
    const auto findDryExit = [&](Bank& bank, std::vector<ApproachLeg>* cutApproaches = nullptr,
                                 bool keepGradedShelf = false, bool extendSearch = false) {
        if (bank.Open()) return;
        const auto start = bank.legs.front();
        // A partial route that crossed a grade can continue from that shelf.
        const auto rank = [&](const ApproachLeg& leg, int length, int grades, int bends) {
            if (!leg.end.Open()) {
                if (!keepGradedShelf || !grades) return 0;
                return 20 + 2 * (std::min)(grades,12) + (std::min)(leg.Length(),24) - 5*bends;
            }
            return 2000 + 18*(std::min)(grades,12) - 70*bends - length;
        };
        int best = rank(start, start.Length(), start.end.grades, 0);
        std::vector<ApproachLeg> committed;
        std::vector<Junction> turns;
        struct Extension {
            ApproachLeg next;
            std::vector<ApproachLeg> legs;
            std::vector<Junction> turns;
            int priority;
        };
        std::vector<Extension> extensions;
        std::set<std::tuple<bool,int,int,int>> queued;
        const auto search = [&](const auto& self, const ApproachLeg& leg) -> void {
            int grades = 0;
            const int towardDock = leg.alongX ? (leg.direction < 0 ? East : West) : (leg.direction < 0 ? South : North);
            for (int station = leg.first; station != leg.end.station+leg.direction; station += leg.direction) {
                const auto land = row(leg.alongX,leg.line,station);
                if (!land.Flat()) { ++grades; continue; }
                const auto center = OnLine(leg.alongX,station,leg.line);
                for (const int direction : {-1,1}) {
                    // Keep moving away from the bridge on its original axis.
                    if (!turns.empty() && leg.alongX != bank.alongX && direction != -bank.direction) continue;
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
                    int length = edge.Length(), slopeRows = edge.end.grades;
                    for (const auto& beforeTurn : committed) {
                        length += beforeTurn.Length();
                        slopeRows += beforeTurn.end.grades;
                    }
                    const int score = rank(edge,length,slopeRows,static_cast<int>(turns.size()));
                    if (score > best) {
                        best = score;
                        bank.legs = committed;
                        bank.legs.push_back(edge);
                        bank.turns = turns;
                    }
                    if (!edge.end.Open() && turns.size() == 1) {
                        if (cutApproaches) cutApproaches->push_back(edge);
                        self(self,edge);
                    } else if (extendSearch && !bank.Open() && !edge.end.Open() && turns.size() < 4
                        && edge.Length() >= BridgeApron
                        && queued.emplace(edge.alongX,edge.line,edge.first,edge.direction).second) {
                        // Shortlist bends near an exit. The available road
                        // frames still decide where a corner actually fits.
                        const auto at = OnLine(edge.alongX,edge.end.station,edge.line);
                        const int u = at.first-at.second, v = at.first+at.second;
                        const int depth = (std::min)({u-coverage.left,coverage.right-u,v-coverage.top,coverage.bottom-v});
                        extensions.push_back({edge,committed,turns,4*depth+length-3*slopeRows});
                    }
                    committed.pop_back();
                    turns.pop_back();
                }
            }
        };
        search(search,start);
        // Only shortlisted dry bridge approaches reach this bounded search.
        // Lower terraces may need another bend after their next ramp.
        for (int checked = 0; checked < 24 && !extensions.empty() && !bank.Open(); ++checked) {
            const auto next = std::min_element(extensions.begin(),extensions.end(),
                [](const Extension& a,const Extension& b) { return a.priority < b.priority; });
            auto choice = std::move(*next);
            extensions.erase(next);
            committed = std::move(choice.legs);
            turns = std::move(choice.turns);
            search(search,choice.next);
        }
    };
    std::vector<Bank> landings;
    std::vector<int> landingFor(survey.sites.size(), -1);
    std::vector<bool> pairedSite(survey.sites.size(), false);
    std::vector<bool> valleySite(survey.sites.size(), false);
    const auto usesPlannedSite = [&](const ElevatedBridgeLayout& layout) {
        if (dryOnly && layout.water) return false;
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
        const bool drySpan = !layout.water;
        // The retained river cliffs can carry short shelves. Their final
        // approaches are fitted below, before deciding which roads to keep.
        if (layout.banks.first || drySpan) {
            if (first.Length() < BridgeApron || last.Length() < BridgeApron) continue;
        } else if (!offersMainApproach(&first) || !offersMainApproach(&last)) continue;
        const int depth = coverage.Depth(first.alongX,first.line,first.apron,last.apron);
        if (!localTermini && depth < coverage.interior/2 && !layout.banks.first && !plannedCrossing) continue;
        const auto start = OnLine(first.alongX,first.apron,first.line-1);
        const int crossing = last.apron-first.apron;
        // A native dry span can keep the main road high even when an
        // ordinary ground route can descend and take the valley floor.
        const int saving = drySpan ? 5 : MapGenControls::ElevatedHighwayMinimumSaving;
        const int limit = crossing+static_cast<int>(saving)-1;
        const auto finish = OnLine(last.alongX,last.apron,last.line-1);
        const int detour = engineered ? LandTravelDistance(scene,{start},{finish},{},limit)
            : BridgeLandDistance(start.first,start.second,first.alongX,!first.alongX,crossing,limit);
        if (detour != -1) continue;
        Alignment a{&first,&last,first.alongX,first.line,first.dock,last.dock,first.native->head.datum,
            approach(&first) + approach(&last) + depth*16 + layout.water*12};
        if (drySpan) a.rank += 160 * (std::max)(0,(a.datum + 4 - scene.baseLevel) / 4);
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
    const auto majorWaterLink = [&](const Alignment& a) {
        return allowLake && !a.native && exits(a)
            && a.last - a.first + 1 > MapGenWoodBridges::MaxOverlayCells;
    };
    std::stable_sort(alignments.begin(),alignments.end(),[&](const Alignment& a, const Alignment& b) {
        if (wantsIslandSplit && spansIsland(a) != spansIsland(b)) return spansIsland(a);
        const bool valleyA = a.native && a.native->banks.first;
        const bool valleyB = b.native && b.native->banks.first;
        if (valleyA != valleyB) return valleyA;
        if (majorWaterLink(a) != majorWaterLink(b)) return majorWaterLink(a);
        if (!localTermini && !plannedCrossing && !preview) {
            const bool dryA = a.native && !a.native->water;
            const bool dryB = b.native && !b.native->water;
            if (dryA != dryB) return dryA;
            if (dryA && a.datum != b.datum) return a.datum > b.datum;
        }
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

    std::array<std::set<std::tuple<bool,int,int,LakeNode,bool>>,5 + kMaxTerrainLevel/4 + 1> triedLines;
    std::map<std::tuple<bool,int,int,int,int>,LakeSpans> spanPlans;
    for (const auto& route : alignments) {
        if (plansDryRoute && !surveyedDryRoute && !majorWaterLink(route) && !(route.native && route.native->banks.first)) {
            surveyedDryRoute = true;
            if (PlacePlannedHighway(scene,survey)) return true;
        }
        plannedAprons.clear();
        const bool drySpan = route.native && !route.native->water;
        const int dryTier = std::clamp((route.datum + 4 - scene.baseLevel)/4,0,kMaxTerrainLevel/4);
        auto& tried = triedLines[drySpan ? 5 + dryTier : route.native ? 4 : bankCount(route)];
        const int approachKey = drySpan ? route.first/8 : route.native ? route.first/4
            : route.branch ? route.branch->line/3 : 0;
        const int lineKey = drySpan ? route.line/4 : route.line;
        if (tried.size() == 8 || !tried.emplace(route.alongX,lineKey,
            approachKey,route.node,!route.connections.empty()).second) continue;
        struct Deck { bool alongX; int line; LakeSpan span; bool openFirst, openLast; };
        std::vector<Deck> decks;
        std::vector<PlacedLakeRelay> islands;
        const auto append = [&](bool alongX, int line, int first, int last, bool openFirst, bool openLast) {
            const auto& relays = relayArts[alongX];
            const auto [plan, inserted] = spanPlans.try_emplace({alongX,line,first,last,route.datum});
            if (inserted)
                plan->second = PlanLakeSpans(first,last,relays,[&](int station, const LakeRelay& island) {
                    // A complete water collar preserves navigation around the island.
                    return fitsIsland(island,OnLine(alongX,station,line),route.datum);
                }, [&](int station, int span, int recipe) {
                    const int target = 10+static_cast<int>(CoordHash(station/7,line,seed)%20);
                    const int gap = span-target;
                    return gap*gap + static_cast<int>(CoordHash(station,line,seed+recipe)%77);
                });
            const auto& leg = plan->second;
            for (const auto& span : leg.spans)
                decks.push_back({alongX,line,span,openFirst && span.first == first,openLast && span.last == last});
            for (const auto& relay : leg.relays)
                islands.push_back({OnLine(alongX,relay.station,line),&relays[relay.recipe],alongX,true});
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
            islands.push_back({OnLine(route.alongX,node,route.line),&art[route.alongX],route.alongX,false});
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
        std::vector<const ElevatedBridgeSite*> sites;
        for (const auto* bank : roadBanks) if (bank) sites.push_back(bank->native);
        for (const auto& connection : route.connections) {
            sites.push_back(connection.exit->native);
            sites.push_back(connection.entry->native);
        }
        Snapshot bankTerrain;
        if (!StageElevatedHeads(scene,sites,bankTerrain)) continue;
        ShapePlacedLakeRelays(scene,islands,[&](XY at) { return cleanWater(at,route.datum); },
            [&](int x,int y,uint32_t salt) { return CoordHash(x,y,seed ^ salt); });
        for (const auto& island : islands) for (const auto& edit : island.Art().cells) {
            auto cell = edit.second;
            cell.level += route.datum;
            bankTerrain.cells.at({island.origin.first+edit.first.first,island.origin.second+edit.first.second}) = cell;
        }
        const bool bridgeFits = std::all_of(decks.begin(), decks.end(), [&](const Deck& deck) {
            const auto& span = deck.span;
            return StageElevatedDeck(bankTerrain,OnLine(deck.alongX,span.first,deck.line),deck.alongX,
                span.last-span.first+1,route.datum,true,deck.openFirst,deck.openLast);
        });
        if (!bridgeFits) continue;
        // Fit grades against the complete deck and heads so the native
        // wall returns must close with the bridge already in place.
        approachTerrain = &bankTerrain;
        const auto paveRoadBanks = [&](RoadEdits& roads, bool apronsOnly = false) {
            const auto endTile = [&](const ApproachLeg& leg) {
                // The end image has one port facing back toward the road.
                return pavedRoadEndsIndex_ + (leg.alongX
                    ? (leg.direction > 0 ? 0 : 2) : (leg.direction > 0 ? 3 : 1));
            };
            const auto paveApproach = [&](const ApproachLeg& leg, int cap) {
                const auto [alongX,line,first,direction,end] = leg;
                const int last = end.Last(direction);
                for (int station = first;; station += direction) {
                    const bool clip = (station-end.station)*direction > 0;
                    const auto land = row(alongX,line,clip ? end.station : station);
                    int tile = land.slope ? pavedRoadSlopesIndex_+land.slope-1 : pavedRoadsIndex_+!alongX;
                    if (station == last && cap >= 0) tile = cap;
                    if (land.level < 0 || !StampHighwayImage(*approachTerrain,roads,tile,
                        OnLine(alongX,station,line-1),land.level,clip)) return false;
                    if (station == last) return true;
                }
            };
            for (const auto& connection : route.connections) {
                const auto leg = connector(connection.exit,connection.entry);
                if (!leg.direction || !paveApproach(leg,-1)) return false;
            }
            for (const auto* bank : roadBanks) {
                if (!bank) continue;
                if (apronsOnly) {
                    auto leg = bank->legs.front();
                    leg.end = {leg.first + leg.direction*(BridgeApron - 1), -1, 0};
                    if (!paveApproach(leg,endTile(leg))) return false;
                    continue;
                }
                for (size_t i = 0; i < bank->legs.size(); ++i) {
                    const auto& leg = bank->legs[i];
                    const int cap = bank->Open() || i+1 != bank->legs.size() ? -1 : endTile(leg);
                    if (!paveApproach(leg,cap)) return false;
                }
                for (const auto& turn : bank->turns) {
                    const XY origin{turn.center.first-turn.piece->centerX,turn.center.second-turn.piece->centerY};
                    if (!StampHighwayImage(*approachTerrain,roads,pavedRoadsIndex_+turn.piece->slot,
                        origin,turn.level,false)) return false;
                }
            }
            return true;
        };
        const bool needsWetBankGrade = !drySpan && !localTermini && pavedRoadSlopesIndex_ >= 0
            && std::any_of(roadBanks.begin(),roadBanks.end(),[&](const Bank* bank) {
                return bank && !bank->Open();
            });
        if (needsWetBankGrade) {
            // Close the deck with the required paved apron on each head.
            // These rows stay reserved while the open end is graded and
            // extended, then the continuation replaces the temporary cap.
            RoadEdits previewRoads;
            if (paveRoadBanks(previewRoads,true)) {
                auto closedBanks = bankTerrain;
                for (const auto& edit : previewRoads) closedBanks.cells.at(edit.first) = edit.second;
                auto audit = Check(closedBanks);
                if (!closesHighway(closedBanks,audit)) RepairElevatedBridgeShoulders(closedBanks,audit,sites);
                if (closesHighway(closedBanks,audit)) {
                    bankTerrain = std::move(closedBanks);
                    plannedAprons = std::move(previewRoads);
                    DiagLog("HIGHWAY-LAKE closed shoulders before grading axis=%c line=%d",route.alongX ? 'X' : 'Y',route.line);
                } else if (s_bDiagLogEnabled) {
                    const auto issue = std::find_if(audit.issues.begin(),audit.issues.end(),[](const Issue& i) { return i.hard; });
                    if (issue != audit.issues.end()) DiagLog("HIGHWAY-LAKE apron rejected axis=%c line=%d code=%s at=%d,%d",
                        route.alongX ? 'X' : 'Y',route.line,issue->code.c_str(),issue->x,issue->y);
                }
            }
        }
        std::set<std::tuple<int,int,int,int,int>> failedDescents;
        int bridgeLength = 0;
        for (const auto& deck : decks) bridgeLength += deck.span.last - deck.span.first + 1;
        for (const auto& island : islands) bridgeLength += island.Art().length;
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
        const auto fitNextGrade = [&](size_t i) {
            const auto* bank = roadBanks[i];
            if (!bank || bank->Open()) return false;
            const auto entrance = bank->legs.front();
            const auto leg = bank->legs.back();
            const int level = row(leg.alongX,leg.line,leg.end.station).level;
            const auto tryGrade = [&](const ApproachLeg& cut, int station, int line, int direction, int landingRows) {
                const CellStruct downhill{static_cast<int16_t>(cut.alongX ? direction : 0),
                    static_cast<int16_t>(cut.alongX ? 0 : direction)};
                const XY start = OnLine(cut.alongX,station,line);
                const auto key = std::make_tuple(start.first,start.second,downhill.X,downhill.Y,landingRows);
                if (failedDescents.count(key)) return false;
                Snapshot proposal;
                if (!StageHighwayDescent(*approachTerrain,start,downhill,landingRows,proposal,true)) {
                    failedDescents.insert(key);
                    return false;
                }
                const auto* prior = approachTerrain;
                approachTerrain = &proposal;
                auto fitting = *bank;
                fitting.legs = {dryLeg(entrance.alongX,entrance.line,entrance.first,entrance.direction)};
                fitting.turns.clear();
                findDryExit(fitting,nullptr,true,drySpan);
                approachTerrain = prior;
                if ((!fitting.Open() && fitting.Length() < bank->Length()+6) || fitting.Grades() <= bank->Grades()
                    || !withinBendBudget(bank, &fitting)) return false;
                gradedTerrain = std::move(proposal);
                approachTerrain = &gradedTerrain;
                failedDescents.clear();
                gradedBanks[i] = std::move(fitting);
                roadBanks[i] = &gradedBanks[i];
                DiagLog("HIGHWAY-DESCENT fitted at=%d,%d dir=%d,%d",start.first,start.second,downhill.X,downhill.Y);
                return true;
            };
            struct GradeApproach { int upper, downhill, landingRows; };
            const auto findGrade = [&](const ApproachLeg& cut, int station, int line, int level,
                                       std::array<GradeApproach,4>& options) {
                size_t count = 0;
                for (int rows = 0; rows < 4; ++rows) {
                    const int otherStation = station+(5+rows)*cut.direction;
                    const auto other = row(cut.alongX,line,otherStation);
                    if (!other.Flat()) continue;
                    if (other.level == level-4) options[count++] = {station,cut.direction,rows};
                    else if (other.level == level+4) options[count++] = {otherStation,-cut.direction,rows};
                }
                return count;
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
                    std::array<GradeApproach,4> options;
                    const auto count = findGrade(leg,station,line,level,options);
                    for (size_t g = 0; g < count && candidates < 12 && !fitted; ++g) {
                        const auto& grade = options[g];
                        ++candidates;
                        fitted = tryGrade(leg,grade.upper,line,grade.downhill,grade.landingRows);
                    }
                    if (fitted || candidates >= 12) break;
                }
            }
            if (fitted) return true;

            // A bridge may land near the tip of a narrow plateau. Look for
            // its exit on the side of the plateau as well as straight ahead.
            auto surveyBank = *bank;
            std::vector<ApproachLeg> sides;
            // Start at the original mouth so a cut and its turn are tested
            // as part of the complete approach back to the bridge.
            findDryExit(surveyBank,&sides);
            struct SideCut { const ApproachLeg* road; GradeApproach grade; int reach; };
            std::vector<SideCut> sideCuts;
            for (const auto& side : sides) {
                const auto high = row(side.alongX,side.line,side.end.station);
                for (int retreat = 0; retreat < 4; ++retreat) {
                    const int station = side.end.station-retreat*side.direction;
                    if ((station-side.first)*side.direction < 0) break;
                    const auto upper = row(side.alongX,side.line,station);
                    if (!upper.Flat() || upper.level != high.level) continue;
                    std::array<GradeApproach,4> options;
                    const auto count = findGrade(side,station,side.line,high.level,options);
                    for (size_t g = 0; g < count; ++g) {
                        const auto& grade = options[g];
                        const auto exit = dryLeg(side.alongX,side.line,station+(5+grade.landingRows)*side.direction,side.direction);
                        if (exit.end.Open() || exit.Length() >= BridgeApron)
                            sideCuts.push_back({&side,grade,exit.Length()});
                    }
                }
            }
            std::stable_sort(sideCuts.begin(),sideCuts.end(),[](const SideCut& a, const SideCut& b) {
                return a.reach != b.reach ? a.reach > b.reach : a.grade.landingRows < b.grade.landingRows;
            });
            for (size_t j = 0; j < sideCuts.size() && j < 8; ++j) {
                const auto& cut = sideCuts[j];
                if (tryGrade(*cut.road,cut.grade.upper,cut.road->line,cut.grade.downhill,cut.grade.landingRows)) return true;
            }
            return false;
        };
        if (drySpan && !localTermini) for (size_t i = 0; i < 2; ++i) {
            if (roadBanks[i]->Open()) continue;
            auto approach = *roadBanks[i];
            findDryExit(approach,nullptr,false,true);
            if (approach.Open() && withinBendBudget(roadBanks[i],&approach)) {
                gradedBanks[i] = std::move(approach);
                roadBanks[i] = &gradedBanks[i];
            }
        }
        if (!localTermini && pavedRoadSlopesIndex_ >= 0) for (size_t i = 0; i < roadBanks.size(); ++i) {
            // Each accepted cut reaches the edge or extends the paved shelf.
            while (fitNextGrade(i)) {}
        }

        const auto stopsAtCliff = [&](const Bank& bank) {
            if (bank.Open()) return false;
            const auto& leg = bank.legs.back();
            return HighwayEndFacesRamp(*approachTerrain,leg.alongX,leg.line,leg.end.station,leg.direction)
                || (!localTermini && HighwayEndFacesCliff(*approachTerrain,leg.alongX,leg.line,leg.end.station,leg.direction));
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
                if (!offersMainApproach(&straight) || stopsAtCliff(straight)) continue;
                gradedBanks[i] = std::move(straight);
                roadBanks[i] = &gradedBanks[i];
                if (withinBendBudget(nullptr, nullptr)) break;
            }
        }
        const auto unfinished = std::find_if(roadBanks.begin(),roadBanks.end(),[&](const Bank* bank) {
            return bank && stopsAtCliff(*bank);
        });
        if (unfinished != roadBanks.end()) {
            const auto& leg = (*unfinished)->legs.back();
            const auto cap = OnLine(leg.alongX,leg.end.station,leg.line);
            DiagLog("HIGHWAY-LAKE approach ends at a cliff or ramp at=%d,%d",cap.first,cap.second);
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

        RoadEdits roads;
        const bool fits = paveRoadBanks(roads);
        Snapshot trial = std::move(approachTerrain == &bankTerrain ? bankTerrain : gradedTerrain);
        approachTerrain = &scene;
        if (!fits) {
            DiagLog("HIGHWAY-LAKE bank footprint rejected axis=%c line=%d paving=%d",route.alongX ? 'X' : 'Y',route.line,fits);
            continue;
        }
        for (const auto& edit : roads) trial.cells.at(edit.first) = edit.second;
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
            return std::any_of(islands.begin(),islands.end(),[&](const PlacedLakeRelay& island) {
                return island.Art().collar.count({run.at.first-island.origin.first,run.at.second-island.origin.second}) != 0;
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
        const bool dryThrough = drySpan && !localTermini;
        if (dryThrough) {
            const WheelNetwork travel(trial,OccupiedLandCells(trial));
            const auto* first = roadBanks[0];
            const auto* last = roadBanks[1];
            const int component = travel.Component(OnLine(first->alongX,first->apron,first->line));
            const auto reachesExit = [&](const Bank& bank) {
                const auto& leg = bank.legs.back();
                return travel.Component(OnLine(leg.alongX,leg.end.station,leg.line)) == component;
            };
            if (component < 0 || travel.Component(OnLine(last->alongX,last->apron,last->line)) != component
                || !reachesExit(*first) || !reachesExit(*last)) continue;
        }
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
        if (engineered && (broadLake_ || !primaryIslandIds_.empty())
            && config_.playerCount > 0 && startingAreas_.empty()) {
            // Prove the actual start footprints before committing a route
            // that occupies otherwise usable terrain.
            CreateStartingPoints(&trial);
            if (startingAreas_.size() != static_cast<size_t>(config_.playerCount)) {
                DiagLog("HIGHWAY-LAKE route leaves no starting area axis=%c line=%d",route.alongX ? 'X' : 'Y',route.line);
                continue;
            }
        }
        if (engineered) ProtectEngineeredHighwayTerrain(trial);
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
        const bool throughLake = !route.native && bankCount(route) >= 2;
        for (const auto& deck : decks) {
            const auto& span = deck.span;
            const auto center = OnLine(deck.alongX,(span.first+span.last)/2,deck.line);
            placedBridges_.push_back({static_cast<int16_t>(center.first),static_cast<int16_t>(center.second)});
            if (throughLake && !deck.openFirst && !deck.openLast) {
                protectedLandRouteCells_.insert(OnLine(deck.alongX,span.first-2,deck.line));
                protectedLandRouteCells_.insert(OnLine(deck.alongX,span.last+2,deck.line));
            }
            if (route.native) DiagLog("HIGHWAY-BRIDGE axis=%c line=%d stations=%d..%d elevated=1 water=%d valley=%d",
                deck.alongX ? 'X' : 'Y',deck.line,span.first,span.last,route.native->water,route.native->banks.first != nullptr);
            else DiagLog("HIGHWAY-LAKE span axis=%c line=%d stations=%d..%d",deck.alongX ? 'X' : 'Y',deck.line,span.first,span.last);
        }
        ProtectWoodBridgeLandings();
        if (dryThrough) {
            for (const auto& road : roads) protectedLandRouteCells_.insert(road.first);
            for (const auto* site : sites) {
                const auto& facing = MapGenWoodBridges::Heads[site->direction];
                protectedLandRouteCells_.insert(WoodBridgeRepairEnd(site->head,facing).center);
            }
            DiagLog("HIGHWAY-NATIVE dry crossing datum=%d first-wall-pieces=%zu last-wall-pieces=%zu",
                route.datum,roadBanks[0]->native->removed.size(),roadBanks[1]->native->removed.size());
        }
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
            DiagLog("HIGHWAY-LAKE relay at=%d,%d length=%d footprint=%zu generated-contour=%d",
                island.origin.first,island.origin.second,island.Art().length,island.Art().cells.size(),!island.outline.cells.empty());
        for (const auto& connection : route.connections)
            DiagLog("HIGHWAY-LAKE dry connection axis=%c line=%d aprons=%d..%d",
                route.alongX ? 'X' : 'Y',route.line,connection.exit->apron,connection.entry->apron);
        const auto waterExits = std::count_if(decks.begin(),decks.end(),[](const Deck& deck) { return deck.openFirst || deck.openLast; });
        if (!route.native) DiagLog("HIGHWAY-LAKE built axis=%c line=%d stations=%d..%d spans=%zu relays=%zu piers=%d water-exit=%td mainland=%d",
            route.alongX ? 'X' : 'Y',route.line,inlandFirst,inlandLast,decks.size(),islands.size(),piers,waterExits,bankCount(route));
        return true;
    }
    return plansDryRoute && !surveyedDryRoute && PlacePlannedHighway(scene,survey);
}

void RandomMapGenerator::PlaceHighways()
{
    const int density = MapGenControls::Percent(config_.highwayDensity);
    if (!density || !TileCellHasFrame(pavedRoadsIndex_, 0) || !TileCellHasFrame(pavedRoadEndsIndex_, 0)) return;
    const auto& selection = config_.editorSelection;
    const bool allowMapExit = !selection[0] && AllowsHighwayMapExit();
    const uint32_t seed = CoordHash(size_.width, size_.height, config_.mapRngSeed ^ 0x9526u);
    const bool localTermini = UsesIslandWaterLayout(config_.landType);
    const int requestedRoads = HighwayQuota(size_.width,size_.height,density,seed);
    const int preferredRoute = elevatedHighwayGuides_.empty() ? 0 : 1;
    const bool unresolvedDryCore = preferredRoute && !GetWaterAmount() && NeedsHighwayCliffCrossing()
        && !FindBalancedHighway(CaptureTerrainConnections(),true).Balanced();
    const auto scene = CaptureTerrainConnections();
    const auto before = Check(scene);
    if (before.HardErrors()) return;
    // Build one main route and attach optional pavement to a proved road
    // network. Required island links can establish additional components
    // when the map's crossing policy keeps the groups apart.
    const bool joinBackbone = !selection[0];
    const size_t existingNetworks = joinBackbone ? HighwayNetworks(scene).size() : 0;
    size_t networkLimit = (std::max)(size_t{1},existingNetworks);
    const bool needsCliff = NeedsHighwayCliffCrossing();
    const bool choosesCore = RequiresCoreHighway() || PrefersIslandHighwaySplit();
    const bool needsCore = unresolvedDryCore
        || (choosesCore && elevatedHighwayGuides_.empty() && !FindBalancedHighway(scene,needsCliff).Balanced());
    if (localTermini) DiagLog("ISLAND-HIGHWAY policy roll=%u edge=%d split=%d",
        IslandHighwayRoll(),AllowsHighwayMapExit(),PrefersIslandHighwaySplit());
    const int quota = (std::max)(needsCore ? 1 : 0, requestedRoads-preferredRoute);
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
    // Survey paved landings in addition to wooden-bridge sites. In particular
    // the first native road row can use the level ground next to a beach.
    auto lows = SurveyLowBridges(true, LowBridgeApproach::Paved);
    const auto woodSites = SurveyLowBridges();
    lows.insert(lows.end(),woodSites.begin(),woodSites.end());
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
    // A built through road can be crossed at right angles. Offer only
    // complete level rows of undamaged pavement, leaving all other existing
    // road art (including slopes, bridges, turns and end caps) occupied.
    struct BuiltCrossing { int station, level; };
    std::array<std::map<int,std::vector<BuiltCrossing>>,2> crossingsByLine;
    std::array<std::map<XY,int>,2> crossingRows;
    const auto installedRoads = HighwayCenterlineRuns(scene);
    for (const auto& run : installedRoads) for (int line = run.first+1; line < run.last; ++line) {
        // Reuse the existing centerline survey used for road spacing. A map
        // with no installed roads has no crossing sites to inspect.
        const bool alongX = !run.alongX;
        const int station = run.line, slot = run.alongX ? 0 : 1;
        const auto center = scene.cells.find(OnLine(alongX,station,line));
        if (center == scene.cells.end() || center->second.tile != pavedRoadsIndex_+slot) continue;
        const auto& cell = center->second;
        const auto art = scene.roadShapes.find(cell.tile);
        if (art == scene.roadShapes.end()) continue;
        const auto& piece = Pieces[slot];
        bool clear = true;
        for (int offset = -1; offset <= 1 && clear; ++offset) {
            const XY rowCenter = OnLine(alongX,station,line+offset);
            for (const auto& f : art->second.frames) {
                const XY at{rowCenter.first-piece.centerX+f.x,rowCenter.second-piece.centerY+f.y};
                const auto hit = scene.cells.find(at);
                if (hit == scene.cells.end() || hit->second.tile != cell.tile || hit->second.sub != f.sub
                    || hit->second.level != cell.level || hit->second.ramp || hit->second.overlay >= 0
                    || !InHighwaySelection(selection,at) || IsStartBuildingApron(at.first,at.second)
                    || (GetCellAt(at.first,at.second)->AltFlags & AltCellFlags_ContainsBuilding)
                    || (scene.terrainObjects && scene.terrainObjects->count(at))
                    || HighwayNeedsShoreSetback(cell.level,shoreLevels[index(at)])) { clear = false; break; }
            }
        }
        if (!clear) continue;
        crossingsByLine[alongX][line].push_back({station,cell.level});
        for (int offset = -1; offset <= 1; ++offset)
            crossingRows[alongX].emplace(OnLine(alongX,station+offset,line),cell.level);
    }
    const auto read = [&](XY at, bool apron = false) {
        const auto id = index(at);
        const int shore = shoreLevels[id];
        return !apron && HighwayNeedsShoreSetback(ground[id].level, shore) ? RoadSurface{} : ground[id];
    };
    const auto row = [&](bool alongX, int line, int station, bool apron = false) -> RoadSurface {
        if (station <= 0 || station >= side-1) return {};
        if (!crossingRows[alongX].empty()) {
            const auto built = crossingRows[alongX].find(OnLine(alongX,station,line));
            if (built != crossingRows[alongX].end()) return {built->second,0};
        }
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
        const int minimumSaving = !b.elevated ? LowHighwayBridgeSaving
            : b.water ? MapGenControls::ElevatedHighwayMinimumSaving : 5;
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
    if (quota && globalOptions_.cliffDensity > 0 && TileCellHasFrame(pavedRoadSlopesIndex_,0)) {
        // Survey the lower shelf before spending a native fit. An opening
        // needs a usable approach on both levels. A lower road can turn or
        // end on flat ground inside the map, including on islands.
        constexpr int FirstLanding = 5, LastLanding = 8;
        struct Landing { int steps = 0, reach = 0; bool exit = false; };
        struct GradeRoute { size_t corridor; Landing first, last; int rank; };
        std::vector<GradeRoute> shortlist;
        const auto present = [&](XY at) { return scene.cells.count(at) != 0; };
        const auto landing = [&](const Corridor& route, int direction) {
            const int station = direction < 0 ? route.first : route.last;
            if (direction < 0 ? route.openFirst : route.openLast) return Landing{};
            const auto high = row(route.alongX,route.line,station);
            if (!high.Flat()) return Landing{};
            Landing best;
            bool wall = false;
            for (int steps = FirstLanding; steps <= LastLanding; ++steps) {
                const int lowStation = station+direction*steps;
                const auto low = row(route.alongX,route.line,lowStation);
                if (!low.Flat() || high.level != low.level+4) continue;
                for (int step = 1; !wall && step < steps; ++step)
                    for (int lane = -1; !wall && lane <= 1; ++lane) {
                        const auto cell = scene.cells.find(OnLine(route.alongX,station+direction*step,route.line+lane));
                        if (cell == scene.cells.end() || cell->second.locked) continue;
                        const auto art = scene.shapes.find(cell->second.tile);
                        wall = art != scene.shapes.end() && (art->second.kind == Kind::Cliff || art->second.kind == Kind::Ramp);
                    }
                if (!wall) continue;
                const auto end = FollowHighwayGround(route.alongX,route.line,lowStation,direction,row,
                    [&](XY at) { return read(at); },present);
                const int reach = direction*(end.station-station);
                const bool exit = allowMapExit && end.Open();
                if (reach < steps+Apron-1 && !exit) continue;
                if (!best.steps || std::tie(exit,reach) > std::tie(best.exit,best.reach))
                    best = {steps,reach,exit};
            }
            return best;
        };
        for (size_t i = 0; i < available.size(); ++i) {
            const auto& c = available[i];
            if (c.Size() < Apron+3) continue;
            const auto first = landing(c,-1), last = landing(c,1);
            if ((!first.steps && !last.steps) || c.Size()+first.reach+last.reach < 13) continue;
            const int outlets = c.openFirst+c.openLast+first.exit+last.exit;
            const int rank = c.rank+8*(first.reach+last.reach)+160*outlets+180*(first.steps && last.steps);
            shortlist.push_back({i,first,last,rank});
        }
        std::stable_sort(shortlist.begin(),shortlist.end(),[](const GradeRoute& a,const GradeRoute& b) {
            return a.rank > b.rank;
        });
        int budget = (std::max)(6,3*quota);
        std::set<std::tuple<bool,int,int,int>> tried;
        for (const auto& candidate : shortlist) {
            if (budget == 0) break;
            auto route = available[candidate.corridor];
            const auto original = route;
            Snapshot terrain = scene;
            RoadEdits edits;
            int fittedOpenings = 0;
            for (const int direction : {-1, 1}) {
                const auto low = direction < 0 ? candidate.first : candidate.last;
                bool& open = direction < 0 ? route.openFirst : route.openLast;
                int& station = direction < 0 ? route.first : route.last;
                if (!low.steps || budget == 0 || !tried.emplace(route.alongX, route.line, station, direction).second) continue;
                --budget;
                const auto upper = OnLine(route.alongX, station, route.line);
                const CellStruct downhill{static_cast<int16_t>(route.alongX ? direction : 0),
                    static_cast<int16_t>(route.alongX ? 0 : direction)};
                // The native road needs identical cross-sections across its
                // three lanes. Fit both ramp flanks outside that tread with
                // the same kit used by through routes and bridge approaches.
                Snapshot unused;
                TerrainCells::Entries patch;
                if (!StageHighwayDescent(terrain,upper,downhill,low.steps-FirstLanding+1,unused,true,&patch)) continue;
                auto draft = terrain;
                for (const auto& [at,cell] : patch) draft.cells.at(at) = cell;
                const auto surface = [&](XY at) {
                    const auto cell = draft.cells.find(at);
                    return cell != draft.cells.end() && InHighwaySelection(selection,at)
                        ? gradeSurface(at,cell->second) : RoadSurface{};
                };
                const auto fitted = FollowHighwayGround(route.alongX, route.line, station, direction,
                    [&](bool alongX, int line, int at) { return HighwayRow(alongX, line, at, surface); }, surface, present);
                const bool exits = allowMapExit && fitted.Open();
                if (!fitted.grades || (!exits && direction*(fitted.station-station) < low.steps+Apron-1)) continue;
                open = exits;
                station = fitted.station;
                route.grades += fitted.grades;
                for (const auto& [at,cell] : patch) edits.insert_or_assign(at,cell);
                terrain = std::move(draft);
                ++fittedOpenings;
            }
            if (!fittedOpenings) continue;
            route.grade = static_cast<int>(grades.size());
            grades.push_back(std::move(edits));
            route.rank += (route.Size()-original.Size())*8 + 260*fittedOpenings;
            DiagLog("HIGHWAY-ELEVATED approach cut axis=%c line=%d lands=%d..%d route=%d..%d exits=%d",
                route.alongX ? 'X' : 'Y', route.line, original.first, original.last, route.first, route.last,
                route.openFirst + route.openLast);
            available.push_back(std::move(route));
        }
    }
    // On islands, favor local roads whose ends can actually reach starting
    // areas on the same wheel network.  A nearby point across a shore or a
    // cliff is not a useful destination.  Keep the ordinary rank as the
    // fallback when no surveyed starting area is close enough.
    std::map<int, std::vector<XY>> startTargets;
    if (localTermini && !selection[0]) for (const auto& start : startingPoints_) {
        const XY at{start.coords.X, start.coords.Y};
        const int component = islandRoutes.Component(at);
        if (component >= 0) startTargets[component].push_back(at);
    }
    // Roads can precede final start placement. Primary island seeds are the
    // planned inhabited landmasses at that point, not synthetic road targets.
    if (localTermini && !selection[0] && startTargets.empty()) for (const auto at : primaryIslandSeeds_) {
        const int component = islandRoutes.Component(at);
        if (component >= 0) startTargets[component].push_back(at);
    }
    if (localTermini) DiagLog("HIGHWAY-TARGETS starts=%zu island-seeds=%zu reachable-components=%zu",
        startingPoints_.size(), primaryIslandSeeds_.size(), startTargets.size());
    const auto endpointTargets = [&](const Corridor& c) {
        if (startTargets.empty()) return 0;
        int matched = 0;
        std::set<XY> used;
        for (bool first : {true, false}) {
            if (first ? c.openFirst : c.openLast) continue;
            const auto at = OnLine(c.alongX, first ? c.first : c.last, c.line);
            const auto found = startTargets.find(islandRoutes.Component(at));
            if (found == startTargets.end()) continue;
            int nearest = 33;
            XY best{};
            for (const auto target : found->second) {
                const int distance = (std::max)(std::abs(at.first-target.first), std::abs(at.second-target.second));
                if (!used.count(target) && distance < nearest) { nearest = distance; best = target; }
            }
            if (nearest <= 32) { ++matched; used.insert(best); }
        }
        return matched;
    };
    const auto crossesTerrain = [](const Corridor& c) {
        return c.grade >= 0 || c.grades >= 4 || !c.bridges.empty();
    };
    std::sort(available.begin(), available.end(), [&](const Corridor& a, const Corridor& b) {
        if (crossesTerrain(a) != crossesTerrain(b)) return crossesTerrain(a);
        const int aExits = a.openFirst+a.openLast, bExits = b.openFirst+b.openLast;
        if (aExits != bExits) return aExits > bExits;
        const int aTargets = endpointTargets(a), bTargets = endpointTargets(b);
        return aTargets != bTargets ? aTargets > bTargets : a.rank > b.rank;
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
        // All nine frames of a crossing belong to one junction. A turn or
        // trimmed approach cannot overwrite just the outer lane of another
        // road. The ordinary staging pass stamps the junction before its legs.
        for (const auto& route : routes) {
            const auto found = crossingsByLine[route.alongX].find(route.line);
            if (found == crossingsByLine[route.alongX].end()) continue;
            for (const auto cross : found->second) {
                if (cross.station+1 < route.first || cross.station-1 > route.last) continue;
                const bool continuesBefore = cross.station-route.first >= 2;
                const bool continuesAfter = route.last-cross.station >= 2;
                if ((!continuesBefore && route.first != cross.station)
                    || (!continuesAfter && route.last != cross.station) || (!continuesBefore && !continuesAfter)) return false;
                const int slot = continuesBefore && continuesAfter ? 2
                    : route.alongX ? (continuesBefore ? 6 : 8) : (continuesBefore ? 7 : 5);
                const auto at = OnLine(route.alongX,cross.station,route.line);
                for (int y = -1; y <= 1; ++y) for (int x = -1; x <= 1; ++x) {
                    const XY p{at.first+x,at.second+y};
                    if (!occupied.insert(p).second || (route.grade >= 0 && grades[route.grade].count(p))) return false;
                }
                result.push_back({at,cross.level,&Pieces[slot]});
            }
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
    const auto validCaps = [&](const Corridor& route) {
        return (route.openFirst || !HighwayEndFacesRamp(scene,route.alongX,route.line,route.first,-1))
            && (route.openLast || !HighwayEndFacesRamp(scene,route.alongX,route.line,route.last,1));
    };

    std::vector<Corridor> chosen;
    std::vector<size_t> routeStarts;
    std::vector<Junction> nodes;
    const auto room = [&]() { return static_cast<int>(routeStarts.size()) < quota; };
    const auto add = [&](const std::vector<Corridor>& route, bool requiredLink = false) {
        const size_t previousSize = chosen.size();
        if (route.empty() || (!requiredLink && !room())) return false;
        if (std::any_of(route.begin(),route.end(),[&](const Corridor& c) {
            return std::any_of(installedRoads.begin(),installedRoads.end(),[&](const HighwayRun& built) {
                return CrowdsParallelHighway(c,built);
            });
        })) return false;
        chosen.insert(chosen.end(),route.begin(),route.end());
        if (junctions(chosen,nodes) && std::all_of(route.begin(),route.end(),[&](const Corridor& c) {
            return std::all_of(c.bridges.begin(),c.bridges.end(),usefulBridge);
        })) {
            routeStarts.push_back(previousSize);
            return true;
        }
        chosen.resize(previousSize);
        return false;
    };
    const auto removeRoute = [&](size_t leg) {
        const auto after = std::upper_bound(routeStarts.begin(),routeStarts.end(),leg);
        const auto first = std::prev(after);
        const size_t last = after == routeStarts.end() ? chosen.size() : *after;
        const size_t count = last-*first;
        chosen.erase(chosen.begin()+*first,chosen.begin()+last);
        for (auto next = after; next != routeStarts.end(); ++next) *next -= count;
        routeStarts.erase(first);
    };
    const auto keepRoutes = [&](size_t legs) {
        chosen.resize(legs);
        routeStarts.erase(std::lower_bound(routeStarts.begin(),routeStarts.end(),legs),routeStarts.end());
    };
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
    const auto stage = [&](int& failed, bool requireCore = false, bool requiredIslandLink = false) -> std::unique_ptr<HighwayDraft> {
        if (!junctions(chosen,nodes)) return {};
        auto trial = scene;
        for (const auto& route : chosen)
            if (route.grade >= 0)
                for (const auto& e : grades[route.grade]) trial.cells.at(e.first) = e.second;
        RoadEdits roads;
        const auto stamp = [&](int tile, XY origin, int level, bool clip) {
            const auto art = trial.roadShapes.find(tile);
            return art != trial.roadShapes.end()
                && std::all_of(art->second.frames.begin(),art->second.frames.end(),[&](const Frame& f) {
                    const XY at{origin.first+f.x,origin.second+f.y};
                    if (IsStartBuildingApron(at.first,at.second)) return false;
                    const auto cell = trial.cells.find(at);
                    if (cell == trial.cells.end()) return clip && OutsideMap(trial,at);
                    return !trial.shapes.count(cell->second.tile)
                        && (!trial.roadShapes.count(cell->second.tile)
                            || (tile >= pavedRoadsIndex_+2 && tile <= pavedRoadsIndex_+8))
                        && cell->second.level == level+f.z && cell->second.ramp == f.ramp;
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
                const bool fitted = StagePavedLowDeck(trial, {low.x, low.y}, b.alongX, low.length,
                    [&](XY at, const Cell& cell) {
                        if (!cell.locked || highwayTerrainReservation_.count(at)) return true;
                        // These two reservations preserve the underlying water
                        // or wheel surface. A low overlay leaves its TMP intact.
                        const auto mark = index(at);
                        const auto* live = GetCellAt(at.first,at.second);
                        const bool seaLane = mark < islandSeaLanes_.size() && islandSeaLanes_[mark]
                            && IsWaterTile(live);
                        const bool islandRoute = localTermini && protectedLandRouteCells_.count(at);
                        return (seaLane || islandRoute) && !IsHighWoodBridgeClearance(at.first,at.second)
                            && !IsWoodBridgeLanding(at.first,at.second) && !IsStartClearArea(at.first,at.second)
                            && !(live->AltFlags & AltCellFlags_ContainsBuilding)
                            && !(scene.terrainObjects && scene.terrainObjects->count(at));
                    });
                if (!fitted) { failed = id; break; }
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
            const bool crossedCliff = !requireCore || !needsCliff || FindBalancedHighway(trial,true).Balanced();
            const bool cutCliff = std::any_of(chosen.begin(),chosen.end(),[](const Corridor& c) { return c.grade >= 0; });
            if (confined && crossedCliff && NoNewHardIssues(before, audit) && WaterLandformsIntact(trial)
                && HighwaySpacingIssue(trial).code.empty()
                && (!cutCliff || NewNativeCliffRampsSpaced(scene,trial,audit,MapGenControls::MinAdjacentCliffRampSpacing))
                && ((!cutCliff && crossings.empty()) || PreservesLandAccess(scene,trial))
                && (!joinBackbone || requiredIslandLink || HighwayNetworks(trial).size() <= networkLimit)) {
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
        for (const auto& c : chosen) if (localTermini)
            DiagLog("HIGHWAY-TARGETS route axis=%c line=%d stations=%d..%d matched=%d",
                c.alongX ? 'X' : 'Y',c.line,c.first,c.last,endpointTargets(c));
        const auto bends = std::count_if(nodes.begin(), nodes.end(), [](const Junction& j) { return IsBend(*j.piece); });
        DiagLog("HIGHWAYS density=%d quota=%d preferred=%d routes=%zu corridors=%zu junctions=%zu bends=%zu exits=%d caps=%d slopes=%d bridges=%zu elevated=%zu piers=%d",
            density, quota, preferredRoute, routeStarts.size(), chosen.size(), nodes.size()-bends, bends, draft.exits,
            draft.caps, draft.slopes, draft.crossings.size(), draft.elevated, draft.piers);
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
                if (!joinsTargets(route) || !add({route},true)) continue;
                int failed = -1;
                if (auto draft = stage(failed,false,true)) {
                    auto network = WheelNetwork(draft->terrain,OccupiedLandCells(draft->terrain));
                    const int remaining = missingLinks(network);
                    if (remaining < missingIslandLinks) {
                        missingIslandLinks = remaining;
                        islandRoutes = std::move(network);
                        networkLimit = (std::max)(networkLimit,HighwayNetworks(draft->terrain).size());
                        islandDraft = std::move(draft);
                        improved = true;
                        break;
                    }
                }
                removeRoute(chosen.size()-1);
            }
            if (!improved) break;
        }
        DiagLog("ISLAND-HIGHWAYS required=%d remaining=%d corridors=%zu",initialMissing,missingIslandLinks,chosen.size());
    }
    size_t protectedRoads = chosen.size();
    std::unique_ptr<HighwayDraft> throughDraft;

    if (selection[0]) {
        // A selection needs complete caps inside the paste footprint.
        for (const auto& c : available) {
            if (!room()) break;
            if (validCaps(c)) add({c});
        }
    } else {
        // The grade planner reserved these corridors before the general
        // cliffs were drawn. Use them first if the finished native surface
        // still supports the entire route and both entrances.
        std::vector<Corridor> reserved;
        int entrances = 0;
        const auto coreGuides = std::count_if(highwayGuides_.begin(),highwayGuides_.end(),[](const HighwayGuide& guide) {
            return guide.route == 0;
        });
        for (const auto& guide : highwayGuides_) {
            if (guide.route != 0) continue;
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
            bool terrainCrossing;
        };
        std::vector<Alignment> alignments;
        const auto offer = [&](std::vector<Corridor> legs) {
            int length = 1-static_cast<int>(legs.size()), depth = 0, features = 0, slopes = 0;
            std::vector<XY> crossings;
            int dryBridges = 0;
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
                    dryBridges += b.elevated && !b.water;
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
            const bool terrainCrossing = slopes >= 4 || !crossings.empty();
            alignments.push_back({std::move(legs),length*7+span*8+depth*15+features+slopes*16+dryBridges*180-turns*60,
                core,terrainCrossing});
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
        if (quota >= 2 || needsCore || !localTermini) for (const auto* x : approaches[1]) for (const auto* y : approaches[0]) {
            edgeLegs(*x,*y,[&](const Corridor& b) {
                edgeLegs(b,*x,[&](const Corridor& a) { offer({a,b}); });
            });
        }
        if (quota >= 3 || needsCore || !localTermini) for (const auto& middle : available) {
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
            return std::tie(a.core,a.terrainCrossing,a.rank) > std::tie(b.core,b.terrainCrossing,b.rank);
        });
        // Stage the complete graded route before spending quota on local
        // branches. A bad ramp or landing can lose to the next alignment.
        int checkedCrossings = 0;
        for (const auto& route : alignments) {
            if (joinBackbone && existingNetworks) break;
            if (!route.core && (!route.terrainCrossing || needsCore)) break;
            if (checkedCrossings == 8) break;
            if (!add(route.legs)) continue;
            ++checkedCrossings;
            int failed = -1;
            throughDraft = stage(failed,route.core);
            if (throughDraft) {
                protectedRoads = chosen.size();
                break;
            }
            keepRoutes(protectedRoads);
        }
        // An ordinary route can cross a cliff as well. Prove each new
        // corridor against the routes already accepted, including its
        // native slopes and any shared junction. Keep that proof if a
        // later alignment fails.
        int optionalChecks = (std::max)(12,4*quota);
        const auto appendChecked = [&](const std::vector<Corridor>& route,bool mustDivide = false) {
            if (!optionalChecks || !add(route)) return false;
            --optionalChecks;
            int failed = -1;
            auto proof = stage(failed,mustDivide);
            if (!proof) {
                keepRoutes(protectedRoads);
                return false;
            }
            throughDraft = std::move(proof);
            protectedRoads = chosen.size();
            return true;
        };
        const auto needsTrunk = [&] { return chosen.empty() && (!joinBackbone || !existingNetworks); };
        if (needsTrunk() && needsCore && entrances == 2 && reserved.size() == static_cast<size_t>(coreGuides)
            && coverage.SmallerSide(reserved) >= .30 && appendChecked(reserved,true))
            DiagLog("HIGHWAY-RESERVATION balanced legs=%zu",reserved.size());
        // A full crossing with safe caps can still serve both shelves or
        // banks when there is no valid pair of map exits. Prove it before
        // a parallel flat road takes its building room.
        for (bool needsGrade : {true,false}) {
            if (!needsTrunk()) break;
            for (const auto& c : available) {
                if (!crossesTerrain(c)) break;
                const bool graded = c.grade >= 0 || c.grades >= 4;
                if (graded != needsGrade) continue;
                const int length = localTermini || !c.bridges.empty() ? 13 : (std::max)(20,minimum/2);
                if (c.Size() < length || !validCaps(c) || (!localTermini && coverage.Depth(c) < coverage.interior)) continue;
                if (appendChecked({c})) break;
            }
        }
        // Optional bridge corridors still use the normal density quota
        // after the route that divides the map has had first choice.
        if (needsTrunk()) for (const auto& route : alignments) {
            if (std::any_of(route.legs.begin(), route.legs.end(), elevatedCrossing) && appendChecked(route.legs)) break;
        }
        if (needsTrunk() && entrances == 2 && reserved.size() == static_cast<size_t>(coreGuides)) {
            const bool accepted = appendChecked(reserved);
            DiagLog("HIGHWAY-RESERVATION legs=%zu accepted=%d",reserved.size(),accepted);
        }
        // An edge entrance can finish on an already built trunk. Retain
        // the surveyed approach and stamp a tee in the original three
        // straight rows; no second map exit or artificial end cap is needed.
        for (const auto& c : available) {
            if (!room() || !optionalChecks) break;
            if (c.openFirst && c.openLast) continue;
            const auto found = crossingsByLine[c.alongX].find(c.line);
            if (found == crossingsByLine[c.alongX].end()) continue;
            for (const auto cross : found->second) {
                const Corridor trunk{!c.alongX,cross.station,c.line-1,c.line+1,0,0,false,false,{}};
                bool joined = false;
                for (bool fromFirst : {true,false}) {
                    auto approach = c;
                    const int reach = (fromFirst ? c.openFirst : c.openLast) || crossesTerrain(c)
                        ? (std::max)(13,minimum/2) : minimum;
                    if (trim(approach,trunk,fromFirst) && approach.Size() >= reach && validCaps(approach)
                        && appendChecked({approach})) { joined = true; break; }
                }
                if (joined) break;
            }
        }
        for (const auto& route : alignments) {
            if (!room()) break;
            if (joinBackbone && !needsTrunk()) break;
            if (appendChecked(route.legs) && joinBackbone) break;
        }

        // Connect real entrances or bridge crossings to the chosen network
        // with junctions. A local branch needs no artificial bend allowance.
        for (const auto& c : available) {
            if (!room() || chosen.empty()) break;
            if (c.openFirst == c.openLast && (!localTermini || !crossesTerrain(c))) continue;
            const auto existing = chosen;
            for (const auto& other : existing) {
                const bool keepFirst = c.openFirst && !c.openLast;
                auto branch = c;
                if (trim(branch,other,keepFirst) && (branch.Size() >= minimum || !branch.bridges.empty())
                    && appendChecked({branch})) break;
                if (localTermini && c.openFirst == c.openLast) {
                    branch = c;
                    if (trim(branch,other,!keepFirst) && (branch.Size() >= minimum || !branch.bridges.empty())
                        && appendChecked({branch})) break;
                }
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
                    if (appendChecked({connector})) { connected = true; break; }
                }
                if (connected) break;
            }
        }

        // Local island roads may use both native end caps. They still need
        // complete flat approaches and may only cross to a permitted island.
        for (const auto& c : available) {
            if (!room()) break;
            if (joinBackbone && !needsTrunk()) break;
            const int cappedMinimum = localTermini && !c.bridges.empty() ? 13 : minimum;
            if ((c.openFirst && c.openLast) || c.Size() < cappedMinimum) continue;
            if (!localTermini && (c.openFirst == c.openLast || coverage.Depth(c) < coverage.interior)) continue;
            if (!localTermini && std::any_of(c.bridges.begin(),c.bridges.end(),[&](int id) {
                return bridges[id].elevated && !bridges[id].water;
            })) continue;
            if (!chosen.empty() && c.bridges.empty() && c.grades < 4) continue;
            if (!validCaps(c)) continue;
            if (appendChecked({c})) break;
        }
    }
    if (chosen.empty()) return;

    // A rejected optional road must leave the proved island links intact.
    for (int attempt = 0; attempt < 3 && chosen.size() > protectedRoads; ++attempt) {
        int failed = -1;
        const auto draft = stage(failed);
        if (draft &&
            (!islandDraft || missingLinks(WheelNetwork(draft->terrain,OccupiedLandCells(draft->terrain))) <= missingIslandLinks)) {
            commit(*draft);
            return;
        }
        if (failed < 0) removeRoute(chosen.size()-1);
        else {
            const auto route = std::find_if(chosen.begin(), chosen.end(), [&](const Corridor& c) {
                return std::find(c.bridges.begin(), c.bridges.end(), failed) != c.bridges.end();
            });
            if (route == chosen.end() || static_cast<size_t>(route-chosen.begin()) < protectedRoads) break;
            removeRoute(static_cast<size_t>(route-chosen.begin()));
        }
    }
    if (throughDraft || islandDraft) {
        keepRoutes(protectedRoads);
        junctions(chosen,nodes);
        commit(throughDraft ? *throughDraft : *islandDraft);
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
    if (caps.empty()) return;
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
        const auto failure = std::find_if(proof.issues.begin(),proof.issues.end(),[](const Issue& issue) { return issue.hard; });
        const auto spacing = failure == proof.issues.end() ? HighwaySpacingIssue(connected) : Issue{};
        if (failure != proof.issues.end() || !spacing.code.empty()) {
            const auto& issue = failure == proof.issues.end() ? spacing : *failure;
            DiagLog("HIGHWAY-MERGE rejected %s at=%d,%d",issue.code.c_str(),issue.x,issue.y);
            return false;
        }
        if (!PreservesLandAccess(scene,connected) || !WaterLandformsIntact(connected)) return false;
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
    const auto runs = HighwayCenterlineRuns(scene);
    const auto armLength = [&](const Cap& cap) {
        for (const auto& run : runs)
            if (run.alongX == cap.alongX && run.line == cap.line && run.first <= cap.station && cap.station <= run.last)
                return cap.direction > 0 ? cap.station-run.first : run.last-cap.station;
        return 0;
    };
    const auto shore = HighwayShoreLevels(scene,size_.workSide);
    const auto fitLink = [&](const Cap& first, const Cap& last, const std::vector<XY>& route,
        int junctionTile = -1, int walkDistance = -1) {
        int routeLength = 0;
        for (size_t n = 1; n < route.size(); ++n)
            routeLength += gap(route[n-1],route[n]);
        if (walkDistance < 0 && route.size() > 2 && routeLength+armLength(first)+armLength(last)
            < static_cast<int>(route.size()-2)*CellsPerBend) return false;
        RoadEdits cleared;
        const auto openCap = [&](const Cap& cap, XY start) {
            const int station = cap.alongX ? start.first : start.second;
            const int retreat = (cap.station-station)*cap.direction;
            for (int row = 0; row <= retreat; ++row) for (int lane = -1; lane <= 1; ++lane) {
                const auto at = OnLine(cap.alongX,cap.station-row*cap.direction,cap.line+lane);
                const auto prior = scene.cells.find(at);
                const int tile = row ? pavedRoadsIndex_+!cap.alongX : cap.tile;
                if (prior == scene.cells.end() || prior->second.tile != tile || prior->second.level != cap.level
                    || prior->second.ramp || prior->second.overlay >= 0) return false;
                auto ground = prior->second;
                ground.tile = ground.sub = 0;
                ground.locked = false;
                if (!cleared.emplace(at,ground).second) return false;
            }
            return true;
        };
        if (!openCap(first,route.front()) || (junctionTile < 0 && !openCap(last,route.back()))) return false;
        const auto target = route.back();
        const auto ground = [&](XY at) -> RoadSurface {
            const auto found = scene.cells.find(at);
            if (found == scene.cells.end()) return {};
            const auto& cell = found->second;
            if (cell.overlay >= 0 || cell.ramp > 4 || scene.shapes.count(cell.tile)) return {};
            if (cleared.count(at) || (junctionTile >= 0 && cell.tile == last.tile
                && std::abs(at.first-target.first) <= 1 && std::abs(at.second-target.second) <= 1)) return {cell.level,0};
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
        if (junctionTile >= 0 && !StampHighwayImage(scene,paving,junctionTile,
            {target.first-1,target.second-1},last.level,false)) return false;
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
        for (const auto& [at,cell] : cleared) connected.cells.at(at) = cell;
        if (!joinPaving(connected,paving)) return false;
        for (const auto& [at,cell] : cleared)
            if (!paving.count(at)) WorkAt(at.first,at.second).Byte(69) = 0;
        scene = std::move(connected);
        const auto a = route.front(), b = route.back();
        if (walkDistance >= 0) DiagLog("HIGHWAY-NEAR-LINK cap=%d,%d target=%d,%d walk=%d bends=%zu cells=%zu",
            center(first).first,center(first).second,b.first,b.second,walkDistance,route.size()-2,paving.size());
        else DiagLog("HIGHWAY-LINK from=%d,%d to=%d,%d bends=%zu cells=%zu",a.first,a.second,b.first,b.second,route.size()-2,paving.size());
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
            if (fitLink(first,last,{a,b})) continue;
            // A straight pair of real caps can face a narrow obstacle even
            // though both approaches are usable. Try a bounded lateral
            // bypass, returning to the original line before the other cap.
            // fitLink checks every native bend and three-lane row, then
            // commits only after the complete joined scene passes its audits.
            const int span = std::abs(last.station-first.station);
            bool joined = false;
            for (int offset : {5,-5,7,-7,9,-9,11,-11}) {
                for (int lead : {3,4,5}) for (int tail : {3,4,5}) {
                    if (joined) break;
                    if (span-lead-tail < 3) continue;
                    const int begin = first.station+first.direction*lead;
                    const int end = last.station-first.direction*tail;
                    const int side = first.line+offset;
                    if (fitLink(first,last,{a,OnLine(first.alongX,begin,first.line),
                        OnLine(first.alongX,begin,side),OnLine(first.alongX,end,side),
                        OnLine(first.alongX,end,first.line),b})) { joined = true; break; }
                }
                if (joined) break;
            }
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
        const auto join = [&](int distance, int level, int back, int junctionTile) {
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
                || !StampHighwayImage(terrain,paving,junctionTile,{target.first-1,target.second-1},level,false)) return false;
            if (!joinPaving(terrain,paving)) return false;
            scene = std::move(terrain);
            DiagLog("HIGHWAY-MERGE cap=%d,%d junction=%d,%d drop=%d",pos(0).first,pos(0).second,
                target.first,target.second,cap.level-level);
            return true;
        };
        // The closest legal stop is immediately before the first of the
        // through road's three lanes, two cells from the junction center.
        for (int distance = 2; distance <= 14; ++distance) {
            const auto target = scene.cells.find(pos(distance));
            if (target == scene.cells.end()) break;
            const int tile = target->second.tile;
            const int slot = tile-pavedRoadsIndex_;
            const bool existingJunction = slot >= 2 && slot <= 8;
            if ((tile != cross && !existingJunction) || !AllowsIslandCrossing(pos(0),target->first)) continue;
            const int level = target->second.level;
            bool flatJunction = true;
            for (int row = -1; row <= 1; ++row) for (int lane = -1; lane <= 1; ++lane) {
                const auto cell = scene.cells.find(pos(distance+row,lane));
                flatJunction &= cell != scene.cells.end() && cell->second.tile == tile
                    && cell->second.level == level && !cell->second.ramp && cell->second.overlay < 0;
            }
            // A three-lane road appears first at its shoulder. Only the
            // middle row has room for every frame of the native junction.
            if (!flatJunction) continue;
            int junctionTile = pavedRoadsIndex_+tee;
            if (existingJunction) {
                const auto& piece = Pieces[slot];
                const int incoming = Pieces[21+cap.tile-pavedRoadEndsIndex_].road.front().direction;
                const bool alreadyConnected = std::any_of(piece.road.begin(),piece.road.begin()+piece.roadCount,
                    [&](const MapGenHighways::Port& port) { return port.direction == incoming; });
                junctionTile = alreadyConnected ? tile : pavedRoadsIndex_+2;
            }
            for (const int back : {0,-1,1,2,3}) {
                if (back && cap.level != level+4) break;
                const auto crest = scene.cells.find(pos(-back));
                if (crest == scene.cells.end() || crest->second.level != cap.level || crest->second.ramp
                    || (back > 0 && crest->second.tile != straight)) continue;
                if (join(distance,level,back,junctionTile)) break;
            }
            break;
        }
    }

    // A cap may be close to a road without facing a free junction row.
    // First measure actual wheel travel. Then fit complete native images,
    // including a short offset or a turn starting inside the old approach.
    constexpr int FitRoom = 4;
    const auto occupied = OccupiedLandCells(scene);
    const auto decks = OverlayBridgeTravelSurfaces(scene);
    struct NearTarget { Cap end; int junction, walk; };
    const auto nearTargets = [&](const Cap& cap) {
        const auto from = center(cap);
        const auto distances = LandTravelDistances(scene,from,occupied,NearHighwayJoinSteps,decks);
        std::map<std::pair<XY,int>,NearTarget> matches;
        const auto offer = [&](const Cap& target,int junction,int walk) {
            const auto at = center(target);
            if (!AllowsIslandCrossing(from,at)) return;
            const auto key = std::make_pair(at,(target.alongX ? 0 : 2)+(target.direction < 0));
            const auto [found,added] = matches.emplace(key,NearTarget{target,junction,walk});
            if (!added) found->second.walk = (std::min)(found->second.walk,walk);
        };
        for (const auto& other : caps) {
            if (center(other) == from || !live(other)) continue;
            for (int lane = -1; lane <= 1; ++lane) {
                const auto distance = distances.find(OnLine(other.alongX,other.station,other.line+lane));
                if (distance != distances.end()) offer(other,-1,distance->second);
            }
        }
        for (const auto& [hit,walk] : distances) {
            if (!walk) continue;
            const auto& cell = scene.cells.at(hit);
            const int slot = cell.tile-pavedRoadsIndex_;
            if (!(slot == 0 || slot == 1 || (slot >= 5 && slot <= 8))) continue;
            const auto& piece = Pieces[slot];
            const auto& frames = scene.roadShapes.at(cell.tile).frames;
            const auto frame = std::find_if(frames.begin(),frames.end(),[&](const Frame& f) { return f.sub == cell.sub; });
            if (frame == frames.end()) continue;
            const XY seen{hit.first-frame->x+piece.centerX,hit.second-frame->y+piece.centerY};
            const bool roadAlongX = slot == 0 || slot == 5 || slot == 7;
            const int line = roadAlongX ? seen.second : seen.first;
            const int station = roadAlongX ? seen.first : seen.second;
            if (roadAlongX == cap.alongX && line == cap.line && std::any_of(runs.begin(),runs.end(),[&](const HighwayRun& run) {
                return run.alongX == roadAlongX && run.line == line
                    && (std::min)(station,cap.station) >= run.first && (std::max)(station,cap.station) <= run.last;
            })) continue;

            const auto sameRoad = [&](XY at) {
                const auto c = scene.cells.find(at);
                return c != scene.cells.end() && c->second.tile == cell.tile && c->second.level == cell.level
                    && !c->second.ramp && c->second.overlay < 0;
            };
            constexpr int offsets[] = {0,1,-1,2,-2,3,-3,4,-4};
            for (const int shift : offsets) {
                if (slot >= 5 && shift) break;
                const auto at = OnLine(roadAlongX,station+shift,line);
                bool clear = true;
                for (int s = (std::min)(station,station+shift-1); s <= (std::max)(station,station+shift+1); ++s)
                    for (int lane = -1; lane <= 1; ++lane) clear &= sameRoad(OnLine(roadAlongX,s,line+lane));
                if (!clear) continue;
                for (const int direction : {-1,1}) {
                    const int tee = roadAlongX ? (direction > 0 ? 5 : 7) : (direction > 0 ? 8 : 6);
                    if (slot >= 5 && (slot == tee || (slot%2 != tee%2))) continue;
                    const bool alongX = !roadAlongX;
                    offer({alongX,alongX ? at.second : at.first,alongX ? at.first : at.second,direction,
                        cell.level,cell.tile},pavedRoadsIndex_+(slot >= 5 ? 2 : tee),walk);
                }
            }
        }
        std::vector<NearTarget> result;
        for (const auto& match : matches) result.push_back(match.second);
        std::stable_sort(result.begin(),result.end(),[&](const NearTarget& a,const NearTarget& b) {
            return std::make_pair(a.walk,gap(from,center(a.end))) < std::make_pair(b.walk,gap(from,center(b.end)));
        });
        return result;
    };
    const auto tryNear = [&](const Cap& cap,const NearTarget& target) {
        const auto shifted = [&](Cap end,int back) { end.station -= back*end.direction; return end; };
        for (int total = 0; total <= FitRoom+(target.junction < 0 ? FitRoom : 0); ++total) {
            for (int back = (std::max)(0,total-FitRoom); back <= (std::min)(total,FitRoom); ++back) {
                if (target.junction >= 0 && back != total) continue;
                const auto first = shifted(cap,back), last = shifted(target.end,total-back);
                const auto a = center(first), b = center(last);
                const auto fit = [&](const std::vector<XY>& route) {
                    return fitLink(cap,target.end,route,target.junction,target.walk);
                };
                if (first.alongX != last.alongX) {
                    const auto bend = OnLine(first.alongX,last.line,first.line);
                    if (projectsForward(first,bend) && projectsForward(last,bend) && fit({a,bend,b})) return true;
                    continue;
                }
                if (first.line == last.line) {
                    if (first.direction != last.direction && projectsForward(first,b) && fit({a,b})) return true;
                    continue;
                }
                const int middle = (first.station+last.station)/2;
                const int reach = std::abs(first.station-last.station)/2+FitRoom;
                for (int offset = 0; offset <= 2*reach; ++offset) {
                    const int station = middle+(offset%2 ? (offset+1)/2 : -offset/2);
                    const auto u = OnLine(first.alongX,station,first.line), v = OnLine(last.alongX,station,last.line);
                    if (projectsForward(first,u) && projectsForward(last,v) && fit({a,u,v,b})) return true;
                }
            }
        }
        return false;
    };
    bool joined = false;
    do {
        joined = false;
        for (const auto& cap : caps) {
            if (!live(cap)) continue;
            const auto targets = nearTargets(cap);
            for (const auto& target : targets) {
                if (!tryNear(cap,target)) continue;
                joined = true;
                break;
            }
            if (live(cap) && !targets.empty()) DiagLog("HIGHWAY-NEAR-LINK open cap=%d,%d target=%d,%d walk=%d fits=0 candidates=%zu",
                center(cap).first,center(cap).second,center(targets.front().end).first,center(targets.front().end).second,
                targets.front().walk,targets.size());
        }
    } while (joined);
}

bool RandomMapGenerator::ContinueHighwayOverLowBridge(const Snapshot& scene, const HighwayOpenEnd& end, bool allowLanding)
{
    if (!config_.connectivity) return false;
    const auto sites = SurveyLowBridges(true, LowBridgeApproach::Paved, nullptr, nullptr, &end);
    if (sites.empty()) return false;
    const bool alongX = end.direction % 2 == 0;
    const int sign = end.direction < 2 ? 1 : -1;
    const int line = alongX ? end.at.second : end.at.first;
    const int start = alongX ? end.at.first : end.at.second;
    const int level = scene.cells.at(end.at).level;
    const int straight = pavedRoadsIndex_ + !alongX, crossing = pavedRoadsIndex_ + alongX;
    const int tee = alongX ? (sign > 0 ? 6 : 8) : (sign > 0 ? 7 : 5);
    const auto at = [&](int row, int lane = 0) { return OnLine(alongX, row, line + lane); };
    const auto flatLand = [&](XY at) {
        const auto found = scene.cells.find(at);
        if (found == scene.cells.end()) return false;
        const auto& cell = found->second;
        const auto* live = GetCellAt(at.first, at.second);
        if (!live || cell.level != level || cell.ramp || cell.overlay >= 0 || cell.waterfallPlane
            || (live->AltFlags & AltCellFlags_ContainsBuilding) || IsStartBuildingApron(at.first, at.second)) return false;
        if (cell.tile == end.tile && (alongX ? at.first : at.second) == start) return true;
        if (cell.locked || scene.shapes.count(cell.tile) || scene.roadShapes.count(cell.tile)
            || (scene.terrainObjects && scene.terrainObjects->count(at))) return false;
        const auto* f = TileCellAttrAt(cell.tile, cell.sub);
        return f && f->hasFrame && (scene.wheelLandMask & (1u << LandTypeFromTerrainType(f->terrainType)));
    };
    const auto stampRow = [&](RoadEdits& paving, int row) {
        for (int lane = -1; lane <= 1; ++lane) if (!flatLand(at(row, lane))) return false;
        return StampHighwayImage(scene, paving, straight, at(row, -1), level, false);
    };
    for (const auto& site : sites) {
        if (site.level != level) continue;
        const int first = alongX ? site.x : site.y, last = first + site.length;
        const int nearBank = sign > 0 ? first : last, farBank = sign > 0 ? last : first;
        RoadEdits paving;
        bool fits = true;
        for (int row = start; row != nearBank && fits; row += sign) fits = stampRow(paving, row);
        if (!fits) continue;
        // Match a real road across the river before modifying either bank.
        // The search follows the cap bearing and the same three-lane tread.
        int junction = farBank, landing = farBank;
        for (int offset = 1; offset <= BridgeApron + 14; ++offset) {
            const int row = farBank + offset * sign;
            const auto hit = scene.cells.find(at(row));
            if (hit == scene.cells.end()) break;
            if (hit->second.tile == crossing) {
                bool complete = offset >= BridgeApron;
                for (int step = 0; step < 3 && complete; ++step) for (int lane = -1; lane <= 1; ++lane) {
                    const auto member = scene.cells.find(at(row + step * sign, lane));
                    complete &= member != scene.cells.end() && member->second.tile == crossing
                        && member->second.level == level && !member->second.ramp && member->second.overlay < 0;
                }
                if (complete) junction = row + sign;
                break;
            }
            if (!stampRow(paving, row)) break;
            landing = row;
        }
        if (junction != farBank) {
            if (!StampHighwayImage(scene,paving,pavedRoadsIndex_+tee,
                {at(junction).first-1,at(junction).second-1},level,false)) continue;
        } else {
            // Once a complete landing fits, the new cap becomes another
            // route entry. A river crossing need not wait for an unrelated
            // highway to have appeared on the other bank.
            if (!allowLanding || std::abs(landing-farBank) < BridgeApron) continue;
            constexpr int caps[]{0,3,2,1};
            for (int lane = -1; lane <= 1; ++lane) paving.erase(at(landing,lane));
            if (!StampHighwayImage(scene,paving,pavedRoadEndsIndex_+caps[end.direction],at(landing,-1),level,false)) continue;
        }
        auto connected = scene;
        for (const auto& [point, cell] : paving) connected.cells.at(point) = cell;
        if (!StagePavedLowDeck(connected, {site.x, site.y}, alongX, site.length, [&](XY point, const Cell& cell) {
            return !cell.locked || (IsWetSurface(scene, cell) && !IsHighWoodBridgeClearance(point.first, point.second));
        })) continue;
        const auto proof = Check(connected);
        if (proof.HardErrors() || !HighwaySpacingIssue(connected).code.empty()
            || !WaterLandformsIntact(connected) || !PreservesLandAccess(scene, connected)) continue;
        const WheelNetwork access(connected,OccupiedLandCells(connected),false,false);
        const int entry = access.Component(end.at);
        if (entry < 0 || access.Component(at(junction == farBank ? landing : junction)) != entry) continue;
        ApplyTerrainConnectionChanges(connected);
        for (const auto& edit : paving) {
            const auto [x,y] = edit.first;
            protectedLandRouteCells_.insert(edit.first);
            WorkAt(x,y).Byte(69) = 1;
        }
        for (int row = first; row <= last; ++row) for (int lane = -1; lane <= 1; ++lane) {
            const auto xy = at(row, lane);
            const auto& surface = connected.cells.at(xy);
            auto* cell = GetCellAt(xy.first, xy.second);
            cell->OverlayTypeIndex = surface.overlay;
            cell->OverlayData = static_cast<uint8_t>(surface.overlayData);
            WorkAt(xy.first, xy.second).Byte(69) = 1;
        }
        const auto [x,y] = at((first + last) / 2);
        placedBridges_.push_back({static_cast<int16_t>(x), static_cast<int16_t>(y)});
        ProtectWoodBridgeLandings();
        const auto [ex,ey] = at(junction == farBank ? landing : junction);
        DiagLog("HIGHWAY-LOW-CONTINUE start=%d,%d end=%d,%d junction=%d deck=%d..%d",
            end.at.first,end.at.second,ex,ey,junction != farBank,first,last);
        return true;
    }
    return false;
}

bool RandomMapGenerator::ContinueHighwayOverWater(const Snapshot& scene, const ElevatedBridgeSurvey& survey,
    const HighwayOpenEnd& end)
{
    using MapGenWoodBridges::ApproachCell;
    using MapGenWoodBridges::Heads;
    if (!config_.connectivity) return false;
    if (ContinueHighwayOverLowBridge(scene, end)) return true;
    if (waterCliffsIndex_ < 0) return false;
    const bool alongX = end.direction % 2 == 0;
    const int sign = end.direction < 2 ? 1 : -1;
    const int line = alongX ? end.at.second : end.at.first;
    const int start = alongX ? end.at.first : end.at.second;
    const auto at = [&](int station, int lane = 0) { return OnLine(alongX,station,line+lane); };
    const auto station = [&](XY cell) { return alongX ? cell.first : cell.second; };
    const auto entry = [&](const ElevatedBridgeSite& site) {
        return ApproachCell(Heads[site.direction],site.head.x,site.head.y,0,0);
    };
    const auto faces = [&](const ElevatedBridgeSite& site,int direction) {
        const auto& facing = Heads[site.direction];
        const auto apron = entry(site);
        return (facing.dx != 0) == alongX && facing.dx+facing.dy == direction && apron == at(station(apron));
    };
    std::vector<const ElevatedBridgeSite*> nearHeads;
    for (const auto& site : survey.sites) {
        const int distance = (station(entry(site))-start)*sign;
        if (distance >= 0 && distance <= 3*BridgeApron && faces(site,sign)
            && site.head.datum+4 == scene.cells.at(end.at).level) nearHeads.push_back(&site);
    }
    std::vector<ElevatedBridgeSite> adjustedHeads;
    if (nearHeads.empty()) {
        const int datum = scene.cells.at(end.at).level-4;
        const auto water = scene.cells.find(at(start+8*sign));
        if (datum < 0 || water == scene.cells.end() || !IsWetSurface(scene,water->second))
            return false;
        const auto surveyArea = Crop(scene,end.at.first-12,end.at.second-12,end.at.first+12,end.at.second+12);
        const auto native = Check(surveyArea);
        const int dryDirection = (alongX ? 0 : 2)+(sign < 0);
        const int wetDirection = sign > 0 ? (alongX ? 4 : 5) : dryDirection;
        const int variants = dryDirection == wetDirection ? 1 : 2;
        for (int variant = 0; variant < variants; ++variant) for (int offset : {0,1,2}) {
            const int direction = variant ? wetDirection : dryDirection;
            const auto& facing = Heads[direction];
            const int headTile = bridgeSetIndex_+facing.slot-1;
            const auto art = scene.shapes.find(headTile);
            if (art == scene.shapes.end()) continue;
            const auto apron = at(start+offset*sign);
            const XY origin{apron.first-facing.entryX,apron.second-facing.entryY};
            std::set<XY> footprint;
            bool clear = true;
            for (const auto& frame : art->second.frames) {
                const XY xy{origin.first+frame.x,origin.second+frame.y};
                const auto found = scene.cells.find(xy);
                if (found == scene.cells.end() || found->second.locked || found->second.overlay >= 0
                    || found->second.ramp || found->second.waterfallPlane || scene.roadShapes.count(found->second.tile)) {
                    clear = false;
                    break;
                }
                footprint.insert(xy);
            }
            if (!clear) continue;
            ElevatedBridgeSite cut{{origin.first,origin.second,headTile,datum,true},direction,{},{}};
            for (const auto& image : native.pieces) {
                const auto& shape = scene.shapes.at(image.tile);
                if (!std::any_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& frame) {
                    return footprint.count({image.x+frame.x,image.y+frame.y}) != 0;
                })) continue;
                if (shape.kind == Kind::Water) continue;
                if (!image.complete || image.datum != datum || (shape.kind != Kind::Shore
                    && shape.kind != Kind::Cliff && shape.kind != Kind::WaterCliff)) {
                    clear = false;
                    break;
                }
                cut.removed.push_back(image);
            }
            if (clear && !cut.removed.empty()) adjustedHeads.push_back(std::move(cut));
        }
        for (const auto& cut : adjustedHeads) nearHeads.push_back(&cut);
    }
    if (nearHeads.empty()) return false;
    std::sort(nearHeads.begin(),nearHeads.end(),[&](const auto* a,const auto* b) {
        return (station(entry(*a))-station(entry(*b)))*sign < 0;
    });
    std::optional<HighwayRelayLibrary> relays;
    const int side = size_.workSide;
    const auto present = [&](XY cell) { return scene.cells.count(cell) != 0; };
    for (const auto* nearHead : nearHeads) {
        const int datum = nearHead->head.datum, nearApron = station(entry(*nearHead)), nearDock = nearApron+3*sign;
        const bool newHead = std::any_of(adjustedHeads.begin(),adjustedHeads.end(),[&](const ElevatedBridgeSite& site) {
            return nearHead == &site;
        });
        const auto ordinaryWater = [&](XY point) {
            const auto cell = scene.cells.find(point);
            if (cell == scene.cells.end() || cell->second.level != datum || cell->second.locked
                || cell->second.overlay >= 0 || cell->second.waterfallPlane) return false;
            const auto art = scene.shapes.find(cell->second.tile);
            return art != scene.shapes.end() && art->second.kind == Kind::Water && art->second.frames.size() == 1
                && art->second.slot != 7 && art->second.slot != 8 && art->second.slot != 14;
        };
        int water = 0, firstLand = -1, dry = 0;
        for (int i = nearDock; present(at(i)); i += sign) {
            water += ordinaryWater(at(i));
            const auto& cell = scene.cells.at(at(i));
            const bool clearLand = cell.level == datum && !cell.ramp && !cell.locked && cell.overlay < 0
                && !scene.shapes.count(cell.tile) && !scene.roadShapes.count(cell.tile);
            dry = clearLand ? dry+1 : 0;
            if (dry == BridgeApron && water >= 8) {
                firstLand = i-sign*(BridgeApron-1);
                break;
            }
            if (cell.level > datum && water >= 8) break;
        }
        DiagLog("HIGHWAY-WATER-CONTINUE survey cap=%d,%d apron=%d shore=%d water=%d local-head=%d",
            end.at.first,end.at.second,nearApron,firstLand,water,newHead);
        const auto tryCrossing = [&](const Snapshot& ground, const ElevatedBridgeSite& farHead, bool addedGrade) {
            const int farApron = station(entry(farHead)), farDock = farApron-3*sign;
            const int length = (farDock-nearDock)*sign+1;
            const auto reject = [&]([[maybe_unused]] const char* reason) {
                DiagLog("HIGHWAY-WATER-CONTINUE rejected %s near=%d far=%d length=%d",reason,nearApron,farApron,length);
                return false;
            };
            if (length < 8 || !AllowsIslandCrossing(end.at,entry(farHead))) return false;
            int spanWater = 0;
            for (int i = nearDock; i != farDock+sign; i += sign) spanWater += ordinaryWater(at(i));
            if (spanWater < 8 || spanWater*2 < length) return false;
            const int first = (std::min)(nearDock,farDock), last = (std::max)(nearDock,farDock);
            LakeSpans chain{{{first,last}}, {}};
            if (length > MapGenWoodBridges::MaxOverlayCells) {
                if (!relays) relays = PrepareHighwayRelays(scene);
                chain = PlanLakeSpans(first,last,relays->straight[alongX],[&](int i,const LakeRelay& island) {
                    const auto origin = at(i);
                    return std::all_of(island.collar.begin(),island.collar.end(),[&](XY xy) {
                        return ordinaryWater({origin.first+xy.first,origin.second+xy.second});
                    });
                },[&](int i,int size,int recipe) {
                    return std::abs(size-22)*3 + static_cast<int>(CoordHash(i,line,config_.mapRngSeed+recipe)%37);
                });
            }
            if (chain.spans.empty()) return reject("relay fit");
            Snapshot trial;
            const std::vector<const ElevatedBridgeSite*> heads{nearHead,&farHead};
            if (!StageElevatedHeads(ground,heads,trial)) return reject("heads");
            if (newHead) for (const auto& removed : nearHead->removed) {
                const auto& shape = scene.shapes.at(removed.tile);
                for (const auto& frame : shape.frames) {
                    const XY xy{removed.x+frame.x,removed.y+frame.y};
                    auto& cell = trial.cells.at(xy);
                    if (cell.tile != 0 || cell.level != datum || !IsWetSurface(scene,scene.cells.at(xy))) continue;
                    cell.tile = MapGenConnections::WaterFillTile(scene);
                }
            }
            std::vector<PlacedLakeRelay> islands;
            for (const auto& relay : chain.relays)
                islands.push_back({at(relay.station),&relays->straight[alongX][relay.recipe],alongX,true});
            ShapePlacedLakeRelays(scene,islands,ordinaryWater,
                [&](int x,int y,uint32_t salt) { return CoordHash(x,y,config_.mapRngSeed ^ salt); });
            for (const auto& island : islands) {
                for (const auto& [xy,proposed] : island.Art().cells) {
                    auto cell = proposed;
                    cell.level += datum;
                    trial.cells.at({island.origin.first+xy.first,island.origin.second+xy.second}) = cell;
                }
            }
            if (!std::all_of(chain.spans.begin(),chain.spans.end(),[&](const LakeSpan& span) {
                return StageElevatedDeck(trial,at(span.first),alongX,span.last-span.first+1,datum,true);
            })) return reject("deck");

            const auto shores = HighwayShoreLevels(trial,side);
            const auto surface = [&](XY point) -> RoadSurface {
                const auto cell = trial.cells.find(point);
                if (cell == trial.cells.end()) return {};
                const auto& c = cell->second;
                const bool replacingCap = station(point) == start && c.tile == end.tile;
                if (c.overlay >= 0 || IsStartBuildingApron(point.first,point.second)
                    || trial.shapes.count(c.tile) || (!replacingCap && (c.locked || trial.roadShapes.count(c.tile)))
                    || HighwayNeedsShoreSetback(c.level,shores[point.first+side*point.second])) return {};
                const auto* f = TileCellAttrAt(c.tile,c.sub);
                if (!f || !f->hasFrame || c.ramp > 4
                    || !(trial.wheelLandMask & (1u << LandTypeFromTerrainType(f->terrainType)))) return {};
                return {c.level,c.ramp};
            };
            const auto row = [&](bool axis,int rowLine,int i) { return HighwayRow(axis,rowLine,i,surface); };
            const auto landing = FollowHighwayGround(alongX,line,farApron,sign,row,surface,present);
            const int stop = landing.Last(sign);
            const auto finish = at(landing.station);
            if (!row(alongX,line,farApron).Flat() || (landing.station-farApron)*sign+1 < BridgeApron
                || (addedGrade && (landing.grades < 4 || trial.cells.at(finish).level != datum))
                || (!landing.Open() && HighwayEndFacesRamp(trial,alongX,line,landing.station,sign))) return reject("landing");

            RoadEdits paving;
            const int straight = pavedRoadsIndex_+!alongX;
            RoadSurface previous{datum+4,0};
            for (int i = start; i != nearApron+sign; i += sign) {
                const auto strip = row(alongX,line,i);
                if (!strip.Flat() || strip.level != datum+4
                    || !StampHighwayImage(trial,paving,straight,at(i,-1),strip.level,false)) return reject("departure paving");
            }
            for (int i = farApron; i != stop+sign; i += sign) {
                const bool clip = (i-landing.station)*sign > 0;
                const auto strip = row(alongX,line,clip ? landing.station : i);
                const int tile = !landing.Open() && i == stop ? end.tile
                    : strip.slope ? pavedRoadSlopesIndex_+strip.slope-1 : straight;
                if (!strip.Follows(previous,sign) || !StampHighwayImage(trial,paving,tile,at(i,-1),strip.level,clip))
                    return reject("arrival paving");
                previous = strip;
            }
            for (const auto& [xy,c] : paving) trial.cells.at(xy) = c;
            auto proof = Check(trial);
            if (proof.HardErrors()) RepairElevatedBridgeShoulders(trial,proof,heads);
            if (newHead && proof.HardErrors()) {
                const int x = nearHead->head.x, y = nearHead->head.y;
                const auto before = Crop(scene,x-12,y-12,x+12,y+12);
                auto shoulders = Crop(trial,x-12,y-12,x+12,y+12);
                int budget = 2;
                CloseNativeCoastStyle(before,shoulders,budget);
                const auto fixed = Repair(shoulders,192,12,RepairScope::All).after;
                if (fixed.HardErrors() < Check(Crop(trial,x-12,y-12,x+12,y+12)).HardErrors()) {
                    for (const auto& [xy,cell] : shoulders.cells) trial.cells.at(xy) = cell;
                    proof = Check(trial);
                }
            }
            if (proof.HardErrors()) {
                for (const auto& issue : proof.issues) if (issue.hard)
                    DiagLog("HIGHWAY-WATER-CONTINUE seam near=%d far=%d %s at=%d,%d tile=%d other=%d",
                        nearApron,farApron,issue.code.c_str(),issue.x,issue.y,issue.tile,issue.otherTile);
                return reject("native seam");
            }
            if (!WaterLandformsIntact(trial) || !PreservesLandAccess(scene,trial)) return reject("access");
            if (!HighwaySpacingIssue(trial).code.empty()) return reject("spacing");
            const WheelNetwork wheels(trial,OccupiedLandCells(trial),false,false);
            if (wheels.Component(end.at) < 0 || wheels.Component(end.at) != wheels.Component(finish)) return reject("wheel links");

            const auto markSize = static_cast<size_t>(side)*side;
            if (decorativeTerrain_.size() < markSize) decorativeTerrain_.resize(markSize,0);
            ApplyTerrainConnectionChanges(trial);
            for (const auto& [xy,now] : trial.cells) {
                const auto& old = scene.cells.at(xy);
                if (now.overlay != old.overlay || now.overlayData != old.overlayData) {
                    auto* live = GetCellAt(xy.first,xy.second);
                    live->OverlayTypeIndex = now.overlay;
                    live->OverlayData = static_cast<uint8_t>(now.overlayData);
                    WorkAt(xy.first,xy.second).Byte(69) = 1;
                }
                if (now.builtIsland && !old.builtIsland)
                    decorativeTerrain_[xy.first+side*xy.second] |= WaterCliffIslandMark;
            }
            for (const auto& [xy,cell] : paving) {
                protectedLandRouteCells_.insert(xy);
                WorkAt(xy.first,xy.second).Byte(69) = 1;
            }
            for (const auto& span : chain.spans) {
                const auto middle = at((span.first+span.last)/2);
                placedBridges_.push_back({static_cast<int16_t>(middle.first),static_cast<int16_t>(middle.second)});
                protectedLandRouteCells_.insert(at(span.first-2));
                protectedLandRouteCells_.insert(at(span.last+2));
                DiagLog("HIGHWAY-LAKE span axis=%c line=%d stations=%d..%d",alongX ? 'X' : 'Y',line,span.first,span.last);
            }
            ProtectWoodBridgeLandings();
            DiagLog("HIGHWAY-WATER-CONTINUE start=%d,%d end=%d,%d spans=%zu relays=%zu bank-grade=%d",
                end.at.first,end.at.second,finish.first,finish.second,chain.spans.size(),chain.relays.size(),addedGrade);
            return true;
        };
        for (const auto& farHead : survey.sites)
            if (farHead.head.datum == datum && faces(farHead,-sign) && (station(entry(farHead))-nearDock)*sign >= 8
                && tryCrossing(scene,farHead,false)) return true;

        if (firstLand < 0) continue;
        const int direction = (alongX ? 0 : 2) + (sign > 0);
        const auto& facing = Heads[direction];
        const int headTile = bridgeSetIndex_+facing.slot-1;
        int terraces = 0, mouths = 0;
        for (int setback : {5,9,13,17,21}) for (int crest : {7,9}) {
            const int farApron = firstLand+setback*sign;
            const auto landing = at(farApron);
            const auto startOfCrest = at(farApron-(sign < 0 ? crest : 0));
            RoadEdits formation;
            auto bank = scene;
            bank.baseLevel = datum;
            if (!BuildDryCliffTerrace(bank,alongX,crest,formation,sign < 0,&startOfCrest,0,headTile)) continue;
            ++terraces;
            bank.baseLevel = scene.baseLevel;
            ApplyHighwayBank(bank,formation,startOfCrest,datum);
            const XY head{landing.first-facing.entryX,landing.second-facing.entryY};
            const auto local = Crop(bank,head.first-8,head.second-8,head.first+8,head.second+8);
            const auto fitted = SurveyElevatedBridges(local,Check(local),true,false);
            for (const auto& farHead : fitted.sites) {
                if (farHead.head.x != head.first || farHead.head.y != head.second || farHead.head.tile != headTile) continue;
                ++mouths;
                if (tryCrossing(bank,farHead,true)) return true;
            }
        }
        DiagLog("HIGHWAY-WATER-CONTINUE no legal onward crossing cap=%d,%d nearHead=%d first-land=%d water=%d terraces=%d mouths=%d",
            end.at.first,end.at.second,nearApron,firstLand,water,terraces,mouths);
    }
    return false;
}

void RandomMapGenerator::ExtendHighwayEnds()
{
    if (config_.editorSelection[0] || !config_.highwayDensity || pavedRoadEndsIndex_ < 0 || pavedRoadSlopesIndex_ < 0)
        return;
    auto scene = CaptureTerrainConnections();
    std::vector<HighwayOpenEnd> ends;
    std::set<std::pair<XY,int>> seen;
    const auto surveyEnds = [&] {
        for (const auto& [origin,cell] : scene.cells) {
            if (cell.sub || !InSet(cell.tile,pavedRoadEndsIndex_,4)) continue;
            const auto& cap = Pieces[21+cell.tile-pavedRoadEndsIndex_];
            const XY at{origin.first+cap.centerX,origin.second+cap.centerY};
            const auto direction = (cap.road.front().direction / 2 + 1) % 4;
            const auto center = scene.cells.find(at);
            if (center != scene.cells.end() && center->second.tile == cell.tile && seen.emplace(at,direction).second)
                ends.push_back({at,direction,cell.tile});
        }
    };
    surveyEnds();
    if (ends.empty()) return;
    auto survey = SurveyElevatedBridges(scene,Check(scene),true);
    bool extended = false;
    const auto retreatToApproach = [&](const HighwayOpenEnd& end) {
        // When the cap touches the first obstacle, the native turn or
        // slope may need to begin in the road's own last few rows. Reuse
        // those straight rows in a draft. The live cap stays there until a
        // complete replacement route has passed all its usual proofs.
        const bool alongX = end.direction%2 == 0;
        const int sign = end.direction < 2 ? 1 : -1;
        const int line = alongX ? end.at.second : end.at.first;
        const int station = alongX ? end.at.first : end.at.second;
        const int level = scene.cells.at(end.at).level;
        const auto at = [&](int step,int lane = 0) { return OnLine(alongX,station+step*sign,line+lane); };
        bool obstructed = false;
        for (int step = 1; step <= 5; ++step) for (int lane = -1; lane <= 1; ++lane) {
            const auto cell = scene.cells.find(at(step,lane));
            if (cell == scene.cells.end()) continue;
            const auto art = scene.shapes.find(cell->second.tile);
            if (art != scene.shapes.end() && (art->second.kind == Kind::Cliff || art->second.kind == Kind::WaterCliff
                || art->second.kind == Kind::Shore || art->second.kind == Kind::Water)) obstructed = true;
        }
        if (!obstructed) return false;
        constexpr int ApproachRetreat = 5;
        const int straight = pavedRoadsIndex_+!alongX;
        for (int step = -ApproachRetreat; step <= 0; ++step) for (int lane = -1; lane <= 1; ++lane) {
            const auto original = scene.cells.find(at(step,lane));
            if (original == scene.cells.end() || original->second.tile != (step ? straight : end.tile)
                || original->second.level != level || original->second.overlay >= 0 || original->second.ramp) return false;
        }
        Snapshot retracted = scene;
        RoadEdits cap;
        if (!StampHighwayImage(scene,cap,end.tile,at(-ApproachRetreat,-1),level,false)) return false;
        for (const auto& [xy,cell] : cap) retracted.cells.at(xy) = cell;
        for (int step = 1-ApproachRetreat; step <= 0; ++step) for (int lane = -1; lane <= 1; ++lane) {
            auto& cell = retracted.cells.at(at(step,lane));
            cell.tile = cell.sub = 0;
            cell.locked = cell.reservedLandRoute = false;
        }
        const HighwayOpenEnd shifted{at(-ApproachRetreat),end.direction,end.tile};
        const auto otherSpans = SurveyElevatedBridges(retracted,Check(retracted),true);
        if (!PlacePlannedHighway(retracted,otherSpans,&shifted)) return false;
        DiagLog("HIGHWAY-APPROACH start=%d,%d moved-from=%d,%d",shifted.at.first,shifted.at.second,end.at.first,end.at.second);
        return true;
    };
    for (size_t i = 0; i < ends.size(); ++i) {
        const auto end = ends[i];
        if (scene.cells.at(end.at).tile != end.tile) continue;
        if (!ContinueHighwayOverWater(scene,survey,end) && !PlacePlannedHighway(scene,survey,&end)
            && !ContinueHighwayOverLowBridge(scene,end,true) && !retreatToApproach(end)) continue;
        extended = true;
        scene = CaptureTerrainConnections();
        survey = SurveyElevatedBridges(scene,Check(scene),true);
        surveyEnds();
    }
    if (extended) JoinHighwayApproaches();
}

void RandomMapGenerator::PlaceDecorativeHighwayBridges()
{
    using namespace MapGenWoodBridges;
    if (config_.editorSelection[0] || !config_.highwayDensity || !UsesIslandWaterLayout(config_.landType)
        || config_.connectivity >= 80 || sourceIslandLabels_.empty() || pavedRoadEndsIndex_ < 0) return;
    auto scene = CaptureTerrainConnections();
    const auto previous = Check(scene);
    if (previous.HardErrors()) return;
    const auto survey = SurveyElevatedBridges(scene,previous,true,true,nullptr,true);
    if (survey.layouts.empty()) return;

    // Use a real road on each bank. Each head must face an existing
    // three-lane road cap, or meet pavement already on the apron itself.
    struct Approach { XY nearRoad; int rows = -1; };
    const auto approach = [&](const ElevatedBridgeSite& site) {
        const auto& head = Heads[site.direction];
        const bool alongX = head.dx != 0;
        const int direction = !alongX + (head.dx+head.dy < 0 ? 2 : 0);
        const int straight = pavedRoadsIndex_+!alongX;
        constexpr int ends[]{0,3,2,1};
        const int cap = pavedRoadEndsIndex_+ends[direction];
        for (int row = 0; row <= 3*BridgeApron; ++row) {
            const auto at = ApproachCell(head,site.head.x,site.head.y,row,0);
            const auto center = scene.cells.find(at);
            if (center == scene.cells.end() || center->second.level != site.head.datum+4) break;
            const bool paved = center->second.tile == cap || (!row && center->second.tile == straight);
            bool valid = true;
            for (int lane = -1; lane <= 1; ++lane) {
                const auto xy = ApproachCell(head,site.head.x,site.head.y,row,lane);
                const auto cell = scene.cells.find(xy);
                if (cell == scene.cells.end() || cell->second.level != site.head.datum+4 || cell->second.ramp
                    || cell->second.overlay >= 0 || IsStartBuildingApron(xy.first,xy.second)) { valid = false; break; }
                if (paved) valid &= cell->second.tile == center->second.tile;
                else {
                    const auto* frame = TileCellAttrAt(cell->second.tile,cell->second.sub);
                    valid &= !cell->second.locked && !scene.shapes.count(cell->second.tile)
                        && !scene.roadShapes.count(cell->second.tile) && frame && frame->hasFrame
                        && (scene.wheelLandMask & (1u << LandTypeFromTerrainType(frame->terrainType)));
                }
                if (!valid) break;
            }
            if (!valid) break;
            if (paved) return Approach{at,row};
        }
        return Approach{};
    };
    std::vector<Approach> approaches;
    approaches.reserve(survey.sites.size());
    for (const auto& site : survey.sites) approaches.push_back(approach(site));
    const auto validRoad = [&](const ElevatedBridgeLayout& span) {
        return span.water && approaches[span.a].rows >= 0 && approaches[span.b].rows >= 0;
    };
    if (std::none_of(survey.layouts.begin(),survey.layouts.end(),validRoad)) return;
    const auto occupied = OccupiedLandCells(scene);
    const WheelNetwork unaltered(scene,occupied,false,true);
    const size_t networkCount = HighwayNetworks(scene).size();
    int tried = 0;
    for (const auto& span : survey.layouts) {
        if (!validRoad(span)) continue;
        const auto& a = survey.sites[span.a];
        const auto& b = survey.sites[span.b];
        const auto left = approaches[span.a], right = approaches[span.b];
        const int firstComponent = unaltered.Component(left.nearRoad), secondComponent = unaltered.Component(right.nearRoad);
        if (firstComponent < 0 || secondComponent < 0 || firstComponent == secondComponent) continue;
        if (++tried > 16) break;
        const auto& head = Heads[a.direction];
        const bool alongX = head.dx != 0;
        const XY first{a.head.x+2,a.head.y+2};
        Snapshot trial;
        if (!StageElevatedHeads(scene,{&a,&b},trial)
            || !StageDecorativeElevatedDeck(trial,first,alongX,span.length,a.head.datum)) continue;
        RoadEdits paving;
        for (const auto& [site,rows] : {std::pair{&a,left.rows},std::pair{&b,right.rows}}) {
            const auto& facing = Heads[site->direction];
            for (int row = 0; row <= rows; ++row) {
                const auto origin = ApproachCell(facing,site->head.x,site->head.y,row,-1);
                if (!StampHighwayImage(trial,paving,pavedRoadsIndex_+!alongX,origin,a.head.datum+4,false)) break;
            }
        }
        if (paving.size() != 3ull*(left.rows+right.rows+2)) continue;
        for (const auto& [at,cell] : paving) trial.cells.at(at) = cell;
        std::optional<Audit> audit{Check(trial)};
        if (audit->HardErrors()) RepairElevatedBridgeShoulders(trial,*audit,{&a,&b});
        if (audit->HardErrors() || !HighwaySpacingIssue(trial).code.empty() || !WaterLandformsIntact(trial,&audit)
            || !PreservesLandAccess(scene,trial) || HighwayNetworks(trial).size() != networkCount) continue;
        const auto separate = [&](bool repairable) {
            const WheelNetwork travel(trial,occupied,false,repairable);
            const int firstPart = travel.Component(left.nearRoad), lastPart = travel.Component(right.nearRoad);
            return firstPart >= 0 && lastPart >= 0 && firstPart != lastPart;
        };
        if (!separate(false) || !separate(true)) continue;

        ApplyTerrainConnectionChanges(trial);
        for (const auto& [at,cell] : paving) {
            protectedLandRouteCells_.insert(at);
            WorkAt(at.first,at.second).Byte(69) = 1;
        }
        for (const auto& [at,cell] : trial.cells) {
            if (cell.overlay == scene.cells.at(at).overlay) continue;
            auto* live = GetCellAt(at.first,at.second);
            live->OverlayTypeIndex = cell.overlay;
            live->OverlayData = static_cast<uint8_t>(cell.overlayData);
            WorkAt(at.first,at.second).Byte(69) = 1;
        }
        // No placedBridges_ entry: these are two scenery decks with no
        // repair span, repair object or connectivity credit.
        DiagLog("HIGHWAY-DECORATIVE cap=%d,%d..%d,%d length=%d",left.nearRoad.first,left.nearRoad.second,
            right.nearRoad.first,right.nearRoad.second,span.length);
        return;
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
