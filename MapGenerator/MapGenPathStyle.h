#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

// Geometric measures use map-cell coordinates. Native cliff direction
// length counts complete grid intervals along the contour.
namespace MapGenPathStyle
{
    constexpr int NativeCliffDirectionLimit = 6;
    constexpr int NativeCliffGeometryLimit = 2;
    constexpr double NativeCliffPatternLimit = 10.0;
    constexpr int NativeShoreGeometryLimit = 2;
    constexpr double NativeShoreDirectionLimit = 10.0;
    constexpr double NativeShorePatternLimit = 12.0;
    constexpr size_t ShoreReturnMaxPieces = 12;
    constexpr double ShoreReturnMinDepth = 3.5;
    constexpr int NativeCornerPairLimit = 3;
    constexpr int NativeCliffCornerPairLimit = 1;
    constexpr size_t HorizontalCliffRepeatLimit = 2;
    constexpr double DirectionWindow = 10.0;
    constexpr double Monotonous = 0.40;

    struct ContourStyleLimits {
        double straightLength, patternReach;
        size_t cornerPairs;
        int minimumGeometryLimit = 1;
        double directionWindow = DirectionWindow;
        double directionScore = Monotonous;
        double lateralRange = std::numeric_limits<double>::infinity();
    };
    constexpr ContourStyleLimits CliffFit{NativeCliffDirectionLimit, NativeCliffPatternLimit, NativeCliffCornerPairLimit};
    constexpr ContourStyleLimits ShoreFit{NativeShoreDirectionLimit, NativeShorePatternLimit, NativeCornerPairLimit};

    // Review has wider windows for repeating patterns and sustained headings.
    // Both policies measure adjacent native cliff shoulders separately.
    constexpr ContourStyleLimits CliffReview{NativeCliffDirectionLimit, 10, 3, 2, 18, .80, 1.0};
    constexpr ContourStyleLimits ShoreReview{12, 12, 3, 2, 18, .80, 1.0};

    inline bool UnitStraight(const std::pair<double, double>& from, const std::pair<double, double>& to)
    {
        const double x = std::abs(to.first - from.first), y = std::abs(to.second - from.second);
        return (x == 1.0 && y == 0.0) || (x == 0.0 && y == 1.0);
    }

    inline double ShoreReturnDepth(const std::vector<std::pair<double, double>>& line, size_t first, size_t last)
    {
        if (last - first < 4) return 0;
        const auto [x, y] = line[first];
        const auto [endX, endY] = line[last];
        const double dx = endX - x, dy = endY - y;
        const double widthSquared = dx * dx + dy * dy;
        if (widthSquared < 4 || widthSquared > 25) return 0;

        // A narrow return has opposing banks on the same side of its mouth.
        // Measure the two legs separately so a shallow diagonal or open bay
        // cannot look like a deep cut just because it has several corners.
        const auto across = [&](const auto& point) { return dx * (point.second - y) - dy * (point.first - x); };
        const double entry = across(line[first + 1]), exit = across(line[last - 1]);
        if (entry * exit <= 0) return 0;
        const double ax = line[first + 1].first - x, ay = line[first + 1].second - y;
        const double bx = endX - line[last - 1].first, by = endY - line[last - 1].second;
        if (ax * bx + ay * by > -.8 * std::hypot(ax, ay) * std::hypot(bx, by)) return 0;

        const double width = std::sqrt(widthSquared);
        const double scale = (entry > 0 ? 1.0 : -1.0) / width;
        double depth = 0;
        for (size_t i = first + 1; i < last; ++i) {
            const double offset = across(line[i]) * scale;
            if (offset < -.7) return 0;
            depth = (std::max)(depth, offset);
        }
        return depth >= (std::max)(ShoreReturnMinDepth, width) ? depth : 0;
    }

    inline bool ShoreReturnClosesOutline(const std::vector<std::pair<double, double>>& line,
        size_t first, size_t last, size_t contourPieces)
    {
        const auto [x, y] = line[first];
        const double dx = line[last].first - x, dy = line[last].second - y;
        // On a closed shoreline the rest of the contour can simply cap
        // the opposite end of the same island or lake. A real narrow
        // return opens onto a shore that extends beyond its banks.
        // Compare against the whole bend so shifting an endpoint by a
        // short native corner cannot report the same closed outline.
        const auto projection = [&](size_t i) {
            const auto [px, py] = line[i];
            return dx*(px-x) + dy*(py-y);
        };
        double low = 0, high = dx*dx + dy*dy;
        for (size_t i = first + 1; i < last; ++i) {
            const double across = projection(i);
            low = (std::min)(low,across);
            high = (std::max)(high,across);
        }
        // Require a shoulder beyond the ordinary one-cell stagger and
        // the half-cell alignment of a native port.
        const double portMargin = 1.5 * std::hypot(dx,dy);
        for (size_t i = last + 1; i < first + contourPieces; ++i) {
            const double across = projection(i % contourPieces);
            if (across < low - portMargin || across > high + portMargin) return false;
        }
        return true;
    }

    inline int CliffGeometryLimit(const std::pair<double, double>& from, const std::pair<double, double>& to)
    {
        return UnitStraight(from,to) ? 1 : NativeCliffGeometryLimit;
    }

    inline int ShoreGeometryLimit(const std::pair<double, double>& from, const std::pair<double, double>& to)
    {
        return UnitStraight(from,to) ? 1 : NativeShoreGeometryLimit;
    }

    inline bool IsShoreOffset(int slot)
    {
        return slot == 5 || slot == 6 || slot == 13 || slot == 14
            || slot == 21 || slot == 22 || slot == 29 || slot == 30;
    }

    template<class Ports, class Frames>
    std::vector<int> NativeGeometry(const Ports& ports, const Frames& frames)
    {
        std::vector<int> signature;
        for (const auto& port : ports)
            signature.insert(signature.end(), {port.x, port.y, port.dir, port.side});
        for (const auto& frame : frames)
            signature.insert(signature.end(), {frame.x, frame.y, frame.z});
        return signature;
    }

    template<class Port>
    bool ChangesCourse(const Port& a, const Port& b)
    {
        return (a.dir ^ 2) != b.dir || (a.dir % 2 ? a.y != b.y : a.x != b.x);
    }

    enum CornerStyle : uint8_t {
        Straight, Turn, Transfer, BackDiagonalJoin, FrontDiagonalJoin,
        SmallEast, LargeEast, SmallSouth, LargeSouth,
        SmallBackDiagonal, LargeBackDiagonal, SmallFrontDiagonal, LargeFrontDiagonal
    };

    template<class Port>
    uint8_t CliffCorner(const Port& a, const Port& b)
    {
        const bool large = a.x != b.x || a.y != b.y;
        if (a.side == b.side) {
            if (!ChangesCourse(a,b)) return Straight;
            const bool backWall = a.side == 2;
            const auto [first,last] = std::minmax(a.dir,b.dir);
            // The short diagonal alternates C33 with C29/30 on the back,
            // or C12–14 with C34 on the face. C31/32 and C9–11 carry the
            // same respective change of course in the larger footprint.
            if (first == 0 && last == 3) {
                if (backWall) return large ? LargeBackDiagonal : SmallBackDiagonal;
                return large ? LargeFrontDiagonal : SmallFrontDiagonal;
            }
            if (first == 1 && last == 2) return backWall ? BackDiagonalJoin : FrontDiagonalJoin;
            return Turn;
        }
        const auto& back = a.side == 2 ? a : b;
        const auto& front = a.side == 1 ? a : b;
        if (back.dir == 0 && front.dir == 1) return large ? LargeEast : SmallEast;
        if (back.dir == 3 && front.dir == 2) return large ? LargeSouth : SmallSouth;
        return Transfer;
    }

    // Two different TMP footprints can repeat a single visible stair step.
    // Use the actual ports to recognise the corners even when both pieces
    // advance along the same diagonal. Art variants share a geometry ID.
    template<class Visit>
    void ForEachCornerRepeat(const std::vector<int>& types, const std::vector<uint8_t>& corners,
                             bool closed, Visit visit, size_t limit = NativeCornerPairLimit)
    {
        const size_t count = types.size();
        if (count < 2 * (limit + 1)) return;
        size_t origin = 0;
        if (closed) {
            // Begin one image before a break, so a run can include its
            // whole span even when the original trace started in its middle.
            for (size_t i = 0; i < count; ++i) {
                if (types[i] != types[(i + count - 2) % count] || types[i] == types[(i + count - 1) % count]) {
                    origin = (i + count - 1) % count;
                    break;
                }
            }
        }
        const auto type = [&](size_t i) { return types[(origin + i) % count]; };
        const size_t end = count + (closed ? 1 : 0);
        for (size_t first = 0; first + 1 < count;) {
            const int a = type(first), b = type(first + 1);
            if (a == b || (!corners[a] && !corners[b])) { ++first; continue; }
            size_t last = first + 2;
            while (last < end && last - first < count && type(last) == type(last - 2)) ++last;
            const size_t pairs = (last - first) / 2;
            if (pairs > limit) visit((origin + first) % count, last - first);
            first = last - 1;
        }
    }

    // A wet wall and its dry equivalent have the same visible shoulder.
    // Measure the separator in cells. Splitting a native two-cell strip
    // into two images does not change how close the shoulders look.
    template<class Visit>
    void ForEachCliffShoulderRepeat(const std::vector<std::pair<double,double>>& line,
                                   const std::vector<int>& types, const std::vector<uint8_t>& corners,
                                   bool closed, Visit visit)
    {
        const size_t count = types.size();
        for (size_t i = 0; i < count; ++i) {
            const auto corner = corners[types[i]];
            if (corner < SmallEast) continue;
            double gap = 0;
            for (size_t step = 1; gap < 3.0 && step < count && (closed || i+step < count); ++step) {
                const size_t piece = (i+step)%count;
                const auto next = corners[types[piece]];
                if (next == corner) visit(i,step+1);
                const bool diagonalJoin = (next == BackDiagonalJoin && (corner == SmallBackDiagonal || corner == LargeBackDiagonal))
                    || (next == FrontDiagonalJoin && (corner == SmallFrontDiagonal || corner == LargeFrontDiagonal));
                if (next != Straight && next != Transfer && !diagonalJoin) break;
                gap += std::abs(line[piece+1].first-line[piece].first)
                    + std::abs(line[piece+1].second-line[piece].second);
            }
        }
    }

    enum class HorizontalCliffPart : uint8_t { Break, Connector, Face, NarrowFace };

    inline HorizontalCliffPart WetCliffPart(bool waterCliff, int slot)
    {
        if (waterCliff && slot >= 9 && slot <= 11) return HorizontalCliffPart::Face;
        // These short front patches share the horizontal screen course of
        // WC09–11. C34's alternate sprites all use the same native slot.
        if (waterCliff ? slot >= 12 && slot <= 14 : slot == 34) return HorizontalCliffPart::Connector;
        return HorizontalCliffPart::Break;
    }

    inline HorizontalCliffPart DryCliffPart(bool dryCliff, int slot)
    {
        if (!dryCliff) return HorizontalCliffPart::Break;
        // C12–14 repeat the same front geometry along the screen-horizontal
        // diagonal. The intervening C34 cap merely turns into the next face.
        if (slot == 14) return HorizontalCliffPart::NarrowFace;
        if (slot == 12 || slot == 13) return HorizontalCliffPart::Face;
        if (slot == 34) return HorizontalCliffPart::Connector;
        return HorizontalCliffPart::Break;
    }

    template<class Visit>
    void ForEachHorizontalCliffRepeat(const std::vector<HorizontalCliffPart>& parts, bool closed, Visit visit)
    {
        using Part = HorizontalCliffPart;
        if (parts.empty()) return;
        size_t origin = 0;
        if (closed) {
            const auto split = std::find(parts.begin(), parts.end(), Part::Break);
            if (split != parts.end()) origin = (split - parts.begin() + 1) % parts.size();
            else if (const auto wide = std::find(parts.begin(), parts.end(), Part::Face); wide != parts.end())
                origin = wide - parts.begin();
        }
        size_t first = 0, last = 0, faces = 0;
        size_t limit = HorizontalCliffRepeatLimit;
        bool previousNarrow = false;
        const auto report = [&] {
            if (faces > limit) visit((origin + first) % parts.size(), last - first + 1, faces, limit);
        };
        for (size_t offset = 0; offset < parts.size(); ++offset) {
            const auto part = parts[(origin + offset) % parts.size()];
            if (part == Part::Break) {
                report();
                faces = 0;
                limit = HorizontalCliffRepeatLimit;
                previousNarrow = false;
            }
            if (part != Part::Face && part != Part::NarrowFace) continue;
            if (!faces) first = offset;
            last = offset;
            ++faces;
            // Two one-cell C14 faces already look like a repeated stamp.
            // A C34 cap does not interrupt that pair; a full-width face does.
            const bool narrow = part == Part::NarrowFace;
            if (narrow && previousNarrow) limit = 1;
            previousNarrow = narrow;
        }
        report();
    }

    template<class Visit>
    void ForEachGeometryRun(const std::vector<int>& types, bool closed, Visit visit)
    {
        if (types.empty()) return;
        size_t start = 0;
        if (closed)
            while (start < types.size() && types[start] == types.back()) ++start;
        if (start == types.size()) start = 0;
        for (size_t offset = 0; offset < types.size();) {
            const size_t first = (start + offset) % types.size();
            size_t count = 1;
            while (offset + count < types.size() && types[(first + count) % types.size()] == types[first])
                ++count;
            visit(first, count);
            offset += count;
        }
    }

    struct PatternRun { size_t first, count; double reach; };

    // Native port displacements preserve the cycle of a staircase, unlike
    // the local heading on any one of its corners. Texture is irrelevant.
    template<class Visit>
    void ForEachPatternRun(const std::vector<std::pair<double,double>>& line, bool closed, Visit visit,
                           bool cliffs = false)
    {
        if (line.size() < 4) return;
        const size_t count = line.size()-1;
        const auto delta = [&](size_t i) {
            i %= count;
            return std::make_pair(line[i+1].first-line[i].first,line[i+1].second-line[i].second);
        };
        const size_t end = closed ? 2*count-1 : count;
        const size_t repeats = cliffs ? 2 : 3;
        // Cliff motifs can interleave a face, a cap and two turns. A
        // long repeated motif is visible even when it only occurs twice.
        const size_t maxPeriod = cliffs ? 6 : 4;
        for (size_t period = cliffs ? 3 : 1; period <= maxPeriod && period*repeats <= count; ++period) {
            for (size_t first = 0; first < count;) {
                size_t last = first+period;
                while (last < end && last-first < count && delta(last) == delta(last-period)) ++last;
                bool turns = !cliffs;
                if (cliffs && last-first >= period*repeats) {
                    const auto direction = delta(first);
                    for (size_t step = 1; step < period && !turns; ++step) {
                        const auto next = delta(first+step);
                        turns = direction.first*next.second != direction.second*next.first
                            || direction.first*next.first+direction.second*next.second <= 0;
                    }
                }
                if (turns && last-first >= period*repeats) {
                    const auto a = line[first], b = line[closed ? last%count : last];
                    visit(PatternRun{first,last-first,std::hypot(b.first-a.first,b.second-a.second)});
                }
                first = last-period+1;
            }
        }
    }

    namespace Detail
    {
        constexpr int HalfCellRadius = 16;
        constexpr int DirectionIndexWidth = 2 * HalfCellRadius + 1;

        inline int HalfCellKey(double x, double y)
        {
            x *= 2;
            y *= 2;
            if (!(std::abs(x) <= HalfCellRadius && std::abs(y) <= HalfCellRadius)) return -1;
            const int ix = static_cast<int>(x), iy = static_cast<int>(y);
            return ix == x && iy == y ? ix + HalfCellRadius + DirectionIndexWidth * (iy + HalfCellRadius) : -1;
        }

        struct DirectionStep { double span, unitX, unitY; };

        inline DirectionStep DirectionVector(double x, double y)
        {
            const auto measure = [](double dx, double dy) {
                const double span = std::hypot(dx, dy);
                if (span < 1e-9) return DirectionStep{span, 0, 0};
                return DirectionStep{span, dx / span, dy / span};
            };
            const int key = HalfCellKey(x, y);
            if (key < 0) return measure(x, y);
            // Native ports reuse the same short half-cell vectors. Cache
            // their exact lengths and headings for every overlapping arc.
            static const auto native = [measure] {
                std::array<DirectionStep, DirectionIndexWidth * DirectionIndexWidth> values;
                for (int dy = -HalfCellRadius; dy <= HalfCellRadius; ++dy)
                    for (int dx = -HalfCellRadius; dx <= HalfCellRadius; ++dx)
                        values[dx + HalfCellRadius + DirectionIndexWidth * (dy + HalfCellRadius)] = measure(dx * .5, dy * .5);
                return values;
            }();
            return native[key];
        }
    }

    template<typename Visit>
    inline void ForEachDirectionRun(const std::vector<std::pair<double,double>>& line, Visit visit)
    {
        double length = 0, vx = 0, vy = 0;
        size_t start = 0;
        for (size_t i = 1; i < line.size(); ++i) {
            const double x = line[i].first - line[i-1].first, y = line[i].second - line[i-1].second;
            const auto [span, unitX, unitY] = Detail::DirectionVector(x, y);
            if (span < 1e-9) continue;
            if (length && (std::abs(vx*y-vy*x) > 1e-7 * span || vx*x+vy*y <= 0)) {
                visit(start, i-1, length);
                length = 0;
            }
            if (!length) start = i-1;
            length += span;
            vx = unitX;
            vy = unitY;
        }
        if (length) visit(start, line.size()-1, length);
    }

    template<class Visit>
    void ForEachContourDirectionRun(const std::vector<std::pair<double,double>>& line, bool closed, Visit visit)
    {
        size_t turn = 0;
        if (closed) ForEachDirectionRun(line,[&](size_t, size_t end, double) {
            if (!turn && end+1 < line.size()) turn = end;
        });
        if (!turn) {
            ForEachDirectionRun(line,visit);
            return;
        }
        // Starting at a turn keeps the last and first pieces of a closed
        // contour in the same run when they point in the same direction.
        auto rotated = line;
        std::rotate(rotated.begin(),rotated.begin()+turn,rotated.end()-1);
        rotated.back() = rotated.front();
        ForEachDirectionRun(rotated,[&](size_t first, size_t last, double length) {
            visit(first+turn,last+turn,length);
        });
    }

    // Measure complete native runs, including the context on either side of
    // an edited arc. A ten-cell style window can hide a longer straight.
    inline double DirectionRunExcess(const std::vector<std::pair<double,double>>& line,
                                    double limit, size_t first = 0, size_t last = size_t(-1))
    {
        if (first >= last) return 0;
        double excess = 0;
        ForEachDirectionRun(line, [&](size_t start, size_t end, double length) {
            if (start < last && end > first) excess += (std::max)(0., length - limit);
        });
        return excess;
    }

    // Count complete grid intervals. Native ports sit on a half-cell grid
    // and a diagonal advances by one cell in each axis.
    inline int CliffDirectionCellExcess(const std::vector<std::pair<double,double>>& line,
        int limit, size_t first = 0, size_t last = size_t(-1))
    {
        if (first >= last) return 0;
        int excess = 0;
        ForEachDirectionRun(line, [&](size_t start, size_t end, double) {
            if (start >= last || end <= first) return;
            const auto [x,y] = line[start];
            const auto [endX,endY] = line[end];
            const int cells = static_cast<int>((std::max)(std::abs(endX-x),std::abs(endY-y)));
            excess += (std::max)(0,cells-limit);
        });
        return excess;
    }

    inline double RunExcess(const std::vector<std::pair<double, double>>& line,
        const std::vector<int>& types, double directionLimit, int geometryLimit,
        size_t first = 0, size_t last = size_t(-1), double patternLimit = 0, bool cliffs = false,
        const std::vector<uint8_t>* cornerGeometry = nullptr, const std::vector<uint8_t>* shoreOffsets = nullptr)
    {
        double excess = 0;
        if (directionLimit)
            excess = cliffs ? CliffDirectionCellExcess(line,static_cast<int>(directionLimit),first,last)
                : DirectionRunExcess(line,directionLimit,first,last);
        if (geometryLimit)
            ForEachGeometryRun(types, false, [&](size_t start, size_t count) {
                const int limit = cliffs ? CliffGeometryLimit(line[start],line[start+1])
                    : (shoreOffsets && (*shoreOffsets)[types[start]] ? 1
                       : (std::min)(geometryLimit,ShoreGeometryLimit(line[start],line[start+1])));
                if (start < last && start + count > first && count > static_cast<size_t>(limit))
                    excess += count - limit;
            });
        double patternExcess = 0;
        if (patternLimit) ForEachPatternRun(line,false,[&](const PatternRun& run) {
            if (run.first < last && run.first+run.count > first)
                patternExcess = (std::max)(patternExcess,run.reach-patternLimit);
        },cliffs);
        double cornerExcess = 0;
        if (cornerGeometry) {
            const size_t limit = cliffs ? NativeCliffCornerPairLimit : NativeCornerPairLimit;
            ForEachCornerRepeat(types,*cornerGeometry,false,[&](size_t start, size_t count) {
                if (start < last && start + count > first) cornerExcess += count/2-limit;
            },limit);
            if (cliffs) ForEachCliffShoulderRepeat(line,types,*cornerGeometry,false,[&](size_t start, size_t count) {
                if (start < last && start + count > first) ++cornerExcess;
            });
        }
        return excess + patternExcess + cornerExcess;
    }

    struct Stats
    {
        int windows=0,monotonous=0;
        double penalty=0,worst=0;
        // Mean geometric diagnostics over the complete windows.
        double detour=0,smoothedDetour=0,angleShare=0,lateral=0;
        double turnDegrees=0,angleCoverage=0,angleTypes=0;
        double longestDirectionRun=0,longestGeometryRun=0,longestPattern=0,longestGeometryCount=0;
    };
    struct Window {
        double length=0,chord=0,detour=0,smoothedDetour=0,angleShare=0,lateral=0,headingPenalty=0,penalty=0;
        double turnDegrees=0,angleCoverage=0,angleTypes=0;
        double longestDirectionRun=0,longestGeometryRun=0,longestPattern=0,longestGeometryCount=0;
    };

    // Native interface headings, including both traversal directions. Texture
    // variants share the same heading. Pairwise turns are computed once per
    // catalogue rather than calling inverse trigonometry during path search.
    struct DirectionCatalogue
    {
        using Point=std::pair<double,double>;
        std::vector<Point> headings;
        std::vector<double> turns;
        int Find(Point v) const {
            const int key = Detail::HalfCellKey(v.first, v.second);
            if (key >= 0 && indexedHeadings[key]) return indexedHeadings[key] - 1;
            const double span=std::hypot(v.first,v.second);if(span<1e-9)return -1;
            v.first/=span;v.second/=span;
            for(size_t i=0;i<headings.size();++i)if(std::abs(v.first-headings[i].first)<1e-7
                && std::abs(v.second-headings[i].second)<1e-7)return static_cast<int>(i);
            return -1;
        }
        void Add(Point v) {
            const double span=std::hypot(v.first,v.second);
            if (!(span > 1e-9)) return;
            int heading = Find(v);
            if (heading < 0) {
                heading = static_cast<int>(headings.size());
                headings.emplace_back(v.first / span, v.second / span);
            }
            const int key = Detail::HalfCellKey(v.first, v.second);
            if (key >= 0 && heading < 255) indexedHeadings[key] = static_cast<uint8_t>(heading + 1);
        }
        void Prepare() {
            turns.resize(headings.size()*headings.size());
            for(size_t a=0;a<headings.size();++a)for(size_t b=0;b<headings.size();++b) {
                const auto u=headings[a],v=headings[b];
                turns[a*headings.size()+b]=std::atan2(std::abs(u.first*v.second-u.second*v.first),u.first*v.first+u.second*v.second)*57.29577951308232;
            }
        }

    private:
        // Native TMP ports lie on half-cell coordinates. Index the vectors
        // actually registered by the catalogue and retain the precise lookup
        // for other lengths or directions.
        std::array<uint8_t, Detail::DirectionIndexWidth * Detail::DirectionIndexWidth> indexedHeadings{};
    };

    namespace Detail
    {
        using Point=std::pair<double,double>;
        inline Point Minus(Point a,Point b){return {a.first-b.first,a.second-b.second};}
        inline double Length(Point p){return std::sqrt(p.first*p.first+p.second*p.second);}
        inline double Clamp(double x){return (std::max)(0.0,(std::min)(1.0,x));}

        template<class At>
        double LateralRange(size_t first, size_t last, const At& at)
        {
            const auto a = at(first);
            const auto chord = Minus(at(last),a);
            const double length = Length(chord);
            double low = 0, high = 0;
            for (size_t i = first+1; i < last; ++i) {
                const auto v = Minus(at(i),a);
                const double offset = length > 1e-9 ? (chord.first*v.second-chord.second*v.first)/length : Length(v);
                low = (std::min)(low,offset);
                high = (std::max)(high,offset);
            }
            return high-low;
        }

        // Four headings spanning 2.5 cells suppress digital-diagonal steps
        // and the familiar one-cell dogleg. Lateral range then distinguishes
        // a broad arc or real elbow from a nearly straight drifting line.
        inline Window Measure(const Point* points,double window)
        {
            Window result;result.length=window;
            const auto chord=Minus(points[20],points[0]);
            const double chordLength=Length(chord);result.chord=chordLength;
            result.detour=chordLength>1e-9?window/chordLength:window/1e-9;
            Point heading{};double smoothLength=0,angledLength=0;bool degenerate=false;
            for(int quarter=0;quarter<4;++quarter) {
                const auto v=Minus(points[(quarter+1)*5],points[quarter*5]);
                const double length=Length(v);
                if(length<window*0.025){degenerate=true;continue;}
                heading.first+=v.first/length;heading.second+=v.second/length;
                smoothLength+=length;
                // cos(25 degrees): compare weighted directions without acos.
                if(v.first*chord.first+v.second*chord.second<0.90630778703665*length*chordLength)angledLength+=length;
            }
            result.smoothedDetour=smoothLength/(std::max)(1e-9,chordLength);
            result.angleShare=chordLength<1e-9?1.0:angledLength/(std::max)(1e-9,smoothLength);
            const double concentration=Length(heading)*0.25;
            result.lateral=LateralRange(0,20,[&](size_t i) { return points[i]; });
            if(chordLength<window*0.35 || degenerate)return result;
            const double normalizedLateral=result.lateral*10.0/window;
            const double detourMonotony=1.0-Clamp((result.smoothedDetour-1.035)/0.16);
            const double angleMonotony=1.0-Clamp((result.angleShare-0.10)/0.60);
            result.headingPenalty=Clamp((concentration-0.82)/0.14)*Clamp((1.90-normalizedLateral)/1.05);
            result.penalty=result.headingPenalty*(0.40+0.60*detourMonotony)*(0.60+0.40*angleMonotony);
            return result;
        }
        inline double Score(const Point* points,double window){return Measure(points,window).penalty;}

        template<class X,class Y>
        inline std::vector<Point> Points(const std::vector<std::pair<X,Y>>& path)
        {
            std::vector<Point> result;result.reserve(path.size());
            for(const auto& p:path) {
                const Point next{static_cast<double>(p.first),static_cast<double>(p.second)};
                if(result.empty() || next!=result.back())result.push_back(next);
            }
            return result;
        }

        inline std::vector<double> Distances(const std::vector<Point>& path)
        {
            std::vector<double> result(path.size(),0);
            for(size_t i=1;i<path.size();++i)result[i]=result[i-1]+Length(Minus(path[i],path[i-1]));
            return result;
        }

        inline Point At(const std::vector<Point>& path,const std::vector<double>& distance,double at,size_t& segment)
        {
            while(segment+1<path.size() && distance[segment+1]<at)++segment;
            if(segment+1>=path.size())return path.back();
            const auto a=path[segment],v=Minus(path[segment+1],a);
            const double fraction=Clamp((at-distance[segment])/(distance[segment+1]-distance[segment]));
            return {a.first+v.first*fraction,a.second+v.second*fraction};
        }

        inline Window LastMeasure(const std::vector<Point>& path,const std::vector<double>& distance,double window)
        {
            Point points[21];size_t segment=0;
            const double begin=(std::max)(0.0,distance.back()-window);
            for(int i=0;i<=20;++i)points[i]=At(path,distance,begin+window*i/20.0,segment);
            return Measure(points,window);
        }
        inline double LastScore(const std::vector<Point>& path,const std::vector<double>& distance,double window)
        {return LastMeasure(path,distance,window).penalty;}
    }

    // Full ten-cell windows begin one cell apart by default; an exact final
    // window covers the tail as well. Penalty is the sum of window scores,
    // worst is the largest score, and scores >= 0.40 count as monotonous.
    template<class X,class Y,class Visit>
    inline Stats Analyze(const std::vector<std::pair<X,Y>>& path,double window,Visit visit)
    {
        Stats result;
        if(!(window>0) || !std::isfinite(window))return result;
        const auto points=Detail::Points(path);
        if(points.size()<2)return result;
        const auto distance=Detail::Distances(points);
        const double total=distance.back(),step=window/20.0,epsilon=window*1e-9;
        if(total+epsilon<window)return result;
        const int count=static_cast<int>(std::floor(total/step+1e-8));
        std::vector<Detail::Point> samples;samples.reserve(static_cast<size_t>(count)+1);
        size_t segment=0;
        for(int i=0;i<=count;++i)samples.push_back(Detail::At(points,distance,i*step,segment));
        const auto add=[&](const Window& measured, double start) {
            const double score=measured.penalty;
            visit(start,measured);
            ++result.windows;result.monotonous+=score>=Monotonous;
            result.penalty+=score;result.worst=(std::max)(result.worst,score);
            result.detour+=measured.detour;result.smoothedDetour+=measured.smoothedDetour;
            result.angleShare+=measured.angleShare;result.lateral+=measured.lateral;
        };
        int last=-1;
        for(int i=0;i+20<=count && i*step+window<=total+epsilon;i+=2) {
            add(Detail::Measure(samples.data()+i,window),i*step);last=i;
        }
        if(last<0 || total-window-last*step>epsilon)add(Detail::LastMeasure(points,distance,window),(std::max)(0.,total-window));
        if(result.windows){result.detour/=result.windows;result.smoothedDetour/=result.windows;result.angleShare/=result.windows;result.lateral/=result.windows;}
        return result;
    }

    template<class X,class Y>
    inline Stats Analyze(const std::vector<std::pair<X,Y>>& path,double window=DirectionWindow)
    {
        return Analyze(path,window,[](double,const Window&) {});
    }

    // An island ring can continue past its arbitrary first tile. Publish
    // each affected reach once even when several overlapping samples match.
    template<class X,class Y,class Visit>
    void ForEachSustainedDirection(const std::vector<std::pair<X,Y>>& line,bool closed,Visit visit,
        double span=DirectionWindow,double threshold=Monotonous,
        double lateralRange=std::numeric_limits<double>::infinity())
    {
        if (line.size() < 2) return;
        std::vector<Detail::Point> path;
        path.reserve(line.size());
        for (const auto& p : line) path.emplace_back(static_cast<double>(p.first),static_cast<double>(p.second));
        const size_t count = path.size()-(closed && path.front() == path.back() ? 1 : 0);
        if (closed && path.front() != path.back()) path.push_back(path.front());
        const double period = Detail::Distances(path).back();
        if (period+1e-7 < span) return;
        if (closed) {
            double extra = 0;
            for (size_t i = 1; i <= count && extra < span; ++i) {
                const auto p = path[i%count];
                extra += Detail::Length(Detail::Minus(p,path.back()));
                path.push_back(p);
            }
        }
        const auto distance = Detail::Distances(path);
        double previous = -1;
        Analyze(path,span,[&](double start,const Window& window) {
            if (start+1e-7 < previous || start >= period-1e-7 || window.penalty < threshold
                || window.lateral > lateralRange+1e-7) return;
            const auto first = std::upper_bound(distance.begin(),distance.end(),start)-distance.begin()-1;
            const auto last = std::lower_bound(distance.begin(),distance.end(),start+span-1e-7)-distance.begin();
            visit(static_cast<size_t>(first),static_cast<size_t>(last),window);
            previous = start+span;
        });
    }

    struct CliffHeadingReach {
        size_t first, last;
        double length;
        bool medium = false;
    };
    constexpr double CliffHeadingMinimum = 24.0;
    constexpr double MediumCliffHeadingMinimum = 10.0;

    // Look at offsets from the overall bearing every 3–4 cells. A few
    // short doglegs can sit on the same line, and a single smooth bow can
    // do the same along an arc. Neither should pass for distinct shoulders.
    template<class X, class Y>
    std::vector<CliffHeadingReach> CliffHeadingReaches(const std::vector<std::pair<X,Y>>& line, bool closed,
        bool includeMedium = false)
    {
        auto points = Detail::Points(line);
        if (points.size() < 2) return {};
        const size_t vertices = points.size() - (closed && points.front() == points.back());
        if (closed && points.front() != points.back()) points.push_back(points.front());
        const double length = Detail::Distances(points).back();
        if (length < (includeMedium ? MediumCliffHeadingMinimum : CliffHeadingMinimum)) return {};
        constexpr int longest = 32;
        if (closed) {
            double tail = 0;
            for (size_t i = 1; i <= vertices && tail < longest; ++i) {
                const auto next = points[i % vertices];
                tail += Detail::Length(Detail::Minus(next, points.back()));
                points.push_back(next);
            }
        }
        const auto distance = Detail::Distances(points);
        const int stations = static_cast<int>(distance.back());
        std::vector<Detail::Point> samples(stations + 1);
        std::vector<size_t> segment(stations + 1);
        size_t edge = 0;
        for (int at = 0; at <= stations; ++at) {
            samples[at] = Detail::At(points, distance, at, edge);
            segment[at] = edge;
        }
        std::vector<CliffHeadingReach> reaches;
        std::vector<uint8_t> selected(static_cast<size_t>(std::ceil(length)));
        const auto station = [&](int at) { return at % selected.size(); };
        const auto record = [&](int start, int span, bool medium) {
            const size_t first = segment[start];
            const size_t last = segment[start + span] + (distance[segment[start + span]] < start + span);
            reaches.push_back({first,last,static_cast<double>(span),medium});
            for (int at = start; at < start + span; ++at) selected[station(at)] = 1;
        };
        for (const int stride : {4, 3}) {
            const int span = stride * 8;
            if (length < span) continue;
            for (int start = 0; start < length && start + span <= stations; start += 2) {
                if (selected[station(start + span / 2)]) continue;
                const auto a = samples[start];
                const auto chord = Detail::Minus(samples[start + span], a);
                const double reach = Detail::Length(chord);
                if (reach < .66 * span) continue;
                double low = 0, high = 0, weighted = 0, weight = 0, previous = 0;
                int nearAxis = 0;
                std::array<double, 7> offset, bow;
                bool followsChord = true;
                for (size_t i = 0; i < offset.size(); ++i) {
                    const auto delta = Detail::Minus(samples[start + (i + 1) * stride], a);
                    const double forward = (delta.first * chord.first + delta.second * chord.second) / reach;
                    // An actual return along the bank already varies its
                    // bearing. Allow the half-cell TMP ports to step back.
                    if (forward < previous - 1.0 || forward > reach + 1.0) { followsChord = false; break; }
                    previous = forward;
                    const double t = std::clamp(forward / reach, 0.0, 1.0);
                    offset[i] = (chord.first * delta.second - chord.second * delta.first) / reach;
                    bow[i] = 4.0 * t * (1.0 - t);
                    low = (std::min)(low, offset[i]);
                    high = (std::max)(high, offset[i]);
                    nearAxis += std::abs(offset[i]) <= 1.7;
                    weighted += bow[i] * offset[i];
                    weight += bow[i] * bow[i];
                }
                if (!followsChord) continue;
                const double width = high - low;
                const bool straight = width <= 2.8 || (nearAxis >= 5 && width <= 4.4);
                if (!straight) {
                    if (high > 1.4 && low < -1.4) continue;
                    const double height = weight > 0 ? weighted / weight : 0;
                    if (std::abs(height) > reach * .27) continue;
                    int nearBow = 0;
                    double worst = 0;
                    for (size_t i = 0; i < offset.size(); ++i) {
                        const double error = std::abs(offset[i] - height * bow[i]);
                        worst = (std::max)(worst, error);
                        nearBow += error <= 1.3;
                    }
                    if (nearBow < 6 || worst > 2.0) continue;
                    // A single real elbow can approximate a parabola.
                    // Require the heading to rotate gradually at several
                    // stations before calling the profile one smooth arc.
                    int gradual = 0;
                    double turning = 0, largest = 0;
                    for (int i = 1; i < 8; ++i) {
                        const auto q = samples[start + i * stride];
                        const auto from = Detail::Minus(q, samples[start + (i - 1) * stride]);
                        const auto to = Detail::Minus(samples[start + (i + 1) * stride], q);
                        const double turn = std::atan2(from.first * to.second - from.second * to.first,
                            from.first * to.first + from.second * to.second) * (height > 0 ? -1 : 1);
                        if (turn <= .10) continue;
                        ++gradual;
                        turning += turn;
                        largest = (std::max)(largest, turn);
                    }
                    if (gradual < 3 || largest > turning * .58) continue;
                }
                record(start,span,false);
            }
        }
        if (!includeMedium) return reaches;
        // A short turn or a piece of ramp can break the tile sequence
        // without changing where the line goes. Measure its full lateral
        // band around the chord. Allow a little raster stair-stepping,
        // including along a diagonal, and require real forward travel.
        for (const int span : {18,15,12,10}) {
            if (length < span) continue;
            for (int start = 0; start < length && start + span <= stations; start += 2) {
                if (selected[station(start + span / 2)]) continue;
                const auto a = samples[start];
                const auto chord = Detail::Minus(samples[start+span],a);
                const double reach = Detail::Length(chord);
                if (reach < (std::max)(9.0,.72*span)) continue;
                const double maxWidth = 1.5 + .035*span;
                double low = 0, high = 0, previous = 0;
                bool changesBearing = false;
                for (int i = 1; i < span; ++i) {
                    const auto delta = Detail::Minus(samples[start+i],a);
                    const double forward = (delta.first*chord.first + delta.second*chord.second)/reach;
                    const double offset = (chord.first*delta.second - chord.second*delta.first)/reach;
                    low = (std::min)(low,offset);
                    high = (std::max)(high,offset);
                    if (high-low > maxWidth || forward < previous-.75 || forward > reach+.75) {
                        changesBearing = true;
                        break;
                    }
                    previous = forward;
                }
                if (!changesBearing) record(start,span,true);
            }
        }
        return reaches;
    }

    inline double SustainedDirectionExcess(const std::vector<Detail::Point>& line,size_t first,size_t last,
                                           const ContourStyleLimits& limits = ShoreFit)
    {
        double excess = 0;
        ForEachSustainedDirection(line,false,[&](size_t begin,size_t end,const Window& window) {
            if (begin < last && end > first) excess += window.penalty;
        },limits.directionWindow,limits.directionScore,limits.lateralRange);
        return excess;
    }

    // Nonnegative [0,1] score for just the last complete window. Short paths
    // have no ten-cell repetition yet. Reverse collection keeps road growth
    // cost proportional to the tail rather than the complete road history.
    template<class X,class Y>
    inline Window TailMeasure(const std::vector<std::pair<X,Y>>& path,double window=10.0)
    {
        if(path.size()<2 || !(window>0) || !std::isfinite(window))return Window{};
        Detail::Point samples[21];
        size_t segment=path.size()-1;
        Detail::Point from{static_cast<double>(path[segment].first),static_cast<double>(path[segment].second)};
        double traveled=0;
        for(int i=0;i<=20;++i) {
            const double at=window*i/20.0;
            while(segment>0) {
                const Detail::Point to{static_cast<double>(path[segment-1].first),static_cast<double>(path[segment-1].second)};
                const auto v=Detail::Minus(to,from);const double span=Detail::Length(v);
                if(span>0 && traveled+span+window*1e-9>=at) {
                    const double fraction=Detail::Clamp((at-traveled)/span);
                    samples[i]={from.first+v.first*fraction,from.second+v.second*fraction};break;
                }
                traveled+=span;from=to;--segment;
            }
            if(!segment) {
                if(traveled+window*1e-9<at)return Window{};
                samples[i]=from;
            }
        }
        // Reversing a complete window preserves concentration and range.
        return Detail::Measure(samples,window);
    }
    template<class X,class Y>
    inline double TailPenalty(const std::vector<std::pair<X,Y>>& path,double window=10.0)
    {return TailMeasure(path,window).penalty;}

    namespace Detail
    {
        inline Window NativeMeasure(const std::vector<Point>& points,const std::vector<double>& distance,
            double begin,double window,const DirectionCatalogue& catalogue,const std::vector<int>& geometry)
        {
            Point samples[21];size_t segment=0;
            for(int i=0;i<=20;++i)samples[i]=At(points,distance,begin+window*i/20.0,segment);
            auto result=Measure(samples,window);
            struct Token {int heading,geometry;double length;};
            // A native ten-cell window contains fewer than 32 interfaces.
            // Collinear subdivisions are coalesced before consuming a token.
            Token tokens[64];int count=0,used=0,previousHeading=-1,previousGeometry=-1;
            double directionRun=0,geometryRun=0,geometryCount=0;uint64_t seen=0;
            Point previousVector{};bool previous=false;
            for(size_t i=1;i<points.size() && distance[i-1]<begin+window-1e-9;++i) {
                const double span=(std::min)(distance[i],begin+window)-(std::max)(distance[i-1],begin);
                if(span<1e-9)continue;
                const auto v=Minus(points[i],points[i-1]);const int heading=catalogue.Find(v);
                const int type=geometry.size()+1==points.size()?geometry[i-1]:heading;
                if(heading>=0 && heading<64 && !(seen&(uint64_t(1)<<heading))) {seen|=uint64_t(1)<<heading;++used;}
                if(previous) {
                    if(previousHeading>=0 && heading>=0 && !catalogue.turns.empty())
                        result.turnDegrees+=catalogue.turns[previousHeading*catalogue.headings.size()+heading];
                    else result.turnDegrees+=std::atan2(std::abs(previousVector.first*v.second-previousVector.second*v.first),
                        previousVector.first*v.first+previousVector.second*v.second)*57.29577951308232;
                }
                directionRun=previous && heading==previousHeading?directionRun+span:span;
                geometryRun=previous && type==previousGeometry?geometryRun+span:span;
                geometryCount=previous && type==previousGeometry?geometryCount+1:1;
                result.longestDirectionRun=(std::max)(result.longestDirectionRun,directionRun);
                result.longestGeometryRun=(std::max)(result.longestGeometryRun,geometryRun);
                if(geometry.size()+1==points.size())result.longestGeometryCount=(std::max)(result.longestGeometryCount,geometryCount);
                if(count && tokens[count-1].heading==heading && tokens[count-1].geometry==type)tokens[count-1].length+=span;
                else if(count<64)tokens[count++]={heading,type,span};
                previous=true;previousHeading=heading;previousGeometry=type;previousVector=v;
            }
            // Detect repeated native words (ABAB, ABCABC, ...), as well as
            // runs. A high turn sum from two alternating headings is not
            // evidence that the native angle repertoire has been used.
            for(int period=2;period<=4;++period)for(int start=0;start+2*period<=count;++start) {
                int end=start+period;
                while(end<count && tokens[end].heading==tokens[start+(end-start)%period].heading
                    && tokens[end].geometry==tokens[start+(end-start)%period].geometry)++end;
                if(end-start<2*period)continue;
                double length=0;for(int k=start;k<end;++k)length+=tokens[k].length;
                result.longestPattern=(std::max)(result.longestPattern,length);
            }
            result.angleTypes=used;
            result.angleCoverage=catalogue.headings.empty()?0:double(used)/catalogue.headings.size();
            const double target=double((std::min)(4,static_cast<int>(catalogue.headings.size())));
            const double coveragePenalty=target>1?Clamp((target-used)/(target-1)):0;
            // The hand-made reference has about 120--135 degrees at its
            // lower decile and four to five headings in a typical window.
            // Extra turns cannot compensate for reusing only two headings.
            const double diversityPenalty=(std::max)(coveragePenalty*.65,Clamp((135-result.turnDegrees)/135)*.5);
            const double runPenalty=(std::max)(Clamp((result.longestDirectionRun-4)/5),Clamp((result.longestGeometryRun-3)/4));
            result.penalty=(std::max)({result.penalty,diversityPenalty,runPenalty,
                Clamp((result.longestGeometryCount-2)/2),Clamp((result.longestPattern-4)/5)});
            return result;
        }
    }

    // Native angles and repetitions are measured on the original interfaces,
    // not on uniformly resampled or smoothed headings. Geometry IDs coalesce
    // equivalent art so swapping textures cannot evade repetition detection.
    inline Stats AnalyzeNative(const std::vector<Detail::Point>& path,const DirectionCatalogue& catalogue,
        const std::vector<int>& geometry={},double window=10.0)
    {
        Stats result;
        if(path.size()<2 || !(window>0) || !std::isfinite(window))return result;
        const auto distance=Detail::Distances(path);const double total=distance.back(),epsilon=window*1e-9;
        if(total+epsilon<window)return result;
        const auto add=[&](double begin) {
            const auto measured=Detail::NativeMeasure(path,distance,begin,window,catalogue,geometry);
            ++result.windows;result.monotonous+=measured.penalty>=.40;
            result.penalty+=measured.penalty;result.worst=(std::max)(result.worst,measured.penalty);
            result.detour+=measured.detour;result.smoothedDetour+=measured.smoothedDetour;
            result.angleShare+=measured.angleShare;result.lateral+=measured.lateral;
            result.turnDegrees+=measured.turnDegrees;result.angleCoverage+=measured.angleCoverage;result.angleTypes+=measured.angleTypes;
            result.longestDirectionRun=(std::max)(result.longestDirectionRun,measured.longestDirectionRun);
            result.longestGeometryRun=(std::max)(result.longestGeometryRun,measured.longestGeometryRun);
            result.longestPattern=(std::max)(result.longestPattern,measured.longestPattern);
            result.longestGeometryCount=(std::max)(result.longestGeometryCount,measured.longestGeometryCount);
        };
        double last=-1;
        for(int i=0;i*window/10.0+window<=total+epsilon;++i){last=i*window/10.0;add(last);}
        if(last<0 || total-window-last>epsilon)add(total-window);
        if(result.windows) {
            result.detour/=result.windows;result.smoothedDetour/=result.windows;result.angleShare/=result.windows;result.lateral/=result.windows;
            result.turnDegrees/=result.windows;result.angleCoverage/=result.windows;result.angleTypes/=result.windows;
        }
        return result;
    }
    inline Window TailNativeMeasure(const std::vector<Detail::Point>& path, const std::vector<double>& distance,
        const DirectionCatalogue& catalogue, const std::vector<int>& geometry, double window = 10.0)
    {
        if(path.size()<2 || !(window>0) || !std::isfinite(window))return {};
        if(distance.back()+window*1e-9<window)return {};
        return Detail::NativeMeasure(path,distance,distance.back()-window,window,catalogue,geometry);
    }

    inline Window TailNativeMeasure(const std::vector<Detail::Point>& path,const DirectionCatalogue& catalogue,
        const std::vector<int>& geometry={},double window=10.0)
    {
        return TailNativeMeasure(path, Detail::Distances(path), catalogue, geometry, window);
    }
}
