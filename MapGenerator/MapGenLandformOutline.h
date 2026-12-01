#pragma once
#include "MapGenHillSurface.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <set>
#include <tuple>
#include <utility>
#include <vector>

namespace MapGenLandformOutline
{
    inline double BankNoise(double x, double y, uint32_t seed)
    {
        return .72*MapGenHills::Noise(x,y,seed)
            + .28*MapGenHills::Noise(2.17*x+2.3,2.17*y-.7,seed ^ 0x5B0A1u);
    }

    // A contour feature has two independent shoulders and an off-center
    // deepest point. Its caller sets the width and depth from the available
    // bank, and can leave a short engineered mouth outside the interval.
    struct BankProfile
    {
        explicit BankProfile(uint32_t seed)
            : peak(.31+((seed>>7)%39)*.01), entry(seed%3), exit((seed>>3)%3), salt(seed)
        {}

        double At(double position) const
        {
            if (position <= 0.0 || position >= 1.0) return 0.0;
            const bool before = position < peak;
            const double t = before ? position / peak : (1.0 - position) / (1.0 - peak);
            const double shoulder = t * t * (3.0 - 2.0 * t);
            double room;
            switch (before ? entry : exit) {
            case 0: room = shoulder*shoulder; break;
            case 1: room = shoulder; break;
            default: room = shoulder*(2.0-shoulder); break;
            }
            // The taper joins the old ends. Coherent noise decides where
            // the body is full, pinched or offset within that room.
            const double sample = BankNoise(position*(1.9+((salt>>22)%11)*.14),.61,salt);
            return room*std::clamp(.97+sample*1.38,.48,1.22);
        }

        double peak;
        unsigned entry, exit;
        uint32_t salt;
    };

    // An open, tapered stroke attached to a contour. After crossing the
    // rim it can sweep along the bank or turn back toward it.
    struct Bend
    {
        struct Knot { double u, v, radius; };
        std::array<Knot, 4> knots;
        size_t count;
        double grain = 0.0;
        uint32_t salt = 0;

        Bend(double depth, double halfWidth, uint32_t seed)
        {
            const double sign = seed & 1 ? 1.0 : -1.0;
            const double elbow = ((seed >> 4) % 9) * .16 - .64;
            const double reach = (1.25 + ((seed >> 12) % 8) * .16) * halfWidth;
            const double taper = .69 + ((seed >> 20) % 7) * .045;
            const double tipDepth = depth - halfWidth * taper;
            const bool hook = depth >= 8.0 && (seed >> 24) % 3 != 0;
            knots = {{{-sign * elbow * halfWidth, -halfWidth * 1.25, halfWidth * 1.08},
                      {sign * elbow * halfWidth, tipDepth * .76, halfWidth},
                      {sign * reach, tipDepth, halfWidth * taper},
                      {sign * (reach + halfWidth * .63), tipDepth - halfWidth * .57, halfWidth * .70}}};
            count = hook ? knots.size() : knots.size() - 1;
            if (depth >= 9.0 && halfWidth >= 3.0) {
                // Keep the attachment at the original contour. Independent
                // noise in the interior moves the axis and changes both
                // reach and thickness before testing any map cells.
                for (size_t i = 1; i < count; ++i) {
                    auto& point = knots[i];
                    const double step = static_cast<double>(i)/(count-1);
                    point.u += 2.1*halfWidth*BankNoise(step*1.67,.44,seed ^ 0x198Du);
                    point.v += .56*depth*BankNoise(step*1.67,1.78,seed ^ 0xA71Fu);
                    point.radius *= 1.0+.67*BankNoise(step*1.67,.92,seed ^ 0xC096u);
                    point.radius = (std::min)(point.radius,.80*depth);
                    point.v = std::clamp(point.v,0.0,depth-point.radius);
                }
                grain = (std::min)(2.6,.28*halfWidth+.09*depth);
                salt = seed ^ 0x14BA7u;
            }
        }

        double Extent() const
        {
            double reach = 0;
            for (size_t i = 0; i < count; ++i)
                reach = (std::max)(reach, std::hypot(knots[i].u, knots[i].v) + knots[i].radius);
            return reach+grain;
        }

        double Distance(double u, double v) const
        {
            double distance = 1e6;
            for (size_t i = 1; i < count; ++i) {
                const auto& from = knots[i - 1];
                const auto& to = knots[i];
                const double x = u - from.u, y = v - from.v;
                const double du = to.u - from.u, dv = to.v - from.v;
                const double t = std::clamp((x * du + y * dv) / (du * du + dv * dv), 0.0, 1.0);
                const double width = from.radius + t * (to.radius - from.radius);
                distance = (std::min)(distance, std::hypot(x - t * du, y - t * dv) - width);
            }
            // Sample the contour itself only close to the shaped rim.
            // Interior cells do not need either noise evaluation.
            if (grain && std::abs(distance) < 1.5*grain) {
                const double blend = (std::min)(1.0,3.0-2.0*std::abs(distance)/grain);
                distance += blend*grain*BankNoise(u/5.25,v/5.25,salt);
            }
            return distance;
        }
    };

    // Positions and wavelengths are expressed in cells. The longer fold
    // remains legible on a wide shore, while the shorter features keep it
    // from becoming a stretched copy of a small shoreline.
    inline double BankDetail(double x, double y, double strength, uint32_t seed)
    {
        return strength*3.4*BankNoise(x/6.0,y/6.0,seed);
    }

    using XY = std::pair<int,int>;

    template<class Wet, class Dry, class Rank>
    std::vector<XY> PlanRiverBankPools(const std::vector<const std::vector<XY>*>& courses,
        const std::vector<XY>& crossings, int width, int crossingHalfReach, int minimumReach,
        uint32_t seed, const Wet& wet, const Dry& dry, const Rank& hash, int bankDrift = 0,
        bool broadBends = false)
    {
        struct Reach {
            bool alongX;
            int bank, outward, first, last, crossingEnd;
            std::vector<int> bankByStation;

            int BankAt(int along) const { return bankByStation.empty() ? bank : bankByStation[along-first]; }
        };
        std::vector<Reach> reaches;
        std::set<std::tuple<bool,int,int,int>> surveyed;
        const auto at = [](bool alongX, int along, int across) {
            return alongX ? XY{along,across} : XY{across,along};
        };
        const auto surveyReach = [&](bool alongX, int bank, int outward, int first, int last,
                                      const std::vector<int>& banks) {
            const int length = last-first+1;
            if (length < minimumReach) return;
            const auto bankAt = [&](int step) { return banks.empty() ? bank : banks[step-first]; };
            const auto record = [&](int begin, int end, int crossingEnd) {
                Reach reach{alongX,bank,outward,begin,end,crossingEnd,{}};
                if (!banks.empty()) reach.bankByStation.assign(banks.begin()+begin-first,banks.begin()+end-first+1);
                reaches.push_back(std::move(reach));
            };
            if (length < 30 || width < 8 || crossings.empty()) {
                record(first,last,0);
                return;
            }
            const auto protectedStation = [&](int step) {
                return std::any_of(crossings.begin(),crossings.end(),[&](XY crossing) {
                    const int along = alongX ? crossing.first : crossing.second;
                    const int across = alongX ? crossing.second : crossing.first;
                    return std::abs(step-along) <= crossingHalfReach+2 && std::abs(bankAt(step)-across) <= width/2+8;
                });
            };
            // The transverse bridge only needs its straight landing and
            // two adjacent native shore cells. Only split long reaches
            // with room for a distinct pool outside that interval.
            for (int begin = first; begin <= last;) {
                while (begin <= last && protectedStation(begin)) ++begin;
                int end = begin;
                while (end <= last && !protectedStation(end)) ++end;
                if (end-begin >= 8) {
                    const int crossingEnd = end <= last ? 1 : (begin > first ? -1 : 0);
                    record(begin,end-1,crossingEnd);
                }
                begin = end+1;
            }
        };
        const auto follow = [&](const std::vector<XY>& course) {
            for (size_t i = 6; i + 6 < course.size(); i += 2) {
                const auto [x,y] = course[i];
                const auto [ax,ay] = course[i-6];
                const auto [bx,by] = course[i+6];
                const bool alongX = std::abs(bx-ax) >= std::abs(by-ay);
                const int along = alongX ? x : y, across = alongX ? y : x;
                if (!wet({x,y})) continue;
                for (int outward : {-1,1}) {
                    int depth = 0;
                    while (depth < 24 && wet(at(alongX,along,across+(depth+1)*outward))) ++depth;
                    if (depth < 2 || depth == 24) continue;
                    const int bank = across + depth*outward;
                    if (surveyed.count({alongX,bank,outward,along})) continue;
                    const auto edge = [&](int step, int outer) {
                        return wet(at(alongX,step,outer)) && wet(at(alongX,step,outer-2*outward))
                            && dry(at(alongX,step,outer+outward));
                    };
                    if (!edge(along,bank)) continue;
                    int first = along, last = along;
                    std::vector<int> banks;
                    if (bankDrift) {
                        const auto extend = [&](int& from, int direction, std::vector<int>& offsets) {
                            int previous = bank;
                            for (;;) {
                                const int next = from+direction;
                                std::optional<int> outer;
                                for (const int change : {0,-outward,outward}) {
                                    const int candidate = previous+change;
                                    if (std::abs(candidate-bank) <= bankDrift && edge(next,candidate)) {
                                        outer = candidate;
                                        break;
                                    }
                                }
                                if (!outer) break;
                                previous = *outer;
                                offsets.push_back(previous);
                                from = next;
                            }
                        };
                        // Follow a gently stepping bank one row at a time.
                        // A sharp turn or a missing dry collar ends this reach.
                        extend(first,-1,banks);
                        std::reverse(banks.begin(),banks.end());
                        banks.push_back(bank);
                        extend(last,1,banks);
                    } else {
                        while (edge(first-1,bank)) --first;
                        while (edge(last+1,bank)) ++last;
                    }
                    for (int step = first; step <= last; ++step)
                        surveyed.emplace(alongX,banks.empty() ? bank : banks[step-first],outward,step);
                    surveyReach(alongX,bank,outward,first,last,banks);
                }
            }
        };
        size_t stations = 0;
        for (const auto* course : courses) {
            stations += course->size();
            follow(*course);
        }
        std::stable_sort(reaches.begin(),reaches.end(),[](const Reach& a, const Reach& b) {
            return a.last-a.first > b.last-b.first;
        });

        // A few broad, shallow pools interrupt long raw banks before TMP
        // fitting. Keep both shoulders and the required crossing approaches
        // dry. Plan every pool against the same bed before applying any.
        const bool wideNetwork = (broadBends || stations >= 240) && width >= 8;
        const size_t allowance = (std::max)(size_t{30},stations*width/(broadBends ? 12 : wideNetwork ? 34 : 48));
        std::set<XY> planned;
        for (const auto& reach : reaches) {
            const auto& [alongX,bank,outward,first,last,crossingEnd,bankByStation] = reach;
            const int length = last-first+1;
            const auto roll = hash(bank,first,seed ^ (alongX ? 0x83D23u : 0xB350Eu));
            const bool reverse = (roll>>5)&1;
            // Long merged banks need uneven shoulders. Taking exactly
            // two steps per depth gives the native fitter the same offset
            // tile several times in a row.
            constexpr std::array<std::array<int,3>,2> shoulderSteps{{{{2,5,6}},{{3,4,6}}}};
            const auto& breaks = shoulderSteps[(roll>>12)&1];
            const auto surveyPool = [&](int opening, int depth, bool broad) -> std::vector<XY> {
                const int start = crossingEnd > 0 ? last-opening : crossingEnd < 0 ? first+1
                    : first+(length-opening)/2+static_cast<int>(roll%3)-1;
                const int end = start+opening-1;
                const BankProfile profile(roll);
                std::vector<XY> pool;
                for (int step = start; step <= end; ++step) {
                    const int rise = reverse ? end-step : step-start;
                    const int fall = opening-1-rise;
                    const int taper = minimumReach >= 24 ? 1+static_cast<int>(std::count_if(breaks.begin(),breaks.end(),
                        [fall](int step) { return fall >= step; })) : (fall+2)/2;
                    const int extension = broad
                        ? static_cast<int>(std::lround(depth*profile.At(static_cast<double>(rise)/(opening-1))))
                        : (std::min)({depth,rise+1,taper});
                    if (!extension) continue;
                    for (int offset = 1; offset <= extension+4; ++offset) {
                        const auto point = at(alongX,step,reach.BankAt(step)+offset*outward);
                        const bool nearCrossing = !crossingEnd && std::any_of(crossings.begin(),crossings.end(),[&](XY crossing) {
                            return std::abs(crossing.first-point.first) <= 9 && std::abs(crossing.second-point.second) <= 9;
                        });
                        if (!dry(point) || planned.count(point) || nearCrossing) return {};
                        if (offset <= extension) pool.push_back(point);
                    }
                }
                if (planned.size()+pool.size() > allowance) return {};
                return pool;
            };
            // The wide pool gets one survey on a long bank with dry room.
            // A narrow approach still gets its original smaller collar.
            if (wideNetwork && !crossingEnd && length >= (broadBends ? 26 : 36)) {
                const int opening = (std::min)(length-8,17+static_cast<int>((roll>>8)%11));
                const int depth = (broadBends ? 5 : 4)+static_cast<int>((roll>>20)%3);
                const auto pool = surveyPool(opening,depth,true);
                if (!pool.empty()) {
                    planned.insert(pool.begin(),pool.end());
                    continue;
                }
            }
            const int opening = crossingEnd ? std::clamp(length-2,6,12) : std::clamp(length/2,9,14);
            const auto pool = surveyPool(opening,3+static_cast<int>((roll>>4)&1),false);
            planned.insert(pool.begin(),pool.end());
        }
        return {planned.begin(),planned.end()};
    }
}
