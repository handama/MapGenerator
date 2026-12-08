#pragma once

#include "MapGenConnections.h"
#include <algorithm>
#include <array>
#include <cstdint>
#include <functional>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

namespace MapGenConnections
{
    // Use editor cliff ports to route a complete dry path. A caller can accept
    // the result only after staging all dependent joins and their shared fill.
    struct DryCliffStep { int slot, in, x, y; };
    inline auto DryCliffPortKey(MicroCliffEnd end)
    {
        return std::make_tuple(end.x, end.y, end.dir, end.side);
    }
    using DryCliffKey = decltype(DryCliffPortKey({}));
    struct DryCliffPortHash {
        size_t operator()(const DryCliffKey& key) const {
            const auto [x,y,dir,side] = key;
            return uint32_t(x)*73856093u ^ uint32_t(y)*19349663u
                ^ uint32_t(dir)*83492791u ^ uint32_t(side)*2654435761u;
        }
    };
    struct DryCliffCellHash {
        size_t operator()(const std::pair<int,int>& cell) const {
            return uint32_t(cell.first)*73856093u ^ uint32_t(cell.second)*19349663u;
        }
    };
    // A guide is only queried by exact native port. The frontier vector
    // still fixes traversal order, and the hash table compares the complete
    // coordinate, direction and side on collisions.
    using DryCliffGuide = std::unordered_map<DryCliffKey,int,DryCliffPortHash>;

    // Both directions of the search use the same native port index. A
    // frontier port only visits pieces capable of joining it, in tile order.
    class DryCliffPalette {
    public:
        struct Turn { int slot, in; MicroCliffEnd entry, exit; };

        template<class Links>
        DryCliffPalette(const std::vector<int>& slots, Links links)
        {
            for (const int slot : slots) {
                const auto ends = links(slot);
                for (int in = 0; in < 2; ++in) {
                    const Turn turn{slot,in,ends.ends[in],ends.ends[in^1]};
                    const int entry = Index(turn.entry.dir,turn.entry.side);
                    const int exit = Index(turn.exit.dir,turn.exit.side);
                    if (entry == InvalidPort || exit == InvalidPort) continue;
                    entering_[entry].push_back(turn);
                    leaving_[exit].push_back(turn);
                }
            }
        }

        const std::vector<Turn>& Entering(MicroCliffEnd at) const { return entering_[Index(at.dir,at.side)]; }
        const std::vector<Turn>& Before(MicroCliffEnd at) const { return leaving_[Index(at.dir^2,at.side)]; }

    private:
        static constexpr int InvalidPort = 8;
        static int Index(int dir, int side) {
            return dir >= 0 && dir < 4 && side >= 1 && side <= 2 ? 4*(side-1)+dir : InvalidPort;
        }
        std::array<std::vector<Turn>,InvalidPort+1> entering_, leaving_;
    };

    template<class Fits>
    DryCliffGuide BuildDryCliffGuide(MicroCliffEnd goal, const DryCliffPalette& palette,
                                   int depthLimit, Fits fits)
    {
        constexpr int dx[] = {0, 1, 0, -1}, dy[] = {-1, 0, 1, 0};
        DryCliffGuide distance;
        distance.reserve(static_cast<size_t>(1+8*std::clamp(depthLimit,0,128)));
        struct Frontier { MicroCliffEnd port; int cost; };
        std::vector<Frontier> queue{{goal,0}};
        distance.emplace(DryCliffPortKey(goal), 0);
        for (size_t i = 0; i < queue.size(); ++i) {
            const auto [at,cost] = queue[i];
            if (cost >= depthLimit) continue;
            for (const auto& turn : palette.Before(at)) {
                const int x = at.x + dx[at.dir] - turn.exit.x, y = at.y + dy[at.dir] - turn.exit.y;
                auto before = turn.entry;
                before.x += x;
                before.y += y;
                const auto key = DryCliffPortKey(before);
                // The reverse search visits each port at its shortest
                // distance. A second footprint cannot improve that guide.
                if (distance.count(key) || !fits(turn.slot, x, y)) continue;
                distance.emplace(key, cost + 1);
                queue.push_back({before,cost+1});
            }
        }
        return distance;
    }

    template<class Links, class Fits>
    DryCliffGuide BuildDryCliffGuide(MicroCliffEnd goal, const std::vector<int>& slots,
                                   int depthLimit, Links links, Fits fits)
    {
        return BuildDryCliffGuide(goal,DryCliffPalette(slots,links),depthLimit,fits);
    }

    template<class Frames, class Fits, class Accept>
    bool FindDryCliffPath(MicroCliffEnd start, MicroCliffEnd goal, const DryCliffPalette& palette,
                         int depthLimit, int& budget, Frames frames, Fits fits, Accept accept,
                         const DryCliffGuide* guide = nullptr,
                         const std::function<int(MicroCliffEnd)>& rimDistance = {}, int rimSlack = 0,
                         bool reuseRejectedPaths = false,
                         const std::function<bool(const std::vector<DryCliffStep>&,const DryCliffStep&)>& allowsStep = {})
    {
        if (budget <= 0) return false;
        constexpr int dx[] = {0, 1, 0, -1}, dy[] = {-1, 0, 1, 0};
        const auto key = DryCliffPortKey;
        const auto advance = [&](const DryCliffStep& step, MicroCliffEnd end) {
            end.x += step.x + dx[end.dir];
            end.y += step.y + dy[end.dir];
            end.dir ^= 2;
            return end;
        };
        const auto computed = guide ? DryCliffGuide{} : BuildDryCliffGuide(goal, palette, depthLimit, fits);
        const auto& distance = guide ? *guide : computed;
        const auto first = distance.find(key(start));
        if (first == distance.end()) return false;
        std::vector<DryCliffStep> path;
        // Keep the hash nodes for the duration of this search. Backtracking
        // revisits the same footprint and ports with different paths.
        std::unordered_map<std::pair<int,int>,bool,DryCliffCellHash> occupied;
        std::unordered_map<DryCliffKey,bool,DryCliffPortHash> visited;
        const size_t reserve=static_cast<size_t>(std::clamp(depthLimit,1,128));
        path.reserve(reserve);
        occupied.reserve(4*reserve);
        visited.reserve(reserve);
        struct Choice { DryCliffStep step; MicroCliffEnd next; int remaining, deviation; size_t order; };
        struct SearchFrame {
            MicroCliffEnd at;
            std::vector<Choice> choices;
            size_t nextChoice = 0;
        };
        // Island contours can need hundreds of images between two ramp
        // mouths. Keep depth and sibling choices off the Win32 call stack.
        std::vector<SearchFrame> search;
        search.reserve(reserve);
        size_t activeFrames=0;
        int limit = first->second + (std::min)(rimSlack, (std::max)(0,depthLimit-first->second));
        int searchedLimit = -1;
        const auto enter = [&](MicroCliffEnd at) -> bool {
            if (budget <= 0) return false;
            --budget;
            const int depth = static_cast<int>(path.size());
            if (key(at) == key(goal)) return depth > searchedLimit && accept(path);
            const auto cost = distance.find(key(at));
            if (cost == distance.end() || depth + cost->second > limit || std::exchange(visited[key(at)],true))
                return false;
            if (activeFrames==search.size()) search.emplace_back();
            auto& frame=search[activeFrames++];
            frame.at=at;
            frame.nextChoice=0;
            auto& choices=frame.choices;
            choices.clear();
            for (const auto& turn : palette.Entering(at)) {
                const DryCliffStep step{turn.slot,turn.in,at.x-turn.entry.x,at.y-turn.entry.y};
                const auto next = advance(step,turn.exit);
                const auto remaining = distance.find(key(next));
                if (remaining == distance.end() || depth + 1 + remaining->second > limit
                    || !fits(step.slot, step.x, step.y) || (allowsStep && !allowsStep(path,step))) continue;
                const auto& footprint = frames(step.slot);
                if (std::any_of(footprint.begin(), footprint.end(), [&](const auto& f) {
                    const auto cell=occupied.find({step.x+f.x,step.y+f.y});
                    return cell!=occupied.end() && cell->second;
                })) continue;
                choices.push_back({step,next,remaining->second,rimDistance ? rimDistance(next) : 0,choices.size()});
            }
            std::sort(choices.begin(), choices.end(), [rimSlack](const Choice& a, const Choice& b) {
                // A shaped rim may cost a few more native pieces than its
                // chord. A caller can allow that margin on a visible arc.
                if (rimSlack) {
                    const int costA = a.remaining + 3 * a.deviation;
                    const int costB = b.remaining + 3 * b.deviation;
                    if (costA != costB) return costA < costB;
                }
                return std::tie(a.remaining,a.deviation,a.order) < std::tie(b.remaining,b.deviation,b.order);
            });
            return false;
        };
        const auto leaveStep = [&] {
            const auto& step = path.back();
            for (const auto& f : frames(step.slot)) occupied.find({step.x+f.x,step.y+f.y})->second=false;
            path.pop_back();
        };
        for (; limit <= depthLimit && budget > 0; ++limit) {
            if (enter(start)) return true;
            while (activeFrames) {
                auto& frame=search[activeFrames-1];
                if (budget <= 0 || frame.nextChoice == frame.choices.size()) {
                    visited.find(key(frame.at))->second=false;
                    --activeFrames;
                    if (!path.empty()) leaveStep();
                    continue;
                }
                const auto choice = frame.choices[frame.nextChoice++];
                const auto& step = choice.step;
                path.push_back(step);
                for (const auto& f : frames(step.slot)) occupied[{step.x+f.x,step.y+f.y}]=true;
                const auto depth=activeFrames;
                if (enter(choice.next)) return true;
                if (activeFrames==depth) leaveStep();
            }
            // The earlier limit already offered every shorter path. Keep
            // their visits in the search budget, but skip a second audit
            // when a rejection cannot change the caller's terrain draft.
            if (reuseRejectedPaths && budget > 0) searchedLimit = limit;
        }
        return false;
    }

    template<class Links, class Frames, class Fits, class Accept>
    bool FindDryCliffPath(MicroCliffEnd start, MicroCliffEnd goal, const std::vector<int>& slots,
                         int depthLimit, int& budget, Links links, Frames frames, Fits fits, Accept accept,
                         const DryCliffGuide* guide = nullptr)
    {
        return FindDryCliffPath(start,goal,DryCliffPalette(slots,links),depthLimit,budget,frames,fits,accept,guide);
    }
}
