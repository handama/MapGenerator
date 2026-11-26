#pragma once

#include "MapGenConnections.h"
#include <algorithm>
#include <array>
#include <map>
#include <set>
#include <tuple>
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
    using DryCliffGuide = std::map<decltype(DryCliffPortKey({})), int>;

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
        std::vector<MicroCliffEnd> queue{goal};
        distance.emplace(DryCliffPortKey(goal), 0);
        for (size_t i = 0; i < queue.size(); ++i) {
            const auto at = queue[i];
            const int cost = distance.at(DryCliffPortKey(at));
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
                queue.push_back(before);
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
                         const DryCliffGuide* guide = nullptr)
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
        std::set<std::pair<int, int>> occupied;
        std::set<decltype(key(goal))> visited;
        int limit = first->second;
        const auto solve = [&](const auto& self, MicroCliffEnd at, int depth) -> bool {
            if (budget <= 0) return false;
            --budget;
            if (key(at) == key(goal)) return accept(path);
            const auto cost = distance.find(key(at));
            if (cost == distance.end() || depth + cost->second > limit || !visited.insert(key(at)).second) return false;
            struct Choice { DryCliffStep step; MicroCliffEnd next; int remaining; };
            std::vector<Choice> choices;
            for (const auto& turn : palette.Entering(at)) {
                const DryCliffStep step{turn.slot,turn.in,at.x-turn.entry.x,at.y-turn.entry.y};
                const auto next = advance(step,turn.exit);
                const auto remaining = distance.find(key(next));
                if (remaining == distance.end() || depth + 1 + remaining->second > limit
                    || !fits(step.slot, step.x, step.y)) continue;
                const auto& footprint = frames(step.slot);
                if (std::any_of(footprint.begin(), footprint.end(), [&](const auto& f) {
                    return occupied.count({step.x + f.x, step.y + f.y}) != 0;
                })) continue;
                choices.push_back({step, next, remaining->second});
            }
            std::stable_sort(choices.begin(), choices.end(), [](const Choice& a, const Choice& b) {
                return a.remaining < b.remaining;
            });
            for (const auto& choice : choices) {
                const auto& step = choice.step;
                path.push_back(step);
                for (const auto& f : frames(step.slot)) occupied.emplace(step.x + f.x, step.y + f.y);
                if (self(self, choice.next, depth + 1)) return true;
                for (const auto& f : frames(step.slot)) occupied.erase({step.x + f.x, step.y + f.y});
                path.pop_back();
            }
            visited.erase(key(at));
            return false;
        };
        for (; limit <= depthLimit && budget > 0; ++limit)
            if (solve(solve, start, 0)) return true;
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
