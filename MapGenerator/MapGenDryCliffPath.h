#pragma once

#include "MapGenConnections.h"
#include <algorithm>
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

    template<class Links, class Fits>
    DryCliffGuide BuildDryCliffGuide(MicroCliffEnd goal, const std::vector<int>& slots,
                                   int depthLimit, Links links, Fits fits)
    {
        constexpr int dx[] = {0, 1, 0, -1}, dy[] = {-1, 0, 1, 0};
        DryCliffGuide distance;
        std::vector<MicroCliffEnd> queue{goal};
        distance.emplace(DryCliffPortKey(goal), 0);
        for (size_t i = 0; i < queue.size(); ++i) {
            const auto at = queue[i];
            const int cost = distance.at(DryCliffPortKey(at));
            if (cost >= depthLimit) continue;
            for (int slot : slots) for (int in = 0; in < 2; ++in) {
                const auto ends = links(slot);
                const auto& out = ends.ends[in ^ 1];
                if (out.dir != (at.dir ^ 2) || out.side != at.side) continue;
                const int x = at.x + dx[at.dir] - out.x, y = at.y + dy[at.dir] - out.y;
                if (!fits(slot, x, y)) continue;
                auto before = ends.ends[in];
                before.x += x;
                before.y += y;
                if (distance.emplace(DryCliffPortKey(before), cost + 1).second) queue.push_back(before);
            }
        }
        return distance;
    }

    template<class Links, class Frames, class Fits, class Accept>
    bool FindDryCliffPath(MicroCliffEnd start, MicroCliffEnd goal, const std::vector<int>& slots,
                         int depthLimit, int& budget, Links links, Frames frames, Fits fits, Accept accept,
                         const DryCliffGuide* guide = nullptr)
    {
        if (budget <= 0) return false;
        constexpr int dx[] = {0, 1, 0, -1}, dy[] = {-1, 0, 1, 0};
        const auto key = DryCliffPortKey;
        const auto advance = [&](const DryCliffStep& step) {
            auto end = links(step.slot).ends[step.in ^ 1];
            end.x += step.x + dx[end.dir];
            end.y += step.y + dy[end.dir];
            end.dir ^= 2;
            return end;
        };
        const auto computed = guide ? DryCliffGuide{} : BuildDryCliffGuide(goal, slots, depthLimit, links, fits);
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
            for (int slot : slots) for (int in = 0; in < 2; ++in) {
                const auto entry = links(slot).ends[in];
                if (entry.dir != at.dir || entry.side != at.side) continue;
                const DryCliffStep step{slot, in, at.x - entry.x, at.y - entry.y};
                if (!fits(slot, step.x, step.y)) continue;
                const auto next = advance(step);
                const auto remaining = distance.find(key(next));
                if (remaining == distance.end() || depth + 1 + remaining->second > limit) continue;
                const auto& footprint = frames(slot);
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
}
