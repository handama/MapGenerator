#pragma once

#include "HeightField.h"

#include <algorithm>
#include <cstdint>
#include <numeric>

namespace NewGenerator
{
// Describe the line in half-cell coordinates, independently of the native
// pieces that draw it. A longer collinear step expands to the same sequence
// as several smaller steps along that line.
class ContourHistory {
public:
    static constexpr int Window=64;

    int Append(Point delta)
    {
        const int length=std::gcd(delta.x,delta.y);
        if (!length) return 0;
        const Point heading{delta.x/length,delta.y/length};
        int cost=0;
        for (int i=0; i<length; ++i) {
            turns_=(turns_<<1)|(size_ && heading!=Back(0) ? 1u : 0u);
            headings_[next_]=heading;
            next_=(next_+1)%Window;
            size_=std::min(size_+1,Window);
            cost+=RepeatCost();
        }
        return cost;
    }

    int Append(const RimEdge& edge)
    {
        const auto step=edge.End()-edge.Start();
        return Append(Point{2*step.x,2*step.y});
    }

    struct Snapshot {
        std::array<Point,Window> headings{};
        std::array<std::uint8_t,Window> suffixLengths{};
        std::uint64_t turns=0;
        int next=0, size=0;
        bool operator==(const Snapshot&) const=default;
    };
    Snapshot Save() const { return {headings_,suffixLengths_,turns_,next_,size_}; }
    void Restore(const Snapshot& state)
    {
        headings_=state.headings;
        suffixLengths_=state.suffixLengths;
        turns_=state.turns;
        next_=state.next;
        size_=state.size;
    }

private:
    Point Back(int step) const { return headings_[(next_+Window-1-step)%Window]; }

    int RepeatCost()
    {
        constexpr int minimum=8, longest=28;
        int cost=0;
        const auto heading=Back(0);
        for (int lag=minimum; lag<size_; ++lag) {
            // Appending a matching heading extends the already counted suffix
            // at this lag. Only the length inside the two disjoint spans counts.
            auto& suffix=suffixLengths_[lag];
            suffix=static_cast<std::uint8_t>(heading==Back(lag) ? std::min<int>(suffix+1,longest) : 0);
            const int match=std::min({lag,size_-lag,static_cast<int>(suffix)});
            if (match<minimum) continue;
            const auto turns=turns_&((std::uint64_t{1}<<(match-1))-1);
            // Long straights are ranked separately. Score a motif
            // with multiple turns, or a longer repeated approach to a turn.
            if ((turns&(turns-1)) || (turns && match>=12))
                cost=std::max(cost,match-minimum+1+(match==lag ? 5 : 0));
        }
        return cost;
    }

    std::array<Point,Window> headings_{};
    std::array<std::uint8_t,Window> suffixLengths_{};
    std::uint64_t turns_=0;
    int next_=0, size_=0;
};
}
