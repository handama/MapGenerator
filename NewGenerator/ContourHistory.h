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
            Push(heading);
            cost+=RepeatCost();
        }
        return cost;
    }

    // Restore an already scored prefix. For a run of equal headings,
    // each lag compares against an overlapping slice of the same run
    // and the old ring. Scan those slices together, oldest to newest,
    // before overwriting the history. If every heading matched, extend
    // the old suffix. Otherwise only matches after the last miss survive.
    void Advance(Point delta)
    {
        const int length=std::gcd(delta.x,delta.y);
        if (!length) return;
        const Point heading{delta.x/length,delta.y/length};
        int equal=0;
        for (int lag=size_+length-1;lag>=Minimum;--lag) {
            equal=lag<length || Back(lag-length)==heading ? equal+1 : 0;
            if (lag>=Window) continue;
            auto& suffix=suffixLengths_[lag];
            suffix=static_cast<std::uint8_t>(std::min(Longest,equal>=length ? suffix+length : equal));
        }
        for (int i=0;i<length;++i) Push(heading);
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
    static constexpr int Minimum=8,Longest=28;
    Point Back(int step) const { return headings_[(next_+Window-1-step)%Window]; }

    void Push(Point heading)
    {
        turns_=(turns_<<1)|(size_ && heading!=Back(0) ? 1u : 0u);
        headings_[next_]=heading;
        next_=(next_+1)%Window;
        size_=std::min(size_+1,Window);
    }

    int RepeatCost()
    {
        int cost=0;
        const auto heading=Back(0);
        for (int lag=Minimum; lag<size_; ++lag) {
            // Appending a matching heading extends the already counted suffix
            // at this lag. Only the length inside the two disjoint spans counts.
            auto& suffix=suffixLengths_[lag];
            suffix=static_cast<std::uint8_t>(heading==Back(lag) ? std::min<int>(suffix+1,Longest) : 0);
            if (suffix<Minimum || size_-lag<Minimum) continue;
            const int match=std::min<int>(suffix,std::min(lag,size_-lag));
            const auto turns=turns_&((std::uint64_t{1}<<(match-1))-1);
            // Long straights are ranked separately. Score a motif
            // with multiple turns, or a longer repeated approach to a turn.
            if ((turns&(turns-1)) || (turns && match>=12))
                cost=std::max(cost,match-Minimum+1+(match==lag ? 5 : 0));
        }
        return cost;
    }

    std::array<Point,Window> headings_{};
    std::array<std::uint8_t,Window> suffixLengths_{};
    std::uint64_t turns_=0;
    int next_=0, size_=0;
};
}
