#pragma once

#include <algorithm>
#include <array>
#include <cassert>
#include <cstdint>
#include <intrin.h>
#include <utility>
#include <vector>

namespace MapGenPaths
{
    // Dijkstra callers insert initial sources, then add strictly positive
    // edge costs. The queue preserves ordering by cost and then state ID.
    class DistanceQueue {
    public:
        bool empty() const { return count_ == 0; }

        void Push(int distance, uint32_t state) {
            assert(distance >= last_);
            const size_t bucket = Bucket(distance);
            buckets_[bucket].emplace_back(distance,state);
            if (!bucket) readyUnsorted_ = true;
            ++count_;
        }

        std::pair<int,uint32_t> Pop() {
            auto& ready = buckets_.front();
            if (ready.empty()) {
                const auto first = std::find_if(buckets_.begin()+1,buckets_.end(),
                    [](const auto& bucket) { return !bucket.empty(); });
                last_ = std::min_element(first->begin(),first->end(),[](const auto& a,const auto& b) {
                    return a.first < b.first;
                })->first;
                // The new minimum moves this bucket's keys to lower
                // buckets. Keep the old bucket's storage for later pushes.
                for (const auto& entry : *first) buckets_[Bucket(entry.first)].push_back(entry);
                first->clear();
                readyUnsorted_ = true;
            }
            if (readyUnsorted_) {
                // All successors have greater cost. Order this equal-cost
                // group once, keeping the same state-ID tie break without
                // redistributing the same distance by its low ID bits.
                std::sort(ready.begin(),ready.end(),[](const auto& a,const auto& b) { return a.second > b.second; });
                readyUnsorted_ = false;
            }
            const auto entry = ready.back();
            ready.pop_back();
            --count_;
            return entry;
        }

    private:
        size_t Bucket(int distance) const {
            const auto difference = static_cast<unsigned long>(distance ^ last_);
            unsigned long bit = 0;
            return _BitScanReverse(&bit,difference) ? 1+bit : 0;
        }

        std::array<std::vector<std::pair<int,uint32_t>>,33> buckets_;
        int last_ = 0;
        size_t count_ = 0;
        bool readyUnsorted_ = false;
    };
}
