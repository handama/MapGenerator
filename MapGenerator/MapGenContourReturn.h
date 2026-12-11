#pragma once

#include <cstddef>
#include <deque>
#include <unordered_map>
#include <utility>

namespace MapGenContours
{
    // The family supplies the reverse moves and their footprint checks.
    // Exact port coordinates, orientation and side remain the caller's key.
    template<class Port, class Key, class Hash>
    class ContourReturn {
    public:
        using Distances = std::unordered_map<Key,int,Hash>;

        void Seed(const Key& key, const Port& cursor)
        {
            if (distances_.emplace(key,0).second) frontier_.emplace_back(cursor,0);
        }

        bool Empty() const { return distances_.empty(); }
        size_t Size() const { return distances_.size(); }
        void Reserve(size_t count) { distances_.reserve(count); }
        Distances TakeDistances() && { return std::move(distances_); }

        template<class Expand>
        int StepsLeft(const Key& wanted, int limit, const Expand& expand)
        {
            if (distances_.find(wanted) == distances_.end()) Extend(limit,expand,&wanted);
            const auto found = distances_.find(wanted);
            return found != distances_.end() && found->second <= limit ? found->second : -1;
        }

        template<class Expand>
        void Extend(int limit, const Expand& expand, const Key* wanted = nullptr)
        {
            bool reached = false;
            while (!reached && !frontier_.empty() && frontier_.front().second < limit) {
                const auto [cursor,depth] = frontier_.front();
                frontier_.pop_front();
                expand(cursor,[&](const Key& key,const Port& next,const auto& fits) {
                    if (distances_.find(key) != distances_.end() || !fits()) return;
                    distances_.emplace(key,depth+1);
                    frontier_.emplace_back(next,depth+1);
                    reached = reached || (wanted && key == *wanted);
                });
            }
        }

    private:
        Distances distances_;
        std::deque<std::pair<Port,int>> frontier_;
    };
}
