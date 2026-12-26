#pragma once

#include <algorithm>
#include <cstdint>
#include <map>
#include <unordered_map>
#include <span>
#include <vector>
#include <type_traits>

namespace NewGenerator
{
// Both a junction and a transverse section can put an arm between
// two others. Keep these preferences together until all ports are known.
class ApproachOrder {
public:
    explicit ApproachOrder(std::size_t count) : before_(count),peers_(count) {}
    void Between(std::size_t arm,std::size_t a,std::size_t b);
    void Apply(std::vector<std::size_t>& order) const;
    void Compete(std::size_t a,std::size_t b);

    // Do not globally sort unrelated work by socket count. Starting at
    // the next ready arm, advance a more constrained neighbour only if
    // all its mandatory predecessors have already been handled.
    template<class Count>
    void Advance(std::span<std::size_t> remaining,Count choices) const {
        if (remaining.size()<2 || peers_[remaining.front()].empty()) return;
        auto first=remaining.begin(),best=first;
        auto least=choices(*first);
        for (;;) {
            const auto active=best;
            for (auto id : peers_[*active]) {
                auto pos=std::ranges::find(remaining,id);
                if (pos==remaining.end()) continue;
                const auto count=choices(id);
                if (count>=least || std::ranges::any_of(before_[id],[&](auto arm) {
                    return std::ranges::find(remaining,arm)!=remaining.end();
                })) continue;
                least=count;
                best=pos;
            }
            if (active==best) break;
        }
        if (best!=first) std::rotate(first,best,best+1);
    }
private:
    std::vector<std::vector<std::size_t>> before_,peers_;
};

// An option is the visible footprint of one approach. Only pairs of
// ports with intersecting options need a table. A row names every
// compatible option of the other port, in blocks of 64.
class ApproachSupports {
    using Word=std::uint64_t;
    struct Arc {
        std::size_t peer;
        std::vector<Word> rows;
    };
    struct Port {
        std::size_t offset,count;
        std::vector<Arc> arcs;
        std::size_t Words() const { return (count+63)/64; }
    };
    struct Hit {
        std::size_t port,word;
        Word mask;
    };
    std::unordered_map<std::size_t,std::vector<Hit>> cells_;
    std::vector<Port> ports_;
    std::size_t size_=0;
    static Word Bit(std::size_t i) { return Word{1}<<(i%64); }

    void Exclude(std::size_t i,std::size_t a,std::size_t j,std::size_t b) {
        auto& port=ports_[i];
        const auto width=ports_[j].Words();
        auto it=std::ranges::find(port.arcs,j,&Arc::peer);
        if (it==port.arcs.end()) {
            port.arcs.push_back({j,std::vector<Word>(port.count*width,~Word{0})});
            it=port.arcs.end()-1;
        }
        it->rows[a*width+b/64]&=~Bit(b);
    }

public:
    using Domain=std::vector<Word>;
    ApproachSupports()=default;
    template<class Seat>
    explicit ApproachSupports(std::span<const Seat> seats) {
        using Cell=std::remove_cvref_t<decltype(seats[0].footprints[0][0])>;
        std::map<Cell,std::vector<std::pair<std::size_t,std::size_t>>> incidence;
        for (const auto& seat : seats) {
            const auto i=ports_.size();
            ports_.push_back({size_,seat.footprints.size(),{}});
            size_+=ports_.back().Words();
            if (seats.size()==1) continue; // a single open return has no binary conflicts
            for (std::size_t a=0;a<seat.footprints.size();++a) {
                for (auto cell : seat.footprints[a]) {
                    auto& rows=incidence[cell];
                    for (auto [j,b] : rows) if (i!=j) {
                        Exclude(i,a,j,b);
                        Exclude(j,b,i,a);
                    }
                    rows.emplace_back(i,a);
                }
            }
        }
    }
    Domain Empty() const { return Domain(size_); }
    void Enable(Domain& live,std::size_t i,std::size_t a) const {
        live[ports_[i].offset+a/64]|=Bit(a);
    }
    bool Has(const Domain& live,std::size_t i,std::size_t a) const {
        return (live[ports_[i].offset+a/64]&Bit(a))!=0;
    }

    // The key is the same physical cell index used by the paving
    // transaction. Each cell usually touches only one word per port.
    template<class Seat,class Index>
    void IndexCells(std::span<const Seat> seats,Index index) {
        cells_.clear();
        for (std::size_t i=0;i<seats.size();++i)
            for (std::size_t a=0;a<seats[i].footprints.size();++a)
                for (auto p : seats[i].footprints[a]) {
                    auto& hits=cells_[index(p)];
                    const auto word=ports_[i].offset+a/64;
                    if (hits.empty() || hits.back().word!=word) hits.push_back({i,word,0});
                    hits.back().mask|=Bit(a);
                }
    }

    // Keep physical alternatives independent of the preference for
    // pairwise disjoint approaches. A short connection may share mates.
    class Occupancy {
        const ApproachSupports& table_;
        Domain free_;
        struct Change { std::size_t word; Word before; };
        std::vector<Change> trail_;
        struct Mark { std::size_t size; bool feasible; };
        std::vector<Mark> marks_;
        bool feasible_=true;
    public:
        Occupancy(const ApproachSupports& table,const Domain& physical) : table_(table),free_(physical) {}
        void Push() { marks_.push_back({trail_.size(),feasible_}); }
        void Take(std::size_t cell);
        void Pop();
        bool Feasible() const { return feasible_; }
    };

    // Rebuild from the current live rows on every window. Joined ports
    // and ports with no visible option exert no preference. Two short
    // approaches can share a single piece, so a component with no
    // disjoint support falls back to its original, independent options.
    void Filter(Domain& live) const;

private:
    struct Solver;
};
}
