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

    // Among the ready arms of the current conflict component, use
    // the tightest live port. A loose neighbour can hide a forced
    // choice one step farther away. A settled arm can also split the
    // component, so only traverse the remaining competition graph.
    enum class Pressure { Free, Nearby, Flanked, Displaced };

    template<class Count>
    void Advance(std::span<std::size_t> remaining,Count choices) const {
        Advance(remaining,choices,[](std::size_t){return Pressure::Free;});
    }

    // A contour whose course must move against a real obstruction
    // takes precedence over one merely bounded by two mobile arms.
    template<class Count,class Measure>
    Pressure Advance(std::span<std::size_t> remaining,Count choices,Measure measure) const {
        if (remaining.empty()) return Pressure::Free;
        auto highest=measure(remaining.front());
        if (remaining.size()==1 || peers_[remaining.front()].empty()) return highest;
        enum State : unsigned char { Settled, Waiting, Connected };
        std::vector<State> state(peers_.size(),Settled);
        for (auto id : remaining) state[id]=Waiting;
        std::vector<std::size_t> group{remaining.front()};
        state[group.front()]=Connected;
        for (std::size_t i=0;i<group.size();++i)
            for (auto peer : peers_[group[i]]) if (state[peer]==Waiting) {
                state[peer]=Connected;
                group.push_back(peer);
            }
        if (group.size()==1) return highest;
        const auto first=remaining.begin();
        auto best=first;
        auto least=choices(*first);
        for (auto pos=first+1;pos!=remaining.end();++pos) {
            const auto id=*pos;
            if (state[id]!=Connected) continue;
            const auto current=measure(id);
            if (current<highest) continue;
            if (current==Pressure::Free && std::ranges::any_of(before_[id],
                [&](auto arm){return state[arm]!=Settled;})) continue;
            const auto count=choices(id);
            if (current==highest && count>=least) continue;
            highest=current;
            least=count;
            best=pos;
        }
        if (best!=first) std::rotate(first,best,best+1);
        return highest;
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
        bool exclusive;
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
    bool hasExclusive_=false;
    static Word Bit(std::size_t i) { return Word{1}<<(i%64); }

    void Exclude(std::size_t i,std::size_t a,std::size_t j,std::size_t b,bool exclusive) {
        auto& port=ports_[i];
        const auto width=ports_[j].Words();
        auto it=std::ranges::find(port.arcs,j,&Arc::peer);
        if (it==port.arcs.end()) {
            port.arcs.push_back({j,std::vector<Word>(port.count*width,~Word{0}),exclusive});
            hasExclusive_|=exclusive;
            it=port.arcs.end()-1;
        }
        it->rows[a*width+b/64]&=~Bit(b);
    }

public:
    using Domain=std::vector<Word>;
    ApproachSupports()=default;
    template<class Seat>
    explicit ApproachSupports(std::span<const Seat> seats,std::size_t Seat::* owner=nullptr) {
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
                        const bool exclusive=owner && seat.*owner!=seats[j].*owner;
                        Exclude(i,a,j,b,exclusive);
                        Exclude(j,b,i,a,exclusive);
                    }
                    rows.emplace_back(i,a);
                }
            }
        }
    }
    // Pairwise footprint conflicts also couple the scheduling of the
    // real curves, even where their guide edges never touch.
    template<class Visit> void VisitCompetitors(Visit visit) const {
        for (std::size_t i=0;i<ports_.size();++i)
            for (const auto& edge : ports_[i].arcs)
                if (edge.exclusive && i<edge.peer) visit(i,edge.peer);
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

    // Different curves cannot own the same frame. Two ends of the
    // same short return may share a mate. Keep that distinction out
    // of the softer disjointness preference used for ranking.
    class Occupancy {
        const ApproachSupports& table_;
        Domain free_;
        using Group=std::vector<std::size_t>;
        std::vector<Group> groups_;
        Group groupOf_;
        struct Change { std::size_t word,port; Word before; };
        std::vector<Change> trail_;
        struct Mark { std::size_t size,checked; bool feasible; };
        std::vector<Mark> marks_;
        std::size_t checked_=0,checks_=0,blocks_=0;
        bool feasible_=true;
        bool Fits(const Group& group) const;
    public:
        Occupancy(const ApproachSupports& table,const Domain& physical);
        void Push() { marks_.push_back({trail_.size(),checked_,feasible_}); }
        void Take(std::size_t cell);
        void Pop();
        bool Feasible();
        std::size_t JointChecks() const { return checks_; }
        std::size_t JointBlocks() const { return blocks_; }
    };

    // Filter the current live rows on every window. Joined ports
    // and ports with no visible option exert no preference. Two short
    // approaches can share a single piece, so a component with no
    // disjoint support falls back to its original, independent options.
    void Filter(Domain& live) const;

private:
    // Remote ports often have the same live choices across successive
    // windows. Keep one projection per table, never the occupancy of a
    // prefix. Replacing the seat table also discards this projection.
    struct Projection {
        Domain input,output;
        std::vector<std::vector<std::size_t>> groups;
    };
    mutable Projection previous_;
    struct Solver;
};
}
