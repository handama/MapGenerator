#include "ApproachSupports.h"
#include <bit>
#include <ranges>

namespace NewGenerator
{
void ApproachOrder::Between(std::size_t arm,std::size_t a,std::size_t b)
{
    if (a==b || a==arm || b==arm) return;
    for (auto wall : {a,b}) {
        auto& arms=before_.at(wall);
        if (std::ranges::find(arms,arm)==arms.end()) arms.push_back(arm);
    }
}

void ApproachOrder::Compete(std::size_t a,std::size_t b)
{
    if (a==b) return;
    auto& peers=peers_.at(a);
    if (std::ranges::find(peers,b)!=peers.end()) return;
    peers.push_back(b);
    peers_.at(b).push_back(a);
}

void ApproachOrder::Apply(std::vector<std::size_t>& order) const
{
    // Visit prerequisites first. A later observation at the other
    // socket must not silently cancel an earlier precedence. Inside a
    // strongly connected component no such ordering exists; preserve
    // the incoming order and let physical support decide at each port.
    std::vector<std::size_t> rank(order.size());
    for (std::size_t i=0;i<order.size();++i) rank[order[i]]=i;
    auto earlier=before_;
    const auto position=[&](std::size_t id){return rank[id];};
    for (auto& list : earlier) std::ranges::sort(list,{},position);
    struct Node {
        std::size_t index=0,low=0;
        bool active=false;
    };
    std::vector<Node> nodes(order.size());
    std::vector<std::size_t> stack,sorted;
    std::size_t time=0;
    const auto visit=[&](auto& self,std::size_t id) -> void {
        auto& here=nodes[id];
        here.index=here.low=++time;
        stack.push_back(id);
        here.active=true;
        for (auto peer : earlier[id]) {
            const auto& next=nodes[peer];
            if (!next.index) {
                self(self,peer);
                here.low=std::min(here.low,next.low);
            } else if (next.active) here.low=std::min(here.low,next.index);
        }
        if (here.low!=here.index) return;
        const auto first=sorted.size();
        do {
            sorted.push_back(stack.back());
            nodes[stack.back()].active=false;
            stack.pop_back();
        } while (sorted.back()!=id);
        std::ranges::sort(std::span(sorted).subspan(first),{},position);
    };
    for (auto id : order) if (!nodes[id].index) visit(visit,id);
    order=std::move(sorted);
}

void ApproachSupports::Occupancy::Take(std::size_t cell)
{
    const auto found=table_.cells_.find(cell);
    if (found==table_.cells_.end()) return;
    for (const auto& hit : found->second) {
        auto& bits=free_[hit.word];
        if (!(bits&hit.mask)) continue;
        trail_.push_back({hit.word,hit.port,bits});
        bits&=~hit.mask;
        if (bits) continue;
        const auto& port=table_.ports_[hit.port];
        const auto options=std::span(free_).subspan(port.offset,port.Words());
        if (std::ranges::none_of(options,[](Word w){return w!=0;})) feasible_=false;
    }
}

void ApproachSupports::Occupancy::Pop()
{
    while (trail_.size()>marks_.back().size) {
        const auto change=trail_.back();
        trail_.pop_back();
        free_[change.word]=change.before;
    }
    checked_=marks_.back().checked;
    feasible_=marks_.back().feasible;
    marks_.pop_back();
}

// A window owns its domains and scratch space. Tables describe the
// immutable seats, including mates hidden in this particular window.
struct ApproachSupports::Solver {
    using Group=std::vector<std::size_t>;
    struct Node {
        bool member=false,queued=false;
        std::size_t order=0,low=0;
        std::vector<const Arc*> edges;
    };
    struct Block {
        Group ports; // first port separates this block from its parent
        Domain separator;
    };
    const ApproachSupports& table;
    const std::vector<Port>& ports;
    std::vector<Node> nodes;
    Group queue;
    bool exclusiveOnly;

    explicit Solver(const ApproachSupports& source,bool physical=false)
        : table(source),ports(source.ports_),nodes(ports.size()),exclusiveOnly(physical) {}

    std::span<const Word> Mask(const Domain& rows,std::size_t i) const {
        return std::span(rows).subspan(ports[i].offset,ports[i].Words());
    }

    // An edge becomes irrelevant when all remaining pairs are compatible.
    // This includes an already joined port and a conditioned variable
    // after arc consistency. Such edges must not couple independent solves.
    bool Conflicts(const Domain& rows,std::size_t a,const Arc& edge) const {
        const auto peer=Mask(rows,edge.peer);
        for (std::size_t w=0;w<peer.size();++w)
            if (peer[w]&~edge.rows[a*peer.size()+w]) return true;
        return false;
    }
    bool Interacts(const Domain& rows,std::size_t i,const Arc& edge) const {
        for (std::size_t a=0;a<ports[i].count;++a)
            if (table.Has(rows,i,a) && Conflicts(rows,a,edge)) return true;
        return false;
    }
    bool HasUniversalMate(const Domain& rows,std::size_t i) const {
        for (std::size_t a=0;a<ports[i].count;++a) if (table.Has(rows,i,a))
            if (std::ranges::none_of(nodes[i].edges,[&](const Arc* e){return Conflicts(rows,a,*e);}))
                return true;
        return false;
    }

    bool Propagate(Domain& rows,const Group& group) {
        queue=group;
        for (auto i : group) {
            auto& node=nodes[i];
            node.edges.clear();
            node.member=node.queued=true;
            node.order=0;
        }
        for (auto i : group) for (const auto& edge : ports[i].arcs)
            if (nodes[edge.peer].member && (!exclusiveOnly || edge.exclusive))
                nodes[i].edges.push_back(&edge);
        for (auto i : group) nodes[i].member=false;
        for (std::size_t k=0;k<queue.size();++k) {
            const auto i=queue[k];
            auto& node=nodes[i];
            node.queued=false;
            bool changed=false;
            for (const auto* edge : node.edges) {
                const auto peer=Mask(rows,edge->peer);
                for (std::size_t a=0;a<ports[i].count;++a) if (table.Has(rows,i,a)) {
                    std::size_t w=0;
                    while (w<peer.size() && !(edge->rows[a*peer.size()+w]&peer[w])) ++w;
                    if (w==peer.size()) {
                        rows[ports[i].offset+a/64]&=~Bit(a);
                        changed=true;
                    }
                }
            }
            if (!changed) continue;
            if (std::ranges::none_of(Mask(rows,i),[](Word w){return w!=0;})) return false;
            for (const auto* edge : node.edges) if (!nodes[edge->peer].queued) {
                nodes[edge->peer].queued=true;
                queue.push_back(edge->peer);
            }
        }
        return true;
    }

    // Low links give the block-cut forest in child-before-parent order.
    // Blocks share exactly one variable, so the entire message across
    // a cut is the mask of feasible values of that variable.
    std::vector<Block> Split(const Domain& rows,const Group& group) {
        for (auto i : group) std::erase_if(nodes[i].edges,[&](const Arc* edge) {
            return !Interacts(rows,i,*edge);
        });
        std::vector<Block> blocks;
        Group stack;
        std::size_t order=0;
        const auto visit=[&](const auto& self,std::size_t i,std::size_t parent) -> void {
            auto& v=nodes[i];
            v.low=v.order=++order;
            stack.push_back(i);
            for (const auto* edge : v.edges) {
                const auto j=edge->peer;
                if (j==parent) continue;
                const auto& next=nodes[j];
                if (next.order) {
                    v.low=std::min(v.low,next.order);
                    continue;
                }
                self(self,j,i);
                v.low=std::min(v.low,next.low);
                if (next.low<v.order) continue;
                auto& block=blocks.emplace_back().ports;
                block.push_back(i);
                do {
                    block.push_back(stack.back());
                    stack.pop_back();
                } while (block.back()!=j);
            }
        };
        for (auto i : group) if (!nodes[i].order) {
            visit(visit,i,ports.size());
            stack.pop_back();
        }
        return blocks;
    }

    // Rows with identical effects on every live neighbour can share a
    // single conditional solve, even when the rows span multiple words.
    std::map<Domain,Domain> Classes(const Domain& rows,std::size_t i) const {
        std::map<Domain,Domain> classes;
        for (std::size_t a=0;a<ports[i].count;++a) if (table.Has(rows,i,a)) {
            Domain signature;
            for (const auto* edge : nodes[i].edges) {
                const auto peer=Mask(rows,edge->peer);
                for (std::size_t w=0;w<peer.size();++w)
                    signature.push_back(peer[w]&edge->rows[a*peer.size()+w]);
            }
            auto& mask=classes.try_emplace(std::move(signature),ports[i].Words()).first->second;
            mask[a/64]|=Bit(a);
        }
        return classes;
    }

    // The signature is the exact intersection left on each neighbour
    // by any one member of this class. Restricting the class and these
    // intersections removes all its remaining incident conflicts.
    bool Condition(Domain& branch,std::size_t i,const Domain& signature,const Domain& mask) const {
        std::ranges::copy(mask,branch.begin()+ports[i].offset);
        std::size_t at=0;
        for (const auto* edge : nodes[i].edges) {
            const auto& port=ports[edge->peer];
            Word any=0;
            for (std::size_t w=0;w<port.Words();++w) {
                const auto left=signature[at++];
                branch[port.offset+w]=left;
                any|=left;
            }
            if (!any) return false;
        }
        return true;
    }

    // Find one completion, keeping every row it certifies. A universal
    // mate stays universal when another port is conditioned. Thus each
    // descent strictly decreases the number of constrained ports. The
    // interaction graph built for this block remains valid on subsets.
    bool Witness(const Domain& rows,const Group& group,Domain& supported) const {
        auto pivot=ports.size();
        std::size_t least=0;
        for (auto i : group) {
            if (HasUniversalMate(rows,i)) continue;
            std::size_t count=0;
            for (auto bits : Mask(rows,i)) count+=std::popcount(bits);
            if (pivot==ports.size() || count<least ||
                (count==least && nodes[i].edges.size()>nodes[pivot].edges.size())) {
                pivot=i;
                least=count;
            }
        }
        if (pivot==ports.size()) {
            // Fix any one remaining row. Universal rows at all other
            // ports extend it to a simultaneous assignment.
            for (auto i : group) for (std::size_t w=0;w<ports[i].Words();++w) {
                const auto index=ports[i].offset+w;
                supported[index]|=rows[index];
            }
            return true;
        }
        const auto choices=Classes(rows,pivot);
        for (const auto& [signature,mask] : choices | std::views::reverse) {
            auto branch=rows;
            if (Condition(branch,pivot,signature,mask) && Witness(branch,group,supported)) return true;
        }
        return false;
    }

    bool Project(Domain& rows,const Group& group) {
        if (!Propagate(rows,group)) return false;
        if (group.size()==2) return true;
        auto blocks=Split(rows,group);
        // Arc consistency is sufficient on a forest.
        if (std::ranges::all_of(blocks,[](const Block& b){return b.ports.size()==2;})) return true;
        if (blocks.size()!=1 || blocks.front().ports.size()!=group.size()) {
            for (auto& block : blocks) {
                if (!Project(rows,block.ports)) return false;
                const auto sent=Mask(rows,block.ports.front());
                block.separator.assign(sent.begin(),sent.end());
            }
            for (auto it=blocks.rbegin();it!=blocks.rend();++it) {
                if (std::ranges::equal(it->separator,Mask(rows,it->ports.front()))) continue;
                if (!Project(rows,it->ports)) return false;
            }
            return true;
        }

        // A universal mate extends *any* assignment of its neighbours.
        // If at most one port lacks one, every live row has a witness:
        // take that row, its arc support at the exceptional port, then
        // universal mates elsewhere. No preference needs to be fixed.
        Group constrained;
        for (auto i : group) if (!HasUniversalMate(rows,i)) constrained.push_back(i);
        if (constrained.size()<=1) return true;

        // A cyclic block needs the projection onto each individual port.
        // Seek a witness only for classes still missing from it. Failed
        // queries exhaust the compatible classes, successful queries
        // certify rows at several ports without enumerating every tuple.
        auto supported=table.Empty();
        for (auto i : group) {
            const auto offset=ports[i].offset;
            if (std::ranges::equal(Mask(supported,i),Mask(rows,i))) continue;
            for (const auto& [signature,mask] : Classes(rows,i)) {
                bool found=false;
                for (std::size_t w=0;w<mask.size();++w) found|=(supported[offset+w]&mask[w])!=0;
                if (!found) {
                    auto branch=rows;
                    found=Condition(branch,i,signature,mask) && Witness(branch,group,supported);
                }
                if (found) for (std::size_t w=0;w<mask.size();++w) supported[offset+w]|=mask[w];
            }
            const auto valid=Mask(supported,i);
            if (std::ranges::none_of(valid,[](Word bits){return bits!=0;})) return false;
            std::ranges::copy(valid,rows.begin()+offset);
        }
        return true;
    }

    template<class Visit>
    void Components(const Domain& rows,Visit visit) const {
        std::vector<bool> seen(ports.size());
        Group group;
        for (std::size_t root=0;root<ports.size();++root) {
            if (seen[root] || ports[root].arcs.empty()) continue;
            seen[root]=true;
            group.assign(1,root);
            for (std::size_t k=0;k<group.size();++k) {
                const auto i=group[k];
                for (const auto& edge : ports[i].arcs) {
                    if (seen[edge.peer] || (exclusiveOnly && !edge.exclusive) || !Interacts(rows,i,edge)) continue;
                    seen[edge.peer]=true;
                    group.push_back(edge.peer);
                }
            }
            if (group.size()>1) visit(group);
        }
    }

    void Run(Domain& rows) {
        auto& previous=table.previous_;
        Projection current;
        current.input=rows;
        current.groups.resize(ports.size());
        Components(rows,[&](const Group& group) {
            const auto root=group.front();
            current.groups[root]=group;
            const auto restore=[&](const Domain& source) {
                for (auto i : group)
                    std::ranges::copy(Mask(source,i),rows.begin()+ports[i].offset);
            };
            // A split or a merge can change the set of supported
            // rows even when this particular port hasn't changed.
            if (!previous.groups.empty() && previous.groups[root]==group &&
                std::ranges::all_of(group,[&](auto i) {
                    return std::ranges::equal(Mask(previous.input,i),Mask(current.input,i));
                })) {
                restore(previous.output);
                return;
            }
            if (!Project(rows,group)) restore(current.input);
        });
        current.output=rows;
        previous=std::move(current);
    }
};

ApproachSupports::Occupancy::Occupancy(const ApproachSupports& table,const Domain& physical)
    : table_(table),free_(physical)
{
    if (!table.hasExclusive_) return;
    // A prefix can remove options but cannot create a new conflict.
    // Build the affected components once per window. Only protect a
    // joint completion that existed before the edit. A pre-existing
    // shortage elsewhere must not veto every local withdrawal.
    Solver(table,true).Components(free_,[&](const Group& group) {
        if (!Fits(group)) return;
        if (groupOf_.empty()) groupOf_.resize(table.ports_.size());
        groups_.push_back(group);
        for (auto i : group) groupOf_[i]=groups_.size();
    });
}

bool ApproachSupports::Occupancy::Fits(const Group& group) const
{
    // Two competing mouths need just one live pair. Avoid allocating
    // a search graph for this common case.
    if (group.size()==2) {
        const auto i=group[0],j=group[1];
        const auto& port=table_.ports_[i];
        const auto& peer=table_.ports_[j];
        const auto& edge=*std::ranges::find(port.arcs,j,&Arc::peer);
        for (std::size_t a=0;a<port.count;++a) if (table_.Has(free_,i,a))
            for (std::size_t w=0;w<peer.Words();++w)
                if (edge.rows[a*peer.Words()+w]&free_[peer.offset+w]) return true;
        return false;
    }
    Solver solver(table_,true);
    auto rows=free_;
    if (!solver.Propagate(rows,group)) return false;
    auto supported=table_.Empty();
    return solver.Witness(rows,group,supported);
}

bool ApproachSupports::Occupancy::Feasible()
{
    if (!feasible_ || groups_.empty()) return feasible_;
    std::size_t last=0;
    for (;checked_<trail_.size();++checked_) {
        const auto id=groupOf_[trail_[checked_].port];
        if (!id || id==last) continue;
        ++checks_;
        if (!Fits(groups_[id-1])) {
            ++blocks_;
            feasible_=false;
            return false;
        }
        last=id;
    }
    return true;
}

void ApproachSupports::Filter(Domain& live) const
{
    if (live==previous_.input) live=previous_.output;
    else Solver(*this).Run(live);
}
}
