#pragma once

#include <algorithm>
#include <cstddef>
#include <map>
#include <span>
#include <utility>
#include <numeric>
#include <vector>

namespace NewGenerator
{
inline int ComponentRoot(std::vector<int>& parent,int id)
{
    while (parent[id]!=id) {
        parent[id]=parent[parent[id]];
        id=parent[id];
    }
    return id;
}

class AccessGroups {
public:
    explicit AccessGroups(std::size_t count) : parent_(count) { std::iota(parent_.begin(),parent_.end(),0); }

    bool Connected(int a,int b) { return Root(a)==Root(b); }
    void Join(int a,int b) { parent_[Root(a)]=Root(b); }

    int Root(int id) { return ComponentRoot(parent_,id); }

private:
    std::vector<int> parent_;
};

// Contract all unconstrained links. With at most one further link from a
// shared pool, only requests between the SAME two components can share
// that link. Ignoring shape conflicts gives a lower bound on missing
// requests, even for duplicate requests and non-tree graphs.
class SingleConnectorBound {
public:
    using Link=std::pair<int,int>;

    SingleConnectorBound(AccessGroups ordinary,std::span<const Link> choices)
        : ordinary_(std::move(ordinary))
    {
        for (auto [a,b] : choices) {
            const auto cut=Cut(a,b);
            if (cut.first!=cut.second) coverage_.try_emplace(cut,0);
        }
    }

    void Require(int a,int b)
    {
        const auto cut=Cut(a,b);
        if (cut.first==cut.second) return;
        ++needed_;
        if (const auto it=coverage_.find(cut); it!=coverage_.end()) {
            if (!it->second) ++competingCuts_;
            mostCovered_=(std::max)(mostCovered_,++it->second);
        }
    }

    std::size_t MinimumMissing() const { return needed_-mostCovered_; }

    bool Possible(int a,int b)
    {
        const auto cut=Cut(a,b);
        return cut.first==cut.second || coverage_.contains(cut);
    }

    // Query only after registering all demands. Each contested group
    // needs a normal alternative until just one use of the pool remains.
    bool NeedsAlternative(int a,int b)
    {
        const auto cut=Cut(a,b);
        return cut.first!=cut.second && (competingCuts_>1 || !coverage_.contains(cut));
    }

private:
    Link Cut(int a,int b)
    {
        const int x=ordinary_.Root(a),y=ordinary_.Root(b);
        return (std::minmax)(x,y);
    }
    AccessGroups ordinary_;
    std::map<Link,std::size_t> coverage_;
    std::size_t needed_=0,mostCovered_=0,competingCuts_=0;
};
}
