#pragma once

#include <cstddef>
#include <numeric>
#include <vector>

namespace NewGenerator
{
class AccessGroups {
public:
    explicit AccessGroups(std::size_t count) : parent_(count) { std::iota(parent_.begin(),parent_.end(),0); }

    bool Connected(int a,int b) { return Root(a)==Root(b); }
    void Join(int a,int b) { parent_[Root(a)]=Root(b); }

    int Root(int id)
    {
        while (parent_[id]!=id) {
            parent_[id]=parent_[parent_[id]];
            id=parent_[id];
        }
        return id;
    }

private:
    std::vector<int> parent_;
};
}
