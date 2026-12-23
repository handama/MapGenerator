#pragma once
#include <cstdint>
#include <string_view>
#include <initializer_list>

namespace NewGenerator
{
// engine.js randomStream: unsigned 32-bit overflow is part of the seed format.
struct StudioRandom {
    std::uint32_t state;
    StudioRandom(std::uint32_t seed,std::string_view label):state(seed) {
        for (char ch:label) state=(state^std::uint32_t(ch))*16777619u;
    }
    double operator()() {
        state=state*1664525u+1013904223u;
        return state/4294967296.;
    }
    int choose(std::initializer_list<int> values) {
        return values.begin()[int((*this)()*values.size())];
    }
    int kind() {return choose({0,-1,-2,-3,2,2,2,2,3,4,0,2});}
};
}
