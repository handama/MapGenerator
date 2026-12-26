#include "ApproachSupports.h"

#include <iostream>
#include <stdexcept>
#include <utility>

// A narrow approach at the far end of a wall must not move it
// ahead of the arm it surrounds at its near end.
void VerifyOrder()
{
    using Order=std::vector<std::size_t>;
    Order initial{0,1,2,3,4,5,6};
    do {
        auto actual=initial;
        NewGenerator::ApproachOrder chain(initial.size());
        chain.Between(1,3,4);
        chain.Between(3,0,2);
        chain.Between(2,5,6);
        chain.Between(3,2,0); // same observation on a second cross section
        chain.Between(6,1,1); // one wall only
        chain.Apply(actual);
        const auto earlier=[&](int a,int b) {
            return std::ranges::find(actual,a)<std::ranges::find(actual,b);
        };
        if (!std::ranges::is_permutation(initial,actual) ||
            !earlier(1,3) || !earlier(1,4) || !earlier(3,0) || !earlier(3,2) ||
            !earlier(2,5) || !earlier(2,6)) throw std::runtime_error("lost approach precedence");
        auto again=actual;
        chain.Apply(again);
        if (again!=actual) throw std::runtime_error("unstable approach order");

        NewGenerator::ApproachOrder cycle(initial.size());
        cycle.Between(1,3,4);
        cycle.Between(3,1,5);
        cycle.Between(0,1,6);
        actual=initial;
        cycle.Apply(actual);
        if (!std::ranges::is_permutation(initial,actual) ||
            earlier(1,3)!=(std::ranges::find(initial,1)<std::ranges::find(initial,3)) ||
            !earlier(0,1) || !earlier(0,3) || !earlier(0,6) || !earlier(1,5) || !earlier(3,4))
            throw std::runtime_error("priority cycle leaked into independent approaches");
    } while (std::ranges::next_permutation(initial).found);

    Order actual{0,1,2,3,4,5};
    NewGenerator::ApproachOrder exchange(actual.size());
    exchange.Compete(0,2);
    exchange.Compete(2,3);
    exchange.Compete(0,4);
    exchange.Between(1,4,5);
    Order counts{9,7,3,2,1,0};
    const auto live=[&](auto id){return counts[id];};
    exchange.Advance(actual,live);
    if (actual!=Order{3,0,1,2,4,5}) throw std::runtime_error("lost constrained arm or overtook a mandatory predecessor");
    counts[0]=1;
    exchange.Advance(std::span(actual).subspan(1),live);
    if (actual[1]!=0) throw std::runtime_error("ignored updated physical options");
}

// Read only the port footprint declarations and active rows captured
// before filtering. No map generation, tile selection or global occupancy.
int main()
{
    VerifyOrder();
    struct Port { std::vector<std::vector<int>> footprints; };
    std::size_t count;
    while (std::cin >> count) {
        std::vector<Port> ports(count);
        std::vector<std::pair<std::size_t,std::size_t>> enabled;
        for (std::size_t i=0;i<count;++i) {
            auto& options=ports[i].footprints;
            std::size_t rows;
            if (!(std::cin >> rows)) return 1;
            options.resize(rows);
            for (std::size_t j=0;j<rows;++j) {
                bool live;
                std::size_t cells;
                if (!(std::cin >> live >> cells)) return 1;
                if (live) enabled.emplace_back(i,j);
                options[j].resize(cells);
                for (auto& cell : options[j]) if (!(std::cin >> cell)) return 1;
            }
        }
        const NewGenerator::ApproachSupports table{std::span<const Port>(ports)};
        auto domain=table.Empty();
        for (auto [i,j] : enabled) table.Enable(domain,i,j);
        table.Filter(domain);
        for (auto word : domain) std::cout << std::hex << word << ' ';
        std::cout << '\n';
    }
    return std::cin.eof() ? 0 : 1;
}
