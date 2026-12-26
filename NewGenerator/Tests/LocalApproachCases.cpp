// Exercise exactly the same push, take, check and rewind operations as
// TerrainCurve::SelectTiles. The independent enumerator lives in Python.
#include "ApproachSupports.h"
#include <iostream>

using namespace NewGenerator;

struct Seat {
    std::size_t contour;
    std::vector<std::vector<int>> footprints;
};

int main() {
    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);
    std::size_t count,steps;
    while (std::cin>>count>>steps) {
        std::vector<Seat> seats(count);
        for (auto& seat:seats) {
            std::size_t alternatives;
            if (!(std::cin>>seat.contour>>alternatives)) return 2;
            seat.footprints.resize(alternatives);
            for (auto& cells:seat.footprints) {
                std::size_t n;
                if (!(std::cin>>n)) return 2;
                cells.resize(n);
                for (auto& cell:cells) if (!(std::cin>>cell)) return 2;
            }
        }
        const std::span<const Seat> ports(seats);
        ApproachSupports table(ports,&Seat::contour);
        table.IndexCells(ports,[](int i){return i;});
        auto rows=table.Empty();
        for (std::size_t i=0;i<count;++i)
            for (std::size_t j=0;j<seats[i].footprints.size();++j) table.Enable(rows,i,j);
        ApproachSupports::Occupancy temporary(table,rows);
        std::cout<<temporary.Feasible();
        for (std::size_t k=0;k<steps;++k) {
            std::size_t n;
            if (!(std::cin>>n)) return 2;
            temporary.Push();
            for (std::size_t j=0;j<n;++j) {
                int cell;
                if (!(std::cin>>cell)) return 2;
                temporary.Take(cell);
            }
            std::cout<<temporary.Feasible();
        }
        for (std::size_t k=0;k<steps;++k) {
            temporary.Pop();
            std::cout<<temporary.Feasible();
        }
        std::cout<<'\n';
    }
    return std::cin.eof() ? 0 : 2;
}
