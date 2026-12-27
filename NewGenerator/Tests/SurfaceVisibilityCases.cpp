#include "TerrainRules/OrdinarySurface.cpp"

#include <iostream>

using namespace NewGenerator;

namespace {
struct Profile {
    MapDomain map{40,40};
    std::vector<MapCell> initial=std::vector<MapCell>(map.Extent()*map.Extent());
    std::vector<int> walk=std::vector<int>(initial.size(),MapDomain::Outside);
    Sheet sheet{map};
    Elevations graph;
    std::vector<int> z;

    void Tile(Point at,int datum,int level,int corner,bool fixed=false) {
        const auto i=map.Index(at);
        initial[i].elevation=std::uint8_t(datum);
        walk[i]=datum;
        if (fixed) return;
        sheet.index[i]=int(sheet.cells.size());
        auto& c=sheet.cells.emplace_back(Cell{at,datum,-1,0});
        for (int k=0;k<4;++k) {
            c.nodes[k]=graph.Add(at+Corner[k]);
            z.push_back(level+int(corner>=0 && corner!=k));
        }
        for (int k=0;k<4;++k) graph.Adjacent(c.nodes[k],c.nodes[(k+1)%4]);
    }

    int Base(Point p) const {
        const auto id=sheet.At(p);
        if (id<0) return int(initial[map.Index(p)].elevation);
        const auto& corners=sheet.cells[id].nodes;
        return z[std::ranges::min(corners,{},[&](int k){return z[k];})];
    }

    void Apply(const CliffRules& rules) {
        sheet.PreserveVisibility(graph,z,rules,initial,walk);
        for (const auto& c:sheet.cells) {
            std::array<int,4> heights{};
            for (int k=0;k<4;++k) heights[k]=z[c.nodes[k]];
            if (TreadPattern(heights,Base(c.at))<0) throw std::runtime_error("invalid slope pattern");
        }
    }
};
}

int wmain(int argc,wchar_t** argv) {
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    const Point p{40,40};
    int limited=0,kept=0,chain=0;
    // The deck and neighboring shelf have independent corner variables.
    // Only the game's six offsets cast shadows, including from a raised flat.
    for (Point d : std::array<Point,10>{{{0,-1},{-1,0},{2,2},{1,1},{-1,1},{1,-1},{2,1},{0,1},{1,0},{-2,-2}}})
        for (int low=2;low<=4;++low) for (int high=5;high<=7;++high)
        for (int kind=0;kind<4;++kind) for (int k=0;k<4;++k) {
            Profile test;
            test.Tile(p,kind ? low : 4,low,k,kind!=0);
            const auto q=p+d;
            test.Tile(q,4,high,(k+1)%4);
            if (kind==2) test.initial[test.map.Index(p)].tile=rules.BackAccessTile();
            if (kind==3) test.walk[test.map.Index(p)]=MapDomain::Outside;
            const auto old=test.z;
            test.Apply(rules);
            const bool hit=kind<2 && high-low>=4 &&
                (d==Point{0,-1} || d==Point{-1,0} || d==Point{2,2} || d==Point{1,1} ||
                 d==Point{-1,1} || d==Point{1,-1});
            if (test.Base(p)!=low || test.Base(q)!=(hit ? low+3 : high) || (!hit && old!=test.z))
                throw std::runtime_error("slope visibility disagrees with direct height samples");
            if (hit) ++limited; else ++kept;
        }
    // The second pair is safe until the middle tile becomes lower. Insert
    // both orders and vary which vertex is the base of each tread.
    for (bool reverse:{false,true}) for (int a=-1;a<4;++a) for (int b=-1;b<4;++b) {
        Profile test;
        const Point mid=p+Point{2,2},top=mid+Point{2,2};
        test.Tile(p,0,0,0,true);
        if (reverse) test.Tile(top,5,7,b);
        test.Tile(mid,2,4,a);
        if (!reverse) test.Tile(top,5,7,b);
        test.Apply(rules);
        if (test.Base(mid)!=3 || test.Base(top)!=6) throw std::runtime_error("missed indirect occlusion");
        ++chain;
    }
    std::cout<<"rise limits "<<limited<<" unchanged "<<kept<<" chained "<<chain<<" passed\n";
    return 0;
}
