#include "ContourSolver.h"
#include "GroundBridge.h"

#include <algorithm>
#include <fstream>
#include <iostream>

using namespace NewGenerator;

int wmain(int argc,wchar_t** argv)
try {
    if (argc!=4) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,false,{false,true});
    std::ifstream in(argv[3]);
    int width,height,base;
    if (!(in>>width>>height>>base)) return 2;
    const MapDomain domain(width,height);
    std::vector<MapCell> cells(domain.Extent()*domain.Extent());
    int x,y,tile,sub,z,slope,locked,mark,overlay,frame;
    while (in>>x>>y>>tile>>sub>>z>>slope>>locked>>mark>>overlay>>frame) {
        if (!domain.Contains({x,y})) continue;
        cells[domain.Index({x,y})]={tile,std::uint8_t(sub),std::uint8_t(z),0,std::uint8_t(overlay),std::uint8_t(frame)};
    }
    // This sparse hand-authored fixture illustrates sockets. Its low
    // middle rows reuse intact variants instead of cycling by coordinate.
    // Retain the independent low-end pairing; decode the raised layer from
    // its complete head TMPs and centerline without changing the fixture.
    auto raised=cells;
    for (auto& cell : raised) if (MapGenBridgeTiles::Low(cell.overlay)) cell.overlay=255;
    auto spans=ReadBridgeSpans(domain,rules,raised);
    for (int b=0; b<domain.Extent(); ++b) for (int a=0; a<domain.Extent(); ++a) {
        const Point start{a,b};
        if (!domain.Contains(start)) continue;
        const auto& center=cells[domain.Index(start)];
        const int id=MapGenBridgeTiles::LowEnd(center.overlay);
        if ((id!=94 && id!=96) || center.overlayData!=1) continue;
        const bool alongX=MapGenBridgeTiles::LowAlongX(center.overlay);
        const auto step=Direction[alongX ? 1 : 2];
        auto last=start+step;
        while (domain.Contains(last) && MapGenBridgeTiles::IntactLowDeck(cells[domain.Index(last)].overlay,alongX,false))
            last=last+step;
        if (!domain.Contains(last) || MapGenBridgeTiles::LowEnd(cells[domain.Index(last)].overlay)!=(alongX ? 92 : 98))
            throw std::runtime_error("incomplete reference");
        spans.push_back({start,last,center.elevation,false});
    }
    std::array<int,2> seen{};
    std::array<std::set<std::pair<int,int>>,2> ports;
    int longest=0;
    for (const auto& span : spans) {
        if (span.paved) throw std::runtime_error("unexpected material");
        if (span.elevated && span.DeckPast()-span.DeckFirst()==MapGenWoodBridges::MaxOverlayCells) ++longest;
        for (int row : {0,span.Length()}) {
            const auto bank=span.Landing(row);
            CheckLanding(bank,domain,rules,cells);
            for (int lane=0; lane<2; ++lane) {
                const auto target=bank.RoadPort(lane);
                const Point p{target.x,target.y};
                const auto& cell=cells[domain.Index(p)];
                const auto* shape=rules.DecodeShape(cell.tile);
                if (!shape || shape->family!=BoundaryFamily::Trail) continue;
                const auto f=std::ranges::find(shape->frames,cell.subTile,&CliffFrame::subTile);
                if (f==shape->frames.end()) throw std::runtime_error("invalid reference frame");
                for (auto relative : shape->ports) {
                    auto socket=At(relative,p-f->offset);
                    if (socket.cell!=p || !span.Accepts(row,socket,cell.elevation)) continue;
                    if (span.Accepts(row,socket,cell.elevation+1)) throw std::runtime_error("wrong height");
                    socket.facing^=2;
                    if (span.Accepts(row,socket,cell.elevation)) throw std::runtime_error("wrong heading");
                    const auto [u,v]=bank.ApronCell(lane ? -1 : 1);
                    auto& third=cells[domain.Index({u,v})];
                    const auto original=third;
                    third=cells[domain.Index(span.At(row))];
                    third.overlay=255;
                    third.overlayData=0;
                    bool rejected=false;
                    try { CheckLanding(bank,domain,rules,cells); }
                    catch (const std::runtime_error&) { rejected=true; }
                    third=original;
                    if (!rejected) throw std::runtime_error("third cell accepted a shore");
                    ports[span.elevated].emplace(bank.dir,lane);
                    ++seen[span.elevated];
                }
            }
        }
    }
    if (seen[0]!=8 || ports[0].size()!=8) throw std::runtime_error("missing low bridge contact");
    if (seen[1]!=8 || ports[1].size()!=8 || longest!=2) throw std::runtime_error("missing elevated contact");
    std::cout<<"PASS 8 elevated contacts, 8 wrong heights, 8 wrong directions, 8 blocked third cells, two 29-cell spans\n";
    std::cout<<"PASS 8 ground contacts, 8 wrong heights, 8 wrong directions, 8 blocked third cells\n";
    return 0;
} catch (const std::exception& error) {
    std::cerr<<error.what()<<'\n';
    return 1;
}
