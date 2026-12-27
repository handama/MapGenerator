#include "../TerrainRules/CliffRules.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <map>
#include <string>
#include <vector>

using namespace NewGenerator;
namespace fs=std::filesystem;

struct Cell { int tile=0,sub=0,z=0; };
struct Entry {
    std::string type,name;
    std::vector<RampFrame> frames;
    int sockets=0,low=0,high=0,direction=-1,width=0;
    bool back=false;
    const RampShape* ramp=nullptr;
};
const char* Family(BoundaryFamily f) {
    switch(f) {
    case BoundaryFamily::Cliff:return "cliff";
    case BoundaryFamily::Shore:return "shore";
    case BoundaryFamily::WaterCliff:return "water-cliff";
    case BoundaryFamily::Highway:return "highway";
    case BoundaryFamily::Trail:return "trail";
    default:return "unknown";
    }
}
int wmain(int argc,wchar_t** argv) {
    try {
        if(argc!=5) {
            std::wcerr<<L"Usage: SelectionCatalogue theater.ini tiles finished.state output\n";
            return 2;
        }
        const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
        std::ifstream domain{fs::path(argv[3])};
        int w,h,unused;
        if(!(domain>>w>>h>>unused) || w!=100 || h!=90) throw std::runtime_error("invalid reference domain");
        std::vector<Point> coords;
        int x,y;
        std::string line;
        std::getline(domain,line);
        while(std::getline(domain,line)) {
            std::istringstream row(line);
            if(!(row>>x>>y)) throw std::runtime_error("invalid domain row");
            coords.push_back({x,y});
        }
        std::vector<Entry> entries;
        auto ramp=[&](const RampShape& s,std::string type,int d,int width) {
            Entry e{type,type+"-d"+std::to_string(d)+"-w"+std::to_string(width)};
            if(s.passage) e.name+="-tile"+std::to_string(s.passage->tile);
            e.frames=s.frames; e.sockets=2+(s.passage?int(s.passage->ports.size()):0);
            e.high=4; e.direction=d; e.width=width; e.ramp=&s;
            entries.push_back(std::move(e));
        };
        for(int d=0;d<4;++d)
            for(const auto& s:rules.Ramps(d)) ramp(s,"cliff-ramp",d,s.lanes);
        for(const auto& s:rules.PathRamps()) {
            const auto& p=*s.passage;
            ramp(s,std::string(Family(p.ports.front().family))+"-ramp",p.ports.front().seam.facing,s.lanes);
        }
        for(const auto& s:rules.PathFixtures()) {
            if(s.frames.empty() || !s.componentTiles.empty() || (!s.IsStop() && s.ports.size()<3)) continue;
            std::string families;
            for(const auto& p:s.ports) {
                if(!families.empty()) families+="-";
                families+=Family(p.family);
            }
            Entry e{s.IsStop()?"path-stop":"path-junction",families+"-tile"+std::to_string(s.tile)};
            for(const auto& f:s.frames) e.frames.push_back({f.offset,s.tile,f.subTile,f.elevation,f.slope,false,f.terrain});
            e.sockets=int(s.ports.size());
            for(const auto& p:s.ports) e.high=std::max(e.high,p.elevation);
            entries.push_back(std::move(e));
        }
        for(const auto& s:rules.WaterBridges()) {
            Entry e{"water-bridge","tile"+std::to_string(s.tile)};
            for(const auto& f:s.frames) e.frames.push_back({f.offset,s.tile,f.subTile,f.elevation,f.slope,false,f.terrain});
            e.sockets=4; entries.push_back(std::move(e));
        }
        auto junction=[&](const JunctionShape& s,std::string type) {
            Entry e{type,"d"+std::to_string(s.direction)+"-w"+std::to_string(s.width)+"-n"+std::to_string(entries.size())};
            e.frames=s.frames; e.sockets=int(s.sockets.size()); e.direction=s.direction; e.width=s.width;
            for(const auto& f:s.frames) e.high=std::max(e.high,int(f.elevation));
            e.back=type=="transition" && !s.frames.empty() &&
                std::ranges::all_of(s.frames,[](const auto& f){return f.elevation==4;});
            entries.push_back(std::move(e));
        };
        for(const auto& s:rules.Waterfalls()) junction(s,"waterfall");
        for(const auto& s:rules.Transitions()) junction(s,"transition");
        // A bare rear transition is indistinguishable from a dry wall.
        // Attach one native straight bank to each front/back and both
        // hands. The free bank end must become the third exposed arm.
        for(const auto& s:rules.Transitions()) {
            const auto& side=*std::ranges::find(s.sockets,BoundaryFamily::Shore,&JunctionSocket::family);
            const auto mate=Across(side.port);
            std::vector<RampFrame> bank;
            for(std::size_t i=0;i<rules.ShapeCount();++i) {
                const auto& arc=rules.Shape(i);
                if(arc.family!=BoundaryFamily::Shore || arc.lateralOffset || arc.anchorPreference ||
                   arc.ports[0].facing!=(arc.ports[1].facing^2) || arc.ports[0].side!=arc.ports[1].side ||
                   arc.tileVariants.empty()) continue;
                for(const auto& port:arc.ports) if(port.facing==mate.facing && port.side==mate.side) {
                    const auto off=mate.cell-port.cell;
                    if(std::ranges::any_of(arc.frames,[&](const auto& f) {
                        return std::ranges::find(s.frames,f.offset+off,&RampFrame::offset)!=s.frames.end();
                    })) continue;
                    if(bank.size()>=arc.frames.size()) continue;
                    bank.clear();
                    for(const auto& f:arc.frames)
                        bank.push_back({f.offset+off,arc.tileVariants.front(),f.subTile,f.elevation,f.slope,false,f.terrain});
                }
            }
            if(bank.empty()) throw std::runtime_error("missing bank for native transition");
            junction(s,"bank-transition");
            auto& e=entries.back();
            e.frames.insert(e.frames.end(),bank.begin(),bank.end());
        }
        const auto support=[&](std::span<const RampFrame> frames,std::string group) {
            if(frames.empty()) return;
            Entry entry{group,"tile"+std::to_string(frames.front().tile)};
            entry.frames.assign(frames.begin(),frames.end());
            for(const auto& f:entry.frames) entry.high=std::max(entry.high,int(f.elevation));
            entries.push_back(std::move(entry));
        };
        for(const auto& head:rules.BridgeHeads()) support(head.frames,head.paved ? "paved-head" : "wood-head");
        for(bool x:{false,true}) {
            support(rules.BridgePier(x),"pier");
            for(int k:{0,1}) support(rules.WreckPier(x,k),"broken-pier");
        }
        // Append new images so historical frozen fixture ids stay stable.
        for(const auto& cap:rules.LowTransitions()) junction(cap,"low-transition");
        for(const auto& image:rules.SupportImages()) support(image,"pier-image");
        const fs::path out=argv[4];
        fs::create_directories(out);
        std::ofstream table(out/"catalogue.tsv");
        table<<"directory\ttype\tname\tinterfaces\tlow\thigh\tdirection\twidth\tback_shore_evidence\n";
        int index=0;
        for(const auto& e:entries) {
            const std::string id=e.type+"-"+std::to_string(++index);
            const auto dir=out/id;
            fs::create_directories(dir);
            std::map<Point,Cell> frames;
            int minx=0,maxx=0,miny=0,maxy=0;
            bool first=true;
            for(const auto& f:e.frames) {
                if(first) { minx=maxx=f.offset.x; miny=maxy=f.offset.y; first=false; }
                minx=std::min(minx,f.offset.x); maxx=std::max(maxx,f.offset.x);
                miny=std::min(miny,f.offset.y); maxy=std::max(maxy,f.offset.y);
            }
            if(first) throw std::runtime_error("empty native image");
            const Point shift{92-(minx+maxx)/2,92-(miny+maxy)/2};
            if(e.ramp) {
                // Empty cells inside a grade footprint still carry the local
                // height. Native frames below take precedence over this fill.
                const auto lo=e.ramp->lowerLanding, hi=e.ramp->upperLanding;
                const auto axis=hi-lo;
                const int denom=axis.x*axis.x+axis.y*axis.y;
                for(int yy=miny;yy<=maxy;++yy) for(int xx=minx;xx<=maxx;++xx) {
                    const int num=(xx-lo.x)*axis.x+(yy-lo.y)*axis.y;
                    const int z=denom ? std::clamp((4*num+denom/2)/denom,0,4) : 0;
                    frames[{xx+shift.x,yy+shift.y}]={0,0,z};
                }
            }
            for(const auto& f:e.frames)
                frames[f.offset+shift]={f.tile,f.subTile,f.elevation};
            if(!e.sockets) {
                std::ofstream reference(dir/"expected.tsv");
                reference<<"x\ty\ttile\tsub\tlevel\n";
                for(const auto& [p,c]:frames)
                    reference<<p.x<<"\t"<<p.y<<"\t"<<c.tile<<"\t"<<c.sub<<"\t"<<c.z<<"\n";
            }
            std::ofstream selection(dir/"selection.tsv");
            selection<<"FA2SP_SELECTION 1 "<<w<<" "<<h<<" "<<coords.size()<<"\n";
            for(auto p:coords) {
                const auto it=frames.find(p);
                const bool missing=!e.sockets && it!=frames.end() && it!=frames.begin();
                const Cell c=it==frames.end() || missing ? Cell{} : it->second;
                const bool edit=e.sockets ? p.x>=59 && p.x<=125 && p.y>=59 && p.y<=125 : missing;
                selection<<p.x<<" "<<p.y<<" "<<c.tile<<" "<<c.sub<<" "<<c.z
                    <<" -1 0 "<<int(edit)<<" 0\n";
            }
            table<<id<<"\t"<<e.type<<"\t"<<e.name<<"\t"<<e.sockets<<"\t"<<e.low<<"\t"<<e.high
                <<"\t"<<e.direction<<"\t"<<e.width<<"\t"<<int(e.back)<<"\n";
        }
        if(!table) throw std::runtime_error("cannot write catalogue");
        std::cout<<"Generated "<<entries.size()<<" selections\n";
    } catch(const std::exception& e) { std::cerr<<e.what()<<"\n"; return 1; }
}
