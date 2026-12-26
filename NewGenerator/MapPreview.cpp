#include "MapFile.h"
#include "MapObjects.h"
#include "BridgeService.h"
#include "ContourSolver.h"

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <set>

namespace NewGenerator
{
namespace
{
using RGB=std::array<int,3>;
struct Style {
    RGB color{};
    Point size{1,1};
    bool engineer=false,rubble=false;
};

std::string Token(std::string s)
{
    const auto begin=s.find_first_not_of(" \t\r");
    if (begin==s.npos) return {};
    s=s.substr(begin,s.find_last_not_of(" \t\r")-begin+1);
    for (auto& c:s) if (c>='a' && c<='z') c+='A'-'a';
    return s;
}

struct RadarArt {
    std::map<std::string,Style> styles;
    std::vector<std::string> names;
    std::map<std::string,RGB> minerals;

    void Read(const std::filesystem::path& path,bool art)
    {
        std::ifstream input(path);
        std::set<std::string> seen;
        std::string section;
        for (std::string line;std::getline(input,line);) {
            const auto text=Token(line.substr(0,line.find(';')));
            if (text.starts_with('[') && text.ends_with(']')) {
                section=text.substr(1,text.size()-2);
                continue;
            }
            const auto split=text.find('=');
            if (split==text.npos) continue;
            const auto key=Token(text.substr(0,split)),value=Token(text.substr(split+1));
            if (value.empty()) continue;
            if (art) {
                int w,h;
                if (key=="FOUNDATION" && sscanf_s(value.c_str(),"%dX%d",&w,&h)==2 && w>0 && h>0)
                    styles[section].size={w,h};
            } else if (section=="OVERLAYTYPES") {
                if (seen.insert(value).second) names.push_back(value);
            } else if (key=="RADARCOLOR" || key=="MINIMAPCOLOR") {
                RGB rgb{};
                if (sscanf_s(value.c_str(),"%d,%d,%d",&rgb[0],&rgb[1],&rgb[2])!=3) continue;
                for (auto& v:rgb) v=std::clamp(v,0,255);
                if (key=="MINIMAPCOLOR") minerals[section]=rgb;
                else styles[section].color=rgb;
            } else if (key=="NEEDSENGINEER" || key=="ISRUBBLE") {
                const bool flag=value[0]=='1' || value[0]=='Y' || value[0]=='T';
                if (key=="NEEDSENGINEER") styles[section].engineer=flag;
                else styles[section].rubble=flag;
            }
        }
    }
};
bool High(int id) { return id==24 || id==25 || id==237 || id==238; }
}

std::vector<std::uint8_t> MapPreview(const MapDomain& ground,std::span<const MapCell> cells,
    std::span<const RepairHut> huts,const MapObjects& objects,const CliffRules& rules,const std::filesystem::path& source)
{
    RadarArt art;
    art.Read(source/"rulesmd.ini",false);
    art.Read(source/"artmd.ini",true);
    std::array<std::optional<RGB>,256> overlays{};
    for (int i=0;i<255 && i<int(art.names.size());++i) {
        const auto& style=art.styles[art.names[i]];
        if (style.rubble || High(i) || i==100 || i==101 || i==231 || i==232) continue;
        const auto ore=i>=102 && i<=121 ? "RIPARIUS" : i>=27 && i<=38 ? "CRUENTUS" :
            i>=127 && i<=146 ? "VINIFERA" : i>=147 && i<=166 ? "ABOREUS" : "";
        overlays[i]=art.minerals.contains(ore) ? art.minerals.at(ore) : style.color;
    }

    // Apply the same layers as MapGenRadar, then sample the editor's LocalSize crop.
    std::vector<std::optional<RGB>> marks(cells.size());
    const auto paint=[&](Point p,RGB color) {
        if (ground.Contains(p)) marks[ground.Index(p)]=color;
    };
    for (int y=0;y<ground.Extent();++y) for (int x=0;x<ground.Extent();++x) {
        const Point p{x,y};
        if (!ground.Contains(p)) continue;
        const auto& c=cells[ground.Index(p)];
        if (!High(c.overlay) || c.overlayData>17) continue;
        for (int offset=-1;offset<=1;++offset)
            paint(p+(c.overlayData<=8 ? Point{0,offset} : Point{offset,0}),{107,109,107});
    }
    for (const auto& [p,name]:objects.terrain)
        paint(p,name.find("TREE")!=name.npos ? RGB{0,194,0} : name.find("TIBTRE")!=name.npos ? RGB{10,10,10} : RGB{69,68,69});
    const auto building=[&](Point p,const std::string& name) {
        const auto& style=art.styles[Token(name)];
        for (int y=0;y<style.size.y && y+p.y<ground.Extent();++y)
            for (int x=0;x<style.size.x && x+p.x<ground.Extent();++x)
                paint(p+Point{x,y},style.engineer ? RGB{215,215,215} : RGB{123,125,123});
    };
    for (const auto& hut:huts) building(hut.at,"CABHUT");
    for (const auto& item:objects.structures) building(item.at,item.name);

    // FA2sp SaveMap, normal lighting (31001). Use the serialized precision.
    const auto light=[&](const char* key) { return std::stof(objects.lighting.at(key)); };
    const std::array channels{light("Red"),light("Green"),light("Blue")};
    const float base=light("Ambient")-light("Ground"),level=light("Level");
    const auto byte=[](float v) { return static_cast<std::uint8_t>(std::clamp(int(v),0,255)); };
    const auto local=ground.LocalSize();
    const int width=local.width*2+1,height=local.height+6;
    std::vector<std::uint8_t> result(width*height*3);
    for (int y=0;y<height;++y) for (int x=0;x<width;++x) {
        const int dx=x+local.left*2-1,row=y+local.top-4;
        if (dx<0 || dx>=2*ground.Width() || row<0 || row>=ground.Height()) continue;
        const int dy=row*2+dx%2,rx=(dx+dy)/2+1;
        const Point p{rx,dy-rx+ground.Width()+1};
        if (!ground.Contains(p)) continue;
        const auto index=ground.Index(p);
        const auto& c=cells[index];
        const int h=c.elevation;
        const auto pixels=rules.Radar(c.tile,c.subTile);
        RGB rgb{};
        for (int k=0;k<3;++k) rgb[k]=pixels[k]*(14-h)/14+pixels[k+3]*h/14;
        if (overlays[c.overlay]) rgb=*overlays[c.overlay];
        if (marks[index]) rgb=*marks[index];
        const float brightness=base+level*h;
        for (int k=0;k<3;++k)
            result[3*(y*width+x)+k]=byte(byte(rgb[k]*brightness)*channels[k]);
    }

    // Invert the pixel walk above. The marker is a square in screen space.
    for (const auto& start:objects.starts) {
        const auto p=start.at;
        const int u=p.x-p.y+ground.Width()-1-(local.left*2-1);
        const int v=(p.x+p.y-ground.Width()-1)/2-(local.top-4);
        for (int y=std::max(0,v-2);y<=std::min(height-1,v+1);++y)
            for (int x=std::max(0,u-2);x<=std::min(width-1,u+1);++x) {
                auto* pixel=result.data()+3*(y*width+x);
                pixel[0]=240;
                pixel[1]=pixel[2]=0;
            }
    }
    return result;
}
}
