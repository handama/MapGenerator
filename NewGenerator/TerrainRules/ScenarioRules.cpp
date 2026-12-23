#include "ScenarioRules.h"
#include "../MapObjects.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <fstream>
#include <set>

namespace NewGenerator
{
// A neutral island cannot be reached on the land graph. For these
// objectives only, measure proximity to the physical foundation centre.
IslandInterest IslandContenders(std::span<const StartPlot> starts,const TechType& type,Point at,const MapDomain& map)
{
    if (starts.empty()) return {};
    const double x=at.x+(type.width-1)*.5,y=at.y+(type.height-1)*.5;
    std::array<double,MapGenControls::MaximumPlayers> distances;
    IslandInterest result{0,std::numeric_limits<double>::max()};
    for (std::size_t a=0;a<starts.size();++a) {
        const auto p=starts[a].at;
        distances[a]=std::hypot(x-p.x,y-p.y);
        result.nearest=std::min(result.nearest,distances[a]);
    }
    // A fixed objective belongs to everyone, including the more distant
    // members of each team. Still price its full distance spread.
    const bool shared=map.symmetry.Enabled() &&
        SharedAxis(type.CentralOffset2(at,map.Width()+map.Height()),map.symmetry.transform);
    const double tolerance=std::min(8.,.30*result.nearest);
    for (std::size_t a=0;a<starts.size();++a) {
        const double difference=distances[a]-result.nearest;
        if (!shared && difference>tolerance) continue;
        result.players|=1u<<a;
        result.spread=std::max(result.spread,difference);
    }
    return result;
}

namespace
{
std::string Trim(std::string text)
{
    const auto first=text.find_first_not_of(" \t\r");
    return first==text.npos ? "" : text.substr(first,text.find_last_not_of(" \t\r")-first+1);
}

std::string Clean(std::string text)
{
    const auto first=text.find_first_not_of(" \t\r");
    if (first==text.npos) return {};
    text=text.substr(first,text.find_last_not_of(" \t\r")-first+1);
    for (char& ch : text) if (ch>='a' && ch<='z') ch-=32;
    return text;
}

bool ReadSection(const std::filesystem::path& path,const char* section,const auto& visit)
{
    std::ifstream file(path);
    if (!file) return false;
    bool active=false;
    for (std::string line;std::getline(file,line);) {
        const auto text=Clean(line.substr(0,line.find(';')));
        if (text.starts_with("[")) { active=text==section; continue; }
        const auto split=text.find('=');
        if (active && split!=text.npos) visit(Clean(text.substr(0,split)),Clean(text.substr(split+1)));
    }
    return true;
}
}

void PlayOptions::ReadEnvironment(const std::filesystem::path& source)
{
    // Multiplayer structures refer to the owner by country name. Register
    // all houses in engine order so the editor can resolve that name too.
    std::ifstream rules(source/"rulesmd.ini");
    std::map<std::string,std::string> colors;
    std::string group;
    for (std::string line;std::getline(rules,line);) {
        const auto text=Trim(line.substr(0,line.find(';')));
        if (text.starts_with("[") && text.ends_with("]")) { group=Clean(text.substr(1,text.size()-2)); continue; }
        const auto split=text.find('=');
        if (split==text.npos) continue;
        const auto key=Clean(text.substr(0,split)),value=Trim(text.substr(split+1));
        if (key=="COLOR") colors[group]=value;
        if (group=="COUNTRIES") {
            int index=-1;
            const auto parsed=std::from_chars(key.data(),key.data()+key.size(),index);
            if (parsed.ec==std::errc{} && index>=0 && value.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_")==value.npos)
                houses[index]={value,"Grey"};
        }
    }
    if (houses.empty()) houses[12]={"Neutral","Grey"};
    for (auto& [index,house] : houses)
        if (const auto it=colors.find(Clean(house.first)); it!=colors.end()) house.second=it->second;
    int low=900,high=1050;
    ReadSection(source/"rmgmd.ini","[GENERAL]",[&](const std::string& key,const std::string& text) {
        int n=0;
        const auto end=text.data()+text.size();
        const auto value=std::from_chars(text.data(),end,n);
        if (value.ec!=std::errc{} || value.ptr!=end || n<0 || n>65535) return;
        if (key=="RMGMINIMUMTIBERIUM") low=n;
        if (key=="RMGMAXIMUMTIBERIUM") high=n;
        if (key=="MAXTREES") treeBudget=n;
    });
    if (orePreset>=0) ore=low+(high-low)*orePreset/5;
    std::set<std::string> seen;
    rocks.clear();
    // Overlay indices follow the order of unique registered names.
    // The decimal INI keys skip several entries on the shipped theater.
    if (!ReadSection(source/"rulesmd.ini","[OVERLAYTYPES]",[&](const auto&,const std::string& type) {
        if (!seen.insert(type).second || seen.size()>255) return;
        if (type.size()==7 && (type.starts_with("TROCK0") || type.starts_with("SROCK0")) &&
            type.back()>='1' && type.back()<='5') rocks.push_back(int(seen.size()-1));
    })) {
        for (int overlay=168;overlay<=177;++overlay) rocks.push_back(overlay);
    }
}
}
