#include "ScenarioFile.h"

#include <charconv>
#include <ostream>
#include <stdexcept>

namespace NewGenerator
{
namespace
{
Point Preview(Point p) { return {(p.y-p.x+512)/2,(p.x+p.y+1)/2}; }
int Packed(Point p) { return p.x+1000*p.y; }
std::string Pair(Point p) { return std::to_string(p.x)+","+std::to_string(p.y); }

std::map<std::string,std::string> Header(const MapDomain& domain,std::span<const MapCell> cells,
    const std::vector<StartPlot>& starts)
{
    Point lo{512,512},hi{};
    const auto local=domain.LocalSize();
    for (int y=0;y<domain.Extent();++y) for (int x=0;x<domain.Extent();++x) {
        const Point p{x,y};
        const int height=domain.Contains(p) ? cells[domain.Index(p)].subTile : 0;
        if (!local.Contains(domain.Width(),{y,x},height)) continue;
        const auto pixel=Preview(p);
        lo.x=std::min(lo.x,pixel.x); lo.y=std::min(lo.y,pixel.y);
        hi.x=std::max(hi.x,pixel.x); hi.y=std::max(hi.y,pixel.y);
    }
    std::map<std::string,std::string> result{
        {"NumberStartingPoints",std::to_string(starts.size())},
        {"Width",std::to_string(hi.x-lo.x)},{"Height",std::to_string(hi.y-lo.y)},
        {"StartX",std::to_string(lo.x)},{"StartY",std::to_string(lo.y)}};
    for (std::size_t i=0;i<MapGenControls::MaximumPlayers;++i)
        result["Waypoint"+std::to_string(i+1)]=i<starts.size() ? Pair(Preview(starts[i].at)) : "0,0";
    return result;
}

int Natural(std::string_view value)
{
    int result=0;
    const auto last=value.data()+value.size();
    const auto parsed=std::from_chars(value.data(),last,result);
    if (parsed.ec!=std::errc{} || parsed.ptr!=last || result<0)
        throw std::runtime_error("invalid nonnegative YRM integer "+std::string(value));
    return result;
}

std::vector<int> Fields(std::string_view data)
{
    std::vector<int> result;
    for (;;) {
        const auto end=data.find(',');
        result.push_back(Natural(data.substr(0,end)));
        if (end==data.npos) return result;
        data.remove_prefix(end+1);
    }
}
}

void WriteHeader(std::ostream& out,const MapDomain& domain,std::span<const MapCell> cells,const MapObjects& objects)
{
    const auto header=Header(domain,cells,objects.starts);
    out<<"[Header]\n";
    for (const auto key : {"Width","Height","StartX","StartY","Waypoint1","Waypoint2","Waypoint3","Waypoint4",
                           "Waypoint5","Waypoint6","Waypoint7","Waypoint8","NumberStartingPoints"})
        out<<key<<'='<<header.at(key)<<'\n';
    out<<'\n';
}

void WritePlayers(std::ostream& out,const MapObjects& objects)
{
    out<<"[Houses]\n";
    for (const auto& [index,house] : objects.houses) out<<index<<'='<<house.first<<'\n';
    for (const auto& [index,house] : objects.houses)
        out<<"\n["<<house.first<<"]\nIQ=0\nEdge=North\nColor="<<house.second
            <<"\nAllies="<<house.first<<"\nCountry="<<house.first
            <<"\nCredits=0\nNodeCount=0\nTechLevel=1\nPercentBuilt=0\nPlayerControl=no\n";
    const auto& starts=objects.starts;
    if (!starts.empty()) {
        out<<"\n[Waypoints]\n";
        for (std::size_t i=0;i<starts.size();++i) out<<i<<'='<<Packed(starts[i].at)<<'\n';
        out<<"\n[MapGeneratorPlayerRegions]\n";
        int record=0;
        for (std::size_t i=0;i<starts.size();++i) {
            const auto& base=starts[i];
            out<<"Start"<<i<<'='<<Pair(base.at)<<','<<base.team<<'\n';
            for (std::size_t a=0,b;a<base.ground.size();a=b) {
                const auto p=base.ground[a];
                b=a+1;
                while (b<base.ground.size() && base.ground[b]==Point{p.x,p.y+int(b-a)}) ++b;
                out<<record++<<'='<<i<<','<<Pair(p)<<','<<(b-a)<<'\n';
            }
        }
    }
    if (!objects.terrain.empty()) {
        out<<"\n[Terrain]\n";
        for (const auto& [at,name] : objects.terrain) out<<Packed(at)<<'='<<name<<'\n';
    }
    out<<'\n';
}

bool ScenarioReader::Read(std::string_view section,const std::string& line)
{
    if (section.size()>2 && line.starts_with("Color=")) {
        if (!colors.emplace(section.substr(1,section.size()-2),line.substr(6)).second) throw std::runtime_error("duplicate house color");
        return true;
    }
    if (section!="[Houses]" && section!="[Lighting]" && section!="[Basic]" && section!="[Header]" && section!="[Terrain]" &&
        section!="[Waypoints]" && section!="[MapGeneratorPlayerRegions]") return false;
    if (section=="[Basic]" && (line=="NextScenario=" || line=="AltNextScenario=")) return true;
    const auto split=line.find('=');
    if (split==0 || split==line.npos || split+1==line.size()) throw std::runtime_error("invalid scenario record "+line);
    const auto field=line.substr(0,split),value=line.substr(split+1);
    bool unique=true;
    if (section=="[Basic]") {
        if (field=="GameMode") {
            if (value!="standard" && value!="standard, navalwar") throw std::runtime_error("invalid YRM game mode");
            unique=!naval.has_value();
            naval=value!="standard";
        }
        if (field=="MaxPlayer") {
            unique=maximum<0;
            maximum=Natural(value);
        }
    } else if (section=="[Header]") unique=header.emplace(field,value).second;
    else if (section=="[Lighting]") unique=lighting.emplace(field,value).second;
    else if (section=="[Houses]") unique=houses.emplace(Natural(field),value).second;
    else if (section=="[Terrain]") unique=terrain.emplace(Natural(field),value).second;
    else if (section=="[Waypoints]") unique=waypoints.emplace(Natural(field),Natural(value)).second;
    else if (field.starts_with("Start")) unique=starts.emplace(Natural(field.substr(5)),Fields(value)).second;
    else unique=runs.emplace(Natural(field),Fields(value)).second;
    if (!unique) throw std::runtime_error("duplicate scenario record "+line);
    return true;
}

void ScenarioReader::Finish(const MapDomain& domain,std::span<const MapCell> decoded,MapObjects& objects) const
{
    objects.lighting=lighting;
    for (const auto& [index,name] : houses) {
        if (!colors.contains(name)) throw std::runtime_error("missing house "+name);
        objects.houses[index]={name,colors.at(name)};
    }
    if (!naval.has_value()) throw std::runtime_error("missing YRM game mode");
    objects.naval=*naval;
    if (maximum<0 || maximum>MapGenControls::MaximumPlayers || maximum!=int(waypoints.size()) ||
        waypoints.size()!=starts.size()) throw std::runtime_error("inconsistent YRM player count");
    for (int i=0;i<maximum;++i) {
        if (!starts.contains(i) || !waypoints.contains(i) || starts.at(i).size()!=3)
            throw std::runtime_error("missing YRM player record");
        const auto& fields=starts.at(i);
        const Point p{fields[0],fields[1]};
        if (!domain.Contains(p) || waypoints.at(i)!=Packed(p)) throw std::runtime_error("inconsistent YRM waypoint");
        objects.starts.push_back({p,fields[2],{}});
    }
    int ordinal=0;
    for (const auto& [key,fields] : runs) {
        if (key!=ordinal++ || fields.size()!=4 || fields[0]>=maximum || !fields[3] ||
            fields[3]>domain.Extent() || fields[2]>=domain.Extent()) throw std::runtime_error("invalid YRM start run");
        auto& area=objects.starts[fields[0]].ground;
        for (int y=0;y<fields[3];++y) {
            const Point p{fields[1],fields[2]+y};
            if (!domain.Contains(p) || (!area.empty() && area.back()>=p))
                throw std::runtime_error("overlapping or unordered starting region");
            area.push_back(p);
        }
    }
    if (header!=Header(domain,decoded,objects.starts)) throw std::runtime_error("YRM lobby coordinates mismatch");
    for (const auto& [key,type] : terrain) {
        const Point p{key%1000,key/1000};
        if (!domain.Contains(p) || !objects.terrain.emplace(p,type).second)
            throw std::runtime_error("invalid YRM terrain object");
    }
}
}
