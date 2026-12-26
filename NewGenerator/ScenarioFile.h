#pragma once

#include "ContourSolver.h"
#include "MapObjects.h"

namespace NewGenerator
{
void WriteHeader(std::ostream& out,const MapDomain& domain,std::span<const MapCell> cells,const MapObjects& objects);
void WritePlayers(std::ostream& out,const MapObjects& objects);
class ScenarioReader {
public:
    bool Read(std::string_view section,const std::string& line);
    void Finish(const MapDomain& domain,std::span<const MapCell> decoded,MapObjects& objects) const;
private:
    std::map<int,int> waypoints;
    std::map<std::string,std::string> header,lighting,colors;
    std::map<int,std::string> houses;
    std::map<int,std::vector<int>> starts,runs;
    std::map<int,std::string> terrain;
    int maximum=-1;
    std::optional<bool> naval;
};
}
