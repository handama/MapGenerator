#pragma once

#include "HeightField.h"
#include "../MapGenerator/MapGenControls.h"

namespace NewGenerator
{
struct PlayOptions {
    int players=0,area=MapGenControls::DefaultStartingArea;
    int ore=0,orePreset=-1,vegetation=0,surface=0,wetness=MapGenControls::DefaultWetness;
    int treeBudget=600,day=-1;
    std::map<int,std::pair<std::string,std::string>> houses;
    std::vector<int> rocks;
    void ReadEnvironment(const std::filesystem::path& source);
    bool technology=false;
};

struct StartPlot {
    Point at;
    int team;
    std::vector<Point> ground;
    bool operator==(const StartPlot&) const = default;
};

struct Structure {
    Point at;
    std::string name;
    bool operator==(const Structure&) const = default;
};

struct MapObjects {
    std::vector<StartPlot> starts;
    std::map<Point,std::string> terrain;
    std::vector<Structure> structures;
    bool naval=false;
    std::map<int,std::pair<std::string,std::string>> houses;
    std::map<std::string,std::string> lighting;
};
}
