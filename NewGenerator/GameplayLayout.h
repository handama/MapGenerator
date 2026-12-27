#pragma once

#include "HeightField.h"
#include <map>
#include <string>
#include <vector>

namespace NewGenerator {
struct GameplayObject {
    std::string id,building,owner;
    int player=0,count=1,cells=0,value=0,pillars=0;
    bool gems=false;
    std::vector<Point> sites;
    bool exact=false;
    std::string path;
};

struct GameplayLayout {
    bool startFill=true,oreFill=true,techFill=true;
    std::vector<GameplayObject> starts,ore,tech;
    std::vector<Point> hints;
    std::map<std::string,unsigned> options;
};
}
