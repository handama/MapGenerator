#pragma once

#include "Selection.h"

namespace NewGenerator
{
void PlanSelectionBridges(const MapDomain& map,const CliffRules& rules,SelectionScene& scene);
void PlanSelectionCrossings(const MapDomain& map,const CliffRules& rules,SelectionScene& scene,
    std::span<const SelectionScene::Mouth> ports);
void CommitSelectionBridges(const MapDomain& map,const CliffRules& rules,SelectionScene& scene,
    SelectionResult& result,std::set<int>& blocked);
void CheckSelectionBridges(const MapDomain& map,const CliffRules& rules,const SelectionScene& scene,
    std::span<const MapCell> cells);
}
