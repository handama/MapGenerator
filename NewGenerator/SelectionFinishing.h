#pragma once

#include "MapObjects.h"

namespace NewGenerator
{
class CliffRules;
struct MapCell;

// The mask uses MapDomain::Index. A true bit grants a vacant floor cell,
// including permission for a new overlay or part of a complete foundation.
// The result contains additions only. Scenario metadata stays with the caller.
MapObjects FinishSelection(const MapDomain& domain,const CliffRules& rules,const PlayOptions& play,
    const std::vector<bool>& editable,std::vector<MapCell>& cells,std::uint32_t seed);
}
