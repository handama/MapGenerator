#pragma once

#include "HeightField.h"

namespace NewGenerator
{
// A square corner tangent to the diamond has two invisible sides. It
// splits a visible rim even though there is no room for a landing at the
// frame. Its rotated copy may lie a row inside the frame. Trim only the
// isolated tip, with a complete inward corner and no adjacent frontage.
// The first dry neighbour on the low side must also clear the frame,
// otherwise ExposeBoundaryContacts splits it again at final clearance.
inline std::vector<Point> TangentFrameTips(const MapDomain& map,const auto& high)
{
    std::vector<Point> tips;
    for (int y=1;y<map.Extent();++y) {
        const auto [first,last]=map.AxisRange(y);
        if (last<=first) continue;
        for (int x:{first,last}) {
            const Point p{x,y};
            if (!high(p)) continue;
            for (int k=0;k<4;++k) {
                const auto a=Direction[k],b=Direction[(k+1)%4];
                if (map.Contains(p-a) || map.Contains(p-b)) continue;
                if (map.Contains(p+a-b) && map.Contains(p+b-a) && !high(p+a-b) && !high(p+b-a) &&
                    high(p+a) && high(p+b) && high(p+a+b) && high(p+a+a) && high(p+b+b)) {
                    tips.push_back(p);
                    tips.push_back(p+a);
                    tips.push_back(p+b);
                }
                break;
            }
        }
    }
    return tips;
}
}
