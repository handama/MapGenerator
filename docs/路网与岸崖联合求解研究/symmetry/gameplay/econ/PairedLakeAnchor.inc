            // Use the common anchor sampler at its supported coarse pitch
            // when a single unanchored fringe could consume the entire
            // margin between MinimumIslandArea and the paired allowance.
            Spans nucleus;
            if (pairedLakes && share-MinimumIslandArea<((width+2)/3)*((height+2)/3))
                for (int y=at.y-1;y<=at.y;++y) nucleus.push_back({y,at.x-1,at.x+1});
            auto island=SelectAnchoredPlateau(map,nucleus,start,end,rank,{},0,target);
