    void EccentricTerraces()
    {
        auto map=std::make_unique<RandomMapGenerator>();Prepare(*map);
        constexpr int rx=65,ry=50,w=2*rx+3;
        int nearSummits=0,nearPits=0,shiftedSummits=0,shiftedPits=0;
        for(uint32_t sample=1;sample<=24;++sample) {
            const uint32_t seed=sample*2654435761u;
            const auto contour=map->PlateauContour(rx,ry,3,seed);
            const auto raised=map->PlateauElevations(contour,rx,ry,3,0,seed,false);
            const auto hollow=map->PlateauElevations(contour,rx,ry,3,4,seed,true);
            int64_t bx=0,by=0,tx=0,ty=0,px=0,py=0;
            int nb=0,nt=0,np=0,pitGap=10000;
            bool closeSummit = false;
            for(size_t i=0;i<contour.size();++i) {
                if(!contour[i])continue;
                const int x=static_cast<int>(i)%w,y=static_cast<int>(i)/w;
                bx+=x;by+=y;++nb;
                if (raised[i] >= 8) {
                    tx += x; ty += y; ++nt;
                    if (x >= 3 && x < w-3 && y >= 3 && y < 2*ry)
                        for (const int direction : {1, -1, w, -w})
                            closeSummit |= raised[i+direction] == 4 && raised[i+2*direction] == 4
                                && raised[i+3*direction] < 4;
                }
                if(hollow[i]<=4){px+=x;py+=y;++np;pitGap=(std::min)(pitGap,contour[i]);}
            }
            nearSummits+=closeSummit;nearPits+=pitGap<=6;
            shiftedSummits+=nb && nt && std::abs(tx*nb-bx*nt)+std::abs(ty*nb-by*nt)>int64_t{6}*nb*nt;
            shiftedPits+=nb && np && std::abs(px*nb-bx*np)+std::abs(py*nb-by*np)>int64_t{3}*nb*np;
        }
        std::printf("ECCENTRIC-TERRACES near-summits=%d near-pits=%d shifted-summits=%d shifted-pits=%d\n",
            nearSummits,nearPits,shiftedSummits,shiftedPits);
        Check(nearSummits>0 && nearPits>0,"summits and hollow floors can approach the outer wall within its two-cell native-art margin");
        Check(shiftedSummits>0 && shiftedPits>0,"upper terraces and hollow floors can shift well away from the outer centre");
    }

    void InlandTerraceAreaChoices()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(42);
        cfg.landType = RmLandType::Inland;
        Check(map->GenerateMapBody(cfg), "inland terrace fixture initializes");
        constexpr int rx = 64, ry = 52, width = 2 * rx + 3, height = 2 * ry + 3;
        std::vector<int> parent(width * height);
        for (int y = 1; y < height - 1; ++y)
            for (int x = 1; x < width - 1; ++x)
                parent[x + y * width] = 3 * (std::min)({x, y, width - 1 - x, height - 1 - y});
        constexpr int parentArea = (width - 2) * (height - 2);
        int smallest = parentArea, widest = 0, mostPeaks = 0;
        for (uint32_t i = 1; i <= 24; ++i) {
            auto tiers = map->PlateauElevations(parent, rx, ry, 2, 0, i * 2654435761u, false);
            const int area = static_cast<int>(std::count(tiers.begin(), tiers.end(), 8));
            if (area) smallest = (std::min)(smallest, area);
            widest = (std::max)(widest, area);
            int peaks = 0;
            for (int index = 0; index < static_cast<int>(tiers.size()); ++index) {
                if (tiers[index] != 8) continue;
                ++peaks;
                std::vector<int> group{index};
                tiers[index] = 4;
                for (size_t at = 0; at < group.size(); ++at)
                    for (int delta : {1, -1, width, -width})
                        if (tiers[group[at] + delta] == 8) {
                            tiers[group[at] + delta] = 4;
                            group.push_back(group[at] + delta);
                        }
            }
            mostPeaks = (std::max)(mostPeaks, peaks);
        }
        std::printf("INLAND-TERRACES parent=%d smallest=%d widest=%d separate=%d\n", parentArea, smallest, widest, mostPeaks);
        Check(smallest * 5 < parentArea && widest * 5 > parentArea * 4,
            "a broad inland base can carry both a small peak and a substantially filled upper terrace");
        Check(mostPeaks > 4, "free shelf and ramp room can produce more than four separate upper terraces");
    }
