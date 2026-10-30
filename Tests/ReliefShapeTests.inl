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
            int nb=0,nt=0,np=0,topGap=10000,pitGap=10000;
            for(size_t i=0;i<contour.size();++i) {
                if(!contour[i])continue;
                const int x=static_cast<int>(i)%w,y=static_cast<int>(i)/w;
                bx+=x;by+=y;++nb;
                if(raised[i]>=8){tx+=x;ty+=y;++nt;topGap=(std::min)(topGap,contour[i]);}
                if(hollow[i]<=4){px+=x;py+=y;++np;pitGap=(std::min)(pitGap,contour[i]);}
            }
            nearSummits+=topGap<=6;nearPits+=pitGap<=6;
            shiftedSummits+=nb && nt && std::abs(tx*nb-bx*nt)+std::abs(ty*nb-by*nt)>int64_t{6}*nb*nt;
            shiftedPits+=nb && np && std::abs(px*nb-bx*np)+std::abs(py*nb-by*np)>int64_t{3}*nb*np;
        }
        std::printf("ECCENTRIC-TERRACES near-summits=%d near-pits=%d shifted-summits=%d shifted-pits=%d\n",
            nearSummits,nearPits,shiftedSummits,shiftedPits);
        Check(nearSummits>0 && nearPits>0,"summits and hollow floors can approach the outer wall within its two-cell native-art margin");
        Check(shiftedSummits>0 && shiftedPits>0,"upper terraces and hollow floors can shift well away from the outer centre");
    }
