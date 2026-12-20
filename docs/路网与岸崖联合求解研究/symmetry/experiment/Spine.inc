            // Compare the clear initial rays. The first four steps are already
            // part of the spine prefix. Subsequent cells are only a length estimate.
            std::optional<std::tuple<int,int,int>> best;
            Point first{},u{};
            for (int y=0;y<extent;++y) for (int x=0;x<extent;++x) {
                const Point p{x,y};
                if (!Open(p) || road[Index(p)]<20 || edge[Index(p)]<6) continue;
                const int value=std::min(x,extent-x)+std::min(y,extent-y)+int(CoordinateHash(x,y,seed)%30);
                for (int offset=0;offset<4;++offset) {
                    const auto d=Direction[((seed>>2)+offset)%4];
                    auto q=p;
                    int run=0;
                    while (run<4+minimum && Forward(q,d,d)) {
                        q=q+d;
                        ++run;
                    }
                    if (run<4 || !CanDepart(p+Times(d,4),d)) continue;
                    const auto score=std::tuple{run,value,-offset};
                    if ((best && score<=*best) || !Stop(p,Point{}-d)) continue;
                    best=score; first=p; u=d;
                }
            }
            if (!best) return {};
