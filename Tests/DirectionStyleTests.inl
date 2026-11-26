    void DirectionStyleMetric()
    {
        using Point=std::pair<double,double>;
        const std::vector<Point> straight{{0,0},{25,0}};
        const std::vector<Point> dogleg{{0,0},{5,0},{5,1},{11,1},{11,2},{17,2}};
        const std::vector<Point> corner{{0,0},{5,0},{5,5}};
        const std::vector<Point> diagonalCorner{{0,0},{5,0},{5+std::sqrt(12.5),std::sqrt(12.5)}};
        const std::vector<Point> openReturn{{0,0},{0,4},{4,4},{4,0}};
        std::vector<Point> diagonal{{0,0}},arc;
        for(int i=0;i<18;++i){diagonal.emplace_back(i+1,i);diagonal.emplace_back(i+1,i+1);}
        for(int i=0;i<=80;++i){const double a=-1.5707963267948966+i*3.141592653589793/80;arc.emplace_back(5*std::cos(a),5*std::sin(a));}
        const auto axial=MapGenPathStyle::Analyze(straight),stair=MapGenPathStyle::Analyze(diagonal),kink=MapGenPathStyle::Analyze(dogleg);
        Check(axial.windows>0 && axial.monotonous==axial.windows,"ten-cell axial runs are monotonous independently of their tile IDs");
        Check(stair.monotonous==stair.windows,"digital diagonal staircases count as the same sustained heading");
        Check(kink.monotonous==kink.windows,"one-cell doglegs do not reset a sustained ten-cell heading");
        Check(MapGenPathStyle::Analyze(corner).monotonous==0 && MapGenPathStyle::Analyze(diagonalCorner).monotonous==0,
            "real right-angle and diagonal elbows provide meaningful direction changes");
        Check(MapGenPathStyle::Analyze(arc).monotonous==0 && MapGenPathStyle::Analyze(openReturn).monotonous==0,
            "deep arcs and open returns provide meaningful shape without a fixed wiggle template");
        Check(MapGenPathStyle::TailPenalty(straight)>0.9 && MapGenPathStyle::TailPenalty(corner)<0.40
            && MapGenPathStyle::TailPenalty(std::vector<Point>{{0,0},{9,0}})==0,"tail cost only scores a complete window and remains nonnegative");
        const auto elbow=MapGenPathStyle::Analyze(corner);
        Check(axial.detour==1 && axial.smoothedDetour==1 && axial.angleShare==0 && axial.lateral==0,
            "straight native vectors expose unit detour, zero angle share and zero lateral range");
        Check(elbow.detour>1.35 && elbow.smoothedDetour>1.35 && elbow.angleShare>.95 && elbow.lateral>3,
            "a right-angle native chain has explicit longer travel, angled length and transverse extent");
        Check(stair.smoothedDetour<1.06 && stair.angleShare<.10,
            "smoothing prevents digital diagonal raster steps from claiming false native curvature");
        const auto publishedRuns = [](const std::vector<Point>& line,bool closed = false) {
            int runs = 0;
            MapGenPathStyle::ForEachSustainedDirection(line,closed,[&](size_t,size_t,const auto&) { ++runs; });
            return runs;
        };
        const std::vector<Point> irregularStair{{0,0},{2,1},{2,2},{5,3},{6,5},{8,6},{10,9},{13,10},{15,13}};
        const std::vector<Point> closedRectangle{{4,0},{20,0},{20,5},{0,5},{0,0},{4,0}};
        Check(publishedRuns(diagonal) > 0 && publishedRuns(irregularStair) > 0 && publishedRuns(dogleg) > 0,
            "published sustained directions use the existing score for irregular turns");
        Check(publishedRuns(openReturn) == 0 && publishedRuns(closedRectangle,true) >= 2,
            "a real bend passes and closed straight stretches survive a split start");
        const std::vector<Point> mixed{{0,0},{15,0},{15,6},{22,6},{22,7},{34,7}};
        const auto original=MapGenPathStyle::Analyze(mixed);
        Check(original.monotonous>0 && original.monotonous<original.windows,"local windows expose long runs even when the whole path changes direction");
        for(double angle:{0.23,0.7853981633974483,1.5707963267948966,2.41})for(int mirror:{-1,1}) {
            std::vector<Point> transformed,dense;
            for(const auto p:mixed)transformed.emplace_back(19+p.first*std::cos(angle)-mirror*p.second*std::sin(angle),
                -7+p.first*std::sin(angle)+mirror*p.second*std::cos(angle));
            for(size_t i=1;i<mixed.size();++i)for(int sub=0;sub<17;++sub)
                dense.emplace_back(mixed[i-1].first+(mixed[i].first-mixed[i-1].first)*sub/17.0,
                    mixed[i-1].second+(mixed[i].second-mixed[i-1].second)*sub/17.0);
            dense.push_back(mixed.back());
            const auto rotated=MapGenPathStyle::Analyze(transformed),subdivided=MapGenPathStyle::Analyze(dense);
            Check(rotated.windows==original.windows && rotated.monotonous==original.monotonous
                && std::abs(rotated.penalty-original.penalty)<1e-7,"direction style is invariant under rotation, reflection and translation");
            Check(subdivided.windows==original.windows && subdivided.monotonous==original.monotonous
                && std::abs(subdivided.penalty-original.penalty)<1e-7,"subdividing the same geometric path cannot alter direction style");
            Check(std::abs(MapGenPathStyle::TailPenalty(transformed)-MapGenPathStyle::TailPenalty(mixed))<1e-7,
                "tail style uses the same geometric measure in every orientation");
        }
        std::printf("DIRECTION-STYLE axial=%d/%d diagonal=%d/%d dogleg=%d/%d mixed=%d/%d\n",
            axial.monotonous,axial.windows,stair.monotonous,stair.windows,kink.monotonous,kink.windows,original.monotonous,original.windows);
    }

    void ContourDirectionStyle()
    {
        using Point=MapGenContours::Point;
        std::vector<Point> arc;for(int x=0;x<=20;++x)arc.emplace_back(x,0);
        const auto before=MapGenPathStyle::Analyze(arc);
        int accepted=0,improved=0,returns=0;std::set<std::vector<Point>> outlines;std::set<int> depths;
        for(uint32_t seed=1;seed<=24;++seed) {
            const auto path=MapGenContours::Reroute(arc,seed*2654435761u,seed%3==0,8);
            if(path.empty())continue;
            ++accepted;outlines.insert(path);int depth=0;bool back=false;
            Check(path.front()==arc.front() && path.back()==arc.back(),"wide rerouting preserves both original contour terminals");
            std::set<Point> seen;
            for(size_t i=0;i<path.size();++i) {
                Check(seen.insert(path[i]).second,"wide contour bends never revisit their own cells");
                depth=(std::max)(depth,std::abs(path[i].second));
                int nearest=1000;for(const auto p:arc)nearest=(std::min)(nearest,(std::max)(std::abs(path[i].first-p.first),std::abs(path[i].second-p.second)));
                Check(nearest<=8,"wide bends and returns stay inside the native-placement search range");
                if(i) {
                    Check(std::abs(path[i].first-path[i-1].first)+std::abs(path[i].second-path[i-1].second)==1,
                        "wide macro changes preserve ordinary unit-cell contour detail");
                    back|=path[i].first<path[i-1].first;
                }
            }
            const auto after=MapGenPathStyle::Analyze(path);improved+=after.penalty<before.penalty-0.05;
            returns+=back;depths.insert(depth);
        }
        Check(accepted>=12 && outlines.size()>=12 && depths.size()>=4 && returns>0,
            "bounded contour alternatives include many broad bends and open returns instead of one repeated jog template");
        Check(improved>=12,"wide alternatives resolve sustained ten-cell runs while retaining fine contour steps");
        const std::vector<Point> joined{{0,0},{4,0},{8,1},{14,1}};
        Check(MapGenPathStyle::Analyze(joined).monotonous>0,"windows across edited terminals still detect two short runs separated by a tiny bend");
        std::printf("CONTOUR-DIRECTION accepted=%d improved=%d outlines=%zu depths=%zu returns=%d\n",
            accepted,improved,outlines.size(),depths.size(),returns);
    }
