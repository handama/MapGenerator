    void NativeDirectionDiversity()
    {
        using Point=std::pair<double,double>;
        Check(MapGenPathStyle::DirectionRunExcess({{0,0},{3,0},{6,0}},6)==0
            && MapGenPathStyle::DirectionRunExcess({{0,0},{3,0},{6,0},{7,0}},6)==1,
            "the six-cell direction limit includes adjacent images and their texture variants");
        Check(std::abs(MapGenPathStyle::DirectionRunExcess({{0,0},{3,3},{5,5}},6)-(std::sqrt(50.)-6))<1e-9,
            "diagonal repetition is measured in real native port distance");
        Check(MapGenPathStyle::DirectionRunExcess({{0,0},{8,0},{8,2},{8,5}},6,1,3)==0
            && MapGenPathStyle::DirectionRunExcess({{0,0},{5,0},{8,0}},6,1,2)==2,
            "an edited arc checks its joins while unrelated context runs remain independent");
        const std::vector<Point> lakeShore{{4,4},{8,4},{8,8},{12,8},{12,12},{0,12},{0,0},
            {4,0},{4,4}};
        double openRepeat = 0, closedRepeat = 0;
        MapGenPathStyle::ForEachPatternRun(lakeShore,false,[&](const auto& run) {
            openRepeat=(std::max)(openRepeat,run.reach);
        });
        MapGenPathStyle::ForEachPatternRun(lakeShore,true,[&](const auto& run) {
            closedRepeat=(std::max)(closedRepeat,run.reach);
        });
        Check(openRepeat==0 && closedRepeat>MapGenPathStyle::NativeShorePatternLimit,
            "a staircase crossing the native chain origin is still a single long repeat");
        const std::vector<uint8_t> bendGeometry{0,1,1,0};
        const std::vector<int> alternating{1,2,1,2,1,2,1,2};
        // Both halves of this staircase advance along the same diagonal.
        // Their native port turns still reveal four copies of one corner pair.
        std::vector<Point> diagonal;
        for (size_t i=0;i<=alternating.size();++i) diagonal.emplace_back(i*.5,i*.5);
        Check(MapGenPathStyle::RunExcess(diagonal,alternating,6,2,0,alternating.size(),0,true,&bendGeometry)==3,
            "four identical alternating corners are counted below the straight direction limit");
        auto countCorners = [&](const std::vector<int>& types, bool closed) {
            int count = 0;
            MapGenPathStyle::ForEachCornerRepeat(types,bendGeometry,closed,[&](size_t, size_t n) { count += static_cast<int>(n/2); });
            return count;
        };
        Check(countCorners({1,2,1,2,3,0,1,2,1,2},false)==0
            && countCorners({1,2,1,2,3,0,1,2,1,2},true)==4
            && countCorners({0,3,0,3,0,3,0,3},true)==0,
            "closed chains retain the full corner repeat across the origin, and straight variants do not count");
        using namespace MapGenConnections;
        const auto cliffCorner = [](int slot) {
            const auto native = MicroCliffLinks(slot);
            return MapGenPathStyle::CliffCorner(native.ends[0],native.ends[1]);
        };
        const std::vector<uint8_t> cliffCorners{cliffCorner(22),cliffCorner(40),cliffCorner(21),cliffCorner(18)};
        const auto sharedShoulders = [&](const std::vector<int>& types, const std::vector<Point>& line) {
            int total = 0;
            MapGenPathStyle::ForEachCliffShoulderRepeat(line,types,cliffCorners,false,[&](size_t,size_t) { ++total; });
            return total;
        };
        Check(sharedShoulders({0,1,0},{{0,0},{1,0},{2,0},{3,0}}) == 1
            && sharedShoulders({2,3,1,2},{{0,0},{1,0},{2,0},{3,0},{4,0}}) == 1
            && sharedShoulders({0,1,2},{{0,0},{1,0},{2,0},{3,0}}) == 0,
            "the shared cliff trace detects repeated small and large shoulders across native joins");
        Check(sharedShoulders({2,3,1,2},{{0,0},{1,0},{3,0},{4,0},{5,0}}) == 0
            && sharedShoulders({2,3,3,1,2},{{0,0},{1,0},{2,0},{3,0},{4,0},{5,0}}) == 0,
            "a three-cell separator clears the repeat regardless of native strip subdivision");
        Snapshot shortWall;
        const int c18 = 66;
        shortWall.shapes[c18] = Shape{c18, 18, -1, 2, 1, Kind::Cliff,
            {{0,0,0,4,0,14}, {1,0,1,0,0,15}}, PortsFor(Kind::Cliff, 18)};
        for (int y = 165; y <= 166; ++y) {
            shortWall.cells[{140,y}] = Cell{c18,0,6,0};
            shortWall.cells[{141,y}] = Cell{c18,1,2,0};
        }
        auto audit = MapGenConnections::Check(shortWall);
        const auto local = CliffStyleRuns(shortWall,audit);
        AuditCliffStyle(shortWall,audit);
        Check(local.size() == 1 && local.front().repeatedGeometry && local.front().length == 2
            && audit.Count("cliff_geometry_run") == 0,
            "the fitter still scores two consecutive C18 pieces even when final review tolerates them");
        shortWall.cells[{140,167}] = Cell{c18,0,6,0};
        shortWall.cells[{141,167}] = Cell{c18,1,2,0};
        auto longerWall = MapGenConnections::Check(shortWall);
        AuditCliffStyle(shortWall,longerWall);
        Check(longerWall.Count("cliff_geometry_run") == 1 && longerWall.Count("cliff_direction_run") == 0
            && std::any_of(longerWall.issues.begin(),longerWall.issues.end(),[](const Issue& issue) {
                return issue.code == "cliff_geometry_run" && issue.expected == 2 && issue.actual == 3 && !issue.hard;
            }), "three consecutive C18 pieces still get a style notice");
        const auto repeatedShore = [](int inset) {
            Snapshot board;
            board.mapWidth=80;
            board.mapHeight=120;
            constexpr int shoreTile=110;
            board.shapes[shoreTile]=Shape{shoreTile,22,-1,2,3,Kind::Shore,
                {{0,0,0,0,0,10},{1,0,1,0,0,10},{0,1,2,0,0,14},
                 {1,1,3,0,0,10},{0,2,4,0,0,14},{1,2,5,0,0,14}},PortsFor(Kind::Shore,22)};
            for (int i=0;i<4;++i) for (const auto& f : board.shapes.at(shoreTile).frames) {
                const XY at{102+2*i+f.x+inset,182+i+f.y};
                if (!OutsideMap(board,at)) board.cells[at]={shoreTile,f.sub,2,0};
            }
            auto report=MapGenConnections::Check(board);
            AuditShoreStyle(board,report);
            return report.Count("shore_geometry_run");
        };
        Check(repeatedShore(0)==0 && repeatedShore(6)==1,
            "water-only frames beyond the dry map edge do not extend a visible shore repeat");
        const auto straightShore = [](const std::vector<int>& lengths) {
            Snapshot board;
            constexpr int narrow = 100, wide = 97;
            board.shapes[narrow] = Shape{narrow,12,-1,2,1,Kind::Shore,
                {{0,0,0,0,0,14},{1,0,1,0,0,10}},PortsFor(Kind::Shore,12)};
            board.shapes[wide] = Shape{wide,9,-1,2,2,Kind::Shore,
                {{0,0,0,0,0,14},{1,0,1,0,0,10},{0,1,2,0,0,14},{1,1,3,0,0,10}},PortsFor(Kind::Shore,9)};
            int y = 143;
            for (int length : lengths) {
                const int tile = length == 1 ? narrow : wide;
                for (const auto& f : board.shapes.at(tile).frames)
                    board.cells[{122+f.x,y+f.y}] = {tile,f.sub,2,0};
                y += length;
            }
            auto report = MapGenConnections::Check(board);
            AuditShoreStyle(board,report);
            return report;
        };
        const auto narrowRepeat = straightShore({1,1});
        Check(narrowRepeat.Count("shore_geometry_run") == 0
            && straightShore({1,1,1}).Count("shore_geometry_run") == 1,
            "final review tolerates two native shore strips and still flags three");
        const auto mixedWidths = straightShore({2,1,2,2,1,2,1,2});
        Check(mixedWidths.Count("shore_geometry_run") == 0 && mixedWidths.Count("shore_direction_run") == 1,
            "a straight shore exceeds its length limit even when its image widths vary");
        const auto nearStraight = [](const std::vector<Point>& line) {
            constexpr auto review = MapGenPathStyle::ShoreReview;
            bool found = false;
            MapGenPathStyle::ForEachSustainedDirection(line,false,[&](size_t,size_t,const auto&) {
                found = true;
            },review.directionWindow,review.directionScore,review.lateralRange);
            return found;
        };
        Check(nearStraight({{0,0},{7,0},{9,.5},{12,.5},{14,0},{18,0}})
            && !nearStraight({{0,0},{7,0},{9,1.5},{12,1.5},{14,0},{18,0}})
            && !nearStraight({{0,0},{7,0},{9,.5},{12,.5},{14,0}}),
            "a small wiggle still reads as a sustained line but a wider excursion or short arc does not");
        double longestClosed = 0;
        MapGenPathStyle::ForEachContourDirectionRun({{6,0},{12,0},{12,4},{0,4},{0,0},{6,0}},true,
            [&](size_t, size_t, double length) { longestClosed = (std::max)(longestClosed,length); });
        Check(longestClosed == 12,"a direction run wraps across the first piece of a closed contour");
        MapGenPathStyle::DirectionCatalogue shore,cliff;
        const int dx[4]={0,1,0,-1},dy[4]={-1,0,1,0};
        for(bool water:{false,true})for(int slot=1;slot<=(water?42:40);++slot) {
            const auto link=water?MapGenConnections::MicroShoreLinks(slot):MapGenConnections::MicroCliffLinks(slot);
            const auto a=link.ends[0],b=link.ends[1];
            const Point v{b.x+.5*dx[b.dir]-a.x-.5*dx[a.dir],b.y+.5*dy[b.dir]-a.y-.5*dy[a.dir]};
            auto& catalogue=water?shore:cliff;catalogue.Add(v);catalogue.Add({-v.first,-v.second});
        }
        shore.Prepare();cliff.Prepare();
        Check(shore.headings.size()==18 && cliff.headings.size()==12,
            "native angle catalogues include every distinct real interface direction, coalescing texture variants");
        const std::vector<Point> zigzag{{0,0},{3,0},{3,3},{6,3},{6,6},{9,6}};
        const std::vector<Point> varied{{0,0},{2,0},{3.5,.5},{4.5,1.5},{5,3},{5,5},{4,6},{2,6},{.5,5.5}};
        const auto zig=MapGenPathStyle::AnalyzeNative(zigzag,shore,{1,2,1,2,1});
        const auto rich=MapGenPathStyle::AnalyzeNative(varied,shore,{1,2,3,4,5,6,7,8});
        Check(zig.turnDegrees>=180 && zig.angleTypes==2 && std::abs(zig.angleCoverage-2.0/18)<1e-9,
            "alternating X/Y banks retain their large turn sum but expose only two of eighteen available headings");
        Check(zig.monotonous==zig.windows && zig.longestPattern>=9 && rich.penalty/rich.windows<zig.penalty/zig.windows,
            "a repeated two-direction zigzag scores worse than native banks using several different angles");
        Check(rich.angleTypes>=4 && rich.angleCoverage>=4.0/18 && rich.longestGeometryCount==1,
            "varied native chains expose angle coverage and consecutive geometry repetition independently");
        const std::vector<Point> repeated{{0,0},{2,0},{4,0},{6,0},{8,0},{10,0}};
        const auto texture=MapGenPathStyle::AnalyzeNative(repeated,shore,{7,7,7,7,7});
        Check(texture.longestGeometryCount==5 && texture.longestGeometryRun==10 && texture.monotonous==1,
            "equivalent native geometry repeated through texture variants remains a sustained repeated bank");
        const std::vector<Point> wrapped{{0,0},{1.5,-.5},{3,0}};
        const auto wrap=MapGenPathStyle::TailNativeMeasure(wrapped,shore,{},std::sqrt(10.0));
        Check(std::abs(wrap.turnDegrees-36.869897645844)<1e-7,
            "adjacent heading differences wrap across zero degrees using the smaller absolute turn");
        for(double angle:{.23,.7853981633974483,2.41})for(int mirror:{-1,1}) {
            const auto transform=[&](Point p){return Point{p.first*std::cos(angle)-mirror*p.second*std::sin(angle),
                p.first*std::sin(angle)+mirror*p.second*std::cos(angle)};};
            MapGenPathStyle::DirectionCatalogue rotated;
            for(const auto p:shore.headings)rotated.Add(transform(p));rotated.Prepare();
            std::vector<Point> moved;
            for(const auto p:varied){auto q=transform(p);moved.emplace_back(19+q.first,-7+q.second);}
            const auto check=MapGenPathStyle::AnalyzeNative(moved,rotated,{1,2,3,4,5,6,7,8});
            Check(check.windows==rich.windows && std::abs(check.penalty-rich.penalty)<1e-7
                && std::abs(check.turnDegrees-rich.turnDegrees)<1e-7 && std::abs(check.angleCoverage-rich.angleCoverage)<1e-9,
                "native diversity is invariant under translation, rotation and reflection with its catalogue");
        }
        std::vector<Point> dense;
        for(size_t i=1;i<varied.size();++i)for(int k=0;k<9;++k)dense.emplace_back(
            varied[i-1].first+(varied[i].first-varied[i-1].first)*k/9,
            varied[i-1].second+(varied[i].second-varied[i-1].second)*k/9);
        dense.push_back(varied.back());
        const auto original=MapGenPathStyle::AnalyzeNative(varied,shore),subdivided=MapGenPathStyle::AnalyzeNative(dense,shore);
        Check(std::abs(original.penalty-subdivided.penalty)<1e-7 && std::abs(original.turnDegrees-subdivided.turnDegrees)<1e-7,
            "splitting an unchanged native direction does not invent new angles or turns");
        Check(MapGenPathStyle::TailNativeMeasure({{0,0},{9,0}},shore).penalty==0,
            "short native tails cannot claim a complete ten-cell diversity window");
        std::printf("NATIVE-DIVERSITY shore-angles=%zu cliff-angles=%zu zig-turn=%.3f zig-types=%.3f rich-types=%.3f rich-turn=%.3f\n",
            shore.headings.size(),cliff.headings.size(),zig.turnDegrees,zig.angleTypes,rich.angleTypes,rich.turnDegrees);
    }
