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
        using namespace MapGenConnections;
        Snapshot shortWall;
        const int c18 = 66;
        shortWall.shapes[c18] = Shape{c18, 18, -1, 2, 1, Kind::Cliff,
            {{0,0,0,4,0,14}, {1,0,1,0,0,15}}, PortsFor(Kind::Cliff, 18)};
        for (int y = 165; y <= 167; ++y) {
            shortWall.cells[{140,y}] = Cell{c18,0,6,0};
            shortWall.cells[{141,y}] = Cell{c18,1,2,0};
        }
        auto audit = MapGenConnections::Check(shortWall);
        AuditCliffStyle(shortWall, audit);
        Check(audit.Count("cliff_geometry_run") == 1 && audit.Count("cliff_direction_run") == 0
            && std::any_of(audit.issues.begin(), audit.issues.end(), [](const Issue& issue) {
                return issue.code == "cliff_geometry_run" && issue.x == 140 && issue.y == 166 && issue.actual == 3;
            }), "three reported C18 pieces repeat geometry even below the six-cell direction limit");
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
