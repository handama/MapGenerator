    void NativeDirectionDiversity()
    {
        using Point=std::pair<double,double>;
        // The native ports of the reported 0003 return, with a three-cell
        // mouth and two five-cell banks before the cap.
        const std::vector<Point> narrowShore{{111.5,134},{109.5,134},{108.5,134},{106.5,134},
            {105,132.5},{106.5,131},{108.5,131},{109.5,131},{111.5,131}};
        const std::vector<Point> reversedShore(narrowShore.rbegin(), narrowShore.rend());
        const std::vector<Point> wideBay{{0,0},{-2,0},{-4,0},{-5,4},{-4,8},{-2,8},{0,8}};
        const std::vector<Point> shallowBend{{0,0},{2,1},{4,1},{6,0},{7,0}};
        const auto depth = [](const auto& line) { return MapGenPathStyle::ShoreReturnDepth(line, 0, line.size() - 1); };
        Check(depth(narrowShore) == 6.5 && depth(reversedShore) == 6.5,
            "the frozen three-cell mouth is detected in both traversal directions");
        Check(depth(wideBay) == 0 && depth(shallowBend) == 0,
            "wide bays and shallow offset bends remain distinct from narrow returns");
        auto shortIsland = narrowShore;
        shortIsland.insert(shortIsland.end(), {{112,131.5},{112,133.5},shortIsland.front()});
        auto inletOnIsland = narrowShore;
        inletOnIsland.insert(inletOnIsland.end(), {{113,128},{120,128},{120,138},{113,138},inletOnIsland.front()});
        const size_t mouthEnd = narrowShore.size()-1;
        Check(MapGenPathStyle::ShoreReturnClosesOutline(shortIsland,0,mouthEnd,shortIsland.size()-1)
            && !MapGenPathStyle::ShoreReturnClosesOutline(inletOnIsland,0,mouthEnd,inletOnIsland.size()-1),
            "the same native arc can cap a small island or form a narrow bend on a longer coast");
        auto acrossOrigin = shortIsland;
        std::rotate(acrossOrigin.begin(),acrossOrigin.begin()+4,acrossOrigin.end()-1);
        acrossOrigin.back() = acrossOrigin.front();
        const size_t ringPieces = acrossOrigin.size()-1;
        acrossOrigin.insert(acrossOrigin.end(),{acrossOrigin[1],acrossOrigin[2],acrossOrigin[3],acrossOrigin[4]});
        Check(MapGenPathStyle::ShoreReturnClosesOutline(acrossOrigin,ringPieces-4,ringPieces-4+mouthEnd,ringPieces),
            "a capped outline is recognized across the native trace origin");
        Check(MapGenPathStyle::DirectionRunExcess({{0,0},{3,0},{6,0}},6)==0
            && MapGenPathStyle::DirectionRunExcess({{0,0},{3,0},{6,0},{7,0}},6)==1,
            "the six-cell direction limit includes adjacent images and their texture variants");
        Check(std::abs(MapGenPathStyle::DirectionRunExcess({{0,0},{3,3},{5,5}},6)-(std::sqrt(50.)-6))<1e-9,
            "diagonal repetition is measured in real native port distance");
        Check(MapGenPathStyle::DirectionRunExcess({{0,0},{8,0},{8,2},{8,5}},6,1,3)==0
            && MapGenPathStyle::DirectionRunExcess({{0,0},{5,0},{8,0}},6,1,2)==2,
            "an edited arc checks its joins while unrelated context runs remain independent");
        const std::vector<Point> doglegs{{0,0},{4,0},{5,2},{7,2},{8,0},{12,0},{13,2},{15,2},
            {16,0},{20,0},{21,2},{23,2},{24,0},{28,0},{29,2},{31,2},{32,0},{36,0}};
        const std::vector<Point> bent{{0,0},{8,0},{8,10},{16,10},{16,-4},{24,-4},{24,10}};
        std::vector<Point> singleArc;
        for (int i = 0; i <= 20; ++i) singleArc.emplace_back(22 * std::cos(i * .09),22 * std::sin(i * .09));
        Check(!MapGenPathStyle::CliffHeadingReaches(doglegs,false).empty()
            && !MapGenPathStyle::CliffHeadingReaches(singleArc,false).empty()
            && MapGenPathStyle::CliffHeadingReaches(bent,false).empty(),
            "repeated doglegs and a single smooth arc are distinguished from sustained turns");
        const std::vector<Point> shallowJog{{0,0},{4,0},{4,1},{8,1},{8,0},{12,0}};
        const std::vector<Point> actualTurn{{0,0},{4,0},{4,5},{8,5}};
        const auto medium = MapGenPathStyle::CliffHeadingReaches(shallowJog,false,true);
        Check(MapGenPathStyle::DirectionRunExcess(shallowJog,6) == 0 && !medium.empty() && medium.front().medium
            && MapGenPathStyle::CliffHeadingReaches(actualTurn,false,true).empty(),
            "an apparently straight ten-cell reach survives short legal doglegs but a lasting turn changes its bearing");
        std::set<MapGenContours::Point> rectangularCrest;
        for (int y = 10; y < 43; ++y) for (int x = 10; x < 55; ++x) rectangularCrest.emplace(x,y);
        const auto originalCrest = rectangularCrest;
        const auto inner = [](MapGenContours::Point at, bool raise) {
            return !raise || (at.first > 1 && at.second > 1);
        };
        Check(MapGenContours::ShapeCliffHeadings(rectangularCrest, 152u, 1300, inner).fitted > 0
            && rectangularCrest != originalCrest,
            "the initial height mask changes at a long cliff reach before any native tiles are chosen");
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
        Snapshot horizontalWetWall;
        constexpr int wc11 = 158, c34 = 82;
        horizontalWetWall.shapes[wc11] = Shape{wc11,11,-1,2,2,Kind::WaterCliff,
            {{0,0,0,4,0,15},{1,0,1,0,0,15},{0,1,2,0,0,15}}, PortsFor(Kind::WaterCliff,11)};
        horizontalWetWall.shapes[c34] = Shape{c34,34,-1,1,1,Kind::Cliff,
            {{0,0,0,4,0,15}}, PortsFor(Kind::Cliff,34)};
        const auto addWetWallPiece = [&](int tile, int x, int y) {
            for (const auto& frame : horizontalWetWall.shapes.at(tile).frames)
                horizontalWetWall.cells[{x+frame.x,y+frame.y}]={tile,frame.sub,2+frame.z,frame.ramp};
        };
        for (int i = 0; i < 4; ++i) {
            addWetWallPiece(wc11,343+2*i,235-2*i);
            if (i < 3) addWetWallPiece(c34,344+2*i,234-2*i);
        }
        auto wetAudit = MapGenConnections::Check(horizontalWetWall);
        AuditCliffStyle(horizontalWetWall,wetAudit);
        Check(wetAudit.Count("cliff_water_horizontal_repeat") == 1
            && std::any_of(wetAudit.issues.begin(),wetAudit.issues.end(),[](const Issue& issue) {
                return issue.code == "cliff_water_horizontal_repeat" && issue.expected == 2 && issue.actual == 4 && !issue.hard;
            }), "the frozen 1986326111 horizontal wall counts all four WC11 faces across three C34 caps");
        const auto wetRepeat = [](const std::vector<MapGenPathStyle::HorizontalCliffPart>& parts) {
            size_t faces = 0;
            MapGenPathStyle::ForEachHorizontalCliffRepeat(parts,true,[&](size_t,size_t,size_t count,size_t) { faces = count; });
            return faces;
        };
        using MapGenPathStyle::WetCliffPart;
        Check(wetRepeat({WetCliffPart(true,9),WetCliffPart(false,34),WetCliffPart(true,10),
                         WetCliffPart(true,5),WetCliffPart(true,11),WetCliffPart(true,12)}) == 3
            && wetRepeat({WetCliffPart(true,9),WetCliffPart(false,34),WetCliffPart(true,10),
                          WetCliffPart(true,5),WetCliffPart(true,11),WetCliffPart(true,16)}) == 0,
            "a clipped trace origin and low foot patches keep the rhythm, while distinct wall directions break it");
        Snapshot horizontalDryWall;
        constexpr int c14 = 62;
        horizontalDryWall.shapes[c14] = Shape{c14,14,-1,1,1,Kind::Cliff,
            {{0,0,0,0,0,15}},PortsFor(Kind::Cliff,14)};
        horizontalDryWall.shapes[c34] = horizontalWetWall.shapes.at(c34);
        for (int i = 0; i < 3; ++i) {
            horizontalDryWall.cells[{232-i,250+i}] = {c14,0,6,0};
            if (i < 2) horizontalDryWall.cells[{231-i,250+i}] = {c34,0,10,0};
        }
        auto dryRepeat = MapGenConnections::Check(horizontalDryWall);
        AuditCliffStyle(horizontalDryWall,dryRepeat);
        Check(dryRepeat.Count("cliff_horizontal_repeat") == 1
            && std::any_of(dryRepeat.issues.begin(),dryRepeat.issues.end(),[](const Issue& issue) {
                return issue.code == "cliff_horizontal_repeat" && issue.expected == 1 && issue.actual == 3 && !issue.hard;
            }), "the 897678636 dry wall counts three C14 faces separated by C34 caps");
        horizontalDryWall.cells.erase({230,251});
        horizontalDryWall.cells.erase({230,252});
        auto narrowPair = MapGenConnections::Check(horizontalDryWall);
        AuditCliffStyle(horizontalDryWall,narrowPair);
        Check(std::any_of(narrowPair.issues.begin(),narrowPair.issues.end(),[](const Issue& issue) {
            return issue.code == "cliff_horizontal_repeat" && issue.expected == 1 && issue.actual == 2 && !issue.hard;
        }), "two one-cell C14 faces produce a warning even across a C34 cap");

        Snapshot floor;
        floor.shapes = horizontalDryWall.shapes;
        floor.cells[{151,308}] = {0,0,2};
        for (const XY at : {XY{150,308},XY{152,308},XY{151,307},XY{151,309}})
            floor.cells[at] = {c14,0,2};
        const auto closedFloor = TinyEnclosedCliffFloor(floor,{151,308});
        Check(closedFloor && closedFloor->area == 1,"a cliff edit must leave a one-cell lowland floor open");
        floor.cells[{152,308}] = {0,0,2};
        Check(!TinyEnclosedCliffFloor(floor,{151,308}),"the original lowland entrance makes the floor open");

        Snapshot interrupted;
        constexpr int c8 = 56, ramp1 = 384, ramp2 = 385;
        interrupted.shapes[c8] = Shape{c8,8,-1,1,2,Kind::Cliff,
            {{0,0,0,4,0,14},{0,1,1,0,0,15}},PortsFor(Kind::Cliff,8)};
        interrupted.shapes[ramp1] = Shape{ramp1,1,-1,3,4,Kind::Ramp,
            {{0,1,3,4,0,13},{1,1,4,3,0,13},{2,1,5,2,0,13}},PortsFor(Kind::Ramp,1)};
        interrupted.shapes[ramp2] = Shape{ramp2,2,-1,3,4,Kind::Ramp,
            {{0,1,3,2,0,13},{1,1,4,3,0,13},{2,1,5,4,0,13}},PortsFor(Kind::Ramp,2)};
        const auto stamp = [&](int tile, int x, int y) {
            for (const auto& f : interrupted.shapes.at(tile).frames)
                interrupted.cells[{x+f.x,y+f.y}] = {tile,f.sub,2+f.z,f.ramp};
        };
        for (int x = 6; x <= 34; ++x)
            if (x <= 11 || (x >= 19 && x <= 21) || x >= 29) stamp(c8,x,10);
        for (int x : {12,22}) {
            stamp(ramp1,x,9);
            stamp(ramp2,x+4,9);
            interrupted.cells[{x+3,10}] = {100,0,4,4};
        }
        auto joined = MapGenConnections::Check(interrupted);
        AuditCliffStyle(interrupted,joined);
        Check(joined.Count("cliff_direction_run") == 1
            && std::any_of(joined.issues.begin(),joined.issues.end(),[](const Issue& issue) {
                return issue.code == "cliff_direction_run" && issue.expected == 6 && issue.actual == 29 && !issue.hard;
            }), "one 29-cell cliff direction crosses two matched native ramps");
        interrupted.cells.at({15,10}).ramp = 0;
        interrupted.cells.at({25,10}).ramp = 0;
        auto separated = MapGenConnections::Check(interrupted);
        AuditCliffStyle(interrupted,separated);
        Check(separated.Count("cliff_direction_run") == 0,
            "plain gaps do not join independent runs and exactly six cells are allowed");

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
        const auto fast = CliffStyleRuns(shortWall);
        Check(std::equal(local.begin(),local.end(),fast.begin(),fast.end(),[](const auto& a,const auto& b) {
            return std::tie(a.at,a.length,a.limit,a.repeatedGeometry,a.repeatedCorners,a.repeatedPattern,a.directionPenalty)
                == std::tie(b.at,b.length,b.limit,b.repeatedGeometry,b.repeatedCorners,b.repeatedPattern,b.directionPenalty);
        }), "cliff-only image reconstruction reports the same contour runs as the full audit");
        AuditCliffStyle(shortWall,audit);
        Check(local.size() == 1 && local.front().repeatedGeometry && local.front().length == 2
            && audit.Count("cliff_geometry_run") == 0 && audit.Count("cliff_strip_repeat") == 1,
            "the final audit reports identical strip art separately from a long geometry run");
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
        Check(narrowRepeat.Count("shore_geometry_run") == 0 && narrowRepeat.Count("shore_strip_repeat") == 1
            && straightShore({2,2}).Count("shore_strip_repeat") == 1
            && straightShore({1,1,1}).Count("shore_geometry_run") == 1,
            "the shore audit detects both one-cell and two-cell pairs using identical art");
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
