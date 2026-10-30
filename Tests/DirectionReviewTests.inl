    void DirectionWindowReview()
    {
        using namespace MapGenConnections;
        using Point=std::pair<double,double>;
        wchar_t input[32768]={},report[32768]={};
        Check(GetEnvironmentVariableW(L"RMG_DIRECTION_STATE",input,32768)>0
            && GetEnvironmentVariableW(L"RMG_DIRECTION_REPORT",report,32768)>0,
            "direction review requires an immutable state and a separate JSON report path");
        if(!input[0] || !report[0])return;
        std::ifstream header(input);int width=0,height=0,base=0;header>>width>>height>>base;
        Check(width>0 && height>0,"direction feedback preserves the supplied map extent, including hand-made references");
        if(width<=0 || height<=0)return;
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(123,0,100,78);
        cfg.overrideMapWidth=width;cfg.overrideMapHeight=height;cfg.landType=RmLandType::Inland;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"native direction review initializes the theater");LoadRampAttrs(*map);
        ReplayConnectionState(*map,std::filesystem::path(input),true,true);
        const auto scene=map->CaptureTerrainConnections();const auto audit=MapGenConnections::Check(scene);
        struct End {int x=0,y=0,dir=0,side=1,z=0;};
        struct Node {int x=0,y=0,tile=0;std::vector<End> ends;};
        struct Path {std::vector<Point> points;std::vector<int> images;bool closed=false;};
        const auto point=[](const End& e,bool roads) {
            const int d=roads?e.dir:e.dir*2;
            return Point{e.x+0.5*MapGenRoads::DX[d],e.y+0.5*MapGenRoads::DY[d]};
        };
        const auto append=[](std::vector<Point>& points,Point p) {if(points.empty() || points.back()!=p)points.push_back(p);};
        const auto catalogue=MapGenRoads::Catalogue(map->dirtRoadCurveIndex_,map->dirtRoadStraightIndex_,map->dirtRoadSlopesIndex_,map->dirtRoadJunctionIndex_);
        std::map<int,MapGenRoads::Art> roadArt;for(const auto& art:catalogue)roadArt.emplace(art.tile,art);
        std::ofstream out{std::filesystem::path(report)};
        out<<"{\"schema\":2,\"window_cells\":10,\"hard_errors\":"<<audit.HardErrors()
            <<",\"closed_loop_prefix_cells\":10,\"bridge_and_ramp_boundaries\":true";
        for(int category=0;category<3;++category) {
            const bool roads=category==2;const char* name=category==0?"cliffs":category==1?"shores":"roads";
            MapGenPathStyle::DirectionCatalogue angles;
            if(!roads)for(const auto& entry:scene.shapes) {
                const auto& s=entry.second;
                if(category==0?(s.kind!=Kind::Cliff && s.kind!=Kind::WaterCliff):s.kind!=Kind::Shore)continue;
                std::vector<End> ends;
                for(const auto& p:s.ports)if(p.domain==(category==0?Domain::Cliff:Domain::Shore))ends.push_back({p.x,p.y,p.dir,p.side,p.datum});
                if(ends.size()!=2)continue;
                const auto a=point(ends[0],false),b=point(ends[1],false);
                angles.Add({b.first-a.first,b.second-a.second});angles.Add({a.first-b.first,a.second-b.second});
            }
            angles.Prepare();
            std::vector<Node> nodes;int sharedBacks=0,boundaries=0;
            if(!roads)for(const auto& p:audit.pieces) {
                const auto& shape=scene.shapes.at(p.tile);
                if(!p.complete || (category==0?(shape.kind!=Kind::Cliff && shape.kind!=Kind::WaterCliff):shape.kind!=Kind::Shore))continue;
                Node node;node.x=p.x;node.y=p.y;node.tile=p.tile;
                for(const auto& e:shape.ports)if(e.domain==(category==0?Domain::Cliff:Domain::Shore))
                    node.ends.push_back({p.x+e.x,p.y+e.y,e.dir,e.side,p.datum+e.datum});
                if(category==0 && shape.kind==Kind::Cliff && (shape.slot==39 || shape.slot==40))++sharedBacks;
                nodes.push_back(std::move(node));
            }
            if(roads) {
                std::set<std::tuple<int,int,int>> seen;
                for(const auto& entry:scene.cells) {
                    const auto shape=scene.roadShapes.find(entry.second.tile);const auto art=roadArt.find(entry.second.tile);
                    if(shape==scene.roadShapes.end() || art==roadArt.end())continue;
                    const Frame* own=nullptr;for(const auto& f:shape->second.frames)if(f.sub==entry.second.sub){own=&f;break;}
                    if(!own)continue;
                    const int x=entry.first.first-own->x,y=entry.first.second-own->y,datum=entry.second.level-own->z;
                    if(!seen.emplace(x,y,entry.second.tile).second)continue;
                    bool complete=true;
                    for(const auto& f:shape->second.frames) {
                        const auto cell=scene.cells.find({x+f.x,y+f.y});
                        if(cell==scene.cells.end() || cell->second.tile!=shape->first || cell->second.sub!=f.sub || cell->second.level!=datum+f.z){complete=false;break;}
                    }
                    if(!complete)continue;
                    Node node;node.x=x;node.y=y;node.tile=shape->first;
                    for(const auto& e:art->second.ports)node.ends.push_back({x+e.x,y+e.y,e.dir,1,datum+e.z});
                    nodes.push_back(std::move(node));
                }
            }
            using Key=std::tuple<int,int,int,int,int>;
            const auto key=[](const End& e){return Key{e.x,e.y,e.dir,e.side,e.z};};
            std::map<Key,std::vector<std::pair<int,int>>> ports;
            for(size_t n=0;n<nodes.size();++n)for(size_t e=0;e<nodes[n].ends.size();++e)
                ports[key(nodes[n].ends[e])].emplace_back(static_cast<int>(n),static_cast<int>(e));
            const auto mate=[&](const End& e) {
                End across=e;const int d=roads?e.dir:e.dir*2;
                across.x+=MapGenRoads::DX[d];across.y+=MapGenRoads::DY[d];across.dir=roads?(e.dir+4)%8:e.dir^2;
                const auto found=ports.find(key(across));
                return found!=ports.end() && found->second.size()==1?found->second.front():std::pair<int,int>{-1,-1};
            };
            std::vector<bool> visited(nodes.size());std::vector<Path> paths;
            const auto walk=[&](int start,int incoming) {
                Path path;int id=start,entry=incoming;
                while(id>=0 && nodes[id].ends.size()==2 && !visited[id]) {
                    visited[id]=true;path.images.push_back(id);
                    append(path.points,point(nodes[id].ends[entry],roads));
                    append(path.points,point(nodes[id].ends[entry^1],roads));
                    const auto next=mate(nodes[id].ends[entry^1]);
                    if(next.first==start && next.second==incoming){path.closed=true;append(path.points,path.points.front());break;}
                    id=next.first;entry=next.second;
                }
                if(!path.images.empty())paths.push_back(std::move(path));
            };
            // Trace open chains first; the second pass traces closed loops.
            // C39/C40 are ordinary two-port nodes, so they never reset a run.
            for(size_t n=0;n<nodes.size();++n) {
                if(nodes[n].ends.size()!=2){++boundaries;continue;}
                if(visited[n])continue;
                for(int e=0;e<2;++e) {
                    const auto next=mate(nodes[n].ends[e]);
                    if(next.first<0 || nodes[next.first].ends.size()!=2){walk(static_cast<int>(n),e);break;}
                }
            }
            for(size_t n=0;n<nodes.size();++n)if(nodes[n].ends.size()==2 && !visited[n])walk(static_cast<int>(n),0);
            int traced=0,windows=0,monotonous=0,windowedPaths=0;double penalty=0,worst=0;
            Point focus{};bool hasFocus=false;std::ostringstream details;
            for(size_t n=0;n<paths.size();++n) {
                const auto& path=paths[n];traced+=static_cast<int>(path.images.size());
                auto analysis=path.points;auto distances=MapGenPathStyle::Detail::Distances(analysis);
                const double length=distances.empty()?0:distances.back();
                if(path.closed && length>=10) {
                    for(size_t i=1;i<path.points.size();++i) {
                        if(distances[i]<10){append(analysis,path.points[i]);continue;}
                        size_t at=0;append(analysis,MapGenPathStyle::Detail::At(path.points,distances,10,at));break;
                    }
                }
                std::map<std::vector<int>,int> geometryTypes;std::vector<int> analysisTypes;
                for(int image:path.images) {
                    const auto& node=nodes[image];std::vector<int> signature;
                    for(const auto& e:node.ends)signature.insert(signature.end(),{e.x-node.x,e.y-node.y,e.dir,e.side,e.z-node.ends.front().z});
                    const auto shape=scene.shapes.find(node.tile);
                    if(shape!=scene.shapes.end())for(const auto& f:shape->second.frames)signature.insert(signature.end(),{f.x,f.y,f.z});
                    analysisTypes.push_back(geometryTypes.emplace(std::move(signature),static_cast<int>(geometryTypes.size())).first->second);
                }
                if(path.closed && analysis.size()>path.points.size())for(size_t i=path.points.size();i<analysis.size();++i)
                    analysisTypes.push_back(analysisTypes[i-path.points.size()]);
                const auto stats=roads?MapGenPathStyle::Analyze(analysis,10):MapGenPathStyle::AnalyzeNative(analysis,angles,analysisTypes);
                windows+=stats.windows;monotonous+=stats.monotonous;penalty+=stats.penalty;windowedPaths+=stats.windows>0;
                // TailPenalty reuses the same ten-cell metric to choose an
                // actual native vertex window for a useful review crop.
                std::vector<Point> prefix;double focusScore=-1;Point pathFocus{};
                for(const auto p:analysis) {
                    append(prefix,p);
                    const std::vector<int> prefixTypes(analysisTypes.begin(),analysisTypes.begin()+(std::min)(analysisTypes.size(),prefix.size()-1));
                    const double score=roads?MapGenPathStyle::TailPenalty(prefix,10):MapGenPathStyle::TailNativeMeasure(prefix,angles,prefixTypes).penalty;
                    if(score>focusScore) {
                        focusScore=score;const auto d=MapGenPathStyle::Detail::Distances(prefix);size_t at=0;
                        pathFocus=MapGenPathStyle::Detail::At(prefix,d,(std::max)(0.0,d.back()-5),at);
                    }
                }
                if(stats.windows && (!hasFocus || focusScore>worst)){hasFocus=true;worst=focusScore;focus=pathFocus;}
                if(n)details<<',';
                details<<"{\"id\":"<<n<<",\"closed\":"<<(path.closed?"true":"false")<<",\"native_images\":"<<path.images.size()
                    <<",\"length\":"<<length<<",\"geometry_types\":"<<geometryTypes.size()<<",\"windows\":"<<stats.windows<<",\"monotonous\":"<<stats.monotonous
                    <<",\"penalty\":"<<stats.penalty<<",\"monotonous_ratio\":"<<(stats.windows?double(stats.monotonous)/stats.windows:0)
                    <<",\"mean_penalty\":"<<(stats.windows?stats.penalty/stats.windows:0)
                    <<",\"mean_detour\":"<<stats.detour<<",\"mean_smoothed_detour\":"<<stats.smoothedDetour
                    <<",\"angled_length_share\":"<<stats.angleShare<<",\"mean_lateral_range\":"<<stats.lateral<<",\"worst\":"<<stats.worst
                    <<",\"mean_absolute_turn_degrees\":"<<stats.turnDegrees<<",\"mean_angle_coverage\":"<<stats.angleCoverage
                    <<",\"mean_angle_types\":"<<stats.angleTypes<<",\"longest_direction_run\":"<<stats.longestDirectionRun
                    <<",\"longest_geometry_run\":"<<stats.longestGeometryRun<<",\"longest_geometry_count\":"<<stats.longestGeometryCount
                    <<",\"longest_repeated_pattern\":"<<stats.longestPattern
                    <<",\"focus\":["<<pathFocus.first<<','<<pathFocus.second<<"],\"focus_tail_penalty\":"<<focusScore<<",\"vertices\":[";
                for(size_t i=0;i<path.points.size();++i){if(i)details<<',';details<<'['<<path.points[i].first<<','<<path.points[i].second<<']';}
                details<<"],\"piece_anchors\":[";
                for(size_t i=0;i<path.images.size();++i){const auto& node=nodes[path.images[i]];if(i)details<<',';details<<'['<<node.x<<','<<node.y<<','<<node.tile<<']';}
                details<<"]}";
            }
            Check(traced+boundaries==static_cast<int>(nodes.size()),"native direction paths cover every complete two-port image including shared backs exactly once");
            out<<",\""<<name<<"\":{\"paths\":"<<paths.size()<<",\"windowed_paths\":"<<windowedPaths<<",\"native_images\":"<<traced
                <<",\"fixed_or_branch_boundaries\":"<<boundaries<<",\"shared_back_images\":"<<sharedBacks<<",\"available_angle_types\":"<<angles.headings.size()<<",\"windows\":"<<windows
                <<",\"monotonous\":"<<monotonous<<",\"penalty\":"<<penalty<<",\"monotonous_ratio\":"<<(windows?double(monotonous)/windows:0)
                <<",\"mean_penalty\":"<<(windows?penalty/windows:0)<<",\"focus\":";
            if(hasFocus)out<<'['<<focus.first<<','<<focus.second<<']';else out<<"null";
            out<<",\"details\":["<<details.str()<<"]}";
            std::printf("DIRECTION-REVIEW %s paths=%zu images=%d windows=%d monotonous=%d ratio=%.6f penalty=%.6f mean=%.6f\n",
                name,paths.size(),traced,windows,monotonous,windows?double(monotonous)/windows:0,penalty,windows?penalty/windows:0);
        }
        out<<"}\n";Check(static_cast<bool>(out),"the geometry review report and native path vertices are saved separately from immutable input");
    }
