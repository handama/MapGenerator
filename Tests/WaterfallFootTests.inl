    bool WaterfallFootHasValidRole(RandomMapGenerator& map,int x,int y)
    {
        using namespace MapGenConnections;
        const auto* cell=map.GetCellAt(x,y);if(!cell)return false;
        const auto scene=map.CaptureTerrainConnections();
        const auto shape=scene.shapes.find(cell->IsoTileTypeIndex);
        if(shape==scene.shapes.end() || shape->second.kind==Kind::Ground) {
            const auto* frame=map.TileCellAttrAt(cell->IsoTileTypeIndex==65535?0:cell->IsoTileTypeIndex,cell->Height);
            if(map.IsWaterTile(cell) || map.IsShoreTile(cell) || map.IsRampArtCell(cell)
                || !frame || !frame->hasFrame || frame->terrainType==15 || cell->SlopeIndex>=19)return false;
            return (std::max)({CornerHeight(cell,0),CornerHeight(cell,1),CornerHeight(cell,2),CornerHeight(cell,3)})>=4;
        }
        if(shape->second.kind!=Kind::Cliff && shape->second.kind!=Kind::WaterCliff)return false;
        const auto frame=std::find_if(shape->second.frames.begin(),shape->second.frames.end(),
            [&](const Frame& f){return f.sub==cell->Height;});
        if(frame==shape->second.frames.end())return false;
        using Owner=std::tuple<int,int,int,int>;
        using PortKey=std::tuple<int,int,int,int,int>;
        const Owner wanted{x-frame->x,y-frame->y,cell->IsoTileTypeIndex,cell->Level-frame->z};
        struct Node {Placement p;const Shape* shape;bool complete=true,clipped=false;};
        std::vector<Node> nodes;std::map<Owner,int> owners;
        for(const auto& entry:scene.cells) {
            const auto art=scene.shapes.find(entry.second.tile);if(art==scene.shapes.end())continue;
            const auto& s=art->second;
            if(std::none_of(s.ports.begin(),s.ports.end(),[](const Port& p){return p.domain==Domain::Cliff;}))continue;
            const auto f=std::find_if(s.frames.begin(),s.frames.end(),[&](const Frame& f){return f.sub==entry.second.sub;});
            if(f==s.frames.end())continue;
            const Owner key{entry.first.first-f->x,entry.first.second-f->y,s.tile,entry.second.level-f->z};
            if(owners.count(key))continue;
            Node node{{std::get<0>(key),std::get<1>(key),s.tile,std::get<3>(key),true},&s};
            for(const auto& actual:s.frames) {
                const auto c=scene.cells.find({node.p.x+actual.x,node.p.y+actual.y});
                if(c==scene.cells.end()){node.clipped=true;continue;}
                if(c->second.tile!=s.tile || c->second.sub!=actual.sub || c->second.level!=node.p.datum+actual.z
                    || c->second.ramp!=actual.ramp)node.complete=false;
            }
            owners[key]=static_cast<int>(nodes.size());nodes.push_back(node);
        }
        const auto root=owners.find(wanted);if(root==owners.end())return false;
        if(!nodes[root->second].complete || nodes[root->second].clipped)return false;
        struct End {int owner;Port port;};
        std::map<PortKey,std::vector<End>> ports;
        for(size_t i=0;i<nodes.size();++i)if(nodes[i].complete) {
            const auto& n=nodes[i];
            for(auto p:n.shape->ports)if(p.domain==Domain::Cliff) {
                p.x+=n.p.x;p.y+=n.p.y;p.datum+=n.p.datum;
                ports[{p.x,p.y,p.dir,p.side,p.datum}].push_back({static_cast<int>(i),p});
            }
        }
        constexpr int dx[4]={0,1,0,-1},dy[4]={-1,0,1,0};
        std::vector<int> connected{root->second};std::set<int> visited{root->second};bool reachesCap=false;
        for(size_t i=0;i<connected.size();++i) {
            const auto& n=nodes[connected[i]];
            reachesCap|=n.shape->kind==Kind::Waterfall && (n.shape->slot==1 || n.shape->slot==4);
            for(auto p:n.shape->ports)if(p.domain==Domain::Cliff) {
                p.x+=n.p.x;p.y+=n.p.y;p.datum+=n.p.datum;
                const auto here=ports.find({p.x,p.y,p.dir,p.side,p.datum});
                if(here==ports.end() || here->second.size()!=1)return false;
                const XY at{p.x+dx[p.dir],p.y+dy[p.dir]};
                if(!scene.cells.count(at))continue; // Native images may clip at the actual diamond boundary.
                const auto mate=ports.find({at.first,at.second,p.dir^2,p.side,p.datum});
                if(mate==ports.end() || mate->second.size()!=1)return false;
                const auto& end=mate->second.front();
                if(end.owner==connected[i] || !CompatibleCliffPorts(*n.shape,p,*nodes[end.owner].shape,end.port))return false;
                if(visited.insert(end.owner).second)connected.push_back(end.owner);
            }
        }
        if(!reachesCap)return false;

        // Check real exterior ground, not just a complete rock image. The
        // nearest oriented segment handles the tight C2/C39/C38 turns without
        // extending one straight facade through the next legitimate corner.
        struct Segment {double ax,ay,vx,vy,high;int datum;};std::vector<Segment> segments;
        for(int id:connected) {
            const auto& n=nodes[id];
            if(n.shape->kind!=Kind::Cliff && n.shape->kind!=Kind::WaterCliff)continue;
            std::vector<Port> ends;
            for(const auto& p:n.shape->ports)if(p.domain==Domain::Cliff)ends.push_back(p);
            if(ends.size()!=2 || ends[0].datum!=ends[1].datum)continue;
            const auto& a=ends[0];const auto& b=ends[1];
            const double ax=n.p.x+a.x+0.5*dx[a.dir],ay=n.p.y+a.y+0.5*dy[a.dir];
            const double vx=n.p.x+b.x+0.5*dx[b.dir]-ax,vy=n.p.y+b.y+0.5*dy[b.dir]-ay;
            const int hx=a.dir%2?0:(a.side==1?-1:1),hy=a.dir%2?(a.side==1?-1:1):0;
            if(vx*vx+vy*vy>0)segments.push_back({ax,ay,vx,vy,vx*hy-vy*hx,n.p.datum+a.datum});
        }
        const auto& target=nodes[root->second];bool highGround=false,lowGround=false;
        for(int yy=target.p.y-2;yy<target.p.y+target.shape->height+2;++yy)
        for(int xx=target.p.x-2;xx<target.p.x+target.shape->width+2;++xx) {
            const auto* c=map.GetCellAt(xx,yy);if(!c || c->SlopeIndex>=19)continue;
            const auto s=scene.shapes.find(c->IsoTileTypeIndex);
            if(s!=scene.shapes.end() && s->second.kind!=Kind::Ground)continue;
            const auto* f=map.TileCellAttrAt(c->IsoTileTypeIndex==65535?0:c->IsoTileTypeIndex,c->Height);
            if(!f || !f->hasFrame || f->terrainType==15 || map.IsRampArtCell(c) || map.IsWaterTile(c) || map.IsShoreTile(c))continue;
            double best=4.000001;int side=-1;bool ambiguous=false;
            for(const auto& line:segments) {
                if(line.datum!=target.p.datum)continue;
                const double length=line.vx*line.vx+line.vy*line.vy;
                const double t=(std::max)(0.0,(std::min)(1.0,((xx-line.ax)*line.vx+(yy-line.ay)*line.vy)/length));
                const double qx=xx-line.ax-t*line.vx,qy=yy-line.ay-t*line.vy,distance=qx*qx+qy*qy;
                const double cross=line.vx*(yy-line.ay)-line.vy*(xx-line.ax);
                if(std::abs(cross)<1e-6 || distance>best+1e-6)continue;
                const int expected=cross*line.high>0?1:0;
                if(distance<best-1e-6){best=distance;side=expected;ambiguous=false;}
                else if(side!=expected)ambiguous=true;
            }
            if(side<0 || ambiguous)continue;
            const int low=(std::min)({CornerHeight(c,0),CornerHeight(c,1),CornerHeight(c,2),CornerHeight(c,3)});
            const int high=(std::max)({CornerHeight(c,0),CornerHeight(c,1),CornerHeight(c,2),CornerHeight(c,3)});
            if(side) {
                if(high<=target.p.datum)return false;
                highGround|=low>=target.p.datum+4;
            } else {
                if(low>=target.p.datum+4)return false;
                lowGround|=high==target.p.datum;
            }
        }
        return highGround && lowGround;
    }

    void OriginalWaterfallFootRole()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(44359937,0,100,60);
        cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"the original waterfall-foot role fixture initializes");LoadRampAttrs(*map);
        const auto load=[&](const char* name) {
            const auto path=rampDir.parent_path().parent_path().parent_path()/"MapGenerator/Tests/Fixtures/WaterfallTopology"/name;
            std::ifstream input(path);Check(static_cast<bool>(input),"the immutable six-column waterfall terrain is available");
            map->terrainObjects_.clear();map->structures_.clear();map->startingPoints_.clear();map->baseLevel_=0;
            map->decorativeTerrain_.assign(static_cast<size_t>(map->size_.workSide)*map->size_.workSide,0);
            size_t expected=0;ForCells(*map,[&](MapCell* c,int,int){++expected;c->IsoTileTypeIndex=0;c->Height=c->Level=c->SlopeIndex=0;c->OverlayTypeIndex=-1;c->AltFlags=0;});
            int x,y,t,sub,z,ramp;size_t count=0;
            while(input>>x>>y>>t>>sub>>z>>ramp) {
                auto* c=map->GetCellAt(x,y);Check(c!=nullptr,"each historical waterfall cell lies in the original map diamond");
                if(!c)continue;++count;c->IsoTileTypeIndex=t;c->Height=sub;c->Level=z;c->SlopeIndex=ramp;
            }
            Check(input.eof() && count==expected,"the entire original final or valid regional layout loads without changing its format");
        };
        load("44359937-original-final.txt");
        const auto* original=map->GetCellAt(195,160);
        Check(original->IsoTileTypeIndex==map->shoreTileIndex_+1 && original->Height==1 && original->Level==0
            && map->GetCellAt(195,161)->Level==4,"the exact original C2 low foot remains surrounded by the old upper platform");
        const auto before=map->AuditTerrainConnections();
        for(const auto xy:{MapGenConnections::XY{194,160},MapGenConnections::XY{197,160}})
            Check(std::any_of(before.issues.begin(),before.issues.end(),[&](const MapGenConnections::Issue& i){return i.hard && i.code=="cliff_port" && i.x==xy.first && i.y==xy.second;}),
                "both original disconnected cliff mouths remain independent negative controls");
        Check(!WaterfallFootHasValidRole(*map,195,160),"a complete old C2 inside the upper plane with an open cliff chain is rejected");

        load("44359937-valid-regions.txt");
        Check(map->GetCellAt(195,160)->Level==0 && map->GetCellAt(195,161)->Level==0,
            "the alternate native C2 role retains its real exterior lower ground");
        Check(WaterfallFootHasValidRole(*map,195,160),"a complete paired native facade reaches its waterfall cap with true high and low exterior ground");
        auto* top=map->GetCellAt(195,159);const MapCell savedTop=*top;top->Level=0;
        Check(!WaterfallFootHasValidRole(*map,195,160),"a lower foot cannot hide an inconsistent native upper frame");*top=savedTop;
        auto* exterior=map->GetCellAt(195,161);const MapCell savedExterior=*exterior;exterior->Level=4;
        Check(!WaterfallFootHasValidRole(*map,195,160),"paired ports and complete rock cannot hide upper ground on the actual low side");*exterior=savedExterior;
        auto* link=map->GetCellAt(195,157);const MapCell savedLink=*link;link->IsoTileTypeIndex=0;link->Height=0;
        Check(!WaterfallFootHasValidRole(*map,195,160),"the role requires a real paired path to a complete native waterfall cap");*link=savedLink;
        Check(WaterfallFootHasValidRole(*map,195,160),"restoring the immutable positive control restores its valid facade role");
        auto* ground=map->GetCellAt(195,160);const MapCell savedGround=*ground;
        ground->IsoTileTypeIndex=0;ground->Height=ground->SlopeIndex=0;ground->Level=4;
        Check(WaterfallFootHasValidRole(*map,195,160),"an actual upper ground cell retains the original four-level requirement");
        ground->Level=0;
        Check(!WaterfallFootHasValidRole(*map,195,160),"ordinary low ground cannot replace the original upper-ground requirement");*ground=savedGround;
    }
