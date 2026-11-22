    void AuditStorageBoundaries()
    {
        using namespace MapGenConnections;
        Snapshot source;
        Shape water;water.tile=10000;water.kind=Kind::Water;water.width=water.height=2;
        water.frames={{0,0,0,0,0,9},{1,0,1,0,0,9},{0,1,2,0,0,9},{1,1,3,0,0,9}};
        source.shapes[water.tile]=water;
        Check(CheckScene(source).pieces.empty() && CheckScene(source).HardErrors()==0,"empty snapshots have no invented owners");
        const int levels[][4]={{2,4,4,2},{4,2,4,2},{7,2,7,7},{7,7,2,7},{3,3,3,3},{2,2,4,4},{4,4,2,2},{0,1,2,3}};
        const int datums[]={2,2,7,7,3,2,2,0};
        const auto same=[](const Audit& a,const Audit& b) {
            if(a.Json()!=b.Json() || a.pieces.size()!=b.pieces.size())return false;
            for(size_t i=0;i<a.pieces.size();++i) {
                const auto& p=a.pieces[i];const auto& q=b.pieces[i];
                if(std::tie(p.x,p.y,p.tile,p.datum,p.complete)!=std::tie(q.x,q.y,q.tile,q.datum,q.complete))return false;
            }
            return true;
        };
        for(size_t pattern=0;pattern<std::size(levels);++pattern) {
            source.cells.clear();
            for(const auto& f:water.frames)source.cells[{-5+f.x,-4+f.y}]={water.tile,f.sub,levels[pattern][f.sub],0};
            const auto ordered=CheckScene(source);
            const auto indexed=Crop(source,-5,-4,-4,-3);
            const auto dense=CheckScene(indexed);
            Check(same(ordered,dense),"bulk-indexed and directly inserted cells retain the same native audit");
            Check(dense.pieces.size()==1 && dense.pieces[0].datum==datums[pattern],"native owner datum uses the majority and the lowest level for ties");
            const int mismatch=static_cast<int>(std::count_if(std::begin(levels[pattern]),std::end(levels[pattern]),[&](int z){return z!=datums[pattern];}));
            Check(dense.Count("frame_height")==mismatch,"every dissenting native subframe retains its height error");
            auto sparse=indexed;sparse.cells[{1000000000,-1000000000}]={0,0,0,0};
            Check(same(dense,CheckScene(sparse)),"a distant ordinary cell cannot change native owners or ordered diagnostics");
            auto holes=indexed;holes.cells.erase({-4,-3});
            auto sparseHoles=holes;sparseHoles.cells[{-1000000000,1000000000}]={0,0,0,0};
            Check(same(CheckScene(holes),CheckScene(sparseHoles)),"holes and negative coordinates produce the same diagnostics in bounded and sparse snapshots");
        }
        auto overlap=source;overlap.cells.clear();
        Shape first=water;first.tile=10001;first.kind=Kind::Cliff;
        Shape second=first;second.tile=10002;
        overlap.shapes[first.tile]=first;overlap.shapes[second.tile]=second;
        overlap.cells[{0,0}]={first.tile,0,0,0};overlap.cells[{1,0}]={second.tile,1,0,0};
        const auto audit=CheckScene(overlap);
        Check(audit.pieces.size()==2 && audit.Count("effective_cell_overlap")==2,"overlapping partial images retain both original owners and collision diagnostics");
        for(const auto& issue:audit.issues)if(issue.code=="effective_cell_overlap")
            Check(issue.tile==second.tile && issue.otherTile==first.tile && issue.piece==1,"the first ordered native owner remains the collision witness");
        overlap.cells[{1000000000,-1000000000}]={0,0,0,0};
        Check(same(audit,CheckScene(overlap)),"sparse storage preserves first-owner collision evidence and issue order");
    }
