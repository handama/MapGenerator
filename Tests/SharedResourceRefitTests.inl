    void SharedResourceApproachRefit()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map, 62111076);
        LoadTheaterFixture(*map, 0);
        map->terrainObjects_.clear();
        map->structures_.clear();
        ForCells(*map,[&](MapCell* cell,int x,int y) {
            cell->IsoTileTypeIndex = 0;
            cell->Height = cell->Level = cell->SlopeIndex = 0;
            cell->OverlayTypeIndex = -1;
            cell->OverlayData = 0;
            cell->AltFlags = 0;
            map->WorkAt(x,y).Byte(69) = 0;
        });
        const int mid = map->size_.mapWidth;
        map->startingPoints_ = {{0,{static_cast<short>(mid-10),static_cast<short>(mid)}},
                                {1,{static_cast<short>(mid+10),static_cast<short>(mid)}}};
        const int side = map->size_.workSide;
        map->resourceOwners_.assign(static_cast<size_t>(side)*side,0);
        for (int x : {mid+4,mid+5,mid+6}) {
            auto* cell = map->GetCellAt(x,mid);
            cell->OverlayTypeIndex = 102;
            cell->OverlayData = 5;
            map->resourceOwners_[x+side*mid] = 3;
        }
        // A neighboring field with a different owner must not be crossed.
        auto* foreign = map->GetCellAt(mid+3,mid);
        foreign->OverlayTypeIndex = 102;
        foreign->OverlayData = 5;
        map->resourceOwners_[mid+3+side*mid] = 1;
        map->resourceApproaches_ = {{{mid+5,mid},3}};
        const auto scene = map->CaptureTerrainConnections();
        const auto owners = map->resourceOwners_;
        Check(!map->PreservesSharedResourceRoutes(scene,{}),
            "the original shared approach exceeds the route-distance tolerance");
        Check(!map->RefitSharedResources(scene),
            "moving only the approach does not re-place mineral deposits");
        Check(map->resourceApproaches_.front().first == MapGenConnections::XY{mid+4,mid},
            "the shared approach moves within its own connected field to the first fair cell");
        Check(map->resourceOwners_ == owners && map->PreservesSharedResourceRoutes(scene,{}),
            "owners and mineral yields remain unchanged and both routes satisfy the original tolerance");
        for (int x : {mid+3,mid+4,mid+5,mid+6}) {
            const auto* cell = map->GetCellAt(x,mid);
            Check(cell->OverlayTypeIndex == 102 && cell->OverlayData == 5,
                "the mineral cells and their exact value are preserved");
        }
    }
