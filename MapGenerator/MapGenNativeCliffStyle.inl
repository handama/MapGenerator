namespace
{
    using namespace MapGenConnections;

    // Path search can leave pairs of one-cell strips. Shift one join inside
    // a run of wide strips to break its repetition without creating a new
    // pair of short strips. Both edits keep the supporting surface and ports.
    int CompactNativeStrips(Snapshot& scene, Audit& before, unsigned seed, bool shore = false,
                            bool preservesReservation = false, bool varyLongRuns = true,
                            const Snapshot* beforeDecoration = nullptr)
    {
        const auto stripOf = [shore](const Shape& shape) {
            return (shape.kind == Kind::Shore) == shore ? StraightStrip(shape.kind,shape.slot) : NativeStraightStrip{};
        };
        // Only a narrow strip can pair with a second piece of the same
        // tile and datum. Keep the other terrain out of this lookup.
        std::map<std::tuple<int,int,int,int>,int> narrowAnchors;
        std::map<XY,int> strips;
        std::vector<int> straightPieces;
        for(size_t i=0;i<before.pieces.size();++i) {
            const auto& p=before.pieces[i];
            if (!p.complete) continue;
            const auto& shape = scene.shapes.at(p.tile);
            const auto strip = stripOf(shape);
            if (!strip.wide) continue;
            if (beforeDecoration && std::any_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& frame) {
                const auto original = beforeDecoration->cells.find({p.x+frame.x,p.y+frame.y});
                return original == beforeDecoration->cells.end()
                    || (original->second.tile == p.tile && original->second.sub == frame.sub);
            })) continue;
            const int id = static_cast<int>(i);
            strips[{p.x,p.y}] = id;
            straightPieces.push_back(id);
            if (shape.slot == strip.narrow) narrowAnchors[{p.x,p.y,p.tile,p.datum}] = id;
        }
        if (strips.empty()) return 0;
        auto trial=scene;std::set<int> consumed;int changed=0;
        std::vector<XY> repeated;
        const auto gather = [&](const auto& runs) {
            for (const auto& run : runs) if (run.repeatedGeometry) repeated.push_back(run.at);
        };
        if (varyLongRuns) {
            if (shore) gather(ShoreStyleRuns(scene,before));
            else gather(CliffStyleRuns(scene,before));
        }
        for (const auto at : repeated) {
            const auto found = strips.find(at);
            if (found == strips.end()) continue;
            const auto& p = before.pieces[found->second];
            const auto& shape = scene.shapes.at(p.tile);
            const auto strip = stripOf(shape);
            if (shape.slot == strip.narrow || consumed.count(found->second)) continue;
            const int tile = p.tile-shape.slot+strip.narrow;
            const auto narrow = scene.shapes.find(tile);
            if (narrow == scene.shapes.end() || narrow->second.frames.empty()) continue;
            const auto next = strips.find({p.x + 2 * strip.dx, p.y + 2 * strip.dy});
            if (next == strips.end() || consumed.count(next->second)) continue;
            const auto& q = before.pieces[next->second];
            const auto& nextShape = scene.shapes.at(q.tile);
            if (q.datum != p.datum || nextShape.kind != shape.kind
                || nextShape.slot < strip.wide || nextShape.slot >= strip.wide + 3) continue;
            const auto hasShortNeighbor = [&](int step) {
                const auto neighbor = trial.cells.find({p.x + step * strip.dx, p.y + step * strip.dy});
                return neighbor != trial.cells.end() && neighbor->second.tile == tile && !neighbor->second.sub
                    && neighbor->second.level == p.datum + narrow->second.frames.front().z;
            };
            if (shore) {
                const auto previous = strips.find({p.x - 2 * strip.dx, p.y - 2 * strip.dy});
                if (previous != strips.end() && !consumed.count(previous->second)) {
                    const auto& a = before.pieces[previous->second];
                    const auto& art = scene.shapes.at(a.tile);
                    if (a.datum == p.datum && art.kind == shape.kind
                        && art.slot >= strip.wide && art.slot < strip.wide + 3) {
                        const auto at = [&](int distance, int piece) {
                            return Placement{a.x+distance*strip.dx,a.y+distance*strip.dy,piece,p.datum,true};
                        };
                        // A wide triplet has room for two short frames,
                        // even beside an existing short frame at one end.
                        // Reuse only exact surface-compatible native art.
                        bool reframed = false;
                        if (!hasShortNeighbor(-3))
                            reframed = ReframeNativeStrip(trial,{a,p,q},
                                {at(0,tile),at(1,a.tile),at(3,tile),at(4,q.tile)},preservesReservation);
                        if (!reframed && !hasShortNeighbor(4))
                            reframed = ReframeNativeStrip(trial,{a,p,q},
                                {at(0,a.tile),at(2,tile),at(3,q.tile),at(5,tile)},preservesReservation);
                        if (reframed) {
                            consumed.insert(previous->second);
                            consumed.insert(found->second);
                            consumed.insert(next->second);
                            ++changed;
                            continue;
                        }
                    }
                }
            }
            if (hasShortNeighbor(-1) || hasShortNeighbor(4)) continue;
            if (!ReframeNativeStrip(trial, {p, q}, {{p.x, p.y, tile, p.datum, true},
                {p.x + strip.dx, p.y + strip.dy, p.tile, p.datum, true},
                {q.x + strip.dx, q.y + strip.dy, tile, p.datum, true}},preservesReservation)) continue;
            consumed.insert(found->second);
            consumed.insert(next->second);
            ++changed;
        }
        const auto tryWideArt = [&](const Placement& p, const Shape& shape, NativeStraightStrip strip,
                                    std::initializer_list<Placement> old) {
            const unsigned variant = RandomMapGenerator::CoordHash(p.x,p.y,seed ^ 0xD021u)%3;
            for (unsigned step = 0; step < 3; ++step) {
                auto replacement = p;
                replacement.tile = p.tile-shape.slot+strip.wide+static_cast<int>((variant+step)%3);
                const auto art = trial.shapes.find(replacement.tile);
                if (art == trial.shapes.end() || art->second.kind != shape.kind || RepeatsWideStripArt(trial,replacement)) continue;
                if (ReframeNativeStrip(trial,old,{replacement},preservesReservation)) return true;
            }
            return false;
        };
        for(const int i : straightPieces) {
            const auto& p=before.pieces[i];const auto& shape=scene.shapes.at(p.tile);
            const auto strip = stripOf(shape);
            if(consumed.count(i)) continue;
            if (shape.slot != strip.narrow) {
                if (RepeatsWideStripArt(trial,p) && tryWideArt(p,shape,strip,{p})) ++changed;
                continue;
            }
            const auto next=narrowAnchors.find({p.x+strip.dx,p.y+strip.dy,p.tile,p.datum});
            if(next==narrowAnchors.end() || consumed.count(next->second))continue;
            const auto& q=before.pieces[next->second];
            if (!tryWideArt(p,shape,strip,{p,q})) continue;
            consumed.insert(i);consumed.insert(next->second);++changed;
        }
        if(!changed)return 0;
        auto after=Check(trial);
        // Whole-map retiling may reframe reserved strips. Each edited cell
        // has already kept its terrain, elevation, ramp and exterior ports.
        std::optional<Snapshot> proofSource;
        if (preservesReservation) for (const auto& [at,cell] : scene.cells) {
            if (!cell.locked) continue;
            const auto& revised = trial.cells.at(at);
            if (cell.tile == revised.tile && cell.sub == revised.sub) continue;
            if (!proofSource) proofSource = scene;
            proofSource->cells.at(at).locked = false;
        }
        if(!PreservesHardConstraints(proofSource ? *proofSource : scene,trial,before,after)
            || !PreservesLandAccess(scene,trial))return 0;
        scene=std::move(trial);
        before=std::move(after);
        return changed;
    }

    int CompactRegionalStrips(Snapshot& scene, Audit& proof, unsigned seed, bool preservesReservation)
    {
        const int cliffs = CompactNativeStrips(scene,proof,seed,false,preservesReservation,false);
        const int shores = CompactNativeStrips(scene,proof,seed,true,preservesReservation);
        return cliffs + shores;
    }
}

void RandomMapGenerator::FinishNativeStraightStrips()
{
    using namespace MapGenConnections;
    auto scene = CaptureTerrainConnections();
    auto proof = Check(scene);
    if (!CompactRegionalStrips(scene,proof,config_.mapRngSeed,!config_.editorSelection[0])) return;
    // Reframing keeps the material, elevation and outside ports. Retain
    // the reservations and decoration marks owned by the original cells.
    for (const auto& [at,frame] : scene.cells) {
        auto* cell = GetCellAt(at.first,at.second);
        if (cell->IsoTileTypeIndex == frame.tile && cell->Height == frame.sub) continue;
        cell->IsoTileTypeIndex = frame.tile;
        cell->Height = static_cast<uint8_t>(frame.sub);
    }
}

bool RandomMapGenerator::FinishIslandShoreStrips(MapGenConnections::Snapshot& scene) const
{
    auto proof = MapGenConnections::Check(scene);
    return CompactNativeStrips(scene,proof,config_.mapRngSeed,true) != 0;
}

// Refine the final native port chain, including shared backs and wet faces.
int RandomMapGenerator::RefineCliffContours(bool repairOnly)
{
    return RefineCliffContours(repairOnly ? CliffContourPass::Repair : CliffContourPass::Vary);
}

int RandomMapGenerator::RefineCliffContours(CliffContourPass pass)
{
    using namespace MapGenConnections;
    if(!cellSlots_ || (!globalOptions_.cliffDensity && pass!=CliffContourPass::CliffDirection
        && pass!=CliffContourPass::CornerRepeats))return 0;
    auto scene = CaptureTerrainConnections();
    auto audit = Check(scene);
    const auto initial=pass==CliffContourPass::RegionExamples ? std::optional<Snapshot>(scene) : std::nullopt;
    std::function<bool(const Snapshot&)> accepts;
    int protectedPatchRejections = 0;
    if (!earlyContourPatches_.empty()) {
        // Check each edit against the retained landforms. Otherwise one
        // incompatible repair can discard all the unrelated, valid edits
        // when this pass hands off its finished terrain.
        accepts = [&](const Snapshot& candidate) {
            if (ContourPatchRegression(candidate,earlyContourPatches_).code.empty()) return true;
            ++protectedPatchRejections;
            return false;
        };
    }
    int changed = RefineCliffContours(scene, audit, pass, accepts, !audit.HardErrors());
    if (pass == CliffContourPass::CornerRepeats) {
        // Reuse the as-fitted image inventory and publish corners and
        // straight pieces together, while the plan still owns the coast.
        changed += CompactRegionalStrips(scene,audit,config_.mapRngSeed,!config_.editorSelection[0]);
    }
    if (pass == CliffContourPass::CliffDirection && MapGenTiming::DetailEnabled())
        std::printf("CLIFF-DIRECTION-PASS applied=%d protected-patch-rejects=%d\n",changed,protectedPatchRejections);
    if (!changed) return 0;
    if(!ContourPatchRegression(scene,earlyContourPatches_).code.empty()) return 0;
    if(initial) RecordContourPatches(*initial,scene,Domain::Cliff,earlyContourPatches_);
    const auto native = [](const Cell& cell) { return std::tie(cell.tile,cell.sub,cell.level,cell.ramp); };
    auto previous = initial ? initial->cells.begin() : TerrainCells::const_iterator{};
    for (const auto& entry : scene.cells) {
        const auto& next = entry.second;
        // Region examples already retain the input plane for contour proof.
        // Its coordinates stay in order, so unedited cells need no map lookup.
        if (initial && native((previous++)->second) == native(next)) continue;
        auto* cell = GetCellAt(entry.first.first,entry.first.second);
        if (std::tie(cell->IsoTileTypeIndex,cell->Height,cell->Level,cell->SlopeIndex) == native(next)) continue;
        cell->IsoTileTypeIndex = next.tile;
        cell->Height = static_cast<uint8_t>(next.sub);
        cell->Level = next.level;
        cell->SlopeIndex = static_cast<uint8_t>(next.ramp);
    }
    connectionRefineValid_[0] = connectionRefineValid_[1] = false;
    return changed;
}

int RandomMapGenerator::RefineCliffContours(Snapshot& scene, Audit& audit, CliffContourPass pass,
    const std::function<bool(const Snapshot&)>& accepts, bool groupCliffAudits, bool proveMapWater) const
{
    const bool repairOnly = pass != CliffContourPass::Vary;
    const bool cornersOnly = pass == CliffContourPass::CornerRepeats;
    const bool cliffDirection = pass == CliffContourPass::CliffDirection;
    constexpr int directionLimit = MapGenPathStyle::NativeCliffDirectionLimit;
    const bool finishedMap = pass == CliffContourPass::Finish;
    const bool regionExamples = pass == CliffContourPass::RegionExamples;
    const bool publishedStyle = finishedMap || regionExamples || cornersOnly;
    const double gain = config_.CliffWave();
    // Native island recipes use a self-contained canvas. The map-wide
    // river and valley witnesses only apply after that canvas is placed.
    const bool placedOnMap = scene.mapWidth > 0 && scene.mapHeight > 0;
    std::map<int,std::vector<int>> retainedWaterComponents;
    std::optional<RiverFallFlow> retainedWaterfallFlow;
    // Exact compaction can remove repeats without changing the contour.
    // Run it even on short walls and again after edits that add new strips.
    const auto compact = [&] { return CompactNativeStrips(scene,audit,config_.mapRngSeed); };
    const int compactedBefore = cornersOnly || regionExamples || cliffDirection ? 0 : compact();
    if (gain == 0. && !cliffDirection && !cornersOnly) return compactedBefore;
    const auto directionDebt = [](const std::vector<NativeDirectionRun>& runs, int limit) {
        double excess = 0.;
        for (const auto& run : runs) excess += run.length-limit;
        return excess;
    };
    RampFlankPairs fixedCrossings;
    auto cliffRuns = cliffDirection ? CliffDirectionRuns(scene,audit,&fixedCrossings) : std::vector<NativeDirectionRun>{};
    if (cliffDirection && directionDebt(cliffRuns,directionLimit) <= 0.) return 0;
    // A wet cliff edit can change the neighboring ordinary shore. Cache
    // its distinct direction check until a terrain edit is committed.
    std::optional<double> otherDirectionDebt;
    const auto measureExcess=[](const std::vector<CliffStyleRun>& runs) {
        double total=0;
        for (const auto& run : runs)
            total += run.directionPenalty ? 1 : run.length - run.limit;
        return total;
    };
    const auto countCornerRepeats = [](const std::vector<CliffStyleRun>& runs) {
        return std::count_if(runs.begin(), runs.end(), [](const CliffStyleRun& run) { return run.repeatedCorners; });
    };
    const auto collectShoulders = [&](std::vector<CliffStyleRun>& runs) {
        std::set<CliffShoulderPair> pairs;
        for (const auto& run : runs) if (run.adjacentShoulders) pairs.insert(*run.adjacentShoulders);
        // Report pairs in the review, but keep the shared scenic search's
        // original thresholds and budget. Short pairs have their own pass.
        if (regionExamples || finishedMap)
            runs.erase(std::remove_if(runs.begin(),runs.end(),[](const CliffStyleRun& run) {
                return run.adjacentShoulders.has_value();
            }),runs.end());
        return pairs;
    };
    const auto horizontalRepeatExcess = [](const std::vector<CliffStyleRun>& runs, bool wet) {
        double excess = 0;
        for (const auto& run : runs) if (wet ? run.horizontalWetRepeat : run.horizontalDryRepeat)
            excess += run.length - run.limit;
        return excess;
    };
    // The native placement search still fits the tighter geometry. On a
    // finished map, work from the same contour measurements as the audit.
    CliffStyleScorer styleScorer(publishedStyle);
    auto styleRuns = styleScorer.Score(scene, audit);
    auto remainingShoulders = collectShoulders(styleRuns);
    // Scenic relief and new ramp mouths may complete a pair of long arms
    // that did not exist at region construction time. Reuse the existing
    // finishing pass to inspect the actual wall after those additions.
    const bool surveyContours=(finishedMap || regionExamples) && placedOnMap;
    const auto longStraight = [](const CliffStyleRun& run) {
        return run.acrossRamps || run.directionPenalty
            || (!run.repeatedGeometry && !run.repeatedCorners && !run.repeatedPattern
                && !run.horizontalDryRepeat && !run.horizontalWetRepeat && run.length >= 9);
    };
    const bool fitInlandStraights = regionExamples && placedOnMap && !UsesIslandWaterLayout(config_.landType)
        && size_.VisibleCellCount() >= 40000 && std::count_if(styleRuns.begin(),styleRuns.end(),longStraight) >= 3;
    // On large, crowded rims, both wide and short measured repeats benefit
    // from using the remaining clear shoulders before scenery is placed.
    const bool fitCrowdedRim = regionExamples && placedOnMap && size_.VisibleCellCount() >= 40000
        && styleRuns.size() >= 20;
    const bool crowdedWalls = publishedStyle && placedOnMap && size_.VisibleCellCount() >= 40000
        && std::count_if(styleRuns.begin(), styleRuns.end(), [](const CliffStyleRun& run) {
            return !run.repeatedGeometry && !run.repeatedCorners && !run.repeatedPattern && !run.directionPenalty
                && !run.horizontalWetRepeat && !run.horizontalDryRepeat;
        }) >= 6;
    const bool fitIslandRampSpans = regionExamples && placedOnMap && size_.VisibleCellCount() >= 40000
        && UsesIslandWaterLayout(config_.landType) && (waterAmount_ < 70 || crowdedWalls)
        && std::any_of(styleRuns.begin(),styleRuns.end(),[&](const CliffStyleRun& run) {
            return run.acrossRamps && (crowdedWalls || run.length >= 9);
        });
    const bool crowdedMainland = placedOnMap && config_.landType == RmLandType::Continent
        && size_.VisibleCellCount() >= 40000
        && ((regionExamples && styleRuns.size() >= 30) || (finishedMap && styleRuns.size() >= 14));
    auto remainingCorners = countCornerRepeats(styleRuns);
    double remainingWetRepeats = horizontalRepeatExcess(styleRuns,true);
    double remainingDryRepeats = horizontalRepeatExcess(styleRuns,false);
    double remainingExcess = measureExcess(styleRuns);
    const bool repairStyleRuns = remainingExcess > 1e-7;
    if ((cornersOnly && remainingShoulders.empty()) || (repairOnly && !repairStyleRuns && !surveyContours && !cliffDirection))
        return compactedBefore;
    const auto wet=[&](const Cell& c) {
        const auto s=scene.shapes.find(c.tile);if(s==scene.shapes.end())return false;
        if(s->second.kind==Kind::Water)return true;
        for(const auto& f:s->second.frames)if(f.sub==c.sub)
            return (s->second.kind==Kind::WaterCliff && f.z==0)
                || (s->second.kind==Kind::Shore && (f.terrain==9 || f.terrain==10));
        return false;
    };
    // A dry cliff variation cannot introduce the first water surface.
    const bool allowWetCliffs = (placedOnMap && !waterSourceCodes_.empty())
        || std::any_of(scene.cells.begin(), scene.cells.end(),
        [&](const auto& entry) { return wet(entry.second); });
    struct NativeShape {
        MicroCliffLink link;
        std::vector<Frame> frames;
        std::array<int,2> cliffPorts;
        int tile=0,geometry=0;
        int w=0,h=0;
        bool editable=false;
    };
    struct NativePiece {int x,y,slot,base;};
    std::vector<NativeShape> shapes(1);std::map<int,int> slots;
    MapGenShorePath::Controls control;control.cliffs=true;control.maxChanges=24;
    control.terrainWave=config_.CliffWaveProfile();
    control.offerLegacyWave=regionExamples && control.terrainWave.detail>0.;
    control.totalBudget=18000;control.arcBudget=600;control.maxDeviation=5.0;
    control.maxDirectionRun=MapGenPathStyle::NativeCliffDirectionLimit;
    control.maxGeometryRun=MapGenPathStyle::NativeCliffGeometryLimit;
    control.maxPatternRun=MapGenPathStyle::NativeCliffPatternLimit;
    std::map<std::vector<int>, int> geometryFamilies;
    std::vector<uint8_t> cornerGeometry;
    control.repairStyleRuns=repairStyleRuns;
    std::set<std::vector<int>> geometries;
    for(const auto& entry:scene.shapes) {
        const auto& s=entry.second;
        if (s.kind!=Kind::Cliff && s.kind!=Kind::WaterCliff) continue;
        std::array<int,2> cliffPorts{};
        int count=0;
        for (int i=0; i<static_cast<int>(s.ports.size()); ++i) {
            if (s.ports[i].domain != Domain::Cliff) continue;
            if (count<2) cliffPorts[count]=i;
            ++count;
        }
        if (count!=2) continue;
        const int slot=static_cast<int>(shapes.size());slots[entry.first]=slot;
        NativeShape shape;shape.tile=entry.first;shape.frames=s.frames;
        shape.cliffPorts=cliffPorts;
        shape.w=s.width;shape.h=s.height;
        shape.editable=s.ports.size()==2;
        std::vector<int> signature{static_cast<int>(s.kind)};
        for(int e=0;e<2;++e) {
            const auto& p=s.ports[cliffPorts[e]];shape.link.ends[e]={p.x,p.y,p.dir,p.side};
            signature.insert(signature.end(),{p.x,p.y,p.dir,p.side});
        }
        for(const auto& f:s.frames)signature.insert(signature.end(),{f.x,f.y,f.z,f.terrain});
        const auto family = geometryFamilies.emplace(MapGenPathStyle::NativeGeometry(s.ports,s.frames),
            static_cast<int>(geometryFamilies.size()));
        shape.geometry = family.first->second;
        if (family.second) cornerGeometry.push_back(MapGenPathStyle::CliffCorner(s.ports[cliffPorts[0]],s.ports[cliffPorts[1]]));
        if (shape.editable && (allowWetCliffs || s.kind != Kind::WaterCliff) && geometries.insert(signature).second)
            control.slots.push_back(slot);
        shapes.push_back(std::move(shape));
    }
    control.maximumSlot=static_cast<int>(shapes.size())-1;
    const auto keyOf = [](const Placement& p) { return std::make_tuple(p.x,p.y,p.tile); };
    using ImageKey = std::tuple<int,int,int>;
    using CellChange = std::tuple<XY,int,int,int,int,bool>;
    std::set<std::pair<int,std::vector<CellChange>>> examinedEdits;
    Audit cliffImages;
    for (const auto& piece : audit.pieces) {
        if (!piece.complete) continue;
        // The published scorer joins collinear walls across the native
        // ramp flanks. These fixed images survive every cliff edit and
        // must also be present in the incremental style proof.
        const auto& art=scene.shapes.at(piece.tile);
        if (art.kind==Kind::Ramp || std::any_of(art.ports.begin(),art.ports.end(),
                [](const Port& port) {return port.domain==Domain::Cliff;}))
            cliffImages.pieces.push_back(piece);
    }
    std::sort(cliffImages.pieces.begin(), cliffImages.pieces.end(), [&](const Placement& a, const Placement& b) {
        return keyOf(a) < keyOf(b);
    });
    const auto imageAt = [&](XY at, const Cell& cell) -> std::optional<Placement> {
        const auto slot = slots.find(cell.tile);
        if (slot == slots.end()) return std::nullopt;
        const auto& frames = shapes[slot->second].frames;
        for (const auto& frame : frames) if (frame.sub == cell.sub)
            return Placement{at.first-frame.x,at.second-frame.y,cell.tile,cell.level-frame.z};
        return std::nullopt;
    };
    const auto changedImages = [&](const Snapshot& trial, const std::vector<CellChange>& changes) {
        std::set<ImageKey> affected;
        std::map<ImageKey,Placement> replacements;
        for (const auto& change : changes) {
            const auto at = std::get<0>(change);
            const auto& prior = scene.cells.at(at);
            const auto& painted = trial.cells.at(at);
            if (std::tie(prior.tile,prior.sub,prior.level,prior.ramp)
                == std::tie(painted.tile,painted.sub,painted.level,painted.ramp)) continue;
            if (const auto old = imageAt(at,prior)) affected.insert(keyOf(*old));
            const auto image = imageAt(at,painted);
            if (!image) continue;
            const auto key = keyOf(*image);
            affected.insert(key);
            if (replacements.count(key)) continue;
            const auto& art = trial.shapes.at(image->tile);
            if (art.width < 1) continue;
            const bool complete = std::all_of(art.frames.begin(),art.frames.end(),[&](const Frame& frame) {
                const auto cell = trial.cells.find({image->x+frame.x,image->y+frame.y});
                return cell == trial.cells.end() ? OutsideMap(trial,{image->x+frame.x,image->y+frame.y})
                    : (cell->second.tile == image->tile && cell->second.sub == frame.sub
                    && cell->second.level == image->datum+frame.z && cell->second.ramp == frame.ramp);
            });
            if (complete) replacements.emplace(key,*image);
        }
        Audit images;
        images.pieces.reserve(cliffImages.pieces.size()+replacements.size());
        auto replacement = replacements.begin();
        auto removed = affected.begin();
        for (const auto& piece : cliffImages.pieces) {
            const auto key = keyOf(piece);
            while (replacement != replacements.end() && replacement->first < key) {
                images.pieces.push_back(replacement->second);
                ++replacement;
            }
            while (removed != affected.end() && *removed < key) ++removed;
            if (removed == affected.end() || *removed != key) images.pieces.push_back(piece);
        }
        for (; replacement != replacements.end(); ++replacement) images.pieces.push_back(replacement->second);
        return images;
    };
    std::vector<NativePiece> pieces;
    using PortKey=std::tuple<int,int,int,int,int>;
    std::map<PortKey,std::pair<int,int>> ports;
    std::map<PortKey,std::pair<const Shape*,const Port*>> fixedEnds;
    bool pathsCurrent = false;
    bool needsWholeAudit = false;
    const auto rebuildPaths=[&]() {
        if (pathsCurrent) return;
        pieces.clear();
        ports.clear();
        fixedEnds.clear();
        const auto addCliff = [&](const Placement& p, int slot) {
            const int id = static_cast<int>(pieces.size());
            pieces.push_back({p.x,p.y,slot,p.datum});
            for (int end = 0; end < 2; ++end) {
                const auto& port = shapes[slot].link.ends[end];
                ports[{p.x+port.x,p.y+port.y,port.dir,port.side,p.datum}] = {id,end};
            }
        };
        // Both editable walls and the fixed bridge, waterfall and ramp
        // ports are in the current cliff inventory. Ordinary water pieces
        // never supply a cliff port, even when they belong to a wet wall.
        for(const auto& p:cliffImages.pieces) {
            const auto slot = slots.find(p.tile);
            if (slot != slots.end()) {
                addCliff(p, slot->second);
                continue;
            }
            // A deferred edit can only replace dry cliff or ground cells.
            // These fixed ends are still current in the last complete audit.
            const auto& shape = scene.shapes.at(p.tile);
            if (shape.kind == Kind::HighBridge || shape.kind == Kind::Ramp || shape.kind == Kind::Waterfall)
                for (const auto& port : shape.ports) if (port.domain == Domain::Cliff)
                    fixedEnds.emplace(PortKey{p.x+port.x,p.y+port.y,port.dir,port.side,p.datum+port.datum},
                        std::make_pair(&shape,&port));
        }
        pathsCurrent = true;
    };
    rebuildPaths();
    const auto mateKey = [&](const NativePiece& p, int endIndex) {
        const auto& end = shapes[p.slot].link.ends[endIndex];
        return PortKey{p.x+end.x+MapGenShorePath::DX[end.dir],p.y+end.y+MapGenShorePath::DY[end.dir],
            end.dir^2,end.side,p.base};
    };
    const auto hasFixedMate = [&](int id, int e) {
        const auto& p = pieces[id];
        const auto found = fixedEnds.find(mateKey(p,e));
        if (found == fixedEnds.end()) return false;
        const auto& shape = shapes[p.slot];
        const auto& art = scene.shapes.at(shape.tile);
        return CompatibleCliffPorts(art,art.ports[shape.cliffPorts[e]],*found->second.first,*found->second.second);
    };
    const auto meetsRamp = [&](int id, int end) {
        const auto fixed = fixedEnds.find(mateKey(pieces[id],end));
        return fixed != fixedEnds.end() && fixed->second.first->kind == Kind::Ramp;
    };
    control.meetsRamp=meetsRamp;
    const auto next=[&](int id,int e) {
        const auto& shape=shapes[pieces[id].slot];
        const auto found=ports.find(mateKey(pieces[id],e));
        if (found==ports.end() || found->second.first==id) return std::pair<int,int>{-1,-1};
        const auto& peer=shapes[pieces[found->second.first].slot];
        const auto& a=scene.shapes.at(shape.tile);
        const auto& b=scene.shapes.at(peer.tile);
        return CompatibleCliffPorts(a,a.ports[shape.cliffPorts[e]],b,b.ports[peer.cliffPorts[found->second.second]])
            ? found->second : std::pair<int,int>{-1,-1};
    };
    const auto freeCell=[](const Cell& c) {
        // The map snapshot already locks the full elevated deck footprint.
        return !c.locked && !c.ramp && c.overlay < 0;
    };
    const auto stillPlaced=[&](const NativePiece& p, bool requireFree) {
        for(const auto& f:shapes[p.slot].frames) {
            const XY at{p.x+f.x,p.y+f.y};
            const auto found=scene.cells.find(at);
            if (found==scene.cells.end()) {
                if (requireFree || !OutsideMap(scene,at)) return false;
                continue;
            }
            const auto& c=found->second;
            if (requireFree && !freeCell(c)) return false;
            if(c.tile!=shapes[p.slot].tile || c.sub!=f.sub || c.level!=p.base+f.z)return false;
        }
        return true;
    };
    const auto holds=[&](const NativePiece& p) {
        return shapes[p.slot].editable && stillPlaced(p,true);
    };
    // A W23–W28 transition is pinned by its third port. Keep its
    // direction in the context used to measure a neighbouring edit.
    control.contextPiece=[&](int id) { return stillPlaced(pieces[id],false); };
    const auto eligible=[&](XY at,const std::set<XY>& old) {
        const auto cell=scene.cells.find(at);
        if(cell==scene.cells.end() || !freeCell(cell->second))return false;
        if(old.count(at))return true;
        const auto& c=cell->second;const auto s=scene.shapes.find(c.tile);
        return (s==scene.shapes.end() && !scene.roadShapes.count(c.tile))
            || (s!=scene.shapes.end() && s->second.kind==Kind::Water
                && ((s->second.slot>=9 && s->second.slot<=13) || (cliffDirection && s->second.slot<=6)));
    };
    control.placementFits=[&](int slot,int x,int y,const std::set<XY>&) {
        const auto& shape=scene.shapes.at(shapes[slot].tile);
        const bool wetFace=shape.kind==Kind::WaterCliff;
        bool reachesWater=false;
        for(const auto& f:shape.frames) {
            const auto& c=scene.cells.at({x+f.x,y+f.y});
            // A wet face and its neutral back caps may bow into water as one
            // contour. Even a shallow back detour needs a short visible face.
            // The complete footprint receives a separate water-route proof.
            if(wet(c) && f.z!=4 && (f.z>0 || shape.kind!=Kind::WaterCliff))return false;
            if (!wetFace || f.z || reachesWater) continue;
            reachesWater=wet(c);
            for (int d=0;d<4 && !reachesWater;++d) {
                const auto peer=scene.cells.find({x+f.x+MapGenShorePath::DX[d],y+f.y+MapGenShorePath::DY[d]});
                reachesWater=peer!=scene.cells.end() && wet(peer->second);
            }
        }
        // A wet face has a real water toe. Reject it in a dry contour
        // before searching for other pieces to close its invented pool.
        return !wetFace || reachesWater;
    };
    int rejected[5]={};
    int coastClosures=8;
    enum Step { MergeTurns, ExampleTurns, SearchArcs, DraftArc, CloseCoast, AuditWindow, AuditWhole, ScoreStyle,
        ProveWater, ProveRoutes, ProveWaterFeatures, FitDirection, ReadDirection, StepCount };
    static constexpr const char* steps[StepCount] = {"merge-turns", "example-turns", "search-arcs", "draft-arc", "close-coast",
        "audit-window", "audit-whole", "score-style", "prove-water", "prove-routes", "prove-water-features",
        "fit-direction", "read-direction"};
    using Timing = MapGenTiming::Breakdown<StepCount>;
    Timing timing("native-cliff-style", MapGenTiming::NextDetailId(), steps);
    enum class Edit { Search, Example, CornerSize, WetCornerSize, WetShoulder };
    struct LocalAuditWindow {
        Snapshot before;
        std::optional<Audit> proof;
        std::optional<std::vector<NativeDirectionRun>> cliffDirections, shoreDirections;
    };
    std::map<std::tuple<int,int,int,int>, LocalAuditWindow> localWindows;
    const auto areaWindow = [&](const std::set<XY>& area, int shoreRoom) -> LocalAuditWindow& {
        int left = area.begin()->first, top = area.begin()->second;
        int right = left, bottom = top;
        for (const auto at : area) {
            left = (std::min)(left, at.first);
            right = (std::max)(right, at.first);
            top = (std::min)(top, at.second);
            bottom = (std::max)(bottom, at.second);
        }
        const auto bounds = std::make_tuple(left-shoreRoom, top-shoreRoom, right+shoreRoom, bottom+shoreRoom);
        const auto found = localWindows.find(bounds);
        if (found != localWindows.end()) return found->second;
        // A cluster of alternative turns shares the same original crop.
        // Bound the temporary storage and discard it on a committed edit.
        constexpr size_t MaxLocalWindows = 32;
        if (localWindows.size() == MaxLocalWindows) localWindows.clear();
        auto before = ConnectionArea(scene, left-shoreRoom, top-shoreRoom, right+shoreRoom, bottom+shoreRoom);
        return localWindows.emplace(bounds, LocalAuditWindow{std::move(before), {}, {}, {}}).first->second;
    };
    const auto validLocalEdit = [&](LocalAuditWindow& window, const Snapshot& after, const NativePiece& start) {
        const Timing::Step measured(timing, AuditWindow);
        if (!window.proof) window.proof = Check(window.before);
        if (PreservesCliffDraft(window.before, after, *window.proof, false)) return true;
        ++rejected[2];
#if RMG_DEV
        if (rejected[2] <= 3 && GetEnvironmentVariableA("RMG_PROFILE_CONNECTIONS",nullptr,0)) {
            const auto check = Check(after);
            for (const auto& issue : check.issues) if (issue.hard)
                std::printf("NATIVE-CLIFF-REJECT arc=%d,%d code=%s at=%d,%d expected=%d actual=%d\n",
                    start.x,start.y,issue.code.c_str(),issue.x,issue.y,issue.expected,issue.actual);
        }
#endif
        return false;
    };
    auto trial = scene;
    struct CellEdit { XY at; Cell before, after; };
    std::vector<std::vector<CellEdit>> pendingProof;
    int deferredEdits = 0;
    const auto groupableCliffCell = [&](const Cell& cell) {
        if (cell.ramp || cell.overlay >= 0 || cell.waterfallPlane || cell.builtIsland) return false;
        const auto shape = scene.shapes.find(cell.tile);
        if (shape == scene.shapes.end()) return !scene.roadShapes.count(cell.tile);
        const auto kind = shape->second.kind;
        return kind == Kind::Water || kind == Kind::Shore
            || ((kind == Kind::Cliff || kind == Kind::WaterCliff) && slots.count(cell.tile) != 0);
    };
    const auto commit=[&](const std::vector<int>& ids,const std::vector<NativePiece>& path,const std::set<XY>& swept,
                          Edit edit=Edit::Search,bool macroImproved=false,bool legacyWave=false) {
        const Timing::Step measured(timing, DraftArc);
        const int base=path.front().base;std::set<XY> old,used,area=swept;
        for(int id:ids)for(const auto& f:shapes[pieces[id].slot].frames)old.emplace(pieces[id].x+f.x,pieces[id].y+f.y);
        for(const auto at:swept)if(!eligible(at,old)){++rejected[0];return false;}
        for(const auto at:old)area.insert(at);
        for(const auto& p:path)for(const auto& f:shapes[p.slot].frames) {
            const XY at{p.x+f.x,p.y+f.y};
            if(!eligible(at,old) || !used.insert(at).second){++rejected[0];return false;}
            area.insert(at);
            if(edit==Edit::Search)for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx)area.emplace(at.first+xx,at.second+yy);
        }
        std::set<XY> wetDonor;
        if (cliffDirection) for (const auto at : used) {
            const auto& cell = scene.cells.at(at);
            const auto found = scene.shapes.find(cell.tile);
            if (found == scene.shapes.end() || found->second.kind != Kind::Water || found->second.slot > 6) continue;
            const auto frame = std::find_if(found->second.frames.begin(),found->second.frames.end(),
                [&](const Frame& f) { return f.sub == cell.sub; });
            if (frame == found->second.frames.end()) return false;
            for (const auto& f : found->second.frames) {
                const XY peer{at.first-frame->x+f.x,at.second-frame->y+f.y};
                if (!eligible(peer,old)) return false;
                const auto& original = scene.cells.at(peer);
                if (original.tile != cell.tile || original.sub != f.sub || original.level != cell.level-frame->z+f.z)
                    return false;
                if (!used.count(peer)) wetDonor.insert(peer);
            }
        }
        area.insert(wetDonor.begin(),wetDonor.end());
        bool touchesWater = false;
        for (const auto at : old) for (int d=0;d<4 && !touchesWater;++d) {
            const auto cell=scene.cells.find({at.first+MapGenShorePath::DX[d],at.second+MapGenShorePath::DY[d]});
            touchesWater=cell!=scene.cells.end() && cell->second.level==base && wet(cell->second);
        }
        // A dry bend can consume the last row of ground between its toe
        // and the beach even if the old cliff did not touch the water.
        const bool toeNearBeach = (edit == Edit::Search || edit == Edit::Example)
            && std::any_of(path.begin(),path.end(),[&](const NativePiece& p) {
                const int tile = shapes[p.slot].tile;
                bool meetsShore = false;
                ForEachDryCliffApronCell(scene.shapes.at(tile),{p.x,p.y,tile,p.base},[&](XY at,int level) {
                    if (meetsShore || used.count(at)) return;
                    const auto cell = scene.cells.find(at);
                    if (cell == scene.cells.end() || cell->second.level != level) return;
                    const auto art = scene.shapes.find(cell->second.tile);
                    meetsShore = art != scene.shapes.end() && art->second.kind == Kind::Shore;
                });
                return meetsShore;
            });
        const bool closeCoast = toeNearBeach || (touchesWater && edit == Edit::Search);
        // A coast edit can move its neighbouring shore owners as well as
        // the cliff. Include the neighbouring native frames in its window.
        // The whole map only sees candidates that finish this local repair.
        constexpr int ShoreRepairRoom = 8;
        auto& window = areaWindow(area, closeCoast ? ShoreRepairRoom : 0);
        const auto& localBefore = window.before;
        auto draft = localBefore;
        for(const auto at:area) {
            if(used.count(at) || !eligible(at,old))continue;
            const auto& original=scene.cells.at(at);
            if (wetDonor.count(at)) {
                auto& cell = draft.cells.at(at);
                cell.tile = WaterFillTile();
                cell.sub = cell.ramp = 0;
                cell.sand = false;
                continue;
            }
            if(original.level!=base && original.level!=base+4){++rejected[0];return false;}
            if (edit==Edit::WetShoulder || edit==Edit::WetCornerSize) {
                // These native splices still cover the full height edge.
                // Unused upper frames become plateau floor and the old
                // wet feet become open water. No surrounding terrain needs
                // to be reassigned from the direction of a sparse frame.
                auto& cell=draft.cells.at(at);
                cell.tile=cell.level==base && wet(original) ? WaterFillTile() : 0;
                cell.sub=cell.ramp=0;
                cell.sand=false;
                continue;
            }
            double best=1e20;int level=original.level;bool water=wet(original),ambiguous=false;
            for(const auto& p:path) {
                const auto& s=shapes[p.slot];const auto& a=s.link.ends[0];const auto& b=s.link.ends[1];
                const double ax=p.x+a.x+.5*MapGenShorePath::DX[a.dir],ay=p.y+a.y+.5*MapGenShorePath::DY[a.dir];
                const double vx=b.x+.5*MapGenShorePath::DX[b.dir]-a.x-.5*MapGenShorePath::DX[a.dir];
                const double vy=b.y+.5*MapGenShorePath::DY[b.dir]-a.y-.5*MapGenShorePath::DY[a.dir],length=vx*vx+vy*vy;
                if(!length)continue;
                const int hx=a.dir%2?0:(a.side==1?-1:1),hy=a.dir%2?(a.side==1?-1:1):0;
                const double cross=vx*(at.second-ay)-vy*(at.first-ax);
                const double t=(std::max)(0.0,(std::min)(1.0,((at.first-ax)*vx+(at.second-ay)*vy)/length));
                const double d=std::hypot(at.first-ax-t*vx,at.second-ay-t*vy);
                if(d>best+1e-6 || std::abs(cross)<1e-6)continue;
                const int expected=base+(cross*(vx*hy-vy*hx)>0?4:0);
                if(d<best-1e-6) {
                    best=d;level=expected;ambiguous=false;
                    water=expected==base && (wet(original) || scene.shapes.at(s.tile).kind==Kind::WaterCliff);
                    // The shared back set also borders water. When that
                    // contour retreats, its vacated upper frames become the
                    // same low water plane as their existing wet neighbours.
                    if(expected==base && !water)for(int direction=0;direction<4;++direction) {
                        const auto neighbor=scene.cells.find({at.first+MapGenShorePath::DX[direction],at.second+MapGenShorePath::DY[direction]});
                        if(neighbor!=scene.cells.end() && neighbor->second.level==base && wet(neighbor->second))water=true;
                    }
                } else if(level!=expected)ambiguous=true;
            }
            if(ambiguous || best>6)continue;
            if(wet(original) && !water && level!=base+4){++rejected[1];return false;}
            auto& c=draft.cells.at(at);c.tile=water?WaterFillTile():0;c.sub=0;c.ramp=0;c.sand=false;c.level=level;
        }
        for(const auto& p:path)for(const auto& f:shapes[p.slot].frames) {
            const XY at{p.x+f.x,p.y+f.y};const auto& before=scene.cells.at(at);
            if(before.level!=base && before.level!=base+4){++rejected[0];return false;}
            auto& c=draft.cells.at(at);c.tile=shapes[p.slot].tile;c.sub=f.sub;c.level=base+f.z;c.ramp=0;c.sand=false;
        }
        if (closeCoast) {
            const Timing::Step measuredCoast(timing, CloseCoast);
            if (!CloseNativeCoastStyle(localBefore, draft, coastClosures)) { ++rejected[2]; return false; }
            for (const auto& entry : draft.cells) {
                const auto& before=localBefore.cells.at(entry.first);const auto& after=entry.second;
                if(std::tie(before.tile,before.sub,before.level,before.ramp)!=std::tie(after.tile,after.sub,after.level,after.ramp))area.insert(entry.first);
            }
        }
        std::vector<CellChange> changes;
        for (const auto at : area) {
            const auto cell = draft.cells.find(at);
            if (cell == draft.cells.end()) continue;
            const auto& prior = scene.cells.at(at);
            const auto& next = cell->second;
            if (std::tie(prior.tile,prior.sub,prior.level,prior.ramp,prior.sand)
                != std::tie(next.tile,next.sub,next.level,next.ramp,next.sand))
                changes.emplace_back(at,next.tile,next.sub,next.level,next.ramp,next.sand);
        }
        // An edit can only expose a new dry height edge at a changed cell or
        // its north or west neighbour, which is where the audit reports it.
        for (const auto& change : changes) {
            const auto [x,y] = std::get<0>(change);
            for (const auto at : {XY{x,y}, XY{x-1,y}, XY{x,y-1}}) {
                if (HasUnpaintedHeightEdge(draft, at) && !HasUnpaintedHeightEdge(localBefore, at)) {
                    ++rejected[2];
                    return false;
                }
            }
            for (const auto at : {XY{x,y}, XY{x-1,y}, XY{x+1,y}, XY{x,y-1}, XY{x,y+1}}) {
                if (TinyEnclosedCliffFloor(draft, at) && !TinyEnclosedCliffFloor(localBefore, at)) {
                    ++rejected[2];
                    return false;
                }
            }
        }
        // Rotations and example splices can yield the same painted footprint.
        if (changes.empty()) return false;
        auto examined = std::make_pair(base, changes);
        if (examinedEdits.count(examined) || !validLocalEdit(window, draft, path.front())) return false;
        examinedEdits.insert(std::move(examined));
        struct RestoreTrial {
            Snapshot& draft;
            const Snapshot& scene;
            const std::vector<CellChange>& changes;
            ~RestoreTrial() {
                for (const auto& change : changes) {
                    const auto at = std::get<0>(change);
                    draft.cells.at(at) = scene.cells.at(at);
                }
            }
        } restore{trial,scene,changes};
        for (const auto& change : changes) {
            const auto at = std::get<0>(change);
            trial.cells.at(at) = draft.cells.at(at);
        }
        // Native ports alone cannot see a bare stretch of bank. A visual
        // cliff edit must close the ground-to-water edge before it lands.
        if (!PreservesShoreCoverage(scene,trial,area)) { ++rejected[2]; return false; }
        const auto changesShore=[&] {
            const auto isCoast=[&](const Cell& c) {
                const auto art=scene.shapes.find(c.tile);
                return art!=scene.shapes.end() && (art->second.kind==Kind::Shore || art->second.kind==Kind::WaterCliff);
            };
            return std::any_of(changes.begin(),changes.end(),[&](const auto& change) {
                const auto at=std::get<0>(change);
                return isCoast(localBefore.cells.at(at)) || isCoast(draft.cells.at(at));
            });
        };
        std::optional<Audit> shoreProof;
        std::optional<Audit> nextImages;
        std::vector<NativeDirectionRun> nextCliffRuns;
        if (cliffDirection) {
            const Timing::Step measuredDirection(timing, ReadDirection);
            const bool mixed=std::any_of(ids.begin(),ids.end(),[&](int id) {
                return scene.shapes.at(shapes[pieces[id].slot].tile).kind==Kind::WaterCliff;
            }) || std::any_of(path.begin(),path.end(),[&](const NativePiece& p) {
                return scene.shapes.at(shapes[p.slot].tile).kind==Kind::WaterCliff;
            });
            const bool compareWater = mixed || (closeCoast && changesShore());
            if (!closeCoast && !mixed) {
                // Dry candidates can replace only ground and their own
                // complete wall images. Trace those changes with the fixed
                // ramp pairs before paying for the whole terrain audit.
                nextImages = changedImages(trial,changes);
            } else {
                shoreProof = Check(trial);
            }
            RampFlankPairs retained;
            nextCliffRuns = CliffDirectionRuns(trial,shoreProof ? *shoreProof : *nextImages,&retained);
            if(retained!=fixedCrossings) return false;
            if (directionDebt(nextCliffRuns,directionLimit)+1e-6 >= directionDebt(cliffRuns,directionLimit)) return false;
            if(compareWater) {
                const auto debt=[&](const Snapshot& s,const Audit& a) {
                    return directionDebt(WaterShoreDirectionRuns(s,a,false),WaterShoreDirectionLimit);
                };
                if(!otherDirectionDebt) otherDirectionDebt=debt(scene,audit);
                if(debt(trial,*shoreProof)>*otherDirectionDebt+1e-7) return false;
            }
        }
        auto nextRuns = [&] {
            const Timing::Step measuredStyle(timing, ScoreStyle);
            // Rebuild the chain order from the edited images, and score only
            // the complete contours that actually changed.
            if (!nextImages) nextImages = changedImages(trial,changes);
            return styleScorer.Score(trial,*nextImages);
        }();
        auto nextShoulders = collectShoulders(nextRuns);
        const double nextExcess = measureExcess(nextRuns);
        const auto nextCorners = countCornerRepeats(nextRuns);
        const double nextWetRepeats = horizontalRepeatExcess(nextRuns,true);
        const double nextDryRepeats = horizontalRepeatExcess(nextRuns,false);
        const bool exactCorner = edit == Edit::CornerSize || edit == Edit::WetCornerSize;
        if (cornersOnly || exactCorner) {
            // The pair identities, not the total score, catch a small pair
            // turning into a new large pair just outside the replaced arc.
            if (nextShoulders.size() >= remainingShoulders.size()
                || !std::includes(remainingShoulders.begin(),remainingShoulders.end(),nextShoulders.begin(),nextShoulders.end()))
                return false;
        }
        const bool fewerWarnings = publishedStyle && nextRuns.size() < styleRuns.size();
        if (!cliffDirection && ((!macroImproved && publishedStyle && nextRuns.size() > styleRuns.size())
            || nextWetRepeats > remainingWetRepeats || nextDryRepeats > remainingDryRepeats
            || nextCorners > remainingCorners || nextShoulders.size() > remainingShoulders.size())) return false;
        if (!cliffDirection && !macroImproved && !fewerWarnings && (nextExcess > remainingExcess + 1e-7
             || (repairStyleRuns && !exactCorner && !cornersOnly && !legacyWave && nextExcess >= remainingExcess - 1e-7))) return false;
        if (publishedStyle && !cliffDirection) {
            // Cliff style can reclose a beach or join straight relief to a
            // fixed ramp tread. Prove the actual directions before committing
            // the new geometry, so the following pass need not undo the work.
            // The crop includes native footprints and both adjoining reaches.
            const auto after=Check(draft);
            if (!window.cliffDirections)
                window.cliffDirections=CliffDirectionRuns(localBefore,*window.proof);
            if (!PreservesNativeDirections(*window.cliffDirections,CliffDirectionRuns(draft,after))) return false;
            if (changesShore()) {
                if (!window.shoreDirections)
                    window.shoreDirections=WaterShoreDirectionRuns(localBefore,*window.proof);
                if (!PreservesNativeDirections(*window.shoreDirections,WaterShoreDirectionRuns(draft,after))) return false;
            }
        }
        if (accepts && !accepts(trial)) return false;

        std::set<XY> consumed;
        for(const auto at:area) {
            const auto before=scene.cells.find(at),after=trial.cells.find(at);
            if(before!=scene.cells.end() && after!=trial.cells.end() && before->second.level==base
                && wet(before->second) && !wet(after->second))consumed.insert(at);
        }
        if (!consumed.empty()) {
            const Timing::Step measuredWater(timing, ProveWater);
            // The draft changes values only, so both snapshots share the
            // same coordinates and indices. Visit each wet cell once.
            std::vector<uint8_t> visited(scene.cells.size());
            const auto flood = [&](const TerrainCells& cells, size_t root) {
                std::fill(visited.begin(), visited.end(), uint8_t{0});
                std::vector<size_t> reached{root};
                visited[root] = 1;
                for (size_t i = 0; i < reached.size(); ++i) {
                    const auto at = (cells.begin() + reached[i])->first;
                    for (int direction = 0; direction < 4; ++direction) {
                        const auto cell = cells.find({at.first + MapGenShorePath::DX[direction],
                            at.second + MapGenShorePath::DY[direction]});
                        if (cell == cells.end()) continue;
                        const size_t index = cell - cells.begin();
                        if (visited[index] || cell->second.level != base || !wet(cell->second)) continue;
                        visited[index] = 1;
                        reached.push_back(index);
                    }
                }
                return reached;
            };
            while (!consumed.empty()) {
                const auto originalWater = flood(scene.cells, scene.cells.find(*consumed.begin()) - scene.cells.begin());
                for (auto it = consumed.begin(); it != consumed.end();) {
                    const size_t index = scene.cells.find(*it) - scene.cells.begin();
                    if (visited[index]) it = consumed.erase(it);
                    else ++it;
                }
                std::vector<size_t> remaining;
                for (const size_t index : originalWater)
                    if (wet((trial.cells.begin() + index)->second)) remaining.push_back(index);
                const size_t lost = originalWater.size() - remaining.size();
                if (remaining.empty() || lost > (std::max)(size_t{4}, originalWater.size() / 20)) {
                    ++rejected[1];
                    return false;
                }
                flood(trial.cells, *std::min_element(remaining.begin(), remaining.end()));
                if (std::any_of(remaining.begin(), remaining.end(), [&](size_t index) { return !visited[index]; })) {
                    ++rejected[1];
                    return false;
                }
            }
        }
        // Check the edited routes before preparing the full terrain proof.
        {
            const Timing::Step measuredRoutes(timing, ProveRoutes);
            const auto first = std::get<0>(changes.front());
            LandAccessWindow window{first.first,first.second,first.first,first.second};
            for (const auto& change : changes) {
                const auto [x,y] = std::get<0>(change);
                window.left = (std::min)(window.left,x);
                window.top = (std::min)(window.top,y);
                window.right = (std::max)(window.right,x);
                window.bottom = (std::max)(window.bottom,y);
            }
            if (!PreservesLandAccess(scene,trial,window)) { ++rejected[3]; return false; }
        }
        const auto keepsWaterCell = [&](const CellChange& change) {
            const auto at = std::get<0>(change);
            const auto& before = scene.cells.at(at);
            const auto& after = trial.cells.at(at);
            const bool wasWet = IsWetSurface(scene,before), isWet = IsWetSurface(trial,after);
            return wasWet == isWet && (!wasWet || before.level == after.level);
        };
        // A tile edit can touch a water-facing cliff without moving the wet
        // surface. Its local proof and the grouped whole-map check are enough
        // to verify that case. Changing the water grid still gets an immediate proof.
        const bool defer = groupCliffAudits && !cliffDirection
            && std::all_of(changes.begin(), changes.end(), [&](const CellChange& change) {
                const auto at = std::get<0>(change);
                return groupableCliffCell(scene.cells.at(at)) && groupableCliffCell(trial.cells.at(at))
                    && keepsWaterCell(change);
            });
        if (!defer) {
            std::optional<Audit> fullProof = std::move(shoreProof);
            std::map<int,std::vector<int>> trialWaterComponents;
            std::optional<RiverFallFlow> trialWaterfallFlow;
            bool sameWater = true;
            if (placedOnMap && proveMapWater) {
                const Timing::Step measuredFeatures(timing, ProveWaterFeatures);
                sameWater = std::all_of(changes.begin(),changes.end(),keepsWaterCell);
                auto& labels = sameWater ? retainedWaterComponents : trialWaterComponents;
                auto& flow = sameWater ? retainedWaterfallFlow : trialWaterfallFlow;
                if (!WaterLandformsIntact(trial,&fullProof,&labels,&nextImages->pieces,&flow)) { ++rejected[4]; return false; }
            }
            const Timing::Step measuredProof(timing, AuditWhole);
            auto after = fullProof ? std::move(*fullProof) : Check(trial);
            // The edited window already proved the locks. A clean full
            // audit needs no comparison against the previous defects.
            if (after.HardErrors() && !PreservesHardConstraints(scene, trial, audit, after)) { ++rejected[4]; return false; }
            audit = std::move(after);
            if (!sameWater) {
                retainedWaterComponents = std::move(trialWaterComponents);
                retainedWaterfallFlow = trialWaterfallFlow;
            }
            pendingProof.clear();
        } else {
            auto& edit = pendingProof.emplace_back();
            edit.reserve(changes.size());
            for (const auto& change : changes) {
                const auto at = std::get<0>(change);
                edit.push_back({at, scene.cells.at(at), trial.cells.at(at)});
            }
        }
        needsWholeAudit = defer;
        deferredEdits += defer;
        remainingExcess = nextExcess;
        remainingCorners = nextCorners;
        remainingShoulders = std::move(nextShoulders);
        remainingWetRepeats = nextWetRepeats;
        remainingDryRepeats = nextDryRepeats;
        styleRuns = std::move(nextRuns);
        if (cliffDirection) {
            cliffRuns = std::move(nextCliffRuns);
            otherDirectionDebt.reset();
        }
        cliffImages = std::move(*nextImages);
        examinedEdits.clear();
        localWindows.clear();
        for (const auto& change : changes) {
            const auto at = std::get<0>(change);
            scene.cells.at(at) = trial.cells.at(at);
        }
        // The corner passes refresh paths after a commit. The arc solver
        // keeps its original indices until it returns and rechecks holds().
        pathsCurrent = false;
        return true;
    };
    // Short turns recorded from the temperate example maps. Match both
    // ports and their datum before borrowing the footprint of an example.
    using MapGenShorePath::DX;
    using MapGenShorePath::DY;
    using OrientedPiece=std::pair<NativePiece,int>;
    using Arc=std::vector<OrientedPiece>;
    using EndSignature=std::tuple<int,int,int,int,int,int>;
    enum class TurnSurface { Dry, WetCorner, Wet };
    struct ExampleTurn { Arc arc; TurnSurface surface; };
    std::map<EndSignature,std::vector<ExampleTurn>> exampleTurns;
    const auto absolutePort=[&](const NativePiece& p,int end) {
        auto port=shapes[p.slot].link.ends[end];
        port.x+=p.x;port.y+=p.y;
        return port;
    };
    const auto signature=[](const MicroCliffEnd& from,const MicroCliffEnd& to) -> EndSignature {
        return {from.dir,from.side,to.dir,to.side,to.x-from.x,to.y-from.y};
    };
    const auto registerTurn=[&](std::initializer_list<std::pair<int,int>> frames,bool wetCorner=false) {
        // Positive slots use the dry catalogue. Negative slots use the
        // corresponding wet artwork, with shared corner caps kept dry.
        const auto tile=[&](int slot) {
            return slot>0 ? shoreTileIndex_+slot-1 : waterCliffsIndex_-slot-1;
        };
        const auto first=slots.find(tile(frames.begin()->first));
        if(first==slots.end())return;
        auto port=shapes[first->second].link.ends[frames.begin()->second];
        const auto start=port;
        Arc arc;
        auto surface=wetCorner ? TurnSurface::WetCorner : TurnSurface::Dry;
        for(const auto& frame:frames) {
            if (frame.first<0) {
                if (!allowWetCliffs || waterCliffsIndex_<0) return;
                surface=TurnSurface::Wet;
            }
            const auto slot=slots.find(tile(frame.first));
            if(slot==slots.end() || !shapes[slot->second].editable)return;
            const auto& end=shapes[slot->second].link.ends[frame.second];
            if(end.dir!=port.dir || end.side!=port.side)return;
            NativePiece piece{port.x-end.x,port.y-end.y,slot->second,0};
            arc.emplace_back(piece,frame.second);
            port=absolutePort(piece,frame.second^1);
            port.x+=DX[port.dir];port.y+=DY[port.dir];port.dir^=2;
        }
        const auto finish=absolutePort(arc.back().first,arc.back().second^1);
        exampleTurns[signature(start,finish)].push_back({arc,surface});
        std::reverse(arc.begin(),arc.end());
        for(auto& piece:arc)piece.second^=1;
        exampleTurns[signature(finish,start)].push_back({std::move(arc),surface});
    };
    // Varied cliff/ramp example: upper bank corner, front diagonal,
    // and two checked returns on dry ground.
    registerTurn({{28,1},{33,0},{25,1},{28,1}},true);
    registerTurn({{9,0},{34,1},{8,1}});
    registerTurn({{12,0},{34,0},{40,0},{22,1}});
    registerTurn({{25,0},{33,1},{37,1}});
    // Front water cliff/ramp example: the dry side of a short bank return.
    registerTurn({{28,0},{33,1},{29,1}});
    // Varied cliff and shore example: turns beside straight or diagonal runs.
    registerTurn({{30,1},{33,1},{28,0}});
    registerTurn({{34,1},{8,1},{10,0},{20,1}});
    registerTurn({{1,0},{39,1},{36,0},{33,0},{28,1}});
    registerTurn({{20,0},{18,0}});
    // River valley example: the offset front diagonal uses the same pieces
    // with the filler leading into the turn.
    registerTurn({{34,1},{10,0},{18,1}});
    // Port-equivalent bends for a straight front wall in either orientation.
    registerTurn({{3,0},{8,1},{12,1},{34,1},{5,0}});
    registerTurn({{3,0},{5,0},{12,1},{34,1},{8,1}});
    registerTurn({{8,1},{3,0},{5,0},{12,1},{34,1}});
    registerTurn({{8,1},{12,1},{34,1},{3,0},{5,0}});
    registerTurn({{5,0},{12,1},{34,1},{3,0},{8,1}});
    registerTurn({{5,0},{8,1},{12,1},{34,1},{3,0}});
    registerTurn({{19,0},{18,0},{12,0},{34,0},{15,0}});
    registerTurn({{19,0},{15,0},{12,0},{34,0},{18,0}});
    registerTurn({{18,0},{19,0},{15,0},{12,0},{34,0}});
    registerTurn({{18,0},{12,0},{34,0},{19,0},{15,0}});
    registerTurn({{15,0},{12,0},{34,0},{19,0},{18,0}});
    registerTurn({{15,0},{18,0},{12,0},{34,0},{19,0}});
    if (publishedStyle) {
        // Back walls have different native corner art from front walls.
        // Both sides of each offset leave the original back ports in place,
        // including narrow four-cell windows next to a larger feature.
        registerTurn({{22,1},{18,0},{40,0},{26,1},{33,1},{27,0}});
        registerTurn({{33,1},{27,0},{21,0},{40,0}});
        registerTurn({{26,1},{21,0},{40,0},{26,1},{33,1},{27,0}});
        registerTurn({{23,0},{33,1},{27,0},{21,0},{40,0}});
        registerTurn({{2,0},{8,1},{39,1},{38,0},{33,0},{27,1}});
        registerTurn({{33,0},{27,1},{1,0},{39,1}});
        registerTurn({{38,0},{1,0},{39,1},{38,0},{33,0},{27,1}});
        registerTurn({{35,0},{33,0},{27,1},{1,0},{39,1}});
        // The layered-cliff and shore examples also carry those two back
        // bends through a longer strip, with room for the narrow opposite
        // foothold left by a ramp or another tier.
        registerTurn({{33,0},{27,1},{1,0},{39,1},{37,0},{38,0}});
        registerTurn({{37,0},{1,0},{39,1},{35,0}});
        registerTurn({{21,0},{40,0},{23,0},{33,1},{27,0}});
        registerTurn({{33,1},{28,0},{21,0},{40,0},{25,0}});
        // Short back-diagonal turns from the valley and layered-cliff
        // maps. They fit between the real ports of a repeating back
        // diagonal, even where a ramp leaves little room on one side.
        registerTurn({{28,0},{26,1},{33,1},{38,1}});
        registerTurn({{29,1},{23,0},{33,1},{35,1}});
        registerTurn({{26,1},{33,1},{38,1},{27,0}});
        registerTurn({{23,1},{27,1},{37,0}});
        registerTurn({{23,1},{28,1},{35,0}});
        registerTurn({{24,0},{33,1},{28,0},{33,1},{36,1}});
        registerTurn({{26,1},{23,0},{31,0},{38,1},{35,1}});
        // The layered example also uses orthogonal shoulders on repeated
        // front diagonals. The original dry wall can keep both ends.
        registerTurn({{5,0},{9,0},{16,1},{34,1}});
        registerTurn({{6,1},{34,0},{11,1},{34,0},{16,0}});
        registerTurn({{34,0},{16,0},{9,1},{5,1},{34,0}});
        registerTurn({{34,1},{5,0},{10,0},{15,1},{17,1},{34,1}});
    }
    if (!repairOnly || scene.cells.size() < 20000 || (publishedStyle && styleRuns.size() >= 8)) {
        // These recesses from the layered cliff example turn into the
        // plateau. A short wall beside a shore or ramp can keep both ends
        // and use the interior where there is no room for an outward jog.
        registerTurn({{1,0},{39,1},{37,0},{38,0},{33,0},{27,1}});
        registerTurn({{37,0},{2,0},{39,1},{38,0},{33,0},{29,0}});
        registerTurn({{1,0},{39,1},{35,0},{33,0},{26,0},{30,0}});
        registerTurn({{2,0},{39,1},{38,0},{33,0},{29,0},{37,0}});
    }
    // A shallow jog interrupts the C12/C34 diagonal without widening the
    // entire terrace. Both orders are useful when a ramp occupies one side.
    registerTurn({{8,1},{12,1},{18,1},{34,1},{12,1}});
    registerTurn({{12,1},{18,1},{34,1},{8,1},{12,1}});
    registerTurn({{18,1},{34,1},{8,1},{12,1},{34,1}});
    registerTurn({{34,1},{8,1},{12,1},{18,1},{34,1}});
    // C9-C11 carry the same diagonal in a longer image. Use the long
    // diagonal inside the jog so it meets the existing outer ports.
    // A single large diagonal also spans two small front corners and
    // their shared C34. Offer the real footprints in both materials.
    for (const int slot : {9,10,11}) {
        registerTurn({{slot,0}});
        registerTurn({{-slot,0}});
    }
    // A pair of large wet diagonals with its C34 cap has the same end
    // ports as a diagonal between two orthogonal faces. The latter makes
    // a shallow bay in the visible wall and keeps both wet connections.
    registerTurn({{-5,0},{-9,0},{-15,1}});
    registerTurn({{-6,0},{-10,0},{-16,1}});
    // The back diagonal combines two C33 corners and their intervening
    // C29/C30 by keeping the same two external cliff ports.
    for (const int slot : {31,32}) registerTurn({{slot,0}});
    registerTurn({{8,1},{9,0},{18,1},{34,1},{12,1}});
    registerTurn({{12,1},{18,1},{34,1},{8,1},{9,0}});
    registerTurn({{18,1},{34,1},{8,1},{9,0},{34,1}});
    registerTurn({{34,1},{8,1},{9,0},{18,1},{34,1}});
    // Replace a large mixed-side corner with a small corner between two
    // orthogonal strips. It reaches the same ports but interrupts a
    // diagonal made of repeated small and large native corners.
    registerTurn({{26,1},{-22,1},{-18,0}});
    registerTurn({{38,0},{-2,0},{-8,1}});
    registerTurn({{26,1},{22,1},{18,0}});
    registerTurn({{38,0},{2,0},{8,1}});
    // A front diagonal can absorb the second small corner without making a third large one.
    registerTurn({{38,0},{2,0},{3,0}});
    // A wet return can place its turn before the short rise to a fixed
    // bridge head. Keep the head and its two end ports in place.
    registerTurn({{34,1},{-9,0},{34,1},{-8,1},{-14,1},{-17,1}});
    // The dry return can finish against a ramp after a single diagonal.
    registerTurn({{34,1},{9,0},{34,1},{8,1},{14,1},{18,1}});
    // A back straight can absorb the extra lateral step between two
    // small south shoulders before joining their large equivalent.
    registerTurn({{26,1},{21,0}});
    registerTurn({{26,1},{-21,0}});
    registerTurn({{21,0},{40,0},{23,0},{21,0}});
    // Turn two successive large corners into one corner and a straight
    // return on the other side. The same shore closure can move its toe.
    registerTurn({{21,0},{40,0},{26,1},{22,1},{18,0}});
    registerTurn({{1,0},{39,1},{38,0},{2,0},{8,1}});
    registerTurn({{-21,0},{40,0},{26,1},{-22,1},{-18,0}});
    registerTurn({{-1,0},{39,1},{38,0},{-2,0},{-8,1}});
    registerTurn({{-21,0},{40,0},{23,0},{-21,0}});
    registerTurn({{-19,0},{40,0},{23,0},{26,1},{-21,0}});
    registerTurn({{38,0},{1,0}});
    registerTurn({{38,0},{-1,0}});
    // A merged wet corner can leave two equal one-cell back strips.
    // Offer the native two-cell strip in the same splice, so a corner
    // improvement never depends on a later pass fixing a fresh repeat.
    for (const int slot : {23,24,25}) {
        registerTurn({{slot,0},{21,0}});
        registerTurn({{slot,0},{-21,0}});
    }
    for (const int slot : {35,36,37}) {
        registerTurn({{slot,0},{1,0}});
        registerTurn({{slot,0},{-1,0}});
    }
    registerTurn({{1,0},{39,1},{35,0},{1,0}});
    registerTurn({{-1,0},{39,1},{35,0},{-1,0}});
    registerTurn({{-3,0},{39,1},{35,0},{38,0},{-1,0}});
    // A one-cell shoulder interrupts a longer straight front or back.
    registerTurn({{-3,0},{-8,1},{-12,1},{34,1},{-5,0}});
    registerTurn({{-19,0},{-18,0},{-12,0},{34,0},{-15,0}});
    registerTurn({{-12,1},{34,1},{-3,0}});
    registerTurn({{-3,0},{-12,1},{34,1}});
    registerTurn({{-12,0},{34,0},{-19,0}});
    registerTurn({{-19,0},{-12,0},{34,0}});
    registerTurn({{39,1},{-2,0},{-8,1}});
    registerTurn({{-8,1},{39,1},{-2,0}});
    registerTurn({{40,0},{-22,1},{-18,0}});
    registerTurn({{-18,0},{40,0},{-22,1}});
    registerTurn({{22,1},{40,0},{33,1},{29,1}});
    registerTurn({{33,1},{29,1},{22,1},{40,0}});
    registerTurn({{2,0},{39,1},{33,0},{29,0}});
    registerTurn({{33,0},{29,0},{2,0},{39,1}});
    registerTurn({{40,0},{22,1},{18,0}});
    registerTurn({{18,0},{40,0},{22,1}});
    registerTurn({{39,1},{2,0},{8,1}});
    registerTurn({{8,1},{39,1},{2,0}});
    // The multi-level and valley examples step off a diagonal before
    // returning to the original ports, leaving a compact ramp approach.
    registerTurn({{33,1},{28,0},{21,0},{40,0}});
    registerTurn({{33,0},{28,1},{1,0},{39,1}});
    registerTurn({{33,0},{27,1},{1,0},{39,1},{38,0}});
    registerTurn({{38,0},{33,0},{27,1},{1,0},{39,1}});
    registerTurn({{5,0},{9,0},{16,1}});
    registerTurn({{9,1},{34,0},{40,0},{21,0}});
    registerTurn({{18,0},{20,0},{14,0},{34,0}});
    registerTurn({{34,1},{9,0},{21,1},{40,1}});
    registerTurn({{18,0},{40,0},{21,0},{12,0},{8,0},{34,0}});
    registerTurn({{33,1},{38,1},{29,1},{23,0},{21,0},{40,0}});
    // The river-valley and multi-level examples include short shoulders
    // for repeated stair turns where the wider examples need more room.
    registerTurn({{22,1},{40,0},{32,0}});
    registerTurn({{38,1},{30,1},{22,1},{18,0}});
    registerTurn({{34,1},{10,0},{18,1},{34,1},{14,1},{34,1},{5,0}});
    const auto points=[&](const Arc& arc) {
        const auto point=[](const MicroCliffEnd& end) {
            return MapGenShorePath::Point{end.x+.5*DX[end.dir],end.y+.5*DY[end.dir]};
        };
        std::vector<MapGenShorePath::Point> line{point(absolutePort(arc.front().first,arc.front().second))};
        for(const auto& step:arc)line.push_back(point(absolutePort(step.first,step.second^1)));
        return line;
    };
    const auto fitsVariation = [&](const Arc& old,const Arc& proposed) {
        if (!cornersOnly && gain == 1.) return true;
        const auto before=points(old),after=points(proposed);
        // The mandatory cleanup may borrow a small native turn. Keep that
        // displacement local even at the highest slider setting.
        const double limit=cornersOnly ? 2.0 : gain*control.maxDeviation;
        return MapGenShorePath::WithinDeviation(before,after,limit)
            && MapGenShorePath::WithinDeviation(after,before,limit);
    };
    const auto spliceExampleTurns=[&](int limit) {
        // Use the limited splice passes on the worst measured runs first.
        // A long dry wall becomes harder to move once the adjacent slopes
        // and routes occupy its return, so keep the early pass focused.
        struct Start { int id; double excess; bool repeatedCorner, horizontalWetRepeat, horizontalDryRepeat, acrossRamps; };
        std::vector<Start> starts;
        std::vector<const CliffStyleRun*> nearbyRuns;
        nearbyRuns.reserve(styleRuns.size());
        for (const auto& run : styleRuns)
            if (!cornersOnly || run.adjacentShoulders) nearbyRuns.push_back(&run);
        std::sort(nearbyRuns.begin(),nearbyRuns.end(),[](const auto* a,const auto* b) {
            return a->at < b->at;
        });
        constexpr int Reach = 8;
        for (int id = 0; id < static_cast<int>(pieces.size()); ++id) {
            const auto& piece = pieces[id];
            double excess = 0;
            bool repeatedCorner = false;
            bool horizontalWetRepeat = false;
            bool horizontalDryRepeat = false;
            bool acrossRamps = false;
            auto run = std::lower_bound(nearbyRuns.begin(),nearbyRuns.end(),piece.x-Reach,
                [](const auto* candidate,int x) { return candidate->at.first < x; });
            for (; run != nearbyRuns.end() && (*run)->at.first <= piece.x+Reach; ++run) {
                const auto& shape = **run;
                if (std::abs(shape.at.first-piece.x)+std::abs(shape.at.second-piece.y) > Reach) continue;
                excess = (std::max)(excess, shape.length-shape.limit);
                repeatedCorner |= repairOnly && shape.repeatedCorners;
                horizontalWetRepeat |= shape.horizontalWetRepeat;
                horizontalDryRepeat |= shape.horizontalDryRepeat;
                acrossRamps |= shape.acrossRamps;
            }
            if (excess>1e-7 && (!cornersOnly || repeatedCorner))
                starts.push_back({id,excess,repeatedCorner,horizontalWetRepeat,horizontalDryRepeat,acrossRamps});
        }
        std::stable_sort(starts.begin(),starts.end(),[](const Start& a,const Start& b) {
            return std::make_tuple(a.horizontalWetRepeat||a.horizontalDryRepeat,a.repeatedCorner,a.excess)
                > std::make_tuple(b.horizontalWetRepeat||b.horizontalDryRepeat,b.repeatedCorner,b.excess);
        });
        const auto holdsContext = [&](int id) {
            return cornersOnly ? stillPlaced(pieces[id],false) : holds(pieces[id]);
        };
        const auto tryAnchor = [&](const Start& candidate, int entering) {
            const int root = candidate.id;
            const bool horizontalWet = candidate.horizontalWetRepeat;
            const bool horizontalDry = candidate.horizontalDryRepeat;
            const auto start=absolutePort(pieces[root],entering);
            const auto preceding=next(root,entering);
            if (preceding.first < 0 ? !hasFixedMate(root,entering) : !holdsContext(preceding.first)) return false;
            const bool startsAtRamp = candidate.acrossRamps && preceding.first < 0 && meetsRamp(root,entering);
            Arc removed;
            std::vector<int> ids;
            auto position=std::make_pair(root,entering);
            int wetPieces=0;
            bool smallWetCorner=false;
            for(int n=0;n<13 && position.first>=0;++n) {
                const int id=position.first,in=position.second;
                const auto& piece=pieces[id];
                if(!holds(piece) || std::find(ids.begin(),ids.end(),id)!=ids.end())break;
                const auto& shape=scene.shapes.at(shapes[piece.slot].tile);
                if(shape.kind==Kind::WaterCliff) {
                    ++wetPieces;
                    smallWetCorner=shape.slot==2 || shape.slot==22;
                }
                removed.emplace_back(piece,in);ids.push_back(id);
                position=next(id,in^1);
                // Keep real bridge and ramp ports as anchors even
                // though the contour walker cannot edit those pieces.
                if (position.first < 0 ? !hasFixedMate(id,in^1) : !holdsContext(position.first)) break;
                const auto finish=absolutePort(piece,in^1);
                const auto matches=exampleTurns.find(signature(start,finish));
                if(matches==exampleTurns.end())continue;

                Arc prefix,suffix;
                auto visited=ids;
                const auto extend=[&](auto adjacent,bool before) {
                    auto& context=before?prefix:suffix;
                    for(int k=0;k<8 && adjacent.first>=0;++k) {
                        const int part=adjacent.first,end=adjacent.second;
                        if (!holdsContext(part) || std::find(visited.begin(),visited.end(),part)!=visited.end()) break;
                        visited.push_back(part);
                        context.emplace_back(pieces[part],before?end^1:end);
                        adjacent=next(part,end^1);
                    }
                };
                extend(preceding,true);extend(position,false);
                std::reverse(prefix.begin(),prefix.end());
                const auto excess=[&](const Arc& arc) {
                    auto context=prefix;
                    context.insert(context.end(),arc.begin(),arc.end());
                    context.insert(context.end(),suffix.begin(),suffix.end());
                    std::vector<int> types;
                    for (const auto& step : context) types.push_back(shapes[step.first.slot].geometry);
                    const auto line = points(context);
                    const size_t first = prefix.size(), last = first+arc.size();
                    if (cornersOnly) {
                        // Other style windows still go through commit. Here
                        // choose the splice by the close pair at its joins.
                        double pairs = 0.;
                        MapGenPathStyle::ForEachCliffShoulderRepeat(line,types,cornerGeometry,false,[&](size_t start,size_t count) {
                            if (start < last && start + count > first) ++pairs;
                        });
                        return pairs;
                    }
                    double horizontalExcess = 0;
                    for (bool wetFaces : {true,false}) {
                        if (wetFaces ? !horizontalWet : !horizontalDry) continue;
                        std::vector<MapGenPathStyle::HorizontalCliffPart> parts;
                        parts.reserve(context.size());
                        for (const auto& step : context) {
                            const auto& art = scene.shapes.at(shapes[step.first.slot].tile);
                            parts.push_back(wetFaces ? MapGenPathStyle::WetCliffPart(art.kind == Kind::WaterCliff, art.slot)
                                : MapGenPathStyle::DryCliffPart(art.kind == Kind::Cliff, art.slot));
                        }
                        MapGenPathStyle::ForEachHorizontalCliffRepeat(parts,false,[&](size_t start,size_t count,size_t faces,size_t limit) {
                            if (start < last && start + count > first)
                                horizontalExcess += faces - limit;
                        });
                    }
                    return MapGenPathStyle::RunExcess(line,types,control.maxDirectionRun,control.maxGeometryRun,
                        first,last,control.maxPatternRun,true,&cornerGeometry)
                        + MapGenPathStyle::SustainedDirectionExcess(line,first,last) + horizontalExcess;
                };
                const double beforeExcess=excess(removed);
                // A ramp can supply most of a straight run. The dry arc
                // beside it can be short enough to pass the local score.
                // Try a native turn while retaining the fixed ramp end.
                const bool rampStraight = candidate.acrossRamps
                    && (startsAtRamp || (position.first < 0 && meetsRamp(id,in^1)));
                if(beforeExcess<=1e-7 && !rampStraight)continue;
                const auto oldLine=points(removed);
                const auto& examples=matches->second;
                const double detail=control.terrainWave.detail;
                std::vector<std::pair<double,size_t>> rankedTurns;
                // Some short native examples have the same external ports.
                // Where the seed offers a style choice, favor closer turns
                // at the high setting and longer runs at the low setting.
                if (!cornersOnly && detail!=0. && examples.size()>1
                    && MapGenLandformOutline::WaveSite(CoordHash(start.x,start.y,config_.mapRngSeed^0x1043Bu),.70*std::abs(detail))) {
                    for (size_t i=0;i<examples.size();++i)
                        rankedTurns.emplace_back(-detail*MapGenShorePath::NativeTurnShare(points(examples[i].arc)),i);
                    std::sort(rankedTurns.begin(),rankedTurns.end());
                }
                for(size_t i=0;i<examples.size();++i) {
                    const auto& example=examples[rankedTurns.empty() ? i : rankedTurns[i].second];
                    // Offer an exact wet shoulder while the banks are free
                    // only where the island still has many straight walls.
                    if (regionExamples && (!crowdedWalls || !UsesIslandWaterLayout(config_.landType))
                        && example.surface != TurnSurface::Dry) continue;
                    if (example.surface==TurnSurface::Dry && wetPieces) continue;
                    if (example.surface==TurnSurface::WetCorner && (wetPieces!=1 || !smallWetCorner)) continue;
                    if (example.surface==TurnSurface::Wet && !wetPieces) continue;
                    auto replacement=example.arc;
                    const auto origin=absolutePort(replacement.front().first,replacement.front().second);
                    for(auto& step:replacement) {
                        step.first.x+=start.x-origin.x;
                        step.first.y+=start.y-origin.y;
                        step.first.base=piece.base;
                    }
                    if (!fitsVariation(removed,replacement)) continue;
                    if(!rampStraight && excess(replacement)>(repairStyleRuns?(std::max)(1e-7,beforeExcess-1e-7):1e-7))continue;
                    auto polygon=oldLine;
                    const auto newLine=points(replacement);
                    polygon.insert(polygon.end(),newLine.rbegin(),newLine.rend());
                    int left=start.x,right=start.x,top=start.y,bottom=start.y;
                    for(const auto& point:polygon) {
                        left=(std::min)(left,static_cast<int>(std::floor(point.first)));
                        right=(std::max)(right,static_cast<int>(std::ceil(point.first)));
                        top=(std::min)(top,static_cast<int>(std::floor(point.second)));
                        bottom=(std::max)(bottom,static_cast<int>(std::ceil(point.second)));
                    }
                    if(right-left>12 || bottom-top>12)continue;
                    std::set<XY> swept;
                    for(int y=top;y<=bottom;++y)for(int x=left;x<=right;++x)
                        if(MapGenShorePath::Inside(polygon,x,y))swept.emplace(x,y);
                    std::vector<NativePiece> path;
                    for(const auto& step:replacement)path.push_back(step.first);
                    if (example.surface==TurnSurface::Wet) {
                        if ((candidate.horizontalWetRepeat || candidate.horizontalDryRepeat)
                            && commit(ids,path,swept,Edit::Example)) return true;
                        if (commit(ids,path,{},Edit::WetShoulder)) return true;
                        // If the low foot must move with the bend, use the
                        // same local shore closure as the native arc fitter.
                        if (candidate.repeatedCorner && commit(ids,path,swept,Edit::Search)) return true;
                    } else if (commit(ids,path,swept,Edit::Example)) return true;
                }
            }
            return false;
        };
        // A local commit changes its own images. Try other still-current
        // anchors from this port index before rebuilding the whole graph.
        int changes = 0;
        for (const auto& candidate : starts) {
            if (changes >= limit || remainingExcess <= 1e-7) break;
            const auto& part=pieces[candidate.id];
            if (!cornersOnly && gain < 1.
                && !MapGenLandformOutline::WaveSite(CoordHash(part.x,part.y,config_.mapRngSeed),gain)) continue;
            if (tryAnchor(candidate,0) || tryAnchor(candidate,1)) ++changes;
        }
        return changes;
    };
    const auto mergeSmallCorners = [&](bool vertical, bool wetWall) {
        const int smallSlot=vertical?22:2, largeSlot=vertical?21:1, straightSlot=vertical?18:8;
        const int cap=vertical?40:39, direction=vertical?0:1;
        const auto material = wetWall ? Kind::WaterCliff : Kind::Cliff;
        const int base = wetWall ? waterCliffsIndex_ : shoreTileIndex_;
        const auto large = slots.find(base+largeSlot-1);
        const auto straight = slots.find(base+straightSlot-1);
        if (base < 0 || large == slots.end() || straight == slots.end()) return 0;
        const auto artOf = [&](int id) -> const Shape& {
            return scene.shapes.at(shapes[pieces[id].slot].tile);
        };
        const auto isStrip = [&](int slot) { return slot>=straightSlot-3 && slot<=straightSlot; };
        int merged = 0;
        for (int root=0;root<static_cast<int>(pieces.size());++root) {
            const auto& a=pieces[root];
            if (artOf(root).kind!=material || artOf(root).slot!=smallSlot || !holds(a)) continue;
            std::vector<int> ids{root};
            auto following=next(root,direction);
            while (following.first>=0 && ids.size()<8) {
                const int id=following.first, slot=artOf(id).slot;
                if (!holds(pieces[id]) || (!isStrip(slot) && slot!=cap && slot!=smallSlot)) break;
                ids.push_back(id);
                if (slot==smallSlot) break;
                following=next(id,following.second^1);
            }
            if (ids.size()<3 || artOf(ids.back()).slot!=smallSlot) continue;
            const auto& b=pieces[ids.back()];
            const int along=vertical?b.y-a.y:b.x-a.x, normal=vertical?b.x-a.x:b.y-a.y;
            if (normal!=1 || along<1 || along>4) continue;
            std::vector<NativePiece> path{{a.x,a.y,large->second,a.base}};
            for (int step=2;step<=along;++step)
                path.push_back({a.x+(vertical?1:step),a.y+(vertical?step:1),straight->second,a.base});
            // C2/C39/C2 and C22/C40/C22 use the outside ports of C1
            // and C21 respectively. A longer run keeps its extra straight.
            const auto sameEnd = [](const auto& a, const auto& b) {
                return std::tie(a.x, a.y, a.dir, a.side) == std::tie(b.x, b.y, b.dir, b.side);
            };
            const int lastExit = path.size() == 1 || vertical ? 1 : 0;
            if (!sameEnd(absolutePort(a,direction^1), absolutePort(path.front(),0))
                || !sameEnd(absolutePort(b,following.second^1), absolutePort(path.back(),lastExit))) continue;
            if (!commit(ids,path,{},wetWall ? Edit::WetCornerSize : Edit::CornerSize)) continue;
            ++merged;
            // Complete finishes can use the same index for disjoint motifs.
            // Every image in a later candidate must still hold in the scene.
            if (!cornersOnly) break;
        }
        return merged;
    };
    if (cliffDirection) {
        std::vector<int> palette;
        std::vector<int> dryPalette;
        for (int slot : control.slots) {
            const auto& art = scene.shapes.at(shapes[slot].tile);
            if(art.kind==Kind::Cliff) dryPalette.push_back(slot);
            palette.push_back(slot);
        }
        if (palette.empty()) return 0;
        const DryCliffPalette dryPortPalette(dryPalette,[&](int slot) { return shapes[slot].link; });
        int fitted = 0;
        timing.Begin(FitDirection);
        for (;;) {
            rebuildPaths();
            std::map<std::tuple<int,int,int,int>,int> byImage;
            for (int id = 0; id < static_cast<int>(pieces.size()); ++id) {
                const auto& p = pieces[id];
                byImage.emplace(std::make_tuple(p.x,p.y,shapes[p.slot].tile,p.base),id);
            }
            bool changed = false;
            for (const auto run : cliffRuns) {
                if (std::none_of(run.steps.begin(),run.steps.end(),[](const NativeDirectionStep& step) {
                    return step.replaceable;
                })) continue;
                using Link=std::pair<int,int>;
                const auto linkAt=[&](size_t index)->std::optional<Link> {
                    const auto& step = run.steps[index];
                    const auto& p = step.piece;
                    const auto found = byImage.find(std::make_tuple(p.x,p.y,p.tile,p.datum));
                    if (!step.replaceable || found == byImage.end() || !holds(pieces[found->second]))
                        return {};
                    const auto& shape = shapes[pieces[found->second].slot];
                    const int enter = step.enterPort == shape.cliffPorts[0] ? 0 : 1;
                    if (step.enterPort != shape.cliffPorts[enter] || step.exitPort != shape.cliffPorts[enter^1]) return {};
                    return Link{found->second,enter};
                };
                int attempts = 0, fittedFootprints = 0;
                size_t editableSteps = 0;
                const auto publish = [&](const std::vector<int>& removed,const std::vector<NativePiece>& added) {
                    ++attempts;
                    for (const auto& p : added) if (!control.placementFits(p.slot,p.x,p.y,{})) return false;
                    ++fittedFootprints;
                    const bool editsWet=std::any_of(removed.begin(),removed.end(),[&](int id) {
                        return scene.shapes.at(shapes[pieces[id].slot].tile).kind==Kind::WaterCliff;
                    });
                    return (editsWet && commit(removed,added,{},Edit::WetShoulder))
                        || commit(removed,added,{},Edit::Search);
                };
                const auto seed = CoordHash(run.at.first,run.at.second,config_.mapRngSeed);
                const bool dryCliff=!IncludesWetCliff(scene,run);
                const auto& materials=dryCliff ? dryPalette : palette;
                if(materials.empty()) continue;
                const auto materialFits=[&](int slot,int x,int y){return control.placementFits(slot,x,y,{});};
                struct Partial {std::vector<int> old; std::vector<NativePiece> path; double debt;};
                std::vector<Partial> partial;
                std::function<void(const std::vector<int>&,const std::vector<NativePiece>&,double)> savePartial;
                savePartial=[&](const auto& ids,const auto& path,double debt) {
                    // Try clean exits from both flanks before accepting a
                    // shallow detour that could lock a seven-cell remainder.
                    // Keep only a few fallbacks; every one gets the same full
                    // material, access and complete native direction checks.
                    const auto place=std::upper_bound(partial.begin(),partial.end(),debt,
                        [](double d,const Partial& p){return d<p.debt;});
                    if(place==partial.end() && partial.size()>=4) return;
                    partial.insert(place,{ids,path,debt});
                    if(partial.size()>4) partial.pop_back();
                };
                const auto searchDryReturn = [&](const std::vector<Link>& chain, std::optional<XY> prior,
                    std::optional<XY> following) {
                    // Short splices can need a turn on either side of the
                    // old rim. The forward bend templates cannot always
                    // reach the fixed exit in that narrow footprint.
                    constexpr int Collar = 3, ExtraPieces = 4;
                    std::set<XY> old;
                    std::vector<int> removed;
                    std::vector<MapGenShorePath::Point> oldLine;
                    const auto port = [&](const NativePiece& piece,int end) {
                        auto p = shapes[piece.slot].link.ends[end];
                        p.x += piece.x;
                        p.y += piece.y;
                        return p;
                    };
                    const auto point = [&](const MicroCliffEnd& p) -> MapGenShorePath::Point {
                        return {p.x+.5*MapGenShorePath::DX[p.dir],p.y+.5*MapGenShorePath::DY[p.dir]};
                    };
                    const auto start = port(pieces[chain.front().first],chain.front().second);
                    const auto exit = port(pieces[chain.back().first],chain.back().second^1);
                    const MicroCliffEnd goal{exit.x+MapGenShorePath::DX[exit.dir],exit.y+MapGenShorePath::DY[exit.dir],
                        exit.dir^2,exit.side};
                    oldLine.push_back(point(start));
                    for (const auto [id,entrance] : chain) {
                        const auto& piece = pieces[id];
                        removed.push_back(id);
                        oldLine.push_back(point(port(piece,entrance^1)));
                        for (const auto& frame : shapes[piece.slot].frames)
                            old.emplace(piece.x+frame.x,piece.y+frame.y);
                    }
                    const auto withNeighbours = [&](std::vector<MapGenShorePath::Point> line) {
                        if (prior) line.insert(line.begin(),{.5*prior->first,.5*prior->second});
                        if (following) line.emplace_back(.5*following->first,.5*following->second);
                        return line;
                    };
                    const auto debt = [&](const auto& line) {
                        return MapGenPathStyle::CliffDirectionCellExcess(withNeighbours(line),directionLimit);
                    };
                    const int existingDebt = debt(oldLine);
                    if (!existingDebt) return false;
                    const int base = pieces[chain.front().first].base;
                    LandAccessWindow bounds{old.begin()->first,old.begin()->second,old.begin()->first,old.begin()->second};
                    for (const auto [x,y] : old) {
                        bounds.left = (std::min)(x,bounds.left);
                        bounds.right = (std::max)(x,bounds.right);
                        bounds.top = (std::min)(y,bounds.top);
                        bounds.bottom = (std::max)(y,bounds.bottom);
                    }
                    bounds.left -= Collar; bounds.top -= Collar;
                    bounds.right += Collar; bounds.bottom += Collar;
                    const auto frames = [&](int slot) -> const std::vector<Frame>& { return shapes[slot].frames; };
                    const auto fits = [&](int slot,int x,int y) {
                        return std::all_of(frames(slot).begin(),frames(slot).end(),[&](const Frame& frame) {
                            const XY at{x+frame.x,y+frame.y};
                            if (!bounds.Contains(at) || !eligible(at,old)) return false;
                            const auto& cell = scene.cells.at(at);
                            return !wet(cell) && (cell.level == base || cell.level == base+4);
                        });
                    };
                    int budget = 768, proposals = 0;
                    return FindDryCliffPath(start,goal,dryPortPalette,static_cast<int>(chain.size())+ExtraPieces,budget,frames,fits,
                        [&](const std::vector<DryCliffStep>& steps) {
                            std::vector<NativePiece> replacement;
                            std::vector<MapGenShorePath::Point> line{point(start)};
                            for (const auto& step : steps) {
                                const auto& piece = replacement.emplace_back(NativePiece{step.x,step.y,step.slot,base});
                                line.push_back(point(port(piece,step.in^1)));
                            }
                            if (debt(line) >= existingDebt) return false;
                            if (++proposals > 12) { budget = 0; return false; }
                            // Move the narrow strip of height between the
                            // two paths along with its native images.
                            std::vector<MapGenShorePath::Point> strip = oldLine;
                            strip.insert(strip.end(),line.rbegin(),line.rend());
                            std::set<XY> swept;
                            for (int y=bounds.top; y<=bounds.bottom; ++y) for (int x=bounds.left; x<=bounds.right; ++x)
                                if (MapGenShorePath::Inside(strip,x,y)) swept.emplace(x,y);
                            ++attempts;
                            ++fittedFootprints;
                            return commit(removed,replacement,swept,Edit::Search);
                        });
                };
                // A fixed ramp can split a long line into two editable walls.
                // Try both. A single straight wall picture sometimes shares
                // its only legal detour with the native corner just outside
                // the measured line. Include that corner while keeping the
                // two external ports and the fixed tread in the proof.
                for(size_t cursor=0;cursor<run.steps.size() && !changed;) {
                    const size_t first=cursor;
                    std::vector<Link> chain;
                    while(cursor<run.steps.size()) {
                        const auto link=linkAt(cursor);
                        if(!link) break;
                        chain.push_back(*link);
                        ++editableSteps;
                        ++cursor;
                    }
                    const auto end=cursor++;
                    if(chain.empty()) continue;
                    const auto previous=first ? std::optional<XY>(run.start) : std::nullopt;
                    const auto following=end<run.steps.size() ? std::optional<XY>(run.end) : std::nullopt;
                    for(int width=1;width<=static_cast<int>(chain.size()) && !changed;++width)
                        for(int start=0;start+width<=static_cast<int>(chain.size()) && !changed;++start)
                            changed=MapGenShorePath::BendStraightShore(pieces,shapes,chain,start,width,
                                directionLimit,seed,previous,following,eligible,publish,materials,materialFits,savePartial,false,true);
                    if(changed) continue;
                    const auto extend=[&](bool front) {
                        const auto [id,in]=front ? chain.front() : chain.back();
                        const auto peer=next(id,front ? in : in^1);
                        if(peer.first<0 || !holds(pieces[peer.first]) || std::any_of(chain.begin(),chain.end(),
                            [&](const Link& p){return p.first==peer.first;})) return;
                        if(front) chain.insert(chain.begin(),{peer.first,peer.second^1});
                        else chain.push_back(peer);
                    };
                    for(int extra=0;extra<3 && !changed;++extra) {
                        const auto bare=chain.size();
                        if(!previous) extend(true);
                        if(!following) extend(false);
                        if(chain.size()==bare) break;
                        changed=MapGenShorePath::BendStraightShore(pieces,shapes,chain,0,static_cast<int>(chain.size()),
                            directionLimit,seed,previous,following,eligible,publish,materials,materialFits,savePartial,false,true);
                    }
                    if (!changed && (previous || following)) {
                        // The first native wall beside a fixed ramp flank
                        // may need a small return to turn at its own port.
                        // Reuse the same endpoints and full placement proof.
                        changed=MapGenShorePath::BendStraightShore(pieces,shapes,chain,0,static_cast<int>(chain.size()),
                            directionLimit,seed,previous,following,eligible,publish,materials,materialFits,savePartial,true,true);
                    }
                    if (!changed && dryCliff) changed = searchDryReturn(chain,previous,following);
                }
                for(const auto& fallback:partial) {
                    if(changed) break;
                    changed=publish(fallback.old,fallback.path);
                }
                DiagLog("WET-SHORE-LIMIT reach=%d,%d length=%.3f fit=%d paths=%d footprints=%d rejected=%d,%d,%d,%d,%d",
                    run.at.first,run.at.second,run.length,changed,attempts,fittedFootprints,
                    rejected[0],rejected[1],rejected[2],rejected[3],rejected[4]);
                if (!changed && MapGenTiming::DetailEnabled())
                    std::printf("CLIFF-DIRECTION-NO-FIT at=%d,%d length=%.3f editable=%zu paths=%d footprints=%d\n",
                        run.at.first,run.at.second,run.length,editableSteps,attempts,fittedFootprints);
                if (changed) break;
            }
            if (!changed) return fitted;
            ++fitted;
        }
    }
    const auto started=GetTickCount64();MapGenShorePath::Stats stats;
    const auto needsSplice = [&] { return cornersOnly ? !remainingShoulders.empty() : remainingExcess>1e-7; };
    int largerCorners=0;
    timing.Begin(MergeTurns);
    if (cornersOnly) {
        for (bool wetWall : {false, true}) for (bool vertical : {false, true}) {
            if (!needsSplice()) break;
            rebuildPaths();
            largerCorners += mergeSmallCorners(vertical, wetWall);
        }
    } else {
        for (;!publishedStyle && largerCorners<24 && !remainingShoulders.empty();++largerCorners) {
            rebuildPaths();
            if (!mergeSmallCorners(false,false) && !mergeSmallCorners(true,false)
                && !mergeSmallCorners(false,true) && !mergeSmallCorners(true,true)) break;
        }
    }
    int cornerChanges=0;
    // On the finished map, budget for the repeated corners the real port
    // chains still report. Each successful splice must improve that style.
    const int extraTurns = repairOnly ? static_cast<int>(remainingCorners) : 0;
    // Before roads, offer each measured defect a native splice. No new
    // search is added here, and a full pass with no legal change ends it.
    const int turnLimit = cornersOnly ? static_cast<int>(remainingShoulders.size())
        : regionExamples ? static_cast<int>(styleRuns.size()) : 12 + extraTurns;
    timing.Begin(ExampleTurns);
    for (int passNumber = 0; cornerChanges < turnLimit && needsSplice(); ++passNumber) {
        // The first batch can invalidate neighboring anchors. Refresh
        // them once while the banks and ramp approaches are still free.
        if (regionExamples && passNumber == 2) break;
        rebuildPaths();
        const int remaining = publishedStyle ? turnLimit-cornerChanges : 1;
        const int fitted = spliceExampleTurns(remaining);
        if (!fitted) break;
        cornerChanges += fitted;
    }
    if(cornerChanges)DiagLog("NATIVE-CLIFF-CORNERS spliced=%d",cornerChanges);
    int changed=cornerChanges;
    // Earlier native corner edits may already have changed the body next to
    // a ramp. Trace the current images, including its fixed flanks, once.
    if(surveyContours) control.macroSites=MacroContourSites(scene,cliffImages,Domain::Cliff,control.terrainWave.detail);
    const auto& macroSites=control.macroSites;
    control.repairStyleRuns=repairStyleRuns || !macroSites.empty() || control.offerLegacyWave;
    if ((!regionExamples || !macroSites.empty() || control.offerLegacyWave || fitInlandStraights || fitCrowdedRim || fitIslandRampSpans) && !cornersOnly
        && ((!repairOnly && !repairStyleRuns) || remainingExcess>1e-7 || !macroSites.empty() || control.offerLegacyWave)) {
        timing.Begin(SearchArcs);
        rebuildPaths();
        if (crowdedMainland || crowdedWalls) {
            // Use the published direction scale for these long contours.
            // Spread the same budget across the measured bends before
            // offering extra fits at a single crowded cliff.
            control.reviewDirection = true;
            control.balanceCliffSites = true;
        }
        const bool fitRampSpans = fitIslandRampSpans || ((fitInlandStraights || fitCrowdedRim) && GetWaterAmount() < 70)
            || (finishedMap && size_.VisibleCellCount() >= 40000 && !UsesIslandWaterLayout(config_.landType));
        const bool onlyRampSpans = fitIslandRampSpans && !fitInlandStraights && !fitCrowdedRim;
        for (const auto& run : styleRuns) {
            if (!onlyRampSpans && (!fitInlandStraights || fitCrowdedRim || longStraight(run)))
                control.styleAnchors.push_back(run.at);
            if (fitRampSpans && run.acrossRamps) for (const auto at : run.rampFlanks) {
                control.styleAnchors.push_back(at);
                auto& excess = control.rampSpanningRuns[at];
                excess = (std::max)(excess,run.length-run.limit);
            }
        }
        if (!macroSites.empty() || fitInlandStraights || fitCrowdedRim || fitIslandRampSpans) {
            // Survey measured windows while the native walls still have
            // space around ramps and future road approaches.
            control.maxChanges = 8;
            control.totalBudget = 8000;
        }
        if (!repairStyleRuns || !control.styleAnchors.empty() || !macroSites.empty() || control.offerLegacyWave) {
            const auto fit=[&](const auto& ids,const auto& path,const auto& swept,bool macroImproved,bool legacyWave) {
                if(!commit(ids,path,swept,Edit::Search,macroImproved,legacyWave)) return false;
                if (legacyWave) DiagLog("CONTOUR-LEGACY-SITE cliff at=%d,%d",path[path.size()/2].x,path[path.size()/2].y);
                if(!macroSites.empty() || control.offerLegacyWave) MapGenShorePath::PublishSplice(pieces,shapes,ports,ids,path);
                return true;
            };
            changed+=MapGenShorePath::Refine(pieces,shapes,next,holds,eligible,fit,
                CoordHash(config_.mapRngSeed,globalOptions_.seed04C,0xC11FFu),&stats,control);
        }
    }
    if (largerCorners) DiagLog("NATIVE-CLIFF-CORNERS merged=%d",largerCorners);
    changed += largerCorners;
    timing.Pause();
    if (needsWholeAudit) {
        const auto fullProof = [&] {
            std::optional<Audit> final = Check(scene);
            if (final->HardErrors() || !WaterLandformsIntact(scene,&final,&retainedWaterComponents,nullptr,&retainedWaterfallFlow)) return false;
            audit = std::move(*final);
            return true;
        };
        if (!fullProof()) {
            const auto revert = [&](size_t first, size_t end) {
                for (size_t i = end; i-- > first;)
                    for (const auto& change : pendingProof[i]) scene.cells.at(change.at) = change.before;
            };
            const auto paint = [](const Cell& cell) {
                return std::tie(cell.tile, cell.sub, cell.level, cell.ramp, cell.sand);
            };
            // The last proven canvas is reached by undoing only the pending
            // log. Replay already fitted edits in contiguous batches, then
            // split a failed batch. An edit whose input changed is dependent
            // on a rejected edit and must not be stamped onto that input.
            revert(0, pendingProof.size());
            const auto replay = [&](const auto& self, size_t first, size_t end) -> int {
                if (first == end) return 0;
                const auto prior = scene;
                size_t written = first;
                for (; written < end; ++written) {
                    const auto& edit = pendingProof[written];
                    if (!std::all_of(edit.begin(), edit.end(), [&](const CellEdit& change) {
                        return paint(scene.cells.at(change.at)) == paint(change.before);
                    })) break;
                    for (const auto& change : edit) scene.cells.at(change.at) = change.after;
                }
                if (written == end && PreservesLandAccess(prior, scene) && fullProof())
                    return static_cast<int>(end - first);
                revert(first, written);
                if (end - first == 1) return 0;
                const size_t middle = first + (end - first) / 2;
                const int left = self(self, first, middle);
                return left + self(self, middle, end);
            };
            const size_t middle = pendingProof.size() / 2;
            const int first = replay(replay, 0, middle);
            const int kept = first + replay(replay, middle, pendingProof.size());
            changed -= static_cast<int>(pendingProof.size()) - kept;
            DiagLog("NATIVE-CLIFF grouped replay kept=%d/%zu", kept, pendingProof.size());
        }
    }
    if (deferredEdits) DiagLog("NATIVE-CLIFF grouped edits=%d", deferredEdits);
    if(stats.surveyedSites) DiagLog("CONTOUR-CATALOGUE cliff windows=%d improving=%d accepted=%d sites=%d editable=%d clipped=%d",
        stats.catalogueWindows,stats.catalogueChoices,stats.catalogueAccepted,stats.surveyedSites,stats.editableWindows,stats.clippedWindows);
    if(stats.legacyOffered)DiagLog("CONTOUR-LEGACY cliff offered=%d accepted=%d",stats.legacyOffered,stats.legacyAccepted);
    const int compacted = compactedBefore + (changed && !cornersOnly && !regionExamples ? compact() : 0);
#if RMG_DEV
    char profile[4]={};if(placedOnMap && GetEnvironmentVariableA("RMG_PROFILE_CONNECTIONS",profile,sizeof(profile)))
        std::printf("NATIVE-CLIFF-STYLE arcs=%d goals=%d style-reject=%d submits=%d accepted=%d rejected=%d,%d,%d,%d,%d ms=%llu\n",stats.arcs,stats.goals,stats.runs,stats.commits,changed,rejected[0],rejected[1],rejected[2],rejected[3],rejected[4],GetTickCount64()-started);
#endif
    if(compacted)DiagLog("NATIVE-CLIFF-STRIPS compacted=%d",compacted);
    return changed+compacted;
}
