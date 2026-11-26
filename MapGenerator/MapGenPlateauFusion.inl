namespace
{
    using namespace MapGenConnections;

    // Points from the inland plateau toward the coastal one. This can run
    // across a bank or along it when the neighboring massif lies to one side.
    struct FusionAxis
    {
        int x, y;
        int Normal(int px, int py) const { return x * px + y * py; }
        int Along(int px, int py) const { return x ? py : px; }
        int Normal(Port p) const { return Normal(p.x, p.y); }
        int Along(Port p) const { return Along(p.x, p.y); }
        int HighSide(Port p) const { return (p.dir % 2 ? y : x) * (p.side == 1 ? -1 : 1); }
    };

    // The shoulders set the span of each cut. The raised passage between
    // them can taper while still linking both floors.
    constexpr int MinimumSpliceWidth = 3;
    constexpr int MinimumCutSpan = 4;

    struct FusionSearchStats
    {
        int routed = 0, pieceOverlap = 0, blockedFloor = 0, detachedFloor = 0, bestWidth = 0, audits = 0, wholeAudits = 0;
        std::string firstIssue;
    };

    struct PlateauWallCut
    {
        std::vector<int> pieces;
        std::vector<Port> line;
        int alongLow = 0, alongHigh = 0;
    };

    MicroCliffEnd MicroEnd(const Port& port) { return {port.x, port.y, port.dir, port.side}; }

    std::pair<double, double> PortPoint(const Port& p)
    {
        return {p.x + .5 * DX[p.dir], p.y + .5 * DY[p.dir]};
    }

    bool DryPlateauGround(const Snapshot& scene, const Cell& cell)
    {
        return !cell.ramp && !cell.sand && !cell.waterfallPlane && !scene.shapes.count(cell.tile);
    }

    // Splice the dry returns of two already assembled contours. The old
    // boundary on either side of the excavation is retained byte for byte.
    template<class IsInlandFloor>
    bool StagePlateauFusion(const Snapshot& scene, const Audit& audit, const Contact& contact,
                            const std::set<XY>& coastalCore, IsInlandFloor isInlandFloor,
                            const PlateauWallCut& coast, const PlateauWallCut& inland,
                            FusionAxis axis, const std::vector<int>& slots, unsigned seed,
                            int requiredWidth, Snapshot& merged, std::vector<XY>& ground, int& width,
                            FusionSearchStats& stats)
    {
        const int base = contact.datum, high = base + 4;
        std::vector<Placement> removed;
        std::set<XY> cleared;
        int left = coast.line.front().x, top = coast.line.front().y, right = left, bottom = top;
        for (const auto* cut : {&coast, &inland}) for (int index : cut->pieces) {
            const auto& piece = audit.pieces[index];
            removed.push_back(piece);
            for (const auto& f : scene.shapes.at(piece.tile).frames) {
                const XY at{piece.x + f.x, piece.y + f.y};
                cleared.insert(at);
                left = (std::min)(left, at.first); right = (std::max)(right, at.first);
                top = (std::min)(top, at.second); bottom = (std::max)(bottom, at.second);
            }
        }
        left -= 3; right += 3; top -= 3; bottom += 3;
        // Both connector paths, their fill and the vacated shoulders are
        // confined to the splice. Keep whole neighboring images as read-only
        // context and audit the world only after a local draft survives.
        int halo = 2;
        for (const auto& entry : scene.shapes)
            halo = (std::max)({halo, entry.second.width + 2, entry.second.height + 2});
        const auto local = Crop(scene, left - halo, top - halo, right + halo, bottom + halo);
        const auto localAudit = Check(local);
        const auto tangent = [&](int x, int y) { return axis.Along(x, y); };
        const auto& lowerStart = coast.line.front();
        const auto& lowerEnd = inland.line.front();
        const auto& upperStart = coast.line.back();
        const auto& upperEnd = inland.line.back();
        const auto links = [&](int tile) { return MicroCliffLinks(scene.shapes.at(tile).slot); };
        const auto frames = [&](int tile) -> const std::vector<Frame>& { return scene.shapes.at(tile).frames; };
        std::set<XY> firstPathCells;
        const auto fits = [&](int tile, int x, int y, int bandLow, int bandHigh) {
            for (const auto& f : frames(tile)) {
                const XY at{x + f.x, y + f.y};
                const auto it = scene.cells.find(at);
                if (it == scene.cells.end() || it->second.locked || it->second.waterfallPlane
                    || at.first < left || at.first > right || at.second < top || at.second > bottom
                    || tangent(at.first, at.second) < bandLow || tangent(at.first, at.second) > bandHigh
                    || firstPathCells.count(at)) return false;
                if (!cleared.count(at) && (!DryPlateauGround(scene, it->second)
                    || (it->second.level != base && it->second.level != high))) return false;
            }
            return true;
        };
        const auto install = [&](const std::vector<DryCliffStep>& lower, const std::vector<DryCliffStep>& upper) {
            ++stats.routed;
            std::vector<Placement> added;
            auto trial = local;
            std::set<XY> newFrames;
            for (const auto* steps : {&lower, &upper}) for (const auto& step : *steps) {
                added.push_back({step.x, step.y, VisualVariant(scene, step.slot, step.x, step.y, seed), base, true});
                for (const auto& f : frames(step.slot)) {
                    const XY at{step.x + f.x, step.y + f.y};
                    newFrames.insert(at);
                    if (!cleared.count(at)) trial.cells.at(at).level = base + f.z;
                }
            }
            Snapshot staged;
            if (!StageReplacement(trial, removed, added, staged)) { ++stats.pieceOverlap; return false; }

            // The two old cuts and the two crosswise paths bound only the gap.
            // Use their native port coordinates to fill that gap at the old
            // high plane, and classify the vacated back frames with it.
            const auto pathLine = [&](const std::vector<DryCliffStep>& steps, Port start) {
                std::vector<std::pair<double, double>> line{PortPoint(start)};
                for (const auto& step : steps) {
                    const auto end = links(step.slot).ends[step.in ^ 1];
                    line.push_back(PortPoint({step.x + end.x, step.y + end.y, end.dir, end.side}));
                }
                return line;
            };
            std::vector<std::pair<double, double>> polygon;
            for (const auto& p : coast.line) polygon.push_back(PortPoint(p));
            const auto upperLine = pathLine(upper, upperStart);
            polygon.insert(polygon.end(), std::next(upperLine.begin()), upperLine.end());
            for (auto p = std::next(inland.line.rbegin()); p != inland.line.rend(); ++p)
                polygon.push_back(PortPoint(*p));
            const auto lowerLine = pathLine(lower, lowerStart);
            polygon.insert(polygon.end(), std::next(lowerLine.rbegin()), lowerLine.rend());

            std::vector<XY> joinedFloor;
            std::set<XY> vacatedShoulders;
            for (int y = top; y <= bottom; ++y) for (int x = left; x <= right; ++x) {
                const XY at{x,y};
                auto cell = staged.cells.find(at);
                const bool inside = Inside(polygon, x, y);
                if (!inside && !cleared.count(at)) continue;
                if (cell == staged.cells.end()) return false;
                if (newFrames.count(at)) continue;
                if (staged.shapes.count(cell->second.tile)) { ++stats.blockedFloor; return false; }
                if (cell->second.locked || !DryPlateauGround(staged, cell->second)
                    || (cell->second.level != base && cell->second.level != high)) return false;
                if (inside && cell->second.level != high) joinedFloor.push_back(at);
                if (inside) cell->second.level = high;
                else vacatedShoulders.insert(at);
            }
            // A back frame can straddle the old boundary. Restore each
            // uncovered shoulder to the plane of the surviving ground it
            // touches. Keeping its old frame elevation can leave a naked
            // height step even when both new wall paths join correctly.
            while (!vacatedShoulders.empty()) {
                std::vector<XY> patch{*vacatedShoulders.begin()};
                vacatedShoulders.erase(vacatedShoulders.begin());
                int level = -1;
                bool conflictingPlanes = false;
                for (size_t i = 0; i < patch.size(); ++i) for (int dir = 0; dir < 4; ++dir) {
                    const XY next{patch[i].first + DX[dir], patch[i].second + DY[dir]};
                    if (vacatedShoulders.erase(next)) { patch.push_back(next); continue; }
                    const auto cell = staged.cells.find(next);
                    if (cell == staged.cells.end() || !DryPlateauGround(staged, cell->second)
                        || std::find(patch.begin(), patch.end(), next) != patch.end()
                        || IsCliffBackCovered(staged, next)) continue;
                    if (cell->second.level != base && cell->second.level != high) continue;
                    conflictingPlanes |= level >= 0 && level != cell->second.level;
                    level = cell->second.level;
                }
                if (level >= 0 && !conflictingPlanes) for (const auto at : patch) staged.cells.at(at).level = level;
            }
            if (joinedFloor.empty()) return false;
            // Rerouting a cut can strand a small part of its former high
            // shoulder outside both new walls. Lower that pocket if it opens
            // directly onto the low plane and is detached from both floors.
            const std::set<XY> newFloor(joinedFloor.begin(), joinedFloor.end());
            constexpr size_t MaximumDiscardedShoulder = 36;
            for (const auto root : cleared) {
                const auto& first = staged.cells.at(root);
                if (first.level != high || first.locked || !DryPlateauGround(staged, first)) continue;
                bool lowEdge = false, retained = false;
                std::set<XY> surveyed{root};
                std::vector<XY> pocket{root};
                for (size_t i = 0; i < pocket.size() && !retained && pocket.size() <= MaximumDiscardedShoulder; ++i) {
                    const auto at = pocket[i];
                    const auto& cell = staged.cells.at(at);
                    retained = newFloor.count(at) || coastalCore.count(at) || cell.locked || cell.overlay >= 0
                        || at.first <= left || at.first >= right || at.second <= top || at.second >= bottom;
                    for (int d = 0; d < 4; ++d) {
                        const XY next{at.first + DX[d], at.second + DY[d]};
                        const auto neighbor = staged.cells.find(next);
                        if (neighbor == staged.cells.end()) { retained = true; continue; }
                        if (!DryPlateauGround(staged, neighbor->second)) continue;
                        if (neighbor->second.level == base) lowEdge = true;
                        else if (neighbor->second.level == high && surveyed.insert(next).second) pocket.push_back(next);
                    }
                }
                if (!retained && lowEdge && pocket.size() <= MaximumDiscardedShoulder)
                    for (const auto at : pocket) staged.cells.at(at).level = base;
            }
            // Count the contiguous high ground made from the new fill and
            // both original floors. The old cliff polygon spans the gap;
            // a shoulder can already be high just outside that polygon.
            const auto highFloor = [&](XY at) {
                const auto cell = staged.cells.find(at);
                return cell != staged.cells.end() && cell->second.level == high
                    && DryPlateauGround(staged, cell->second);
            };
            std::set<XY> reached{joinedFloor.front()};
            std::vector<XY> queue{joinedFloor.front()};
            for (size_t i = 0; i < queue.size(); ++i) for (int d = 0; d < 4; ++d) {
                const XY next{queue[i].first + DX[d], queue[i].second + DY[d]};
                if (next.first < left || next.first > right || next.second < top || next.second > bottom) continue;
                if (highFloor(next) && reached.insert(next).second) queue.push_back(next);
            }
            // A cut can be wide at both ends while the new wall paths pinch
            // together in the middle. Measure contiguous high floor on each
            // interior section of the splice before committing either path.
            const int from = (std::max)(axis.Normal(lowerEnd), axis.Normal(upperEnd));
            const int to = (std::min)(axis.Normal(lowerStart), axis.Normal(upperStart));
            int minimumWidth = to - from > 1 ? (std::numeric_limits<int>::max)() : 0;
            const int floorLow = (std::min)(axis.Along(lowerStart), axis.Along(lowerEnd)) - 2;
            const int floorHigh = (std::max)(axis.Along(upperStart), axis.Along(upperEnd)) + 2;
            for (int n = from + 1; n < to; ++n) {
                int widest = 0, run = 0;
                for (int a = floorLow; a <= floorHigh; ++a) {
                    const XY at = axis.x ? XY{n * axis.x, a} : XY{a, n * axis.y};
                    run = reached.count(at) ? run + 1 : 0;
                    widest = (std::max)(widest, run);
                }
                minimumWidth = (std::min)(minimumWidth, widest);
            }
            const int narrowerCut = (std::min)(coast.alongHigh - coast.alongLow, inland.alongHigh - inland.alongLow);
            stats.bestWidth = (std::max)(stats.bestWidth, minimumWidth);
            if (minimumWidth < (std::max)(requiredWidth, 2 * narrowerCut / 3)) return false;

            // A wide corridor inside the fill still fails if a surviving
            // shoulder separates it from either original floor. Use only
            // unchanged high ground to establish the two attachments.
            bool reachesCoast = false;
            bool reachesInland = false;
            for (const auto at : reached) {
                const auto& old = scene.cells.at(at);
                if (old.level != high || !DryPlateauGround(scene, old)) continue;
                reachesCoast |= axis.Normal(at.first, at.second) >= to && coastalCore.count(at) != 0;
                reachesInland |= axis.Normal(at.first, at.second) <= from && isInlandFloor(at);
                if (reachesCoast && reachesInland) break;
            }
            if (!reachesCoast || !reachesInland) { ++stats.detachedFloor; return false; }
            const auto accepts = [&](const Snapshot& before, const Snapshot& after, const Audit& prior, const Audit& proof) {
                if (PreservesHardConstraints(before, after, prior, proof)) return true;
                ++stats.audits;
                if (stats.firstIssue.empty()) {
                    for (const auto& issue : proof.issues) {
                        if (!issue.hard) continue;
                        const auto old = std::find_if(prior.issues.begin(), prior.issues.end(), [&](const Issue& known) {
                            return known.hard && known.code == issue.code && known.x == issue.x && known.y == issue.y;
                        });
                        if (old != prior.issues.end()) continue;
                        stats.firstIssue = issue.code + "@" + std::to_string(issue.x) + "," + std::to_string(issue.y);
                        break;
                    }
                }
                return false;
            };
            if (!accepts(local, staged, localAudit, Check(staged))) return false;
            auto whole = scene;
            for (const auto& entry : staged.cells) whole.cells.at(entry.first) = entry.second;
            ++stats.wholeAudits;
            if (!accepts(scene, whole, audit, Check(whole))) return false;
            if (!PreservesLandAccess(scene, whole)) { ++stats.audits; return false; }
            merged = std::move(whole);
            ground = std::move(joinedFloor);
            width = minimumWidth;
            return true;
        };
        const auto along = [&](Port p) { return tangent(p.x, p.y); };
        const int lowerMin = (std::min)(along(lowerStart), along(lowerEnd)) - 2;
        const int lowerMax = (std::max)(along(lowerStart), along(lowerEnd)) + 2;
        const int upperMin = (std::min)(along(upperStart), along(upperEnd)) - 2;
        const int upperMax = (std::max)(along(upperStart), along(upperEnd)) + 2;
        const auto routeLength = [](Port a, Port b) { return std::abs(a.x - b.x) + std::abs(a.y - b.y) + 4; };
        const auto fitsUpper = [&](int tile, int x, int y) { return fits(tile, x, y, upperMin, upperMax); };
        const auto upperGoal = MicroEnd(Across(upperEnd));
        const int upperLength = routeLength(upperStart, upperEnd);
        // Prove the upper corridor before routing the lower one. Its static
        // guide stays a lower bound when a lower route reserves extra cells.
        const auto upperGuide = BuildDryCliffGuide(upperGoal, slots, upperLength, links, fitsUpper);
        if (!upperGuide.count(DryCliffPortKey(MicroEnd(upperStart)))) return false;
        int budget = 420;
        return FindDryCliffPath(MicroEnd(lowerStart), MicroEnd(Across(lowerEnd)), slots,
            routeLength(lowerStart, lowerEnd), budget, links, frames,
            [&](int tile,int x,int y) { return fits(tile, x, y, lowerMin, lowerMax); },
            [&](const std::vector<DryCliffStep>& lower) {
                firstPathCells.clear();
                for (const auto& step : lower) for (const auto& f : frames(step.slot))
                    firstPathCells.emplace(step.x + f.x, step.y + f.y);
                const bool fused = FindDryCliffPath(MicroEnd(upperStart), upperGoal, slots,
                    upperLength, budget, links, frames, fitsUpper,
                    [&](const std::vector<DryCliffStep>& upper) { return install(lower, upper); }, &upperGuide);
                firstPathCells.clear();
                return fused;
            });
    }
}

void RandomMapGenerator::PlanPlateauWaterContactFusions(MapGenConnections::Snapshot& scene,
                                                         std::vector<PlateauWaterContact>& contacts)
{
    using namespace MapGenConnections;
    if (ordinaryPlateauCells_.empty()) return;
    const int side = size_.workSide;
#if RMG_DEV
    const auto save = [&](const wchar_t* stage) {
        if (!GetEnvironmentVariableW(L"RMG_CAPTURE_PLATEAU_FUSION", nullptr, 0)) return;
        const auto path = outputDir_ + L"plateau-fusion-" + std::to_wstring(config_.mapRngSeed) + L"-" + stage + L".state";
        std::ofstream out(path.c_str());
        out << size_.mapWidth << ' ' << size_.mapHeight << ' ' << baseLevel_ << '\n';
        for (const auto& entry : scene.cells) {
            const auto& at = entry.first;
            const auto& c = entry.second;
            const size_t index = at.first + at.second * side;
            const int mark = index < decorativeTerrain_.size() ? decorativeTerrain_[index] : 0;
            out << at.first << ' ' << at.second << ' ' << c.tile << ' ' << c.sub << ' ' << c.level << ' '
                << c.ramp << ' ' << c.locked << ' ' << mark << ' ' << c.overlay << ' ' << c.overlayData << '\n';
        }
    };
#else
    (void)side;
    const auto save = [](const wchar_t*) {};
#endif
    save(L"before");
    const auto ordinary = [&](XY at) {
        const auto* cell = GetCellAt(at.first, at.second);
        return cell && ordinaryPlateauCells_[at.first + side * at.second];
    };
    std::vector<int> slots;
    std::set<std::vector<int>> geometries;
    for (const auto& entry : scene.shapes) {
        const int tile = entry.first;
        const auto& shape = entry.second;
        if (shape.kind != Kind::Cliff || shape.ports.size() != 2 || shape.frames.empty()) continue;
        if (geometries.insert(MapGenPathStyle::NativeGeometry(shape.ports, shape.frames)).second)
            slots.push_back(tile);
    }
    for (auto& plan : contacts) {
        if (!plan.ordinaryWall.empty()) continue;
        const auto started = GetTickCount64();
        const auto audit = Check(scene);
        const auto coastalFrames = ContactWallFrames(scene, plan.wall);
        const std::set<XY> coastalCore(plan.dryCore.begin(), plan.dryCore.end());
        std::map<Key, std::pair<int,int>> ports;
        // Only whole, ordinary dry cliff images can be cut. Water joints,
        // slopes, bridge shoulders and later map objects never enter a cut.
        std::vector<int> owner(audit.pieces.size(), 0);
        for (size_t i = 0; i < audit.pieces.size(); ++i) {
            const auto& p = audit.pieces[i];
            const auto& shape = scene.shapes.at(p.tile);
            if (!p.complete || p.datum != plan.datum || shape.kind != Kind::Cliff || shape.ports.size() != 2) continue;
            bool fits = true, coast = false, inland = false;
            for (const auto& f : shape.frames) {
                const XY at{p.x + f.x, p.y + f.y};
                const auto cell = scene.cells.find(at);
                if (cell == scene.cells.end() || cell->second.locked || cell->second.waterfallPlane) { fits = false; break; }
                coast |= coastalFrames.count(at) != 0;
                for (int y=-1; y<=1 && !inland; ++y) for (int x=-1; x<=1; ++x)
                    inland |= ordinary({at.first + x, at.second + y});
            }
            if (!fits) continue;
            owner[i] = coast ? 1 : inland ? 2 : 0;
            for (int end = 0; end < 2; ++end) ports.emplace(KeyOf(At(p, shape.ports[end])), std::make_pair(static_cast<int>(i),end));
        }
        const auto depth = [&](Port p) {
            return (plan.shore.first - p.x) * plan.intoX + (plan.shore.second - p.y) * plan.intoY;
        };
        const FusionAxis axes[] = {{plan.intoX, plan.intoY}, {plan.intoY, plan.intoX},
            {-plan.intoY, -plan.intoX}, {-plan.intoX, -plan.intoY}};
        struct Choice { FusionAxis axis; PlateauWallCut coast, inland; int rank; };
        std::vector<Choice> choices;
        for (const auto axis : axes) {
            const auto along = [&](Port p) { return axis.Along(p); };
            const auto normal = [&](Port p) { return axis.Normal(p); };
            std::vector<PlateauWallCut> cuts[2];
            for (size_t i = 0; i < audit.pieces.size(); ++i) {
                if (!owner[i]) continue;
                const auto& first = audit.pieces[i];
                const auto& shape = scene.shapes.at(first.tile);
                for (int in = 0; in < 2; ++in) {
                    Port start = At(first, shape.ports[in]);
                    if (owner[i] == 1 && depth(start) < 6) continue;
                    PlateauWallCut cut;
                    cut.line.push_back(start);
                    int id = static_cast<int>(i), entering = in, facing = 0;
                    while (id >= 0 && owner[id] == owner[i]
                           && std::find(cut.pieces.begin(), cut.pieces.end(), id) == cut.pieces.end()) {
                        const auto& p = audit.pieces[id];
                        const auto& art = scene.shapes.at(p.tile);
                        const Port out = At(p, art.ports[entering ^ 1]);
                        // Keep a winding shoulder eligible as the span grows.
                        // The native paths and the floor audit decide whether
                        // the larger cut can actually be closed.
                        const int span = along(out) - along(start);
                        if ((owner[i] == 1 && depth(out) < 6) || span < -2
                            || std::abs(normal(out) - normal(start)) > 6 + (std::max)(0, span) / 3) break;
                        cut.pieces.push_back(id);
                        cut.line.push_back(out);
                        facing += axis.HighSide(out) * (owner[i] == 1 ? 1 : -1);
                        cut.alongLow = along(start); cut.alongHigh = along(out);
                        if (cut.alongHigh - cut.alongLow >= MinimumCutSpan && facing > 0)
                            cuts[owner[i]-1].push_back(cut);
                        const auto next = ports.find(KeyOf(Across(out)));
                        if (next == ports.end()) break;
                        id = next->second.first;
                        entering = next->second.second;
                    }
                }
            }
            DiagLog("PLATEAU-FUSION cut-axis=%d,%d coast=%zu inland=%zu", axis.x, axis.y, cuts[0].size(), cuts[1].size());
            const auto consider = [&](const PlateauWallCut& c, const PlateauWallCut& i, int extraRank) {
                if (&c == &i) return;
                const int aligned = std::abs(c.alongLow - i.alongLow) + std::abs(c.alongHigh - i.alongHigh);
                if (aligned > 12) return;
                const int g0 = normal(c.line.front()) - normal(i.line.front());
                const int g1 = normal(c.line.back()) - normal(i.line.back());
                if (g0 < 1 || g1 < 1 || g0 > 19 || g1 > 19) return;
                const int width = (std::min)(c.alongHigh, i.alongHigh) - (std::max)(c.alongLow, i.alongLow);
                const int setback = (std::max)(normal(i.line.front()), normal(i.line.back()));
                if ((std::min)(normal(c.line.front()), normal(c.line.back())) <= setback) return;
                const auto pointsIntoGap = [&](Port p, int direction) { return axis.Normal(DX[p.dir], DY[p.dir]) == direction; };
                const int suitableEnds = pointsIntoGap(c.line.front(), 1) + pointsIntoGap(c.line.back(), 1)
                    + pointsIntoGap(i.line.front(), -1) + pointsIntoGap(i.line.back(), -1);
                choices.push_back({axis, c, i,
                    extraRank + (g0 + g1) * 5 + aligned * 7 - width * 13 - suitableEnds * 8});
            };
            for (size_t a = 0; a < cuts[0].size(); ++a) for (size_t b = 0; b < cuts[1].size(); ++b)
                consider(cuts[0][a], cuts[1][b], 0);
            if (cuts[0].empty()) {
                // A river bank built only from dry cliff has no water-side wall
                // to pair with, so its contact plateau can never be spliced
                // back into the massif behind it.  Pair two inland cuts
                // instead; ranked behind real coast/inland pairs.
                for (size_t a = 0; a < cuts[1].size(); ++a) for (size_t b = 0; b < cuts[1].size(); ++b)
                    consider(cuts[1][a], cuts[1][b], 1000);
            }
        }
        constexpr size_t attempts = 32;
        const auto shoulder = [](const Choice& choice) {
            return (std::min)(choice.coast.alongHigh - choice.coast.alongLow,
                choice.inland.alongHigh - choice.inland.alongLow);
        };
        std::stable_sort(choices.begin(), choices.end(), [&](const Choice& a, const Choice& b) {
            const bool wideA = shoulder(a) >= MinimumFusionWidth - 1;
            const bool wideB = shoulder(b) >= MinimumFusionWidth - 1;
            return wideA != wideB ? wideA : a.rank < b.rank;
        });
        DiagLog("PLATEAU-FUSION river=%d shore=%d,%d cut-pairs=%zu", plan.river,
                plan.shore.first, plan.shore.second, choices.size());
        int tried = 0;
        int widest = 0;
        std::map<std::pair<int,int>, int> narrowTries;
        Snapshot bestScene;
        std::vector<XY> bestGround;
        std::vector<Placement> bestWall;
        FusionSearchStats stats;
        // Small changes in artistic end caps can enumerate the same two
        // connector lanes. Spread attempts across distinct lane positions.
        std::map<std::tuple<int, int, int, int, int, int>, int> lanes;
        for (const auto& choice : choices) {
            if (static_cast<size_t>(tried) >= attempts) break;
            const auto& coast = choice.coast;
            const auto& inland = choice.inland;
            // A diagonal splice can be wider than the overlap between its
            // endpoints. Bound it by the full tangent interval of the two lanes.
            const int widestLane = (std::max)(coast.alongHigh, inland.alongHigh)
                - (std::min)(coast.alongLow, inland.alongLow) + 5;
            if (widestLane <= widest) continue;
            const bool wideShoulders = shoulder(choice) >= MinimumFusionWidth - 1;
            auto& axisAttempts = narrowTries[{choice.axis.x, choice.axis.y}];
            if (!wideShoulders && axisAttempts >= 8) continue;
            const auto lane = std::make_tuple(choice.axis.x, choice.axis.y,
                coast.alongLow / 2, coast.alongHigh / 2, inland.alongLow / 2, inland.alongHigh / 2);
            if (lanes[lane]++ >= 2) continue;
            ++tried;
            if (!wideShoulders) ++axisAttempts;
            Snapshot merged;
            std::vector<XY> ground;
            int width = 0;
            const int minimumWidth = wideShoulders ? 5 : MinimumSpliceWidth;
            if (!StagePlateauFusion(scene, audit, plan, coastalCore, ordinary, coast, inland, choice.axis, slots, config_.mapRngSeed,
                                    (std::max)(minimumWidth, widest + 1), merged, ground, width, stats)) continue;
            std::vector<Placement> retainedWall;
            for (const auto& terminal : {inland.line.front(), inland.line.back()}) {
                const auto retained = ports.find(KeyOf(Across(terminal)));
                if (retained == ports.end()) continue;
                const int id = retained->second.first;
                if (owner[id] == 2 && std::find(inland.pieces.begin(), inland.pieces.end(), id) == inland.pieces.end())
                    retainedWall.push_back(audit.pieces[id]);
            }
            if (retainedWall.empty()) continue;
            plan.ordinaryWall = std::move(retainedWall);
            if (!CheckPlateauWaterContacts(merged, contacts) || !RiverFallChainIntact(merged)) {
                DiagLog("PLATEAU-FUSION rejected water/ordinary-wall witness shore=%d,%d width=%d", plan.shore.first, plan.shore.second, width);
                plan.ordinaryWall.clear();
                continue;
            }
            bestWall = std::move(plan.ordinaryWall);
            plan.ordinaryWall.clear();
            bestGround = std::move(ground);
            bestScene = std::move(merged);
            widest = width;
        }
        if (widest) {
            plan.ordinaryWall = std::move(bestWall);
            plan.mergedGround = std::move(bestGround);
            plan.fusionWidth = widest;
            scene = std::move(bestScene);
            DiagLog("PLATEAU-FUSION planned shore=%d,%d retained=%zu connected-floor=%zu width=%d", plan.shore.first,
                    plan.shore.second, plan.ordinaryWall.size(), plan.mergedGround.size(), plan.fusionWidth);
        }
        if (tried) DiagLog("PLATEAU-FUSION search pairs=%d routed=%d overlap=%d blocked=%d detached=%d width=%d audit=%d whole=%d ms=%llu first=%s",
            tried, stats.routed, stats.pieceOverlap, stats.blockedFloor, stats.detachedFloor, stats.bestWidth,
            stats.audits, stats.wholeAudits, GetTickCount64() - started, stats.firstIssue.c_str());
    }
    save(L"after");
}
