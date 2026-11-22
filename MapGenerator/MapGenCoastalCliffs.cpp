#include "pch.h"
#include "MapGen.h"
#include "MapGenTiming.h"
#include "MapGenDryCliffPath.h"
#include "MapGenControls.h"
#include "MapGenHillSurface.h"
#include "MapGenWoodBridges.h"
#include "MapGenShorePath.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <fstream>
#include <map>
#include <queue>
#include <set>
#include <tuple>
#include <unordered_map>

namespace
{
    using namespace MapGenConnections;
    enum CoastStep {
        CoastSnapshot, CoastOutline, CoastPortGraph, CoastRootArcs, CoastReturnGuide, CoastReturnSearch,
        CoastRing, CoastFloor, CoastStamp, ShorePrepare, ShoreAudit, ShoreSearch, ShoreFitArt, ShoreReturnGuide,
        ShoreBacktrack, ShoreStamp, ShoreMaterial, CoastDraftAudit, CoastJointRepair, CoastRepairWetContact,
        CoastWetRejoin, CoastWetRepairSwaps, CoastRepairSwaps, CoastCommitAudit, CoastRamps, CoastBackshore, CoastLocalProof, CoastWaterProof,
        CoastBankSpan, CoastWholeProof, CoastRecord, CoastStepCount
    };
    constexpr const char* CoastSteps[CoastStepCount] = {
        "snapshot-and-baseline", "outline-and-window", "port-graph", "start-arcs", "return-guide", "return-search",
        "assemble-ring", "check-floor", "stamp-draft", "shore-prepare", "shore-audit", "shore-pair-ports",
        "shore-fit-tiles", "shore-return-guide", "shore-backtrack", "shore-stamp", "shore-material", "audit-draft",
        "repair-joints", "repair-wet-contact", "wet-repair-rejoin", "wet-repair-swaps",
        "repair-native-swaps", "audit-commit-entry", "ramps-and-wet-faces",
        "restore-backshore", "validate-local", "validate-waterway",
        "measure-bank-span", "validate-whole-map", "record-edits"
    };
    using CoastTiming = MapGenTiming::Breakdown<CoastStepCount>;
    constexpr int DX[]={0,1,0,-1},DY[]={-1,0,1,0};
    constexpr int SectionX[]={0,1,0,-1,1,1,-1,-1}, SectionY[]={-1,0,1,0,-1,1,1,-1};
    constexpr int MinimumBankLength = 8;
    constexpr int LongBankLength = 31;
    constexpr int NarrowRiverBedWidth = 11;
    constexpr int ShoreAdjustment = 2;
    constexpr int MinimumPeninsulaDepth = 2;
    constexpr int MinimumFusionWidth = 8;
    constexpr uint8_t ReservedContact = 1;
    constexpr uint8_t ReservedDatumBase = ReservedContact + 1;
    constexpr uint8_t ReservedFootprint = 0x80;
    constexpr uint8_t ReservedCliffBack = 0x40;
    constexpr uint8_t ReservedFlags = ReservedFootprint | ReservedCliffBack;
    constexpr uint8_t ReservedDatumMask = 0x3f;
    using Key=std::tuple<int,int,int,int,int,Domain>;
    Key KeyOf(const Port& e) {return {e.x,e.y,e.dir,e.side,e.datum,e.domain};}
    Port At(const Placement& p,Port e) {e.x+=p.x;e.y+=p.y;e.datum+=p.datum;return e;}
    Port Across(Port e) {e.x+=DX[e.dir];e.y+=DY[e.dir];e.dir^=2;return e;}
    const Frame* FrameAt(const Shape& s,int sub) {for(const auto& f:s.frames)if(f.sub==sub)return &f;return nullptr;}
    bool OpenWater(const Shape& s) {return s.kind==Kind::Water && s.slot!=7 && s.slot!=8 && s.slot!=14;}

    bool WetAt(const Snapshot& scene, XY at, int datum)
    {
        const auto cell = scene.cells.find(at);
        if (cell == scene.cells.end() || (datum >= 0 && cell->second.level != datum)) return false;
        const auto art = scene.shapes.find(cell->second.tile);
        if (art == scene.shapes.end()) return false;
        if (art->second.kind == Kind::Water) return true;
        const auto* frame = FrameAt(art->second, cell->second.sub);
        if (frame && art->second.kind == Kind::WaterBridge)
            return art->second.slot == 1 ? frame->y == 1 || frame->y == 2 : frame->x == 1 || frame->x == 2;
        return frame && (frame->terrain == 9 || frame->terrain == 10)
            && (art->second.kind == Kind::Shore || art->second.kind == Kind::WaterCliff
                || (art->second.kind == Kind::WoodBridge && frame->z == 0));
    }

    bool RiverBedAt(const Snapshot& scene, XY at, int datum)
    {
        if (WetAt(scene, at, datum)) return true;
        const auto cell = scene.cells.find(at);
        if (cell == scene.cells.end() || cell->second.level != datum) return false;
        const auto art = scene.shapes.find(cell->second.tile);
        if (art == scene.shapes.end() || (art->second.kind != Kind::Shore
            && !(art->second.kind == Kind::WaterCliff && art->second.slot >= 23))) return false;
        const auto* frame = FrameAt(art->second, cell->second.sub);
        return frame && frame->z == 0 && frame->terrain == 14;
    }

    std::set<XY> ConnectedWater(const Snapshot& scene, XY root, int datum,
                                const std::set<XY>* area = nullptr, bool includeBeach = false)
    {
        const auto onSurface = includeBeach ? RiverBedAt : WetAt;
        if ((area && !area->count(root)) || !onSurface(scene, root, datum)) return {};
        std::set<XY> reached{root};
        std::deque<XY> pending{root};
        while (!pending.empty()) {
            const auto xy = pending.front();
            pending.pop_front();
            for (int d = 0; d < 4; ++d) {
                const XY next{xy.first + DX[d], xy.second + DY[d]};
                if ((!area || area->count(next)) && !reached.count(next) && onSurface(scene, next, datum)
                    && reached.insert(next).second)
                    pending.push_back(next);
            }
        }
        return reached;
    }

    using Contact = RandomMapGenerator::PlateauWaterContact;

    XY StationPoint(const Contact::RiverSection& section, int offset)
    {
        return {section.center.first + SectionX[section.outward] * offset,
                section.center.second + SectionY[section.outward] * offset};
    }

    bool IsNarrowBank(const Contact& contact)
    {
        const auto& sections = contact.riverSections;
        return !sections.empty() && 2 * std::count_if(sections.begin(), sections.end(), [](const auto& section) {
            return section.toBank + section.toOpposite + 1 <= NarrowRiverBedWidth;
        }) >= static_cast<int>(sections.size());
    }

    bool IsRaisedRearBank(const Contact& contact, int base)
    {
        return contact.river >= 0 && contact.datum > base && contact.bendStation < 0
            && contact.intoX + contact.intoY < 0;
    }

    std::set<XY> RiverChannel(const Snapshot& scene, int datum,
                             const std::vector<Contact::RiverSection>& sections, const std::set<XY>& channel,
                             bool allowDetour = false)
    {
        if (sections.empty()) return {};
        // Follow the water and native beaches within the original river bed.
        // A join may move the center of a section sideways, while every
        // station between the two original ends must still contain water.
        const auto& entry = sections.front();
        std::set<XY> tried;
        for (int n = -entry.toOpposite - ShoreAdjustment; n <= entry.toBank + ShoreAdjustment; ++n) {
            const auto start = StationPoint(entry, n);
            if (tried.count(start)) continue;
            auto reached = ConnectedWater(scene, start, datum, &channel, true);
            if (reached.empty()) continue;
            const auto inComponent = [&](const Contact::RiverSection& section) {
                for (int d = -section.toOpposite - ShoreAdjustment; d <= section.toBank + ShoreAdjustment; ++d)
                    if (reached.count(StationPoint(section, d))) return true;
                return false;
            };
            const bool through = allowDetour ? inComponent(sections.back())
                : std::all_of(sections.begin(), sections.end(), inComponent);
            if (through
                && std::any_of(reached.begin(), reached.end(), [&](XY at) { return WetAt(scene, at, datum); }))
                return reached;
            tried.insert(reached.begin(), reached.end());
        }
        return {};
    }

    std::set<XY> RiverChannel(const Snapshot& scene, const Contact& contact)
    {
        // A fitted narrow bank may move the middle of the river slightly.
        // Its two ends still need a connected route through the same bed.
        const bool allowDetour = contact.bendStation < 0 && IsNarrowBank(contact)
            && (contact.bankSpan >= LongBankLength || IsRaisedRearBank(contact, scene.baseLevel));
        return RiverChannel(scene, contact.datum, contact.riverSections, contact.channelArea, allowDetour);
    }

    std::set<XY> RiverBedRoute(const Snapshot& scene, const Contact& contact)
    {
        const auto bed = RiverChannel(scene, contact);
        if (bed.empty()) return {};
        std::set<XY> destinations;
        const auto& last = contact.riverSections.back();
        for (int n = -last.toOpposite - ShoreAdjustment; n <= last.toBank + ShoreAdjustment; ++n) {
            const auto at = StationPoint(last, n);
            if (bed.count(at)) destinations.insert(at);
        }
        const auto& first = contact.riverSections.front();
        std::map<XY, XY> parents;
        std::vector<XY> pending;
        for (int n = -first.toOpposite - ShoreAdjustment; n <= first.toBank + ShoreAdjustment; ++n) {
            const auto at = StationPoint(first, n);
            if (bed.count(at)) {
                parents.emplace(at, at);
                pending.push_back(at);
            }
        }
        for (size_t i = 0; i < pending.size(); ++i) {
            const auto at = pending[i];
            if (destinations.count(at)) {
                std::set<XY> route;
                for (auto p = at; ; p = parents.at(p)) {
                    route.insert(p);
                    if (parents.at(p) == p) return route;
                }
            }
            for (int d = 0; d < 4; ++d) {
                const XY next{at.first + DX[d], at.second + DY[d]};
                if (bed.count(next) && parents.emplace(next, at).second) pending.push_back(next);
            }
        }
        return {};
    }

    bool OpposingBanks(const Contact& a, const Contact& b)
    {
        return a.river >= 0 && a.river == b.river && a.datum == b.datum && a.bank != b.bank;
    }

    std::set<int> CliffBankStations(const Snapshot& scene, int datum, int bendStation,
                                   const std::vector<Contact::RiverSection>& sections,
                                   const std::set<XY>& wet, const std::set<XY>& wall)
    {
        std::set<int> stations;
        bool wetFaceBefore = false, wetFaceAfter = false;
        for (const auto& section : sections) {
            bool wetEdge = false;
            // Move outward on the chosen bank of this actual section. A dry
            // strip between the wetted surface and a wall breaks contact.
            for (int n = -section.toOpposite; n <= section.toBank + 3; ++n) {
                const XY at = StationPoint(section, n);
                const auto cell = scene.cells.find(at);
                if (cell == scene.cells.end()) {
                    wetEdge = false;
                    continue;
                }
                if (n >= 0 && wetEdge && wall.count(at)) {
                    const auto shape = scene.shapes.find(cell->second.tile);
                    const auto* frame = shape == scene.shapes.end() ? nullptr : FrameAt(shape->second, cell->second.sub);
                    if (frame && cell->second.level - frame->z == datum) {
                        stations.insert(section.station);
                        if (shape->second.kind == Kind::WaterCliff) {
                            wetFaceBefore |= section.station < bendStation;
                            wetFaceAfter |= section.station > bendStation;
                        }
                        break;
                    }
                }
                wetEdge = wet.count(at) || (wetEdge && RiverBedAt(scene, at, datum));
            }
        }
        if (bendStation >= 0 && !(wetFaceBefore && wetFaceAfter)) return {};
        return stations;
    }

    std::set<int> CliffBankStations(const Snapshot& scene, const Contact& contact, const std::set<XY>& wall)
    {
        return CliffBankStations(scene, contact.datum, contact.bendStation, contact.riverSections,
            RiverChannel(scene, contact), wall);
    }

    int ConsecutiveStations(const std::set<int>& stations, const std::set<int>* opposing = nullptr)
    {
        int best = 0, length = 0, previous = -2;
        for (int station : stations) {
            if (opposing && !opposing->count(station)) continue;
            length = station == previous + 1 ? length + 1 : 1;
            best = (std::max)(best, length);
            previous = station;
        }
        return best;
    }

    int AdditionalBankSpan(const Snapshot& scene, int datum, const Contact::BankReach& bank,
                           const std::set<XY>& wall, const std::set<XY>& riverNetwork)
    {
        if (bank.sections.empty()) return 0;
        const auto wet = RiverChannel(scene, datum, bank.sections, bank.channel);
        if (wet.empty() || !riverNetwork.count(*wet.begin())) return 0;
        const auto recorded = CliffBankStations(scene, datum, -1, bank.sections, wet, wall);
        std::set<int> slices;
        for (const auto& section : bank.sections) if (recorded.count(section.station))
            slices.insert(SectionX[section.outward] ? section.center.second : section.center.first);
        return ConsecutiveStations(slices);
    }

    int BankSpan(const Contact& contact, const std::set<int>& stations, const std::set<int>* opposite = nullptr)
    {
        const auto covered = [&](int station) {
            return stations.count(station) && (!opposite || opposite->count(station));
        };
        if (contact.bendStation < 0) {
            // The straight fitter can revisit one projected section while
            // following a wavy centerline. Credit that physical slice once.
            std::set<int> slices;
            for (const auto& section : contact.riverSections)
                if (covered(section.station))
                    slices.insert(contact.intoX ? section.center.second : section.center.first);
            return ConsecutiveStations(slices);
        }
        const int turn = contact.bendStation;
        // Measure just the continuous reach that includes both shoulders of
        // the designated turn. Long disjoint runs elsewhere cannot count.
        if (!covered(turn)) return 0;
        int first = turn, last = turn;
        while (covered(first - 1)) --first;
        while (covered(last + 1)) ++last;
        return first <= turn - 2 && last >= turn + 2 ? last - first + 1 : 0;
    }

    int PairSpan(const Contact& a, const Contact& b, const std::set<int>& first, const std::set<int>& second)
    {
        if (a.bendStation >= 0 || b.bendStation >= 0) {
            if (a.bendStation != b.bendStation) return 0;
            return BankSpan(a, first, &second);
        }
        return BankSpan(a, first, &second);
    }

    std::set<XY> ContactWallFrames(const Snapshot& scene, const std::vector<Placement>& bank)
    {
        std::set<XY> result;
        std::set<std::tuple<int, int, int, int>> heads;
        for (const auto& piece : bank) for (const auto& frame : scene.shapes.at(piece.tile).frames) {
            const XY at{piece.x + frame.x, piece.y + frame.y};
            const auto cell = scene.cells.find(at);
            if (cell == scene.cells.end()) continue;
            const auto art = scene.shapes.find(cell->second.tile);
            if (art == scene.shapes.end()) continue;
            if (art->second.kind == Kind::Cliff || art->second.kind == Kind::WaterCliff) {
                result.insert(at);
            } else if (art->second.kind == Kind::WoodBridge) {
                const auto* sub = FrameAt(art->second, cell->second.sub);
                if (sub) heads.emplace(at.first - sub->x, at.second - sub->y,
                    art->first, cell->second.level - sub->z);
            }
        }
        // A bridge replaces a complete section of the bank, including its
        // lower edge beyond the old cliff frames. Count that actual owner,
        // while the separate wet flood still checks the channel under it.
        for (const auto& head : heads) {
            int x, y, tile, datum;
            std::tie(x, y, tile, datum) = head;
            const auto& frames = scene.shapes.at(tile).frames;
            const bool complete = std::all_of(frames.begin(), frames.end(), [&](const Frame& frame) {
                const auto cell = scene.cells.find({x + frame.x, y + frame.y});
                return cell != scene.cells.end() && cell->second.tile == tile && cell->second.sub == frame.sub
                    && cell->second.level == datum + frame.z;
            });
            if (complete) for (const auto& frame : frames) result.emplace(x + frame.x, y + frame.y);
        }
        return result;
    }

    // Measure a straight run into the old, open lake. An isolated raised cell
    // or a high island disconnected from the ordinary dry core proves nothing.
    int PeninsulaDepth(const Snapshot& scene, const Contact& plan, std::set<XY>* reserve = nullptr)
    {
        // The peninsula is still part of the upper plane after normal relief
        // and LAT. Follow matching walkable edges instead of freezing a flat
        // path through the middle of its floor.
        constexpr int edge[4][2] = {{0,1},{1,2},{3,2},{0,3}};
        const auto ground = [&](XY at) -> const Cell* {
            const auto c = scene.cells.find(at);
            if (c == scene.cells.end() || c->second.ramp < 0 || c->second.ramp >= 19
                || scene.shapes.count(c->second.tile)) return nullptr;
            return &c->second;
        };
        const auto* core = ground(plan.core);
        if (plan.reclaimedWater.empty() || !core) return 0;
        std::set<XY> reached{plan.core};
        std::vector<XY> queue{plan.core};
        std::map<XY, XY> parents;
        for (size_t i = 0; i < queue.size(); ++i) {
            const XY at = queue[i];
            const auto& floor = scene.cells.at(at);
            for (int d = 0; d < 4; ++d) {
                const XY next{at.first + DX[d], at.second + DY[d]};
                const auto* step = ground(next);
                if (!step || reached.count(next)) continue;
                bool joined = true;
                for (int k = 0; k < 2; ++k) {
                    const int here = floor.level + MapGenHills::Corners[floor.ramp][edge[d][k]];
                    const int there = step->level + MapGenHills::Corners[step->ramp][edge[d ^ 2][k]];
                    joined &= here > plan.datum && here == there;
                }
                if (joined) {
                    reached.insert(next);
                    queue.push_back(next);
                    if (reserve) parents.emplace(next, at);
                }
            }
        }
        const std::set<XY> reclaimed(plan.reclaimedWater.begin(), plan.reclaimedWater.end());
        int depth = 0;
        XY first{}, last{};
        for (auto at : reclaimed) {
            const XY back{at.first - plan.intoX, at.second - plan.intoY};
            if (reclaimed.count(back) && reached.count(back)) continue;
            const auto begin = at;
            int run = 0;
            while (reclaimed.count(at) && reached.count(at)) {
                if (++run > depth) { depth = run; first = begin; last = at; }
                at.first += plan.intoX;
                at.second += plan.intoY;
            }
        }
        if (reserve && depth >= plan.minimumLakeDepth) {
            for (auto at = first; at != last; at = {at.first + plan.intoX, at.second + plan.intoY})
                reserve->insert(at);
            for (auto at = last; ; at = parents.at(at)) {
                reserve->insert(at);
                if (at == plan.core) break;
            }
        }
        return depth;
    }

    bool LakeSurfaceIntact(const Snapshot& scene, const Contact& plan)
    {
        const auto wet = [&](XY at) { return WetAt(scene, at, plan.datum); };
        const auto first = std::find_if(plan.lakeWater.begin(), plan.lakeWater.end(), wet);
        if (first == plan.lakeWater.end()) return false;
        const auto reached = ConnectedWater(scene, *first, plan.datum);
        return std::none_of(plan.lakeWater.begin(), plan.lakeWater.end(), [&](XY at) {
            return wet(at) && !reached.count(at);
        });
    }

    bool FinishRiverBackApron(const Snapshot& before, Snapshot& after, int datum, int waterTile)
    {
        // A rear cliff can replace the land half of a shore image. Once its
        // old owner is removed, a stray low subframe may remain between the
        // new back and the wet channel. Use open water there when a native
        // shore cannot fit, and reject if this exposes any ordinary land.
        const auto bare = [&](const Snapshot& s, XY xy) {
            const auto& c = s.cells.at(xy);
            if (s.shapes.count(c.tile) || c.level != datum || c.ramp) return false;
            for (int d = 0; d < 4; ++d) {
                const auto n = s.cells.find({xy.first + DX[d], xy.second + DY[d]});
                if (n == s.cells.end() || n->second.level != datum) continue;
                const auto a = s.shapes.find(n->second.tile);
                if (a != s.shapes.end() && OpenWater(a->second)) return true;
            }
            return false;
        };
        auto trial = after;
        for (;;) {
            bool settled = true;
            for (auto& e : trial.cells) {
                const auto& at = e.first;
                if (!bare(trial, at) || bare(before, at)) continue;
                const auto& old = before.cells.at(at);
                const auto art = before.shapes.find(old.tile);
                if (e.second.locked || e.second.overlay >= 0 || art == before.shapes.end()
                    || (art->second.kind != Kind::Shore && !OpenWater(art->second))) {
                    RandomMapGenerator::DiagLog("PLATEAU-CONTACT apron blocked at=%d,%d original=%d",
                        at.first, at.second, old.tile);
                    return false;
                }
                e.second.tile = waterTile;
                e.second.sub = 0;
                e.second.sand = false;
                settled = false;
            }
            if (settled) break;
        }
        const auto proof = Check(trial);
        if (proof.HardErrors()) {
            for (const auto& issue : proof.issues) if (issue.hard)
                RandomMapGenerator::DiagLog("PLATEAU-CONTACT apron rejected code=%s xy=%d,%d tile=%d",
                    issue.code.c_str(), issue.x, issue.y, issue.tile);
            return false;
        }
        after = std::move(trial);
        return true;
    }

    int TrimIslandResidue(const Snapshot& beforeIsland,Snapshot& scene,int datum,int fillTile,size_t largestStrip)
    {
        const auto originalWater=[&](XY at) {
            const auto c=beforeIsland.cells.find(at);if(c==beforeIsland.cells.end() || c->second.locked || c->second.overlay>=0
                || c->second.level!=datum || c->second.ramp)return false;
            const auto s=beforeIsland.shapes.find(c->second.tile);return s!=beforeIsland.shapes.end() && OpenWater(s->second);
        };
        const auto lowGround=[&](const Cell& c) {
            return c.level==datum && !c.ramp && !scene.shapes.count(c.tile) && !scene.roadShapes.count(c.tile);
        };
        std::set<XY> seen;
        int trimmed = 0;
        for (const auto& entry : scene.cells) {
            const auto root = entry.first;
            if (!lowGround(entry.second) || seen.count(root) || !originalWater(root)
                || !ExposedGroundTouchesWater(scene, root, entry.second)) continue;
            seen.insert(root);
            std::vector<XY> group{root};bool protectedSurface=false;
            for(size_t q=0;q<group.size();++q) {
                const auto at=group[q];const auto& c=scene.cells.at(at);
                protectedSurface|=c.locked || c.overlay>=0 || !originalWater(at);
                for(int d=0;d<4;++d) {
                    const XY next{at.first+DX[d],at.second+DY[d]};const auto n=scene.cells.find(next);
                    if(n==scene.cells.end()){protectedSurface=true;continue;}
                    if(lowGround(n->second)) {if(seen.insert(next).second)group.push_back(next);continue;}
                    const auto s=scene.shapes.find(n->second.tile);
                    if(s!=scene.shapes.end() && s->second.kind==Kind::Shore) {
                        const auto* f=FrameAt(s->second,n->second.sub);
                        if(f && f->terrain==14 && n->second.level==datum)protectedSurface=true;
                    } else if(s!=scene.shapes.end() && s->second.kind==Kind::Ramp)protectedSurface=true;
                    else if(n->second.ramp || scene.roadShapes.count(n->second.tile))protectedSurface=true;
                }
            }
            // A whole low strip can be left outside the new wall. Its
            // connection to a real beach or ramp matters more than its area.
            if (protectedSurface || group.size() > largestStrip) continue;
            for(const auto xy:group) {
                auto& c=scene.cells.at(xy);c.tile=fillTile;
                c.sub=c.ramp=0;c.sand=false;
            }
            trimmed += static_cast<int>(group.size());
        }
        return trimmed;
    }
    std::set<XY> IslandShoreGaps(const Snapshot& scene, const Snapshot& sea, int datum)
    {
        std::set<XY> gaps;
        for (const auto& entry : scene.cells) {
            const auto& at = entry.first;
            const auto& land = entry.second;
            if (land.level != datum || land.ramp || scene.shapes.count(land.tile)) continue;
            const auto previous = sea.cells.find(at);
            if (previous == sea.cells.end() || previous->second.level != datum) continue;
            const auto art = sea.shapes.find(previous->second.tile);
            if (art != sea.shapes.end() && OpenWater(art->second) && ExposedGroundTouchesWater(scene, at, land))
                gaps.insert(at);
        }
        return gaps;
    }

    bool IslandRampAccess(const Snapshot& scene,const std::set<XY>& floor,int datum,int cx,int cy,int minimumLand)
    {
        static const int z[19][4]={
            {0,0,0,0},{0,1,1,0},{0,0,1,1},{1,0,0,1},{1,1,0,0},
            {0,0,1,0},{0,0,0,1},{1,0,0,0},{0,1,0,0},{0,1,1,1},
            {1,0,1,1},{1,1,0,1},{1,1,1,0},{0,1,2,1},{1,0,1,2},
            {2,1,0,1},{1,2,1,0},{0,1,0,1},{1,0,1,0}};
        const int dx[]={1,0,-1,0},dy[]={0,1,0,-1};
        const int aedge[4][2]={{1,2},{3,2},{0,3},{0,1}},bedge[4][2]={{0,3},{0,1},{1,2},{3,2}};
        const auto pass=[&](XY at,const Cell& c) {
            if(c.ramp<0 || c.ramp>=19 || IsCliffBackCovered(scene,at))return false;
            const auto shape=scene.shapes.find(c.tile);
            if(shape==scene.shapes.end())return true;
            if(shape->second.kind!=Kind::Ramp && shape->second.kind!=Kind::Shore)return false;
            const auto* frame=FrameAt(shape->second,c.sub);
            return frame && (shape->second.kind==Kind::Shore?frame->terrain==14:frame->terrain!=15);
        };
        std::set<XY> seen;std::vector<XY> queue;
        for(const auto& entry:scene.cells) {
            if(std::abs(entry.first.first-cx)>25 || std::abs(entry.first.second-cy)>25 || entry.second.level!=datum || !pass(entry.first,entry.second))continue;
            const auto s=scene.shapes.find(entry.second.tile);
            if(s!=scene.shapes.end() && s->second.kind==Kind::Shore) {seen.insert(entry.first);queue.push_back(entry.first);}
        }
        bool ramp=false;
        for(size_t i=0;i<queue.size();++i) {
            const auto at=queue[i];const auto& a=scene.cells.at(at);
            const auto shape=scene.shapes.find(a.tile);ramp|=shape!=scene.shapes.end() && shape->second.kind==Kind::Ramp;
            for(int d=0;d<4;++d) {
                const XY next{at.first+dx[d],at.second+dy[d]};
                if(std::abs(next.first-cx)>30 || std::abs(next.second-cy)>30 || seen.count(next))continue;
                const auto b=scene.cells.find(next);if(b==scene.cells.end() || !pass(next,b->second))continue;
                bool joined=true;for(int k=0;k<2;++k)joined&=a.level+z[a.ramp][aedge[d][k]]==b->second.level+z[b->second.ramp][bedge[d][k]];
                if(joined){seen.insert(next);queue.push_back(next);}
            }
        }
        int reachable=0;for(const auto xy:floor)reachable+=seen.count(xy)!=0;
        return ramp && reachable>=minimumLand;
    }
    // 1 = ordinary dry land, 2 = open water, 3 = existing shore footprint.
    int Surface(const Snapshot& s,XY xy,int datum)
    {
        const auto c=s.cells.find(xy);if(c==s.cells.end() || c->second.locked || c->second.ramp || c->second.level!=datum)return 0;
        const auto a=s.shapes.find(c->second.tile);
        if(a==s.shapes.end())return 1;
        if(OpenWater(a->second))return 2;
        return a->second.kind==Kind::Shore?3:0;
    }

    struct ShoreRules { std::set<XY> wet, dry, bridgeDry, rampApron; };

    template<typename Visit>
    void ForEachRampApron(const Shape& shape, const Placement& piece, int datum, const Visit& visit)
    {
        if (!piece.complete || shape.kind != Kind::Ramp) return;
        for (const auto& frame : shape.frames) for (int dir = 0; dir < 4; ++dir) {
            const auto edge = RampEdgeLevels(piece.datum + frame.z, frame.ramp, dir);
            if (edge.first <= datum && datum <= edge.second)
                visit(XY{piece.x + frame.x + DX[dir], piece.y + frame.y + DY[dir]});
        }
    }

    void AddCliffShoreClearance(ShoreRules& rules, const Shape& shape, const Placement& piece, int datum)
    {
        if (shape.kind == Kind::WaterCliff && shape.slot <= 22 && piece.datum == datum) {
            for (const auto& frame : shape.frames) if (frame.z == 0)
                for (int d = 0; d < 4; ++d)
                    rules.wet.emplace(piece.x + frame.x + DX[d], piece.y + frame.y + DY[d]);
        }
        ForEachDryCliffApronCell(shape, piece, [&](XY at, int level) {
            if (level == datum) rules.dry.insert(at);
        });
        ForEachRampApron(shape, piece, datum, [&](XY at) { rules.rampApron.insert(at); });
    }

    ShoreRules ShoreClearance(const Snapshot& scene,const Audit& audit,int datum)
    {
        ShoreRules rules;
        for (const auto& p : audit.pieces) if (p.complete)
            AddCliffShoreClearance(rules, scene.shapes.at(p.tile), p, datum);
        for(const auto& e:scene.cells) {
            const auto& c=e.second;
            if(c.level!=datum || c.overlayData!=1 || (c.overlay!=92 && c.overlay!=94 && c.overlay!=96 && c.overlay!=98))continue;
            const auto landing=MapGenRoads::LowBridgeLanding(e.first.first,e.first.second,c.level,c.overlay);
            for(int lane=-1;lane<=1;++lane)rules.bridgeDry.emplace(landing.x+(MapGenRoads::DY[landing.dir]?lane:0),landing.y+(MapGenRoads::DX[landing.dir]?lane:0));
        }
        return rules;
    }
    bool ShoreSurfaceFits(const ShoreRules& rules,XY at,int terrain)
    {
        if (rules.rampApron.count(at)) return false;
        // A rough TMP subframe is real dry ground. It cannot replace the
        // wet toe of a water face, or the green apron of an ordinary cliff.
        if(terrain!=14 && rules.bridgeDry.count(at))return false;
        return terrain!=14 || (!rules.wet.count(at) && !rules.dry.count(at));
    }

    // The search reads this window after clearing old shore owners. The
    // permissions stay fixed until the new shore is stamped. Only the
    // occupancy bits change as the search adds or removes a candidate.
    class ShoreSearchWindow
    {
        enum : uint8_t { Dry = 1, Wet = 2, Occupied = 4 };

    public:
        template<typename InArea>
        ShoreSearchWindow(const Snapshot& original, const Snapshot& scene, int datum, bool narrowBank,
                          const ShoreRules& rules, const std::set<XY>& fringe, const InArea& inArea,
                          const std::set<XY>* releasedCliff = nullptr, const TerrainCells* mapCells = nullptr)
            : mapCells_(mapCells)
        {
            if (scene.cells.empty()) return;
            left_ = scene.cells.begin()->first.first;
            const int right = scene.cells.rbegin()->first.first;
            top_ = bottom_ = scene.cells.begin()->first.second;
            for (const auto& entry : scene.cells) {
                top_ = (std::min)(top_, entry.first.second);
                bottom_ = (std::max)(bottom_, entry.first.second);
            }
            width_ = right - left_ + 1;
            cells_.resize(static_cast<size_t>(width_) * (bottom_ - top_ + 1));
            for (const auto& entry : scene.cells) {
                const auto& cell = entry.second;
                const auto at = entry.first;
                if (cell.locked || cell.ramp || !inArea(at)) continue;
                const auto art = scene.shapes.find(cell.tile);
                const bool nativeOwner = art != scene.shapes.end() && !OpenWater(art->second);
                if ((cell.level != datum || nativeOwner) && (!releasedCliff || !releasedCliff->count(at))) continue;
                const int originalSurface = Surface(original, at, datum);
                if (!originalSurface) continue;
                const bool movable = fringe.count(at) != 0;
                auto& flags = cells_[Index(at)];
                // A narrow channel can exchange a wet cell for the dry
                // frame of a native beach. Commit still checks its waterway.
                if ((originalSurface != 2 || narrowBank || movable) && ShoreSurfaceFits(rules, at, 14)) flags |= Dry;
                if ((originalSurface != 1 || movable) && ShoreSurfaceFits(rules, at, 9)) flags |= Wet;
            }
        }

        bool Allows(XY at, int terrain) const
        {
            if (at.first < left_ || at.first >= left_ + width_ || at.second < top_ || at.second > bottom_) return false;
            return (cells_[Index(at)] & (terrain == 14 ? Dry : Wet)) != 0;
        }

        bool OutsideMap(XY at) const { return mapCells_ && !mapCells_->count(at); }

        bool IsOccupied(XY at) const { return (cells_[Index(at)] & Occupied) != 0; }

        void SetOccupied(XY at, bool occupied)
        {
            auto& flags = cells_[Index(at)];
            if (occupied) flags |= Occupied;
            else flags &= ~Occupied;
        }

    private:
        size_t Index(XY at) const { return static_cast<size_t>(at.first - left_) + static_cast<size_t>(at.second - top_) * width_; }

        int left_ = 0, top_ = 0, bottom_ = -1, width_ = 0;
        std::vector<uint8_t> cells_;
        const TerrainCells* mapCells_;
    };

    enum class ShoreJoinMode { Ordinary, BentBank, NarrowBank, Local };
    struct ShoreCliffConflict {
        bool searched = false;
        std::set<XY> footprint;
        std::set<XY> apron;
        bool Empty() const { return footprint.empty() && apron.empty(); }

        bool Blocks(const Shape& shape, const Placement& piece) const
        {
            if (shape.kind != Kind::Cliff || Empty()) return false;
            for (const auto& frame : shape.frames)
                if (footprint.count({piece.x + frame.x, piece.y + frame.y})) return true;
            bool blocks = false;
            ForEachDryCliffApronCell(shape, piece, [&](XY at, int level) {
                if (level == piece.datum && apron.count(at)) blocks = true;
            });
            return blocks;
        }
    };

    struct ShoreFitWork {
        unsigned joins = 0, noPair = 0, exhausted = 0;
        unsigned unreachable = 0;
        unsigned blockedApronChoices = 0, unmetAprons = 0;
        unsigned occupiedTerminalFrames = 0, terminalConflicts = 0;
        unsigned repairCalls = 0, repairPasses = 0, repairVariants = 0, nativeCandidates = 0;
        uint64_t guidePorts = 0, walkNodes = 0;

        void Report(int fitId, const char* context) const {
            if (!joins && !repairCalls) return;
            std::printf("SHORE-WORK id=%d context=%s joins=%u no_pair=%u exhausted=%u unreachable=%u guide_ports=%llu walk_nodes=%llu "
                "repair_calls=%u repair_passes=%u repair_variants=%u native_candidates=%u apron_choices=%u unmet_aprons=%u terminal_frames=%u terminal_conflicts=%u\n",
                fitId, context, joins, noPair, exhausted, unreachable, guidePorts, walkNodes,
                repairCalls, repairPasses, repairVariants, nativeCandidates, blockedApronChoices, unmetAprons, occupiedTerminalFrames,
                terminalConflicts);
        }
    };

    struct ShoreJoinOptions {
        ShoreJoinMode mode = ShoreJoinMode::Ordinary;
        int clearRadius = 3;
        bool keepWater = false;
        bool keepDryBank = false;
        bool planWetCliffApron = false;
        const std::set<XY>* requiredWet = nullptr;
        const std::set<XY>* repairContacts = nullptr;
        // The full diamond distinguishes a real map edge from an edit crop.
        const TerrainCells* mapCells = nullptr;
        Audit* failedAudit = nullptr;
        Audit* finalAudit = nullptr;
        const Audit* initialAudit = nullptr;
        CoastTiming* timing = nullptr;
        ShoreFitWork* work = nullptr;
        ShoreCliffConflict* cliffConflict = nullptr;
        bool* unreachablePort = nullptr;
    };

    // Shore edits retain the crop, catalogue and fixed cell attributes.
    // Only these fields can change between material passes at the same seed.
    using ShoreLayout = std::vector<std::tuple<int, int, int, int, bool>>;
    auto ShoreCellLayout(const Cell& cell)
    {
        return std::make_tuple(cell.tile, cell.sub, cell.level, cell.ramp, cell.sand);
    }

    bool JoinCoast(const Snapshot& original,Snapshot& scene,int datum,unsigned seed,const std::set<XY>& shoreFringe,
                   const ShoreJoinOptions& options = {},int materialPass = 0,const ShoreLayout* inputLayout = nullptr);
    bool RepairShoreContacts(Snapshot& scene,unsigned seed,ShoreFitWork* work=nullptr,CoastTiming* timing=nullptr);
    bool RestoreWetCliffFaces(Snapshot& scene,const Audit* knownAudit=nullptr,bool* changed=nullptr);
    bool SameCliffFootprint(const Shape& a,const Shape& b)
    {
        if(a.width!=b.width || a.height!=b.height || a.frames.size()!=b.frames.size() || a.ports.size()!=b.ports.size())return false;
        for(size_t n=0;n<a.frames.size();++n) {
            const auto& f=a.frames[n];const auto& g=b.frames[n];
            if(std::tie(f.x,f.y,f.sub,f.z,f.ramp)!=std::tie(g.x,g.y,g.sub,g.z,g.ramp))return false;
        }
        for(size_t n=0;n<a.ports.size();++n)if(KeyOf(a.ports[n])!=KeyOf(b.ports[n]))return false;
        return true;
    }
    bool CrossesEastRay(const std::pair<double, double>& a, const std::pair<double, double>& b, int x, int y)
    {
        return ((a.second > y) != (b.second > y))
            && x < (b.first - a.first) * (y - a.second) / (b.second - a.second) + a.first;
    }

    bool Inside(const std::vector<std::pair<double,double>>& polygon,int x,int y)
    {
        bool hit=false;
        for(size_t i=0,j=polygon.size()-1;i<polygon.size();j=i++)
            hit ^= CrossesEastRay(polygon[i], polygon[j], x, y);
        return hit;
    }
    struct Art {Shape shape;std::vector<Placement> parts;bool ramp=false;};
    struct CoastalPiece { Placement p; int art, in; };
    struct CoastalArc {
        CoastalPiece piece;
        Port entry, exit;
        int inMaterial, outMaterial, orientation, cost;
        int heading = -1, units = 0;
        double unitLength = 0;
        int bankApproach = 0;
        bool crossesCore = false;
    };

    bool CoastalPiecesOverlap(const std::vector<Art>& arts, const CoastalArc& a, const CoastalArc& b)
    {
        const auto& first = arts[a.piece.art].shape;
        const auto& second = arts[b.piece.art].shape;
        const int dx = b.piece.p.x - a.piece.p.x;
        const int dy = b.piece.p.y - a.piece.p.y;
        if ((first.width > 0 && dx >= first.width) || (first.height > 0 && dy >= first.height)
            || (second.width > 0 && -dx >= second.width) || (second.height > 0 && -dy >= second.height)) return false;
        for (const auto& left : first.frames) for (const auto& right : second.frames) {
            if (left.x == right.x + dx && left.y == right.y + dy) return true;
        }
        return false;
    }

    bool FitsCoastalJoint(const std::vector<Art>& arts, const CoastalArc& a, const CoastalArc& b)
    {
        return CompatibleCliffPorts(arts[a.piece.art].shape, Across(a.exit), arts[b.piece.art].shape, b.entry)
            && !CoastalPiecesOverlap(arts, a, b);
    }

    // Plan the wet leg on the local river sections. A planned arc can then
    // close through the dry height contour using the same native port graph.
    std::vector<std::vector<size_t>> PlanRiverBankArcs(const Contact& contact, const std::vector<Art>& arts,
                                                    const std::vector<CoastalArc>& arcs,
                                                    const std::map<Key, std::vector<size_t>>& routes)
    {
        constexpr int ShoreBand = 4;
        constexpr double MaxDirectionRun = 6;
        const int splitStation = contact.bendStation >= 0 ? contact.bendStation : contact.station;
        const int upstream = contact.riverSections.front().station;
        const int downstream = contact.riverSections.back().station;
        const int endSlack = contact.bendStation >= 0 ? 4
            : (std::max)(4, (std::min)(9, (downstream - upstream + 1 - LongBankLength) / 2));
        struct Projection { int station = -1, distance = (std::numeric_limits<int>::max)(); };
        std::map<XY, Projection> bank;
        for (const auto& section : contact.riverSections) {
            const auto edge = StationPoint(section, section.toBank);
            for (int dy = -ShoreBand; dy <= ShoreBand; ++dy) for (int dx = -ShoreBand; dx <= ShoreBand; ++dx) {
                const int distance = std::abs(dx) + std::abs(dy);
                if (distance > ShoreBand) continue;
                auto& cell = bank[{edge.first + dx, edge.second + dy}];
                if (distance < cell.distance) cell = {section.station, distance};
            }
        }

        const int orientation = contact.bank == 0 ? -1 : 1;
        struct Step { int begin = -1, end = -1, wetLegs = 0; };
        std::vector<Step> steps(arcs.size());
        int projected = 0, reversed = 0, fitted = 0, waterBefore = 0, waterAfter = 0;
        std::map<Key, std::vector<size_t>> dryEntries, dryExits;
        std::deque<size_t> approaches, departures;
        for (size_t i = 0; i < arcs.size(); ++i) {
            const auto& arc = arcs[i];
            const auto& art = arts[arc.piece.art];
            const bool wet = art.shape.kind == Kind::WaterCliff && art.shape.slot <= 22;
            const auto a = bank.find({arc.entry.x, arc.entry.y});
            const auto b = bank.find({arc.exit.x, arc.exit.y});
            if (arc.orientation == orientation && !wet) {
                if (a != bank.end()) dryEntries[KeyOf(arc.entry)].push_back(i);
                if (b != bank.end()) dryExits[KeyOf(arc.exit)].push_back(i);
                if (a == bank.end() && b != bank.end()) approaches.push_back(i);
                if (a != bank.end() && b == bank.end()) departures.push_back(i);
            }
            // Visible dry faces belong on the far side of a transition,
            // while the wet run can use the shared rear and corner images.
            if (art.ramp || (art.shape.kind == Kind::Cliff && art.shape.slot <= 22)) continue;
            if (a == bank.end() || b == bank.end()) continue;
            if (arc.orientation != orientation) {
                ++reversed;
                continue;
            }
            ++projected;
            const int begin = a->second.station, end = b->second.station;
            if (end + 1 < begin || end - begin > 2 * ShoreBand) continue;
            const bool before = wet && (std::max)(begin, end) < splitStation;
            const bool after = wet && (std::min)(begin, end) > splitStation;
            steps[i] = {begin, end, (before ? 1 : 0) | (after ? 2 : 0)};
            ++fitted;
            waterBefore += before;
            waterAfter += after;
        }

        // A compatible tile at the cut can still trap the return against
        // the river. Track dry approaches and departures connected to the
        // inland side of the strip before choosing the ends of the wet arc.
        const auto reachDry = [&](std::deque<size_t>& pending, bool upstream) {
            std::vector<bool> reached(arcs.size());
            for (const auto id : pending) reached[id] = true;
            const auto& dryPorts = upstream ? dryEntries : dryExits;
            while (!pending.empty()) {
                const auto id = pending.front();
                pending.pop_front();
                const auto& current = arcs[id];
                const auto found = dryPorts.find(KeyOf(upstream ? current.exit : current.entry));
                if (found == dryPorts.end()) continue;
                for (const auto next : found->second) {
                    if (reached[next]) continue;
                    const auto& adjacent = arcs[next];
                    if (!(upstream ? FitsCoastalJoint(arts, current, adjacent)
                                   : FitsCoastalJoint(arts, adjacent, current))) continue;
                    reached[next] = true;
                    pending.push_back(next);
                }
            }
            return reached;
        };
        const auto hasApproach = reachDry(approaches, true);
        const auto hasDeparture = reachDry(departures, false);
        const auto dryMate = [&](const CoastalArc& arc, int material, bool upstream) {
            const auto& dryPorts = upstream ? dryExits : dryEntries;
            const auto found = dryPorts.find(KeyOf(upstream ? arc.entry : arc.exit));
            if (found == dryPorts.end()) return false;
            const auto& reached = upstream ? hasApproach : hasDeparture;
            return std::any_of(found->second.begin(), found->second.end(), [&](size_t id) {
                const auto& dry = arcs[id];
                const int mateMaterial = upstream ? dry.outMaterial : dry.inMaterial;
                return reached[id] && (!material || !mateMaterial || material == mateMaterial)
                    && (upstream ? FitsCoastalJoint(arts, dry, arc) : FitsCoastalJoint(arts, arc, dry));
            });
        };
        // A port can only finish the wet run if it can reach the downstream
        // shoulder. Compute those distances once for all start stations and
        // variations of the same port. The guide permits overlap, mixed
        // material and longer direction runs, so it is a lower bound.
        const auto costOf = [&](size_t id) {
            return arcs[id].cost + 40 * (std::max)(0, steps[id].begin - steps[id].end);
        };
        const auto portHash = [](const Key& port) {
            const unsigned ends = 1 + std::get<2>(port) + 4 * std::get<3>(port);
            return RandomMapGenerator::CoordHash(std::get<0>(port), std::get<1>(port), ends);
        };
        std::unordered_map<Key, std::vector<size_t>, decltype(portHash)> incoming(0, portHash);
        std::unordered_map<Key, int, decltype(portHash)> distanceToEnd(0, portHash);
        using GuideNode = std::pair<int, Key>;
        std::priority_queue<GuideNode, std::vector<GuideNode>, std::greater<GuideNode>> guide;
        for (size_t id = 0; id < arcs.size(); ++id) {
            if (steps[id].begin < 0) continue;
            const auto& arc = arcs[id];
            const auto exit = KeyOf(arc.exit);
            incoming[exit].push_back(id);
            if (steps[id].end >= downstream - endSlack && !distanceToEnd.count(exit) && dryMate(arc, 0, false)) {
                distanceToEnd.emplace(exit, 0);
                guide.emplace(0, exit);
            }
        }
        while (!guide.empty()) {
            const auto hit = guide.top();
            guide.pop();
            const auto cost = hit.first;
            const auto& port = hit.second;
            if (cost != distanceToEnd.at(port)) continue;
            const auto earlier = incoming.find(port);
            if (earlier == incoming.end()) continue;
            for (const auto id : earlier->second) {
                const auto entry = KeyOf(arcs[id].entry);
                const int next = cost + costOf(id);
                auto hit = distanceToEnd.emplace(entry, next);
                if (!hit.second && hit.first->second <= next) continue;
                hit.first->second = next;
                guide.emplace(next, entry);
            }
        }
        using State = std::tuple<Key, int, int, int, int, int>;
        constexpr size_t First = (std::numeric_limits<size_t>::max)();
        struct Arrival { int cost; size_t prior; size_t arc; };
        std::vector<Arrival> history;
        const auto hashState = [&](const State& state) {
            const int direction = (std::get<2>(state) + 1) * 16 + std::get<3>(state);
            const unsigned material = 1 + std::get<1>(state) * 4 + std::get<4>(state);
            return portHash(std::get<0>(state)) ^ RandomMapGenerator::CoordHash(std::get<5>(state), direction, material);
        };
        std::unordered_map<State, size_t, decltype(hashState)> visits(0, hashState);
        using Node = std::tuple<int, State, size_t>;
        std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pending;
        size_t checkedHistories = 0;
        const auto add = [&](size_t id, const State& prior, size_t parent, int cost) {
            const auto& arc = arcs[id];
            const auto& step = steps[id];
            if (step.begin < 0) return;
            const auto exit = KeyOf(arc.exit);
            const auto remaining = distanceToEnd.find(exit);
            if (remaining == distanceToEnd.end()) return;
            const bool first = parent == First;
            const int material = first ? arc.inMaterial : std::get<1>(prior);
            if (arc.inMaterial && material && arc.inMaterial != material) return;
            const auto& shape = arts[arc.piece.art].shape;
            const bool sharedFront = shape.kind == Kind::Cliff && shape.slot == 34;
            const int outgoing = sharedFront ? material : arc.outMaterial;
            const int units = !first && arc.heading >= 0 && arc.heading == std::get<2>(prior)
                ? std::get<3>(prior) + arc.units : arc.units;
            if (arc.heading >= 0 && units * arc.unitLength > MaxDirectionRun + 1e-7) return;
            const int wetLegs = step.wetLegs | (first ? 0 : std::get<4>(prior));
            const int startStation = first ? step.begin : std::get<5>(prior);
            const State next{exit, outgoing, arc.heading, units, wetLegs, startStation};
            cost += costOf(id);
            const auto known = visits.find(next);
            if (known != visits.end() && history[known->second].cost <= cost) return;
            // Only trace placed footprints for a prefix that can improve
            // this endpoint. Immutable parent indices let that prefix keep
            // its own footprint if a cheaper arrival later replaces a port.
            if (!first) {
                ++checkedHistories;
                const auto& adjacent = history[parent];
                if (!FitsCoastalJoint(arts, arcs[adjacent.arc], arc)) return;
                for (size_t cursor = adjacent.prior; cursor != First; cursor = history[cursor].prior)
                    if (CoastalPiecesOverlap(arts, arcs[history[cursor].arc], arc)) return;
            }
            const size_t trace = history.size();
            history.push_back({cost, parent, id});
            visits.insert_or_assign(next, trace);
            pending.emplace(cost + remaining->second, next, trace);
        };
        int starts = 0;
        for (size_t id = 0; id < arcs.size(); ++id) {
            if (steps[id].begin < upstream || steps[id].begin > upstream + endSlack) continue;
            const auto& arc = arcs[id];
            if (!dryMate(arc, arc.inMaterial, true)) continue;
            add(id, {}, First, 40 * (steps[id].begin - upstream));
            ++starts;
        }
        std::vector<std::vector<size_t>> paths;
        int firstStart = -1, firstEnd = -1;
        bool alternateStart = false, alternateEnd = false;
        int furthest = -1;
        while (!pending.empty()) {
            const auto node = pending.top();
            pending.pop();
            const auto& state = std::get<1>(node);
            const auto trace = std::get<2>(node);
            if (trace != visits.at(state)) continue;
            const auto arrival = history[trace];
            const int from = std::get<5>(state), to = steps[arrival.arc].end;
            furthest = (std::max)(furthest, to);
            const bool newStart = from != firstStart && !alternateStart;
            const bool newEnd = to != firstEnd && !alternateEnd;
            if (to >= downstream - endSlack && std::get<4>(state) == 3 && (newStart || newEnd)
                && dryMate(arcs[arrival.arc], std::get<1>(state), false)) {
                std::vector<size_t> path;
                for (size_t cursor = trace; cursor != First; cursor = history[cursor].prior)
                    path.push_back(history[cursor].arc);
                std::reverse(path.begin(), path.end());
                if (paths.empty()) {
                    firstStart = from;
                    firstEnd = to;
                } else {
                    alternateStart |= newStart;
                    alternateEnd |= newEnd;
                }
                paths.push_back(std::move(path));
                // Try a different shoulder at each end inside the same
                // reach when the first closure cannot reconnect the shore.
                if (alternateStart && alternateEnd) break;
            }
            const auto found = routes.find(std::get<0>(state));
            if (found != routes.end()) for (const auto id : found->second) add(id, state, trace, arrival.cost);
        }
        RandomMapGenerator::DiagLog(
            "PLATEAU-BEND-ARC side=%d projected=%d reversed=%d fitted=%d wet-before=%d wet-after=%d starts=%d guide-ports=%zu visits=%zu histories=%zu furthest=%d paths=%zu",
            contact.bank, projected, reversed, fitted, waterBefore, waterAfter, starts, distanceToEnd.size(), visits.size(),
            checkedHistories, furthest, paths.size());
        for (const auto& path : paths) {
            const auto& entry = arcs[path.front()].entry;
            const auto& exit = arcs[path.back()].exit;
            RandomMapGenerator::DiagLog("PLATEAU-BEND-ARC terminals side=%d length=%zu in=(%d,%d,%d,%d) out=(%d,%d,%d,%d)",
                contact.bank, path.size(), entry.x, entry.y, entry.dir, entry.side, exit.x, exit.y, exit.dir, exit.side);
        }
        return paths;
    }
    int RampSide(const Art& art)
    {
        if(!art.ramp || art.shape.ports.size()!=2)return 0;
        const int side=art.shape.ports.front().side;
        if(side!=1 && side!=2)return 0;
        for(const auto& port:art.shape.ports)if(port.domain!=Domain::Cliff || port.side!=side)return 0;
        return side;
    }
    bool SameCoastalGeometry(const Shape& a, const Shape& b)
    {
        if (a.kind != b.kind || a.width != b.width || a.height != b.height
            || a.frames.size() != b.frames.size() || a.ports.size() != b.ports.size()) return false;
        for (size_t i = 0; i < a.frames.size(); ++i) {
            const auto& f = a.frames[i];
            const auto& g = b.frames[i];
            if (std::tie(f.x, f.y, f.sub, f.z, f.ramp, f.terrain)
                != std::tie(g.x, g.y, g.sub, g.z, g.ramp, g.terrain)) return false;
        }
        for (size_t i = 0; i < a.ports.size(); ++i) {
            if (KeyOf(a.ports[i]) != KeyOf(b.ports[i])
                || CliffMaterial(a, a.ports[i]) != CliffMaterial(b, b.ports[i])) return false;
        }
        return true;
    }

    int VisualVariant(const Snapshot& scene,int tile,int x,int y,unsigned seed)
    {
        const auto& source=scene.shapes.at(tile);
        if(source.kind!=Kind::Cliff && source.kind!=Kind::WaterCliff && source.kind!=Kind::Shore)return tile;
        std::vector<int> choices;
        for(const auto& entry:scene.shapes)
            if(SameCoastalGeometry(source,entry.second))choices.push_back(entry.first);
        const unsigned hash=static_cast<unsigned>(x)*73856093u ^ static_cast<unsigned>(y)*19349663u ^ seed;
        return choices.empty()?tile:choices[hash%choices.size()];
    }

    std::vector<const Shape*> ShoreJointArt(const Snapshot& scene, bool bentBank)
    {
        const int standardSlots[] = {1, 4, 5, 6, 7, 9, 12, 13, 14, 15, 17, 20, 21, 22, 23, 25, 28, 29, 30, 31, 33, 35, 37, 39};
        std::vector<const Shape*> shore;
        for (const auto& entry : scene.shapes) {
            const auto& shape = entry.second;
            if (shape.kind != Kind::Shore || shape.slot >= 41 || shape.frames.empty() || shape.ports.size() != 2) continue;
            if (bentBank) {
                if (std::any_of(shore.begin(), shore.end(), [&](const Shape* other) {
                    return SameCoastalGeometry(shape, *other);
                })) continue;
            } else if (std::find(std::begin(standardSlots), std::end(standardSlots), shape.slot) == std::end(standardSlots)) continue;
            shore.push_back(&shape);
        }
        return shore;
    }

    struct ShoreEntry {
        const Shape* art;
        int port;
    };

    // Keep catalogue order within each bucket so fitting and tie breaks see
    // the same templates as a scan of the entire catalogue.
    class ShoreEntries
    {
    public:
        explicit ShoreEntries(const std::vector<const Shape*>& art)
        {
            for (const auto* shape : art)
                for (int port = 0; port < 2; ++port) {
                    const auto& entry = shape->ports[port];
                    entries_[{entry.dir, entry.side}].push_back({shape, port});
                }
        }

        const std::vector<ShoreEntry>& At(const Port& entry) const
        {
            const auto found = entries_.find({entry.dir, entry.side});
            return found == entries_.end() ? empty_ : found->second;
        }

    private:
        std::map<std::pair<int, int>, std::vector<ShoreEntry>> entries_;
        std::vector<ShoreEntry> empty_;
    };

    struct ShoreChoice {
        Placement placement;
        Port next;
        const Shape* art;
        std::vector<XY> wetCover;
    };

    std::vector<ShoreChoice> FitShoreChoices(const ShoreEntries& art, const ShoreSearchWindow& window, const Port& at)
    {
        std::vector<ShoreChoice> choices;
        if (window.OutsideMap({at.x, at.y})) return choices;
        for (const auto& match : art.At(at)) {
            const auto* shape = match.art;
            const auto& entry = shape->ports[match.port];
            const Placement piece{at.x - entry.x, at.y - entry.y, shape->tile, at.datum, true};
            const bool fits = std::all_of(shape->frames.begin(), shape->frames.end(), [&](const Frame& frame) {
                const XY cell{piece.x + frame.x, piece.y + frame.y};
                return window.Allows(cell, frame.terrain) || window.OutsideMap(cell);
            });
            if (fits) choices.push_back({piece, Across(At(piece, shape->ports[match.port ^ 1])), shape});
        }
        return choices;
    }

    template<typename Choices>
    bool ShoreCanReachExit(const Port& end, const std::set<Key>& pending, const std::set<Key>& back,
                           const Choices& choicesAt, std::vector<ShoreChoice>* route = nullptr)
    {
        struct Node { Port at; size_t parent; ShoreChoice step; };
        const auto start = Across(end);
        const auto home = KeyOf(end);
        std::vector<Node> search{{start, 0, {}}};
        std::set<Key> seen{KeyOf(start)};
        for (size_t n = 0; n < search.size(); ++n) {
            const auto at = search[n].at;
            const auto key = KeyOf(at);
            if (back.count(key) || (key != home && pending.count(key))) {
                if (route) for (size_t i = n; i != 0; i = search[i].parent) route->push_back(search[i].step);
                return true;
            }
            for (const auto& choice : choicesAt(at))
                if (seen.insert(KeyOf(choice.next)).second) search.push_back({choice.next, n, choice});
        }
        return false;
    }

    // Find room for an otherwise unreachable shore by relaxing only the new
    // ordinary cliff and its apron. This proposes a corridor for a new cliff
    // draft. The actual shore placement still uses the unrelaxed window.
    template<typename InArea>
    ShoreCliffConflict FindShoreRoom(const Snapshot& original, const Snapshot& draft, const Audit& audit,
                                    const ShoreEntries& art, const ShoreRules& rules, const std::set<XY>& fringe,
                                    const InArea& inArea, const Port& end, const std::set<Key>& pending,
                                    const std::set<Key>& back, const ShoreSearchWindow& window)
    {
        auto relaxed = rules;
        relaxed.dry.clear();
        std::set<XY> released;
        for (const auto& piece : audit.pieces) {
            const auto& shape = draft.shapes.at(piece.tile);
            if (!piece.complete || shape.kind != Kind::Cliff) continue;
            const auto onOriginalGround = [&](const Frame& frame) {
                return Surface(original, {piece.x + frame.x, piece.y + frame.y}, end.datum) != 0;
            };
            if (piece.datum == end.datum && std::all_of(shape.frames.begin(), shape.frames.end(), onOriginalGround)) {
                for (const auto& frame : shape.frames) released.emplace(piece.x + frame.x, piece.y + frame.y);
            } else {
                AddCliffShoreClearance(relaxed, shape, piece, end.datum);
            }
        }
        if (released.empty()) return {};
        const ShoreSearchWindow withoutDryCliff(original, draft, end.datum, false, relaxed, fringe, inArea, &released);
        std::vector<ShoreChoice> route;
        if (!ShoreCanReachExit(end, pending, back, [&](const Port& at) {
            return FitShoreChoices(art, withoutDryCliff, at);
        }, &route)) return {};

        ShoreCliffConflict room;
        for (const auto& step : route) for (const auto& frame : step.art->frames) {
            const XY at{step.placement.x + frame.x, step.placement.y + frame.y};
            room.footprint.insert(at);
            if (frame.terrain == 14) room.apron.insert(at);
            if (window.Allows(at, frame.terrain)) continue;
            RandomMapGenerator::DiagLog("COAST-SHORE-ROOM port=%d,%d blocked=%d,%d shore=%d",
                end.x, end.y, at.first, at.second, step.art->tile);
        }
        return room;
    }

    std::vector<Art> CoastalArt(const Snapshot& scene,int ramps,bool bend = false)
    {
        std::vector<Art> result;
        const int straightWaterCliffSlots[] = {1, 2, 3, 5, 8, 9, 12, 15, 18, 19, 21, 22};
        for(const auto& e:scene.shapes) {
            const auto& s=e.second;
            if((s.kind!=Kind::Cliff && s.kind!=Kind::WaterCliff) || s.frames.empty())continue;
            if(s.kind==Kind::Cliff && (s.ports.size()!=2
                || s.ports[0].domain!=Domain::Cliff || s.ports[1].domain!=Domain::Cliff))continue;
            // Some templates with identical ports have different effective
            // footprints. The turning W10, for example, fills one more cell
            // at the wet toe than W09 or W11.
            if (!bend && s.kind == Kind::WaterCliff && s.slot <= 22
                && std::find(std::begin(straightWaterCliffSlots), std::end(straightWaterCliffSlots), s.slot)
                    == std::end(straightWaterCliffSlots)) continue;
            if (bend && std::any_of(result.begin(), result.end(), [&](const Art& art) {
                return SameCoastalGeometry(s, art.shape);
            })) continue;
            result.push_back({s,{{0,0,s.tile,0,true}},false});
        }
        // Minimal native ramp assemblies, including the split back halves.
        // They expose the same two cliff terminals as a short dry wall run.
        const std::vector<std::vector<Placement>> kits={
            {{0,0,ramps,0,true},{3,0,ramps+1,0,true}},
            {{0,0,ramps+3,0,true},{0,3,ramps+2,0,true}},
            {{0,0,ramps+4,0,true},{3,0,ramps+5,0,true},{4,2,ramps+6,0,true}},
            {{0,0,ramps+7,0,true},{0,3,ramps+8,0,true},{2,4,ramps+9,0,true}}
        };
        for(size_t k=0;k<kits.size();++k) {
            Art a;a.ramp=true;a.parts=kits[k];a.shape.kind=Kind::Ramp;a.shape.slot=101+static_cast<int>(k);bool valid=true;
            std::set<XY> used;
            for(const auto& p:a.parts) {
                const auto found=scene.shapes.find(p.tile);if(found==scene.shapes.end() || found->second.frames.empty()){valid=false;break;}
                for(auto f:found->second.frames) {f.x+=p.x;f.y+=p.y;if(!used.emplace(f.x,f.y).second)valid=false;a.shape.frames.push_back(f);}
                for(auto e:found->second.ports)a.shape.ports.push_back(At(p,e));
            }
            if(valid && a.shape.ports.size()==2)result.push_back(std::move(a));
        }
        return result;
    }

    bool AddCoastalRamp(const Snapshot& original,Snapshot& scene,const Audit& audit,const std::vector<Placement>& created,
                        const std::vector<Art>& arts,int datum,bool pendingRiverWalls,int requiredKit=-1)
    {
        using Anchor=std::tuple<int,int,int>;
        std::set<Anchor> fresh;for(const auto& p:created)fresh.emplace(p.x,p.y,p.tile);
        std::map<XY,int> owners;
        std::multimap<Key, std::pair<int, Port>> cliffPorts;
        for (size_t id = 0; id < audit.pieces.size(); ++id) {
            const auto& piece = audit.pieces[id];
            const auto& shape = scene.shapes.at(piece.tile);
            for (const auto& frame : shape.frames)
                owners[{piece.x + frame.x, piece.y + frame.y}] = static_cast<int>(id);
            if (!piece.complete) continue;
            for (const auto& port : shape.ports) {
                if (port.domain != Domain::Cliff) continue;
                const auto at = At(piece, port);
                cliffPorts.emplace(KeyOf(at), std::make_pair(static_cast<int>(id), at));
            }
        }
        std::set<std::tuple<int,int,int>> tried;int checks=0;
        for(const auto& wall:audit.pieces) {
            const auto& shape=scene.shapes.at(wall.tile);
            if(shape.kind!=Kind::Cliff || !wall.complete || !fresh.count({wall.x,wall.y,wall.tile}))continue;
            for(const auto& port:shape.ports)for(const auto& kit:arts)
                if(kit.ramp && (requiredKit < 0 || kit.shape.slot == requiredKit))for(const auto& input:kit.shape.ports) {
                if(input.dir!=port.dir || input.side!=port.side)continue;
                const int ax=wall.x+port.x-input.x,ay=wall.y+port.y-input.y;
                if(!tried.emplace(ax,ay,kit.shape.slot).second)continue;
                bool fits=true;std::set<XY> footprint;std::set<int> ids;
                for(const auto& f:kit.shape.frames) {
                    const XY xy{ax+f.x,ay+f.y};const int mask=Surface(original,xy,datum);const auto c=scene.cells.find(xy);
                    if((mask!=1 && mask!=3) || c==scene.cells.end() || c->second.locked || c->second.ramp){fits=false;break;}
                    footprint.insert(xy);const auto owner=owners.find(xy);
                    if(owner!=owners.end()) {
                        const auto& p=audit.pieces[owner->second];const auto& a=scene.shapes.at(p.tile);
                        if(!p.complete || a.kind!=Kind::Cliff || !fresh.count({p.x,p.y,p.tile})){fits=false;break;}
                        ids.insert(owner->second);
                    }
                }
                if(!fits || ids.empty())continue;
                std::vector<Placement> removed;
                for(int id:ids) {
                    const auto& p=audit.pieces[id];removed.push_back(p);
                    for(const auto& f:scene.shapes.at(p.tile).frames)if(!footprint.count({p.x+f.x,p.y+f.y}))fits=false;
                }
                if(!fits)continue;
                // The kit's two exposed ends must meet surviving native wall
                // ports. Reject a missing mate before copying or auditing the
                // draft. A clipped end at the edge of this scene is allowed by
                // the same rule used by the final audit.
                const Placement kitAnchor{ax, ay, kit.shape.tile, datum, true};
                const bool hasMates = std::all_of(kit.shape.ports.begin(), kit.shape.ports.end(), [&](const Port& port) {
                    const auto end = At(kitAnchor, port);
                    const auto peer = Across(end);
                    if (!scene.cells.count({end.x, end.y}) || !scene.cells.count({peer.x, peer.y})) return true;
                    const auto mates = cliffPorts.equal_range(KeyOf(peer));
                    return std::any_of(mates.first, mates.second, [&](const auto& entry) {
                        const auto id = entry.second.first;
                        return !ids.count(id) && CompatibleCliffPorts(kit.shape, end,
                            scene.shapes.at(audit.pieces[id].tile), entry.second.second);
                    });
                });
                if (!hasMates) continue;
                bool shoreClear = true;
                ForEachRampApron(kit.shape, kitAnchor, datum, [&](XY at) {
                    const auto cell = scene.cells.find(at);
                    if (cell == scene.cells.end() || cell->second.level != datum) return;
                    const auto art = scene.shapes.find(cell->second.tile);
                    if (art != scene.shapes.end() && art->second.kind == Kind::Shore) shoreClear = false;
                });
                if (!shoreClear) continue;
                Snapshot cleared;if(!StageReplacement(scene,removed,{},cleared))continue;
                std::vector<Placement> added;
                for(auto p:kit.parts){p.x+=ax;p.y+=ay;p.datum=datum;added.push_back(p);}
                for(const auto& p:added)for(const auto& f:scene.shapes.at(p.tile).frames) {
                    auto& c=cleared.cells.at({p.x+f.x,p.y+f.y});c.tile=0;c.sub=c.ramp=0;c.level=datum+f.z;c.sand=false;
                }
                Snapshot trial;if(!StageReplacement(cleared,{},added,trial))continue;
                if(++checks>128)return false;
                const auto proof = Check(trial);
                const bool sealed = !proof.HardErrors() || (pendingRiverWalls && PreservesHardConstraints(scene, trial, audit, proof));
                if(!sealed || !PreservesLandAccess(original,trial))continue;
                scene=std::move(trial);return true;
            }
        }
        return false;
    }

    bool RepairCoastJoints(Snapshot& scene, CoastTiming* timing = nullptr, ShoreFitWork* wetWork = nullptr)
    {
        auto audit=Check(scene);
        if(audit.Count("shore_island_on_land") && FillUnsupportedShoreIslands(scene,&audit))audit=Check(scene);
        if(audit.Count("water_cliff_water_side") || audit.Count("cliff_shore_clearance") || audit.Count("land_cliff_water_side")) {
            CoastTiming::Step wetRepairTiming(timing, CoastRepairWetContact);
            if(!RepairShoreContacts(scene,0xC0457u,wetWork,timing))return false;
            audit=Check(scene);
        }
        std::vector<XY> focus;
        for(const auto& i:audit.issues)if(i.hard) {
            if(i.code!="shore_port" && i.code!="shore_land_side" && i.code!="shore_sand_in_water"
                && i.code!="water_cliff_water_side" && i.code!="cliff_shore_clearance"
                && i.code!="incomplete_image" && i.code!="effective_cell_overlap")return false;
            focus.emplace_back(i.x,i.y);
        }
        if(focus.empty())return true;
        Snapshot local=scene;local.cells.clear();local.foundations.clear();
        for(const auto& e:scene.cells)for(const auto xy:focus)
            if(std::abs(e.first.first-xy.first)<=10 && std::abs(e.first.second-xy.second)<=10){local.cells.insert(e);break;}
        const auto repair = [&] {
            CoastTiming::Step swapTiming(timing, CoastRepairSwaps);
            return Repair(local,768,24,RepairScope::Shores);
        }();
        if(repair.after.HardErrors())return false;
        auto trial=scene;for(const auto& e:local.cells)trial.cells.at(e.first)=e.second;
        if(Check(trial).HardErrors())return false;scene=std::move(trial);return true;
    }

    // Open shore joints can be on opposite sides of the map. Fit only the
    // affected stretches before a caller tries broader terrain repair.
    void RepairLocalShoreJoins(Snapshot& scene, const Audit& audit, unsigned seed)
    {
        struct Window {
            int left, top, right, bottom;
            std::set<XY> joints;
        };
        constexpr int reach = 5;
        constexpr int margin = 4;
        std::vector<Window> windows;
        for (const auto& issue : audit.issues) {
            if (!issue.hard || issue.code != "shore_port") continue;
            Window next{issue.x - reach, issue.y - reach, issue.x + reach, issue.y + reach,
                {{issue.x, issue.y}}};
            for (size_t i = 0; i < windows.size();) {
                const auto& other = windows[i];
                if (next.right < other.left || next.left > other.right
                    || next.bottom < other.top || next.top > other.bottom) {
                    ++i;
                    continue;
                }
                next.left = (std::min)(next.left, other.left);
                next.top = (std::min)(next.top, other.top);
                next.right = (std::max)(next.right, other.right);
                next.bottom = (std::max)(next.bottom, other.bottom);
                next.joints.insert(other.joints.begin(), other.joints.end());
                windows.erase(windows.begin() + i);
                i = 0;
            }
            windows.push_back(std::move(next));
        }
        for (const auto& window : windows) {
            const auto before = Crop(scene, window.left - margin, window.top - margin,
                window.right + margin, window.bottom + margin);
            const auto prior = Check(before);
            if (!prior.Count("shore_port")) continue;
            std::set<XY> fringe;
            for (const auto& entry : before.cells) {
                const auto at = entry.first;
                if (at.first >= window.left && at.first <= window.right
                    && at.second >= window.top && at.second <= window.bottom) fringe.insert(at);
            }
            ShoreJoinOptions options;
            options.mode = ShoreJoinMode::Local;
            options.repairContacts = &window.joints;
            options.mapCells = &scene.cells;
            auto joined = before;
            Audit joinedAudit;
            options.finalAudit = &joinedAudit;
            const auto apply = [&](const Audit& after) {
                if (after.HardErrors() >= prior.HardErrors()
                    || !PreservesHardConstraints(before, joined, prior, after)) return false;
                for (const auto& entry : joined.cells) scene.cells.at(entry.first) = entry.second;
                return true;
            };
            if (JoinCoast(before, joined, scene.baseLevel, seed, fringe, options) && apply(joinedAudit)) continue;

            // Exact substitutions can seal mismatched ports without moving
            // the adjacent coastline. Leave broader geometry to recovery.
            joined = before;
            const auto repair = Repair(joined, 40, 6, RepairScope::Shores);
            if (repair.accepted) apply(repair.after);
        }
    }

    void RestoreRiverShores(const Snapshot& original,Snapshot& scene,const std::vector<uint8_t>& raw,int side,int datum,int waterTile)
    {
        std::map<std::tuple<int,int,int>,Placement> originals;
        const auto originalWet=[&](XY xy) {
            const auto c=original.cells.find(xy);if(c==original.cells.end())return false;
            const auto a=original.shapes.find(c->second.tile);if(a==original.shapes.end())return false;
            const auto* f=FrameAt(a->second,c->second.sub);
            return a->second.kind==Kind::Water || (a->second.kind==Kind::Shore && f && f->terrain!=14);
        };
        for(const auto& e:original.cells) {
            const auto a=original.shapes.find(e.second.tile);if(a==original.shapes.end() || a->second.kind!=Kind::Shore)continue;
            const auto* f=FrameAt(a->second,e.second.sub);if(!f)continue;
            const int x=e.first.first-f->x,y=e.first.second-f->y;
            originals.emplace(std::make_tuple(x,y,a->first),Placement{x,y,a->first,e.second.level-f->z,true});
        }
        std::vector<Placement> keep;std::set<XY> footprint;
        for(const auto& e:originals) {
            const auto& p=e.second;const auto& s=original.shapes.at(p.tile);bool same=p.datum==datum;
            for(const auto& f:s.frames) {
                const XY xy{p.x+f.x,p.y+f.y};const auto c=original.cells.find(xy);
                if(c==original.cells.end() || c->second.tile!=p.tile || c->second.sub!=f.sub){same=false;break;}
                for(int y=-2;y<=2 && same;++y)for(int x=-2;x<=2;++x) {
                    const XY at{xy.first+x,xy.second+y};if(!original.cells.count(at))continue;
                    if(originalWet(at)!=(raw[at.first+side*at.second]!=0)){same=false;break;}
                }
            }
            if(!same)continue;keep.push_back(p);for(const auto& f:s.frames)footprint.emplace(p.x+f.x,p.y+f.y);
        }
        if(keep.empty())return;
        std::vector<Placement> removed;
        for(const auto& p:Check(scene).pieces) {
            const auto& s=scene.shapes.at(p.tile);if(s.kind!=Kind::Shore)continue;
            bool hit=false;for(const auto& f:s.frames)hit|=footprint.count({p.x+f.x,p.y+f.y})!=0;
            if(hit)removed.push_back(p);
        }
        Snapshot cleared;if(!StageReplacement(scene,removed,{},cleared))return;
        for(const auto& p:removed)for(const auto& f:scene.shapes.at(p.tile).frames) {
            const XY xy{p.x+f.x,p.y+f.y};const auto c=cleared.cells.find(xy);if(c==cleared.cells.end())continue;
            c->second.tile=raw[xy.first+side*xy.second]?waterTile:0;c->second.sub=c->second.ramp=0;c->second.level=datum;c->second.sand=false;
        }
        Snapshot restored;if(StageReplacement(cleared,{},keep,restored))scene=std::move(restored);
    }

    // Reconnect only within the old coast. A wet shore frame can use open
    // water or an old shore frame, never an ordinary mainland ground cell.
    bool JoinCoast(const Snapshot& original,Snapshot& scene,int datum,unsigned seed,const std::set<XY>& shoreFringe,
                   const ShoreJoinOptions& options,int materialPass,const ShoreLayout* inputLayout)
    {
        CoastTiming::Step joinTiming(options.timing, ShorePrepare);
        if (options.work) ++options.work->joins;
        const bool narrowBank = options.mode == ShoreJoinMode::NarrowBank;
        const bool bentBank = options.mode == ShoreJoinMode::BentBank || narrowBank;
        const bool headlandFit = options.cliffConflict != nullptr;
        const auto inRepairArea = [&](XY at) {
            if (!options.repairContacts) return true;
            return std::any_of(options.repairContacts->begin(), options.repairContacts->end(), [&](XY contact) {
                return std::abs(at.first-contact.first) + std::abs(at.second-contact.second) <= options.clearRadius+3;
            });
        };
        const bool reuseInitial = !materialPass && options.initialAudit;
        Audit cachedAudit = reuseInitial ? *options.initialAudit : Audit{};
        bool auditValid = reuseInitial;
        const auto auditScene = [&]() -> const Audit& {
            // Clearance, material selection and validation share the same
            // proof until one of them changes the scene.
            if (!auditValid) {
                CoastTiming::Step auditTiming(options.timing, ShoreAudit);
                cachedAudit = Check(scene);
                auditValid = true;
            }
            return cachedAudit;
        };
        const auto finishMaterial=[&]() {
            CoastTiming::Step materialTiming(options.timing, ShoreMaterial);
            bool changed = false;
            if(!RestoreWetCliffFaces(scene,&auditScene(),&changed))return false;
            if (changed) auditValid = false;
            // A short native shore loop can close inside the dry ramp foot.
            // Repair only its proven complete footprint before the island's
            // unchanged top-floor and real-ramp access gates validate commit.
            if(auditScene().Count("shore_island_on_land") && FillUnsupportedShoreIslands(scene,&auditScene()))auditValid=false;
            if(auditScene().Count("shore_land_side") && FillShoreLandSides(scene,&auditScene()))auditValid=false;
            if(auditScene().Count("shore_sand_in_water") && ClearShoreWaterSides(scene,&auditScene()))auditValid=false;
            // Removing a colliding shore image can leave its wet cells behind
            // on the reclaimed side. Resolve that dry pocket in this draft.
            if (auditScene().Count("unbanked_water_pocket") && FillUnbankedWaterPockets(scene, auditScene()))
                auditValid = false;
            if(narrowBank && auditScene().Count("water_ground_residue") && ClearUnsupportedWaterGround(scene,&auditScene()))auditValid=false;
            const auto& proof = auditScene();
            const auto publish = [&] {
                // Callers may reuse this audit until they change a tile,
                // its height, or the protected boundary of the draft.
                if (options.finalAudit) *options.finalAudit = std::move(cachedAudit);
                return true;
            };
            // Material follows the complete visible face chain. If its newly
            // wet toes still touch temporary dry shore, retile that shore
            // with the updated native clearance rules in the same transaction.
            if(materialPass<2 && std::any_of(proof.issues.begin(),proof.issues.end(),[&](const Issue& issue) {
                return issue.code=="water_cliff_water_side" && inRepairArea({issue.x,issue.y});
            })) {
                // Replaying the same layout with the same seed would select
                // the same shore again. The caller still audits this draft.
                if (inputLayout && inputLayout->size() == scene.cells.size()
                    && std::equal(inputLayout->begin(), inputLayout->end(), scene.cells.begin(),
                        [](const auto& layout, const auto& cell) { return layout == ShoreCellLayout(cell.second); }))
                    return publish();
                if (materialPass == 1)
                    return JoinCoast(original,scene,datum,seed,shoreFringe,options,materialPass+1);
                ShoreLayout nextInput;
                nextInput.reserve(scene.cells.size());
                for (const auto& cell : scene.cells) nextInput.push_back(ShoreCellLayout(cell.second));
                return JoinCoast(original,scene,datum,seed,shoreFringe,options,materialPass+1,&nextInput);
            }
            return publish();
        };
        const auto& initial=auditScene();std::vector<XY> joints;
        auto rules=ShoreClearance(scene,initial,datum);
        if (options.requiredWet) rules.wet.insert(options.requiredWet->begin(), options.requiredWet->end());
        if(options.keepWater)for(const auto& entry:original.cells) {
            const auto shape=original.shapes.find(entry.second.tile);
            if(shape==original.shapes.end() || entry.second.level!=datum)continue;
            const auto* frame=FrameAt(shape->second,entry.second.sub);
            if(OpenWater(shape->second) || (shape->second.kind==Kind::Shore && frame && (frame->terrain==9 || frame->terrain==10)))
                rules.wet.insert(entry.first);
        }
        if (options.keepDryBank) for (const auto at : shoreFringe) {
            const auto cell = original.cells.find(at);
            if (cell == original.cells.end() || cell->second.level != datum) continue;
            const auto art = original.shapes.find(cell->second.tile);
            const auto* frame = art == original.shapes.end() ? nullptr : FrameAt(art->second, cell->second.sub);
            if (Surface(original, at, datum) == 1
                || (art != original.shapes.end() && art->second.kind == Kind::Shore && frame && frame->terrain == 14))
                rules.bridgeDry.insert(at);
        }
        for (const auto& i : initial.issues) {
            const XY at{i.x, i.y};
            const bool wetApron = options.planWetCliffApron && i.code == "shore_land_side" && rules.wet.count(at);
            if (i.hard && (i.code == "shore_port" || i.code == "water_cliff_water_side" || i.code == "cliff_shore_clearance"
                || i.code == "ramp_shore_clearance" || wetApron)
                && (!options.repairContacts || options.repairContacts->count(at))) joints.push_back(at);
        }
        // A transition can straddle an old shoreline image. Retile complete
        // neighbouring shores together so their old footprints do not block
        // the short connection to the new native transition terminal.
        std::set<XY> clearedShores;
        for(const auto& p:initial.pieces) {
            const auto& s=scene.shapes.at(p.tile);
            if(!p.complete || s.kind!=Kind::Shore || s.slot>=41 || p.datum!=datum)continue;
            bool touchesJoint=false,locked=false;
            for(const auto& f:s.frames) {
                const XY xy{p.x+f.x,p.y+f.y};const auto c=scene.cells.find(xy);
                if (options.mapCells && !options.mapCells->count(xy)) continue;
                if(c==scene.cells.end()){locked=true;break;}locked|=c->second.locked;
                for(const auto joint:joints)touchesJoint|=std::abs(xy.first-joint.first)+std::abs(xy.second-joint.second)<=options.clearRadius;
            }
            if(!touchesJoint || locked)continue;
            for(const auto& f:s.frames) {
                if (options.mapCells && !options.mapCells->count({p.x + f.x, p.y + f.y})) continue;
                auto& c=scene.cells.at({p.x+f.x,p.y+f.y});
                c.tile=f.terrain==14?scene.beachTile:0;
                if(f.terrain!=14)for(const auto& a:scene.shapes)if(OpenWater(a.second) && a.second.width==1 && a.second.height==1){c.tile=a.first;break;}
                c.sub=c.ramp=0;c.sand=f.terrain==14;
                clearedShores.emplace(p.x+f.x,p.y+f.y);
            }
        }
        for(const auto at:clearedShores) {
            const bool wet=rules.wet.count(at)!=0,dry=rules.dry.count(at)!=0;
            auto& c=scene.cells.at(at);
            if(wet) {
                for(const auto& a:scene.shapes)if(OpenWater(a.second) && a.second.width==1 && a.second.height==1) {
                    c.tile=a.first;c.sub=c.ramp=0;c.sand=false;break;
                }
            }
            else if(dry || rules.rampApron.count(at)){c.tile=scene.beachTile;c.sub=c.ramp=0;c.sand=true;}
        }
        if (!clearedShores.empty()) auditValid = false;
        bool adjustedApron = false;
        for (const auto& issue : auditScene().issues) {
            const XY at{issue.x, issue.y};
            if (!issue.hard || issue.code != "water_cliff_water_side" || !shoreFringe.count(at) || !inRepairArea(at)) continue;
            auto& cell = scene.cells.at(at);
            const bool adjustable = narrowBank && Surface(original, at, datum) == 1
                && !scene.shapes.count(cell.tile) && !cell.locked && !cell.ramp && cell.overlay < 0;
            if (cell.sand || adjustable) for (const auto& art : scene.shapes) {
                if (!OpenWater(art.second) || art.second.width != 1 || art.second.height != 1) continue;
                cell.tile = art.first;
                cell.sub = 0;
                cell.sand = false;
                adjustedApron = true;
                break;
            }
        }
        if (adjustedApron) auditValid = false;
        const auto& check=auditScene();
        std::set<XY> wetApron;
        if (options.planWetCliffApron) for (const auto& at : rules.wet) {
            const auto cell = scene.cells.find(at);
            if (cell == scene.cells.end() || cell->second.level != datum) continue;
            const auto art = scene.shapes.find(cell->second.tile);
            if (art != scene.shapes.end() && OpenWater(art->second)) wetApron.insert(at);
        }
        // A dry shore frame may border another shore's wet frame. When it
        // faces a wet cliff foot, the plan must provide that wet frame
        // rather than letting the later land-side fill dry out the foot.
        std::vector<XY> wetCover;
        for (const auto& issue : check.issues)
            if (issue.code == "shore_land_side" && wetApron.count({issue.x, issue.y}))
                wetCover.emplace_back(issue.x, issue.y);

        std::map<Key,std::vector<std::pair<int,Port>>> ports;
        std::map<Key, std::pair<const Shape*, Port>> waterBridgePorts;
        for(size_t id=0;id<check.pieces.size();++id) {
            const auto& p=check.pieces[id];if(!p.complete)continue;
            const auto& shape = scene.shapes.at(p.tile);
            for(const auto& e:shape.ports)if(e.domain==Domain::Shore) {
                const auto at=At(p,e);ports[KeyOf(at)].push_back({static_cast<int>(id),at});
                if (shape.kind == Kind::WaterBridge)
                    waterBridgePorts.emplace(KeyOf(at), std::make_pair(&shape, at));
            }
        }
        std::vector<Port> pending;std::set<Key> pendingKeys;
        for(const auto& i:check.issues)if(i.hard && i.code=="shore_port" && i.piece>=0) {
            const auto& p=check.pieces[i.piece];
            for(const auto& e:scene.shapes.at(p.tile).ports)if(e.domain==Domain::Shore) {
                const auto at=At(p,e), across=Across(at);
                if (at.datum != datum || at.x != i.x || at.y != i.y) continue;
                if (options.repairContacts && !options.repairContacts->count({i.x,i.y})
                    && !clearedShores.count({across.x,across.y})) continue;
                const auto mates = ports.find(KeyOf(across));
                const bool matched = mates != ports.end() && std::any_of(mates->second.begin(), mates->second.end(),
                    [&](const auto& mate) {
                        const auto& image = check.pieces[mate.first];
                        return CompatibleShorePorts(scene.shapes.at(p.tile), at, scene.shapes.at(image.tile), mate.second);
                    });
                if (!matched && pendingKeys.insert(KeyOf(at)).second) pending.push_back(at);
            }
        }
        if (pending.empty()) {
            if (wetCover.empty()) return finishMaterial();
            if (options.work) ++options.work->unmetAprons;
            if (options.failedAudit) options.failedAudit->issues = check.issues;
            return false;
        }
        // Reserve the four fixed flanks before reconnecting the loose pieces
        // on either bank. Pairing those loose ends first can close a stretch
        // behind the crossing and leave no continuation for its real edge.
        if (!waterBridgePorts.empty())
            std::stable_partition(pending.begin(), pending.end(),
                [&](const Port& port) { return waterBridgePorts.count(KeyOf(port)) != 0; });
        // Shorelines can terminate independently behind back faces. These
        // are optional terminals: the cliff does not require a shore there.
        std::set<Key> backGoals;std::vector<Port> backTargets;
        for(const auto& p:check.pieces) {
            const auto& s=scene.shapes.at(p.tile);
            if(!p.complete || p.datum!=datum || (s.kind!=Kind::Cliff && s.kind!=Kind::WaterCliff))continue;
            const bool onlyBack=std::all_of(s.ports.begin(),s.ports.end(),[](const Port& e){return e.domain==Domain::Cliff && e.side==2;});
            for(const auto& f:s.frames)if(f.z==4) {
                const int x=p.x+f.x,y=p.y+f.y;bool nearShore=Surface(original,{x,y},datum)==3;
                for(int d=0;d<4;++d)nearShore|=Surface(original,{x+DX[d],y+DY[d]},datum)==3;
                if(!nearShore)continue;
                for(int dir=0;dir<4;++dir) {
                    const int out=dir^2;bool terminal=onlyBack;
                    for(const auto& e:s.ports)if(e.domain==Domain::Cliff && e.side==2)
                        terminal|=(e.dir%2==0 && out==1 && f.x==e.x) || (e.dir%2==1 && out==2 && f.y==e.y);
                    if(terminal)for(int side=1;side<=2;++side) {
                        Port goal{x,y,dir,side,datum,Domain::Shore};
                        if(backGoals.insert(KeyOf(goal)).second)backTargets.push_back(goal);
                    }
                }
            }
        }
        // A complete shore may leave the real map diamond. Offer those
        // terminals to the same reverse guide used for cliff back faces.
        if (options.mapCells) for (const auto& entry : scene.cells) {
            const auto at = entry.first;
            if (entry.second.level != datum || !inRepairArea(at)) continue;
            for (int dir = 0; dir < 4; ++dir) {
                const XY outside{at.first + DX[dir], at.second + DY[dir]};
                if (options.mapCells->count(outside)) continue;
                for (int side = 1; side <= 2; ++side) {
                    const Port end{outside.first, outside.second, dir ^ 2, side, datum, Domain::Shore};
                    if (backGoals.insert(KeyOf(end)).second) backTargets.push_back(end);
                }
            }
        }
        const auto shoreArt = ShoreJointArt(scene, bentBank);
        const ShoreEntries shore(shoreArt);
        ShoreSearchWindow window(original, scene, datum, narrowBank, rules, shoreFringe, inRepairArea, nullptr, options.mapCells);
        std::map<XY,bool> apronCoverable;
        const auto canCoverApron = [&](XY at) {
            auto cached = apronCoverable.emplace(at, false);
            if (cached.second && window.Allows(at, 9)) {
                // A cover may come from either adjoining native shore image.
                // Only rule it out here if no wet template can own the cell.
                cached.first->second = std::any_of(shoreArt.begin(), shoreArt.end(), [&](const Shape* shape) {
                    return std::any_of(shape->frames.begin(), shape->frames.end(), [&](const Frame& wet) {
                        if (wet.terrain == 14 || wet.z != 0) return false;
                        return std::all_of(shape->frames.begin(), shape->frames.end(), [&](const Frame& frame) {
                            return window.Allows({at.first + frame.x - wet.x, at.second + frame.y - wet.y}, frame.terrain);
                        });
                    });
                });
            }
            return cached.first->second;
        };
        if (!std::all_of(wetCover.begin(), wetCover.end(), canCoverApron)) {
            if (options.work) ++options.work->unmetAprons;
            if (options.failedAudit) options.failedAudit->issues = check.issues;
            return false;
        }
        constexpr int walkBudget = 12000;
        std::vector<Placement> placed;
        std::vector<bool> paired(pending.size());
        int budget = walkBudget;
        std::map<Key, std::vector<ShoreChoice>> jointChoices;
        const auto choicesAt = [&](const Port& at) -> const std::vector<ShoreChoice>& {
            const auto key = KeyOf(at);
            const auto cached = jointChoices.find(key);
            if (cached != jointChoices.end()) return cached->second;
            CoastTiming::Step artTiming(options.timing, ShoreFitArt);
            auto choices = FitShoreChoices(shore, window, at);
            // Both the forward walk and the reverse guide query choices.
            // Filter the bridge's real water edge at either end of a tile.
            if (!waterBridgePorts.empty()) {
                const auto fitsBridge = [&](const Port& end, const Shape& art) {
                    const auto bridge = waterBridgePorts.find(KeyOf(end));
                    return bridge == waterBridgePorts.end()
                        || CompatibleShorePorts(*bridge->second.first, bridge->second.second, art, Across(end));
                };
                choices.erase(std::remove_if(choices.begin(), choices.end(), [&](const ShoreChoice& choice) {
                    return !fitsBridge(Across(at), *choice.art) || !fitsBridge(choice.next, *choice.art);
                }), choices.end());
            }
            if (!wetApron.empty()) choices.erase(std::remove_if(choices.begin(), choices.end(), [&](ShoreChoice& choice) {
                ForEachDryShoreNeighbor(*choice.art, choice.placement, [&](XY neighbor, int level) {
                    if (level == datum && wetApron.count(neighbor)) choice.wetCover.push_back(neighbor);
                });
                const bool blocked = !std::all_of(choice.wetCover.begin(), choice.wetCover.end(), canCoverApron);
                if (blocked && options.work) ++options.work->blockedApronChoices;
                return blocked;
            }), choices.end());
            return jointChoices.emplace(key, std::move(choices)).first->second;
        };
        // Every pending port already lacks a native mate in the draft. It
        // must be able to reach a permitted back face directly or take at
        // least one native shore tile, whichever end is visited first.
        const auto blockedStart = std::find_if(pending.begin(), pending.end(), [&](const Port& port) {
            const auto next = Across(port);
            return !backGoals.count(KeyOf(next)) && choicesAt(next).empty();
        });
        const bool canStartAllJoins = blockedStart == pending.end();
        // Keep this relaxed connectivity check ahead of the pair search. It
        // ignores overlap between new shore pieces and lets any back face
        // serve as an exit. A port isolated even here cannot be repaired by
        // changing the order of the shore pieces around the same cliff.
        if (options.cliffConflict || options.planWetCliffApron) {
            CoastTiming::Step feasibilityTiming(options.timing, ShoreReturnGuide);
            const auto deadEnd = canStartAllJoins ? std::find_if(pending.begin(), pending.end(), [&](const Port& port) {
                return !ShoreCanReachExit(port, pendingKeys, backGoals, choicesAt);
            }) : blockedStart;
            if (deadEnd != pending.end()) {
                if (options.unreachablePort) *options.unreachablePort = true;
                if (options.work) {
                    ++options.work->noPair;
                    ++options.work->unreachable;
                }
                if (options.failedAudit) options.failedAudit->issues = check.issues;
                // Offer one alternative shore corridor per headland fit.
                // Repeated failures still get the cheap feasibility check.
                if (options.cliffConflict && !options.cliffConflict->searched) {
                    *options.cliffConflict = FindShoreRoom(original, scene, check, shore, rules, shoreFringe, inRepairArea,
                        *deadEnd, pendingKeys, backGoals, window);
                    options.cliffConflict->searched = true;
                }
                return false;
            }
        }
        struct JoinGoal {
            size_t index;
            Port port;
            int distance;
        };
        std::vector<std::vector<JoinGoal>> goalsByPort(pending.size());
        if (canStartAllJoins) {
            CoastTiming::Step pairTiming(options.timing, ShoreSearch);
            const auto continuesBridgeBank = [&](const Port& terminal, const Port& mate) {
                const auto bridge = waterBridgePorts.find(KeyOf(terminal));
                if (bridge == waterBridgePorts.end()) return true;
                if (waterBridgePorts.count(KeyOf(mate))) return false;
                const int dx = mate.x - terminal.x, dy = mate.y - terminal.y;
                const int outward = dx * DX[terminal.dir] + dy * DY[terminal.dir];
                const int across = bridge->second.first->slot == 1 ? dy : dx;
                // A flank joins the old bank ahead of it. Pairing it to the
                // other bank or around the far flank closes a false inlet.
                return outward > 0 && across * (terminal.side == 1 ? 1 : -1) <= 1;
            };
            // Candidate order depends on the fixed terminals. Backtracking
            // only changes which terminals and footprints are still free.
            for (size_t first = 0; first < pending.size(); ++first) {
                const auto distanceFromFirst = [&](const Port& port) {
                    return std::abs(port.x - pending[first].x) + std::abs(port.y - pending[first].y);
                };
                auto& goals = goalsByPort[first];
                for (size_t n = first + 1; n < pending.size(); ++n)
                    if (continuesBridgeBank(pending[first], pending[n])
                        && continuesBridgeBank(pending[n], pending[first]))
                        goals.push_back({n, pending[n], distanceFromFirst(pending[n])});
                const auto back = std::min_element(backTargets.begin(), backTargets.end(), [&](const Port& a, const Port& b) {
                    return distanceFromFirst(a) < distanceFromFirst(b);
                });
                const bool hasBack = back != backTargets.end();
                const JoinGoal backFace{pending.size(), hasBack ? *back : Port{}, hasBack ? distanceFromFirst(*back) : 0};
                // A bent bank gets a chance to use its nearest back face
                // before joining opposite ends of the whole bend.
                if (hasBack && bentBank) goals.push_back(backFace);
                std::stable_sort(goals.begin(), goals.end(), [](const JoinGoal& a, const JoinGoal& b) { return a.distance < b.distance; });
                if (hasBack && !bentBank) goals.push_back(backFace);
            }
        }
        std::map<XY, uint64_t> requiredTerminalFrames;
        if (canStartAllJoins && pending.size() >= 3 && pending.size() <= 64) {
            // A pending port that needs a new tile must retain every cell
            // shared by all of its legal first tiles. Reserve those frames
            // while routing other pairs, allowing either member of the current
            // pair to use its own frames.
            for (size_t i = 0; i < pending.size(); ++i) {
                const auto start = Across(pending[i]);
                if (backGoals.count(KeyOf(start)) || pendingKeys.count(KeyOf(start))) continue;
                const auto& choices = choicesAt(start);
                if (choices.empty()) continue;
                const auto& first = choices.front();
                for (const auto& frame : first.art->frames) {
                    const XY at{first.placement.x + frame.x, first.placement.y + frame.y};
                    const bool necessary = std::all_of(choices.begin() + 1, choices.end(), [&](const ShoreChoice& choice) {
                        return std::any_of(choice.art->frames.begin(), choice.art->frames.end(), [&](const Frame& other) {
                            return choice.placement.x + other.x == at.first && choice.placement.y + other.y == at.second;
                        });
                    });
                    if (necessary) requiredTerminalFrames[at] |= uint64_t{1} << i;
                }
            }
        }
        // If several terminals require the same frame, a single TMP must
        // satisfy them together. A native shore TMP has only two ports.
        // Check that a shared tile can join the pair before searching paths.
        std::set<uint64_t> testedTerminalClaims;
        if (headlandFit) for (const auto& entry : requiredTerminalFrames) {
            const auto claim = entry.second;
            if ((claim & (claim - 1)) == 0 || !testedTerminalClaims.insert(claim).second) continue;
            std::array<size_t, 2> terminals{};
            size_t count = 0;
            for (size_t i = 0; i < pending.size(); ++i) if (claim & (uint64_t{1} << i)) {
                if (count < terminals.size()) terminals[count] = i;
                ++count;
            }
            const auto& firstChoices = choicesAt(Across(pending[terminals[0]]));
            if (count == terminals.size() && std::any_of(firstChoices.begin(), firstChoices.end(), [&](const ShoreChoice& choice) {
                return KeyOf(choice.next) == KeyOf(pending[terminals[1]]);
            })) continue;
            if (options.work) {
                ++options.work->noPair;
                ++options.work->terminalConflicts;
            }
            if (options.unreachablePort) *options.unreachablePort = true;
            if (options.failedAudit) options.failedAudit->issues = check.issues;
            return false;
        }
        const auto available = [&](const ShoreChoice& choice, uint64_t otherTerminals, bool usePlacedTiles) {
            for (const auto& frame : choice.art->frames) {
                const XY at{choice.placement.x + frame.x, choice.placement.y + frame.y};
                if (window.OutsideMap(at)) continue;
                if (usePlacedTiles && window.IsOccupied(at)) return false;
                if (!otherTerminals) continue;
                const auto reserved = requiredTerminalFrames.find(at);
                if (reserved != requiredTerminalFrames.end() && (reserved->second & otherTerminals)) {
                    if (options.work) ++options.work->occupiedTerminalFrames;
                    return false;
                }
            }
            return true;
        };
        // The reverse guide already excludes frames reserved for other open
        // terminals. The forward walk adds the exact placed TMP footprints.
        // The guide can be reused whenever the destination and reservations
        // match, even as backtracking replaces the tiles along the shore.
        struct ReturnSearch {
            std::map<Key, int> distances;
            std::deque<std::pair<Port, int>> frontier;
        };
        std::map<std::pair<Key, uint64_t>, ReturnSearch> returns;
        std::map<uint64_t, ReturnSearch> backReturns;
        const auto shoreReturn = [&](const Port& target, int limit, bool toBack, uint64_t otherTerminals)
            -> const std::map<Key, int>& {
            auto& search = toBack ? backReturns[otherTerminals] : returns[{KeyOf(target), otherTerminals}];
            const size_t previousSize = search.distances.size();
            const auto add = [&](const Port& port, int depth) {
                if (search.distances.emplace(KeyOf(port), depth).second)
                    search.frontier.emplace_back(Across(port), depth);
            };
            if (search.distances.empty()) {
                if (!toBack) add(target, 0);
                if (toBack || (!headlandFit && !bentBank))
                    for (const auto& end : backTargets) add(end, 0);
            }
            if (search.frontier.empty() || search.frontier.front().second >= limit) return search.distances;
            CoastTiming::Step guideTiming(options.timing, ShoreReturnGuide);
            while (!search.frontier.empty() && search.frontier.front().second < limit) {
                const auto step = search.frontier.front();
                search.frontier.pop_front();
                for (const auto& choice : choicesAt(step.first)) {
                    if (otherTerminals && !available(choice, otherTerminals, false)) continue;
                    add(Across(choice.next), step.second + 1);
                }
            }
            if (options.work) options.work->guidePorts += search.distances.size() - previousSize;
            return search.distances;
        };
        const auto pair=[&](auto&& self)->bool {
            CoastTiming::Step pairTiming(options.timing, ShoreSearch);
            size_t first = 0;
            while (first < pending.size() && paired[first]) ++first;
            if (first == pending.size()) {
                const bool covered = std::all_of(wetCover.begin(), wetCover.end(), [&](XY at) { return window.IsOccupied(at); });
                if (!covered && options.work) ++options.work->unmetAprons;
                return covered;
            }
            if (budget < 0) return false;
            paired[first] = true;
            const auto start = Across(pending[first]);
            // Older ordinary joins offered every back face for each pending
            // partner. Search those same exits once, with the largest reach
            // any available partner would have provided for the back walk.
            int backReach = 0;
            if (headlandFit && !bentBank) for (const auto& option : goalsByPort[first])
                if (option.index == pending.size() || !paired[option.index]) backReach = (std::max)(backReach, option.distance);
            for (const auto& candidate : goalsByPort[first]) {
                const size_t goal = candidate.index;
                const bool toBack = goal == pending.size();
                if (!toBack && paired[goal]) continue;
                const auto& target = candidate.port;
                const bool leavesBridge = waterBridgePorts.count(KeyOf(pending[first])) != 0;
                const bool entersBridge = waterBridgePorts.count(KeyOf(target)) != 0;
                const int flankDirection = leavesBridge ? pending[first].dir : entersBridge ? target.dir ^ 2 : -1;
                const int depthLimit = 8 + (toBack ? (std::max)(candidate.distance, backReach) : candidate.distance);
                const int maxPieces = depthLimit + 1;
                uint64_t otherTerminals = 0;
                if (!requiredTerminalFrames.empty())
                    for (size_t i = first + 1; i < pending.size(); ++i)
                        if (!paired[i] && i != goal) otherTerminals |= uint64_t{1} << i;
                const auto& remaining = shoreReturn(target, maxPieces, toBack, headlandFit ? otherTerminals : 0);
                const auto startDistance = remaining.find(KeyOf(start));
                if (startDistance == remaining.end() || startDistance->second > maxPieces) continue;
                std::set<Key> trail;
                const auto walk=[&](auto&& recurse,Port at,int depth)->bool {
                    if(--budget<0)return false;
                    const auto atKey = KeyOf(at);
                    if ((toBack || (!headlandFit && !bentBank)) && backGoals.count(atKey) && self(self)) return true;
                    if (!toBack && atKey == KeyOf(target)) {paired[goal]=true;if(self(self))return true;paired[goal]=false;return false;}
                    if (depth > depthLimit || !trail.insert(atKey).second) return false;
                    struct Choice {const ShoreChoice* shore;int rank;};std::vector<Choice> choices;
                    for (const auto& choice : choicesAt(at)) {
                        if (!available(choice, otherTerminals, true)) continue;
                        const auto& p = choice.placement;
                        const auto& next = choice.next;
                        // A native offset can move the bank sideways while
                        // the taper continues outward along the river.
                        if (flankDirection >= 0 && next.dir != (flankDirection ^ 2)) continue;
                        const auto found = remaining.find(KeyOf(next));
                        if (found == remaining.end() || depth + 1 + found->second > maxPieces) continue;
                        const int slot = choice.art->slot;
                        choices.push_back({&choice,found->second*30+static_cast<int>((seed+slot*11+p.x*7+p.y*17)%19)});
                    }
                    std::sort(choices.begin(),choices.end(),[](const Choice& a,const Choice& b){return a.rank<b.rank;});
                    for (const auto& choice : choices) {
                        const auto& shore = *choice.shore;
                        const auto& p = shore.placement;
                        const auto previousCover = wetCover.size();
                        wetCover.insert(wetCover.end(), shore.wetCover.begin(), shore.wetCover.end());
                        const auto setOccupied = [&](bool occupied) {
                            for (const auto& frame : shore.art->frames) {
                                const XY cell{p.x + frame.x, p.y + frame.y};
                                if (!window.OutsideMap(cell)) window.SetOccupied(cell, occupied);
                            }
                        };
                        setOccupied(true);
                        placed.push_back(p);
                        if (recurse(recurse, shore.next, depth + 1)) return true;
                        placed.pop_back();
                        setOccupied(false);
                        wetCover.resize(previousCover);
                        if(budget<0)break;
                    }
                    trail.erase(atKey);return false;
                };
                {
                    CoastTiming::Step searchTiming(options.timing, ShoreBacktrack);
                    if(walk(walk,start,0))return true;
                }
                if(budget<0)break;
            }
            paired[first]=false;return false;
        };
        const bool joined = canStartAllJoins && pair(pair);
        if (options.work) {
            options.work->walkNodes += walkBudget - budget;
            options.work->noPair += !joined;
            options.work->exhausted += budget < 0;
        }
        if(!joined) {
            RandomMapGenerator::DiagLog("COAST-CONTACT-JOIN pending=%zu cleared=%zu budget=%d",pending.size(),clearedShores.size(),budget);
            if (bentBank) for (const auto& port : pending)
                RandomMapGenerator::DiagLog("PLATEAU-BEND-SHORE open=(%d,%d,%d,%d) datum=%d", port.x, port.y, port.dir, port.side, port.datum);
            if(options.failedAudit)options.failedAudit->issues=check.issues;
            return false;
        }
        if (placed.empty()) return finishMaterial();
        if (options.timing) options.timing->Begin(ShoreStamp);
        for(auto& p:placed)p.tile=VisualVariant(scene,p.tile,p.x,p.y,seed);
        Snapshot result;if(!StageReplacement(scene,{},placed,result)){if(options.failedAudit)options.failedAudit->issues=check.issues;return false;}scene=std::move(result);
        auditValid = false;
        // Retiling a shoreline can expose another ordinary cliff foot to
        // water even when every cliff terminal itself stayed in place.
        return finishMaterial();
    }

    #include "MapGenCoastalShoreRepair.inl"

    struct DryCoastSwap {std::vector<Placement> before,after;};
    bool RestoreWetCliffFaces(Snapshot& scene,const Audit* knownAudit,bool* changed)
    {
        if (changed) *changed = false;
        const auto localAudit = knownAudit ? Audit{} : Check(scene);
        const auto& audit = knownAudit ? *knownAudit : localAudit;
        std::vector<Placement> removed,added;std::set<int> seen;
        std::map<Key,std::vector<std::pair<int,int>>> ports;
        std::vector<std::pair<int,int>> pending;std::set<std::pair<int,int>> visited;
        for(size_t id=0;id<audit.pieces.size();++id) {
            const auto& p=audit.pieces[id];if(!p.complete)continue;const auto& s=scene.shapes.at(p.tile);
            for(size_t e=0;e<s.ports.size();++e)if(s.ports[e].domain==Domain::Cliff) {
                ports[KeyOf(At(p,s.ports[e]))].emplace_back(static_cast<int>(id),static_cast<int>(e));
                if(CliffMaterial(s,s.ports[e])==2)pending.emplace_back(static_cast<int>(id),static_cast<int>(e));
            }
        }
        for(const auto& issue:audit.issues) {
            if(issue.code!="land_cliff_water_side" || issue.piece<0)continue;
            seen.insert(issue.piece);
            const auto& s=scene.shapes.at(audit.pieces[issue.piece].tile);
            for(size_t e=0;e<s.ports.size();++e)if(s.ports[e].domain==Domain::Cliff && s.ports[e].side==1)
                pending.emplace_back(issue.piece,static_cast<int>(e));
        }
        for(size_t q=0;q<pending.size();++q) {
            const auto end=pending[q];if(!visited.insert(end).second)continue;
            const auto& p=audit.pieces[end.first];const auto& s=scene.shapes.at(p.tile);
            const auto found=ports.find(KeyOf(Across(At(p,s.ports[end.second]))));
            if(found==ports.end() || found->second.size()!=1)continue;
            const auto other=found->second.front();const auto& a=scene.shapes.at(audit.pieces[other.first].tile);
            if(a.kind!=Kind::Cliff || a.ports[other.second].side!=1)continue;
            // C34 carries a visible front material through its shared art.
            // A front-to-back C39/C40 does not carry it to the back plane.
            if(a.slot<=22)seen.insert(other.first);else if(a.slot!=34)continue;
            for(size_t e=0;e<a.ports.size();++e)if(a.ports[e].domain==Domain::Cliff && a.ports[e].side==1)
                pending.emplace_back(other.first,static_cast<int>(e));
        }
        for(int id:seen) {
            const auto p=audit.pieces[id];const auto& dry=scene.shapes.at(p.tile);int wet=-1;
            for(const auto& entry:scene.shapes) {
                const auto& candidate=entry.second;
                if(candidate.kind!=Kind::WaterCliff || !SameCliffFootprint(dry,candidate))continue;
                // WC10 has an extra frame: its dry counterpart must use an
                // equivalent wet variant, rather than assume equal slots fit.
                if(wet<0 || candidate.slot==dry.slot)wet=entry.first;
                if(candidate.slot==dry.slot)break;
            }
            if(wet<0)return false;
            removed.push_back(p);auto replacement=p;replacement.tile=wet;added.push_back(replacement);
        }
        if(removed.empty())return true;
        Snapshot trial;if(!StageReplacement(scene,removed,added,trial))return false;
        scene=std::move(trial);
        if (changed) *changed = true;
        return true;
    }
    std::vector<DryCoastSwap> DryContactAlternatives(const Snapshot& scene,const Audit& audit)
    {
        std::map<Key,std::vector<int>> ports;
        for(size_t n=0;n<audit.pieces.size();++n) {
            const auto& p=audit.pieces[n];if(!p.complete)continue;
            for(const auto& e:scene.shapes.at(p.tile).ports)if(e.domain==Domain::Cliff)
                ports[KeyOf(At(p,e))].push_back(static_cast<int>(n));
        }
        std::set<int> seen;std::vector<DryCoastSwap> alternatives;
        for(const auto& issue:audit.issues) {
            if(issue.code!="water_cliff_water_side" || issue.piece<0 || seen.count(issue.piece))continue;
            const auto& root=audit.pieces[issue.piece];const auto& rootShape=scene.shapes.at(root.tile);
            if(rootShape.kind!=Kind::WaterCliff || rootShape.slot>22)continue;
            std::vector<int> chain{issue.piece};seen.insert(issue.piece);bool valid=true;
            for(size_t q=0;q<chain.size();++q) {
                const auto& p=audit.pieces[chain[q]];const auto& s=scene.shapes.at(p.tile);
                for(const auto& e:s.ports)if(e.domain==Domain::Cliff && e.side==1) {
                    const auto next=Across(At(p,e));const auto found=ports.find(KeyOf(next));
                    if(found==ports.end()) {if(scene.cells.count({next.x,next.y}))valid=false;continue;}
                    if(found->second.size()!=1){valid=false;continue;}
                    const int id=found->second.front();const auto& other=audit.pieces[id];const auto& shape=scene.shapes.at(other.tile);
                    int material=-1;
                    for(const auto& end:shape.ports)if(KeyOf(At(other,end))==KeyOf(next))material=CliffMaterial(shape,end);
                    if(material==0)continue;
                    // Keep native transition mouths and water bridge heads.
                    // A dry substitution is only valid for the whole visible
                    // wet chain between neutral shared-back terminals.
                    if(material!=2 || shape.kind!=Kind::WaterCliff || shape.slot>22){valid=false;continue;}
                    if(seen.insert(id).second)chain.push_back(id);
                }
            }
            DryCoastSwap swap;
            for(int id:chain) {
                const auto p=audit.pieces[id];const auto& wet=scene.shapes.at(p.tile);int dry=-1;
                for(const auto& entry:scene.shapes) {
                    const auto& a=entry.second;
                    if(a.kind!=Kind::Cliff || a.slot!=wet.slot || a.width!=wet.width || a.height!=wet.height
                        || a.frames.size()!=wet.frames.size() || a.ports.size()!=wet.ports.size())continue;
                    bool same=true;
                    for(size_t k=0;k<a.frames.size();++k) {
                        const auto& f=a.frames[k];const auto& g=wet.frames[k];
                        same&=std::tie(f.x,f.y,f.sub,f.z,f.ramp)==std::tie(g.x,g.y,g.sub,g.z,g.ramp);
                    }
                    for(size_t k=0;k<a.ports.size();++k)same&=KeyOf(a.ports[k])==KeyOf(wet.ports[k]);
                    if(same){dry=entry.first;break;}
                }
                if(dry<0){valid=false;break;}
                auto replacement=p;replacement.tile=dry;swap.before.push_back(p);swap.after.push_back(replacement);
            }
            if(valid && !swap.before.empty())alternatives.push_back(std::move(swap));
        }
        return alternatives;
    }

    std::vector<std::set<XY>> ShoreContactGroups(std::set<XY> pending)
    {
        std::vector<std::set<XY>> groups;
        while (!pending.empty()) {
            std::vector<XY> queue{*pending.begin()};
            pending.erase(pending.begin());
            for (size_t i = 0; i < queue.size(); ++i)
                for (auto next = pending.begin(); next != pending.end();) {
                    const auto at = queue[i];
                    if (std::abs(at.first-next->first) + std::abs(at.second-next->second) <= 3) {
                        queue.push_back(*next);
                        next = pending.erase(next);
                    } else ++next;
                }
            groups.emplace_back(queue.begin(), queue.end());
        }
        return groups;
    }

    bool RepairShoreContacts(Snapshot& scene,unsigned seed,ShoreFitWork* work,CoastTiming* timing)
    {
        if (work) ++work->repairCalls;
        auto working = scene;
        if (!RestoreWetCliffFaces(working)) return false;
        const auto contact = [](const Issue& issue) {
            return issue.hard && (issue.code=="water_cliff_water_side" || issue.code=="cliff_shore_clearance");
        };
        const auto count = [&](const Audit& audit) {
            return static_cast<int>(std::count_if(audit.issues.begin(), audit.issues.end(), contact));
        };
        auto prior = Check(working);
        const int initial = count(prior);
        for (int pass=0; pass<4 && count(prior); ++pass) {
            if (work) ++work->repairPasses;
            std::map<int,std::set<XY>> byLevel;
            std::set<int> materialLevels;
            for (const auto& issue : prior.issues) if (contact(issue)) {
                const XY at{issue.x,issue.y};
                const auto cell = working.cells.find(at);
                if (cell==working.cells.end()) continue;
                byLevel[cell->second.level].insert(at);
                if (issue.code=="water_cliff_water_side") materialLevels.insert(cell->second.level);
            }
            const auto alternatives = DryContactAlternatives(working, prior);
            const auto repairLevel = [&](int datum, const std::set<XY>& contacts) {
                std::set<XY> fringe;
                for (const auto& p : prior.pieces) {
                    const auto& s = working.shapes.at(p.tile);
                    if (!p.complete || s.kind!=Kind::Shore || p.datum!=datum) continue;
                    for (const auto& f:s.frames) for (int yy=-2;yy<=2;++yy) for (int xx=-2;xx<=2;++xx)
                        fringe.emplace(p.x+f.x+xx,p.y+f.y+yy);
                }
                // Dry apron gaps can close separately. A material change on
                // one wet face may require replacing the entire joined run.
                const bool coupled = materialLevels.count(datum)!=0;
                const auto groups = coupled ? std::vector<std::set<XY>>{contacts} : ShoreContactGroups(contacts);
                const auto rules = ShoreClearance(working,prior,datum);
                const bool bridgeConflict = coupled && std::any_of(rules.wet.begin(),rules.wet.end(),[&](XY at) {
                    const auto cell = working.cells.find(at);
                    if (!rules.bridgeDry.count(at) || cell==working.cells.end() || cell->second.level!=datum) return false;
                    const auto s = working.shapes.find(cell->second.tile);
                    return s==working.shapes.end() || s->second.kind==Kind::Shore || s->second.kind==Kind::Water;
                });
                Snapshot best;
                Audit bestAudit;
                int bestContacts = count(prior);
                for (const auto& group : groups) {
                    ShoreJoinOptions join;
                    join.work = work;
                    join.planWetCliffApron = coupled;
                    if (!coupled) {
                        join.mode = ShoreJoinMode::Local;
                        join.repairContacts = &group;
                    }
                    for (size_t material=bridgeConflict?1u:0u;material<=alternatives.size() && bestContacts;++material)
                        for (unsigned variation=0;variation<3;++variation) {
                            if (work) ++work->repairVariants;
                            auto trial = working;
                            if (material && !StageReplacement(working, alternatives[material-1].before,
                                alternatives[material-1].after, trial)) continue;
                            join.clearRadius = 3 + static_cast<int>(variation);
                            Audit after;
                            join.finalAudit = &after;
                            {
                                CoastTiming::Step rejoinTiming(timing, CoastWetRejoin);
                                if (!JoinCoast(working,trial,datum,seed+variation*0x9E3779B1u,fringe,join)) continue;
                            }
                            if (after.Count("shore_port") || after.Count("shore_land_side") || after.Count("shore_sand_in_water")) {
                                CoastTiming::Step swapTiming(timing, CoastWetRepairSwaps);
                                auto repair = Repair(trial,768,24,RepairScope::Shores);
                                if (work) work->nativeCandidates += repair.candidates;
                                after = std::move(repair.after);
                            }
                            const int contactsLeft = count(after);
                            if (contactsLeft>=bestContacts || !PreservesHardConstraints(working,trial,prior,after)
                                || !PreservesLandAccess(working,trial)) continue;
                            RandomMapGenerator::DiagLog("COAST-CONTACTS level=%d at=%d,%d contacts=%d->%d",
                                datum,group.begin()->first,group.begin()->second,count(prior),contactsLeft);
                            if (!coupled) {
                                working = std::move(trial);
                                prior = std::move(after);
                                return true;
                            }
                            bestContacts = contactsLeft;
                            best = std::move(trial);
                            bestAudit = std::move(after);
                            if (!bestContacts) break;
                        }
                }
                if (bestContacts<count(prior)) {
                    working = std::move(best);
                    prior = std::move(bestAudit);
                    return true;
                }
                return false;
            };
            bool repaired = false;
            for (const auto& level : byLevel)
                if (repairLevel(level.first, level.second)) { repaired = true; break; }
            if (!repaired) break;
        }
        const int remaining = count(prior);
        if (remaining && remaining>=initial) return false;
        scene = std::move(working);
        return true;
    }
}

bool MapGenConnections::RefitIslandRampShore(Snapshot& scene, const Audit& before, unsigned seed)
{
    std::set<XY> contacts, fringe;
    for (const auto& issue : before.issues) if (issue.hard) {
        if (issue.code != "ramp_shore_clearance") return false;
        contacts.emplace(issue.x, issue.y);
    }
    if (contacts.empty()) return false;
    for (const auto& piece : before.pieces) {
        const auto& shape = scene.shapes.at(piece.tile);
        if (shape.kind != Kind::Shore) continue;
        for (const auto& frame : shape.frames) for (int y = -3; y <= 3; ++y) for (int x = -3; x <= 3; ++x)
            fringe.emplace(piece.x + frame.x + x, piece.y + frame.y + y);
    }
    auto draft = scene;
    Audit proof;
    ShoreJoinOptions join;
    join.mode = ShoreJoinMode::Local;
    join.repairContacts = &contacts;
    join.initialAudit = &before;
    join.finalAudit = &proof;
    // Island plans live at datum zero until stamped into real water. Give
    // the ramp its low apron without moving the upper floor or cliff ring.
    if (!JoinCoast(scene, draft, scene.baseLevel, seed, fringe, join) || proof.HardErrors()) return false;
    scene = std::move(draft);
    return true;
}

bool RandomMapGenerator::CloseNativeCoastStyle(const MapGenConnections::Snapshot& original,
    MapGenConnections::Snapshot& candidate, int& coastBudget) const
{
    using namespace MapGenConnections;
    // Convert a newly exposed dry face only when its actual low footprint
    // already borders water. Propagating from every wet port can repaint the
    // entire dry return before the local shoreline has been closed.
    auto proof = Check(candidate);
    bool converted = false;
    for(const auto& issue:proof.issues)if(issue.code=="land_cliff_water_side" && issue.piece>=0) {
        const auto& piece=proof.pieces[issue.piece];const auto& dry=candidate.shapes.at(piece.tile);
        if(dry.kind!=Kind::Cliff || dry.slot>22)continue;
        const auto replacement=std::find_if(candidate.shapes.begin(),candidate.shapes.end(),[&](const auto& entry) {
            return entry.second.kind==Kind::WaterCliff && SameCliffFootprint(dry,entry.second);
        });
        if(replacement==candidate.shapes.end())return false;
        for(const auto& frame:dry.frames)candidate.cells.at({piece.x+frame.x,piece.y+frame.y}).tile=replacement->first;
        converted = true;
    }
    if (converted) proof = Check(candidate);
    if(!proof.HardErrors())return true;
    const bool coast=proof.Count("shore_port") || proof.Count("cliff_shore_clearance") || proof.Count("water_cliff_water_side")
        || proof.Count("land_cliff_water_side") || proof.Count("shore_land_side");
    if(!coast || coastBudget--<=0)return false;
    if(coastBudget>=5 && GetEnvironmentVariableA("RMG_PROFILE_CONNECTIONS",nullptr,0))for(const auto& issue:proof.issues)if(issue.hard)
        std::printf("NATIVE-COAST-REJECT code=%s at=%d,%d tile=%d other=%d expected=%d actual=%d\n",
            issue.code.c_str(),issue.x,issue.y,issue.tile,issue.otherTile,issue.expected,issue.actual);
    std::set<XY> fringe;
    for(const auto& p:Check(original).pieces)if(original.shapes.at(p.tile).kind==Kind::Shore)
        for(const auto& f:original.shapes.at(p.tile).frames)for(int yy=-2;yy<=2;++yy)for(int xx=-2;xx<=2;++xx)
            fringe.emplace(p.x+f.x+xx,p.y+f.y+yy);
    std::set<int> datums;
    for(const auto& issue:proof.issues)if(issue.hard && issue.piece>=0)
        datums.insert(proof.pieces[issue.piece].datum);
    for (int datum : datums) {
        Audit next;
        ShoreJoinOptions join;
        join.initialAudit = &proof;
        join.finalAudit = &next;
        if (!JoinCoast(original, candidate, datum, config_.mapRngSeed ^ 0x6CE11u, fringe, join)) return false;
        proof = std::move(next);
    }
    return proof.HardErrors() == 0;
}

int RandomMapGenerator::RepairCoastalContacts(const MapGenConnections::Snapshot* originalShore)
{
    using namespace MapGenConnections;
    const auto original=CaptureTerrainConnections();const auto before=Check(original);
    const bool contacts=before.Count("water_cliff_water_side") || before.Count("cliff_shore_clearance") || before.Count("land_cliff_water_side");
    if(!contacts && !before.Count("cliff_ground_plane") && !before.Count("shore_island_on_land") && !before.Count("water_ground_residue")
        && !before.Count("shore_lake_in_sea") && !before.Count("shore_inland_back_chain")
        && !before.Count("unbanked_water_pocket") && !originalShore)return 0;
    auto source=original;
    std::set<XY> protectedCells;
    for(const auto& object:terrainObjects_)protectedCells.emplace(object.coords.X,object.coords.Y);
    for(const auto& group:source.foundations)protectedCells.insert(group.begin(),group.end());
    // A low bridge overlay reserves its deck, not an invalid water/shore
    // image below it. Retile that image atomically while preserving every
    // overlay byte and every real object/foundation cell.
    for(auto& e:source.cells)if(e.second.overlay>=74 && e.second.overlay<=101 && !protectedCells.count(e.first)) {
        const auto s=source.shapes.find(e.second.tile);
        if(s!=source.shapes.end() && (s->second.kind==Kind::Shore || s->second.kind==Kind::Water))e.second.locked=false;
    }
    auto staged=source;
    if(before.Count("shore_lake_in_sea") || before.Count("shore_inland_back_chain"))RepairMisplacedShoreComponents(staged,&before);
    if(before.Count("shore_island_on_land"))FillUnsupportedShoreIslands(staged,&before);
    if(before.Count("water_ground_residue"))ClearUnsupportedWaterGround(staged,&before);
    if (before.Count("unbanked_water_pocket")) FillUnbankedWaterPockets(staged, before);
    if(contacts && !RepairShoreContacts(staged,config_.mapRngSeed^0xC0457u))return 0;
    for(const auto& issue:before.issues)if(issue.code=="cliff_ground_plane") {
        auto& c=staged.cells.at({issue.x,issue.y});if(!c.locked && c.overlay<0)c.level=issue.expected;
    }
    if(originalShore)RestoreLostCoastalShores(*originalShore,staged,config_.mapRngSeed^0xC0457u);
    const auto after=Check(staged);
    if(!PreservesHardConstraints(source,staged,before,after) || !PreservesLandAccess(source,staged)
        || !WaterLandformsIntact(staged))return 0;
    for(const auto& e:original.cells) {
        const auto& next=staged.cells.at(e.first);
        if(e.second.overlay!=next.overlay || e.second.overlayData!=next.overlayData)return 0;
    }
    const bool hasChanges=std::any_of(staged.cells.begin(),staged.cells.end(),[&](const auto& e) {
        const auto& old=original.cells.at(e.first);const auto& c=e.second;
        return std::tie(old.tile,old.sub,old.level,old.ramp)!=std::tie(c.tile,c.sub,c.level,c.ramp);
    });
    if(!hasChanges)return 0;
    const size_t terrainSize=static_cast<size_t>(size_.workSide)*size_.workSide;
    if(decorativeTerrain_.size()<terrainSize)decorativeTerrain_.resize(terrainSize,0);
    int changed=0;
    for(const auto& e:staged.cells) {
        const auto& old=original.cells.at(e.first);const auto& c=e.second;
        if(std::tie(old.tile,old.sub,old.level,old.ramp)==std::tie(c.tile,c.sub,c.level,c.ramp))continue;
        auto* cell=GetCellAt(e.first.first,e.first.second);
        cell->IsoTileTypeIndex=c.tile;cell->Height=static_cast<uint8_t>(c.sub);cell->Level=c.level;cell->SlopeIndex=static_cast<uint8_t>(c.ramp);
        decorativeTerrain_[e.first.first+size_.workSide*e.first.second]|=32;
        WorkAt(e.first.first,e.first.second).Byte(69)=1;++changed;
    }
    if(changed) {
        connectionRefineValid_[0]=connectionRefineValid_[1]=false;
        DiagLog("COAST-CONTACTS changed=%d before=%d after=%d",changed,before.HardErrors(),after.HardErrors());
    }
    return changed;
}

int RandomMapGenerator::RefineWaterCliffTiles()
{
    using namespace MapGenConnections;
    if(!cellSlots_ || waterCliffsIndex_<0)return 0;
    CellIterator scan;scan.Reset(cellSlots_,size_.mapWidth,slotStride_);bool hasWet=false;
    while(const auto* c=scan.Next())if(c->IsoTileTypeIndex>=waterCliffsIndex_ && c->IsoTileTypeIndex<waterCliffsIndex_+22){hasWet=true;break;}
    if(!hasWet)return 0;
    const auto original=CaptureTerrainConnections();auto scene=original;
    int changes=0;
    const auto inside=[&](const Placement& p) {
        const auto& s=scene.shapes.at(p.tile);
        return std::all_of(s.frames.begin(),s.frames.end(),[&](const Frame& f){return scene.cells.count({p.x+f.x,p.y+f.y})!=0;});
    };
    // Shared C39/C40 backs connect wet corners too. They must not split the
    // visible run into independent single-corner chains.
    const auto initialAudit=Check(scene);int maximumEdits=0;
    for(const auto& p:initialAudit.pieces)maximumEdits+=scene.shapes.at(p.tile).kind==Kind::WaterCliff;
    int stripMerges=0,cornerMerges=0;
    for(int pass=0;pass<maximumEdits;++pass) {
        const auto audit=Check(scene);std::map<Key,std::pair<int,int>> ports;
        for(size_t n=0;n<audit.pieces.size();++n) {
            const auto& p=audit.pieces[n];const auto& s=scene.shapes.at(p.tile);
            if(!p.complete || !inside(p) || (s.kind!=Kind::Cliff && s.kind!=Kind::WaterCliff))continue;
            for(size_t e=0;e<s.ports.size();++e)if(s.ports[e].domain==Domain::Cliff)
                ports[KeyOf(At(p,s.ports[e]))]={static_cast<int>(n),static_cast<int>(e)};
        }
        const auto next=[&](int id,int end) {
            const auto& p=audit.pieces[id];const auto& s=scene.shapes.at(p.tile);
            const auto found=ports.find(KeyOf(Across(At(p,s.ports[end]))));
            return found==ports.end()?std::pair<int,int>{-1,-1}:found->second;
        };
        bool changed=false;
        // The one-cell WC8/WC18 strips have no alternate art. Combine pairs
        // into native two-cell strips before selecting texture variants.
        for(size_t root=0;root<audit.pieces.size() && !changed;++root) {
            const auto& p=audit.pieces[root];const auto& s=scene.shapes.at(p.tile);
            if(!p.complete || !inside(p) || s.kind!=Kind::WaterCliff || (s.slot!=8 && s.slot!=18))continue;
            const bool transpose=s.slot==18;const int sx=transpose?0:1,sy=transpose?1:0;
            for(int e=0;e<2 && !changed;++e) {
                const auto n=next(static_cast<int>(root),e);if(n.first<0)continue;
                const auto& q=audit.pieces[n.first];
                if(q.tile!=p.tile || q.datum!=p.datum || q.x!=p.x+sx || q.y!=p.y+sy || !inside(q))continue;
                const int wide=waterCliffsIndex_+(transpose?15:5)-1+CoordHash(p.x,p.y,0xD021u)%3;
                Snapshot trial;if(!StageReplacement(scene,{p,q},{{p.x,p.y,wide,p.datum,true}},trial))continue;
                const auto after=Check(trial);
                if(!PreservesHardConstraints(scene,trial,audit,after) || !PreservesLandAccess(scene,trial))continue;
                scene=std::move(trial);changed=true;++changes;++stripMerges;
            }
        }
        if(changed)continue;
        for(bool transpose:{false,true}) {
            const int smallSlot=transpose?22:2,largeSlot=transpose?21:1,cap=transpose?40:39;
            const auto straight=[&](const Shape& s){return s.kind==Kind::WaterCliff && (transpose?s.slot>=15 && s.slot<=18:s.slot>=5 && s.slot<=8);};
            const auto nearby=[&](int id,int out) {
                for(int step=0;step<12;++step) {
                    const auto n=next(id,out);if(n.first<0)return 0;
                    const auto& s=scene.shapes.at(audit.pieces[n.first].tile);
                    if(s.kind==Kind::WaterCliff && (s.slot==smallSlot || s.slot==largeSlot))return s.slot;
                    if(!straight(s) && !(s.kind==Kind::Cliff && s.slot==cap))return 0;
                    id=n.first;out=n.second^1;
                }
                return 0;
            };
            for(size_t root=0;root<audit.pieces.size() && !changed;++root) {
                const auto& a=audit.pieces[root];const auto& shape=scene.shapes.at(a.tile);
                if(!a.complete || !inside(a) || shape.kind!=Kind::WaterCliff || shape.slot!=smallSlot)continue;
                std::vector<int> ids{static_cast<int>(root)};int id=static_cast<int>(root),out=transpose?0:1;bool found=false;
                for(int step=0;step<6;++step) {
                    const auto n=next(id,out);if(n.first<0)break;
                    const auto& s=scene.shapes.at(audit.pieces[n.first].tile);
                    if(!(s.kind==Kind::WaterCliff && s.slot==smallSlot) && !straight(s) && !(s.kind==Kind::Cliff && s.slot==cap))break;
                    ids.push_back(n.first);id=n.first;out=n.second^1;
                    if(s.kind==Kind::WaterCliff && s.slot==smallSlot){found=ids.size()>=3;break;}
                }
                if(!found || nearby(static_cast<int>(root),(transpose?0:1)^1)==largeSlot || nearby(ids.back(),out)==largeSlot)continue;
                const auto& b=audit.pieces[ids.back()];const int along=transpose?b.y-a.y:b.x-a.x,normal=transpose?b.x-a.x:b.y-a.y;
                if(along<1 || along>4 || normal!=1)continue;
                std::vector<Placement> removed,added{{a.x,a.y,waterCliffsIndex_+largeSlot-1,a.datum,true}};
                for(int t=2;t<=along;++t)added.push_back({a.x+(transpose?1:t),a.y+(transpose?t:1),waterCliffsIndex_+(transpose?18:8)-1,a.datum,true});
                for(int n:ids)removed.push_back(audit.pieces[n]);
                Snapshot trial;if(!StageReplacement(scene,removed,added,trial))continue;
                std::set<XY> used;for(const auto& p:added)for(const auto& f:scene.shapes.at(p.tile).frames)used.emplace(p.x+f.x,p.y+f.y);
                for(const auto& p:removed)for(const auto& f:scene.shapes.at(p.tile).frames) {
                    const XY at{p.x+f.x,p.y+f.y};if(used.count(at))continue;
                    auto& c=trial.cells.at(at);
                    if(f.z==0){c.tile=WaterFillTile();c.sand=false;}
                }
                const auto after=Check(trial);
                if(!PreservesHardConstraints(scene,trial,audit,after) || !PreservesLandAccess(scene,trial))continue;
                scene=std::move(trial);changed=true;++changes;++cornerMerges;
            }
            if(changed)break;
        }
        if(!changed)break;
    }
    const auto audit=Check(scene);std::map<Key,std::pair<int,int>> ports;
    for(size_t n=0;n<audit.pieces.size();++n) {
        const auto& p=audit.pieces[n];const auto& s=scene.shapes.at(p.tile);
        if(!p.complete || !inside(p) || (s.kind!=Kind::Cliff && s.kind!=Kind::WaterCliff))continue;
        for(int e=0;e<2;++e)ports[KeyOf(At(p,s.ports[e]))]={static_cast<int>(n),e};
    }
    const auto next=[&](int id,int end) {
        const auto& p=audit.pieces[id];const auto found=ports.find(KeyOf(Across(At(p,scene.shapes.at(p.tile).ports[end]))));
        return found==ports.end()?std::pair<int,int>{-1,-1}:found->second;
    };
    std::vector<std::pair<int,int>> roots;
    for(size_t n=0;n<audit.pieces.size();++n) {
        const auto& s=scene.shapes.at(audit.pieces[n].tile);if(s.kind!=Kind::Cliff && s.kind!=Kind::WaterCliff)continue;
        for(int e=0;e<2;++e)if(next(static_cast<int>(n),e).first<0)roots.emplace_back(static_cast<int>(n),e);
    }
    for(size_t n=0;n<audit.pieces.size();++n)roots.emplace_back(static_cast<int>(n),0);
    std::set<int> visited;std::map<int,std::vector<int>> variants;
    for(const auto root:roots) {
        int id=root.first,in=root.second;std::vector<int> history;
        while(id>=0 && visited.insert(id).second) {
            const auto& p=audit.pieces[id];const auto& s=scene.shapes.at(p.tile);
            if(s.kind!=Kind::Cliff && s.kind!=Kind::WaterCliff)break;
            if(p.complete && inside(p) && s.kind==Kind::WaterCliff && s.slot<=22) {
                auto found=variants.find(p.tile);
                if(found==variants.end()) {
                    std::vector<int> choices;
                    for(const auto& entry:scene.shapes) {
                        const auto& a=entry.second;
                        if(a.kind!=s.kind || a.width!=s.width || a.height!=s.height || a.frames.size()!=s.frames.size() || a.ports.size()!=s.ports.size())continue;
                        bool same=true;
                        for(size_t n=0;n<s.frames.size();++n) {
                            const auto& f=s.frames[n];const auto& g=a.frames[n];
                            same&=std::tie(f.x,f.y,f.sub,f.z,f.ramp,f.terrain)==std::tie(g.x,g.y,g.sub,g.z,g.ramp,g.terrain);
                        }
                        for(size_t n=0;n<s.ports.size();++n)same&=KeyOf(s.ports[n])==KeyOf(a.ports[n]);
                        if(same)choices.push_back(entry.first);
                    }
                    found=variants.emplace(p.tile,std::move(choices)).first;
                }
                const auto& choices=found->second;int chosen=p.tile,best=100000;bool locked=false;
                for(const auto& f:s.frames)locked|=scene.cells.at({p.x+f.x,p.y+f.y}).locked;
                if(!locked && !choices.empty()) {
                    const size_t begin=CoordHash(p.x,p.y,config_.mapRngSeed^0xA47u)%choices.size();
                    for(size_t n=0;n<choices.size();++n) {
                        const int tile=choices[(begin+n)%choices.size()];int score=static_cast<int>(n);
                        if(!history.empty() && tile==history.back())score+=1000;
                        if(history.size()>1 && tile==history[history.size()-2])score+=250;
                        if(score<best){best=score;chosen=tile;}
                    }
                    if(chosen!=p.tile) {
                        for(const auto& f:s.frames)scene.cells.at({p.x+f.x,p.y+f.y}).tile=chosen;
                        ++changes;
                    }
                }
                history.push_back(chosen);
            }
            const auto n=next(id,in^1);id=n.first;in=n.second;
        }
    }
    if(!changes || !WaterLandformsIntact(scene))return 0;
    for(const auto& e:scene.cells) {
        const auto& before=original.cells.at(e.first);const auto& c=e.second;
        if(std::tie(before.tile,before.sub,before.level,before.ramp)==std::tie(c.tile,c.sub,c.level,c.ramp))continue;
        auto* cell=GetCellAt(e.first.first,e.first.second);cell->IsoTileTypeIndex=c.tile;cell->Height=static_cast<uint8_t>(c.sub);cell->Level=c.level;cell->SlopeIndex=static_cast<uint8_t>(c.ramp);
        WorkAt(e.first.first,e.first.second).Byte(69)=1;
    }
    connectionRefineValid_[0]=connectionRefineValid_[1]=false;
    DiagLog("WET-CLIFF-STYLE strips=%d corners=%d variants=%d",stripMerges,cornerMerges,changes-stripMerges-cornerMerges);return changes;
}

bool RandomMapGenerator::IsPlateauWaterContactCell(int x, int y) const
{
    if (x < 0 || x >= size_.workSide || y < 0 || y >= size_.workSide) return false;
    const size_t index = x + size_.workSide * y;
    return index < plateauWaterContactCells_.size() && plateauWaterContactCells_[index] != 0;
}

bool RandomMapGenerator::IsPendingPlateauWaterFootprint(int x, int y) const
{
    return !plateauWaterContactsAssembled_ && IsPlateauWaterContactCell(x, y)
        && (plateauWaterContactCells_[x + size_.workSide * y] & ReservedFootprint) != 0;
}

bool RandomMapGenerator::IsPendingPlateauWaterPathBlocked(int x, int y) const
{
    return !plateauWaterContactsAssembled_ && IsPlateauWaterContactCell(x, y)
        && (plateauWaterContactCells_[x + size_.workSide * y] & ReservedFlags) != 0;
}

void RandomMapGenerator::ReservePlateauWaterContactFootprint(const PlateauWaterContact& contact)
{
    const int side = size_.workSide;
    const bool needsLevelApron = contact.bankSpan >= LongBankLength || (contact.river < 0 && waterAmount_ >= 70);
    const uint8_t mark = needsLevelApron
        ? static_cast<uint8_t>(ReservedDatumBase + contact.datum) : ReservedContact;
    for (const auto& edit : contact.edits) {
        const int cx = edit.at.first, cy = edit.at.second;
        for (int y = (std::max)(0, cy - 3); y <= (std::min)(side - 1, cy + 3); ++y) {
            for (int x = (std::max)(0, cx - 3); x <= (std::min)(side - 1, cx + 3); ++x) {
                auto& cell = plateauWaterContactCells_[x + side * y];
                auto datum = static_cast<uint8_t>(cell & ReservedDatumMask);
                if (datum < ReservedDatumBase) datum = mark;
                else if (mark >= ReservedDatumBase) datum = (std::min)(datum, mark);
                auto flags = static_cast<uint8_t>(cell & ReservedFlags);
                if (x == cx && y == cy) flags |= ReservedFootprint;
                cell = static_cast<uint8_t>(datum | flags);
            }
        }
        // The path on the low side can disappear under a native rock frame
        // even where the ground tile itself is outside the fitted footprint.
        if (TileCellLandType(edit.result.tile, edit.result.sub) != 3) continue;
        for (int offset : {1, 2}) {
            const int x = cx - offset, y = cy - offset;
            const auto* ground = GetCellAt(x, y);
            if (ground && !ground->SlopeIndex && ground->Level + 4 <= edit.result.level
                && TileCellLandType(ground->IsoTileTypeIndex, ground->Height) == 0)
                plateauWaterContactCells_[x + side * y] |= ReservedCliffBack;
        }
    }
    // The fused wall already closes on its dry return. Preserve its outside
    // plane far enough to fit adjacent native cliff feet. Shared back pieces
    // can have only high frames, so reserve around those pieces as well.
    // Materialization installs the high floor inside the reserved footprint.
    constexpr int dryWallApron = 2;
    const uint8_t lowPlane = static_cast<uint8_t>(ReservedDatumBase + contact.datum);
    for (const auto& piece : contact.ordinaryWall) {
        const auto* art = TileCellAttrAt(piece.tile, 0);
        const int slot = piece.tile - shoreTileIndex_ + 1;
        if (!art || art->cellsInX <= 0 || slot < 1 || slot > 40) continue;
        for (int sub = 0; sub < art->cellsInX * art->cellsInY; ++sub) {
            if (!TileCellHasFrame(piece.tile, sub)) continue;
            const int cx = piece.x + sub % art->cellsInX;
            const int cy = piece.y + sub / art->cellsInX;
            for (int y = (std::max)(0, cy - dryWallApron); y <= (std::min)(side - 1, cy + dryWallApron); ++y)
            for (int x = (std::max)(0, cx - dryWallApron); x <= (std::min)(side - 1, cx + dryWallApron); ++x) {
                const auto* cell = GetCellAt(x, y);
                if (!cell || cell->Level != contact.datum) continue;
                auto& reservation = plateauWaterContactCells_[x + side * y];
                if (reservation & ReservedFootprint) continue;
                const auto datum = static_cast<uint8_t>(reservation & ReservedDatumMask);
                const auto limit = datum < ReservedDatumBase ? lowPlane : (std::min)(datum, lowPlane);
                reservation = static_cast<uint8_t>(limit | (reservation & ReservedFlags));
            }
        }
    }
}

int RandomMapGenerator::PlateauWaterContactDatumLimit(int x, int y) const
{
    if (!plateauWaterContactsAssembled_ && IsPlateauWaterContactCell(x, y)) {
        const auto mark = plateauWaterContactCells_[x + size_.workSide * y] & ReservedDatumMask;
        if (mark >= ReservedDatumBase) return mark - ReservedDatumBase;
    }
    return kMaxTerrainLevel;
}

bool RandomMapGenerator::ReuseRegionWaterContacts()
{
    const auto& plans = beforeRegions_.waterContactsBeforeFusion;
    if (plans.empty()) return false;
    auto scene = CaptureTerrainConnections();
    const auto layout = [](const MapGenConnections::Cell& cell) {
        return std::tie(cell.tile, cell.sub, cell.level, cell.ramp, cell.locked, cell.overlay);
    };
    // The writes of an earlier bank are the input to the next bank. Confirm
    // those exact preconditions on the restored height field before reserving.
    for (const auto& plan : plans) for (const auto& edit : plan.edits) {
        const auto cell = scene.cells.find(edit.at);
        if (cell == scene.cells.end() || layout(cell->second) != layout(edit.original)) return false;
        cell->second = edit.result;
    }
    plateauWaterContacts_ = plans;
    plateauWaterContactCells_.assign(GetWorkCellCount(), 0);
    for (const auto& plan : plateauWaterContacts_) ReservePlateauWaterContactFootprint(plan);
    DiagLog("PLATEAU-CONTACT reused coast banks=%zu", plateauWaterContacts_.size());
    return true;
}

int RandomMapGenerator::BuildPlateauWaterContacts(int quota, unsigned seed,
    const std::vector<PlateauCandidate>& candidates, bool allowBentBanks)
{
    using namespace MapGenConnections;
    if (!quota || !waterAmount_ || waterSourceCodes_.empty() || waterCliffsIndex_ < 0 || regionStageAttempt_ >= 2) return 0;
    MapGenTiming::Steps planner("contact-planner", regionStageAttempt_);
    const auto original = CaptureTerrainConnections();
    const auto audit = Check(original);
    std::map<XY, const PlateauCandidate*> qualified;
    for (const auto& candidate : candidates)
        qualified.emplace(XY{candidate.x, candidate.y}, &candidate);
    const auto source = [&](XY xy) {
        if(xy.first<0 || xy.second<0 || xy.first>=size_.workSide || xy.second>=size_.workSide)return -1;
        return waterSourceCodes_[xy.first + size_.workSide * xy.second];
    };
    const auto dry = [&](XY xy, int datum) {
        return Surface(original, xy, datum) == 1;
    };
    const auto usable = [&](XY xy) {
        return IsWithinUsableArea({static_cast<int16_t>(xy.first), static_cast<int16_t>(xy.second)}, true);
    };
    const bool highWater = waterAmount_ >= 70;
    const bool narrowRiver = waterAmount_ >= 15 && waterAmount_ < 40
        && (config_.landType == RmLandType::Inland || config_.landType == RmLandType::Mountainous);
    const auto readMainland = [&](const Snapshot& scene) {
        std::set<XY> unvisited;
        for (const auto& entry : scene.cells)
            if (usable(entry.first) && !WetAt(scene, entry.first, -1))
                unvisited.insert(entry.first);
        std::vector<XY> largest;
        while (!unvisited.empty()) {
            std::vector<XY> component{*unvisited.begin()};
            unvisited.erase(unvisited.begin());
            for (size_t i = 0; i < component.size(); ++i) {
                const auto at = component[i];
                for (int dir = 0; dir < 4; ++dir) {
                    const XY next{at.first + DX[dir], at.second + DY[dir]};
                    if (unvisited.erase(next)) component.push_back(next);
                }
            }
            if (component.size() > largest.size()) largest = std::move(component);
        }
        return largest;
    };
    std::set<XY> mainland;
    if (highWater) {
        const auto largest = readMainland(original);
        mainland.insert(largest.begin(), largest.end());
    }
    std::map<XY, size_t> shoreOwner;
    std::set<XY> waterfallHeadwaters;
    std::set<std::tuple<int, int, int>> waterfallShoreRoom;
    for (size_t i = 0; i < audit.pieces.size(); ++i) {
        const auto& p = audit.pieces[i];
        if (!p.complete) continue;
        const auto& shape = original.shapes.at(p.tile);
        if (shape.kind == Kind::Shore)
            for (const auto& f : shape.frames) shoreOwner[{p.x + f.x, p.y + f.y}] = i;
        if (shape.kind != Kind::Waterfall) continue;
        for (const auto& port : shape.ports) {
            if (port.domain != Domain::Shore) continue;
            const auto shore = Across(At(p, port));
            // The shore mate has to turn away from the waterfall cap.
            // Stop the proposed bank reach before it takes that same room.
            constexpr int clearance = ShoreAdjustment + 1;
            for (int dy = -clearance; dy <= clearance; ++dy)
            for (int dx = -clearance; dx <= clearance; ++dx)
                waterfallShoreRoom.emplace(shore.x + dx, shore.y + dy, shore.datum);
        }
        for (int family = 0; family < 4; ++family) {
            const bool alongY = family >= 2;
            // Native mouths start with opposite numbered caps in the two
            // axes. The far cap's outer lane may be dry.
            if (p.tile != waterFamily4Base_[family] + (alongY ? 0 : 3)) continue;
            const int upstream = family % 2 == 0 ? -1 : 2;
            const XY inlet{p.x + (alongY ? 1 : upstream), p.y + (alongY ? upstream : 1)};
            if (waterfallHeadwaters.count(inlet)) break;
            const auto wet = ConnectedWater(original, inlet, p.datum + 4);
            waterfallHeadwaters.insert(wet.begin(), wet.end());
            break;
        }
    }
    const auto advance = [](XY xy, int dir, int distance) {
        return XY{xy.first + DX[dir] * distance, xy.second + DY[dir] * distance};
    };
    const auto openLakeAt = [&](XY at, int datum, int code) {
        return usable(at) && Surface(original, at, datum) == 2 && source(at) == code;
    };
    const auto deepLakeReach = [&](XY shore, int dir, int datum, int code) {
        const int tangent = (dir + 1) % 4;
        int centerReach = 0;
        while (centerReach < 19 && openLakeAt(advance(shore, dir ^ 2, centerReach + 1), datum, code))
            ++centerReach;
        for (int reach = centerReach - 4; reach >= 12; --reach) {
            bool open = true;
            // Both flanks must have water well behind the new tip. This also
            // excludes a shoreline recess with a long centerline into water.
            for (int offset : {-9, 9}) {
                for (int depth = reach - 11; depth <= reach + 3; ++depth) {
                    const auto at = advance(advance(shore, dir ^ 2, depth), tangent, offset);
                    if (!openLakeAt(at, datum, code)) { open = false; break; }
                }
            }
            if (open) return reach;
        }
        return 0;
    };
    const auto makeContact = [&](PlateauWaterContact& contact, XY wet, int dir, int code,
                                 bool compact, int extraWidth = 0, int deepReach = 0) {
        int firstDry = 1;
        while (Surface(original, advance(wet, dir, firstDry), contact.datum) == 3) ++firstDry;
        if (!dry(advance(wet, dir, firstDry), contact.datum)) return false;
        int dryEnd = firstDry;
        while (dry(advance(wet, dir, dryEnd), contact.datum) && usable(advance(wet, dir, dryEnd))) ++dryEnd;
        if (contact.bendStation >= 0) {
            // Keep the core adjacent to this bank, away from unrelated
            // clear ground beyond the other shoulder of the turn.
            dryEnd = (std::min)(dryEnd, firstDry + 26);
        }

        const bool lake = contact.river < 0;
        const bool elevatedRiver = !lake && contact.datum > original.baseLevel;
        const bool shorten = regionStageAttempt_ != 0;
        int openEnd = 0;
        if (lake) {
            while (true) {
                const auto at = advance(wet, dir ^ 2, openEnd + 1);
                if (!openLakeAt(at, contact.datum, code)) break;
                ++openEnd;
            }
        }
        const int bankLength = static_cast<int>(contact.bankEdges.size());
        // A short rear bank on a raised waterfall shelf needs the same
        // freedom to retile native shore as a long narrow riverbank.
        const bool tightRaisedBack = IsRaisedRearBank(contact, original.baseLevel);
        const bool narrowBank = narrowRiver && !lake && contact.bendStation < 0
            && (bankLength >= LongBankLength + 6 || tightRaisedBack) && IsNarrowBank(contact);
        // A long usable bank must be fitted as a long contact first. The
        // compact retry has its own explicit, shorter acceptance target.
        contact.bankSpan = lake ? 0 : !compact && bankLength >= LongBankLength + 6 ? LongBankLength : MinimumBankLength;
        int growth = lake ? openEnd / 4 : (std::max)(0, bankLength - MinimumBankLength) / 3;
        // A long thin valley needs room along the bank. Its crest and dry
        // return can stay close to the river instead of scaling with length.
        if (narrowBank) growth = (std::min)(growth, 5);
        const int preferred = firstDry + (lake ? 5 : 7) + (compact ? 0 : shorten ? growth / 2 : growth);
        const PlateauCandidate* core = nullptr;
        int bestError = dryEnd;
        for (int depth = firstDry + (elevatedRiver ? 3 : 5); depth < dryEnd; ++depth) {
            const auto at = advance(wet, dir, depth);
            const auto found = qualified.find(at);
            const int error = std::abs(preferred - depth);
            if (found == qualified.end() || found->second->base != contact.datum || error >= bestError) continue;
            core = found->second;
            bestError = error;
        }
        if (!core) return false;
        contact.core = {core->x, core->y};
        contact.intoX = -DX[dir];
        contact.intoY = -DY[dir];

        const int inset = std::abs(wet.first - core->x) + std::abs(wet.second - core->y);
        const int radius = (std::max)(12, (std::min)(13 + growth, dryEnd - inset + 3));
        const int along = (std::max)(radius, bankLength / 2 + 7);
        const bool bend = contact.bendStation >= 0;
        const bool rearBank = !lake && !bend && !narrowBank && contact.intoX + contact.intoY < 0;
        const int shellDepth = compact ? (lake ? 14 : 13) : radius;
        const int shellWidth = compact ? (lake ? 14 + extraWidth / 2 : rearBank ? 10 : 14) : along;
        const int rx = DX[dir] ? shellDepth : shellWidth;
        const int ry = DY[dir] ? shellDepth : shellWidth;
        const auto rank = core->rank;
        const auto shapeSeed = lake ? rank & ~(7u << 6) : rank;
        const auto field = PlateauContour(rx, ry, 1, shapeSeed);
        const auto include = [&](XY xy, bool dryContour) {
            if (!usable(xy)) return false;
            if (elevatedRiver && waterfallShoreRoom.count({xy.first, xy.second, contact.datum})) return false;
            const int surface = Surface(original, xy, contact.datum);
            if (surface == 1) {
                if (dryContour) contact.dryCore.push_back(xy);
            } else if (surface == 2) {
                if (source(xy) != code) return false;
                if (!lake && std::none_of(contact.riverSections.begin(), contact.riverSections.end(),
                    [&](const Contact::RiverSection& section) {
                        const auto edge = StationPoint(section, section.toBank);
                        const int x = xy.first - edge.first, y = xy.second - edge.second;
                        const int dx = SectionX[section.outward], dy = SectionY[section.outward];
                        const int scale = dx * dx + dy * dy;
                        const int normal = -(x * dx + y * dy);
                        return normal >= 0 && normal <= 2 * scale && std::abs(x * dy - y * dx) <= 2 * scale;
                    })) return false;
            } else if (surface == 3) {
                const auto& cell = original.cells.at(xy);
                const auto* frame = FrameAt(original.shapes.at(cell.tile), cell.sub);
                if (rearBank && (!frame || frame->terrain != 14)) return false;
            } else return false;
            contact.outline.push_back(xy);
            return true;
        };
        const int stride = 2 * rx + 3;
        for (int y = -ry; y <= ry; ++y) for (int x = -rx; x <= rx; ++x) {
            if (!field[x + rx + 1 + (y + ry + 1) * stride]) continue;
            const XY at{core->x + x, core->y + y};
            // The lake extension is fitted separately, leaving a wet passage
            // around its tip even when the dry outline is much larger.
            if (compact || Surface(original, at, contact.datum) != 2) include(at, true);
        }
        if (contact.dryCore.size() < (elevatedRiver ? 30 : 48)) return false;

        if (lake) {
            // The mouth of the tongue stays wide enough for both native joints.
            // Size the tongue from the local width of this lake and the
            // ordinary massif behind it. The transaction audits the water
            // left around the whole peninsula, not only its centerline.
            contact.lakeReach = deepReach ? deepReach : compact ? (std::min)(openEnd, 6)
                : (std::min)(2 * radius, openEnd - 4);
            contact.minimumLakeDepth = deepReach ? (std::max)(9, deepReach - 6) : MinimumPeninsulaDepth;
            if (contact.lakeReach < MinimumPeninsulaDepth + 2) return false;
            const int neck = compact ? 5 + extraWidth : (std::max)(7, (std::min)(radius / 2, contact.lakeReach));
            for (int v = -contact.lakeReach; v <= (compact ? 4 : inset); ++v) {
                const auto mid = advance(wet, dir, v);
                const int halfWidth = v < -3 ? (std::max)(5, neck + v / 4) : neck;
                for (int u = -halfWidth; u <= halfWidth; ++u)
                    include(advance(mid, (dir + 1) % 4, u), false);
            }
        } else if (bend || narrowBank) {
            const auto extent = [](XY a, XY b) {
                return (std::max)(std::abs(a.first - b.first), std::abs(a.second - b.second));
            };
            const auto interpolate = [](XY a, XY b, int step, int count) {
                return XY{static_cast<int>(std::lround(a.first + (b.first - a.first) * (double(step) / count))),
                          static_cast<int>(std::lround(a.second + (b.second - a.second) * (double(step) / count)))};
            };
            const auto count = contact.riverSections.size();
            XY previousWet, previousDry;
            std::set<XY> strip;
            for (size_t i = 0; i < count; ++i) {
                const auto& section = contact.riverSections[i];
                const int tip = static_cast<int>((std::min)(i, count - i - 1));
                const int depth = (std::min)(inset, 4 + 2 * tip);
                const auto wetEdge = StationPoint(section, section.toBank - 2);
                const auto dryEdge = StationPoint(section, section.toBank + depth);
                if (!i) { previousWet = wetEdge; previousDry = dryEdge; }
                // Normals at the outside of a turn fan apart. Walk between
                // adjacent sections so their landward ends stay connected.
                const int span = (std::max)({1, extent(previousWet, wetEdge), extent(previousDry, dryEdge)});
                for (int step = 0; step <= span; ++step) {
                    const auto a = interpolate(previousWet, wetEdge, step, span);
                    const auto b = interpolate(previousDry, dryEdge, step, span);
                    const int reach = (std::max)(1, extent(a, b));
                    auto previous = a;
                    strip.insert(a);
                    for (int n = 1; n <= reach; ++n) {
                        const auto at = interpolate(a, b, n, reach);
                        if (at.first != previous.first && at.second != previous.second) {
                            strip.emplace(at.first, previous.second);
                            strip.emplace(previous.first, at.second);
                        }
                        strip.insert(at);
                        previous = at;
                    }
                }
                previousWet = wetEdge;
                previousDry = dryEdge;
            }
            for (const auto& at : strip) include(at, false);
        } else if (compact) {
            // A tight collar is a recovery option when a turn can't carry
            // the wider crest. It still uses the same dry plateau candidate.
            for (int u = -5; u <= 5; ++u) for (int v = -1; v <= 4; ++v)
                include(advance(advance(wet, dir, v), (dir + 1) % 4, u), false);
        } else {
            const size_t count = contact.bankEdges.size();
            for (size_t i = 0; i < count; ++i) {
                // Follow real cross-sections at the waterline and widen
                // towards the dry contour, with room for the two end joints.
                const int tip = static_cast<int>((std::min)(i, count - i - 1));
                const int runInland = (std::min)(inset, 4 + tip * 2);
                for (int depth = -2; depth <= runInland; ++depth)
                    include(advance(contact.bankEdges[i], dir, depth), false);
            }
        }
        return true;
    };

    struct Candidate {
        std::array<PlateauWaterContact, 2> banks;
        std::array<XY, 2> edges;
        std::array<int, 2> dirs;
        int code = -1, length = 0, frontage = 0, deepReach = 0;
        bool aboveFall = false, extendedBend = false;
        unsigned rank = 0;
    };
    std::vector<Candidate> valleys, tributaryBanks, lakes;
    std::vector<const std::vector<XY>*> courses;
    for (const auto& course : riverCourses_) courses.push_back(&course.stations);
    if (allowBentBanks && regionStageAttempt_ == 0)
        for (const auto& course : tributaryCourses_) courses.push_back(&course);
    std::set<int> riverSources;
    for (size_t river = 0; river < courses.size(); ++river) {
        const auto& path = *courses[river];
        const bool tributary = river >= riverCourses_.size();
        for (const auto& at : path) {
            const int code = source(at);
            if (code > 0 && code != seaWaterCode_) riverSources.insert(code);
        }
        if (path.size() < MinimumBankLength) continue;
        DiagLog("PLATEAU-RIVER #%zu stations=%zu begin=%d,%d end=%d,%d", river, path.size(),
            path.front().first, path.front().second, path.back().first, path.back().second);
        struct Section {
            XY center{};
            int datum = -1;
            int outward = 0;
            std::array<XY, 2> edges;
            std::array<size_t, 2> owners;
        };
        const auto traceSurface = [&](XY center, int dir, int limit, bool includeBeach) {
            Section section;
            section.outward = dir;
            const auto cell = original.cells.find(center);
            if (cell == original.cells.end() || !usable(center)) return section;
            const int datum = cell->second.level;
            const auto onSurface = includeBeach ? RiverBedAt : WetAt;
            if (!onSurface(original, center, datum) && includeBeach) {
                for (int offset : {-1, 1, -2, 2}) {
                    const XY at{center.first + offset * SectionX[dir], center.second + offset * SectionY[dir]};
                    if (onSurface(original, at, datum)) { center = at; break; }
                }
            }
            section.center = center;
            for (int bank = 0; bank < 2; ++bank) {
                const int outward = dir ^ (bank ? 2 : 0);
                bool found = false;
                for (int width = 0; width <= limit; ++width) {
                    const XY at{center.first + width * SectionX[outward], center.second + width * SectionY[outward]};
                    if (!onSurface(original, at, datum)) break;
                    const auto shore = shoreOwner.find(at);
                    if (shore == shoreOwner.end()) continue;
                    section.edges[bank] = at;
                    section.owners[bank] = shore->second;
                    found = true;
                    // A headwater pinch can start inside a shore tile.
                    // Continue to the outer shoreline owner on each side.
                    if (!includeBeach) break;
                }
                if (!found) return section;
            }
            const bool clearOfMouth = datum <= original.baseLevel
                || std::none_of(section.edges.begin(), section.edges.end(), [&](XY at) {
                    return waterfallShoreRoom.count({at.first, at.second, datum}) != 0;
                });
            if (clearOfMouth && section.owners[0] != section.owners[1]) section.datum = datum;
            return section;
        };
        const auto trace = [&](XY center, int dir, int limit) {
            const auto wet = traceSurface(center, dir, limit, false);
            if (wet.datum >= 0 || !narrowRiver || tributary) return wet;
            return traceSurface(center, dir, limit, true);
        };
        std::array<std::vector<Section>, 2> sections;
        std::vector<Section> localSections;
        std::vector<int> headings;
        const bool traceBends = !tributary && allowBentBanks && regionStageAttempt_ == 0 && path.size() >= LongBankLength;
        for (size_t station = 0; station < path.size(); ++station) {
            for (int dir = 0; dir < 2; ++dir)
                sections[dir].push_back(trace(path[station], dir, size_.workSide));
            if (!traceBends) continue;
            constexpr size_t look = 3;
            const auto a = path[station > look ? station - look : 0];
            const auto b = path[(std::min)(station + look, path.size() - 1)];
            const int dx = b.first - a.first, dy = b.second - a.second;
            const int heading = std::abs(dx) >= std::abs(dy) ? (dx >= 0 ? 1 : 3) : (dy >= 0 ? 2 : 0);
            headings.push_back(heading);
            // A perpendicular cardinal scan at a right-angle turn can see
            // the source cap instead of the adjacent bank. Follow a diagonal
            // section while both components of the local tangent matter.
            int left = (heading + 3) % 4;
            if (2 * (std::min)(std::abs(dx), std::abs(dy)) >= (std::max)(std::abs(dx), std::abs(dy))
                && dx && dy)
                left = dx > 0 ? (dy > 0 ? 4 : 7) : (dy > 0 ? 5 : 6);
            localSections.push_back(trace(path[station], left, 14));
        }
        const auto addCandidate = [&](size_t i, size_t begin, size_t end, int axis, int directionSign,
                                      int length, int turn, int minimumExtendedSpan = 0) {
            Candidate candidate;
            candidate.code = source(path[i]);
            const auto sectionAt = [&](size_t j) -> const Section& {
                return turn < 0 ? sections[axis][j] : localSections[j];
            };
            const auto& anchor = sectionAt(i);
            const int datum = anchor.datum;
            if (candidate.code <= 0) candidate.code = source(anchor.center);
            std::set<XY> channelArea;
            for (size_t j = begin; j <= end; ++j) {
                const auto& section = sectionAt(j);
                const auto& edges = section.edges;
                const int extent = (std::max)(std::abs(edges[0].first - edges[1].first),
                                              std::abs(edges[0].second - edges[1].second));
                const int nx = -SectionX[section.outward], ny = -SectionY[section.outward];
                for (int k = 0; k <= extent; ++k) {
                    const XY at{edges[0].first + nx * k, edges[0].second + ny * k};
                    channelArea.insert(at);
                    if (!nx || !ny || k == extent) continue;
                    for (const XY step : {XY{at.first + nx, at.second}, XY{at.first, at.second + ny}})
                        if (RiverBedAt(original, step, datum)) channelArea.insert(step);
                }
            }
            bool fit = false;
            int lateralDrift = 0;
            const int heading = axis == 0 ? (directionSign > 0 ? 1 : 3) : (directionSign > 0 ? 2 : 0);
            for (int bank = 0; bank < 2; ++bank) {
                auto& plan = candidate.banks[bank];
                const int anchorOut = anchor.outward ^ (bank ? 2 : 0);
                const auto& shore = audit.pieces[anchor.owners[bank]];
                plan.datum = datum;
                plan.river = static_cast<int>(river);
                plan.station = static_cast<int>(i);
                plan.bank = turn >= 0 ? bank : anchorOut == (heading + 3) % 4 ? 0 : 1;
                plan.bendStation = turn;
                plan.shore = {shore.x, shore.y};
                plan.channelArea = channelArea;
                candidate.dirs[bank] = anchorOut;
                plan.intoX = -DX[anchorOut];
                plan.intoY = -DY[anchorOut];
                for (size_t j = begin; j <= end; ++j) {
                    const auto& section = sectionAt(j);
                    const int outward = section.outward ^ (bank ? 2 : 0);
                    const auto distance = [&](XY edge) {
                        return (std::max)(std::abs(section.center.first - edge.first), std::abs(section.center.second - edge.second));
                    };
                    const auto edge = section.edges[bank];
                    plan.riverSections.push_back({static_cast<int>(j), section.center, outward, distance(edge),
                                                  distance(section.edges[bank ^ 1])});
                    const bool advances = j == begin || j == i || (axis ? path[j].second != path[j - 1].second
                                                                         : path[j].first != path[j - 1].first);
                    if (turn < 0 && !advances) continue;
                    if (!plan.bankEdges.empty() && turn < 0) {
                        const auto old = plan.bankEdges.back();
                        lateralDrift += std::abs(axis ? edge.first - old.first : edge.second - old.second);
                    }
                    plan.bankEdges.push_back(edge);
                }
                candidate.edges[bank] = anchor.edges[bank];
                if (!tributary) {
                    if (makeContact(plan, candidate.edges[bank], anchorOut, candidate.code, false)) {
                        fit = true;
                        plan.bankSpan = (std::max)(plan.bankSpan, minimumExtendedSpan);
                    }
                    else { plan.dryCore.clear(); plan.outline.clear(); }
                }
            }
            if (!fit && !tributary) return;
            candidate.extendedBend = minimumExtendedSpan != 0;
            if (candidate.extendedBend && (candidate.banks[0].dryCore.empty() || candidate.banks[1].dryCore.empty()))
                return;
            int centerDrift = 0;
            if (narrowRiver && !tributary && turn < 0 && IsNarrowBank(candidate.banks[0])) {
                for (size_t j = begin + 1; j <= end; ++j)
                    centerDrift += axis ? std::abs(path[j].first - path[j - 1].first)
                                        : std::abs(path[j].second - path[j - 1].second);
            }
            candidate.length = 32 * length - 3 * lateralDrift - 18 * centerDrift;
            candidate.rank = CoordHash(path[i].first, path[i].second, seed);
            candidate.aboveFall = waterfallHeadwaters.count(path[i]) != 0;
            (tributary ? tributaryBanks : valleys).push_back(std::move(candidate));
        };

        for (size_t i = 3; i + 3 < path.size(); i += 3) {
            // Use a local tangent to pick the cross-section axis. The length
            // comes from the contiguous, same-datum sections themselves.
            const size_t look = MinimumBankLength / 2 + 2;
            const auto& before = path[i > look ? i - look : 0];
            const auto& after = path[(std::min)(i + look, path.size() - 1)];
            const int dx = after.first - before.first, dy = after.second - before.second;
            const int dir = std::abs(dx) >= std::abs(dy) ? 0 : 1;
            const auto along = [dir](XY at) { return dir == 0 ? at.first : at.second; };
            const int sign = along(after) >= along(before) ? 1 : -1;
            const auto& course = sections[dir];
            const int datum = course[i].datum;
            if (datum < 0) continue;
            const auto across = [dir](XY at) { return dir == 0 ? at.second : at.first; };
            const int width = std::abs(across(course[i].edges[0]) - across(course[i].edges[1]));
            const int drift = (std::max)(8, width);
            const bool tightReach = narrowRiver && !tributary && width + 1 <= NarrowRiverBedWidth;
            const auto inRun = [&](size_t j) {
                if (course[j].datum != datum) return false;
                if (tightReach)
                    return std::abs(across(course[j].center) - across(course[i].center)) <= 3
                        && std::abs(along(path[j]) - along(path[i])) <= 24;
                // A major turn ends this projection of the river. Otherwise
                // a long bend can masquerade as many usable paired banks.
                return std::abs(across(course[j].edges[0]) - across(course[i].edges[0])) <= drift
                    && std::abs(across(course[j].edges[1]) - across(course[i].edges[1])) <= drift;
            };
            const auto follows = [&](size_t a, size_t b) {
                const int step = sign * (along(path[b]) - along(path[a]));
                return inRun(a) && inRun(b) && step >= 0 && step <= 1;
            };
            size_t begin = i, end = i;
            while (begin > 0 && follows(begin - 1, begin)) --begin;
            while (end + 1 < path.size() && follows(end, end + 1)) ++end;
            if (narrowRiver && !tributary && !tightReach) {
                const auto thin = std::count_if(course.begin() + begin, course.begin() + end + 1, [&](const Section& section) {
                    return std::abs(across(section.edges[0]) - across(section.edges[1])) + 1 <= NarrowRiverBedWidth;
                });
                if (2 * thin >= static_cast<int>(end - begin + 1)) {
                    // An unusually wide pool at the anchor must not make
                    // the fitter consume the entire narrow river and its caps.
                    while (begin < i && std::abs(along(path[begin]) - along(path[i])) > 24) ++begin;
                    while (end > i && std::abs(along(path[end]) - along(path[i])) > 24) --end;
                }
            }
            if (regionStageAttempt_) {
                begin = (begin + i) / 2;
                end = (end + i + 1) / 2;
            }
            int length = std::abs(along(path[end]) - along(path[begin])) + 1;
            if (length < MinimumBankLength && i >= look && i + look < path.size()) {
                // A bend may have short perpendicular projections but still
                // leave a legal shoreline run on one side of the channel.
                begin = i - look;
                end = i + look;
                if (std::any_of(course.begin() + begin, course.begin() + end + 1,
                    [datum](const Section& section) { return section.datum != datum; })) continue;
                length = std::abs(along(path[end]) - along(path[begin])) + 1;
            }
            if (length < MinimumBankLength || end - begin + 1 > static_cast<size_t>(length * 2)) continue;

            addCandidate(i, begin, end, dir, sign, length, -1);
        }

        // Offer a turn only where stable directions on both sides of it
        // have a same-water-level cross-section and actual banks.
        if (!traceBends) continue;
        constexpr int bendLeg = 24;
        // Scale the extra reach with the map so the smaller boards keep
        // room for dry approaches and relief at both ends of the bank.
        const size_t extendedLeg = (std::max)(bendLeg, (std::min)(40, (std::min)(size_.mapWidth, size_.mapHeight) / 4));
        const auto suitable = [&](size_t station, int heading, int datum, int code) {
            return headings[station] == heading && localSections[station].datum == datum
                && source(path[station]) == code;
        };
        size_t bestTurn = 0, bestStart = 0, bestEnd = 0;
        for (size_t i = 5; i + 5 < path.size(); ++i) {
            const int approach = headings[i - 1], departure = headings[i];
            if (approach % 2 == departure % 2) continue;
            const int datum = localSections[i].datum;
            const int code = source(path[i]);
            if (datum < 0 || code <= 0 || code == seaWaterCode_) continue;
            size_t begin = i, end = i;
            while (begin > 0 && i - begin < bendLeg && suitable(begin - 1, approach, datum, code)) --begin;
            while (end + 1 < path.size() && end - i < bendLeg && suitable(end + 1, departure, datum, code)) ++end;
            if (i - begin < 4 || end - i < 4 || end - begin <= bestEnd - bestStart) continue;
            bestTurn = i; bestStart = begin; bestEnd = end;
        }
        if (bestTurn && bestEnd - bestStart + 1 >= LongBankLength) {
            // Pick a cardinal section on the exit leg. Its highland can
            // extend toward the turn from outside the convergence of the two
            // shore fragments at the apex.
            size_t anchor = bestTurn + (bestEnd - bestTurn) / 2;
            while (anchor < bestEnd && localSections[anchor].outward >= 4) ++anchor;
            if (localSections[anchor].outward < 4) {
                const int length = static_cast<int>(bestEnd - bestStart + 1);
                DiagLog("PLATEAU-RIVER bend river=%zu station=%zu anchor=%zu reach=%zu..%zu",
                        river, bestTurn, anchor, bestStart, bestEnd);
                addCandidate(anchor, bestStart, bestEnd, 0, 1, length, static_cast<int>(bestTurn));
                // Keep following either leg as long as its measured sections
                // stay on this bank and water plane. Offer the wider contact
                // only when enough new shore remains to justify another fit.
                const int datum = localSections[bestTurn].datum;
                const int code = source(path[bestTurn]);
                size_t begin = bestStart, end = bestEnd;
                while (begin > 0 && bestTurn - begin < extendedLeg
                    && suitable(begin - 1, headings[bestTurn - 1], datum, code)) --begin;
                while (end + 1 < path.size() && end - bestTurn < extendedLeg
                    && suitable(end + 1, headings[bestTurn], datum, code)) ++end;
                const int extended = static_cast<int>(end - begin + 1);
                if (extended >= length + MinimumBankLength)
                    addCandidate(anchor, begin, end, 0, 1, extended, static_cast<int>(bestTurn), length + 1);
            }
        }
    }
    for (const auto& p : audit.pieces) {
        const auto& shape = original.shapes.at(p.tile);
        if (shape.kind != Kind::Shore || !p.complete) continue;
        for (const auto& f : shape.frames) {
            if (f.terrain != 9 && f.terrain != 10) continue;
            const XY edge{p.x + f.x, p.y + f.y};
            for (int dir = 0; dir < 4; ++dir) {
                const auto water = advance(edge, dir ^ 2, 3);
                // Read provenance from actual water: a moved shore's wet
                // frame can occupy an old dry cell with no generation mark.
                const int code = source(water);
                // Broad rivers can extend well past a geometric radius
                // around the course. Use the deposited water body's identity.
                const bool sea = code == seaWaterCode_;
                if (code <= 0 || (sea ? !highWater : riverSources.count(code) != 0)) continue;
                if (Surface(original, water, p.datum) != 2 || source(water) != code
                    || Surface(original, advance(water, dir ^ 2, 2), p.datum) != 2) continue;
                Candidate c;
                auto& plan = c.banks[0];
                plan.shore = {p.x, p.y};
                plan.datum = p.datum;
                plan.lakeSeed = water;
                c.edges[0] = edge;
                c.dirs[0] = dir;
                c.code = code;
                if (!makeContact(plan, edge, dir, code, false)) continue;
                if (highWater && !mainland.count(plan.core)) continue;
                c.deepReach = deepLakeReach(edge, dir, p.datum, code);
                c.length = plan.lakeReach * 4 + (DX[dir] + DY[dir] < 0 ? 2 : 1);
                c.frontage = 1;
                for (int along : {(dir + 1) % 4, (dir + 3) % 4}) {
                    auto bank = edge;
                    for (int distance = 1; distance <= 16; ++distance) {
                        bank = advance(bank, along, 1);
                        const auto followsShore = [&](XY at) {
                            return shoreOwner.count(at)
                                && openLakeAt(advance(at, dir ^ 2, 3), plan.datum, code);
                        };
                        if (!followsShore(bank)) {
                            if (followsShore(advance(bank, dir, 1))) bank = advance(bank, dir, 1);
                            else if (followsShore(advance(bank, dir ^ 2, 1))) bank = advance(bank, dir ^ 2, 1);
                            else break;
                        }
                        ++c.frontage;
                    }
                }
                c.rank = CoordHash(p.x + dir, p.y, seed);
                lakes.push_back(std::move(c));
                break;
            }
        }
    }
    const auto paired = [](const Candidate& candidate) {
        return !candidate.banks[0].dryCore.empty() && !candidate.banks[1].dryCore.empty();
    };
    const auto rank = [&](const Candidate& a, const Candidate& b) {
        const bool pairedTurnA = paired(a) && a.banks[0].bendStation >= 0;
        const bool pairedTurnB = paired(b) && b.banks[0].bendStation >= 0;
        if (a.aboveFall != b.aboveFall) return a.aboveFall;
        // A straight projection can contain more stations even when it cuts
        // across the turn. Give the eligible same-bend pair a chance first.
        if (pairedTurnA != pairedTurnB) return pairedTurnA;
        if (quota >= 2 && paired(a) != paired(b)) return paired(a);
        if (a.length != b.length) return a.length > b.length;
        return a.rank < b.rank;
    };
    std::stable_sort(valleys.begin(), valleys.end(), rank);
    std::stable_sort(lakes.begin(), lakes.end(), [&](const Candidate& a, const Candidate& b) {
        if (highWater && (a.frontage >= LongBankLength) != (b.frontage >= LongBankLength))
            return a.frontage >= LongBankLength;
        if (highWater) {
            const bool frontA = a.banks[0].intoX + a.banks[0].intoY > 0;
            const bool frontB = b.banks[0].intoX + b.banks[0].intoY > 0;
            if (frontA != frontB) return frontA;
        }
        if (a.deepReach != b.deepReach) return a.deepReach > b.deepReach;
        if (highWater && a.frontage != b.frontage) return a.frontage > b.frontage;
        return rank(a, b);
    });
    const auto seaCandidates = std::count_if(lakes.begin(), lakes.end(), [&](const Candidate& c) {
        return c.code == seaWaterCode_;
    });
    const auto upperValleys = std::count_if(valleys.begin(), valleys.end(), [](const Candidate& candidate) {
        return candidate.aboveFall && !candidate.banks[0].dryCore.empty() && !candidate.banks[1].dryCore.empty();
    });
    planner.Mark("enumerate-and-rank-sites");
    DiagLog("PLATEAU-CONTACT candidates valley=%zu lake=%zu mainland=%zu above-fall-pairs=%zu", valleys.size(),
        lakes.size() - seaCandidates, static_cast<size_t>(seaCandidates), static_cast<size_t>(upperValleys));
    int built = 0;
    int fitAttempts = 0;
    const auto fit = [&](PlateauWaterContact& plan) {
        if (plan.dryCore.empty()) return false;
        MapGenTiming::Steps timing("water-contact-fits", ++fitAttempts);
        DiagLog("PLATEAU-CONTACT proposal river=%d station=%d bank=%d z=%d core=%d,%d shore=%d,%d dry=%zu planned=%zu",
            plan.river, plan.station, plan.bank, plan.datum, plan.core.first, plan.core.second,
            plan.shore.first, plan.shore.second, plan.dryCore.size(), plan.outline.size());
        const auto first = plan.riverSections.empty() ? plan.lakeSeed : plan.riverSections.front().center;
        const auto last = plan.riverSections.empty() ? plan.lakeSeed : plan.riverSections.back().center;
        DiagLog("PLATEAU-CONTACT reach lake=%d stations=%zu edges=%zu bank-run=%d,%d..%d,%d",
            plan.lakeReach, plan.riverSections.size(), plan.bankEdges.size(),
            first.first, first.second, last.first, last.second);
        const auto started = GetTickCount64();
        const bool fitted = BuildCoastalCliffs(1, -1, -1, 0, nullptr, nullptr, &plan) != 0;
        timing.Mark(fitted ? "accepted" : "rejected");
        DiagLog("PLATEAU-CONTACT fit river=%d station=%d bank=%d edited=%zu ms=%llu",
            plan.river, plan.station, plan.bank, plan.edits.size(), GetTickCount64() - started);
        return fitted;
    };
    const auto accept = [&](PlateauWaterContact plan) {
        DiagLog("PLATEAU-CONTACT accepted river=%d station=%d bank=%d shore=%d,%d",
            plan.river, plan.station, plan.bank, plan.shore.first, plan.shore.second);
        plateauWaterContacts_.push_back(std::move(plan));
        ++built;
        return true;
    };
    const auto place = [&](PlateauWaterContact plan) {
        return fit(plan) && accept(std::move(plan));
    };
    // Several pairing fallbacks revisit the same bank after dropping an
    // incompatible opposite bank. An isolated fit has the same original
    // shore and height field each time. Fits beside a retained bank still
    // need to run against that bank's actual edits.
    std::map<const Contact*, std::map<std::pair<int, int>, Contact>> isolatedFits;
    const auto placeBank = [&](const Contact& bank, std::pair<int, int> footprint, const auto& solve) {
        if (!plateauWaterContacts_.empty()) {
            auto plan = solve();
            return !plan.edits.empty() && accept(std::move(plan));
        }
        auto& fits = isolatedFits[&bank];
        auto found = fits.find(footprint);
        if (found == fits.end()) found = fits.emplace(footprint, solve()).first;
        else DiagLog("PLATEAU-CONTACT reused isolated fit river=%d station=%d bank=%d width=%d reach=%d fitted=%d",
            bank.river, bank.station, bank.bank, footprint.first, footprint.second, !found->second.edits.empty());
        return !found->second.edits.empty() && accept(found->second);
    };
    const auto placeFullBank = [&](const Contact& bank) {
        return placeBank(bank, {-1, 0}, [&]() -> Contact {
            auto plan = bank;
            if (!fit(plan)) return {};
            return plan;
        });
    };
    // The dry land between a trunk and a tributary can touch two separate
    // reaches. Plan one closed contour there, using the water on each reach
    // to qualify its own wet run.
    const auto placeAroundFork = [&] {
        struct Wrap {
            const Contact* trunk;
            const Contact* branch;
            XY core;
            int score;
        };
        std::vector<Wrap> choices;
        for (const auto& trunk : valleys) for (const auto& branch : tributaryBanks) {
            if (trunk.code != branch.code || trunk.code <= 0) continue;
            for (int a = 0; a < 2; ++a) for (int b = 0; b < 2; ++b) {
                const auto& first = trunk.banks[a];
                const auto& second = branch.banks[b];
                if (first.bendStation >= 0 || first.datum != second.datum) continue;
                if (first.intoX * second.intoX + first.intoY * second.intoY > 0) continue;
                const XY p = trunk.edges[a], q = branch.edges[b];
                const int dx = q.first - p.first, dy = q.second - p.second;
                const int gap = std::abs(dx) + std::abs(dy);
                if (gap < 15 || gap > 32 || dx * first.intoX + dy * first.intoY > -10
                    || dx * second.intoX + dy * second.intoY < 10) continue;
                const XY mid{(p.first + q.first) / 2, (p.second + q.second) / 2};
                const auto core = qualified.find(mid);
                if (core == qualified.end() || core->second->base != first.datum) continue;
                // A dry cross-section between both edges identifies the
                // same land wedge even when the bank headings differ.
                const int steps = (std::max)(std::abs(dx), std::abs(dy));
                bool crossesLand = true;
                for (int step = 3; step < steps - 3 && crossesLand; ++step) {
                    const XY at{p.first + dx * step / steps, p.second + dy * step / steps};
                    crossesLand = dry(at, first.datum);
                }
                if (!crossesLand) continue;
                const int score = std::abs(gap - 21) * 3
                    + std::abs(first.intoX ? dy : dx) + std::abs(second.intoX ? dy : dx);
                choices.push_back({&first, &second, mid, score});
            }
        }
        std::stable_sort(choices.begin(), choices.end(), [](const Wrap& a, const Wrap& b) { return a.score < b.score; });
        std::vector<XY> tried;
        for (const auto& choice : choices) {
            if (tried.size() >= 2) break;
            const XY core = choice.core;
            if (std::any_of(tried.begin(), tried.end(), [&](XY at) {
                return std::abs(core.first - at.first) + std::abs(core.second - at.second) < 7;
            })) continue;
            auto plan = *choice.trunk;
            plan.core = core;
            plan.bankSpan = MinimumBankLength;
            plan.dryCore.clear();
            plan.outline.clear();
            std::set<XY> outline;
            constexpr int radius = 15;
            const auto field = PlateauContour(radius, radius, 1, qualified.at(core)->rank);
            for (int dy = -radius; dy <= radius; ++dy) for (int dx = -radius; dx <= radius; ++dx) {
                if (!field[dx + radius + 1 + (2 * radius + 3) * (dy + radius + 1)]) continue;
                const XY at{core.first + dx, core.second + dy};
                if (usable(at) && dry(at, plan.datum)) {
                    outline.insert(at);
                    plan.dryCore.push_back(at);
                }
            }
            const auto follow = [&](const Contact& bank) {
                std::vector<Contact::RiverSection> sections;
                for (const auto& section : bank.riverSections) {
                    const auto edge = StationPoint(section, section.toBank);
                    const int dx = core.first - edge.first, dy = core.second - edge.second;
                    const int sx = SectionX[section.outward], sy = SectionY[section.outward];
                    const int inland = dx * sx + dy * sy;
                    if (inland < 5 || inland > 18 || std::abs(dx * sy - dy * sx) > 11) continue;
                    sections.push_back(section);
                    const int depth = (std::min)(inland, 5 + 11 - std::abs(dx * sy - dy * sx));
                    for (int step = 0; step <= depth; ++step) {
                        const auto at = StationPoint(section, section.toBank + step);
                        const int surface = Surface(original, at, plan.datum);
                        if (!usable(at) || !surface || (step && WetAt(original, at, plan.datum))) break;
                        outline.insert(at);
                    }
                }
                return sections;
            };
            plan.riverSections = follow(*choice.trunk);
            auto second = follow(*choice.branch);
            if (plan.riverSections.size() < 12 || second.size() < 12) continue;
            tried.push_back(core);
            plan.additionalBanks.push_back({std::move(second), choice.branch->channelArea});
            plan.outline.assign(outline.begin(), outline.end());
            plan.bankEdges.clear();
            for (const auto& section : plan.riverSections)
                plan.bankEdges.push_back(StationPoint(section, section.toBank));
            DiagLog("PLATEAU-CONTACT river-wrap proposed core=%d,%d shores=%d,%d and %d,%d sections=%zu+%zu",
                core.first, core.second, plan.shore.first, plan.shore.second, choice.branch->shore.first,
                choice.branch->shore.second, plan.riverSections.size(), plan.additionalBanks.front().sections.size());
            if (place(std::move(plan))) return true;
        }
        return false;
    };
    const auto fitCompact = [&](const Candidate& candidate, int bank, int extraWidth, int deepReach)
        -> Contact {
        auto plan = candidate.banks[bank];
        if (plan.bendStation >= 0) return {};
        if (plan.river >= 0) {
            // Search the exact joints near the station if the whole reach
            // had no pair of compatible termini. This is a fallback search
            // window, not a limit on the normal reach or the fitted contour.
            const auto& path = riverCourses_[plan.river].stations;
            const int look = MinimumBankLength / 2 + 2;
            const int first = (std::max)(0, plan.station - look);
            const int last = (std::min)(static_cast<int>(path.size()) - 1, plan.station + look);
            const auto axis = [&](XY at) { return candidate.dirs[bank] == 1 || candidate.dirs[bank] == 3 ? at.second : at.first; };
            const auto lo = (std::min)(axis(path[first]), axis(path[last]));
            const auto hi = (std::max)(axis(path[first]), axis(path[last]));
            plan.riverSections.erase(std::remove_if(plan.riverSections.begin(), plan.riverSections.end(),
                [&](const Contact::RiverSection& section) {
                    return axis(section.center) < lo || axis(section.center) > hi;
                }), plan.riverSections.end());
            for (auto it = plan.channelArea.begin(); it != plan.channelArea.end(); ) {
                if (axis(*it) < lo || axis(*it) > hi) it = plan.channelArea.erase(it);
                else ++it;
            }
            plan.bankEdges.erase(std::remove_if(plan.bankEdges.begin(), plan.bankEdges.end(), [&](XY at) {
                return axis(at) < lo || axis(at) > hi;
            }), plan.bankEdges.end());
            if (plan.riverSections.size() < MinimumBankLength || plan.bankEdges.size() < MinimumBankLength) return {};
        }
        plan.dryCore.clear();
        plan.outline.clear();
        if (!makeContact(plan, candidate.edges[bank], candidate.dirs[bank], candidate.code, true, extraWidth, deepReach)) return {};
        if (!fit(plan)) return {};
        if (!plan.waterwardArc.empty()) {
            // Refitting the larger dry contour must keep the already closed
            // reach, including both native joints and their low datum.
            auto inland = plan;
            inland.edits.clear();
            const auto edge = candidate.edges[bank];
            const int depth = std::abs(plan.core.first - edge.first) + std::abs(plan.core.second - edge.second);
            std::set<XY> added(plan.dryCore.begin(), plan.dryCore.end());
            for (const auto at : candidate.banks[bank].dryCore) {
                const int setback = (edge.first - at.first) * plan.intoX + (edge.second - at.second) * plan.intoY;
                if (setback < depth || added.count(at)) continue;
                // Leave the validated collar in charge of both wet joints.
                // Only the ordinary dry return may grow on this retry.
                bool clear = true;
                for (int y = -4; y <= 4 && clear; ++y) for (int x = -4; x <= 4; ++x)
                    if (!dry({at.first + x, at.second + y}, plan.datum)) { clear = false; break; }
                if (!clear) continue;
                added.insert(at);
                inland.dryCore.push_back(at);
                inland.outline.push_back(at);
            }
            const auto floorArea = [&](const PlateauWaterContact& contact) {
                return std::count_if(contact.edits.begin(), contact.edits.end(), [&](const auto& edit) {
                    return edit.result.tile == clearTileIndex_ && edit.result.level == contact.datum + 4;
                });
            };
            if (inland.dryCore.size() > plan.dryCore.size() && fit(inland) && floorArea(inland) > floorArea(plan))
                return inland;
        }
        return plan;
    };
    const auto compact = [&](const Candidate& candidate, int bank, int extraWidth = 0, int deepReach = 0) {
        return placeBank(candidate.banks[bank], {extraWidth, deepReach}, [&] {
            return fitCompact(candidate, bank, extraWidth, deepReach);
        });
    };
    std::vector<PlateauWaterContact> singleBank;
    std::vector<size_t> finalists;
    for (size_t i = 0; i < valleys.size() && finalists.size() < 3; ++i) {
        const auto& bank = valleys[i].banks[0];
        // Leave one chance for an ordinary reach if the higher shelf has
        // no pair of compatible native termini.
        if (finalists.size() == 2 && valleys[i].aboveFall
            && valleys[finalists.front()].aboveFall) continue;
        // Neighbouring centers with the same banks share most of their
        // native joints. Give the shortlist distinct reaches before trying
        // a different footprint on a bank that has already been selected.
        if ((highWater || bank.bankSpan >= LongBankLength) && std::any_of(finalists.begin(), finalists.end(), [&](size_t index) {
            const auto& other = valleys[index].banks[0];
            return valleys[index].extendedBend == valleys[i].extendedBend
                && bank.river == other.river && bank.datum == other.datum && bank.bendStation == other.bendStation
                && bank.intoX == other.intoX && bank.intoY == other.intoY
                && (highWater || other.bankSpan >= LongBankLength)
                && std::abs(bank.station - other.station) < MinimumBankLength;
        })) continue;
        finalists.push_back(i);
    }
    const bool wrappedFork = upperValleys == 0 && placeAroundFork();
    if (wrappedFork && built < quota) {
        // The fork consumes one plateau slot. Keep fitting the other side of
        // the trunk against the accepted terrain and its retained channel.
        const auto& wrap = plateauWaterContacts_.front();
        const Candidate* across = nullptr;
        int side = 0, nearest = MinimumBankLength + 1;
        for (const auto& candidate : valleys) for (int bank = 0; bank < 2; ++bank) {
            const auto& other = candidate.banks[bank];
            if (!OpposingBanks(wrap, other) || other.bendStation >= 0
                || (wrap.intoX != 0) != (other.intoX != 0)) continue;
            const int distance = std::abs(wrap.station - other.station);
            if (distance >= nearest) continue;
            across = &candidate;
            side = bank;
            nearest = distance;
        }
        if (across && !placeFullBank(across->banks[side])) compact(*across, side);
    }
    planner.Mark("fit-fork");
    if (!wrappedFork) for (size_t i : finalists) {
        const auto& banks = valleys[i].banks;
        const bool turn = banks[0].bendStation >= 0;
        const bool narrowPair = narrowRiver && !turn && quota >= 2
            && banks[0].bankSpan >= LongBankLength && banks[1].bankSpan >= LongBankLength
            && IsNarrowBank(banks[0]);
        int front = turn ? (banks[0].dryCore.size() >= banks[1].dryCore.size() ? 0 : 1)
            : (banks[0].intoX + banks[0].intoY > 0 ? 0 : 1);
        // The shared back has fewer sets of native end joints. Let the
        // more flexible front bank fit against the one that actually closes.
        if (narrowPair) front ^= 1;
        const auto compactFirst = [&](int bank) {
            // A short reach already ends in nearby shoreline.
            // Close that collar before widening the landward return. The
            // larger contour can reuse its native joints via fitCompact.
            return !turn && banks[bank].bankSpan < LongBankLength;
        };
        bool compactFront = compactFirst(front) && compact(valleys[i], front);
        bool fullFront = !compactFront && placeFullBank(banks[front]);
        if (!fullFront && (turn || narrowPair)) {
            front ^= 1;
            fullFront = placeFullBank(banks[front]);
        }
        if (!fullFront && !compactFront && (compactFirst(front) || !compact(valleys[i], front))) continue;
        const int back = front ^ 1;
        const auto fitBack = [&] {
            if (compactFirst(back)) return compact(valleys[i], back) || placeFullBank(banks[back]);
            return placeFullBank(banks[back]) || compact(valleys[i], back);
        };
        if (quota >= 2 && !fitBack()) {
            for (size_t j : finalists) {
                if (j == i) continue;
                const auto& otherBanks = valleys[j].banks;
                const auto opposite = std::find_if(otherBanks.begin(), otherBanks.end(), [&](const Contact& other) {
                    return OpposingBanks(banks[front], other)
                        && other.bendStation == banks[front].bendStation
                        && std::abs(other.station - banks[front].station) <= MinimumBankLength;
                });
                if (opposite != otherBanks.end() && placeFullBank(*opposite)) break;
            }
        }
        const int span = plateauWaterContacts_.front().bankSpan;
        if (built == 2 || (quota == 1 && span >= LongBankLength)) break;
        if (!highWater && turn && fullFront && span >= LongBankLength
            && std::none_of(finalists.begin(), finalists.end(), [&](size_t other) {
                return other > i && paired(valleys[other]);
            })) {
            DiagLog("PLATEAU-CONTACT retained single bend river=%d turn=%d length=%d",
                    banks[front].river, banks[front].bendStation, span);
            break;
        }
        if (singleBank.empty() || span > singleBank.front().bankSpan)
            singleBank = std::move(plateauWaterContacts_);
        plateauWaterContacts_.clear();
        built = 0;
        if (quota >= 2 && fullFront && span < LongBankLength) {
            if (compact(valleys[i], front) && compact(valleys[i], front ^ 1)) break;
            plateauWaterContacts_.clear();
            built = 0;
        }
    }
    if (!built && upperValleys > 0) placeAroundFork();
    if (!built && !singleBank.empty()) {
        plateauWaterContacts_ = std::move(singleBank);
        built = 1;
    }
    planner.Mark("fit-valley-pairs");
    const auto rearBank = [](const Candidate& candidate) {
        return candidate.banks[0].intoX + candidate.banks[0].intoY < 0 ? 0 : 1;
    };
    const auto shortReach = [](const Contact& bank) {
        return bank.bendStation < 0 && bank.riverSections.size() < LongBankLength;
    };
    // The paired search already gives long valleys priority. For the lone
    // rear-bank fallback, try the short reaches across the shortlist first.
    // A closed collar can keep its wet joints while extending its dry side.
    if (!built) for (size_t i : finalists) {
        const int rear = rearBank(valleys[i]);
        if (shortReach(valleys[i].banks[rear]) && compact(valleys[i], rear)) break;
    }
    if (!built) for (size_t i : finalists) {
        const auto& bank = valleys[i].banks[rearBank(valleys[i])];
        if (shortReach(bank) && placeFullBank(bank)) break;
    }
    if (!built) for (size_t i : finalists) {
        const int rear = rearBank(valleys[i]);
        const auto& bank = valleys[i].banks[rear];
        if (!shortReach(bank) && (placeFullBank(bank) || compact(valleys[i], rear))) break;
    }
    planner.Mark("fit-single-rear-bank");
    const int shoreLimit = highWater ? quota : (std::min)(quota, 2);
    if (built < shoreLimit && !lakes.empty()) {
        const int riverContacts = built;
        const auto reachesCoverage = [&] {
            auto trial = original;
            for (const auto& plan : plateauWaterContacts_) for (const auto& edit : plan.edits)
                trial.cells.at(edit.at) = edit.result;
            const auto waterCliffAt = [&](XY at) {
                const auto art = trial.shapes.find(trial.cells.at(at).tile);
                return art != trial.shapes.end() && art->second.kind == Kind::WaterCliff;
            };
            int edges = 0, cliffEdges = 0;
            for (const auto at : readMainland(trial)) for (int dir = 0; dir < 4; ++dir) {
                const auto next = advance(at, dir, 1);
                if (!WetAt(trial, next, -1)) continue;
                ++edges;
                cliffEdges += waterCliffAt(at) || waterCliffAt(next);
            }
            constexpr int targetPercent = 20;
            DiagLog("PLATEAU-CONTACT mainland cliff-edges=%d shore-edges=%d target=%d%%", cliffEdges, edges, targetPercent);
            return edges && cliffEdges * 100 >= edges * targetPercent;
        };
        std::vector<XY> tried;
        struct LakeRetry {
            const Candidate* candidate;
            bool tryWide;
        };
        std::vector<LakeRetry> lakeRetries;
        bool covered = highWater && reachesCoverage();
        int deepAttempts = 0;
        const auto canAdd = [&](const Candidate& candidate) {
            const auto& plan = candidate.banks[0];
            const bool additional = built >= 2 || built > riverContacts;
            return !additional || (candidate.frontage >= MinimumBankLength
                && std::none_of(plateauWaterContacts_.begin(), plateauWaterContacts_.end(), [&](const Contact& previous) {
                    return (std::max)(std::abs(previous.shore.first - plan.shore.first),
                        std::abs(previous.shore.second - plan.shore.second)) < (highWater ? 20 : 36);
                }));
        };
        const auto wide = [&](const Candidate& candidate) {
            return compact(candidate, 0, (std::max)(2, (std::min)(9, candidate.frontage / 2 - 5)));
        };
        const auto fallback = [&](const Candidate& candidate) {
            return (candidate.code != seaWaterCode_ && placeFullBank(candidate.banks[0])) || compact(candidate, 0);
        };
        for (const auto& candidate : lakes) {
            if (built >= shoreLimit || covered || tried.size() >= (highWater ? 12 : 4)) break;
            if (!canAdd(candidate)) continue;
            const auto& plan = candidate.banks[0];
            if (std::any_of(tried.begin(), tried.end(), [&](XY shore) {
                return std::abs(shore.first - plan.shore.first) + std::abs(shore.second - plan.shore.second)
                    < (highWater ? 15 : 6);
            })) continue;
            tried.push_back(plan.shore);
            const bool tryDeep = candidate.deepReach && deepAttempts < 3;
            bool accepted = false;
            if (tryDeep) {
                ++deepAttempts;
                accepted = compact(candidate, 0, 2, candidate.deepReach);
                if (accepted) deepAttempts = 3;
            }
            if (!highWater) {
                if (!accepted) fallback(candidate);
                continue;
            }
            if (!tryDeep) accepted = wide(candidate);
            if (accepted) covered = reachesCoverage();
            else lakeRetries.push_back({&candidate, tryDeep});
        }
        planner.Mark("fit-lake-first-pass");
        // A failed headland already consumed a complete contour search.
        // Give independent stretches one chance before trying other widths
        // at that same shore. Stop when the original coverage goal is met.
        for (const auto& retry : lakeRetries) {
            if (built >= shoreLimit || covered) break;
            const auto& candidate = *retry.candidate;
            if (!canAdd(candidate)) continue;
            if ((retry.tryWide && wide(candidate)) || fallback(candidate)) covered = reachesCoverage();
        }
        planner.Mark("fit-lake-alternates");
    }
    // Keep competing dry plateau variants and their cliff feet outside the
    // already fitted contact until terrain assembly can validate it again.
    if (built) {
        const int side = size_.workSide;
        plateauWaterContactCells_.assign(static_cast<size_t>(side) * side, 0);
        for (const auto& plan : plateauWaterContacts_) ReservePlateauWaterContactFootprint(plan);
    }
    planner.Mark("reserve-fitted-contacts");
    return built;
}

namespace
{
    // Cliff styling compacts adjacent strips into larger TMP images. Track
    // the retained wall's physical frames and prove its current port path.
    bool HasOrdinaryWallToWater(const Snapshot& scene, const Audit& audit, const Contact& contact, int ramps)
    {
        const auto wetFrames = ContactWallFrames(scene, contact.wall);
        std::set<XY> retainedFrames;
        for (const auto& retained : contact.ordinaryWall) {
            const auto& oldFrames = scene.shapes.at(retained.tile).frames;
            const bool sameWall = std::all_of(oldFrames.begin(), oldFrames.end(), [&](const Frame& old) {
                const auto cell = scene.cells.find({retained.x + old.x, retained.y + old.y});
                if (cell == scene.cells.end() || cell->second.level != contact.datum + old.z) return false;
                const auto art = scene.shapes.find(cell->second.tile);
                if (art == scene.shapes.end() || art->second.kind != Kind::Cliff) return false;
                const auto* frame = FrameAt(art->second, cell->second.sub);
                return frame && std::tie(frame->z, frame->ramp, frame->terrain)
                    == std::tie(old.z, old.ramp, old.terrain);
            });
            if (sameWall)
                for (const auto& frame : oldFrames)
                    retainedFrames.emplace(retained.x + frame.x, retained.y + frame.y);
        }
        if (retainedFrames.empty()) return false;
        std::vector<size_t> queue;
        std::set<size_t> seen;
        std::multimap<Key, std::pair<size_t, Port>> ports;
        std::map<std::tuple<int,int,int>, size_t> rampPieces;
        for (size_t i = 0; i < audit.pieces.size(); ++i) {
            const auto& piece = audit.pieces[i];
            const auto& shape = scene.shapes.at(piece.tile);
            if (!piece.complete || piece.datum != contact.datum) continue;
            for (const auto& port : shape.ports) if (port.domain == Domain::Cliff)
                ports.emplace(KeyOf(At(piece, port)), std::make_pair(i, port));
            if (shape.kind == Kind::Ramp) rampPieces.emplace(std::make_tuple(piece.x,piece.y,piece.tile), i);
            if (shape.kind == Kind::Cliff && std::any_of(shape.frames.begin(), shape.frames.end(), [&](const Frame& frame) {
                return retainedFrames.count({piece.x + frame.x, piece.y + frame.y}) != 0;
            })) {
                seen.insert(i);
                queue.push_back(i);
            }
        }
        // An individual ramp TMP has one cliff port. Its opposite port
        // belongs to a different member of the same intact native kit.
        std::map<size_t, std::vector<size_t>> rampMates;
        if (!rampPieces.empty()) for (const auto& art : CoastalArt(scene, ramps)) {
            if (!art.ramp) continue;
            for (const auto& entry : rampPieces) {
                const auto& root = audit.pieces[entry.second];
                if (root.tile != art.parts.front().tile) continue;
                std::vector<size_t> members;
                for (const auto& part : art.parts) {
                    const auto found = rampPieces.find({root.x + part.x, root.y + part.y, part.tile});
                    if (found == rampPieces.end()) break;
                    members.push_back(found->second);
                }
                if (members.size() == art.parts.size()) for (size_t member : members) rampMates.emplace(member, members);
            }
        }
        std::set<XY> reachedBank;
        for (size_t n = 0; n < queue.size(); ++n) {
            const auto mate = rampMates.find(queue[n]);
            if (mate != rampMates.end()) for (size_t i : mate->second) if (seen.insert(i).second) queue.push_back(i);
            const auto& piece = audit.pieces[queue[n]];
            const auto& shape = scene.shapes.at(piece.tile);
            for (const auto& frame : shape.frames) {
                const XY at{piece.x + frame.x, piece.y + frame.y};
                if (!wetFrames.count(at)) continue;
                if (contact.river < 0 && shape.kind == Kind::WaterCliff) return true;
                if (contact.river >= 0) reachedBank.insert(at);
            }
            for (const auto& port : shape.ports) if (port.domain == Domain::Cliff) {
                const auto neighbors = ports.equal_range(KeyOf(Across(At(piece, port))));
                for (auto at = neighbors.first; at != neighbors.second; ++at) {
                    const size_t i = at->second.first;
                    const auto& neighbor = scene.shapes.at(audit.pieces[i].tile);
                    if (CompatibleCliffPorts(shape, port, neighbor, at->second.second) && seen.insert(i).second)
                        queue.push_back(i);
                }
            }
        }
        // Ordinary back faces and corners can serve as native shore
        // transitions too. Require the reached chain itself to replace the
        // shoreline along a continuous run of real river cross-sections.
        return contact.river >= 0 && !reachedBank.empty()
            && BankSpan(contact, CliffBankStations(scene, contact, reachedBank)) >= MinimumBankLength;
    }
}

std::set<int> RandomMapGenerator::ReadRiverBankSections(const MapGenConnections::Snapshot& scene,
                                                       const PlateauWaterContact& contact)
{
    return CliffBankStations(scene, contact, ContactWallFrames(scene, contact.wall));
}

void RandomMapGenerator::ReservePeninsulaFloors(const MapGenConnections::Snapshot& scene)
{
    for (const auto& plan : plateauWaterContacts_)
        if (plan.river < 0) PeninsulaDepth(scene, plan, &protectedLandRouteCells_);
}

bool RandomMapGenerator::PlateauWaterContactsIntact(const MapGenConnections::Snapshot& scene, const char* phase,
                                                   MapGenConnections::XY* failed) const
{
    return CheckPlateauWaterContacts(scene, plateauWaterContacts_, phase, failed);
}

bool RandomMapGenerator::CheckPlateauWaterContacts(const MapGenConnections::Snapshot& scene,
                                                   const std::vector<PlateauWaterContact>& contacts,
                                                   const char* phase, MapGenConnections::XY* failed) const
{
    using namespace MapGenConnections;
    std::vector<std::set<int>> banks(contacts.size());
    Audit closure;
    if (std::any_of(contacts.begin(), contacts.end(), [](const Contact& c) {
        return !c.ordinaryWall.empty();
    })) closure = Check(scene);
    for (size_t i = 0; i < contacts.size(); ++i) {
        const auto& plan = contacts[i];
        if (failed) *failed = plan.shore;
        if (!plan.ordinaryWall.empty()) {
            const bool connected = HasOrdinaryWallToWater(scene, closure, plan, slopeSetPiecesIndex_);
            if (phase) DiagLog("PLATEAU-FUSION %s shore=%d,%d width=%d ordinary-wall-to-water=%d",
                phase, plan.shore.first, plan.shore.second, plan.fusionWidth, connected);
            if (!connected) return false;
        }
        if (plan.river < 0) {
            const int depth = PeninsulaDepth(scene, plan);
            const bool wet = LakeSurfaceIntact(scene, plan);
            if (phase) {
                const auto seedIndex = static_cast<size_t>(plan.lakeSeed.first + size_.workSide * plan.lakeSeed.second);
                const bool mainland = seaWaterCode_ > 0 && seedIndex < waterSourceCodes_.size()
                    && waterSourceCodes_[seedIndex] == seaWaterCode_;
                DiagLog("PLATEAU-CONTACT %s %s shore=%d,%d core=%d,%d level=%d depth=%d water-connected=%d",
                    phase, mainland ? "mainland" : "lake", plan.shore.first, plan.shore.second,
                    plan.core.first, plan.core.second, plan.datum, depth, wet);
            }
            if (depth < plan.minimumLakeDepth || !wet) return false;
            continue;
        }
        const auto channel = RiverChannel(scene, plan);
        const bool wet = !channel.empty();
        const auto wall = ContactWallFrames(scene, plan.wall);
        banks[i] = CliffBankStations(scene, plan.datum, plan.bendStation, plan.riverSections, channel, wall);
        const int span = BankSpan(plan, banks[i]);
        if (phase) DiagLog("PLATEAU-CONTACT %s bank river=%d station=%d side=%d shore=%d,%d level=%d span=%d water-connected=%d",
            phase, plan.river, plan.station, plan.bank, plan.shore.first, plan.shore.second, plan.datum, span, wet);
        const int minimum = plan.bankSpan >= LongBankLength ? LongBankLength : MinimumBankLength;
        if (!wet || span < minimum) return false;
        if (!plan.additionalBanks.empty()) {
            const auto network = ConnectedWater(scene, *channel.begin(), plan.datum, nullptr, true);
            for (const auto& bank : plan.additionalBanks) {
                const int otherSpan = AdditionalBankSpan(scene, plan.datum, bank, wall, network);
                if (phase) DiagLog("PLATEAU-CONTACT %s river-wrap core=%d,%d runs=%d+%d",
                    phase, plan.core.first, plan.core.second, span, otherSpan);
                if (otherSpan < MinimumBankLength) return false;
            }
        }
        for (size_t j = 0; j < i; ++j) {
            const auto& other = contacts[j];
            if (!OpposingBanks(plan, other)) continue;
            const int span = PairSpan(plan, other, banks[i], banks[j]);
            if (phase) DiagLog("PLATEAU-CONTACT %s valley river=%d station=%d overlap=%d", phase, plan.river, plan.station, span);
            const int minimumPair = plan.bendStation >= 0 && plan.bankSpan >= LongBankLength
                && other.bankSpan >= LongBankLength ? LongBankLength : MinimumBankLength;
            if (span < minimumPair) return false;
        }
    }
    return true;
}

bool RandomMapGenerator::WaterLandformsIntact(const MapGenConnections::Snapshot& scene) const
{
    return (!plateauWaterContactsAssembled_ || PlateauWaterContactsIntact(scene)) && RiverFallChainIntact(scene);
}

void RandomMapGenerator::ShiftWaterLandformDatums(int shift)
{
    for (auto& contact : plateauWaterContacts_) {
        contact.datum += shift;
        for (auto& piece : contact.wall) piece.datum += shift;
        for (auto& piece : contact.ordinaryWall) piece.datum += shift;
        for (auto& step : contact.waterwardArc) step.first.datum += shift;
        for (auto& edit : contact.edits) {
            edit.original.level += shift;
            edit.result.level += shift;
        }
    }
    for (auto& shoulder : ordinaryFusionShoulders_) shoulder.level += shift;
    if (riverFallWitness_.low >= 0) riverFallWitness_.low += shift;
}

bool RandomMapGenerator::RiverFallChainIntact(const MapGenConnections::Snapshot& scene, const char* phase) const
{
    if (riverFallWitness_.low < 0) return true;
    const auto& chain = riverFallWitness_;
    const auto hasMouth = [&](const RiverFallSite& site, RiverFallDivider divider, int datum) {
        const bool horizontal = site.family >= 2;
        const auto at = [&](int u, int v) {
            return XY{site.x + (horizontal ? u : v), site.y + (horizontal ? v : u)};
        };
        const auto hasOpening = [&](int start, int span) {
            for (int offset = 0; offset < span;) {
                const auto anchor = at(start + offset, 0);
                const auto cell = scene.cells.find(anchor);
                if (cell == scene.cells.end()) return false;
                const auto shape = scene.shapes.find(cell->second.tile);
                if (shape == scene.shapes.end() || shape->second.kind != Kind::Waterfall
                    || shape->second.family != site.family) return false;
                const int slot = shape->second.slot;
                if (offset == 0 ? slot != (horizontal ? 1 : 4)
                    : offset == span - 2 ? slot != (horizontal ? 4 : 1)
                    : (slot != 2 && slot != 3) || offset + (slot == 2 ? 1 : 2) > span - 2)
                    return false;
                for (const auto& frame : shape->second.frames) {
                    const auto sub = scene.cells.find({anchor.first + frame.x, anchor.second + frame.y});
                    if (sub == scene.cells.end() || sub->second.tile != cell->second.tile
                        || sub->second.sub != frame.sub || sub->second.level != datum + frame.z) return false;
                }
                offset += slot == 2 ? 1 : 2;
            }
            return true;
        };
        if (!divider.width) return hasOpening(0, site.width);
        const int end = divider.offset + divider.width;
        for (int u = divider.offset; u < end; ++u) {
            const auto crest = scene.cells.find(at(u, site.family % 2 == 0 ? 1 : 0));
            if (crest == scene.cells.end() || crest->second.level != datum + 4) return false;
            const auto shape = scene.shapes.find(crest->second.tile);
            if (shape == scene.shapes.end() || shape->second.kind != Kind::Cliff) return false;
        }
        return hasOpening(0, divider.offset) && hasOpening(end, site.width - end);
    };
    const auto middle = ConnectedWater(scene, chain.upperOutlet, chain.low + 4);
    const auto withoutMouths = ConnectedWater(scene, chain.upperOutlet, -1);
    const bool wet = middle.size() >= 18 && middle.count(chain.lowerInlet)
        && WetAt(scene, chain.upperInlet, chain.low + 8) && WetAt(scene, chain.lowerOutlet, chain.low)
        && !withoutMouths.count(chain.upperInlet) && !withoutMouths.count(chain.lowerOutlet)
        && !ConnectedWater(scene, chain.upperInlet, -1).count(chain.lowerOutlet);
    const bool mouths = hasMouth(chain.upper, chain.upperDivider, chain.low + 4)
        && hasMouth(chain.lower, chain.lowerDivider, chain.low);
    if (phase) DiagLog("WATERFALL-CHAIN %s levels=%d,%d,%d mouths=%d connected=%d wet=%zu",
        phase, chain.low + 8, chain.low + 4, chain.low, mouths, wet, middle.size());
    return wet && mouths;
}

bool RandomMapGenerator::MaterializePlateauWaterContacts()
{
    using namespace MapGenConnections;
    if (plateauWaterContactsAssembled_ || plateauWaterContacts_.empty()) return true;
    enum { ApplyReserved, CheckReserved, FitFusion, CheckFrozen, Publish, StageCount };
    static constexpr const char* stages[StageCount] = {
        "apply-reserved-edits", "verify-reserved-layout", "fit-dry-cliff-fusion", "verify-frozen-contacts", "publish-tiles"
    };
    MapGenTiming::Breakdown<StageCount> timing("contact-assembly", regionStageAttempt_, stages);
    timing.Begin(ApplyReserved);
    const auto before = CaptureTerrainConnections();
    auto trial = before;
    const auto layout = [](const Cell& c) { return std::tie(c.tile, c.sub, c.level, c.ramp); };
    const auto reject = [&](const char* reason, XY xy) {
        DiagLog("PLATEAU-CONTACT assembly rejected reason=%s xy=%d,%d", reason, xy.first, xy.second);
        plateauWaterContacts_.clear();
        plateauWaterContactCells_.clear();
        return false;
    };
    for (const auto& plan : plateauWaterContacts_) for (const auto& edit : plan.edits) {
        const auto at = trial.cells.find(edit.at);
        if (at == trial.cells.end()) return reject("reserved-outside-map", edit.at);
        auto& cell = at->second;
        const bool flatGround = cell.level == edit.original.level && !cell.ramp && !edit.original.ramp
            && !trial.shapes.count(edit.original.tile) && !trial.shapes.count(cell.tile);
        const auto oldShape = trial.shapes.find(edit.original.tile);
        const auto newShape = trial.shapes.find(cell.tile);
        bool visualVariant = false;
        if (oldShape != trial.shapes.end() && newShape != trial.shapes.end()
            && oldShape->second.kind == newShape->second.kind && cell.level == edit.original.level
            && cell.sub == edit.original.sub && cell.ramp == edit.original.ramp
            && (oldShape->second.kind == Kind::Water || oldShape->second.kind == Kind::Shore)) {
            const auto& a = oldShape->second;
            const auto& b = newShape->second;
            visualVariant = SameCliffFootprint(a, b) && a.ports.size() == b.ports.size()
                && std::equal(a.ports.begin(), a.ports.end(), b.ports.begin(), [](const Port& m, const Port& n) {
                    return KeyOf(m) == KeyOf(n);
                });
        }
        if (cell.locked || (layout(cell) != layout(edit.original) && !flatGround && !visualVariant)) {
            DiagLog("PLATEAU-CONTACT assembly changed tile=%d/%d@%d expected=%d/%d@%d",
                cell.tile, cell.sub, cell.level, edit.original.tile, edit.original.sub, edit.original.level);
            return reject("reserved-footprint", edit.at);
        }
        cell = edit.result;
    }
    timing.Begin(CheckReserved);
    const auto prior = Check(before);
    const auto audited = Check(trial);
    if (!PreservesHardConstraints(before, trial, prior, audited)) {
        for (const auto& issue : audited.issues) if (issue.hard)
            DiagLog("PLATEAU-CONTACT assembly issue code=%s xy=%d,%d", issue.code.c_str(), issue.x, issue.y);
        return reject("connections", plateauWaterContacts_.front().shore);
    }
    // The contact already passed land-access checks on the planner's input.
    // Verify the access added by the later ramp pass against the reserved
    // ground and native rock shadows that it used to choose landings.
    auto accessBefore = before;
    std::set<XY> replacedGround;
    for (const auto& plan : plateauWaterContacts_) for (const auto& edit : plan.edits) {
        // Two banks can both reshape a channel cell. Project the final
        // tile for that cell, including when the later edit changes its role.
        const auto& projected = trial.cells.at(edit.at);
        if (TileCellLandType(projected.tile, projected.sub) == 3)
            accessBefore.cells.at(edit.at) = projected;
        else
            replacedGround.insert(edit.at);
    }
    if (!replacedGround.empty())
        accessBefore.cells.EraseIf([&](const TerrainCells::Entry& entry) { return replacedGround.count(entry.first) != 0; });
    if (!PreservesLandAccess(accessBefore, trial))
        return reject("land-access", plateauWaterContacts_.front().shore);
    if (!PlateauWaterContactsIntact(trial, "assembly"))
        return reject("water-landform", plateauWaterContacts_.front().shore);

    // The dry and wet portions of the contour are decided in the same draft.
    // Commit the final images, levels, and contact witnesses together.
    timing.Begin(FitFusion);
    auto contacts = plateauWaterContacts_;
    PlanPlateauWaterContactFusions(trial, contacts);
    timing.Begin(CheckFrozen);
    if (!CheckPlateauWaterContacts(trial, contacts, "frozen") || !RiverFallChainIntact(trial))
        return reject("frozen-contact", contacts.front().shore);
    timing.Begin(Publish);
    if (decorativeTerrain_.empty())
        decorativeTerrain_.resize(static_cast<size_t>(size_.workSide) * size_.workSide, 0);
    auto original = before.cells.begin();
    for (const auto& entry : trial.cells) {
        const auto& at = entry.first;
        const auto& c = entry.second;
        const bool changed = layout(original++->second) != layout(c);
        if (!changed) continue;
        auto* cell = GetCellAt(at.first, at.second);
        cell->IsoTileTypeIndex = c.tile;
        cell->Level = c.level;
        cell->Height = static_cast<uint8_t>(c.sub);
        cell->SlopeIndex = static_cast<uint8_t>(c.ramp);
        auto& decoration = decorativeTerrain_[at.first + size_.workSide * at.second];
        if (trial.shapes.count(c.tile)) {
            decoration |= 32;
            WorkAt(at.first, at.second).Byte(69) = 1;
        } else if (decoration & 32) {
            decoration &= ~32;
            WorkAt(at.first, at.second).Byte(69) = 0;
        }
    }
    plateauWaterContacts_ = std::move(contacts);
    connectionRefineValid_[0] = connectionRefineValid_[1] = false;
    plateauWaterContactsAssembled_ = true;
    DiagLog("PLATEAU-CONTACT committed plan banks=%zu", plateauWaterContacts_.size());
    return true;
}

#include "MapGenPlateauFusion.inl"

namespace
{
    int MeasureContactInland(const Contact& contact, const std::set<XY>& floor)
    {
        if (!floor.count(contact.core) || !floor.count(contact.inlandCore)) return 0;
        const int dx = contact.inlandCore.first - contact.core.first;
        const int dy = contact.inlandCore.second - contact.core.second;
        const bool alongX = std::abs(dx) > std::abs(dy);
        const auto axis = [&](XY at) { return alongX ? at.first : at.second; };
        const auto across = [&](XY at) { return alongX ? at.second : at.first; };
        std::set<XY> connected{contact.core};
        std::vector<XY> queue{contact.core};
        for (size_t i = 0; i < queue.size(); ++i) for (int d = 0; d < 4; ++d) {
            const XY at{queue[i].first + DX[d], queue[i].second + DY[d]};
            if (floor.count(at) && connected.insert(at).second) queue.push_back(at);
        }
        if (!connected.count(contact.inlandCore)) return 0;
        const auto retained = std::count_if(contact.plannedInland.begin(), contact.plannedInland.end(),
            [&](XY at) { return connected.count(at) != 0; });
        if (retained * 2 < static_cast<ptrdiff_t>(contact.plannedInland.size())) return 0;
        std::map<int, std::set<int>> sections;
        for (const auto at : connected) sections[axis(at)].insert(across(at));
        int width = (std::numeric_limits<int>::max)();
        const int from = (std::min)(axis(contact.inlandCore), axis(contact.core));
        const int to = (std::max)(axis(contact.inlandCore), axis(contact.core));
        if (to - from < 3) return 0;
        for (int station = from + 1; station < to; ++station) {
            width = (std::min)(width, ConsecutiveStations(sections[station]));
        }
        return width;
    }
}

bool RandomMapGenerator::RefitPlateauWaterContact(const PlateauCandidate& core,
    const std::vector<std::pair<MapCell*, int>>& levels, size_t contactIndex)
{
    using namespace MapGenConnections;
    auto plan = plateauWaterContacts_.at(contactIndex);
    if (plan.waterwardArc.empty() || !plan.ordinaryWall.empty() || !plan.additionalBanks.empty()) return false;
    const auto originalEdits = std::move(plan.edits);
    plan.edits.clear();
    plan.inlandCore = {core.x, core.y};
    std::set<XY> outline(plan.outline.begin(), plan.outline.end());
    for (const auto& level : levels) {
        const XY at{level.first->MapCoords & 0xffff, static_cast<int>(static_cast<unsigned>(level.first->MapCoords) >> 16)};
        if (level.second != plan.datum + 4) continue;
        outline.insert(at);
        plan.plannedInland.push_back(at);
    }
    const int dx = core.x - plan.core.first, dy = core.y - plan.core.second;
    const int steps = (std::max)(std::abs(dx), std::abs(dy));
    const bool alongX = std::abs(dx) > std::abs(dy);
    for (int i = 1; i < steps; ++i) {
        const int x = plan.core.first + i * dx / steps;
        const int y = plan.core.second + i * dy / steps;
        for (int side = -6; side <= 6; ++side) {
            const XY at{alongX ? x : x + side, alongX ? y + side : y};
            const auto* cell = GetCellAt(at.first, at.second);
            if (cell && IsPlaceholderTile(cell) && cell->Level == plan.datum
                && IsWithinUsableArea({static_cast<int16_t>(at.first), static_cast<int16_t>(at.second)}, true)) outline.insert(at);
        }
    }
    plan.outline.assign(outline.begin(), outline.end());
    if (BuildCoastalCliffs(1, -1, -1, 0, nullptr, nullptr, &plan) == 0) {
        DiagLog("PLATEAU-FUSION height refit rejected shore=%d,%d center=%d,%d", plan.shore.first, plan.shore.second, core.x, core.y);
        return false;
    }
    const int stride = size_.workSide;
    const std::set<XY> ordinary(plan.plannedInland.begin(), plan.plannedInland.end());
    std::set<XY> previousFloor;
    for (const auto& edit : originalEdits) {
        if (edit.result.tile == clearTileIndex_ && edit.result.level == plan.datum + 4) previousFloor.insert(edit.at);
    }
    for (const auto& edit : plan.edits) {
        const int x = edit.at.first, y = edit.at.second;
        if (edit.result.tile == clearTileIndex_ && edit.result.level == plan.datum + 4) {
            if (ordinary.count(edit.at)) ordinaryPlateauCells_[x + y * stride] = 1;
            if (!previousFloor.count(edit.at)) plan.mergedGround.push_back(edit.at);
        }
    }
    DiagLog("PLATEAU-FUSION height refit shore=%d,%d center=%d,%d width=%d",
        plan.shore.first, plan.shore.second, core.x, core.y, plan.fusionWidth);
    DiagLog("PLATEAU-FUSION committed shore=%d,%d retained=%zu connected-floor=%zu width=%d",
        plan.shore.first, plan.shore.second, plan.ordinaryWall.size(), plan.mergedGround.size(), plan.fusionWidth);
    if (regionStageAttempt_ == 0 && !beforeRegions_.cells.empty() && beforeRegions_.waterContactsBeforeFusion.empty())
        beforeRegions_.waterContactsBeforeFusion = plateauWaterContacts_;
    plateauWaterContacts_[contactIndex] = std::move(plan);
    std::fill(plateauWaterContactCells_.begin(), plateauWaterContactCells_.end(), uint8_t{0});
    for (const auto& contact : plateauWaterContacts_) ReservePlateauWaterContactFootprint(contact);
    return true;
}

int RandomMapGenerator::BuildCoastalCliffs(int quota,int islandX,int islandY,int islandMinimumLand,const MapGenConnections::Snapshot* beforeIsland,const MapGenConnections::Placement* bridgeAnchor,PlateauWaterContact* contact)
{
    using namespace MapGenConnections;
    const bool islandTarget=islandX>=0 && islandY>=0;
    const int fitId = MapGenTiming::NextDetailId();
    CoastTiming timing("coast-fit", fitId, CoastSteps);
    ShoreFitWork draftShoreWork, wetRepairWork;
    const bool countContactWork = fitId && contact;
    if (fitId) {
        std::printf("COAST-FIT id=%d role=%s river=%d station=%d bank=%d span=%d at=%d,%d\n",
            fitId, contact ? contact->river >= 0 ? "river" : "headland" : bridgeAnchor ? "bridge" : islandTarget ? "island" : "coast",
            contact ? contact->river : -1, contact ? contact->station : -1, contact ? contact->bank : -1,
            contact ? contact->bankSpan : 0, contact ? contact->shore.first : islandX, contact ? contact->shore.second : islandY);
    }
    timing.Begin(CoastSnapshot);
    const int preferredRampKit = static_cast<int>(CoordHash(islandX, islandY, config_.mapRngSeed ^ 0x49534C44u) % 4);
    char dedupProfile[4]={};const bool profileDedup=GetEnvironmentVariableA("RMG_PROFILE_COAST_DEDUP",dedupProfile,sizeof(dedupProfile))>0;
    char noDedup[4]={};const bool deduplicate=GetEnvironmentVariableA("RMG_COAST_NO_DEDUP",noDedup,sizeof(noDedup))==0;
    char noFast[4]={};const bool fastSearch=GetEnvironmentVariableA("RMG_COAST_NO_FAST",noFast,sizeof(noFast))==0;
    auto original=CaptureTerrainConnections();
    if (contact) for (const auto& previous : plateauWaterContacts_) {
        if (previous.river == contact->river && previous.bank == contact->bank && previous.shore == contact->shore) continue;
        for (const auto& edit : previous.edits) original.cells.at(edit.at) = edit.result;
    }
    Snapshot whole;
    const bool boundedFit = islandTarget || contact || bridgeAnchor;
    if (boundedFit) {
        // A bridge bank extends at most 18 cells behind its head. Include
        // the landing offset, native footprints and room to retile the shore.
        const int x = bridgeAnchor ? bridgeAnchor->x : islandX;
        const int y = bridgeAnchor ? bridgeAnchor->y : islandY;
        const int margin = bridgeAnchor ? 28 : 25;
        int left = x - margin, right = x + margin, top = y - margin, bottom = y + margin;
        if (contact) {
            left = right = contact->shore.first;
            top = bottom = contact->shore.second;
            for (const auto& xy : contact->outline) {
                left = (std::min)(left, xy.first); right = (std::max)(right, xy.first);
                top = (std::min)(top, xy.second); bottom = (std::max)(bottom, xy.second);
            }
            left -= 10; right += 10; top -= 10; bottom += 10;
        }
        whole = std::move(original);
        original = Crop(whole, left, top, right, bottom);
    }
    auto audit=Check(original);
    if((audit.Count("water_cliff_water_side") || audit.Count("cliff_shore_clearance") || audit.Count("land_cliff_water_side"))
        && std::all_of(audit.issues.begin(),audit.issues.end(),[](const Issue& i) {
            return !i.hard || i.code=="water_cliff_water_side" || i.code=="cliff_shore_clearance" || i.code=="land_cliff_water_side";
        }) && !boundedFit && RepairCoastalContacts()) {
        original=CaptureTerrainConnections();audit=Check(original);
    }
    // The waterfall aprons are still height fields at river-plan time.
    // A fitted plan must close all its own interfaces while leaving any
    // existing unpainted height edges for the following cliff pass.
    const bool pendingRiverWalls = contact && contact->river >= 0 && !waterfallApron_.empty() && !plateauWaterContactsAssembled_;
    const auto pendingWall = [&](const Issue& issue) {
        if (!pendingRiverWalls) return false;
        if (issue.code == "unpainted_height_edge") return true;
        if (issue.code != "cliff_port" || issue.piece < 0) return false;
        const auto& piece = audit.pieces[issue.piece];
        const auto& shape = original.shapes.at(piece.tile);
        if (shape.kind == Kind::Waterfall) return true;
        return std::any_of(shape.frames.begin(), shape.frames.end(), [&](const Frame& frame) {
            const auto at = original.cells.find({piece.x + frame.x, piece.y + frame.y});
            return at != original.cells.end() && at->second.waterfallPlane;
        });
    };
    const auto blocker = std::find_if(audit.issues.begin(), audit.issues.end(), [&](const Issue& issue) {
        return issue.hard && !pendingWall(issue);
    });
    if (blocker != audit.issues.end()) {
        if (contact) DiagLog("PLATEAU-CONTACT blocked before fitting at=(%d,%d) hard=%d code=%s",
                             contact->shore.first, contact->shore.second, audit.HardErrors(),
                             blocker->code.c_str());
        return 0;
    }
    const auto closesDraft = [&](const Snapshot& scene, const Audit& proof) {
        return !proof.HardErrors() || (pendingRiverWalls && PreservesHardConstraints(original, scene, audit, proof));
    };
    const bool bend = contact && contact->bendStation >= 0;
    const bool multipleBanks = contact && !contact->additionalBanks.empty();
    const bool tightRaisedBack = pendingRiverWalls && IsRaisedRearBank(*contact, original.baseLevel);
    const bool narrowBank = contact && contact->river >= 0 && !bend && !multipleBanks
        && waterAmount_ >= 15 && waterAmount_ < 40
        && (contact->bankSpan >= LongBankLength || tightRaisedBack) && IsNarrowBank(*contact);
    const bool tracedBank = bend || narrowBank;
    const bool localShoreJoints = tracedBank || multipleBanks;
    const bool intoLake = contact && contact->river < 0;
    auto arts=CoastalArt(original,slopeSetPiecesIndex_,localShoreJoints || islandTarget);if(arts.empty())return 0;
    MapGenPathStyle::DirectionCatalogue directionCatalogue;
    for(const auto& a:arts) {
        if(a.shape.ports.size()<2)continue;
        const auto& first=a.shape.ports[0];const auto& last=a.shape.ports[1];
        if(first.domain!=Domain::Cliff || last.domain!=Domain::Cliff)continue;
        const double vx=last.x+.5*DX[last.dir]-first.x-.5*DX[first.dir];
        const double vy=last.y+.5*DY[last.dir]-first.y-.5*DY[first.dir];
        directionCatalogue.Add({vx,vy});directionCatalogue.Add({-vx,-vy});
    }
    directionCatalogue.Prepare();
    size_t bridgeRoot=arts.size();const MapGenWoodBridges::Head* bridgeDirection=nullptr;
    if(bridgeAnchor) {
        const auto head=original.shapes.find(bridgeAnchor->tile);
        if(head==original.shapes.end() || head->second.kind!=Kind::WoodBridge)return 0;
        for(const auto& h:MapGenWoodBridges::Heads)if(h.slot==head->second.slot)bridgeDirection=&h;
        if(!bridgeDirection)return 0;
        const auto& h=*bridgeDirection;
        const int slot=h.dx<0?38:h.dy<0?26:h.dx?18:8;
        const int tile=((h.slot==2 || h.slot==5)?waterCliffsIndex_:shoreTileIndex_)+slot-1;
        const auto precursor=original.shapes.find(tile);if(precursor==original.shapes.end() || precursor->second.frames.empty())return 0;
        // The exact native five-cell straight is the root of each bank.
        // Later bridge replacement therefore finds two already aligned ends.
        Art root;root.shape=head->second;root.shape.kind=precursor->second.kind;root.shape.slot=slot;root.shape.frames.clear();
        for(int u=0;u<5;++u) {
            Placement part{h.dx<0?1:h.dy?u:0,h.dy<0?1:h.dx?u:0,tile,0,true};
            root.parts.push_back(part);
            for(auto frame:precursor->second.frames){frame.x+=part.x;frame.y+=part.y;root.shape.frames.push_back(frame);}
        }
        arts.push_back(std::move(root));
    }
    const auto shoreMates = localShoreJoints || intoLake || islandTarget
        ? ShoreJointArt(original, true) : std::vector<const Shape*>{};
    const ShoreEntries shoreEntries(shoreMates);
    struct ShoreMate { const Shape* art; int dx, dy; };
    using ShoreMateKey = std::tuple<int, int, int, int, int>;
    const auto shoreMateKey = [](const Shape& wall, int x, int y, const Port& port) -> ShoreMateKey {
        return std::make_tuple(wall.tile, port.x - x, port.y - y, port.dir, port.side);
    };
    std::map<ShoreMateKey, std::vector<ShoreMate>> usableShoreMates;
    size_t usableMates = 0, overlappingMates = 0;
    // Pair each native transition with the shoreline templates that can meet
    // its port without sharing frames. These offsets apply at every map
    // position. The placement gate below adds the site's surface and apron.
    for (const auto& wall : arts) for (const auto& port : wall.shape.ports) {
        if (port.domain != Domain::Shore || shoreMates.empty()) continue;
        auto& mates = usableShoreMates[shoreMateKey(wall.shape, 0, 0, port)];
        const auto side = Across(port);
        for (const auto& entry : shoreEntries.At(side)) {
            const auto& end = entry.art->ports[entry.port];
            const int dx = side.x - end.x, dy = side.y - end.y;
            const bool overlaps = std::any_of(entry.art->frames.begin(), entry.art->frames.end(), [&](const Frame& shore) {
                return std::any_of(wall.shape.frames.begin(), wall.shape.frames.end(), [&](const Frame& cliff) {
                    return cliff.x == shore.x + dx && cliff.y == shore.y + dy;
                });
            });
            if (overlaps) {
                ++overlappingMates;
            } else {
                mates.push_back({entry.art, dx, dy});
                ++usableMates;
            }
        }
    }
    if (fitId && !usableShoreMates.empty()) std::printf(
        "COAST-SHORE-TEMPLATES id=%d usable=%zu overlapping=%zu\n", fitId, usableMates, overlappingMates);

    int shoreReach = 0;
    for (const auto* shape : shoreMates) for (const auto& port : shape->ports) for (const auto& frame : shape->frames)
        shoreReach = (std::max)(shoreReach, 1 + (std::max)(std::abs(frame.x - port.x), std::abs(frame.y - port.y)));
    std::set<Key> existingShorePorts;
    if (intoLake || islandTarget) for (const auto& piece : audit.pieces) {
        const auto& shape = original.shapes.at(piece.tile);
        if (!piece.complete) continue;
        for (const auto& port : shape.ports) if (port.domain == Domain::Shore)
            existingShorePorts.insert(KeyOf(At(piece, port)));
    }

    // Native terminal geometry and material are invariant across placements.
    // An island return can visit tens of thousands of ports, so resolve its
    // possible template pairs once before any footprint or contour checks.
    using ArtEnd = std::pair<size_t, int>;
    std::vector<std::array<std::vector<ArtEnd>, 2>> continuation;
    if (!contact) {
        continuation.resize(arts.size());
        for (size_t id = 0; id < arts.size(); ++id) for (int entry = 0; entry < 2; ++entry) {
            const auto& wall = arts[id].shape;
            if (wall.ports.size() < 2) continue;
            const auto& output = wall.ports[entry ^ 1];
            for (size_t next = 0; next < arts.size(); ++next) for (int input = 0; input < 2; ++input) {
                const auto& shape = arts[next].shape;
                if (shape.ports.size() < 2) continue;
                const auto& port = shape.ports[input];
                if (port.dir == (output.dir ^ 2) && port.side == output.side
                    && CompatibleCliffPorts(wall, output, shape, port))
                    continuation[id][entry].emplace_back(next, input);
            }
        }
    }

    // Every contour draft reads the same underlying water and shore art.
    // Index once so stamping visits only owners touched by the new contour.
    std::map<XY, int> shoreOwners;
    for (int id = 0; id < static_cast<int>(audit.pieces.size()); ++id) {
        const auto& piece = audit.pieces[id];
        const auto& art = original.shapes.at(piece.tile);
        if (art.kind != Kind::Shore && !OpenWater(art)) continue;
        for (const auto& frame : art.frames)
            shoreOwners.emplace(XY{piece.x + frame.x, piece.y + frame.y}, id);
    }

    std::set<XY> shoreFringe;
    for(const auto& p:audit.pieces)if(original.shapes.at(p.tile).kind==Kind::Shore)
        for(const auto& f:original.shapes.at(p.tile).frames)for(int yy=-2;yy<=2;++yy)for(int xx=-2;xx<=2;++xx)
            shoreFringe.emplace(p.x+f.x+xx,p.y+f.y+yy);
    if (narrowBank) {
        // Measure river continuity over the old bed and the small strip
        // where native shore and transition footprints can move.
        for (const auto& section : contact->riverSections)
            for (int offset = -section.toOpposite - ShoreAdjustment; offset <= section.toBank + ShoreAdjustment; ++offset) {
                const auto at = StationPoint(section, offset);
                if (shoreFringe.count(at) && Surface(original, at, contact->datum))
                    contact->channelArea.insert(at);
            }
    }
    std::set<XY> retainedRiverBed;
    if (narrowBank && std::any_of(plateauWaterContacts_.begin(), plateauWaterContacts_.end(),
        [&](const Contact& other) { return OpposingBanks(*contact, other); })) {
        retainedRiverBed = RiverBedRoute(original, *contact);
        DiagLog("PLATEAU-CONTACT retained river bed cells=%zu", retainedRiverBed.size());
    }
    if(bridgeAnchor && (bridgeDirection->slot==2 || bridgeDirection->slot==5)) {
        // Wet bridge transitions may reshape existing shore subframes, but
        // must not introduce water into ordinary land or consume open water.
        for(auto it=shoreFringe.begin();it!=shoreFringe.end();) {
            const auto cell=original.cells.find(*it);
            const auto shape=cell==original.cells.end()?original.shapes.end():original.shapes.find(cell->second.tile);
            if(shape==original.shapes.end() || shape->second.kind!=Kind::Shore)it=shoreFringe.erase(it);
            else ++it;
        }
    }
    int commitFailure=0;
    Audit wholeBaseline;
    bool auditedWhole = false;
    bool readOriginalLake = false;
    Snapshot merged;
    BackshoreSearch backshore;
    const auto commit=[&](Snapshot& stamped,const std::vector<Placement>& placed,const std::set<XY>& floor,
                          int datum,unsigned seed,int ramps,const std::set<XY>* requiredWet=nullptr,
                          int requiredRampKit=-1,const Audit* draftAudit=nullptr)->bool {
        CoastTiming::Step commitTiming(timing, CoastCommitAudit);
        commitFailure=0;
        // Normal submissions have already audited this exact draft. Deferred
        // repair reaches commit directly and still needs its entry check.
        const auto entryAudit = draftAudit ? Audit{} : Check(stamped);
        const auto& checked = draftAudit ? *draftAudit : entryAudit;
        if(!closesDraft(stamped, checked)){commitFailure=1;return false;}
        timing.Begin(CoastRamps);
        const bool addRamp = (config_.connectivity || islandTarget) && !ramps;
        if(addRamp && !AddCoastalRamp(original,stamped,checked,placed,arts,datum,pendingRiverWalls,requiredRampKit)){
            commitFailure=2;return false;
        }
        // Residue cleanup can expose the true wet foot of a formerly dry
        // corner. Its native material belongs to this same island transaction.
        // Installing a ramp invalidates the draft audit, including the
        // material continuations at the replaced cliff ports.
        bool materialChanged = false;
        if(!RestoreWetCliffFaces(stamped,addRamp ? nullptr : &checked,&materialChanged)){commitFailure=4;return false;}
        wchar_t debugPath[32768]={};const bool captureFailure=islandTarget && GetEnvironmentVariableW(L"RMG_CAPTURE_ISLAND_SHORE_FAILURE",debugPath,static_cast<DWORD>(std::size(debugPath)))>0;
        Snapshot unrepaired;if(captureFailure)unrepaired=stamped;
        timing.Begin(CoastBackshore);
        const bool riverBack = !narrowBank && contact && contact->river >= 0 && contact->bendStation < 0
            && contact->intoX + contact->intoY < 0;
        Snapshot beforeBackshore;
        if (riverBack) beforeBackshore = stamped;
        // The narrow bank can retain its new low apron if it already closes
        // the river. There is no need to rebuild the old beach in that gap.
        // An island already closed its native shore ports. Check the full
        // lower edge separately because a missing stretch may leave no
        // open port when both adjoining shore owners were replaced.
        const auto* currentProof = !addRamp && !materialChanged && !narrowBank ? &checked : nullptr;
        bool backshoreComplete = islandTarget
            || (narrowBank && FinishRiverBackApron(original, stamped, datum, WaterFillTile()));
        if (islandTarget && beforeIsland) {
            const auto gaps = IslandShoreGaps(stamped, *beforeIsland, datum);
            if (!gaps.empty()) {
                DiagLog("ISLAND-SHORE open cells=%zu first=%d,%d", gaps.size(), gaps.begin()->first, gaps.begin()->second);
                auto shore = stamped;
                RestoreLostCoastalShores(original, shore, seed, &audit, &backshoreComplete, requiredWet, &backshore,
                    currentProof, &gaps);
                backshoreComplete = backshoreComplete && IslandShoreGaps(shore, *beforeIsland, datum).empty();
                if (backshoreComplete) stamped = std::move(shore);
                else {
                    // Keep any useful lower apron. A larger abandoned strip
                    // can return to its original water only if the newly
                    // exposed faces still form a valid wet cliff and ramp.
                    auto wet = stamped;
                    const int trimmed = TrimIslandResidue(*beforeIsland, wet, datum, WaterFillTile(), wet.cells.size());
                    if (trimmed && IslandShoreGaps(wet, *beforeIsland, datum).empty() && RestoreWetCliffFaces(wet)) {
                        auto wetProof = Check(wet);
                        if (!closesDraft(wet, wetProof) && RepairCoastJoints(wet)) wetProof = Check(wet);
                        if (closesDraft(wet, wetProof)) {
                            stamped = std::move(wet);
                            backshoreComplete = true;
                        }
                    }
                }
                DiagLog("ISLAND-SHORE repaired=%d", backshoreComplete ? 1 : 0);
            }
        }
        if (!backshoreComplete && !islandTarget) {
            // A narrow apron attempt can modify this draft on its own.
            RestoreLostCoastalShores(original, stamped, seed, &audit, &backshoreComplete, requiredWet, &backshore, currentProof);
            if (!backshoreComplete && narrowBank)
                backshoreComplete = FinishRiverBackApron(original, stamped, datum, WaterFillTile());
        }
        if (!backshoreComplete && riverBack) {
            backshoreComplete = FinishRiverBackApron(original, stamped, datum, WaterFillTile());
            if (!backshoreComplete && FinishRiverBackApron(original, beforeBackshore, datum, WaterFillTile())) {
                stamped = std::move(beforeBackshore);
                backshoreComplete = true;
            }
        }
        if(!backshoreComplete){
            static bool captured=false;
            if(captureFailure && !captured) {
                const auto dump=[&](const Snapshot& local,const wchar_t* suffix) {
                    auto merged=whole;for(const auto& entry:local.cells)merged.cells.at(entry.first)=entry.second;
                    const std::wstring path=std::wstring(debugPath)+suffix;std::ofstream out(path.c_str());
                    out<<size_.mapWidth<<' '<<size_.mapHeight<<' '<<baseLevel_<<'\n';
                    for(const auto& entry:merged.cells) {
                        const auto& c=entry.second;const auto xy=entry.first;const size_t mark=static_cast<size_t>(xy.first+size_.workSide*xy.second);
                        out<<xy.first<<' '<<xy.second<<' '<<c.tile<<' '<<c.sub<<' '<<c.level<<' '<<c.ramp<<' '<<c.locked<<' '
                            <<(mark<decorativeTerrain_.size()?int(decorativeTerrain_[mark]):0)<<' '<<c.overlay<<' '<<c.overlayData<<'\n';
                    }
                };
                dump(unrepaired,L"-before.state");dump(stamped,L"-after.state");captured=true;
            }
            commitFailure=3;return false;
        }
        timing.Begin(CoastLocalProof);
        const auto finalProof=Check(stamped);
        if(!closesDraft(stamped, finalProof)){
            for(const auto& issue:finalProof.issues)if(issue.hard)DiagLog("COAST-COMMIT-AUDIT code=%s xy=%d,%d tile=%d other=%d",issue.code.c_str(),issue.x,issue.y,issue.tile,issue.otherTile);
            static bool captured=false;
            if(captureFailure && !captured) {
                const auto dump=[&](const Snapshot& local,const wchar_t* suffix) {
                    auto merged=whole;for(const auto& entry:local.cells)merged.cells.at(entry.first)=entry.second;
                    const std::wstring path=std::wstring(debugPath)+suffix;std::ofstream out(path.c_str());
                    out<<size_.mapWidth<<' '<<size_.mapHeight<<' '<<baseLevel_<<'\n';
                    for(const auto& entry:merged.cells) {
                        const auto& c=entry.second;const auto xy=entry.first;
                        out<<xy.first<<' '<<xy.second<<' '<<c.tile<<' '<<c.sub<<' '<<c.level<<' '<<c.ramp<<' '<<c.locked<<" 0 "<<c.overlay<<' '<<c.overlayData<<'\n';
                    }
                };
                dump(unrepaired,L"-proof-before.state");dump(stamped,L"-proof-after.state");captured=true;
            }
            commitFailure=4;return false;
        }
        if(islandTarget && !IslandRampAccess(stamped,floor,datum,islandX,islandY,islandMinimumLand)){commitFailure=5;return false;}
        if(!CoastalLowBackPlanesFit(original,stamped,placed,finalProof)){commitFailure=6;return false;}
        if(!PreservesLandAccess(original,stamped)){commitFailure=7;return false;}
        if (requiredWet && std::any_of(requiredWet->begin(), requiredWet->end(), [&](XY at) { return !WetAt(stamped, at, datum); })) {
            commitFailure = 12;
            return false;
        }
        if (!boundedFit && !WaterLandformsIntact(stamped)) {
            commitFailure = 8;
            return false;
        }
        for(const auto& e:original.cells)if(!original.shapes.count(e.second.tile) && !shoreFringe.count(e.first)) {
            const auto& c=stamped.cells.at(e.first);const auto s=stamped.shapes.find(c.tile);
            if(s!=stamped.shapes.end() && s->second.kind==Kind::Water)return false;
            if(s!=stamped.shapes.end() && s->second.kind==Kind::Shore) {
                const auto* f=FrameAt(s->second,c.sub);if(f && (f->terrain==9 || f->terrain==10))return false;
            }
        }
        if (contact && contact->river < 0) {
            contact->reclaimedWater.clear();
            for (const auto& at : floor) if (Surface(original, at, datum) == 2)
                contact->reclaimedWater.push_back(at);
            if (PeninsulaDepth(stamped, *contact) < contact->minimumLakeDepth) {commitFailure=10;return false;}
        }
        timing.Begin(CoastWaterProof);
        std::set<XY> channel;
        if (boundedFit) {
            // Every draft covers this same crop. Repaint that window in one
            // full snapshot instead of rebuilding the rest of the map.
            if (merged.cells.empty()) merged = whole;
            for (const auto& e : stamped.cells) merged.cells.at(e.first) = e.second;
            if (contact && contact->river >= 0) {
                channel = RiverChannel(merged, *contact);
                if (channel.empty()) {commitFailure=9;return false;}
            } else if (contact) {
                if (!readOriginalLake) {
                    const auto old = ConnectedWater(whole, contact->lakeSeed, datum);
                    contact->lakeWater.assign(old.begin(), old.end());
                    readOriginalLake = true;
                }
                if (!LakeSurfaceIntact(merged, *contact)) {commitFailure=9;return false;}
            }
        }
        int bankLength = 0;
        if (contact && contact->river >= 0) {
            // A draft with too short a wet run cannot be recovered by any
            // result of the whole-map connectivity checks.
            timing.Begin(CoastBankSpan);
            const auto wall = ContactWallFrames(merged, placed);
            const auto bank = CliffBankStations(merged, datum, contact->bendStation, contact->riverSections, channel, wall);
            bankLength = BankSpan(*contact, bank);
            if (bankLength < (std::max)(MinimumBankLength, contact->bankSpan)) {
                DiagLog("PLATEAU-CONTACT short bank river=%d station=%d side=%d span=%d", contact->river, contact->station, contact->bank, bankLength);
                commitFailure = 10;
                return false;
            }
            if (!contact->additionalBanks.empty()) {
                const auto network = ConnectedWater(merged, *channel.begin(), datum, nullptr, true);
                for (const auto& extra : contact->additionalBanks) {
                    const int other = AdditionalBankSpan(merged, datum, extra, wall, network);
                    if (other < MinimumBankLength) {
                        DiagLog("PLATEAU-CONTACT short river-wrap runs=%d+%d", bankLength, other);
                        commitFailure = 10;
                        return false;
                    }
                }
            }
            for (const auto& other : plateauWaterContacts_) {
                if (!OpposingBanks(*contact, other)) continue;
                const auto opposing = ReadRiverBankSections(merged, other);
                const int overlap = PairSpan(*contact, other, bank, opposing);
                const int minimumPair = contact->bendStation >= 0 && contact->bankSpan >= LongBankLength
                    && other.bankSpan >= LongBankLength ? LongBankLength : MinimumBankLength;
                if (overlap < minimumPair) { commitFailure = 11; return false; }
                DiagLog("PLATEAU-CONTACT valley river=%d stations=%d,%d overlap=%d",
                    contact->river, contact->station, other.station, overlap);
            }
        }
        if (boundedFit) {
            timing.Begin(CoastWholeProof);
            if (!auditedWhole) {
                wholeBaseline = Check(whole);
                auditedWhole = true;
            }
            if (!PreservesHardConstraints(whole, merged, wholeBaseline, Check(merged))
                || ((islandTarget || bridgeAnchor) && !WaterLandformsIntact(merged))) {
                commitFailure = 8;
                return false;
            }
            if ((contact || bridgeAnchor) && !PreservesLandAccess(whole, merged)) {commitFailure=13;return false;}
        }
        timing.Begin(CoastRecord);
        if (contact) {
            if (bankLength) {
                contact->bankSpan = bankLength;
                DiagLog("PLATEAU-CONTACT bank river=%d station=%d side=%d length=%d",
                    contact->river, contact->station, contact->bank, bankLength);
            }
            contact->wall = placed;
            if (!contact->plannedInland.empty()) {
                const std::set<XY> ordinary(contact->plannedInland.begin(), contact->plannedInland.end());
                for (const auto& piece : placed) {
                    const auto& shape = stamped.shapes.at(piece.tile);
                    if (shape.kind != Kind::Cliff) continue;
                    const bool besideOrdinary = std::any_of(shape.frames.begin(), shape.frames.end(), [&](const Frame& f) {
                        for (int d = 0; d < 4; ++d) {
                            if (ordinary.count({piece.x + f.x + DX[d], piece.y + f.y + DY[d]})) return true;
                        }
                        return false;
                    });
                    if (besideOrdinary) contact->ordinaryWall.push_back(piece);
                }
                if (contact->ordinaryWall.empty()) { commitFailure = 14; return false; }
            }
            for (const auto& e : stamped.cells) {
                const auto& old = original.cells.at(e.first);
                const auto& next = e.second;
                if (std::tie(old.tile, old.sub, old.level, old.ramp) == std::tie(next.tile, next.sub, next.level, next.ramp)) continue;
                contact->edits.push_back({e.first, old, next});
            }
            return !contact->edits.empty();
        }
        if(decorativeTerrain_.empty())decorativeTerrain_.resize(static_cast<size_t>(size_.workSide)*size_.workSide,0);
        for(const auto& e:stamped.cells) {
            const auto& old=original.cells.at(e.first);const auto& c=e.second;
            if(std::tie(old.tile,old.sub,old.level,old.ramp)==std::tie(c.tile,c.sub,c.level,c.ramp))continue;
            auto* cell=GetCellAt(e.first.first,e.first.second);cell->IsoTileTypeIndex=c.tile;cell->Height=static_cast<uint8_t>(c.sub);cell->Level=c.level;cell->SlopeIndex=static_cast<uint8_t>(c.ramp);
            const int mark = e.first.first + size_.workSide * e.first.second;
            decorativeTerrain_[mark] |= 32;
            WorkAt(e.first.first,e.first.second).Byte(69)=1;
        }
        connectionRefineValid_[0]=connectionRefineValid_[1]=false;
        return true;
    };
    struct DeferredCoast {Snapshot scene;std::vector<Placement> placed;std::set<XY> floor;int datum=0,ramps=0,score=1000000;unsigned seed=0;};
    DeferredCoast deferred;
    const auto remember=[&](const Snapshot& scene,const Audit& proof,const std::vector<Placement>& placed,const std::set<XY>& floor,
                            int datum,unsigned seed,int ramps) {
        if(islandTarget || contact || deferred.score==0)return;
        if(!std::all_of(proof.issues.begin(),proof.issues.end(),[](const Issue& i) {
            return !i.hard || i.code=="shore_port" || i.code=="shore_land_side" || i.code=="shore_sand_in_water"
                || i.code=="water_cliff_water_side" || i.code=="cliff_shore_clearance"
                || i.code=="incomplete_image" || i.code=="effective_cell_overlap";
        }))return;
        const int score=proof.HardErrors()+(config_.connectivity && !ramps?10:0);
        if(score<deferred.score)deferred={scene,placed,floor,datum,ramps,score,seed};
    };
    std::map<Key,std::pair<int,int>> portMap;
    for(size_t id=0;id<audit.pieces.size();++id) {
        const auto& p=audit.pieces[id];const auto& s=original.shapes.at(p.tile);
        if(!p.complete || s.kind!=Kind::Shore)continue;
        for(int end=0;end<2;++end)portMap[KeyOf(At(p,s.ports[end]))]={static_cast<int>(id),end};
    }
    std::set<int> visited;std::vector<std::vector<int>> coasts;
    for(size_t root=0;root<audit.pieces.size();++root) {
        const auto& shape=original.shapes.at(audit.pieces[root].tile);
        if(shape.kind!=Kind::Shore || visited.count(static_cast<int>(root)))continue;
        std::vector<int> line;int id=static_cast<int>(root),incoming=0;
        while(id>=0 && !visited.count(id)) {
            visited.insert(id);line.push_back(id);const auto& p=audit.pieces[id];const auto& s=original.shapes.at(p.tile);
            const auto found=portMap.find(KeyOf(Across(At(p,s.ports[incoming^1]))));
            if(found==portMap.end())break;id=found->second.first;incoming=found->second.second;
        }
        if(line.size()>=6) {
            if(islandTarget) {
                int nearest=1000000;
                for(int pieceId:line) {
                    const auto& p=audit.pieces[pieceId];
                    nearest=(std::min)(nearest,(p.x-islandX)*(p.x-islandX)+(p.y-islandY)*(p.y-islandY));
                }
                if(nearest>25*25)continue;
            }
            coasts.push_back(std::move(line));
        }
    }
    if (contact) {
        coasts.erase(std::remove_if(coasts.begin(), coasts.end(), [&](const auto& coast) {
            return std::none_of(coast.begin(), coast.end(), [&](int id) {
                const auto& p = audit.pieces[id];
                return p.datum == contact->datum && XY{p.x, p.y} == contact->shore;
            });
        }), coasts.end());
        // A planned river reach already has measured sections. Its anchor
        // can be in a short shoreline fragment at a fork or cliff cut.
        if (coasts.empty() && contact->river >= 0) {
            for (size_t i = 0; i < audit.pieces.size(); ++i) {
                const auto& piece = audit.pieces[i];
                if (piece.complete && piece.datum == contact->datum && XY{piece.x, piece.y} == contact->shore
                    && original.shapes.at(piece.tile).kind == Kind::Shore) {
                    coasts.push_back({static_cast<int>(i)});
                    break;
                }
            }
        }
    }
    if(bridgeAnchor && !coasts.empty()) {
        const auto gap=[&](const std::vector<int>& coast) {
            int best=1000000;for(int id:coast){const auto& p=audit.pieces[id];best=(std::min)(best,std::abs(p.x-bridgeAnchor->x)+std::abs(p.y-bridgeAnchor->y));}
            return best;
        };
        const auto nearest=std::min_element(coasts.begin(),coasts.end(),[&](const auto& a,const auto& b){return gap(a)<gap(b);});
        if(gap(*nearest)>9)return 0;
        auto chosen=std::move(*nearest);coasts.clear();coasts.push_back(std::move(chosen));
    }
    if(islandTarget && coasts.size()>1) {
        const auto distance=[&](const std::vector<int>& coast) {
            int best=1000000;
            for(int id:coast) {
                const auto& p=audit.pieces[id];
                best=(std::min)(best,(p.x-islandX)*(p.x-islandX)+(p.y-islandY)*(p.y-islandY));
            }
            return best;
        };
        const auto nearest=std::min_element(coasts.begin(),coasts.end(),[&](const auto& a,const auto& b){return distance(a)<distance(b);});
        auto chosen=std::move(*nearest);coasts.clear();coasts.push_back(std::move(chosen));
    }
    const auto riverAt=[&](int x,int y) {
        for(int yy=-2;yy<=2;++yy)for(int xx=-2;xx<=2;++xx) {
            const int px=x+xx,py=y+yy;if(px<0 || py<0 || px>=size_.workSide || py>=size_.workSide)continue;
            const size_t index=px+size_.workSide*py;if(index<riverChannelMask_.size() && riverChannelMask_[index])return true;
        }
        return false;
    };
    const auto riverContact=[&](const std::vector<int>& coast) {
        int count=0;for(int id:coast){const auto& p=audit.pieces[id];count+=riverAt(p.x,p.y);}return count;
    };
    std::sort(coasts.begin(),coasts.end(),[&](const auto& a,const auto& b){
        const int ca=riverContact(a),cb=riverContact(b);if((ca>0)!=(cb>0))return ca>0;
        return CoordHash(a.front(),static_cast<int>(a.size()),config_.mapRngSeed)<CoordHash(b.front(),static_cast<int>(b.size()),config_.mapRngSeed);
    });
    int built=0,attempts=0;
    using PlacementKey=std::tuple<int,int,int,int>;
    std::map<std::pair<int,int>,std::set<std::vector<PlacementKey>>> seenCandidates;
    std::map<std::tuple<int,int,size_t>,int> fastSpent;
    const int firstPhase = fastSearch ? 0 : 1;
    constexpr int lastPhase = 2;
    for (int searchPhase = firstPhase; searchPhase < lastPhase && built < quota; ++searchPhase)
    for(const auto& coast:coasts)for(int variation=0;variation<(contact?1:bridgeAnchor?3:8) && built<quota;++variation) {
        timing.Begin(CoastOutline);
        const unsigned seed=CoordHash(coast.front(),variation,config_.mapRngSeed^0xC0457u);
        const int datum=contact?contact->datum:audit.pieces[coast.front()].datum;
        if(bridgeAnchor && datum!=bridgeAnchor->datum)continue;
        // A share of the actual coast determines reach. There is no fixed
        // maximum contact length; large coastlines can form long cliff runs.
        const unsigned fractions[]={25+seed%76,70,15,100,35,10,50,85};
        const size_t count=(std::min)(coast.size(),(std::max)(size_t(4),coast.size()*fractions[variation]/100));
        bool closed=false;
        for(const auto& e:original.shapes.at(audit.pieces[coast.front()].tile).ports) {
            const auto n=portMap.find(KeyOf(Across(At(audit.pieces[coast.front()],e))));
            closed|=n!=portMap.end() && n->second.first==coast.back();
        }
        size_t begin=(seed>>8)%(closed?coast.size():coast.size()-count+1);
        std::vector<size_t> riverSections;
        for(size_t n=0;n<coast.size();++n){const auto& p=audit.pieces[coast[n]];if(riverAt(p.x,p.y))riverSections.push_back(n);}
        if(!riverSections.empty()) {
            const size_t center=riverSections[(seed>>8)%riverSections.size()];
            begin=closed?(center+coast.size()-count/2)%coast.size():(std::min)(coast.size()-count,center>count/2?center-count/2:0);
        }
        const int sizeClass=(seed>>16)%5;
        const int reach=sizeClass<2?6+static_cast<int>((seed>>10)%8):sizeClass<4?14+static_cast<int>((seed>>10)%14):28+static_cast<int>((seed>>10)%29);
        std::set<XY> desired;
        if(islandTarget)for(size_t n=0;n<count;++n) {
            const auto& p=audit.pieces[coast[(begin+n)%coast.size()]];const auto& s=original.shapes.at(p.tile);
            for(const auto& e:s.ports) {
                const int nx=e.dir%2?0:(e.side==1?-1:1),ny=e.dir%2?(e.side==1?-1:1):0;
                int depth=0;
                for(int v=1;v<=reach+12;++v) {
                    const int mask=Surface(original,{p.x+e.x+nx*v,p.y+e.y+ny*v},datum);
                    if(mask!=1 && mask!=3)break;depth=v;
                }
                const int width=(std::min)(depth-2,(std::max)(6,reach+ShapeNoise(p.x+e.x,p.y+e.y,24,seed)/32));
                if(width<4)continue;
                // Preserve the compact low island's actual ramp-kit space
                // and its eighty-cell upper plane.
                for(int v=0;v<=width;++v)for(int u=-2;u<=2;++u) {
                    const XY xy{p.x+e.x+nx*v+DX[e.dir]*u,p.y+e.y+ny*v+DY[e.dir]*u};
                    const int mask=Surface(original,xy,datum);if(mask==1 || mask==3)desired.insert(xy);
                }
            }
        }
        // Shore contact chooses the location, never the inland outline.
        // Extruding every turn of the shore made a second, uniformly winding
        // coastline on land. Use the same macro field and local displacement
        // as inland massifs, then let real water clip its wet side.
        if(!contact && (!islandTarget || (sizeClass>=2 && !desired.empty()))) {
            const auto& p=audit.pieces[coast[(begin+count/2)%coast.size()]];
            const auto& shape=original.shapes.at(p.tile);const auto e=shape.ports.front();
            const int nx=e.dir%2?0:(e.side==1?-1:1),ny=e.dir%2?(e.side==1?-1:1):0;
            const int rx=(std::max)(12,reach+4),ry=(std::max)(12,reach*3/4),width=2*rx+3;
            const auto contour=PlateauContour(rx,ry,1,seed^0x1A51Fu);
            const int cx=p.x+e.x+nx*reach/3,cy=p.y+e.y+ny*reach/3;
            for(int y=-ry;y<=ry;++y)for(int x=-rx;x<=rx;++x)if(contour[x+rx+1+(y+ry+1)*width]) {
                const XY xy{cx+x,cy+y};const int mask=Surface(original,xy,datum);if(mask==1 || mask==3)desired.insert(xy);
            }
        }
        if (islandTarget && searchPhase == 0) {
            const auto kit = std::find_if(arts.begin(), arts.end(), [&](const Art& art) {
                return art.ramp && art.shape.slot == 101 + preferredRampKit;
            });
            if (kit != arts.end()) {
                const auto& port = kit->shape.ports.front();
                const int outward = port.side == 1 ? 1 : -1;
                const int dx = port.dir % 2 ? 0 : outward;
                const int dy = port.dir % 2 ? outward : 0;
                for (auto it = desired.begin(); it != desired.end();) {
                    const auto at = *it;
                    const bool rampSide = (at.first - islandX) * dx + (at.second - islandY) * dy >= 0;
                    const XY approach{at.first + 2 * dx, at.second + 2 * dy};
                    // Leave flat lower land on the side selected for the
                    // ramp. The other sides can still meet the actual coast.
                    if (rampSide && Surface(original, approach, datum) != 1) it = desired.erase(it);
                    else ++it;
                }
            }
        }
        if (contact) {
            desired = std::set<XY>(contact->outline.begin(), contact->outline.end());
            for (const auto at : retainedRiverBed) desired.erase(at);
        }
        if(bridgeAnchor) {
            desired.clear();const auto& h=*bridgeDirection;
            const int cx=bridgeAnchor->x+h.entryX,cy=bridgeAnchor->y+h.entryY;
            const int reach=variation==0?18:variation==1?15:13,halfWidth=variation==0?9:variation==1?7:6;
            for(int depth=-1;depth<=reach;++depth)for(int lateral=-halfWidth;lateral<=halfWidth;++lateral) {
                const int width=(std::min)({halfWidth,3+depth,reach-depth+1});
                if(std::abs(lateral)>width)continue;
                const int bend=variation?((std::min)(5,(std::max)(0,depth)/2))*(variation==1?1:-1):0;
                const int across=lateral+bend;
                const XY xy{cx-h.dx*depth+h.dy*across,cy-h.dy*depth+h.dx*across};
                const int mask=Surface(original,xy,datum);
                if(mask==1)desired.insert(xy);
                else if(mask==3) {
                    const auto& cell=original.cells.at(xy);const auto* frame=FrameAt(original.shapes.at(cell.tile),cell.sub);
                    if(frame && frame->terrain==14)desired.insert(xy);
                }
            }
        }
        if(desired.size()<35)continue;
        // One plateau follows one connected height field. Small land pockets
        // separated by old cliffs or a narrow bay are independent candidates.
        std::set<XY> remaining=desired;std::vector<XY> largest;int components=0;
        while(!remaining.empty()) {
            std::vector<XY> group{*remaining.begin()};remaining.erase(remaining.begin());++components;
            for(size_t q=0;q<group.size();++q)for(int d=0;d<4;++d) {
                const XY next{group[q].first+DX[d],group[q].second+DY[d]};if(remaining.erase(next))group.push_back(next);
            }
            if (tracedBank) {
                if (std::find(group.begin(), group.end(), contact->core) != group.end()) {
                    largest = std::move(group);
                    break;
                }
            } else if(group.size()>largest.size())largest=std::move(group);
        }
        desired=std::set<XY>(largest.begin(),largest.end());if(desired.size()<35)continue;
        int left=desired.begin()->first,right=left,top=desired.begin()->second,bottom=top;
        std::set<XY> edge;
        for(const auto xy:desired) {
            left=(std::min)(left,xy.first);right=(std::max)(right,xy.first);top=(std::min)(top,xy.second);bottom=(std::max)(bottom,xy.second);
            for(int d=0;d<4;++d)if(!desired.count({xy.first+DX[d],xy.second+DY[d]})){edge.insert(xy);break;}
        }
        left-=3;right+=3;top-=3;bottom+=3;
        const int fieldWidth=right-left+1,fieldHeight=bottom-top+1;
        const bool rearContact = contact && !intoLake && !multipleBanks && !tracedBank
            && contact->intoX + contact->intoY < 0;
        const auto along = [&](XY xy) { return contact->intoX ? xy.second : xy.first; };
        int contactBegin = 0, contactEnd = 0;
        if (rearContact) {
            contactBegin = contactEnd = along(contact->shore);
            for (const auto& xy : contact->bankEdges) {
                contactBegin = (std::min)(contactBegin, along(xy));
                contactEnd = (std::max)(contactEnd, along(xy));
            }
        }
        const auto canRaise = [&](XY xy, int surface) {
            if (retainedRiverBed.count(xy)) return false;
            if (rearContact && surface == 3 && (along(xy) < contactBegin - 1 || along(xy) > contactEnd + 1)) return false;
            return surface == 1 || surface == 3 || (contact && surface == 2 && desired.count(xy));
        };
        std::vector<uint8_t> surfaces(static_cast<size_t>(fieldWidth)*fieldHeight),wanted(surfaces.size());
        for(int y=top;y<=bottom;++y)for(int x=left;x<=right;++x) {
            const size_t index=x-left+fieldWidth*(y-top);
            int mask=Surface(original,{x,y},datum);
            if(bridgeAnchor && mask==3) {
                const auto& cell=original.cells.at({x,y});const auto* frame=FrameAt(original.shapes.at(cell.tile),cell.sub);
                if(frame && (frame->terrain==9 || frame->terrain==10))mask=2;
            }
            surfaces[index]=static_cast<uint8_t>(mask);wanted[index]=desired.count({x,y})!=0;
        }
        const auto indexAt = [&](XY at) {
            if (at.first < left || at.first > right || at.second < top || at.second > bottom) return -1;
            return at.first - left + fieldWidth * (at.second - top);
        };
        const auto surfaceAt=[&](XY xy) {const int at=indexAt(xy);return at<0?0:int(surfaces[at]);};
        const auto wantedAt=[&](XY xy) {const int at=indexAt(xy);return at>=0 && wanted[at];};
        std::vector<int> distance(surfaces.size(), -1);
        std::vector<XY> queue(edge.begin(), edge.end());
        queue.reserve(surfaces.size());
        for (const auto xy : edge) distance[indexAt(xy)] = 0;
        for (size_t i = 0; i < queue.size(); ++i) {
            const auto xy = queue[i];
            const int cost = distance[indexAt(xy)];
            for(int d=0;d<4;++d) {
                const XY next{xy.first+DX[d],xy.second+DY[d]};
                const int at = indexAt(next);
                if (at < 0 || distance[at] >= 0) continue;
                distance[at] = cost + 1;
                queue.push_back(next);
            }
        }
        const auto distanceToOutline = [&](XY at) {
            const int index = indexAt(at);
            return index < 0 ? (std::numeric_limits<int>::max)() : distance[index];
        };
        if (bend) {
            int stationsNearOutline = 0;
            for (const auto& section : contact->riverSections) {
                if (distanceToOutline(StationPoint(section, section.toBank)) <= 5) ++stationsNearOutline;
            }
            DiagLog("PLATEAU-BEND-FLOOR side=%d clear=%zu stations-near=%d/%zu bounds=%d,%d-%d,%d",
                contact->bank, desired.size(), stationsNearOutline, contact->riverSections.size(), left, top, right, bottom);
        }
        using Piece = CoastalPiece;
        std::vector<Piece> path;
        std::vector<uint8_t> occupied(surfaces.size());
        const auto markOccupied = [&](const Piece& piece, bool mark) {
            for (const auto& frame : arts[piece.art].shape.frames) {
                const int at = indexAt({piece.p.x + frame.x, piece.p.y + frame.y});
                if (at >= 0) occupied[at] = mark;
            }
        };
        int budget=0,totalWork=0,maxDepth=0,loops=0,noRamp=0,badFloor=0,badJoin=0,badAudit=0,badAccess=0,joinCalls=0,duplicates=0;
        int crossed=0,blockedFloor=0,smallFloor=0,maxFloor=0;bool committed=false;
        bool savedDisconnectedBed = false;
        bool fastPass=false;int dominated=0;
        using SearchState=std::tuple<Key,int,int,int,bool,int>;
        std::map<SearchState,size_t> bestLength;
        const int outline = variation + (islandTarget && searchPhase == 0 ? 8 : 0);
        auto& closedCandidates=seenCandidates[{coast.front(),outline}];
        std::vector<int8_t> fixedFits(arts.size()*surfaces.size(),-1);
        const auto fitsShoreMate = [&](const Shape& wall, int x, int y, const Port& port,
                                      const std::set<XY>* blocked = nullptr, const ShoreRules* rules = nullptr) {
            const auto mates = usableShoreMates.find(shoreMateKey(wall, x, y, port));
            if (mates == usableShoreMates.end()) return false;
            for (const auto& mate : mates->second) {
                const bool fits = std::all_of(mate.art->frames.begin(), mate.art->frames.end(), [&](const Frame& frame) {
                    const XY at{x + mate.dx + frame.x, y + mate.dy + frame.y};
                    const int surface = Surface(original, at, datum);
                    const bool changesSurface = frame.terrain == 14 ? surface == 2 && !narrowBank : surface == 1;
                    if (!surface || (changesSurface && !shoreFringe.count(at))) return false;
                    return (!blocked || !blocked->count(at)) && (!rules || ShoreSurfaceFits(*rules, at, frame.terrain));
                });
                if (fits) return true;
            }
            return false;
        };
        const auto headlandJointCost = [&](const Shape& shape, const Placement& at) {
            if (!intoLake || shape.kind != Kind::WaterCliff || shape.slot <= 22) return 0;
            for (const auto& port : shape.ports) {
                if (port.domain != Domain::Shore) continue;
                const auto end = At(at,port);
                if (existingShorePorts.count(KeyOf(Across(end))) || fitsShoreMate(shape,at.x,at.y,end)) continue;
                // Prefer a mouth with a usable shoreline before searching
                // the inland return. A later back face or retile can still
                // complete other mouths, so this only changes route order.
                return 160;
            }
            return 0;
        };
        const auto fixedFit=[&](const Art& a,int x,int y) {
            if(bridgeAnchor && a.shape.tile==bridgeAnchor->tile && (x!=bridgeAnchor->x || y!=bridgeAnchor->y))return false;
            const bool pureBack=islandTarget && a.shape.kind==Kind::Cliff
                && std::all_of(a.shape.ports.begin(),a.shape.ports.end(),[](const Port& port){return port.domain==Domain::Cliff && port.side==2;});
            if(!islandTarget && a.shape.kind==Kind::WaterCliff && a.shape.slot>=23)for(const auto& e:a.shape.ports)if(e.domain==Domain::Shore) {
                const auto end=At({x,y,0,datum,true},e);
                bool shore=surfaceAt({end.x,end.y})==3;
                for(int d=0;d<4;++d)shore|=surfaceAt({end.x+DX[d],end.y+DY[d]})==3;
                if (!shore && !(narrowBank && shoreFringe.count({end.x, end.y}))) return false;
                // Native W25/W26 and related transitions carry a third port
                // that needs a complete, non-overlapping shore template.
                if (localShoreJoints && !fitsShoreMate(a.shape, x, y, end)) return false;
                if (rearContact && !WetAt(original, {end.x, end.y}, datum)) {
                    const auto mate = Across(end);
                    const int low = end.side == 1 ? 1 : -1;
                    const int lx = end.dir % 2 ? 0 : low, ly = end.dir % 2 ? low : 0;
                    if (!WetAt(original, {mate.x + lx, mate.y + ly}, datum)
                        && !WetAt(original, {mate.x + 2*lx, mate.y + 2*ly}, datum)) return false;
                }
            }
            for(const auto& f:a.shape.frames) {
                const XY xy{x+f.x,y+f.y};const int mask=surfaceAt(xy);
                if(!mask || xy.first<left || xy.first>right || xy.second<top || xy.second>bottom)return false;
                if (retainedRiverBed.count(xy)
                    && !(a.shape.kind == Kind::WaterCliff && f.z == 0
                        && (f.terrain == 9 || f.terrain == 10 || (a.shape.slot >= 23 && f.terrain == 14)))) return false;
                if(bridgeAnchor && bridgeDirection->slot!=2 && bridgeDirection->slot!=5) {
                    if(mask!=1)return false;
                    for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx) {
                        const auto nearby=original.cells.find({xy.first+dx,xy.second+dy});if(nearby==original.cells.end())return false;
                        const auto art=original.shapes.find(nearby->second.tile);
                        if(art!=original.shapes.end() && (art->second.kind==Kind::Water || art->second.kind==Kind::Shore))return false;
                    }
                }
                if ((f.z > 0 || (rearContact && mask == 3)) && !canRaise(xy, mask)) return false;
                if ((rearContact || localShoreJoints) && f.z == 0 && a.shape.slot <= 22
                    && (a.shape.kind == Kind::Cliff || a.shape.kind == Kind::WaterCliff)) {
                    // A back-wall return can turn into a visible face. Its
                    // apron must already agree with the selected material;
                    // otherwise the repair pass wets the whole inland face.
                    const bool wet = a.shape.kind == Kind::WaterCliff;
                    int lowSides = 0;
                    for (const auto& port : a.shape.ports) if (port.domain == Domain::Cliff && port.side == 1)
                        lowSides |= 1 << (port.dir % 2 ? 2 : 1);
                    for (int d = 0; d < 4; ++d) {
                        const XY foot{xy.first + DX[d], xy.second + DY[d]};
                        const bool occupiedByImage = std::any_of(a.shape.frames.begin(), a.shape.frames.end(), [&](const Frame& q) {
                            return x + q.x == foot.first && y + q.y == foot.second;
                        });
                        if (occupiedByImage) continue;
                        if (!wet && (lowSides & (1 << d)) && WetAt(original, foot, datum)) return false;
                        if (wet && surfaceAt(foot) == 1 && !shoreFringe.count(foot)
                            && !(narrowBank && wantedAt(foot))) return false;
                    }
                }
                if (a.ramp && mask != 1) {
                    // An island ramp may reuse an existing dry shore
                    // subframe. The whole shore owner is rejoined on commit.
                    if (!islandTarget || mask != 3) return false;
                    const auto& c = original.cells.at(xy);
                    const auto* old = FrameAt(original.shapes.at(c.tile), c.sub);
                    if (!old || old->terrain != 14) return false;
                }
                if (a.ramp && !islandTarget && shoreFringe.count(xy)) return false;
                if(pureBack && mask==3)return false;
                const bool mayShiftShore = narrowBank && shoreFringe.count(xy);
                if(f.z==0 && a.shape.kind==Kind::WaterCliff && a.shape.slot<=22 && mask==1 && !mayShiftShore)return false;
                if(f.z==0 && a.shape.kind==Kind::WaterCliff && a.shape.slot<=22 && mask==3) {
                    const auto& c=original.cells.at(xy);const auto* old=FrameAt(original.shapes.at(c.tile),c.sub);
                    if (!old) return false;
                    if (old->terrain != 9 && old->terrain != 10) {
                        // Move the toe within an existing complete shoreline
                        // image if that dry frame already has wet frontage.
                        bool alongWater = false;
                        if (localShoreJoints && old->terrain == 14) for (int d = 0; d < 4; ++d)
                            alongWater |= WetAt(original, {xy.first + DX[d], xy.second + DY[d]}, datum);
                        if (!alongWater && !mayShiftShore) return false;
                    }
                }
                if(f.z==0 && a.shape.kind==Kind::Cliff && a.shape.slot<=22 && mask==2)return false;
                if(f.z==0 && a.shape.kind==Kind::Cliff && a.shape.slot<=22 && mask==3) {
                    const auto& c=original.cells.at(xy);const auto* old=FrameAt(original.shapes.at(c.tile),c.sub);
                    if(old && (old->terrain==9 || old->terrain==10))return false;
                }
                if(a.shape.kind==Kind::WaterCliff && a.shape.slot>=23 && !mayShiftShore
                    && ((f.terrain==14 && mask==2) || (f.terrain==10 && mask==1)))return false;
            }
            return true;
        };
        const auto fit=[&](const Art& a,int x,int y) {
            if(x<left || x>right || y<top || y>bottom)return false;
            const size_t index=static_cast<size_t>(&a-arts.data())*surfaces.size()+x-left+fieldWidth*(y-top);
            auto& cached=fixedFits[index];
            if(cached<0)cached=fixedFit(a,x,y)?1:0;
            if(!cached)return false;
            for (const auto& f : a.shape.frames) {
                const int at = indexAt({x + f.x, y + f.y});
                if (at >= 0 && occupied[at]) return false;
            }
            return true;
        };
        const auto portMismatch=[&](const Art& a,int x,int y) {
            int mismatch=0;
            for(const auto& e:a.shape.ports)if(e.domain==Domain::Cliff) {
                const int nx=e.dir%2?0:(e.side==1?-1:1),ny=e.dir%2?(e.side==1?-1:1):0;
                const double px=x+e.x+.5*DX[e.dir],py=y+e.y+.5*DY[e.dir];
                const XY high{static_cast<int>(std::round(px+nx*.75)),static_cast<int>(std::round(py+ny*.75))};
                const XY low{static_cast<int>(std::round(px-nx*.75)),static_cast<int>(std::round(py-ny*.75))};
                mismatch+=!wantedAt(high);mismatch+=wantedAt(low);
            }
            return mismatch;
        };
        std::set<XY> toeReservation;
        ShoreCliffConflict shoreRoom;
        std::vector<XY> rejectedShorePorts;
        int blockedShoreDrafts = 0;
        int blockedWetJoints = 0;
        int unreachableShoreDrafts = 0;
        int insufficientBankSpan = 0;
        const auto rememberShorePorts = [&](const Audit& proof) {
            if (intoLake) for (const auto& issue : proof.issues)
                if (issue.hard && issue.code == "shore_port") rejectedShorePorts.emplace_back(issue.x, issue.y);
        };
        const auto submit=[&]()->bool {
            CoastTiming::Step submitTiming(timing, CoastFloor);
            rejectedShorePorts.clear();
            int ramps=0,wet=0;bool touchesCoast=false;std::vector<std::pair<double,double>> polygon;
            int wetWalls = 0, dryWalls = 0;
            std::vector<Placement> placed;std::set<XY> frames;
            for(const auto& p:path) {
                const auto& a=arts[p.art];ramps+=a.ramp;wet+=a.shape.kind==Kind::WaterCliff;
                wetWalls += a.shape.kind == Kind::WaterCliff && a.shape.slot <= 22;
                dryWalls += a.shape.kind == Kind::Cliff;
                const auto& e=a.shape.ports[p.in^1];
                polygon.emplace_back(p.p.x+e.x+0.5*DX[e.dir],p.p.y+e.y+0.5*DY[e.dir]);
                for(const auto& f:a.shape.frames){frames.emplace(p.p.x+f.x,p.p.y+f.y);touchesCoast|=Surface(original,{p.p.x+f.x,p.p.y+f.y},datum)==3;}
                for(auto q:a.parts){q.x+=p.p.x;q.y+=p.p.y;q.datum=datum;placed.push_back(q);}
            }
            ++loops;
            if(deduplicate) {
                std::vector<PlacementKey> key;key.reserve(placed.size());
                for(const auto& p:placed)key.emplace_back(p.x,p.y,p.tile,p.datum);
                std::sort(key.begin(),key.end());
                if(!closedCandidates.insert(std::move(key)).second){++duplicates;return false;}
            }
            if((!touchesCoast && !bridgeAnchor) || (islandTarget && !wet)){++noRamp;return false;}
            if (contact && (dryWalls < 2 || (intoLake && wetWalls < 2))) return false;
            if (contact && contact->river >= 0) {
                // The shore and ramp passes can remove wall frames from
                // consideration, but cannot extend this ring into a section it
                // misses. Use the most generous possible wet contact first.
                std::set<int> touched;
                for (const auto& section : contact->riverSections) {
                    for (int offset = 0; offset <= section.toBank + 3; ++offset) {
                        if (!frames.count(StationPoint(section, offset))) continue;
                        touched.insert(section.station);
                        break;
                    }
                }
                if (BankSpan(*contact, touched) < (std::max)(MinimumBankLength, contact->bankSpan)) {
                    ++insufficientBankSpan;
                    return false;
                }
            }
            const auto cross=[](const auto& a,const auto& b,const auto& c){return (b.first-a.first)*(c.second-a.second)-(b.second-a.second)*(c.first-a.first);};
            const auto on=[](const auto& a,const auto& b,const auto& c){return c.first>=(std::min)(a.first,b.first) && c.first<=(std::max)(a.first,b.first) && c.second>=(std::min)(a.second,b.second) && c.second<=(std::max)(a.second,b.second);};
            for(size_t i=0;i<polygon.size();++i)for(size_t j=i+2;j<polygon.size();++j) {
                if(i==0 && j+1==polygon.size())continue;
                const auto& a=polygon[i];const auto& b=polygon[(i+1)%polygon.size()];const auto& c=polygon[j];const auto& d=polygon[(j+1)%polygon.size()];
                const double ac=cross(a,b,c),ad=cross(a,b,d),ca=cross(c,d,a),cb=cross(c,d,b);
                if((ac*ad<0 && ca*cb<0) || (!ac && on(a,b,c)) || (!ad && on(a,b,d)) || (!ca && on(c,d,a)) || (!cb && on(c,d,b))){
                    if (bend && !badFloor) DiagLog("PLATEAU-BEND-FLOOR crossed wall segments=%zu,%zu",i,j);
                    ++badFloor;++crossed;return false;
                }
            }
            std::set<XY> floor;int overlap=0, openWaterRaised=0;
            double minX = polygon.front().first, maxX = minX;
            double minY = polygon.front().second, maxY = minY;
            for (const auto& point : polygon) {
                minX = (std::min)(minX, point.first);
                maxX = (std::max)(maxX, point.first);
                minY = (std::min)(minY, point.second);
                maxY = (std::max)(maxY, point.second);
            }
            // Only cells inside this ring can enter its floor, even when
            // the search window contains an entire lake or river bend.
            const int floorLeft = (std::max)(left, static_cast<int>(std::ceil(minX)));
            const int floorRight = (std::min)(right, static_cast<int>(std::floor(maxX)));
            const int floorTop = (std::max)(top, static_cast<int>(std::ceil(minY)));
            const int floorBottom = (std::min)(bottom, static_cast<int>(std::floor(maxY)));
            for(int y=floorTop;y<=floorBottom;++y)for(int x=floorLeft;x<=floorRight;++x)if(!frames.count({x,y}) && Inside(polygon,x,y)) {
                const int mask=surfaceAt({x,y});
                if(!canRaise({x,y},mask)){
                    if (bend && !badFloor) DiagLog("PLATEAU-BEND-FLOOR blocked=%d,%d surface=%d",x,y,mask);
                    ++badFloor;++blockedFloor;return false;
                }
                openWaterRaised += mask == 2;
                floor.emplace(x,y);overlap+=desired.count({x,y})!=0;
            }
            if (contact) {
                int dryRetained = 0, wetDepth = 0;
                for (const auto& xy : contact->dryCore) dryRetained += floor.count(xy) != 0;
                for (const auto& xy : floor) {
                    if (surfaceAt(xy) != 2) continue;
                    const XY next{xy.first + contact->intoX, xy.second + contact->intoY};
                    wetDepth += floor.count(next) && surfaceAt(next) == 2;
                }
                // A straight reach of N reclaimed cells needs at least N-1
                // water-to-water pairs before any shore joins are tried.
                if (!floor.count(contact->core) || dryRetained < 16
                    || (intoLake && (openWaterRaised < 2 || !wetDepth || wetDepth + 1 < contact->minimumLakeDepth))) {
                    if (bend && !badFloor) DiagLog("PLATEAU-BEND-FLOOR core=%d retained=%d",floor.count(contact->core) != 0,dryRetained);
                    ++badFloor;
                    return false;
                }
            }
            if (contact && !contact->plannedInland.empty()) {
                const auto attached = MeasureContactInland(*contact, floor);
                if (attached < MinimumFusionWidth) {
                    DiagLog("PLATEAU-FUSION height refit dry floor area=%zu core=%d width=%d", floor.size(),
                        floor.count(contact->inlandCore) != 0, attached);
                    ++badFloor;
                    return false;
                }
                contact->fusionWidth = attached;
            }
            maxFloor=(std::max)(maxFloor,static_cast<int>(floor.size()));
            if(floor.size()<static_cast<size_t>(islandTarget?islandMinimumLand:config_.connectivity?48:24) || overlap*5<static_cast<int>(desired.size())){++badFloor;++smallFloor;return false;}
            std::set<XY> changed = frames;
            changed.insert(floor.begin(), floor.end());
            if (islandTarget || (intoLake && shoreRoom.searched)) {
                // Headlands can learn a shore corridor from the first
                // failed draft. Once that has been tried, and for islands
                // from the start, reject a ring that blocks every shore mate.
                std::set<Key> newEnds;
                for (const auto& piece : placed) for (const auto& port : original.shapes.at(piece.tile).ports)
                    if (port.domain == Domain::Shore) newEnds.insert(KeyOf(At(piece, port)));
                for (const auto& piece : placed) {
                    const auto& shape = original.shapes.at(piece.tile);
                    for (const auto& port : shape.ports) {
                        if (port.domain != Domain::Shore) continue;
                        const auto end = At(piece, port);
                        const auto mate = Across(end);
                        const auto cell = original.cells.find({mate.x, mate.y});
                        if (cell == original.cells.end() || existingShorePorts.count(KeyOf(mate))
                            || newEnds.count(KeyOf(mate)) || cell->second.level == mate.datum + 4
                            || fitsShoreMate(shape, piece.x, piece.y, end, &changed)
                            || std::any_of(placed.begin(), placed.end(), [&](const Placement& wall) {
                                return ShoreCanEndAtBack(original.shapes.at(wall.tile), wall, end);
                            })) continue;
                        rejectedShorePorts.emplace_back(end.x, end.y);
                        ++blockedShoreDrafts;
                        ++unreachableShoreDrafts;
                        ++badJoin;
                        return false;
                    }
                }
            }
            timing.Begin(CoastStamp);
            auto trial = original;
            std::set<int> removed;
            for (const auto at : changed) {
                const auto owner = shoreOwners.find(at);
                if (owner != shoreOwners.end()) removed.insert(owner->second);
            }
            for (const int id : removed) {
                const auto& p=audit.pieces[id];const auto& s=original.shapes.at(p.tile);
                if (!p.complete) return false;
                for(const auto& f:s.frames) {
                    const XY xy{p.x+f.x,p.y+f.y};auto c=trial.cells.find(xy);if(c==trial.cells.end())continue;
                    if(c->second.locked)return false;
                    const bool dry=s.kind==Kind::Shore && f.terrain==14;
                    c->second.tile=dry?greenTileIndex_:WaterFillTile();
                    c->second.sub=c->second.ramp=0;c->second.sand=dry;
                }
            }
            for (const auto xy : floor) {
                auto& c = trial.cells.at(xy);
                // Same morphable fill as an ordinary plateau, including
                // where the raised land replaces a wet or sandy frame.
                c.tile = contact ? clearTileIndex_ : 0;
                c.sub = c.ramp = 0;
                c.level = datum + 4;
                c.sand = false;
            }
            // Stage the intended levels on temporary plain cells, then let
            // the shared native placement gate own every actual TMP frame.
            for(const auto& p:placed)for(const auto& f:trial.shapes.at(p.tile).frames) {
                auto& c=trial.cells.at({p.x+f.x,p.y+f.y});c.tile=0;c.sub=c.ramp=0;c.level=datum+f.z;c.sand=false;
            }
            for(auto& p:placed)p.tile=VisualVariant(trial,p.tile,p.x,p.y,seed);
            Snapshot stamped;if(!StageReplacement(trial,{},placed,stamped))return false;
            for (const auto at : retainedRiverBed) {
                auto& cell = stamped.cells.at(at);
                if (!RiverBedAt(stamped, at, datum) && !stamped.shapes.count(cell.tile)
                    && cell.level == datum && !cell.ramp && !cell.locked && cell.overlay < 0) {
                    cell.tile = WaterFillTile();
                    cell.sub = 0;
                    cell.sand = false;
                }
            }
            auto beforeJoin = Check(stamped);
            bool materialChanged = false;
            if (!RestoreWetCliffFaces(stamped, &beforeJoin, &materialChanged)) return false;
            if (materialChanged) beforeJoin = Check(stamped);
            if (intoLake && beforeJoin.Count("cliff_port")) {
                // Wet material can propagate along the ordinary face and
                // reach the dry arm of a native water-to-land transition.
                // Both ends then belong to fixed wet images. Shore fitting
                // leaves those images in place, so move the cliff joint.
                const auto wetImage = [&](int tile) {
                    const auto shape = stamped.shapes.find(tile);
                    return shape != stamped.shapes.end() && shape->second.kind == Kind::WaterCliff;
                };
                bool blocked = false;
                for (const auto& issue : beforeJoin.issues) {
                    if (!issue.hard || issue.code != "cliff_port" || issue.piece < 0
                        || !wetImage(issue.tile) || !wetImage(issue.otherTile)) continue;
                    blocked = true;
                    const auto& piece = beforeJoin.pieces[issue.piece];
                    const auto& shape = stamped.shapes.at(piece.tile);
                    for (const auto& port : shape.ports) if (port.domain == Domain::Shore)
                        rejectedShorePorts.emplace_back(piece.x + port.x, piece.y + port.y);
                    if (!blockedWetJoints) DiagLog("COAST-WET-JOINT fixed conflict xy=%d,%d tile=%d other=%d",
                        issue.x, issue.y, issue.tile, issue.otherTile);
                }
                if (blocked) {
                    ++blockedWetJoints;
                    ++badAudit;
                    return false;
                }
            }
            char captureFlag[4]{};
            const bool captureBank = tracedBank
                && GetEnvironmentVariableA("RMG_CAPTURE_BEND_FAILURE", captureFlag, sizeof(captureFlag)) != 0;
            const bool captureJoint = captureBank && !badJoin && !badAudit;
            const auto saveJoint = [&](const Snapshot& scene, const wchar_t* suffix) {
                const auto filename = outputDir_ + L"bent-bank-" + std::to_wstring(contact->bank) + suffix;
                std::ofstream out(filename.c_str());
                out << size_.mapWidth << ' ' << size_.mapHeight << ' ' << baseLevel_ << '\n';
                for (const auto& entry : whole.cells) {
                    const auto local = scene.cells.find(entry.first);
                    const auto& cell = local == scene.cells.end() ? entry.second : local->second;
                    out << entry.first.first << ' ' << entry.first.second << ' ' << cell.tile << ' '
                        << cell.sub << ' ' << cell.level << ' ' << cell.ramp << ' ' << cell.locked
                        << " 0 " << cell.overlay << ' ' << cell.overlayData << '\n';
                }
            };
            if (captureJoint) saveJoint(stamped, L"-before-join.state");
            timing.Begin(CoastDraftAudit);
            Audit failedJoin;
            Audit proof;
            ++joinCalls;
            bool joined = true;
            bool unreachablePort = false;
            const auto joinMode = narrowBank ? ShoreJoinMode::NarrowBank
                : localShoreJoints ? ShoreJoinMode::BentBank : ShoreJoinMode::Ordinary;
            const bool needsShoreJoin = !bridgeAnchor || bridgeDirection->slot == 2 || bridgeDirection->slot == 5;
            if (needsShoreJoin) {
                ShoreJoinOptions join;
                join.mode = joinMode;
                join.planWetCliffApron = rearContact || narrowBank;
                join.finalAudit = &proof;
                // Both shoreline attempts start from the same stamped ring.
                // JoinCoast discards this audit as soon as it edits a tile.
                join.initialAudit = &beforeJoin;
                join.timing = fitId ? &timing : nullptr;
                join.work = countContactWork ? &draftShoreWork : nullptr;
                join.requiredWet = toeReservation.empty() ? nullptr : &toeReservation;
                if (intoLake) {
                    join.cliffConflict = &shoreRoom;
                    join.unreachablePort = &unreachablePort;
                }
                if (rearContact || localShoreJoints) {
                    // First let existing compatible shore owners meet the
                    // back wall. Clearing an entire narrow bend would also
                    // remove the opposing shore or the mate behind the face.
                    auto local = stamped;
                    join.failedAudit = &failedJoin;
                    join.clearRadius = 0;
                    joined = JoinCoast(original, local, datum, seed, shoreFringe, join)
                        && closesDraft(local, proof);
                    if (joined) stamped = std::move(local);
                }
                if ((!rearContact && !localShoreJoints) || !joined) {
                    join.failedAudit = !islandTarget && (wet || contact) ? &failedJoin : nullptr;
                    join.clearRadius = 3;
                    join.keepWater = bridgeAnchor != nullptr;
                    joined = JoinCoast(original, stamped, datum, seed, shoreFringe, join);
                }
            }
            if (!joined) {
                if (unreachablePort) ++unreachableShoreDrafts;
                rememberShorePorts(failedJoin);
                if (captureJoint) saveJoint(stamped, L"-after-join.state");
                if (contact && !badJoin) for (const auto& issue : failedJoin.issues)
                    if (issue.hard) DiagLog("PLATEAU-CONTACT join issue=%s xy=%d,%d tile=%d other=%d",
                        issue.code.c_str(), issue.x, issue.y, issue.tile, issue.otherTile);
                if(wet && !contact)remember(stamped,failedJoin,placed,floor,datum,seed,ramps);
                ++badJoin;return false;
            }
            unreachableShoreDrafts = 0;
            bool trimmedIsland = false;
            if (islandTarget && beforeIsland) {
                // The new wall can strand some of the temporary shore's dry
                // tiles. Clear those fragments before judging the assembled
                // island and keep the real lower ramp approach in the proof.
                const int trimmed = TrimIslandResidue(*beforeIsland, stamped, datum, WaterFillTile(), 8);
                if (trimmed) {
                    trimmedIsland = true;
                    DiagLog("ISLAND-SHORE reclaimed stranded lower floor cells=%d", trimmed);
                    if (!RestoreWetCliffFaces(stamped)) return false;
                    proof = Check(stamped);
                }
            } else if (!needsShoreJoin) {
                proof = std::move(beforeJoin);
            }
            if ((rearContact || narrowBank || trimmedIsland) && !closesDraft(stamped, proof)) {
                CoastTiming::Step jointTiming(timing, CoastJointRepair);
                auto repaired = stamped;
                if (RepairCoastJoints(repaired, &timing, countContactWork ? &wetRepairWork : nullptr)) {
                    auto repairedProof = Check(repaired);
                    if (closesDraft(repaired, repairedProof)) {
                        proof = std::move(repairedProof);
                        stamped = std::move(repaired);
                    }
                }
            }
            if(!closesDraft(stamped, proof)) {
                rememberShorePorts(proof);
                if (captureJoint) saveJoint(stamped, L"-after-join.state");
                if(wet && !contact)remember(stamped,proof,placed,floor,datum,seed,ramps);
                if(!badAudit)for(const auto& i:proof.issues)if(i.hard)DiagLog("COAST-AUDIT code=%s xy=%d,%d tile=%d other=%d",i.code.c_str(),i.x,i.y,i.tile,i.otherTile);
                ++badAudit;return false;
            }
            const int islandKit = islandTarget && fastPass ? 101 + preferredRampKit : -1;
            if(!commit(stamped,placed,floor,datum,seed,ramps,toeReservation.empty() ? nullptr : &toeReservation,islandKit,&proof)){
                if (intoLake && commitFailure == 3 && backshore.unclosed.first >= 0 && shoreRoom.Empty()) {
                    // The original shore here already had a complete owner.
                    // Give its footprint to the next dry return to keep the
                    // same exposed back from following every contour variant.
                    const auto at = backshore.unclosed;
                    const auto& cell = original.cells.at(at);
                    const auto& art = original.shapes.at(cell.tile);
                    const auto* frame = FrameAt(art, cell.sub);
                    if (frame && art.kind == Kind::Shore) {
                        const int x = at.first - frame->x, y = at.second - frame->y;
                        for (const auto& part : art.frames)
                            shoreRoom.footprint.emplace(x + part.x, y + part.y);
                        shoreRoom.searched = true;
                    }
                }
                if (captureJoint) saveJoint(stamped, L"-after-join.state");
                if (captureBank && commitFailure == 9 && !savedDisconnectedBed) {
                    saveJoint(stamped, L"-disconnected-bed.state");
                    savedDisconnectedBed = true;
                }
                if(!badAccess)DiagLog("COAST-COMMIT-FAIL reason=%d floor=%zu ramps=%d",commitFailure,floor.size(),ramps);
                ++badAccess;return false;
            }
            if (captureBank) saveJoint(stamped, L"-accepted.state");
            if (contact && contact->waterwardArc.empty()) {
                // Cut the ring at its dry shoulders, keeping every step on
                // the bank-facing side of those ports. The open inland gap
                // can be routed along a broader ordinary height contour.
                const auto inland = [&](const Piece& piece) {
                    const auto& art = arts[piece.art];
                    const auto distanceInland = [&](const Port& p) {
                        return (contact->shore.first - piece.p.x - p.x) * contact->intoX
                            + (contact->shore.second - piece.p.y - p.y) * contact->intoY;
                    };
                    return (art.ramp || art.shape.kind == Kind::Cliff) && art.shape.ports.size() == 2
                        && distanceInland(art.shape.ports[0]) >= 7 && distanceInland(art.shape.ports[1]) >= 7;
                };
                size_t firstDry = 0, dryLength = 0;
                for (size_t i = 0; i < path.size(); ++i) {
                    if (inland(path[(i + path.size() - 1) % path.size()]) || !inland(path[i])) continue;
                    size_t length = 1;
                    while (length < path.size() && inland(path[(i + length) % path.size()])) ++length;
                    if (length > dryLength) { firstDry = i; dryLength = length; }
                }
                for (size_t i = dryLength; dryLength >= 2 && i < path.size(); ++i) {
                    const auto& piece = path[(firstDry + i) % path.size()];
                    auto at = piece.p;
                    at.tile = arts[piece.art].shape.tile;
                    contact->waterwardArc.emplace_back(at, piece.in);
                }
            }
            DiagLog("COASTAL-PLATEAU coast=%zu selected=%zu walls=%zu land=%zu ramps=%d",coast.size(),count,path.size(),floor.size(),ramps);
            return true;
        };
        timing.Begin(CoastPortGraph);
        if (contact) {
            // Follow legal native wall ports around the dry core. The search cut is
            // on the water-facing edge: the return path must go around the inland
            // half of the plateau to reach the opposite end of the same tile.
            const auto materialFits = [](int a, int b) { return a == 0 || b == 0 || a == b; };
            std::vector<std::array<double, 4>> angles(surfaces.size());
            const auto angleIndex = [&](int x, int y) { return x - left + fieldWidth * (y - top); };
            for (int y = top; y <= bottom; ++y) for (int x = left; x <= right; ++x)
                for (int dir = 0; dir < 4; ++dir)
                    angles[angleIndex(x, y)][dir] = std::atan2(y + .5 * DY[dir] - contact->core.second,
                                                             x + .5 * DX[dir] - contact->core.first);
            const auto angle = [&](const Port& p) {
                return angles[angleIndex(p.x, p.y)][p.dir];
            };
            const auto orientationAt = [](const Port& p) {
                const int high = p.side == 1 ? -1 : 1;
                return p.dir % 2 ? DX[p.dir] * high : -DY[p.dir] * high;
            };
            constexpr double turn = 6.283185307179586;
            std::set<XY> requiredFloor;
            std::set<std::tuple<int, int, int>> fixedShoreArt;
            if (!contact->plannedInland.empty()) {
                for (const auto& step : contact->waterwardArc)
                    fixedShoreArt.emplace(step.first.x, step.first.y, step.first.tile);
                const int dx = contact->inlandCore.first - contact->core.first;
                const int dy = contact->inlandCore.second - contact->core.second;
                const int steps = (std::max)(std::abs(dx), std::abs(dy));
                if (!steps) continue;
                const bool alongX = std::abs(dx) > std::abs(dy);
                // The retained shore arc owns its original floor. Leave an
                // unobstructed spine through the dry extension for the refit;
                // the completed floor is measured independently at full width.
                for (int i = steps / 3; i <= steps; ++i) {
                    const int x = contact->core.first + i * dx / steps;
                    const int y = contact->core.second + i * dy / steps;
                    for (int lane = -2; lane <= 2; ++lane)
                        requiredFloor.emplace(x + (alongX ? 0 : lane), y + (alongX ? lane : 0));
                }
            }
            std::vector<CoastalArc> arcs;
            std::map<Key, std::vector<size_t>> routes, arrivals;
            struct Start { int score; std::vector<size_t> pieces; };
            std::vector<Start> roots;
            const bool rearBank = rearContact;
            const auto& shoreAnchor = contact->shore;
            std::map<XY, int> bankApproaches;
            if (multipleBanks) {
                const auto& sections = contact->additionalBanks.front().sections;
                for (size_t i = 0; i < sections.size(); ++i) {
                    const int n = static_cast<int>(i), count = static_cast<int>(sections.size());
                    const int flag = std::abs(n - count / 4) <= 2 ? 2 : std::abs(n - count * 3 / 4) <= 2 ? 4 : 0;
                    if (!flag) continue;
                    for (int offset = 0; offset <= 2; ++offset)
                        bankApproaches[StationPoint(sections[i], sections[i].toBank + offset)] |= flag;
                }
            }
            std::vector<std::array<int, 2>> bankDistances(surfaces.size(), {{-1, -1}});
            const auto distanceFromBank = [&](int x, int y, bool high) {
                auto& distances = bankDistances[angleIndex(x, y)];
                if (distances.front() < 0) {
                    distances = {{8, 8}};
                    for (const auto& section : contact->riverSections) {
                        const auto edgeAt = StationPoint(section, section.toBank);
                        const int vx = x - edgeAt.first, vy = y - edgeAt.second;
                        const int sx = SectionX[section.outward], sy = SectionY[section.outward];
                        const int scale = sx * sx + sy * sy;
                        const int tangent = 2 * std::abs((vx * sy - vy * sx) / scale);
                        const int normal = -(vx * sx + vy * sy) / scale;
                        distances[0] = (std::min)(distances[0], tangent + std::abs(normal));
                        distances[1] = (std::min)(distances[1], tangent + std::abs(normal + 1));
                    }
                }
                return distances[high];
            };
            const auto bankDeviation = [&](int x, int y, const Art& art) {
                int best = 8;
                for (const auto& f : art.shape.frames)
                    best = (std::min)(best, distanceFromBank(x + f.x, y + f.y, f.z == 4));
                return best;
            };
            for (int y = top; y <= bottom; ++y) for (int x = left; x <= right; ++x) {
                for (size_t n = 0; n < arts.size(); ++n) {
                    const auto& art = arts[n];
                    if (!fit(art, x, y)) continue;
                    // The core must remain a floor cell of the closed ring.
                    if (std::any_of(art.shape.frames.begin(), art.shape.frames.end(), [&](const Frame& f) {
                        return x + f.x == contact->core.first && y + f.y == contact->core.second;
                    })) continue;
                    if (!requiredFloor.empty() && !fixedShoreArt.count({x, y, art.shape.tile})
                        && std::any_of(art.shape.frames.begin(), art.shape.frames.end(),
                        [&](const Frame& frame) { return requiredFloor.count({x + frame.x, y + frame.y}) != 0; })) continue;
                    const Placement at{x, y, 0, datum};
                    const int jointCost = headlandJointCost(art.shape, at);
                    for (int in = 0; in < 2; ++in) {
                        const auto& input = art.shape.ports[in];
                        const auto& output = art.shape.ports[in ^ 1];
                        const auto entry = At(at, input);
                        const auto exit = Across(At(at, output));
                        const int orientation = orientationAt(output);
                        if (orientation != -orientationAt(input)) continue;
                        const int begin = distanceToOutline({entry.x, entry.y});
                        const int end = distanceToOutline({exit.x, exit.y});
                        if ((std::max)(begin, end) > 5) continue;
                        const double step = orientation * std::remainder(angle(exit) - angle(entry), turn);
                        if (!tracedBank && (step < -.22 || step > .9)) continue;
                        int mismatch = 0;
                        for (const auto& f : art.shape.frames)
                            if (!art.ramp || f.z == 0 || f.z == 4)
                                mismatch += wantedAt({x + f.x, y + f.y}) != (f.z > 0);
                        const int normal = (x - shoreAnchor.first) * contact->intoX + (y - shoreAnchor.second) * contact->intoY;
                        const int deviation = intoLake || normal < -6 ? 0 : bankDeviation(x, y, art);
                        const int cost = 40 + 26 * mismatch + 58 * portMismatch(art, x, y)
                            + 12 * (begin + end) + 30 * deviation + jointCost;
                        const size_t id = arcs.size();
                        arcs.push_back({{at, static_cast<int>(n), in}, entry, exit,
                            CliffMaterial(art.shape, input), CliffMaterial(art.shape, output), orientation, cost});
                        if (tracedBank) {
                            const auto point = [](const Port& p) {
                                return std::make_pair(p.x + .5 * DX[p.dir], p.y + .5 * DY[p.dir]);
                            };
                            arcs.back().crossesCore = CrossesEastRay(point(entry), point(exit),
                                contact->core.first, contact->core.second);
                        }
                        if (!bankApproaches.empty() && !art.ramp) for (const auto& frame : art.shape.frames) {
                            const auto bank = bankApproaches.find({x + frame.x, y + frame.y});
                            if (bank != bankApproaches.end()) arcs.back().bankApproach |= bank->second;
                        }
                        if(!art.ramp) {
                            auto& arc=arcs.back();const auto actual=At(at,output);
                            const int vx=2*(actual.x-entry.x)+DX[actual.dir]-DX[entry.dir];
                            const int vy=2*(actual.y-entry.y)+DY[actual.dir]-DY[entry.dir];
                            int a=std::abs(vx),b=std::abs(vy);
                            while(b){const int rest=a%b;a=b;b=rest;}
                            if(a){arc.heading=directionCatalogue.Find({double(vx),double(vy)});arc.units=a;arc.unitLength=std::hypot(vx,vy)/(2*a);}
                        }
                        routes[KeyOf(entry)].push_back(id);
                        arrivals[KeyOf(exit)].push_back(id);
                        if (tracedBank || step <= .005) continue;
                        const bool wetFace = art.shape.kind == Kind::WaterCliff && art.shape.slot <= 22;
                        const bool sharedBack = art.shape.kind == Kind::Cliff && input.side == 2 && output.side == 2;
                        // A bent bank can start on a shared back face.
                        // Its two legs must still prove real wet art at commit.
                        if (rearBank ? !sharedBack : !wetFace && !(multipleBanks && sharedBack)) continue;
                        const int tangent = contact->intoX ? y - shoreAnchor.second : x - shoreAnchor.first;
                        const int preferredDepth = intoLake ? contact->lakeReach - 2 : 0;
                        if (std::abs(tangent) > 5 || (intoLake ? std::abs(normal - preferredDepth) > 3 : deviation > 1)) continue;
                        roots.push_back({cost + 32 * std::abs(tangent) + 56 * std::abs(normal - preferredDepth), {id}});
                    }
                }
            }
            int straightStarts = 0;
            const bool bridgeFront = contact->river >= 0 && !bend && !multipleBanks
                && contact->intoX + contact->intoY > 0 && config_.connectivity >= 50;
            if (rearBank || bridgeFront) {
                // A native bridgehead replaces five straight cliff cells.
                // Offer one run on the wet front where the river is within
                // span. The rear bank can then align its ordinary straight.
                const int frontSlot = contact->intoX ? 18 : 8;
                const int straightSlot = rearBank ? (contact->intoX ? 38 : 26) : frontSlot;
                const Kind straightKind = rearBank ? Kind::Cliff : Kind::WaterCliff;
                const auto tangentAt = [&](XY at) { return contact->intoX ? at.second : at.first; };
                std::set<int> oppositeStations;
                std::set<int> bridgeStarts;
                if (rearBank && !plateauWaterContacts_.empty()) {
                    const auto& opposite = plateauWaterContacts_.front();
                    const auto hits = ReadRiverBankSections(original, opposite);
                    for (const auto& section : opposite.riverSections)
                        if (hits.count(section.station))
                            oppositeStations.insert(contact->intoX ? section.center.second : section.center.first);
                    if (OpposingBanks(*contact, opposite) && contact->datum == opposite.datum) {
                        std::set<XY> fronts;
                        for (const auto& wall : opposite.wall) {
                            const auto& shape = original.shapes.at(wall.tile);
                            if (shape.kind == Kind::WaterCliff && shape.slot == frontSlot) fronts.emplace(wall.x, wall.y);
                        }
                        for (const auto& at : fronts) {
                            bool continuous = true;
                            for (int n = 1; n < 5 && continuous; ++n)
                                continuous = fronts.count({at.first + (contact->intoX ? 0 : n),
                                    at.second + (contact->intoX ? n : 0)}) != 0;
                            if (continuous) bridgeStarts.insert(tangentAt(at));
                        }
                    }
                }
                const auto tangent = [&](const Port& p) { return contact->intoX ? p.y : p.x; };
                Start bestBridge{(std::numeric_limits<int>::max)(), {}};
                const auto enoughRoomForBridge = [&](XY anchor) {
                    const int dx = contact->intoX, dy = contact->intoY;
                    for (int lane = 1; lane <= 3; ++lane) for (int back = 1; back <= 2; ++back)
                        if (!wantedAt({anchor.first - dx * back + dy * lane, anchor.second - dy * back + dx * lane}))
                            return false;
                    bool acrossWater = false;
                    for (int depth = 1; depth <= MapGenWoodBridges::MaxOverlayCells + 2; ++depth) {
                        const XY next{anchor.first + dx * depth + 2 * dy, anchor.second + dy * depth + 2 * dx};
                        if (RiverBedAt(original, next, datum)) acrossWater = true;
                        else if (acrossWater) return Surface(original, next, datum) == 1;
                    }
                    return false;
                };
                for (size_t id = 0; id < arcs.size(); ++id) {
                    const auto& start = arcs[id];
                    if (arts[start.piece.art].shape.kind != straightKind || arts[start.piece.art].shape.slot != straightSlot) continue;
                    const int first = tangent(start.entry);
                    if (std::none_of(contact->bankEdges.begin(), contact->bankEdges.end(), [&](XY xy) {
                        return (contact->intoX ? xy.second : xy.first) == first;
                    })) continue;
                    Start run{0, {}};
                    size_t next = id;
                    while (run.pieces.size() < 6) {
                        const auto& arc = arcs[next];
                        const auto& art = arts[arc.piece.art];
                        const XY at{arc.piece.p.x, arc.piece.p.y};
                        const XY low{at.first + contact->intoX, at.second + contact->intoY};
                        if (!WetAt(original, low, datum) || bankDeviation(at.first, at.second, art) > 2
                            || (!oppositeStations.empty() && !oppositeStations.count(tangent(arc.entry)))) break;
                        run.pieces.push_back(next);
                        run.score += arc.cost;
                        const int length = static_cast<int>(run.pieces.size());
                        if (rearBank && length >= 2) {
                            // The longest straight may end on a bend with no
                            // native shore joint. Offer its shorter prefixes too.
                            const int line = (std::min)(tangent(arcs[id].entry), tangent(arc.entry));
                            const int alignment = length == 5 && bridgeStarts.count(line) ? 350 : 0;
                            roots.push_back({run.score / length - 600 - 8 * length - alignment, run.pieces});
                            ++straightStarts;
                        }
                        if (!rearBank && length == 5) {
                            const auto& startAt = arcs[id].piece.p;
                            const XY anchor{(std::min)(at.first, startAt.x), (std::min)(at.second, startAt.y)};
                            const int score = run.score / length - 600;
                            if (score < bestBridge.score && enoughRoomForBridge(anchor)) bestBridge = {score, run.pieces};
                            break;
                        }
                        const auto following = routes.find(KeyOf(arc.exit));
                        if (following == routes.end()) break;
                        const auto wall = std::find_if(following->second.begin(), following->second.end(), [&](size_t candidate) {
                            const auto& shape = arts[arcs[candidate].piece.art].shape;
                            return shape.kind == straightKind && shape.slot == straightSlot;
                        });
                        if (wall == following->second.end()) break;
                        next = *wall;
                    }
                }
                if (!bestBridge.pieces.empty()) {
                    roots.push_back(std::move(bestBridge));
                    ++straightStarts;
                }
            }
            const bool fixedWaterwardArc = !contact->waterwardArc.empty();
            const auto inlandDistance = [&](XY at) {
                return (shoreAnchor.first - at.first) * contact->intoX + (shoreAnchor.second - at.second) * contact->intoY;
            };
            const int extensionX = contact->inlandCore.first - contact->core.first;
            const int extensionY = contact->inlandCore.second - contact->core.second;
            const auto extensionShoulder = [&](Port at) {
                const bool alongX = std::abs(extensionX) > std::abs(extensionY);
                const int advance = alongX ? at.x - contact->inlandCore.first : at.y - contact->inlandCore.second;
                const int tangent = alongX ? at.y - contact->inlandCore.second : at.x - contact->inlandCore.first;
                if (advance * ((alongX ? extensionX : extensionY) > 0 ? 1 : -1) < 0) return 0;
                if (tangent <= -4) return 1;
                return tangent >= 4 ? 2 : 0;
            };
            const auto inlandOfCore = [&](const CoastalArc& arc) {
                const auto& core = contact->core;
                const auto offset = [&](const Port& port) {
                    const double x = port.x + .5 * DX[port.dir] - core.first;
                    const double y = port.y + .5 * DY[port.dir] - core.second;
                    return std::pair<double, double>{contact->intoX ? y : x,
                        -x * contact->intoX - y * contact->intoY};
                };
                const auto a = offset(arc.entry), b = offset(arc.exit);
                if ((a.first > 0) == (b.first > 0)) return false;
                return a.second - a.first * (b.second - a.second) / (b.first - a.first) > 0;
            };
            int targetDepth = 0;
            timing.Begin(CoastRootArcs);
            if (tracedBank && !fixedWaterwardArc) {
                auto paths = PlanRiverBankArcs(*contact, arts, arcs, routes);
                for (auto& wetPath : paths) roots.push_back({0, std::move(wetPath)});
            }
            if (fixedWaterwardArc) {
                for (const auto at : desired) targetDepth = (std::max)(targetDepth, inlandDistance(at));
                targetDepth -= 3; // The cliff edge can move by its native footprint.
                roots.clear();
                Start fixed{0, {}};
                for (const auto& step : contact->waterwardArc) {
                    const auto id = std::find_if(arcs.begin(), arcs.end(), [&](const CoastalArc& arc) {
                        return arc.piece.p.x == step.first.x && arc.piece.p.y == step.first.y
                            && arc.piece.in == step.second && arts[arc.piece.art].shape.tile == step.first.tile;
                    });
                    if (id == arcs.end()) break;
                    fixed.pieces.push_back(static_cast<size_t>(id - arcs.begin()));
                }
                if (fixed.pieces.size() == contact->waterwardArc.size()) roots.push_back(std::move(fixed));
                DiagLog("PLATEAU-CONTACT reuse shore arc pieces=%zu fitted=%d", contact->waterwardArc.size(), !roots.empty());
            }
            std::map<XY, std::vector<int>> stationsByFrame;
            const int requiredBankSpan = (std::max)(MinimumBankLength, contact->bankSpan);
            if (contact->river >= 0 && requiredBankSpan >= LongBankLength)
                for (const auto& section : contact->riverSections)
                    for (int offset = 0; offset <= section.toBank + 3; ++offset)
                        stationsByFrame[StationPoint(section, offset)].push_back(section.station);
            const auto addBankStations = [&](size_t id, std::set<int>& covered) {
                const auto& piece = arcs[id].piece;
                for (const auto& frame : arts[piece.art].shape.frames) {
                    const auto stations = stationsByFrame.find({piece.p.x + frame.x, piece.p.y + frame.y});
                    if (stations != stationsByFrame.end())
                        covered.insert(stations->second.begin(), stations->second.end());
                }
            };
            // Reuse each arc's contribution to the inland contour across
            // every root and both directions of the return search.
            std::vector<int> returnProgress;
            returnProgress.reserve(arcs.size());
            for (const auto& arc : arcs)
                returnProgress.push_back(arc.bankApproach | (contact->plannedInland.empty()
                    ? static_cast<int>(tracedBank ? inlandOfCore(arc) : inlandDistance({arc.exit.x, arc.exit.y}) >= targetDepth)
                    : extensionShoulder(arc.exit)));
            std::stable_sort(roots.begin(), roots.end(), [](const Start& a, const Start& b) { return a.score < b.score; });
            const bool needsLongBank = contact->bankSpan >= LongBankLength;
            std::vector<uint8_t> crossesShoreRoom(arcs.size());
            bool knowsShoreRoom = false;
            const auto tryAnotherFootprint = [&] {
                // The planner offers other widths and nearby stretches.
                // Repeatedly isolated terminals need a different footprint
                // when the native guide cannot reserve a shore corridor.
                constexpr int unreachableDraftsPerFootprint = 12;
                return intoLake && !fixedWaterwardArc && shoreRoom.Empty()
                    && unreachableShoreDrafts >= unreachableDraftsPerFootprint;
            };
            for (int pass = 0; pass < (needsLongBank ? 1 : 2) && !committed && !tryAnotherFootprint(); ++pass) {
                const bool limitDirections = pass == 0;
                std::set<std::tuple<int, int, int, int, int>> tried;
                int rootAttempts = 0;
                for (const auto& root : roots) {
                    if (tryAnotherFootprint()) break;
                    const auto& first = arcs[root.pieces.front()];
                    const auto& lastArc = arcs[root.pieces.back()];
                    if (!tried.emplace(first.entry.x, first.entry.y, first.entry.dir, lastArc.exit.x, lastArc.exit.y).second) continue;
                    timing.Begin(CoastReturnGuide);
                    const auto goal = KeyOf(first.entry);
                    const auto byShoulder = [&](const Port& port) {
                        const auto gap = [&](const Port& cut) {
                            return std::abs(port.x - cut.x) + std::abs(port.y - cut.y);
                        };
                        return (std::min)(gap(first.entry), gap(lastArc.exit)) <= 3;
                    };
                    const double cut = angle(first.entry);
                    const auto phase = [&](const Port& port) {
                        double p = first.orientation * (angle(port) - cut);
                        if (p < -1e-9) p += turn;
                        if (p >= turn - 1e-9) p = 0;
                        return p;
                    };
                    const bool needsRamp = (rearBank || multipleBanks || narrowBank) && config_.connectivity != 0;
                    constexpr int CoreInside = 8;
                    const int requiredInland = (multipleBanks ? 7 : contact->plannedInland.empty() ? 1 : 3)
                        | (tracedBank ? CoreInside : 0);
                    // Keep the native direction in the shortest-path state. A
                    // cheap straight return must never hide a legal varied one.
                    using State = std::tuple<Key, int, bool, int, int, int>;
                    using RunKey = std::tuple<Key, int, bool, int, int>;
                    const auto runKey = [](const State& state) {
                        return RunKey{std::get<0>(state), std::get<1>(state), std::get<2>(state),
                                      std::get<3>(state), std::get<4>(state)};
                    };
                    const auto hashRun = [&](const RunKey& run) {
                        const auto& port = std::get<0>(run);
                        // Datum and domain are constant for this search.
                        const unsigned orientation = std::get<2>(port) * 4 + std::get<3>(port);
                        const unsigned course = std::get<1>(run) * 8 + std::get<2>(run) * 4 + std::get<3>(run);
                        const unsigned seed = (orientation * 64 + course) * 73 + std::get<4>(run) + 1;
                        return CoordHash(std::get<0>(port), std::get<1>(port), seed);
                    };
                    const auto hashState = [&](const State& state) {
                        return hashRun(runKey(state)) * 31u + std::get<5>(state);
                    };
                    struct Arrival { int cost; State from; size_t arc; };
                    std::set<size_t> avoid;
                    std::fill(occupied.begin(), occupied.end(), 0);
                    for (const size_t id : root.pieces) markOccupied(arcs[id].piece, true);
                    const bool hasFixedRamp = std::any_of(root.pieces.begin(), root.pieces.end(), [&](size_t id) {
                        return arts[arcs[id].piece.art].ramp;
                    });
                    int rootHeading=-1,rootUnits=0,prefixHeading=arcs[root.pieces.front()].heading,prefixUnits=0;
                    double prefixUnit=arcs[root.pieces.front()].unitLength;
                    bool rootFits=true,prefix=true;
                    if (!limitDirections) prefixHeading = -1;
                    for(size_t id:root.pieces) {
                        if (!limitDirections) break;
                        const auto& arc=arcs[id];
                        rootUnits=arc.heading>=0 && arc.heading==rootHeading?rootUnits+arc.units:arc.units;
                        rootHeading=arc.heading;
                        if(rootHeading>=0 && rootUnits*arc.unitLength>6+1e-7){rootFits=false;break;}
                        if(prefix && arc.heading==prefixHeading)prefixUnits+=arc.units;else prefix=false;
                    }
                    if(!rootFits)continue;
                    // Long courses use the strict direction test and a fixed
                    // search budget. On a compact bank try more shore ends
                    // before discarding an otherwise valid coast.
                    const int rootLimit = needsLongBank ? 16 : limitDirections ? 8 : 32;
                    if (++rootAttempts > rootLimit) break;
                    int entryMaterial = first.inMaterial;
                    int rootMaterial = lastArc.outMaterial;
                    if (tracedBank) {
                        const auto firstFace = std::find_if(root.pieces.begin(), root.pieces.end(), [&](size_t id) {
                            const auto& shape = arts[arcs[id].piece.art].shape;
                            return shape.kind != Kind::Cliff || shape.slot != 34;
                        });
                        if (firstFace != root.pieces.end()) entryMaterial = arcs[*firstFace].inMaterial;
                        rootMaterial = entryMaterial;
                        for (const auto id : root.pieces) {
                            const auto& arc = arcs[id];
                            const auto& shape = arts[arc.piece.art].shape;
                            if (shape.kind != Kind::Cliff || shape.slot != 34) rootMaterial = arc.outMaterial;
                        }
                    }
                    // These checks depend on the fixed shore arc, so reuse
                    // them across route states and alternative returns.
                    std::vector<int8_t> arcFits(arcs.size(), -1);
                    const auto fitsReturn = [&](size_t id) {
                        auto& cached = arcFits[id];
                        if (cached >= 0) return cached != 0;
                        const auto& arc = arcs[id];
                        const auto& art = arts[arc.piece.art];
                        const bool final = KeyOf(arc.exit) == goal;
                        const double advance = (final ? turn : phase(arc.exit)) - phase(arc.entry);
                        const bool wetReturn = art.shape.kind == Kind::WaterCliff;
                        const bool fitsShore = !wetReturn || (!fixedWaterwardArc
                            && (!bend || art.shape.slot > 22 || (byShoulder(arc.entry) && byShoulder(arc.exit))));
                        const bool rampFits = !rearBank || !art.ramp
                            || (arc.piece.p.x - shoreAnchor.first) * contact->intoX
                                + (arc.piece.p.y - shoreAnchor.second) * contact->intoY <= -9;
                        const bool supported = arc.orientation == first.orientation && fitsShore && rampFits
                            && (bend || (advance >= -.22 && advance <= .9))
                            && fit(art, arc.piece.p.x, arc.piece.p.y);
                        cached = supported;
                        return supported;
                    };
                    const auto arcCost = [&](size_t id) {
                        const auto& arc = arcs[id];
                        return arc.cost + (arts[arc.piece.art].ramp ? 170 : 0) + (crossesShoreRoom[id] ? 600 : 0);
                    };
                    int startingProgress = !fixedWaterwardArc && !tracedBank;
                    for (const auto id : root.pieces) {
                        startingProgress |= arcs[id].bankApproach;
                        if (arcs[id].crossesCore) startingProgress ^= CoreInside;
                    }
                    // A reachable port alone is insufficient when every
                    // return from it misses the required ramp or inland side.
                    // Keep those requirements in the reverse guide, before
                    // the forward search builds collision and style records.
                    constexpr int Inland = 1, Ramp = 2;
                    const bool guideNeedsInland = (requiredInland & Inland) && !(startingProgress & Inland);
                    const bool guideNeedsRamp = needsRamp && !hasFixedRamp;
                    const auto missing = [&](int progress, bool hasRamp) {
                        return (guideNeedsInland && !(progress & Inland) ? Inland : 0)
                            | (guideNeedsRamp && !hasRamp ? Ramp : 0);
                    };
                    using ReturnPort = std::tuple<Key, int, bool, int>;
                    const auto hashPort = [&](const ReturnPort& site) {
                        const auto& at = std::get<0>(site);
                        return CoordHash(std::get<0>(at), std::get<1>(at),
                            1 + std::get<2>(at) + 4 * std::get<3>(at) + 16 * std::get<1>(site)
                                + 48 * std::get<2>(site) + 96 * std::get<3>(site));
                    };
                    std::unordered_map<ReturnPort, int, decltype(hashPort)> costToGoal(0, hashPort);
                    using ReturnStep = std::pair<int, ReturnPort>;
                    std::priority_queue<ReturnStep, std::vector<ReturnStep>, std::greater<ReturnStep>> returnOpen;
                    std::vector<bool> measuredBankArcs(stationsByFrame.empty() ? 0 : arcs.size());
                    std::set<int> possibleBankStations;
                    if (!stationsByFrame.empty())
                        for (size_t id : root.pieces) addBankStations(id, possibleBankStations);
                    // Ordinary short returns can rely on the broad guide.
                    // Track material in the guide where a traced bank fixes
                    // its material for a whole waterward reach.
                    const int maxMaterial = tracedBank ? 2 : 0;
                    for (int material = 0; material <= maxMaterial; ++material) {
                        if (tracedBank && !materialFits(material, entryMaterial)) continue;
                        const ReturnPort finish{goal, material, tracedBank, 0};
                        costToGoal.emplace(finish, 0);
                        returnOpen.emplace(0, finish);
                    }
                    while (!returnOpen.empty()) {
                        const auto step = returnOpen.top();
                        returnOpen.pop();
                        if (costToGoal.at(step.second) != step.first) continue;
                        const auto incoming = arrivals.find(std::get<0>(step.second));
                        if (incoming == arrivals.end()) continue;
                        for (const size_t id : incoming->second) {
                            if (!fitsReturn(id)) continue;
                            const auto& arc = arcs[id];
                            const auto& art = arts[arc.piece.art];
                            const bool sharedFront = art.shape.kind == Kind::Cliff && art.shape.slot == 34;
                            const int output = std::get<1>(step.second);
                            if (tracedBank && !sharedFront && arc.outMaterial != output) continue;
                            const int cost = step.first + arcCost(id);
                            const int required = std::get<3>(step.second);
                            const int granted = ((guideNeedsInland ? returnProgress[id] & Inland : 0)
                                | (guideNeedsRamp && art.ramp ? Ramp : 0)) & ~required;
                            for (int input = sharedFront ? output : 0; input <= (sharedFront ? output : maxMaterial); ++input) {
                                if (tracedBank && (!materialFits(arc.inMaterial, input) || (input == 2 && art.ramp))) continue;
                                if (!measuredBankArcs.empty() && !measuredBankArcs[id]) {
                                    measuredBankArcs[id] = true;
                                    addBankStations(id, possibleBankStations);
                                }
                                // The arc can supply any subset of its
                                // features to a prefix that still needs them.
                                for (int gain = granted;; gain = (gain - 1) & granted) {
                                    const ReturnPort entry{KeyOf(arc.entry), input,
                                        std::get<2>(step.second) != arc.crossesCore, required | gain};
                                    const auto known = costToGoal.find(entry);
                                    if (known == costToGoal.end() || known->second > cost) {
                                        costToGoal.insert_or_assign(entry, cost);
                                        returnOpen.emplace(cost, entry);
                                    }
                                    if (!gain) break;
                                }
                            }
                        }
                    }
                    // The union of the fixed shore arc and every usable
                    // return is an upper bound on the contact's real length.
                    // An isolated station gap cannot be filled by retries.
                    if (!stationsByFrame.empty() && BankSpan(*contact, possibleBankStations) < requiredBankSpan)
                        continue;
                    const auto rootReturn = costToGoal.find({KeyOf(lastArc.exit), tracedBank ? rootMaterial : 0,
                        (startingProgress & CoreInside) != 0, missing(startingProgress, hasFixedRamp)});
                    if (rootReturn == costToGoal.end()) continue;
                    bool reserveShoreOnRetry = false;
                    for (int attempt = 0; attempt < 3 && !committed; ++attempt) {
                        const bool reserveShore = reserveShoreOnRetry;
                        reserveShoreOnRetry = false;
                        CoastTiming::Step returnTiming(timing, CoastReturnSearch);
                        const State start{KeyOf(lastArc.exit), rootMaterial, needsRamp && hasFixedRamp,
                            startingProgress, rootHeading, rootUnits};
                        std::unordered_map<State, Arrival, decltype(hashState)> visits(0, hashState);
                        visits.emplace(start, Arrival{0, {}, root.pieces.back()});
                        const auto dryPathClear = [&](State cursor, const CoastalArc& arc) {
                            while (cursor != start) {
                                const auto& step = visits.at(cursor);
                                if (CoastalPiecesOverlap(arts, arcs[step.arc], arc)) return false;
                                cursor = step.from;
                            }
                            return true;
                        };
                        const auto keepsShoreJoints = [&](State state, const CoastalArc& step) {
                            const auto visitPath = [&](const auto& visit) {
                                if (!visit(step)) return false;
                                for (size_t id : root.pieces) if (!visit(arcs[id])) return false;
                                for (auto cursor = state; cursor != start; cursor = visits.at(cursor).from)
                                    if (!visit(arcs[visits.at(cursor).arc])) return false;
                                return true;
                            };
                            const auto reachesShore = [&](const CoastalArc& arc, const Port& end) {
                                const auto& p = arc.piece.p;
                                const auto& frames = arts[arc.piece.art].shape.frames;
                                return std::any_of(frames.begin(), frames.end(), [&](const Frame& f) {
                                    return std::abs(p.x + f.x - end.x) <= shoreReach + 1
                                        && std::abs(p.y + f.y - end.y) <= shoreReach + 1;
                                });
                            };
                            // Keep a complete shore image available at each
                            // transition as the returning cliff consumes land.
                            return visitPath([&](const CoastalArc& joint) {
                                const auto& p = joint.piece.p;
                                const auto& wall = arts[joint.piece.art].shape;
                                for (const auto& port : wall.ports) if (port.domain == Domain::Shore) {
                                    const auto end = At(p, port);
                                    if (&joint != &step && !reachesShore(step, end)) continue;
                                    std::set<XY> blocked;
                                    ShoreRules rules;
                                    visitPath([&](const CoastalArc& other) {
                                        if (!reachesShore(other, end)) return true;
                                        const auto& at = other.piece.p;
                                        const auto& shape = arts[other.piece.art].shape;
                                        for (const auto& frame : shape.frames)
                                            blocked.emplace(at.x + frame.x, at.y + frame.y);
                                        AddCliffShoreClearance(rules, shape, at, datum);
                                        return true;
                                    });
                                    if (!fitsShoreMate(wall, p.x, p.y, end, &blocked, &rules)) return false;
                                }
                                return true;
                            });
                        };
                        std::unordered_map<RunKey, std::array<int, 13>, decltype(hashRun)> runCosts(0, hashRun);
                        const auto costsAt=[&](const State& state)->std::array<int,13>& {
                            const auto key=runKey(state);auto found=runCosts.find(key);
                            if(found==runCosts.end()){std::array<int,13> costs;costs.fill((std::numeric_limits<int>::max)());found=runCosts.emplace(key,costs).first;}
                            return found->second;
                        };
                        costsAt(start)[rootUnits]=0;
                        struct Node { int priority; State state; int cost; };
                        const auto later = [](const Node& a, const Node& b) {
                            return std::tie(a.priority, a.state) > std::tie(b.priority, b.state);
                        };
                        std::priority_queue<Node, std::vector<Node>, decltype(later)> pending(later);
                        pending.push({rootReturn->second, start, 0});
                        State last{};
                        bool closed = false;
                        while (!pending.empty()) {
                            const auto current = pending.top();
                            pending.pop();
                            const auto& state = current.state;
                            const auto& arrival = visits.at(state);
                            const int currentCost = arrival.cost;
                            if (currentCost != current.cost) continue;
                            const auto& previousCosts=costsAt(state);
                            bool dominated=false;
                            for(int run=0;run<std::get<5>(state);++run)dominated|=previousCosts[run]<=currentCost;
                            if(dominated)continue;
                            const auto& port = std::get<0>(state);
                            const int material = std::get<1>(state);
                            const bool hasRamp = std::get<2>(state);
                            const int inlandProgress = std::get<3>(state);
                            if (port == goal && materialFits(material, entryMaterial) && (!needsRamp || hasRamp) && inlandProgress == requiredInland
                                && (prefixHeading<0 || std::get<4>(state)!=prefixHeading || (std::get<5>(state)+prefixUnits)*prefixUnit<=6+1e-7)) {
                                last = state;
                                closed = true;
                                break;
                            }
                            const auto next = routes.find(port);
                            if (next == routes.end()) continue;
                            for (size_t id : next->second) {
                                if (avoid.count(id) || (reserveShore && crossesShoreRoom[id]) || !fitsReturn(id)) continue;
                                const auto& arc = arcs[id];
                                const auto target = KeyOf(arc.exit);
                                if (!materialFits(arc.inMaterial, material)) continue;
                                const bool final = target == goal;
                                const auto& art = arts[arc.piece.art];
                                if (rearBank && art.ramp && hasRamp) continue;
                                // C34 is the shared front corner. It transmits
                                // the previous visible wall material; it does not
                                // switch ordinary rock to the water face texture.
                                const bool sharedFront = art.shape.kind == Kind::Cliff && art.shape.slot == 34;
                                const int outgoing = sharedFront ? material : arc.outMaterial;
                                if (material == 2 && art.ramp) continue;
                                const bool coreInside = ((inlandProgress & CoreInside) != 0) != arc.crossesCore;
                                const int progress = (inlandProgress & ~CoreInside) | (coreInside ? CoreInside : 0)
                                    | returnProgress[id];
                                const bool nowHasRamp = needsRamp && (hasRamp || art.ramp);
                                const auto remainingCost = costToGoal.find({target, tracedBank ? outgoing : 0,
                                    coreInside, missing(progress, nowHasRamp)});
                                if (remainingCost == costToGoal.end()) continue;
                                const int heading = limitDirections ? arc.heading : -1;
                                const int runUnits = heading < 0 ? 0 : heading == std::get<4>(state)
                                    ? std::get<5>(state) + arc.units : arc.units;
                                if (heading >= 0 && runUnits * arc.unitLength > 6 + 1e-7) continue;
                                const State to{target, outgoing, nowHasRamp, progress, heading, runUnits};
                                const int cost = currentCost + arcCost(id);
                                // At the same native port, a shorter run with no
                                // greater cost permits every continuation of a
                                // longer one. Keep only this small Pareto frontier.
                                const auto known = runCosts.find(runKey(to));
                                if (known != runCosts.end() && std::any_of(known->second.begin(),
                                    known->second.begin() + runUnits + 1, [&](int prior) { return prior <= cost; })) continue;
                                // The solver keeps one arrival at each state.
                                // Inspect history only after the cost test.
                                if (tracedBank && (!FitsCoastalJoint(arts, arcs[arrival.arc], arc)
                                    || (final && !FitsCoastalJoint(arts, arc, first))
                                    || !dryPathClear(state, arc) || !keepsShoreJoints(state, arc))) continue;
                                visits.insert_or_assign(to, Arrival{cost, state, id});
                                costsAt(to)[runUnits] = cost;
                                pending.push({cost + remainingCost->second, to, cost});
                            }
                        }
                        totalWork += static_cast<int>(visits.size());
                        if (bend && !closed) {
                            int goalStates = 0, inlandStates = 0, farthest = 0;
                            for (const auto& visit : visits) {
                                const auto& key = std::get<0>(visit.first);
                                goalStates += key == goal;
                                inlandStates += std::get<3>(visit.first) == requiredInland;
                                farthest = (std::max)(farthest, inlandDistance({std::get<0>(key), std::get<1>(key)}));
                            }
                            DiagLog("PLATEAU-BEND-RETURN side=%d reachable-goal=%d inland=%d farthest=%d required=%d in-material=%d out-material=%d",
                                    contact->bank, goalStates, inlandStates, farthest, targetDepth,
                                    entryMaterial, rootMaterial);
                        }
                        if (!closed) {
                            if (reserveShore) continue;
                            break;
                        }
                        timing.Begin(CoastRing);
                        auto ring = root.pieces;
                        std::vector<size_t> tail;
                        for (State cursor = last; cursor != start; cursor = visits.at(cursor).from)
                            tail.push_back(visits.at(cursor).arc);
                        ring.insert(ring.end(), tail.rbegin(), tail.rend());
                        path.clear();
                        std::set<XY> used;
                        for (const size_t id : ring) {
                            const auto& q = arcs[id].piece;
                            const auto& art = arts[q.art];
                            bool conflict = false;
                            for (const auto& f : art.shape.frames)
                                conflict |= !used.emplace(q.p.x + f.x, q.p.y + f.y).second;
                            if (conflict) {
                                if (bend) DiagLog("PLATEAU-BEND-RETURN side=%d overlapping tile=%d xy=%d,%d",
                                                  contact->bank, art.shape.tile, q.p.x, q.p.y);
                                avoid.insert(id);
                                break;
                            }
                            path.push_back(q);
                        }
                        if (path.size() != ring.size()) continue;
                        maxDepth = (std::max)(maxDepth, static_cast<int>(ring.size()));
                        toeReservation.clear();
                        if (rearBank && root.pieces.size() > 1) for (const auto id : root.pieces) {
                            const auto& piece = arcs[id].piece;
                            const auto& shape = arts[piece.art].shape;
                            const int straightSlot = contact->intoX ? 38 : 26;
                            if (shape.kind != Kind::Cliff || shape.slot != straightSlot) continue;
                            const XY toe{piece.p.x + contact->intoX, piece.p.y + contact->intoY};
                            if (WetAt(original, toe, datum)) toeReservation.insert(toe);
                        }
                        if (submit()) {
                            committed = true;
                            ++built;
                            if (knowsShoreRoom) DiagLog("COAST-SHORE-ROOM accepted at=%d,%d reserved=%d",
                                shoreAnchor.first, shoreAnchor.second, reserveShore);
                            break;
                        }
                        if (tryAnotherFootprint()) break;
                        if (!knowsShoreRoom && !shoreRoom.Empty()) {
                            knowsShoreRoom = true;
                            for (size_t id = 0; id < arcs.size(); ++id) {
                                const auto& piece = arcs[id].piece;
                                crossesShoreRoom[id] = shoreRoom.Blocks(arts[piece.art].shape, piece.p);
                            }
                            // Give this shore corridor to the next cliff
                            // return. Its cost also guides later roots, which
                            // can still choose a different corridor. The
                            // existing reverse guide remains a lower bound.
                            reserveShoreOnRetry = true;
                            DiagLog("COAST-SHORE-ROOM reroute at=%d,%d cells=%zu",
                                shoreAnchor.first, shoreAnchor.second, shoreRoom.footprint.size());
                            continue;
                        }
                        if (root.pieces.size() > 1)
                            DiagLog("PLATEAU-CONTACT rear straight from=%d,%d to=%d,%d commit=%d",
                                first.piece.p.x, first.piece.p.y, lastArc.piece.p.x, lastArc.piece.p.y, commitFailure);
                        // The nearest native return can graze a corner and encroach on
                        // the channel. Give the second legal route a different joint.
                        if (tail.empty()) break;
                        // When the shore solver identified a missing mate,
                        // change that mouth first. Rebuilding the inland
                        // part around the same mouth can repeat the failure.
                        auto joint = std::find_if(tail.begin(), tail.end(), [&](size_t id) {
                            if (rejectedShorePorts.empty() || avoid.count(id)) return false;
                            const auto& piece = arcs[id].piece;
                            const auto& shape = arts[piece.art].shape;
                            return std::any_of(shape.ports.begin(), shape.ports.end(), [&](const Port& port) {
                                if (port.domain != Domain::Shore) return false;
                                const auto at = At(piece.p, port);
                                return std::find(rejectedShorePorts.begin(), rejectedShorePorts.end(), XY{at.x, at.y}) != rejectedShorePorts.end();
                            });
                        });
                        if (joint == tail.end()) joint = std::find_if(tail.begin(), tail.end(), [&](size_t id) {
                            const auto kind = arts[arcs[id].piece.art].shape.kind;
                            return kind == Kind::WaterCliff && arts[arcs[id].piece.art].shape.slot > 22 && !avoid.count(id);
                        });
                        avoid.insert(joint != tail.end() ? *joint : tail[tail.size() / 2]);
                    }
                    if (committed) break;
                }
            }
            DiagLog("PLATEAU-CONTACT routes=%zu roots=%zu straight=%d visits=%d loops=%d max-area=%d floor=%d join=%d audit=%d access=%d accepted=%d",
                arcs.size(), roots.size(), straightStarts, totalWork, loops, maxFloor, badFloor, badJoin, badAudit, badAccess, committed);
            if (fitId) std::printf("COAST-WORK id=%d arcs=%zu roots=%zu states=%d rings=%d shore_calls=%d "
                "failed_floor=%d failed_shore=%d failed_draft=%d failed_commit=%d blocked_shore=%d early_short_bank=%d accepted=%d bad_wet_joint=%d\n",
                fitId, arcs.size(), roots.size(), totalWork, loops, joinCalls, badFloor, badJoin, badAudit, badAccess,
                blockedShoreDrafts, insufficientBankSpan, committed, blockedWetJoints);
            if (countContactWork) {
                draftShoreWork.Report(fitId, "draft");
                wetRepairWork.Report(fitId, "wet-repair");
            }
            return built;
        }
        bool frontRampSeed=false;
        constexpr double fullTurn = 6.283185307179586;
        int islandWinding = 0;
        const auto computeIslandAngle = [&](const Port& at) {
            return std::atan2(at.y + .5 * DY[at.dir] - islandY, at.x + .5 * DX[at.dir] - islandX);
        };
        std::vector<std::array<double, 4>> islandAngles;
        if (islandTarget) {
            islandAngles.resize(surfaces.size());
            for (int y = top; y <= bottom; ++y) for (int x = left; x <= right; ++x)
                for (int dir = 0; dir < 4; ++dir)
                    islandAngles[indexAt({x, y})][dir] = computeIslandAngle({x, y, dir});
        }
        const auto islandAngle = [&](const Port& at) {
            const int index = indexAt({at.x, at.y});
            return index >= 0 ? islandAngles[index][at.dir] : computeIslandAngle(at);
        };
        const auto islandAdvance = [&](const Piece& piece) {
            const auto& art = arts[piece.art];
            const auto in = At(piece.p, art.shape.ports[piece.in]);
            const auto out = At(piece.p, art.shape.ports[piece.in ^ 1]);
            return islandWinding * std::remainder(islandAngle(out) - islandAngle(in), fullTurn);
        };
        const auto walk=[&](auto&& self,int winding,int rampCount,int material,int wetCount,double swept)->bool {
            ++totalWork;maxDepth=(std::max)(maxDepth,static_cast<int>(path.size()));if(--budget<0)return false;
            const auto& p=path.back();const auto& art=arts[p.art];const auto& e=art.shape.ports[p.in^1];
            const auto at=Across(At(p.p,e));const auto& first=path.front();const auto start=At(first.p,arts[first.art].shape.ports[first.in]);
            const int firstMaterial=CliffMaterial(arts[first.art].shape,arts[first.art].shape.ports[first.in]);
            if(profileDedup && islandTarget && frontRampSeed && variation==5 && path.size()==5
                && std::any_of(path.begin(),path.end(),[&](const Piece& q){return q.p.x==104 && q.p.y==150 && RampSide(arts[q.art])==1;}))
                std::printf("ISLAND-SEED-ENTRY last=%d/%d/%d at=%d,%d start=%d,%d/%d/%d closed=%d\n",art.shape.slot,p.in,e.dir,e.x,e.y,
                    start.x,start.y,start.dir,start.side,KeyOf(at)==KeyOf(start)?1:0);
            if(KeyOf(at)==KeyOf(start) && path.size()>=8 && (!islandTarget || swept > fullTurn - .1)
                && (!firstMaterial || !material || material==firstMaterial)
                && CompatibleCliffPorts(art.shape,e,arts[first.art].shape,arts[first.art].shape.ports[first.in]) && submit())return true;
            if(path.size()>edge.size()*2+16)return false;
            if(fastPass) {
                const int restriction=art.ramp?1:art.shape.kind==Kind::WaterCliff && art.shape.slot<=22?2:0;
                const SearchState state{KeyOf(at),material,rampCount,restriction,wetCount>0,winding};
                const auto prior=bestLength.find(state);
                if(prior!=bestLength.end() && prior->second<=path.size()){++dominated;return false;}
                bestLength[state]=path.size();
            }
            std::vector<MapGenShorePath::Point> tail;
            double walked=0;
            for(auto prior=path.rbegin();prior!=path.rend() && walked<12;++prior) {
                const auto& shape=arts[prior->art].shape;
                const auto& pi=shape.ports[prior->in];const auto& po=shape.ports[prior->in^1];
                const MapGenShorePath::Point one{prior->p.x+pi.x+.5*DX[pi.dir],prior->p.y+pi.y+.5*DY[pi.dir]};
                const MapGenShorePath::Point two{prior->p.x+po.x+.5*DX[po.dir],prior->p.y+po.y+.5*DY[po.dir]};
                walked+=std::hypot(two.first-one.first,two.second-one.second);tail.push_back(one);
            }
            std::reverse(tail.begin(),tail.end());
            tail.emplace_back(at.x-.5*DX[at.dir],at.y-.5*DY[at.dir]);
            struct Choice {Piece p;int rank,winding;double swept;};std::vector<Choice> choices;
            const bool frontRoot=islandTarget && (frontRampSeed || RampSide(arts[first.art])==1
                || (arts[first.art].shape.kind==Kind::WaterCliff && arts[first.art].shape.slot>=24 && arts[first.art].shape.slot<=27));
            for (const auto& nextArt : continuation[p.art][p.in]) {
                const size_t n = nextArt.first;
                const int in = nextArt.second;
                const auto& a=arts[n];if(a.ramp && ((!config_.connectivity && !islandTarget) || rampCount>=2))continue;
                const auto& input=a.shape.ports[in];const auto& out=a.shape.ports[in^1];
                const bool frontWetPiece=a.shape.kind==Kind::WaterCliff && a.shape.slot>=24 && a.shape.slot<=27;
                const int incomingMaterial=CliffMaterial(a.shape,input);
                if(material && incomingMaterial && material!=incomingMaterial)continue;
                const int hx=out.dir%2?0:(out.side==1?-1:1),hy=out.dir%2?(out.side==1?-1:1):0;
                const int nextWinding=DX[out.dir]*hy-DY[out.dir]*hx;
                if(nextWinding!=winding && (!islandTarget || input.side==out.side))continue;
                const int ax=at.x-input.x,ay=at.y-input.y;if(!fit(a,ax,ay))continue;
                const Piece nextPiece{{ax,ay,0,datum,true},static_cast<int>(n),in};
                const double advance = islandTarget ? islandAdvance(nextPiece) : 0;
                const double nextSweep = swept + advance;
                if (islandTarget && (advance < -.38 || nextSweep < -.45 || nextSweep > fullTurn + .45)) continue;
                int mismatch=0;for(const auto& f:a.shape.frames)if(!a.ramp || f.z==0 || f.z==4)mismatch+=wantedAt({ax+f.x,ay+f.y})!=(f.z>0);
                const int dist=distanceToOutline({ax+out.x,ay+out.y});
                const int contourLimit=islandTarget && (frontRampSeed || RampSide(arts[path.front().art])==1)?6:3;
                if(dist>contourLimit)continue;
                int rank=mismatch*65+portMismatch(a,ax,ay)*110+dist*35+static_cast<int>(CoordHash(ax,ay,seed+a.shape.slot)%23);
                if(islandTarget) {
                    const auto next=Across(At({ax,ay,0,datum,true},out));
                    const int close=std::abs(next.x-start.x)+std::abs(next.y-start.y);
                    // The contour must enclose the usable upper floor.
                    // A nearby return early in the walk only closes a
                    // narrow strip next to the ramp.
                    if (swept > 4.5) rank += close * 18;
                    rank -= static_cast<int>(advance * 440);
                    if(!wetCount && a.shape.kind==Kind::WaterCliff && a.shape.slot<=22)rank-=350;
                    if(frontRoot && frontWetPiece)rank-=350;
                    for(const auto& port:a.shape.ports)if(port.domain==Domain::Shore && !portMap.count(KeyOf(Across(At({ax,ay,0,datum,true},port)))))rank+=180;
                }
                int straight=0;
                for(auto prior=path.rbegin();prior!=path.rend();++prior) {
                    const auto& shape=arts[prior->art].shape;
                    if(shape.ports[prior->in^1].dir!=out.dir)break;
                    ++straight;
                }
                if(straight>=2)rank+=(islandTarget?70:35)*straight*straight;
                tail.emplace_back(ax+out.x+.5*DX[out.dir],ay+out.y+.5*DY[out.dir]);
                const auto tailStyle=MapGenPathStyle::TailNativeMeasure(tail,directionCatalogue);
                rank+=static_cast<int>((bridgeAnchor?tailStyle.headingPenalty:tailStyle.penalty)*240);tail.pop_back();
                if(a.ramp) {
                    const bool preferred = a.shape.slot == 101 + preferredRampKit;
                    if (islandTarget && fastPass && !preferred) continue;
                    rank+=rampCount?400:-400;
                    if(islandTarget)rank+=preferred?-250:250;
                }
                const auto family=[](const Art& item) {
                    int slot=item.shape.slot;
                    if(item.ramp)return 200+slot;
                    if(item.shape.kind==Kind::WaterCliff && slot>=23)return 100+slot;
                    if(slot==4)return 3;
                    for(int first:{5,9,12,15,23,35})if(slot>=first && slot<=first+2)return first;
                    if(slot==20)return 19;return slot;
                };
                const int currentFamily=family(a);int repeated=0;
                for(auto prior=path.rbegin();prior!=path.rend() && family(arts[prior->art])==currentFamily;++prior)++repeated;
                rank+=repeated*repeated*70;
                if(path.size()>=3 && currentFamily==family(arts[path[path.size()-2].art])
                    && family(art)==family(arts[path[path.size()-3].art]))rank+=200;
                choices.push_back({nextPiece,rank,nextWinding,nextSweep});
            }
            std::sort(choices.begin(),choices.end(),[](const Choice& a,const Choice& b){return a.rank<b.rank;});
            if(profileDedup && islandTarget && frontRampSeed && variation==5 && path.size()==5
                && std::any_of(path.begin(),path.end(),[&](const Piece& q){return q.p.x==104 && q.p.y==150 && RampSide(arts[q.art])==1;}))
                std::printf("ISLAND-SEED-CHOICES count=%zu\n",choices.size());
            for(const auto& c:choices) {
                const auto& a=arts[c.p.art];markOccupied(c.p,true);
                const auto& out=a.shape.ports[c.p.in^1];const int outgoingMaterial=CliffMaterial(a.shape,out);
                path.push_back(c.p);if(self(self,c.winding,rampCount+a.ramp,out.side==2?0:outgoingMaterial?outgoingMaterial:material,
                    wetCount+(a.shape.kind==Kind::WaterCliff),c.swept))return true;
                path.pop_back();markOccupied(c.p,false);
                if(budget<0)break;
            }
            return false;
        };
        struct Root {Piece p;int rank;};std::vector<Root> roots;
        using RootKey=std::tuple<int,int,int,std::vector<int>>;
        std::set<RootKey> rootKeys;
        const auto rootShapeKey=[&](int artIndex) {
            const auto& art=arts[artIndex];const auto& shape=art.shape;
            std::vector<int> key{static_cast<int>(shape.kind),shape.slot,shape.width,shape.height,art.ramp?1:0,
                static_cast<int>(shape.frames.size()),static_cast<int>(shape.ports.size())};
            for(const auto& frame:shape.frames) {
                key.push_back(frame.x);key.push_back(frame.y);key.push_back(frame.sub);key.push_back(frame.z);
                key.push_back(frame.ramp);key.push_back(frame.terrain);
            }
            for(const auto& port:shape.ports) {
                key.push_back(port.x);key.push_back(port.y);key.push_back(port.dir);key.push_back(port.side);
                key.push_back(port.datum);key.push_back(static_cast<int>(port.domain));
            }
            return key;
        };
        const auto addRoot=[&](Piece piece,int rank) {
            const RootKey key{piece.p.x,piece.p.y,piece.in,rootShapeKey(piece.art)};
            if(rootKeys.insert(key).second)roots.push_back({piece,rank});
        };
        if(bridgeAnchor && fit(arts[bridgeRoot],bridgeAnchor->x,bridgeAnchor->y))
            for(int in=0;in<2;++in)addRoot({{bridgeAnchor->x,bridgeAnchor->y,0,datum,true},static_cast<int>(bridgeRoot),in},-100000);
        std::set<XY> origins;
        if (contact) {
            origins.insert(contact->shore);
            if (intoLake) for (const auto& xy : edge)
                if (surfaceAt(xy) == 2 && (xy.first % 3 == 0 || xy.second % 3 == 0)) origins.insert(xy);
        } else origins.emplace(audit.pieces[coast[begin]].x,audit.pieces[coast[begin]].y);
        std::set<size_t> sections;
        for(size_t step=0;!contact && step<count;++step) {
            const auto& p=audit.pieces[coast[(begin+step)%coast.size()]];const auto& s=original.shapes.at(p.tile);
            if(std::any_of(s.ports.begin(),s.ports.end(),[](const Port& e){return e.side==1;}) && sections.insert(step*8/count).second)origins.emplace(p.x,p.y);
        }
        if(islandTarget && !bridgeAnchor) {
            std::vector<XY> rampOrigins(edge.begin(),edge.end());
            std::sort(rampOrigins.begin(),rampOrigins.end(),[&](XY a,XY b){return CoordHash(a.first,a.second,seed)<CoordHash(b.first,b.second,seed);});
            if(rampOrigins.size()>16)rampOrigins.resize(16);
            for(const auto origin:rampOrigins)for(int y=origin.second-5;y<=origin.second+1;++y)for(int x=origin.first-5;x<=origin.first+1;++x)for(size_t n=0;n<arts.size();++n) {
                const auto& a=arts[n];if(!a.ramp || !fit(a,x,y))continue;
                int mismatch=0;bool high=false;
                for(const auto& f:a.shape.frames)if(f.z==0 || f.z==4) {
                    mismatch+=wantedAt({x+f.x,y+f.y})!=(f.z>0);high|=f.z==4 && wantedAt({x+f.x,y+f.y});
                }
                if(!high)continue;
                for(int in=0;in<2;++in) {
                    const auto& out=a.shape.ports[in^1];const int dist=distanceToOutline({x+out.x,y+out.y});
                    const int contourLimit=RampSide(a)==1?6:3;
                    if(dist>contourLimit)continue;
                    addRoot({{x,y,0,datum,true},static_cast<int>(n),in},mismatch*65+portMismatch(a,x,y)*110+dist*35+static_cast<int>(CoordHash(x,y,seed+in+a.shape.slot)%31));
                }
            }
        }
        if(!bridgeAnchor)for(const auto origin:origins)for(int y=origin.second-2;y<=origin.second+3;++y)for(int x=origin.first-2;x<=origin.first+3;++x)for(size_t n=0;n<arts.size();++n) {
            const auto& a=arts[n];const bool back=a.shape.kind==Kind::Cliff && std::all_of(a.shape.ports.begin(),a.shape.ports.end(),[](const Port& e){return e.side==2;});
            const bool frontTransition=a.shape.kind==Kind::WaterCliff && a.shape.slot>=24 && a.shape.slot<=27;
            if(a.ramp || (!back && !frontTransition && (a.shape.kind!=Kind::WaterCliff || a.shape.slot>22)) || !fit(a,x,y))continue;
            if(!std::any_of(a.shape.frames.begin(),a.shape.frames.end(),[&](const Frame& f){return f.z==4 && wantedAt({x+f.x,y+f.y});}))continue;
            for(int in=0;in<2;++in) {
                int mismatch=0;for(const auto& f:a.shape.frames)mismatch+=wantedAt({x+f.x,y+f.y})!=(f.z>0);
                int rank = mismatch*20+portMismatch(a,x,y)*110+(a.shape.slot==5 || a.shape.slot==15?0:30)+static_cast<int>(CoordHash(x,y,seed+in+a.shape.slot)%31);
                if (intoLake && a.shape.kind == Kind::WaterCliff && a.shape.slot <= 22
                    && std::any_of(a.shape.frames.begin(), a.shape.frames.end(), [&](const Frame& f) {
                        return f.z > 0 && surfaceAt({x + f.x, y + f.y}) == 2;
                    })) rank -= 240;
                addRoot({{x,y,0,datum,true},static_cast<int>(n),in},rank);
            }
        }
        std::sort(roots.begin(),roots.end(),[](const Root& a,const Root& b){
            return std::tie(a.rank,a.p.p.x,a.p.p.y,a.p.art,a.p.in)<std::tie(b.rank,b.p.p.x,b.p.p.y,b.p.art,b.p.in);
        });
        ++attempts;
        std::vector<size_t> selectedRoots;
        if(islandTarget) {
            std::array<std::vector<size_t>, 4> rampRoots;
            std::vector<size_t> frontTransitions, cliffRoots;
            for(size_t i=0;i<roots.size();++i) {
                const auto& art=arts[roots[i].p.art];
                if(art.shape.kind==Kind::WaterCliff && art.shape.slot>=24 && art.shape.slot<=27) {
                    frontTransitions.push_back(i);continue;
                }
                if (art.ramp) rampRoots[art.shape.slot - 101].push_back(i);
                else cliffRoots.push_back(i);
            }
            // Give the chosen face the first pass on every outline before
            // an easier ramp on a different face can take its place.
            const bool preferredOnly = searchPhase == 0;
            const int orientations = preferredOnly ? 1 : 4;
            for (size_t rank = 0; rank < 8; ++rank) {
                for (int offset = 0; offset < orientations; ++offset) {
                    const auto& candidates = rampRoots[(preferredRampKit + offset) % 4];
                    if (rank < candidates.size()) selectedRoots.push_back(candidates[rank]);
                }
                if ((!preferredOnly || preferredRampKit < 2) && rank < frontTransitions.size())
                    selectedRoots.push_back(frontTransitions[rank]);
            }
            for (size_t i = 0; i < (std::min)(preferredOnly ? size_t(4) : size_t(12), cliffRoots.size()); ++i)
                selectedRoots.push_back(cliffRoots[i]);
        } else {
            for(size_t i=0;i<(std::min)(size_t(16),roots.size());++i)selectedRoots.push_back(i);
        }
        struct FrontSeed {std::vector<Piece> path;int rank=0;int cliffLength=0;};
        const auto frontSeeds=[&](const Root& root) {
            std::vector<FrontSeed> result;
            if(!islandTarget || !arts[root.p.art].ramp || RampSide(arts[root.p.art])!=1)return result;
            struct SideSeed {std::vector<Piece> cliffs;Piece transition;int rank=0;int depth=0;};
            const auto& occupy = markOccupied;
            const auto nativeCliff=[](const Art& art) {
                return art.shape.kind==Kind::Cliff && art.shape.ports.size()==2
                    && art.shape.ports[0].domain==Domain::Cliff && art.shape.ports[1].domain==Domain::Cliff;
            };
            const auto nativeTransition=[](const Art& art) {
                return art.shape.kind==Kind::WaterCliff && art.shape.slot>=23 && art.shape.slot<=28
                    && art.shape.ports.size()>=3 && art.shape.ports[0].domain==Domain::Cliff
                    && art.shape.ports[1].domain==Domain::Cliff;
            };
            const auto& ramp=arts[root.p.art];
            const auto sideSeeds=[&](int rampPort,bool left) {
                std::vector<SideSeed> found,dryEnds;
                struct State {std::vector<Piece> cliffs;int rank=0;};
                std::vector<State> frontier;
                const auto rootTarget=Across(At(root.p.p,ramp.shape.ports[rampPort]));
                std::set<std::tuple<int,int,int,int>> seenCliffs;
                for(size_t n=0;n<arts.size();++n)if(nativeCliff(arts[n]))for(int connection=0;connection<2;++connection) {
                    const auto& item=arts[n];const auto& port=item.shape.ports[connection];
                    if(port.dir!=rootTarget.dir || port.side!=rootTarget.side
                        || !CompatibleCliffPorts(ramp.shape,ramp.shape.ports[rampPort],item.shape,port))continue;
                    const int x=rootTarget.x-port.x,y=rootTarget.y-port.y;if(!fit(item,x,y))continue;
                    Piece piece{{x,y,0,datum,true},static_cast<int>(n),left?connection^1:connection};
                    const auto key=std::make_tuple(x,y,item.shape.slot,piece.in);
                    if(!seenCliffs.insert(key).second)continue;
                    frontier.push_back({{piece},portMismatch(item,x,y)*110
                        +static_cast<int>(CoordHash(x,y,seed+item.shape.slot)%31)});
                }
                const int maximumCliffs=(std::min)(16,(std::max)(6,static_cast<int>(edge.size()/3)));
                for(int depth=1;depth<=maximumCliffs && !frontier.empty();++depth) {
                    std::sort(frontier.begin(),frontier.end(),[](const State& a,const State& b){return a.rank<b.rank;});
                    if(frontier.size()>24)frontier.resize(24);
                    std::vector<State> nextFrontier;
                    std::set<std::vector<std::tuple<int,int,int,int>>> seenPaths;
                    for(const auto& state:frontier) {
                        for(const auto& cliff:state.cliffs)occupy(cliff,true);
                        const auto& outer=state.cliffs.back();const auto& outerShape=arts[outer.art].shape;
                        const int openIndex=left?outer.in:(outer.in^1);
                        const auto& open=outerShape.ports[openIndex];const auto target=Across(At(outer.p,open));
                        dryEnds.push_back({state.cliffs,Piece{{},-1,0},state.rank-depth*45,depth});
                        for(size_t n=0;n<arts.size();++n)if(nativeTransition(arts[n])) {
                            const auto& wet=arts[n];
                            for(size_t connector=0;connector<wet.shape.ports.size();++connector) {
                                const auto& port=wet.shape.ports[connector];if(port.domain!=Domain::Cliff)continue;
                                if(port.dir!=target.dir || port.side!=target.side
                                    || !CompatibleCliffPorts(outerShape,open,wet.shape,port))continue;
                                const int x=target.x-port.x,y=target.y-port.y;if(!fit(wet,x,y))continue;
                                const Piece transition{{x,y,0,datum,true},static_cast<int>(n),left?static_cast<int>(connector)^1:static_cast<int>(connector)};
                                occupy(transition,true);
                                bool extendable=false;
                                const auto& exit=wet.shape.ports[transition.in^1];const auto nextAt=Across(At(transition.p,exit));
                                for(const auto& next:arts)if((nativeCliff(next) || nativeTransition(next)))
                                    for(size_t nextPortIndex=0;nextPortIndex<next.shape.ports.size();++nextPortIndex) {
                                        const auto& nextPort=next.shape.ports[nextPortIndex];
                                        if(nextPort.domain!=Domain::Cliff || nextPort.dir!=nextAt.dir || nextPort.side!=nextAt.side
                                            || !CompatibleCliffPorts(wet.shape,exit,next.shape,nextPort))continue;
                                        const int nextX=nextAt.x-nextPort.x,nextY=nextAt.y-nextPort.y;
                                        if(fit(next,nextX,nextY))extendable=true;
                                    }
                                occupy(transition,false);
                                if(extendable)found.push_back({state.cliffs,transition,state.rank
                                    +portMismatch(wet,x,y)*110+static_cast<int>(CoordHash(x,y,seed+wet.shape.slot)%31)-depth*45,depth});
                            }
                        }
                        if(depth<maximumCliffs)for(size_t n=0;n<arts.size();++n)if(nativeCliff(arts[n]))
                            for(int connection=0;connection<2;++connection) {
                                const auto& item=arts[n];const auto& port=item.shape.ports[connection];
                                if(port.dir!=target.dir || port.side!=target.side
                                    || !CompatibleCliffPorts(outerShape,open,item.shape,port))continue;
                                const int x=target.x-port.x,y=target.y-port.y;if(!fit(item,x,y))continue;
                                Piece piece{{x,y,0,datum,true},static_cast<int>(n),left?connection^1:connection};
                                auto cliffs=state.cliffs;cliffs.push_back(piece);
                                std::vector<std::tuple<int,int,int,int>> key;
                                for(const auto& part:cliffs)key.emplace_back(part.p.x,part.p.y,arts[part.art].shape.slot,part.in);
                                if(!seenPaths.insert(std::move(key)).second)continue;
                                nextFrontier.push_back({std::move(cliffs),state.rank+portMismatch(item,x,y)*110
                                    +static_cast<int>(CoordHash(x,y,seed+item.shape.slot)%31)-depth*45});
                            }
                        for(const auto& cliff:state.cliffs)occupy(cliff,false);
                    }
                    std::sort(nextFrontier.begin(),nextFrontier.end(),[](const State& a,const State& b){return a.rank<b.rank;});
                    if(nextFrontier.size()>24)nextFrontier.resize(24);frontier=std::move(nextFrontier);
                }
                const auto selectByDepth=[&](std::vector<SideSeed>& options) {
                    std::sort(options.begin(),options.end(),[](const SideSeed& a,const SideSeed& b){return a.rank<b.rank;});
                    std::vector<SideSeed> selected;
                    for(int depth=1;depth<=maximumCliffs;++depth) {
                        int count=0;
                        for(const auto& option:options)if(option.depth==depth && count++<4)selected.push_back(option);
                    }
                    return selected;
                };
                return std::make_pair(selectByDepth(dryEnds),selectByDepth(found));
            };
            const auto leftCandidates=sideSeeds(root.p.in,true);
            const auto rightCandidates=sideSeeds(root.p.in^1,false);
            const auto& leftDryOptions=leftCandidates.first;const auto& leftOptions=leftCandidates.second;
            const auto& rightDryOptions=rightCandidates.first;const auto& rightOptions=rightCandidates.second;
            std::set<std::vector<PlacementKey>> seen;
            std::map<int,int> countByLength;
            const auto addPrefix=[&](const SideSeed& left,bool leftWet,const SideSeed& right,bool rightWet) {
                if(!leftWet && !rightWet)return;
                if(left.depth+right.depth<(leftWet?0:1)+(rightWet?0:1))return;
                std::vector<Piece> addedLeft,addedRight;bool leftWetAdded=false,rightWetAdded=false;
                bool fits=true;
                for(const auto& piece:left.cliffs) {
                    if(!fit(arts[piece.art],piece.p.x,piece.p.y)){fits=false;break;}
                    occupy(piece,true);addedLeft.push_back(piece);
                }
                if(fits && leftWet) {
                    if(!fit(arts[left.transition.art],left.transition.p.x,left.transition.p.y))fits=false;
                    else {occupy(left.transition,true);leftWetAdded=true;}
                }
                if(fits)for(const auto& piece:right.cliffs) {
                    if(!fit(arts[piece.art],piece.p.x,piece.p.y)){fits=false;break;}
                    occupy(piece,true);addedRight.push_back(piece);
                }
                if(fits && rightWet) {
                    if(!fit(arts[right.transition.art],right.transition.p.x,right.transition.p.y))fits=false;
                    else {occupy(right.transition,true);rightWetAdded=true;}
                }
                if(fits) {
                    std::vector<Piece> prefix;
                    if(leftWet)prefix.push_back(left.transition);
                    for(auto it=left.cliffs.rbegin();it!=left.cliffs.rend();++it)prefix.push_back(*it);
                    prefix.push_back(root.p);for(const auto& piece:right.cliffs)prefix.push_back(piece);
                    if(rightWet)prefix.push_back(right.transition);
                    const auto start=At(prefix.front().p,arts[prefix.front().art].shape.ports[prefix.front().in]);
                    const auto finish=Across(At(prefix.back().p,arts[prefix.back().art].shape.ports[prefix.back().in^1]));
                    if(KeyOf(start)!=KeyOf(finish)) {
                        std::vector<PlacementKey> key;
                        for(const auto& piece:prefix)for(auto part:arts[piece.art].parts) {
                            part.x+=piece.p.x;part.y+=piece.p.y;part.datum=datum;key.emplace_back(part.x,part.y,part.tile,part.datum);
                        }
                        std::sort(key.begin(),key.end());const int length=left.depth+right.depth;
                        if(seen.insert(key).second && countByLength[length]<3) {
                            ++countByLength[length];result.push_back({std::move(prefix),left.rank+right.rank+(leftWet&&rightWet?250:0),length});
                        }
                    }
                }
                if(rightWetAdded)occupy(right.transition,false);
                for(const auto& piece:addedRight)occupy(piece,false);
                if(leftWetAdded)occupy(left.transition,false);
                for(const auto& piece:addedLeft)occupy(piece,false);
            };
            for(const auto& left:leftOptions)for(const auto& right:rightDryOptions)addPrefix(left,true,right,false);
            for(const auto& left:leftDryOptions)for(const auto& right:rightOptions)addPrefix(left,false,right,true);
            for(const auto& left:leftOptions)for(const auto& right:rightOptions)addPrefix(left,true,right,true);
            std::map<int,FrontSeed> byLength;
            for(auto& candidate:result) {
                const auto found=byLength.find(candidate.cliffLength);
                if(found==byLength.end() || candidate.rank<found->second.rank)byLength[candidate.cliffLength]=std::move(candidate);
            }
            std::vector<FrontSeed> distinct;for(auto& entry:byLength)distinct.push_back(std::move(entry.second));
            if(distinct.size()<=3)return distinct;
            std::vector<FrontSeed> balanced;
            for(const size_t index:{size_t(0),distinct.size()/2,distinct.size()-1})balanced.push_back(std::move(distinct[index]));
            return balanced;
        };
        timing.Begin(CoastReturnSearch);
        for(size_t i=0;i<selectedRoots.size() && !committed;++i) {
            const auto& root=roots[selectedRoots[i]];const auto& a=arts[root.p.art];
            const int priorLoops=loops,priorJoin=badJoin,priorAudit=badAudit,priorAccess=badAccess;
            fastPass=searchPhase==0;bestLength.clear();
            const auto rootKey=std::make_tuple(coast.front(),outline,selectedRoots[i]);
            const int allowance=static_cast<int>(2000+edge.size()*10)-fastSpent[rootKey];
            const int phaseBudget=fastPass?(std::min)(allowance,600):allowance;
            std::fill(occupied.begin(), occupied.end(), 0);markOccupied(root.p,true);
            auto starts = !fastPass && a.ramp && RampSide(a) == 1
                ? frontSeeds(root) : std::vector<FrontSeed>{};
            if(starts.empty())starts.push_back({{root.p},root.rank});
            else starts.push_back({{root.p},root.rank+1000});
            wchar_t stepDirectory[32768]={};
            static bool capturedIslandSteps=false;
            if(islandTarget && !capturedIslandSteps
                && GetEnvironmentVariableW(L"RMG_CAPTURE_ISLAND_STEPS",stepDirectory,static_cast<DWORD>(std::size(stepDirectory)))>0
                && starts.front().path.size()>1 && std::any_of(starts.front().path.begin(),starts.front().path.end(),[&](const Piece& q) {
                    const auto& shape=arts[q.art].shape;return shape.kind==Kind::WaterCliff && shape.slot>=23 && shape.slot<=28;
                })) {
                const auto capture=[&](const std::vector<Piece>& stage,int number) {
                    auto trial=beforeIsland?*beforeIsland:original;std::vector<Placement> placed;
                    std::set<XY> changed;std::map<XY,int> intendedLevels;
                    for(const auto& piece:stage) {
                        const auto& item=arts[piece.art];
                        for(const auto& frame:item.shape.frames) {
                            const XY at{piece.p.x+frame.x,piece.p.y+frame.y};changed.insert(at);intendedLevels[at]=datum+frame.z;
                        }
                        for(auto part:item.parts) {part.x+=piece.p.x;part.y+=piece.p.y;part.datum=datum;placed.push_back(part);}
                    }
                    std::vector<Placement> removed;std::vector<int> removedIds;std::set<XY> fragments;
                    const auto initial=beforeIsland?Check(*beforeIsland):Check(original);
                    for(size_t id=0;id<initial.pieces.size();++id) {
                        const auto& p=initial.pieces[id];
                        const auto& shape=trial.shapes.at(p.tile);
                        if(shape.kind!=Kind::Shore && !OpenWater(shape))continue;
                        bool touched=false;for(const auto& frame:shape.frames)touched|=changed.count({p.x+frame.x,p.y+frame.y})!=0;
                        if(!touched)continue;
                        if(p.complete) {removed.push_back({p.x,p.y,p.tile,p.datum,true});removedIds.push_back(static_cast<int>(id));}
                        else for(const auto& frame:shape.frames) {
                            const XY at{p.x+frame.x,p.y+frame.y};
                            const auto cell=trial.cells.find(at);
                            if(cell!=trial.cells.end() && cell->second.tile==p.tile && cell->second.sub==frame.sub)fragments.insert(at);
                        }
                    }
                    Snapshot cleared;if(!StageReplacement(trial,removed,{},cleared))return false;
                    for(const auto at:fragments) {
                        auto& cell=cleared.cells.at(at);cell.tile=greenTileIndex_;cell.sub=cell.ramp=0;cell.level=datum;cell.sand=true;
                    }
                    for(int id:removedIds) {
                        const auto& p=initial.pieces[id];const auto& shape=trial.shapes.at(p.tile);
                        for(const auto& frame:shape.frames) {
                            const XY at{p.x+frame.x,p.y+frame.y};auto& cell=cleared.cells.at(at);
                            const bool dry=shape.kind==Kind::Shore && frame.terrain==14;
                            cell.tile=dry?greenTileIndex_:WaterFillTile();
                            cell.sub=cell.ramp=0;cell.sand=dry;
                        }
                    }
                    for(const auto& entry:intendedLevels) {
                        auto& cell=cleared.cells.at(entry.first);cell.tile=0;cell.sub=cell.ramp=0;cell.level=entry.second;cell.sand=false;
                    }
                    Snapshot staged;if(!StageReplacement(cleared,{},placed,staged)) {std::printf("ISLAND-STEP-%d stage-reject pieces=%zu\n",number,placed.size());return false;}
                    std::printf("ISLAND-STEP-%d PIECES",number);
                    for(const auto& piece:stage) {
                        const auto& art=arts[piece.art];std::printf(" [%s%d@%d,%d in%d]",
                            art.shape.kind==Kind::WaterCliff?"WC":art.shape.kind==Kind::Cliff?"C":"R",
                            art.shape.slot,piece.p.x,piece.p.y,piece.in);
                    }
                    std::printf("\n");
                    auto merged=trial;for(const auto& entry:staged.cells)merged.cells.at(entry.first)=entry.second;
                    wchar_t path[32768]={};swprintf_s(path,L"MapGenerator\\Release\\IslandSlopeBalance\\frozen-v1\\island-step-%d.state",number);
                    FILE* out=nullptr;const errno_t openError=_wfopen_s(&out,path,L"wt");
                    if(openError || !out){std::printf("ISLAND-STEP-%d open-reject=%d path=%ls\n",number,static_cast<int>(openError),path);return false;}
                    fwprintf(out,L"%d %d %d\n",size_.mapWidth,size_.mapHeight,baseLevel_);
                    for(const auto& entry:merged.cells) {
                        const auto& cell=entry.second;const auto xy=entry.first;
                        fwprintf(out,L"%d %d %d %d %d %d %d 0 %d %d\n",xy.first,xy.second,cell.tile,cell.sub,
                            cell.level,cell.ramp,cell.locked?1:0,cell.overlay,cell.overlayData);
                    }
                    const bool saved=ferror(out)==0;fclose(out);if(!saved)std::printf("ISLAND-STEP-%d write-reject\n",number);return saved;
                };
                const auto& preview=starts.front().path;size_t rampIndex=0;
                while(rampIndex<preview.size() && !arts[preview[rampIndex].art].ramp)++rampIndex;
                if(rampIndex<preview.size()) {
                    std::vector<Piece> first{preview[rampIndex]};const bool firstSaved=capture(first,1);
                    std::vector<Piece> second=first;
                    for(size_t distance=1;distance<preview.size();++distance) {
                        if(rampIndex>=distance && arts[preview[rampIndex-distance].art].shape.kind==Kind::Cliff) {
                            second.insert(second.begin(),preview[rampIndex-distance]);break;
                        }
                    }
                    for(size_t index=rampIndex+1;index<preview.size();++index)
                        if(arts[preview[index].art].shape.kind==Kind::Cliff) {second.push_back(preview[index]);break;}
                    const bool secondSaved=capture(second,2),thirdSaved=capture(preview,3);
                    std::printf("ISLAND-STEPS ramp=%d cliffs=%d transitions=%d cliff-seed=%zu complete-seed=%zu\n",
                        firstSaved?1:0,secondSaved?1:0,thirdSaved?1:0,second.size(),preview.size());
                    capturedIslandSteps=true;
                }
            }
            int spent=0;
            for(size_t seedIndex=0;seedIndex<starts.size() && !committed;++seedIndex) {
                const int remaining=phaseBudget-spent;if(remaining<=0)break;
                budget=remaining/static_cast<int>(starts.size()-seedIndex);
                const int initialBudget=budget;
                path=starts[seedIndex].path;std::fill(occupied.begin(), occupied.end(), 0);frontRampSeed=false;
                int rampCount=0,wetCount=0,material=0,winding=0;
                double swept = 0;
                for(size_t n=0;n<path.size();++n) {
                    const auto& piece=path[n];const auto& item=arts[piece.art];
                    const auto& input=item.shape.ports[piece.in];const auto& output=item.shape.ports[piece.in^1];
                    markOccupied(piece,true);
                    rampCount+=item.ramp;wetCount+=item.shape.kind==Kind::WaterCliff;
                    frontRampSeed|=item.ramp && RampSide(item)==1;
                    if(!n)material=CliffMaterial(item.shape,input);
                    const int outgoingMaterial=CliffMaterial(item.shape,output);
                    material=output.side==2?0:outgoingMaterial?outgoingMaterial:material;
                    const int hx=output.dir%2?0:(output.side==1?-1:1),hy=output.dir%2?(output.side==1?-1:1):0;
                    winding=DX[output.dir]*hy-DY[output.dir]*hx;
                    if (islandTarget) {
                        if (n == 0) islandWinding = winding;
                        swept += islandAdvance(piece);
                    }
                }
                if(walk(walk,winding,rampCount,material,wetCount,swept)){committed=true;++built;break;}
                spent+=initialBudget-budget;
            }
            if(fastPass)fastSpent[rootKey]=(std::min)(allowance,spent);
            if(profileDedup && islandTarget && (a.ramp || (a.shape.kind==Kind::WaterCliff && a.shape.slot>=24 && a.shape.slot<=27)))
                std::printf("ISLAND-ROOT kind=%d side=%d slot=%d xy=%d,%d seeds=%zu seed-pieces=%zu phase=%d variation=%d work=%d loops=%d join=%d audit=%d access=%d\n",
                    static_cast<int>(a.shape.kind),RampSide(a),a.shape.slot,root.p.p.x,root.p.p.y,starts.size(),starts.front().path.size(),searchPhase,variation,
                    spent,loops-priorLoops,badJoin-priorJoin,badAudit-priorAudit,badAccess-priorAccess);
        }
        DiagLog("COASTAL-SEARCH desired=%zu components=%d edge=%zu roots=%zu work=%d depth=%d loops=%d no-ramp=%d floor=%d cross=%d blocked=%d small=%d max-area=%d join=%d audit=%d access=%d committed=%d",
            desired.size(),components,edge.size(),roots.size(),totalWork,maxDepth,loops,noRamp,badFloor,crossed,blockedFloor,smallFloor,maxFloor,badJoin,badAudit,badAccess,committed?1:0);
        if(profileDedup)std::printf("COAST-DEDUP island=%d phase=%d variation=%d work=%d dominated=%d submits=%d duplicates=%d joins=%d committed=%d\n",islandTarget?1:0,searchPhase,variation,totalWork,dominated,loops,duplicates,joinCalls,committed?1:0);
        if(committed) {
            // A new snapshot is necessary before another coastal transaction.
            // Independent subsequent calls can continue along the same coast.
            timing.Pause();
            return built+(!contact && quota>built?BuildCoastalCliffs(quota-built,islandX,islandY,islandMinimumLand,beforeIsland):0);
        }
    }
    if(!islandTarget && deferred.score<1000000 && RepairCoastJoints(deferred.scene)
        && commit(deferred.scene,deferred.placed,deferred.floor,deferred.datum,deferred.seed,deferred.ramps)) {
        DiagLog("COASTAL-DEFERRED repaired score=%d",deferred.score);
        timing.Pause();
        return 1+(quota>1?BuildCoastalCliffs(quota-1):0);
    }
    DiagLog("COASTAL-CLIFFS built=%d attempts=%d",built,attempts);return built;
}

void RandomMapGenerator::PrepareWaterShores()
{
    using namespace MapGenConnections;
    MapGenTiming::Steps timing("shores");
    PrepareRiverShoreStyle();
    const std::set<int> outlines(naturalShoreCodes_.begin(), naturalShoreCodes_.end());
    naturalShoreCodes_.clear();
    for (int code : outlines)
        VaryNaturalShore(code);
    timing.Mark("vary-lake-outlines");
    RepairCoastalContacts();
    timing.Mark("repair-coastal-contacts");
    if (outlines.empty()) return;

    // Solve shared river/lake openings once in their own work windows.
    // Validate the assembled map before handing unresolved issues to the
    // general repair used by the later native cliff/shore stage.
    const auto original = CaptureTerrainConnections();
    const auto prior = Check(original);
    if (prior.Count("shore_port")) {
        auto joined = original;
        RepairLocalShoreJoins(joined, prior, config_.mapRngSeed);
        const auto after = Check(joined);
        if (after.HardErrors() < prior.HardErrors()
            && PreservesHardConstraints(original, joined, prior, after) && WaterLandformsIntact(joined)) {
            ApplyTerrainConnectionChanges(joined);
            if (!after.HardErrors()) {
                timing.Mark("close-initial-shore-joins");
                return;
            }
        }
    }
    if (prior.HardErrors()) RepairTerrainConnections(256, 8, RepairScope::Shores);
    timing.Mark("close-initial-shore-joins");
}

bool RandomMapGenerator::GenerateCoastalSea(int targetWater, InlandWaterLayout waterLayout)
{
    const int land=static_cast<int>(config_.landType),water=waterAmount_;
    if ((land != 3 && land != 4) || targetWater <= 0) return false;
    const bool legacy = waterLayout == InlandWaterLayout::LegacyHighWater;
    struct Saved {MapCell* c;MapCell value;WorkCell work;};std::vector<Saved> cells;
    int minU=10000,maxU=-10000,minV=10000,maxV=-10000;
    CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(auto* c=it.Next()) {
        const int x=c->MapCoords&0xffff,y=static_cast<uint32_t>(c->MapCoords)>>16;
        minU=(std::min)(minU,x-y);maxU=(std::max)(maxU,x-y);minV=(std::min)(minV,x+y);maxV=(std::max)(maxV,x+y);
        cells.push_back({c,*c,WorkAt(x,y)});
    }
    const auto original=CaptureTerrainConnections();
    const auto originalDecor=decorativeTerrain_;
    const auto originalShores=naturalShoreCodes_;
    const auto originalShoreStyle=shoreStyleCells_;
    // Optional immutable checkpoints separate raw lake growth, shoreline
    // stamping and shore recovery when diagnosing a rejected sea outline.
    wchar_t seaCapture[32768]={};
    const bool captureSea=GetEnvironmentVariableW(L"RMG_CAPTURE_SEA_STAGES",seaCapture,static_cast<DWORD>(std::size(seaCapture)))>0;
    const auto saveSeaStage=[&](const char* stage,int attempt,const Snapshot* staged=nullptr) {
        if(!captureSea)return;
        CreateDirectoryW(seaCapture,nullptr);
        const std::string label=std::to_string(attempt)+"-"+stage;
        const std::wstring path=std::wstring(seaCapture)+L"/"+std::wstring(label.begin(),label.end())+L".state";
        if(GetFileAttributesW(path.c_str())!=INVALID_FILE_ATTRIBUTES)return;
        const auto live=staged?Snapshot{}:CaptureTerrainConnections();const auto& scene=staged?*staged:live;
        std::ofstream out(path.c_str());out<<size_.mapWidth<<' '<<size_.mapHeight<<' '<<baseLevel_<<'\n';
        for(const auto& e:scene.cells) {
            const auto& c=e.second;const auto at=e.first;const int mark=at.first+size_.workSide*at.second;
            out<<at.first<<' '<<at.second<<' '<<c.tile<<' '<<c.sub<<' '<<c.level<<' '<<c.ramp<<' '<<c.locked<<' '
                <<(decorativeTerrain_.empty()?0:int(decorativeTerrain_[mark]))<<' '<<c.overlay<<' '<<c.overlayData<<'\n';
        }
    };
    saveSeaStage("original-rivers",-1,&original);
    const auto random=rng_;const int oldUsed=usedWaterCells_,seaCode=genCode_;const unsigned salt=config_.mapRngSeed^0x5EA100u;
    const int seaSide=CoordHash(land,globalOptions_.seed04C,salt)%4;
    const std::vector<std::pair<double,double>> layouts[] = {
        {{1,-.4},{1,.45},{1,0}},
        {{-1,-.35},{1,.35},{-1,.45},{1,-.45}},
        {{-1,-1},{1,1},{-1,1},{1,-1}},
        {{1,0},{.05,-1},{.05,1},{1,-.6}},
    };
    int layout=CoordHash(land,globalOptions_.seed04C,salt^0xA21u)%std::size(layouts);
    unsigned openCoasts = 0;
    const int desiredWater = targetWater;
    const int allowance=static_cast<int>(cells.size()/100);
    int target=desiredWater;
    const int side=size_.workSide;bool smooth=false;const int rivers=plannedRiverPaths_;
    XY seaAnchor{};
    std::vector<XY> riverMouths;
    const auto mouthsRemainWet = [&](const Snapshot& scene) {
        if (riverMouths.empty()) return true;
        const auto connected = ConnectedWater(scene, seaAnchor, baseLevel_);
        return std::all_of(riverMouths.begin(), riverMouths.end(), [&](XY at) { return connected.count(at) != 0; });
    };
    const auto waterExcess = [&](const Snapshot& scene) {
        return static_cast<int>(std::count_if(scene.cells.begin(), scene.cells.end(), [&](const auto& entry) {
            const auto& cell = entry.second;
            if (cell.tile >= waterTileIndex_ && cell.tile < waterTileIndex_ + 14) return true;
            if (legacy || cell.tile < shorePieces_ || cell.tile >= shorePieces_ + 42) return false;
            const auto* frame = TileCellAttrAt(cell.tile, cell.sub);
            return frame && (frame->terrainType == 9 || frame->terrainType == 10);
        })) - desiredWater;
    };
    const auto apply = [&](const Snapshot& scene) {
        for (const auto& entry : scene.cells) {
            auto* cell = GetCellAt(entry.first.first, entry.first.second);
            const auto& value = entry.second;
            cell->IsoTileTypeIndex = value.tile;
            cell->Height = static_cast<uint8_t>(value.sub);
            cell->Level = value.level;
            cell->SlopeIndex = static_cast<uint8_t>(value.ramp);
        }
    };
    // Let a nearby arm of the main sea reach the existing river before any
    // shore pieces are chosen. Grow the raster water and let the same native
    // shore pass stamp the mouth together with the rest of the coastline.
    const auto growRiverMouth = [&]() {
        if (riverCourses_.empty()) return 0;
        std::set<XY> wet;
        for (const auto& saved : cells) {
            if (!IsWaterTile(saved.c)) continue;
            wet.emplace(saved.c->MapCoords & 0xffff, static_cast<uint32_t>(saved.c->MapCoords) >> 16);
        }
        std::vector<XY> sea;
        const auto visit = [](XY at, int d) { return XY{at.first + DX[d], at.second + DY[d]}; };
        while (!wet.empty()) {
            std::vector<XY> component{*wet.begin()};
            wet.erase(wet.begin());
            for (size_t i = 0; i < component.size(); ++i) for (int d = 0; d < 4; ++d) {
                const auto next = visit(component[i], d);
                if (wet.erase(next)) component.push_back(next);
            }
            if (component.size() > sea.size()) sea = std::move(component);
        }
        if (sea.empty()) return 0;
        const int maxGap = (std::max)(6, (std::min)(size_.mapWidth, size_.mapHeight) / 4);
        struct Link { XY from; int distance; };
        std::map<XY, Link> links;
        for (const auto at : sea) links.emplace(at, Link{at, 0});
        // Use interior sea water as the fixed end of the route. A near-shore
        // anchor can legitimately move when smoothing retile its owner.
        seaAnchor = sea.front();
        for (const auto at : sea) {
            bool interior = true;
            for (int y = -3; y <= 3 && interior; ++y) for (int x = -3; x <= 3; ++x) {
                if (!links.count({at.first + x, at.second + y})) { interior = false; break; }
            }
            if (interior) { seaAnchor = at; break; }
        }
        for (size_t i = 0; i < sea.size(); ++i) {
            const auto at = sea[i];
            const int distance = links.at(at).distance + 1;
            if (distance > maxGap) continue;
            for (int d = 0; d < 4; ++d) {
                const auto next = visit(at, d);
                if (GetCellAt(next.first, next.second) && links.emplace(next, Link{at, distance}).second)
                    sea.push_back(next);
            }
        }
        int flooded = 0;
        for (const auto& river : riverCourses_) {
            const auto& course = river.stations;
            XY mouth{};
            int best = (std::numeric_limits<int>::max)();
            bool reachesSea = false;
            for (size_t i = 0; i < course.size(); ++i) {
                const auto at = course[i];
                const auto path = links.find(at);
                if (path == links.end()) continue;
                if (!path->second.distance) { reachesSea = true; break; }
                const int endOffset = static_cast<int>((std::min)(i, course.size() - 1 - i));
                const int rank = 3 * path->second.distance + endOffset;
                if (rank < best) { mouth = at; best = rank; }
            }
            if (reachesSea || best == (std::numeric_limits<int>::max)()) continue;
            int added = 0;
            for (auto at = mouth; links.at(at).distance; at = links.at(at).from) {
                // Keep the same minimum usable width as an ordinary channel.
                for (int y = -2; y <= 2; ++y) for (int x = -2; x <= 2; ++x) {
                    if (std::abs(x) + std::abs(y) > 3) continue;
                    auto* cell = GetCellAt(at.first + x, at.second + y);
                    if (!cell || !IsPlaceholderTile(cell)) continue;
                    cell->IsoTileTypeIndex = WaterFillTile();
                    WorkAt(at.first + x, at.second + y).data[14] = seaCode;
                    ++added;
                }
            }
            if (added) riverMouths.push_back(mouth);
            flooded += added;
            DiagLog("SEA-RIVER-MOUTH bed=%d,%d gap=%d added=%d", mouth.first, mouth.second, links.at(mouth).distance, added);
        }
        usedWaterCells_ += flooded;
        return flooded;
    };
    struct Draft {
        std::vector<Saved> cells;
        std::vector<XY> mouths;
        XY anchor;
        decltype(rng_) random;
        int used, hard, excess, attempt, layout;
    };
    std::vector<Draft> deferred;
    std::set<std::tuple<int, int, int>> drawn;
    // Try distinct outlines and local joins before reserving a whole-coast
    // search. Keep the remaining drafts at the point where shore art was
    // chosen so recovery doesn't have to grow or stamp their lakes again.
    int replayOutline = -1;
    bool correctedMouthVolume = false;
    for(int attempt=0;attempt<16 && !smooth;++attempt) {
        const int outline = replayOutline >= 0 ? replayOutline : attempt % 8;
        replayOutline = -1;
        if (!drawn.emplace(layout, outline, target).second) continue;
        const auto& seeds = layouts[layout];
        MapGenTiming::Steps timing("coastal-sea-outline", attempt);
        riverMouths.clear();
        rng_=random;for(int draw=0;draw<outline*31;++draw)rng_.Next();usedWaterCells_=oldUsed;genCode_=seaCode;
        for(const auto& p:cells) {
            *p.c=p.value;const int x=p.c->MapCoords&0xffff,y=static_cast<uint32_t>(p.c->MapCoords)>>16;WorkAt(x,y)=p.work;
            const auto* frame = TileCellAttrAt(p.c->IsoTileTypeIndex, p.c->Height);
            const bool wet = legacy ? IsWaterTile(p.c) || (IsShoreTile(p.c) && frame && frame->terrainType != 14)
                : IsRiverFallWater(p.c);
            p.c->IsoTileTypeIndex=wet?WaterFillTile():0;p.c->Height=p.c->SlopeIndex=0;p.c->Level=baseLevel_;
            WorkAt(x,y).data[14]=wet?genCode_:0;
        }
        bool grown=true;int currentWater=0;for(const auto& p:cells)currentWater+=IsWaterTile(p.c);
        double frontierGain=1.5;
        for(size_t body=0;body<seeds.size()+3;++body) {
            const int remaining=target-currentWater;if(remaining<=75)break;
            const int slots=body<seeds.size()?static_cast<int>(seeds.size()-body):1;
            const int area=static_cast<int>(remaining/slots/frontierGain);
            if(area<=75)break;
            // A previous lake can leave tiny dry pockets. Start each new
            // lobe in the main remaining land mass, rather than growing one
            // of those enclosed pockets and rolling back the whole sea.
            std::vector<uint8_t> free(static_cast<size_t>(side)*side),mainland(free.size());
            for(const auto& p:cells)if(IsPlaceholderTile(p.c))free[(p.c->MapCoords&0xffff)+side*(static_cast<uint32_t>(p.c->MapCoords)>>16)]=1;
            for(const auto& p:cells) {
                const int x=p.c->MapCoords&0xffff,y=static_cast<uint32_t>(p.c->MapCoords)>>16;if(!free[x+side*y])continue;
                std::vector<XY> group{{x,y}};free[x+side*y]=0;
                for(size_t q=0;q<group.size();++q)for(int d=0;d<4;++d) {
                    const int xx=group[q].first+DX[d],yy=group[q].second+DY[d];if(!GetCellAt(xx,yy) || !free[xx+side*yy])continue;
                    free[xx+side*yy]=0;group.emplace_back(xx,yy);
                }
                if(group.size()>=static_cast<size_t>((std::max)(80,area/4)))for(const auto xy:group)mainland[xy.first+side*xy.second]=1;
            }
            const double normal=seeds[body%seeds.size()].first,along=seeds[body%seeds.size()].second;
            const double u=seaSide<2?normal*(seaSide%2?-1:1):along;
            const double v=seaSide<2?along:normal*(seaSide%2?-1:1);
            const double targetU=(u*(maxU-minU)+minU+maxU)*.5,targetV=(v*(maxV-minV)+minV+maxV)*.5;
            const double tx=(targetU+targetV)*.5,ty=(targetV-targetU)*.5;
            int packed=0;double closest=1e12;
            for(const auto& p:cells) {
                const int x=p.c->MapCoords&0xffff,y=static_cast<uint32_t>(p.c->MapCoords)>>16;
                if(!mainland[x+side*y])continue;
                const double rank=(x-tx)*(x-tx)+(y-ty)*(y-ty);
                if(rank<closest){closest=rank;packed=p.c->MapCoords;}
            }
            // Use the lake's actual seeded heap growth, frontier jitter and
            // map clipping. Several edge lakes merge into each selected sea
            // front before a single native shore pass tiles their union.
            if(!packed || !GenerateLake(packed,area)){grown=false;break;}
            const int before=currentWater;currentWater=0;for(const auto& p:cells)currentWater+=IsWaterTile(p.c);
            frontierGain=(std::max)(1.0,(std::min)(2.0,(currentWater-before)/double(area)));
        }
        DiagLog("SEA-GROW layout=%d attempt=%d raw=%d target=%d grown=%d",layout,attempt,currentWater,target,grown?1:0);
        timing.Mark("water-lobes");
        if(!grown)continue;
        const int mouthGrowth = growRiverMouth();
        std::vector<uint8_t> raw(static_cast<size_t>(side)*side);
        for(const auto& p:cells)raw[(p.c->MapCoords&0xffff)+side*(static_cast<uint32_t>(p.c->MapCoords)>>16)]=IsWaterTile(p.c);
        saveSeaStage("raw-growth",attempt);
        bool stamped=BuildWaterShore(genCode_,0,true);
        saveSeaStage("shore-stamped",attempt);
        if(stamped)stamped=ExpandWaterBody(seaCode,1,0,0,512,512,0,0);
        if(stamped)for(const auto& p:cells) {
            auto* c=p.c;const int x=c->MapCoords&0xffff,y=static_cast<uint32_t>(c->MapCoords)>>16;
            if(WorkAt(x,y).data[14]==seaCode && IsPlaceholderTile(c))c->IsoTileTypeIndex=greenTileIndex_;
        }
        saveSeaStage("expanded-green",attempt);
        auto scene=CaptureTerrainConnections();
        RestoreRiverShores(original,scene,raw,side,baseLevel_,WaterFillTile());
        saveSeaStage("restored-river-shores",attempt,&scene);
        // Shore smoothing may reclaim a thin water patch as placeholders;
        // the green fringe conversion must not leave an uncoasted dry island.
        // A real island touches its native shore and is excluded by this proof.
        ClearUnsupportedWaterGround(scene);
        saveSeaStage("water-ground-cleared",attempt,&scene);
        timing.Mark("native-shore");
        const int excess = waterExcess(scene);
        if (std::abs(excess) > allowance) {
            if (mouthGrowth && !correctedMouthVolume && excess > allowance && excess - allowance <= mouthGrowth) {
                // Correct the small overshoot without discarding the sea front
                // that got close enough to preserve the river mouth.
                target -= excess - allowance + 8;
                replayOutline = outline;
                correctedMouthVolume = true;
            } else {
                target -= excess;
            }
            continue;
        }
        const auto proof=MapGenConnections::Check(scene);
        if(!attempt && proof.HardErrors() && s_bDiagLogEnabled) {
            const auto save=[&](const Snapshot& s,const char* name) {
                const std::string prefix=name;const std::wstring path=s_diagDir_+std::wstring(prefix.begin(),prefix.end())+std::to_wstring(config_.mapRngSeed)+L".state";
                if(GetFileAttributesW(path.c_str())!=INVALID_FILE_ATTRIBUTES)return;
                std::ofstream out(path.c_str());out<<size_.mapWidth<<' '<<size_.mapHeight<<' '<<baseLevel_<<'\n';
                for(const auto& e:s.cells){const auto& c=e.second;out<<e.first.first<<' '<<e.first.second<<' '<<c.tile<<' '<<c.sub<<' '<<c.level<<' '<<c.ramp<<' '<<c.locked<<" 0 "<<c.overlay<<' '<<c.overlayData<<'\n';}
            };
            save(scene,"native-sea-rejected-");auto before=original;
            save(before,"native-rivers-before-");
        }
        for(const auto& i:proof.issues)if(i.hard)DiagLog("SEA-REJECT attempt=%d code=%s xy=%d,%d tile=%d other=%d",attempt,i.code.c_str(),i.x,i.y,i.tile,i.otherTile);
        int hard = proof.HardErrors();
        if (hard) {
            auto joined = scene;
            RepairLocalShoreJoins(joined, proof, salt);
            const auto after = Check(joined);
            if (after.HardErrors() < hard && std::abs(waterExcess(joined)) <= allowance
                && PreservesHardConstraints(scene, joined, proof, after)
                && (!mouthsRemainWet(scene) || mouthsRemainWet(joined))) {
                scene = std::move(joined);
                hard = after.HardErrors();
            }
        }
        saveSeaStage("shore-repaired",attempt,&scene);
        timing.Mark("local-joins");
        if (!hard) {
            smooth = mouthsRemainWet(scene);
            if (smooth) apply(scene);
            else DiagLog("SEA-RIVER-MOUTH rejected by native water connectivity");
            continue;
        }
        apply(scene);
        Draft draft{{}, riverMouths, seaAnchor, rng_, usedWaterCells_, hard, std::abs(waterExcess(scene)), attempt, layout};
        draft.cells.reserve(cells.size());
        for (const auto& p : cells) {
            const int x=p.c->MapCoords&0xffff,y=static_cast<uint32_t>(p.c->MapCoords)>>16;
            draft.cells.push_back({p.c, *p.c, WorkAt(x,y)});
        }
        deferred.push_back(std::move(draft));
        // Frontier jitter keeps the same lobe centers and can recreate the
        // same crowded banks. Try a different arrangement after two viable
        // water volumes still leave broken shore art. Both drafts remain
        // eligible for the native closure pass below.
        if (++openCoasts == 2) {
            layout = (layout + 1) % std::size(layouts);
            openCoasts = 0;
        }
    }
    if (!smooth) {
        std::stable_sort(deferred.begin(), deferred.end(), [](const Draft& a, const Draft& b) {
            return std::tie(a.hard,a.excess) < std::tie(b.hard,b.excess);
        });
        for (const auto& draft : deferred) {
            MapGenTiming::Steps timing("coastal-sea-recovery", draft.attempt);
            for (const auto& p : draft.cells) {
                *p.c=p.value;
                WorkAt(p.c->MapCoords&0xffff,static_cast<uint32_t>(p.c->MapCoords)>>16)=p.work;
            }
            rng_=draft.random;usedWaterCells_=draft.used;
            seaAnchor=draft.anchor;riverMouths=draft.mouths;
            layout=draft.layout;
            decorativeTerrain_=originalDecor;naturalShoreCodes_=originalShores;shoreStyleCells_=originalShoreStyle;
            connectionRefineValid_[0]=connectionRefineValid_[1]=false;
            DiagLog("SEA-RECOVER attempt=%d hard=%d", draft.attempt, draft.hard);
            auto scene=CaptureTerrainConnections();
            const bool repaired = RepairCoastJoints(scene);
            timing.Mark("native-joints");
            if (repaired && std::abs(waterExcess(scene)) <= allowance && mouthsRemainWet(scene)) {
                apply(scene);
                smooth=true;
                break;
            }
            // This draft already failed its focused native joins. Change
            // outlines instead of running the general shoreline polisher on
            // the same open port and then repeating its generic repair.
        }
    }
    if(!smooth) {
        for(const auto& p:cells){*p.c=p.value;WorkAt(p.c->MapCoords&0xffff,static_cast<uint32_t>(p.c->MapCoords)>>16)=p.work;}rng_=random;usedWaterCells_=oldUsed;genCode_=seaCode;
        decorativeTerrain_=originalDecor;naturalShoreCodes_=originalShores;shoreStyleCells_=originalShoreStyle;
        DiagLog("COASTAL-SEA rejected smoothing");return false;
    }
    seaWaterCode_ = seaCode;
    naturalShoreCodes_.push_back(seaCode);++plannedLakes_;++genCode_;
    DiagLog("COASTAL-SEA amount=%d layout=%d side=%d rivers=%d target=%d total=%zu",water,layout,seaSide,rivers,target,cells.size());return true;
}

int RandomMapGenerator::CountLandMasses(int minimumArea) const
{
    const int side=size_.workSide;
    if(minimumArea<=0)minimumArea=(std::max)(64,size_.mapWidth*size_.mapHeight/50);
    std::vector<uint8_t> dry(static_cast<size_t>(side)*side);
    CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto* c=it.Next()) {
        if(IsWaterTile(c))continue;const auto* f=TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
        if(IsShoreTile(c) && f && f->terrainType!=14)continue;
        if(c->IsoTileTypeIndex>=waterCliffsIndex_ && c->IsoTileTypeIndex<waterCliffsIndex_+28 && f && f->heightOffset==0 && f->terrainType!=14)continue;
        dry[(c->MapCoords&0xffff)+side*(static_cast<uint32_t>(c->MapCoords)>>16)]=1;
    }
    int count=0;
    it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto* c=it.Next()) {
        const int x=c->MapCoords&0xffff,y=static_cast<uint32_t>(c->MapCoords)>>16;if(!dry[x+side*y])continue;
        std::vector<XY> group{{x,y}};dry[x+side*y]=0;
        for(size_t q=0;q<group.size();++q)for(int d=0;d<4;++d) {
            const int xx=group[q].first+DX[d],yy=group[q].second+DY[d];if(!GetCellAt(xx,yy) || !dry[xx+side*yy])continue;
            dry[xx+side*yy]=0;group.emplace_back(xx,yy);
        }
        count+=group.size()>=static_cast<size_t>(minimumArea);
    }
    return count;
}
#include "MapGenWaterBridges.inl"
