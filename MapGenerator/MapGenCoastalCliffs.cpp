#include "pch.h"
#include "MapGen.h"
#include "MapGenTiming.h"
#include "MapGenDryCliffPath.h"
#include "MapGenControls.h"
#include "MapGenContourPath.h"
#include "MapGenLakeShape.h"
#include "MapGenHillSurface.h"
#include "MapGenHighwayGeometry.h"
#include "MapGenPathQueue.h"
#include "MapGenWoodBridges.h"
#include "MapGenShorePath.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstring>
#include <deque>
#include <fstream>
#include <future>
#include <map>
#include <mutex>
#include <queue>
#include <set>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

namespace
{
    using namespace MapGenConnections;
    // Shape the dry neck before native cliff fitting. Both endpoints stay on
    // their surveyed plateaus; the final fit proves connectivity and width.
    class FusionNeck {
    public:
        FusionNeck(XY coast, XY inland, uint32_t seed,double gain)
            : origin(coast), dx(inland.first-coast.first), dy(inland.second-coast.second),
              steps((std::max)(std::abs(dx),std::abs(dy))), alongX(std::abs(dx)>std::abs(dy)),
              shoulder(seed,gain), flank(seed ^ 0xD79Bu,gain), salt(seed), gain(gain) {}

        XY Center(int i) const {
            const double t = static_cast<double>(i)/steps;
            const int offset = static_cast<int>(std::lround((salt&1 ? 1 : -1)*
                gain*(std::min)(8.0,steps*.20)*shoulder.At(t)));
            return {origin.first+i*dx/steps+(alongX ? 0 : offset),
                    origin.second+i*dy/steps+(alongX ? offset : 0)};
        }
        int Reach(int i, int side) const {
            const double t = static_cast<double>(i)/steps;
            // A wide shoulder on one side and a taper on the other
            // change the occupied area over many cross-sections. The
            // endpoints keep their surveyed openings. Measure the wing
            // in units of the full span, not the width of one cliff tile.
            const bool wing = (side > 0) == ((salt & 2) != 0);
            const double room = wing ? (std::min)(18.,steps*.43) : -2.0;
            return 6 + static_cast<int>(std::lround(gain*room*flank.At(t)));
        }
        XY origin;
        int dx,dy,steps;
        bool alongX;
    private:
        MapGenLandformOutline::BankProfile shoulder, flank;
        uint32_t salt;
        double gain;
    };

    enum CoastStep {
        CoastSnapshot, CoastOutline, CoastPortGraph, CoastRiverBankSearch, CoastRootArcs, CoastReturnGuide, CoastReturnSearch,
        CoastRing, CoastFloor, CoastStamp, ShorePrepare, ShoreAudit, ShoreSearch, ShoreFitArt, ShoreReturnGuide,
        ShoreBacktrack, ShoreStamp, ShoreMaterial, CoastDraftAudit, CoastJointRepair, CoastRepairWetContact,
        CoastWetRejoin, CoastWetRepairSwaps, CoastRepairSwaps, CoastCommitAudit, CoastRamps, CoastBackshore, CoastLocalProof, CoastWaterProof,
        CoastBankSpan, CoastWholeProof, CoastRecord, CoastStepCount
    };
    constexpr const char* CoastSteps[CoastStepCount] = {
        "snapshot-and-baseline", "outline-and-window", "port-graph", "river-bank-search", "start-arcs", "return-guide", "return-search",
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
    constexpr int MinimumBankLength = RandomMapGenerator::PlateauWaterContact::MinimumBankLength;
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
    bool HasNativeShorePort(const Shape& shape)
    {
        return std::any_of(shape.ports.begin(),shape.ports.end(),[](const Port& port) { return port.domain == Domain::Shore; });
    }
    Port Across(Port e) {e.x+=DX[e.dir];e.y+=DY[e.dir];e.dir^=2;return e;}
    const Frame* FrameAt(const Shape& s,int sub) {for(const auto& f:s.frames)if(f.sub==sub)return &f;return nullptr;}
    bool OpenWater(const Shape& s) {return s.kind==Kind::Water && s.slot!=7 && s.slot!=8 && s.slot!=14;}

    bool WetAt(const Snapshot& scene, XY at, int datum)
    {
        const auto cell = scene.cells.find(at);
        if (cell == scene.cells.end() || (datum >= 0 && cell->second.level != datum)) return false;
        return IsWetSurface(scene,cell->second);
    }

    bool RiverBed(const Snapshot& scene, const Cell& cell, int datum)
    {
        if ((datum < 0 || cell.level == datum) && IsWetSurface(scene,cell)) return true;
        if (cell.level != datum) return false;
        const auto art = scene.shapes.find(cell.tile);
        if (art == scene.shapes.end()) return false;
        const auto& shape = art->second;
        const auto* frame = FrameAt(shape, cell.sub);
        if (!frame) return false;
        // The wet head replaces the native water-cliff toe. The low row
        // carries the river under the artwork. RiverChannel still needs
        // genuine water and must connect the reach on both sides.
        if (shape.kind == Kind::HighBridge)
            return MapGenBridgeTiles::WetHeadChannelFrame(shape.slot, frame->x, frame->y, frame->z);
        return frame->z == 0 && frame->terrain == 14
            && (shape.kind == Kind::Shore || (shape.kind == Kind::WaterCliff && shape.slot >= 23));
    }

    bool RiverBedAt(const Snapshot& scene, XY at, int datum)
    {
        const auto cell = scene.cells.find(at);
        return cell != scene.cells.end() && RiverBed(scene,cell->second,datum);
    }

    std::vector<size_t> TraceWaterComponent(const Snapshot& scene, XY root, int datum,
        std::vector<uint8_t>& seen, const std::set<XY>* area = nullptr, bool includeBeach = false)
    {
        const auto& cells = scene.cells;
        const auto onSurface = [&](const Cell& cell) {
            return includeBeach ? RiverBed(scene,cell,datum)
                : (datum < 0 || cell.level == datum) && IsWetSurface(scene,cell);
        };
        const auto first = cells.find(root);
        if (first == cells.end() || (area && !area->count(root)) || !onSurface(first->second)) return {};
        seen.assign(cells.size(),0);
        std::vector<size_t> reached{static_cast<size_t>(first-cells.begin())};
        seen[reached.front()] = 1;
        for (size_t i = 0; i < reached.size(); ++i) {
            const auto xy = (cells.begin()+reached[i])->first;
            for (int d = 0; d < 4; ++d) {
                const XY next{xy.first + DX[d], xy.second + DY[d]};
                if (area && !area->count(next)) continue;
                const auto cell = cells.find(next);
                if (cell == cells.end()) continue;
                const auto index = static_cast<size_t>(cell-cells.begin());
                if (seen[index] || !onSurface(cell->second)) continue;
                seen[index] = 1;
                reached.push_back(index);
            }
        }
        return reached;
    }

    std::set<XY> ConnectedWater(const Snapshot& scene, XY root, int datum,
                                const std::set<XY>* area = nullptr, bool includeBeach = false)
    {
        std::vector<uint8_t> seen;
        auto reached = TraceWaterComponent(scene,root,datum,seen,area,includeBeach);
        // Cell indices follow coordinate order. Keep that order when
        // materializing the component for the shoreline proofs.
        std::sort(reached.begin(),reached.end());
        std::set<XY> component;
        for (const auto index : reached) component.emplace_hint(component.end(),(scene.cells.begin()+index)->first);
        return component;
    }

    using Contact = RandomMapGenerator::PlateauWaterContact;

    LandAccessWindow WaterContactWindow(const Contact& contact)
    {
        LandAccessWindow bounds{contact.shore.first,contact.shore.second,contact.shore.first,contact.shore.second};
        const auto include = [&](int x,int y) {
            bounds.left = (std::min)(bounds.left,x);
            bounds.right = (std::max)(bounds.right,x);
            bounds.top = (std::min)(bounds.top,y);
            bounds.bottom = (std::max)(bounds.bottom,y);
        };
        for (const auto& [x,y] : contact.outline) include(x,y);
        // A long wet arc can extend past the reshaped dry footprint. The
        // native images and their outer shore mates still own their space.
        for (const auto& [piece,port] : contact.waterwardArc) include(piece.x,piece.y);
        for (const auto& junction : contact.riverJunctions) {
            if (junction.wetPort < 0) continue;
            include(junction.retainedShore.x,junction.retainedShore.y);
            for (const auto& edit : junction.shoreEdits) include(edit.at.first,edit.at.second);
        }
        return {bounds.left-10,bounds.top-10,bounds.right+10,bounds.bottom+10};
    }

    // The source shore is fixed during the contact planner. Reuse a failed
    // local solve even after another reach was fitted, if its edits cannot
    // appear in this window or constrain the opposite bank. Use exact keys:
    // a nearby edited frame or a changed native bridge opening invalidates it.
    std::vector<int> WaterContactFitKey(const Contact& contact, const std::vector<Contact>& retained)
    {
        std::vector<int> key{contact.datum,contact.river,contact.station,contact.bank,contact.bendStation,
            contact.intoX,contact.intoY,contact.lakeReach,contact.minimumLakeDepth,contact.bankSpan,
            contact.maximumBankSpan,contact.fusionWidth,contact.plateauAreaLimit};
        const auto point = [&](XY at) { key.insert(key.end(),{at.first,at.second}); };
        const auto points = [&](const auto& range) {
            key.push_back(static_cast<int>(range.size()));
            for (const auto at : range) point(at);
        };
        const auto sections = [&](const std::vector<Contact::RiverSection>& range) {
            key.push_back(static_cast<int>(range.size()));
            for (const auto& section : range) {
                point(section.center);
                key.insert(key.end(),{section.station,section.outward,section.toBank,section.toOpposite});
            }
        };
        const auto placement = [&](const Placement& at) {
            key.insert(key.end(),{at.x,at.y,at.tile,at.datum,at.complete});
        };
        const auto placements = [&](const std::vector<Placement>& range) {
            key.push_back(static_cast<int>(range.size()));
            for (const auto& at : range) placement(at);
        };
        point(contact.core);
        point(contact.shore);
        point(contact.bridgeWall);
        point(contact.lakeSeed);
        point(contact.inlandCore);
        points(contact.dryCore);
        points(contact.outline);
        points(contact.bankEdges);
        points(contact.channelArea);
        points(contact.lakeWater);
        points(contact.reclaimedWater);
        points(contact.plannedInland);
        sections(contact.riverSections);
        placements(contact.wall);
        placements(contact.ordinaryWall);
        key.push_back(static_cast<int>(contact.additionalBanks.size()));
        for (const auto& bank : contact.additionalBanks) {
            sections(bank.sections);
            points(bank.channel);
        }
        key.push_back(static_cast<int>(contact.waterwardArc.size()));
        for (const auto& step : contact.waterwardArc) {
            placement(step.first);
            key.push_back(step.second);
        }
        const auto window = WaterContactWindow(contact);
        for (const auto& prior : retained) {
            const bool same = prior.river == contact.river && prior.bank == contact.bank && prior.shore == contact.shore;
            const bool opposite = contact.Opposes(prior);
            const auto localEdits = same ? 0 : std::count_if(prior.edits.begin(),prior.edits.end(),
                [&](const Contact::Edit& edit) { return window.Contains(edit.at); });
            if (!opposite && !localEdits) continue;
            key.insert(key.end(),{opposite,static_cast<int>(localEdits)});
            if (opposite) {
                key.insert(key.end(),{prior.intoX,prior.intoY,prior.bankSpan,prior.bendStation});
                sections(prior.riverSections);
                points(prior.channelArea);
                placements(prior.wall);
            }
            if (same) continue;
            for (const auto& edit : prior.edits) {
                if (!window.Contains(edit.at)) continue;
                point(edit.at);
                const auto& cell = edit.result;
                key.insert(key.end(),{cell.tile,cell.sub,cell.level,cell.ramp,cell.locked,cell.sand,
                    cell.waterfallPlane,cell.overlay,cell.overlayData,cell.builtIsland,cell.reservedSeaLane,
                    cell.reservedLandRoute});
            }
        }
        return key;
    }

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

    using BridgeSpan = std::array<BridgeRepairEnd, 2>;

    bool BridgeCrossesRiverBed(const Snapshot& scene, const BridgeSpan& bridge, const std::set<XY>& channel, int datum)
    {
        const auto& head = bridge[0];
        const auto& other = bridge[1].center;
        const auto art = scene.shapes.find(scene.cells.at(head.center).tile);
        if (art == scene.shapes.end() || art->second.kind != Kind::HighBridge || head.level != datum + 4) return false;
        const int distance = std::abs(head.center.first - other.first) + std::abs(head.center.second - other.second);
        for (int row = 2; row < distance - 1; ++row)
            if (channel.count(head.At(-row, 0))) return true;
        return false;
    }

    void AddBridgeBankStations(const Contact& bank, const BridgeRepairEnd& head, const std::set<XY>& channel,
                               std::set<int>& stations)
    {
        const auto inland = head.At(1, 0);
        const int dx = inland.first - head.center.first, dy = inland.second - head.center.second;
        for (const auto& section : bank.riverSections) {
            if (SectionX[section.outward] != dx || SectionY[section.outward] != dy) continue;
            const int x = head.center.first - section.center.first, y = head.center.second - section.center.second;
            const int across = x * dx + y * dy, along = x * dy - y * dx;
            // The complete head substitutes for the underlying five-cell
            // wall across this wetted section. Its deck can mask the low
            // frames the ordinary bank scan uses as the point of contact.
            if (std::abs(along) > 2 || across < 0 || std::abs(across - section.toBank) > 3) continue;
            for (int offset = -section.toOpposite; offset <= section.toBank; ++offset) {
                if (!channel.count(StationPoint(section, offset))) continue;
                stations.insert(section.station);
                break;
            }
        }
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
            std::vector<int> slices;
            slices.reserve(contact.riverSections.size());
            for (const auto& section : contact.riverSections)
                if (covered(section.station))
                    slices.push_back(contact.intoX ? section.center.second : section.center.first);
            std::sort(slices.begin(),slices.end());
            slices.erase(std::unique(slices.begin(),slices.end()),slices.end());
            int best = 0, length = 0, previous = -2;
            for (const int slice : slices) {
                length = slice == previous+1 ? length+1 : 1;
                best = (std::max)(best,length);
                previous = slice;
            }
            return best;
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
            } else if (art->second.kind == Kind::HighBridge) {
                const auto* sub = FrameAt(art->second, cell->second.sub);
                if (sub) heads.emplace(at.first - sub->x, at.second - sub->y,
                    art->first, cell->second.level - sub->z);
            }
        }
        // A bridge replaces a complete section of the bank, including its
        // lower edge beyond the old cliff frames. Count that actual owner,
        // while the separate wet flood still checks the channel under it.
        const auto addCompleteWall = [&](const Shape& shape, const Placement& wall) {
            for (const auto& frame : shape.frames) {
                const auto cell = scene.cells.find({wall.x + frame.x, wall.y + frame.y});
                if (cell == scene.cells.end() || cell->second.tile != wall.tile || cell->second.sub != frame.sub
                    || cell->second.level != wall.datum + frame.z) return false;
            }
            for (const auto& frame : shape.frames) result.emplace(wall.x + frame.x, wall.y + frame.y);
            return true;
        };
        for (const auto& head : heads) {
            int x, y, tile, datum;
            std::tie(x, y, tile, datum) = head;
            const auto& shape = scene.shapes.at(tile);
            const Placement owner{x, y, tile, datum, true};
            if (!addCompleteWall(shape, owner)) continue;
            // Replacing the head can move the end of its bank by a frame.
            // Follow the two adjoining native shoulders at their actual
            // positions, with the same ports and low datum as the head.
            for (const auto& exit : shape.ports) {
                if (exit.domain != Domain::Cliff) continue;
                const auto across = Across(At(owner, exit));
                const auto cell = scene.cells.find({across.x, across.y});
                if (cell == scene.cells.end()) continue;
                const auto other = scene.shapes.find(cell->second.tile);
                if (other == scene.shapes.end() || (other->second.kind != Kind::Cliff
                    && other->second.kind != Kind::WaterCliff)) continue;
                const auto* frame = FrameAt(other->second, cell->second.sub);
                if (!frame) continue;
                const Placement shoulder{across.x - frame->x, across.y - frame->y, other->first,
                    cell->second.level - frame->z, true};
                if (std::any_of(other->second.ports.begin(), other->second.ports.end(), [&](const Port& in) {
                    return KeyOf(At(shoulder, in)) == KeyOf(across) && CompatibleCliffPorts(shape, exit, other->second, in);
                })) addCompleteWall(other->second, shoulder);
            }
        }
        return result;
    }

    // Measure how far a connected lobe reaches into the original open water.
    int PeninsulaDepth(const Snapshot& scene, const Contact& plan, std::set<XY>* reserve = nullptr,
                       int requiredDepth = 0)
    {
        // The peninsula is still part of the upper plane after normal relief
        // and LAT. Follow matching walkable edges instead of freezing a flat
        // path through the middle of its floor.
        constexpr int edge[4][2] = {{0,1},{1,2},{3,2},{0,3}};
        const auto ground = [&](XY at) {
            const auto c = scene.cells.find(at);
            if (c == scene.cells.end() || c->second.ramp < 0 || c->second.ramp >= 19
                || scene.shapes.count(c->second.tile)) return scene.cells.end();
            return c;
        };
        const auto core = ground(plan.core);
        if (plan.reclaimedWater.empty() || core == scene.cells.end()) return 0;
        const int start = static_cast<int>(core - scene.cells.begin());
        constexpr int Unvisited = -1, Reclaimed = -2, ReachedReclaimed = -3;
        const bool provePair = !reserve && requiredDepth == MinimumPeninsulaDepth
            && std::abs(plan.intoX)+std::abs(plan.intoY) == 1;
        std::vector<int> parents(scene.cells.size(), Unvisited), queue{start};
        size_t outstanding = 0;
        for (const auto at : plan.reclaimedWater) {
            const auto cell = ground(at);
            if (cell == scene.cells.end()) continue;
            auto& mark = parents[cell - scene.cells.begin()];
            if (mark == Reclaimed) continue;
            mark = Reclaimed;
            ++outstanding;
        }
        const auto visit = [&](int index, XY at, int parent) {
            const bool reclaimed = parents[index] == Reclaimed;
            outstanding -= reclaimed;
            parents[index] = parent;
            if (!provePair || !reclaimed) return false;
            // The two-cell depth is established as soon as the core can
            // reach two adjacent reclaimed cells along the shore normal.
            // Detailed reports and route reservations still measure the lobe.
            parents[index] = ReachedReclaimed;
            for (const int direction : {-1,1}) {
                const auto peer = scene.cells.find({at.first + direction*plan.intoX, at.second + direction*plan.intoY});
                if (peer != scene.cells.end() && parents[peer - scene.cells.begin()] == ReachedReclaimed) return true;
            }
            return false;
        };
        visit(start,plan.core,start);
        // The height plane can extend far inland. Only the reclaimed
        // cells and their paths from the core contribute to this depth.
        for (size_t i = 0; outstanding && i < queue.size(); ++i) {
            const auto& [at, floor] = *(scene.cells.begin() + queue[i]);
            for (int d = 0; d < 4; ++d) {
                const XY next{at.first + DX[d], at.second + DY[d]};
                const auto cell = ground(next);
                if (cell == scene.cells.end()) continue;
                const int index = static_cast<int>(cell - scene.cells.begin());
                if (parents[index] != Unvisited && parents[index] != Reclaimed) continue;
                const auto& step = cell->second;
                bool joined = true;
                for (int k = 0; k < 2; ++k) {
                    const int here = floor.level + MapGenHills::Corners[floor.ramp][edge[d][k]];
                    const int there = step.level + MapGenHills::Corners[step.ramp][edge[d ^ 2][k]];
                    joined &= here > plan.datum && here == there;
                }
                if (joined) {
                    if (visit(index,next,queue[i])) return MinimumPeninsulaDepth;
                    queue.push_back(index);
                }
            }
        }
        if (provePair) return 0;
        std::set<XY> remaining;
        for (const auto at : plan.reclaimedWater) {
            const auto cell = scene.cells.find(at);
            if (cell != scene.cells.end() && parents[cell - scene.cells.begin()] >= 0) remaining.insert(at);
        }
        const auto projection = [&](XY at) { return at.first * plan.intoX + at.second * plan.intoY; };
        int depth = 0;
        XY last{};
        while (!remaining.empty()) {
            std::vector<XY> lobe{*remaining.begin()};
            remaining.erase(remaining.begin());
            int low = projection(lobe.front());
            XY farthest = lobe.front();
            for (size_t i = 0; i < lobe.size(); ++i) {
                const auto at = lobe[i];
                low = (std::min)(low, projection(at));
                if (projection(at) > projection(farthest)) farthest = at;
                for (int d = 0; d < 4; ++d) {
                    const XY next{at.first + DX[d], at.second + DY[d]};
                    if (remaining.erase(next)) lobe.push_back(next);
                }
            }
            const int reach = projection(farthest) - low + 1;
            if (reach > depth) {
                depth = reach;
                last = farthest;
            }
        }
        if (reserve && depth > 0 && depth >= plan.minimumLakeDepth) {
            int index = static_cast<int>(scene.cells.find(last) - scene.cells.begin());
            for (;;) {
                reserve->insert((scene.cells.begin() + index)->first);
                if (index == start) break;
                index = parents[index];
            }
        }
        return depth;
    }

    bool LakeSurfaceIntact(const Snapshot& scene, const Contact& plan, const std::vector<int>& labels)
    {
        int component = 0;
        for (const auto at : plan.lakeWater) {
            const auto cell = scene.cells.find(at);
            if (cell == scene.cells.end()) continue;
            const int part = labels[cell-scene.cells.begin()];
            if (!part) continue;
            if (component && part != component) return false;
            component = part;
        }
        return component != 0;
    }

    bool LakeSurfaceIntact(const Snapshot& scene, const Contact& plan)
    {
        // One draft only needs the component belonging to this bank.
        // Reclaimed cells can leave the component. Every surviving piece
        // of the original water must remain reachable from the first one.
        const auto wet = [&](XY at) { return WetAt(scene,at,plan.datum); };
        const auto first = std::find_if(plan.lakeWater.begin(),plan.lakeWater.end(),wet);
        if (first == plan.lakeWater.end()) return false;
        std::vector<uint8_t> reached;
        TraceWaterComponent(scene,*first,plan.datum,reached);
        return std::all_of(first,plan.lakeWater.end(),[&](XY at) {
            const auto cell = scene.cells.find(at);
            return cell == scene.cells.end() || reached[cell-scene.cells.begin()]
                || cell->second.level != plan.datum || !IsWetSurface(scene,cell->second);
        });
    }

    bool LocalWaterPathsPreserved(const Snapshot& before, const Snapshot& after, int datum,
        LandAccessWindow window, std::vector<int>& previous)
    {
        if (before.cells.size() != after.cells.size()) return false;
        if (previous.empty()) previous = LabelWaterSurface(before,datum);
        const auto revised = LabelWaterSurface(after,datum);
        std::vector<int> matched(1);
        // Outside the crop every water cell is unchanged. If each old
        // local component retains its exits and connects all its surviving
        // cells, its paths are still usable in the full water body.
        for (size_t i = 0; i < previous.size(); ++i) {
            const auto& at = (before.cells.begin()+i)->first;
            if (at != (after.cells.begin()+i)->first) return false;
            if (!previous[i]) continue;
            if (!revised[i]) {
                if (window.Edge(at)) return false;
                continue;
            }
            if (static_cast<size_t>(previous[i]) >= matched.size()) matched.resize(previous[i]+1);
            auto& replacement = matched[previous[i]];
            if (replacement && replacement != revised[i]) return false;
            replacement = revised[i];
        }
        return true;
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
                    DiagLog("PLATEAU-CONTACT apron blocked at=%d,%d original=%d",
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
                DiagLog("PLATEAU-CONTACT apron rejected code=%s xy=%d,%d tile=%d",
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
    int SurfaceKind(const Snapshot& s, const Cell& cell)
    {
        if (cell.locked || cell.ramp) return 0;
        const auto a=s.shapes.find(cell.tile);
        if(a==s.shapes.end())return 1;
        if(OpenWater(a->second))return 2;
        return a->second.kind==Kind::Shore?3:0;
    }

    int Surface(const Snapshot& s,XY xy,int datum)
    {
        const auto cell = s.cells.find(xy);
        return cell != s.cells.end() && cell->second.level == datum ? SurfaceKind(s,cell->second) : 0;
    }

    void ExposeShoreFrame(Cell& cell, const Frame& frame, int beach, int water)
    {
        cell.sand = frame.terrain == 14;
        cell.tile = cell.sand ? beach : water;
        cell.sub = cell.ramp = 0;
    }

    struct ShoreRules { std::set<XY> wet, dry, bridgeDry, openApron; };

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
        ForEachRampApron(shape, piece, datum, [&](XY at) { rules.openApron.insert(at); });
    }

    ShoreRules ShoreClearance(const Snapshot& scene,const Audit& audit,int datum)
    {
        ShoreRules rules;
        for (const auto& p : audit.pieces) if (p.complete)
            AddCliffShoreClearance(rules, scene.shapes.at(p.tile), p, datum);
        for(const auto& e:scene.cells) {
            const auto& c=e.second;
            if(c.level!=datum || c.overlayData!=1 || MapGenBridgeTiles::LowEnd(c.overlay) < 0)continue;
            const auto landing=MapGenRoads::LowBridgeLanding(e.first.first,e.first.second,c.level,c.overlay);
            for(int lane=-1;lane<=1;++lane)rules.bridgeDry.insert(landing.ApronCell(lane));
        }
        return rules;
    }
    bool ShoreSurfaceFits(const ShoreRules& rules,XY at,int terrain)
    {
        if (rules.openApron.count(at)) return false;
        // A rough TMP subframe is real dry ground. It cannot replace the
        // wet toe of a water face, or the green apron of an ordinary cliff.
        if(terrain!=14 && rules.bridgeDry.count(at))return false;
        return terrain!=14 || (!rules.wet.count(at) && !rules.dry.count(at));
    }

    bool CliffApronClearsShore(const Shape& wall, const Placement& piece, const std::set<XY>& dryShore)
    {
        if (wall.kind != Kind::Cliff || std::none_of(dryShore.begin(),dryShore.end(),[&](XY at) {
            return at.first >= piece.x-1 && at.first <= piece.x+wall.width
                && at.second >= piece.y-1 && at.second <= piece.y+wall.height;
        })) return true;
        bool clear = true;
        ForEachDryCliffApronCell(wall,piece,[&](XY at,int level) {
            if (level == piece.datum && dryShore.count(at)) clear = false;
        });
        return clear;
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

        size_t Index(XY at) const { return static_cast<size_t>(at.first - left_) + static_cast<size_t>(at.second - top_) * width_; }
        bool IsOccupied(size_t index) const { return (cells_[index] & Occupied) != 0; }
        bool IsOccupied(XY at) const { return IsOccupied(Index(at)); }

        void SetOccupied(size_t index, bool occupied)
        {
            auto& flags = cells_[index];
            if (occupied) flags |= Occupied;
            else flags &= ~Occupied;
        }

    private:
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

    struct IslandRampApron {
        const std::vector<XY>& landings;
        const std::set<XY>& anchors;
        int waterTile;
        const std::set<XY>* cliffWater = nullptr;
    };

    // A low apron must be enclosed by the cliff and the actual shore
    // footprint. During search, proposed images already block the flood.
    template<class Occupied>
    bool FindIslandRampApron(const Snapshot& scene, int datum, const std::set<XY>& fringe,
        const IslandRampApron& apron, Occupied occupied, std::set<XY>& floor, XY* leak = nullptr)
    {
        for (const auto root : apron.landings) {
            if (!fringe.count(root) || occupied(root)) return false;
            if (!floor.insert(root).second) continue;
            std::vector<XY> pending{root};
            for (size_t i=0; i<pending.size(); ++i) for (int dir=0; dir<4; ++dir) {
                const XY at{pending[i].first+DX[dir],pending[i].second+DY[dir]};
                const auto found = scene.cells.find(at);
                if (found == scene.cells.end()) {
                    if (leak) *leak = at;
                    return false;
                }
                const auto& cell = found->second;
                const bool ground = !scene.shapes.count(cell.tile) && !scene.roadShapes.count(cell.tile);
                if (cell.level != datum || cell.ramp || occupied(at) || (!ground && cell.tile != apron.waterTile)) continue;
                // Adjacent front exits can share a landing. The fringe
                // still bounds the flood, even when that landing is large.
                if (!fringe.count(at) || (apron.cliffWater && apron.cliffWater->count(at))
                    || (cell.locked && !apron.anchors.count(at))
                    || cell.waterfallPlane || cell.overlay >= 0
                    || pending.size() > 100+30*apron.landings.size()) {
                    if (leak) *leak = at;
                    return false;
                }
                if (floor.insert(at).second) pending.push_back(at);
            }
        }
        return true;
    }

    struct ShoreJoinOptions {
        ShoreJoinMode mode = ShoreJoinMode::Ordinary;
        int clearRadius = 3;
        bool keepWater = false;
        bool keepDryBank = false;
        bool planWetCliffApron = false;
        bool deferMaterial = false;
        bool preferVariedBank = false;
        bool reclaimHeadlandResidue = false;
        // New ramp aprons can meet a cliff back where no old shore was
        // present. Rear-only landings can target only these returns.
        bool offerNewBackTargets = false;
        bool backTargetsOnly = false;
        bool useConnectedBackDistance = false;
        const std::set<XY>* dryCliffAnchors = nullptr;
        const IslandRampApron* islandRampApron = nullptr;
        const std::set<XY>* requiredWet = nullptr;
        const std::set<XY>* requiredApron = nullptr;
        const std::set<XY>* repairContacts = nullptr;
        const std::set<XY>* retainedShoreCells = nullptr;
        const std::set<XY>* shoreSplices = nullptr;
        std::set<XY>* retiredShoreCells = nullptr;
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
    bool RestoreWetCliffFaces(Snapshot& scene,const Audit* knownAudit=nullptr,bool* changed=nullptr,
        const std::set<XY>* dryAnchors=nullptr);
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

    bool Inside(const std::vector<std::pair<double,double>>& polygon,double x,double y)
    {
        bool hit=false;
        for(size_t i=0,j=polygon.size()-1;i<polygon.size();j=i++)
            hit ^= CrossesEastRay(polygon[i], polygon[j], x, y);
        return hit;
    }
    struct Art {
        Shape shape;
        std::vector<Placement> parts;
        bool ramp = false;
        int treadTile = -1;
        std::vector<Frame> tread;
        std::vector<uint64_t> footprintRows;
        int cornerTreadBase = -1;
    };

    Art BridgeBankWall(const Snapshot& scene, int headTile, const MapGenWoodBridges::Head& direction,
        int dryCliffs, int waterCliffs)
    {
        const auto head = scene.shapes.find(headTile);
        if (head == scene.shapes.end() || head->second.kind != Kind::HighBridge) return {};
        const int slot = MapGenWoodBridges::BankWallSlot(direction);
        const bool wet = direction.slot == 2 || direction.slot == 5;
        const int tile = (wet ? waterCliffs : dryCliffs)+slot-1;
        const auto wall = scene.shapes.find(tile);
        if (wall == scene.shapes.end() || wall->second.frames.empty()) return {};
        Art art;
        // Five straight cliff pieces expose exactly the same end ports as
        // the head that will replace them when the entire span is proved.
        art.shape = head->second;
        art.shape.kind = wall->second.kind;
        art.shape.slot = slot;
        art.shape.frames.clear();
        for (int lane = 0; lane < MapGenWoodBridges::HeadWidth; ++lane) {
            const auto [x,y] = MapGenWoodBridges::BankWallOffset(direction,lane);
            const Placement part{x,y,tile,0,true};
            art.parts.push_back(part);
            for (auto frame : wall->second.frames) {
                frame.x += part.x;
                frame.y += part.y;
                art.shape.frames.push_back(frame);
            }
        }
        return art;
    }
    struct CoastalPiece { Placement p; int art, in; };
    struct CoastalArc {
        CoastalPiece piece;
        Port entry, exit;
        int inMaterial, outMaterial, orientation, cost;
        int heading = -1;
        int bankApproach = 0;
        bool crossesCore = false;
        bool crossesInlandCore = false;
        uint8_t crossesShoreSockets = 0;
        size_t entryPort = 0, exitPort = 0;
    };
    int ShoreSocketCrossings(const CoastalArc& arc, const Port& first, const Port& last)
    {
        const auto point = [](const Port& p) { return std::make_pair(p.x+.5*DX[p.dir],p.y+.5*DY[p.dir]); };
        const auto entry = point(arc.entry), exit = point(arc.exit);
        return int(CrossesEastRay(entry,exit,first.x,first.y)) | (int(CrossesEastRay(entry,exit,last.x,last.y)) << 1);
    }
    struct CoastalPortHash {
        size_t operator()(const Key& key) const {
            const auto [x,y,dir,side,datum,domain] = key;
            const uint32_t face = (static_cast<uint32_t>(datum) * 4u + dir) * 4u + side;
            return static_cast<uint32_t>(x) * 0x9E3779B1u ^ static_cast<uint32_t>(y) * 0x85EBCA77u
                ^ (face * 4u + static_cast<uint32_t>(domain)) * 0xC2B2AE3Du;
        }
    };
    class CoastalPorts {
        struct Node {
            Key key;
            size_t original, outgoing = 0, incoming = 0;
        };
        struct Links { size_t outgoing, incoming, end; };
        struct ArcRange {
            std::vector<size_t>::const_iterator first, last;
            auto begin() const { return first; }
            auto end() const { return last; }
        };
    public:
        explicit CoastalPorts(std::vector<CoastalArc>& arcs) {
            std::vector<Node> nodes;
            std::unordered_map<Key,size_t,CoastalPortHash> indices;
            const auto index = [&](const Port& port, bool outgoing) {
                const auto key = KeyOf(port);
                const auto [it, added] = indices.try_emplace(key,nodes.size());
                if (added) nodes.push_back({key,it->second});
                auto& node = nodes[it->second];
                ++(outgoing ? node.outgoing : node.incoming);
                return it->second;
            };
            for (auto& arc : arcs) {
                arc.entryPort = index(arc.entry,true);
                arc.exitPort = index(arc.exit,false);
            }
            // Keep the previously used coordinate order for equal-cost
            // routes. Each port now owns two slices of one adjacency array
            // instead of two independently allocated and grown vectors.
            std::sort(nodes.begin(),nodes.end(),[](const Node& a,const Node& b) { return a.key < b.key; });
            std::vector<size_t> reordered(nodes.size());
            std::vector<std::array<size_t,2>> writeAt;
            writeAt.reserve(nodes.size());
            links_.reserve(nodes.size());
            keys_.reserve(nodes.size());
            size_t next = 0;
            for (const auto& node : nodes) {
                const size_t incoming = next + node.outgoing;
                const size_t end = incoming + node.incoming;
                reordered[node.original] = links_.size();
                keys_.push_back(node.key);
                links_.push_back({next,incoming,end});
                writeAt.push_back({next,incoming});
                next = end;
            }
            neighbours_.resize(next);
            for (size_t id = 0; id < arcs.size(); ++id) {
                auto& arc = arcs[id];
                arc.entryPort = reordered[arc.entryPort];
                arc.exitPort = reordered[arc.exitPort];
                neighbours_[writeAt[arc.entryPort][0]++] = id;
                neighbours_[writeAt[arc.exitPort][1]++] = id;
            }
        }

        size_t size() const { return links_.size(); }
        const Key& KeyAt(size_t port) const { return keys_[port]; }
        ArcRange Outgoing(size_t port) const {
            const auto& links = links_[port];
            return {neighbours_.begin() + links.outgoing,neighbours_.begin() + links.incoming};
        }
        ArcRange Incoming(size_t port) const {
            const auto& links = links_[port];
            return {neighbours_.begin() + links.incoming,neighbours_.begin() + links.end};
        }

        std::vector<int> ReturnComponents(const std::vector<CoastalArc>& arcs,int orientation) const {
            // A possible ring has to close in the directed native-port
            // graph even before material, clearances and direction runs
            // are checked. Number its strongly connected components.
            using Cursor = std::vector<size_t>::const_iterator;
            struct Visit { size_t port; Cursor next, end; };
            std::vector<uint8_t> visited(size());
            std::vector<size_t> finished;
            std::vector<Visit> walk;
            const auto enter = [&](size_t port) {
                visited[port] = 1;
                const auto edges = Outgoing(port);
                walk.push_back({port,edges.begin(),edges.end()});
            };
            for (size_t port = 0; port < size(); ++port) {
                if (visited[port]) continue;
                enter(port);
                while (!walk.empty()) {
                    auto& current = walk.back();
                    if (current.next == current.end) {
                        finished.push_back(current.port);
                        walk.pop_back();
                        continue;
                    }
                    const auto& edge = arcs[*current.next++];
                    if (edge.orientation == orientation && !visited[edge.exitPort]) enter(edge.exitPort);
                }
            }
            std::vector<int> component(size(),-1);
            std::vector<size_t> pending;
            int group = 0;
            for (auto port = finished.rbegin(); port != finished.rend(); ++port) {
                if (component[*port] >= 0) continue;
                component[*port] = group;
                pending.assign(1,*port);
                for (size_t i = 0; i < pending.size(); ++i) {
                    for (const size_t arc : Incoming(pending[i])) {
                        const auto& edge = arcs[arc];
                        if (edge.orientation != orientation || component[edge.entryPort] >= 0) continue;
                        component[edge.entryPort] = group;
                        pending.push_back(edge.entryPort);
                    }
                }
                ++group;
            }
            return component;
        }

    private:
        std::vector<Key> keys_;
        std::vector<Links> links_;
        std::vector<size_t> neighbours_;
    };

    class CoastalReturnRuns {
    public:
        static constexpr size_t NoVisit = (std::numeric_limits<size_t>::max)();
        using RunSlots = std::array<size_t,MapGenPathStyle::NativeCliffDirectionLimit+1>;
        void Clear() {
            entries_.clear();
            std::fill(index_.begin(),index_.end(),0);
        }
        RunSlots* Find(uint64_t key) {
            const size_t entry = index_[Slot(key)];
            return entry ? &entries_[entry-1].visits : nullptr;
        }
        RunSlots& Get(uint64_t key) {
            size_t bucket = Slot(key);
            if (index_[bucket]) return entries_[index_[bucket]-1].visits;
            if (entries_.size() >= index_.size()/2) {
                index_.assign(index_.size()*2,0);
                for (size_t i = 0; i < entries_.size(); ++i) index_[Slot(entries_[i].key)] = i+1;
                bucket = Slot(key);
            }
            entries_.push_back({key,{}});
            index_[bucket] = entries_.size();
            entries_.back().visits.fill(NoVisit);
            return entries_.back().visits;
        }
        const auto& Entries() const { return entries_; }

    private:
        struct Entry { uint64_t key; RunSlots visits; };
        size_t Slot(uint64_t key) const {
            uint32_t hash = static_cast<uint32_t>(key) ^ (static_cast<uint32_t>(key >> 32)*0x9E3779B1u);
            hash = (hash ^ (hash >> 16))*0x7FEB352Du;
            const size_t mask = index_.size()-1;
            size_t position = (hash ^ (hash >> 15))&mask;
            while (index_[position] && entries_[index_[position]-1].key != key)
                position = (position+1)&mask;
            return position;
        }
        std::vector<size_t> index_ = std::vector<size_t>(64);
        std::vector<Entry> entries_;
    };

    bool CoastalPiecesOverlap(const std::vector<Art>& arts, const CoastalArc& a, const CoastalArc& b)
    {
        const auto& artA = arts[a.piece.art];
        const auto& artB = arts[b.piece.art];
        const auto& first = artA.shape;
        const auto& second = artB.shape;
        const int dx = b.piece.p.x - a.piece.p.x;
        const int dy = b.piece.p.y - a.piece.p.y;
        if ((first.width > 0 && dx >= first.width) || (first.height > 0 && dy >= first.height)
            || (second.width > 0 && -dx >= second.width) || (second.height > 0 && -dy >= second.height)) return false;
        if (!artA.footprintRows.empty() && !artB.footprintRows.empty()) {
            const int lastRow = (std::min)(first.height,dy + second.height);
            for (int y = (std::max)(0,dy); y < lastRow; ++y) {
                const uint64_t row = artB.footprintRows[y-dy];
                const uint64_t aligned = dx >= 0 ? row << dx : row >> -dx;
                if (artA.footprintRows[y] & aligned) return true;
            }
            return false;
        }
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

    // Both coast searches keep immutable parent traces. Updating only the
    // suffixes after their common ancestor preserves the shared occupied cells.
    template<typename Arrivals, typename Mark>
    void SwitchCoastalTrace(const Arrivals& arrivals, size_t& marked, size_t next,
        std::vector<size_t>& suffix, const Mark& mark)
    {
        size_t old = marked;
        marked = next;
        suffix.clear();
        while (old != next) {
            if (arrivals[next].depth >= arrivals[old].depth) {
                suffix.push_back(next);
                next = arrivals[next].parent;
            } else {
                mark(old,false);
                old = arrivals[old].parent;
            }
        }
        for (auto at = suffix.rbegin(); at != suffix.rend(); ++at) mark(*at,true);
    }

    void PreviewCoastalImage(Snapshot& scene, const Shape& shape, const Placement& piece)
    {
        for (const auto& frame : shape.frames) {
            const auto at = scene.cells.find({piece.x+frame.x,piece.y+frame.y});
            if (at == scene.cells.end()) continue;
            auto& cell = at->second;
            cell.tile = shape.tile;
            cell.sub = frame.sub;
            cell.level = piece.datum+frame.z;
            cell.ramp = frame.ramp;
            cell.sand = false;
        }
    }

    struct RiverTerminal {
        int score;
        Placement shore;
        Port shoreEnd;
        std::shared_ptr<const std::vector<Contact::Edit>> shoreEdits;
        std::vector<XY> reservedFrames;
        const Placement* exteriorShore = nullptr;
    };
    using RiverTerminals = std::array<std::map<std::tuple<int,int,int,int>,RiverTerminal>,2>;

    // Native wet faces can move within the bank strip while following the same
    // measured cross-sections. Project each socket onto its closest station.
    constexpr int RiverJunctionBand = 6;
    struct RiverBankProjection {
        struct Sample { int station, distance; };
        int width;
        std::map<XY,Sample> cells;

        RiverBankProjection(const Contact& contact, int stripWidth) : width(stripWidth) {
            for (const auto& section : contact.riverSections) {
                const auto edge = StationPoint(section,section.toBank);
                for (int dy=-width; dy<=width; ++dy) for (int dx=-width; dx<=width; ++dx) {
                    const int distance = std::abs(dx)+std::abs(dy);
                    if (distance > width) continue;
                    const auto [sample,inserted] = cells.try_emplace({edge.first+dx,edge.second+dy},
                        Sample{section.station,distance});
                    if (!inserted && distance < sample->second.distance)
                        sample->second = {section.station,distance};
                }
            }
        }
    };

    // Connect the wet leg through actual adjacent native sockets. During
    // location planning the scored terminal lists are alternatives, so one
    // reverse guide can qualify them all. Neither this walk nor the guide
    // places an ordinary frame on the map.
    std::vector<size_t> PlanRiverBankArcs(const Contact& contact, const std::vector<Art>& arts,
                                                    const std::vector<CoastalArc>& arcs,
                                                    const CoastalPorts& routes, int fitId,
                                                    XY origin, int width, int height,
                                                    const RiverTerminals& candidates,
                                                    const std::function<bool(const std::vector<size_t>&)>& keepsMouths)
    {
        constexpr int MaxDirectionRun = MapGenPathStyle::NativeCliffDirectionLimit;
        constexpr int shoreBand = RiverJunctionBand;
        const auto terminal = [&](const CoastalArc& arc, int ordinal) -> const RiverTerminal* {
            const auto& at = arc.piece.p;
            const int tile = arts[arc.piece.art].shape.tile;
            const auto found = candidates[ordinal].find({at.x,at.y,tile,arc.piece.in});
            return found == candidates[ordinal].end() ? nullptr : &found->second;
        };
        const int splitStation = contact.bendStation >= 0 ? contact.bendStation : contact.station;
        const int upstream = contact.riverSections.front().station;
        const int downstream = contact.riverSections.back().station;
        std::vector<int> stationAxis;
        stationAxis.resize(downstream-upstream+1);
        for (const auto& section : contact.riverSections)
            stationAxis[section.station-upstream] = contact.intoX ? section.center.second : section.center.first;
        const auto distanceAlong = [&](int a,int b) {
            if (contact.bendStation >= 0) return b-a+1;
            return std::abs(stationAxis[b-upstream]-stationAxis[a-upstream])+1;
        };
        const auto bank = RiverBankProjection(contact,shoreBand);
        // The native graph already owns the ordered spatial index and both
        // directions of every port. Project each port on the river once.
        std::vector<int> stations(routes.size(), -1);
        auto sample = bank.cells.begin();
        for (size_t port = 0; port < routes.size() && sample != bank.cells.end(); ++port) {
            const auto& [x, y, dir, side, datum, domain] = routes.KeyAt(port);
            const XY at{x, y};
            while (sample != bank.cells.end() && sample->first < at) ++sample;
            if (sample != bank.cells.end() && sample->first == at) stations[port] = sample->second.station;
        }

        struct Step {
            int begin = -1, end = -1, wetLegs = 0, startScore = -1, endScore = -1;
            size_t startLanding = 0;
            const RiverTerminal* finish = nullptr;
        };
        std::vector<Step> steps(arcs.size());
        // Landing reachability also depends on which native shore socket
        // and mating image the path must leave on its low side. The port
        // of the dry arm and its common footprint alone do not identify it.
        using LandingKey = std::tuple<size_t,Key,int,int,int,std::vector<XY>>;
        std::map<LandingKey,size_t> landingByFootprint;
        std::vector<const RiverTerminal*> landings;
        for (size_t i = 0; i < arcs.size(); ++i) {
            const auto& arc = arcs[i];
            const auto& art = arts[arc.piece.art];
            const bool wet = art.shape.kind == Kind::WaterCliff && art.shape.slot <= 22;
            const auto* start = terminal(arc,0);
            const auto* finish = terminal(arc,1);
            const int startScore = start ? start->score : -1;
            const int endScore = finish ? finish->score : -1;
            // Only the water arm of a transition belongs in the river strip.
            int begin = startScore >= 0 ? stations[arc.exitPort] : stations[arc.entryPort];
            int end = endScore >= 0 ? stations[arc.entryPort] : stations[arc.exitPort];
            // Visible dry faces belong on the far side of a transition,
            // while the wet run can use the shared rear and corner images.
            if (art.ramp || (art.shape.kind == Kind::Cliff && art.shape.slot <= 22
                && startScore < 0 && endScore < 0)) continue;
            // The outer port of a multi-frame cliff can sit just off the
            // sampled strip although its wet toe lies on the bank. Use
            // that native footprint to resolve the missing station.
            if (wet && (begin < 0 || end < 0)) {
                int first = (std::numeric_limits<int>::max)(), last = -1;
                for (const auto& frame : art.shape.frames) {
                    if (frame.z != 0) continue;
                    const auto sample = bank.cells.find({arc.piece.p.x+frame.x,arc.piece.p.y+frame.y});
                    if (sample == bank.cells.end()) continue;
                    first = (std::min)(first,sample->second.station);
                    last = (std::max)(last,sample->second.station);
                }
                if (last >= 0) {
                    if (begin < 0) begin = first;
                    if (end < 0) end = last;
                }
            }
            if (begin < 0 || end < 0) continue;
            if (art.shape.kind == Kind::WaterCliff && art.shape.slot >= 23
                && startScore < 0 && endScore < 0) continue;
            // The termini of a section that spans a turn must face it from
            // opposite legs. Do not seed the guide with same-leg shortcuts.
            if (contact.bendStation >= 0
                && ((startScore >= 0 && begin >= splitStation) || (endScore >= 0 && end <= splitStation))) continue;
            if (end + 2 < begin || end - begin > 2 * shoreBand) continue;
            const bool before = wet && (std::max)(begin, end) < splitStation;
            const bool after = wet && (std::min)(begin, end) > splitStation;
            size_t landing = 0;
            if (start && contact.bendStation >= 0) {
                const auto& shore = start->shore;
                const auto [site,fresh] = landingByFootprint.try_emplace(
                    {arc.entryPort,KeyOf(start->shoreEnd),shore.tile,shore.x,shore.y,start->reservedFrames},landings.size());
                if (fresh) landings.push_back(start);
                landing = site->second;
            }
            steps[i] = {begin,end,(before ? 1 : 0) | (after ? 2 : 0),startScore,endScore,landing,finish};
        }

        // A port can only finish the wet run if it can reach the downstream
        // shoulder. Compute those distances once for all start stations and
        // variations of the same port. The guide permits overlap, mixed
        // material and longer direction runs, so it is a lower bound.
        const auto costOf = [&](size_t id) {
            return arcs[id].cost + 40 * (std::max)(0, steps[id].begin - steps[id].end);
        };
        constexpr int Unreachable = (std::numeric_limits<int>::max)();
        std::vector<int> distanceToEnd(routes.size(), Unreachable);
        MapGenPaths::DistanceQueue guide;
        size_t guidePorts = 0, terminals = 0;
        for (size_t id = 0; id < arcs.size(); ++id) {
            if (steps[id].begin < 0) continue;
            const auto& arc = arcs[id];
            if (steps[id].endScore < 0) continue;
            ++terminals;
            const int cost = steps[id].endScore;
            auto& known = distanceToEnd[arc.exitPort];
            if (known <= cost) continue;
            guidePorts += known == Unreachable;
            known = cost;
            guide.Push(cost,static_cast<uint32_t>(arc.exitPort));
        }
        while (!guide.empty()) {
            const auto [cost, port] = guide.Pop();
            if (cost != distanceToEnd[port]) continue;
            for (const auto id : routes.Incoming(port)) {
                if (steps[id].begin < 0) continue;
                const size_t entry = arcs[id].entryPort;
                const int next = cost + costOf(id);
                auto& known = distanceToEnd[entry];
                if (known <= next) continue;
                guidePorts += known == Unreachable;
                known = next;
                guide.Push(next, static_cast<uint32_t>(entry));
            }
        }
        using State = std::tuple<size_t, int, int, int, int, int, size_t, size_t>;
        constexpr size_t First = 0;
        struct Arrival { int cost; size_t parent, arc; int depth; };
        std::vector<Arrival> history{{0,First,0,0}};
        std::vector<uint8_t> occupied(static_cast<size_t>(width)*height);
        size_t marked = First;
        std::vector<size_t> suffix;
        const auto footprintIndex = [&](const CoastalArc& arc) {
            return arc.piece.p.x-origin.first+width*(arc.piece.p.y-origin.second);
        };
        const auto mark = [&](size_t trace, bool placed) {
            const auto& arc = arcs[history[trace].arc];
            const int at = footprintIndex(arc);
            for (const auto& frame : arts[arc.piece.art].shape.frames)
                occupied[at+frame.x+width*frame.y] = placed;
        };
        size_t shortEnds = 0, missingLeg = 0;
        const auto hashState = [&](const State& state) {
            const int direction = (std::get<2>(state) + 1) * 16 + std::get<3>(state);
            const unsigned material = 1 + std::get<1>(state) * 4 + std::get<4>(state);
            return std::get<0>(state) * 0x9E3779B1u ^ std::get<7>(state) * 0x85EBCA6Bu
                ^ std::get<6>(state) * 0xC2B2AE35u ^ RandomMapGenerator::CoordHash(std::get<5>(state),direction,material);
        };
        std::unordered_map<State, size_t, decltype(hashState)> visits(0, hashState);
        using Node = std::tuple<int, State, size_t>;
        std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pending;
        const auto add = [&](size_t id, const State& prior, size_t parent, int cost) {
            const auto& arc = arcs[id];
            const auto& step = steps[id];
            if (step.begin < 0) return;
            const size_t exit = arc.exitPort;
            const bool first = parent == First;
            if (!first && step.startScore >= 0) return;
            const bool endsAtJunction = step.endScore >= 0;
            const int remaining = endsAtJunction ? step.endScore : distanceToEnd[exit];
            if (remaining == Unreachable) return;
            const int material = first ? arc.inMaterial : std::get<1>(prior);
            if (arc.inMaterial && material && arc.inMaterial != material) return;
            const auto& shape = arts[arc.piece.art].shape;
            const bool sharedFront = shape.kind == Kind::Cliff && shape.slot == 34;
            const int outgoing = sharedFront ? material : arc.outMaterial;
            const int units = arc.heading < 0 ? 0 : !first && arc.heading == std::get<2>(prior)
                ? std::get<3>(prior)+1 : 1;
            if (units > MaxDirectionRun) return;
            const int wetLegs = step.wetLegs | (first ? 0 : std::get<4>(prior));
            const int startStation = first ? step.begin : std::get<5>(prior);
            // Leave the last few sections to the transition footprints.
            // Repeated centreline stations do not count as physical frontage.
            if (endsAtJunction) {
                const int span = distanceAlong(startStation,step.end);
                if (first || step.end <= startStation
                    || span+3 < (std::max)(MinimumBankLength,contact.bankSpan)
                    || (contact.maximumBankSpan && span > contact.maximumBankSpan)) {
                    ++shortEnds;
                    return;
                }
                if (contact.bendStation >= 0 && wetLegs != 3) {
                    ++missingLeg;
                    return;
                }
            }
            // Same river station is not the same start: distinct dry
            // sockets can reach different land when a bend closes.
            const size_t startMouth = contact.bendStation < 0 ? 0 : first ? step.startLanding : std::get<7>(prior);
            // The final native image determines which dry mates and shore
            // subframes survive. Don't prune it because a different
            // transition reaches the same port for a lower wet-path cost.
            const size_t endMouth = !endsAtJunction ? 0 : contact.bendStation >= 0 ? id+1 : 1;
            const State next{exit,outgoing,arc.heading,units,wetLegs,startStation,endMouth,startMouth};
            cost += costOf(id);
            const auto known = visits.find(next);
            if (known != visits.end() && history[known->second].cost <= cost) return;
            // No remaining dry variant can survive loss of a cell in the
            // intersection of all its landing footprints. Keep those cells
            // and the selected shore mate out of the waterward path.
            const auto overlapsLanding = [&](const RiverTerminal* end) {
                return end && !end->reservedFrames.empty() && std::any_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& f) {
                    return std::binary_search(end->reservedFrames.begin(),end->reservedFrames.end(),
                        XY{arc.piece.p.x+f.x,arc.piece.p.y+f.y});
                });
            };
            if (contact.bendStation >= 0 && (overlapsLanding(landings[startMouth]) || overlapsLanding(step.finish))) return;
            if (!first) {
                const auto& adjacent = history[parent];
                if (!FitsCoastalJoint(arts, arcs[adjacent.arc], arc)) return;
                if (parent != marked) SwitchCoastalTrace(history,marked,parent,suffix,mark);
                const int at = footprintIndex(arc);
                if (std::any_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& frame) {
                    return occupied[at+frame.x+width*frame.y] != 0;
                })) return;
                if (step.finish && std::any_of(step.finish->reservedFrames.begin(),step.finish->reservedFrames.end(),[&](XY xy) {
                    const int x = xy.first-origin.first, y = xy.second-origin.second;
                    return x >= 0 && x < width && y >= 0 && y < height && occupied[x+width*y] != 0;
                })) return;
            }
            const size_t trace = history.size();
            history.push_back({cost, parent, id, history[parent].depth+1});
            visits.insert_or_assign(next, trace);
            pending.emplace(cost + remaining, next, trace);
        };
        int starts = 0;
        for (size_t id = 0; id < arcs.size(); ++id) {
            if (steps[id].startScore < 0) continue;
            add(id,{},First,steps[id].startScore);
            ++starts;
        }
        std::vector<size_t> path;
        int furthest = -1;
        const size_t surveyBudget = 4000+300*contact.riverSections.size();
        size_t expanded = 0, endpoints = 0;
        while (!pending.empty()) {
            const auto node = pending.top();
            pending.pop();
            const auto& state = std::get<1>(node);
            const auto trace = std::get<2>(node);
            if (trace != visits.at(state)) continue;
            if (++expanded > surveyBudget) break;
            const auto arrival = history[trace];
            furthest = (std::max)(furthest, steps[arrival.arc].end);
            if (std::get<6>(state)) {
                ++endpoints;
                for (size_t cursor = trace; cursor != First; cursor = history[cursor].parent)
                    path.push_back(history[cursor].arc);
                std::reverse(path.begin(), path.end());
                if (keepsMouths(path)) break;
                path.clear();
                continue;
            }
            for (const auto id : routes.Outgoing(std::get<0>(state))) add(id, state, trace, arrival.cost);
        }
        if (fitId) std::printf("RIVER-WET id=%d starts=%d ends=%zu guide=%zu visits=%zu paths=%zu\n",
            fitId,starts,terminals,guidePorts,visits.size(),path.empty() ? size_t{0} : size_t{1});
        if (fitId && contact.bendStation >= 0)
            std::printf("RIVER-BEND id=%d window=%d..%d turn=%d furthest=%d examined=%zu endpoints=%zu short=%zu missing-leg=%zu limited=%d\n",
                fitId,upstream,downstream,splitStation,furthest,expanded,endpoints,shortEnds,missingLeg,expanded>surveyBudget);
        return path;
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
        // Drafts share their immutable shape catalogue. Cache the ordered,
        // geometry-equivalent art once per tile, keeping the same hash choice.
        // A changed catalogue, including a different theatre, clears it.
        struct VariantCache {
            ShapeCatalogue catalogue;
            std::unordered_map<int,std::vector<int>> choices;
        };
        static thread_local VariantCache cache;
        if (!cache.catalogue.SharesStorageWith(scene.shapes)) {
            cache.catalogue = scene.shapes;
            cache.choices.clear();
        }
        const auto [variant, inserted] = cache.choices.try_emplace(tile);
        auto& choices = variant->second;
        if (inserted) for (const auto& entry : scene.shapes)
            if (SameCoastalGeometry(source,entry.second)) choices.push_back(entry.first);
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
                    const size_t bucket = Bucket(entry);
                    if (bucket != InvalidBucket) entries_[bucket].push_back({shape, port});
                }
        }

        const std::vector<ShoreEntry>& At(const Port& entry) const
        {
            return entries_[Bucket(entry)];
        }

    private:
        // An editor shore port has four directions and two dry sides.
        // Keep native tile order in each bucket and index it directly.
        static constexpr size_t InvalidBucket = 8;
        static size_t Bucket(const Port& entry)
        {
            return entry.dir >= 0 && entry.dir < 4 && entry.side >= 1 && entry.side <= 2
                ? 4 * (entry.side - 1) + entry.dir : InvalidBucket;
        }
        std::array<std::vector<ShoreEntry>, InvalidBucket + 1> entries_;
    };

    struct ShoreChoice {
        Placement placement;
        Port next;
        const Shape* art;
        std::vector<XY> wetCover;
        // Geometry is fixed for this local search. Occupancy changes at
        // every branch. Cache valid sparse frame indices and the terminal
        // claims they intersect only after those claims have been built.
        mutable bool indexed = false;
        mutable std::vector<size_t> frameIndices;
        mutable uint64_t terminalClaims = 0;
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
        std::unordered_set<Key,CoastalPortHash> seen{KeyOf(start)};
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
            DiagLog("COAST-SHORE-ROOM port=%d,%d blocked=%d,%d shore=%d",
                end.x, end.y, at.first, at.second, step.art->tile);
        }
        return room;
    }

    bool ReadRampFootprint(const Snapshot& scene,Art& art)
    {
        std::set<XY> used;
        for (const auto& p : art.parts) {
            const auto found=scene.shapes.find(p.tile);
            if (found==scene.shapes.end() || found->second.frames.empty()) return false;
            for (auto frame : found->second.frames) {
                frame.x+=p.x;
                frame.y+=p.y;
                if (!used.emplace(frame.x,frame.y).second) return false;
                art.shape.frames.push_back(frame);
            }
            for (const auto& port : found->second.ports) art.shape.ports.push_back(At(p,port));
        }
        if (art.shape.ports.size()!=2) return false;
        for (const auto& frame : art.tread) {
            if (!used.emplace(frame.x,frame.y).second) return false;
            art.shape.frames.push_back(frame);
        }
        return true;
    }

    std::vector<XY> WindingRampGuide(int inward,int turns,int room,uint32_t seed)
    {
        std::vector<XY> guide{{0,0}};
        const int turn=seed&1u ? 1 : 3;
        // Successive sides of a long turn leave room for the next grade
        // band to pass the earlier one. The final footprint is still
        // checked on the actual high and low ground at placement time.
        for (int leg=0; leg<=turns; ++leg) {
            const auto roll=MapGenHills::Hash(leg,room,seed);
            const int length=room+2*leg+static_cast<int>(roll%3);
            const auto from=guide.back();
            const int nx=DX[inward],ny=DY[inward];
            if (length>=9) {
                const int at=3+static_cast<int>((roll>>8)%(length-7));
                const int shift=roll&2u ? 1 : -1;
                guide.emplace_back(from.first+nx*at,from.second+ny*at);
                guide.emplace_back(from.first+nx*(at+2)-ny*shift,from.second+ny*(at+2)+nx*shift);
                guide.emplace_back(from.first+nx*(at+3),from.second+ny*(at+3));
            }
            guide.emplace_back(from.first+nx*length,from.second+ny*length);
            inward=(inward+turn)%4;
        }
        return guide;
    }

    std::vector<Art> CoastalRampArts(const Snapshot& scene, int ramps, int treadBase = -1, int lanes = 3,
        int stagger = 0, int treadOffset = 0, uint32_t windingSeed = 0)
    {
        const bool wide = treadBase >= 0;
        std::vector<Art> result;
        for (int slope=4;slope>=1;--slope) {
            auto kit=NativeCliffRamp(ramps,treadBase,slope,wide ? lanes : 0,stagger,treadOffset,false,windingSeed);
            Art art;
            art.ramp=true;
            art.parts=std::move(kit.flanks);
            art.tread=std::move(kit.tread);
            art.treadTile=kit.treadTile;
            if (stagger || treadOffset || windingSeed) art.cornerTreadBase=treadBase;
            art.shape.kind=Kind::Ramp;
            art.shape.slot=(wide ? 105 : 101)+4-slope;
            if (ReadRampFootprint(scene,art)) result.push_back(std::move(art));
        }
        return result;
    }

    std::vector<Art> LandRampArtsAtWater(const Snapshot& scene,int ramps,int treadBase,uint32_t seed)
    {
        std::vector<Art> result;
        if (treadBase<0) return result;
        int slot=200;
        const auto curved = [&](CornerRampParts kit) {
            Art art;
            art.ramp=true;
            art.parts=std::move(kit.flanks);
            art.tread=std::move(kit.tread);
            art.cornerTreadBase=treadBase;
            art.shape.kind=Kind::Ramp;
            art.shape.slot=slot++;
            if (ReadRampFootprint(scene,art)) result.push_back(std::move(art));
        };
        // Propose compound turns at the existing rim, using only its
        // native ports. Fits and reservations below decide which can land.
        for (int side=0; side<4; ++side) {
            const auto shapeSeed = MapGenHills::Hash(side,0,seed);
            const int reach=4+static_cast<int>(shapeSeed%4);
            const int span=5+static_cast<int>((shapeSeed>>4)%5);
            const int stagger=static_cast<int>((shapeSeed>>9)%3)-1;
            curved(NativeReturnRamp(scene,ramps,side,span,reach,stagger,shapeSeed,(shapeSeed&1u)!=0));
        }
        // Any course can be graded from its two genuine wings. Long guides
        // enter the same site/port filters as the shorter coastal candidates.
        const int winding=2+static_cast<int>((seed>>5)%3);
        for (int side=0; side<4; ++side) {
            const auto shapeSeed=MapGenHills::Hash(side,winding,seed);
            curved(NativeGuidedRamp(scene,ramps,WindingRampGuide(side,winding,5,shapeSeed),(shapeSeed&4u)!=0));
        }
        for (const auto turn : {CliffTurn::SouthWest,CliffTurn::NorthWest,CliffTurn::NorthEast}) {
            curved(NativeCornerRamp(ramps,turn,{0,0},5,6));
        }
        for (auto& art : CoastalRampArts(scene,ramps,treadBase,7,0,0,seed|1u)) {
            art.shape.slot=slot++;
            result.push_back(std::move(art));
        }
        for (auto& art : CoastalRampArts(scene,ramps,treadBase,5,0,0,seed^0x5508B8u)) {
            art.shape.slot=slot++;
            result.push_back(std::move(art));
        }
        for (const auto [lanes,stagger] : {XY{3,-1},XY{3,1},XY{5,-2},XY{5,2},XY{5,0},XY{3,0},XY{2,0}}) {
            auto kits=CoastalRampArts(scene,ramps,treadBase,lanes,stagger);
            for (auto& art : kits) {
                art.shape.slot=slot++;
                result.push_back(std::move(art));
            }
        }
        for (int offset : {-1,1}) for (auto& art : CoastalRampArts(scene,ramps,treadBase,5,0,offset)) {
            art.shape.slot = slot++;
            result.push_back(std::move(art));
        }
        if (!result.empty()) std::rotate(result.begin(),result.begin()+seed%result.size(),result.end());
        // As on a dry highland, offer the wider and turning grades before
        // reducing the span. Keep the seed order among comparable profiles.
        std::stable_partition(result.begin(),result.end(),[](const Art& art) {
            return art.tread.size() >= 4 * 5;
        });
        return result;
    }

    void PrepareCoastalFootprint(Art& art)
    {
        const auto& shape = art.shape;
        if (shape.width <= 0 || shape.width > 64 || shape.height <= 0
            || std::any_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& frame) {
                return frame.x < 0 || frame.x >= shape.width || frame.y < 0 || frame.y >= shape.height;
            })) return;
        art.footprintRows.resize(shape.height);
        for (const auto& frame : shape.frames)
            art.footprintRows[frame.y] |= uint64_t{1} << frame.x;
    }

    struct CoastalArtSet {
        std::vector<Art> images;
        MapGenPathStyle::DirectionCatalogue directions;
    };

    std::shared_ptr<const CoastalArtSet> CoastalArt(const Snapshot& scene,int ramps,bool bend)
    {
        // Same native art and order for every shoreline proposal in this
        // theatre. World positions, reservations and terrain remain per fit.
        static thread_local ShapeCatalogue catalogue;
        static thread_local int cliffRamps = -1;
        static thread_local std::array<std::shared_ptr<const CoastalArtSet>,2> prepared;
        if (cliffRamps != ramps || !catalogue.SharesStorageWith(scene.shapes)) {
            catalogue = scene.shapes;
            cliffRamps = ramps;
            prepared = {};
        }
        if (prepared[bend]) return prepared[bend];
        auto artSet = std::make_shared<CoastalArtSet>();
        auto& result = artSet->images;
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
        auto rampArts = CoastalRampArts(scene,ramps);
        result.insert(result.end(),std::make_move_iterator(rampArts.begin()),std::make_move_iterator(rampArts.end()));
        for (auto& art : result) {
            PrepareCoastalFootprint(art);
            if (art.shape.ports.size() < 2) continue;
            const auto& first = art.shape.ports[0];
            const auto& last = art.shape.ports[1];
            if (first.domain != Domain::Cliff || last.domain != Domain::Cliff) continue;
            const double vx = last.x+.5*DX[last.dir]-first.x-.5*DX[first.dir];
            const double vy = last.y+.5*DY[last.dir]-first.y-.5*DY[first.dir];
            artSet->directions.Add({vx,vy});
            artSet->directions.Add({-vx,-vy});
        }
        artSet->directions.Prepare();
        prepared[bend] = artSet;
        return artSet;
    }

    // A complete +2 crossing may contribute to a straight row of adjoining
    // ramps. Use the same proof for ramps supplied by the ring and for later
    // replacements. Their adjoining ordinary walls have their own check.
    bool RampMeetsDirectionLimit(const Snapshot& scene,const Audit& audit,const std::vector<Placement>& candidates)
    {
        std::set<std::tuple<int,int,int,int>> flanks;
        for (const auto& p : candidates)
            if (scene.shapes.at(p.tile).kind == Kind::Ramp) flanks.emplace(p.x,p.y,p.tile,p.datum);
        if (flanks.empty()) return true;
        for (const auto& run : CliffDirectionRuns(scene,audit)) for (const auto& step : run.steps) {
            const auto& p = step.piece;
            if (flanks.count({p.x,p.y,p.tile,p.datum})) return false;
        }
        return true;
    }

    bool AddCoastalRamp(const Snapshot& original,Snapshot& scene,const Audit& audit,const std::vector<Placement>& created,
                        const std::vector<Art>& arts,int datum,bool pendingRiverWalls,int requiredKit=-1,
                        int spacing=MapGenControls::MinAdjacentCliffRampSpacing,bool widenExisting=false)
    {
        using Anchor=std::tuple<int,int,int>;
        std::set<Anchor> fresh;for(const auto& p:created)fresh.emplace(p.x,p.y,p.tile);
        std::map<XY,int> owners;
        std::multimap<Key, std::pair<int, Port>> cliffPorts;
        std::vector<XY> newTreads;
        for (size_t id = 0; id < audit.pieces.size(); ++id) {
            const auto& piece = audit.pieces[id];
            const auto& shape = scene.shapes.at(piece.tile);
            if (widenExisting && piece.complete && shape.kind==Kind::Ramp && piece.datum==datum
                && fresh.count({piece.x,piece.y,piece.tile})) {
                for (const auto& frame : shape.frames)
                    if (frame.z==2 && frame.ramp) newTreads.emplace_back(piece.x+frame.x,piece.y+frame.y);
            }
            for (const auto& frame : shape.frames)
                owners[{piece.x + frame.x, piece.y + frame.y}] = static_cast<int>(id);
            if (!piece.complete) continue;
            for (const auto& port : shape.ports) {
                if (port.domain != Domain::Cliff) continue;
                const auto at = At(piece, port);
                cliffPorts.emplace(KeyOf(at), std::make_pair(static_cast<int>(id), at));
            }
        }
        if (widenExisting && newTreads.empty()) return false;
        using WallEnd = std::pair<const Placement*,const Port*>;
        std::array<std::vector<WallEnd>,8> wallEnds;
        for (const auto& wall : audit.pieces) {
            const auto& shape = scene.shapes.at(wall.tile);
            if (shape.kind != Kind::Cliff || !wall.complete || !fresh.count({wall.x,wall.y,wall.tile})) continue;
            for (const auto& port : shape.ports)
                if (port.dir >= 0 && port.dir < 4 && port.side >= 1 && port.side <= 2)
                    wallEnds[2*port.dir+port.side-1].emplace_back(&wall,&port);
        }
        std::set<std::tuple<int,int,int>> tried;
        int checks = 0;
        // Try one grade profile along the existing rim before reducing it.
        // Iterating wall cells first let the narrow kit on the first wall
        // beat a wider kit with legal flanks further along the same cliff.
        for (const auto& kit : arts) {
            if (!kit.ramp || (requiredKit>=0 && kit.shape.slot!=requiredKit)) continue;
            for (const auto& input : kit.shape.ports) {
                if (input.dir < 0 || input.dir >= 4 || input.side < 1 || input.side > 2) continue;
                for (const auto [wall,port] : wallEnds[2*input.dir+input.side-1]) {
                const int ax=wall->x+port->x-input.x,ay=wall->y+port->y-input.y;
                if(!tried.emplace(ax,ay,kit.shape.slot).second)continue;
                // The farther flank can turn or sit at a different station.
                // Look up both real ends before checking the grade footprint.
                const Placement kitAnchor{ax, ay, kit.shape.tile, datum, true};
                if (!std::all_of(kit.shape.ports.begin(),kit.shape.ports.end(),[&](const Port& end) {
                    const auto here=At(kitAnchor,end), peer=Across(here);
                    return !scene.cells.count({here.x,here.y}) || !scene.cells.count({peer.x,peer.y})
                        || cliffPorts.find(KeyOf(peer))!=cliffPorts.end();
                })) continue;
                bool fits=true;std::set<XY> footprint;std::set<int> ids;
                for(const auto& f:kit.shape.frames) {
                    const XY xy{ax+f.x,ay+f.y};const int mask=Surface(original,xy,datum);const auto c=scene.cells.find(xy);
                    if((mask!=1 && mask!=3) || c==scene.cells.end() || c->second.locked){fits=false;break;}
                    footprint.insert(xy);const auto owner=owners.find(xy);
                    if(owner!=owners.end()) {
                        const auto& p=audit.pieces[owner->second];const auto& a=scene.shapes.at(p.tile);
                        if(!p.complete || (a.kind!=Kind::Cliff && (!widenExisting || a.kind!=Kind::Ramp))
                            || !fresh.count({p.x,p.y,p.tile})){fits=false;break;}
                        ids.insert(owner->second);
                    } else if (c->second.ramp) {fits=false;break;}
                }
                if(!fits || ids.empty())continue;
                if(widenExisting && std::any_of(newTreads.begin(),newTreads.end(),
                    [&](XY at) {return !footprint.count(at);})) continue;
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
                for (const auto& f : kit.tread) {
                    auto& c = trial.cells.at({ax+f.x,ay+f.y});
                    c.tile = !f.ramp ? 0 : kit.cornerTreadBase>=0 ? kit.cornerTreadBase+f.ramp-1 : kit.treadTile;
                    c.sub = 0;
                    c.level = datum+f.z;
                    c.ramp = f.ramp;
                    c.sand = false;
                }
                if(++checks>128)return false;
                const auto proof = Check(trial);
                const bool sealed = !proof.HardErrors() || (pendingRiverWalls && PreservesHardConstraints(scene, trial, audit, proof));
                if (!sealed) continue;
                // The isolated ramp kit can end with exactly six straight
                // cells, yet a collinear native wall at either flank extends
                // it past the limit. Choose another kit or landing while
                // this entire placement is still provisional. Existing
                // defects elsewhere do not invalidate an independent ramp.
                if (!RampMeetsDirectionLimit(trial,proof,added)
                    || (spacing && !NativeCliffRampsSpaced(trial,proof,datum,spacing,added))
                    || !PreservesLandAccess(original,trial)) continue;
                if (!kit.tread.empty()) DiagLog("COAST-WIDE-RAMP at=%d,%d width=%zu corner=%d",
                    ax,ay,kit.tread.size()/4,kit.cornerTreadBase>=0);
                scene=std::move(trial);return true;
                }
            }
        }
        return false;
    }

    bool RepairCoastJoints(Snapshot& scene, CoastTiming* timing = nullptr, ShoreFitWork* wetWork = nullptr)
    {
        auto audit=Check(scene);
        // A covered beach remnant is often the apparent dry side of a
        // wet cliff. Drop unsupported remnants before trying different
        // shore paths around a ground cell that should have been water.
        if (ClearUnsupportedWaterGround(scene,&audit)) audit = Check(scene);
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
                const auto keepsCoast = [&] {
                    std::set<XY> edited;
                    for (const auto& entry : joined.cells)
                        if (ShoreCellLayout(entry.second) != ShoreCellLayout(before.cells.at(entry.first)))
                            edited.insert(entry.first);
                    return PreservesShoreCoverage(before, joined, edited);
                };
                if (!keepsCoast()) {
                    // The port count misses bare land left by a clipped shore image.
                    // Resolve a small border remnant before accepting the join.
                    if (!RepairUnbankedMapEdge(joined) || !keepsCoast()) return false;
                    const auto repaired = Check(joined);
                    if (repaired.HardErrors() >= prior.HardErrors()
                        || !PreservesHardConstraints(before, joined, prior, repaired)) return false;
                }
                for (const auto& entry : joined.cells) scene.cells.at(entry.first) = entry.second;
                return true;
            };
            if (window.joints.size() > 1) {
                // Preserve both joined banks when only a cluster of broken
                // images needs new art. Clearing their neighbors can open a
                // second bank and turn a short fit into several competing joins.
                const int clearRadius = options.clearRadius;
                options.clearRadius = 0;
                if (JoinCoast(before, joined, scene.baseLevel, seed, fringe, options) && apply(joinedAudit)) {
                    DiagLog("COAST-LOCAL-JOIN narrow joints=%zu", window.joints.size());
                    continue;
                }
                options.clearRadius = clearRadius;
                joined = before;
            }
            if (JoinCoast(before, joined, scene.baseLevel, seed, fringe, options) && apply(joinedAudit)) continue;

            // Exact substitutions can seal mismatched ports without moving
            // the adjacent coastline. Leave broader geometry to recovery.
            joined = before;
            const auto repair = Repair(joined, 40, 6, RepairScope::Shores);
            if (repair.accepted) apply(repair.after);
        }
    }

    using RiverShoreConflict = std::tuple<std::string,int,int>;

    Audit RestoreRiverShores(const Snapshot& original,Snapshot& scene,const std::vector<uint8_t>& raw,
                             int side,int datum,int waterTile,std::set<RiverShoreConflict>& pastConflicts)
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
        auto before = Check(scene);
        if(keep.empty())return before;
        std::vector<Placement> removed;
        for(const auto& p:before.pieces) {
            const auto& s=scene.shapes.at(p.tile);if(s.kind!=Kind::Shore)continue;
            bool hit=false;for(const auto& f:s.frames)hit|=footprint.count({p.x+f.x,p.y+f.y})!=0;
            if(hit)removed.push_back(p);
        }
        Snapshot cleared;if(!StageReplacement(scene,removed,{},cleared))return before;
        for(const auto& p:removed)for(const auto& f:scene.shapes.at(p.tile).frames) {
            const XY xy{p.x+f.x,p.y+f.y};const auto c=cleared.cells.find(xy);if(c==cleared.cells.end())continue;
            c->second.tile=raw[xy.first+side*xy.second]?waterTile:0;c->second.sub=c->second.ramp=0;c->second.level=datum;c->second.sand=false;
        }
        Snapshot restored;
        if (!StageReplacement(cleared,{},keep,restored)) return before;
        auto after = Check(restored);
        // Let an ordinary open port reach the local join repair. A new
        // material conflict at the same coordinate in two sea drafts is
        // evidence that this original image is causing the repeated fit.
        std::set<RiverShoreConflict> introduced;
        for (const auto& issue : after.issues) {
            if (!issue.hard || (issue.code != "shore_land_side" && issue.code != "shore_sand_in_water")) continue;
            if (std::none_of(before.issues.begin(),before.issues.end(),[&](const Issue& prior) {
                    return prior.hard && std::tie(prior.code,prior.x,prior.y) == std::tie(issue.code,issue.x,issue.y);
                })) introduced.emplace(issue.code,issue.x,issue.y);
        }
        const bool repeated = std::any_of(introduced.begin(),introduced.end(),[&](const auto& issue) {
            return pastConflicts.count(issue) != 0;
        });
        pastConflicts.insert(introduced.begin(),introduced.end());
        if (repeated && before.HardErrors() <= after.HardErrors()) {
            DiagLog("SEA-RIVER-SHORE repeated material conflict before=%d after=%d",before.HardErrors(),after.HardErrors());
            return before;
        }
        scene = std::move(restored);
        return after;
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
        Audit cachedAudit;
        const Audit* currentAudit = materialPass ? nullptr : options.initialAudit;
        const auto auditScene = [&]() -> const Audit& {
            // Clearance, material selection and validation share the same
            // proof until one of them changes the scene.
            if (!currentAudit) {
                CoastTiming::Step auditTiming(options.timing, ShoreAudit);
                cachedAudit = Check(scene);
                currentAudit = &cachedAudit;
            }
            return *currentAudit;
        };
        std::set<XY> clearedShores;
        const auto finishMaterial=[&]() {
            if (options.deferMaterial) return true;
            CoastTiming::Step materialTiming(options.timing, ShoreMaterial);
            if (options.shoreSplices && options.retiredShoreCells
                && RetireBackedShoreSplices(scene,auditScene(),*options.shoreSplices,clearedShores,options.retiredShoreCells))
                currentAudit = nullptr;
            bool changed = false;
            if(!RestoreWetCliffFaces(scene,&auditScene(),&changed,options.dryCliffAnchors))return false;
            if (changed) currentAudit = nullptr;
            // A short native shore loop can close inside the dry ramp foot.
            // Repair only its proven complete footprint before the island's
            // unchanged top-floor and real-ramp access gates validate commit.
            if (auditScene().Count("shore_island_on_land") && FillUnsupportedShoreIslands(scene,&auditScene())) currentAudit = nullptr;
            if (auditScene().Count("shore_land_side") && FillShoreLandSides(scene,&auditScene())) currentAudit = nullptr;
            if (auditScene().Count("shore_sand_in_water") && ClearShoreWaterSides(scene,&auditScene())) currentAudit = nullptr;
            if (bentBank && options.shoreSplices && !clearedShores.empty() && auditScene().Count("shore_water_side")) {
                // Retiling an exterior bank can leave an old dry subframe
                // on the new wet side. The current shore ports and the
                // removed owners identify its complete exposed strip.
                const auto& proof = auditScene();
                std::set<XY> dryNeighbors;
                for (const auto& p : proof.pieces) if (p.complete && p.datum == datum)
                    ForEachDryShoreNeighbor(scene.shapes.at(p.tile),p,[&](XY at,int level) {
                        if (level == datum) dryNeighbors.insert(at);
                    });
                std::set<XY> seen;
                std::vector<XY> strip;
                const auto offer = [&](XY at) {
                    if (!clearedShores.count(at) || dryNeighbors.count(at) || !seen.insert(at).second) return;
                    const auto& cell = scene.cells.at(at);
                    if (cell.level == datum && cell.sand && cell.overlay < 0
                        && SurfaceKind(scene,cell) == 1) strip.push_back(at);
                };
                for (const auto& issue : proof.issues) {
                    if (!issue.hard || issue.code != "shore_water_side" || issue.piece < 0) continue;
                    const auto& p = proof.pieces[issue.piece];
                    const XY at{issue.x,issue.y};
                    const auto& shape = scene.shapes.at(p.tile);
                    const auto* frame = FrameAt(shape,scene.cells.at(at).sub);
                    if (!frame) continue;
                    for (int dir = 0; dir < 4; ++dir) if (ShoreWaterFaces(shape,*frame,dir))
                        offer({at.first+DX[dir],at.second+DY[dir]});
                }
                for (size_t i = 0; i < strip.size(); ++i) {
                    const auto at = strip[i];
                    for (int dir = 0; dir < 4; ++dir) offer({at.first+DX[dir],at.second+DY[dir]});
                }
                Audit wetSide;
                for (const auto& at : strip) wetSide.issues.push_back({"shore_sand_in_water",at.first,at.second,0,0,0,0,-1,true});
                if (ClearShoreWaterSides(scene,&wetSide)) currentAudit = nullptr;
            }
            // Removing a colliding shore image can leave its wet cells behind
            // on the reclaimed side. Resolve that dry pocket in this draft.
            if (auditScene().Count("unbanked_water_pocket") && FillUnbankedWaterPockets(scene, auditScene()))
                currentAudit = nullptr;
            // A fixed bank or new headland can enclose stray beach ground.
            // Reclaim that pocket before auditing the join. The complete
            // draft still has to preserve the original water component.
            if ((narrowBank || options.keepWater || options.planWetCliffApron || options.reclaimHeadlandResidue)
                && auditScene().Count("water_ground_residue")
                && ClearUnsupportedWaterGround(scene,&auditScene())) currentAudit = nullptr;
            const auto& proof = auditScene();
            const auto publish = [&] {
                // Callers may reuse this audit until they change a tile,
                // its height, or the protected boundary of the draft.
                if (options.finalAudit && options.finalAudit != &proof) {
                    if (&proof == &cachedAudit) *options.finalAudit = std::move(cachedAudit);
                    else *options.finalAudit = proof;
                }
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
        if (options.requiredApron) rules.openApron.insert(options.requiredApron->begin(), options.requiredApron->end());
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
            const bool pavedApron = options.requiredApron && options.repairContacts && i.code == "road_shore_reservation";
            if (i.hard && (i.code == "shore_port" || i.code == "water_cliff_water_side" || i.code == "cliff_shore_clearance"
                || i.code == "ramp_shore_clearance" || wetApron || pavedApron)
                && (!options.repairContacts || options.repairContacts->count(at))) joints.push_back(at);
        }
        // A transition can straddle an old shoreline image. Retile complete
        // neighbouring shores together so their old footprints do not block
        // the short connection to the new native transition terminal.
        const auto water = std::find_if(scene.shapes.begin(), scene.shapes.end(), [](const auto& entry) {
            return OpenWater(entry.second) && entry.second.width == 1 && entry.second.height == 1;
        });
        const int fill = water == scene.shapes.end() ? 0 : water->first;
        for(const auto& p:initial.pieces) {
            const auto& s=scene.shapes.at(p.tile);
            if(!p.complete || s.kind!=Kind::Shore || s.slot>=41 || p.datum!=datum)continue;
            bool touchesJoint=false,locked=false;
            for(const auto& f:s.frames) {
                const XY xy{p.x+f.x,p.y+f.y};const auto c=scene.cells.find(xy);
                if (options.mapCells && !options.mapCells->count(xy)) continue;
                if(c==scene.cells.end()){locked=true;break;}locked|=c->second.locked;
                if (options.retainedShoreCells && options.retainedShoreCells->count(xy)) { locked = true; break; }
                for(const auto joint:joints)touchesJoint|=std::abs(xy.first-joint.first)+std::abs(xy.second-joint.second)<=options.clearRadius;
            }
            if(!touchesJoint || locked)continue;
            for(const auto& f:s.frames) {
                if (options.mapCells && !options.mapCells->count({p.x + f.x, p.y + f.y})) continue;
                auto& c=scene.cells.at({p.x+f.x,p.y+f.y});
                ExposeShoreFrame(c,f,scene.beachTile,fill);
                clearedShores.emplace(p.x+f.x,p.y+f.y);
            }
        }
        for(const auto at:clearedShores) {
            const bool wet=rules.wet.count(at)!=0,dry=rules.dry.count(at)!=0;
            auto& c=scene.cells.at(at);
            if(wet) {
                if (water != scene.shapes.end()) {
                    c.tile=fill;c.sub=c.ramp=0;c.sand=false;
                }
            }
            else if(dry || rules.openApron.count(at)){c.tile=scene.beachTile;c.sub=c.ramp=0;c.sand=true;}
        }
        if (!clearedShores.empty()) currentAudit = nullptr;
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
        if (adjustedApron) currentAudit = nullptr;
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
            if (issue.code == "shore_land_side" && wetApron.count({issue.x, issue.y}) && inRepairArea({issue.x,issue.y}))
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
            if (wetCover.empty()) {
                std::set<XY> floor;
                if (options.islandRampApron && !FindIslandRampApron(scene,datum,shoreFringe,
                    *options.islandRampApron,[](XY) { return false; },floor)) return false;
                return finishMaterial();
            }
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
                const int x=p.x+f.x,y=p.y+f.y;
                bool nearShore=Surface(original,{x,y},datum)==3;
                for(int d=0;d<4;++d) {
                    const XY at{x+DX[d],y+DY[d]};
                    nearShore |= Surface(original,at,datum)==3
                        || (options.offerNewBackTargets && shoreFringe.count(at));
                }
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
        std::array<int, 42> geometry{};
        if (options.preferVariedBank) {
            std::vector<const Shape*> signatures;
            for (const auto* art : shoreArt) {
                const auto same = std::find_if(signatures.begin(), signatures.end(), [&](const Shape* known) {
                    return SameCoastalGeometry(*art, *known);
                });
                geometry[art->slot] = static_cast<int>(same-signatures.begin()) + 1;
                if (same == signatures.end()) signatures.push_back(art);
            }
        }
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
        // The frontier vectors still determine search order. This table
        // only looks up a full port, and insertions keep cached choice
        // vectors valid while the reverse and forward walks query others.
        std::unordered_map<Key, std::vector<ShoreChoice>,CoastalPortHash> jointChoices;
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
                if (!options.backTargetsOnly)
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
            if (!choice.indexed) {
                choice.frameIndices.reserve(choice.art->frames.size());
                for (const auto& frame : choice.art->frames) {
                    const XY at{choice.placement.x + frame.x, choice.placement.y + frame.y};
                    if (window.OutsideMap(at)) continue;
                    choice.frameIndices.push_back(window.Index(at));
                    const auto reserved = requiredTerminalFrames.find(at);
                    if (reserved != requiredTerminalFrames.end()) choice.terminalClaims |= reserved->second;
                }
                choice.indexed = true;
            }
            if (choice.terminalClaims & otherTerminals) {
                if (options.work) ++options.work->occupiedTerminalFrames;
                return false;
            }
            return !usePlacedTiles || std::none_of(choice.frameIndices.begin(),choice.frameIndices.end(),
                [&](size_t index) { return window.IsOccupied(index); });
        };
        // The reverse guide already excludes frames reserved for other open
        // terminals. The forward walk adds the exact placed TMP footprints.
        // The guide can be reused whenever the destination and reservations
        // match, even as backtracking replaces the tiles along the shore.
        struct ReturnSearch {
            std::unordered_map<Key,int,CoastalPortHash> distances;
            std::deque<std::pair<Port, int>> frontier;
        };
        std::map<std::pair<Key, uint64_t>, ReturnSearch> returns;
        std::map<uint64_t, ReturnSearch> backReturns;
        const auto shoreReturn = [&](const Port& target, bool toBack, uint64_t otherTerminals) -> ReturnSearch& {
            auto& search = toBack ? backReturns[otherTerminals] : returns[{KeyOf(target), otherTerminals}];
            if (!search.distances.empty()) return search;
            const auto startAt = [&](const Port& port) {
                if (search.distances.emplace(KeyOf(port),0).second)
                    search.frontier.emplace_back(Across(port),0);
            };
            if (!toBack) startAt(target);
            if (toBack || (!headlandFit && !bentBank))
                for (const auto& end : backTargets) startAt(end);
            return search;
        };
        const auto stepsLeft = [&](ReturnSearch& search, const Port& start, int limit, uint64_t otherTerminals) {
            const auto wanted = KeyOf(start);
            const auto known = search.distances.find(wanted);
            if (known != search.distances.end()) return known->second <= limit ? known->second : -1;
            if (search.frontier.empty() || search.frontier.front().second >= limit) return -1;
            // Breadth-first distance is exact when a port first enters the
            // guide. Extend only as far as this forward choice requires.
            CoastTiming::Step guideTiming(options.timing, ShoreReturnGuide);
            const size_t previousSize = search.distances.size();
            int reached = -1;
            const auto add = [&](const Port& port, int depth) {
                const auto key = KeyOf(port);
                if (search.distances.emplace(key, depth).second) {
                    search.frontier.emplace_back(Across(port), depth);
                    if (key == wanted) reached = depth;
                }
            };
            while (reached < 0 && !search.frontier.empty() && search.frontier.front().second < limit) {
                const auto step = search.frontier.front();
                search.frontier.pop_front();
                for (const auto& choice : choicesAt(step.first)) {
                    if (otherTerminals && !available(choice, otherTerminals, false)) continue;
                    add(Across(choice.next), step.second + 1);
                }
            }
            if (options.work) options.work->guidePorts += search.distances.size() - previousSize;
            return reached;
        };
        const auto pair=[&](auto&& self)->bool {
            CoastTiming::Step pairTiming(options.timing, ShoreSearch);
            size_t first = 0;
            while (first < pending.size() && paired[first]) ++first;
            if (first == pending.size()) {
                const bool covered = std::all_of(wetCover.begin(), wetCover.end(), [&](XY at) { return window.IsOccupied(at); });
                if (!covered && options.work) ++options.work->unmetAprons;
                if (!covered || !options.islandRampApron) return covered;
                std::set<XY> floor;
                return FindIslandRampApron(scene,datum,shoreFringe,*options.islandRampApron,
                    [&](XY at) { return window.IsOccupied(at); },floor);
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
                int depthLimit = 8 + (toBack ? (std::max)(candidate.distance, backReach) : candidate.distance);
                uint64_t otherTerminals = 0;
                if (!requiredTerminalFrames.empty())
                    for (size_t i = first + 1; i < pending.size(); ++i)
                        if (!paired[i] && i != goal) otherTerminals |= uint64_t{1} << i;
                const uint64_t guideTerminals = headlandFit ? otherTerminals : 0;
                auto& remaining = shoreReturn(target,toBack,guideTerminals);
                // Back ports nearest in map coordinates can sit across the
                // river or face the wrong way. The guide starts from all
                // compatible back faces, so use its connected distance when
                // approaching a newly planned bank.
                const bool guidedBack = toBack && options.useConnectedBackDistance;
                const int guideLimit = guidedBack ? (std::numeric_limits<int>::max)() : depthLimit+1;
                const int reachable = stepsLeft(remaining,start,guideLimit,guideTerminals);
                if (reachable < 0) continue;
                if (guidedBack) depthLimit = (std::max)(depthLimit,reachable+5);
                const int maxPieces = depthLimit+1;
                std::unordered_set<Key,CoastalPortHash> trail;
                const size_t pathStart = placed.size();
                const auto walk=[&](auto&& recurse,Port at,int depth)->bool {
                    if(--budget<0)return false;
                    const auto atKey = KeyOf(at);
                    if ((toBack || (!headlandFit && !bentBank)) && backGoals.count(atKey) && self(self)) return true;
                    if (!toBack && atKey == KeyOf(target)) {paired[goal]=true;if(self(self))return true;paired[goal]=false;return false;}
                    if (depth > depthLimit || !trail.insert(atKey).second) return false;
                    std::array<int, 4> recent{};
                    const size_t recentCount = (std::min)(recent.size(), placed.size()-pathStart);
                    if (options.preferVariedBank) for (size_t i = 0; i < recentCount; ++i)
                        recent[i] = geometry[scene.shapes.at(placed[placed.size()-i-1].tile).slot];
                    struct Choice {const ShoreChoice* shore;int rank;};std::vector<Choice> choices;
                    for (const auto& choice : choicesAt(at)) {
                        if (!available(choice, otherTerminals, true)) continue;
                        const auto& p = choice.placement;
                        const auto& next = choice.next;
                        // A native offset can move the bank sideways while
                        // the taper continues outward along the river.
                        if (flankDirection >= 0 && next.dir != (flankDirection ^ 2)) continue;
                        const int remainingSteps = stepsLeft(remaining,next,maxPieces-depth-1,guideTerminals);
                        if (remainingSteps < 0) continue;
                        const int slot = choice.art->slot;
                        const int kind = geometry[slot];
                        // Let a different shoulder cost one extra native
                        // image before defaulting to another offset or the
                        // same two corner shapes. The guide and fit stay exact.
                        const bool repeatsOffset = kind && recentCount && recent[0] == kind
                            && MapGenPathStyle::IsShoreOffset(slot);
                        const bool repeatsBody = kind && recentCount >= 2 && recent[0] == kind && recent[1] == kind;
                        const bool repeatsPair = kind && recentCount == 4 && recent[0] == recent[2]
                            && recent[1] == recent[3] && kind == recent[1];
                        const int repetition = repeatsOffset || repeatsBody || repeatsPair ? 44 : 0;
                        choices.push_back({&choice,remainingSteps*30+repetition+static_cast<int>((seed+slot*11+p.x*7+p.y*17)%19)});
                    }
                    std::sort(choices.begin(),choices.end(),[](const Choice& a,const Choice& b){return a.rank<b.rank;});
                    for (const auto& choice : choices) {
                        const auto& shore = *choice.shore;
                        const auto& p = shore.placement;
                        const auto previousCover = wetCover.size();
                        wetCover.insert(wetCover.end(), shore.wetCover.begin(), shore.wetCover.end());
                        const auto setOccupied = [&](bool occupied) {
                            for (size_t index : shore.frameIndices) window.SetOccupied(index, occupied);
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
            DiagLog("COAST-CONTACT-JOIN pending=%zu cleared=%zu budget=%d",pending.size(),clearedShores.size(),budget);
            if (bentBank) for (const auto& port : pending)
                DiagLog("PLATEAU-BEND-SHORE open=(%d,%d,%d,%d) datum=%d", port.x, port.y, port.dir, port.side, port.datum);
            if(options.failedAudit)options.failedAudit->issues=check.issues;
            return false;
        }
        if (placed.empty()) return finishMaterial();
        if (options.timing) options.timing->Begin(ShoreStamp);
        for(auto& p:placed)p.tile=VisualVariant(scene,p.tile,p.x,p.y,seed);
        if (!StageAdditionalImages(scene, placed)) {
            if (options.failedAudit) options.failedAudit->issues = check.issues;
            return false;
        }
        currentAudit = nullptr;
        // Retiling a shoreline can expose another ordinary cliff foot to
        // water even when every cliff terminal itself stayed in place.
        return finishMaterial();
    }

    #include "MapGenCoastalShoreRepair.inl"

    struct DryCoastSwap {std::vector<Placement> before,after;};
    bool RestoreWetCliffFaces(Snapshot& scene,const Audit* knownAudit,bool* changed,const std::set<XY>* dryAnchors)
    {
        if (changed) *changed = false;
        const auto localAudit = knownAudit ? Audit{} : Check(scene);
        const auto& audit = knownAudit ? *knownAudit : localAudit;
        const auto keepsDryMaterial = [&](const Placement& p) {
            return dryAnchors && dryAnchors->count({p.x,p.y}) != 0;
        };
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
            if(issue.code!="land_cliff_water_side" || issue.piece<0 || keepsDryMaterial(audit.pieces[issue.piece]))continue;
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
            if(a.kind!=Kind::Cliff || keepsDryMaterial(audit.pieces[other.first]))continue;
            // C34 carries a visible front material through its shared art.
            // Follow exactly the shared ports that the audit checks. A
            // front-to-back C39/C40 does not carry material to the back plane.
            if(a.slot<=22 && CliffMaterial(a,a.ports[other.second])==1)seen.insert(other.first);
            else if(a.slot!=34)continue;
            for(size_t e=0;e<a.ports.size();++e)if(a.ports[e].domain==Domain::Cliff
                && (a.slot==34 || CliffMaterial(a,a.ports[e])==1))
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
                            DiagLog("COAST-CONTACTS level=%d at=%d,%d contacts=%d->%d",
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

MapGenConnections::CliffRampParts MapGenConnections::NativeCliffRamp(int flankBase, int treadBase,
    int slope, int lanes, int stagger, int treadOffset, bool middleTurn, uint32_t windingSeed)
{
    CliffRampParts ramp;
    if (slope < 1 || slope > 4 || lanes < 0 || std::abs(stagger) > lanes) return ramp;
    if (std::abs(treadOffset) > 1 || (treadOffset && (stagger || lanes < 3))) return ramp;
    const int gap = 3+lanes;
    switch (slope) {
    case 4: ramp.flanks = {{0,0,flankBase},{gap,0,flankBase+1}}; break;
    case 3: ramp.flanks = {{0,0,flankBase+3},{0,gap,flankBase+2}}; break;
    case 2: ramp.flanks = {{0,0,flankBase+4},{gap,0,flankBase+5},{gap+1,2,flankBase+6}}; break;
    case 1: ramp.flanks = {{0,0,flankBase+7},{0,gap,flankBase+8},{2,gap+1,flankBase+9}}; break;
    }
    // The narrow assemblies have adjoining flanks. A two-lane exit and
    // a three-lane highway use the same flanks around real slope tiles.
    if (!lanes) return ramp;
    const bool alongY = slope%2 == 0;
    ramp.treadTile = treadBase+slope-1;
    for (size_t i=1; i<ramp.flanks.size(); ++i) {
        // Shift the far flank independently. Both TMPs of a split flank
        // retain their native relationship and sit at the same datum.
        if (alongY) ramp.flanks[i].y += stagger;
        else ramp.flanks[i].x += stagger;
    }
    std::vector<int> stations(static_cast<size_t>(lanes)+1);
    for (int lane=1; lane<=lanes; ++lane) {
        const bool shifted = lane < lanes && (!middleTurn || (lane >= lanes/3 && lane <= 2*lanes/3));
        stations[lane] = stagger*lane/lanes + (shifted ? treadOffset : 0);
    }
    if (windingSeed && lanes>=2 && !treadOffset) {
        // Move the four levels together across each transverse vertex row.
        // Adjacent rows may differ by one station. This condition allows
        // two-level diagonals while keeping the original grade at the wings.
        const double amplitude = 1.25 + (windingSeed%5)*.15;
        const double turns = 1.15 + ((windingSeed>>5)%5)*.14;
        const double sign = windingSeed&4u ? -1. : 1.;
        for (int lane=1; lane<lanes; ++lane) {
            const double phase = static_cast<double>(lane)/lanes;
            const int target=static_cast<int>(std::lround(stagger*phase
                + sign*amplitude*std::sin(6.283185307179586*turns*phase)));
            const int remaining=lanes-lane;
            stations[lane]=std::clamp(target,(std::max)(stations[lane-1]-1,stagger-remaining),
                (std::min)(stations[lane-1]+1,stagger+remaining));
        }
    }
    const auto grade = [&](int along, int across) {
        const int lane = across-3;
        const int step = along-stations[lane];
        return std::clamp(slope>=3 ? 4-step : step,0,4);
    };
    // Match real shared vertex heights from one flank to the other. A
    // one-cell change of station uses the original two-level RampBase tiles.
    const auto [earliest,latest]=std::minmax_element(stations.begin(),stations.end());
    for (int along=*earliest; along<4+*latest; ++along)
    for (int across=3; across<gap; ++across) {
        int heights[4];
        for (int k=0; k<4; ++k)
            heights[k]=grade(along+(alongY ? MapGenHills::Y[k] : MapGenHills::X[k]),
                across+(alongY ? MapGenHills::X[k] : MapGenHills::Y[k]));
        const int pattern=MapGenHills::Pattern(heights);
        if (pattern<0) return {};
        if (pattern) ramp.tread.push_back({alongY ? across : along,alongY ? along : across,0,
            *(std::min_element)(std::begin(heights),std::end(heights)),pattern,13});
    }
    return ramp;
}

MapGenConnections::CornerRampParts MapGenConnections::NativeGuidedRamp(const Snapshot& scene,
    int flankBase, const std::vector<XY>& guide, bool highOnLeft)
{
    CornerRampParts ramp;
    if (flankBase<0 || guide.size()<3) return ramp;
    const auto direction = [](XY a,XY b) {
        const int x=b.first-a.first,y=b.second-a.second;
        if ((x==0)==(y==0)) return -1;
        return x ? (x>0 ? 1 : 3) : (y>0 ? 2 : 0);
    };
    const std::array travel{direction(guide[0],guide[1]),direction(guide[guide.size()-2],guide.back())};
    if (travel[0]<0 || travel[1]<0) return ramp;
    const std::array outward{travel[0]^2,travel[1]};
    constexpr int front[]{4,2,3,1},back[]{8,7,10,5};
    std::array<size_t,2> wingEnds{};
    for (int end=0; end<2; ++end) {
        const auto at=end==0 ? guide.front() : guide.back();
        bool placed=false;
        for (const int slot : {front[outward[end]],back[outward[end]]}) {
            const auto mate=RampMate(slot);
            const int inside=mate.slot ? mate.slot : slot;
            const auto shape=scene.shapes.find(flankBase+inside-1);
            if (shape==scene.shapes.end()) continue;
            const auto center=std::find_if(shape->second.frames.begin(),shape->second.frames.end(),[&](const Frame& f) {
                if (f.z!=2 || f.ramp<1 || f.ramp>4) return false;
                const auto& z=MapGenHills::Corners[f.ramp];
                const int cross=DX[travel[end]]*(z[3]-z[0])-DY[travel[end]]*(z[1]-z[0]);
                return cross!=0 && (cross>0)==highOnLeft;
            });
            if (center==shape->second.frames.end()) continue;
            const int x=at.first-center->x,y=at.second-center->y;
            ramp.flanks.push_back({x,y,flankBase+inside-1});
            if (mate.slot) ramp.flanks.push_back({x-mate.x,y-mate.y,flankBase+slot-1});
            placed=true;
            break;
        }
        if (!placed) return {};
        wingEnds[end]=ramp.flanks.size();
    }

    // Shorten sharp vertices with two samples on the adjoining segments.
    // The field itself works on arbitrary simple courses, including ones
    // that have the same entry and exit direction after an entire turn.
    using Point=std::pair<double,double>;
    std::vector<Point> course{guide.front()};
    for (size_t i=1;i+1<guide.size();++i) {
        const auto [x,y]=guide[i];
        for (const auto at : {guide[i-1],guide[i+1]}) {
            const double dx=at.first-x,dy=at.second-y;
            const double length=std::hypot(dx,dy);
            if (length<.01) return {};
            const double t=(std::min)(.36,1.35/length);
            course.emplace_back(x+dx*t,y+dy*t);
        }
    }
    course.emplace_back(guide.back());
    struct Segment { Point a,d;double length2; };
    std::vector<Segment> segments;
    int left=guide.front().first,right=left,top=guide.front().second,bottom=top;
    for (size_t i=1;i<course.size();++i) {
        const auto p=course[i-1],q=course[i];
        const Point d{q.first-p.first,q.second-p.second};
        const double length2=d.first*d.first+d.second*d.second;
        if (length2>.0001) segments.push_back({p,d,length2});
    }
    for (const auto [x,y] : guide) {
        left=(std::min)(left,x);right=(std::max)(right,x);
        top=(std::min)(top,y);bottom=(std::max)(bottom,y);
    }
    if (segments.empty()) return {};
    struct Nearest {size_t segment;double t,distance2;bool positive;};
    const auto nearest = [&](double x,double y) {
        Nearest best{0,0,(std::numeric_limits<double>::max)(),false};
        for (size_t i=0;i<segments.size();++i) {
            const auto& [p,d,length2]=segments[i];
            const double dx=x-p.first,dy=y-p.second;
            const double t=(dx*d.first+dy*d.second)/length2;
            const double clipped=std::clamp(t,0.,1.);
            const double ax=dx-d.first*clipped,ay=dy-d.second*clipped;
            const double d2=ax*ax+ay*ay;
            if (d2<best.distance2)
                best={i,t,d2,d.first*dy-d.second*dx>=0.};
        }
        return best;
    };
    std::map<XY,int> fixed;
    std::set<XY> occupied;
    TerrainCells::Entries floor;
    for (size_t i=0;i<ramp.flanks.size();++i) {
        const auto& p=ramp.flanks[i];
        const auto found=scene.shapes.find(p.tile);
        if (found==scene.shapes.end() || found->second.frames.empty()) return {};
        for (const auto& f : found->second.frames) {
            const XY at{p.x+f.x,p.y+f.y};
            if (!occupied.insert(at).second) return {};
            floor.emplace_back(at,Cell{p.tile,f.sub,f.z,f.ramp});
            if (f.terrain==15 || f.ramp<1 || f.ramp>=19) continue;
            const int end=(i>=wingEnds[0]);
            const auto mouth=end==0 ? guide.front() : guide.back();
            const int intoGuide=outward[end]^2;
            // Fix the receiving edge across the actual slope row. Interior
            // vertices of the TMP belong to that image's rock and grade.
            if ((at.first-mouth.first)*DX[intoGuide]+(at.second-mouth.second)*DY[intoGuide]!=0) continue;
            for (int k=0;k<4;++k) {
                if (DX[intoGuide]*(2*MapGenHills::X[k]-1)+DY[intoGuide]*(2*MapGenHills::Y[k]-1)!=1) continue;
                const XY point{at.first+MapGenHills::X[k],at.second+MapGenHills::Y[k]};
                const int z=f.z+MapGenHills::Corners[f.ramp][k];
                const auto [old,newVertex]=fixed.emplace(point,z);
                if (!newVertex && old->second!=z) return {};
                left=(std::min)(left,point.first);right=(std::max)(right,point.first);
                top=(std::min)(top,point.second);bottom=(std::max)(bottom,point.second);
            }
        }
    }
    constexpr int margin=4;
    const int width=right-left+2*margin+2;
    const int height=bottom-top+2*margin+2;
    left-=margin;top-=margin;
    std::vector<int> levels(static_cast<size_t>(width)*height);
    std::vector<int> minimum(levels.size());
    const auto index=[&](int x,int y) { return static_cast<size_t>(x-left)+static_cast<size_t>(y-top)*width; };
    for (int y=top;y<top+height;++y) for (int x=left;x<left+width;++x) {
        const auto mark=fixed.find({x,y});
        if (mark!=fixed.end()) {levels[index(x,y)]=minimum[index(x,y)]=mark->second;continue;}
        const auto closest=nearest(x-.5,y-.5);
        const double z=3.+(closest.positive==highOnLeft ? 1. : -1.)*std::sqrt(closest.distance2);
        levels[index(x,y)]=std::clamp(static_cast<int>(std::floor(z+1e-8)),0,4);
    }
    // Two Manhattan distance sweeps extend the fixed heights as lower
    // bounds. Regularize the proposed surface against those bounds so
    // either side of a close pass can still use native RampBase patterns.
    const auto propagate = [&](std::vector<int>& values,bool maximum) {
        const auto merge=[&](int a,int b) { return maximum ? (std::max)(a,b-1) : (std::min)(a,b+1); };
        for (int y=0;y<height;++y) for (int x=0;x<width;++x) {
            const auto at=static_cast<size_t>(x)+static_cast<size_t>(y)*width;
            if (x) values[at]=merge(values[at],values[at-1]);
            if (y) values[at]=merge(values[at],values[at-width]);
        }
        for (int y=height-1;y>=0;--y) for (int x=width-1;x>=0;--x) {
            const auto at=static_cast<size_t>(x)+static_cast<size_t>(y)*width;
            if (x+1<width) values[at]=merge(values[at],values[at+1]);
            if (y+1<height) values[at]=merge(values[at],values[at+width]);
        }
    };
    propagate(minimum,true);
    for (size_t i=0;i<levels.size();++i) levels[i]=(std::max)(levels[i],minimum[i]);
    propagate(levels,false);
    for (const auto& [at,z] : fixed) {
        if (levels[index(at.first,at.second)]!=z) return {};
    }
    for (int y=top;y+1<top+height;++y) for (int x=left;x+1<left+width;++x) {
        if (occupied.count({x,y})) continue;
        const auto closest=nearest(x,y);
        if (closest.distance2>margin*margin || (closest.segment==0 && closest.t<=0.)
            || (closest.segment+1==segments.size() && closest.t>=1.)) continue;
        int z[4];
        for (int k=0;k<4;++k) z[k]=levels[index(x+MapGenHills::X[k],y+MapGenHills::Y[k])];
        const int pattern=MapGenHills::Pattern(z);
        if (pattern<0) return {};
        const int ground=*(std::min_element)(std::begin(z),std::end(z));
        if (!pattern && (ground==0 || ground==4)) continue;
        ramp.tread.push_back({x,y,0,ground,pattern,13});
        floor.emplace_back(XY{x,y},Cell{0,0,ground,pattern});
    }
    std::sort(ramp.flanks.begin(),ramp.flanks.end(),[](const Placement& a,const Placement& b) {
        return std::tie(a.x,a.y,a.tile)<std::tie(b.x,b.y,b.tile);
    });
    Snapshot measured;
    measured.shapes=scene.shapes;
    measured.cells.Assign(std::move(floor));
    if (NativeRampPairs(measured,ramp.flanks,0).size()!=1) {
        DiagLog("RAMP-GUIDE grade did not join the two native wings points=%zu tread=%zu",
            guide.size(),ramp.tread.size());
        return {};
    }
    return ramp;
}

MapGenConnections::CornerRampParts MapGenConnections::NativeReturnRamp(const Snapshot& scene,
    int flankBase, int outward, int separation, int reach, int stagger, uint32_t seed, bool highInside)
{
    CornerRampParts ramp;
    if (flankBase<0 || outward<0 || outward>=4 || separation<5 || reach<3 || std::abs(stagger)>=reach)
        return ramp;
    const int inward=outward^2;
    const int ux=DX[inward],uy=DY[inward],vx=-uy,vy=ux;
    const int u0=(std::min)(ux,0)+(std::min)(uy,0),v0=(std::min)(vx,0)+(std::min)(vy,0);
    const auto world = [&](int u,int v) -> XY { return {ux*u+vx*v,uy*u+vy*v}; };
    constexpr int front[]{4,2,3,1}, back[]{8,7,10,5};
    struct Wing {
        int outsideSlot, insideSlot, base, step;
        XY outsideOffset;
        Frame center;
    };
    const auto read = [&](int slot) -> std::optional<Wing> {
        const auto mate=RampMate(slot);
        const int inner=mate.slot ? mate.slot : slot;
        const auto shape=scene.shapes.find(flankBase+inner-1);
        if (shape==scene.shapes.end()) return {};
        for (const auto& f : shape->second.frames) {
            if (f.z!=2 || f.ramp<1 || f.ramp>4) continue;
            int edge[2]{};
            for (int k=0;k<4;++k) {
                const int du=ux*MapGenHills::X[k]+uy*MapGenHills::Y[k]-u0;
                const int dv=vx*MapGenHills::X[k]+vy*MapGenHills::Y[k]-v0;
                if (du==1) edge[dv]=f.z+MapGenHills::Corners[f.ramp][k];
            }
            if (std::abs(edge[1]-edge[0])==1)
                return Wing{slot,inner,edge[0],edge[1]-edge[0],{mate.x,mate.y},f};
        }
        return {};
    };
    auto left=read(front[outward]), right=read(back[outward]);
    if (!left || !right || left->step==right->step) return {};
    if ((left->step>0)!=highInside) std::swap(left,right);

    std::set<XY> occupied;
    const auto addWing = [&](const Wing& wing,int station,int lane) {
        const auto [x,y]=world(station,lane);
        const int ax=x-wing.center.x,ay=y-wing.center.y;
        ramp.flanks.push_back({ax,ay,flankBase+wing.insideSlot-1});
        if (wing.insideSlot!=wing.outsideSlot)
            ramp.flanks.push_back({ax-wing.outsideOffset.first,ay-wing.outsideOffset.second,flankBase+wing.outsideSlot-1});
    };
    addWing(*left,0,0);
    addWing(*right,stagger,separation);
    for (const auto& wing : ramp.flanks) {
        const auto art=scene.shapes.find(wing.tile);
        if (art==scene.shapes.end() || art->second.frames.empty()) return {};
        for (const auto& frame : art->second.frames)
            if (!occupied.emplace(wing.x+frame.x,wing.y+frame.y).second) return {};
    }

    const auto sideShift = [&](int u,int start,unsigned salt) {
        // The first shared edge is native art. Bend each arm only after
        // leaving it, and keep any one-row change to one level.
        const int first=start+2+static_cast<int>(salt%3);
        return u>=first && u<=first+2+static_cast<int>((salt>>4)%3) ? ((salt&4u)!=0 ? 1 : -1) : 0;
    };
    const int cap=(std::max)(0,stagger)+reach;
    const auto surface = [&](int u,int v) {
        const int a=left->base+left->step*(v-sideShift(u,0,seed));
        const int b=right->base+right->step*(v-separation-sideShift(u,stagger,seed>>8));
        const int tipOffset=(seed&1u)!=0 && v>separation/2 && v<separation ? 1 : 0;
        const int tip=2+cap+tipOffset-u;
        const int z=highInside ? (std::min)({a,b,tip}) : (std::max)({a,b,4-tip});
        return std::clamp(z,0,4);
    };
    for (int u=1+(std::min)(0,stagger); u<=cap+3; ++u) {
        for (int v=-4; v<=separation+4; ++v) {
            if (u < (v*2<=separation ? 1 : stagger+1)) continue;
            const auto at=world(u,v);
            if (occupied.count(at)) continue;
            int heights[4];
            for (int k=0;k<4;++k)
                heights[k]=surface(u+ux*MapGenHills::X[k]+uy*MapGenHills::Y[k]-u0,
                    v+vx*MapGenHills::X[k]+vy*MapGenHills::Y[k]-v0);
            const int pattern=MapGenHills::Pattern(heights);
            if (pattern<0) return {};
            const int level=*(std::min_element)(std::begin(heights),std::end(heights));
            if (pattern || (level>0 && level<4))
                ramp.tread.push_back({at.first,at.second,0,level,pattern,13});
        }
    }
    Snapshot measured;
    measured.shapes=scene.shapes;
    TerrainCells::Entries floor;
    for (const auto& wing : ramp.flanks)
        for (const auto& f : scene.shapes.at(wing.tile).frames)
            floor.emplace_back(XY{wing.x+f.x,wing.y+f.y},Cell{wing.tile,f.sub,f.z,f.ramp});
    for (const auto& f : ramp.tread)
        floor.emplace_back(XY{f.x,f.y},Cell{0,0,f.z,f.ramp});
    measured.cells.Assign(std::move(floor));
    std::sort(ramp.flanks.begin(),ramp.flanks.end(),[](const Placement& a,const Placement& b) {
        return std::tie(a.x,a.y,a.tile)<std::tie(b.x,b.y,b.tile);
    });
    // A coherent height field still needs to make the crossing at the
    // native +2 frames. Unusable wing/grade joins never enter either fitter.
    if (NativeRampPairs(measured,ramp.flanks,0).size()!=1) return {};
    return ramp;
}

MapGenConnections::CornerRampParts MapGenConnections::NativeCornerRamp(int flankBase, CliffTurn turn,
    XY elbow, int width, int depth)
{
    const int x = elbow.first, y = elbow.second;
    CornerRampParts ramp;
    int dx, dy, diagonal;
    switch (turn) {
    case CliffTurn::SouthWest:
        dx = -1; dy = 1; diagonal = 8;
        ramp.flanks = {{x-3,y-depth,flankBase+7},{x+width-2,y,flankBase+1}};
        break;
    case CliffTurn::NorthWest:
        dx = -1; dy = -1; diagonal = 5;
        ramp.flanks = {{x+width-2,y-3,flankBase+5},{x+width-1,y-1,flankBase+6},
            {x-3,y+depth-2,flankBase+8},{x-1,y+depth-1,flankBase+9}};
        break;
    case CliffTurn::NorthEast:
        dx = 1; dy = -1; diagonal = 6;
        ramp.flanks = {{x,y+depth-2,flankBase+2},{x-width,y-3,flankBase+4}};
        break;
    default: return {};
    }
    // Each elevation has a diagonal cell flanked by two perpendicular
    // treads. The treads widen toward the lower landing.
    for (int drop = 0; drop < 4; ++drop) {
        const int cx = x+dx*drop, cy = y+dy*drop, level = 3-drop;
        ramp.tread.push_back({cx,cy,0,level,diagonal,13});
        for (int lane = 1; lane <= depth+drop-3; ++lane)
            ramp.tread.push_back({cx,cy-dy*lane,0,level,dx < 0 ? 1 : 3,13});
        for (int lane = 1; lane <= width+drop-3; ++lane)
            ramp.tread.push_back({cx-dx*lane,cy,0,level,dy < 0 ? 2 : 4,13});
    }
    return ramp;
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

bool MapGenConnections::RefitConstructionShore(Snapshot& scene, Audit& audit, unsigned seed)
{
    struct BankWork { std::set<XY> contacts, apron; };
    std::map<int,BankWork> work;
    for (const auto& issue : audit.issues) {
        if (!issue.hard) continue;
        const XY at{issue.x,issue.y};
        const auto center = scene.cells.find(at);
        if (center == scene.cells.end()) continue;
        if (issue.code == "ramp_shore_clearance" || issue.code == "cliff_shore_clearance") {
            work[center->second.level].contacts.insert(at);
        } else if (issue.code == "road_shore_reservation") {
            // Only the native shore touching the built road needs to move.
            // The extra dry shoulder is exactly the apron checked by the
            // same road/shore rule on exported terrain.
            for (int y = -1; y <= 1; ++y) for (int x = -1; x <= 1; ++x) {
                const XY xy{at.first+x,at.second+y};
                const auto neighbor = scene.cells.find(xy);
                if (neighbor == scene.cells.end() || !RoadNeedsShoreSetback(center->second.level,neighbor->second.level,true)) continue;
                const auto shape = scene.shapes.find(neighbor->second.tile);
                if (shape == scene.shapes.end() || shape->second.kind != Kind::Shore) continue;
                auto& plane = work[neighbor->second.level];
                plane.contacts.insert(at);
                plane.apron.insert(xy);
            }
        }
    }
    if (work.empty()) return false;
    auto fitted = scene;
    bool repairedBank = false;
    for (const auto& [datum,bank] : work) {
        std::set<XY> fringe;
        LandAccessWindow window{bank.contacts.begin()->first,bank.contacts.begin()->second,
            bank.contacts.begin()->first,bank.contacts.begin()->second};
        for (const auto& [x,y] : bank.contacts) {
            window.left = (std::min)(window.left,x);
            window.top = (std::min)(window.top,y);
            window.right = (std::max)(window.right,x);
            window.bottom = (std::max)(window.bottom,y);
            for (int dy = -5; dy <= 5; ++dy) for (int dx = -5; dx <= 5; ++dx) fringe.emplace(x+dx,y+dy);
        }
        constexpr int Context = 10;
        const auto before = Crop(fitted,window.left-Context,window.top-Context,window.right+Context,window.bottom+Context);
        auto local = before;
        for (auto& [at,c] : local.cells) if (!fringe.count(at) || local.roadShapes.count(c.tile)
            || c.overlay >= 0 || c.waterfallPlane) c.locked = true;
        const auto initial = Check(local);
        ShoreJoinOptions join;
        join.mode = ShoreJoinMode::Local;
        join.mapCells = &fitted.cells;
        join.repairContacts = &bank.contacts;
        join.requiredApron = &bank.apron;
        join.initialAudit = &initial;
        Audit repaired;
        join.finalAudit = &repaired;
        if (!JoinCoast(before,local,datum,seed,fringe,join) || !PreservesHardConstraints(before,local,initial,repaired)) continue;
        repairedBank = true;
        for (auto& [at,c] : local.cells) if (fringe.count(at)) {
            c.locked = fitted.cells.at(at).locked;
            fitted.cells.at(at) = c;
        }
    }
    // Failed local joins leave the draft identical. They cannot reduce
    // the number of hard errors in a new full-map audit.
    if (!repairedBank) return false;
    auto proof = Check(fitted);
    if (proof.HardErrors() >= audit.HardErrors() || !PreservesHardConstraints(scene,fitted,audit,proof)) return false;
    scene = std::move(fitted);
    audit = std::move(proof);
    return true;
}

namespace
{
    struct IslandRampMouth {
        int slope, station, firstLane, lastLane, treadLanes;

        XY At(int lane) const { return slope%2 ? XY{station,lane} : XY{lane,station}; }
    };

    bool KeepsDryCliffShoreApron(const Snapshot& scene, int tile, XY origin, int datum)
    {
        bool clear = true;
        ForEachDryCliffApronCell(scene.shapes.at(tile),{origin.first,origin.second,tile,datum,true},
            [&](XY at,int level) {
                if (!clear) return;
                const auto cell = scene.cells.find(at);
                if (cell == scene.cells.end() || cell->second.level != level) return;
                const auto art = scene.shapes.find(cell->second.tile);
                if (art == scene.shapes.end() || art->second.kind != Kind::Shore) return;
                clear = std::none_of(art->second.frames.begin(),art->second.frames.end(),[&](const Frame& f) {
                    return f.sub == cell->second.sub && f.terrain == 14;
                });
            });
        return clear;
    }

    bool IsIndependentIslandTread(const Snapshot& scene, const Cell& cell, int treadTile, int slope)
    {
        if (scene.shapes.count(cell.tile)) return false;
        if (cell.tile == treadTile+slope-1 || scene.roadShapes.count(cell.tile)) return true;
        // Smoothing and trails can replace the original slope artwork.
        if (!scene.surfaceRamps) return false;
        return scene.surfaceRamps->Read(cell.tile,cell.sub) == slope;
    }

    template<class OnIsland>
    std::vector<IslandRampMouth> IslandRampMouths(const Snapshot& scene, int treadTile, OnIsland onIsland,
        const std::function<bool(XY)>& onCrest = {})
    {
        // Keep the walkable lanes of the sparse flanks to identify the
        // opening, but only the independent treads between them add width.
        std::map<std::pair<int,int>,std::vector<std::pair<int,bool>>> toeRows;
        for (const auto& entry : scene.cells) {
            const auto& cell = entry.second;
            if (cell.level != scene.baseLevel || cell.ramp < 1 || cell.ramp > 4) continue;
            bool tread = IsIndependentIslandTread(scene,cell,treadTile,cell.ramp);
            if (!tread) {
                const auto shape = scene.shapes.find(cell.tile);
                if (shape == scene.shapes.end() || shape->second.kind != Kind::Ramp) continue;
            }
            const auto at = entry.first;
            const bool alongX = cell.ramp%2 != 0;
            const int climb = cell.ramp <= 2 ? 1 : -1;
            const auto step = [&](int rise) {
                return XY{at.first+(alongX ? climb*rise : 0),at.second+(alongX ? 0 : climb*rise)};
            };
            // Split flanks also contain a few single-cell slope corners.
            // Count only treads that climb all four levels in one lane.
            bool fullLane = true;
            for (int rise=1; rise<4; ++rise) {
                const auto next = scene.cells.find(step(rise));
                if (next == scene.cells.end() || next->second.ramp != cell.ramp
                    || next->second.level != scene.baseLevel+rise) { fullLane = false; break; }
                tread &= IsIndependentIslandTread(scene,next->second,treadTile,cell.ramp);
            }
            if (!fullLane) continue;
            // A new low toe can extend past the old source land. Its
            // upper landing still associates the tread with that island.
            const auto landing = step(4);
            if ((!onIsland(at) && !onIsland(landing)) || (onCrest && !onCrest(landing))) continue;
            toeRows[{cell.ramp,alongX ? at.first : at.second}].emplace_back(alongX ? at.second : at.first,tread);
        }
        std::vector<IslandRampMouth> mouths;
        // Distinct treads on a long wall may reach the same elevation row.
        for (auto& row : toeRows) {
            auto& lanes = row.second;
            std::sort(lanes.begin(),lanes.end());
            for (auto first = lanes.begin(), last = first; first != lanes.end(); first = ++last) {
                int width = first->second;
                while (last+1 != lanes.end() && (last+1)->first == last->first+1) width += (++last)->second;
                if (first != last) mouths.push_back({row.first.first,row.first.second,first->first,last->first,width});
            }
        }
        return mouths;
    }

}

std::set<XY> RandomMapGenerator::PrimaryIslandCornerRelief(const Snapshot& scene,
    const PrimaryIslandDraft& draft) const
{
    // Find the four native diagonal grades, then trace their ordinary
    // treads on both sides. The diagonal moves by one cell on every row,
    // so the extra treads near the toe are shorter than the through lanes.
    const auto isTread = [&](XY at,int slope,int rise) {
        const auto cell = scene.cells.find(at);
        return cell != scene.cells.end() && cell->second.level == scene.baseLevel+rise
            && cell->second.tile == rampBaseIndex_+slope-1 && cell->second.ramp == slope;
    };
    std::set<XY> flexible;
    int spareWidth = -1;
    for (const auto& entry : draft.edits) {
        const auto toe = entry.first;
        const auto& cell = scene.cells.at(toe);
        const int diagonal = cell.ramp;
        if ((diagonal != 5 && diagonal != 6 && diagonal != 8) || !isTread(toe,diagonal,0)) continue;
        const int climbX = diagonal == 6 ? -1 : 1;
        const int climbY = diagonal == 8 ? -1 : 1;
        std::array<XY,4> spine;
        for (int rise = 0; rise < 4; ++rise)
            spine[rise] = {toe.first+rise*climbX,toe.second+rise*climbY};
        if (!std::all_of(spine.begin(),spine.end(),[&](const XY& at) {
            return isTread(at,diagonal,std::abs(at.first-toe.first));
        })) continue;
        if (spareWidth < 0) {
            const auto exits = MeasurePrimaryIslandRamps(scene,draft.island);
            spareWidth = (std::max)(0,exits.treadLanes-(3*exits.count+1)/2);
        }

        for (const bool alongX : {true,false}) {
            const int slope = alongX ? (climbX > 0 ? 1 : 3) : (climbY > 0 ? 2 : 4);
            const int side = alongX ? climbY : climbX;
            const int firstLane = (alongX ? spine.back().second : spine.back().first)+side;
            const auto surfaceAt = [&](int rise,int lane) {
                return alongX ? XY{spine[rise].first,lane} : XY{lane,spine[rise].second};
            };
            int width = 0;
            for (;; ++width) {
                bool continuous = true;
                for (int rise = 0; rise < 4; ++rise)
                    continuous &= isTread(surfaceAt(rise,firstLane+side*width),slope,rise);
                if (!continuous) break;
            }
            if (!width) continue;
            bool shoulderLane = true;
            for (int rise = 0; rise < 4; ++rise) {
                const auto cell = scene.cells.find(surfaceAt(rise,firstLane+side*width));
                if (cell == scene.cells.end() || cell->second.ramp != slope
                    || cell->second.level != scene.baseLevel+rise) {
                    shoulderLane = false;
                    break;
                }
                const auto art = scene.shapes.find(cell->second.tile);
                shoulderLane &= art != scene.shapes.end() && art->second.kind == Kind::Ramp;
            }
            // Keep two continuous travel lanes beside the native flank.
            // A walkable flank can supply one of those lanes, but only the
            // independent treads count toward the island's average width.
            const int released = (std::min)(spareWidth,(std::max)(0,width-(shoulderLane ? 1 : 2)));
            spareWidth -= released;
            const int firstFixed = firstLane+side*released, lastFixed = firstLane+side*(width-1);
            const int lo = (std::min)(firstFixed,lastFixed), hi = (std::max)(firstFixed,lastFixed);
            for (int rise = 0; rise < 4; ++rise) {
                const int edge = alongX ? spine[rise].second : spine[rise].first;
                for (int lane = edge+side; isTread(surfaceAt(rise,lane),slope,rise); lane += side) {
                    if (lane < lo || lane > hi) flexible.insert(surfaceAt(rise,lane));
                }
            }
        }
    }
    if (!flexible.empty()) {
        auto reshaped = scene;
        for (const auto at : flexible) reshaped.cells.at(at).ramp = 0;
        const auto exits = MeasurePrimaryIslandRamps(reshaped,draft.island);
        if (!exits.MeetsWidth() || !exits.MeetsDistribution()) {
            // Treads at the bend can also be part of another through lane.
            // Prove the whole island before leaving them to ordinary relief.
            // Keep short shoulders available on either side of those lanes.
            const auto mouths = IslandRampMouths(scene,rampBaseIndex_,[&](XY at) {
                return SourceIslandAt(at,2) == draft.island;
            });
            for (const auto& mouth : mouths) for (int lane = mouth.firstLane; lane <= mouth.lastLane; ++lane) {
                const auto toe = mouth.At(lane);
                const int step = mouth.slope <= 2 ? 1 : -1;
                for (int rise = 0; rise < 4; ++rise)
                    flexible.erase({toe.first+(mouth.slope%2 ? step*rise : 0),
                                    toe.second+(mouth.slope%2 ? 0 : step*rise)});
            }
        }
    }
    return flexible;
}

RandomMapGenerator::PrimaryIslandRampLayout RandomMapGenerator::MeasurePrimaryIslandRamps(
    const Snapshot& scene, int island, bool committedCrest, const std::vector<XY>* proposedStarts,
    std::set<XY>* retainedCrestRoutes) const
{
    std::unique_ptr<BridgeBankAreas> crest;
    std::set<int> components;
    std::vector<XY> crestStarts;
    if (committedCrest) {
        // Regional relief can add separate terraces at the same datum.
        // Their ramps are irrelevant unless the landing reaches this
        // starting crest without first descending to the lower island.
        crest = std::make_unique<BridgeBankAreas>(scene,[&](XY at) {
            return scene.cells.at(at).level >= scene.baseLevel+4 && SourceIslandAt(at,0) == island;
        });
        const auto addStart = [&](XY at) {
            const int part = crest->Component(at);
            if (part < 0) return;
            components.insert(part);
            if (retainedCrestRoutes) crestStarts.push_back(at);
        };
        if (proposedStarts)
            for (const auto at : *proposedStarts) addStart(at);
        else
            for (const auto& start : startingPoints_) addStart({start.coords.X, start.coords.Y});
    }
    const auto onCrest = [&](XY at) { return !crest || components.count(crest->Component(at)) != 0; };
    const auto mouths = IslandRampMouths(scene,rampBaseIndex_,[&](XY at) {
        // Local native prototypes have no source-island labels.
        return !island || SourceIslandAt(at,2) == island;
    },onCrest);
    if (crest && retainedCrestRoutes) {
        // Keep the proven mouths at their native grade, along with one
        // route from each upper lane to the starts on that same crest.
        // Ordinary wheel paths can use lower hills, but these cannot.
        std::vector<XY> landings;
        for (const auto& mouth : mouths) for (int lane = mouth.firstLane; lane <= mouth.lastLane; ++lane) {
            const auto toe = mouth.At(lane);
            const int climb = mouth.slope <= 2 ? 1 : -1;
            for (int rise = 0; rise <= 4; ++rise) {
                const XY at{toe.first + (mouth.slope % 2 ? climb * rise : 0),
                            toe.second + (mouth.slope % 2 ? 0 : climb * rise)};
                retainedCrestRoutes->insert(at);
                if (rise == 4) landings.push_back(at);
            }
        }
        crest->ReserveRoutes(scene, crestStarts, landings, *retainedCrestRoutes);
    }
    PrimaryIslandRampLayout layout;
    std::vector<int> widths;
    std::vector<XY> positions;
    widths.reserve(mouths.size());
    positions.reserve(mouths.size());
    for (const auto& mouth : mouths) {
        layout.directions |= 1u << (mouth.slope-1);
        widths.push_back(mouth.treadLanes);
        const int lane = (mouth.firstLane+mouth.lastLane)/2;
        positions.push_back(mouth.At(lane));
    }
    for (size_t i = 0; i < mouths.size(); ++i) {
        const auto& mouth = mouths[i];
        if (mouth.slope%2 == 0) continue;
        // The two treads of a native corner share one diagonal toe.
        // Count one outlet with its narrower approach and both directions.
        for (const int lane : {mouth.firstLane-1,mouth.lastLane+1}) {
            const auto toe = scene.cells.find({mouth.station,lane});
            if (toe == scene.cells.end() || toe->second.level != scene.baseLevel) continue;
            const int slope = toe->second.ramp;
            if ((slope != 5 && slope != 6 && slope != 8) || !IsIndependentIslandTread(scene,toe->second,rampBaseIndex_,slope)
                || mouth.slope != (slope == 6 ? 3 : 1)) continue;
            const int secondLane = mouth.station+(slope == 6 ? -1 : 1);
            const auto mate = std::find_if(mouths.begin(),mouths.end(),[&](const IslandRampMouth& other) {
                return other.slope == (slope == 8 ? 4 : 2) && other.station == lane
                    && secondLane >= other.firstLane && secondLane <= other.lastLane;
            });
            if (mate == mouths.end()) continue;
            const size_t other = static_cast<size_t>(mate-mouths.begin());
            if (widths[other] < 0) continue;
            widths[i] = (std::min)(widths[i],widths[other]);
            widths[other] = -1;
            positions[i] = {mouth.station,lane};
            if (retainedCrestRoutes) retainedCrestRoutes->insert(positions[i]);
            break;
        }
    }
    for (const int width : widths) if (width >= 0) {
        ++layout.count;
        layout.treadLanes += width;
    }
    if (layout.count < 2) return layout;

    int64_t sumX = 0, sumY = 0, cells = 0;
    for (const auto& entry : scene.cells) {
        const auto& cell = entry.second;
        if (cell.level != scene.baseLevel+4 || cell.ramp || (island && SourceIslandAt(entry.first,0) != island)
            || !IsBuildableStartingSurface(scene,cell) || !onCrest(entry.first)) continue;
        sumX += entry.first.first;
        sumY += entry.first.second;
        ++cells;
    }
    if (!cells) return layout;
    // Use the same 2:1 projection as the rendered map. Two outlets must
    // be at least a quarter-turn apart around the actual buildable crest.
    const auto bearing = [&](XY at) {
        const int64_t x = at.first*cells-sumX, y = at.second*cells-sumY;
        return std::make_pair(2*(x-y),x+y);
    };
    for (size_t i = 0; i < widths.size(); ++i) {
        if (widths[i] < 0) continue;
        const auto a = bearing(positions[i]);
        if (a.first == 0 && a.second == 0) continue;
        for (size_t j = i+1; j < widths.size(); ++j) {
            if (widths[j] < 0) continue;
            const auto b = bearing(positions[j]);
            if ((b.first || b.second) && a.first*b.first+a.second*b.second <= 0) {
                layout.spread = true;
                return layout;
            }
        }
    }
    return layout;
}

Snapshot RandomMapGenerator::StagePrimaryIslandContour(const Snapshot& ground, const std::vector<uint8_t>& crest,
    const std::vector<PrimaryIslandRampSite>& ramps, int island, bool wet,
    const std::vector<IslandRampCoast>& rampCoasts, std::set<XY>& fittedApron, int cornerChoice,
    std::set<std::pair<XY,int>>* blockedWetMouths) const
{
    if (ramps.size() < 2) return {};
    const int side = size_.workSide;
    const auto index = [side](XY at) { return at.first+side*at.second; };
    const auto inside = [side](XY at) {
        return at.first >= 0 && at.second >= 0 && at.first < side && at.second < side;
    };
    const auto raised = [&](XY at) { return inside(at) && crest[index(at)]; };

    // Use the same perimeter that was measured while the crest was
    // still editable. An arc between ramps follows that rim.
    struct Edge { XY land; int outward; };
    std::set<XY> raisedCells;
    std::vector<uint8_t> available(crest.size());
    for (const auto& entry : ground.cells) {
        const auto at = entry.first;
        const auto& c = entry.second;
        if (!c.locked && !c.ramp && c.overlay < 0 && !c.waterfallPlane && c.level == ground.baseLevel) {
            const auto pos = index(at);
            const bool groundRoom = c.tile == 0 || c.tile == 0xffff || c.tile == greenTileIndex_;
            // A native corner may need a low frame just outside the old
            // coast. Keep those few sea cells available to the wet rim,
            // while still preserving protected channels and other islands.
            const bool wetRoom = wet && c.tile == WaterFillTile() && SourceIslandAt(at,2) == island
                && (islandSeaLanes_.empty() || !islandSeaLanes_[pos])
                && (riverChannelMask_.empty() || !riverChannelMask_[pos])
                && !IsReservedWaterfallApron(at.first,at.second);
            available[pos] = (groundRoom && SourceIslandAt(at,wet ? 1 : 0) == island) || wetRoom;
        }
        if (raised(at)) raisedCells.insert(at);
    }
    const auto ring = MapGenContours::OutsideRim(raisedCells);
    if (ring.empty()) return {};
    std::vector<Edge> outline;
    std::map<std::pair<XY,int>,size_t> stations;
    for (size_t i = 0; i < ring.size(); ++i) {
        const auto p = ring[i], q = ring[(i+1)%ring.size()];
        const int d = MapGenContours::RimOutward(p,q);
        const XY land = MapGenContours::RimLandCell(p,d);
        stations.emplace(std::make_pair(land,d),outline.size());
        outline.push_back({land,d});
    }

    struct Gate { size_t station; MicroCliffEnd in,out; std::vector<MicroCliffEnd> wall; };
    std::vector<Gate> gates;
    std::map<XY,Cell> images;
    std::set<XY> sealedApron, crestSupport;
    const auto free = [&](XY p) { return inside(p) && available[index(p)] && !images.count(p); };
    const auto stamp = [&](int tile, XY origin, const Frame& f) {
        images.emplace(XY{origin.first+f.x,origin.second+f.y},Cell{tile,f.sub,ground.baseLevel+f.z,f.ramp});
    };
    std::vector<int> slots;
    for (const auto& entry : ground.shapes) {
        const auto& shape = entry.second;
        if (shape.kind == Kind::Cliff && shape.slot >= 1 && shape.slot <= 40 && shape.ports.size() == 2)
            slots.push_back(entry.first);
    }
    const auto links = [&](int tile) { return MicroCliffLinks(ground.shapes.at(tile).slot); };
    const auto frames = [&](int tile) -> const std::vector<Frame>& { return ground.shapes.at(tile).frames; };
    const DryCliffPalette palette(slots,links);
    const auto distance = [](XY a,XY b) { return std::abs(a.first-b.first)+std::abs(a.second-b.second); };
    XY cornerCrest{};
    int replacedRamp = -1;
    const bool variedDryGates = !wet;
    if (cornerChoice && !wet) {
        // A convex turn with dry land on both faces can use the same
        // diagonal tread and native shoulders as a mainland cliff.
        struct CornerSite { size_t station; int score, replaced; };
        std::vector<CornerSite> corners;
        for (size_t i = 0; i < outline.size(); ++i) {
            const auto& edge = outline[i];
            const auto& next = outline[(i+1)%outline.size()];
            if (edge.land != next.land || next.outward != (edge.outward+1)%4 || edge.outward == 1) continue;
            int closest = -1, gap = 16, nearby = 0;
            for (size_t j = 0; j < ramps.size(); ++j) {
                const int steps = distance(edge.land,ramps[j].crest);
                nearby += steps < 13;
                if (steps >= gap) continue;
                gap = steps;
                closest = static_cast<int>(j);
            }
            if (nearby > 1) continue;
            const int jitter = static_cast<int>(CoordHash(edge.land.first,edge.land.second,config_.mapRngSeed)%8);
            corners.push_back({i,2*std::abs(gap-5)+jitter,closest});
        }
        std::stable_sort(corners.begin(),corners.end(),[](const CornerSite& a,const CornerSite& b) { return a.score < b.score; });
        for (const auto& site : corners) {
            const auto& edge = outline[site.station];
            const auto& next = outline[(site.station+1)%outline.size()];
            const auto turn = edge.outward == 2 ? CliffTurn::SouthWest
                : edge.outward == 3 ? CliffTurn::NorthWest : CliffTurn::NorthEast;
            const XY elbow{edge.land.first+DX[edge.outward]+DX[next.outward],
                edge.land.second+DY[edge.outward]+DY[next.outward]};
            const auto kit = NativeCornerRamp(slopeSetPiecesIndex_,turn,elbow,5,6);
            if (kit.flanks.empty() || std::any_of(kit.flanks.begin(),kit.flanks.end(),[&](const Placement& p) {
                const auto shape = ground.shapes.find(p.tile);
                return shape == ground.shapes.end() || shape->second.frames.empty();
            })) continue;
            std::set<XY> footprint;
            const auto reserves = [&](XY p) { return free(p) && footprint.insert(p).second; };
            Gate gate{site.station,{-1,-1,-1,0},{-1,-1,-1,0}};
            bool fits = true;
            for (const auto& p : kit.flanks) {
                for (const auto& f : frames(p.tile)) fits &= reserves({p.x+f.x,p.y+f.y});
                for (const auto& port : ground.shapes.at(p.tile).ports) {
                    auto& end = port.dir == (next.outward+1)%4 ? gate.out : gate.in;
                    end = {p.x+port.x,p.y+port.y,port.dir,port.side};
                }
            }
            for (const auto& f : kit.tread) fits &= reserves({f.x,f.y});
            if (!fits || gate.in.dir != (edge.outward+3)%4 || gate.out.dir < 0) continue;
            if (--cornerChoice != 0) continue;
            for (const auto& p : kit.flanks) for (const auto& f : frames(p.tile)) stamp(p.tile,{p.x,p.y},f);
            for (const auto& f : kit.tread) stamp(rampBaseIndex_+f.ramp-1,{0,0},f);
            gate.wall = {gate.in,{elbow.first,elbow.second,edge.outward,0},gate.out};
            gates.push_back(std::move(gate));
            cornerCrest = edge.land;
            replacedRamp = site.replaced;
            break;
        }
    }
    const auto two = CoastalRampArts(ground,slopeSetPiecesIndex_,rampBaseIndex_,2);
    const auto three = CoastalRampArts(ground,slopeSetPiecesIndex_,rampBaseIndex_,3);
    std::array<std::vector<Art>,4> offsets;
    std::array<std::vector<Art>,2> shaped;
    if (variedDryGates) {
        for (int width : {2,3}) for (int stagger : {-1,1})
            offsets[2*(width-2)+(stagger>0)] = CoastalRampArts(ground,slopeSetPiecesIndex_,rampBaseIndex_,width,stagger);
        for (int offset : {-1,1})
            shaped[offset>0] = CoastalRampArts(ground,slopeSetPiecesIndex_,rampBaseIndex_,3,0,offset);
    }
    for (size_t i = 0; i < ramps.size(); ++i) {
        if (static_cast<int>(i) == replacedRamp) continue;
        const auto& ramp = ramps[i];
        const auto rejectGate = [&](const char* reason) {
            DiagLog("PRIMARY-ISLAND-CONTOUR id=%d gate=%d,%d side=%d reason=%s",
                island,ramp.crest.first,ramp.crest.second,ramp.direction,reason);
        };
        const auto station = stations.find({ramp.crest,ramp.direction});
        if (station == stations.end()) continue;
        const int slope = (ramp.direction+1)%4+1;
        const bool alongX = slope%2 != 0;
        const auto originFor = [&](int width) {
            const int axis = (alongX ? ramp.crest.first : ramp.crest.second)+(slope > 2 ? 1 : -4);
            const int lane = (alongX ? ramp.crest.second : ramp.crest.first)-(width == 2 ? 3 : 4);
            return alongX ? XY{axis,lane} : XY{lane,axis};
        };
        const auto fitLakeCoast = [&] {
            const auto hash = CoordHash(ramp.crest.first,ramp.crest.second,config_.mapRngSeed);
            bool fitsUnoccupiedGround = false;
            constexpr XY shifts[] = {{0,0},{2,0},{0,2},{0,-2},{4,0},{-2,0},{2,3},{2,-3},{6,0}};
            for (const int width : {ramp.width,5,ramp.width == 2 ? 3 : 2,1,0})
                for (const auto shift : shifts) for (size_t i = 0; i < rampCoasts.size(); ++i) {
                const auto& cap = rampCoasts[(i+hash)%rampCoasts.size()];
                if (cap.slope != slope || cap.treadLanes != width) continue;
                const int side = (ramp.direction+1)%4;
                const XY origin{ramp.crest.first-cap.crest.first-DX[ramp.direction]*shift.first+DX[side]*shift.second,
                    ramp.crest.second-cap.crest.second-DY[ramp.direction]*shift.first+DY[side]*shift.second};
                const auto fits = [&](const TerrainCells::Entry& entry) {
                    const XY at{origin.first+entry.first.first,origin.second+entry.first.second};
                    if (!inside(at)) return false;
                    if (available[index(at)]) return true;
                    const auto cell = ground.cells.find(at);
                    const int owner = SourceIslandAt(at,0);
                    // The tested beach may extend past the old coastline.
                    // Only its low frames can use free sea beyond the rim.
                    return entry.second.level == 0 && !entry.second.ramp && (!owner || owner == island)
                        && cell != ground.cells.end() && !cell->second.locked && !cell->second.waterfallPlane
                        && cell->second.overlay < 0 && cell->second.tile == WaterFillTile()
                        && cell->second.level == ground.baseLevel
                        && (islandSeaLanes_.empty() || !islandSeaLanes_[index(at)])
                        && (riverChannelMask_.empty() || !riverChannelMask_[index(at)])
                        && !IsReservedWaterfallApron(at.first,at.second);
                };
                if (!std::all_of(cap.cells.begin(),cap.cells.end(),fits)) continue;
                fitsUnoccupiedGround = true;
                if (std::any_of(cap.cells.begin(),cap.cells.end(),[&](const auto& entry) {
                    return images.count({origin.first+entry.first.first,origin.second+entry.first.second}) != 0;
                })) continue;
                Gate gate{station->second,{},{}};
                for (const auto& port : cap.wall)
                    gate.wall.push_back({origin.first+port.x,origin.second+port.y,port.dir,port.side});
                gate.in = gate.wall.front();
                gate.out = gate.wall.back();
                const auto hasContinuation = [&](MicroCliffEnd end) {
                    const XY neighbor{end.x+DX[end.dir],end.y+DY[end.dir]};
                    // The fit of the apron itself cannot guarantee its
                    // two exposed ports have room for even one cliff tile.
                    return std::any_of(slots.begin(),slots.end(),[&](int tile) {
                        for (const auto input : links(tile).ends) {
                            if (input.dir != (end.dir^2) || input.side != end.side) continue;
                            const auto& footprint = frames(tile);
                            if (std::all_of(footprint.begin(),footprint.end(),[&](const Frame& frame) {
                                const XY at{neighbor.first-input.x+frame.x,neighbor.second-input.y+frame.y};
                                if (!free(at)) return false;
                                const XY local{at.first-origin.first,at.second-origin.second};
                                const auto occupied = std::lower_bound(cap.cells.begin(),cap.cells.end(),local,
                                    [](const TerrainCells::Entry& entry,XY xy) { return entry.first < xy; });
                                return occupied == cap.cells.end() || occupied->first != local
                                    || (occupied->second.level == 4 && !ground.shapes.count(occupied->second.tile));
                            })) return true;
                        }
                        return false;
                    });
                };
                if (!hasContinuation(gate.in) || !hasContinuation(gate.out)) continue;
                for (const auto& entry : cap.cells) {
                    const XY at{origin.first+entry.first.first,origin.second+entry.first.second};
                    auto cell = entry.second;
                    if (!cell.ramp && !ground.shapes.count(cell.tile)) {
                        if (cell.level == 4) {
                            crestSupport.insert(at);
                            continue;
                        }
                        sealedApron.insert(at);
                    }
                    cell.level += ground.baseLevel;
                    images.emplace(at,cell);
                }
                gates.push_back(std::move(gate));
                DiagLog("PRIMARY-ISLAND-LAKE-RAMP id=%d slope=%d width=%d at=%d,%d",island,slope,width,origin.first,origin.second);
                return true;
            }
            // Gangways may collide with gates already in this draft.
            // Only rule out this mouth for later layouts if every native
            // apron conflicts with the underlying coast before those gates.
            if (!fitsUnoccupiedGround && blockedWetMouths)
                blockedWetMouths->emplace(ramp.crest,ramp.direction);
            return false;
        };
        if (wet) {
            if (!fitLakeCoast()) rejectGate("lake-apron");
            continue;
        }

        const auto origin = originFor(ramp.width);
        const auto fitsDryGate = [&](const std::vector<Art>& arts) -> const Art* {
            const auto kit = std::find_if(arts.begin(),arts.end(),[&](const Art& a) {
                return a.treadTile == rampBaseIndex_+slope-1;
            });
            if (kit == arts.end()) return nullptr;
            for (const auto& f : kit->shape.frames)
                if (!free({origin.first+f.x,origin.second+f.y})) return nullptr;
            // Test the true flat edges of each lane. Offset treads may
            // reach the same crest or toe at different stations.
            for (const auto& f : kit->tread) for (int step : {-1,1}) {
                const auto& heights = MapGenHills::Corners[f.ramp];
                const int a = step<0 ? 0 : alongX ? 1 : 3;
                const int b = step<0 ? (alongX ? 3 : 1) : 2;
                const int landing = (step>0)==(slope<=2) ? 4 : 0;
                if (f.z+heights[a]!=landing || f.z+heights[b]!=landing) continue;
                const XY at{origin.first+f.x+(alongX ? step : 0),origin.second+f.y+(alongX ? 0 : step)};
                if (!free(at)) return nullptr;
            }
            return &*kit;
        };
        const Art* kit = nullptr;
        const unsigned choose = CoordHash(ramp.crest.first,ramp.crest.second,config_.mapRngSeed);
        if (variedDryGates && (choose&1)) {
            const int first = 2*(ramp.width-2)+((choose>>1)&1);
            if (ramp.width == 3 && (choose&4)) kit = fitsDryGate(shaped[(choose>>1)&1]);
            if (!kit) kit = fitsDryGate(offsets[first]);
            if (!kit) kit = fitsDryGate(offsets[first^1]);
        }
        if (!kit) kit = fitsDryGate(ramp.width == 2 ? two : three);
        if (!kit) {
            rejectGate("footprint-or-landing");
            continue;
        }
        for (const auto& part : kit->parts) for (const auto& f : ground.shapes.at(part.tile).frames)
            stamp(part.tile,{origin.first+part.x,origin.second+part.y},f);
        for (const auto& f : kit->tread)
            stamp(kit->cornerTreadBase>=0 ? kit->cornerTreadBase+f.ramp-1 : kit->treadTile,origin,f);

        Gate gate{station->second,{},{}};
        for (const auto& port : kit->shape.ports) {
            const MicroCliffEnd end{origin.first+port.x,origin.second+port.y,port.dir,port.side};
            ((ramp.direction+1)%4 == port.dir ? gate.out : gate.in) = end;
        }
        gates.push_back(gate);
    }
    if (gates.size() < 2) return {};
    std::sort(gates.begin(),gates.end(),[](const Gate& a,const Gate& b) { return a.station < b.station; });

    const auto vertex = [](MicroCliffEnd end) -> std::pair<double,double> {
        return {end.x+0.5*DX[end.dir],end.y+0.5*DY[end.dir]};
    };
    std::vector<std::pair<double,double>> wall{vertex(gates.front().in)};
    std::vector<uint8_t> corridor(crest.size());
    std::vector<uint8_t> rimDistance(crest.size());
    std::vector<uint8_t> inner(crest.size());
    for (const auto& entry : ground.cells) {
        const auto at = entry.first;
        if (!raised(at)) continue;
        bool awayFromOutline = true;
        for (int y = -3; y <= 3 && awayFromOutline; ++y) for (int x = -3; x <= 3; ++x) {
            if (raised({at.first+x,at.second+y})) continue;
            awayFromOutline = false;
            break;
        }
        inner[index(at)] = awayFromOutline;
    }
    for (size_t i = 0; i < gates.size(); ++i) {
        const auto& from = gates[i];
        const auto& to = gates[(i+1)%gates.size()];
        if (!from.wall.empty())
            for (size_t n = 1; n+1 < from.wall.size(); ++n) wall.push_back(vertex(from.wall[n]));
        wall.push_back(vertex(from.out));
        const auto arcLength = (to.station+outline.size()-from.station)%outline.size();
        const auto mark = static_cast<uint8_t>(i+1);
        const auto openCorridor = [&](int room) {
            const auto openAround = [&](XY p,int radius) {
                for (int y = -radius; y <= radius; ++y) for (int x = -radius; x <= radius; ++x) {
                    const XY cell{p.first+x,p.second+y};
                    if (!inside(cell)) continue;
                    const auto at = index(cell);
                    const auto distance = static_cast<uint8_t>((std::max)(std::abs(x),std::abs(y)));
                    rimDistance[at] = corridor[at] == mark ? (std::min)(rimDistance[at],distance) : distance;
                    corridor[at] = mark;
                }
            };
            for (size_t n = 0; n <= arcLength; ++n) {
                const auto p = outline[(from.station+n)%outline.size()].land;
                openAround(p,room);
            }
            // A native lake entrance can turn back toward the cliff
            // before it leaves the apron, away from the height outline.
            if (!from.wall.empty()) openAround({from.out.x,from.out.y},5);
            if (!to.wall.empty()) openAround({to.in.x,to.in.y},5);
        };
        bool preserveCrest = true;
        const auto fits = [&](int tile,int x,int y) {
            const auto& footprint = frames(tile);
            const bool room = std::all_of(footprint.begin(),footprint.end(),[&](const Frame& f) {
                const XY p{x+f.x,y+f.y};
                return free(p) && corridor[index(p)] == mark
                    && (!preserveCrest || !inner[index(p)]);
            });
            return room && (wet || KeepsDryCliffShoreApron(ground,tile,{x,y},ground.baseLevel));
        };
        const auto store = [&](const std::vector<DryCliffStep>& path) {
            for (const auto& piece : path) {
                for (const auto& f : frames(piece.slot)) stamp(piece.slot,{piece.x,piece.y},f);
                auto end = links(piece.slot).ends[piece.in^1];
                end.x += piece.x;
                end.y += piece.y;
                wall.push_back(vertex(end));
            }
            return true;
        };
        const auto a = from.out;
        const MicroCliffEnd begin{a.x+DX[a.dir],a.y+DY[a.dir],a.dir^2,a.side};
        const auto close = [&](int room) {
            openCorridor(room);
            int budget = 512;
            const int limit = static_cast<int>(arcLength)+8;
            const auto guide = BuildDryCliffGuide(to.in,palette,limit,fits);
            // For equally short native continuations, follow the crest
            // already shaped between the two ramps. The corridor byte
            // identifies this arc's distances without clearing the grid.
            const auto nearRim = [&](MicroCliffEnd end) {
                const XY at{end.x,end.y};
                return inside(at) && corridor[index(at)] == mark ? rimDistance[index(at)] : room+1;
            };
            const bool reviewStyle = wet && arcLength >= 24;
            std::vector<DryCliffStep> path;
            const bool joined = reviewStyle
                ? FindDryCliffPath(begin,to.in,palette,limit,budget,frames,fits,
                    [&](const auto& draft) { path = draft; return true; },&guide,nearRim)
                : FindDryCliffPath(begin,to.in,palette,limit,budget,frames,fits,store,&guide,nearRim);
            if (joined && reviewStyle) {
                const auto runs = [&](const std::vector<DryCliffStep>& draft) {
                    std::vector<std::pair<double,double>> line{vertex(from.out)};
                    line.reserve(draft.size()+1);
                    for (const auto& piece : draft) {
                        auto end = links(piece.slot).ends[piece.in^1];
                        end.x += piece.x;
                        end.y += piece.y;
                        line.push_back(vertex(end));
                    }
                    double longest = 0, excess = 0;
                    MapGenPathStyle::ForEachDirectionRun(line,[&](size_t first,size_t end,double length) {
                        longest = (std::max)(longest,length);
                        excess += (std::max)(0,static_cast<int>(end-first)-MapGenPathStyle::NativeCliffDirectionLimit);
                    });
                    return std::pair{longest,excess};
                };
                const auto before = runs(path);
                if (before.first >= 18) {
                    // Keep the first legal path as a witness. Only a long
                    // straight reach gets a second fit against the same
                    // guide and available space before the coast is sealed.
                    int styleBudget = 384;
                    const int slack = std::clamp(static_cast<int>(arcLength/24), 3, 8);
                    FindDryCliffPath(begin,to.in,palette,limit,styleBudget,frames,fits,[&](const auto& draft) {
                        const auto after = runs(draft);
                        if (after.first < before.first && after.second <= before.second) path = draft;
                        return true;
                    },&guide,nearRim,slack);
                }
                return store(path);
            }
            if (!joined && (!from.wall.empty() || !to.wall.empty()))
                DiagLog("PRIMARY-ISLAND-ENTRANCE-JOIN id=%d at=%d,%d,%d,%d to=%d,%d,%d,%d room=%d reachable=%d budget=%d",
                    island,begin.x,begin.y,begin.dir,begin.side,to.in.x,to.in.y,to.in.dir,to.in.side,room,
                    static_cast<int>(guide.count(DryCliffPortKey(begin))),budget);
            return joined;
        };
        bool joined = close(3);
        if (!joined) {
            preserveCrest = wet;
            joined = close(5);
        }
        if (!joined && (wet || !from.wall.empty() || !to.wall.empty())) {
            // Shortcuts through the inside of a long rim can take away
            // much more usable ground than its wall footprint needs.
            // Relax that preference only at a stuck local join.
            preserveCrest = false;
            joined = close(8);
        }
        if (!joined) {
            DiagLog("PRIMARY-ISLAND-CONTOUR id=%d arc=%zu/%zu unjoined at=%d,%d to=%d,%d",
                island,i,gates.size(),begin.x,begin.y,to.in.x,to.in.y);
            return {};
        }
    }
    auto draft = ground;
    for (auto& entry : draft.cells) {
        const auto image = images.find(entry.first);
        if (image != images.end()) {
            entry.second = image->second;
            continue;
        }
        if (!crestSupport.count(entry.first) && !Inside(wall,entry.first.first,entry.first.second)) continue;
        if (!available[index(entry.first)]) {
            DiagLog("PRIMARY-ISLAND-CONTOUR id=%d interior=%d,%d blocked",island,entry.first.first,entry.first.second);
            return {};
        }
        entry.second = {0,0,ground.baseLevel+4};
    }
    // Dry contours are complete here. Wet contours still have a dry work
    // shelf beside the new shore images. Prove the complete wet candidate
    // in StagePrimaryIslandWetCoast after that shelf has been flooded.
    if (!wet) {
        const auto proof = Check(draft);
        if (!NativeCliffRampsSpaced(draft,proof,draft.baseLevel,MapGenControls::MinAdjacentCliffRampSpacing)
            || !PreservesHardConstraints(ground,draft,Check(ground),proof)) {
            const auto first = std::find_if(proof.issues.begin(),proof.issues.end(),[](const Issue& i) { return i.hard; });
            if (first != proof.issues.end())
                DiagLog("PRIMARY-ISLAND-CONTOUR id=%d code=%s at=%d,%d",island,first->code.c_str(),first->x,first->y);
            return {};
        }
    }
    DiagLog("PRIMARY-ISLAND-CONTOUR id=%d native=%zu outline=%zu ramps=%zu",island,images.size(),outline.size(),gates.size());
    if (cornerCrest != XY{}) DiagLog("PRIMARY-ISLAND-CORNER-RAMP id=%d crest=%d,%d",island,cornerCrest.first,cornerCrest.second);
    fittedApron = std::move(sealedApron);
    return draft;
}

int RandomMapGenerator::FitPrimaryIslandRamps(const MapGenConnections::Snapshot& lowIsland,
    MapGenConnections::Snapshot& draft, int island, int target, bool wetCoast, bool preferBacks) const
{
    using namespace MapGenConnections;
    if (rampBaseIndex_ < 0) return 0;
    const auto kits = LandRampArtsAtWater(draft,slopeSetPiecesIndex_,rampBaseIndex_,
        CoordHash(island, target, config_.mapRngSeed));
    std::vector<Art> backs;
    if (preferBacks) std::copy_if(kits.begin(),kits.end(),std::back_inserter(backs),
        [](const Art& kit) { return RampSide(kit) == 2; });
    int count = CountPrimaryIslandRamps(draft,island);
    for (; count < target; ++count) {
        const auto proof = Check(draft);
        // A wet rim is sealed after all its mouths are in place. The ramp
        // fitter can keep existing unsealed edges while it closes its cut.
        const bool pendingShore = wetCoast && proof.HardErrors();
        std::vector<Placement> walls;
        for (const auto& p : proof.pieces) {
            if (p.datum != draft.baseLevel || SourceIslandAt({p.x,p.y},0) != island
                || draft.shapes.at(p.tile).kind != Kind::Cliff) continue;
            walls.push_back(p);
        }
        if (!backs.empty() && AddCoastalRamp(lowIsland,draft,proof,walls,backs,draft.baseLevel,pendingShore)) continue;
        if (wetCoast && !preferBacks) {
            // Try each orientation from a seeded side. The low shore still
            // has to fit its real apron before either ramp can be accepted.
            const unsigned first = CoordHash(island,count,config_.mapRngSeed ^ 0x44B3u)%4;
            bool placed = false;
            for (unsigned n = 0; n < 4 && !placed; ++n) {
                const int slope = static_cast<int>((first+n)%4)+1;
                std::vector<Art> side;
                for (const auto& kit : kits)
                    if (std::any_of(kit.tread.begin(),kit.tread.end(),[&](const Frame& f) {
                        return f.ramp == slope;
                    })) side.push_back(kit);
                if (!side.empty()) placed = AddCoastalRamp(lowIsland,draft,proof,walls,side,draft.baseLevel,pendingShore);
            }
            if (placed) continue;
            break;
        }
        if (!AddCoastalRamp(lowIsland,draft,proof,walls,kits,draft.baseLevel,pendingShore)) break;
    }
    // An organic contour often has no run that can be replaced by a kit
    // without touching a neighboring piece. Survey crest and landing rows
    // first, then reuse the bounded native descent fitter for those exits.
    if (count >= target) return count;
    const size_t attempts = 8+2*static_cast<size_t>(target-count);
    const int datum = draft.baseLevel;
    const auto flat = [&](XY at, int level) {
        const auto c = draft.cells.find(at);
        return c != draft.cells.end() && c->second.level == level && !c->second.locked && !c->second.ramp
            && c->second.overlay < 0 && !draft.shapes.count(c->second.tile) && !draft.roadShapes.count(c->second.tile);
    };
    struct Exit { XY crest, descent; unsigned rank; };
    std::vector<Exit> sites;
    for (const auto& entry : draft.cells) {
        const auto at = entry.first;
        if (SourceIslandAt(at,0) != island) continue;
        if (!flat(at,datum+4)) continue;
        for (int direction = 0; direction < 4; ++direction) {
            const XY d{DX[direction],DY[direction]};
            const auto row = [&](int step, int level) {
                for (int lane = -1; lane <= 1; ++lane)
                    if (!flat({at.first+d.first*step+d.second*lane,at.second+d.second*step+d.first*lane},level)) return false;
                return true;
            };
            // A footpath needs two dry landing rows. The bridge approach
            // passes its own longer run to this same descent fitter.
            if (row(-1,datum+4) && row(0,datum+4) && row(5,datum) && row(6,datum)) {
                const auto front = draft.cells.find({at.first+d.first,at.second+d.second});
                if (front != draft.cells.end() && draft.shapes.count(front->second.tile))
                    sites.push_back({at,d,CoordHash(at.first,at.second,config_.mapRngSeed+direction)});
            }
        }
    }
    std::stable_sort(sites.begin(),sites.end(),[](const Exit& a,const Exit& b) { return a.rank < b.rank; });
    std::vector<Exit> attempted;
    for (const auto& site : sites) {
        const auto distance = [&](XY at) { return std::abs(at.first-site.crest.first)+std::abs(at.second-site.crest.second); };
        if (std::any_of(attempted.begin(),attempted.end(),[&](const Exit& e) {
                return e.descent == site.descent && distance(e.crest) < 3;
            })) continue;
        attempted.push_back(site);
        Snapshot open;
        const CellStruct step{static_cast<int16_t>(site.descent.first),static_cast<int16_t>(site.descent.second)};
        if (StageHighwayDescent(draft,site.crest,step,2,open)) {
            draft = std::move(open);
            ++count;
            DiagLog("PRIMARY-ISLAND-WIDE-EXIT at=%d,%d width=3",site.crest.first,site.crest.second);
        }
        if (count >= target || attempted.size() >= attempts) break;
    }
    return count;
}

bool RandomMapGenerator::StagePrimaryIslandWetCoast(const Snapshot& coast, Snapshot& draft, int island,
    unsigned seed, const std::set<XY>& fittedApron, bool& retryWithDifferentSeed, bool mixed) const
{
    retryWithDifferentSeed = false;
    const int datum = draft.baseLevel;
    const auto point = [](int slope, int station, int lane) {
        return slope%2 ? XY{station,lane} : XY{lane,station};
    };
    const auto mouths = IslandRampMouths(draft,rampBaseIndex_,[&](XY at) {
        return SourceIslandAt(at,2) == island;
    });
    const auto reject = [&](const char* reason) {
        DiagLog("PRIMARY-ISLAND-SEA rejected id=%d reason=%s mouths=%zu",island,reason,mouths.size());
        return false;
    };
    if (mouths.size() < 2) return reject("mouth-count");
    const auto lowerLanding = [&](const IslandRampMouth& mouth, int lane) {
        return point(mouth.slope,mouth.station+(mouth.slope >= 3 ? 1 : -1),lane);
    };
    auto wet = draft;
    const int water = WaterFillTile();
    const auto inundate = [&](XY at) {
        auto& c = wet.cells.at(at);
        c.tile = water;
        c.sub = c.ramp = 0;
        c.sand = false;
    };
    const auto editable = [&](const Cell& c) {
        return c.level == datum && !c.locked && !c.ramp && !c.waterfallPlane && c.overlay < 0
            && !wet.roadShapes.count(c.tile);
    };
    double centerX = 0., centerY = 0.;
    int land = 0;
    if (mixed) for (const auto& [at, cell] : draft.cells) {
        if (cell.level <= datum || SourceIslandAt(at,0) != island) continue;
        centerX += at.first;
        centerY += at.second;
        ++land;
    }
    if (mixed && !land) return false;
    const double span = std::sqrt((std::max)(1, land));
    centerX /= (std::max)(1, land);
    centerY /= (std::max)(1, land);
    const double angle = (CoordHash(island,land,seed) % 6283) / 1000.;
    const double cs = std::cos(angle), sn = std::sin(angle);
    // Keep an irregular connected shore reach on the source coast. Its
    // continuation shares the original cliff crest and native wall ports.
    const auto keepLand = [&](XY at) {
        if (!mixed) return false;
        const double x = (at.first-centerX)/span, y = (at.second-centerY)/span;
        return x*cs + y*sn + .47*MapGenLandformOutline::BankNoise(2*x+.38,2*y+.64,seed) > .01;
    };
    for (const auto& entry : draft.cells) {
        if (SourceIslandAt(entry.first,0) == island && !fittedApron.count(entry.first) && editable(entry.second)
            && !keepLand(entry.first) && !draft.shapes.count(entry.second.tile)) inundate(entry.first);
    }
    // Retire the old shore images whole. Keep the same upper outline and
    // water plane, then fit new beaches only at the actual ramp mouths.
    for (const auto& p : Check(coast).pieces) {
        const auto& art = coast.shapes.at(p.tile);
        if (!p.complete || p.datum != datum || art.kind != Kind::Shore) continue;
        bool ours = false, keep = false, retained = false, restorable = true;
        for (const auto& f : art.frames) {
            const XY at{p.x+f.x,p.y+f.y};
            const int owner = SourceIslandAt(at,f.terrain == 14 ? 3 : 0);
            const auto c = wet.cells.find(at);
            ours |= owner == island;
            retained |= keepLand(at);
            keep |= (owner && owner != island) || c == wet.cells.end()
                || !editable(c->second) || c->second.tile != p.tile;
            restorable &= c != wet.cells.end() && (!owner || owner == island) && editable(c->second)
                && (c->second.tile == water || c->second.tile == p.tile || !wet.shapes.count(c->second.tile));
        }
        if (ours && retained && restorable) for (const auto& f : art.frames) {
            const XY at{p.x+f.x,p.y+f.y};
            wet.cells.at(at) = coast.cells.at(at);
        } else if (ours && !keep && !retained) for (const auto& f : art.frames) inundate({p.x+f.x,p.y+f.y});
    }
    // Keep the exact dry toe of a wall joined to a ramp. A material seam
    // can cross a shared back, but a plain water face cannot mate to a ramp.
    const auto dryWall = Check(draft);
    std::map<Key,size_t> cliffPorts;
    for (size_t id = 0; id < dryWall.pieces.size(); ++id) {
        const auto& p = dryWall.pieces[id];
        if (!p.complete || p.datum != datum) continue;
        for (const auto& port : draft.shapes.at(p.tile).ports)
            if (port.domain == Domain::Cliff) cliffPorts.emplace(KeyOf(At(p,port)),id);
    }
    std::vector<size_t> dryFaces;
    std::set<XY> dryCliffAnchors,fringe,anchors;
    std::set<size_t> tracked;
    const auto keepMate = [&](const Placement& p, const Port& port) {
        const auto other = cliffPorts.find(KeyOf(Across(At(p,port))));
        if (other == cliffPorts.end()) return;
        const auto& art = draft.shapes.at(dryWall.pieces[other->second].tile);
        if (art.kind == Kind::Cliff && (art.slot <= 22 || art.slot == 34)
            && tracked.insert(other->second).second) dryFaces.push_back(other->second);
    };
    for (const auto& p : dryWall.pieces) {
        const auto& art = draft.shapes.at(p.tile);
        if (!p.complete || art.kind != Kind::Ramp || p.datum != datum || SourceIslandAt({p.x,p.y},1) != island) continue;
        for (const auto& port : art.ports)
            if (port.domain == Domain::Cliff) keepMate(p,port);
    }
    int retainedFaces = 0;
    if (mixed) for (size_t id = 0; id < dryWall.pieces.size(); ++id) {
        const auto& p = dryWall.pieces[id];
        const auto& art = draft.shapes.at(p.tile);
        if (!p.complete || p.datum != datum || art.kind != Kind::Cliff || SourceIslandAt({p.x,p.y},1) != island) continue;
        bool retainsDryFoot = false;
        ForEachDryCliffApronCell(art,p,[&](XY at, int level) {
            const auto cell = wet.cells.find(at);
            retainsDryFoot |= level == datum && keepLand(at) && cell != wet.cells.end()
                && IsDryIslandCell(wet,cell->second);
        });
        if (!retainsDryFoot) continue;
        ++retainedFaces;
        if (tracked.insert(id).second) dryFaces.push_back(id);
    }
    if (mixed && retainedFaces < 3) return reject("mixed-dry-reach");
    for (size_t i = 0; i < dryFaces.size(); ++i) {
        const auto& p = dryWall.pieces[dryFaces[i]];
        const auto& art = draft.shapes.at(p.tile);
        dryCliffAnchors.emplace(p.x,p.y);
        for (const auto& port : art.ports)
            if (port.domain == Domain::Cliff && port.side == 1) keepMate(p,port);
        ForEachDryCliffApronCell(art,p,[&](XY at,int level) {
            const auto c = draft.cells.find(at);
            if (level != datum || c == draft.cells.end() || !editable(c->second)) return;
            if (!draft.shapes.count(c->second.tile)) wet.cells.at(at) = c->second;
            else if (c->second.tile == water && SourceIslandAt(at,1) == island) {
                auto& apron = wet.cells.at(at);
                apron.tile = greenTileIndex_;
                apron.sub = 0;
                apron.sand = true;
            } else return;
            // A front-facing ramp can keep a short dry cliff arc. Its
            // shore needs room along that arc, including away from the toe.
            for (int y=-3; y<=3; ++y) for (int x=-3; x<=3; ++x) {
                const XY neighbor{at.first+x,at.second+y};
                const auto cell = wet.cells.find(neighbor);
                const int owner = SourceIslandAt(neighbor,0);
                if (cell != wet.cells.end() && (owner == 0 || owner == island) && editable(cell->second))
                    fringe.insert(neighbor);
            }
        });
    }

    if (!RestoreWetCliffFaces(wet,nullptr,nullptr,&dryCliffAnchors)) return reject("wet-face");
    // The dry ramp flanks need a native back wall or a mixed transition.
    // An ordinary water face cannot take their place.
    const auto wetted = Check(wet);
    const auto openPort = std::find_if(wetted.issues.begin(),wetted.issues.end(),
        [](const Issue& issue) { return issue.code == "cliff_port"; });
    if (openPort != wetted.issues.end()) {
        DiagLog("PRIMARY-ISLAND-SEA id=%d dry-wet joint at=%d,%d tile=%d other=%d",
            island,openPort->x,openPort->y,openPort->tile,openPort->otherTile);
        return reject("cliff-port");
    }
    const auto cliffWater = ShoreClearance(wet,wetted,datum).wet;
    if (mixed) {
        const auto wetFaces = std::count_if(wetted.pieces.begin(), wetted.pieces.end(), [&](const auto& p) {
            return p.datum == datum && wet.shapes.at(p.tile).kind == Kind::WaterCliff && SourceIslandAt({p.x,p.y},2) == island;
        });
        if (wetFaces < 3) return reject("mixed-wet-reach");
        for (const auto& [at, cell] : wet.cells) {
            if (!editable(cell) || SourceIslandAt(at,1) != island) continue;
            const bool retained = keepLand(at);
            for (int d = 0; d < 4; ++d) if (keepLand({at.first+3*DX[d],at.second+3*DY[d]}) != retained) {
                fringe.insert(at);
                break;
            }
        }
    }

    ShoreJoinOptions join;
    join.planWetCliffApron = true;
    join.offerNewBackTargets = true;
    join.backTargetsOnly = std::all_of(mouths.begin(),mouths.end(),[](const IslandRampMouth& mouth) { return mouth.slope <= 2; });
    join.dryCliffAnchors = &dryCliffAnchors;
    std::vector<XY> landings;
    const bool manyExits = mouths.size() >= 4;
    for (const auto& mouth : mouths) {
        const int slope = mouth.slope, station = mouth.station, sign = slope >= 3 ? 1 : -1;
        const int low = mouth.firstLane, high = mouth.lastLane;
        // A native ramp can have isolated sloping flank cells. A landing
        // belongs only to adjacent full treads, like the exit count above.
        if (low == high) continue;
        if (mixed) {
            bool dryLanding = true;
            for (int lane = low; lane <= high && dryLanding; ++lane) {
                const auto at = lowerLanding(mouth,lane);
                const auto cell = wet.cells.find(at);
                dryLanding = keepLand(at) && cell != wet.cells.end() && !cell->second.ramp
                    && IsDryIslandCell(wet,cell->second);
            }
            if (dryLanding) continue;
        }
        std::set<XY> bank;
        std::set<XY> toe;
        std::vector<XY> thisLanding;
        for (int row = -3; row <= 14; ++row) for (int lane = low-9; lane <= high+9; ++lane) {
            const auto at = point(slope,station+sign*row,lane);
            const auto cell = wet.cells.find(at);
            const int owner = SourceIslandAt(at,0);
            if (cell != wet.cells.end() && (!owner || owner == island) && editable(cell->second))
                bank.insert(at);
        }
        fringe.insert(bank.begin(),bank.end());
        for (int lane = low; lane <= high; ++lane) {
            landings.push_back(lowerLanding(mouth,lane));
            thisLanding.push_back(landings.back());
        }
        if (std::all_of(thisLanding.begin(),thisLanding.end(),[&](XY at) { return fittedApron.count(at); })) {
            fringe.insert(fittedApron.begin(),fittedApron.end());
            continue;
        }
        for (int lane = low; lane <= high; ++lane) {
            for (int row : {1,2}) {
                const auto at = point(slope,station+sign*row,lane);
                if (!bank.count(at) || !anchors.insert(at).second) return reject("toe-width");
                toe.insert(at);
                auto& cell = wet.cells.at(at);
                if (cell.tile != water && wet.shapes.count(cell.tile)) return reject("toe-material");
                cell.tile = greenTileIndex_;
                cell.sub = 0;
                cell.sand = true;
                cell.locked = true;
            }
        }
        const unsigned landingSeed = CoordHash(station,low,seed);
        const IslandRampApron ownApron{thisLanding,toe,water,&cliffWater};

        // The outer native image gives the shore fitter two real ports.
        // They can turn back into the cliff and seal a small landing.
        const int slots[] = {25,17,9,1};
        const int beach = shorePieces_+slots[slope-1]-1;
        const auto art = wet.shapes.find(beach);
        if (art == wet.shapes.end()) return false;
        const int preferred = 5+static_cast<int>(landingSeed%3);
        std::vector<XY> candidates;
        for (const int reach : {preferred,5,6,7,8,9}) {
            const XY origin = point(slope,station+sign*reach-(sign > 0),low);
            if (std::find(candidates.begin(),candidates.end(),origin) != candidates.end()) continue;
            if (std::all_of(art->second.frames.begin(),art->second.frames.end(),[&](const Frame& frame) {
                const XY at{origin.first+frame.x,origin.second+frame.y};
                return bank.count(at) && wet.cells.at(at).tile == water && !anchors.count(at);
            })) candidates.push_back(origin);
        }
        if (candidates.empty())
            return reject("shore-anchor");
        retryWithDifferentSeed = true; // This landing still uses the seeded shore fitter.
        const auto stampAnchor = [&](Snapshot& scene, XY origin) {
            for (const auto& f : art->second.frames) {
                auto& c = scene.cells.at({origin.first+f.x,origin.second+f.y});
                c.tile = beach;
                c.sub = f.sub;
                c.sand = f.terrain == 14;
                c.locked = true;
            }
        };
        const auto keepAnchor = [&](XY origin) {
            for (const auto& f : art->second.frames) anchors.emplace(origin.first+f.x,origin.second+f.y);
        };
        bool sealed = false;
        if (manyExits && slope <= 2) {
            // Fit the two shore ends before reserving the next mouth.
            // A preferred landing may physically fit but leave one end
            // boxed in by a neighboring cliff. Try its other local reaches
            // here before sending an impossible layout to the full join.
            auto local = join;
            local.clearRadius = 8;
            local.deferMaterial = true;
            local.backTargetsOnly = true;
            for (const auto origin : candidates) {
                std::set<XY> contacts;
                for (const auto& p : art->second.ports) contacts.emplace(origin.first+p.x,origin.second+p.y);
                local.repairContacts = &contacts;
                auto staged = wet;
                stampAnchor(staged,origin);
                local.islandRampApron = &ownApron;
                if (!JoinCoast(coast,staged,datum,seed,bank,local)) continue;
                wet = std::move(staged);
                keepAnchor(origin);
                sealed = true;
                break;
            }
        }
        if (!sealed) {
            stampAnchor(wet,candidates.front());
            keepAnchor(candidates.front());
        }
    }
    const IslandRampApron apron{landings,anchors,water,&cliffWater};
    if (!landings.empty()) join.islandRampApron = &apron;
    if (anchors.empty() && wetted.Count("shore_land_side")) {
        // A native shore can end against a wall continued outside the
        // transplant. Fill its dry collar using the lake island's shore
        // proof before deciding that the whole shore needs refitting.
        FillShoreLandSides(wet,&wetted);
    }
    bool unreachablePort = false;
    join.unreachablePort = &unreachablePort;
    if (!JoinCoast(coast,wet,datum,seed,fringe,join)) {
        // A native landing fixes its shore terminals. When a terminal
        // cannot leave its footprint, another ordering of the same tiles
        // cannot help. Try a different ramp layout immediately.
        retryWithDifferentSeed |= !unreachablePort;
        for (const auto& issue : wetted.issues)
            if (issue.code == "shore_port" || issue.code == "cliff_shore_clearance" || issue.code == "water_cliff_water_side")
                DiagLog("PRIMARY-ISLAND-LANDING id=%d code=%s at=%d,%d tile=%d other=%d",island,
                    issue.code.c_str(),issue.x,issue.y,issue.tile,issue.otherTile);
        DiagLog("PRIMARY-ISLAND-SEA rejected id=%d shores",island);
        return false;
    }
    retryWithDifferentSeed = true; // Another legal join can enclose a different shelf.
    for (const auto at : anchors) wet.cells.at(at).locked = false;

    // The exact enclosed pocket supplies the low floor. A return that
    // leaves the ramp open to the sea is discarded before touching live land.
    std::set<XY> shelf;
    XY leak{};
    if (!landings.empty() && !FindIslandRampApron(wet,datum,fringe,apron,[](XY) { return false; },shelf,&leak)) {
        DiagLog("PRIMARY-ISLAND-SEA id=%d open-shelf at=%d,%d",island,leak.first,leak.second);
        return reject("open-shelf");
    }
    for (const auto xy : shelf) {
        auto& c = wet.cells.at(xy);
        c.tile = greenTileIndex_;
        c.sub = 0;
        c.sand = true;
    }

    auto proof = Check(wet);
    if (ClearUnsupportedWaterGround(wet,&proof)) proof = Check(wet);
    AuditShoreCoverage(wet,proof);
    // Retiling the old shallow lip can leave a clear cell just outside a
    // closed landing. Only let it return to sea if it supplies no ramp row.
    const auto shoreRules = ShoreClearance(wet,proof,datum);
    std::set<XY> dryShoreSupport;
    for (const auto& piece : proof.pieces)
        ForEachDryShoreNeighbor(wet.shapes.at(piece.tile),piece,[&](XY at,int level) {
            if (level == datum) dryShoreSupport.insert(at);
        });
    const auto issues = proof.issues;
    bool trimmed = false;
    for (const auto& issue : issues) {
        const XY at{issue.x,issue.y};
        if (issue.code != "unbanked_land_edge" || SourceIslandAt(at,0) != island
            || anchors.count(at) || shoreRules.openApron.count(at) || shoreRules.dry.count(at)
            || dryShoreSupport.count(at) || !editable(wet.cells.at(at))) continue;
        inundate(at);
        trimmed = true;
    }
    if (trimmed) {
        proof = Check(wet);
        AuditShoreCoverage(wet,proof);
    }
    if (proof.HardErrors()) {
        const auto issue = std::find_if(proof.issues.begin(),proof.issues.end(),[](const Issue& i) { return i.hard; });
        DiagLog("PRIMARY-ISLAND-SEA rejected id=%d code=%s at=%d,%d cliff-ports=%d shore-ports=%d bare=%d errors=%d",
            island,issue->code.c_str(),issue->x,issue->y,proof.Count("cliff_port"),proof.Count("shore_port"),
            proof.Count("unbanked_land_edge"),proof.HardErrors());
        return false;
    }

    std::vector<Placement> islandRamps;
    for (const auto& p : proof.pieces)
        if (const auto& shape = wet.shapes.at(p.tile); shape.kind == Kind::Ramp && p.complete
            && (SourceIslandAt({p.x,p.y},2) == island || std::any_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& frame) {
                const auto before = coast.cells.find({p.x+frame.x,p.y+frame.y});
                return before == coast.cells.end() || before->second.tile != p.tile
                    || before->second.sub != frame.sub || before->second.level != p.datum+frame.z;
            })))
            islandRamps.push_back(p);
    if (!islandRamps.empty()
        && !NativeCliffRampsSpaced(wet,proof,datum,MapGenControls::MinAdjacentCliffRampSpacing,islandRamps)) {
        retryWithDifferentSeed = false;
        return reject("ramp-spacing");
    }
    if (!RampMeetsDirectionLimit(wet,proof,islandRamps)) {
        // Connecting a new ring may extend a straight through a valid
        // borrowed tread. Repair its adjoining wall before the island's
        // routes are reserved. If it still does not fit, use another gate.
        RefineCliffContours(wet,proof,CliffContourPass::CliffDirection,{},false,false);
        if (!RampMeetsDirectionLimit(wet,proof,islandRamps)) {
            retryWithDifferentSeed = false;
            return reject("ramp-direction");
        }
    }
    if (mixed) DiagLog("PRIMARY-ISLAND-SEA mixed id=%d retained-faces=%d",island,retainedFaces);
    draft = std::move(wet);
    return true;
}

bool RandomMapGenerator::RefitDryTerraceShore(const Snapshot& coast, Snapshot& draft,
    const std::vector<Placement>& displaced, int island, unsigned seed) const
{
    const int datum = draft.baseLevel;
    const auto editable = [&](XY at) {
        const auto cell = coast.cells.find(at);
        if (cell == coast.cells.end() || cell->second.locked || cell->second.overlay >= 0
            || cell->second.ramp || cell->second.waterfallPlane || cell->second.level != datum
            || IsReservedWaterfallApron(at.first,at.second)) return false;
        const int index = at.first+size_.workSide*at.second;
        const int owner = SourceIslandAt(at,0);
        return (!owner || owner == island) && (islandSeaLanes_.empty() || !islandSeaLanes_[index])
            && (riverChannelMask_.empty() || !riverChannelMask_[index]);
    };
    std::set<XY> fringe;
    for (const auto& p : displaced) for (const auto& f : coast.shapes.at(p.tile).frames) {
        const XY at{p.x+f.x,p.y+f.y};
        if (!editable(at)) return false;
        auto& c = draft.cells.at(at);
        // Leave frames already replaced by the terrace in place.
        if (c.tile == p.tile && c.sub == f.sub) ExposeShoreFrame(c,f,draft.beachTile,WaterFillTile());
        for (int y = -2; y <= 2; ++y) for (int x = -2; x <= 2; ++x) {
            const XY nearby{at.first+x,at.second+y};
            if (editable(nearby)) fringe.insert(nearby);
        }
    }

    // A dry terrace needs a green strip between its low faces and the
    // new coast. Fit that strip with the same apron used by the audit.
    const auto originalBank = Check(draft);
    const auto rules = ShoreClearance(draft,originalBank,datum);
    std::set<XY> openApron, wallAnchors;
    for (const auto& p : originalBank.pieces) {
        const auto& shape = draft.shapes.at(p.tile);
        if (shape.kind == Kind::Cliff && SourceIslandAt({p.x,p.y},0) == island)
            wallAnchors.emplace(p.x,p.y);
    }
    for (const auto at : fringe) {
        if (!rules.dry.count(at) && !rules.openApron.count(at)) continue;
        auto& c = draft.cells.at(at);
        if (c.level != datum || c.locked || c.ramp || c.overlay >= 0 || draft.roadShapes.count(c.tile)) continue;
        const auto art = draft.shapes.find(c.tile);
        if (art != draft.shapes.end() && !OpenWater(art->second)) continue;
        c.tile = draft.beachTile;
        c.sub = 0;
        c.sand = true;
        openApron.insert(at);
    }

    Audit proof;
    ShoreJoinOptions join;
    join.dryCliffAnchors = &wallAnchors;
    join.requiredApron = &openApron;
    join.failedAudit = &proof;
    join.finalAudit = &proof;
    const bool closed = JoinCoast(coast,draft,datum,seed,fringe,join);
    if (closed) AuditShoreCoverage(draft,proof);
    const auto first = std::find_if(proof.issues.begin(),proof.issues.end(),[](const Issue& issue) { return issue.hard; });
    DiagLog("PRIMARY-ISLAND-SHORE id=%d moved=%zu closed=%d hard=%d first=%s",island,displaced.size(),closed,
        proof.HardErrors(),first == proof.issues.end() ? "-" : first->code.c_str());
    return closed && !proof.HardErrors();
}

bool RandomMapGenerator::BuildDryCliffTerrace(const MapGenConnections::Snapshot& theater, bool alongX, int length,
    std::map<MapGenConnections::XY,MapGenConnections::Cell>& edits, int bridgeEnd,
    const MapGenConnections::XY* bankOrigin, int crestHalfWidth, int bridgeHeadTile, bool compactCrest,
    bool bridgeBothEnds, int gradeShift) const
{
    using namespace MapGenConnections;
    // Set the ramp mouths and optional bridge wall first. Their exposed
    // ports determine the short dry returns and the area of the crest.
    const auto point = [&](int station, int lane) { return alongX ? XY{station,lane} : XY{lane,station}; };
    // The center three treads can be paved on the same grade. The other
    // treads blend into the cliff returns. Keep both kits alive while
    // their native frames are stamped below.
    const int stagger = gradeShift < 0 ? 1 : gradeShift > 0 ? -1 : 0;
    const std::array rampKits{CoastalRampArts(theater,slopeSetPiecesIndex_,rampBaseIndex_,5,stagger,gradeShift ? 0 : -1),
        CoastalRampArts(theater,slopeSetPiecesIndex_,rampBaseIndex_,5,-stagger,gradeShift ? 0 : 1)};
    std::array<std::array<MicroCliffEnd,2>,2> ports{};
    std::map<XY,Cell> images;
    const auto available = [&](XY at) {
        if (!bankOrigin) return true;
        const auto cell = theater.cells.find({at.first+bankOrigin->first,at.second+bankOrigin->second});
        return cell != theater.cells.end() && !cell->second.locked && !cell->second.ramp && cell->second.overlay < 0
            && !cell->second.waterfallPlane && cell->second.level == theater.baseLevel
            && !theater.shapes.count(cell->second.tile) && !theater.roadShapes.count(cell->second.tile);
    };
    const auto leavesApron = [&](int tile, XY at) {
        // Use the audit's exact lower and upper apron cells. An arc that
        // uses the beach's only dry neighbor cannot be part of this return.
        return !bankOrigin || KeepsDryCliffShoreApron(theater,tile,
            {at.first+bankOrigin->first,at.second+bankOrigin->second},theater.baseLevel);
    };
    const auto free = [&](XY at) { return available(at) && !images.count(at); };
    const auto stamp = [&](int tile, XY at, const Frame& f) {
        const XY frame{at.first+f.x,at.second+f.y};
        return free(frame) && images.emplace(frame,Cell{tile,f.sub,f.z,f.ramp}).second;
    };
    for (int end = 0; end < 2; ++end) {
        Art bridgeWall;
        const Art* rim = nullptr;
        XY at;
        if (end == bridgeEnd || bridgeBothEnds) {
            const auto& head = MapGenWoodBridges::Heads[(alongX ? 0 : 2)+1-end];
            const int tile = bridgeHeadTile >= 0 ? bridgeHeadTile : bridgeSetIndex_+head.slot-1;
            bridgeWall = BridgeBankWall(theater,tile,head,shoreTileIndex_,waterCliffsIndex_);
            const auto apron = point(end ? length : 0,0);
            at = {apron.first-head.entryX,apron.second-head.entryY};
            rim = &bridgeWall;
        } else {
            const int slope = alongX ? (end ? 3 : 1) : (end ? 4 : 2);
            // On a tight bank one wing may start a row earlier. The
            // center three treads still share one grade and the same
            // bridge axis. Move the wing along the grade, away from the
            // shore at the foot of the ramp.
            const int inward = end ? -1 : 1;
            const auto& kits = rampKits[end];
            const auto kit = std::find_if(kits.begin(),kits.end(),[&](const Art& art) {
                return art.treadTile == rampBaseIndex_+slope-1;
            });
            if (kit == kits.end()) return false;
            at = point((end ? length : -3)+(gradeShift > 0 ? inward : 0),-5);
            rim = &*kit;
        }
        if (rim->shape.ports.size() != 2) return false;
        for (const auto& part : rim->parts) {
            const XY origin{at.first+part.x,at.second+part.y};
            if (!leavesApron(part.tile,origin)) return false;
            for (const auto& frame : theater.shapes.at(part.tile).frames)
                if (!stamp(part.tile,origin,frame)) return false;
        }
        for (const auto& frame : rim->tread)
            if (!stamp(rim->cornerTreadBase>=0 ? rim->cornerTreadBase+frame.ramp-1 : rim->treadTile,at,frame))
                return false;
        for (const auto& port : rim->shape.ports) {
            const int flank = port.dir == (alongX ? 2 : 1);
            ports[flank][end] = {at.first+port.x,at.second+port.y,port.dir,port.side};
        }
    }
    std::vector<int> slots;
    for (const auto& entry : theater.shapes) {
        const auto& shape = entry.second;
        if (shape.kind == Kind::Cliff && shape.slot >= 1 && shape.slot <= 40 && shape.ports.size() == 2) slots.push_back(entry.first);
    }
    const auto links = [&](int tile) { return MicroCliffLinks(theater.shapes.at(tile).slot); };
    const auto frames = [&](int tile) -> const std::vector<Frame>& { return theater.shapes.at(tile).frames; };
    using Vertex = std::pair<double,double>;
    const auto vertex = [&](MicroCliffEnd port) -> Vertex {
        return {port.x+0.5*DX[port.dir],port.y+0.5*DY[port.dir]};
    };
    std::array<std::vector<Vertex>,2> sides;
    for (int flank = 0; flank < 2; ++flank) {
        const auto a = ports[flank][0], b = ports[flank][1];
        const auto fits = [&](int tile, int x, int y) {
            return leavesApron(tile,{x,y}) && std::all_of(frames(tile).begin(), frames(tile).end(), [&](const Frame& frame) {
                const XY at{x+frame.x,y+frame.y};
                const int station = alongX ? at.first : at.second, lane = alongX ? at.second : at.first;
                const int outward = flank ? lane : -lane;
                // Join the fixed ramp ports through a bounded shoulder.
                // A starting terrace widens between its two exits so it
                // can hold a compact base on the same continental grade.
                const int narrow = bridgeEnd < 0 && !bridgeBothEnds ? 3 : 2;
                const int inset = (std::max)(0,(std::min)(station,length-station));
                const int width = (std::min)(crestHalfWidth,4+(compactCrest ? 5*inset/4 : inset));
                const int inner = crestHalfWidth ? (std::max)(narrow,width-2) : narrow;
                const int outer = crestHalfWidth ? width+2 : 8;
                return station >= -4 && station <= length+4
                    && outward >= inner && outward <= outer && free(at);
            });
        };
        int budget = 512;
        const auto store = [&](const std::vector<DryCliffStep>& path) {
            std::vector<Vertex> boundary{vertex(a)};
            for (const auto& step : path) {
                auto out = links(step.slot).ends[step.in^1];
                out.x += step.x;
                out.y += step.y;
                boundary.push_back(vertex(out));
            }
            // Standalone bridge banks carry these side walls into the road
            // draft as fixed art. Continue the local search if the first
            // connection would fail the finished highway's direction check.
            if (bridgeEnd >= 0 && !bankOrigin && MapGenPathStyle::CliffDirectionCellExcess(boundary,
                MapGenPathStyle::NativeCliffDirectionLimit) > 0) return false;
            for (const auto& step : path) for (const auto& frame : frames(step.slot))
                stamp(step.slot,{step.x,step.y},frame);
            sides[flank] = std::move(boundary);
            return true;
        };
        const MicroCliffEnd start{a.x+DX[a.dir],a.y+DY[a.dir],a.dir^2,a.side};
        if (!FindDryCliffPath(start,b,slots,length+7+crestHalfWidth,budget,links,frames,fits,store)) {
            return false;
        }
    }
    auto contour = std::move(sides[0]);
    contour.insert(contour.end(),sides[1].rbegin(),sides[1].rend());
    auto draft = Crop(theater,0,0,-1,-1);
    draft.mapWidth = draft.mapHeight = draft.baseLevel = 0;
    draft.terrainObjects.reset();
    TerrainCells::Entries cells;
    // A flat apron surrounds the prototype during its proof. Only changed
    // cells go back to the map, once a real site can supply that dry apron.
    const int proofHalfWidth = crestHalfWidth ? crestHalfWidth+5 : 11;
    for (int station = -8; station <= length+8; ++station) for (int lane = -proofHalfWidth; lane <= proofHalfWidth; ++lane) {
        const auto at = point(station,lane);
        const auto art = images.find(at);
        const auto cell = art != images.end() ? art->second : Cell{0,0,Inside(contour,at.first,at.second) ? 4 : 0};
        if (cell.level && !available(at)) return false;
        cells.emplace_back(at,cell);
    }
    draft.cells.Assign(std::move(cells));
    const auto proof = Check(draft);
    if (proof.HardErrors()) {
        const auto bad = std::find_if(proof.issues.begin(),proof.issues.end(),[](const Issue& issue) { return issue.hard; });
        DiagLog("CLIFF-TERRACE rejected recipe axis=%c length=%d bridge-end=%d code=%s at=%d,%d hard=%d",
            alongX?'X':'Y',length,bridgeEnd,bad->code.c_str(),bad->x,bad->y,proof.HardErrors());
        return false;
    }
    if (!RampMeetsDirectionLimit(draft,proof,proof.pieces)) return false;
    for (const auto& entry : draft.cells)
        if (entry.second.tile != 0 || entry.second.level != 0) edits.insert(entry);
    return true;
}

namespace
{
    struct PavedGradeFit { int lanes, stagger = 0, treadOffset = 0, shoulder = 0, crestRows = 0; };

    const std::vector<Art>& PavedRampArts(const Snapshot& scene,int flanks,int treads,const PavedGradeFit& fit)
    {
        // The TMP catalogue defines the kit, including its effective
        // frames and external ports. Neither the map seed nor the current
        // cliff layout changes that geometry. Keep the catalogue alive so
        // a new theatre cannot accidentally reuse a stale entry.
        thread_local ShapeCatalogue catalogue;
        thread_local std::map<std::tuple<int,int,int,int,int>,std::vector<Art>> recipes;
        if (!catalogue.SharesStorageWith(scene.shapes)) {
            catalogue = scene.shapes;
            recipes.clear();
        }
        const auto [entry,inserted] = recipes.try_emplace({flanks,treads,fit.lanes,fit.stagger,fit.treadOffset});
        if (inserted) entry->second = CoastalRampArts(scene,flanks,treads,fit.lanes,fit.stagger,fit.treadOffset);
        return entry->second;
    }

    template<class Wide,class TryFit>
    bool TryPavedGradeFits(int side,bool shiftShoulder,bool stagger,int crestRows,const Wide& wide,const TryFit& tryFit)
    {
        // All kits keep the same three paved treads. Additional lanes
        // move the flanks past an old opening or clear room on one side.
        for (const auto [lanes,offset] : {XY{5,side},XY{5,-side},XY{5,0},XY{3,0}})
            if (tryFit(PavedGradeFit{lanes,0,offset})) return true;
        if (shiftShoulder) for (const int shift : {side,-side})
            if (tryFit(PavedGradeFit{5,0,0,shift})) return true;
        if (stagger) for (const int shift : {side,-side})
            if (tryFit(PavedGradeFit{5,shift})) return true;
        if (wide()) for (const int width : {8,9})
            for (const int shift : {2*side,-2*side})
                for (const int shoulder : {width/2-1,width/2-width+3})
                    if (tryFit(PavedGradeFit{width,shift,0,shoulder})) return true;
        for (int rows = 1; rows <= crestRows; ++rows) {
            for (const auto [lanes,shift] : {XY{5,0},XY{5,side},XY{5,-side},XY{3,0}})
                if (tryFit(PavedGradeFit{lanes,0,0,shift,rows})) return true;
            for (const int shift : {side,-side})
                if (tryFit(PavedGradeFit{5,shift,0,0,rows})) return true;
        }
        return false;
    }

    int CliffDescentSlope(CellStruct downhill)
    {
        return downhill.X ? (downhill.X > 0 ? 3 : 1) : (downhill.Y > 0 ? 4 : 2);
    }

    XY CliffDescentOrigin(XY upper,CellStruct downhill,const PavedGradeFit& fit)
    {
        const bool alongX = downhill.X != 0;
        const int sign = downhill.X+downhill.Y;
        const int shoulderStart = fit.lanes/2-fit.shoulder-1;
        const int roadStation = fit.lanes > 5 ? fit.stagger*shoulderStart/fit.lanes : fit.treadOffset;
        const int station = (alongX ? upper.first : upper.second)+(sign > 0 ? 1 : -MapGenHighways::RetainingWallRise)
            -roadStation+fit.crestRows*sign;
        const int line = (alongX ? upper.second : upper.first)-3-fit.lanes/2+fit.shoulder;
        return alongX ? XY{station,line} : XY{line,station};
    }
}

bool RandomMapGenerator::FitHighwayElevationGrade(MapRegion* owner, int lowerRegion, XY upper, CellStruct downhill,
    const std::function<bool()>& fitsRoute)
{
    const auto catalogue = CaptureTerrainCatalogue();
    const int tread = rampBaseIndex_+CliffDescentSlope(downhill)-1;
    const int side = CoordHash(upper.first,upper.second,config_.mapRngSeed) & 1u ? 1 : -1;
    // Use the same TMP treads and two flanks as a paved grade built later.
    // Preserve the two surveyed landings. Try seating the kit farther up or
    // down the same short approach when its edge will meet the bank there.
    for (const int shift : MapGenHighways::ElevationGradeOffsets) {
        const XY crest{upper.first+downhill.X*shift,upper.second+downhill.Y*shift};
        const bool built = TryPavedGradeFits(side,true,true,0,[] { return true; },[&](const PavedGradeFit& fit) {
            const auto& kit = PavedRampArts(catalogue,slopeSetPiecesIndex_,rampBaseIndex_,fit);
            const auto art = std::find_if(kit.begin(),kit.end(),[&](const Art& candidate) {
                return candidate.treadTile == tread;
            });
            return art != kit.end() && FitNativeDryRamp(owner,lowerRegion,crest,CliffDescentOrigin(crest,downhill,fit),
                art->parts,art->tread,false,true,fitsRoute,true);
        });
        if (built) {
            if (shift && MapGenTiming::DetailEnabled())
                std::printf("HIGHWAY-ELEVATION-KIT-SHIFT at=%d,%d shift=%d\n",upper.first,upper.second,shift);
            return true;
        }
    }
    return false;
}

std::shared_ptr<const RandomMapGenerator::HighwayGradeFootprints>
RandomMapGenerator::SurveyHighwayGradeFootprints(const Snapshot& scene) const
{
    // Each atlas has a fixed set of slope images and possible return
    // walls. Build their footprints once for all route searches on it.
    thread_local ShapeCatalogue catalogue;
    thread_local XY palette{-1,-1};
    thread_local std::shared_ptr<const HighwayGradeFootprints> known;
    const XY nextPalette{rampBaseIndex_,slopeSetPiecesIndex_};
    if (known && catalogue.SharesStorageWith(scene.shapes) && palette == nextPalette) return known;
    catalogue = scene.shapes;
    palette = nextPalette;
    auto footprints = std::make_shared<HighwayGradeFootprints>();
    known = footprints;
    if (rampBaseIndex_ < 0 || slopeSetPiecesIndex_ < 0) return footprints;
    constexpr CellStruct Downhill[]{{1,0},{0,1},{-1,0},{0,-1}};
    TryPavedGradeFits(1,true,true,3,[] { return true; },[&](const PavedGradeFit& fit) {
        const auto& recipe = PavedRampArts(scene,slopeSetPiecesIndex_,rampBaseIndex_,fit);
        for (size_t direction = 0; direction < std::size(Downhill); ++direction) {
            const auto downhill = Downhill[direction];
            const int tread = rampBaseIndex_+CliffDescentSlope(downhill)-1;
            const auto art = std::find_if(recipe.begin(),recipe.end(),
                [&](const Art& kit) { return kit.treadTile == tread; });
            if (art == recipe.end()) continue;
            const auto [x,y] = CliffDescentOrigin({},downhill,fit);
            auto& footprint = (*footprints)[direction].emplace_back();
            footprint.lanes = fit.lanes;
            footprint.stagger = fit.stagger;
            footprint.treadOffset = fit.treadOffset;
            footprint.shoulderOffset = fit.shoulder;
            footprint.crestRows = fit.crestRows;
            footprint.cells.reserve(art->shape.frames.size());
            auto flanks = art->parts;
            for (auto& flank : flanks) {
                flank.x += x;
                flank.y += y;
                for (const auto& frame : scene.shapes.at(flank.tile).frames)
                    footprint.cells.emplace_back(XY{flank.x+frame.x,flank.y+frame.y},
                        Cell{flank.tile,frame.sub,frame.z,frame.ramp,true});
            }
            for (const auto& frame : art->tread)
                footprint.cells.emplace_back(XY{x+frame.x,y+frame.y},
                    Cell{rampBaseIndex_+frame.ramp-1,0,frame.z,frame.ramp,true});
            std::sort(footprint.cells.begin(),footprint.cells.end(),
                [](const auto& a,const auto& b) { return a.first < b.first; });
            footprint.returns = SurveyCliffReturnFootprints(scene.shapes,flanks);
        }
        return false;
    });
    return footprints;
}

bool RandomMapGenerator::StageHighwayDescent(const MapGenConnections::Snapshot& scene,
    MapGenConnections::XY upper, CellStruct downhill, int landingRows,
    MapGenConnections::Snapshot& graded, bool bridgeApproach, MapGenConnections::TerrainCells::Entries* routePatch,
    HighwayGradeProof* gradeProof) const
{
    using MapGenConnections::XY;
    if (gradeProof) {
        // Include the crest, preceding pavement and the tread lookup used
        // to decide whether to offer the staggered large kits.
        gradeProof->Include({upper.first-6,upper.second-6,upper.first+6,upper.second+6});
    }
    const auto crest = scene.cells.find(upper);
    const auto approach = scene.cells.find({upper.first-downhill.X,upper.second-downhill.Y});
    const bool paved = (crest != scene.cells.end() && scene.roadShapes.count(crest->second.tile))
        || (approach != scene.cells.end() && scene.roadShapes.count(approach->second.tile));
    const unsigned hash = CoordHash(upper.first,upper.second,config_.mapRngSeed);
    if (bridgeApproach || routePatch || paved) {
        // A three-wide road needs four identical vertex profiles across its
        // pavement. Reserve one ordinary tread on either shoulder so the
        // two native flanks can change station outside the three lanes.
        const int first = (hash & 1) ? 1 : -1;
        const auto hasNearbyTread = [&] {
            const bool alongX = downhill.X != 0;
            const int slope = CliffDescentSlope(downhill);
            for (int lane = -1; lane <= 1; ++lane) {
                int existing = 0;
                for (int step = 1; step <= 5; ++step) {
                    const XY at{upper.first+step*downhill.X+lane*!alongX,upper.second+step*downhill.Y+lane*alongX};
                    const auto c = scene.cells.find(at);
                    if (c != scene.cells.end() && c->second.ramp == slope) ++existing;
                }
                if (existing >= 3) return true;
            }
            return false;
        };
        // A low bridge can supply an existing runway. Test a crest
        // extension if it gives the two flanks room beyond the shoreline.
        const bool extendsBridge = routePatch && paved && approach != scene.cells.end()
            && MapGenBridgeTiles::PavedLow(approach->second.overlay);
        const int crestRows = extendsBridge ? (std::min)(MapGenBridgeTiles::ApproachRows(true),landingRows) : 0;
        const auto scenicSpans = MapGenConnections::SurveyScenicBridgeSpans(scene);
        HighwayGradeBases sharedBases;
        const auto stage = [&](const PavedGradeFit& fit,HighwayGradeDraft* deferred = nullptr) {
                return StageCliffDescentVariant(scene,upper,downhill,landingRows,graded,bridgeApproach,routePatch,
                    fit.lanes,fit.stagger,fit.treadOffset,fit.shoulder,fit.crestRows,gradeProof,deferred,&scenicSpans,&sharedBases);
        };
        std::vector<std::pair<PavedGradeFit,HighwayGradeDraft>> jointRepairs;
        const bool native = TryPavedGradeFits(first,paved || routePatch,routePatch != nullptr,crestRows,
            [&] { return routePatch && (paved || hasNearbyTread()); },[&](const PavedGradeFit& fit) {
                if (!routePatch) return stage(fit);
                // Try every actual kit before retile searches. Only a kit
                // that placed its whole footprint can reach that search.
                // Keep the already audited terrain and any closed returns.
                HighwayGradeDraft pending;
                const bool fitted = stage(fit,&pending);
                if (!fitted && !pending.candidate.cells.empty()) jointRepairs.emplace_back(fit,std::move(pending));
                return fitted;
            });
        if (native) return true;
#if !RMG_DEV
        // Footprint fitting disqualifies incompatible kits before they get
        // here. Their remaining native joints read separate drafts. Share
        // a process-wide allowance with other active grade searches.
        static const unsigned processors = std::thread::hardware_concurrency();
        static const int helperLimit = std::clamp(static_cast<int>(processors/4),1,5);
        static std::atomic_int activeHelpers{0};
        const auto borrowHelpers = [&] {
            if (processors < 5 || !routePatch || size_.VisibleCellCount() < 40000 || jointRepairs.size() < 4) return 0;
            int used = activeHelpers.load(std::memory_order_relaxed);
            while (used < helperLimit) {
                const int count = (std::min)(3,helperLimit-used);
                if (activeHelpers.compare_exchange_weak(used,used+count,std::memory_order_relaxed)) return count;
            }
            return 0;
        };
        if (const int helpers = borrowHelpers()) {
            struct ReturnHelpers {
                std::atomic_int& used;
                int count;
                ~ReturnHelpers() { used.fetch_sub(count,std::memory_order_relaxed); }
            } allowance{activeHelpers,helpers};
            struct JointResult {
                MapGenConnections::TerrainCells::Entries edits;
                HighwayGradeProof proof;
                bool fitted = false;
            };
            const auto repair = [&](size_t index) {
                auto& [fit,pending] = jointRepairs[index];
                JointResult result;
                MapGenConnections::Snapshot unused;
                result.fitted = StageCliffDescentVariant(scene,upper,downhill,landingRows,unused,bridgeApproach,&result.edits,
                    fit.lanes,fit.stagger,fit.treadOffset,fit.shoulder,fit.crestRows,gradeProof ? &result.proof : nullptr,
                    &pending,&scenicSpans);
                return result;
            };
            const auto take = [&](JointResult&& result) {
                // Retain the first legal kit in the seeded order,
                // regardless of which worker ends first.
                if (gradeProof) {
                    if (result.proof.window) gradeProof->Include(*result.proof.window);
                    gradeProof->usesWholeMap |= result.proof.usesWholeMap;
                    gradeProof->includesScenicSpan |= result.proof.includesScenicSpan;
                }
                if (result.fitted) *routePatch = std::move(result.edits);
                return result.fitted;
            };
            const size_t group = 1+helpers;
            for (size_t i = 0; i < jointRepairs.size(); i += group) {
                std::array<std::future<JointResult>,3> next;
                const size_t count = (std::min)(group,jointRepairs.size()-i);
                for (size_t j = 1; j < count; ++j)
                    next[j-1] = std::async(std::launch::async | std::launch::deferred,repair,i+j);
                if (take(repair(i))) return true;
                for (size_t j = 1; j < count; ++j) if (take(next[j-1].get())) return true;
            }
            return false;
        }
#endif
        return std::any_of(jointRepairs.begin(),jointRepairs.end(),[&](auto& pending) {
            return stage(pending.first,&pending.second);
        });
    }
    const XY alternatives[]{{3,-1},{3,1},{5,0}};
    const auto [lanes,stagger] = alternatives[hash%std::size(alternatives)];
    if (StageCliffDescentVariant(scene,upper,downhill,landingRows,graded,bridgeApproach,routePatch,lanes,stagger))
        return true;
    return StageCliffDescentVariant(scene,upper,downhill,landingRows,graded,bridgeApproach,routePatch,3,0);
}

bool RandomMapGenerator::StageCliffDescentVariant(const MapGenConnections::Snapshot& scene,
    MapGenConnections::XY upper, CellStruct downhill, int landingRows, MapGenConnections::Snapshot& graded,
    bool bridgeApproach, MapGenConnections::TerrainCells::Entries* routePatch, int lanes, int stagger, int treadOffset,
    int shoulderOffset, int crestRows, HighwayGradeProof* gradeProof, HighwayGradeDraft* deferred,
    const std::vector<MapGenConnections::ScenicBridgeSpan>* scenicSpans, HighwayGradeBases* sharedBases,
    bool planOrdinaryReturns) const
{
    using namespace MapGenConnections;
    if (rampBaseIndex_ < 0 || slopeSetPiecesIndex_ < 0) return false;
    const auto high = scene.cells.find(upper);
    if (high == scene.cells.end() || high->second.level < 4) return false;
    const int datum = high->second.level-4;
    const bool alongX = downhill.X != 0;
    const int sign = downhill.X+downhill.Y;
    const int slope = CliffDescentSlope(downhill);
    const auto origin = CliffDescentOrigin(upper,downhill,{lanes,stagger,treadOffset,shoulderOffset,crestRows});
    const bool resumeRepair = deferred && !deferred->candidate.cells.empty();
    const auto rejectPlannedGrade = [&](const char* reason,XY at) {
        if (planOrdinaryReturns && MapGenTiming::DetailEnabled())
            std::printf("HIGHWAY-GRADE-REJECT crest=%d,%d downhill=%d,%d reason=%s at=%d,%d lanes=%d stagger=%d crest-rows=%d\n",
                upper.first,upper.second,downhill.X,downhill.Y,reason,at.first,at.second,lanes,stagger,crestRows);
        return false;
    };

    // Cut only complete dry owners. The neighboring crop supplies the
    // original cliff ports, and its outer cells cannot move in repair.
    const auto behind = scene.cells.find({upper.first-downhill.X,upper.second-downhill.Y});
    const bool pavedCrest = scene.roadShapes.count(high->second.tile) != 0;
    const bool fromPavement = pavedCrest || (behind != scene.cells.end() && scene.roadShapes.count(behind->second.tile));
    // A bridge bank will receive its pavement in the same transaction.
    // Keep both flanks as complete native images while fitting that route.
    const bool reserveApproach = fromPavement || bridgeApproach;
    constexpr int Context = 5;
    const int workMargin = lanes > 5 ? 10 : reserveApproach ? 6 : 4;
    const int across = 5+lanes, along = 3+(std::max)({0,stagger,treadOffset});
    const int right = origin.first+(alongX ? along : across), bottom = origin.second+(alongX ? across : along);
    const auto inWork = [&](XY at) {
        return at.first >= origin.first-workMargin && at.first <= right+workMargin
            && at.second >= origin.second-workMargin && at.second <= bottom+workMargin;
    };
    const auto atFrame = [&](const Frame& frame) { return XY{origin.first+frame.x,origin.second+frame.y}; };
    std::set<XY> footprint;
    bool wall = false;
    const auto takeDryCell = [&](XY at, bool clip) {
        if (gradeProof) gradeProof->Include({at.first,at.second,at.first,at.second});
        const auto cell = scene.cells.find(at);
        if (cell == scene.cells.end()) return clip && OutsideMap(scene,at);
        const auto& c = cell->second;
        const bool replanTravel = routePatch && !IsStartBuildingApron(at.first,at.second);
        if (!CanGradeTerrain(c,replanTravel) || c.level < datum || c.level > datum+4
            || scene.roadShapes.count(c.tile) || IsWetSurface(scene,c)) return false;
        const auto shape = scene.shapes.find(c.tile);
        if (shape != scene.shapes.end()) {
            if (!IsCliffStructure(shape->second.kind)) return false;
            wall = true;
        } else if (c.ramp && !reserveApproach) return false;
        footprint.insert(at);
        return true;
    };
    const Art* kit = nullptr;
    std::vector<XY> crest, landing;
    if (!resumeRepair) {
        const auto& arts = PavedRampArts(scene,slopeSetPiecesIndex_,rampBaseIndex_,{lanes,stagger,treadOffset});
        const auto found = std::find_if(arts.begin(),arts.end(),[&](const Art& art) {
            return art.treadTile == rampBaseIndex_+slope-1;
        });
        if (found == arts.end()) return false;
        kit = &*found;
        for (const auto& frame : kit->shape.frames) {
            const auto at = atFrame(frame);
            if (takeDryCell(at,true)) continue;
            const auto cell = scene.cells.find(at);
            if (cell != scene.cells.end() && scene.roadShapes.count(high->second.tile))
                DiagLog("HIGHWAY-DESCENT blocked at=%d,%d tile=%d locked=%d level=%d ramp=%d",at.first,at.second,
                    cell->second.tile,cell->second.locked,cell->second.level,cell->second.ramp);
            return rejectPlannedGrade("occupied-footprint",at);
        }
        if (fromPavement && !pavedCrest) for (int lane = -1; lane <= 1; ++lane) {
            const XY at{upper.first+lane*!alongX,upper.second+lane*alongX};
            if (!takeDryCell(at,false)) return false;
            crest.push_back(at);
        }
        for (int step = 1; step <= crestRows; ++step) for (int lane = -1; lane <= 1; ++lane) {
            const XY at{upper.first+step*downhill.X+lane*!alongX,upper.second+step*downhill.Y+lane*alongX};
            if (!takeDryCell(at,false)) return false;
            crest.push_back(at);
        }
        // The lower landing may need to cut through the tread of the old
        // narrow ramp. A wider flank still needs a fully dry footprint.
        for (int step = 5+crestRows; step < 5+landingRows; ++step) for (int lane = -1; lane <= 1; ++lane) {
            const XY at{upper.first+step*downhill.X+lane*!alongX,upper.second+step*downhill.Y+lane*alongX};
            if (!takeDryCell(at,false)) return false;
            landing.push_back(at);
        }
        if (!wall && routePatch) {
            // A road can plan its opening before the ordinary cliff TMPs
            // are stamped. Require a real height edge inside the selected
            // kit's dry footprint even when it has no native owner yet.
            wall = std::any_of(footprint.begin(),footprint.end(),[&](XY at) {
                const auto& cell = scene.cells.at(at);
                for (const auto [dx,dy] : std::array<XY,2>{{{1,0},{0,1}}}) {
                    const XY next{at.first+dx,at.second+dy};
                    if (footprint.count(next) && IsUnpaintedHeightEdge(scene,cell,scene.cells.at(next))) return true;
                }
                return false;
            });
        }
        if (!wall) return false;
    }
    enum { ReadWindow, LayTread, AuditTread, CloseReturns, UnclosablePort, RepairJoints, RefitCorners, SettleShoulders, VerifyTread, VerifyWorld };
    constexpr const char* Steps[]{"read-window","lay-tread","audit-tread","close-returns","unclosable-port","repair-joints",
        "refit-corners","settle-shoulders","verify-local","verify-world"};
    MapGenTiming::Breakdown timing("highway-grade-shape",MapGenTiming::NextDetailId(),Steps);
    timing.Begin(ReadWindow);
    LandAccessWindow window{origin.first-workMargin-Context, origin.second-workMargin-Context,
        right+workMargin+Context, bottom+workMargin+Context};
    // Extend the read window along a nearby scenic bridge's actual deck
    // and banks. The slope can still edit only its own local footprint.
    const auto bridged = scenicSpans ? IncludeScenicBridgeSpans(*scenicSpans,window)
        : IncludeScenicBridgeSpans(SurveyScenicBridgeSpans(scene),window);
    if (gradeProof) {
        gradeProof->includesScenicSpan |= std::tie(bridged.left,bridged.top,bridged.right,bridged.bottom)
            != std::tie(window.left,window.top,window.right,window.bottom);
        gradeProof->Include(bridged);
    }
    window = bridged;
    HighwayGradeDraft prepared = resumeRepair ? std::move(*deferred) : HighwayGradeDraft{};
    auto& [source,draft,after,cutDatums,added] = prepared;
    if (!resumeRepair) {
        const std::array<int,4> bounds{window.left,window.top,window.right,window.bottom};
        if (sharedBases) source = (*sharedBases)[bounds];
        if (!source) {
            source = std::make_shared<HighwayGradeBase>();
            source->terrain = Crop(scene,window.left,window.top,window.right,window.bottom);
            if (sharedBases) sharedBases->at(bounds) = source;
        }
    }
    // StageCliffConstructionCut restores the travel locks it temporarily
    // releases while constructing the editable copy.
    auto& original = source->terrain;
    // The prepared kit owns its placed ramps. A seam worker on the same
    // draft can use those parts and the earlier footprint proof directly.
    if (!resumeRepair) {
        timing.Begin(LayTread);
        for (auto p : kit->parts) {
            p.x += origin.first;
            p.y += origin.second;
            p.datum = datum;
            added.push_back(p);
        }
        cutDatums.insert(datum);
        Snapshot cleared;
        if (!StageCliffConstructionCut(original,footprint,cleared,cutDatums,routePatch != nullptr,
            routePatch ? std::optional<int>{} : std::optional<int>{datum}))
            return rejectPlannedGrade("protected-cliff-owner",upper);
        for (const auto& frame : kit->shape.frames) {
            const auto cell = cleared.cells.find(atFrame(frame));
            if (cell != cleared.cells.end()) cell->second.level = datum+frame.z;
        }
        const auto setApron = [&](const std::vector<XY>& apron,int level) {
            for (const auto at : apron) {
                auto& cell = cleared.cells.at(at);
                if (cell.ramp && !cleared.shapes.count(cell.tile)) cell.tile = cell.sub = cell.ramp = 0;
                cell.level = level;
            }
        };
        setApron(landing,datum);
        setApron(crest,datum+4);
        if (!StageReplacement(cleared,{},added,draft)) return rejectPlannedGrade("native-footprint",upper);
        for (const auto& frame : kit->tread) {
            const auto cell = draft.cells.find(atFrame(frame));
            if (cell == draft.cells.end()) return false;
            auto& c = cell->second;
            c.tile = rampBaseIndex_+frame.ramp-1;
            c.sub = 0;
            c.ramp = frame.ramp;
            c.sand = false;
        }
        for (auto& entry : draft.cells) {
            const auto tile = draft.shapes.find(entry.second.tile);
            entry.second.locked |= footprint.count(entry.first) || !inWork(entry.first)
                || (tile != draft.shapes.end() && tile->second.kind != Kind::Cliff);
        }
    }
    const auto hasRoadTread = [&](const Snapshot& ground,bool fixedOnly = false) {
        // Each of the three lanes must have the same profile along the cut.
        // An unfixed shoulder may still move during the seam fit. A grade
        // that already disagrees on two fixed lanes cannot be repaired.
        std::optional<std::pair<int,int>> prior = std::pair{datum+4,datum+4};
        const int outward = alongX ? (sign > 0 ? 1 : 3) : (sign > 0 ? 2 : 0);
        for (int step = 1; step <= (std::max)(5+crestRows,4+landingRows); ++step) {
            const XY at{upper.first+step*downhill.X,upper.second+step*downhill.Y};
            std::optional<std::pair<int,int>> row;
            for (int lane = -1; lane <= 1; ++lane) {
                const auto edge = ground.cells.find({at.first+lane*!alongX,at.second+lane*alongX});
                if (edge == ground.cells.end()) return false;
                const auto& cell = edge->second;
                if (fixedOnly && !footprint.count(edge->first)) continue;
                const std::pair profile{cell.level,cell.ramp};
                if ((cell.ramp && cell.ramp != slope) || cell.overlay >= 0 || ground.shapes.count(cell.tile)
                    || ground.roadShapes.count(cell.tile) || (row && *row != profile)) return false;
                row = profile;
            }
            if (!row) { prior.reset(); continue; }
            const auto [level,grade] = *row;
            if (prior && RampEdgeLevels(level,grade,outward^2) != *prior) return false;
            prior = RampEdgeLevels(level,grade,outward);
        }
        return !prior || *prior == std::pair{datum,datum};
    };
    if (!resumeRepair && routePatch && !hasRoadTread(draft,true)) return rejectPlannedGrade("fixed-tread",upper);
    if (!resumeRepair && routePatch && !NewCliffPartsHaveRoom(original,draft,added))
        return rejectPlannedGrade("flank-port-clearance",upper);
    timing.Begin(AuditTread);
    if (!resumeRepair) {
        if (!source->proof) source->proof = Check(original);
        after = Check(draft);
    }
    const auto& before = *source->proof;
    const auto newHardIssue = [&](const Issue& issue) {
        return issue.hard && std::none_of(before.issues.begin(),before.issues.end(),[&](const Issue& old) {
            return old.hard && old.code == issue.code && old.x == issue.x && old.y == issue.y;
        });
    };
    // The same native return can close against a private island ramp or
    // a paved approach. Close exposed ports before searching through other
    // cliff replacements. Existing faults at the edge of the audit crop
    // are accounted for by the audit of the same unedited crop.
    const auto impossibleLockedEdge = [&](const Issue& issue) {
        if ((issue.code != "ordinary_slope_edge" && issue.code != "unpainted_height_edge") || !newHardIssue(issue))
            return false;
        const XY at{issue.x,issue.y};
        for (const auto [step,dir] : std::array<std::pair<XY,int>,2>{{{{1,0},1},{{0,1},2}}}) {
            const XY next{at.first+step.first,at.second+step.second};
            const auto& a = draft.cells.at(at);
            const auto b = draft.cells.find(next);
            if (!a.locked || b == draft.cells.end() || !b->second.locked
                || draft.shapes.count(a.tile) || draft.shapes.count(b->second.tile)
                || draft.roadShapes.count(a.tile) || draft.roadShapes.count(b->second.tile)) continue;
            if (issue.code == "unpainted_height_edge") {
                if (!a.ramp && !b->second.ramp && IsUnpaintedHeightEdge(draft,a,b->second)) return true;
            } else if ((a.ramp || b->second.ramp) && a.ramp < 19 && b->second.ramp < 19
                && RampEdgeLevels(a.level,a.ramp,dir) != RampEdgeLevels(b->second.level,b->second.ramp,dir^2)) {
                return true;
            }
        }
        return false;
    };
    // Repair can move the neighboring rock and shoulder ground. It cannot
    // change a mismatch between two fixed ordinary ramp or ground cells.
    if (!resumeRepair) {
        const auto impossible = std::find_if(after.issues.begin(),after.issues.end(),impossibleLockedEdge);
        if (impossible != after.issues.end()) return rejectPlannedGrade("fixed-grade-edge",{impossible->x,impossible->y});
    }
    // At road planning time the ordinary cliff line is still a height
    // boundary. Keep the native tread and its flanks, and let the contour
    // pass place the neighboring cliff images against those fixed ports.
    // A known conflicting port, illegal tread edge, incomplete image or
    // water/shore error still needs a valid local repair before acceptance.
    if (planOrdinaryReturns) {
        if (!hasRoadTread(draft)) return rejectPlannedGrade("landing-profile",upper);
        // A planned shoulder may meet unpainted flat ground at the wrong
        // height. Read the fixed vertex profiles first, then apply all the
        // local height demands together. Ordinary walls still belong to
        // the contour pass. Leave existing treads and reserved cells alone.
        std::map<XY,int> shoulderHeights;
        const auto requireShoulder = [&](XY fixed,XY shoulder,int direction) {
            if (!footprint.count(fixed) || !inWork(shoulder)) return true;
            const auto a = draft.cells.find(fixed), b = draft.cells.find(shoulder);
            if (a == draft.cells.end() || b == draft.cells.end()) return true;
            const auto& flank = a->second;
            const auto& base = b->second;
            if (!flank.ramp || flank.ramp >= 19 || base.ramp || !CanGradeTerrain(base,false)
                || draft.shapes.count(base.tile) || draft.roadShapes.count(base.tile)
                || (draft.terrainObjects && draft.terrainObjects->count(shoulder))) return true;
            const auto height = RampEdgeLevels(flank.level,flank.ramp,direction);
            if (height.first != height.second || height.first == base.level
                || (height.first != datum && height.first != datum+4)) return true;
            const auto [entry,inserted] = shoulderHeights.try_emplace(shoulder,height.first);
            return inserted || entry->second == height.first;
        };
        for (const auto& issue : after.issues) {
            if (issue.code != "ordinary_slope_edge" || !newHardIssue(issue)) continue;
            const XY at{issue.x,issue.y};
            for (const auto [step,dir] : std::array<std::pair<XY,int>,2>{{{{1,0},1},{{0,1},2}}}) {
                const XY next{at.first+step.first,at.second+step.second};
                if (!requireShoulder(at,next,dir) || !requireShoulder(next,at,dir^2))
                    return rejectPlannedGrade("shoulder-height-conflict",at);
            }
        }
        if (!shoulderHeights.empty()) {
            for (const auto& [at,level] : shoulderHeights) draft.cells.at(at).level = level;
            after = Check(draft);
        }
        if (HasLockedCliffPortConflict(draft,before,after)) return rejectPlannedGrade("locked-cliff-return",upper);
        const auto failure = std::find_if(after.issues.begin(),after.issues.end(),[&](const Issue& issue) {
            return issue.code != "cliff_port" && issue.code != "unpainted_height_edge" && newHardIssue(issue);
        });
        if (failure != after.issues.end()) return rejectPlannedGrade(failure->code.c_str(),{failure->x,failure->y});
    }
    const bool ordinaryReturnsPending = planOrdinaryReturns;
    const auto closeReturns = [&] {
        for (const auto plane : cutDatums) if (after.Count("cliff_port") && CloseDryCliffSeam(draft,after,plane))
            DiagLog("HIGHWAY-DESCENT closed cliff return at=%d,%d datum=%d",upper.first,upper.second,plane);
    };
    bool jointsFit = ordinaryReturnsPending || (!resumeRepair && PreservesHardConstraints(original,draft,before,after));
    if (!resumeRepair && !jointsFit) {
        timing.Begin(CloseReturns);
        if (HasLockedCliffPortConflict(draft,before,after)) {
            timing.Begin(UnclosablePort);
            return false;
        }
        closeReturns();
        jointsFit = PreservesHardConstraints(original,draft,before,after);
    }
    if (!jointsFit) {
        if (deferred && !resumeRepair) {
            *deferred = std::move(prepared);
            return false;
        }
        timing.Begin(RepairJoints);
        const int candidateBudget = reserveApproach ? 160 : 64;
        const int commitBudget = reserveApproach ? 8 : 5;
        auto repair = routePatch ? RepairHighwayGradeJoints(draft,candidateBudget,commitBudget,after)
            : Repair(draft,candidateBudget,commitBudget,RepairScope::Cliffs,false,&after);
        after = std::move(repair.after);
        if (repair.accepted) closeReturns();
    }
    const auto newPorts = std::count_if(after.issues.begin(),after.issues.end(),[&](const Issue& issue) {
        return issue.code == "cliff_port" && newHardIssue(issue);
    });
    if (!ordinaryReturnsPending && routePatch && newPorts == 2
        && std::count_if(after.issues.begin(),after.issues.end(),newHardIssue) == 2) {
        timing.Begin(RefitCorners);
        // Two remaining ports can face across the toe of an old corner.
        // Refit the connected old wall from that corner. Detach its
        // nearest complete pieces rather than cutting through their frames
        // or shifting any part of the new road tread.
        const auto canRefit = [&](const Placement& corner) {
            const auto& shape = draft.shapes.at(corner.tile);
            return corner.complete && corner.datum == datum && shape.kind == Kind::Cliff
                && std::all_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& frame) {
                    const XY at{corner.x+frame.x,corner.y+frame.y};
                    const auto cell = draft.cells.find(at);
                    return cell != draft.cells.end() && !cell->second.locked && cell->second.overlay < 0
                        && (!draft.terrainObjects || !draft.terrainObjects->count(at));
                });
        };
        const auto refit = [&](const std::vector<Placement>& walls) {
            Snapshot reopened;
            if (!StageReplacement(draft,walls,{},reopened)) return false;
            auto proof = Check(reopened);
            if (proof.Count("cliff_port")) CloseDryCliffSeam(reopened,proof,datum);
            if (proof.HardErrors()) proof = Repair(reopened,96,4,RepairScope::Cliffs).after;
            if (proof.Count("cliff_port")) CloseDryCliffSeam(reopened,proof,datum);
            if (!PreservesHardConstraints(original,reopened,before,proof)) return false;
            draft = std::move(reopened);
            after = std::move(proof);
            DiagLog("HIGHWAY-DESCENT refitted neighboring cliff at=%d,%d pieces=%zu",upper.first,upper.second,walls.size());
            return true;
        };
        for (const auto& issue : after.issues) {
            if (issue.code != "cliff_port" || issue.piece < 0 || !newHardIssue(issue)) continue;
            const auto& corner = after.pieces[issue.piece];
            if (!canRefit(corner)) continue;
            std::vector<Placement> walls{corner};
            for (;;) {
                if (refit(walls) || walls.size() == 3) break;
                const auto& tail = walls.back();
                const auto& shape = draft.shapes.at(tail.tile);
                const auto next = std::find_if(after.pieces.begin(),after.pieces.end(),[&](const Placement& p) {
                    if (!canRefit(p) || std::any_of(walls.begin(),walls.end(),[&](const Placement& member) {
                        return std::tie(member.x,member.y,member.tile) == std::tie(p.x,p.y,p.tile);
                    })) return false;
                    const auto& neighbor = draft.shapes.at(p.tile);
                    return std::any_of(shape.ports.begin(),shape.ports.end(),[&](const Port& port) {
                        const auto target = Across(At(tail,port));
                        return std::any_of(neighbor.ports.begin(),neighbor.ports.end(),[&](const Port& peer) {
                            return KeyOf(target) == KeyOf(At(p,peer)) && CompatibleCliffPorts(shape,port,neighbor,peer);
                        });
                    });
                });
                if (next == after.pieces.end()) break;
                walls.push_back(*next);
            }
            // The other unjoined end belongs to the new ramp wing.
            break;
        }
    }
    // Replacing a narrow flank can strand a small piece of its old plane
    // on the other side of the new wall. Fit the whole dry pocket together,
    // without moving a shore, another ramp, or the surrounding plateau.
    timing.Begin(SettleShoulders);
    constexpr XY neighbors[] = {{0,-1},{1,0},{0,1},{-1,0}};
    const auto joinShoulder = [&](XY root, int level) {
        const auto old = draft.cells.find(root);
        if (old == draft.cells.end() || old->second.level == level) return false;
        const int prior = old->second.level;
        const auto sameGround = [&](const Cell& c) {
            return c.level == prior && !c.ramp && c.overlay < 0 && !c.waterfallPlane
                && !draft.shapes.count(c.tile) && !draft.roadShapes.count(c.tile);
        };
        if (!sameGround(old->second)) return false;
        constexpr size_t MaximumShoulder = 24;
        std::set<XY> seen{root};
        std::vector<XY> wedge{root};
        for (size_t i = 0; i < wedge.size(); ++i) {
            const auto at = wedge[i];
            if (draft.cells.at(at).locked || wedge.size() > MaximumShoulder) return false;
            for (const auto step : neighbors) {
                const XY xy{at.first+step.first,at.second+step.second};
                const auto next = draft.cells.find(xy);
                if (next != draft.cells.end() && sameGround(next->second) && seen.insert(xy).second) wedge.push_back(xy);
            }
        }
        auto fitted = draft;
        for (const auto at : wedge) fitted.cells.at(at).level = level;
        auto proof = Check(fitted);
        if (proof.HardErrors() >= after.HardErrors() || !PreservesHardConstraints(draft,fitted,after,proof)) return false;
        draft = std::move(fitted);
        after = std::move(proof);
        return true;
    };
    for (int joined = 0; !ordinaryReturnsPending && joined < 2 && after.HardErrors() > before.HardErrors(); ++joined) {
        // Both checks report the anchor of an east or south edge. Inspect
        // its two ends to find the dry pocket and its required flat level.
        bool fitted = false;
        const auto issues = after.issues;
        for (const auto& seam : issues) {
            if (!seam.hard || (seam.code != "unpainted_height_edge" && seam.code != "ordinary_slope_edge")) continue;
            const XY at{seam.x,seam.y};
            for (int dir : {1,2}) {
                const XY peer{at.first+neighbors[dir].first,at.second+neighbors[dir].second};
                const auto a = draft.cells.find(at), b = draft.cells.find(peer);
                if (a == draft.cells.end() || b == draft.cells.end()) continue;
                const auto e = RampEdgeLevels(a->second.level,a->second.ramp,dir);
                const auto f = RampEdgeLevels(b->second.level,b->second.ramp,dir^2);
                if (e == f) continue;
                if ((f.first == f.second && joinShoulder(at,f.first))
                    || (e.first == e.second && joinShoulder(peer,e.first))) {
                    fitted = true;
                    break;
                }
            }
            if (fitted) break;
        }
        if (!fitted) break;
    }
    if (!ordinaryReturnsPending && routePatch && after.HardErrors() > before.HardErrors())
        RefitConstructionShore(draft,after,config_.mapRngSeed);
    timing.Begin(VerifyTread);
    const bool preservesTerrain = ordinaryReturnsPending || PreservesHardConstraints(original,draft,before,after);
    const bool spaced = preservesTerrain && NativeCliffRampsSpaced(draft,after,datum,
        MapGenControls::MinAdjacentCliffRampSpacing,added);
    enum class DirectionFit { Valid, FixedRamp, ReturnWall };
    const auto checkDirections = [&] {
        if (!routePatch) return RampMeetsDirectionLimit(draft,after,added) ? DirectionFit::Valid : DirectionFit::FixedRamp;
        const auto runs = CliffDirectionRuns(draft,after);
        if (runs.empty()) return DirectionFit::Valid;
        // The complete road uses the same check for a new grade that would
        // continue a long straight row of other ramps.
        if (FirstOverlongNewRamp(original,draft,runs)) return DirectionFit::FixedRamp;
        // A rerouted shoulder can create a long straight *outside* the
        // new ramp flanks. Prove the walls as well as the paved tread.
        return PreservesNativeDirections(CliffDirectionRuns(original,before),runs)
            ? DirectionFit::Valid : DirectionFit::ReturnWall;
    };
    auto directionFit = spaced ? checkDirections() : DirectionFit::FixedRamp;
    if (!ordinaryReturnsPending && routePatch && directionFit == DirectionFit::ReturnWall && hasRoadTread(draft)) {
        // The tread and whole cliff flanks are fixed. Fit the adjoining
        // native wall around them in this draft, while its ports can
        // still move, instead of abandoning the road on the plateau.
        RefineCliffContours(draft,after,CliffContourPass::CliffDirection,hasRoadTread,false,false);
        directionFit = checkDirections();
    }
    const bool directionsFit = directionFit == DirectionFit::Valid;
    if (!preservesTerrain || !spaced || (routePatch && !hasRoadTread(draft))
        || !directionsFit) {
        const auto issue = std::find_if(after.issues.begin(),after.issues.end(),newHardIssue);
        if (planOrdinaryReturns) {
            if (!spaced) return rejectPlannedGrade("ramp-spacing",upper);
            if (!directionsFit) return rejectPlannedGrade(directionFit == DirectionFit::FixedRamp
                ? "ramp-direction" : "return-direction",upper);
            if (issue != after.issues.end()) return rejectPlannedGrade(issue->code.c_str(),{issue->x,issue->y});
            return rejectPlannedGrade("landing-profile-final",upper);
        }
        if (issue != after.issues.end()) DiagLog("HIGHWAY-DESCENT rejected at=%d,%d dir=%d,%d code=%s cell=%d,%d hard=%d",
            upper.first,upper.second,downhill.X,downhill.Y,issue->code.c_str(),issue->x,issue->y,after.HardErrors());
        else if (routePatch) DiagLog("HIGHWAY-DESCENT no fit at=%d,%d dir=%d,%d spacing=%d tread=%d direction=%d",
            upper.first,upper.second,downhill.X,downhill.Y,spaced,hasRoadTread(draft),directionsFit);
        if (fromPavement) for (const auto& failure : after.issues) {
            if (!failure.hard || !inWork({failure.x,failure.y})) continue;
            DiagLog("HIGHWAY-MERGE cliff join %s at=%d,%d tile=%d other=%d expected=%d actual=%d",
                failure.code.c_str(),failure.x,failure.y,failure.tile,failure.otherTile,failure.expected,failure.actual);
        }
        return false;
    }
    std::set<XY> changed;
    TerrainCells::Entries edits;
    for (const auto& entry : draft.cells) {
        const auto& c = scene.cells.at(entry.first);
        const auto& next = entry.second;
        if (std::tie(c.tile,c.sub,c.level,c.ramp) == std::tie(next.tile,next.sub,next.level,next.ramp)) continue;
        changed.insert(entry.first);
        edits.emplace_back(entry.first,next);
        edits.back().second.locked = c.locked;
    }
    if (routePatch && !changed.empty()) {
        // The opening is only one part of a planned route. The next cut
        // or deck can restore access to the ground behind its flanks.
        // Publish sparse edits once the local native geometry is complete;
        // the caller proves access on the joined, paved transaction.
        const auto first = *changed.begin();
        LandAccessWindow edited{first.first,first.second,first.first,first.second};
        for (const auto& [x,y] : changed) {
            edited.left = (std::min)(edited.left,x); edited.right = (std::max)(edited.right,x);
            edited.top = (std::min)(edited.top,y); edited.bottom = (std::max)(edited.bottom,y);
        }
        if (edited.left >= window.left+Context && edited.right <= window.right-Context
            && edited.top >= window.top+Context && edited.bottom <= window.bottom-Context) {
            if (!PreservesShoreCoverage(original,draft,changed)) return rejectPlannedGrade("shore-coverage",upper);
            *routePatch = std::move(edits);
            return true;
        }
    }
    if (gradeProof) gradeProof->usesWholeMap = true;
    timing.Begin(VerifyWorld);
    auto trial = scene;
    for (const auto& [at,cell] : edits) trial.cells.at(at) = cell;
    if (!PreservesShoreCoverage(scene,trial,changed)) return rejectPlannedGrade("shore-coverage",upper);
    std::optional<Audit> fullProof = Check(trial);
    if (!NativeCliffRampsSpaced(trial,*fullProof,datum,MapGenControls::MinAdjacentCliffRampSpacing,added))
        return rejectPlannedGrade("ramp-spacing-full",upper);
    // A bridge draft receives its pavement after the grade is fitted. The
    // final transaction checks the completed road and bridge together.
    if (fullProof->HardErrors() && (!bridgeApproach || !PreservesHardConstraints(scene,trial,Check(scene),*fullProof)))
        return rejectPlannedGrade("world-terrain",upper);
    if (!PreservesLandAccess(scene,trial,window)) return rejectPlannedGrade("land-access",upper);
    // Detached relay prototypes have their own coast and no world river
    // coordinates. The crossing checks the live water layout on placement.
    if (scene.mapWidth > 0 && scene.mapHeight > 0 && !WaterLandformsIntact(trial,&fullProof))
        return rejectPlannedGrade("water-layout",upper);
    if (routePatch) *routePatch = std::move(edits);
    else graded = std::move(trial);
    return true;
}

bool RandomMapGenerator::CloseNativeCoastStyle(const MapGenConnections::Snapshot& original,
    MapGenConnections::Snapshot& candidate, int& coastBudget, const std::set<XY>* newWater) const
{
    using namespace MapGenConnections;
    const auto prior = Check(original);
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
        // Some dry variants have different wet footprints. Leave those
        // owners intact for the joint shoreline fitter, which can replace
        // the whole segment together with its neighboring ports.
        if(replacement==candidate.shapes.end())continue;
        for(const auto& frame:dry.frames)candidate.cells.at({piece.x+frame.x,piece.y+frame.y}).tile=replacement->first;
        converted = true;
    }
    if (converted) proof = Check(candidate);
    // A local window can clip an unrelated road or bridge image. Compare
    // against the same window before the edit; the caller audits the merged map.
    const auto sealed = [&] { return PreservesHardConstraints(original,candidate,prior,proof); };
    if (sealed()) return true;
    if (newWater && (proof.Count("cliff_material") || proof.Count("land_cliff_water_side") || proof.Count("cliff_port"))) {
        // The entire new low floor was flooded together. In particular,
        // C34 may visually continue a wet face even if the next dry frame
        // does not itself touch an open-water tile. Fit the completed wall
        // as a material chain before asking the shoreline fitter for sand.
        bool restored = false;
        if (RestoreWetCliffFaces(candidate,&proof,&restored) && restored) {
            proof = Check(candidate);
            if (sealed()) return true;
        }
    }
    const bool coast=proof.Count("shore_port") || proof.Count("cliff_shore_clearance") || proof.Count("water_cliff_water_side")
        || proof.Count("land_cliff_water_side") || proof.Count("shore_land_side");
    if(!coast || coastBudget--<=0)return false;
#if RMG_DEV
    if(coastBudget>=5 && GetEnvironmentVariableA("RMG_PROFILE_CONNECTIONS",nullptr,0))for(const auto& issue:proof.issues)if(issue.hard)
        std::printf("NATIVE-COAST-REJECT code=%s at=%d,%d tile=%d other=%d expected=%d actual=%d\n",
            issue.code.c_str(),issue.x,issue.y,issue.tile,issue.otherTile,issue.expected,issue.actual);
#endif
    std::set<XY> fringe;
    for(const auto& p:prior.pieces)if(original.shapes.at(p.tile).kind==Kind::Shore)
        for(const auto& f:original.shapes.at(p.tile).frames)for(int yy=-2;yy<=2;++yy)for(int xx=-2;xx<=2;++xx)
            fringe.emplace(p.x+f.x+xx,p.y+f.y+yy);
    // A new inland basin has no old beach at the lower datum. The planned
    // water edge supplies the editable fringe for native apron transitions.
    if (newWater) for (const auto& [x,y] : *newWater)
        for (int dy = -2; dy <= 2; ++dy) for (int dx = -2; dx <= 2; ++dx)
            if (!newWater->count({x+dx,y+dy})) fringe.emplace(x+dx,y+dy);
    std::set<int> datums;
    for (const auto& issue : proof.issues) if (issue.hard) {
        // This contact is reported on the shore. Its plane can sit at
        // the crest of the cliff, as on an elevated river bank.
        if (issue.code == "cliff_shore_clearance") datums.insert(candidate.cells.at({issue.x,issue.y}).level);
        else if (issue.piece >= 0) datums.insert(proof.pieces[issue.piece].datum);
    }
    for (int datum : datums) {
        Audit next;
        ShoreJoinOptions join;
        join.initialAudit = &proof;
        join.finalAudit = &next;
        join.planWetCliffApron = newWater != nullptr;
        if (!JoinCoast(original, candidate, datum, config_.mapRngSeed ^ 0x6CE11u, fringe, join)) return false;
        proof = std::move(next);
    }
    return sealed();
}

int RandomMapGenerator::RepairCoastalContacts(const MapGenConnections::Snapshot* originalShore)
{
    using namespace MapGenConnections;
    const auto original=CaptureTerrainConnections();
    auto before=Check(original);
    AuditShoreCoverage(original,before);
    const bool contacts=before.Count("water_cliff_water_side") || before.Count("cliff_shore_clearance") || before.Count("land_cliff_water_side");
    if(!contacts && !before.Count("cliff_ground_plane") && !before.Count("shore_island_on_land") && !before.Count("water_ground_residue")
        && !before.Count("shore_lake_in_sea") && !before.Count("shore_inland_back_chain")
        && !before.Count("unbanked_water_pocket") && !before.Count("unbanked_land_edge") && !originalShore)return 0;
    auto source=original;
    std::set<XY> protectedCells;
    for(const auto& object:terrainObjects_)protectedCells.emplace(object.coords.X,object.coords.Y);
    for(const auto& group:source.foundations)protectedCells.insert(group.begin(),group.end());
    // A low bridge overlay reserves its deck, not an invalid water/shore
    // image below it. Retile that image atomically while preserving every
    // overlay byte and every real object/foundation cell.
    for(auto& e:source.cells)if(MapGenBridgeTiles::Low(e.second.overlay) && !protectedCells.count(e.first)) {
        const auto s=source.shapes.find(e.second.tile);
        if(s!=source.shapes.end() && (s->second.kind==Kind::Shore || s->second.kind==Kind::Water))e.second.locked=false;
    }
    auto staged=source;
    if (before.Count("unbanked_land_edge")) RepairUnbankedMapEdge(staged);
    if(before.Count("shore_lake_in_sea") || before.Count("shore_inland_back_chain"))RepairMisplacedShoreComponents(staged,&before);
    if(before.Count("shore_island_on_land"))FillUnsupportedShoreIslands(staged,&before);
    if(before.Count("water_ground_residue"))ClearUnsupportedWaterGround(staged,&before);
    if (before.Count("unbanked_water_pocket")) FillUnbankedWaterPockets(staged, before);
    if(contacts && !RepairShoreContacts(staged,config_.mapRngSeed^0xC0457u))return 0;
    for(const auto& issue:before.issues)if(issue.code=="cliff_ground_plane") {
        auto& c=staged.cells.at({issue.x,issue.y});if(!c.locked && c.overlay<0)c.level=issue.expected;
    }
    if(originalShore)RestoreLostCoastalShores(*originalShore,staged,config_.mapRngSeed^0xC0457u);
    auto after=Check(staged);
    AuditShoreCoverage(staged,after);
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
    auto audit=Check(scene);int maximumEdits=0;
    for(const auto& p:audit.pieces)maximumEdits+=scene.shapes.at(p.tile).kind==Kind::WaterCliff;
    int stripMerges=0,cornerMerges=0;
    while(changes<maximumEdits) {
        std::map<Key,std::pair<int,int>> ports;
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
        const auto mergeStrips = [&](bool sharedProof) {
            std::optional<Snapshot> grouped;
            int merged = 0;
            for (size_t root=0;root<audit.pieces.size() && changes+merged<maximumEdits;++root) {
                const auto& p=audit.pieces[root];const auto& s=scene.shapes.at(p.tile);
                if(!p.complete || !inside(p) || s.kind!=Kind::WaterCliff || (s.slot!=8 && s.slot!=18))continue;
                const bool transpose=s.slot==18;const int sx=transpose?0:1,sy=transpose?1:0;
                bool fitted = false;
                for (int e=0;e<2 && !fitted;++e) {
                    const auto n=next(static_cast<int>(root),e);if(n.first<0)continue;
                    const auto& q=audit.pieces[n.first];
                    if(q.tile!=p.tile || q.datum!=p.datum || q.x!=p.x+sx || q.y!=p.y+sy || !inside(q))continue;
                    const int first=waterCliffsIndex_+(transpose?15:5)-1;
                    const auto preferred=CoordHash(p.x,p.y,0xD021u)%3;
                    for (unsigned step=0;step<3;++step) {
                        const Placement wide{p.x,p.y,first+static_cast<int>((preferred+step)%3),p.datum,true};
                        if (RepeatsWideStripArt(grouped ? *grouped : scene,wide)) continue;
                        if (sharedProof) {
                            if (!grouped) grouped.emplace(scene);
                            if (!ReframeNativeStrip(*grouped,{p,q},{wide})) continue;
                            ++merged;
                            fitted = true;
                            break;
                        }
                        Snapshot trial;
                        if (!StageReplacement(scene,{p,q},{wide},trial)) continue;
                        auto after=Check(trial);
                        if (!PreservesHardConstraints(scene,trial,audit,after) || !PreservesLandAccess(scene,trial)) continue;
                        scene=std::move(trial);
                        audit=std::move(after);
                        return 1;
                    }
                }
            }
            if (!merged) return 0;
            // Exact reframes keep the occupied cells and external ports.
            // Prove all disjoint pairs together. The individual search
            // remains available for a strip that needs a different surface.
            auto after = Check(*grouped);
            if (!PreservesHardConstraints(scene,*grouped,audit,after) || !PreservesLandAccess(scene,*grouped)) return 0;
            scene = std::move(*grouped);
            audit = std::move(after);
            return merged;
        };
        int merged = mergeStrips(true);
        if (!merged) merged = mergeStrips(false);
        if (merged) {
            changes += merged;
            stripMerges += merged;
            continue;
        }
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
                auto after=Check(trial);
                if(!PreservesHardConstraints(scene,trial,audit,after) || !PreservesLandAccess(scene,trial))continue;
                scene=std::move(trial);audit=std::move(after);changed=true;++changes;++cornerMerges;
            }
            if(changed)break;
        }
        if(!changed)break;
    }
    std::map<Key,std::pair<int,int>> ports;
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
    return (!plateauWaterContactsAssembled_ && IsPlateauWaterContactCell(x, y)
        && (plateauWaterContactCells_[x + size_.workSide * y] & ReservedFootprint) != 0)
        || plannedPlateauBasinEdits_.count({x,y}) != 0;
}

bool RandomMapGenerator::IsPendingPlateauWaterPathBlocked(int x, int y) const
{
    return (!plateauWaterContactsAssembled_ && IsPlateauWaterContactCell(x, y)
        && (plateauWaterContactCells_[x + size_.workSide * y] & ReservedFlags) != 0)
        || plannedPlateauBasinEdits_.count({x,y}) != 0;
}

void RandomMapGenerator::ReservePlateauWaterContactFootprint(const PlateauWaterContact& contact)
{
    const int side = size_.workSide;
    const bool needsLevelApron = contact.bankSpan >= LongBankLength || (contact.river < 0 && waterAmount_ >= 70);
    const uint8_t lowPlane = static_cast<uint8_t>(ReservedDatumBase + contact.datum);
    for (const auto& edit : contact.edits) {
        const int cx = edit.at.first, cy = edit.at.second;
        for (int y = (std::max)(0, cy - 3); y <= (std::min)(side - 1, cy + 3); ++y) {
            for (int x = (std::max)(0, cx - 3); x <= (std::min)(side - 1, cx + 3); ++x) {
                auto& cell = plateauWaterContactCells_[x + side * y];
                // Even a short native bank needs its low-side return.
                const bool nearBank = std::abs(x-cx) <= 2 && std::abs(y-cy) <= 2;
                const uint8_t mark = needsLevelApron || nearBank ? lowPlane : ReservedContact;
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
    for (const auto& [x,y] : contact.dryGrade) {
        auto& reservation = plateauWaterContactCells_[x+side*y];
        if (!(reservation & ReservedFootprint))
            reservation = static_cast<uint8_t>((reservation & ReservedFlags) | (lowPlane+4));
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
    const std::vector<PlateauCandidate>& candidates, bool allowBentBanks, int plateauAreaLimit,
    const std::vector<MapGenConnections::XY>& reservedDry)
{
    using namespace MapGenConnections;
    if (!quota || waterSourceCodes_.empty() || waterCliffsIndex_ < 0 || regionStageAttempt_ >= 2) return 0;
    const int planningDensity = plateauAreaLimit ? PlateauArea::PlanningDensity(globalOptions_.cliffDensity) : 100;
    MapGenTiming::Steps planner("contact-planner", regionStageAttempt_);
    const int bridgeRows = ElevatedBridgeBankRows();
    auto original = CaptureTerrainConnections();
    // The leading dry plateau has passed its ramp survey. Keep its floor
    // and landings flat in this snapshot, but unavailable to bank proposals.
    for (const auto at : reservedDry) {
        const auto cell = original.cells.find(at);
        if (cell != original.cells.end()) cell->second.locked = true;
    }
    const bool islandCoasts = !primaryIslandIds_.empty();
    LockPlateauSeaPassages(original);
    if (!islandBridgeReservations_.empty()) {
        // The bridges are still planned at this point. Keep their complete
        // landing rows legal while the coastal planner looks for cliff toes.
        for (const auto at : islandBridgeReservations_) {
            const auto cell = original.cells.find(at);
            if (cell != original.cells.end()) cell->second.locked = true;
        }
    }
    const auto audit = Check(original);
    const int side = size_.workSide;
    const auto cellIndex = [side](XY at) {
        if (at.first < 0 || at.second < 0 || at.first >= side || at.second >= side) return -1;
        return at.first + side * at.second;
    };
    // The survey's input is immutable, including its reserved bridge rows.
    // Every proposed bank reads these same surface and height values.
    const size_t gridSize = static_cast<size_t>(side)*side;
    struct SurveyCell { int level = 0; uint8_t surface = 0; };
    std::vector<SurveyCell> survey(gridSize);
    for (const auto& [at,cell] : original.cells) {
        const int index = cellIndex(at);
        if (index >= 0) survey[index] = {cell.level, static_cast<uint8_t>(SurfaceKind(original,cell))};
    }
    std::vector<const PlateauCandidate*> qualified(gridSize);
    for (const auto& candidate : candidates) {
        const int index = cellIndex({candidate.x,candidate.y});
        if (index >= 0 && !qualified[index]) qualified[index] = &candidate;
    }
    const auto qualifiedAt = [&](XY at) -> const PlateauCandidate* {
        const int index = cellIndex(at);
        return index < 0 ? nullptr : qualified[index];
    };
    const auto surfaceAt = [&](XY at, int datum) {
        const int index = cellIndex(at);
        return index >= 0 && survey[index].level == datum ? int(survey[index].surface) : 0;
    };
    const auto source = [&](XY at) {
        const int index = cellIndex(at);
        return index < 0 ? -1 : waterSourceCodes_[index];
    };
    const auto dry = [&](XY xy, int datum) {
        return surfaceAt(xy, datum) == 1;
    };
    const auto usable = [&](XY xy) {
        return IsWithinUsableArea({static_cast<int16_t>(xy.first), static_cast<int16_t>(xy.second)}, true);
    };
    const bool highWater = waterAmount_ >= 70;
    const bool narrowRiver = waterAmount_ >= 15 && waterAmount_ < 40;
    const auto readMainland = [&](const Snapshot& scene) {
        // Scan each live cell once. Flood the largest dry component in the
        // original X/Y order, so ties still select the same mainland.
        std::vector<uint8_t> unvisited(gridSize);
        for (const auto& [at,cell] : scene.cells) {
            const int index = cellIndex(at);
            if (index >= 0 && usable(at) && !IsWetSurface(scene,cell)) unvisited[index] = 1;
        }
        std::vector<XY> largest, component;
        for (const auto& entry : scene.cells) {
            const int start = cellIndex(entry.first);
            if (start < 0 || !unvisited[start]) continue;
            unvisited[start] = 0;
            component.assign(1,entry.first);
            for (size_t i = 0; i < component.size(); ++i) {
                const auto at = component[i];
                for (int dir = 0; dir < 4; ++dir) {
                    const XY next{at.first + DX[dir], at.second + DY[dir]};
                    const int index = cellIndex(next);
                    if (index >= 0 && std::exchange(unvisited[index],0)) component.push_back(next);
                }
            }
            if (component.size() > largest.size()) largest.swap(component);
        }
        return largest;
    };
    std::vector<uint8_t> mainland;
    if (highWater) {
        mainland.resize(gridSize);
        for (const auto at : readMainland(original)) mainland[cellIndex(at)] = 1;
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
        return usable(at) && surfaceAt(at, datum) == 2 && source(at) == code;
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
        while (surfaceAt(advance(wet, dir, firstDry), contact.datum) == 3) ++firstDry;
        if (!dry(advance(wet, dir, firstDry), contact.datum)) return false;
        int dryEnd = firstDry;
        while (dry(advance(wet, dir, dryEnd), contact.datum) && usable(advance(wet, dir, dryEnd))) ++dryEnd;
        if (contact.bendStation >= 0) {
            // Keep the core adjacent to this bank, away from unrelated
            // clear ground beyond the other shoulder of the turn.
            dryEnd = (std::min)(dryEnd, firstDry + 26);
        }

        const bool lake = contact.river < 0;
        const bool shapedSea = lake && islandCoasts && code == seaWaterCode_ && (!compact || extraWidth > 0 || deepReach);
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
        // The working reach may be much longer than the required span.
        // Keep room to slide each native junction independently around a
        // turn or landing. A long proposal need not fail for a short shift.
        const int limit = contact.maximumBankSpan ? (std::min)(LongBankLength,contact.maximumBankSpan) : LongBankLength;
        contact.bankSpan = lake ? 0 : compact ? MinimumBankLength
            : std::clamp(bankLength - 6, MinimumBankLength, limit);
        int growth = lake ? openEnd / 4 : (std::max)(0, bankLength - MinimumBankLength) / 3;
        // A long thin valley needs room along the bank. Its crest and dry
        // return can stay close to the river instead of scaling with length.
        if (narrowBank) growth = (std::min)(growth, 5);
        const int preferred = firstDry + (lake ? 5 : 7) + (compact ? 0 : shorten ? growth / 2 : growth);
        const PlateauCandidate* core = nullptr;
        int bestError = dryEnd;
        for (int depth = firstDry + (elevatedRiver ? 3 : 5); depth < dryEnd; ++depth) {
            const auto at = advance(wet, dir, depth);
            const auto* found = qualifiedAt(at);
            const int error = std::abs(preferred - depth);
            if (!found || found->base != contact.datum || error >= bestError) continue;
            core = found;
            bestError = error;
        }
        if (!core) return false;
        contact.core = {core->x, core->y};
        contact.intoX = -DX[dir];
        contact.intoY = -DY[dir];
        contact.plateauAreaLimit = plateauAreaLimit;

        const int inset = std::abs(wet.first - core->x) + std::abs(wet.second - core->y);
        const int radius = (std::max)(12, (std::min)(13 + growth, dryEnd - inset + 3));
        const int along = (std::max)(radius, bankLength / 2 + 7);
        const bool bend = contact.bendStation >= 0;
        const bool rearBank = !lake && !bend && !narrowBank && contact.intoX + contact.intoY < 0;
        int shellDepth = compact ? (lake ? 14 : 13) : radius;
        int shellWidth = compact ? (lake ? 14 + extraWidth / 2 : rearBank ? 10 : 14) : along;
        if (plateauAreaLimit && !compact) {
            // Vary the dry return while keeping the surveyed wet reach.
            // Measure across the flat bank near the core, so a long reach
            // does not imply extra room at the back of a narrow valley.
            const int radiusLimit = 3 + static_cast<int>(std::ceil(std::sqrt(plateauAreaLimit / 2.0)));
            const int tangent = (dir + 1) % 4;
            int widthRoom = 0;
            while (widthRoom < radiusLimit) {
                const auto left = advance(contact.core, tangent, widthRoom + 1);
                const auto right = advance(contact.core, tangent ^ 2, widthRoom + 1);
                if (!qualifiedAt(left) || !qualifiedAt(right) || !dry(left, contact.datum) || !dry(right, contact.datum))
                    break;
                ++widthRoom;
            }
            const int minimumDepth = (std::max)(10, inset - firstDry + 3);
            const int minimumWidth = (std::max)(10, contact.bankSpan / 2 + 4);
            const int depthLimit = std::clamp(dryEnd - inset - 2, minimumDepth, (std::max)(minimumDepth, radiusLimit));
            const int widthLimit = std::clamp((std::max)(along, widthRoom), minimumWidth, (std::max)(minimumWidth, radiusLimit));
            const int capacity = 2 * (depthLimit - 3) * (widthLimit - 3);
            const int target = PlateauArea::Sample(PlateauArea::Minimum, (std::min)(plateauAreaLimit, capacity),
                CoordHash(wet.first, wet.second, seed ^ 0x47CCBu), planningDensity);
            const double scale = std::sqrt(static_cast<double>(target) / capacity);
            shellDepth = (std::max)(minimumDepth, 3 + static_cast<int>(std::lround((depthLimit - 3) * scale)));
            shellWidth = (std::max)(minimumWidth, 3 + static_cast<int>(std::lround((widthLimit - 3) * scale)));
        }
        const int rx = DX[dir] ? shellDepth : shellWidth;
        const int ry = DY[dir] ? shellDepth : shellWidth;
        const auto rank = core->rank;
        // Fit the projected dry shelf as an independent two-dimensional
        // landform, including compact banks whose window is short in one axis.
        const auto field = PlateauContour(rx,ry,1,rank,MassifProfile::WetBank,shapedSea);
        const auto include = [&](XY xy, bool dryContour) {
            if (!usable(xy)) return false;
            if (elevatedRiver && waterfallShoreRoom.count({xy.first, xy.second, contact.datum})) return false;
            const int surface = surfaceAt(xy, contact.datum);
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
            if (!field[x+rx+1+(y+ry+1)*stride]) continue;
            const XY at{core->x + x, core->y + y};
            // The lake extension is fitted separately, leaving a wet passage
            // around its tip even when the dry outline is much larger.
            if (compact || surfaceAt(at, contact.datum) != 2) include(at, true);
        }
        if (contact.dryCore.size() < (elevatedRiver ? 30 : 48)) return false;

        if (lake) {
            const uint32_t waterSeed = CoordHash(wet.first, wet.second, rank ^ 0x516DBu);
            const int compactReach = shapedSea ? 6 + static_cast<int>((waterSeed >> 16)%4) : 6;
            contact.lakeReach = deepReach ? deepReach : compact ? (std::min)(openEnd,compactReach)
                : (std::min)(2 * radius, openEnd - 4);
            contact.minimumLakeDepth = deepReach ? (std::max)(9, deepReach - 6) : MinimumPeninsulaDepth;
            if (contact.lakeReach < MinimumPeninsulaDepth + 2) return false;
            const int neck = compact ? 5 + extraWidth : (std::max)(7, (std::min)(radius / 2, contact.lakeReach));
            contact.lakeReach = (std::min)(contact.lakeReach, 3 * neck + 4);
            const int alongBank = (dir + 1) % 4;
            const auto neckCenter = [&](int depth) {
                return shapedSea ? ShapeNoise(depth+7,0,10,waterSeed)*neck/512 : 0;
            };
            const auto neckWidth = [&](int depth) {
                return shapedSea ? (std::max)(3,2*neck/3+ShapeNoise(depth,0,11,waterSeed^0xB452u)*neck/512) : neck;
            };
            for (int inland = 0; inland <= (compact ? 4 : inset); ++inland) {
                const auto mid = advance(wet, dir, inland);
                const int center = neckCenter(-inland), width = neckWidth(-inland);
                for (int u = center-width; u <= center+width; ++u) include(advance(mid, alongBank, u), false);
            }

            // A lake offers open water for a second noise-shaped footprint.
            // Sample in a window measured from the actual dry neck; keep
            // the first rows attached before the field selects the sides
            // and tip. The channel branch below uses surveyed river banks.
            const MapGenLandformOutline::LocalVariation variation(waterSeed,0.,config_.CliffWaveProfile());
            const double depthScale = .66*contact.lakeReach;
            const double widthScale = (shapedSea ? 1.05+((waterSeed>>21)%36)*.01 : 1.40)*neck;
            const double center = contact.lakeReach * (.36 + (waterSeed % 21)*.01);
            const double angle = .23 * (static_cast<int>((waterSeed >> 10)%7)-3);
            const MapGenLandformOutline::OutlineField wetField(1.22,1.22,angle,(waterSeed >> 16)%8,waterSeed);
            const int reach = contact.lakeReach;
            const auto wetFootprint = [&](double scale) -> std::vector<XY> {
                std::vector<XY> footprint;
                const int lateral = static_cast<int>(std::ceil(2*neck*scale));
                for (int depth=1; depth<=reach*scale; ++depth) {
                    const auto mid = advance(wet,dir^2,depth);
                    for (int u=-lateral; u<=lateral; ++u) {
                        const double x = u/scale, y = depth/scale;
                        const bool neckRow = depth <= (shapedSea ? 2 : 3)
                            && std::abs(u-neckCenter(depth)) < scale*neckWidth(depth);
                        const double detail = MapGenLandformOutline::BankDetail(u,depth,.62,waterSeed,variation);
                        if (!neckRow && wetField.Score(x/widthScale,(y-center)/depthScale,-detail/widthScale) > 1.) continue;
                        const auto at = advance(mid,alongBank,u);
                        const int surface = surfaceAt(at,contact.datum);
                        // The neck can straddle the original shore images.
                        // Beyond the seam every selected cell must belong to
                        // this lake. Fit the full field at a smaller scale
                        // if it reaches an island or the opposite shore.
                        if (!(surface == 2 && source(at) == code)
                            && !(depth <= 3 && surface == 3 && WetAt(original,at,contact.datum))) return {};
                        if (!usable(at)) return {};
                        footprint.push_back(at);
                    }
                }
                return footprint;
            };
            bool fitted = false;
            for (double scale : {1.,.83,.67}) {
                if (reach*scale < contact.minimumLakeDepth+2) break;
                const auto footprint = wetFootprint(scale);
                if (footprint.empty()) continue;
                contact.lakeReach = static_cast<int>(reach*scale);
                contact.outline.insert(contact.outline.end(),footprint.begin(),footprint.end());
                fitted = true;
                break;
            }
            if (!fitted) return false;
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
        bool aboveFall = false;
        unsigned rank = 0;
    };
    const auto planBridgeCrossing = [&](Candidate& candidate) {
        auto& a = candidate.banks[0];
        auto& b = candidate.banks[1];
        if (a.intoX != -b.intoX || a.intoY != -b.intoY) return;
        const int frontIndex = a.intoX + a.intoY > 0 ? 0 : 1;
        const auto& front = candidate.banks[frontIndex];
        const auto& back = candidate.banks[frontIndex ^ 1];
        const bool alongX = front.intoX != 0;
        const auto normal = [alongX](XY at) { return alongX ? at.first : at.second; };
        const auto tangent = [alongX](XY at) { return alongX ? at.second : at.first; };
        const auto at = [alongX](int depth, int line) {
            return alongX ? XY{depth, line} : XY{line, depth};
        };
        std::array<std::map<int, int>, 2> edges;
        for (int bank = 0; bank < 2; ++bank) {
            const auto& contact = candidate.banks[bank];
            if (contact.bendStation < 0) {
                for (const auto xy : contact.bankEdges) edges[bank].emplace(tangent(xy),normal(xy));
            } else {
                // Use only the cardinal leg which faces the other head.
                // The turn remains within the valley's waterward contour.
                for (const auto& section : contact.riverSections) if (section.outward == candidate.dirs[bank]) {
                    const auto xy = StationPoint(section,section.toBank);
                    edges[bank].emplace(tangent(xy),normal(xy));
                }
            }
        }
        const auto usableWall = [&](const Contact& bank, const std::map<int, int>& edge,
                                    int depth, int line, int direction) {
            int score = 0, wetLanes = 0;
            for (int lane = 0; lane < 5; ++lane) {
                const auto shore = edge.find(line + lane);
                if (shore == edge.end() || std::abs(shore->second - depth) > ShoreAdjustment + 1) return -1;
                const XY upper = at(depth, line + lane);
                const XY toe = at(depth + direction, line + lane);
                const int surface = surfaceAt(upper, bank.datum);
                if (!surface || surface == 2 || !RiverBedAt(original, toe, bank.datum)) return -1;
                wetLanes += WetAt(original, toe, bank.datum);
                score += std::abs(shore->second - depth) + 2 * WetAt(original, upper, bank.datum);
            }
            if (wetLanes < 2) return -1;
            for (int lane = 1; lane <= 3; ++lane) for (int row = 1; row <= bridgeRows; ++row) {
                const auto xy = at(depth - direction * row, line + lane);
                if (!usable(xy) || !surfaceAt(xy, bank.datum) || RiverBedAt(original, xy, bank.datum))
                    return -1;
            }
            return score;
        };
        // Select a common transverse window while both banks can move.
        // The three approach lanes sit inside a five-cell native cliff head.
        int best = (std::numeric_limits<int>::max)();
        for (const auto& edge : edges[frontIndex]) {
            const int line = edge.first;
            const auto other = edges[frontIndex ^ 1].find(line);
            if (other == edges[frontIndex ^ 1].end()) continue;
            for (int frontDepth = edge.second - 2; frontDepth <= edge.second + 2; ++frontDepth) {
                const int firstCost = usableWall(front, edges[frontIndex], frontDepth, line, 1);
                if (firstCost < 0) continue;
                for (int rearDepth = other->second - 2; rearDepth <= other->second + 2; ++rearDepth) {
                    const int deck = rearDepth - frontDepth - 3;
                    if (deck < 1 || deck > MapGenWoodBridges::MaxOverlayCells) continue;
                    const int lastCost = usableWall(back, edges[frontIndex ^ 1], rearDepth, line, -1);
                    if (lastCost < 0) continue;
                    const int center = tangent(candidate.edges[frontIndex]);
                    const int rank = 3 * (firstCost + lastCost) + std::abs(line + 2 - center);
                    if (rank >= best) continue;
                    best = rank;
                    candidate.banks[frontIndex].bridgeWall = at(frontDepth, line);
                    candidate.banks[frontIndex ^ 1].bridgeWall = at(rearDepth, line);
                }
            }
        }
    };
    std::vector<Candidate> valleys, tributaryBanks, lakes;
    const auto courseStations = [&](size_t river) -> const std::vector<XY>& {
        return river < riverCourses_.size() ? riverCourses_[river].stations
            : tributaryCourses_[river - riverCourses_.size()];
    };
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
        // A course station is one step along the river. Keep the full
        // surveyed bank as context and cap the accepted continuous arc.
        const size_t maximumReach = path.size()*7/10;
        if (maximumReach < MinimumBankLength) continue;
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
            if (wet.datum >= 0 || !narrowRiver) return wet;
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
                                      int length, int turn) {
            Candidate candidate;
            candidate.code = source(path[i]);
            const auto sectionAt = [&](size_t j) -> const Section& {
                return turn < 0 ? sections[axis][j] : localSections[j];
            };
            const auto& anchor = sectionAt(i);
            const int datum = anchor.datum;
            if (candidate.code <= 0) candidate.code = source(anchor.center);
            std::set<XY> channelArea;
            int straight = 0, bridgeFrontage = 0;
            const Section* previous = nullptr;
            for (size_t j = begin; j <= end; ++j) {
                const auto& section = sectionAt(j);
                const auto& edges = section.edges;
                const int extent = (std::max)(std::abs(edges[0].first - edges[1].first),
                                              std::abs(edges[0].second - edges[1].second));
                if (bridgeRows > 0 && section.outward < 4
                    && extent <= MapGenWoodBridges::MaxOverlayCells) {
                    // Look for the few adjacent stations that a native head
                    // needs on each side. A bend elsewhere on the reach is
                    // still welcome. Repeated river samples count only once.
                    if (!previous || previous->edges != edges) {
                        XY step{};
                        if (previous)
                            step = {edges[0].first - previous->edges[0].first, edges[0].second - previous->edges[0].second};
                        const bool follows = previous && previous->outward == section.outward
                            && std::abs(step.first) + std::abs(step.second) == 1
                            && step.first * SectionX[section.outward] + step.second * SectionY[section.outward] == 0
                            && edges[1] == XY{previous->edges[1].first + step.first, previous->edges[1].second + step.second};
                        straight = follows ? straight + 1 : 1;
                    }
                    bridgeFrontage = (std::max)(bridgeFrontage, straight);
                    previous = &section;
                } else {
                    straight = 0;
                    previous = nullptr;
                }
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
                // Keep the full reach as placement context. The limit is
                // on the completed wet arc between two native junctions.
                plan.maximumBankSpan = static_cast<int>(maximumReach);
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
                if (makeContact(plan, candidate.edges[bank], anchorOut, candidate.code, false)) {
                    fit = true;
                }
                else { plan.dryCore.clear(); plan.outline.clear(); }
            }
            if (!fit && !tributary) return;
            if (bridgeRows > 0 && (turn < 0 || (anchor.outward < 4 && bridgeFrontage >= 5))
                && !candidate.banks[0].dryCore.empty() && !candidate.banks[1].dryCore.empty())
                planBridgeCrossing(candidate);
            int centerDrift = 0;
            if (narrowRiver && turn < 0 && IsNarrowBank(candidate.banks[0])) {
                for (size_t j = begin + 1; j <= end; ++j)
                    centerDrift += axis ? std::abs(path[j].first - path[j - 1].first)
                                        : std::abs(path[j].second - path[j - 1].second);
            }
            candidate.length = 32 * length - 3 * lateralDrift - 18 * centerDrift;
            if (!tributary && turn < 0 && candidate.banks[0].bridgeWall.first >= 0) {
                const auto crossing = riverCourses_[river].bridgeReach;
                if (crossing.first >= 0) {
                    const auto wall = candidate.banks[0].bridgeWall;
                    const int along = candidate.banks[0].intoX ? std::abs(wall.second + 2 - crossing.second)
                                                               : std::abs(wall.first + 2 - crossing.first);
                    if (along <= 2) candidate.length += 32 * 12;
                }
            }
            if (bridgeFrontage >= 5 && !candidate.banks[0].dryCore.empty() && !candidate.banks[1].dryCore.empty())
                candidate.length += 32 * 6;
            candidate.rank = CoordHash(path[i].first, path[i].second, seed);
            candidate.aboveFall = waterfallHeadwaters.count(path[i]) != 0;
            if (tributary) tributaryBanks.push_back(candidate);
            if (fit) valleys.push_back(std::move(candidate));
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
            const bool tightReach = narrowRiver && width + 1 <= NarrowRiverBedWidth;
            const auto inRun = [&](size_t j) {
                if (course[j].datum != datum) return false;
                if (tightReach)
                    return std::abs(across(course[j].center) - across(course[i].center)) <= 3;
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
            while (begin > 0 && suitable(begin-1,approach,datum,code)) --begin;
            while (end+1 < path.size() && suitable(end+1,departure,datum,code)) ++end;
            if (i - begin < 4 || end - i < 4 || end - begin <= bestEnd - bestStart) continue;
            bestTurn = i; bestStart = begin; bestEnd = end;
        }
        if (bestTurn && bestEnd - bestStart + 1 >= LongBankLength) {
            // Pick a cardinal section on the exit leg. Its highland can
            // extend toward the turn from outside the convergence of the two
            // shore fragments at the apex.
            const size_t coreSetback = LongBankLength / 2;
            size_t anchor = bestTurn + (std::min)(coreSetback, (bestEnd - bestTurn) / 2);
            while (anchor < bestEnd && localSections[anchor].outward >= 4) ++anchor;
            if (localSections[anchor].outward < 4) {
                const int length = static_cast<int>(bestEnd - bestStart + 1);
                DiagLog("PLATEAU-RIVER bend river=%zu station=%zu anchor=%zu reach=%zu..%zu",
                        river, bestTurn, anchor, bestStart, bestEnd);
                addCandidate(anchor, bestStart, bestEnd, 0, 1, length, static_cast<int>(bestTurn));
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
                if (code <= 0 || (sea ? !highWater && !islandCoasts : riverSources.count(code) != 0)) continue;
                if (surfaceAt(water, p.datum) != 2 || source(water) != code
                    || surfaceAt(advance(water, dir ^ 2, 2), p.datum) != 2) continue;
                Candidate c;
                auto& plan = c.banks[0];
                plan.shore = {p.x, p.y};
                plan.datum = p.datum;
                plan.lakeSeed = water;
                c.edges[0] = edge;
                c.dirs[0] = dir;
                c.code = code;
                if (!makeContact(plan, edge, dir, code, false)) continue;
                const int island = sea && islandCoasts ? SourceIslandAt(plan.core,0) : 0;
                const bool primary = island && std::find(primaryIslandIds_.begin(),primaryIslandIds_.end(),island)
                    != primaryIslandIds_.end();
                if (sea && islandCoasts && !primary) continue;
                if (highWater && !primary && !mainland[cellIndex(plan.core)]) continue;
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
        if (quota >= 2) {
            const auto sharedReach = [&](const Candidate& c) {
                return paired(c) ? (std::min)({c.banks[0].bankSpan,c.banks[1].bankSpan,
                    c.banks[0].OverlapWith(c.banks[1])}) : 0;
            };
            const int aSpan = sharedReach(a), bSpan = sharedReach(b);
            if (aSpan != bSpan) return aSpan > bSpan;
        }
        if (a.aboveFall != b.aboveFall) return a.aboveFall;
        // A straight projection can contain more stations even when it cuts
        // across the turn. Give the eligible same-bend pair a chance first.
        if (pairedTurnA != pairedTurnB) return pairedTurnA;
        if (quota >= 2 && paired(a) != paired(b)) return paired(a);
        if ((a.banks[0].bridgeWall.first >= 0) != (b.banks[0].bridgeWall.first >= 0))
            return a.banks[0].bridgeWall.first >= 0;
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
        // Island coast remains exposed to the sea even at a low water
        // slider value. Put longer measured shore runs ahead of short
        // pieces that leave little room for two native return joints.
        if ((highWater || islandCoasts) && a.frontage != b.frontage) return a.frontage > b.frontage;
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
    std::set<std::vector<int>> failedLocalFits;
    const auto fit = [&](PlateauWaterContact& plan, const std::vector<Contact>* preceding = nullptr) {
        if (plan.dryCore.empty()) return false;
        const auto& banks = preceding ? *preceding : plateauWaterContacts_;
        if (plan.river >= 0) {
            if (!BuildCoastalCliffs(1,-1,-1,0,nullptr,nullptr,&plan,nullptr,&original,nullptr,&audit,&banks,
                CoastalContactPass::PlanRiverJunctions)) return false;
            // Freeze the selected waterward arc and both joints. Close the
            // dry return on this same height draft before the outline can
            // lose its working space to another plateau or road grade.
            return BuildCoastalCliffs(1,-1,-1,0,nullptr,nullptr,&plan,nullptr,&original,nullptr,nullptr,&banks) != 0;
        }
        const bool cleanDraft = plan.edits.empty();
        auto key = cleanDraft ? WaterContactFitKey(plan,banks) : std::vector<int>{};
        if (cleanDraft && failedLocalFits.count(key)) return false;
        MapGenTiming::Steps timing("water-contact-fits", ++fitAttempts);
        DiagLog("PLATEAU-CONTACT proposal river=%d station=%d bank=%d z=%d core=%d,%d shore=%d,%d dry=%zu planned=%zu",
            plan.river, plan.station, plan.bank, plan.datum, plan.core.first, plan.core.second,
            plan.shore.first, plan.shore.second, plan.dryCore.size(), plan.outline.size());
        const auto first = plan.riverSections.empty() ? plan.lakeSeed : plan.riverSections.front().center;
        const auto last = plan.riverSections.empty() ? plan.lakeSeed : plan.riverSections.back().center;
        DiagLog("PLATEAU-CONTACT reach lake=%d stations=%zu edges=%zu bank-run=%d,%d..%d,%d",
            plan.lakeReach, plan.riverSections.size(), plan.bankEdges.size(),
            first.first, first.second, last.first, last.second);
        if (plan.bridgeWall.first >= 0)
            DiagLog("PLATEAU-CONTACT planned bridge wall=%d,%d", plan.bridgeWall.first, plan.bridgeWall.second);
        const auto started = GetTickCount64();
        bool reachedWholeMapProof = false;
        const auto* baseProof = banks.empty() ? &audit : nullptr;
        const bool fitted = BuildCoastalCliffs(1, -1, -1, 0, nullptr, nullptr, &plan, nullptr, &original,
            &reachedWholeMapProof,baseProof,&banks) != 0;
        if (cleanDraft && !fitted && !reachedWholeMapProof) failedLocalFits.insert(std::move(key));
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
    // Reuse a lake or sea fit whose original shoreline is still isolated.
    using IsolatedFits = std::map<const Contact*, std::map<std::pair<int, int>, Contact>>;
    IsolatedFits isolatedFits;
    const auto readIsolatedFit = [&](IsolatedFits& isolated, const Contact& bank,
        std::pair<int,int> footprint, const auto& solve) -> const Contact& {
        auto& fits = isolated[&bank];
        auto found = fits.find(footprint);
        if (found == fits.end()) found = fits.emplace(footprint, solve()).first;
        else DiagLog("PLATEAU-CONTACT reused isolated fit river=%d station=%d bank=%d width=%d reach=%d fitted=%d",
            bank.river, bank.station, bank.bank, footprint.first, footprint.second, !found->second.edits.empty());
        return found->second;
    };
    const auto placeBank = [&](const Contact& bank, std::pair<int, int> footprint, const auto& solve) {
        if (!plateauWaterContacts_.empty()) {
            auto plan = solve();
            return !plan.edits.empty() && accept(std::move(plan));
        }
        const auto& plan = readIsolatedFit(isolatedFits,bank,footprint,solve);
        return !plan.edits.empty() && accept(plan);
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
    const auto surveyForkBank = [&] {
        struct Wrap {
            const Contact* trunk;
            const Contact* branch;
            XY core;
            int score;
        };
        std::vector<Wrap> choices;
        for (const auto& trunk : valleys) for (const auto& branch : tributaryBanks) {
            if (trunk.banks[0].river >= static_cast<int>(riverCourses_.size())
                || trunk.code != branch.code || trunk.code <= 0) continue;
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
                const auto* core = qualifiedAt(mid);
                if (!core || core->base != first.datum) continue;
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
            const auto field = PlateauContour(radius, radius, 1, qualifiedAt(core)->rank);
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
            if (fit(plan)) return accept(std::move(plan));
        }
        return false;
    };
    const auto fitCompact = [&](const Candidate& candidate, int bank, int extraWidth, int deepReach,
        const std::vector<Contact>* preceding = nullptr) -> Contact {
        auto plan = candidate.banks[bank];
        if (plan.bendStation >= 0) return {};
        auto edge = candidate.edges[bank];
        if (plan.river >= 0) {
            const auto axis = [&](XY at) { return plan.intoX ? at.second : at.first; };
            if (plan.bridgeWall.first >= 0) {
                // Give a nearby head window the center of the short collar.
                // Keep the original reach when the window belongs to a
                // different river bend or would move the collar too far.
                const int center = axis(plan.bridgeWall) + 2;
                const auto station = std::min_element(plan.riverSections.begin(), plan.riverSections.end(),
                    [&](const Contact::RiverSection& a, const Contact::RiverSection& b) {
                        return std::abs(axis(a.center) - center) < std::abs(axis(b.center) - center);
                    });
                const auto oppositeWall = candidate.banks[bank ^ 1].bridgeWall;
                const int span = (oppositeWall.first - plan.bridgeWall.first) * plan.intoX
                    + (oppositeWall.second - plan.bridgeWall.second) * plan.intoY - 3;
                const bool reachesWindow = station != plan.riverSections.end() && std::abs(axis(station->center) - center) <= 1
                    && span >= 8 && span <= MapGenWoodBridges::MaxOverlayCells / 2
                    && std::abs(station->station - plan.station) <= 3;
                const auto shore = reachesWindow ? shoreOwner.find(StationPoint(*station, station->toBank)) : shoreOwner.end();
                if (shore != shoreOwner.end()) {
                    edge = shore->first;
                    const auto& owner = audit.pieces[shore->second];
                    plan.station = station->station;
                    plan.shore = {owner.x, owner.y};
                }
            }
            // Search the exact joints near the station if the whole reach
            // had no pair of compatible termini. This is a fallback search
            // window, not a limit on the normal reach or the fitted contour.
            const auto& path = courseStations(plan.river);
            const int look = MinimumBankLength / 2 + 2;
            const int first = (std::max)(0, plan.station - look);
            const int last = (std::min)(static_cast<int>(path.size()) - 1, plan.station + look);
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
        if (!makeContact(plan, edge, candidate.dirs[bank], candidate.code, true, extraWidth, deepReach)) return {};
        if (!fit(plan, preceding)) return {};
        return plan;
    };
    const auto compact = [&](const Candidate& candidate, int bank, int extraWidth = 0, int deepReach = 0) {
        return placeBank(candidate.banks[bank], {extraWidth, deepReach}, [&] {
            return fitCompact(candidate, bank, extraWidth, deepReach);
        });
    };
    std::vector<size_t> finalists;
    const size_t shortlist = (std::max)(3, (quota + 1) / 2);
    for (size_t i = 0; i < valleys.size() && finalists.size() < shortlist; ++i) {
        const auto& bank = valleys[i].banks[0];
        // Leave one chance for an ordinary reach if the higher shelf has
        // no pair of compatible native termini.
        if (finalists.size() + 1 == shortlist && valleys[i].aboveFall
            && valleys[finalists.front()].aboveFall) continue;
        // Neighbouring centers with the same banks share most of their
        // native joints. Give the shortlist distinct reaches before trying
        // a different footprint on a bank that has already been selected.
        if (std::any_of(finalists.begin(), finalists.end(), [&](size_t index) {
            const auto& other = valleys[index].banks[0];
            return bank.river == other.river && bank.datum == other.datum && bank.bendStation == other.bendStation
                && bank.intoX == other.intoX && bank.intoY == other.intoY
                && std::abs(bank.station - other.station) < MinimumBankLength;
        })) continue;
        finalists.push_back(i);
    }
    {
        const int valleyQuota = lakes.empty() ? quota : quota-(std::max)(1,quota/4);
        std::set<std::tuple<int,int,int,int,int,int>> surveyed;
        const auto survey = [&](const Candidate& candidate) {
            std::vector<Contact> selected;
            const int front = candidate.banks[0].intoX+candidate.banks[0].intoY > 0 ? 0 : 1;
            for (int side : {front,front^1}) {
                auto plan = candidate.banks[side];
                if (built+static_cast<int>(selected.size()) >= valleyQuota || plan.dryCore.empty()) continue;
                const auto& reach = plan.riverSections;
                if (!surveyed.emplace(plan.river,plan.datum,plan.intoX,plan.intoY,
                    reach.front().station,reach.back().station).second) continue;
                // Ends on the same side of this reach are alternatives.
                // Once selected, the two banks reserve their own footprint.
                if (std::any_of(plateauWaterContacts_.begin(),plateauWaterContacts_.end(),[&](const Contact& prior) {
                    return plan.bank == prior.bank && plan.OverlapWith(prior) >= MinimumBankLength;
                })) continue;
                auto preceding = plateauWaterContacts_;
                if (!selected.empty()) preceding.push_back(selected.front());
                if (!fit(plan,&preceding) && plan.bendStation < 0)
                    plan = fitCompact(candidate,side,0,0,&preceding);
                if (!plan.edits.empty() && !plan.AwaitsRiverContour()) selected.push_back(std::move(plan));
            }
            return selected;
        };
        std::vector<Contact> single;
        for (const auto id : finalists) {
            const auto& candidate = valleys[id];
            if (!valleyQuota) break;
            auto selected = survey(candidate);
            if (selected.size() == 2) {
                for (auto& bank : selected) accept(std::move(bank));
                break;
            }
            if (!selected.empty() && (single.empty() || selected.front().bankSpan > single.front().bankSpan))
                single = std::move(selected);
        }
        if (!built && !single.empty()) accept(std::move(single.front()));
        planner.Mark("plan-first-valley-junctions");
        for (const auto id : finalists) {
            if (built >= valleyQuota) break;
            for (auto& bank : survey(valleys[id])) accept(std::move(bank));
        }
        planner.Mark("plan-valley-junctions");
        if (!built && valleyQuota && !tributaryBanks.empty()) {
            surveyForkBank();
            planner.Mark("survey-fork-bank");
        }
    }
    // Count independent frontages that have already passed the dry/wet
    // survey. Several proposals for one bank belong to the same allowance.
    constexpr int frontageSpacing = 32;
    std::set<XY> shoreSectors;
    for (const auto& candidate : lakes) {
        if (candidate.frontage < MinimumBankLength) continue;
        const auto at = candidate.banks[0].shore;
        shoreSectors.emplace(at.first / frontageSpacing, at.second / frontageSpacing);
    }
    const int shoreLimit = (std::min)(quota, (std::max)(2,
        built + (static_cast<int>(shoreSectors.size()) + 1) / 2));
    DiagLog("PLATEAU-CONTACT shore-sectors=%zu target=%d existing=%d",shoreSectors.size(),shoreLimit,built);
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
        std::vector<const Contact*> wideSeaBanks;
        bool covered = highWater && reachesCoverage();
        int deepAttempts = 0;
        const int searchBudget = (std::max)(highWater ? 12 : 4, 3 * (shoreLimit - built));
        const auto canAdd = [&](const Candidate& candidate) {
            const auto& plan = candidate.banks[0];
            const bool additional = built >= 2 || built > riverContacts;
            return !additional || (candidate.frontage >= MinimumBankLength
                && std::none_of(plateauWaterContacts_.begin(), plateauWaterContacts_.end(), [&](const Contact& previous) {
                    const int separation = std::clamp((candidate.frontage + previous.bankSpan) / 2, 20, 36);
                    return (std::max)(std::abs(previous.shore.first - plan.shore.first),
                        std::abs(previous.shore.second - plan.shore.second)) < separation;
                }));
        };
        const auto wide = [&](const Candidate& candidate) {
            const auto& plan = candidate.banks[0];
            if (islandCoasts && !highWater && candidate.code == seaWaterCode_) {
                const bool sameReach = std::any_of(wideSeaBanks.begin(),wideSeaBanks.end(),[&](const Contact* prior) {
                    return prior->intoX == plan.intoX && prior->intoY == plan.intoY && prior->datum == plan.datum
                        && std::abs(prior->shore.first-plan.shore.first) + std::abs(prior->shore.second-plan.shore.second)
                            < MinimumBankLength;
                });
                // Both passes share the same native shoulders on a short
                // reach. An adjacent site can still try its compact fit.
                if (sameReach) return false;
                wideSeaBanks.push_back(&plan);
            }
            return compact(candidate, 0, (std::max)(2, (std::min)(9, candidate.frontage / 2 - 5)));
        };
        const auto fallback = [&](const Candidate& candidate) {
            return (candidate.code != seaWaterCode_ && placeFullBank(candidate.banks[0])) || compact(candidate, 0);
        };
        const auto canSurvey = [&] {
            return built < shoreLimit && !covered && static_cast<int>(tried.size()) < searchBudget;
        };
        const auto surveyShore = [&](const Candidate& candidate) {
            if (!canAdd(candidate)) return false;
            const auto& plan = candidate.banks[0];
            if (std::any_of(tried.begin(), tried.end(), [&](XY shore) {
                return std::abs(shore.first - plan.shore.first) + std::abs(shore.second - plan.shore.second)
                    < (highWater ? 15 : 6);
            })) return false;
            tried.push_back(plan.shore);
            const bool tryDeep = candidate.deepReach && deepAttempts < 3;
            bool accepted = false;
            if (tryDeep) {
                ++deepAttempts;
                accepted = compact(candidate, 0, 2, candidate.deepReach);
                if (accepted) deepAttempts = 3;
            }
            const bool broadShore = highWater || candidate.code == seaWaterCode_;
            if (!broadShore) {
                if (!accepted) fallback(candidate);
                return true;
            }
            if (!tryDeep) accepted = wide(candidate);
            if (accepted) covered = highWater && reachesCoverage();
            else lakeRetries.push_back({&candidate, tryDeep});
            return true;
        };
        std::set<XY> offeredSeaSectors;
        std::vector<const Candidate*> nearbySeaCandidates;
        for (const auto& candidate : lakes) {
            if (!canSurvey()) break;
            if (!islandCoasts || highWater || candidate.code != seaWaterCode_) {
                surveyShore(candidate);
                continue;
            }
            // Nearby headlands compete for the same shoulder. Give each
            // section of sea coast a first trial, then return to neighboring
            // sites if independent fits left part of the quota open.
            const auto [x,y] = candidate.banks[0].shore;
            const XY sector{x/frontageSpacing,y/frontageSpacing};
            if (offeredSeaSectors.count(sector)) nearbySeaCandidates.push_back(&candidate);
            else if (surveyShore(candidate)) offeredSeaSectors.insert(sector);
        }
        for (const auto* candidate : nearbySeaCandidates) {
            if (!canSurvey()) break;
            surveyShore(*candidate);
        }
        planner.Mark("fit-lake-first-pass");
        // A failed headland already consumed a complete contour search.
        // Give independent stretches one chance before trying other widths
        // at that same shore. Stop when the original coverage goal is met.
        for (const auto& retry : lakeRetries) {
            if (built >= shoreLimit || covered) break;
            const auto& candidate = *retry.candidate;
            if (!canAdd(candidate)) continue;
            if ((retry.tryWide && wide(candidate)) || fallback(candidate)) covered = highWater && reachesCoverage();
        }
        if (highWater && !covered && built < shoreLimit) {
            // A compact, curved headland covers less shore than a single
            // long arm. Fill gaps with independent short wall fits on still
            // unused shore sectors.
            std::set<XY> surveyed;
            int remaining = 2 * (shoreLimit - built);
            for (const auto& candidate : lakes) {
                if (!remaining || built >= shoreLimit || covered) break;
                const auto shore = candidate.banks[0].shore;
                if (candidate.frontage < MinimumBankLength || !canAdd(candidate)
                    || std::any_of(tried.begin(), tried.end(), [&](XY at) {
                        return std::abs(at.first - shore.first) + std::abs(at.second - shore.second) < MinimumBankLength;
                    })) continue;
                if (!surveyed.emplace(shore.first / frontageSpacing, shore.second / frontageSpacing).second) continue;
                --remaining;
                if (wide(candidate)) covered = reachesCoverage();
            }
        }
        planner.Mark("fit-lake-alternates");
    }
    if (built) {
        const int side = size_.workSide;
        plateauWaterContactCells_.assign(static_cast<size_t>(side) * side, 0);
        for (const auto& plan : plateauWaterContacts_) ReservePlateauWaterContactFootprint(plan);
    }
    planner.Mark("reserve-fitted-contacts");
    return built;
}

void RandomMapGenerator::PrepareWetCliffHandoff()
{
    using namespace MapGenConnections;
    if (std::none_of(plateauWaterContacts_.begin(),plateauWaterContacts_.end(),[](const Contact& plan) {
        return plan.HasRiverJunctions() && !plan.waterwardArc.empty() && plan.dryGrade.empty();
    })) return;
    const auto original = CaptureTerrainConnections(false,false);
    // The coastal fit proves the river and its shore joints. Only its
    // waterward arc owns wall images in the regional layout. The ordinary
    // contour pass reads the dry height field after all plateaus are planned.
    for (auto& plan : plateauWaterContacts_) {
        if (!plan.HasRiverJunctions() || plan.waterwardArc.empty() || !plan.dryGrade.empty()) continue;
        const auto isShore = [&](const Cell& cell) {
            const auto shape = original.shapes.find(cell.tile);
            return shape != original.shapes.end() && shape->second.kind == Kind::Shore;
        };
        std::set<XY> wetFrames;
        std::vector<Placement> wetWall;
        std::set<XY> replacedShore;
        for (const auto& edit : plan.edits)
            if (isShore(edit.original)) replacedShore.insert(edit.at);
        for (const auto& [piece, entry] : plan.waterwardArc)
            for (const auto& frame : original.shapes.at(piece.tile).frames)
                wetFrames.emplace(piece.x+frame.x,piece.y+frame.y);
        for (const auto& piece : plan.wall) {
            const auto& shape = original.shapes.at(piece.tile);
            if (shape.kind != Kind::WaterCliff && std::none_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& frame) {
                const XY at{piece.x+frame.x,piece.y+frame.y};
                return wetFrames.count(at) || replacedShore.count(at);
            })) continue;
            wetWall.push_back(piece);
            for (const auto& frame : shape.frames) wetFrames.emplace(piece.x+frame.x,piece.y+frame.y);
        }
        std::set<XY> waterEdits;
        for (const auto& edit : plan.edits) {
            // Removing a shore image also clears its dry subtiles. Those
            // edits belong to the wet assembly even when their result is ground.
            if (wetFrames.count(edit.at) || isShore(edit.result) || replacedShore.count(edit.at)
                || IsWetSurface(original,edit.result) || IsWetSurface(original,edit.original)) waterEdits.insert(edit.at);
        }
        for (const auto& edit : plan.edits) {
            if (edit.result.level != plan.datum+4 || original.shapes.count(edit.result.tile)) continue;
            const auto [x,y] = edit.at;
            // Sparse native corners have a plain high cell in their hole.
            // Keep that approved surface with the fixed waterward image.
            for (int dy=-1; dy<=1; ++dy) for (int dx=-1; dx<=1; ++dx)
                if (wetFrames.count({x+dx,y+dy})) waterEdits.insert(edit.at);
        }
        // Recover the validated landward high plane from the floor and
        // raised frames of the fit. Native dry images themselves are free
        // to change when this plane joins another planned plateau.
        for (const auto& edit : plan.edits) {
            if (edit.result.level != plan.datum+4 || waterEdits.count(edit.at)) continue;
            if (Surface(original,edit.at,plan.datum) == 1) plan.dryGrade.push_back(edit.at);
        }
        plan.edits.erase(std::remove_if(plan.edits.begin(),plan.edits.end(),[&](const auto& edit) {
            return !waterEdits.count(edit.at);
        }),plan.edits.end());
        plan.wall = std::move(wetWall);
    }
    if (std::any_of(plateauWaterContacts_.begin(),plateauWaterContacts_.end(),
        [](const Contact& plan) { return !plan.dryGrade.empty(); })) {
        // Later banks were proved against earlier drafts. Rebase their
        // prerequisites onto the retained wet edits after freeing inland art.
        std::map<XY,Cell> published;
        for (auto& plan : plateauWaterContacts_) for (auto& edit : plan.edits) {
            const auto previous = published.find(edit.at);
            edit.original = previous == published.end() ? original.cells.at(edit.at) : previous->second;
            published.insert_or_assign(edit.at,edit.result);
        }
    }
    plateauWaterContactCells_.assign(GetWorkCellCount(),0);
    for (const auto& plan : plateauWaterContacts_) ReservePlateauWaterContactFootprint(plan);
}

namespace
{
    // Cliff styling compacts adjacent strips into larger TMP images. Track
    // the retained wall's physical frames and prove its current port path.
    struct NativeWallGraph {
        std::unordered_map<Key, std::vector<std::pair<size_t, Port>>, CoastalPortHash> ports;
        std::unordered_map<size_t, size_t> rampMates;
    };

    NativeWallGraph NativeWallsAt(const Snapshot& scene, const std::vector<Placement>& images, int datum)
    {
        NativeWallGraph graph;
        for (size_t i = 0; i < images.size(); ++i) {
            const auto& piece = images[i];
            if (!piece.complete || piece.datum != datum) continue;
            const auto& shape = scene.shapes.at(piece.tile);
            for (const auto& port : shape.ports) if (port.domain == Domain::Cliff)
                graph.ports[KeyOf(At(piece, port))].emplace_back(i,port);
        }
        // Follow the installed tread. A template cannot describe all
        // offsets, elbows, or equivalent slope art added by later writers.
        for (const auto [a,b] : NativeRampPairs(scene,images,datum)) {
            graph.rampMates.emplace(a,b);
            graph.rampMates.emplace(b,a);
        }
        return graph;
    }

    bool HasOrdinaryWallToWater(const Snapshot& scene, const std::vector<Placement>& images, const Contact& contact,
                                std::map<int,NativeWallGraph>& wallGraphs)
    {
        const auto wetFrames = ContactWallFrames(scene, contact.wall);
        std::set<XY> retainedFrames;
        for (const auto& retained : contact.ordinaryWall) {
            const auto& oldFrames = scene.shapes.at(retained.tile).frames;
            const bool sameWall = std::all_of(oldFrames.begin(), oldFrames.end(), [&](const Frame& old) {
                const XY at{retained.x + old.x, retained.y + old.y};
                const auto cell = scene.cells.find(at);
                if (cell == scene.cells.end() || cell->second.level != contact.datum + old.z) return false;
                const auto art = scene.shapes.find(cell->second.tile);
                if (art == scene.shapes.end()) return false;
                const auto* frame = FrameAt(art->second, cell->second.sub);
                if (!frame || frame->z != old.z || frame->ramp != old.ramp) return false;
                if (art->second.kind == Kind::Cliff) return frame->terrain == old.terrain;
                // A complete head can replace the shared native wall where a
                // river contact was fused. Its height and actual lateral
                // ports must still carry that wall through to the river.
                return contact.river >= 0 && art->second.kind == Kind::HighBridge
                    && art->second.slot <= 6 && wetFrames.count(at);
            });
            if (sameWall)
                for (const auto& frame : oldFrames)
                    retainedFrames.emplace(retained.x + frame.x, retained.y + frame.y);
        }
        if (retainedFrames.empty()) return false;
        auto cached = wallGraphs.find(contact.datum);
        if (cached == wallGraphs.end())
            cached = wallGraphs.emplace(contact.datum,NativeWallsAt(scene,images,contact.datum)).first;
        const auto& graph = cached->second;
        std::vector<size_t> queue;
        std::vector<uint8_t> seen(images.size());
        const auto visit = [&](size_t i) {
            if (seen[i]) return;
            seen[i] = 1;
            queue.push_back(i);
        };
        // Each retained frame identifies its native owner. Locate that
        // owner in the audit's sorted anchors rather than scanning every
        // dry wall in the map for each water contact.
        for (const auto at : retainedFrames) {
            const auto& cell = scene.cells.at(at);
            const auto& art = scene.shapes.at(cell.tile);
            const auto* frame = FrameAt(art,cell.sub);
            if (!frame) continue;
            const auto key = std::make_tuple(at.first-frame->x,at.second-frame->y,cell.tile);
            const auto owner = std::lower_bound(images.begin(),images.end(),key,
                [](const Placement& piece,const auto& anchor) { return std::tie(piece.x,piece.y,piece.tile) < anchor; });
            if (owner != images.end() && std::tie(owner->x,owner->y,owner->tile) == key
                && owner->complete && owner->datum == contact.datum) visit(owner-images.begin());
        }
        std::set<XY> reachedBank;
        for (size_t n = 0; n < queue.size(); ++n) {
            const auto mate = graph.rampMates.find(queue[n]);
            if (mate != graph.rampMates.end()) visit(mate->second);
            const auto& piece = images[queue[n]];
            const auto& shape = scene.shapes.at(piece.tile);
            for (const auto& frame : shape.frames) {
                const XY at{piece.x + frame.x, piece.y + frame.y};
                if (!wetFrames.count(at)) continue;
                if (contact.river < 0 && shape.kind == Kind::WaterCliff) return true;
                if (contact.river >= 0) reachedBank.insert(at);
            }
            for (const auto& port : shape.ports) if (port.domain == Domain::Cliff) {
                const auto neighbors = graph.ports.find(KeyOf(Across(At(piece, port))));
                if (neighbors == graph.ports.end()) continue;
                for (const auto& [i,matePort] : neighbors->second) {
                    const auto& neighbor = scene.shapes.at(images[i].tile);
                    if (CompatibleCliffPorts(shape, port, neighbor, matePort)) visit(i);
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
                                                   const char* phase, MapGenConnections::XY* failed,
                                                   std::optional<MapGenConnections::Audit>* sceneAudit,
                                                   std::map<int,std::vector<int>>* waterComponents,
                                                   const std::vector<MapGenConnections::Placement>* wallImages) const
{
    using namespace MapGenConnections;
    std::vector<std::set<int>> banks(contacts.size());
    const bool reportCrossings = phase && std::strcmp(phase, "final") == 0
        && (s_bDiagLogEnabled || MapGenTiming::DetailEnabled());
    std::vector<std::set<XY>> walls(contacts.size());
    bool hasCrossing = false;
    for (size_t i = 0; i < contacts.size(); ++i) {
        if (contacts[i].river < 0) continue;
        walls[i] = ContactWallFrames(scene, contacts[i].wall);
        if (!hasCrossing) hasCrossing = std::any_of(walls[i].begin(), walls[i].end(), [&](XY at) {
            const auto art = scene.shapes.find(scene.cells.at(at).tile);
            return art != scene.shapes.end() && art->second.kind == Kind::HighBridge;
        });
    }
    const auto crossings = hasCrossing ? BridgeRepairSpans(scene) : std::vector<BridgeSpan>{};
    // Several headlands can share one sea or lake. Label the wet surface
    // once per datum on this draft instead of flooding it for every contact.
    std::map<int,std::vector<int>> localWaterComponents;
    auto& labels = waterComponents ? *waterComponents : localWaterComponents;
    std::optional<Audit> localAudit;
    auto& closure = sceneAudit ? *sceneAudit : localAudit;
    std::map<int,NativeWallGraph> wallGraphs;
    for (size_t i = 0; i < contacts.size(); ++i) {
        const auto& plan = contacts[i];
        if (failed) *failed = plan.shore;
        if (!plan.ordinaryWall.empty()) {
            // A native splice already owns a sorted, current index of every
            // ramp and cliff-port image. Reuse that physical graph for the
            // water contact, keeping the complete hard audit independent.
            if (!wallImages) {
                if (!closure) closure=Check(scene);
                wallImages=&closure->pieces;
            }
            const bool connected = HasOrdinaryWallToWater(scene, *wallImages, plan,wallGraphs);
            if (phase) DiagLog("PLATEAU-FUSION %s shore=%d,%d width=%d ordinary-wall-to-water=%d",
                phase, plan.shore.first, plan.shore.second, plan.fusionWidth, connected);
            if (!connected) return false;
        }
        if (plan.river < 0) {
            const int depth = PeninsulaDepth(scene, plan, nullptr, phase ? 0 : plan.minimumLakeDepth);
            if (!phase && depth < plan.minimumLakeDepth) return false;
            auto surface = labels.emplace(plan.datum,std::vector<int>{});
            if (surface.second) surface.first->second = LabelWaterSurface(scene,plan.datum);
            const bool wet = LakeSurfaceIntact(scene,plan,surface.first->second);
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
        const auto& wall = walls[i];
        banks[i] = CliffBankStations(scene, plan.datum, plan.bendStation, plan.riverSections, channel, wall);
        for (const auto& bridge : crossings) {
            if (!BridgeCrossesRiverBed(scene, bridge, channel, plan.datum)) continue;
            for (size_t end = 0; end < bridge.size(); ++end) {
                if (!wall.count(bridge[end].center)) continue;
                for (size_t j = 0; j < contacts.size(); ++j) {
                    if (plan.Opposes(contacts[j]) && walls[j].count(bridge[end ^ 1].center)) {
                        AddBridgeBankStations(plan, bridge[end], channel, banks[i]);
                        break;
                    }
                }
            }
        }
        const int span = BankSpan(plan, banks[i]);
        if (reportCrossings && MapGenTiming::DetailEnabled())
            std::printf("RIVER-BANK final river=%d side=%d station=%d span=%d limit=%d water-connected=%d\n",
                plan.river,plan.bank,plan.station,span,plan.maximumBankSpan,wet);
        if (phase) DiagLog("PLATEAU-CONTACT %s bank river=%d station=%d side=%d shore=%d,%d level=%d span=%d water-connected=%d",
            phase, plan.river, plan.station, plan.bank, plan.shore.first, plan.shore.second, plan.datum, span, wet);
        const int minimum = plan.bankSpan >= LongBankLength ? LongBankLength : MinimumBankLength;
        if (!wet || span < minimum || (plan.maximumBankSpan && span > plan.maximumBankSpan)) {
            if (phase && GetEnvironmentVariableA("RMG_PROFILE_DETAIL",nullptr,0))
                std::printf("RIVER-CONTACT-REJECT phase=%s river=%d bank=%d shore=%d,%d span=%d minimum=%d limit=%d wet=%d\n",
                    phase,plan.river,plan.bank,plan.shore.first,plan.shore.second,span,minimum,plan.maximumBankSpan,wet);
            return false;
        }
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
            if (!plan.Opposes(other)) continue;
            const int span = PairSpan(plan, other, banks[i], banks[j]);
            const int minimumPair = plan.bendStation >= 0 && plan.bankSpan >= LongBankLength
                && other.bankSpan >= LongBankLength ? LongBankLength : MinimumBankLength;
            bool paved = false;
            if (reportCrossings && span >= minimumPair) for (const auto& bridge : crossings) {
                const auto& first = bridge[0];
                const auto& last = bridge[1];
                const auto& cell = scene.cells.at(first.center);
                const auto shape = scene.shapes.find(cell.tile);
                if (shape == scene.shapes.end() || !shape->second.pavedBridge) continue;
                if (!(walls[i].count(first.center) && walls[j].count(last.center))
                    && !(walls[j].count(first.center) && walls[i].count(last.center))) continue;
                if (BridgeCrossesRiverBed(scene, bridge, channel, plan.datum)) {
                    paved = true;
                    if (MapGenTiming::DetailEnabled())
                        std::printf("RIVER-VIADUCT final river=%d heads=%d,%d..%d,%d shared-bank-span=%d\n",
                            plan.river,first.center.first,first.center.second,last.center.first,last.center.second,span);
                    break;
                }
            }
            if (phase) DiagLog("PLATEAU-CONTACT %s valley river=%d station=%d overlap=%d paved=%d",
                phase, plan.river, plan.station, span, paved);
            if (span < minimumPair) return false;
        }
    }
    return true;
}

bool RandomMapGenerator::WaterLandformsIntact(const MapGenConnections::Snapshot& scene,
                                              std::optional<MapGenConnections::Audit>* sceneAudit,
                                              std::map<int,std::vector<int>>* waterComponents,
                                              const std::vector<MapGenConnections::Placement>* wallImages,
                                              std::optional<RiverFallFlow>* knownWaterfallFlow) const
{
    if(scene.mapWidth==size_.mapWidth && scene.mapHeight==size_.mapHeight
        && !CheckPlannedContours(nullptr,&scene).code.empty()) return false;
    if ((plateauWaterContactsAssembled_ && !CheckPlateauWaterContacts(scene,plateauWaterContacts_,nullptr,nullptr,
            sceneAudit,waterComponents,wallImages)) || !RiverFallChainIntact(scene,nullptr,knownWaterfallFlow)) return false;
    using namespace MapGenConnections;
    for (const auto at : riverOpenWater_) {
        const auto cell = scene.cells.find(at);
        if (cell == scene.cells.end()) continue;
        const auto art = scene.shapes.find(cell->second.tile);
        if (art == scene.shapes.end()) return false;
        const auto kind = art->second.kind;
        if (kind != Kind::Water && (kind != Kind::HighBridge || !IsWetSurface(scene,cell->second))) return false;
    }
    return true;
}

void RandomMapGenerator::ShiftWaterLandformDatums(int shift)
{
    for (auto& contact : plateauWaterContacts_) {
        contact.datum += shift;
        for (auto& piece : contact.wall) piece.datum += shift;
        for (auto& piece : contact.ordinaryWall) piece.datum += shift;
        for (auto& step : contact.waterwardArc) step.first.datum += shift;
        for (auto& junction : contact.riverJunctions) if (junction.wetPort >= 0) {
            junction.piece.datum += shift;
            junction.retainedShore.datum += shift;
            junction.shoreEnd.datum += shift;
            for (auto& edit : junction.shoreEdits) {
                edit.original.level += shift;
                edit.result.level += shift;
            }
        }
        for (auto& edit : contact.edits) {
            edit.original.level += shift;
            edit.result.level += shift;
        }
    }
    for (auto& shoulder : ordinaryFusionShoulders_) shoulder.level += shift;
    if (riverFallWitness_.low >= 0) riverFallWitness_.low += shift;
}

bool RandomMapGenerator::RiverFallChainIntact(const MapGenConnections::Snapshot& scene, const char* phase,
    std::optional<RiverFallFlow>* knownFlow) const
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
    // The mouths depend on exact artwork and are always read from this draft.
    // A caller can reuse the flood only while wet cells and their levels agree.
    const auto flow = knownFlow && *knownFlow ? **knownFlow : MeasureRiverFallFlow(scene);
    if (knownFlow) *knownFlow = flow;
    const bool mouths = hasMouth(chain.upper, chain.upperDivider, chain.low + 4)
        && hasMouth(chain.lower, chain.lowerDivider, chain.low);
    if (phase) DiagLog("WATERFALL-CHAIN %s levels=%d,%d,%d mouths=%d connected=%d wet=%zu",
        phase, chain.low + 8, chain.low + 4, chain.low, mouths, flow.connected, flow.middleCells);
    return flow.connected && mouths;
}

RandomMapGenerator::RiverFallFlow RandomMapGenerator::MeasureRiverFallFlow(const MapGenConnections::Snapshot& scene) const
{
    const auto& chain = riverFallWitness_;
    // The three searches share one coordinate index and visitation array.
    // Only the two outlet memberships and the length of the middle reach
    // are needed, so none of the searches has to build an ordered set.
    std::vector<uint8_t> visited(scene.cells.size());
    std::vector<size_t> pending;
    uint8_t survey = 0;
    const auto follow = [&](XY from,int datum) {
        pending.clear();
        ++survey;
        const auto add = [&](XY at) {
            const auto cell = scene.cells.find(at);
            if (cell == scene.cells.end()) return;
            const size_t index = cell-scene.cells.begin();
            if (visited[index] == survey || (datum >= 0 && cell->second.level != datum)
                || !IsWetSurface(scene,cell->second)) return;
            visited[index] = survey;
            pending.push_back(index);
        };
        add(from);
        for (size_t i = 0; i < pending.size(); ++i) {
            const auto at = (scene.cells.begin()+pending[i])->first;
            for (int d = 0; d < 4; ++d) add({at.first+DX[d],at.second+DY[d]});
        }
    };
    const auto reaches = [&](XY at) {
        const auto cell = scene.cells.find(at);
        return cell != scene.cells.end() && visited[cell-scene.cells.begin()] == survey;
    };
    follow(chain.upperOutlet,chain.low+4);
    const size_t middle = pending.size();
    bool wet = middle >= 18 && reaches(chain.lowerInlet) && WetAt(scene,chain.upperInlet,chain.low+8)
        && WetAt(scene,chain.lowerOutlet,chain.low);
    if (wet) {
        follow(chain.upperOutlet,-1);
        wet = !reaches(chain.upperInlet) && !reaches(chain.lowerOutlet);
    }
    if (wet) {
        follow(chain.upperInlet,-1);
        wet = !reaches(chain.lowerOutlet);
    }
    return {wet,middle};
}

void RandomMapGenerator::FitContactRampShoulders(MapGenConnections::Snapshot& scene,
    const std::vector<PlateauWaterContact>& contacts) const
{
    using namespace MapGenConnections;
    // Coastal contact planning can close the wall with a touching pair.
    // While both shoulders are still editable, try a real staggered tread.
    // The surrounding native walls, shore and other exits remain part of
    // the same proof. River mouths with little room keep the compact trials.
    for (const auto& contact : contacts) for (const auto& gate : contact.wall) {
        const int slot = gate.tile-slopeSetPiecesIndex_;
        const int slope = slot==0 ? 4 : slot==3 ? 3 : slot==4 ? 2 : slot==7 ? 1 : 0;
        if (!slope) continue;
        const auto touching = NativeCliffRamp(slopeSetPiecesIndex_,rampBaseIndex_,slope,0);
        std::vector<Placement> wings = touching.flanks;
        for (auto& p : wings) { p.x+=gate.x; p.y+=gate.y; p.datum=gate.datum; }
        // Clipped, elbowed and already widened exits have different physical
        // wings. Never contract one to fit this touching-pair alternative.
        if (!std::all_of(wings.begin(),wings.end(),[&](const Placement& p) {
            const auto& frames = scene.shapes.at(p.tile).frames;
            return !frames.empty() && std::all_of(frames.begin(),frames.end(),[&](const Frame& f) {
                const auto cell=scene.cells.find({p.x+f.x,p.y+f.y});
                return cell!=scene.cells.end() && cell->second.tile==p.tile && cell->second.sub==f.sub
                    && cell->second.level==p.datum+f.z;
            });
        })) continue;
        const bool alongX = slope%2 != 0;
        const int sign = slope>2 ? 1 : -1;
        const int crest = sign>0 ? -1 : 4;
        const XY upper{gate.x+(alongX ? crest : 3),gate.y+(alongX ? 3 : crest)};
        const CellStruct down{static_cast<int16_t>(alongX ? sign : 0),static_cast<int16_t>(alongX ? 0 : sign)};
        // All candidate edits and native pairs must fit inside this window.
        // The outer contact proof still uses the real map and its river paths.
        constexpr int room = 15;
        auto local = Crop(scene,upper.first-room,upper.second-room,upper.first+room,upper.second+room);
        const auto proof = SurveyCliffContourImages(local);
        const bool islandCoast = UsesIslandWaterLayout(config_.landType) && contact.river < 0;
        const bool alreadyLegal = RampMeetsDirectionLimit(local,proof,wings);
        if (!islandCoast && alreadyLegal) continue;
        RampFlankPairs before;
        CliffDirectionRuns(local,proof,&before);
        const auto target = std::find_if(before.begin(),before.end(),[&](const auto& pair) {
            return (pair[0]==gate.x && pair[1]==gate.y && pair[2]==gate.datum)
                || (pair[3]==gate.x && pair[4]==gate.y && pair[5]==gate.datum);
        });
        if (target==before.end()) continue;
        before.erase(target);
        const int first = (CoordHash(gate.x,gate.y,config_.mapRngSeed)&1) ? 1 : -1;
        const std::vector<XY> options = islandCoast
            ? std::vector<XY>{{4,first},{4,-first},{3,first},{3,-first},{2,first},{2,-first},{1,first},{1,-first}}
            : std::vector<XY>{{1,first},{1,-first},{2,first},{2,-first}};
        for (const auto [width,stagger] : options) {
            if (alreadyLegal && width == 1) continue;
            Snapshot unused;
            TerrainCells::Entries patch;
            if (!StageCliffDescentVariant(scene,upper,down,0,unused,true,&patch,width,stagger) || patch.empty()) continue;
            auto fitted = local;
            if (!std::all_of(patch.begin(),patch.end(),[&](const auto& entry) {return fitted.cells.count(entry.first)!=0;}))
                continue;
            for (const auto& [at,cell] : patch) fitted.cells.at(at)=cell;
            RampFlankPairs after;
            CliffDirectionRuns(fitted,SurveyCliffContourImages(fitted),&after);
            if (after.size()!=before.size()+1 || !std::includes(after.begin(),after.end(),before.begin(),before.end())
                || (islandCoast && !PreservesLandAccess(local,fitted)))
                continue;
            for (const auto& [at,cell] : patch) scene.cells.at(at)=cell;
            if (CheckPlateauWaterContacts(scene,contacts,nullptr) && RiverFallChainIntact(scene)) {
                DiagLog("COAST-RAMP-SHOULDER upper=%d,%d lanes=%d stagger=%d",upper.first,upper.second,width,stagger);
                break;
            }
            for (const auto& entry : patch) scene.cells.at(entry.first)=local.cells.at(entry.first);
        }
    }
}

std::optional<MapGenConnections::XY> RandomMapGenerator::StagePlateauWaterContactFootprints(
    MapGenConnections::Snapshot& trial) const
{
    using namespace MapGenConnections;
    const auto layout = [](const Cell& c) { return std::tie(c.tile, c.sub, c.level, c.ramp); };
    for (const auto& plan : plateauWaterContacts_) for (const auto& edit : plan.edits) {
        const auto at = trial.cells.find(edit.at);
        if (at == trial.cells.end()) return edit.at;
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
            return edit.at;
        }
        cell = edit.result;
    }
    return std::nullopt;
}

bool RandomMapGenerator::IsRiverJunctionFrame(XY at, int tile, int sub) const
{
    const auto* art = TileCellAttrAt(tile,sub);
    if (!art || art->cellsInX <= 0) return false;
    const XY origin{at.first-sub%art->cellsInX,at.second-sub/art->cellsInX};
    for (const auto& bank : plateauWaterContacts_) {
        if (!bank.HasRiverJunctions()) continue;
        if (!bank.dryGrade.empty() && std::any_of(bank.wall.begin(),bank.wall.end(),[&](const Placement& piece) {
            return piece.tile == tile && XY{piece.x,piece.y} == origin;
        })) return true;
        // Publish the shore mate beside its transition. Keeping it in the
        // common contour queue would temporarily open the fixed socket.
        for (const auto& junction : bank.riverJunctions) {
            const auto matches = [&](const MapGenConnections::Placement& piece) {
                return piece.tile == tile && XY{piece.x,piece.y} == origin;
            };
            if (matches(junction.piece) || (junction.hasShorePort && matches(junction.retainedShore))) return true;
        }
    }
    return false;
}

bool RandomMapGenerator::MaterializePlateauWaterContacts(PlateauFusionReplay* replay, PlateauWaterContactPass pass,
    RegionalContourPlan* contours)
{
    using namespace MapGenConnections;
    // The height plan closes these contours before offering road grades.
    // Publishing anchors or replaying a ramp must not start a new search
    // against a different shoreline, grade reservation or cliff footprint.
    const auto pending = std::find_if(plateauWaterContacts_.begin(),plateauWaterContacts_.end(),
        [](const auto& bank) { return bank.AwaitsRiverContour(); });
    if (pending != plateauWaterContacts_.end()) {
        DiagLog("RIVER-CONTOUR unpublished plan river=%d bank=%d shore=%d,%d",
            pending->river,pending->bank,pending->shore.first,pending->shore.second);
        return false;
    }
    if (plateauWaterContactsAssembled_) return true;
    if (plateauWaterContacts_.empty()) return true;
    const bool fixingAnchors = pass == PlateauWaterContactPass::FixAnchors;
    const bool anchorsAreFixed = highwayAnchorsBeforeCliffs_ || plateauWaterContactAnchorsFixed_;
    if (fixingAnchors && anchorsAreFixed) return true;
    if (regionStageAttempt_ == 0 && !beforeRegions_.cells.empty() && beforeRegions_.waterContactsBeforeFusion.empty())
        beforeRegions_.waterContactsBeforeFusion = plateauWaterContacts_;
    enum { ApplyReserved, CheckReserved, FitFusion, CheckFrozen, Publish, StageCount };
    static constexpr const char* stages[StageCount] = {
        "apply-reserved-edits", "verify-reserved-layout", "fit-dry-cliff-fusion", "verify-frozen-contacts", "publish-tiles"
    };
    MapGenTiming::Breakdown<StageCount> timing(fixingAnchors ? "contact-anchors" : "contact-assembly", regionStageAttempt_, stages);
    timing.Begin(ApplyReserved);
    auto before = CaptureTerrainConnections();
    LockPlateauSeaPassages(before);
    auto trial = before;
    const auto layout = [](const Cell& c) { return std::tie(c.tile, c.sub, c.level, c.ramp); };
    const auto reject = [&](const char* reason, XY xy) {
        DiagLog("PLATEAU-CONTACT assembly rejected reason=%s xy=%d,%d", reason, xy.first, xy.second);
        if (GetEnvironmentVariableA("RMG_PROFILE_DETAIL",nullptr,0))
            std::printf("PLATEAU-CONTACT-REJECT reason=%s at=%d,%d\n",reason,xy.first,xy.second);
        plateauWaterContacts_.clear();
        plateauWaterContactCells_.clear();
        return false;
    };
    if (!anchorsAreFixed)
        if (const auto at = StagePlateauWaterContactFootprints(trial)) return reject("reserved-footprint", *at);
    timing.Begin(CheckReserved);
    Audit audited;
    if (anchorsAreFixed) {
        // The bridge transaction already published these wet transitions.
        // In particular, water-cliff frames replaced by a bridgehead must
        // not be stamped again. Use the common wet/dry seam pass below.
        audited = Check(trial);
    } else {
        auto prior = Check(before);
        audited = Check(trial);
        if (fixingAnchors) {
            // The shared contour pass will fill the open reaches next to
            // these transitions. Other hard faults still reject the draft.
            const bool hasSharedDryContour = std::any_of(plateauWaterContacts_.begin(),plateauWaterContacts_.end(),
                [](const Contact& plan) { return !plan.dryGrade.empty(); });
            const auto pendingWall = [&](const Issue& issue) {
                if (issue.code == "unpainted_height_edge" || issue.code == "cliff_port") return true;
                // Ordinary beach images join their open spans after the
                // fixed wet and dry interfaces have been published.
                if (!hasSharedDryContour || (issue.code != "shore_port" && issue.code != "shore_water_side")
                    || !IsPlateauWaterContactCell(issue.x,issue.y)) return false;
                const auto shape = trial.shapes.find(issue.tile);
                return shape != trial.shapes.end() && shape->second.kind == Kind::Shore;
            };
            for (auto* proof : {&prior,&audited})
                proof->issues.erase(std::remove_if(proof->issues.begin(),proof->issues.end(),pendingWall),proof->issues.end());
        }
        if (!PreservesHardConstraints(before, trial, prior, audited)) {
            for (const auto& issue : audited.issues) if (issue.hard) {
                DiagLog("PLATEAU-CONTACT assembly issue code=%s xy=%d,%d", issue.code.c_str(), issue.x, issue.y);
                if (GetEnvironmentVariableA("RMG_PROFILE_DETAIL",nullptr,0))
                    std::printf("PLATEAU-CONTACT-ISSUE code=%s at=%d,%d tile=%d other=%d expected=%d actual=%d\n",
                        issue.code.c_str(),issue.x,issue.y,issue.tile,issue.otherTile,issue.expected,issue.actual);
            }
            return reject("connections", plateauWaterContacts_.front().shore);
        }
        // Verify the access added by the later ramp pass against the
        // reserved ground and native rock shadows used to choose landings.
        auto accessBefore = before;
        std::set<XY> replacedGround;
        for (const auto& plan : plateauWaterContacts_) for (const auto& edit : plan.edits) {
            // Two banks can both reshape a channel cell. Use its final tile.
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
    }
    if (!PlateauWaterContactsIntact(trial, "assembly"))
        return reject("water-landform", plateauWaterContacts_.front().shore);

    // The dry and wet portions of the contour are decided in the same draft.
    // Commit the final images, levels, and contact witnesses together.
    timing.Begin(FitFusion);
    auto contacts = plateauWaterContacts_;
    const auto surfaceKey = [&](const Cell& c) {
        return std::tuple_cat(layout(c),std::tie(c.locked,c.sand,c.waterfallPlane,c.overlay,c.overlayData,
            c.builtIsland,c.reservedSeaLane,c.reservedLandRoute));
    };
    bool reusedFusion = false;
    if (!fixingAnchors && replay && !replay->terrainEdits.empty()) {
        // Ramp rollback rebuilds dry cliffs. If the fusion's exact input
        // frames still match, test the saved splice on the rebuilt scene.
        // The whole-map audit also checks dependencies outside those cells.
        const bool matches = std::all_of(replay->terrainEdits.begin(),replay->terrainEdits.end(),[&](const auto& edit) {
            const auto old = trial.cells.find(edit.at);
            return old != trial.cells.end() && surfaceKey(old->second) == surfaceKey(edit.original);
        });
        if (matches) {
            auto fused = trial;
            for (const auto& edit : replay->terrainEdits) fused.cells.at(edit.at) = edit.result;
            auto proof = std::make_optional(Check(fused));
            if (PreservesHardConstraints(trial,fused,audited,*proof) && PreservesLandAccess(trial,fused)
                && CheckPlateauWaterContacts(fused,replay->contacts,nullptr,nullptr,&proof)
                && RiverFallChainIntact(fused)) {
                trial = std::move(fused);
                contacts = replay->contacts;
                reusedFusion = true;
                DiagLog("PLATEAU-FUSION replayed after ramp undo cells=%zu",replay->terrainEdits.size());
            }
        }
    }
    if (!fixingAnchors && !reusedFusion) {
        const auto fusionInput = replay ? trial.cells : TerrainCells{};
        PlanPlateauWaterContactFusions(trial, contacts);
        FitContactRampShoulders(trial,contacts);
        if (replay) {
            replay->terrainEdits.clear();
            auto old = fusionInput.begin();
            for (const auto& entry : trial.cells) {
                const auto& cell = (old++)->second;
                if (surfaceKey(cell) != surfaceKey(entry.second))
                    replay->terrainEdits.push_back({entry.first,cell,entry.second});
            }
            if (!replay->terrainEdits.empty()) replay->contacts = contacts;
        }
    }
    timing.Begin(CheckFrozen);
    if (!fixingAnchors && (!CheckPlateauWaterContacts(trial, contacts, "frozen") || !RiverFallChainIntact(trial)))
        return reject("frozen-contact", contacts.front().shore);
    if (const auto conflict = FixedTerrainConflict(trial))
        return reject("fixed-terrain", *conflict);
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
        auto& decoration = decorativeTerrain_[at.first + size_.workSide * at.second];
        const auto shape = trial.shapes.find(c.tile);
        if (shape != trial.shapes.end()) {
            decoration |= 32;
            WorkAt(at.first, at.second).Byte(69) = 1;
        } else if (decoration & 32) {
            decoration &= ~32;
            WorkAt(at.first, at.second).Byte(69) = 0;
        }
        if (fixingAnchors && contours && shape != trial.shapes.end() && IsOrdinaryContour(shape->second)
            && !IsRiverJunctionFrame(at,c.tile,c.sub)) {
            // Give the common contour phase the approved ordinary frames
            // directly. The anchor phase owns their height and material
            // only, so there is no temporary write followed by stripping.
            contours->frames.emplace_back(at,c);
            if (frozenTerrainReservations_ && frozenTerrainReservations_->sockets.count(at)) continue;
            cell->Level = c.level;
            cell->IsoTileTypeIndex = IsWetSurface(trial,c) ? WaterFillTile() : 0;
            cell->Height = cell->SlopeIndex = 0;
            continue;
        }
        cell->Level = c.level;
        cell->IsoTileTypeIndex = c.tile;
        cell->Height = static_cast<uint8_t>(c.sub);
        cell->SlopeIndex = static_cast<uint8_t>(c.ramp);
    }
    connectionRefineValid_[0] = connectionRefineValid_[1] = false;
    if (fixingAnchors) {
        // Native transitions now act as fixed ends. The ordinary frames
        // join them when PlaceCliffs consumes the shared contour plan.
        plateauWaterContactAnchorsFixed_ = true;
        return true;
    }
    plateauWaterContacts_ = std::move(contacts);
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
    if (plan.AwaitsRiverContour()) return false;
    if (plan.AwaitsRiverContour() || plan.waterwardArc.empty()
        || !plan.ordinaryWall.empty() || !plan.additionalBanks.empty()) return false;
    std::set<XY> laterEdits;
    for (size_t i = contactIndex + 1; i < plateauWaterContacts_.size(); ++i)
        for (const auto& edit : plateauWaterContacts_[i].edits) laterEdits.insert(edit.at);
    const auto sharesLaterInput = [&](const auto& edit) { return laterEdits.count(edit.at) != 0; };
    // Later banks were fitted against this bank's original edits. A
    // height-field refit sees all the other banks at once, so the plans
    // would require each other as input when replayed. Leave shared cells
    // for the fusion pass on the already assembled banks.
    if (std::any_of(plan.edits.begin(),plan.edits.end(),sharesLaterInput)) return false;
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
    const FusionNeck neck(plan.core,plan.inlandCore,CoordHash(core.x,core.y,config_.mapRngSeed),config_.CliffWave());
    for (int i = 1; i < neck.steps; ++i) {
        const auto [x,y] = neck.Center(i);
        const int left = neck.Reach(i,-1), right = neck.Reach(i,1);
        for (int side = -left; side <= right; ++side) {
            const XY at{neck.alongX ? x : x + side, neck.alongX ? y + side : y};
            const auto* cell = GetCellAt(at.first, at.second);
            if (cell && IsPlaceholderTile(cell) && cell->Level == plan.datum
                && IsWithinUsableArea({static_cast<int16_t>(at.first), static_cast<int16_t>(at.second)}, true)) outline.insert(at);
        }
    }
    plan.outline.assign(outline.begin(), outline.end());
    if (BuildCoastalCliffs(1, -1, -1, 0, nullptr, nullptr, &plan) == 0
        || std::any_of(plan.edits.begin(),plan.edits.end(),sharesLaterInput)) {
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

int RandomMapGenerator::BuildCoastalCliffs(int quota,int islandX,int islandY,int islandMinimumLand,const MapGenConnections::Snapshot* beforeIsland,const MapGenConnections::Placement* bridgeAnchor,PlateauWaterContact* contact,MapGenConnections::Snapshot* bridgeDraft,const MapGenConnections::Snapshot* contactBase,bool* reachedWholeMapProof,const MapGenConnections::Audit* sharedAudit,const std::vector<PlateauWaterContact>* precedingBanks,CoastalContactPass contactPass)
{
    using namespace MapGenConnections;
    const auto& existingBanks = precedingBanks ? *precedingBanks : plateauWaterContacts_;
    const bool planRiverJunctions = contact && contactPass == CoastalContactPass::PlanRiverJunctions;
    const bool fixedRiverJunctions = contact && contact->HasRiverJunctions();
    const bool reservedRiverEnds = planRiverJunctions || fixedRiverJunctions;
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
#if RMG_DEV
    char dedupProfile[4]={};const bool profileDedup=GetEnvironmentVariableA("RMG_PROFILE_COAST_DEDUP",dedupProfile,sizeof(dedupProfile))>0;
    char noDedup[4]={};const bool deduplicate=GetEnvironmentVariableA("RMG_COAST_NO_DEDUP",noDedup,sizeof(noDedup))==0;
    char noFast[4]={};const bool fastSearch=GetEnvironmentVariableA("RMG_COAST_NO_FAST",noFast,sizeof(noFast))==0;
#else
    const bool profileDedup=false;
    const bool deduplicate=true;
    const bool fastSearch=true;
#endif
    // Most coast proposals fail their crop. Use the shared source for
    // that check and apply only edits inside the crop. Make a full draft
    // when a proposal reaches the water and access proofs.
    const auto* sharedBase = contact && !bridgeDraft ? contactBase : nullptr;
    const bool boundedFit = islandTarget || contact || bridgeAnchor;
    LandAccessWindow fitBounds{};
    if (boundedFit) {
        // A bridge bank extends at most 18 cells behind its head. Include
        // the landing offset, native footprints and room to retile the shore.
        const int x = bridgeAnchor ? bridgeAnchor->x : islandX;
        const int y = bridgeAnchor ? bridgeAnchor->y : islandY;
        const int margin = bridgeAnchor ? 28 : 25;
        fitBounds = contact ? WaterContactWindow(*contact) : LandAccessWindow{x-margin,y-margin,x+margin,y+margin};
    }
    const auto addPreviousBanks = [&](Snapshot& draft, bool cropped) {
        if (!contact) return;
        for (const auto& previous : existingBanks) {
            if (previous.river == contact->river && previous.bank == contact->bank && previous.shore == contact->shore) continue;
            for (const auto& edit : previous.edits) {
                if (cropped && !fitBounds.Contains(edit.at)) continue;
                auto& cell = draft.cells.at(edit.at);
                if (previous.AwaitsRiverContour()) cell.locked = true;
                else cell = edit.result;
            }
        }
    };
    const auto cropFit = [&](const Snapshot& scene) {
        return Crop(scene,fitBounds.left,fitBounds.top,fitBounds.right,fitBounds.bottom);
    };
    Snapshot original, whole;
    if (sharedBase) {
        original = cropFit(*sharedBase);
        addPreviousBanks(original,true);
    } else {
        original = bridgeDraft ? *bridgeDraft : contactBase ? *contactBase : CaptureTerrainConnections();
        addPreviousBanks(original,false);
        if (contact && !contactBase) {
            LockPlateauSeaPassages(original);
            for (const auto at : islandBridgeReservations_) {
                const auto cell = original.cells.find(at);
                if (cell != original.cells.end()) cell->second.locked = true;
            }
        }
        if (boundedFit) {
            whole = std::move(original);
            original = cropFit(whole);
        }
    }
    std::map<XY,Cell> unmodifiedShore;
    if (fixedRiverJunctions) for (const auto& junction : contact->riverJunctions)
        for (const auto& edit : junction.shoreEdits) {
            const auto at = original.cells.find(edit.at);
            const auto layout = [](const Cell& cell) {
                return std::tie(cell.tile,cell.sub,cell.level,cell.ramp,cell.overlay,cell.overlayData);
            };
            if (at == original.cells.end() || at->second.locked
                || layout(at->second) != layout(edit.original)
                || !unmodifiedShore.try_emplace(edit.at,at->second).second) return 0;
            at->second = edit.result;
        }
    const auto fullCanvas = [&]() -> const Snapshot& {
        if (sharedBase && existingBanks.empty()) return *sharedBase;
        if (sharedBase && whole.cells.empty()) {
            whole = *sharedBase;
            addPreviousBanks(whole,false);
        }
        return whole;
    };
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
    const bool captureRiver = (fixedRiverJunctions || planRiverJunctions) && fitId
        && GetEnvironmentVariableA("RMG_CAPTURE_RIVER_CANDIDATES",nullptr,0) > 0;
    std::set<std::wstring_view> capturedStages;
    const auto riverCapturePath = [&](const wchar_t* stage, const wchar_t* suffix) {
        return outputDir_+L"river-"+std::to_wstring(regionStageAttempt_)+L"-"+std::to_wstring(fitId)
            +L"-"+std::to_wstring(contact->shore.first)+L"-"+std::to_wstring(contact->shore.second)+L"-"+stage+suffix;
    };
    const auto saveRiverCandidate = [&](const Snapshot& local, const wchar_t* stage) {
        if (!captureRiver || !capturedStages.insert(stage).second) return;
        const auto filename = riverCapturePath(stage,L".state");
        std::ofstream out(filename.c_str());
        out << size_.mapWidth << ' ' << size_.mapHeight << ' ' << baseLevel_ << '\n';
        for (const auto& [at,saved] : fullCanvas().cells) {
            const auto localCell = local.cells.find(at);
            const auto& cell = localCell == local.cells.end() ? saved : localCell->second;
            out << at.first << ' ' << at.second << ' ' << cell.tile << ' ' << cell.sub << ' ' << cell.level << ' '
                << cell.ramp << ' ' << cell.locked << " 0 " << cell.overlay << ' ' << cell.overlayData << '\n';
        }
    };
#else
    const auto saveRiverCandidate = [](const Snapshot&, const wchar_t*) {};
#endif
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
    if (captureRiver && fixedRiverJunctions) {
        auto anchored = original;
        if (!contact->edits.empty()) {
            auto plannedHeight = original;
            for (const auto& edit : contact->edits) {
                const auto at = plannedHeight.cells.find(edit.at);
                if (at != plannedHeight.cells.end()) at->second = edit.result;
            }
            saveRiverCandidate(plannedHeight,L"land-height-plan");
        }
        for (const auto& junction : contact->riverJunctions)
            for (const auto& frame : anchored.shapes.at(junction.piece.tile).frames) {
                const auto at = anchored.cells.find({junction.piece.x+frame.x,junction.piece.y+frame.y});
                if (at == anchored.cells.end()) continue;
                auto& cell = at->second;
                cell.tile = junction.piece.tile;
                cell.sub = frame.sub;
                cell.level = junction.piece.datum+frame.z;
                cell.ramp = frame.ramp;
                cell.sand = false;
            }
        saveRiverCandidate(anchored,L"chosen-mouths");
    }
#endif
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
    const bool pendingRiverWalls = contact && contact->river >= 0 && !plateauWaterContactsAssembled_
        && (!waterfallApron_.empty() || fixedRiverJunctions);
    std::set<XY> pendingShoreWaterFaces;
    if (fixedRiverJunctions) for (const auto& issue : audit.issues) {
        if (!issue.hard || issue.code != "shore_water_side") continue;
        // The selected wet images have not been stamped. Retest only this
        // seam on the current ground after accounting for those images.
        const auto& shore = original.shapes.at(issue.tile);
        const int reach = (std::max)(shore.width,shore.height)+2;
        auto joined = Crop(original,issue.x-reach,issue.y-reach,issue.x+reach,issue.y+reach);
        for (const auto& step : contact->waterwardArc) {
            const auto& piece = step.first;
            PreviewCoastalImage(joined,original.shapes.at(piece.tile),piece);
        }
        const auto proof = Check(joined);
        if (std::none_of(proof.issues.begin(),proof.issues.end(),[&](const Issue& found) {
            return found.hard && found.code == issue.code && found.x == issue.x && found.y == issue.y;
        })) pendingShoreWaterFaces.emplace(issue.x,issue.y);
    }
    if (fitId && !pendingShoreWaterFaces.empty()) std::printf("RIVER-FIT id=%d planned-shore-water-faces=%zu\n",
        fitId,pendingShoreWaterFaces.size());
    const auto pendingWall = [&](const Issue& issue) {
        // A low bridge overlay on the edge of the work window may point
        // to its original landing just outside the window. The final
        // merged proof still checks this bridge on the complete map.
        if (boundedFit && issue.code == "low_bridge_landing" && issue.tile < 0
            && !fitBounds.Contains({issue.x,issue.y})
            && (sharedBase ? sharedBase->cells : whole.cells).count({issue.x,issue.y})) return true;
        if (!pendingRiverWalls) return false;
        if (issue.code == "unpainted_height_edge") return true;
        if (issue.code == "shore_water_side") return pendingShoreWaterFaces.count({issue.x,issue.y}) != 0;
        if (!unmodifiedShore.empty() && issue.code == "shore_port" && issue.piece >= 0) {
            const auto& piece = audit.pieces[issue.piece];
            for (const auto& edge : original.shapes.at(piece.tile).ports) {
                const auto port = At(piece,edge);
                if (port.domain != Domain::Shore || port.x != issue.x || port.y != issue.y) continue;
                const auto mate = Across(port);
                // The private splice can expose the selected inner socket
                // and the adjacent ends of retired shore frames. The
                // assembled contour is still checked against the untouched bank.
                if ((unmodifiedShore.count({mate.x,mate.y})
                        && original.cells.at({mate.x,mate.y}).tile == issue.otherTile)
                    || std::any_of(contact->riverJunctions.begin(),contact->riverJunctions.end(),
                        [&](const auto& junction) { return KeyOf(port) == KeyOf(junction.shoreEnd); }))
                    return true;
            }
        }
        // Region ramp assemblies can straddle this local crop before the
        // surrounding cliff images exist. Preserve existing issues in the
        // crop baseline and still audit the assembled map.
        if (fixedRiverJunctions && issue.code == "ramp_assembly") return true;
        if (issue.code != "cliff_port" || issue.piece < 0) return false;
        const auto& piece = audit.pieces[issue.piece];
        const auto& shape = original.shapes.at(piece.tile);
        if (fixedRiverJunctions && (shape.kind == Kind::Ramp || shape.kind == Kind::HighBridge)) return true;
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
        if (reservedRiverEnds && fitId) std::printf("RIVER-FIT id=%d blocked=%s at=%d,%d\n",
            fitId,blocker->code.c_str(),blocker->x,blocker->y);
        if (contact) DiagLog("PLATEAU-CONTACT blocked before fitting at=(%d,%d) hard=%d code=%s",
                             contact->shore.first, contact->shore.second, audit.HardErrors(),
                             blocker->code.c_str());
        return 0;
    }
    const auto closesDraft = [&](const Snapshot& scene, const Audit& proof) {
        if (!pendingShoreWaterFaces.empty()
            && std::any_of(proof.issues.begin(),proof.issues.end(),[&](const Issue& issue) {
                return issue.hard && issue.code == "shore_water_side" && pendingShoreWaterFaces.count({issue.x,issue.y});
            })) return false;
        return !proof.HardErrors() || (pendingRiverWalls && PreservesHardConstraints(original, scene, audit, proof));
    };
    const bool bend = contact && contact->bendStation >= 0;
    const bool multipleBanks = contact && !contact->additionalBanks.empty();
    const bool tightRaisedBack = pendingRiverWalls && IsRaisedRearBank(*contact, original.baseLevel);
    const bool narrowBank = contact && contact->river >= 0 && !bend && !multipleBanks
        && (reservedRiverEnds || (waterAmount_ >= 15 && waterAmount_ < 40
            && (contact->bankSpan >= LongBankLength || tightRaisedBack) && IsNarrowBank(*contact)));
    const bool tracedBank = bend || narrowBank || fixedRiverJunctions || planRiverJunctions;
    const int bridgeRows = contact && contact->river >= 0 ? ElevatedBridgeBankRows() : 0;
    const bool localShoreJoints = tracedBank || multipleBanks;
    const bool intoLake = contact && contact->river < 0;
    const auto artSet = CoastalArt(original,slopeSetPiecesIndex_,localShoreJoints || islandTarget);
    if (artSet->images.empty()) return 0;
    std::vector<Art> bridgeArts;
    const auto& arts = bridgeAnchor ? bridgeArts : artSet->images;
    const auto& directionCatalogue = artSet->directions;
    const auto highwayGrades = (bridgeDraft || (intoLake && broadLake_)) && config_.highwayDensity && rampBaseIndex_ >= 0
        ? CoastalRampArts(original,slopeSetPiecesIndex_,rampBaseIndex_) : std::vector<Art>{};
    std::optional<std::vector<Art>> naturalGrades;
    const auto getNaturalGrades = [&]() -> const std::vector<Art>& {
        if (!naturalGrades) {
            // Most proposals stop before a closed native wall is found.
            // Read the same grade catalogue once, when a real mouth can use it.
            if ((contact || islandTarget) && config_.connectivity)
                naturalGrades = LandRampArtsAtWater(original,slopeSetPiecesIndex_,rampBaseIndex_,
                    contact ? CoordHash(contact->shore.first,contact->shore.second,config_.mapRngSeed) : config_.mapRngSeed);
            else naturalGrades.emplace();
        }
        return *naturalGrades;
    };
    const size_t bridgeRoot = artSet->images.size();
    const MapGenWoodBridges::Head* bridgeDirection=nullptr;
    std::set<XY> bridgeApproach, bridgeClearance;
    std::set<XY> plannedBridgeApproach, plannedBridgeHead;
    if(bridgeAnchor) {
        const auto head=original.shapes.find(bridgeAnchor->tile);
        if(head==original.shapes.end() || head->second.kind!=Kind::HighBridge)return 0;
        for(const auto& h:MapGenWoodBridges::Heads)if(h.slot==head->second.slot)bridgeDirection=&h;
        if(!bridgeDirection)return 0;
        const auto& h=*bridgeDirection;
        auto root = BridgeBankWall(original,bridgeAnchor->tile,h,shoreTileIndex_,waterCliffsIndex_);
        if (root.parts.empty()) return 0;
        // The bank builder offers ordinary cliff ramps after closing the
        // ring. Reserve the future head and approach before either ramp pass
        // can use those same cells.
        for (const auto& f : root.shape.frames)
            bridgeClearance.emplace(bridgeAnchor->x + f.x, bridgeAnchor->y + f.y);
        const int rows = MapGenBridgeTiles::ApproachRows(head->second.pavedBridge);
        constexpr int halfRoad = MapGenWoodBridges::RoadHalfWidth;
        for (int row = 0; row < rows; ++row) for (int lane = -halfRoad; lane <= halfRoad; ++lane) {
            const auto at = MapGenWoodBridges::ApproachCell(h,bridgeAnchor->x,bridgeAnchor->y,row,lane);
            bridgeApproach.insert(at);
            bridgeClearance.insert(at);
        }
        PrepareCoastalFootprint(root);
        bridgeArts = artSet->images;
        bridgeArts.push_back(std::move(root));
    }
    std::vector<const Art*> headlandRamps;
    if (intoLake && !bridgeAnchor && config_.connectivity) {
        for (const auto& kit : arts) if (kit.ramp) headlandRamps.push_back(&kit);
        for (const auto& kit : highwayGrades) if (kit.ramp) headlandRamps.push_back(&kit);
    }
    std::unordered_set<Key,CoastalPortHash> headlandExistingEnds;
    if (!headlandRamps.empty()) for (const auto& piece : audit.pieces) {
        if (!piece.complete) continue;
        for (const auto& port : original.shapes.at(piece.tile).ports)
            if (port.domain == Domain::Cliff) headlandExistingEnds.insert(KeyOf(At(piece,port)));
    }
    const bool wetBridgeBank = bridgeDirection && (bridgeDirection->slot == 2 || bridgeDirection->slot == 5);
    const auto shoreMates = localShoreJoints || intoLake || islandTarget || wetBridgeBank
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
    std::unordered_set<Key,CoastalPortHash> existingShorePorts;
    if (localShoreJoints || intoLake || islandTarget || wetBridgeBank) for (const auto& piece : audit.pieces) {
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
    struct ExistingShoreEnd { size_t owner; int end; };
    std::vector<ExistingShoreEnd> riverShoreEnds;
    for (int id = 0; id < static_cast<int>(audit.pieces.size()); ++id) {
        const auto& piece = audit.pieces[id];
        const auto& art = original.shapes.at(piece.tile);
        if (art.kind != Kind::Shore && !OpenWater(art)) continue;
        for (const auto& frame : art.frames)
            shoreOwners.emplace(XY{piece.x + frame.x, piece.y + frame.y}, id);
        if (planRiverJunctions && piece.complete && piece.datum == contact->datum
            && art.kind == Kind::Shore && art.ports.size() == 2) {
            for (int end=0; end<2; ++end)
                riverShoreEnds.push_back({static_cast<size_t>(id),end});
        }
    }
    std::set<XY> fixedRiverShore;
    std::set<XY> riverShoreSplices;
    std::set<XY> fixedRiverDryShore;
    std::map<XY,int> fixedRiverShoreWaterSides;
    if (fixedRiverJunctions) for (const auto& junction : contact->riverJunctions) {
        const auto& piece = junction.retainedShore;
        const auto& shape = original.shapes.at(piece.tile);
        for (const auto& frame : shape.frames) {
            const XY at{piece.x+frame.x,piece.y+frame.y};
            const auto cell = original.cells.find(at);
            if (cell == original.cells.end() || cell->second.tile != piece.tile || cell->second.sub != frame.sub
                || cell->second.level != piece.datum+frame.z) return 0;
            riverShoreSplices.insert(at);
            if (!junction.hasShorePort) continue;
            fixedRiverShore.insert(at);
            if (frame.terrain == 14) fixedRiverDryShore.insert(at);
            for (int dir = 0; dir < 4; ++dir) if (ShoreWaterFaces(shape,frame,dir))
                fixedRiverShoreWaterSides.emplace(XY{at.first+DX[dir],at.second+DY[dir]},cell->second.level);
        }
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
    if (narrowBank && std::any_of(existingBanks.begin(), existingBanks.end(),
        [&](const Contact& other) { return contact->Opposes(other); })) {
        retainedRiverBed = RiverBedRoute(original, *contact);
        DiagLog("PLATEAU-CONTACT retained river bed cells=%zu", retainedRiverBed.size());
    }
    if (wetBridgeBank) {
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
    std::vector<int> localLakeLabels;
    std::optional<std::vector<NativeDirectionRun>> priorCliffDirections;
    Snapshot merged;
    BackshoreSearch backshore;
    const auto commit=[&](Snapshot& stamped,const std::vector<Placement>& placed,const std::set<XY>& floor,
                          int datum,unsigned seed,int ramps,const std::set<XY>* requiredWet=nullptr,
                          int requiredRampKit=-1,const Audit* draftAudit=nullptr,
                          const std::set<XY>* retiredShoreCells=nullptr)->bool {
        CoastTiming::Step commitTiming(timing, CoastCommitAudit);
        commitFailure=0;
        // Normal submissions have already audited this exact draft. Deferred
        // repair reaches commit directly and still needs its entry check.
        const auto entryAudit = draftAudit ? Audit{} : Check(stamped);
        const auto& checked = draftAudit ? *draftAudit : entryAudit;
        if(!closesDraft(stamped, checked)){commitFailure=1;return false;}
        // The reservation is local to this draft. Committing copies the
        // terrain and leaves it available to the actual bridge fitter.
        for (const auto at : bridgeClearance) stamped.cells.at(at).locked = true;
        for (const auto at : plannedBridgeApproach) stamped.cells.at(at).locked = true;
        for (const auto at : plannedBridgeHead) stamped.cells.at(at).locked = true;
        timing.Begin(CoastRamps);
        // Independent contact drafts see the ramps already accepted into
        // this coast. Measure from native +2 treads on the same grade.
        const int spacing = config_.connectivity && !bridgeDraft
            ? RampSpacing() : MapGenControls::MinAdjacentCliffRampSpacing;
        const bool addRamp = (config_.connectivity || islandTarget) && !ramps;
        bool changedRamp=false;
        if (addRamp) {
            if (requiredRampKit<0) {
                const auto fit = [&](const auto& options) {
                    return !options.empty()
                        && AddCoastalRamp(original,stamped,checked,placed,options,datum,pendingRiverWalls,-1,spacing);
                };
                const bool needsPavement=bridgeDraft;
                changedRamp=needsPavement ? fit(highwayGrades) || fit(getNaturalGrades())
                    : fit(getNaturalGrades()) || fit(highwayGrades);
            }
            if (!changedRamp && !AddCoastalRamp(original,stamped,checked,placed,arts,datum,pendingRiverWalls,requiredRampKit,spacing)) {
                commitFailure=2;return false;
            }
            changedRamp=true;
        } else if (ramps==1 && requiredRampKit<0 && !getNaturalGrades().empty()) {
            changedRamp=AddCoastalRamp(original,stamped,checked,placed,getNaturalGrades(),datum,pendingRiverWalls,-1,spacing,true);
        }
        if (ramps && !changedRamp && (!RampMeetsDirectionLimit(stamped,checked,placed)
            || !NativeCliffRampsSpaced(stamped,checked,datum,spacing,placed))) {
            commitFailure=2;
            return false;
        }
        // Residue cleanup can expose the true wet foot of a formerly dry
        // corner. Its native material belongs to this same island transaction.
        // Installing a ramp invalidates the draft audit, including the
        // material continuations at the replaced cliff ports.
        bool materialChanged = false;
        if(!RestoreWetCliffFaces(stamped,changedRamp ? nullptr : &checked,&materialChanged)){commitFailure=4;return false;}
#if RMG_DEV
        wchar_t debugPath[32768]={};const bool captureFailure=islandTarget && GetEnvironmentVariableW(L"RMG_CAPTURE_ISLAND_SHORE_FAILURE",debugPath,static_cast<DWORD>(std::size(debugPath)))>0;
#else
        const bool captureFailure=false;
#endif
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
        const auto* currentProof = !changedRamp && !materialChanged && !narrowBank ? &checked : nullptr;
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
#if RMG_DEV
            static bool captured=false;
            if(captureFailure && !captured) {
                const auto dump=[&](const Snapshot& local,const wchar_t* suffix) {
                    auto merged=fullCanvas();for(const auto& entry:local.cells)merged.cells.at(entry.first)=entry.second;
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
#endif
            commitFailure=3;return false;
        }
        timing.Begin(CoastLocalProof);
        auto finalProof=Check(stamped);
        if(!closesDraft(stamped, finalProof)){
            for(const auto& issue:finalProof.issues)if(issue.hard)DiagLog("COAST-COMMIT-AUDIT code=%s xy=%d,%d tile=%d other=%d",issue.code.c_str(),issue.x,issue.y,issue.tile,issue.otherTile);
#if RMG_DEV
            static bool captured=false;
            if(captureFailure && !captured) {
                const auto dump=[&](const Snapshot& local,const wchar_t* suffix) {
                    auto merged=fullCanvas();for(const auto& entry:local.cells)merged.cells.at(entry.first)=entry.second;
                    const std::wstring path=std::wstring(debugPath)+suffix;std::ofstream out(path.c_str());
                    out<<size_.mapWidth<<' '<<size_.mapHeight<<' '<<baseLevel_<<'\n';
                    for(const auto& entry:merged.cells) {
                        const auto& c=entry.second;const auto xy=entry.first;
                        out<<xy.first<<' '<<xy.second<<' '<<c.tile<<' '<<c.sub<<' '<<c.level<<' '<<c.ramp<<' '<<c.locked<<" 0 "<<c.overlay<<' '<<c.overlayData<<'\n';
                    }
                };
                dump(unrepaired,L"-proof-before.state");dump(stamped,L"-proof-after.state");captured=true;
            }
#endif
            commitFailure=4;return false;
        }
        // An intact chain of ports can still leave a stretch of raw
        // ground behind the new cliff. Reject it while this contour is
        // replaceable, before it becomes the basis for the rest of the map.
        std::set<XY> changedCoast;
        const auto layout = [](const Cell& cell) {
            return std::tie(cell.tile,cell.sub,cell.level,cell.ramp,cell.sand);
        };
        for (const auto& [at,cell] : original.cells) {
            if (layout(cell) != layout(stamped.cells.at(at))) changedCoast.insert(at);
        }
        for (const auto& [at,cell] : unmodifiedShore) {
            if (layout(cell) != layout(stamped.cells.at(at))) changedCoast.insert(at);
            else changedCoast.erase(at);
        }
        if (ramps || changedRamp) {
            // Refitting the beach and wet faces can close a gap next to a
            // ramp that passed as an isolated kit. Check the assembled trail
            // through both wings and the +2 tread before claiming this bank.
            for (const auto& run : CliffDirectionRuns(stamped, finalProof)) {
                const auto shapeChanges = [&](const NativeDirectionStep& step) {
                    const auto& p = step.piece;
                    const auto& frames = stamped.shapes.at(p.tile).frames;
                    return std::any_of(frames.begin(), frames.end(), [&](const Frame& frame) {
                        return changedCoast.count({p.x+frame.x,p.y+frame.y}) != 0;
                    });
                };
                if (std::none_of(run.steps.begin(), run.steps.end(), [&](const NativeDirectionStep& step) {
                    return stamped.shapes.at(step.piece.tile).kind == Kind::Ramp;
                }) || std::none_of(run.steps.begin(), run.steps.end(), shapeChanges)) continue;
                if (!priorCliffDirections) priorCliffDirections = CliffDirectionRuns(original, audit);
                const bool unchanged = std::any_of(priorCliffDirections->begin(), priorCliffDirections->end(),
                    [&](const NativeDirectionRun& prior) {
                        return prior.datum == run.datum
                            && ((prior.start == run.start && prior.end == run.end)
                                || (prior.start == run.end && prior.end == run.start));
                    });
                if (unchanged) continue;
                DiagLog("COAST-COMMIT cliff ramp direction at=%d,%d length=%.3f",run.at.first,run.at.second,run.length);
                commitFailure=17;return false;
            }
        }
        if (contact && contact->bankSpan>=LongBankLength) {
            // Shore joining can replace pieces of the searched native ring.
            // Recheck its real heading once the ring and its ramp are placed.
            const auto runs=CliffStyleRuns(stamped,finalProof);
            if (std::any_of(runs.begin(),runs.end(),[&](const CliffStyleRun& run) {
                return changedCoast.count(run.at) && !run.acrossRamps && !run.repeatedGeometry
                    && !run.repeatedCorners && !run.repeatedPattern && !run.directionPenalty
                    && !run.horizontalWetRepeat && !run.horizontalDryRepeat;
            })) {commitFailure=15;return false;}
        }
        if (!PreservesShoreCoverage(original, stamped, changedCoast)) {commitFailure=14;return false;}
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
            if (PeninsulaDepth(stamped, *contact, nullptr, contact->minimumLakeDepth) < contact->minimumLakeDepth) {
                commitFailure=10;
                return false;
            }
        }
        timing.Begin(CoastWaterProof);
        std::set<XY> channel;
        if (boundedFit) {
            if (reachedWholeMapProof) *reachedWholeMapProof = true;
            // Every draft covers this same crop. Repaint that window in one
            // full snapshot instead of rebuilding the rest of the map.
            if (merged.cells.empty()) merged = fullCanvas();
            for (const auto& e : stamped.cells) merged.cells.at(e.first) = e.second;
            if (contact && contact->river >= 0) {
                channel = RiverChannel(merged, *contact);
                if (channel.empty()) {commitFailure=9;return false;}
            } else if (contact) {
                if (!readOriginalLake) {
                    std::vector<uint8_t> seen;
                    const auto& before = fullCanvas();
                    auto old = TraceWaterComponent(before,contact->lakeSeed,datum,seen);
                    std::sort(old.begin(),old.end());
                    contact->lakeWater.clear();
                    contact->lakeWater.reserve(old.size());
                    for (const auto index : old)
                        contact->lakeWater.push_back((before.cells.begin()+index)->first);
                    readOriginalLake = true;
                }
                const auto survives = [&](XY at) {
                    const auto cell = stamped.cells.find(at);
                    return cell == stamped.cells.end() || (cell->second.level == datum && IsWetSurface(stamped,cell->second));
                };
                const bool locallyPreserved = std::any_of(contact->lakeWater.begin(),contact->lakeWater.end(),survives)
                    && LocalWaterPathsPreserved(original,stamped,datum,fitBounds,localLakeLabels);
                if (!locallyPreserved && !LakeSurfaceIntact(merged,*contact)) {commitFailure=9;return false;}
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
            if (bankLength < (std::max)(MinimumBankLength, contact->bankSpan)
                || (contact->maximumBankSpan && bankLength > contact->maximumBankSpan)) {
                DiagLog("PLATEAU-CONTACT rejected bank length river=%d station=%d side=%d span=%d", contact->river, contact->station, contact->bank, bankLength);
                if (fitId && fixedRiverJunctions)
                    std::printf("RIVER-SPAN id=%d required=%d maximum=%d actual=%d stations=%zu\n",
                        fitId,contact->bankSpan,contact->maximumBankSpan,bankLength,bank.size());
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
            for (const auto& other : existingBanks) {
                if (other.AwaitsRiverContour() || !contact->Opposes(other)) continue;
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
            const auto& before = fullCanvas();
            if (!sharedAudit && !auditedWhole) {
                wholeBaseline = Check(before);
                auditedWhole = true;
            }
            if (!PreservesCliffDraft(before, merged, sharedAudit ? *sharedAudit : wholeBaseline, false)
                || ((islandTarget || bridgeAnchor) && !WaterLandformsIntact(merged))) {
                commitFailure = 8;
                return false;
            }
            if ((contact || bridgeAnchor) && !changedCoast.empty()) {
                // The fitted crop already measured every changed terrain
                // frame. Try the exact local exit proof around that edit
                // before tracing reachability across the whole map again.
                const auto [x,y] = *changedCoast.begin();
                LandAccessWindow changed{x,y,x,y};
                for (const auto [xx,yy] : changedCoast) {
                    changed.top = (std::min)(changed.top,yy);
                    changed.bottom = (std::max)(changed.bottom,yy);
                    changed.right = xx;
                }
                if (!PreservesLandAccess(before, merged, changed)) {commitFailure=13;return false;}
            }
        }
        timing.Begin(CoastRecord);
        if (contact) {
            if (fixedRiverJunctions) for (const auto& junction : contact->riverJunctions) {
                for (const auto& p : {junction.piece,junction.retainedShore}) {
                    const auto& art = stamped.shapes.at(p.tile);
                    if (art.kind == Kind::Shore && !junction.hasShorePort) continue;
                    // The ordinary shore may outgrow its provisional mate.
                    // An audited removal releases that whole shore image;
                    // the transition's own native frames stay fixed.
                    if (retiredShoreCells && art.kind == Kind::Shore
                        && std::all_of(art.frames.begin(),art.frames.end(),[&](const Frame& frame) {
                            const XY at{p.x+frame.x,p.y+frame.y};
                            const auto cell = stamped.cells.find(at);
                            return retiredShoreCells->count(at) && cell != stamped.cells.end()
                                && cell->second.level == p.datum+frame.z && IsWetSurface(stamped,cell->second);
                        })) continue;
                    if (std::any_of(art.frames.begin(),art.frames.end(),[&](const Frame& frame) {
                        const auto cell = stamped.cells.find({p.x+frame.x,p.y+frame.y});
                        return cell == stamped.cells.end() || cell->second.tile != p.tile
                            || cell->second.sub != frame.sub || cell->second.level != p.datum+frame.z;
                    })) return false;
                }
            }
            if (bankLength) {
                contact->bankSpan = bankLength;
                if (fitId && fixedRiverJunctions) std::printf("RIVER-CONTOUR id=%d river=%d bank=%d span=%d images=%zu\n",
                    fitId,contact->river,contact->bank,bankLength,placed.size());
                DiagLog("PLATEAU-CONTACT bank river=%d station=%d side=%d length=%d",
                    contact->river, contact->station, contact->bank, bankLength);
            }
            if (fixedRiverJunctions && contact->bendStation >= 0) {
                // A fitted native rim can move a few cells inward from the
                // noise boundary. Reserve the walking route to a crest on
                // the actual high plane, where the shared slope can reach.
                const auto crest = [&](XY at) {
                    const auto cell = stamped.cells.find(at);
                    return cell != stamped.cells.end() && cell->second.level == datum+4
                        && !cell->second.ramp && !stamped.shapes.count(cell->second.tile);
                };
                const auto supportedCrest = [&](XY at) {
                    if (!crest(at)) return false;
                    for (int d=0; d<4; ++d)
                        if (!crest({at.first+DX[d],at.second+DY[d]})) return false;
                    return true;
                };
                if (!supportedCrest(contact->core)) {
                    const auto prior = contact->core;
                    int closest = INT_MAX;
                    for (const auto at : floor) {
                        const int distance = std::abs(at.first-prior.first)+std::abs(at.second-prior.second);
                        if (distance >= closest || !supportedCrest(at)) continue;
                        closest = distance;
                        contact->core = at;
                    }
                }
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
            // An unchanged shore mate is still part of the reserved
            // footprint. Its original frame is a publication precondition.
            changedCoast.insert(fixedRiverShore.begin(),fixedRiverShore.end());
            if (fixedRiverJunctions) contact->edits.clear();
            for (const auto& at : changedCoast) {
                const auto source = unmodifiedShore.find(at);
                const auto& old = source == unmodifiedShore.end() ? original.cells.at(at) : source->second;
                contact->edits.push_back({at,old,stamped.cells.at(at)});
            }
            return !contact->edits.empty();
        }
        if (bridgeDraft) {
            for (const auto at : bridgeClearance) merged.cells.at(at).locked = fullCanvas().cells.at(at).locked;
            *bridgeDraft = std::move(merged);
            return true;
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
    // The audit assigns consecutive piece IDs. A byte per piece covers
    // this traversal with direct indexing and keeps the original walk order.
    std::vector<uint8_t> visited(audit.pieces.size());
    std::vector<std::vector<int>> coasts;
    for(size_t root=0;root<audit.pieces.size();++root) {
        const auto& shape=original.shapes.at(audit.pieces[root].tile);
        if(shape.kind!=Kind::Shore || visited[root])continue;
        std::vector<int> line;int id=static_cast<int>(root),incoming=0;
        while(id>=0 && !visited[id]) {
            visited[id]=1;line.push_back(id);const auto& p=audit.pieces[id];const auto& s=original.shapes.at(p.tile);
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
        const auto usesContactShore = [&](const Placement& piece) {
            if (piece.datum != contact->datum) return false;
            if (!fixedRiverJunctions) return XY{piece.x,piece.y} == contact->shore;
            // The original survey shore can lie inside the new highland.
            // After fitting the two junctions, only the exterior shore
            // owners still identify this coast.
            return std::any_of(contact->riverJunctions.begin(),contact->riverJunctions.end(),[&](const auto& end) {
                const auto& shore = end.retainedShore;
                return piece.x == shore.x && piece.y == shore.y && piece.tile == shore.tile;
            });
        };
        coasts.erase(std::remove_if(coasts.begin(), coasts.end(), [&](const auto& coast) {
            return std::none_of(coast.begin(),coast.end(),[&](int id) { return usesContactShore(audit.pieces[id]); });
        }), coasts.end());
        // Both ends close the same fixed outline, even when they connect to
        // separate visible shore chains. There is only one return to solve.
        if (fixedRiverJunctions && coasts.size() > 1) coasts.resize(1);
        // A planned river reach already has measured sections. Its anchor
        // can be in a short shoreline fragment at a fork or cliff cut.
        if (coasts.empty() && contact->river >= 0) {
            for (size_t i = 0; i < audit.pieces.size(); ++i) {
                const auto& piece = audit.pieces[i];
                if (piece.complete && usesContactShore(piece)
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
        const unsigned seed = reservedRiverEnds
            ? CoordHash(contact->shore.first,contact->shore.second,config_.mapRngSeed^0xC0457u)
            : CoordHash(coast.front(),variation,config_.mapRngSeed^0xC0457u);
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
                const int noise=ShapeNoise(p.x+e.x,p.y+e.y,MapGenControls::TerrainWavePeriod(24,config_.CliffWave()),seed);
                const int width=(std::min)(depth-2,(std::max)(6,reach+static_cast<int>(config_.CliffWave()*noise/32)));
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
            if (contact->bridgeWall.first >= 0) {
                const auto head = contact->bridgeWall;
                const int dx = contact->intoX, dy = contact->intoY;
                for (int lane = 1; lane <= 3; ++lane) for (int row = 0; row <= bridgeRows; ++row) {
                    const XY at{head.first - dx*row + std::abs(dy)*lane,
                                head.second - dy*row + std::abs(dx)*lane};
                    if (Surface(original, at, datum) == 1 && !retainedRiverBed.count(at)) desired.insert(at);
                }
            }
        }
        XY contourCore{islandX, islandY};
        if(bridgeAnchor) {
            desired.clear();const auto& h=*bridgeDirection;
            const int cx=bridgeAnchor->x+h.entryX,cy=bridgeAnchor->y+h.entryY;
            // Ring closure alone can seal a narrow strip along the face.
            // Route around a real approach far enough behind the bridgehead.
            contourCore = {cx - 6 * h.dx, cy - 6 * h.dy};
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
        if(desired.size()<35 || (bridgeAnchor && !desired.count(contourCore)))continue;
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
        if (contact && !fixedRiverJunctions && !regionStageAttempt_ && !bridgeAnchor
            && contact->bridgeWall.first < 0 && desired.size() >= 120) {
            // Shape the dry part of the proposed crest before fitting the
            // wall. The measured wet connections and river course still
            // determine where the toe may touch the shore.
            const auto editable = [&](XY at, bool) {
                return at != contact->core && Surface(original,at,datum) == 1 && !retainedRiverBed.count(at)
                    && !IsReservedWaterfallApron(at.first,at.second)
                    && IsWithinUsableArea({static_cast<int16_t>(at.first),static_cast<int16_t>(at.second)},true);
            };
            const auto turns = MapGenContours::ShapeCliffHeadings(desired,seed,desired.size()*95/100,editable,1,5,config_.CliffWaveProfile());
            if (turns.fitted) DiagLog("COASTAL-HEADING core=%d,%d reaches=%d turns=%d",contact->core.first,
                contact->core.second,turns.reaches,turns.fitted);
        }
        int left=desired.begin()->first,right=left,top=desired.begin()->second,bottom=top;
        std::set<XY> edge;
        for(const auto xy:desired) {
            left=(std::min)(left,xy.first);right=(std::max)(right,xy.first);top=(std::min)(top,xy.second);bottom=(std::max)(bottom,xy.second);
            for(int d=0;d<4;++d)if(!desired.count({xy.first+DX[d],xy.second+DY[d]})){edge.insert(xy);break;}
        }
        if (fixedRiverJunctions) for (const auto& [piece,port] : contact->waterwardArc) {
            // Keep fixed material in the graph even where the dry return
            // moves inland. Distances still follow the actual dry outline.
            for (const auto& f : original.shapes.at(piece.tile).frames) {
                left = (std::min)(left,piece.x+f.x);
                right = (std::max)(right,piece.x+f.x);
                top = (std::min)(top,piece.y+f.y);
                bottom = (std::max)(bottom,piece.y+f.y);
            }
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
            if (retainedRiverBed.count(xy) || fixedRiverShore.count(xy)) return false;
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
        // All authored wall trials on this outline read the same ground.
        // Cache the wet and reserved meanings independently of Surface():
        // a locked wet cell still counts as water beside a cliff toe.
        enum FitCellFlag : uint8_t { FitWet = 1, FitShoreFringe = 2, FitRiverBed = 4, FitRaise = 8 };
        std::vector<uint8_t> fitFlags(surfaces.size());
        constexpr int NoShoreFrame = (std::numeric_limits<int>::min)();
        std::vector<int> shoreTerrain(surfaces.size(), NoShoreFrame);
        for (int y = top; y <= bottom; ++y) for (int x = left; x <= right; ++x) {
            const XY at{x, y};
            const int idx = indexAt(at);
            fitFlags[idx] = (WetAt(original, at, datum) ? FitWet : 0)
                | (shoreFringe.count(at) ? FitShoreFringe : 0)
                | (retainedRiverBed.count(at) ? FitRiverBed : 0)
                | (canRaise(at, surfaces[idx]) ? FitRaise : 0);
            if (surfaces[idx] != 3) continue;
            const auto& cell = original.cells.at(at);
            if (const auto* frame = FrameAt(original.shapes.at(cell.tile), cell.sub))
                shoreTerrain[idx] = frame->terrain;
        }
        const auto fitWetAt = [&](XY at) {
            const int idx = indexAt(at);
            return idx >= 0 ? (fitFlags[idx] & FitWet) != 0 : WetAt(original, at, datum);
        };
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
        std::vector<uint8_t> dryGround;
        std::vector<int> dryOutlineDistance;
        if (reservedRiverEnds) {
            dryGround.resize(surfaces.size());
            for (int y = top; y <= bottom; ++y) for (int x = left; x <= right; ++x) {
                const int index = indexAt({x,y});
                // A shore TMP can contain both dry and wet subframes.
                // The ordinary cliff may only occupy the dry subframes.
                dryGround[index] = !(fitFlags[index] & FitRiverBed)
                    && (surfaces[index] == 1 || (surfaces[index] == 3 && shoreTerrain[index] == 14));
            }
        }
        if (fixedRiverJunctions && (!bend || contact->waterwardArc.empty())) {
            dryOutlineDistance.assign(surfaces.size(), -1);
            queue.clear();
            for (const auto at : edge) {
                const auto index = indexAt(at);
                if (!dryGround[index]) continue;
                bool separatesDryHeights = false;
                for (int d = 0; d < 4; ++d) {
                    const int next = indexAt({at.first+DX[d],at.second+DY[d]});
                    separatesDryHeights |= next >= 0 && dryGround[next] && !wanted[next];
                }
                if (!separatesDryHeights) continue;
                dryOutlineDistance[index] = 0;
                queue.push_back(at);
            }
            // The wet edge of the high ground must not attract the return.
            // Measure distance to its dry height break along dry land, so a
            // nearby rim across a river bend cannot seed a shortcut.
            for (size_t i = 0; i < queue.size(); ++i) {
                const auto at = queue[i];
                const int nextDistance = dryOutlineDistance[indexAt(at)] + 1;
                if (nextDistance > 5) continue;
                for (int d = 0; d < 4; ++d) {
                    const XY next{at.first+DX[d],at.second+DY[d]};
                    const int index = indexAt(next);
                    if (index < 0 || !dryGround[index] || dryOutlineDistance[index] >= 0) continue;
                    dryOutlineDistance[index] = nextDistance;
                    queue.push_back(next);
                }
            }
        }
        const auto onDryReturn = [&](const Shape& shape, const Placement& piece,
                                     const std::map<XY,Cell>* shoreEdits = nullptr) {
            if (shape.kind == Kind::WaterCliff) return false;
            int shoreFrames = 0;
            const auto dryAt = [&](XY at, int index) {
                if (index < 0 || (fitFlags[index] & FitRiverBed)) return false;
                if (shoreEdits) {
                    const auto edited = shoreEdits->find(at);
                    if (edited != shoreEdits->end()) {
                        const auto& cell = edited->second;
                        const int surface = SurfaceKind(original,cell);
                        return cell.level == datum && (surface == 1 || (surface == 3 && !IsWetSurface(original,cell)));
                    }
                }
                return dryGround[index] != 0;
            };
            const auto editableBeach = [&](XY at, int index) {
                if (index < 0 || surfaces[index] != 3 || (fitFlags[index] & FitRiverBed) || fixedRiverShore.count(at))
                    return false;
                return !shoreEdits || !shoreEdits->count(at) || SurfaceKind(original,shoreEdits->at(at)) == 3;
            };
            return std::all_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& f) {
                const XY at{piece.x+f.x,piece.y+f.y};
                const int index = indexAt(at);
                if (index < 0) return false;
                if (dryAt(at,index)) return true;
                // A rear cliff can take the last one or two subframes of
                // a beach that already reaches dry ground. The shared
                // shore fit replaces its complete owner. The return still
                // cannot cross a cell of the bed or of open water.
                if (shape.kind != Kind::Cliff || shape.slot <= 22
                    || !editableBeach(at,index) || ++shoreFrames > 2) return false;
                for (int dir = 0; dir < 4; ++dir) {
                    const XY nearby{at.first+DX[dir],at.second+DY[dir]};
                    const auto neighborIndex = indexAt(nearby);
                    if (dryAt(nearby,neighborIndex)) return true;
                    if (!editableBeach(nearby,neighborIndex)) continue;
                    for (int side = 0; side < 4; ++side) {
                        const XY land{nearby.first+DX[side],nearby.second+DY[side]};
                        if (dryAt(land,indexAt(land))) return true;
                    }
                }
                return false;
            });
        };
        const auto dryPortDistance = [&](const Port& port, const Port& mouth) {
            const int index = indexAt({port.x,port.y});
            if (index >= 0 && dryOutlineDistance[index] >= 0) return dryOutlineDistance[index];
            // The native socket can be beside the water at the end of the
            // transition. A short dry attachment there is part of the rim.
            return std::abs(port.x-mouth.x)+std::abs(port.y-mouth.y) <= 5 ? 5 : 12;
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
        // The native pieces, original shore and editable fringe are fixed
        // throughout this contour search. A new return only changes which
        // of the already possible mates are blocked by its own frames.
        using ShoreMateSite = std::tuple<ShoreMateKey,int,int>;
        const auto siteHash = [](const ShoreMateSite& site) {
            const auto& [key,x,y] = site;
            const auto [tile,dx,dy,dir,side] = key;
            const auto salt = RandomMapGenerator::CoordHash(dx,dy,static_cast<uint32_t>(tile)*16u+dir*4u+side);
            return RandomMapGenerator::CoordHash(x,y,salt);
        };
        std::unordered_map<ShoreMateSite,std::vector<const ShoreMate*>,decltype(siteHash)> siteShoreMates(0,siteHash);
        const auto fitsShoreMate = [&](const Shape& wall, int x, int y, const Port& port,
                                      const std::set<XY>* blocked = nullptr, const ShoreRules* rules = nullptr) {
            const auto key = shoreMateKey(wall,x,y,port);
            auto cached = siteShoreMates.try_emplace(std::make_tuple(key,x,y));
            auto& possible = cached.first->second;
            if (cached.second) {
                const auto mates = usableShoreMates.find(key);
                if (mates == usableShoreMates.end()) return false;
                for (const auto& mate : mates->second) {
                    const bool fits = std::all_of(mate.art->frames.begin(),mate.art->frames.end(),[&](const Frame& frame) {
                        const XY at{x+mate.dx+frame.x,y+mate.dy+frame.y};
                        const int idx = indexAt(at);
                        // The indexed surface uses the same datum here.
                        // A bridge can reinterpret a wet shore cell.
                        const bool inField = !bridgeAnchor && idx >= 0;
                        const int surface = inField ? surfaces[idx] : Surface(original,at,datum);
                        const bool changesSurface = frame.terrain == 14 ? surface == 2 && !narrowBank : surface == 1;
                        return surface && (!changesSurface || (inField ? (fitFlags[idx] & FitShoreFringe) != 0 : shoreFringe.count(at) != 0));
                    });
                    if (fits) possible.push_back(&mate);
                }
            }
            if (!blocked && !rules) return !possible.empty();
            for (const auto* mate : possible) {
                const bool fits = std::all_of(mate->art->frames.begin(),mate->art->frames.end(),[&](const Frame& frame) {
                    const XY at{x+mate->dx+frame.x,y+mate->dy+frame.y};
                    return (!blocked || !blocked->count(at)) && (!rules || ShoreSurfaceFits(*rules,at,frame.terrain));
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
        struct WallApron {
            std::vector<uint8_t> exposed;
            int drySides = 0;
        };
        std::vector<WallApron> wallAprons(arts.size());
        if (rearContact || localShoreJoints) for (size_t i = 0; i < arts.size(); ++i) {
            const auto& shape = arts[i].shape;
            if (shape.slot > 22 || (shape.kind != Kind::Cliff && shape.kind != Kind::WaterCliff)) continue;
            auto& apron = wallAprons[i];
            apron.exposed.resize(shape.frames.size());
            for (const auto& port : shape.ports) if (port.domain == Domain::Cliff && port.side == 1)
                apron.drySides |= 1 << (port.dir % 2 ? 2 : 1);
            // A sparse TMP's exposed sides are properties of its art, not
            // of where it is tried. Compute them once for every frame.
            for (size_t j = 0; j < shape.frames.size(); ++j) {
                const auto& frame = shape.frames[j];
                if (frame.z != 0) continue;
                for (int dir = 0; dir < 4; ++dir) {
                    const auto neighbour = [&](const Frame& other) {
                        return other.x == frame.x + DX[dir] && other.y == frame.y + DY[dir];
                    };
                    if (std::none_of(shape.frames.begin(), shape.frames.end(), neighbour))
                        apron.exposed[j] |= 1u << dir;
                }
            }
        }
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
                const bool meetsExistingShore = reservedRiverEnds && existingShorePorts.count(KeyOf(Across(end)));
                if (localShoreJoints && !meetsExistingShore && !fitsShoreMate(a.shape, x, y, end)) return false;
                if (wetBridgeBank && !existingShorePorts.count(KeyOf(Across(end)))
                    && !fitsShoreMate(a.shape, x, y, end)) return false;
                if (rearContact && !fitWetAt({end.x, end.y})) {
                    const auto mate = Across(end);
                    const int low = end.side == 1 ? 1 : -1;
                    const int lx = end.dir % 2 ? 0 : low, ly = end.dir % 2 ? low : 0;
                    if (!fitWetAt({mate.x + lx, mate.y + ly})
                        && !fitWetAt({mate.x + 2*lx, mate.y + 2*ly})) return false;
                }
            }
            const auto& apron = wallAprons[&a - arts.data()];
            const int bankX = contact ? contact->intoX : 0, bankY = contact ? contact->intoY : 0;
            const bool front = contact && contact->bridgeWall.first >= 0 && bankX + bankY > 0;
            const int bridgeLane = front ? (bankX ? y - contact->bridgeWall.second : x - contact->bridgeWall.first) : -1;
            const bool bridgeToe = front && bridgeLane >= 0 && bridgeLane < 5
                && (bankX ? x == contact->bridgeWall.first : y == contact->bridgeWall.second)
                && a.shape.kind == Kind::WaterCliff && a.shape.slot == (bankX ? 18 : 8);
            for (size_t n = 0; n < a.shape.frames.size(); ++n) {
                const auto& f = a.shape.frames[n];
                const XY xy{x+f.x,y+f.y};
                if (!fixedRiverShore.empty() && fixedRiverShore.count(xy)) return false;
                const int idx = indexAt(xy);
                if (idx < 0 || !surfaces[idx]) return false;
                const auto mask = surfaces[idx];
                const auto flags = fitFlags[idx];
                if ((flags & FitRiverBed)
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
                if ((f.z > 0 || (rearContact && mask == 3)) && !(flags & FitRaise)) return false;
                if (!apron.exposed.empty() && apron.exposed[n]) {
                    // A back-wall return can turn into a visible face. Its
                    // apron must already agree with the selected material;
                    // otherwise the repair pass wets the whole inland face.
                    const bool wet = a.shape.kind == Kind::WaterCliff;
                    for (int d = 0; d < 4; ++d) {
                        if (!(apron.exposed[n] & (1 << d))) continue;
                        const XY foot{xy.first + DX[d], xy.second + DY[d]};
                        if (!wet && (apron.drySides & (1 << d)) && fitWetAt(foot)) return false;
                        const int footIndex = indexAt(foot);
                        if (wet && footIndex >= 0 && surfaces[footIndex] == 1
                            && !(fitFlags[footIndex] & FitShoreFringe) && !(narrowBank && wanted[footIndex])) return false;
                    }
                }
                if (a.ramp && mask != 1) {
                    // An island ramp may reuse an existing dry shore
                    // subframe. The whole shore owner is rejoined on commit.
                    if (!islandTarget || mask != 3) return false;
                    if (shoreTerrain[idx] != 14) return false;
                }
                if ((a.ramp && bridgeClearance.count(xy)) || bridgeApproach.count(xy)) return false;
                if (a.ramp && !islandTarget && (flags & FitShoreFringe)) return false;
                if(pureBack && mask==3)return false;
                const bool mayShiftShore = (narrowBank && (flags & FitShoreFringe))
                    || (bridgeToe && RiverBedAt(original, xy, datum));
                if(f.z==0 && a.shape.kind==Kind::WaterCliff && a.shape.slot<=22 && mask==1 && !mayShiftShore)return false;
                if(f.z==0 && a.shape.kind==Kind::WaterCliff && a.shape.slot<=22 && mask==3) {
                    const int old = shoreTerrain[idx];
                    if (old == NoShoreFrame) return false;
                    if (old != 9 && old != 10) {
                        // Move the toe within an existing complete shoreline
                        // image if that dry frame already has wet frontage.
                        bool alongWater = false;
                        if (localShoreJoints && old == 14) for (int d = 0; d < 4; ++d)
                            alongWater |= fitWetAt({xy.first + DX[d], xy.second + DY[d]});
                        if (!alongWater && !mayShiftShore) return false;
                    }
                }
                if(f.z==0 && a.shape.kind==Kind::Cliff && a.shape.slot<=22 && mask==2)return false;
                if(f.z==0 && a.shape.kind==Kind::Cliff && a.shape.slot<=22 && mask==3) {
                    if (shoreTerrain[idx] == 9 || shoreTerrain[idx] == 10) return false;
                }
                if(a.shape.kind==Kind::WaterCliff && a.shape.slot>=23 && !mayShiftShore
                    && ((f.terrain==14 && mask==2) || (f.terrain==10 && mask==1)))return false;
            }
            return true;
        };
        const auto fitsTerrain=[&](const Art& a,int x,int y) {
            if(x<left || x>right || y<top || y>bottom)return false;
            const size_t index=static_cast<size_t>(&a-arts.data())*surfaces.size()+x-left+fieldWidth*(y-top);
            auto& cached=fixedFits[index];
            if (cached < 0) cached = fixedFit(a,x,y)
                && CliffApronClearsShore(a.shape,{x,y,a.shape.tile,datum,true},fixedRiverDryShore);
            return cached != 0;
        };
        const auto fit=[&](const Art& a,int x,int y) {
            if(!fitsTerrain(a,x,y))return false;
            for (const auto& f : a.shape.frames) {
                const int at = indexAt({x + f.x, y + f.y});
                if (at >= 0 && occupied[at]) return false;
            }
            return true;
        };
        // The wet wall and its edited shore have already been fitted together.
        // Rechecking that wall against the unpainted height rim would treat
        // portions outside the dry guide as new candidates. Check ownership
        // here, and check the complete native water and cliff joins at commit.
        const auto ownsFixedWetFrames = [&](const Art& art, int x, int y) {
            return std::all_of(art.shape.frames.begin(),art.shape.frames.end(),[&](const Frame& frame) {
                const XY at{x+frame.x,y+frame.y};
                const int index = indexAt(at);
                const auto cell = original.cells.find(at);
                return index >= 0 && !occupied[index] && !fixedRiverShore.count(at)
                    && cell != original.cells.end() && !cell->second.locked;
            });
        };
        const auto heightMismatch = [&](const Port& end) {
            const auto roundQuarter = [](int offset) {
                return (offset + (offset < 0 ? -2 : 2)) / 4;
            };
            const int nx = end.dir%2 ? 0 : (end.side == 1 ? -1 : 1);
            const int ny = end.dir%2 ? (end.side == 1 ? -1 : 1) : 0;
            // Sample both sides of the port at exact quarter-cell positions.
            const int px = 4*end.x+2*DX[end.dir], py = 4*end.y+2*DY[end.dir];
            const XY high{roundQuarter(px+3*nx),roundQuarter(py+3*ny)};
            const XY low{roundQuarter(px-3*nx),roundQuarter(py-3*ny)};
            return int(!wantedAt(high))+int(wantedAt(low));
        };
        const auto portMismatch=[&](const Art& a,int x,int y) {
            int mismatch=0;
            for (const auto& end : a.shape.ports) if (end.domain == Domain::Cliff)
                mismatch += heightMismatch(At({x,y,a.shape.tile,datum,true},end));
            return mismatch;
        };
        const auto surveyRiverJunctions = [&] {
            RiverTerminals terminals;
            const auto& sections = contact->riverSections;
            if (sections.size() < MinimumBankLength) return terminals;
            const auto headingSide = [](const Port& port) {
                return (port.dir % 2 ? DX[port.dir] : -DY[port.dir]) * (port.side == 1 ? -1 : 1);
            };
            const auto back = [](const Shape& shape) {
                return shape.kind == Kind::Cliff && shape.ports.size() == 2
                    && (shape.ports[0].side == 2 || shape.ports[1].side == 2);
            };
            struct ShoreSeat {
                const Art* transition;
                Placement shore;
                Port shoreEnd, nextShoreEnd;
                std::shared_ptr<const std::vector<Contact::Edit>> shoreEdits;
                const Placement* exteriorShore;
                Port exteriorEnd;
            };
            std::map<XY,std::vector<ShoreSeat>> shoreSeats;
            std::map<Key,size_t> shoreAtPort;
            for (const auto& reference : riverShoreEnds) {
                const auto& shore = audit.pieces[reference.owner];
                shoreAtPort.emplace(KeyOf(At(shore,original.shapes.at(shore.tile).ports[reference.end])),reference.owner);
            }
            const auto planShore = [&](const Placement& shore, const std::vector<Placement>& removed)
                -> std::shared_ptr<const std::vector<Contact::Edit>> {
                int left = shore.x, right = shore.x, top = shore.y, bottom = shore.y;
                const auto& shoreShape = original.shapes.at(shore.tile);
                const auto include = [&](const Placement& piece) {
                    const auto& art = original.shapes.at(piece.tile);
                    left = (std::min)(left,piece.x);
                    right = (std::max)(right,piece.x+art.width-1);
                    top = (std::min)(top,piece.y);
                    bottom = (std::max)(bottom,piece.y+art.height-1);
                };
                include(shore);
                for (const auto& old : removed) include(old);
                const auto includeShoreWater = [&](XY at) {
                    const auto cell = original.cells.find(at);
                    if (cell == original.cells.end() || !shoreFringe.count(at) || cell->second.overlay >= 0) return false;
                    const auto art = original.shapes.find(cell->second.tile);
                    if (art != original.shapes.end() && OpenWater(art->second))
                        if (const auto* own = FrameAt(art->second,cell->second.sub))
                            include({at.first-own->x,at.second-own->y,cell->second.tile,datum,true});
                    return true;
                };
                for (const auto& frame : shoreShape.frames) {
                    if (!includeShoreWater({shore.x+frame.x,shore.y+frame.y})) return {};
                }
                std::set<XY> drySupport;
                ForEachDryShoreNeighbor(shoreShape,shore,[&](XY at,int level) {
                    if (level == datum) drySupport.insert(at);
                });
                for (const auto& at : drySupport) if (!includeShoreWater(at)) return {};
                const auto base = Crop(original,left,top,right,bottom);
                Snapshot trial;
                if (!StageReplacement(base,removed,{shore},trial)) return {};
                const auto openDrySupport = [&](XY at) {
                    const auto found = trial.cells.find(at);
                    if (found == trial.cells.end() || found->second.level != datum) return false;
                    const auto art = trial.shapes.find(found->second.tile);
                    return art != trial.shapes.end() && art->second.kind == Kind::Water;
                };
                Audit missingSupport;
                for (const auto& at : drySupport) if (openDrySupport(at))
                    missingSupport.issues.push_back({"shore_land_side",at.first,at.second});
                if (!missingSupport.issues.empty()) {
                    // Reserve the whole native water owner so a short shore
                    // replacement can close its own dry face at selection.
                    FillShoreLandSides(trial,&missingSupport);
                    if (std::any_of(drySupport.begin(),drySupport.end(),openDrySupport)) return {};
                }
                auto edits = std::make_shared<std::vector<Contact::Edit>>();
                for (const auto& [at,before] : base.cells) {
                    const auto& after = trial.cells.at(at);
                    if (std::tie(before.tile,before.sub,before.level,before.ramp,before.sand)
                        == std::tie(after.tile,after.sub,after.level,after.ramp,after.sand)) continue;
                    if (before.locked || before.overlay >= 0) return {};
                    edits->push_back({at,before,after});
                }
                return edits;
            };
            // Keep the outer shore socket. The inner socket may come from
            // a shorter or offset native shore image. Its complete edit is
            // staged only when it can meet a real cliff transition.
            const auto offerShore = [&](const Placement& shore,int inner,const std::vector<Placement>& removed) {
                const auto& shoreShape = original.shapes.at(shore.tile);
                const auto shoreEnd = At(shore,shoreShape.ports[inner]);
                const auto nextShoreEnd = At(shore,shoreShape.ports[inner^1]);
                const auto socket = Across(shoreEnd);
                if (distanceToOutline({socket.x,socket.y}) > 5+shoreReach) return;
                // The altered shore socket must still fit the existing bank
                // beyond it. Trace the adjoining native pieces, including
                // shore tiles that already carry a low bridge overlay.
                const auto point = [](const Port& end) -> XY {
                    return {2*end.x+DX[end.dir],2*end.y+DY[end.dir]};
                };
                const auto start = point(shoreEnd), first = point(nextShoreEnd);
                const int vx = first.first-start.first, vy = first.second-start.second;
                auto end = nextShoreEnd;
                constexpr int Limit = 2*WaterShoreDirectionLimit;
                for (int step = 0; step <= WaterShoreDirectionLimit; ++step) {
                    const auto at = point(end);
                    const int dx = at.first-start.first, dy = at.second-start.second;
                    if (dx*dx+dy*dy > Limit*Limit) {
                        if (fitId) std::printf("RIVER-SHORE-DIRECTION id=%d shore=%d,%d\n",fitId,shore.x,shore.y);
                        return;
                    }
                    const auto across = shoreAtPort.find(KeyOf(Across(end)));
                    if (across == shoreAtPort.end()) break;
                    const auto& peer = audit.pieces[across->second];
                    const auto& ports = original.shapes.at(peer.tile).ports;
                    const auto next = At(peer,KeyOf(At(peer,ports[0])) == across->first ? ports[1] : ports[0]);
                    const auto finish = point(next);
                    const int sx = finish.first-at.first, sy = finish.second-at.second;
                    if (vx*sy != vy*sx || vx*sx+vy*sy <= 0) break;
                    end = next;
                }
                const auto outside = shoreAtPort.find(KeyOf(Across(nextShoreEnd)));
                const Placement* exterior = outside == shoreAtPort.end() ? nullptr : &audit.pieces[outside->second];
                Port farEnd = nextShoreEnd;
                if (bend) {
                    // A perpendicular shore image is only an attachment.
                    // Its other end must join a bank owner outside the set
                    // replaced by the transition.
                    if (!exterior || std::any_of(removed.begin(),removed.end(),[&](const Placement& old) {
                        return std::tie(exterior->x,exterior->y,exterior->tile) == std::tie(old.x,old.y,old.tile);
                    })) return;
                    const auto& ends = original.shapes.at(exterior->tile).ports;
                    farEnd = At(*exterior,ends[KeyOf(At(*exterior,ends[0])) == outside->first ? 1 : 0]);
                }
                std::shared_ptr<const std::vector<Contact::Edit>> shoreEdits;
                bool triedShore = false;
                for (const auto& art : arts) {
                    const auto& shape = art.shape;
                    const auto offer = [&](XY origin) {
                        if (distanceToOutline(origin) > 5 || !fitsTerrain(art,origin.first,origin.second)) return;
                        const Placement piece{origin.first,origin.second,shape.tile,datum,true};
                        if (back(shape) && !ShoreCanEndAtBack(shape,piece,shoreEnd)) return;
                        ShoreRules clearance;
                        AddCliffShoreClearance(clearance,shape,piece,datum);
                        if (!std::all_of(shoreShape.frames.begin(),shoreShape.frames.end(),[&](const Frame& frame) {
                            const XY at{shore.x+frame.x,shore.y+frame.y};
                            return ShoreSurfaceFits(clearance,at,frame.terrain)
                                && std::none_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& own) {
                                    return at == XY{piece.x+own.x,piece.y+own.y};
                                });
                        })) return;
                        if (!removed.empty()) {
                            if (!triedShore) {
                                shoreEdits = planShore(shore,removed);
                                triedShore = true;
                            }
                            if (!shoreEdits) return;
                        }
                        shoreSeats[origin].push_back({&art,shore,shoreEnd,nextShoreEnd,shoreEdits,exterior,farEnd});
                    };
                    if (back(shape)) {
                        for (const auto& frame : shape.frames) if (frame.z == 4)
                            offer({socket.x-frame.x,socket.y-frame.y});
                    } else if (shape.kind == Kind::WaterCliff && shape.slot >= 23) {
                        for (const auto& port : shape.ports)
                            if (port.domain == Domain::Shore && port.dir == socket.dir && port.side == socket.side)
                                offer({socket.x-port.x,socket.y-port.y});
                    }
                }
            };
            for (const auto& reference : riverShoreEnds) {
                const auto& shore = audit.pieces[reference.owner];
                const auto& ports = original.shapes.at(shore.tile).ports;
                const auto outer = At(shore,ports[reference.end^1]);
                offerShore(shore,reference.end,{});
                if (distanceToOutline({outer.x,outer.y}) > 5+2*shoreReach
                    || !existingShorePorts.count(KeyOf(Across(outer)))) continue;
                const auto offerSplice = [&](const std::vector<Placement>& removed) {
                    for (const auto& entry : shoreEntries.At(outer)) {
                        const auto& port = entry.art->ports[entry.port];
                        const Placement next{outer.x-port.x,outer.y-port.y,entry.art->tile,datum,true};
                        if (next.x == shore.x && next.y == shore.y
                            && SameCoastalGeometry(*entry.art,original.shapes.at(shore.tile))) continue;
                        offerShore(next,entry.port^1,removed);
                    }
                };
                offerSplice({shore});
                const auto next = shoreAtPort.find(KeyOf(Across(At(shore,ports[reference.end]))));
                if (next != shoreAtPort.end() && next->second != reference.owner)
                    offerSplice({shore,audit.pieces[next->second]});
            }
            // A candidate reach can describe much more river than the
            // massif centred on it. Score positions around the intended
            // shoulders and keep its remaining, longer reach available.
            const int count = static_cast<int>(sections.size());
            const int centerStation = contact->bendStation >= 0 ? contact->bendStation : contact->station;
            const auto center = std::lower_bound(sections.begin(),sections.end(),centerStation,
                [](const auto& section,int station) { return section.station < station; });
            const int middle = (std::min)(count-1,static_cast<int>(center-sections.begin()));
            const int target = (std::min)(count,(std::max)(contact->bankSpan,MinimumBankLength));
            const auto axis = [&](int index) {
                if (contact->bendStation >= 0) return sections[index].station;
                return contact->intoX ? sections[index].center.second : sections[index].center.first;
            };
            const int available = std::abs(axis(count-1)-axis(0))+1;
            const unsigned variation = CoordHash(contact->shore.first,contact->shore.second,seed^0xC7391u);
            const int cap = contact->maximumBankSpan ? (std::min)(available,contact->maximumBankSpan) : available;
            const int room = (std::max)(0,cap-target);
            // The downstream leg lies inward of the upstream bank on the
            // inside of a turn. Find its dry outlets near the bend first.
            // The outside bank has room to pick wider shoulders, and both
            // searches can use the full measured bank when its joints fit.
            const auto departure = sections.back().center;
            const auto turn = sections[middle].center;
            const int outward = sections.front().outward;
            const bool insideTurn = bend && (departure.first-turn.first)*SectionX[outward]
                +(departure.second-turn.second)*SectionY[outward] > 0;
            const bool longReach = contact->bankSpan >= LongBankLength;
            const int share = insideTurn ? 0 : longReach ? 75+static_cast<int>(variation%26) : static_cast<int>(variation%5)*10;
            const int preferredSpan = target + room*share/100;
            int begin = middle, end = middle;
            while (std::abs(axis(end)-axis(begin))+1 < preferredSpan && (begin > 0 || end+1 < count)) {
                if (begin > 0 && (end+1 == count || std::abs(axis(begin)-axis(middle)) <= std::abs(axis(end)-axis(middle))))
                    --begin;
                else
                    ++end;
            }
            using DryRimEntry = std::pair<const Art*,int>;
            std::array<std::vector<DryRimEntry>,8> dryRimEntries;
            for (const auto& art : arts) {
                if (art.shape.kind != Kind::Cliff || art.shape.ports.size() != 2) continue;
                for (int entry : {0,1}) {
                    const auto& port = art.shape.ports[entry];
                    dryRimEntries[2*port.dir+port.side-1].emplace_back(&art,entry);
                }
            }
            const auto landingFootprint = [&](const Art& art, const Placement& piece, int dry, const ShoreSeat& seat)
                -> std::optional<std::vector<XY>> {
                const auto port = At(piece,art.shape.ports[dry]);
                const auto mate = Across(port);
                const auto& shore = seat.shore;
                const auto& shoreShape = original.shapes.at(shore.tile);
                const auto& shoreFrames = shoreShape.frames;
                const bool ownsShore = HasNativeShorePort(art.shape);
                std::map<XY,Cell> projectedShore;
                if (bend && seat.shoreEdits) for (const auto& edit : *seat.shoreEdits)
                    projectedShore.emplace(edit.at,edit.result);
                std::set<XY> dryShore;
                for (const auto& frame : shoreFrames) if (ownsShore && frame.terrain == 14)
                    dryShore.emplace(shore.x+frame.x,shore.y+frame.y);
                const auto overlaps = [](const Shape& shape, const Placement& placed, XY at) {
                    return std::any_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& f) {
                        return at == XY{placed.x+f.x,placed.y+f.y};
                    });
                };
                const auto clearsMouth = [&](const Shape& shape, const Placement& placed) {
                    return std::none_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& frame) {
                        const XY at{placed.x+frame.x,placed.y+frame.y};
                        return overlaps(art.shape,piece,at) || (ownsShore && overlaps(shoreShape,shore,at));
                    });
                };
                std::optional<std::vector<XY>> reserved;
                for (const auto [neighbor,entry] : dryRimEntries[2*mate.dir+mate.side-1]) {
                    const auto& beside = neighbor->shape;
                    const auto& edge = beside.ports[entry];
                    if (!CompatibleCliffPorts(art.shape,port,beside,edge)) continue;
                    const int x = mate.x-edge.x, y = mate.y-edge.y;
                    // Qualify the dry end together with the shore mate.
                    // A correct port alone cannot be reached if its apron
                    // consumes the dry frame the transition must retain.
                    const Placement landing{x,y,beside.tile,datum,true};
                    if (!fitsTerrain(*neighbor,x,y) || !CliffApronClearsShore(beside,landing,dryShore)
                        || (bend && !onDryReturn(beside,landing,&projectedShore))
                        || !clearsMouth(beside,landing)) continue;
                    // An initial mate on the fringe can face the open
                    // channel or its retained shore again at the other
                    // end. Reserve only landings that can continue as
                    // ordinary dry wall after that mate's actual frames.
                    const auto exit = At(landing,beside.ports[entry^1]);
                    const auto onward = Across(exit);
                    const auto& continuations = dryRimEntries[2*onward.dir+onward.side-1];
                    if (std::none_of(continuations.begin(),continuations.end(),[&](const DryRimEntry& continuation) {
                        const auto [candidate, incoming] = continuation;
                        const auto& next = candidate->shape;
                        const auto& inlet = next.ports[incoming];
                        if (!CompatibleCliffPorts(beside,exit,next,inlet)) return false;
                        const Placement place{onward.x-inlet.x,onward.y-inlet.y,next.tile,datum,true};
                        return fitsTerrain(*candidate,place.x,place.y) && clearsMouth(next,place)
                            && CliffApronClearsShore(next,place,dryShore)
                            && onDryReturn(next,place,&projectedShore)
                            && std::none_of(next.frames.begin(),next.frames.end(),[&](const Frame& frame) {
                                return overlaps(beside,landing,{place.x+frame.x,place.y+frame.y});
                            });
                    })) continue;
                    if (!bend) return std::vector<XY>{};
                    std::vector<XY> cells;
                    for (const auto& frame : beside.frames) cells.emplace_back(x+frame.x,y+frame.y);
                    std::sort(cells.begin(),cells.end());
                    if (!reserved) reserved = std::move(cells);
                    else {
                        std::vector<XY> both;
                        std::set_intersection(cells.begin(),cells.end(),reserved->begin(),reserved->end(),std::back_inserter(both));
                        reserved = std::move(both);
                    }
                }
                if (reserved && ownsShore) {
                    for (const auto& frame : shoreFrames) reserved->emplace_back(shore.x+frame.x,shore.y+frame.y);
                    std::sort(reserved->begin(),reserved->end());
                }
                return reserved;
            };
            for (int side : {0,1}) {
                const int preferred = side ? end : begin;
                const int slide = (std::max)((std::min)(8,target/4),(end-begin-target+1)/2);
                const int limit = side ? end-slide : begin+slide;
                for (int index = side ? limit : 0; index <= (side ? count-1 : limit); ++index) {
                    const auto& section = sections[index];
                    const auto edgeAt = StationPoint(section,section.toBank);
                    const auto a = sections[index > 3 ? index-3 : 0].center;
                    const auto b = sections[(std::min)(count-1,index+3)].center;
                    const int tx = (b.first-a.first)*(side ? -1 : 1);
                    const int ty = (b.second-a.second)*(side ? -1 : 1);
                    if (!tx && !ty) continue;
                    for (int dy = -4; dy <= 4; ++dy) for (int dx = -4; dx <= 4; ++dx) {
                        const int x = edgeAt.first+dx, y = edgeAt.second+dy;
                        const auto choicesAt = shoreSeats.find({x,y});
                        if (choicesAt == shoreSeats.end()) continue;
                        for (const auto& seat : choicesAt->second) {
                            const auto& art = *seat.transition;
                            const auto& shape = art.shape;
                            const Placement piece{x,y,shape.tile,datum,true};
                            for (int wet = 0; wet < 2; ++wet) {
                                const auto water = At(piece,shape.ports[wet]);
                                const auto land = At(piece,shape.ports[wet^1]);
                                if (headingSide(water) == headingSide(land)
                                    || CliffMaterial(shape,water) == 1 || CliffMaterial(shape,land) == 2
                                    || DX[water.dir]*tx+DY[water.dir]*ty <= 0) continue;
                                if (distanceToOutline({water.x,water.y}) > 5 || distanceToOutline({land.x,land.y}) > 5)
                                    continue;
                                const XY towardLand{land.x+DX[land.dir],land.y+DY[land.dir]};
                                const int outletSurface = surfaceAt(towardLand);
                                if (!outletSurface || outletSurface == 2) continue;
                                // Prefer meaningful frontage and qualify the
                                // dry arm and its onward native connection.
                                const int inland = DX[land.dir]*SectionX[section.outward]+DY[land.dir]*SectionY[section.outward];
                                const int shoreInward = (seat.nextShoreEnd.x-seat.shoreEnd.x)*tx
                                    +(seat.nextShoreEnd.y-seat.shoreEnd.y)*ty;
                                if (bend && (seat.exteriorEnd.x-seat.shoreEnd.x)*tx
                                    +(seat.exteriorEnd.y-seat.shoreEnd.y)*ty >= 0) continue;
                                // A C cliff closes the shore against the back
                                // of a high frame. Give the shore room to
                                // cross the back, as in the authored join,
                                // instead of seating the frame on the old
                                // waterline with both contours parallel.
                                int backSeatCost = 0;
                                if (bend && back(shape)) {
                                    const auto crest = Across(seat.shoreEnd);
                                    const int nx = SectionX[section.outward], ny = SectionY[section.outward];
                                    const int scale = nx*nx+ny*ny;
                                    const int depth = (crest.x-edgeAt.first)*nx+(crest.y-edgeAt.second)*ny;
                                    const int offset = std::abs(depth-std::clamp(depth,scale,2*scale));
                                    const bool crossesBack = std::any_of(shape.ports.begin(),shape.ports.end(),[&](const Port& p) {
                                        return p.side == 2 && p.dir%2 != seat.shoreEnd.dir%2
                                            && (p.dir%2 ? y+p.y == crest.y : x+p.x == crest.x);
                                    });
                                    // An inset crest at a turn can still
                                    // send its dry arm back toward the
                                    // channel and cut off the return.
                                    const int outletDepth = (towardLand.first-edgeAt.first)*nx+(towardLand.second-edgeAt.second)*ny;
                                    const int outletPinch = (std::max)(0,scale-outletDepth);
                                    backSeatCost = (160*offset+240*outletPinch)/scale+(crossesBack ? 0 : 280)
                                        + (outletSurface == 1 ? 0 : 180) + 120*(std::max)(0,-inland);
                                }
                                const int score = 240*std::abs(index-preferred)+10*(std::abs(dx)+std::abs(dy))
                                    + 14*portMismatch(art,x,y) + (back(shape) == (contact->intoX+contact->intoY < 0) ? 0 : 60)
                                    + 40*(1-inland) + 120*(std::max)(0,shoreInward)/(std::abs(tx)+std::abs(ty))
                                    + backSeatCost + (seat.shoreEdits ? 16*static_cast<int>(seat.shoreEdits->size()) : 0);
                                auto& choices = terminals[side];
                                const auto key = std::make_tuple(x,y,shape.tile,side ? wet : wet^1);
                                const auto known = choices.find(key);
                                if (known != choices.end() && known->second.score <= score) continue;
                                if (auto reserved = landingFootprint(art,piece,wet^1,seat))
                                    choices.insert_or_assign(key,RiverTerminal{score,seat.shore,seat.shoreEnd,seat.shoreEdits,
                                        std::move(*reserved),seat.exteriorShore});
                            }
                        }
                    }
                }
            }
            return terminals;
        };
        const auto terminalKey = [&](const CoastalArc& arc) {
            const auto& piece = arc.piece.p;
            return std::make_tuple(piece.x,piece.y,arts[arc.piece.art].shape.tile,arc.piece.in);
        };
        const auto reserveRiverJunctions = [&](const CoastalArc& first,const CoastalArc& last,
            const std::vector<XY>& wetFrames,const RiverTerminals& terminals) {
            const auto junction = [&](const CoastalArc& arc, int side) {
                auto piece = arc.piece.p;
                piece.tile = arts[arc.piece.art].shape.tile;
                piece.complete = true;
                const auto& match = terminals[side].at(terminalKey(arc));
                return Contact::RiverJunction{piece,side ? arc.piece.in : arc.piece.in^1,match.shore,match.shoreEnd,
                    match.shoreEdits ? *match.shoreEdits : std::vector<Contact::Edit>{},HasNativeShorePort(arts[arc.piece.art].shape)};
            };
            contact->riverJunctions = {junction(first,0),junction(last,1)};
            // Fit one ordinary massif field after both native ends have
            // been chosen. Work in the axis between their dry ports so a
            // long wall need not fit inside the old seed's inland radius.
            const auto dryPort = [&](const Contact::RiverJunction& end) {
                return At(end.piece,original.shapes.at(end.piece.tile).ports[end.wetPort^1]);
            };
            const auto a = dryPort(contact->riverJunctions[0]);
            const auto b = dryPort(contact->riverJunctions[1]);
            const double span = (std::max)(1.,std::hypot(b.x-a.x,b.y-a.y));
            const double tx = (b.x-a.x)/span, ty = (b.y-a.y)/span;
            const int inlandSign = ty*contact->intoX-tx*contact->intoY >= 0. ? 1 : -1;
            const double nx = -ty*inlandSign, ny = tx*inlandSign;
            const double cx = .5*(a.x+b.x), cy = .5*(a.y+b.y);
            const auto across = [&](XY at) { return (at.first-cx)*nx+(at.second-cy)*ny; };
            double waterward = 0., inward = 0.;
            for (const auto at : wetFrames) {
                const double depth = across(at);
                waterward = (std::min)(waterward,depth);
                inward = (std::max)(inward,depth);
            }
            const int footprintScale = contact->plateauAreaLimit;
            const double availableDepth = footprintScale ? 1.4*footprintScale/(span+8.) : span*.28+14.;
            const double inlandRoom = std::clamp(availableDepth,14.,(std::max)(22.,.6*span));
            const double width = (std::max)(12.,span*.5+std::clamp(span*.12,5.,14.));
            const double low = waterward-6., high = inward+inlandRoom;
            const double middle = .5*(low+high), depth = .5*(high-low);
            // Use the ordinary massif's continuous mass, erosion and
            // ridge field throughout the growth window. Its warped space
            // retains broad shoulders even above the usual noise cutoff.
            const double bearing = ((seed>>12)%6283)*.001;
            const MapGenLandformOutline::OutlineField noise(1.22,1.22,bearing,(seed>>6)%8,seed);
            const MapGenLandformOutline::LandformWarp warp((std::min)(width,depth),
                2.*(std::max)(width,depth),seed,config_.CliffWaveProfile());
            const auto score = [&](XY at) {
                const double along = (at.first-cx)*tx+(at.second-cy)*ty;
                const auto [u,v] = warp.At(along,across(at)-middle);
                return noise.Score(u/width,v/depth,0.);
            };

            // Dry ground is partitioned by the measured banks, including
            // where the land connects around a river end. The flood cannot
            // step onto water, a waterfall apron or another fixed feature.
            const int cropWidth = fitBounds.right-fitBounds.left+1;
            const int cropHeight = fitBounds.bottom-fitBounds.top+1;
            const auto cropIndex = [&](XY at) {
                return at.first-fitBounds.left+cropWidth*(at.second-fitBounds.top);
            };
            std::vector<int8_t> bankLabels(static_cast<size_t>(cropWidth)*cropHeight,-1);
            const auto dry = [&](XY at) {
                if (!fitBounds.Contains(at) || retainedRiverBed.count(at)
                    || IsReservedWaterfallApron(at.first,at.second)) return false;
                const int surface = Surface(original,at,datum);
                return surface == 1 || (surface == 3 && !WetAt(original,at,datum));
            };
            std::vector<XY> visits;
            const auto offer = [&](XY at, int bank) {
                if (!fitBounds.Contains(at)) return;
                auto& label = bankLabels[cropIndex(at)];
                if (label >= 0 || !dry(at)) return;
                label = static_cast<int8_t>(bank);
                visits.push_back(at);
            };
            for (const auto& section : contact->riverSections) for (int bank : {0,1}) {
                const int sign = bank ? -1 : 1;
                const int edge = bank ? section.toOpposite : section.toBank;
                for (int inset=0; inset<=4; ++inset) {
                    const auto at = StationPoint(section,sign*(edge+inset));
                    if (!dry(at)) continue;
                    offer(at,bank);
                    break;
                }
            }
            for (size_t i=0; i<visits.size(); ++i) {
                const auto at = visits[i];
                const int bank = bankLabels[cropIndex(at)];
                for (int d=0; d<4; ++d) offer({at.first+DX[d],at.second+DY[d]},bank);
            }

            const auto highSide = [&](const Port& port) {
                const int sign = port.side == 1 ? -1 : 1;
                return XY{port.x+(port.dir%2 ? 0 : sign),port.y+(port.dir%2 ? sign : 0)};
            };
            std::vector<XY> anchors{highSide(a),highSide(b)};
            for (const auto& [p,entry] : contact->waterwardArc)
                for (const auto& frame : original.shapes.at(p.tile).frames)
                    if (frame.z > 0) anchors.emplace_back(p.x+frame.x,p.y+frame.y);

            // The authored high frames fix the landward edge of the wet
            // arc. Keep just their immediate dry support, including the
            // two dry cliff sockets. The noise field supplies the interior.
            std::set<XY> support;
            for (const auto& [x,y] : anchors) for (int dy=-2; dy<=2; ++dy) for (int dx=-2; dx<=2; ++dx) {
                const XY at{x+dx,y+dy};
                if (std::abs(dx)+std::abs(dy)<=2 && fitBounds.Contains(at)
                    && bankLabels[cropIndex(at)] == 0) support.insert(at);
            }
            const auto distance = [](XY a,XY b) {
                return std::abs(a.first-b.first)+std::abs(a.second-b.second);
            };
            // Stamp the two junctions and their shore later without erasing
            // any cell of the high plane selected here.
            std::set<XY> junctionFrames;
            for (const auto& end : contact->riverJunctions) {
                for (const auto& piece : {end.piece,end.retainedShore})
                    for (const auto& f : original.shapes.at(piece.tile).frames)
                        junctionFrames.emplace(piece.x+f.x,piece.y+f.y);
                for (const auto& edit : end.shoreEdits) junctionFrames.insert(edit.at);
            }

            // Grow overlapping 2-by-2 squares. Neighbouring squares
            // share an entire two-cell edge, so the raised plane is one
            // component and cannot contain a one-cell neck or spur.
            constexpr int Outside = INT_MAX;
            constexpr int NoiseResolution = 1024;
            std::vector<int> cells(bankLabels.size(),Outside), levels(bankLabels.size(),Outside);
            std::vector<int> thresholds(bankLabels.size(),Outside);
            std::vector<XY> exitGround;
            for (const auto at : visits) {
                const int i = cropIndex(at);
                if (bankLabels[i] != 0 || junctionFrames.count(at)) continue;
                cells[i] = support.count(at) ? 0 : static_cast<int>(std::clamp(score(at),0.,32.)*NoiseResolution);
            }
            const auto distanceToSquare = [&](XY at,XY tip) {
                const XY nearest{std::clamp(tip.first,at.first,at.first+1),
                    std::clamp(tip.second,at.second,at.second+1)};
                return distance(nearest,tip);
            };
            for (const auto at : visits) {
                if (!fitBounds.Contains({at.first+1,at.second+1})) continue;
                const int i = cropIndex(at);
                levels[i] = (std::max)({cells[i],cells[i+1],cells[i+cropWidth],cells[i+cropWidth+1]});
                if (levels[i] != Outside && distanceToSquare(at,anchors[1]) <= 5) exitGround.push_back(at);
            }
            std::vector<uint8_t> canReachExit(bankLabels.size());
            for (const auto at : exitGround) canReachExit[cropIndex(at)] = 1;
            int root = -1, rootDistance = 6;
            for (size_t cursor=0; cursor<exitGround.size(); ++cursor) {
                const auto at = exitGround[cursor];
                const int reach = distanceToSquare(at,anchors[0]);
                if (reach < rootDistance) {
                    root = cropIndex(at);
                    rootDistance = reach;
                }
                for (int d=0; d<4; ++d) {
                    const XY next{at.first+DX[d],at.second+DY[d]};
                    if (!fitBounds.Contains(next)) continue;
                    const int i = cropIndex(next);
                    if (levels[i] == Outside || canReachExit[i]) continue;
                    canReachExit[i] = 1;
                    exitGround.push_back(next);
                }
            }
            if (root < 0) return false;
            MapGenPaths::DistanceQueue growth;
            thresholds[root] = levels[root];
            growth.Push(levels[root],root);
            int cutoff = NoiseResolution;
            bool reached = false;
            desired.clear();
            while (!growth.empty()) {
                const auto [threshold,index] = growth.Pop();
                if (threshold != thresholds[index]) continue;
                if (reached && threshold > cutoff) break;
                const XY at{fitBounds.left+static_cast<int>(index)%cropWidth,
                    fitBounds.top+static_cast<int>(index)/cropWidth};
                desired.insert(at);
                desired.emplace(at.first+1,at.second);
                desired.emplace(at.first,at.second+1);
                desired.emplace(at.first+1,at.second+1);
                if (!reached && distanceToSquare(at,anchors[1])<=5) {
                    cutoff = (std::max)(cutoff,threshold);
                    reached = true;
                }
                for (int d=0; d<4; ++d) {
                    const XY next{at.first+DX[d],at.second+DY[d]};
                    if (!fitBounds.Contains(next)) continue;
                    const int i = cropIndex(next);
                    const int cost = (std::max)(threshold,levels[i]);
                    if (cost >= thresholds[i]) continue;
                    thresholds[i] = cost;
                    growth.Push(cost,i);
                }
            }
            if (fitId) std::printf("RIVER-NOISE id=%d connected=%d highland=%zu cutoff=%d\n",
                fitId,reached,desired.size(),cutoff);
            if (!reached || desired.size()<35) return false;
            const auto oldCore = contact->core;
            contact->dryCore.clear();
            int nearest = INT_MAX;
            for (const auto at : desired) {
                if (Surface(original,at,datum) != 1) continue;
                contact->dryCore.push_back(at);
                int neighbours = 0;
                for (int d=0; d<4; ++d) neighbours += desired.count({at.first+DX[d],at.second+DY[d]}) != 0;
                if (neighbours != 4) continue;
                const int dist = std::abs(at.first-oldCore.first)+std::abs(at.second-oldCore.second);
                if (dist >= nearest) continue;
                nearest = dist;
                contact->core = at;
            }
            if (nearest == INT_MAX) return false;
            contact->outline.assign(desired.begin(),desired.end());
            // Preserve the noise outline as the buildable height field.
            // Only the two fixed TMP footprints carry native art here.
            std::map<XY,Cell> projected;
            for (const auto at : desired) {
                auto cell = original.cells.at(at);
                cell.tile = clearTileIndex_;
                cell.level = datum+4;
                cell.sub = cell.ramp = 0;
                cell.sand = false;
                projected.emplace(at,cell);
            }
            // Keep the local dry collar available after road and ramp
            // planning. The reachability survey reserves space, not art.
            for (const auto at : wetFrames) projected.try_emplace(at,original.cells.at(at));
            for (const auto& junction : contact->riverJunctions) {
                const auto& p = junction.piece;
                const auto& shore = junction.retainedShore;
                for (const auto& f : original.shapes.at(shore.tile).frames) {
                    const XY at{shore.x+f.x,shore.y+f.y};
                    projected.insert_or_assign(at,original.cells.at(at));
                }
                for (const auto& edit : junction.shoreEdits) projected.insert_or_assign(edit.at,edit.result);
                for (const auto& f : original.shapes.at(p.tile).frames) {
                    const XY at{p.x+f.x,p.y+f.y};
                    auto cell = original.cells.at(at);
                    cell.tile=p.tile;
                    cell.sub=f.sub;
                    cell.level=datum+f.z;
                    cell.ramp=f.ramp;
                    cell.sand=false;
                    projected.insert_or_assign(at,cell);
                }
            }
            for (const auto& [at,cell] : projected) contact->edits.push_back({at,original.cells.at(at),cell});
            if (fitId) {
                const auto& a = contact->riverJunctions.front().piece;
                const auto& b = contact->riverJunctions.back().piece;
                std::printf("RIVER-JUNCTIONS river=%d bank=%d first=%d,%d,%d last=%d,%d,%d\n",
                    contact->river,contact->bank,a.x,a.y,a.tile,b.x,b.y,b.tile);
                for (const auto& junction : contact->riverJunctions) {
                    const auto& shore = junction.retainedShore;
                    const auto& end = junction.shoreEnd;
                    std::printf("RIVER-SHORE-END cliff=%d,%d,%d shore=%d,%d,%d port=%d,%d,%d,%d,%d edits=%zu\n",
                        junction.piece.x,junction.piece.y,junction.piece.tile,shore.x,shore.y,shore.tile,
                        end.x,end.y,end.dir,end.side,end.datum,junction.shoreEdits.size());
                }
            }
            return true;
        };
        std::set<XY> toeReservation;
        ShoreCliffConflict shoreRoom;
        std::vector<XY> rejectedShorePorts;
        int blockedShoreDrafts = 0;
        int blockedWetJoints = 0;
        int unreachableShoreDrafts = 0;
        int insufficientBankSpan = 0;
        struct RampSite { Placement anchor; const Shape* kit; };
        std::unordered_map<size_t,std::vector<RampSite>> headlandRampSites;
        const auto rampSites = [&](const Piece& wall, int site) -> const std::vector<RampSite>& {
            auto [entry,firstVisit] = headlandRampSites.try_emplace(wall.art*surfaces.size()+site);
            auto& known = entry->second;
            if (!firstVisit) return known;
            // Even after the new shore is fitted, a ramp kit must use land
            // or old shore in the original datum. Nearby returns reuse
            // the same survey of possible kit positions for this wall.
            for (const auto& port : arts[wall.art].shape.ports) for (const auto* kit : headlandRamps) {
                for (const auto& input : kit->shape.ports) {
                    if (port.dir != input.dir || port.side != input.side) continue;
                    const int ax = wall.p.x+port.x-input.x, ay = wall.p.y+port.y-input.y;
                    const bool dry = std::all_of(kit->shape.frames.begin(),kit->shape.frames.end(),[&](const Frame& frame) {
                        const XY at{ax+frame.x,ay+frame.y};
                        const int index = indexAt(at);
                        const int surface = index >= 0 ? surfaces[index] : Surface(original,at,datum);
                        return surface == 1 || surface == 3;
                    });
                    if (dry) known.push_back({{ax,ay,kit->shape.tile,datum,true},&kit->shape});
                }
            }
            return known;
        };
        const auto couldAddHeadlandRamp = [&] {
            std::vector<Key> draftEnds;
            draftEnds.reserve(2*path.size());
            for (const auto& wall : path) for (const auto& port : arts[wall.art].shape.ports)
                if (port.domain == Domain::Cliff) draftEnds.push_back(KeyOf(At(wall.p,port)));
            std::sort(draftEnds.begin(),draftEnds.end());
            // The shore fit can change cliff material on an identical footprint.
            // It cannot create an absent cliff port. Reject impossible kits
            // before stamping, then let the real ramp fit prove legal mates.
            for (const auto& wall : path) {
                if (arts[wall.art].shape.kind != Kind::Cliff) continue;
                const int site = indexAt({wall.p.x,wall.p.y});
                if (site < 0) return true;
                for (const auto& fit : rampSites(wall,site)) if (std::all_of(fit.kit->ports.begin(),fit.kit->ports.end(),
                    [&](const Port& port) {
                        const auto end = At(fit.anchor,port);
                        const auto peer = Across(end);
                        const auto key = KeyOf(peer);
                        return std::binary_search(draftEnds.begin(),draftEnds.end(),key)
                            || headlandExistingEnds.count(key) || !original.cells.count({end.x,end.y})
                            || !original.cells.count({peer.x,peer.y});
                    })) return true;
            }
            return false;
        };
        const auto rememberShorePorts = [&](const Audit& proof) {
            if (intoLake) for (const auto& issue : proof.issues)
                if (issue.hard && issue.code == "shore_port") rejectedShorePorts.emplace_back(issue.x, issue.y);
        };
        std::map<int, int> unclosedBackshores;
        std::set<XY> retainedShoreCells;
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
            if (!ramps && !headlandRamps.empty() && !couldAddHeadlandRamp()) { ++noRamp; return false; }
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
                    if (fitId && fixedRiverJunctions && !badFloor) std::printf("RIVER-FLOOR id=%d crossing=%zu,%zu\n",fitId,i,j);
                    ++badFloor;++crossed;return false;
                }
            }
            std::set<XY> floor;
            if (fixedRiverJunctions && bend) for (const auto& junction : contact->riverJunctions) {
                const auto& shore = junction.retainedShore;
                const auto& ends = original.shapes.at(shore.tile).ports;
                const auto outer = At(shore,ends[KeyOf(At(shore,ends[0])) == KeyOf(junction.shoreEnd) ? 1 : 0]);
                // The continuation of this shore belongs below the cliff.
                // Reject a ring that surrounds that outside attachment.
                if (Inside(polygon,outer.x+.5*DX[outer.dir],outer.y+.5*DY[outer.dir])) return false;
            }
            std::set<XY> riverBackFill;
            if (fixedRiverJunctions) {
                // A wet cliff can pass outside the previous beach. While
                // the contour is still a draft, the beach and its immediate
                // wet fringe behind the cliff belong to the new high side.
                // Only the supported apron can change. The channel is
                // checked after this draft fills its native back planes.
                std::vector<XY> apron;
                const auto claim = [&](XY at) {
                    if (surfaceAt(at) != 2 || frames.count(at) || retainedRiverBed.count(at)
                        || !shoreFringe.count(at) || IsReservedWaterfallApron(at.first,at.second)
                        || riverBackFill.count(at) || !Inside(polygon,at.first,at.second)) return;
                    riverBackFill.insert(at);
                    apron.push_back(at);
                };
                for (const auto& [piece,entry] : contact->waterwardArc) {
                    const auto& shape = original.shapes.at(piece.tile);
                    for (const auto& frame : shape.frames) if (frame.z > 0)
                    for (int d = 0; d < 4; ++d) claim({piece.x+frame.x+DX[d],piece.y+frame.y+DY[d]});
                }
                // A concave original bank can leave several open-water
                // cells between its old beach and the new native crest.
                // Follow that pocket only within the closed high side.
                for (size_t i = 0; i < apron.size(); ++i) {
                    const auto at = apron[i];
                    for (int d = 0; d < 4; ++d) claim({at.first+DX[d],at.second+DY[d]});
                }
            }
            int overlap = 0, openWaterRaised = 0, adjustedRiverApron = 0, firstWet = INT_MAX, lastWet = INT_MIN;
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
                const bool followsHeightPlan = canRaise({x,y},mask);
                if(!followsHeightPlan && !riverBackFill.count({x,y})){
                    if (bend && !badFloor) DiagLog("PLATEAU-BEND-FLOOR blocked=%d,%d surface=%d",x,y,mask);
                    if (fitId && fixedRiverJunctions && !badFloor)
                        std::printf("RIVER-FLOOR id=%d blocked=%d,%d surface=%d\n",fitId,x,y,mask);
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
                    if (captureRiver && !badFloor) {
                        auto draft = original;
                        for (const auto& wall : path) PreviewCoastalImage(draft,arts[wall.art].shape,wall.p);
                        saveRiverCandidate(draft,L"floor-rejected");
                    }
#endif
                    ++badFloor;++blockedFloor;return false;
                }
                adjustedRiverApron += !followsHeightPlan;
                if (intoLake && mask == 2) {
                    ++openWaterRaised;
                    const int depth = x * contact->intoX + y * contact->intoY;
                    firstWet = (std::min)(firstWet, depth);
                    lastWet = (std::max)(lastWet, depth);
                }
                floor.emplace(x,y);overlap+=desired.count({x,y})!=0;
            }
            if (fitId && adjustedRiverApron)
                std::printf("RIVER-FLOOR-APRON id=%d cells=%d\n",fitId,adjustedRiverApron);
            if (contact) {
                int dryRetained = 0;
                for (const auto& xy : contact->dryCore) dryRetained += floor.count(xy) != 0;
                // The two fixed outlets identify this highland. Native
                // wall fitting can move its crest within the retained
                // plane, so check for an actual two-wide patch of that
                // plane before choosing the final crest at publication.
                const bool keepsCore = floor.count(contact->core) || (fixedRiverJunctions
                    && dryRetained >= 32 && std::any_of(floor.begin(),floor.end(),[&](XY at) {
                        for (int dy=0; dy<=1; ++dy) for (int dx=0; dx<=1; ++dx) {
                            const XY square{at.first+dx,at.second+dy};
                            if (!floor.count(square) || !desired.count(square)) return false;
                        }
                        return true;
                    }));
                if (!keepsCore || dryRetained < 16
                    || (intoLake && (openWaterRaised < 2 || lastWet - firstWet + 1 < contact->minimumLakeDepth))) {
                    if (bend && !badFloor) DiagLog("PLATEAU-BEND-FLOOR core=%d retained=%d",floor.count(contact->core) != 0,dryRetained);
                    if (fitId && fixedRiverJunctions && !badFloor)
                        std::printf("RIVER-FLOOR id=%d core=%d retained=%d area=%zu\n",fitId,keepsCore,dryRetained,floor.size());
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
            // The dry-massif size estimates noise depth for a river bank.
            // A bank with two fixed sockets can enclose a larger buildable
            // floor. Count it toward total cliff coverage after it is placed.
            if (contact && contact->plateauAreaLimit && (floor.size() < PlateauArea::Minimum
                || (!fixedRiverJunctions && floor.size() > static_cast<size_t>(contact->plateauAreaLimit)))) {
                if (fitId && fixedRiverJunctions && !badFloor)
                    std::printf("RIVER-FLOOR id=%d area=%zu minimum=%d maximum=%d\n",
                        fitId,floor.size(),PlateauArea::Minimum,contact->plateauAreaLimit);
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
                if (captureRiver && !badFloor) {
                    auto rejectedFloor = original;
                    for (const auto at : floor) {
                        auto& cell = rejectedFloor.cells.at(at);
                        cell.tile = clearTileIndex_;
                        cell.sub = cell.ramp = 0;
                        cell.level = datum+4;
                    }
                    for (const auto& wall : placed) for (const auto& frame : original.shapes.at(wall.tile).frames) {
                        auto& cell = rejectedFloor.cells.at({wall.x+frame.x,wall.y+frame.y});
                        cell.tile = wall.tile;
                        cell.sub = frame.sub;
                        cell.ramp = frame.ramp;
                        cell.level = wall.datum+frame.z;
                    }
                    saveRiverCandidate(rejectedFloor,L"footprint-rejected");
                }
#endif
                ++badFloor;
                return false;
            }
            if ((!plannedBridgeApproach.empty() && !std::includes(floor.begin(), floor.end(), plannedBridgeApproach.begin(), plannedBridgeApproach.end()))
                || (bridgeAnchor && (!floor.count(contourCore) || !std::includes(floor.begin(), floor.end(),
                    bridgeApproach.begin(), bridgeApproach.end())))
                || floor.size()<static_cast<size_t>(islandTarget?islandMinimumLand:config_.connectivity?48:24)
                || overlap*5<static_cast<int>(desired.size())){
                if (fitId && fixedRiverJunctions && !badFloor)
                    std::printf("RIVER-FLOOR id=%d area=%zu retained=%d outline=%zu\n",fitId,floor.size(),overlap,desired.size());
                ++badFloor;
                ++smallFloor;
                return false;
            }
            std::set<XY> changed = frames;
            changed.insert(floor.begin(), floor.end());
            if (islandTarget || intoLake || localShoreJoints) {
                // Qualify the transition against the whole ring before
                // stamping anything. Keep pre-existing and shared cliff
                // ends eligible, but do not solve a shoreline whose first
                // native piece has nowhere to go.
                std::set<Key> newEnds;
                ShoreRules rules;
                for (const auto& piece : placed) {
                    const auto& shape = original.shapes.at(piece.tile);
                    for (const auto& port : shape.ports)
                        if (port.domain == Domain::Shore) newEnds.insert(KeyOf(At(piece,port)));
                    AddCliffShoreClearance(rules,shape,piece,datum);
                }
                for (const auto& piece : placed) {
                    const auto& shape = original.shapes.at(piece.tile);
                    for (const auto& port : shape.ports) {
                        if (port.domain != Domain::Shore) continue;
                        const auto end = At(piece, port);
                        const auto mate = Across(end);
                        const auto cell = original.cells.find({mate.x, mate.y});
                        if (cell == original.cells.end() || existingShorePorts.count(KeyOf(mate))
                            || newEnds.count(KeyOf(mate)) || cell->second.level == mate.datum + 4
                            || fitsShoreMate(shape, piece.x, piece.y, end, &changed, &rules)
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
            std::set<int> removed;
            for (const auto at : changed) {
                const auto owner = shoreOwners.find(at);
                if (owner == shoreOwners.end()) continue;
                const auto prior = unclosedBackshores.find(owner->second);
                // Two complete contours cut this old beach and could not
                // close behind it. Leave that owner in this proposal's
                // shore, and look for an attachment on a different stretch.
                // Other sites and widths still run their own native fit.
                if (prior != unclosedBackshores.end() && prior->second >= 2) return false;
                removed.insert(owner->second);
            }
            auto stamped = original;
            for (const int id : removed) {
                const auto& p=audit.pieces[id];const auto& s=original.shapes.at(p.tile);
                if (!p.complete) return false;
                for(const auto& f:s.frames) {
                    const XY xy{p.x+f.x,p.y+f.y};auto c=stamped.cells.find(xy);if(c==stamped.cells.end())continue;
                    if(c->second.locked)return false;
                    // An adjacent retained shore can expose the water side
                    // of this subcell once its old image is removed. Choose
                    // the fill from the retained socket before writing the
                    // new ring. The ring still owns its exact TMP frames.
                    const auto shoreWater = fixedRiverShoreWaterSides.find(xy);
                    const bool facesWater = shoreWater != fixedRiverShoreWaterSides.end()
                        && shoreWater->second == c->second.level;
                    const bool dry=s.kind==Kind::Shore && f.terrain==14 && !facesWater;
                    c->second.tile=dry?greenTileIndex_:WaterFillTile();
                    c->second.sub=c->second.ramp=0;c->second.sand=dry;
                }
            }
            for (const auto xy : floor) {
                auto& c = stamped.cells.at(xy);
                // Same morphable fill as an ordinary plateau, including
                // where the raised land replaces a wet or sandy frame.
                c.tile = contact ? clearTileIndex_ : 0;
                c.sub = c.ramp = 0;
                c.level = datum + 4;
                c.sand = false;
            }
            // Stage the intended levels on temporary plain cells, then let
            // the shared native placement gate own every actual TMP frame.
            for(const auto& p:placed)for(const auto& f:stamped.shapes.at(p.tile).frames) {
                auto& c=stamped.cells.at({p.x+f.x,p.y+f.y});c.tile=0;c.sub=c.ramp=0;c.level=datum+f.z;c.sand=false;
            }
            for (auto& p : placed) {
                if (fixedRiverJunctions && std::any_of(contact->riverJunctions.begin(),contact->riverJunctions.end(),
                    [&](const auto& junction) {
                        const auto& fixed = junction.piece;
                        return std::tie(fixed.x,fixed.y,fixed.tile) == std::tie(p.x,p.y,p.tile);
                    })) continue;
                p.tile=VisualVariant(stamped,p.tile,p.x,p.y,seed);
            }
            if (!StageAdditionalImages(stamped,placed)) return false;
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
            if (contact && ClearUnsupportedWaterGround(stamped,&beforeJoin)) beforeJoin = Check(stamped);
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
#if RMG_DEV
            char captureFlag[4]{};
            const bool captureBank = tracedBank
                && GetEnvironmentVariableA("RMG_CAPTURE_BEND_FAILURE", captureFlag, sizeof(captureFlag)) != 0;
            const bool captureJoint = captureBank && !badJoin && !badAudit;
            const auto saveJoint = [&](const Snapshot& scene, const wchar_t* suffix) {
                const auto filename = outputDir_ + L"bent-bank-" + std::to_wstring(contact->bank) + suffix;
                std::ofstream out(filename.c_str());
                out << size_.mapWidth << ' ' << size_.mapHeight << ' ' << baseLevel_ << '\n';
                for (const auto& entry : fullCanvas().cells) {
                    const auto local = scene.cells.find(entry.first);
                    const auto& cell = local == scene.cells.end() ? entry.second : local->second;
                    out << entry.first.first << ' ' << entry.first.second << ' ' << cell.tile << ' '
                        << cell.sub << ' ' << cell.level << ' ' << cell.ramp << ' ' << cell.locked
                        << " 0 " << cell.overlay << ' ' << cell.overlayData << '\n';
                }
            };
#else
            const bool captureBank = false;
            const bool captureJoint = false;
            const auto saveJoint = [](const Snapshot&, const wchar_t*) {};
#endif
            if (captureJoint) saveJoint(stamped, L"-before-join.state");
            timing.Begin(CoastDraftAudit);
            Audit failedJoin;
            Audit proof;
            ++joinCalls;
            bool joined = true;
            bool unreachablePort = false;
            std::set<XY> retiredShoreCells;
            const auto joinMode = narrowBank ? ShoreJoinMode::NarrowBank
                : localShoreJoints ? ShoreJoinMode::BentBank : ShoreJoinMode::Ordinary;
            const bool needsShoreJoin = !bridgeAnchor || wetBridgeBank;
            if (needsShoreJoin) {
                ShoreJoinOptions join;
                join.mode = joinMode;
                // A fixed transition can connect directly to open water.
                // Let the audit of the finished images determine which
                // apron cells need shore, from their actual material.
                join.planWetCliffApron = rearContact || (narrowBank && !fixedRiverJunctions);
                join.offerNewBackTargets = fixedRiverJunctions;
                join.useConnectedBackDistance = fixedRiverJunctions;
                join.preferVariedBank = contact && size_.VisibleCellCount() >= 40000;
                join.finalAudit = &proof;
                // Both shoreline attempts start from the same stamped ring.
                // JoinCoast discards this audit as soon as it edits a tile.
                join.initialAudit = &beforeJoin;
                join.timing = fitId ? &timing : nullptr;
                join.work = countContactWork ? &draftShoreWork : nullptr;
                join.requiredWet = toeReservation.empty() ? nullptr : &toeReservation;
                if (fixedRiverJunctions) {
                    join.retainedShoreCells = &fixedRiverShore;
                    join.shoreSplices = &riverShoreSplices;
                    join.retiredShoreCells = &retiredShoreCells;
                }
                if (intoLake) {
                    join.cliffConflict = &shoreRoom;
                    if (!retainedShoreCells.empty()) join.retainedShoreCells = &retainedShoreCells;
                    join.unreachablePort = &unreachablePort;
                    // Neighbouring shores in an archipelago can trap
                    // unsupported beach when a new headland meets them.
                    join.reclaimHeadlandResidue = config_.landType == RmLandType::Archipelago;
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
                    retiredShoreCells.clear();
                    join.failedAudit = !islandTarget && (wet || contact) ? &failedJoin : nullptr;
                    join.clearRadius = 3;
                    join.keepWater = bridgeAnchor != nullptr;
                    joined = JoinCoast(original, stamped, datum, seed, shoreFringe, join);
                }
            }
            if (!joined) {
                saveRiverCandidate(stamped,L"shore-rejected");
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
                saveRiverCandidate(stamped,L"terrain-audit");
                rememberShorePorts(proof);
                if (captureJoint) saveJoint(stamped, L"-after-join.state");
                if(wet && !contact)remember(stamped,proof,placed,floor,datum,seed,ramps);
                if(!badAudit)for(const auto& i:proof.issues)if(i.hard)DiagLog("COAST-AUDIT code=%s xy=%d,%d tile=%d other=%d",i.code.c_str(),i.x,i.y,i.tile,i.otherTile);
                if (fitId && fixedRiverJunctions && !badAudit) {
                    std::map<std::string,int> hard;
                    for (const auto& issue : proof.issues) if (issue.hard) ++hard[issue.code];
                    for (const auto& [code,count] : hard) std::printf("RIVER-AUDIT id=%d code=%s count=%d\n",fitId,code.c_str(),count);
                }
                ++badAudit;return false;
            }
            const int islandKit = islandTarget && fastPass ? 101 + preferredRampKit : -1;
            if(!commit(stamped,placed,floor,datum,seed,ramps,toeReservation.empty() ? nullptr : &toeReservation,islandKit,&proof,
                &retiredShoreCells)){
                saveRiverCandidate(stamped,commitFailure == 2 ? L"ramp-rejected" : L"commit-rejected");
                if (intoLake && commitFailure == 3) {
                    const auto owner = shoreOwners.find(backshore.unclosed);
                    if (owner != shoreOwners.end()) {
                        const auto& originalShore = audit.pieces[owner->second];
                        const auto& art = original.shapes.at(originalShore.tile);
                        const bool guideReturn = originalShore.complete && art.kind == Kind::Shore && shoreRoom.Empty();
                        auto& failures = unclosedBackshores[owner->second];
                        const bool retain = originalShore.complete && art.kind == Kind::Shore && ++failures == 2;
                        if (guideReturn || retain) {
                            // Shore joining can clear this piece even when no
                            // wall covers it. Give it room in the next return
                            // and preserve its footprint if it fails again.
                            for (const auto& frame : art.frames) {
                                const XY at{originalShore.x + frame.x, originalShore.y + frame.y};
                                if (guideReturn) shoreRoom.footprint.insert(at);
                                if (retain) retainedShoreCells.insert(at);
                            }
                            if (guideReturn) shoreRoom.searched = true;
                            if (retain) DiagLog("COAST-SHORE-ROOM retained backshore at=%d,%d",
                                backshore.unclosed.first, backshore.unclosed.second);
                        }
                    }
                }
                if (captureJoint) saveJoint(stamped, L"-after-join.state");
                if (captureBank && commitFailure == 9 && !savedDisconnectedBed) {
                    saveJoint(stamped, L"-disconnected-bed.state");
                    savedDisconnectedBed = true;
                }
                if(!badAccess)DiagLog("COAST-COMMIT-FAIL reason=%d floor=%zu ramps=%d",commitFailure,floor.size(),ramps);
                if (fitId && fixedRiverJunctions && !badAccess)
                    std::printf("RIVER-COMMIT id=%d reason=%d floor=%zu ramps=%d\n",fitId,commitFailure,floor.size(),ramps);
                ++badAccess;return false;
            }
            saveRiverCandidate(stamped,L"accepted");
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
        if (fixedRiverJunctions && (bend || contact->bankSpan >= LongBankLength) && !contact->waterwardArc.empty()) {
            // Use the same native endpoint solver used between ordinary
            // cliff slopes. Once the wet arc and transitions are fixed,
            // straight and bent banks have the same two dry sockets.
            timing.Begin(CoastReturnGuide);
            std::map<int,int> artByTile;
            std::vector<int> dryTiles;
            for (int i = 0; i < static_cast<int>(arts.size()); ++i) {
                const auto& shape = arts[i].shape;
                artByTile.emplace(shape.tile,i);
                if (shape.kind == Kind::Cliff && shape.ports.size() == 2) dryTiles.push_back(shape.tile);
            }
            std::vector<Piece> wet;
            for (const auto& [placement,entry] : contact->waterwardArc) {
                const auto found = artByTile.find(placement.tile);
                if (found == artByTile.end() || !ownsFixedWetFrames(arts[found->second],placement.x,placement.y)) return 0;
                wet.push_back({placement,found->second,entry});
                markOccupied(wet.back(),true);
            }
            const auto& a = wet.back();
            const auto& b = wet.front();
            auto lastWet = At(a.p,arts[a.art].shape.ports[a.in^1]);
            auto dryStart = Across(lastWet);
            auto dryGoal = At(b.p,arts[b.art].shape.ports[b.in]);
            const auto boundary = MapGenContours::OutsideRim(desired);
            if (boundary.empty()) return 0;
            struct HeightEdge { XY high, low; };
            std::vector<HeightEdge> heightEdges;
            heightEdges.reserve(boundary.size());
            size_t from = 0, to = 0;
            int fromDistance = INT_MAX, toDistance = INT_MAX;
            for (size_t i = 0; i < boundary.size(); ++i) {
                const XY first = boundary[i], next = boundary[(i+1)%boundary.size()];
                const int side = MapGenContours::RimOutward(first,next);
                const auto high = MapGenContours::RimLandCell(first,side);
                heightEdges.push_back({high,{high.first+DX[side],high.second+DY[side]}});
                const auto portDistance = [&](const Port& port) {
                    return std::abs(first.first+next.first-1-2*port.x-DX[port.dir])
                        + std::abs(first.second+next.second-1-2*port.y-DY[port.dir]);
                };
                if (const int d = portDistance(dryStart); d < fromDistance) { fromDistance = d; from = i; }
                if (const int d = portDistance(dryGoal); d < toDistance) { toDistance = d; to = i; }
            }
            if (from == to) return 0;
            const size_t initialStation = from;
            const auto forArc = [&](size_t begin, size_t end, const auto& visit) {
                for (size_t i = begin; i != end; i = (i+1)%heightEdges.size()) visit(heightEdges[i]);
            };
            const auto wetScore = [&](size_t begin, size_t end) {
                int wetFrames = 0, waterEdges = 0;
                forArc(begin,end,[&](const HeightEdge& side) {
                    const auto usesFixedWall = [&](XY at) {
                        const int index = indexAt(at);
                        return index >= 0 && occupied[index];
                    };
                    wetFrames += usesFixedWall(side.high) || usesFixedWall(side.low);
                    waterEdges += fitWetAt(side.low);
                });
                return std::pair{wetFrames,waterEdges};
            };
            // The planned height has two arcs between the fixed outlets.
            // The native wet path identifies its own arc. Open the other
            // arc for the ordinary solver even when it is much longer.
            if (wetScore(from,to) > wetScore(to,from)) std::swap(from,to);
            const size_t drySpan = (to+heightEdges.size()-from)%heightEdges.size();
            std::vector<int> returnDistance(surfaces.size(),-1);
            queue.clear();
            const auto open = [&](XY at,int level) {
                const int index = indexAt(at);
                if (index < 0 || !dryGround[index] || returnDistance[index] >= 0) return;
                returnDistance[index] = level;
                queue.push_back(at);
            };
            forArc(from,to,[&](const HeightEdge& side) {
                open(side.high,0);
                open(side.low,0);
            });
            constexpr int returnRoom = 5;
            for (size_t i = 0; i < queue.size(); ++i) {
                const auto at = queue[i];
                const int step = returnDistance[indexAt(at)]+1;
                if (step > returnRoom) continue;
                for (int d = 0; d < 4; ++d) open({at.first+DX[d],at.second+DY[d]},step);
            }
            const auto native = [](const Port& p) { return MicroCliffEnd{p.x,p.y,p.dir,p.side}; };
            const auto links = [&](int tile) {
                const auto& ports = arts[artByTile.at(tile)].shape.ports;
                return MicroCliffLink{{native(ports[0]),native(ports[1])}};
            };
            const auto frames = [&](int tile) -> const std::vector<Frame>& { return arts[artByTile.at(tile)].shape.frames; };
            const auto rim = [&](MicroCliffEnd end) {
                const int index = indexAt({end.x,end.y});
                if (index >= 0 && returnDistance[index] >= 0) return returnDistance[index];
                const auto gap = [&](const Port& mouth) { return std::abs(end.x-mouth.x)+std::abs(end.y-mouth.y); };
                return (std::min)(gap(dryStart),gap(dryGoal)) <= returnRoom ? returnRoom : returnRoom+1;
            };
            const auto nearHeightBreak = [&](MicroCliffEnd end) {
                const Port p{end.x,end.y,end.dir,end.side,datum,Domain::Cliff};
                // Prefer the matching high/low sides within the dry band.
                // Proximity alone also gives good scores to a parallel
                // wall inside the high ground that turns back on itself.
                return rim(end)+3*heightMismatch(p);
            };
            const auto fits = [&](int tile,int x,int y) {
                const auto& art = arts[artByTile.at(tile)];
                const Placement p{x,y,tile,datum,true};
                return fit(art,x,y) && onDryReturn(art.shape,p)
                    && std::all_of(art.shape.ports.begin(),art.shape.ports.end(),[&](const Port& end) {
                        return rim(native(At(p,end))) <= returnRoom;
                    });
            };
            const DryCliffPalette palette(dryTiles,links);
            const auto room = [&](const Shape& mouth, const Port& end) {
                const auto start = Across(end);
                int count = 0;
                for (const auto& turn : palette.Entering(native(start))) {
                    const auto& shape = arts[artByTile.at(turn.slot)].shape;
                    const XY origin{start.x-turn.entry.x,start.y-turn.entry.y};
                    count += CompatibleCliffPorts(mouth,end,shape,start) && fits(turn.slot,origin.first,origin.second);
                }
                return std::pair{count,CliffMaterial(mouth,end) == 0};
            };
            // Claim the cramped mouth first. The roomier end can absorb
            // small adjustment as the last native tiles reach its port.
            const auto startRoom = room(arts[a.art].shape,lastWet);
            const auto endRoom = room(arts[b.art].shape,dryGoal);
            const bool reversed = endRoom < startRoom;
            if (reversed) {
                std::reverse(wet.begin(),wet.end());
                for (auto& piece : wet) piece.in ^= 1;
                lastWet = At(a.p,arts[a.art].shape.ports[a.in^1]);
                dryStart = Across(lastWet);
                dryGoal = At(b.p,arts[b.art].shape.ports[b.in]);
            }
            const auto vertex = [](const Port& p) {
                return std::pair{p.x+.5*DX[p.dir],p.y+.5*DY[p.dir]};
            };
            const auto dryEnds = [&](const DryCliffStep& step) {
                const auto& shape = arts[artByTile.at(step.slot)].shape;
                const Placement p{step.x,step.y,step.slot,datum,true};
                return std::pair{At(p,shape.ports[step.in]),At(p,shape.ports[step.in^1])};
            };
            std::vector<std::pair<double,double>> wetRim{vertex(dryGoal)};
            for (const auto& piece : wet)
                wetRim.push_back(vertex(At(piece.p,arts[piece.art].shape.ports[piece.in^1])));
            // Keep enough native pieces on each side to prove a new join.
            constexpr size_t directionTail = MapGenPathStyle::NativeCliffDirectionLimit+1;
            std::vector<std::pair<double,double>> tail;
            tail.reserve(2*directionTail+2);
            std::vector<DryCliffStep> connectedDry;
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
            std::vector<DryCliffStep> furthest;
            int closest = INT_MAX;
#endif
            const int depthLimit = static_cast<int>(drySpan)+8;
            const auto guide = BuildDryCliffGuide(native(dryGoal),palette,depthLimit,fits);
            const auto allowsStep = [&](const std::vector<DryCliffStep>& dry,const DryCliffStep& step) {
                const auto& shape = arts[artByTile.at(step.slot)].shape;
                const auto [entry,exit] = dryEnds(step);
                const auto* previous = !dry.empty() ? &dry.back() : !connectedDry.empty() ? &connectedDry.back() : nullptr;
                const auto& preceding = previous ? arts[artByTile.at(previous->slot)].shape : arts[a.art].shape;
                const auto precedingExit = previous ? dryEnds(*previous).second : lastWet;
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
                if (captureRiver) {
                    const auto remaining = guide.find(DryCliffPortKey(native(entry)));
                    if (remaining != guide.end() && remaining->second < closest) {
                        closest = remaining->second;
                        furthest = connectedDry;
                        furthest.insert(furthest.end(),dry.begin(),dry.end());
                    }
                }
#endif
                if (!CompatibleCliffPorts(preceding,precedingExit,shape,entry)) return false;
                const bool closes = KeyOf(Across(exit)) == KeyOf(dryGoal);
                if (closes && !CompatibleCliffPorts(shape,exit,arts[b.art].shape,dryGoal)) return false;
                tail.clear();
                const size_t prior = connectedDry.size()+dry.size();
                const auto stepAt = [&](size_t i) -> const DryCliffStep& {
                    return i < connectedDry.size() ? connectedDry[i] : dry[i-connectedDry.size()];
                };
                if (prior < directionTail) {
                    const size_t keep = (std::min)(wetRim.size(),directionTail-prior+1);
                    tail.insert(tail.end(),wetRim.end()-keep,wetRim.end());
                }
                const size_t start = prior > directionTail ? prior-directionTail : 0;
                if (tail.empty()) tail.push_back(vertex(dryEnds(stepAt(start)).first));
                for (size_t i = start; i < prior; ++i) tail.push_back(vertex(dryEnds(stepAt(i)).second));
                const size_t joinedEdge = tail.size()-1;
                tail.push_back(vertex(exit));
                if (closes)
                    tail.insert(tail.end(),wetRim.begin()+1,wetRim.begin()+(std::min)(wetRim.size(),directionTail+1));
                return MapGenPathStyle::CliffDirectionCellExcess(tail,MapGenPathStyle::NativeCliffDirectionLimit,
                    joinedEdge,joinedEdge+1) <= 0;
            };
            const auto accept = [&](const std::vector<DryCliffStep>& dry) {
                path = wet;
                for (const auto& step : dry) {
                    const int art = artByTile.at(step.slot);
                    const Placement p{step.x,step.y,step.slot,datum,true};
                    path.push_back({p,art,step.in});
                }
                return true;
            };
            timing.Begin(CoastReturnSearch);
            const int workLimit = 16000+480*contact->bankSpan;
            int work = workLimit;
            const int turnRoom = (std::max)(8,static_cast<int>(drySpan)/8-20);
            const auto partitioned = [&] {
                // Give long returns the same short joins used between
                // ordinary ramp mouths. Their intermediate endpoints are
                // ports on the planned rim, so no tiles are stamped here.
                constexpr size_t spanPerJoin = 48;
                const size_t sections = (drySpan+spanPerJoin-1)/spanPerJoin;
                const bool forward = (initialStation == from) != reversed;
                auto start = native(dryStart);
                const auto store = [&](const std::vector<DryCliffStep>& steps) {
                    for (const auto& step : steps) {
                        const int art = artByTile.at(step.slot);
                        markOccupied({{step.x,step.y,step.slot,datum,true},art,step.in},true);
                    }
                    connectedDry.insert(connectedDry.end(),steps.begin(),steps.end());
                    return true;
                };
                const auto choices = [&](size_t station) {
                    const size_t n = boundary.size();
                    const auto center = boundary[station];
                    const auto neighbor = boundary[(station+(forward ? 1 : n-1))%n];
                    const int dir = neighbor.first > center.first ? 3 : neighbor.first < center.first ? 1
                        : neighbor.second > center.second ? 0 : 2;
                    std::vector<MicroCliffEnd> ports;
                    for (int y = center.second-2; y <= center.second+1; ++y)
                    for (int x = center.first-2; x <= center.first+1; ++x)
                    for (int side : {1,2}) {
                        const MicroCliffEnd port{x,y,dir,side};
                        if (rim(port) > returnRoom || nearHeightBreak(port) >= 4) continue;
                        const auto continues = [&](const DryCliffPalette::Turn& turn) {
                            return fits(turn.slot,x-turn.entry.x,y-turn.entry.y);
                        };
                        if (std::any_of(palette.Entering(port).begin(),palette.Entering(port).end(),continues))
                            ports.push_back(port);
                    }
                    const auto score = [&](MicroCliffEnd port) {
                        return 3*nearHeightBreak(port) + std::abs(2*port.x+DX[dir]+1-2*center.first)
                            + std::abs(2*port.y+DY[dir]+1-2*center.second);
                    };
                    std::stable_sort(ports.begin(),ports.end(),[&](auto left, auto right) { return score(left) < score(right); });
                    if (ports.size() > 4) ports.resize(4);
                    return ports;
                };
                for (size_t section = 1; section <= sections; ++section) {
                    const size_t offset = drySpan*section/sections;
                    const size_t station = (from+(forward ? offset : drySpan-offset))%boundary.size();
                    const auto targets = section == sections ? std::vector{native(dryGoal)} : choices(station);
                    bool joined = false;
                    for (const auto goal : targets) {
                        const auto acceptJoin = [&](const std::vector<DryCliffStep>& steps) {
                            if (steps.empty()) return false;
                            if (section != sections) {
                                // Leave the next join an unoccupied native
                                // continuation, including its full footprint.
                                const auto& last = steps.back();
                                const auto& previous = arts[artByTile.at(last.slot)].shape;
                                const auto exit = dryEnds(last).second;
                                const Port entry{goal.x,goal.y,goal.dir,goal.side,datum,Domain::Cliff};
                                const auto freeContinuation = [&](const DryCliffPalette::Turn& turn) {
                                    const int x = goal.x-turn.entry.x, y = goal.y-turn.entry.y;
                                    const auto& shape = arts[artByTile.at(turn.slot)].shape;
                                    return fits(turn.slot,x,y) && CompatibleCliffPorts(previous,exit,shape,entry)
                                        && std::none_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& f) {
                                            return std::any_of(steps.begin(),steps.end(),[&](const DryCliffStep& step) {
                                                const auto& used = frames(step.slot);
                                                return std::any_of(used.begin(),used.end(),[&](const Frame& g) {
                                                    return x+f.x == step.x+g.x && y+f.y == step.y+g.y;
                                                });
                                            });
                                        });
                                };
                                const auto& peers = palette.Entering(goal);
                                if (std::none_of(peers.begin(),peers.end(),freeContinuation)) return false;
                            }
                            return store(steps);
                        };
                        const int allowance = (std::min)(work,768);
                        int local = allowance;
                        joined = FindDryCliffPath(start,goal,palette,static_cast<int>(spanPerJoin)+12,local,
                            frames,fits,acceptJoin,nullptr,nearHeightBreak,8,true,allowsStep);
                        work -= allowance-local;
                        if (!joined) continue;
                        start = goal;
                        break;
                    }
                    if (fitId) std::printf("RIVER-DRY-JOIN id=%d section=%zu/%zu targets=%zu pieces=%zu joined=%d\n",
                        fitId,section,sections,targets.size(),connectedDry.size(),joined);
                    if (!joined) return false;
                }
                return accept(connectedDry);
            };
            const auto minimum = guide.find(DryCliffPortKey(native(dryStart)));
            const bool connected = minimum != guide.end() && (minimum->second >= 80 ? partitioned()
                : FindDryCliffPath(native(dryStart),native(dryGoal),palette,depthLimit,work,
                    frames,fits,accept,&guide,nearHeightBreak,turnRoom,false,allowsStep));
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
            if (!connected && captureRiver) {
                auto draft = original;
                accept(furthest);
                for (const auto& piece : path) PreviewCoastalImage(draft,arts[piece.art].shape,piece.p);
                saveRiverCandidate(draft,L"dry-return-frontier");
                const auto stop = furthest.empty() ? lastWet : dryEnds(furthest.back()).second;
                std::printf("RIVER-DRY-FRONTIER id=%d port=%d,%d,%d,%d pieces=%zu remaining=%d\n",
                    fitId,stop.x,stop.y,stop.dir,stop.side,furthest.size(),closest);
            }
#endif
            toeReservation.clear();
            for (const auto& [at,level] : fixedRiverShoreWaterSides)
                if (level == datum) toeReservation.insert(at);
            const bool accepted = connected && submit();
            if (fitId) std::printf("RIVER-NATIVE-DRY id=%d start=%d,%d end=%d,%d span=%zu mouths=%d,%d guide=%zu visited=%d connected=%d accepted=%d\n",
                fitId,dryStart.x,dryStart.y,dryGoal.x,dryGoal.y,drySpan,startRoom.first,endRoom.first,
                guide.size(),workLimit-work,connected,accepted);
            if (accepted) return 1;
            if (bend) return 0;
            // Some shores still need the coupled shore-and-wall solve.
            // It sees the original fixed wet arc, not this local trial.
            path.clear();
            std::fill(occupied.begin(),occupied.end(),uint8_t{0});
        }
        timing.Begin(CoastPortGraph);
        if (contact) {
            // Follow legal native wall ports around the dry core. The search cut is
            // on the water-facing edge: the return path must go around the inland
            // half of the plateau to reach the opposite end of the same tile.
            const auto materialFits = [](int a, int b) { return a == 0 || b == 0 || a == b; };
            const auto angleIndex = [&](int x, int y) { return x - left + fieldWidth * (y - top); };
            // The angle belongs to the shared edge, regardless of which
            // side of the edge the native port uses. Only sample edges
            // reached by the contour band, including the outside rim.
            constexpr double NoAngle = 4.0;
            const int anglePitch = fieldWidth + 1;
            std::vector<std::array<double,2>> angles(
                static_cast<size_t>(anglePitch)*(bottom-top+2), {NoAngle,NoAngle});
            const auto angle = [&](const Port& p) {
                const int axis = p.dir%2;
                const int x = p.x + (p.dir == 1), y = p.y + (p.dir == 2);
                auto& cached = angles[x-left+anglePitch*(y-top)][axis];
                if (cached == NoAngle)
                    cached = std::atan2(y-(axis ? 0.0 : .5)-contact->core.second,
                                        x-(axis ? .5 : 0.0)-contact->core.first);
                return cached;
            };
            const auto orientationAt = [](const Port& p) {
                const int high = p.side == 1 ? -1 : 1;
                return p.dir % 2 ? DX[p.dir] * high : -DY[p.dir] * high;
            };
            struct ArcArt {
                int orientation = 0, inMaterial = 0, outMaterial = 0, heading = -1;
            };
            struct Footprint {
                int left = 0, top = 0, right = 0, bottom = 0;

                void Include(int x, int y) {
                    left = (std::min)(left, x);
                    right = (std::max)(right, x);
                    top = (std::min)(top, y);
                    bottom = (std::max)(bottom, y);
                }

                bool Intersects(const Footprint& b, int x, int y) const {
                    return left <= x + b.right && x + b.left <= right
                        && top <= y + b.bottom && y + b.top <= bottom;
                }
            };
            std::vector<Footprint> artFootprints(arts.size());
            std::vector<uint8_t> artHasShoreJoint(arts.size());
            std::vector<std::array<ArcArt,2>> arcArt(arts.size());
            int maximumPortReach = 0;
            for (size_t n = 0; n < arts.size(); ++n) {
                const auto& art = arts[n];
                for (const auto& frame : art.shape.frames) artFootprints[n].Include(frame.x, frame.y);
                for (const auto& port : art.shape.ports) {
                    maximumPortReach = (std::max)(maximumPortReach,std::abs(port.x)+std::abs(port.y)+1);
                    if (port.domain == Domain::Shore) artHasShoreJoint[n] = 1;
                }
                if (art.shape.ports.size() < 2) continue;
                for (int in = 0; in < 2; ++in) {
                    const auto& input = art.shape.ports[in];
                    const auto& output = art.shape.ports[in ^ 1];
                    auto& cached = arcArt[n][in];
                    if (orientationAt(output) != -orientationAt(input)) continue;
                    cached.orientation = orientationAt(output);
                    cached.inMaterial = CliffMaterial(art.shape,input);
                    cached.outMaterial = CliffMaterial(art.shape,output);
                    if (art.ramp) continue;
                    const int vx = 2*(output.x-input.x)+DX[output.dir]-DX[input.dir];
                    const int vy = 2*(output.y-input.y)+DY[output.dir]-DY[input.dir];
                    if (!vx && !vy) continue;
                    cached.heading = directionCatalogue.Find({double(vx),double(vy)});
                }
            }
            constexpr double turn = 6.283185307179586;
            std::set<XY> requiredFloor;
            std::set<std::tuple<int, int, int>> fixedShoreArt;
            if (!contact->plannedInland.empty()) {
                for (const auto& step : contact->waterwardArc)
                    fixedShoreArt.emplace(step.first.x, step.first.y, step.first.tile);
                const FusionNeck neck(contact->core,contact->inlandCore,
                    CoordHash(contact->inlandCore.first,contact->inlandCore.second,config_.mapRngSeed),config_.CliffWave());
                if (!neck.steps) continue;
                // Keep a landing at the inland end. Reserving the middle of
                // every cross-section can discard legal native turns: the
                // actual walkable strip can move laterally within the desired
                // outline. MeasureContactInland checks its full length later.
                for (int i = (std::max)(0,neck.steps-2); i <= neck.steps; ++i) {
                    const auto [x,y] = neck.Center(i);
                    for (int lane = -2; lane <= 2; ++lane)
                        requiredFloor.emplace(x+(neck.alongX ? 0 : lane),y+(neck.alongX ? lane : 0));
                }
            }
            std::vector<CoastalArc> arcs;
            struct Start { int score; std::vector<size_t> pieces; bool bridge = false; };
            std::vector<Start> roots;
            const bool rearBank = rearContact;
            const bool bridgeBank = bridgeRows > 0 && !bend && !multipleBanks && !fixedRiverJunctions;
            const bool bridgeFront = !bend && !multipleBanks && !fixedRiverJunctions && contact->intoX + contact->intoY > 0
                && (bridgeBank || (contact->river >= 0 && config_.connectivity >= 50));
            const bool bridgeBack = rearBank || (bridgeBank && contact->intoX + contact->intoY < 0);
            const int frontSlot = contact->intoX ? 18 : 8;
            const int backSlot = contact->intoX ? 38 : 26;
            const int straightSlot = bridgeBack ? backSlot : frontSlot;
            const Kind straightKind = bridgeBack ? Kind::Cliff : Kind::WaterCliff;
            std::set<std::tuple<int,int,int,int>> fixedWetSteps;
            if (!contact->waterwardArc.empty()) {
                // A fixed wet joint must be present in the general graph.
                // Check its frames before generating the rest of the arcs.
                const bool fixedJointFits = std::all_of(contact->waterwardArc.begin(),contact->waterwardArc.end(),
                    [&](const auto& step) {
                        const bool fits = std::any_of(arts.begin(),arts.end(),[&](const Art& art) {
                            return art.shape.tile == step.first.tile && art.shape.ports.size() >= 2
                                && ownsFixedWetFrames(art,step.first.x,step.first.y);
                        });
                        if (fits) fixedWetSteps.emplace(step.first.x,step.first.y,step.first.tile,step.second);
                        return fits;
                    });
                if (!fixedJointFits) continue;
            }
            const auto& shoreAnchor = contact->shore;
            const auto normalAtShore = [&](XY at) {
                return (at.first - shoreAnchor.first) * contact->intoX + (at.second - shoreAnchor.second) * contact->intoY;
            };
            const auto tangentAtShore = [&](XY at) {
                return contact->intoX ? at.second - shoreAnchor.second : at.first - shoreAnchor.first;
            };
            int preferredDepth = 0, preferredTangent = 0;
            if (intoLake) {
                for (const auto at : desired)
                    if (surfaceAt(at) == 2) preferredDepth = (std::max)(preferredDepth, normalAtShore(at));
                preferredDepth = (std::max)(0, preferredDepth - 2);
                int tipCells = 0;
                for (const auto at : desired) {
                    if (std::abs(normalAtShore(at) - preferredDepth) > 1 || surfaceAt(at) != 2) continue;
                    preferredTangent += tangentAtShore(at);
                    ++tipCells;
                }
                if (tipCells) preferredTangent /= tipCells;
            }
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
            static constexpr int MaxBankDeviation = 8;
            using BankDistance = std::array<uint8_t, 2>;
            struct BankOffset { XY offset; BankDistance distance; };
            static const auto bankOffsets = [] {
                std::array<std::vector<BankOffset>, 8> offsets;
                // Below the cap, the tangent is at most 3 and the normal
                // at most 8 (including the upper face's one-cell offset).
                // Allow for truncation on diagonal sections in map X/Y.
                constexpr int Radius = 12;
                for (int dir = 0; dir < 8; ++dir) {
                    const int sx = SectionX[dir], sy = SectionY[dir];
                    const int scale = sx * sx + sy * sy;
                    for (int y = -Radius; y <= Radius; ++y) for (int x = -Radius; x <= Radius; ++x) {
                        const int tangent = 2 * std::abs((x * sy - y * sx) / scale);
                        const int normal = -(x * sx + y * sy) / scale;
                        const int low = tangent + std::abs(normal);
                        const int high = tangent + std::abs(normal + 1);
                        if (low >= MaxBankDeviation && high >= MaxBankDeviation) continue;
                        offsets[dir].push_back({{x,y}, {static_cast<uint8_t>((std::min)(low, MaxBankDeviation)),
                            static_cast<uint8_t>((std::min)(high, MaxBankDeviation))}});
                    }
                }
                return offsets;
            }();
            std::vector<BankDistance> bankDistances;
            const auto distanceFromBank = [&](int x, int y, bool high) {
                if (bankDistances.empty()) {
                    // A station can only improve the cost in its local band.
                    // Paint that band once and share the distances across art.
                    bankDistances.resize(surfaces.size(), {MaxBankDeviation, MaxBankDeviation});
                    for (const auto& section : contact->riverSections) {
                        const auto [edgeX, edgeY] = StationPoint(section, section.toBank);
                        for (const auto& sample : bankOffsets[section.outward]) {
                            const int xx = edgeX + sample.offset.first, yy = edgeY + sample.offset.second;
                            if (xx < left || xx > right || yy < top || yy > bottom) continue;
                            auto& distance = bankDistances[angleIndex(xx, yy)];
                            for (int face = 0; face < 2; ++face)
                                distance[face] = (std::min)(distance[face], sample.distance[face]);
                        }
                    }
                }
                return static_cast<int>(bankDistances[angleIndex(x, y)][high]);
            };
            const auto bankDeviation = [&](int x, int y, const Art& art) {
                int best = MaxBankDeviation;
                for (const auto& f : art.shape.frames)
                    best = (std::min)(best, distanceFromBank(x + f.x, y + f.y, f.z == 4));
                return best;
            };
            // A traced bend without fixed tiles receives its shore arc
            // from PlanRiverBankArcs. It closes in the direction of that
            // bank. A straight or fixed bridge bank may use either side.
            const int tracedOrientation = bend && !fixedRiverJunctions && contact->waterwardArc.empty()
                ? (contact->bank == 0 ? -1 : 1) : 0;
            const int shoreSocketsToKeep = fixedRiverJunctions && bend
                ? int(contact->riverJunctions[0].hasShorePort) | (int(contact->riverJunctions[1].hasShorePort) << 1) : 0;
            const bool keepShoreSocketsOutside = shoreSocketsToKeep != 0;
            const bool encloseInlandCore = tracedBank && !contact->plannedInland.empty();
            const auto terminals = planRiverJunctions ? surveyRiverJunctions() : RiverTerminals{};
            if (planRiverJunctions && (terminals[0].empty() || terminals[1].empty())) {
                if (fitId) std::printf("RIVER-SEATS id=%d starts=%zu ends=%zu\n",
                    fitId,terminals[0].size(),terminals[1].size());
                return 0;
            }
            // A transition picked against the actual shore can lie on the
            // inside edge of the five-cell contour band. Its next dry turn
            // must still fit on the landward side even when one port ends a
            // cell deeper in the planned crest. Give that room to dry ports
            // near the native socket, leaving the wet guide and main rim in
            // the same band. Apply it both before and after the handoff.
            std::vector<uint8_t> drySocketRoom;
            if (reservedRiverEnds) {
                drySocketRoom.resize(surfaces.size());
                constexpr int dryAttachmentReach = 4;
                std::set<XY> mouths;
                const auto includeMouth = [&](const Placement& piece, int wet) {
                    const auto port = Across(At(piece,original.shapes.at(piece.tile).ports[wet^1]));
                    mouths.emplace(port.x,port.y);
                };
                if (planRiverJunctions) for (int side : {0,1}) {
                    for (const auto& [key, terminal] : terminals[side]) {
                        const auto [x,y,tile,entry] = key;
                        includeMouth({x,y,tile,datum,true},side ? entry : entry^1);
                    }
                } else for (const auto& junction : contact->riverJunctions) {
                    includeMouth(junction.piece,junction.wetPort);
                }
                for (const auto& [x,y] : mouths) {
                    for (int dy = -dryAttachmentReach; dy <= dryAttachmentReach; ++dy) {
                        const int span = dryAttachmentReach-std::abs(dy);
                        for (int dx = -span; dx <= span; ++dx) {
                            const int index = indexAt({x+dx,y+dy});
                            if (index >= 0 && dryGround[index]) drySocketRoom[index] = true;
                        }
                    }
                }
            }
            const auto allowsDrySocketPort = [&](const Port& port) {
                if (drySocketRoom.empty()) return false;
                const int index = indexAt({port.x,port.y});
                return index >= 0 && drySocketRoom[index] != 0;
            };
            for (int y = top; y <= bottom; ++y) for (int x = left; x <= right; ++x) {
                // Both endpoints must be within five cells of the outline.
                // Expand that band by the furthest port offset for anchors.
                const int normal = normalAtShore({x,y});
                const auto fixedAt = fixedWetSteps.lower_bound({x,y,INT_MIN,INT_MIN});
                const bool fixedOrigin = fixedAt != fixedWetSteps.end()
                    && std::get<0>(*fixedAt) == x && std::get<1>(*fixedAt) == y;
                const bool nearOutline = distanceToOutline({x,y}) <= 5 + maximumPortReach;
                if (!fixedOrigin && !nearOutline) continue;
                for (size_t n = 0; n < arts.size(); ++n) {
                    const auto& art = arts[n];
                    if (art.shape.ports.size() < 2) continue;
                    const Placement at{x, y, 0, datum};
                    int placementCost = -1, deviation = 0;
                    for (int in = 0; in < 2; ++in) {
                        const auto& artArc = arcArt[n][in];
                        const int orientation = artArc.orientation;
                        if (!orientation || (tracedOrientation && orientation != tracedOrientation)) continue;
                        const auto& input = art.shape.ports[in];
                        const auto& output = art.shape.ports[in ^ 1];
                        const auto entry = At(at, input);
                        const auto exit = Across(At(at, output));
                        const int begin = distanceToOutline({entry.x, entry.y});
                        const int end = distanceToOutline({exit.x, exit.y});
                        const bool fixedStep = fixedOrigin && fixedWetSteps.count({x,y,art.shape.tile,in});
                        if (!fixedStep && !nearOutline) continue;
                        if (!fixedStep && (std::max)(begin, end) > 5 && (art.shape.kind != Kind::Cliff
                            || (begin > 5 && !allowsDrySocketPort(entry))
                            || (end > 5 && !allowsDrySocketPort(exit)))) continue;
                        double step = 0;
                        if (!tracedBank) {
                            // Only untraced arcs use a polar cut around
                            // the core. Bent arcs track the river stations.
                            double sweep = angle(exit) - angle(entry);
                            if (sweep > turn / 2) sweep -= turn;
                            if (sweep < -turn / 2) sweep += turn;
                            step = orientation * sweep;
                            if (step < -.22 || step > .9) continue;
                        }
                        if (placementCost < 0) {
                            // No mouth or return is installed while building
                            // the graph. Its fixed-terrain fit is enough here.
                            if (!fixedOrigin && !fitsTerrain(art, x, y)) break;
                            // The core must remain a floor cell of the closed ring.
                            if (std::any_of(art.shape.frames.begin(), art.shape.frames.end(), [&](const Frame& f) {
                                return x + f.x == contact->core.first && y + f.y == contact->core.second;
                            })) break;
                            if (!requiredFloor.empty() && !fixedShoreArt.count({x, y, art.shape.tile})
                                && std::any_of(art.shape.frames.begin(), art.shape.frames.end(),
                                [&](const Frame& frame) { return requiredFloor.count({x + frame.x, y + frame.y}) != 0; })) break;
                            int mismatch = 0;
                            for (const auto& f : art.shape.frames)
                                if (!art.ramp || f.z == 0 || f.z == 4)
                                    mismatch += wantedAt({x + f.x, y + f.y}) != (f.z > 0);
                            deviation = intoLake || normal < -6 ? 0 : bankDeviation(x, y, art);
                            placementCost = 40 + 26 * mismatch + 58 * portMismatch(art, x, y)
                                + 30 * deviation + headlandJointCost(art.shape, at);
                            // Prefer the surveyed five-cell bridge seat
                            // locally. Other parts of the bank use their
                            // ordinary footprint and contour scores.
                            const auto bridge = contact->bridgeWall;
                            if (bridge.first >= 0 && !art.ramp) {
                                const int lane = contact->intoX ? y-bridge.second : x-bridge.first;
                                const int depth = contact->intoX ? x-bridge.first : y-bridge.second;
                                if (lane >= 0 && lane < MapGenWoodBridges::HeadWidth && std::abs(depth) <= 3) {
                                    const bool seat = !depth && art.shape.kind == straightKind && art.shape.slot == straightSlot;
                                    placementCost = seat ? (std::max)(1,placementCost-38) : placementCost+130;
                                }
                            }
                        }
                        if (!fixedStep && fixedOrigin && !fitsTerrain(art,x,y)) continue;
                        const int cost = fixedStep ? 0 : placementCost + 12 * (begin + end);
                        const size_t id = arcs.size();
                        arcs.push_back({{at, static_cast<int>(n), in}, entry, exit,
                            artArc.inMaterial,artArc.outMaterial,orientation,cost,artArc.heading});
                        if (tracedBank) {
                            const auto point = [](const Port& p) {
                                return std::make_pair(p.x + .5 * DX[p.dir], p.y + .5 * DY[p.dir]);
                            };
                            arcs.back().crossesCore = CrossesEastRay(point(entry), point(exit),
                                contact->core.first, contact->core.second);
                            if (encloseInlandCore)
                                arcs.back().crossesInlandCore = CrossesEastRay(point(entry),point(exit),
                                    contact->inlandCore.first,contact->inlandCore.second);
                            if (keepShoreSocketsOutside)
                                arcs.back().crossesShoreSockets = ShoreSocketCrossings(arcs.back(),
                                    contact->riverJunctions[0].shoreEnd,contact->riverJunctions[1].shoreEnd) & shoreSocketsToKeep;
                        }
                        if (!bankApproaches.empty() && !art.ramp) for (const auto& frame : art.shape.frames) {
                            const auto bank = bankApproaches.find({x + frame.x, y + frame.y});
                            if (bank != bankApproaches.end()) arcs.back().bankApproach |= bank->second;
                        }
                        if (tracedBank || step <= .005) continue;
                        const bool wetFace = art.shape.kind == Kind::WaterCliff && art.shape.slot <= 22;
                        const bool sharedBack = art.shape.kind == Kind::Cliff && input.side == 2 && output.side == 2;
                        // A bent bank can start on a shared back face.
                        // Its two legs must still prove real wet art at commit.
                        if (rearBank ? !sharedBack : !wetFace && !(multipleBanks && sharedBack)) continue;
                        const int lateral = std::abs(tangentAtShore({x, y}) - preferredTangent);
                        if (lateral > 5 || (intoLake ? std::abs(normal - preferredDepth) > 3 : deviation > 1)) continue;
                        roots.push_back({cost + 32 * lateral + 56 * std::abs(normal - preferredDepth), {id}});
                    }
                }
            }
            const CoastalPorts routes(arcs);
            const auto crossesCoreSection = [&](const CoastalArc& arc) {
                const auto& core = contact->core;
                const auto offset = [&](const Port& port) {
                    const double x = port.x + .5*DX[port.dir]-core.first;
                    const double y = port.y + .5*DY[port.dir]-core.second;
                    return std::pair<double,double>{contact->intoX ? y : x,-x*contact->intoX-y*contact->intoY};
                };
                const auto a = offset(arc.entry), b = offset(arc.exit);
                if ((a.first > 0) == (b.first > 0)) return 0;
                const double inland = a.second-a.first*(b.second-a.second)/(b.first-a.first);
                return inland > 0 ? 1 : -1;
            };
            const auto inlandOfCore = [&](const CoastalArc& arc) { return crossesCoreSection(arc) > 0; };
            int shortRoutes = 0;
            // Bit-packed occupancy is shared by the seam and frontage
            // checks. Keep the dry search's cache footprint small.
            std::vector<bool> wetOccupied(planRiverJunctions ? surfaces.size() : 0);
            const auto reachesPlannedFrontage = [&] {
                // Count real projected slices touched by this run. A root
                // may reach a distant socket while cutting across a bend.
                std::set<int> frontage;
                for (const auto& section : contact->riverSections) {
                    for (int n=(std::max)(0,section.toBank-3); n<=section.toBank+3; ++n) {
                        const int index = indexAt(StationPoint(section,n));
                        if (index < 0 || !wetOccupied[index]) continue;
                        frontage.insert(section.station);
                        break;
                    }
                }
                if (BankSpan(*contact,frontage) < (std::max)(MinimumBankLength,contact->bankSpan)) {
                    ++shortRoutes;
                    return false;
                }
                return true;
            };
            int blockedMouths = 0, disconnectedMouths = 0, wrongSideMouths = 0;
            int checkedDryMouths = 0;
            int unsupportedShoreFaces = 0;
            enum DryFit : uint8_t { Unknown, Blocked, Usable };
            std::vector<DryFit> dryFits;
            std::vector<uint8_t> dryVisits;
            std::vector<std::pair<size_t,int>> pendingDry;
            const auto keepsRiverMouths = [&](const std::vector<size_t>& wet) {
                std::array<Placement,2> shores;
                std::array<Port,2> shoreEnds;
                std::array<const std::vector<Contact::Edit>*,2> shoreEdits{};
                std::array<std::set<XY>,2> shoreClaims;
                std::set<XY> shoreFrames;
                std::set<XY> dryShoreFrames;
                std::map<XY,Cell> projectedShore;
                const bool enclosesCore = contact->bendStation >= 0;
                int shoreSocketsToKeep = 0;
                for (int side : {0,1}) {
                    const auto& arc = arcs[side ? wet.back() : wet.front()];
                    const auto& terminal = terminals[side].at(terminalKey(arc));
                    const bool ownsShore = HasNativeShorePort(arts[arc.piece.art].shape);
                    if (ownsShore) shoreSocketsToKeep |= 1 << side;
                    shores[side] = terminal.shore;
                    shoreEnds[side] = terminal.shoreEnd;
                    shoreEdits[side] = terminal.shoreEdits.get();
                    const auto& shore = shores[side];
                    for (const auto& frame : original.shapes.at(shore.tile).frames) {
                        const XY at{shore.x+frame.x,shore.y+frame.y};
                        if (ownsShore) shoreFrames.insert(at);
                        shoreClaims[side].insert(at);
                        if (ownsShore && frame.terrain == 14) dryShoreFrames.insert(at);
                    }
                    if (terminal.shoreEdits) for (const auto& edit : *terminal.shoreEdits) {
                        shoreClaims[side].insert(edit.at);
                        if (enclosesCore) projectedShore.emplace(edit.at,edit.result);
                    }
                }
                if (std::any_of(shoreClaims[1].begin(),shoreClaims[1].end(),[&](XY at) {
                    return shoreClaims[0].count(at) != 0;
                })) {
                    ++blockedMouths;
                    return false;
                }
                // Check the selected shoreline owners against the entire
                // proposed wet run. A locally matched shore port is of
                // no use if another wet cliff takes its partner's frames.
                ShoreRules rules;
                std::fill(wetOccupied.begin(),wetOccupied.end(),false);
                for (const auto id : wet) {
                    const auto& arc = arcs[id];
                    const auto& piece = arc.piece.p;
                    const auto& shape = arts[arc.piece.art].shape;
                    for (const auto& frame : shape.frames) {
                        const XY at{piece.x+frame.x,piece.y+frame.y};
                        if (shoreFrames.count(at)) {
                            ++blockedMouths;
                            return false;
                        }
                        wetOccupied[angleIndex(at.first,at.second)] = true;
                    }
                    AddCliffShoreClearance(rules,shape,piece,datum);
                }
                for (const auto& shore : shores) for (const auto& frame : original.shapes.at(shore.tile).frames) {
                    const XY at{shore.x+frame.x,shore.y+frame.y};
                    if (shoreFrames.count(at) && !ShoreSurfaceFits(rules,at,frame.terrain)) {
                        ++blockedMouths;
                        return false;
                    }
                }
                if (enclosesCore) for (int side : {0,1}) {
                    const auto& arc = arcs[side ? wet.back() : wet.front()];
                    const auto& owner = *terminals[side].at(terminalKey(arc)).exteriorShore;
                    const auto& shape = original.shapes.at(owner.tile);
                    if (std::any_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& frame) {
                        const XY at{owner.x+frame.x,owner.y+frame.y};
                        const int index = indexAt(at);
                        return index >= 0 && wetOccupied[index];
                    })) {
                        ++blockedMouths;
                        return false;
                    }
                }
                // Changed shore material still requires the local native
                // image audit. Unedited shore needs only the port check above.
                const auto shoreFacesFit = [&] {
                    for (int side : {0,1}) {
                        if (!(shoreSocketsToKeep & (1 << side)) || !shoreEdits[side] || shoreEdits[side]->empty()) continue;
                        Footprint seam{shores[side].x,shores[side].y,shores[side].x,shores[side].y};
                        for (const auto& at : shoreClaims[side]) seam.Include(at.first,at.second);
                        const int halo = shoreReach+2;
                        auto joined = Crop(original,seam.left-halo,seam.top-halo,seam.right+halo,seam.bottom+halo);
                        for (const auto* edits : shoreEdits) if (edits) for (const auto& edit : *edits) {
                            const auto at = joined.cells.find(edit.at);
                            if (at != joined.cells.end()) at->second = edit.result;
                        }
                        for (const auto id : wet) {
                            const auto& step = arcs[id].piece;
                            PreviewCoastalImage(joined,arts[step.art].shape,step.p);
                        }
                        const auto proof = Check(joined);
                        if (std::any_of(proof.issues.begin(),proof.issues.end(),[&](const Issue& issue) {
                            return issue.hard && issue.code == "shore_water_side"
                                && issue.x >= seam.left-1 && issue.x <= seam.right+1
                                && issue.y >= seam.top-1 && issue.y <= seam.bottom+1;
                        })) {
                            ++unsupportedShoreFaces;
                            return false;
                        }
                    }
                    return true;
                };
                const auto& first = arcs[wet.front()];
                const auto& last = arcs[wet.back()];
                const auto dryFrameFits = [&](size_t id) {
                    const auto& arc = arcs[id];
                    if (arc.orientation != first.orientation) return false;
                    const auto& shape = arts[arc.piece.art].shape;
                    if (shape.kind == Kind::WaterCliff) return false;
                    const auto& p = arc.piece.p;
                    return (!enclosesCore || onDryReturn(shape,p,&projectedShore))
                        && CliffApronClearsShore(shape,p,dryShoreFrames)
                        && std::none_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& frame) {
                            const XY at{p.x+frame.x,p.y+frame.y};
                            return wetOccupied[angleIndex(at.first,at.second)] || shoreFrames.count(at);
                        });
                };
                const auto starts = routes.Outgoing(last.exitPort);
                const auto ends = routes.Incoming(first.entryPort);
                if (std::none_of(starts.begin(),starts.end(),[&](size_t id) {
                    return FitsCoastalJoint(arts,last,arcs[id]) && dryFrameFits(id);
                }) || std::none_of(ends.begin(),ends.end(),[&](size_t id) {
                    return FitsCoastalJoint(arts,arcs[id],first) && dryFrameFits(id);
                })) {
                    ++blockedMouths;
                    return false;
                }
                if (!reachesPlannedFrontage()) return false;
                // A locally fitted dry mate can still be boxed in by the
                // rest of the wet footprint. Reject unreachable sockets
                // before reserving them for the native return.
                ++checkedDryMouths;
                const auto parityChange = [&](size_t id) {
                    return enclosesCore ? int(arcs[id].crossesCore)
                        | ((ShoreSocketCrossings(arcs[id],shoreEnds[0],shoreEnds[1]) & shoreSocketsToKeep) << 1) : 0;
                };
                int startParity = 0;
                if (enclosesCore) for (const size_t id : wet) startParity ^= parityChange(id);
                const int requiredParity = int(enclosesCore);
                dryFits.assign(arcs.size(),Unknown);
                dryVisits.assign(arcs.size(),0);
                pendingDry.assign(1,{wet.back(),startParity});
                dryVisits[wet.back()] = 1u << startParity;
                bool reachesWithWrongSide = false;
                for (size_t cursor = 0; cursor < pendingDry.size(); ++cursor) {
                    const auto [arrival,parity] = pendingDry[cursor];
                    const auto& step = arcs[arrival];
                    if (step.exitPort == first.entryPort && FitsCoastalJoint(arts,step,first)) {
                        if (parity == requiredParity) return shoreFacesFit();
                        reachesWithWrongSide = true;
                    }
                    for (const auto id : routes.Outgoing(step.exitPort)) {
                        auto& fit = dryFits[id];
                        if (fit == Unknown) fit = dryFrameFits(id) ? Usable : Blocked;
                        if (fit != Usable || !FitsCoastalJoint(arts,step,arcs[id])) continue;
                        const int nextParity = parity ^ parityChange(id);
                        const uint8_t visited = uint8_t(1u << nextParity);
                        if (dryVisits[id]&visited) continue;
                        dryVisits[id] |= visited;
                        pendingDry.emplace_back(id,nextParity);
                    }
                }
                if (reachesWithWrongSide) ++wrongSideMouths;
                else ++disconnectedMouths;
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
                // Preserve the trial with its wet run still present. The final
                // map alone cannot show which dry socket was disconnected.
                constexpr auto dryGap = L"disconnected-dry-sockets";
                if (captureRiver && enclosesCore && !reachesWithWrongSide && !capturedStages.count(dryGap)) {
                    auto joined = original;
                    for (const auto& [at,cell] : projectedShore) joined.cells.at(at) = cell;
                    for (const auto id : wet) {
                        const auto& piece = arcs[id].piece;
                        PreviewCoastalImage(joined,arts[piece.art].shape,piece.p);
                    }
                    saveRiverCandidate(joined,dryGap);

                    std::vector<uint8_t> reverse(arcs.size());
                    std::vector<size_t> back{wet.front()};
                    for (size_t cursor = 0; cursor < back.size(); ++cursor) {
                        const auto& step = arcs[back[cursor]];
                        for (const auto id : routes.Incoming(step.entryPort)) {
                            if (reverse[id] || !dryFrameFits(id) || !FitsCoastalJoint(arts,arcs[id],step)) continue;
                            reverse[id] = true;
                            back.push_back(id);
                        }
                    }
                    std::vector<std::array<int,2>> reached(surfaces.size());
                    std::ofstream ports(riverCapturePath(dryGap,L"-ports.tsv").c_str());
                    ports << "id\tfrom\tto\ttile\tx\ty\tin\tout\tin-x\tin-y\tin-side\tin-dir"
                        "\tout-x\tout-y\tout-side\tout-dir\tin-material\tout-material\n";
                    for (size_t id = 0; id < arcs.size(); ++id) {
                        const bool from = dryVisits[id] != 0, to = reverse[id] != 0;
                        if (!from && !to) continue;
                        const auto& arc = arcs[id];
                        const auto& piece = arc.piece;
                        const auto& shape = arts[piece.art].shape;
                        ports << id << '\t' << from << '\t' << to << '\t' << shape.tile << '\t' << piece.p.x
                            << '\t' << piece.p.y << '\t' << arc.entryPort << '\t' << arc.exitPort
                            << '\t' << arc.entry.x << '\t' << arc.entry.y << '\t' << arc.entry.side << '\t' << arc.entry.dir
                            << '\t' << arc.exit.x << '\t' << arc.exit.y << '\t' << arc.exit.side << '\t' << arc.exit.dir
                            << '\t' << arc.inMaterial << '\t' << arc.outMaterial << '\n';
                        for (const auto& frame : shape.frames) {
                            const int index = indexAt({piece.p.x+frame.x,piece.p.y+frame.y});
                            reached[index][0] += from;
                            reached[index][1] += to;
                        }
                    }
                    std::ofstream output(riverCapturePath(dryGap,L".tsv").c_str());
                    output << "# from\t" << last.exit.x << '\t' << last.exit.y << "\tto\t" << first.entry.x << '\t' << first.entry.y << '\n';
                    output << "x\ty\tcrest\tsurface\triver-bed\twet-arc\tfrom\tto\n";
                    for (int y = top; y <= bottom; ++y) for (int x = left; x <= right; ++x) {
                        const auto index = indexAt({x,y});
                        output << x << '\t' << y << '\t' << int(wanted[index]) << '\t' << int(surfaces[index])
                            << '\t' << bool(fitFlags[index]&FitRiverBed) << '\t' << bool(wetOccupied[index])
                            << '\t' << reached[index][0] << '\t' << reached[index][1] << '\n';
                    }
                }
#endif
                return false;
            };
            if (planRiverJunctions) {
                timing.Begin(CoastRiverBankSearch);
                const auto wet = PlanRiverBankArcs(*contact,arts,arcs,routes,fitId,{left,top},fieldWidth,fieldHeight,
                    terminals,keepsRiverMouths);
                if (fitId) std::printf("RIVER-END-FIT id=%d blocked-mates=%d disconnected=%d wrong-side=%d short-shore=%d checked=%d wet-side=%d\n",
                    fitId,blockedMouths,disconnectedMouths,wrongSideMouths,shortRoutes,checkedDryMouths,unsupportedShoreFaces);
                if (wet.empty()) return 0;
                timing.Begin(CoastRecord);
                std::vector<XY> wetFrames;
                for (const auto id : wet) {
                    const auto& piece = arcs[id].piece;
                    const auto& shape = arts[piece.art].shape;
                    auto placement = piece.p;
                    placement.tile = shape.tile;
                    placement.complete = true;
                    contact->waterwardArc.emplace_back(placement,piece.in);
                    for (const auto& frame : shape.frames)
                        wetFrames.emplace_back(piece.p.x+frame.x,piece.p.y+frame.y);
                }
                return reserveRiverJunctions(arcs[wet.front()],arcs[wet.back()],wetFrames,terminals) ? 1 : 0;
            }
            int straightStarts = 0;
            if (bridgeBack || bridgeFront) {
                // A native bridgehead replaces five straight cliff cells.
                // Offer one run on the wet front where the river is within
                // span. The rear bank can then align its ordinary straight.
                const auto tangentAt = [&](XY at) { return contact->intoX ? at.second : at.first; };
                std::set<int> oppositeStations;
                std::multimap<int, XY> bridgeStarts;
                const auto opposite = std::find_if(existingBanks.begin(), existingBanks.end(),
                    [&](const Contact& bank) {
                        return contact->Opposes(bank) && bank.intoX == -contact->intoX && bank.intoY == -contact->intoY;
                    });
                if (opposite != existingBanks.end()) {
                    const auto hits = ReadRiverBankSections(original, *opposite);
                    for (const auto& section : opposite->riverSections)
                        if (hits.count(section.station))
                            oppositeStations.insert(contact->intoX ? section.center.second : section.center.first);
                    std::set<XY> straights;
                    for (const auto& wall : opposite->wall) {
                        const auto& shape = original.shapes.at(wall.tile);
                        if (shape.kind == (bridgeBack ? Kind::WaterCliff : Kind::Cliff)
                            && shape.slot == (bridgeBack ? frontSlot : backSlot)) straights.emplace(wall.x, wall.y);
                    }
                    for (const auto& at : straights) {
                        bool continuous = true;
                        for (int n = 1; n < 5 && continuous; ++n)
                            continuous = straights.count({at.first + (contact->intoX ? 0 : n),
                                at.second + (contact->intoX ? n : 0)}) != 0;
                        if (continuous) bridgeStarts.emplace(tangentAt(at), at);
                    }
                }
                const auto tangent = [&](const Port& p) { return contact->intoX ? p.y : p.x; };
                std::vector<Start> bridgeRoots;
                const auto enoughRoomForBridge = [&](XY anchor) {
                    const int dx = contact->intoX, dy = contact->intoY;
                    for (int lane = 1; lane <= 3; ++lane) for (int back = 1; back <= (bridgeBank ? bridgeRows : 2); ++back) {
                        const XY at{anchor.first-dx*back+std::abs(dy)*lane,anchor.second-dy*back+std::abs(dx)*lane};
                        if (!wantedAt(at)) return 0;
                    }
                    const auto aligned = bridgeStarts.equal_range(tangentAt(anchor));
                    for (auto site = aligned.first; site != aligned.second; ++site) {
                        const int span = (site->second.first-anchor.first)*dx + (site->second.second-anchor.second)*dy - 3;
                        if (span >= 1 && span <= MapGenWoodBridges::MaxOverlayCells) return 2;
                    }
                    if (!bridgeStarts.empty() && bridgeBank) return 0;
                    // A lake crossing reserves a relay chain and the other
                    // landing in the caller. Its far shore can be well
                    // beyond the span limit of a single deck.
                    if (intoLake) return 0;
                    bool acrossWater = false;
                    for (int depth = 1; depth <= MapGenWoodBridges::MaxOverlayCells + 2; ++depth) {
                        const XY next{anchor.first+dx*depth+2*std::abs(dy),anchor.second+dy*depth+2*std::abs(dx)};
                        if (RiverBedAt(original, next, datum)) acrossWater = true;
                        else if (acrossWater) return Surface(original, next, datum) == 1 ? 1 : 0;
                    }
                    return 0;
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
                        const auto anchor = contact->bridgeWall;
                        const int lane = tangentAt(at) - tangentAt(anchor);
                        const bool onPlannedWall = anchor.first >= 0 && lane >= 0 && lane < 5
                            && (contact->intoX ? at.first == anchor.first : at.second == anchor.second);
                        if (!onPlannedWall && (!RiverBedAt(original, low, datum) || bankDeviation(at.first, at.second, art) > 2
                            || (rearBank && !oppositeStations.empty() && !oppositeStations.count(tangent(arc.entry))))) break;
                        run.pieces.push_back(next);
                        run.score += arc.cost;
                        const int length = static_cast<int>(run.pieces.size());
                        if (rearBank && length >= 2) {
                            // The longest straight may end on a bend with no
                            // native shore joint. Offer its shorter prefixes too.
                            const int line = (std::min)(tangent(arcs[id].entry), tangent(arc.entry));
                            const int alignment = length == 5 && !bridgeBank && bridgeStarts.count(line) ? 350 : 0;
                            roots.push_back({run.score / length - 600 - 8 * length - alignment, run.pieces});
                            ++straightStarts;
                        }
                        if ((bridgeFront || bridgeBank) && length == 5) {
                            const auto& startAt = arcs[id].piece.p;
                            const XY anchor{(std::min)(at.first, startAt.x), (std::min)(at.second, startAt.y)};
                            const int room = enoughRoomForBridge(anchor);
                            const bool planned = anchor == contact->bridgeWall;
                            if (planned || room) {
                                const int adjustment = std::abs(anchor.first - contact->bridgeWall.first)
                                    + std::abs(anchor.second - contact->bridgeWall.second);
                                bridgeRoots.push_back({run.score / length - 600 - (planned ? 1800 - 80 * adjustment : room == 2 ? 850 : 0),
                                    run.pieces, planned || room == 2});
                            }
                            if (!rearBank) break;
                        }
                        const auto choices = routes.Outgoing(arc.exitPort);
                        const auto wall = std::find_if(choices.begin(), choices.end(), [&](size_t candidate) {
                            const auto& shape = arts[arcs[candidate].piece.art].shape;
                            return shape.kind == straightKind && shape.slot == straightSlot;
                        });
                        if (wall == choices.end()) break;
                        next = *wall;
                    }
                }
                std::stable_sort(bridgeRoots.begin(), bridgeRoots.end(), [](const Start& a, const Start& b) { return a.score < b.score; });
                std::set<int> offered;
                for (auto& root : bridgeRoots) {
                    const auto& a = arcs[root.pieces.front()].piece.p;
                    const auto& b = arcs[root.pieces.back()].piece.p;
                    const XY anchor{(std::min)(a.x,b.x), (std::min)(a.y,b.y)};
                    if (!offered.insert(tangentAt(anchor)).second) continue;
                    roots.push_back(std::move(root));
                    ++straightStarts;
                    if (offered.size() >= (bridgeBank ? 2u : 1u)) break;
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
            int targetDepth = 0;
            timing.Begin(CoastRootArcs);
            if (fixedWaterwardArc) {
                for (const auto at : desired) targetDepth = (std::max)(targetDepth, inlandDistance(at));
                targetDepth -= 3; // The cliff edge can move by its native footprint.
                roots.clear();
                const auto nativeSteps = [&](const auto& route) {
                    std::vector<size_t> ids;
                    ids.reserve(route.size());
                    for (const auto& [piece,input] : route) {
                        const auto at = std::tie(piece.y,piece.x);
                        // The graph is in row, column and catalogue order.
                        auto id = std::lower_bound(arcs.begin(),arcs.end(),at,[](const CoastalArc& arc,const auto& xy) {
                            return std::tie(arc.piece.p.y,arc.piece.p.x) < xy;
                        });
                        for (; id!=arcs.end() && std::tie(id->piece.p.y,id->piece.p.x)==at; ++id)
                            if (id->piece.in==input && arts[id->piece.art].shape.tile==piece.tile) break;
                        if (id==arcs.end() || std::tie(id->piece.p.y,id->piece.p.x)!=at) return std::vector<size_t>{};
                        ids.push_back(static_cast<size_t>(id-arcs.begin()));
                    }
                    return ids;
                };
                auto wet = nativeSteps(contact->waterwardArc);
                if (!wet.empty()) roots.push_back({0,std::move(wet)});
                DiagLog("PLATEAU-CONTACT reuse shore arc pieces=%zu fitted=%d", contact->waterwardArc.size(), !roots.empty());
            }
            std::map<XY, std::vector<int>> stationsByFrame;
            const int requiredBankSpan = (std::max)(MinimumBankLength, contact->bankSpan);
            if (contact->river >= 0 && requiredBankSpan >= LongBankLength)
                for (const auto& section : contact->riverSections)
                    for (int offset = 0; offset <= section.toBank + 3; ++offset)
                        stationsByFrame[StationPoint(section, offset)].push_back(section.station);
            // All roots on this footprint use the same arc-to-station
            // geometry. Store station IDs in one buffer to avoid a heap
            // allocation for every arc, including arcs that touch no station.
            constexpr size_t Unmeasured = (std::numeric_limits<size_t>::max)();
            std::vector<std::pair<size_t,size_t>> stationRanges;
            if (!stationsByFrame.empty()) stationRanges.resize(arcs.size(), {Unmeasured, 0});
            std::vector<int> arcStations;
            const auto addBankStations = [&](size_t id, std::set<int>& covered) {
                auto& [first, last] = stationRanges[id];
                if (first == Unmeasured) {
                    first = arcStations.size();
                    const auto& piece = arcs[id].piece;
                    for (const auto& frame : arts[piece.art].shape.frames) {
                        const auto stations = stationsByFrame.find({piece.p.x + frame.x, piece.p.y + frame.y});
                        if (stations != stationsByFrame.end())
                            arcStations.insert(arcStations.end(), stations->second.begin(), stations->second.end());
                    }
                    last = arcStations.size();
                }
                covered.insert(arcStations.begin() + first, arcStations.begin() + last);
            };
            // Reuse each arc's contribution to the inland contour across
            // every root and both directions of the return search.
            std::vector<int> returnProgress(arcs.size(),-1);
            const auto progressOf = [&](size_t id) {
                auto& progress = returnProgress[id];
                if (progress >= 0) return progress;
                const auto& arc = arcs[id];
                progress = arc.bankApproach | (contact->plannedInland.empty()
                    ? static_cast<int>(tracedBank ? inlandOfCore(arc) : inlandDistance({arc.exit.x, arc.exit.y}) >= targetDepth)
                    : extensionShoulder(arc.exit));
                return progress;
            };
            std::stable_sort(roots.begin(), roots.end(), [](const Start& a, const Start& b) { return a.score < b.score; });
            const bool needsLongBank = contact->bankSpan >= LongBankLength;
            const bool surveyLongBank = contact->river >= 0 && needsLongBank;
            // On a long bank, millions of return states can fail to close
            // even one ring. Spend more work when a root is producing rings;
            // otherwise let the caller try the next shoulder or a shorter
            // opening at the same water level.
            const int rootWorkLimit = 16000 + 480 * contact->bankSpan;
            const int drySearchLimit = 4 * rootWorkLimit;
            int workWithoutRing = 0;
            std::vector<uint8_t> crossesShoreRoom(arcs.size());
            bool knowsShoreRoom = false;
            // Keep exact port, material, ramp, inland progress and heading
            // as one key. Probing a contiguous table avoids allocating a
            // node for every alternative return in a long riverbank fit.
            CoastalReturnRuns byRun;
            const uint32_t headings = static_cast<uint32_t>(directionCatalogue.headings.size()+1);
            const int existingParityStates = keepShoreSocketsOutside ? 8 : 2;
            const int inlandCoreBit = encloseInlandCore ? existingParityStates : 0;
            const int parityStates = existingParityStates * (encloseInlandCore ? 2 : 1);
            const int progressStates = 8*parityStates;
            const uint32_t stride = 3*2*progressStates*headings;
            // A traced return carries at most three materials, a parity
            // bit for the core and the two remaining feature requirements.
            const int maxMaterial = tracedBank ? 2 : 0;
            constexpr int Unreachable = (std::numeric_limits<int>::max)();
            std::vector<int> costToGoal;
            std::vector<size_t> touchedCosts;
            struct ReturnArcState {
                unsigned root = 0;
                int8_t fits = -1;
                bool avoid = false;
                bool measured = false;
            };
            // Most candidate starts visit a small fraction of the same
            // native arc graph. Initialize each arc when a root reads it.
            std::vector<ReturnArcState> returnArcs(arcs.size());
            unsigned rootSerial = 0;
            // The second pass relaxes the forward direction style. It cannot
            // close a root the reverse guide proved has no native return.
            // Shore reservations only add costs to this reverse guide.
            std::vector<uint8_t> cannotClose(roots.size());
            std::array<std::vector<int>,2> returnComponents;
            int disconnectedRoots = 0;
            const auto tryAnotherFootprint = [&] {
                // The planner offers other widths and nearby stretches.
                // Repeatedly isolated terminals need a different footprint
                // when the native guide cannot reserve a shore corridor.
                constexpr int unreachableDraftsPerFootprint = 12;
                return intoLake && !fixedWaterwardArc && shoreRoom.Empty()
                    && unreachableShoreDrafts >= unreachableDraftsPerFootprint;
            };
            for (int pass = 0; pass < (needsLongBank && !fixedRiverJunctions ? 1 : 2)
                && !committed && !tryAnotherFootprint(); ++pass) {
                const bool limitDirections = pass == 0;
                // Keep the river's two fixed ends while the ordinary dry
                // profile provides sites for the full ramp catalogue.
                // On later passes a compact native grade can still be part
                // of a rim where the broader kit has no legal approaches.
                const bool fitNaturalRampFirst = fixedRiverJunctions && pass == 0 && config_.connectivity;
                if (fixedRiverJunctions && pass != 0 && config_.connectivity)
                    std::fill(cannotClose.begin(),cannotClose.end(),0);
                std::set<std::tuple<int, int, int, int, int>> tried;
                int rootAttempts = 0;
                for (size_t rootId = 0; rootId < roots.size(); ++rootId) {
                    if (tryAnotherFootprint() || (surveyLongBank && workWithoutRing >= drySearchLimit)) break;
                    const auto& root = roots[rootId];
                    const auto& first = arcs[root.pieces.front()];
                    const auto& lastArc = arcs[root.pieces.back()];
                    plannedBridgeApproach.clear();
                    plannedBridgeHead.clear();
                    if (root.bridge) {
                        const int x = (std::min)(first.piece.p.x,lastArc.piece.p.x);
                        const int y = (std::min)(first.piece.p.y,lastArc.piece.p.y);
                        const int dx = contact->intoX, dy = contact->intoY;
                        const int rows = bridgeRows > 0 ? bridgeRows : 2;
                        for (int row = 1; row <= rows; ++row) for (int lane = 1; lane <= 3; ++lane)
                            plannedBridgeApproach.emplace(x-dx*row+std::abs(dy)*lane,y-dy*row+std::abs(dx)*lane);
                        for (size_t id : root.pieces) {
                            const auto& wall = arcs[id].piece;
                            for (const auto& f : arts[wall.art].shape.frames) plannedBridgeHead.emplace(wall.p.x+f.x,wall.p.y+f.y);
                        }
                    }
                    if (!tried.emplace(first.entry.x, first.entry.y, first.entry.dir, lastArc.exit.x, lastArc.exit.y).second) continue;
                    timing.Begin(CoastReturnGuide);
                    const size_t goal = first.entryPort;
                    const auto byShoulder = [&](const Port& port) {
                        const auto gap = [&](const Port& cut) {
                            return std::abs(port.x - cut.x) + std::abs(port.y - cut.y);
                        };
                        return (std::min)(gap(first.entry), gap(lastArc.exit)) <= 3;
                    };
                    const double cut = angle(first.entry);
                    // The shared coast commit still requires a legal
                    // +2 grade when connectivity calls for one. It can fit a
                    // kit beside the closed dry return as well as on it.
                    const bool needsRamp = !fixedRiverJunctions && (rearBank || multipleBanks || narrowBank)
                        && config_.connectivity != 0;
                    const bool trackRamps = fixedRiverJunctions || needsRamp;
                    constexpr int CoreInside = 8;
                    // The dry return has to enclose the core with the wet
                    // arc. Its bends may cross the river's local normal in
                    // either direction. Use parity around the core to test
                    // enclosure without prescribing a dry cross section.
                    const int requiredProgress = (fixedRiverJunctions ? CoreInside :
                        (multipleBanks ? 7 : contact->plannedInland.empty() ? 1 : 3) | (tracedBank ? CoreInside : 0))
                        | (inlandCoreBit * CoreInside);
                    // Keep the native direction in the shortest-path state. A
                    // cheap straight return must never hide a legal varied one.
                    using State = std::tuple<size_t, int, bool, int, int, int>;
                    const auto runKey = [&](const State& state, size_t arrival) {
                        const auto [port,material,ramp,progress,heading,units] = state;
                        const uint32_t phase = ((material*2u+ramp)*progressStates+progress)*headings+(heading+1);
                        // Two pieces arriving at the same native port can
                        // leave different room for the next piece's footprint.
                        return uint64_t(fixedRiverJunctions ? arrival : port)*stride+phase;
                    };
                    int rootHeading=-1,rootUnits=0,prefixHeading=arcs[root.pieces.front()].heading,prefixUnits=0;
                    bool rootFits=true,prefix=true;
                    if (!limitDirections) prefixHeading = -1;
                    for(size_t id:root.pieces) {
                        if (!limitDirections) break;
                        const auto& arc=arcs[id];
                        rootUnits=arc.heading<0?0:arc.heading==rootHeading?rootUnits+1:1;
                        rootHeading=arc.heading;
                        if(rootUnits>MapGenPathStyle::NativeCliffDirectionLimit){rootFits=false;break;}
                        if(prefix && arc.heading==prefixHeading)++prefixUnits;else prefix=false;
                    }
                    if(!rootFits)continue;
                    // Long courses use the strict direction test and a fixed
                    // search budget. On a compact bank try more shore ends
                    // before discarding an otherwise valid coast.
                    const int rootLimit = needsLongBank ? 16 : limitDirections ? 8 : 32;
                    if (++rootAttempts > rootLimit) break;
                    if (cannotClose[rootId]) continue;
                    const std::vector<int>* returnComponent = nullptr;
                    if (roots.size() > 1
                        && std::all_of(root.pieces.begin(),root.pieces.end(),[&](size_t id) {
                            return arcs[id].orientation == first.orientation;
                        }) && std::adjacent_find(root.pieces.begin(),root.pieces.end(),[&](size_t a,size_t b) {
                            return arcs[a].exitPort != arcs[b].entryPort;
                        }) == root.pieces.end()) {
                        auto& component = returnComponents[first.orientation > 0];
                        if (component.empty()) component = routes.ReturnComponents(arcs,first.orientation);
                        if (component[first.entryPort] != component[lastArc.exitPort]) {
                            cannotClose[rootId] = 1;
                            ++disconnectedRoots;
                            continue;
                        }
                        returnComponent = &component;
                    }
                    // Many arcs share a native port. Its angle around this
                    // cut is independent of which return reaches it.
                    std::vector<double> portPhases(bend ? 0 : routes.size(), -1.0);
                    const auto phase = [&](size_t index, const Port& port) {
                        auto& cached = portPhases[index];
                        if (cached != -1.0) return cached;
                        double p = first.orientation * (angle(port) - cut);
                        if (p < -1e-9) p += turn;
                        if (p >= turn - 1e-9) p = 0;
                        return cached = p;
                    };
                    ++rootSerial;
                    const auto returnArc = [&](size_t id) -> ReturnArcState& {
                        auto& state = returnArcs[id];
                        if (state.root != rootSerial) state = ReturnArcState{rootSerial};
                        return state;
                    };
                    std::fill(occupied.begin(), occupied.end(), uint8_t{0});
                    const auto& anchor = first.piece.p;
                    Footprint rootFootprint{anchor.x, anchor.y, anchor.x, anchor.y};
                    for (const size_t id : root.pieces) {
                        const auto& piece = arcs[id].piece;
                        markOccupied(piece, true);
                        const auto& box = artFootprints[piece.art];
                        rootFootprint.Include(piece.p.x + box.left, piece.p.y + box.top);
                        rootFootprint.Include(piece.p.x + box.right, piece.p.y + box.bottom);
                    }
                    const bool hasFixedRamp = std::any_of(root.pieces.begin(), root.pieces.end(), [&](size_t id) {
                        return arts[arcs[id].piece.art].ramp;
                    });
                    std::vector<const CoastalArc*> rootJoints;
                    for (const auto id : root.pieces)
                        if (artHasShoreJoint[arcs[id].piece.art]) rootJoints.push_back(&arcs[id]);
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
                    const auto dryReturnDeviation = [&](const CoastalArc& arc) {
                        const auto distance = [&](const Port& port) {
                            const int a = dryPortDistance(port,lastArc.exit);
                            const int b = dryPortDistance(port,first.entry);
                            return (std::min)(a,b);
                        };
                        return distance(arc.entry)+distance(arc.exit);
                    };
                    const auto fitsReturn = [&](size_t id) {
                        auto& cached = returnArc(id).fits;
                        if (cached >= 0) return cached != 0;
                        const auto& arc = arcs[id];
                        const auto& art = arts[arc.piece.art];
                        const bool final = arc.exitPort == goal;
                        const auto sweepsAroundCut = [&] {
                            if (bend || fixedRiverJunctions) return true;
                            const double advance = (final ? turn : phase(arc.exitPort,arc.exit))
                                - phase(arc.entryPort,arc.entry);
                            return advance >= -.22 && advance <= .9;
                        };
                        const bool wetReturn = art.shape.kind == Kind::WaterCliff;
                        const bool fitsShore = !wetReturn || (!fixedRiverJunctions && !fixedWaterwardArc
                            && (!bend || art.shape.slot > 22 || (byShoulder(arc.entry) && byShoulder(arc.exit))));
                        const bool rampFits = !rearBank || !art.ramp
                            || (arc.piece.p.x - shoreAnchor.first) * contact->intoX
                                + (arc.piece.p.y - shoreAnchor.second) * contact->intoY <= -9;
                        // The graph already tested the fixed terrain. Only
                        // images touching the chosen root can now overlap it.
                        // The fixed root reaches the starting port from the
                        // goal. Any complete return forms a directed cycle
                        // with it, so every port must be in that component.
                        // Leave impossible branches out of the reverse guide.
                        const bool insideReturn = !returnComponent || ((*returnComponent)[arc.entryPort] == (*returnComponent)[goal]
                            && (*returnComponent)[arc.exitPort] == (*returnComponent)[goal]);
                        const bool followsDryRim = !fixedRiverJunctions || onDryReturn(art.shape,arc.piece.p);
                        const bool supported = arc.orientation == first.orientation && insideReturn && fitsShore && rampFits
                            && (!fitNaturalRampFirst || !art.ramp)
                            && followsDryRim
                            && sweepsAroundCut()
                            && (!rootFootprint.Intersects(artFootprints[arc.piece.art], arc.piece.p.x, arc.piece.p.y)
                                || fit(art, arc.piece.p.x, arc.piece.p.y))
                            && (plannedBridgeApproach.empty() || std::none_of(art.shape.frames.begin(),art.shape.frames.end(),
                                [&](const Frame& f) { return plannedBridgeApproach.count({arc.piece.p.x+f.x,arc.piece.p.y+f.y}) != 0; }));
                        cached = supported;
                        return supported;
                    };
                    std::vector<uint8_t> returnJointReachable;
                    if (fixedRiverJunctions) {
                        returnJointReachable.resize(arcs.size());
                        std::vector<size_t> pending;
                        const auto offer = [&](size_t id, const CoastalArc& next) {
                            if (returnJointReachable[id] || !fitsReturn(id) || !FitsCoastalJoint(arts,arcs[id],next)) return;
                            returnJointReachable[id] = 1;
                            pending.push_back(id);
                        };
                        for (const auto id : routes.Incoming(goal)) offer(id,first);
                        for (size_t i = 0; i < pending.size(); ++i) {
                            const auto& next = arcs[pending[i]];
                            for (const auto id : routes.Incoming(next.entryPort)) offer(id,next);
                        }
                    }
                    const auto fitsReturnJoint = [&](size_t id) {
                        return fixedRiverJunctions ? returnJointReachable[id] != 0 : fitsReturn(id);
                    };
                    if (tracedBank && lastArc.exitPort != goal) {
                        // The guide works with native ports. Before building
                        // it, make sure both fixed ends have at least one
                        // actual adjoining image, including the flank side
                        // and collision rules shared by the forward search.
                        const auto starts = routes.Outgoing(lastArc.exitPort);
                        const auto ends = routes.Incoming(goal);
                        const bool hasStart = std::any_of(starts.begin(),starts.end(),[&](size_t id) {
                            return fitsReturnJoint(id) && FitsCoastalJoint(arts,lastArc,arcs[id]);
                        });
                        const bool hasEnd = std::any_of(ends.begin(),ends.end(),[&](size_t id) {
                            return fitsReturnJoint(id) && FitsCoastalJoint(arts,arcs[id],first);
                        });
                        if (!hasStart || !hasEnd) {
                            if (fitId && fixedRiverJunctions) {
                                std::printf("RIVER-RETURN id=%d dry-ends-disconnected start=%d,%d:%d end=%d,%d:%d\n",
                                    fitId,lastArc.exit.x,lastArc.exit.y,hasStart,first.entry.x,first.entry.y,hasEnd);
                                const auto reportMate = [&](size_t id, bool starting) {
                                    const auto& arc = arcs[id];
                                    const auto& p = arc.piece.p;
                                    const auto& shape = arts[arc.piece.art].shape;
                                    if (shape.kind != Kind::Cliff || arc.orientation != first.orientation
                                        || !(starting ? FitsCoastalJoint(arts,lastArc,arc) : FitsCoastalJoint(arts,arc,first))) return;
                                    std::printf("RIVER-DRY-SOCKET id=%d end=%s image=%d,%d,%d usable=%d reaches=%d",
                                        fitId,starting ? "start" : "finish",p.x,p.y,shape.tile,
                                        fitsReturn(id),fitsReturnJoint(id));
                                    for (const auto& f : shape.frames) {
                                        const XY at{p.x+f.x,p.y+f.y};
                                        const int index = indexAt(at);
                                        if (index >= 0 && !dryGround[index])
                                            std::printf(" wet=%d,%d:%d/%d",at.first,at.second,int(surfaces[index]),fitWetAt(at));
                                    }
                                    std::putchar('\n');
                                };
                                if (!hasStart) for (const size_t id : starts) reportMate(id,true);
                                if (!hasEnd) for (const size_t id : ends) reportMate(id,false);
                            }
                            cannotClose[rootId] = 1;
                            continue;
                        }
                    }
                    const auto baseArcCost = [&](size_t id) {
                        const auto& arc = arcs[id];
                        const int rimError = fixedRiverJunctions ? dryReturnDeviation(arc) : 0;
                        return arc.cost + 48*rimError + (arts[arc.piece.art].ramp ? 170 : 0);
                    };
                    const auto arcCost = [&](size_t id) {
                        return baseArcCost(id) + (crossesShoreRoom[id] ? 600 : 0);
                    };
                    // A fusion must keep both plateaus inside the ring.
                    // A path that cuts one off cannot claim the same search
                    // state as a path that keeps their floors together.
                    const auto parityChange = [inlandCoreBit](const CoastalArc& arc) {
                        return int(arc.crossesCore) | (arc.crossesShoreSockets << 1)
                            | (arc.crossesInlandCore ? inlandCoreBit : 0);
                    };
                    int startingProgress = !fixedWaterwardArc && !tracedBank;
                    for (const auto id : root.pieces) {
                        startingProgress |= arcs[id].bankApproach;
                        startingProgress ^= parityChange(arcs[id])*CoreInside;
                    }
                    // A return needs every outstanding inland shoulder,
                    // including the second arm at a bend or fork. A port
                    // that can reach only one arm cannot close this ring.
                    const int inlandMask = (requiredProgress % CoreInside) & ~startingProgress;
                    int rampBit = 1;
                    while (rampBit <= inlandMask) rampBit <<= 1;
                    const int rampMask = needsRamp && !hasFixedRamp ? rampBit : 0;
                    const auto missing = [&](int progress, bool hasRamp) {
                        return (inlandMask & ~progress) | (hasRamp ? 0 : rampMask);
                    };
                    // Index the small set of states each port can reach.
                    // Ordinary returns carry no material or parity state.
                    const int featureStates = rampBit + rampMask;
                    const int statesPerPort = tracedBank ? 3*parityStates*featureStates : featureStates;
                    const auto returnIndex = [&](size_t port, int material, int parity, int features) {
                        const int mode = tracedBank ? material*parityStates+parity : 0;
                        return port*statesPerPort + mode*featureStates + features;
                    };
                    // The lazy reverse guide rarely reaches every port
                    // and feature combination. Clear the entries written
                    // by the last root, even when the new index layout
                    // uses fewer feature bits.
                    for (const size_t at : touchedCosts) costToGoal[at] = Unreachable;
                    touchedCosts.clear();
                    if (const size_t size = routes.size()*statesPerPort; size > costToGoal.size())
                        costToGoal.resize(size,Unreachable);
                    MapGenPaths::DistanceQueue returnOpen;
                    const auto offerReturn = [&](size_t at,int cost) {
                        auto& known = costToGoal[at];
                        if (known <= cost) return;
                        if (known == Unreachable) touchedCosts.push_back(at);
                        known = cost;
                        returnOpen.Push(cost,static_cast<uint32_t>(at));
                    };
                    std::set<int> possibleBankStations;
                    if (!stationsByFrame.empty())
                        for (size_t id : root.pieces) addBankStations(id, possibleBankStations);
                    const auto enoughStations = [&] {
                        return possibleBankStations.size() >= static_cast<size_t>(requiredBankSpan)
                            && BankSpan(*contact, possibleBankStations) >= requiredBankSpan;
                    };
                    bool needsStations = !stationsByFrame.empty() && !enoughStations();
                    // A rejected ring can reserve new shore space. Keep
                    // this guide on the root's original costs, still a
                    // lower bound for the stricter retry.
                    const bool guideIncludesShoreRoom = knowsShoreRoom;
                    for (int material = 0; material <= maxMaterial; ++material) {
                        if (tracedBank && !materialFits(material, entryMaterial)) continue;
                        offerReturn(returnIndex(goal,material,requiredProgress/CoreInside,0),0);
                    }
                    const auto settleReturn = [&] {
                        int distance;
                        uint32_t stateIndex;
                        do {
                            if (returnOpen.empty()) return false;
                            std::tie(distance,stateIndex) = returnOpen.Pop();
                        } while (costToGoal[stateIndex] != distance);
                        // Frontier entries hold tentative costs. Use the
                        // complement of a nonnegative cost to mark an exact
                        // distance in the same array once Dijkstra settles it.
                        costToGoal[stateIndex] = ~distance;
                        const int required = static_cast<int>(stateIndex%featureStates);
                        const int mode = tracedBank ? static_cast<int>((stateIndex%statesPerPort)/featureStates) : 0;
                        const int output = mode/parityStates;
                        const int parity = mode%parityStates;
                        const auto incoming = routes.Incoming(stateIndex/statesPerPort);
                        for (const size_t id : incoming) {
                            const auto& arc = arcs[id];
                            const auto& art = arts[arc.piece.art];
                            const bool sharedFront = art.shape.kind == Kind::Cliff && art.shape.slot == 34;
                            if ((tracedBank && !sharedFront && arc.outMaterial != output) || !fitsReturnJoint(id)) continue;
                            const int cost = distance + (guideIncludesShoreRoom ? arcCost(id) : baseArcCost(id));
                            const int gainedInland = inlandMask ? progressOf(id) & inlandMask : 0;
                            const int granted = (gainedInland | (art.ramp ? rampMask : 0)) & ~required;
                            for (int input = sharedFront ? output : 0; input <= (sharedFront ? output : maxMaterial); ++input) {
                                if (tracedBank && (!materialFits(arc.inMaterial, input) || (input == 2 && art.ramp))) continue;
                                if (needsStations && !returnArc(id).measured) {
                                    returnArc(id).measured = true;
                                    const auto previous = possibleBankStations.size();
                                    addBankStations(id, possibleBankStations);
                                    if (possibleBankStations.size() != previous && enoughStations()) needsStations = false;
                                }
                                // The arc can supply any subset of its
                                // features to a prefix that still needs them.
                                for (int gain = granted;; gain = (gain - 1) & granted) {
                                    const auto entry = returnIndex(arc.entryPort,input,parity ^ parityChange(arc),required | gain);
                                    offerReturn(entry,cost);
                                    if (!gain) break;
                                }
                            }
                        }
                        return true;
                    };
                    // The union of the fixed shore arc and every usable
                    // return is an upper bound on the contact's real length.
                    // Once it covers the required span, additional stations
                    // cannot affect the decision.
                    while (needsStations && settleReturn()) {}
                    if (needsStations) {
                        if (fitId && fixedRiverJunctions) std::printf("RIVER-RETURN id=%d frontage=%d required=%d\n",
                            fitId,BankSpan(*contact,possibleBankStations),requiredBankSpan);
                        cannotClose[rootId] = 1;
                        continue;
                    }
                    const auto returnCost = [&](size_t at) {
                        if (costToGoal[at] >= 0 && !returnOpen.empty()) {
                            // The forward search visits a fraction of these
                            // ports on good returns. Continue the reverse
                            // guide only until the requested cost is exact.
                            CoastTiming::Step guideTiming(timing, CoastReturnGuide);
                            while (costToGoal[at] >= 0 && settleReturn()) {}
                        }
                        return costToGoal[at] < 0 ? ~costToGoal[at] : Unreachable;
                    };
                    const int rootReturn = returnCost(returnIndex(lastArc.exitPort,rootMaterial,
                        startingProgress/CoreInside,missing(startingProgress,hasFixedRamp)));
                    if (rootReturn == Unreachable) {
                        if (fitId && fixedRiverJunctions) std::printf("RIVER-RETURN id=%d unreachable core-parity=%d\n",
                            fitId,(startingProgress & CoreInside) != 0);
                        cannotClose[rootId] = 1;
                        continue;
                    }
                    bool reserveShoreOnRetry = false;
                    int rootWork = 0;
                    for (int attempt = 0; attempt < 3 && !committed; ++attempt) {
                        const bool reserveShore = reserveShoreOnRetry;
                        reserveShoreOnRetry = false;
                        CoastTiming::Step returnTiming(timing, CoastReturnSearch);
                        const State start{lastArc.exitPort, rootMaterial, trackRamps && hasFixedRamp,
                            startingProgress, rootHeading, rootUnits};
                        constexpr size_t NoVisit = CoastalReturnRuns::NoVisit;
                        struct Arrival { int cost; size_t parent, arc; int depth; };
                        std::vector<Arrival> visits{{0,NoVisit,root.pieces.back(),0}};
                        byRun.Clear();
                        byRun.Get(runKey(start,root.pieces.back()))[rootUnits] = 0;
                        const auto noDearer = [&](const CoastalReturnRuns::RunSlots& slots,int end,int cost) {
                            return std::any_of(slots.begin(),slots.begin()+end,[&](size_t id) {
                                return id != NoVisit && visits[id].cost <= cost;
                            });
                        };
                        // Paths in the frontier share immutable ancestors.
                        // Switch the scratch occupancy at their last common
                        // ancestor, keeping the shared TMP subtiles in place.
                        std::vector<size_t> returnOccupied(surfaces.size());
                        size_t markedVisit = 0;
                        std::vector<size_t> markSuffix;
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
                        size_t expandedPathPieces = 0, changedPathPieces = 0;
#endif
                        std::vector<const CoastalArc*> returnJoints;
                        const auto markReturnPiece = [&](size_t cursor, bool add) {
                            const auto& arc = arcs[visits[cursor].arc];
                            const auto& piece = arc.piece;
                            const auto& art = arts[piece.art];
                            const auto track = [&](auto& pieces) {
                                if (add) pieces.push_back(&arc);
                                else pieces.pop_back();
                            };
                            if (artHasShoreJoint[piece.art]) track(returnJoints);
                            const int at = angleIndex(piece.p.x,piece.p.y);
                            for (const auto& frame : art.shape.frames)
                                returnOccupied[at+frame.x+fieldWidth*frame.y] = add ? cursor : 0;
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
                            ++changedPathPieces;
#endif
                        };
                        const auto indexReturnPath = [&](size_t visit) {
                            if (visit == markedVisit) return;
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
                            expandedPathPieces += visits[visit].depth;
#endif
                            SwitchCoastalTrace(visits,markedVisit,visit,markSuffix,markReturnPiece);
                        };
                        const auto dryPathClear = [&](size_t cursor, const CoastalArc& arc) {
                            indexReturnPath(cursor);
                            const auto& candidate = arts[arc.piece.art];
                            const int at = angleIndex(arc.piece.p.x,arc.piece.p.y);
                            return std::none_of(candidate.shape.frames.begin(),candidate.shape.frames.end(),
                                [&](const Frame& frame) { return returnOccupied[at+frame.x+fieldWidth*frame.y] != 0; });
                        };
                        const auto keepsShoreJoints = [&](const CoastalArc& step) {
                            const auto visitPath = [&](const auto& visit) {
                                if (!visit(step)) return false;
                                for (size_t id : root.pieces) if (!visit(arcs[id])) return false;
                                for (size_t cursor=markedVisit;cursor!=0;cursor=visits[cursor].parent)
                                    if (!visit(arcs[visits[cursor].arc])) return false;
                                return true;
                            };
                            const auto reachesShore = [&](const CoastalArc& arc, const Port& end) {
                                const auto& p = arc.piece.p;
                                const auto& extent = artFootprints[arc.piece.art];
                                const int x = end.x-p.x, y = end.y-p.y;
                                const int reach = shoreReach+1;
                                if (x+reach < extent.left || x-reach > extent.right
                                    || y+reach < extent.top || y-reach > extent.bottom) return false;
                                const auto& frames = arts[arc.piece.art].shape.frames;
                                return std::any_of(frames.begin(), frames.end(), [&](const Frame& f) {
                                    return std::abs(p.x + f.x - end.x) <= shoreReach + 1
                                        && std::abs(p.y + f.y - end.y) <= shoreReach + 1;
                                });
                            };
                            // Keep a complete shore image available at each
                            // transition as the returning cliff consumes land.
                            const auto keepsJoint = [&](const CoastalArc& joint) {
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
                            };
                            // Dry wall steps have no shore port of their
                            // own. Only check real joints in the path that
                            // this next footprint can cover.
                            if (artHasShoreJoint[step.piece.art] && !keepsJoint(step)) return false;
                            const auto checkJoint = [&](const CoastalArc* arc) { return keepsJoint(*arc); };
                            return std::all_of(rootJoints.begin(),rootJoints.end(),checkJoint)
                                && std::all_of(returnJoints.rbegin(),returnJoints.rend(),checkJoint);
                        };
                        struct Node { int priority; State state; int cost; size_t visit; };
                        const auto later = [](const Node& a, const Node& b) {
                            return std::tie(a.priority, a.state) > std::tie(b.priority, b.state);
                        };
                        std::priority_queue<Node, std::vector<Node>, decltype(later)> pending(later);
                        pending.push({rootReturn,start,0,0});
                        size_t last = NoVisit;
                        bool closed = false;
                        size_t nearMouth = 0, incompatible = 0, overlapping = 0, blockingShore = 0;
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
                        int nearestBlockedCost = Unreachable;
                        size_t nearestBlockedTrace = NoVisit;
                        size_t nearestBlockedArc = NoVisit, nearestOwnerVisit = NoVisit;
                        XY nearestBlockedCell{};
#endif
                        while (!pending.empty()) {
                            const auto current = pending.top();
                            pending.pop();
                            const auto& state = current.state;
                            const auto arrival = visits[current.visit];
                            const int currentCost = arrival.cost;
                            if (currentCost != current.cost) continue;
                            const auto& slots = *byRun.Find(runKey(state,arrival.arc));
                            const int units = std::get<5>(state);
                            if (slots[units] != current.visit || noDearer(slots,units,currentCost)) continue;
                            if (surveyLongBank && (++rootWork > rootWorkLimit || ++workWithoutRing > drySearchLimit)) break;
                            const auto& port = std::get<0>(state);
                            nearMouth += port == goal;
                            const int material = std::get<1>(state);
                            const bool hasRamp = std::get<2>(state);
                            const int inlandProgress = std::get<3>(state);
                            if (port == goal && materialFits(material, entryMaterial) && (!needsRamp || hasRamp) && inlandProgress == requiredProgress
                                && (prefixHeading<0 || std::get<4>(state)!=prefixHeading
                                    || std::get<5>(state)+prefixUnits<=MapGenPathStyle::NativeCliffDirectionLimit)) {
                                last = current.visit;
                                closed = true;
                                break;
                            }
                            for (const size_t id : routes.Outgoing(port)) {
                                if (returnArc(id).avoid || (reserveShore && crossesShoreRoom[id]) || !fitsReturnJoint(id)) continue;
                                const auto& arc = arcs[id];
                                const size_t target = arc.exitPort;
                                if (!materialFits(arc.inMaterial, material)) continue;
                                const bool final = target == goal;
                                const auto& art = arts[arc.piece.art];
                                if ((rearBank || fixedRiverJunctions) && art.ramp && hasRamp) continue;
                                // C34 is the shared front corner. It transmits
                                // the previous visible wall material; it does not
                                // switch ordinary rock to the water face texture.
                                const bool sharedFront = art.shape.kind == Kind::Cliff && art.shape.slot == 34;
                                const int outgoing = sharedFront ? material : arc.outMaterial;
                                if (material == 2 && art.ramp) continue;
                                const int progress = (inlandProgress ^ (parityChange(arc)*CoreInside))
                                    | (fixedRiverJunctions ? 0 : progressOf(id));
                                const bool nowHasRamp = trackRamps && (hasRamp || art.ramp);
                                const int heading = limitDirections ? arc.heading : -1;
                                const int runUnits = heading < 0 ? 0 : heading == std::get<4>(state)
                                    ? std::get<5>(state)+1 : 1;
                                if (runUnits > MapGenPathStyle::NativeCliffDirectionLimit) continue;
                                const State to{target, outgoing, nowHasRamp, progress, heading, runUnits};
                                const int cost = currentCost + arcCost(id);
                                // At the same native port, a shorter run with no
                                // greater cost permits every continuation of a
                                // longer one. Keep only this small Pareto frontier.
                                const auto key = runKey(to,id);
                                auto* known = byRun.Find(key);
                                if (known && noDearer(*known,runUnits+1,cost)) continue;
                                // The reverse guide settles native ports on demand. Extend it
                                // only for an arrival that can enter the forward frontier.
                                const int remainingCost = returnCost(returnIndex(target,outgoing,
                                    progress/CoreInside,missing(progress,nowHasRamp)));
                                if (remainingCost == Unreachable) continue;
                                // The solver keeps one arrival at each state.
                                // Inspect history only after the cost test.
                                if (tracedBank) {
                                    if (!FitsCoastalJoint(arts,arcs[arrival.arc],arc) || (final && !FitsCoastalJoint(arts,arc,first))) {
                                        ++incompatible;
                                        continue;
                                    }
                                    if (!dryPathClear(current.visit,arc)) {
                                        ++overlapping;
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
                                        if (captureRiver && remainingCost < nearestBlockedCost) {
                                            const auto& p = arc.piece.p;
                                            for (const auto& frame : art.shape.frames) {
                                                const XY at{p.x+frame.x,p.y+frame.y};
                                                const int cell = angleIndex(at.first,at.second);
                                                if (!returnOccupied[cell]) continue;
                                                nearestBlockedCost = remainingCost;
                                                nearestBlockedTrace = current.visit;
                                                nearestBlockedArc = id;
                                                nearestOwnerVisit = returnOccupied[cell];
                                                nearestBlockedCell = at;
                                                break;
                                            }
                                        }
#endif
                                        continue;
                                    }
                                    if (!keepsShoreJoints(arc)) {
                                        ++blockingShore;
                                        continue;
                                    }
                                }
                                auto& slot = (known ? *known : byRun.Get(key))[runUnits];
                                // Other paths can still refer to the old
                                // arrival. Its occupied frames must stay fixed.
                                slot = visits.size();
                                visits.push_back({cost,current.visit,id,arrival.depth+1});
                                pending.push({cost+remainingCost,to,cost,slot});
                            }
                        }
                        totalWork += static_cast<int>(visits.size());
                        if (fitId && fixedRiverJunctions && !closed)
                            std::printf("RIVER-TAIL id=%d strict=%d cost=%d visits=%zu goal=%zu joint=%zu overlap=%zu shore=%zu\n",
                                fitId,limitDirections,rootReturn,visits.size(),nearMouth,incompatible,overlapping,blockingShore);
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
                        if (fitId && fixedRiverJunctions && MapGenTiming::DetailEnabled())
                            std::printf("RIVER-TAIL-OCCUPANCY id=%d strict=%d full=%zu changed=%zu\n",
                                fitId,limitDirections,expandedPathPieces,changedPathPieces);
                        if (!closed && nearestBlockedTrace != NoVisit) {
                            const auto& owner = arcs[visits[nearestOwnerVisit].arc];
                            const auto& blocked = arcs[nearestBlockedArc];
                            size_t between = 0;
                            for (size_t cursor = nearestBlockedTrace; cursor != nearestOwnerVisit; cursor = visits[cursor].parent)
                                ++between;
                            std::printf("RIVER-TAIL-BLOCK id=%d strict=%d overlap=%d,%d remaining=%d "
                                "owner=%d,%d:%d blocked=%d,%d:%d between=%zu\n",
                                fitId,limitDirections,nearestBlockedCell.first,nearestBlockedCell.second,nearestBlockedCost,
                                owner.piece.p.x,owner.piece.p.y,arts[owner.piece.art].shape.tile,
                                blocked.piece.p.x,blocked.piece.p.y,arts[blocked.piece.art].shape.tile,between);
                            auto attempt = original;
                            const auto stamp = [&](size_t id) {
                                const auto& p = arcs[id].piece.p;
                                const auto& shape = arts[arcs[id].piece.art].shape;
                                for (const auto& frame : shape.frames) {
                                    auto& cell = attempt.cells.at({p.x+frame.x,p.y+frame.y});
                                    cell.tile = shape.tile;
                                    cell.sub = frame.sub;
                                    cell.level = datum+frame.z;
                                    cell.ramp = frame.ramp;
                                    cell.sand = false;
                                }
                            };
                            for (const auto id : root.pieces) stamp(id);
                            for (size_t cursor = nearestBlockedTrace; cursor != 0; cursor = visits[cursor].parent)
                                stamp(visits[cursor].arc);
                            saveRiverCandidate(attempt,limitDirections ? L"strict-return-overlap" : L"return-overlap");
                            stamp(nearestBlockedArc);
                            saveRiverCandidate(attempt,limitDirections ? L"strict-return-overlap-attempt" : L"return-overlap-attempt");
                        }
#endif
                        if (bend && !closed && s_bDiagLogEnabled) {
                            int goalStates = 0, inlandStates = 0, farthest = 0;
                            for (const auto& [key,slots] : byRun.Entries()) {
                                const auto index = static_cast<size_t>(key/stride);
                                const auto port = fixedRiverJunctions ? arcs[index].exitPort : index;
                                const auto progress = static_cast<int>((key%stride)/headings)%progressStates;
                                const int reached = static_cast<int>(std::count_if(slots.begin(),slots.end(),
                                    [&](size_t id) { return id != NoVisit; }));
                                if (port == goal) goalStates += reached;
                                if (progress == requiredProgress) inlandStates += reached;
                                const auto& at = routes.KeyAt(port);
                                farthest = (std::max)(farthest, inlandDistance({std::get<0>(at), std::get<1>(at)}));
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
                        for (size_t cursor = last; cursor != 0; cursor = visits[cursor].parent)
                            tail.push_back(visits[cursor].arc);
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
                                returnArc(id).avoid = true;
                                break;
                            }
                            path.push_back(q);
                        }
                        if (path.size() != ring.size()) continue;
                        workWithoutRing = 0;
                        maxDepth = (std::max)(maxDepth, static_cast<int>(ring.size()));
                        toeReservation.clear();
                        // JoinCoast may clear an adjacent shore owner after
                        // stamping the ring. Retain the fixed shore's wet side
                        // in the same clearance rules as the cliff toes.
                        for (const auto& [at,level] : fixedRiverShoreWaterSides)
                            if (level == datum) toeReservation.insert(at);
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
                            if (rejectedShorePorts.empty() || returnArc(id).avoid) return false;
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
                            return kind == Kind::WaterCliff && arts[arcs[id].piece.art].shape.slot > 22 && !returnArc(id).avoid;
                        });
                        returnArc(joint != tail.end() ? *joint : tail[tail.size() / 2]).avoid = true;
                    }
                    if (committed) break;
                }
            }
            DiagLog("PLATEAU-CONTACT routes=%zu roots=%zu straight=%d visits=%d loops=%d max-area=%d floor=%d join=%d audit=%d access=%d accepted=%d",
                arcs.size(), roots.size(), straightStarts, totalWork, loops, maxFloor, badFloor, badJoin, badAudit, badAccess, committed);
            if (fitId) std::printf("COAST-WORK id=%d arcs=%zu roots=%zu states=%d rings=%d shore_calls=%d "
                "failed_floor=%d failed_shore=%d failed_draft=%d failed_commit=%d blocked_shore=%d early_short_bank=%d accepted=%d bad_wet_joint=%d disconnected_roots=%d\n",
                fitId, arcs.size(), roots.size(), totalWork, loops, joinCalls, badFloor, badJoin, badAudit, badAccess,
                blockedShoreDrafts, insufficientBankSpan, committed, blockedWetJoints, disconnectedRoots);
            if (countContactWork) {
                draftShoreWork.Report(fitId, "draft");
                wetRepairWork.Report(fitId, "wet-repair");
            }
            return built;
        }
        bool frontRampSeed=false;
        const bool encloseCore = islandTarget || bridgeAnchor;
        constexpr double fullTurn = 6.283185307179586;
        int coreWinding = 0;
        const auto computeCoreAngle = [&](const Port& at) {
            return std::atan2(at.y + .5 * DY[at.dir] - contourCore.second, at.x + .5 * DX[at.dir] - contourCore.first);
        };
        std::vector<std::array<double, 4>> coreAngles;
        if (encloseCore) {
            coreAngles.resize(surfaces.size());
            for (int y = top; y <= bottom; ++y) for (int x = left; x <= right; ++x)
                for (int dir = 0; dir < 4; ++dir)
                    coreAngles[indexAt({x, y})][dir] = computeCoreAngle({x, y, dir});
        }
        const auto coreAngle = [&](const Port& at) {
            const int index = indexAt({at.x, at.y});
            return index >= 0 ? coreAngles[index][at.dir] : computeCoreAngle(at);
        };
        const auto coreAdvance = [&](const Piece& piece) {
            const auto& art = arts[piece.art];
            const auto in = At(piece.p, art.shape.ports[piece.in]);
            const auto out = At(piece.p, art.shape.ports[piece.in ^ 1]);
            return coreWinding * std::remainder(coreAngle(out) - coreAngle(in), fullTurn);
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
            if(KeyOf(at)==KeyOf(start) && path.size()>=8 && (!encloseCore || swept > fullTurn - .1)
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
                const double advance = encloseCore ? coreAdvance(nextPiece) : 0;
                const double nextSweep = swept + advance;
                if (encloseCore && (advance < (islandTarget ? -.38 : -.63) || nextSweep < -.45 || nextSweep > fullTurn + .45)) continue;
                int mismatch=0;for(const auto& f:a.shape.frames)if(!a.ramp || f.z==0 || f.z==4)mismatch+=wantedAt({ax+f.x,ay+f.y})!=(f.z>0);
                const int dist=distanceToOutline({ax+out.x,ay+out.y});
                const int contourLimit=islandTarget && (frontRampSeed || RampSide(arts[path.front().art])==1)?6:3;
                if(dist>contourLimit)continue;
                int rank=mismatch*65+portMismatch(a,ax,ay)*110+dist*35+static_cast<int>(CoordHash(ax,ay,seed+a.shape.slot)%23);
                if (encloseCore) {
                    const auto next=Across(At({ax,ay,0,datum,true},out));
                    const int close=std::abs(next.x-start.x)+std::abs(next.y-start.y);
                    // The contour must enclose the usable upper floor.
                    // A nearby return early in the walk only closes a
                    // narrow strip next to the ramp.
                    if (swept > 4.5) rank += close * 18;
                    rank -= static_cast<int>(advance * 440);
                }
                if(islandTarget) {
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
#if RMG_DEV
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
#endif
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
                    if (encloseCore) {
                        if (n == 0) coreWinding = winding;
                        swept += coreAdvance(piece);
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
    struct ApproachGuard {
        RandomMapGenerator& map;
        ~ApproachGuard() {
            if (map.protectInlandShoreApproaches_) map.connectionRefineValid_[1] = false;
            map.protectInlandShoreApproaches_ = false;
        }
    } guard{*this};
    protectInlandShoreApproaches_ = NeedsInlandConnections() && requiredIslandBridges_.connected
        && !islandBridgeReservations_.empty();
    const bool styleEarly = broadLake_ || !sourceIslandLabels_.empty() || !riverCourses_.empty();
    PrepareRiverShoreStyle();
    const std::set<int> outlines(naturalShoreCodes_.begin(), naturalShoreCodes_.end());
    naturalShoreCodes_.clear();
    for (int code : outlines)
        VaryNaturalShore(code);
    timing.Mark("vary-lake-outlines");
    RepairCoastalContacts();
    timing.Mark("repair-coastal-contacts");
    if (outlines.empty() && !styleEarly) return;

    // Close initial sea banks as well as river and lake openings. The
    // engineered road survey needs actual joined shore art before it can
    // reserve a bridgehead on either shore.
    // Validate the assembled map before handing unresolved issues to the
    // general repair used by the later native cliff/shore stage.
    auto original = CaptureTerrainConnections();
    auto coast = Check(original);
    if (coast.Count("shore_port")) {
        auto joined = original;
        RepairLocalShoreJoins(joined, coast, config_.mapRngSeed);
        auto after = Check(joined);
        if (after.HardErrors() < coast.HardErrors()
            && PreservesHardConstraints(original, joined, coast, after) && WaterLandformsIntact(joined)
            && ApplyTerrainConnectionChanges(joined)) {
            original = std::move(joined);
            coast = std::move(after);
        }
    }
    if (coast.HardErrors()) {
        // Shore pieces at a defective join are fitted inside their native
        // footprint windows. Prove accepted windows against the whole map
        // once each, rather than checking unrelated terrain on every trial.
        coast=RepairTerrainConnections(256, 8, RepairScope::Shores, true).after;
        if (UsesIslandWaterLayout(config_.landType) && styleEarly && !coast.HardErrors())
            original=CaptureTerrainConnections();
    }
    timing.Mark("close-initial-shore-joins");

    // Island cliff and bridge candidates are measured against this shore.
    // Establish its base shape before those planners choose footprints.
    if (UsesIslandWaterLayout(config_.landType) && styleEarly
        && !coast.HardErrors() && !ShoreStyleRuns(original,coast).empty()) {
        RefineConnectedTiles(true,false,0,true,true);
        timing.Mark("style-initial-shores");
    }

    if (riverFallWitness_.low >= 0 && !waterfallApron_.empty() && !decorativeTerrain_.empty()) {
        // Refit the dry terrace against the settled lower coast.
        // A shore moved since the waterfall survey can now occupy the
        // wall's foot. Keep the authored mouths, wet cells and routes fixed.
        const int side = size_.workSide;
        const auto editableGround = [&](XY at, const MapCell* cell) {
            if (!cell || (!IsPlaceholderTile(cell) && !IsGreenGroundTile(cell)) || cell->SlopeIndex
                || cell->OverlayTypeIndex >= 0 || (cell->AltFlags & AltCellFlags_ContainsBuilding)) return false;
            const size_t mark = at.first + side * at.second;
            return !(decorativeTerrain_[mark] & 8) && !IsReservedTerrainCorridor(at.first, at.second)
                && !highwayTerrainReservation_.count(at);
        };
        const auto editableBank = [&](XY at, const MapCell* cell) {
            return editableGround(at, cell) && IsReservedWaterfallApron(at.first, at.second);
        };
        std::map<XY, int> crowded;
        std::map<XY, int> backing;
        CellIterator banks;
        banks.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (const auto* bank = banks.Next()) {
            const auto packed = static_cast<uint32_t>(bank->MapCoords);
            const XY at{static_cast<int>(packed & 0xffff), static_cast<int>(packed >> 16)};
            if (!editableGround(at, bank)) continue;
            for (int dir = 0; dir < 4; ++dir) {
                const XY next{at.first + DX[dir], at.second + DY[dir]};
                const auto* shore = GetCellAt(next.first, next.second);
                if (!shore || !IsShoreTile(shore) || (decorativeTerrain_[next.first + side * next.second] & 8)) continue;
                if (shore->Level == bank->Level + 4 && shore->Level > riverFallWitness_.low)
                    backing.emplace(at, shore->Level);
            }
            if (bank->Level <= riverFallWitness_.low || !IsReservedWaterfallApron(at.first, at.second)) continue;
            // A corner can use a low foot a row beyond the cliff edge.
            // Survey that full toe before placing the outer wall.
            for (int dy = -2; dy <= 2; ++dy) for (int dx = -2; dx <= 2; ++dx) {
                const XY next{at.first + dx, at.second + dy};
                const auto* shore = GetCellAt(next.first, next.second);
                if (shore && shore->Level < bank->Level && IsShoreTile(shore)
                    && !(decorativeTerrain_[next.first + side * next.second] & 8))
                    crowded.emplace(next, shore->Level);
            }
        }
        std::map<XY, int> setbacks;
        constexpr int room = MapGenControls::WaterfallBankClearance;
        for (const auto& [shore, datum] : crowded) {
            for (int dy = -room; dy <= room; ++dy) for (int dx = -room; dx <= room; ++dx) {
                const XY at{shore.first + dx, shore.second + dy};
                const auto* bank = GetCellAt(at.first, at.second);
                if (!editableBank(at, bank) || bank->Level <= datum) continue;
                const auto added = setbacks.emplace(at, datum);
                if (!added.second) added.first->second = (std::min)(added.first->second, datum);
            }
        }
        for (const auto& [at, level] : setbacks) {
            for (int dir = 0; dir < 4; ++dir) {
                const XY next{at.first + DX[dir], at.second + DY[dir]};
                const auto* shore = GetCellAt(next.first, next.second);
                if (shore && IsShoreTile(shore) && shore->Level == level + 4
                    && !(decorativeTerrain_[next.first + side * next.second] & 8))
                    backing.emplace(at, shore->Level);
            }
            GetCellAt(at.first, at.second)->Level = level;
            waterfallApron_[at.first + side * at.second] = 0;
        }
        // The upper shore itself cannot move after it has joined the
        // waterfall. Restore one dry supporting row where the settled
        // coastline extends past the original apron. Reopen the low green
        // filler next to that row so the ordinary cliff can take its foot.
        int supported = 0;
        for (const auto& [at, level] : backing) {
            if (GetCellAt(at.first, at.second)->Level != level - 4) continue;
            bool clear = true;
            for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
                const auto* c = GetCellAt(at.first + dx, at.second + dy);
                if (c && c->Level < level && (IsWaterTile(c) || IsShoreTile(c))) clear = false;
            }
            if (!clear) continue;
            auto* bank = GetCellAt(at.first, at.second);
            bank->Level = level;
            bank->IsoTileTypeIndex = bank->Height = 0;
            waterfallApron_[at.first + side * at.second] = 1;
            ++supported;
            for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
                const XY foot{at.first + dx, at.second + dy};
                auto* c = GetCellAt(foot.first, foot.second);
                if (editableGround(foot, c) && IsGreenGroundTile(c) && std::abs(c->Level - level) <= 4)
                    c->IsoTileTypeIndex = c->Height = 0;
            }
        }
        if (!setbacks.empty() || supported) {
            connectionRefineValid_[0] = connectionRefineValid_[1] = false;
            DiagLog("WATERFALL-CHAIN settled-shore setback cells=%zu shores=%zu backing=%d",
                setbacks.size(), crowded.size(), supported);
        }
    }
    ReserveIslandSeaLanes();
}

bool RandomMapGenerator::GenerateBroadLake(int targetWater, bool enclosed, uint32_t seed)
{
    const double gain = config_.WaterWave();
    // Plan the dry rim before rivers or cliffs can cut it. Rotated map
    // coordinates make this margin follow the visible sides of the map.
    struct SavedCell { MapCell* cell; MapCell value; WorkCell work; XY at; };
    std::vector<SavedCell> saved;
    saved.reserve(cellCount_);
    CellIterator cells;
    cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (auto* cell = cells.Next()) {
        const XY at{cell->MapCoords & 0xffff,static_cast<uint32_t>(cell->MapCoords) >> 16};
        saved.push_back({cell,*cell,WorkAt(at.first,at.second),at});
    }
    const auto originalRandom = rng_;
    const int originalFailures = shorePieceFails_, code = genCode_+1;
    const auto restore = [&] {
        for (const auto& entry : saved) {
            *entry.cell = entry.value;
            WorkAt(entry.at.first,entry.at.second) = entry.work;
        }
        rng_ = originalRandom;
        shorePieceFails_ = originalFailures;
    };

    const int width = size_.mapWidth, height = size_.mapHeight;
    const int top = width+1, bottom = width+2*height;
    const int openSide = enclosed ? -1 : static_cast<int>((seed >> 9)%4);
    const auto edges = [&](XY at) -> std::array<int,4> {
        const int u = at.first-at.second, v = at.first+at.second;
        return {{u+width-1,width-1-u,v-top,bottom-v}};
    };
    struct Site { size_t cell; double score; };
    int rawVolume = targetWater + (width+height)/3;
    for (int attempt = 0; attempt < 3; ++attempt) {
        MapGenTiming::Steps timing("broad-lake",attempt);
        const uint32_t shape = CoordHash(width,height,seed+attempt*7351u);
        const auto phase = [](uint32_t h) { return (h%127)/20.0; };
        const double driftU = (static_cast<int>(shape%21)-10)*.013;
        const double driftV = (static_cast<int>((shape>>8)%21)-10)*.013;
        const double reach = .52 + (shape%7)*.027;
        const double centerU = openSide == 0 ? -reach : openSide == 1 ? reach : driftU;
        const double centerV = openSide == 2 ? -reach : openSide == 3 ? reach : driftV;
        const double stretch = .88 + ((shape >> 16)%24)*.012;
        const double axisU = width - 1, axisV = (bottom - top) * .5;
        const double centerX = (centerU * axisU + centerV * axisV + (bottom + top) * .5) * .5;
        const double centerY = centerX - centerU * axisU;
        const double units = std::sqrt(axisU * axisV * .5);
        const MapGenLakes::Shape basin(targetWater, shape ^ 0xB4C3A7u, false,config_.WaterWaveProfile());
        // In map-relative coordinates, the bowl keeps an inlet attached to
        // its chosen edge. The basin field selects the bays and broad arms
        // on every attempt. A narrower retry emphasizes the same clearance.
        const double noiseWeight = .78 - .13*attempt;
        const int firstHarmonic=(std::max)(1,static_cast<int>(std::lround(3*gain)));
        const int secondHarmonic=(std::max)(1,static_cast<int>(std::lround(5*gain)));
        const auto field = [&](double x, double y) {
            const double u = (x - y) / axisU * stretch;
            const double v = (x + y) / axisV / stretch;
            const double angle = std::atan2(v,u);
            const double curve = 1 + gain*.10*std::sin(firstHarmonic*angle+phase(shape))
                + gain*.065*std::cos(secondHarmonic*angle+phase(shape>>8));
            const double rounded = units * std::hypot(u, v) / curve;
            return rounded * (1 - noiseWeight) + basin.ProfileDistance(u * units, v * units) * noiseWeight;
        };
        MapGenLakes::Bank outline;
        if (attempt < 2) outline.Fit(rawVolume, shape, field,config_.WaterWaveProfile());
        // A constant setback clips a wide lake into one repeated diagonal
        // staircase. Vary the amount of dry land along each closed bank
        // before tracing any native shore art. The shallowest bay still
        // leaves a dry margin, even after fitting the shore's wider frames.
        std::array<std::vector<int>,4> setbacks;
        for (int side = 0; side < 4; ++side) {
            const int length = side < 2 ? bottom-top : 2*(width-1);
            const uint32_t profile = CoordHash(side, length, shape);
            auto& bank = setbacks[side];
            bank.reserve(length+1);
            for (int u = 0; u <= length; ++u) {
                const double bay = std::sin(u*.128*gain+phase(profile));
                const double point = std::cos(u*.239*gain+phase(profile>>8));
                bank.push_back(14+static_cast<int>(std::lround(gain*(5.5*bay+3.0*point))));
            }
        }
        std::vector<Site> sites;
        for (size_t i = 0; i < saved.size(); ++i) {
            const auto at = saved[i].at;
            const auto rim = edges(at);
            bool canFlood = true;
            for (int side = 0; side < 4; ++side) {
                const auto& bank = setbacks[side];
                const int along = (std::max)(0, (std::min)(rim[side < 2 ? 2 : 0], static_cast<int>(bank.size())-1));
                if (side != openSide && rim[side] < bank[along]) canFlood = false;
            }
            if (!canFlood) continue;
            const double x = at.first - centerX, y = at.second - centerY;
            sites.push_back({i, outline.Distance(x, y, field)});
        }
        if (sites.size() < static_cast<size_t>(rawVolume)) break;
        const auto nearer = [](const Site& a, const Site& b) {
            return std::tie(a.score,a.cell) < std::tie(b.score,b.cell);
        };
        const int side = size_.workSide;
        constexpr std::array<XY, 4> neighbors{{{-1, 0}, {1, 0}, {0, -1}, {0, 1}}};
        std::vector<int> siteAt(static_cast<size_t>(side) * side, -1);
        for (size_t i = 0; i < sites.size(); ++i) {
            const auto [x, y] = saved[sites[i].cell].at;
            siteAt[x + side * y] = static_cast<int>(i);
        }

        struct FittedLake {
            Snapshot scene;
            std::set<XY> water;
            bool sealed = false, fits = false;
        };
        const auto fit = [&](std::vector<Site> draft, int volume, int folds) {
            FittedLake fitted;
            if (volume <= 0 || static_cast<size_t>(volume) > draft.size()) return fitted;
            // Grow from the basin's best eligible cell and spend the same
            // volume on its four-neighbor frontier. A low score beyond a
            // narrow headland cannot create an isolated pool by itself.
            auto pendingAt = siteAt;
            const auto farther = [&](int a, int b) { return nearer(draft[b], draft[a]); };
            std::priority_queue<int, std::vector<int>, decltype(farther)> frontier(farther);
            const auto core = std::min_element(draft.begin(), draft.end(), nearer);
            const XY center = saved[core->cell].at;
            const auto enqueue = [&](XY at) {
                const auto [x, y] = at;
                if (x < 0 || y < 0 || x >= side || y >= side) return;
                auto& next = pendingAt[x + side * y];
                if (next < 0) return;
                frontier.push(next);
                next = -1;
            };
            std::vector<Site> basinCells;
            basinCells.reserve(volume);
            enqueue(center);
            while (!frontier.empty() && basinCells.size() < static_cast<size_t>(volume)) {
                const Site site = draft[frontier.top()];
                frontier.pop();
                basinCells.push_back(site);
                const auto [x, y] = saved[site.cell].at;
                for (const auto step : neighbors) enqueue({x + step.first, y + step.second});
            }
            if (basinCells.size() < static_cast<size_t>(volume)) return fitted;
            for (int i = 0; i < volume; ++i) {
                auto& entry = saved[basinCells[i].cell];
                entry.cell->IsoTileTypeIndex = WaterFillTile();
                entry.cell->Height = 0;
                WorkAt(entry.at.first, entry.at.second).data[14] = code;
            }
            if (BuildWaterShore(code, 0, true)) ExpandWaterBody(code, 1, 0, 0, 512, 512, 0, 0);
            fitted.scene = CaptureTerrainConnections();
            auto& scene = fitted.scene;
            ClearUnsupportedWaterGround(scene);
            RepairUnbankedMapEdge(scene);
            auto proof = Check(scene);
            if (proof.HardErrors()) {
                RepairLocalShoreJoins(scene, proof, shape);
                proof = Check(scene);
            }
            AuditShoreCoverage(scene, proof);
            fitted.water = ConnectedWater(scene, center, baseLevel_);
            std::array<bool, 4> open{};
            for (const auto at : fitted.water) {
                const auto rim = edges(at);
                for (int edge = 0; edge < 4; ++edge) open[edge] |= rim[edge] <= 1;
            }
            const int openEdges = static_cast<int>(std::count(open.begin(), open.end(), true));
            const bool expectedRim = enclosed ? openEdges == 0 : openEdges == 1 && open[openSide];
            const int actual = static_cast<int>(fitted.water.size());
            fitted.sealed = !proof.HardErrors() && expectedRim;
            fitted.fits = fitted.sealed && std::abs(actual - targetWater) <= (std::max)(60, targetWater / 30);
            const auto defect = std::find_if(proof.issues.begin(), proof.issues.end(), [](const Issue& issue) { return issue.hard; });
            DiagLog("BROAD-LAKE shape=%s side=%d attempt=%d noise=%.2f folds=%d target=%d wet=%d rim=%d hard=%d first=%s",
                enclosed ? "enclosed" : "inlet", openSide, attempt, noiseWeight, folds, targetWater, actual,
                expectedRim, proof.HardErrors(), defect == proof.issues.end() ? "-" : defect->code.c_str());
            return fitted;
        };

        auto accepted = fit(sites, rawVolume, 0);
        if (accepted.sealed && !accepted.fits) {
            // Native shore frames shift the shoreline in discrete steps.
            // Move partway toward the target before discarding a sealed outline.
            const int correctedVolume = rawVolume + (targetWater - static_cast<int>(accepted.water.size())) * 3 / 4;
            if (correctedVolume > 0 && correctedVolume <= static_cast<int>(sites.size())) {
                restore();
                auto corrected = fit(sites, correctedVolume, 0);
                if (corrected.fits) {
                    rawVolume = correctedVolume;
                    accepted = std::move(corrected);
                }
            }
        }
        if (!accepted.fits) {
            const int actual = static_cast<int>(accepted.water.size());
            if (actual > targetWater / 2) rawVolume += (targetWater - actual) / 2;
            restore();
            continue;
        }
        timing.Mark("fit-basin");

        const double bankScale = std::clamp((basin.radius - 50.0) / 34.0, 0.0, 1.0);
        if (attempt < 2 && bankScale >= .25) {
            // Anchor pockets and points on the actual fitted bank. The
            // whole shape and its rim have already passed native validation.
            std::vector<std::pair<uint32_t, XY>> anchors;
            for (const auto& at : accepted.water) {
                const auto [x, y] = at;
                const auto rim = edges(at);
                if (*std::min_element(rim.begin(), rim.end()) < 12 || siteAt[x + side * y] < 0) continue;
                if (std::any_of(neighbors.begin(), neighbors.end(), [&](XY step) {
                    const XY next{x + step.first, y + step.second};
                    return siteAt[next.first + side * next.second] >= 0 && !accepted.water.count(next);
                })) anchors.emplace_back(CoordHash(x, y, shape ^ 0xA67B93u), at);
            }
            std::sort(anchors.begin(), anchors.end());
            struct Fold { XY at; double nx, ny, reach, shift, skew; };
            std::vector<Fold> folds;
            for (const auto& [rank, at] : anchors) {
                const auto [x, y] = at;
                if (std::any_of(folds.begin(), folds.end(), [&](const Fold& fold) {
                    const int dx = x - fold.at.first, dy = y - fold.at.second;
                    return dx * dx + dy * dy < 19 * 19;
                })) continue;
                const double u = x - centerX, v = y - centerY;
                const double nx = field(u + 2, v) - field(u - 2, v);
                const double ny = field(u, v + 2) - field(u, v - 2);
                const double length = std::hypot(nx, ny);
                if (length < .01) continue;
                const double depth = (7.0 + (rank >> 11) % 7) * bankScale;
                const double sign = folds.size() % 2 ? -1.0 : 1.0;
                const double skew = (static_cast<int>((rank >> 20) % 9) - 4) * .09;
                folds.push_back({at, nx / length, ny / length, 8.0 + (rank >> 16) % 8, sign * depth * length / 4, skew});
            }
            if (!folds.empty()) {
                std::vector<std::pair<MapCell, WorkCell>> originalFit;
                originalFit.reserve(saved.size());
                for (const auto& entry : saved)
                    originalFit.emplace_back(*entry.cell, WorkAt(entry.at.first, entry.at.second));
                const auto fittedRandom = rng_;
                const int fittedFailures = shorePieceFails_;

                bool refined = false;
                int volume = rawVolume;
                for (const double strength : {1.0, .70}) {
                    restore();
                    auto draft = sites;
                    for (auto& site : draft) {
                        const auto [x, y] = saved[site.cell].at;
                        for (const auto& fold : folds) {
                            const int dx = x - fold.at.first, dy = y - fold.at.second;
                            if (std::abs(dx) > 26 || std::abs(dy) > 26) continue;
                            const double v = dx * fold.nx + dy * fold.ny;
                            const double u = (-dx * fold.ny + dy * fold.nx - fold.skew * v) / fold.reach;
                            if (std::abs(u) >= 1 || std::abs(v) >= 22) continue;
                            const double flank = 1 - u * u;
                            const double fade = (std::min)(1.0, (22 - std::abs(v)) / 10);
                            site.score += strength * fold.shift * flank * flank * (1 + .22 * u) * fade;
                        }
                    }
                    auto candidate = fit(std::move(draft), volume, static_cast<int>(folds.size()));
                    const int actual = static_cast<int>(candidate.water.size());
                    if (actual > targetWater / 2) volume += (targetWater - actual) / 2;
                    if (!candidate.fits) continue;
                    const size_t common = std::count_if(candidate.water.begin(), candidate.water.end(),
                        [&](XY at) { return accepted.water.count(at) != 0; });
                    const size_t changed = accepted.water.size() + candidate.water.size() - 2 * common;
                    if (common * 100 < (std::max)(accepted.water.size(), candidate.water.size()) * 94
                        || changed * 100 < accepted.water.size()) continue;
                    accepted = std::move(candidate);
                    refined = true;
                    break;
                }
                if (!refined) {
                    for (size_t i = 0; i < saved.size(); ++i) {
                        auto& entry = saved[i];
                        *entry.cell = originalFit[i].first;
                        WorkAt(entry.at.first, entry.at.second) = originalFit[i].second;
                    }
                    rng_ = fittedRandom;
                    shorePieceFails_ = fittedFailures;
                }
            }
        }
        timing.Mark("refine-basin-bank");
        for (const auto& entry : accepted.scene.cells) {
            auto* cell = GetCellAt(entry.first.first, entry.first.second);
            cell->IsoTileTypeIndex = entry.second.tile;
            cell->Height = static_cast<uint8_t>(entry.second.sub);
            cell->SlopeIndex = static_cast<uint8_t>(entry.second.ramp);
            auto& mark = WorkAt(entry.first.first, entry.first.second).data[14];
            if (accepted.water.count(entry.first) || IsShoreTile(cell)) mark = code;
            if (mark == code && IsPlaceholderTile(cell)) cell->IsoTileTypeIndex = greenTileIndex_;
        }
        genCode_ = code + 1;
        lakeSourceCodes_.push_back(code);
        naturalShoreCodes_.push_back(code);
        usedWaterCells_ = static_cast<int>(accepted.water.size());
        ++plannedLakes_;
        broadLake_ = true;
        return true;
    }
    return false;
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
#if RMG_DEV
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
#else
    // A shipping build has no frame dumps at all; keep the call sites valid.
    const auto saveSeaStage=[](const char*, int, const MapGenConnections::Snapshot* = nullptr) {};
#endif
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
    std::vector<const std::vector<XY>*> riverBanks;
    std::vector<XY> riverCrossings;
    if (legacy && size_.VisibleCellCount() >= 40000 && NeedsInlandConnections() && !NeedsHighwayCliffCrossing()) {
        for (const auto& course : riverCourses_) {
            riverBanks.push_back(&course.stations);
            if (course.bridgeReach.first >= 0) riverCrossings.push_back(course.bridgeReach);
        }
        for (const auto& branch : tributaryCourses_) riverBanks.push_back(&branch);
    }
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
        int used, hard, excess, attempt, layout, target;
    };
    std::vector<Draft> deferred;
    std::optional<Draft> closedWithoutLinks;
    const auto saveDraft = [&](int hard, int excess, int attempt) {
        Draft draft{{}, riverMouths, seaAnchor, rng_, usedWaterCells_, hard, excess, attempt, layout, target};
        draft.cells.reserve(cells.size());
        for (const auto& p : cells) {
            const int x = p.c->MapCoords & 0xffff, y = static_cast<uint32_t>(p.c->MapCoords) >> 16;
            draft.cells.push_back({p.c, *p.c, WorkAt(x,y)});
        }
        return draft;
    };
    const auto restoreDraft = [&](const Draft& draft) {
        for (const auto& p : draft.cells) {
            *p.c = p.value;
            WorkAt(p.c->MapCoords & 0xffff, static_cast<uint32_t>(p.c->MapCoords) >> 16) = p.work;
        }
        rng_ = draft.random;
        usedWaterCells_ = draft.used;
        seaAnchor = draft.anchor;
        riverMouths = draft.mouths;
        layout = draft.layout;
        target = draft.target;
        decorativeTerrain_ = originalDecor;
        naturalShoreCodes_ = originalShores;
        shoreStyleCells_ = originalShoreStyle;
        connectionRefineValid_[0] = connectionRefineValid_[1] = false;
    };
    std::set<std::tuple<int, int, int>> drawn;
    std::set<RiverShoreConflict> riverShoreConflicts;
    // Try distinct outlines and local joins before reserving a whole-coast
    // search. Keep the remaining drafts at the point where shore art was
    // chosen so recovery doesn't have to grow or stamp their lakes again.
    int replayOutline = -1;
    bool correctedMouthVolume = false;
    int lastOutline = 15;
    for(int attempt=0;attempt<=lastOutline && !smooth;++attempt) {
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
        if (!riverBanks.empty()) {
            // The sea lobes can bury a varied river bank under one long
            // flat edge. Read the new bed at the surveyed river stations
            // and shape it before fitting the combined native shoreline.
            const int waterTile = WaterFillTile();
            const auto wet = [&](XY at) {
                const auto* cell = GetCellAt(at.first,at.second);
                return cell && cell->IsoTileTypeIndex == waterTile;
            };
            const auto dry = [&](XY at) {
                const auto* cell = GetCellAt(at.first,at.second);
                return cell && IsPlaceholderTile(cell) && WorkAt(at.first,at.second).data[14] == 0
                    && IsWithinUsableArea({static_cast<int16_t>(at.first),static_cast<int16_t>(at.second)},true);
            };
            const auto pools = MapGenLandformOutline::PlanRiverBankPools(riverBanks,riverCrossings,12,
                NeedsInlandConnections() ? 3 : 5,24,CoordHash(seaSide,outline,salt),wet,dry,CoordHash,0,false,config_.WaterWave());
            if (currentWater+mouthGrowth+static_cast<int>(pools.size()) <= target+allowance) {
                for (const auto at : pools) {
                    auto* cell = GetCellAt(at.first,at.second);
                    cell->IsoTileTypeIndex = waterTile;
                    cell->Height = 0;
                    WorkAt(at.first,at.second).data[14] = genCode_;
                }
                if (!pools.empty()) DiagLog("SEA-BANK-POOLS wet-cells=%zu",pools.size());
            }
            timing.Mark("shape-merged-river-banks");
        }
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
        auto proof = RestoreRiverShores(original,scene,raw,side,baseLevel_,WaterFillTile(),riverShoreConflicts);
        saveSeaStage("restored-river-shores",attempt,&scene);
        // Shore smoothing may reclaim a thin water patch as placeholders;
        // the green fringe conversion must not leave an uncoasted dry island.
        // A real island touches its native shore and is excluded by this proof.
        if (ClearUnsupportedWaterGround(scene,&proof)) proof = Check(scene);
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
#if RMG_DEV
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
#endif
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
            if (!mouthsRemainWet(scene)) {
                DiagLog("SEA-RIVER-MOUTH rejected by native water connectivity");
                continue;
            }
            if (NeedsInlandConnections() && !SelectRequiredIslandBridges(scene, true).connected) {
                if (!closedWithoutLinks) {
                    // Keep the closed coast if the bounded survey cannot
                    // find another one with a viable bank connection.
                    apply(scene);
                    closedWithoutLinks = saveDraft(0, std::abs(waterExcess(scene)), attempt);
                    layout = (layout + 1) % std::size(layouts);
                    openCoasts = 0;
                    lastOutline = (std::min)(lastOutline, attempt + 4);
                    DiagLog("SEA-LAND-LINK resurvey after native outline attempt=%d", attempt);
                }
                timing.Mark("survey-land-links");
                continue;
            }
            apply(scene);
            smooth = true;
            continue;
        }
        apply(scene);
        deferred.push_back(saveDraft(hard, std::abs(waterExcess(scene)), attempt));
        // Frontier jitter keeps the same lobe centers and can recreate the
        // same crowded banks. Try a different arrangement after two viable
        // water volumes still leave broken shore art. Both drafts remain
        // eligible for the native closure pass below.
        if (++openCoasts == 2) {
            layout = (layout + 1) % std::size(layouts);
            openCoasts = 0;
        }
    }
    if (!smooth && closedWithoutLinks) {
        restoreDraft(*closedWithoutLinks);
        smooth = true;
    }
    if (!smooth) {
        std::stable_sort(deferred.begin(), deferred.end(), [](const Draft& a, const Draft& b) {
            return std::tie(a.hard,a.excess) < std::tie(b.hard,b.excess);
        });
        for (const auto& draft : deferred) {
            MapGenTiming::Steps timing("coastal-sea-recovery", draft.attempt);
            restoreDraft(draft);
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
    // Shore selection can leave small unbanked remnants against the
    // physical edge. Settle their surface before regions, hills or roads.
    auto acceptedSea = CaptureTerrainConnections();
    if (const int changed = RepairUnbankedMapEdge(acceptedSea)) {
        apply(acceptedSea);
        DiagLog("COASTAL-SEA repaired unbanked edge cells=%d", changed);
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
bool RandomMapGenerator::BuildDryHighwayRelayShelf(const MapGenConnections::Snapshot& scene,
    const std::array<MapGenConnections::Placement,2>& heads,
    const std::vector<MapGenConnections::XY>& crest,
    const std::set<MapGenConnections::XY>& deck,
    std::map<MapGenConnections::XY,MapGenConnections::Cell>& edits) const
{
    using namespace MapGenConnections;
    if (crest.empty() || heads[0].datum != heads[1].datum) return false;
    const int datum = heads[0].datum;
    std::array<std::array<MicroCliffEnd,2>,2> ends{};
    std::map<XY,Cell> roots;
    std::set<XY> road(crest.begin(),crest.end());
    int left = crest.front().first, right = left, top = crest.front().second, bottom = top;
    const auto include = [&](XY p) {
        left = (std::min)(left,p.first); right = (std::max)(right,p.first);
        top = (std::min)(top,p.second); bottom = (std::max)(bottom,p.second);
    };
    for (const auto at : crest) { if (deck.count(at)) return false; include(at); }
    const auto clear = [&](XY at) {
        const auto c = scene.cells.find(at);
        return c != scene.cells.end() && !c->second.locked && !c->second.ramp
            && !c->second.waterfallPlane && c->second.overlay < 0 && c->second.level == datum
            && !scene.shapes.count(c->second.tile) && !scene.roadShapes.count(c->second.tile)
            && (!scene.terrainObjects || !scene.terrainObjects->count(at));
    };
    for (int i = 0; i < 2; ++i) {
        const auto& head = heads[i];
        const auto art = scene.shapes.find(head.tile);
        if (art == scene.shapes.end() || art->second.kind != Kind::HighBridge) { DiagLog("DRY-RELAY-SHELF invalid head tile=%d",head.tile); return false; }
        const auto direction = std::find_if(std::begin(MapGenWoodBridges::Heads),std::end(MapGenWoodBridges::Heads),
            [&](const MapGenWoodBridges::Head& h) { return h.slot == art->second.slot; });
        if (direction == std::end(MapGenWoodBridges::Heads)) { DiagLog("DRY-RELAY-SHELF invalid head slot=%d",art->second.slot); return false; }
        const auto wall = BridgeBankWall(scene,head.tile,*direction,shoreTileIndex_,waterCliffsIndex_);
        if (wall.shape.ports.size() != 2) { DiagLog("DRY-RELAY-SHELF invalid ports=%zu",wall.shape.ports.size()); return false; }
        for (int p = 0; p < 2; ++p) {
            const auto& port = wall.shape.ports[p];
            ends[i][p] = {head.x+port.x,head.y+port.y,port.dir,port.side};
        }
        for (const auto& f : art->second.frames) {
            const XY at{head.x+f.x,head.y+f.y};
            // Native heads extend a lower frame under the first deck row.
            // That frame stays at the valley datum when the overlay is set.
            if (!clear(at) || road.count(at) || (deck.count(at) && (f.z || f.ramp))
                || !roots.emplace(at,Cell{head.tile,f.sub,datum+f.z,f.ramp}).second) {
                DiagLog("DRY-RELAY-SHELF head blocked at=%d,%d clear=%d deck=%zu rise=%d",
                    at.first,at.second,clear(at),deck.count(at),f.z);
                return false;
            }
            include(at);
        }
    }
    // Keep the search local to the requested crest. No existing terrain
    // owner, bridge deck or map edge may be removed to close the contour.
    constexpr int Margin = 7;
    left -= Margin; right += Margin; top -= Margin; bottom += Margin;
    std::vector<int> slots;
    for (const auto& [tile,shape] : scene.shapes)
        if (shape.kind == Kind::Cliff && shape.slot >= 1 && shape.slot <= 40 && shape.ports.size() == 2)
            slots.push_back(tile);
    const auto links = [&](int tile) { return MicroCliffLinks(scene.shapes.at(tile).slot); };
    const auto frames = [&](int tile) -> const std::vector<Frame>& { return scene.shapes.at(tile).frames; };
    const DryCliffPalette palette(slots,links);
    using Vertex = std::pair<double,double>;
    const auto vertex = [](MicroCliffEnd p) -> Vertex { return {p.x+0.5*DX[p.dir],p.y+0.5*DY[p.dir]}; };
    const int depth = (std::min)(96,2*((right-left)+(bottom-top)));
    for (int pairing = 0; pairing < 2; ++pairing) {
        auto images = roots;
        std::array<std::vector<Vertex>,2> sides;
        std::map<XY,Cell> accepted;
        int budget = 4096;
        int innerAttempts = 0;
        const auto solve = [&](const auto& self, int side) -> bool {
            if (side == 2) {
                auto polygon = sides[0];
                polygon.insert(polygon.end(),sides[1].rbegin(),sides[1].rend());
                if (polygon.size() < 4) return false;
                auto result = images;
                for (int y = top; y <= bottom; ++y) for (int x = left; x <= right; ++x) {
                    const XY at{x,y};
                    if (!Inside(polygon,x,y) || result.count(at)) continue;
                    if (!clear(at) || deck.count(at)) return false;
                    auto cell = scene.cells.at(at);
                    cell.level = datum+4;
                    result.emplace(at,cell);
                }
                for (const auto at : crest) {
                    const auto c = result.find(at);
                    if (c == result.end() || c->second.level != datum+4) return false;
                }
                accepted = std::move(result);
                return true;
            }
            if (side == 1 && ++innerAttempts > 16) return false;
            const auto a = ends[0][side], b = ends[1][side^pairing];
            const auto fits = [&](int tile,int x,int y) {
                return std::all_of(frames(tile).begin(),frames(tile).end(),[&](const Frame& f) {
                    const XY at{x+f.x,y+f.y};
                    return at.first >= left && at.first <= right && at.second >= top && at.second <= bottom
                        && !road.count(at) && !deck.count(at) && !images.count(at) && clear(at);
                });
            };
            const auto store = [&](const std::vector<DryCliffStep>& path) {
                auto& boundary = sides[side];
                boundary.clear(); boundary.push_back(vertex(a));
                std::vector<XY> inserted;
                for (const auto& step : path) {
                    for (const auto& f : frames(step.slot)) {
                        const XY at{step.x+f.x,step.y+f.y};
                        images.emplace(at,Cell{step.slot,f.sub,datum+f.z,f.ramp});
                        inserted.push_back(at);
                    }
                    auto out = links(step.slot).ends[step.in^1]; out.x += step.x; out.y += step.y;
                    boundary.push_back(vertex(out));
                }
                boundary.push_back(vertex(b));
                const bool ok = self(self,side+1);
                for (const auto at : inserted) images.erase(at);
                return ok;
            };
            const MicroCliffEnd start{a.x+DX[a.dir],a.y+DY[a.dir],a.dir^2,a.side};
            return FindDryCliffPath(start,b,palette,depth,budget,frames,fits,store);
        };
        if (solve(solve,0)) { edits = std::move(accepted); return true; }
        DiagLog("DRY-RELAY-SHELF no contour pairing=%d",pairing);
    }
    return false;
}

#include "MapGenWaterBridges.inl"
