#include "SelectionBridges.h"

#include <algorithm>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <tuple>

namespace NewGenerator
{
namespace
{
namespace Art=MapGenBridgeTiles;
using Family=BoundaryFamily;
using Mouth=SelectionScene::Mouth;
using Patch=std::map<Point,MapCell>;

// The sorted ends of one physical axis. A surviving side overlay locates
// the centre even when the middle of the terminal row has been erased.
struct Bank {
    Point at;
    bool far,wet;
    bool inferred=false;
    auto operator<=>(const Bank&) const = default;
};

struct Axis {
    bool alongX,paved,elevated;
    int across,level;
    auto operator<=>(const Axis&) const = default;
};

struct Survey {
    std::map<Axis,std::set<Bank>> banks;
    std::array<std::set<Point>,2> piers;

    void Observe(const CliffRules& rules,Point p,const MapCell& cell) {
        const int t=cell.overlay;
        if (Art::LowEnd(t)>=0 && cell.overlayData<=2) {
            const bool x=Art::LowAlongX(t),paved=Art::PavedLow(t);
            const int lane=cell.overlayData-1;
            const auto at=p-(x ? Point{0,lane} : Point{lane,0});
            const bool far=t!=Art::LowOverlay(x,0,0,1,paved);
            banks[{x,paved,false,x ? at.y : at.x,cell.elevation}].insert({at,far,false});
        }
        if (!cell.tile) return;
        for (const auto& kit : rules.BridgeHeads()) if (cell.tile==kit.Tile()) {
            const auto f=std::ranges::find(kit.frames,cell.subTile,&RampFrame::subTile);
            if (f==kit.frames.end() || cell.elevation<f->elevation) return;
            const auto& h=kit.native;
            const auto at=p-f->offset+Point{h.entryX+h.dx,h.entryY+h.dy};
            const int z=cell.elevation-f->elevation+4;
            banks[{h.dx!=0,kit.paved,true,h.dx ? at.y : at.x,z}].insert({at,kit.NeutralBank(),kit.WetBank()});
            return;
        }
        for (bool x : {false,true}) {
            const auto kit=rules.BridgePier(x);
            if (kit.empty() || kit.front().tile!=cell.tile) continue;
            const auto f=std::ranges::find(kit,cell.subTile,&RampFrame::subTile);
            if (f!=kit.end()) piers[x].insert(p-f->offset);
        }
    }
};

bool NearSelection(const MapDomain& map,const BridgeSpan& span,const SelectionScene& scene)
{
    const int radius=span.elevated ? MapGenWoodBridges::HeadWidth/2+1 : MapGenWoodBridges::RoadHalfWidth;
    const int depth=span.elevated ? Art::HighApproachDepth[span.paved] : 1;
    for (int row=-depth;row<=span.Length()+depth;++row) for (int lane=-radius;lane<=radius;++lane) {
        const auto p=span.At(row,lane);
        if (map.Contains(p) && scene.selected[map.Index(p)]) return true;
    }
    return false;
}

bool RestoreMount(const MapDomain& map,const SelectionScene& scene,std::span<const MapCell> image,
    const FixedTerrainPiece& piece,Patch& missing)
{
    for (const auto& f : piece.frames) {
        const auto at=piece.origin+f.offset;
        if (!map.Contains(at)) return false;
        const auto i=map.Index(at);
        const auto& old=image[i];
        const int z=piece.datum+f.elevation;
        if (old.tile==f.tile && old.subTile==f.subTile && old.elevation==z && old.slope==f.slope) continue;
        if (!scene.editable[i] || unsigned(z)>14 ||
            !missing.emplace(at,MapCell{f.tile,f.subTile,std::uint8_t(z),f.slope}).second) return false;
    }
    return true;
}

// A damaged support fixes a gap, not an ordinary deck station. Keep
// existing end art where present. For a bare sketch, the two native
// abutments must still have room for both complete carriageway stubs.
bool IndexPierDamage(const MapDomain& map,const CliffRules& rules,std::span<const MapCell> image,BridgeSpan& span)
{
    if (!span.elevated || !span.paved || span.piers.empty()) return true;
    using namespace MapGenWoodBridges;
    const bool x=span.AlongX();
    const auto at=[&](int r) -> const MapCell& {return image[map.Index(span.At(r))];};
    const auto art=Art::HighDamage(x,true);
    for (int r : span.piers) {
        const auto pier=rules.DamagedPier(x,at(r).tile);
        if (pier.frames.empty()) continue;
        const int first=span.DeckFirst()+DecorativeStubMinimum-1;
        const int last=span.DeckPast()-DecorativeStubMinimum;
        int a=pier.intactSide<0 ? r : -1,b=pier.intactSide>0 ? r : -1;
        for (int i=span.DeckFirst();i<span.DeckPast();++i) {
            const auto& c=at(i);
            if (c.overlay!=Art::HighOverlay(x,true)) continue;
            if (c.overlayData==art.nearEnd) {
                if (a>=0) return false;
                a=i;
            }
            if (c.overlayData==art.farEnd) {
                if (b>=0) return false;
                b=i;
            }
        }
        if (a<0 && b<0) {
            // The entire two-row submerged footing belongs in the gap.
            if (last-first<=DecorativeGapMinimum) return false;
            a=std::clamp(r-(DecorativeGapMinimum+1)/2,first,last-DecorativeGapMinimum-1);
        }
        if (a<0) a=b-DecorativeGapMinimum-1;
        if (b<0) b=a+DecorativeGapMinimum+1;
        if (a<first || b>last || b-a-1<DecorativeGapMinimum || b-a-1>DecorativeGapMaximum ||
            (!pier.intactSide && (r<=a || r+1>=b))) return false;
        span.scenic=std::pair{a,b};
    }
    return true;
}

// Native wear has a start, repeating interior and finish. A retained side
// lane identifies a row. If the entire row was lost, only a marker pair
// can identify its interior art. The reader validates the complete pair.
bool RestoreDeck(const MapDomain& map,const SelectionScene& scene,std::span<const MapCell> floor,
    const BridgeSpan& span,Patch& missing)
{
    const bool x=span.AlongX();
    std::optional<Art::DamageArt> interval;
    for (int row=span.DeckFirst();row<span.DeckPast();++row) {
        const auto center=span.At(row);
        if (!map.Contains(center)) return false;
        int worn=-1;
        const bool gap=span.scenic && row>=span.scenic->first && row<=span.scenic->second;
        if (gap) {
            const auto& c=scene.cells[map.Index(center)];
            const auto cut=Art::HighDamage(x,true);
            const auto deck=span.Deck(row,0);
            const int frame=row==span.scenic->first ? cut.nearEnd : row==span.scenic->second ? cut.farEnd : -1;
            if (frame<0 || !deck) {
                if (c.overlay!=255) return false;
                continue;
            }
            if (c.overlay!=255 && (c.overlay!=deck->type || c.overlayData!=frame)) return false;
            // Retain the ordinary deck's full lane/object clearance at
            // both stubs. The open rows do not carry a deck footprint.
            worn=frame;
        }
        if (!gap) for (int lane=-1;lane<=1;++lane) {
            const auto p=span.At(row,lane);
            if (!map.Contains(p)) return false;
            const auto& c=scene.cells[map.Index(p)];
            if (span.elevated ? (lane || c.overlay!=Art::HighOverlay(x,span.paved)) : !Art::Low(c.overlay)) continue;
            const int part=span.elevated ? c.overlayData : c.overlay;
            for (bool broken : {false,true}) {
                const auto art=span.elevated ? Art::HighDamage(x,broken) : Art::LowDamage(x,span.paved,broken);
                if (part==art.nearEnd) interval=art;
                if (part==art.farEnd) interval.reset();
                if (part==art.nearEnd || part==art.middle || part==art.farEnd) worn=part;
            }
        }
        // At the lip of a removed head or pier, the adjacent retained
        // wear marker also fixes a missing start or finish, even if all
        // three lanes of the terminal row disappeared together.
        if (worn<0 && (!span.scenic || row+1!=span.scenic->first) &&
            row+1<span.DeckPast() && map.Contains(span.At(row+1))) {
            const auto& ahead=scene.cells[map.Index(span.At(row+1))];
            const bool hasNext=span.elevated ? ahead.overlay==Art::HighOverlay(x,span.paved) : Art::Low(ahead.overlay);
            if (hasNext) {
                const int next=span.elevated ? ahead.overlayData : ahead.overlay;
                if (interval && next!=interval->middle && next!=interval->farEnd && interval->middle>=0) {
                    worn=interval->farEnd;
                    interval.reset();
                } else if (!interval) for (bool broken : {false,true}) {
                    const auto art=span.elevated ? Art::HighDamage(x,broken) : Art::LowDamage(x,span.paved,broken);
                    if (art.middle>=0 && (next==art.middle || next==art.farEnd)) {
                        worn=art.nearEnd;
                        interval=art;
                        break;
                    }
                }
            }
        }
        if (worn<0 && interval) {
            if (interval->middle<0) continue; // deliberately open high deck
            worn=interval->middle;
            // If the rest of a worn segment was erased all the way to
            // the next support, finish the short segment here. Never
            // continue damage through an intact pier or a broken span.
            if (span.elevated) {
                int next=row+1;
                while (next<span.DeckPast() && span.Deck(next,0) && map.Contains(span.At(next)) &&
                    scene.cells[map.Index(span.At(next))].overlay==255) ++next;
                if (next==span.DeckPast() || !span.Deck(next,0) || (map.Contains(span.At(next)) &&
                    scene.cells[map.Index(span.At(next))].overlayData==Art::IntactHighFrame(x))) {
                    worn=interval->farEnd;
                    interval.reset();
                }
            }
        }
        for (int lane=-1;lane<=1;++lane) {
            const auto image=span.Deck(row,lane);
            if (!image) continue;
            const auto at=span.At(row,lane);
            const auto i=map.Index(at);
            const auto& old=floor[i];
            if (old.overlay!=255) continue;
            if (!scene.writable[i]) return false;
            if (span.elevated) {
                constexpr int d=Art::HighDeckObjectOffset;
                for (auto q : {span.At(row,-1),span.At(row,1),center-Point{d,d}})
                    if (map.Contains(q) && scene.occupied[map.Index(q)]) return false;
            }
            auto& cell=missing.try_emplace(at,old).first->second;
            cell.overlay=worn<0 || span.elevated ? image->type : std::uint8_t(worn);
            cell.overlayData=worn<0 ? image->frame : std::uint8_t(span.elevated ? worn : Art::LowDamageFrame(worn,lane));
        }
    }
    return !interval;
}

void Expose(const MapDomain& map,const BridgeSpan& span,SelectionScene& scene)
{
    const auto passage=span.Passage();
    for (int side : {0,1}) {
        const int row=side ? span.Length() : 0;
        const auto at=span.At(row);
        constexpr auto tag=std::size_t{1}<<(std::numeric_limits<std::size_t>::digits-2);
        const auto id=tag|map.Index(at);
        const auto& mouth=passage.ports[side];
        scene.attachments.push_back({mouth.family,At(mouth.seam,span.first),span.level,id});
        if (!span.elevated) continue;
        const int facing=(span.AlongX() ? 1 : 2)^(side*2);
        const auto wall=BridgeSpan::HeadWall({at,facing});
        for (const auto port : {PortAtEdge(wall.front(),true),PortAtEdge(wall.back(),false)})
            scene.attachments.push_back({span.headFamily[side].value(),port,span.Floor(),id});
    }
}

// Assemble entire spans atomically. Work on a readback image so an
// unrelated orphan elsewhere in the input cannot invalidate this span.
struct BridgeDraft {
    const MapDomain& map;
    const CliffRules& rules;
    SelectionScene& scene;
    std::vector<MapCell> image;
    std::set<Point> reserved;

    BridgeDraft(const MapDomain& m,const CliffRules& r,SelectionScene& s)
        :map(m),rules(r),scene(s),image(s.cells)
    {
        for (const auto& [p,cell] : scene.fragments) {
            image[map.Index(p)]=cell;
            reserved.insert(p);
        }
    }

    // A completely erased pier has a distinctive five-wide opening
    // inside the water and an uninterrupted deck on either side.
    // Ambiguous support sites do not justify a new pillar.
    void LocatePier(BridgeSpan& span) const {
        if (!span.paved || !span.elevated || !span.piers.empty() ||
            span.Length()<BridgeSpan::MinimumPierLength || rules.BridgePier(span.AlongX()).empty()) return;
        const auto wet=[&](Point p) {
            if (!map.Contains(p)) return false;
            const auto& cell=scene.cells[map.Index(p)];
            return cell.elevation==span.Floor() && rules.IsWaterFrame(cell.tile,cell.subTile);
        };
        int only=-1;
        for (int r=BridgeSpan::PierNear;r<=span.Length()-BridgeSpan::PierFar;++r) {
            const auto pier=span.Pier(rules,r);
            const auto deck=Art::HighOverlay(span.AlongX(),true);
            if (!std::ranges::all_of(pier.frames,[&](const auto& f) {
                const auto p=pier.origin+f.offset;
                return map.Contains(p) && scene.editable[map.Index(p)];
            })) continue;
            if (!map.Contains(span.At(r-1)) || !map.Contains(span.At(r+2)) ||
                scene.cells[map.Index(span.At(r-1))].overlay!=deck ||
                scene.cells[map.Index(span.At(r+2))].overlay!=deck) continue;
            if (!wet(span.At(r,-3)) || !wet(span.At(r,3)) ||
                !wet(span.At(r+1,-3)) || !wet(span.At(r+1,3))) continue;
            if (only>=0) return;
            only=r;
        }
        if (only>=0) span.piers.push_back(only);
    }

    // A bonded head cannot be replaced with an ordinary wall just
    // because one of its missing frames lies outside the selection.
    void KeepUnresolved(const BridgeSpan& span) {
        for (int r : {0,span.Length()}) {
            const auto head=span.Head(rules,r);
            for (const auto& f : head.frames) {
                const auto p=head.origin+f.offset;
                if (map.Contains(p) && !reserved.contains(p)) scene.editable[map.Index(p)]=false;
            }
        }
    }

    // A pair of real heads already defines the axis, level and wall
    // intervals. The clear banks may still be at the bottom elevation.
    // Reserve their approaches and the lower lane, without painting a
    // temporary platform just to pass a finished-map readback.
    bool NeedsBanks(const BridgeSpan& span) const {
        for (int side : {0,1}) for (int d=1;d<=Art::HighApproachDepth[span.paved];++d)
            for (int lane=-1;lane<=1;++lane) {
                const auto p=span.At(side ? span.Length()+d : -d,lane);
                if (map.Contains(p) && scene.editable[map.Index(p)] && image[map.Index(p)].elevation!=span.level)
                    return true;
            }
        return false;
    }

    void Sketch(BridgeSpan span,const Patch& missing,bool planned) {
        SelectionScene::Crossing crossing{span};
        for (const auto& [p,cell] : missing) {
            const auto& floor=image[map.Index(p)];
            if (cell.tile!=floor.tile || cell.subTile!=floor.subTile || cell.elevation!=floor.elevation) {
                if (!planned || !scene.editable[map.Index(p)] || reserved.contains(p)) return;
                auto base=cell;
                base.overlay=255;
                base.overlayData=0;
                crossing.mounts.emplace_back(p,base);
            }
            if (cell.overlay!=255) crossing.deck.emplace_back(p,DeckFrame{cell.overlay,cell.overlayData});
        }
        const auto exposed=span.At(span.DeckPast()-1);
        const auto& bank=image[map.Index(exposed)];
        // The rear abutment uses the same image on land and on water.
        // A blank channel continues the material of the known front.
        crossing.span.SetHead(span.Length(),scene.editable[map.Index(exposed)] ?
            span.WetHead(0) : rules.IsWaterFrame(bank.tile,bank.subTile));
        for (int side : {0,1}) {
            const auto head=crossing.span.Head(rules,side ? span.Length() : 0);
            for (const auto& f : head.frames) scene.fixtureFrames.insert(head.origin+f.offset);
            // A trail may land on one clear row, but its native stop
            // still needs two more cells of level tread behind that row.
            const int depth=std::max(CliffPortApproach,Art::HighApproachDepth[span.paved]);
            for (int d=1;d<=depth;++d) for (int lane=-1;lane<=1;++lane) {
                const auto p=span.At(side ? span.Length()+d : -d,lane);
                if (map.Contains(p) && scene.editable[map.Index(p)])
                    scene.landings.emplace_back(p,span.level);
            }
        }
        for (int r=span.DeckFirst();r<span.DeckPast();++r) for (int lane=-1;lane<=1;++lane)
            scene.deckFloor.insert(span.At(r,lane));
        for (const auto& port : span.Passage().ports) scene.approaches.insert(At(port.seam,span.first));
        Expose(map,crossing.span,scene);
        scene.crossings.push_back(std::move(crossing));
    }

    // A completely selected, intact head or pier on clear ground is
    // directional evidence. Existing deck rows, partial art, read-only
    // approaches and damaged supports belong to repair, never to this
    // placement path. The opposite mount remains provisional.
    void FreeSpan(BridgeSpan span) {
        if (!span.ValidExtent() || span.level>14 || span.level<4) return;
        std::set<Point> retained;
        auto identify=[&](const FixedTerrainPiece& piece) {
            for (const auto& f : piece.frames) {
                const auto p=piece.origin+f.offset;
                if (!map.Contains(p)) return false;
                const auto i=map.Index(p);
                const auto& c=scene.cells[i];
                if (!scene.writable[i] || c.tile!=f.tile || c.subTile!=f.subTile ||
                    c.elevation!=piece.datum+f.elevation) return false;
                retained.insert(p);
            }
            return true;
        };
        const int half=MapGenWoodBridges::HeadWidth/2;
        for (int side : {0,1}) {
            const auto row=side ? span.Length() : 0;
            const auto head=BridgeSpan::HeadAt(rules,{span.At(row),(span.AlongX() ? 1 : 2)^(side*2)},
                span.Floor(),span.paved,span.WetHead(row));
            if (!head || !map.Contains(span.At(row))) return;
            if (scene.cells[map.Index(span.At(row))].tile && !identify(*head)) return;
        }
        for (auto row : span.piers) if (!identify(span.Pier(rules,row))) return;
        if (retained.empty()) return;
        const auto apron=Art::HighApproachDepth[span.paved];
        for (int r=-apron;r<=span.Length()+apron;++r) for (int lane=-half;lane<=half;++lane) {
            const auto p=span.At(r,lane);
            if (retained.contains(p)) continue;
            if (!map.Contains(p) || !scene.editable[map.Index(p)] || reserved.contains(p) ||
                scene.cells[map.Index(p)].elevation!=span.Floor()) return;
        }
        Accept(span,true,false,true);
    }

    void FromHead(const Axis& axis,const Bank& bank,const Survey& survey) {
        if (!axis.elevated || !map.Contains(bank.at) || !scene.selected[map.Index(bank.at)]) return;
        const auto along=axis.alongX ? Point{1,0} : Point{0,1};
        const auto step=bank.far ? Point{}-along : along;
        const int half=MapGenWoodBridges::HeadWidth/2;
        const auto edge=axis.alongX ? Point{0,-half} : Point{-half,0};
        // Never invent a substitute next to a misaligned or protected
        // opposing head. Keep independent parallel bridges independent.
        for (const auto& [line,ends] : survey.banks) {
            if (!line.elevated || line.alongX!=axis.alongX ||
                std::abs(line.across-axis.across)>2*half) continue;
            for (const auto& end : ends) {
                const auto delta=end.at-bank.at;
                const int d=delta.x*step.x+delta.y*step.y;
                if (d>0 && d<=BridgeSpan::MaximumHighLength) return;
            }
        }
        const int apron=Art::HighApproachDepth[axis.paved];
        int room=0,pier=0;
        for (int d=1;d<=BridgeSpan::MaximumHighLength+apron;++d) {
            const auto p=bank.at+Point{d*step.x,d*step.y};
            if (!map.Contains(p) || !scene.selected[map.Index(p)]) break;
            if (survey.piers[axis.alongX].contains(p+edge)) {
                if (pier || !axis.paved) return;
                pier=d;
            }
            room=d;
        }
        // Use the middle of the available run, or mirror the retained
        // landing around a real pier, subject to native pier clearances.
        const int length=pier ? std::max(2*pier,BridgeSpan::MinimumPierLength) : room/2;
        if (length+apron>room || length<BridgeSpan::MinimumHighLength) return;
        const auto mate=bank.at+Point{length*step.x,length*step.y};
        BridgeSpan span{bank.far ? mate : bank.at,bank.far ? bank.at : mate,axis.level,axis.paved,true};
        span.SetHead(0,bank.wet);
        span.SetHead(length,bank.wet);
        if (pier) span.piers.push_back(bank.far ? length-pier : pier);
        FreeSpan(span);
    }

    void FromPier(bool x,Point origin,const Survey& survey) {
        const auto kit=rules.BridgePier(x);
        if (kit.empty()) return;
        const auto first=origin+kit.front().offset;
        if (!map.Contains(first) || !scene.selected[map.Index(first)]) return;
        const int level=scene.cells[map.Index(first)].elevation-kit.front().elevation+4;
        const int radius=std::max({BridgeSpan::PierNear,BridgeSpan::PierFar,(BridgeSpan::MinimumPierLength+1)/2});
        const int half=MapGenWoodBridges::HeadWidth/2;
        const auto at=origin+(x ? Point{0,half} : Point{half,0});
        // A surviving head on this line already specifies the span.
        // If that span was blocked, a shorter one around the pier is
        // not a valid substitute.
        for (const auto& [axis,banks] : survey.banks) {
            if (!axis.elevated || axis.alongX!=x || std::abs(axis.across-(x ? at.y : at.x))>2*half) continue;
            for (const auto& bank : banks) {
                const auto d=bank.at-at;
                if (std::abs(x ? d.x : d.y)<=BridgeSpan::MaximumHighLength) return;
            }
        }
        const auto side=x ? Point{radius,0} : Point{0,radius};
        BridgeSpan span{at-side,at+side,level,true,true};
        span.piers.push_back(radius);
        span.SetHead(0,true);
        span.SetHead(span.Length(),true);
        FreeSpan(span);
    }

    void Accept(BridgeSpan span,bool existing,bool retainedHeads=false,bool planned=false) {
        if (!span.NativeExtent() || span.level>14 || !map.Contains(span.first) || !map.Contains(span.last)) return;
        if (existing && !NearSelection(map,span,scene)) return;
        if (std::ranges::any_of(scene.restoredBridges,[&](const auto& active){return span.Overlap(active).has_value();})) return;
        if (std::ranges::any_of(scene.crossings,[&](const auto& active){return span.Overlap(active.span).has_value();})) return;
        Patch missing;
        if (span.elevated) {
            LocatePier(span);
            for (int r : {0,span.Length()}) if (!RestoreMount(map,scene,image,span.Head(rules,r),missing)) return;
            if (!IndexPierDamage(map,rules,image,span)) return;
            for (int r : span.piers) {
                auto support=span.Pier(rules,r);
                const auto art=rules.DamagedPier(span.AlongX(),image[map.Index(span.At(r))].tile);
                if (!art.frames.empty()) support.frames=art.frames;
                if (!RestoreMount(map,scene,image,support,missing)) return;
            }
        }
        if (!RestoreDeck(map,scene,image,span,missing)) return;
        if (!existing && missing.empty()) return;
        if (!missing.empty() && !span.ValidExtent()) return;
        if (planned || (retainedHeads && span.elevated && NeedsBanks(span))) {
            Sketch(span,missing,planned);
            return;
        }
        // A deleted overlay row may have lost a single water frame at
        // the same time. Only a complete ring of original water frames
        // on the same plane identifies this missing ground unambiguously.
        if (existing && span.elevated) for (auto& [p,cell] : missing) {
            if (cell.overlay==255 || cell.tile || !scene.editable[map.Index(p)]) continue;
            if (std::ranges::all_of(Direction,[&](Point d) {
                if (!map.Contains(p+d)) return false;
                const auto& c=scene.cells[map.Index(p+d)];
                return c.elevation==span.Floor() && !c.slope && rules.IsWaterFrame(c.tile,c.subTile);
            })) {
                cell.tile=rules.WaterTile();
                cell.elevation=static_cast<std::uint8_t>(span.Floor());
            }
        }
        // Combining an overlay with a uniquely recovered ground frame
        // is legal. Competing mounts or decks still conflict.
        for (const auto& [p,cell] : missing) if (reserved.contains(p)) {
            const auto& base=image[map.Index(p)];
            if (base.overlay!=255 || cell.overlay==255 || base.tile!=cell.tile ||
                base.subTile!=cell.subTile || base.elevation!=cell.elevation) return;
        }
        Patch saved;
        for (const auto& [p,cell] : missing) saved.emplace(p,image[map.Index(p)]);
        for (const auto& [p,cell] : missing) image[map.Index(p)]=cell;
        try {
            span=ReadBridgeSpans(map,rules,image,nullptr,&span).front();
        } catch (const std::runtime_error&) {
            for (const auto& [p,cell] : saved) image[map.Index(p)]=cell;
            return;
        }
        for (const auto& [p,cell] : missing) {
            if (reserved.insert(p).second) scene.fragments.emplace_back(p,cell);
            else std::ranges::find(scene.fragments,p,[](const auto& f){return f.first;})->second=cell;
        }
        // High side lanes have no overlay. They still need their original
        // vertical clearance, including the exposed floor of a broken gap.
        if (span.elevated) for (int r=span.DeckFirst();r<span.DeckPast();++r) for (int lane=-1;lane<=1;++lane) {
            const auto p=span.At(r,lane);
            if (!reserved.contains(p)) scene.editable[map.Index(p)]=false;
        }
        const int depth=span.elevated ? Art::HighApproachDepth[span.paved] : 1;
        for (int side : {0,1}) for (int d=1;d<=depth;++d) for (int lane=-1;lane<=1;++lane) {
            const auto p=span.At(side ? span.Length()+d : -d,lane);
            if (map.Contains(p) && scene.editable[map.Index(p)])
                scene.landings.emplace_back(p,image[map.Index(p)].elevation);
        }
        if (existing) Expose(map,span,scene);
        scene.restoredBridges.push_back(std::move(span));
    }
};

bool IntactPiece(const MapDomain& map,const SelectionScene& scene,const CliffShape& shape,
    int tile,Point origin,int level)
{
    for (const auto& frame : shape.frames) {
        const auto p=origin+frame.offset;
        if (!map.Contains(p)) return false;
        const auto& c=scene.cells[map.Index(p)];
        if (c.tile!=tile || c.subTile!=frame.subTile || c.slope!=frame.slope ||
            c.elevation!=level+frame.elevation) return false;
    }
    return true;
}

// A fully erased terminal can still have a complete approach and retained
// deck rows. Existing overlays are evidence only; the reader checks their
// stations, wear, lane numbers and exact alignment with both road sockets.
bool AvailableLane(const SelectionScene& scene,std::size_t i,bool x,bool paved)
{
    const auto t=scene.cells[i].overlay;
    return scene.writable[i] || (Art::Low(t) && Art::LowAlongX(t)==x && Art::PavedLow(t)==paved);
}

// A pair of bare road sockets authorizes just the straight native crossing
// between them. Require a complete shore at every transition on each lane.
// The overlay cannot repair, displace or borrow a missing bank underneath.
bool CrossingFits(const BridgeDraft& draft,const BridgeSpan& span,const std::map<Point,int>& claims)
{
    const auto& [map,rules,scene,image,reserved]=draft;
    for (int lane=-1;lane<=1;++lane) {
        bool previousWet=false,previousShore=false;
        int transitions=0;
        for (int row=0;row<=span.Length();++row) {
            const auto p=span.At(row,lane);
            if (!map.Contains(p) || reserved.contains(p)) return false;
            const auto i=map.Index(p);
            const auto& c=image[i];
            if (!AvailableLane(scene,i,span.AlongX(),span.paved) || c.slope || c.elevation!=span.level) return false;
            const auto claim=claims.find(p);
            if (claim!=claims.end() && (claim->second!=1 || (p!=span.first && p!=span.last))) return false;
            const auto* shape=rules.DecodeShape(c.tile);
            const bool shore=shape && shape->family==Family::Shore;
            bool wet=rules.IsWaterFrame(c.tile,c.subTile);
            if (shore) {
                const auto f=std::ranges::find(shape->frames,c.subTile,&CliffFrame::subTile);
                if (f==shape->frames.end() || !IntactPiece(map,scene,*shape,c.tile,p-f->offset,span.level)) return false;
                wet=WetShoreFrame(*f);
            } else if (wet) {
                const auto water=[&](const WaterImage& native){return native.tile==c.tile;};
                if (!std::ranges::any_of(rules.WaterImages(1),water) &&
                    !std::ranges::any_of(rules.WaterImages(2),water)) return false;
            } else if (!rules.IsFlatGround(c.tile,c.subTile)) return false;
            if (wet!=previousWet) {
                if (!row || (!shore && !previousShore)) return false;
                ++transitions;
            }
            previousWet=wet;
            previousShore=shore;
        }
        // A projecting tongue of shore may briefly dry one lane.
        if (previousWet || transitions<2) return false;
    }
    return true;
}
}

void PlanSelectionBridges(const MapDomain& map,const CliffRules& rules,SelectionScene& scene)
{
    Survey survey;
    for (int y=1;y<map.Extent();++y) {
        const auto [lo,hi]=map.AxisRange(y);
        for (int x=lo;x<=hi;++x) survey.Observe(rules,{x,y},scene.cells[map.Index({x,y})]);
    }
    if (survey.banks.empty() && survey.piers[0].empty() && survey.piers[1].empty()) return;
    BridgeDraft draft(map,rules,scene);
    for (const auto& [axis,banks] : survey.banks) {
        // Never jump over another surviving end in search of a better fit.
        for (auto a=banks.begin(),b=std::next(a);b!=banks.end();++a,++b) {
            if (a->far || !b->far || a->at==b->at) continue;
            BridgeSpan span{a->at,b->at,axis.level,axis.paved,axis.elevated};
            if (span.elevated) {
                span.SetHead(0,a->wet);
                for (int row=span.DeckFirst();row<span.DeckPast();++row) {
                    const auto origin=span.Pier(rules,row).origin;
                    const auto& c=draft.image[map.Index(span.At(row))];
                    const auto art=rules.DamagedPier(axis.alongX,c.tile);
                    const auto frame=std::ranges::find(art.frames,c.subTile,&RampFrame::subTile);
                    if (survey.piers[axis.alongX].contains(origin) ||
                        (axis.paved && frame!=art.frames.end() && origin+frame->offset==span.At(row)))
                        span.piers.push_back(row);
                }
            }
            const auto before=scene.restoredBridges.size()+scene.crossings.size();
            draft.Accept(span,true,true);
            if (span.elevated && scene.restoredBridges.size()+scene.crossings.size()==before &&
                span.ValidExtent() && NearSelection(map,span,scene))
                draft.KeepUnresolved(span);
        }
    }
    for (const auto& [axis,banks] : survey.banks)
        if (axis.elevated && banks.size()==1) draft.FromHead(axis,*banks.begin(),survey);
    for (bool x : {false,true}) for (auto p : survey.piers[x]) draft.FromPier(x,p,survey);
}

void PlanSelectionCrossings(const MapDomain& map,const CliffRules& rules,SelectionScene& scene,
    std::span<const Mouth> ports)
{
    using Socket=std::tuple<Family,CliffPort,int>;
    std::set<Socket> all;
    for (const auto& m : ports) all.emplace(m.family,m.port,m.datum);
    std::map<Socket,const Mouth*> roads;
    std::map<Point,int> claims;
    for (const auto& m : ports) {
        const auto next=Across(m.port);
        if (!map.Contains(next.cell) || all.contains({m.family,next,m.datum})) continue;
        ++claims[next.cell];
        if (!CliffRules::Material(m.family) || m.port.facing>=4 || m.piece>=scene.pieces.size()
            || !AvailableLane(scene,map.Index(next.cell),m.port.facing%2!=0,m.family==Family::Highway)) continue;
        const auto& piece=scene.pieces[m.piece];
        if (!piece.shape || piece.shape->family!=m.family || piece.datum!=m.datum ||
            !IntactPiece(map,scene,*piece.shape,piece.tile,piece.origin,piece.datum)) continue;
        roads.emplace(Socket{m.family,m.port,m.datum},&m);
    }
    // Two opposing wall sockets exactly one abutment apart establish a
    // bank even if every head frame has gone. A deck fragment or a pair
    // of real road approaches must also establish the material and axis.
    using Site=std::tuple<Point,int,int>;
    std::map<Site,bool> openings;
    for (const auto& m : ports) {
        if (m.family!=Family::Cliff && m.family!=Family::WaterCliff) continue;
        const auto inlet=Across(m.port);
        if (!map.Contains(inlet.cell) || !scene.editable[map.Index(inlet.cell)]) continue;
        const int out=CliffOutward(inlet);
        if (inlet.facing!=(out+3)%4) continue;
        const auto tangent=Direction[(out+1)%4];
        const auto center=inlet.cell+tangent+tangent;
        const auto wall=BridgeSpan::HeadWall({center,out});
        if (PortAtEdge(wall.front(),true)!=inlet) continue;
        const auto remote=Across(PortAtEdge(wall.back(),false));
        bool wet=m.family==Family::WaterCliff;
        if (!all.contains({m.family,remote,m.datum})) {
            // A corner shared by the two cliff catalogues can have
            // lost its last visible water frame along with the head.
            const auto other=wet ? Family::Cliff : Family::WaterCliff;
            const auto neutral=wet ? remote.cell : m.port.cell;
            if (!all.contains({other,remote,m.datum}) || !map.Contains(neutral) ||
                !scene.sharedWalls.contains(scene.cells[map.Index(neutral)].tile)) continue;
            wet=true;
        }
        openings.emplace(Site{center,out,m.datum+4},wet);
    }
    if (roads.size()<2 && openings.empty()) return;
    BridgeDraft draft(map,rules,scene);
    if (!openings.empty()) {
        Survey survey;
        for (int y=1;y<map.Extent();++y) {
            const auto [lo,hi]=map.AxisRange(y);
            for (int x=lo;x<=hi;++x) survey.Observe(rules,{x,y},scene.cells[map.Index({x,y})]);
        }
        for (const auto& [site,wet] : openings) {
            const auto& [center,out,z]=site;
            const bool alongX=out%2!=0;
            for (bool paved : {false,true})
                survey.banks[{alongX,paved,true,alongX ? center.y : center.x,z}].insert({center,out==0 || out==3,wet,true});
        }
        for (const auto& [axis,ends] : survey.banks) if (axis.elevated) {
            for (auto a=ends.begin(),b=std::next(a);b!=ends.end();++a,++b) {
                if (a->far || !b->far || (!a->inferred && !b->inferred)) continue;
                BridgeSpan span{a->at,b->at,axis.level,axis.paved,true};
                if (!span.ValidExtent()) continue;
                span.SetHead(0,a->wet);
                span.SetHead(span.Length(),b->wet);
                bool deck=false;
                for (int row=span.DeckFirst();row<span.DeckPast();++row) {
                    const auto p=span.At(row);
                    if (map.Contains(p) && scene.cells[map.Index(p)].overlay==Art::HighOverlay(axis.alongX,axis.paved))
                        deck=true;
                    if (survey.piers[axis.alongX].contains(span.Pier(rules,row).origin)) span.piers.push_back(row);
                }
                const auto passage=span.Passage();
                if (!deck && !std::ranges::all_of(passage.ports,[&](const auto& mouth) {
                    const auto at=Across(At(mouth.seam,span.first));
                    return roads.contains({mouth.family,at,axis.level});
                })) continue;
                const auto before=scene.restoredBridges.size();
                draft.Accept(span,true);
                if (deck && scene.restoredBridges.size()==before) draft.KeepUnresolved(span);
            }
        }
    }
    for (const auto& [key,from] : roads) {
        const auto& [family,port,z]=key;
        if (port.facing!=1 && port.facing!=2) continue;
        const auto step=GridStep(port.facing);
        const bool paved=family==Family::Highway;
        const auto first=port.cell+step;
        auto last=first;
        for (int rows=1;rows<=BridgeSpan::GroundRows(paved);++rows,last=last+step) {
            if (!map.Contains(last) || !AvailableLane(scene,map.Index(last),step.x!=0,paved)
                || draft.reserved.contains(last)) break;
            const CliffPort opposite{last+step,port.facing^2,CliffPort::Center};
            const auto target=roads.find({family,opposite,z});
            if (target==roads.end()) continue;
            const BridgeSpan span{first,last,z,paved};
            if (target->second->piece!=from->piece && span.ValidExtent() &&
                span.Accepts(0,port,z) && span.Accepts(span.Length(),opposite,z) &&
                CrossingFits(draft,span,claims)) draft.Accept(span,false);
            break;
        }
    }
}

void CommitSelectionBridges(const MapDomain& map,const CliffRules& rules,SelectionScene& scene,
    SelectionResult& result,std::set<int>& blocked)
{
    // The overlay and its banks form one edit. The initial row can sit
    // on a retained abutment, outside the editable terrain component.
    std::vector<std::set<int>> areas(scene.crossings.size());
    std::vector<bool> valid(scene.crossings.size());
    for (std::size_t k=0;k<scene.crossings.size();++k) {
        const auto& [span,deck,mounts]=scene.crossings[k];
        const int depth=Art::HighApproachDepth[span.paved];
        for (int row=-depth;row<=span.Length()+depth;++row) for (int lane=-1;lane<=1;++lane) {
            const auto p=span.At(row,lane);
            if (!map.Contains(p)) continue;
            const auto area=scene.components[map.Index(p)];
            if (area>=0) areas[k].insert(area);
        }
        for (const auto& [p,f] : deck) {
            auto& c=result.cells[map.Index(p)];
            c.overlay=f.type;
            c.overlayData=f.frame;
        }
        try {
            valid[k]=ReadBridgeSpans(map,rules,result.cells,nullptr,&span).front()==span;
            if (valid[k]) continue;
        } catch (const std::runtime_error&) {}
        blocked.insert(areas[k].begin(),areas[k].end());
    }
    const auto failed=[&](const auto& ids) {
        return std::ranges::any_of(ids,[&](int id){return blocked.contains(id);});
    };
    // A retained strip can partition the two banks. Propagate rejection
    // across every affected component before publishing any deck.
    for (;;) {
        const auto before=blocked.size();
        for (const auto& ids : areas) if (failed(ids)) blocked.insert(ids.begin(),ids.end());
        if (before==blocked.size()) break;
    }
    for (std::size_t k=0;k<scene.crossings.size();++k) {
        const auto& [span,deck,mounts]=scene.crossings[k];
        if (valid[k] && !failed(areas[k])) {
            scene.restoredBridges.push_back(span);
            result.restored+=deck.size()+mounts.size();
            ++result.fixtures;
            continue;
        }
        for (const auto& [p,c] : mounts) result.cells[map.Index(p)]=scene.cells[map.Index(p)];
        for (const auto& [p,f] : deck) {
            auto& cell=result.cells[map.Index(p)];
            const auto& old=scene.cells[map.Index(p)];
            cell.overlay=old.overlay;
            cell.overlayData=old.overlayData;
        }
    }
}

void CheckSelectionBridges(const MapDomain& map,const CliffRules& rules,const SelectionScene& scene,
    std::span<const MapCell> cells)
{
    for (const auto& span : scene.restoredBridges)
        if (ReadBridgeSpans(map,rules,cells,nullptr,&span).front()!=span)
            throw std::runtime_error("selected bridge changed bank or deck during completion");
}
}
