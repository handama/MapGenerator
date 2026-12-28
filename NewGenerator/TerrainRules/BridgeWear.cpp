#include "../Gameplay.h"
#include "../../MapGenerator/MapGenBridgeTiles.h"

#include <algorithm>
#include <fstream>
#include <random>
#include <stdexcept>

namespace NewGenerator
{
namespace
{
namespace Art=MapGenBridgeTiles;
constexpr int MaxWorn=6;

struct Deck {
    bool high,paved,x;
    Point Along() const { return Direction[x ? 1 : 2]; }
    int Half() const { return high ? 0 : 1; }
    Point Lane(int n) const { return x ? Point{0,n} : Point{n,0}; }
    Art::DamageArt Pattern(bool cut) const {
        return high ? Art::HighDamage(x,cut) : Art::LowDamage(x,paved,cut);
    }
    std::pair<int,int> Worn(int part,int lane) const {
        if (!high) return {part,Art::LowDamageFrame(part,lane)};
        if (part<0) return {255,0};
        return {Art::HighOverlay(x,paved),part};
    }
    std::pair<int,int> Original(Point p,int lane) const {
        if (high) return {Art::HighOverlay(x,paved),Art::IntactHighFrame(x)};
        return {Art::LowOverlay(x,(x ? p.x : p.y)-1,1,2,paved),lane+1};
    }
};

std::pair<int,int> Layer(const MapCell& c) { return {c.overlay,c.overlayData}; }
void Write(MapCell& c,std::pair<int,int> art)
{
    c.overlay=static_cast<std::uint8_t>(art.first);
    c.overlayData=static_cast<std::uint8_t>(art.second);
}
std::string At(Point p) { return "("+std::to_string(p.x)+","+std::to_string(p.y)+")"; }

// A break changes only the native variant on an existing mount. Keep
// the full ten-frame footprint. Readback proves it before restoring
// the structural view used to recover the complete bridge span.
void ReplaceSupport(const MapDomain& domain,std::span<MapCell> cells,Point center,bool x,
    std::span<const RampFrame> from,std::span<const RampFrame> to)
{
    const auto origin=center-(x ? Point{0,2} : Point{2,0});
    if (!domain.Contains(origin) || from.empty() || from.size()!=to.size())
        throw std::runtime_error("invalid exit pier at "+At(center));
    const int floor=cells[domain.Index(origin)].elevation;
    for (std::size_t i=0;i<from.size();++i) {
        const auto p=origin+from[i].offset;
        if (!domain.Contains(p)) throw std::runtime_error("partial exit pier at "+At(p));
        auto& c=cells[domain.Index(p)];
        if (from[i].offset!=to[i].offset || c.tile!=from[i].tile || c.subTile!=from[i].subTile || c.elevation!=floor+from[i].elevation ||
            c.slope!=from[i].slope || (p==center && c.overlay!=255))
            throw std::runtime_error("invalid exit pier frame at "+At(p));
        c.tile=to[i].tile;
        c.subTile=to[i].subTile;
        c.elevation=static_cast<std::uint8_t>(floor+to[i].elevation);
        c.slope=to[i].slope;
    }
}

bool On(const BridgeSpan& span,const BridgeDamage& change,const std::set<Point>* damaged=nullptr)
{
    if (span.elevated!=change.elevated || span.paved!=change.paved ||
        span.AlongX()!=(change.begin.y==change.end.y)) return false;
    const int a=span.AlongX() ? change.begin.x-span.first.x : change.begin.y-span.first.y;
    const int b=span.AlongX() ? change.end.x-span.first.x : change.end.y-span.first.y;
    if (span.At(a)!=change.begin || span.At(b)!=change.end || a>=b ||
        span.exitSide!=change.exitSide) return false;
    if (change.exitSide>=0) {
        if (!change.elevated || !change.paved || !change.broken) return false;
        using MapGenWoodBridges::DecorativeStubMinimum;
        if (change.exitSide==0) {
            if (a || span.DeckPast()-b<DecorativeStubMinimum) return false;
            return std::ranges::none_of(span.piers,[&](int r){return std::abs(r-b)<2 || r==b-2;});
        }
        if (b!=span.Length() || a-span.DeckFirst()+1<DecorativeStubMinimum) return false;
        return std::ranges::none_of(span.piers,[&](int r){return std::abs(r-a)<2;});
    }
    return a>=std::max(1,span.DeckFirst()) && b<std::min(span.Length(),span.DeckPast()) &&
        std::ranges::none_of(span.piers,[&](int row) {
            if (row<a || row>b) return false;
            return !change.broken || !change.elevated || !change.paved ||
                !(span.scenic==std::pair{a,b} || (damaged && damaged->contains(span.At(row))));
        });
}

// A lone native end needs an open water corridor. As in the original
// bridge survey, the first two rows after the tip must be missing. A
// strip of dry ground may support an intact exit, never a missing deck.
bool OpenTip(const MapDomain& map,const CliffRules& rules,std::span<const MapCell> cells,
    const BridgeSpan& span,const BridgeDamage& part)
{
    if (!On(span,part)) return false;
    const auto point=part.exitSide ? part.begin : part.end;
    const int tip=point.x+point.y-span.first.x-span.first.y;
    const int outward=part.exitSide ? 1 : -1;
    const int gap=part.exitSide ? span.Length()-tip : tip;
    constexpr int minimumGap=2;
    if (gap<minimumGap) return false;
    const int floor=span.Floor();
    if (rules.WreckPier(span.AlongX(),0).empty() || rules.WreckPier(span.AlongX(),1).empty()) {
        if (std::ranges::any_of(span.piers,[&](int r){return (r-tip)*outward>0;})) return false;
    }
    for (int step=0;step<=gap;++step) {
        const int row=tip+outward*step;
        bool visible=false,nextVisible=false,waterEdge=true;
        for (int lane=-1;lane<=1;++lane) {
            const auto p=span.At(row,lane);
            const bool inside=map.InsideLocalSize(p,floor);
            visible|=inside;
            nextVisible|=map.InsideLocalSize(span.At(row+outward,lane),floor);
            if (!map.Contains(p)) {
                if (step<=1) return false;
                continue;
            }
            const auto& c=cells[map.Index(p)];
            const bool support=step>1 && std::ranges::any_of(span.piers,[&](int r){return r==row || r+1==row;});
            const bool wet=support || (c.elevation==floor && !c.slope && rules.IsWaterFrame(c.tile,c.subTile));
            if ((inside || step<=1) && !wet) return false;
            if (step==gap) {
                const auto plain=[&](const WaterImage& image){return image.tile==c.tile;};
                waterEdge&=wet && (std::ranges::any_of(rules.WaterImages(1),plain)
                    || std::ranges::any_of(rules.WaterImages(2),plain));
            }
        }
        // Stop at the last visible wet cross-section if the missing
        // rows reach it. A tip already off screen still has to reach
        // ordinary water on all remaining lanes at the physical edge.
        if (step>=minimumGap && visible && !nextVisible) return true;
        if (step==gap) return waterEdge;
    }
    return false;
}

bool Paired(const MapDomain& map,const BridgeSpan& span,std::span<const RepairHut> huts)
{
    if (span.exitSide>=0) return false;
    for (int row : {0,span.Length()}) {
        const RepairEnd end{span.Landing(row),span.elevated};
        if (!map.Contains(end.Center())) continue;
        for (const auto& hut : huts)
            if (hut.center==end.Center() && hut.level==end.bank.z) return true;
    }
    return false;
}
}

// Derive the structural deck independently from raw YRM. Only a paved
// high tip facing an empty ray all the way out can be a one-ended break.
// Internal breaks still need the complete directed pair. ReadIntactSpans
// validates every restored footprint, bank, pier and physical edge.
std::vector<BridgeSpan> ReadBridgeSpans(const MapDomain& domain,const CliffRules& rules,
    std::span<const MapCell> cells,std::vector<BridgeDamage>* damage,const BridgeSpan* only)
{
    std::vector<BridgeDamage> found;
    std::vector<MapCell> restored;
    std::set<Point> wrecks;
    std::set<Point> used;
    // A raised, one-sided pier is itself the terminal of a broken
    // carriageway. Its centre has no overlay. Locate it from the TMP
    // subframe, then verify all frames before reading the underlying span.
    const auto support=[&](Point p,bool x) -> CliffRules::PierArt {
        if (!domain.Contains(p)) return {};
        const auto& c=cells[domain.Index(p)];
        if (c.overlay!=255 || !c.tile) return {};
        const auto art=rules.DamagedPier(x,c.tile);
        const auto f=std::ranges::find(art.frames,c.subTile,&RampFrame::subTile);
        if (f==art.frames.end() || f->offset!=(x ? Point{0,2} : Point{2,0})) return {};
        return art;
    };
    // A local read follows just the retained centreline. Damage endpoints
    // and all their side lanes go through the same checks as a full map.
    if (only && (!domain.Contains(only->first) || !domain.Contains(only->last) || !only->NativeExtent()))
        throw std::runtime_error("invalid bridge bounds at "+At(only->first));
    for (int y=only ? only->first.y : 1;y<=(only ? only->last.y : domain.Extent()-1);++y) {
        const auto [lo,hi]=only ? std::pair{only->first.x,only->last.x} : domain.AxisRange(y);
        for (int x=lo;x<=hi;++x) {
            const Point p{x,y};
            const auto& head=cells[domain.Index(p)];
            const int t=head.overlay;
            const bool possiblePier=t==255 && head.tile;
            const bool pierX=possiblePier && support(p,true).intactSide<0;
            const bool pierStart=pierX || (possiblePier && support(p,false).intactSide<0);
            if (!pierStart && !Art::High(t) && (!Art::Low(t) || head.overlayData!=1)) continue;
            const bool elevated=pierStart || Art::High(t);
            const Deck deck{elevated,elevated ? pierStart || Art::PavedHigh(t) : Art::PavedLow(t),
                elevated ? pierX || Art::HighX(t) : Art::LowAlongX(t)};
            if (elevated && deck.paved && !pierStart && !used.contains(p)) {
                const auto art=deck.Pattern(true);
                const int side=head.overlayData==art.nearEnd ? 1 : head.overlayData==art.farEnd ? 0 : -1;
                if (side>=0) {
                    const auto step=Direction[deck.x ? (side ? 1 : 3) : (side ? 2 : 0)];
                    auto q=p+step;
                    while (domain.Contains(q) && Layer(cells[domain.Index(q)])==std::pair{255,0}) q=q+step;
                    if (!domain.Contains(q)) {
                        if (q==p+step) throw std::runtime_error("no water beyond exit tip at "+At(p));
                        if (restored.empty()) restored.assign(cells.begin(),cells.end());
                        for (auto v=p;v!=q;v=v+step) {
                            if (!used.insert(v).second) throw std::runtime_error("overlapping exit tail at "+At(v));
                            const auto& cell=cells[domain.Index(v)];
                            for (int k=0;k<2;++k) {
                                const auto wreck=rules.WreckPier(deck.x,k);
                                if (wreck.empty() || cell.tile!=wreck.front().tile) continue;
                                const auto frame=std::ranges::find(wreck,cell.subTile,&RampFrame::subTile);
                                if (frame==wreck.end() || frame->offset!=(deck.x ? Point{0,2}:Point{2,0})) continue;
                                ReplaceSupport(domain,restored,v,deck.x,wreck,rules.BridgePier(deck.x));
                                wrecks.insert(v);
                            }
                            if (!wrecks.contains(v)) Write(restored[domain.Index(v)],deck.Original(v,0));
                        }
                        found.push_back({side ? p : q-step,side ? q-step : p,true,true,true,side});
                        continue;
                    }
                }
            }
            for (bool broken : {false,true}) {
                const auto art=deck.Pattern(broken);
                if (pierStart ? !broken : Layer(head)!=deck.Worn(art.nearEnd,0)) continue;
                if (restored.empty()) restored.assign(cells.begin(),cells.end());
                const auto step=deck.Along();
                auto q=p;
                for (int length=1;;++length,q=q+step) {
                    const auto pier=broken && elevated && deck.paved ? support(q,deck.x) : CliffRules::PierArt{};
                    const bool last=pier.intactSide>0 ||
                        (domain.Contains(q) && Layer(cells[domain.Index(q)])==deck.Worn(art.farEnd,0));
                    if (!domain.Contains(q) || (!broken && length>MaxWorn) || (last && broken && length<3))
                        throw std::runtime_error("unpaired bridge damage at "+At(p));
                    const int symbol=length==1 ? art.nearEnd : last ? art.farEnd : art.middle;
                    if (!pier.frames.empty()) {
                        if (!used.insert(q).second || pier.intactSide!=(length==1 ? -1 : last ? 1 : 0))
                            throw std::runtime_error("reversed bridge support at "+At(q));
                        ReplaceSupport(domain,restored,q,deck.x,pier.frames,rules.BridgePier(deck.x));
                        wrecks.insert(q);
                        if (last) break;
                        continue;
                    }
                    for (int lane=-deck.Half();lane<=deck.Half();++lane) {
                        const auto at=q+deck.Lane(lane);
                        if (!domain.Contains(at) || !used.insert(at).second ||
                            Layer(cells[domain.Index(at)])!=deck.Worn(symbol,lane))
                            throw std::runtime_error("incomplete damaged bridge row at "+At(at));
                        Write(restored[domain.Index(at)],deck.Original(q,lane));
                    }
                    if (last) break;
                }
                found.push_back({p,q,elevated,deck.paved,broken});
            }
        }
    }
    auto spans=ReadIntactSpans(domain,rules,restored.empty() ? cells : std::span<const MapCell>(restored),only);
    std::set<Point> cuts;
    for (const auto& change : found) {
        const auto span=std::ranges::find_if(spans,[&](const auto& s){return On(s,change,&wrecks);});
        if (span==spans.end() || (change.broken && !cuts.insert(span->first).second))
            throw std::runtime_error("damage has no single span at "+At(change.begin));
        if (change.exitSide>=0) {
            for (int r:span->piers) if (const auto p=span->At(r); used.contains(p) && !wrecks.erase(p))
                throw std::runtime_error("intact pier in exposed tail at "+At(p));
            if (!OpenTip(domain,rules,cells,*span,change))
                throw std::runtime_error("invalid exposed exit at "+At(change.begin));
        } else if (change.broken && change.paved) {
            const auto index=[&](Point p) { return p.x+p.y-span->first.x-span->first.y; };
            const int a=index(change.begin),b=index(change.end);
            for (const int row : span->piers)
                if (row>=a && row<=b && !wrecks.erase(span->At(row)))
                    throw std::runtime_error("intact pier in broken span at "+At(span->At(row)));
            using namespace MapGenWoodBridges;
            if (!span->elevated || a-span->DeckFirst()+1<DecorativeStubMinimum ||
                span->DeckPast()-b<DecorativeStubMinimum || b-a-1<DecorativeGapMinimum ||
                b-a-1>DecorativeGapMaximum)
                throw std::runtime_error("invalid scenic bridge arms at "+At(change.begin));
            for (int r=a+1;r<b;++r) for (int lane=-1;lane<=1;++lane) {
                const auto p=span->At(r,lane);
                const auto& c=cells[domain.Index(p)];
                const auto art=rules.DamagedPier(span->AlongX(),c.tile);
                const auto frame=std::ranges::find(art.frames,c.subTile,&RampFrame::subTile);
                const bool supportFrame=frame!=art.frames.end() && (!art.intactSide ||
                    (art.intactSide<0 && (span->AlongX() ? frame->offset.x : frame->offset.y)==1));
                if (c.overlay!=255 || c.slope || (supportFrame ? c.elevation!=span->Floor()+frame->elevation :
                    c.elevation!=span->Floor() || !rules.IsWaterFrame(c.tile,c.subTile)))
                    throw std::runtime_error("interrupted scenic sea gap at "+At(p));
            }
            span->scenic=std::pair{a,b};
        }
        const auto step=Direction[span->AlongX() ? 1 : 2];
        if (used.contains(change.begin-step) || used.contains(change.end+step))
            throw std::runtime_error("adjacent bridge damage at "+At(change.begin));
    }
    if (!wrecks.empty()) throw std::runtime_error("unclaimed ruined pier at "+At(*wrecks.begin()));
    if (damage) *damage=std::move(found);
    return spans;
}

LocalWalkGraph PlayableMap::Traffic(std::span<const std::uint8_t> slopes,
    std::span<const BridgeDamage> changes) const
{
    LocalWalkGraph travel(domain,walkable,paving.ramps,slopes);
    for (const auto& link : bridges.spans) {
        const auto& span=link.span;
        const auto gap=std::ranges::find_if(changes,[&](const auto& part){return part.broken && On(span,part);});
        if (gap==changes.end()) { span.Attach(travel); continue; }
        // A collapsed upper deck leaves its floor unchanged. On the tile
        // plane the surviving arms run up to, but never across, the gap.
        if (span.elevated) continue;
        span.Attach(travel);
        std::vector<Point> missing;
        const Deck deck{false,span.paved,span.AlongX()};
        for (auto p=gap->begin+deck.Along();p!=gap->end;p=p+deck.Along())
            for (int lane=-1;lane<=1;++lane) missing.push_back(p+deck.Lane(lane));
        travel.RestrictToAxis(std::move(missing),MapDomain::Outside,span.AlongX());
    }
    return travel;
}

namespace
{
bool ConnectedBanks(const BridgeSpan& span,const LocalWalkGraph& network)
{
    const auto label=network.Components().label;
    for (int lane=-1;lane<=1;++lane) {
        const auto a=span.At(-1,lane),b=span.At(span.Length()+1,lane);
        if (!network.Domain().InsideLocalSize(a,span.level) || !network.Domain().InsideLocalSize(b,span.level))
            return false;
        const auto first=label[network.Index(a)];
        if (!first || first!=label[network.Index(b)]) return false;
    }
    return true;
}
}

void PlayableMap::ApplyBridgeWear(std::span<const RepairHut> huts,std::span<const std::uint8_t> slopes,const PathGraph* paths)
{
    if (bridges.spans.empty()) return;
    std::ofstream log,changes,exits;
    if (!stages.empty()) {
        log.exceptions(std::ios::failbit|std::ios::badbit);
        changes.exceptions(std::ios::failbit|std::ios::badbit);
        exits.exceptions(std::ios::failbit|std::ios::badbit);
        exits.open(stages/"exit-bridge-wear.tsv");
        exits<<"node\tbank-x\tbank-y\ttips\tdraw\tbroken\n";
        log.open(stages/"bridge-damage.tsv");
        log<<"node\tfirst-x\tfirst-y\tlast-x\tlast-y\televated\tpaved\tbroken\troll\tcondition\n";
        changes.open(stages/"damage-frames.tsv");
        changes<<"node\tx\ty\told-type\told-frame\ttype\tframe\n";
    }
    struct Weather {
        const PathBridge* link;
        int first,last;
        bool gap;
        int roll;
        BridgeDamage Part() const {
            const auto& s=link->span;
            return {s.At(first),s.At(last),s.elevated,s.paved,gap,s.exitSide};
        }
    };
    // Surface wear may be local. A real cut changes traffic. Reserve all
    // cuts in the same proposal before testing either bank of any member.
    std::map<std::size_t,std::vector<Weather>> gaps;
    std::map<std::size_t,std::size_t> cohort;
    std::map<std::size_t,std::uint32_t> draws;
    // A random gap must not turn two independent routes back into a
    // single bottleneck at game start. Count physical crossings, not
    // the number of lanes, and price each complete symmetry group.
    std::set<const PathBridge*> crossings;
    if (hydrology.ExtraIslandDecks(domain)) {
        const auto coast=IslandBankValues(domain,hydrology);
        for (const auto& link : bridges.spans) {
            const auto& s=link.span;
            if (!s.Repairable() || !link.symmetryGroup) continue;
            const auto u=coast[domain.Index(s.At(-1))],v=coast[domain.Index(s.At(s.Length()+1))];
            if (u && v && u!=v) crossings.insert(&link);
        }
    }
    const auto publish=[&](std::span<const Weather> pending,bool complete) {
        bool clear=complete;
        if (clear && pending.front().gap && pending.front().link->span.Repairable()) {
            const auto lost=std::ranges::count_if(pending,[&](const auto& change){
                return crossings.contains(change.link);
            });
            auto projected=damage;
            for (const auto& change : pending) projected.push_back(change.Part());
            auto network=Traffic(slopes,projected);
            clear=(!lost || int(crossings.size())-lost>=2)
                && std::ranges::all_of(pending,[&](const auto& edit){return ConnectedBanks(edit.link->span,network);})
                && KeepsApproaches(network);
            if (clear && lost) for (const auto& change : pending) crossings.erase(change.link);
        }
        for (const auto& change : pending) {
            const auto& link=*change.link;
            const auto& span=link.span;
            const auto first=change.first,last=change.last;
            const auto gap=change.gap;
            const Deck deck{span.elevated,span.paved,span.AlongX()};
            const auto part=change.Part();
            log<<link.node<<'\t'<<part.begin.x<<'\t'<<part.begin.y<<'\t'<<part.end.x<<'\t'<<part.end.y<<'\t'
                <<span.elevated<<'\t'<<span.paved<<'\t'<<gap<<'\t'<<change.roll;
            if (!clear) {
                log<<"\tkept-connection\n";
                continue;
            }
            damage.push_back(part);
            const auto art=deck.Pattern(gap);
            for (int row=first;row<=last;++row) {
                if (span.exitSide>=0 && std::ranges::find(span.piers,row)!=span.piers.end()) {
                    const auto p=span.At(row);
                    const int variant=CoordinateHash(p.x,p.y,seed)&1;
                    ReplaceSupport(domain,cells,p,deck.x,rules.BridgePier(deck.x),rules.WreckPier(deck.x,variant));
                    continue;
                }
                const int piece=row==first && span.exitSide!=0 ? art.nearEnd :
                    row==last && span.exitSide!=1 ? art.farEnd : art.middle;
                for (int lane=-deck.Half();lane<=deck.Half();++lane) {
                    const auto p=span.At(row,lane);
                    auto& c=cells[domain.Index(p)];
                    if (Layer(c)!=deck.Original(p,lane)) throw std::runtime_error("occupied damage row at "+At(p));
                    const auto next=deck.Worn(piece,lane);
                    changes<<link.node<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<int(c.overlay)<<'\t'<<int(c.overlayData)
                        <<'\t'<<next.first<<'\t'<<next.second<<'\n';
                    Write(c,next);
                }
            }
            log<<(span.exitSide>=0 ? "\texit-break\n" : span.scenic ? "\tscenic\n" : gap ? "\tbroken\n" : "\tworn\n");
        }
    };
    for (const auto& link : bridges.spans) {
        const auto& span=link.span;
        if (!span.scenic && paths && paths->DrawnNode(link.node)) continue;
        if (link.symmetryGroup) ++cohort[link.symmetryGroup];
        const auto apply=[&](int first,int last,bool gap,int roll) {
            const Weather proposal{&link,first,last,gap,roll};
            if (gap && span.Repairable() && link.symmetryGroup) gaps[link.symmetryGroup].push_back(proposal);
            else publish({&proposal,1},true);
        };
        if (span.scenic) {
            if (Paired(domain,span,huts)) throw std::runtime_error("permanent gap acquired a repair hut at "+At(span.first));
            apply(span.scenic->first,span.scenic->second,true,-1);
            continue;
        }
        if (span.exitSide>=0 && span.elevated && span.paved) {
            const auto bank=span.exitSide ? span.first : span.last;
            std::mt19937 random(CoordinateHash(bank.x,bank.y,seed^0xb41d6eu));
            std::vector<int> tips;
            for (int row=span.DeckFirst();row<span.DeckPast();++row) {
                const BridgeDamage part{span.exitSide ? span.At(row) : span.first,
                    span.exitSide ? span.last : span.At(row),true,true,true,span.exitSide};
                const int outward=span.exitSide ? 1 : -1;
                if (!domain.InsideLocalSize(span.At(row),span.Floor()) ||
                    !domain.InsideLocalSize(span.At(row+2*outward),span.Floor())) continue;
                if (OpenTip(domain,rules,cells,span,part)) tips.push_back(row);
            }
            // One draw per eligible span, independent of the number of
            // legal tips. A wet tail can retain isolated ruined supports.
            const int roll=tips.empty() ? -1 : std::uniform_int_distribution<int>(0,3)(random);
            if (exits.is_open()) exits<<link.node<<'\t'<<bank.x<<'\t'<<bank.y<<'\t'<<tips.size()
                <<'\t'<<roll<<'\t'<<(roll>0)<<'\n';
            if (roll>0) {
                const int row=tips[std::uniform_int_distribution<std::size_t>(0,tips.size()-1)(random)];
                apply(span.exitSide ? row : 0,span.exitSide ? span.Length() : row,true,roll);
            }
            continue;
        }
        if (!Paired(domain,span,huts)) continue;
        const auto center=[&](int row) { return RepairEnd{span.Landing(row),span.elevated}.Center(); };
        const auto a=center(0),b=center(span.Length());
        const auto draw=CoordinateHash(a.x,a.y,CoordinateHash(b.x,b.y,seed^0xb41d6eu));
        std::mt19937 rng(link.symmetryGroup ? draws.try_emplace(link.symmetryGroup,draw).first->second : draw);
        struct Run { int first,length; };
        std::vector<Run> runs;
        const auto add=[&](int from,int past) { if (past-from>=2) runs.push_back({from,past-from}); };
        const int limit=std::min(span.Length(),span.DeckPast());
        int start=std::max(1,span.DeckFirst());
        for (int row : span.piers) {
            add(start,row);
            start=row+1;
        }
        add(start,limit);
        bool cut=false;
        for (auto roll=rng()%4;roll>=2 && !runs.empty();roll=rng()%4) {
            const auto candidates=!span.paved && !cut && roll==3 ?
                std::partition(runs.begin(),runs.end(),[](Run r){return r.length>=3;}) : runs.begin();
            const bool gap=candidates!=runs.begin();
            const auto selected=runs.begin()+rng()%((gap ? candidates : runs.end())-runs.begin());
            const auto run=*selected;
            runs.erase(selected);
            const int shortest=gap ? 3 : 2,longest=gap ? run.length : std::min(MaxWorn,run.length);
            const int count=shortest+rng()%(longest-shortest+1);
            const int first=run.first+rng()%(run.length-count+1),last=first+count-1;
            apply(first,last,gap,roll);
            cut|=gap;
            add(run.first,first-1);
            add(last+2,run.first+run.length);
        }
    }
    for (const auto& [group,edits] : gaps) publish(edits,edits.size()==cohort.at(group));
}

void PlayableMap::VerifyWear(std::span<const BridgeDamage> decoded,std::span<const std::uint8_t> slopes) const
{
    if (!std::ranges::is_permutation(decoded,damage)) throw std::runtime_error("bridge condition changed on export");
    if (domain.symmetry.Enabled()) {
        std::map<std::size_t,bool> condition;
        std::ofstream groups;
        if (!stages.empty()) {
            groups.open(stages/"symmetry-bridges.tsv");
            groups<<"group\tnode\tfirst-x\tfirst-y\tlast-x\tlast-y\tlevel\tlength\tbroken\tscenic\n";
        }
        for (const auto& link : bridges.spans) {
            const auto& s=link.span;
            if (!link.symmetryGroup) continue;
            const bool cut=std::ranges::any_of(decoded,[&](const auto& part){ return part.broken && On(s,part); });
            const auto [other,first]=condition.try_emplace(link.symmetryGroup,cut);
            if (!first && other->second!=cut) throw std::runtime_error("asymmetric bridge gap at "+At(s.first));
            groups<<link.symmetryGroup<<'\t'<<link.node<<'\t'<<s.first.x<<'\t'<<s.first.y<<'\t'<<s.last.x
                  <<'\t'<<s.last.y<<'\t'<<s.level<<'\t'<<s.Length()<<'\t'<<cut<<'\t'<<bool(s.scenic)<<'\n';
        }
    }
    if (decoded.empty()) return;
    const auto actual=Traffic(slopes,decoded);
    const auto repaired=Traffic(slopes,{});
    for (const auto& link : bridges.spans) for (const auto& part : decoded) {
        const auto& span=link.span;
        if (!On(span,part) || !part.broken || part.exitSide>=0) continue;
        if (span.scenic) {
            if (part.begin!=span.At(span.scenic->first) || part.end!=span.At(span.scenic->second))
                throw std::runtime_error("permanent break moved at "+At(part.begin));
            for (int i=span.scenic->first+1;i<span.scenic->second;++i) for (int k=-1;k<=1;++k) {
                const auto p=span.At(i,k);
                const auto& c=cells[domain.Index(p)];
                if (c.overlay!=255 || c.elevation!=span.Floor() || !paving.wet[domain.Index(p)])
                    throw std::runtime_error("interrupted scenic sea gap at "+At(p));
            }
            continue;
        }
        if (!ConnectedBanks(span,actual) || !ConnectedBanks(span,repaired))
            throw std::runtime_error("broken bridge is the last land connection at "+At(part.begin));
    }
}
}
