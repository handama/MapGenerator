#include "Gameplay.h"
#include "TerrainRules/Footprint.h"
#include "TerrainRules/ShoreBeach.h"
#include "../MapGenerator/MapGenBridgeTiles.h"
#include "MapCurves.h"
#include "../MapGenerator/MapGenConnectionAudit.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <queue>
#include <stdexcept>

namespace NewGenerator
{
namespace
{
std::ofstream Audit(const std::filesystem::path& dir,const char* name,const char* header)
{
    std::ofstream out;
    if (!dir.empty()) {
        out.exceptions(std::ios::failbit|std::ios::badbit);
        out.open(dir/name);
        out<<header<<'\n';
    }
    return out;
}

int Square(int x) { return x*x; }
int Distance2(Point a,Point b) { return Square(a.x-b.x)+Square(a.y-b.y); }

}

PlayableMap::PlayableMap(const MapDomain& map,const CliffRules& art,const TerrainDraft& locks,
    const PavingPlan& terrain,const PathBridges& links,const WaterPlan& coast,ServiceSpace& service,
    std::span<const RepairHut> huts,std::vector<MapCell>& surface,std::vector<int>& access,
    std::uint32_t random,const std::filesystem::path& directory)
    : domain(map),rules(art),fixed(locks),paving(terrain),bridges(links),hydrology(coast),space(service),
      cells(surface),walkable(access),seed(random),stages(directory),occupied(surface.size()),gradedFrames(surface.size()),
      startingRoad(surface.size())
{
    objects.naval=coast.layout==WaterLayout::Archipelago || coast.layout==WaterLayout::TeamContinent;
    space.reserved.resize(cells.size());
    const auto overlay=[&](int x,int y) -> int {
        return domain.Contains({x,y}) ? cells[domain.Index({x,y})].overlay : -1;
    };
    Each([&](Point p,std::size_t i) {
        const bool structure=MapGenBridgeTiles::HighDeckObjectClearance(p.x,p.y,overlay) || fixed.clearLandings[i] ||
            fixed.boundaryFrames[i] || cells[i].overlay!=255 ||
            (!fixed.overhead.empty() && fixed.overhead[i]) ||
            (!fixed.viewCeiling.empty() && (fixed.viewCeiling[i].visible || fixed.viewCeiling[i].cliffBack)) ||
            (!fixed.excludesApron.empty() && fixed.excludesApron[i]==TerrainDraft::ApronConflict::Attached);
        occupied[i]=structure || space.reserved[i] || fixed.keyFrames[i];
        // Bridge service inherits the road node stamps as reservations.
        // Keep them for scenery, but a level street junction is usable
        // ground in a starting plot. Physical approaches still take priority.
        if (!structure && (!space.reserved[i] || fixed.keyFrames[i]) && !cells[i].slope)
            startingRoad[i]=rules.BuildableRoad(cells[i].tile,cells[i].subTile);
    });
    // Unpainted corners of the native bank still need the same
    // clearance as a painted beach. Leave the visible shore art
    // eligible for scenery under the normal material rules.
    std::vector<bool> apron(cells.size());
    ReserveNativeAprons(domain,rules,paving,cells,apron);
    for (std::size_t i=0;i<cells.size();++i) if (apron[i] && !cells[i].tile) occupied[i]=true;
    const auto hold=[&](Point p) {
        if (domain.Contains(p)) {
            occupied[domain.Index(p)]=true;
            startingRoad[domain.Index(p)]=false;
        }
    };
    for (const auto& ramp : paving.ramps) {
        hold(ramp.origin+ramp.shape->upperLanding);
        hold(ramp.origin+ramp.shape->lowerLanding);
        for (const auto& [offset,level] : ramp.shape->treadClearance) hold(ramp.origin+offset);
    }
    for (const auto& landing : fixed.walkLandings) {
        hold(landing.at);
        if (landing.destination) hold(*landing.destination);
    }
    for (const auto& hut : huts) {
        hold(hut.at);
        MapGenConnections::ForEachTerrainViewHeightLimit({hut.at.x,hut.at.y},hut.level,12,
            [&](MapGenConnections::XY xy,int) { hold({xy.first,xy.second}); });
    }
    for (const auto& link : bridges.spans) {
        const auto& span=link.span;
        for (int row=-1; row<=span.Length()+1; ++row) for (int lane=-3; lane<=3; ++lane)
            hold(span.At(row,lane));
    }
}

bool PlayableMap::FreeFlat(Point at,int level) const
{
    if (!domain.Contains(at)) return false;
    const auto i=domain.Index(at);
    const auto& c=cells[i];
    return !occupied[i] && !gradedFrames[i] && !c.tile && !c.slope && c.overlay==255 && c.elevation==level && walkable[i]==level;
}

void PlayableMap::Reserve(Point at)
{
    const auto i=domain.Index(at);
    occupied[i]=space.reserved[i]=true;
}

// Erode the empty part of each flat by the radius of a Chebyshev ball.
// A plot's entire outer ring remains plain and walkable even after the
// transaction. A return to the ring from every surviving inward pocket
// still depends on the actual native frames and is checked at commit.
std::vector<PlayableMap::Plot> PlayableMap::LandformSites() const
{
    constexpr int minRadius=9,maxRadius=14;
    std::vector<int> clearance(cells.size());
    std::vector<Point> queue;
    int dry=0;
    Each([&](Point p,std::size_t i) {
        const int z=cells[i].elevation;
        if (walkable[i]>=0) ++dry;
        if (!FreeFlat(p,z) || !domain.InsideLocalSize(p,z)) return;
        clearance[i]=maxRadius;
        for (int d=0; d<8; ++d) {
            const auto peer=p+GridStep(d);
            if (!FreeFlat(peer,z) || !domain.InsideLocalSize(peer,z)) {
                clearance[i]=0;
                queue.push_back(p);
                return;
            }
        }
    });
    for (std::size_t j=0; j<queue.size(); ++j) {
        const auto p=queue[j];
        const int next=clearance[domain.Index(p)]+1;
        for (int d=0; d<8; ++d) {
            const auto peer=p+GridStep(d);
            if (!domain.Contains(peer)) continue;
            auto& level=clearance[domain.Index(peer)];
            if (next<level) {
                level=next;
                queue.push_back(peer);
            }
        }
    }
    struct Site { Point at; int radius; std::uint32_t rank; };
    std::vector<Site> candidates;
    Each([&](Point p,std::size_t i) {
        int radius=clearance[i];
        if (radius<minRadius) return;
        const auto& action=domain.symmetry;
        for (int k=1;k<action.order;++k) {
            const auto other=action.Map(p,k);
            if (other<=p || !domain.Contains(other) || cells[domain.Index(other)].elevation!=cells[i].elevation) return;
            radius=std::min(radius,clearance[domain.Index(other)]);
        }
        if (radius>=minRadius)
            candidates.push_back({p,radius,CoordinateHash(p.x,p.y,seed^0x4c414e44u)});
    });
    std::ranges::sort(candidates,[](const auto& a,const auto& b) {
        return std::tie(a.radius,a.rank,a.at)>std::tie(b.radius,b.rank,b.at);
    });
    const int normal=std::max(2,domain.Width()*domain.Height()/2400);
    const int target=normal+std::max(0,std::min(dry/2650-normal,(dry-17000)/2650));
    std::vector<Plot> plots;
    int pits=0;
    for (const auto& site : candidates) {
        if (int(plots.size())>=target) break;
        const int level=cells[domain.Index(site.at)].elevation;
        const int n=domain.symmetry.order;
        const bool pit=level>=4 && (level>8 || ((site.rank&1) && 3*(pits+n)<=int(plots.size())-pits));
        const auto before=plots.size();
        for (int k=0;k<n;++k) {
            const auto p=domain.symmetry.Map(site.at,k);
            if (std::ranges::any_of(plots,[&](const Plot& other) {
                const auto delta=p-other.center;
                return std::max(std::abs(delta.x),std::abs(delta.y))<=site.radius+other.radius;
            })) break;
            plots.push_back({p,site.radius,level,pit ? -4 : 4,site.rank});
        }
        if (plots.size()!=before+n) plots.resize(before);
        else if (pit) pits+=n;
    }
    return plots;
}

void TerrainGeneration::DecorateLandforms(PlayableMap& world,int wave)
{
    auto log=Audit(world.stages,"decorative-landforms.tsv","id\tx\ty\tradius\tlevel\trise\tseed\tpieces\tinterior\tresult");
    auto frames=Audit(world.stages,"decorative-frames.tsv","id\tx\ty\ttile\tsubtile\tlevel\tslope\twalkable");
    const auto plots=world.LandformSites();
    if (plots.empty()) return;
    auto traffic=world.Walking();
    const auto n=std::size_t(world.domain.symmetry.order);
    struct Draft {
        std::vector<std::tuple<Point,MapCell,int>> edits;
        std::size_t pieces=0;
        int interior=0;
        std::string reason;
    };
    const auto prepare=[&](std::size_t k,Draft& draft) {
        const auto& plot=plots[k];
        const auto [center,radius,level,rise,random]=plot;
        const int side=2*(radius+4);
        const Point middle{side,side};
        MapCurves local{{HeightField(side,side,level)}};
        auto& [map,regions,contours,water,wet,relay,original]=local.terrain;
        const int span=2*(radius-4);
        const int inset=random%std::max(1,span/3);
        regions={{0,0,{}},{0,rise,PlanLandformRims(middle,span-((random&1) ? inset : 0),
            span-((random&1) ? 0 : inset),random,rise<0)}};
        if (n>1) {
            map.symmetry=world.domain.symmetry;
            map.symmetry.center=middle;
            map.symmetry.sum=2*side;
            regions[1].rims=map.symmetry.Images(regions[1].rims,int(k%n));
        }
        contours=DescribeRegionLevels(regions,map);
        const RampPlan ramps;
        local.Connect(ramps,{},{});
        const auto before=local.Arrangement();
        std::optional<PavingPlan> result;
        // One closed draft per independent plot. A missing optional feature
        // never changes a structural contour or starts a second solve.
        try {
            if (contours.empty() || !std::ranges::all_of(contours,&Contour::closed))
                throw std::runtime_error("no closed rim");
            if (auto why=before.CheckSides()) throw std::runtime_error(why.Describe());
            const auto locks=StageKeyTerrain(map,{},{});
            auto chain=SolveContours(map,contours,world.rules,ramps,{},locks,water,wet,wave,random,{});
            if (auto why=CurveArrangement(map,chain.contours,{}).CheckPaving(before))
                throw std::runtime_error(why.Describe());
            result=CloseAndFillTerrain(map,level,{},world.rules,locks,std::move(chain),random,{});
        } catch (const std::runtime_error& e) {
            draft.reason=e.what();
            return;
        }
        auto& edits=draft.edits;
        auto& interior=draft.interior;
        bool fits=!result->placements.empty();
        Point first{side*2,side*2},last{};
        for (int y=1;y<map.Extent();++y) {
            const auto [lo,hi]=map.AxisRange(y);
            for (int x=lo;x<=hi;++x) {
                const auto& c=result->cells[map.Index({x,y})];
                if (!c.tile && c.elevation==level) continue;
                first.x=std::min(first.x,x); first.y=std::min(first.y,y);
                last.x=std::max(last.x,x); last.y=std::max(last.y,y);
            }
        }
        // Centre the actual occupied image, including native overhangs,
        // rather than the sampling rectangle of its guiding curve.
        const auto pivot=n>1 ? middle : Point{(first.x+last.x)/2,(first.y+last.y)/2};
        for (int y=1;y<map.Extent();++y) {
            const auto [lo,hi]=map.AxisRange(y);
            for (int x=lo;x<=hi;++x) {
                const auto& c=result->cells[map.Index({x,y})];
                if (!c.tile && c.elevation==level) continue;
                const auto offset=Point{x,y}-pivot;
                const auto p=center+offset;
                if (std::max(std::abs(offset.x),std::abs(offset.y))>=radius ||
                    !world.FreeFlat(p,level) || !world.domain.InsideLocalSize(p,c.elevation,c.slope)) fits=false;
                if (!c.tile) ++interior;
                const auto f=world.rules.Surface(c.tile,c.subTile);
                const int z=(!c.tile || (f.terrain==14 && !c.slope)) ? c.elevation : MapDomain::Outside;
                edits.emplace_back(p,c,z);
            }
        }
        draft.pieces=result->placements.size();
        if (!fits || interior<4) draft.reason=fits ? "insufficient interior" : "outside plot";
    };
    // An overhang on each of two remote rims can jointly close a passage.
    // Validate the whole change to the walk graph before writing any cell.
    for (std::size_t base=0;base<plots.size();base+=n) {
        std::vector<Draft> drafts(n);
        std::vector<Point> removed;
        bool fits=true;
        for (std::size_t k=0;k<n;++k) {
            prepare(base+k,drafts[k]);
            fits&=drafts[k].reason.empty();
            for (const auto& [p,c,z] : drafts[k].edits) if (z!=plots[base+k].level) removed.push_back(p);
        }
        const bool accepted=fits && world.KeepsSharedDoors(traffic,removed) && traffic.TryRemove(removed);
        for (std::size_t k=0;k<n;++k) {
            const auto id=base+k;
            const auto& f=plots[id];
            const auto& part=drafts[k];
            log<<id<<'\t'<<f.center.x<<'\t'<<f.center.y<<'\t'<<f.radius<<'\t'<<f.level<<'\t'
               <<f.rise<<'\t'<<f.seed<<'\t'<<part.pieces<<'\t'<<part.interior<<'\t';
            if (!accepted) {
                log<<(part.reason.empty() ? (fits ? "cut off existing ground" : "peer rejected") : part.reason)<<'\n';
                continue;
            }
            for (const auto& [p,c,z] : part.edits) {
                const auto i=world.domain.Index(p);
                world.cells[i]=c;
                world.walkable[i]=z;
                world.Reserve(p);
                frames<<id<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<c.tile<<'\t'<<int(c.subTile)<<'\t'
                    <<int(c.elevation)<<'\t'<<int(c.slope)<<'\t'<<z<<'\n';
            }
            log<<"committed\n";
        }
    }
}

std::size_t PlayableMap::PlaceDetails()
{
    auto file=Audit(stages,"details.tsv","kind\tslot\ttile\tx\ty\tlevel\tframes\tgap");
    std::vector<std::pair<std::uint32_t,Point>> water;
    std::vector<int> near(cells.size(),-1);
    std::vector<Point> trail;
    Each([&](Point p,std::size_t i) {
        const auto& c=cells[i];
        if (c.tile==rules.WaterTile() && !occupied[i])
            water.emplace_back(CoordinateHash(p.x,p.y,seed^0x7ef318u),p);
        if (const auto* shape=rules.DecodeShape(c.tile);shape && shape->family==BoundaryFamily::Trail && !c.slope) {
            near[i]=0;
            trail.push_back(p);
        }
    });
    for (std::size_t j=0; j<trail.size(); ++j) {
        const auto p=trail[j];
        const auto i=domain.Index(p);
        if (near[i]>=3) continue;
        for (Point d : Direction) {
            const auto q=p+d;
            if (!domain.Contains(q)) continue;
            const auto next=domain.Index(q);
            if (near[next]<0 && cells[next].elevation==cells[i].elevation && !cells[next].tile) {
                near[next]=near[i]+1;
                trail.push_back(q);
            }
        }
    }
    const auto stamp=[&](const Detail& art) {
        const auto& image=*art.image;
        for (const auto& f : image.frames) {
            const auto i=domain.Index(art.origin+f.offset);
            auto& c=cells[i];
            c.tile=image.tile;
            c.subTile=f.subTile;
            occupied[i]=true;
        }
        details.push_back(art);
        const auto at=art.origin+image.frames.front().offset;
        file<<(image.kind==DetailImage::Reef ? "reef" : "track")<<'\t'<<image.slot<<'\t'<<image.tile
            <<'\t'<<art.origin.x<<'\t'<<art.origin.y<<'\t'<<int(cells[domain.Index(at)].elevation)
            <<'\t'<<image.frames.size()<<'\t'<<art.gap<<'\n';
    };
    std::vector<const DetailImage*> reefs,marks;
    for (const auto& image : rules.Details())
        (image.kind==DetailImage::Reef ? reefs : marks).push_back(&image);

    // Distances use the closest occupied subcells, including images with
    // empty corners. Test both ends of the density and spacing constraints.
    std::vector<int> neighbors;
    std::ranges::sort(water);
    for (const auto& [rank,p] : water) {
        const int level=cells[domain.Index(p)].elevation;
        for (std::size_t k=0; k<reefs.size(); ++k) {
            const auto* image=reefs[(rank+k)%reefs.size()];
            if (!std::ranges::all_of(image->frames,[&](const auto& f) {
                const auto q=p+f.offset;
                if (!domain.Contains(q)) return false;
                const auto i=domain.Index(q);
                const auto& c=cells[i];
                return !occupied[i] && c.tile==rules.WaterTile() && c.elevation==level && !c.slope && c.overlay==255;
            })) continue;
            const int gap=25+CoordinateHash(p.x,p.y,0x82cc98u+image->slot)%16;
            std::array<std::size_t,2> nearby;
            std::size_t count=0;
            bool spaced=true;
            for (std::size_t n=0;n<details.size();++n) {
                const auto& other=details[n];
                const int threshold=std::max(gap,other.gap);
                const int radius=std::max(30,threshold)+std::max(image->size.x,image->size.y)+
                    std::max(other.image->size.x,other.image->size.y);
                if (Distance2(p,other.origin)>Square(radius)) continue;
                int d=std::numeric_limits<int>::max();
                for (const auto& a : image->frames) for (const auto& b : other.image->frames)
                    d=std::min(d,Distance2(p+a.offset,other.origin+b.offset));
                if (image==other.image ? d<=Square(threshold) : d<Square(5)) { spaced=false; break; }
                if (d>Square(30)) continue;
                if (count==nearby.size() || neighbors[n]>=2) { spaced=false; break; }
                nearby[count++]=n;
            }
            if (!spaced) continue;
            std::vector<Point> footprint;
            for (const auto& f : image->frames) footprint.push_back(p+f.offset);
            if (!HasBypass(footprint,[&](Point at,const auto& offer) {
                for (auto d : Direction) {
                    const auto q=at+d;
                    if (!domain.Contains(q)) continue;
                    const auto& c=cells[domain.Index(q)];
                    if (c.elevation==level && !c.slope && !MapGenBridgeTiles::Low(c.overlay) &&
                        rules.Surface(c.tile,c.subTile).terrain==9) offer(q);
                }
            })) continue;
            for (std::size_t n=0; n<count; ++n) ++neighbors[nearby[n]];
            neighbors.push_back(static_cast<int>(count));
            stamp({image,p,gap});
            break;
        }
    }

    // Sample the actual sides of the committed road. At least one occupied
    // frame has to be near a trail, even if its image origin is empty.
    std::set<std::pair<int,Point>> seen;
    std::vector<std::pair<std::uint32_t,Detail>> options;
    for (const auto p : trail) {
        const auto i=domain.Index(p);
        if (near[i]<=0 || occupied[i]) continue;
        for (const auto* image : marks) for (const auto& part : image->frames) {
            const Point anchor=p-part.offset;
            if (!seen.emplace(image->slot,anchor).second) continue;
            const auto rank=CoordinateHash(anchor.x,anchor.y,(seed^0x5452414bu)+image->slot);
            const int length=std::max(image->size.x,image->size.y);
            options.emplace_back(rank,Detail{image,anchor,length*(3+int(rank%3))});
        }
    }
    std::ranges::sort(options,{},&std::pair<std::uint32_t,Detail>::first);
    const auto first=details.size();
    for (const auto& [rank,art] : options) {
        const auto p=art.origin+art.image->frames.front().offset;
        if (!domain.Contains(p)) continue;
        const int level=cells[domain.Index(p)].elevation;
        if (!std::ranges::all_of(art.image->frames,[&](const auto& f) { return FreeFlat(art.origin+f.offset,level); })) continue;
        if (std::ranges::any_of(std::span(details).subspan(first),[&](const auto& other) {
            return Distance2(art.origin,other.origin)<Square(std::max(art.gap,other.gap));
        })) continue;
        stamp(art);
    }
    return details.size();
}

void PlayableMap::VerifyDetails(std::span<const MapCell> decoded) const
{
    std::vector<bool> found(decoded.size());
    for (const auto& art : details) {
        const auto& frames=art.image->frames;
        const int level=decoded[domain.Index(art.origin+frames.front().offset)].elevation;
        for (const auto& f : frames) {
            const auto p=art.origin+f.offset;
            const auto i=domain.Index(p);
            const auto& c=decoded[i];
            if (found[i] || c.tile!=art.image->tile || c.subTile!=f.subTile || c.elevation!=level || c.slope ||
                (art.image->kind==DetailImage::Reef) != (rules.Surface(c.tile,c.subTile).terrain==15))
                throw std::runtime_error("decorative image conflict at ("+std::to_string(p.x)+","+std::to_string(p.y)+")");
            found[i]=true;
        }
    }
    Each([&](Point,std::size_t i) {
        if (!found[i] && rules.Detail(decoded[i].tile)) throw std::runtime_error("orphan decorative subcell");
    });
}
}
