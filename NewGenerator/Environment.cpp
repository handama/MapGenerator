#include "Gameplay.h"
#include "../MapGenerator/MapGenLighting.h"
#include "TerrainRules/ScenarioRules.h"
#include "TerrainRules/StartTransition.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <numbers>
#include <queue>
#include <stdexcept>

namespace NewGenerator
{
namespace
{
constexpr double Unit=1./4294967296.;
std::ofstream Trace(const std::filesystem::path& dir,const char* name,const char* header)
{
    std::ofstream file;
    if (!dir.empty()) {
        file.exceptions(std::ios::failbit|std::ios::badbit);
        file.open(dir/name);
        file<<header<<'\n';
    }
    return file;
}

double Noise(Point p,int period,std::uint32_t seed)
{
    const int i=p.x/period,j=p.y/period;
    const auto smooth=[](double t){return t*t*(3.-2.*t);};
    const double x=smooth((p.x%period)/double(period)),y=smooth((p.y%period)/double(period));
    const auto row=[&](int k) {
        return std::lerp(CoordinateHash(i,k,seed)*Unit,CoordinateHash(i+1,k,seed)*Unit,x);
    };
    return std::lerp(row(j),row(j+1),y)*256.-128.;
}
}

void PlayableMap::DressSurface(const PlayOptions& options)
{
    const int density=options.surface,wet=options.wetness;
    if (!density) return;
    const int dark=wet<=50 ? 12+46*wet/50 : 58+30*(wet-50)/50;
    const int gravel=2*(100-dark)/5;
    const std::array shares{0,dark,gravel,100-dark-gravel};
    const auto salt=seed^0x5a2fa9u;
    const auto chance=.0006*density+.000004*std::pow(std::max(0,density-50),2);
    const double scale=(.70+.60*CoordinateHash(0,0,salt^0xa1835u)*Unit)*(.45+.011*density);
    std::vector<Cover> material(cells.size(),Cover::Clear);
    std::vector<bool> open(cells.size());
    std::vector<std::pair<std::uint32_t,Point>> seeds;
    std::vector<int> mineral(cells.size(),5),kind(cells.size());
    for (const auto& field : fields) for (Point p : field.ore) {
        for (int y=-4;y<=4;++y) for (int x=-4+std::abs(y);x<=4-std::abs(y);++x) {
            const auto q=p+Point{x,y};
            if (!domain.Contains(q)) continue;
            const auto j=domain.Index(q);
            if (cells[j].elevation!=cells[domain.Index(p)].elevation) continue;
            const int d=std::abs(x)+std::abs(y);
            if (d<mineral[j]) { mineral[j]=d; kind[j]=field.gems ? 2 : 1; }
        }
    }
    // A start reserves a buildable surface, not its paint. Use the same
    // patches on both sides of a plot edge. Check the entire transition
    // family now, before the single final LAT pass chooses the actual mask.
    const auto canPaint=[&](Point p,std::size_t i,Cover type) {
        const auto& style=rules.Style(type);
        // A fixed neighbour can be extended only through an open edge
        // of its existing native LAT mask.
        if (!selection.empty()) for (int d=0;d<4;++d) {
            const auto q=p+Direction[d];
            if (!domain.Contains(q)) continue;
            const auto tile=cells[domain.Index(q)].tile;
            if (style.Owns(tile) && tile!=style.plain && ((tile-style.transition)&(1<<(d^2)))) return false;
        }
        return style.Active() && (owner[i]<0 || style.buildable);
    };
    Each([&](Point p,std::size_t i) {
        const auto& c=cells[i];
        material[i]=rules.MaterialOf(c.tile);
        if (c.tile || c.slope || walkable[i]!=c.elevation ||
            (occupied[i] && owner[i]<0 && mineral[i])) return;
        const auto key=seed^0xa78e5u;
        if (mineral[i]<=4 && Noise(p,5,key)+Noise(p,4,key^0x59e13u)/3+Noise(p,15,key^0xa5077u)/2+
            2*(density-50)>=14*mineral[i]) {
            const int cutoff=kind[i]==1 ? 128-2*std::max(0,wet-50) : -129+2*std::max(0,50-wet);
            const auto type=Noise(p,9,key^0x37d2u)>cutoff ? Cover::Dark :
                Noise(p,11,key^0x9b13u)<0 ? Cover::Beach : Cover::Gravel;
            if (canPaint(p,i,type)) material[i]=type;
            return;
        }
        if (c.overlay!=255) return;
        // Even a single vacant cell can complete an existing patch.
        // Never request a mask update on the far side of the selection.
        if (!selection.empty() && int(CoordinateHash(p.x,p.y,salt^0x4c4154u)%100)<density) {
            for (auto d : Direction) {
                const auto q=p+d;
                if (!domain.Contains(q)) continue;
                const auto& peer=cells[domain.Index(q)];
                const auto type=rules.MaterialOf(peer.tile);
                if (peer.elevation!=c.elevation || type==Cover::Clear || !canPaint(p,i,type)) continue;
                material[i]=type;
                return;
            }
        }
        open[i]=true;
        const auto order=CoordinateHash(p.x,p.y,salt);
        if (order*Unit<chance) seeds.emplace_back(order,p);
    });
    // Grow only through empty cells at the same height. Distinct spatial
    // draws control patch size, outline, and the wet/dry material mix.
    std::ranges::sort(seeds);
    std::vector<std::size_t> seen(cells.size());
    std::size_t stamp=0;
    for (const auto& [order,p] : seeds) {
        const auto i=domain.Index(p);
        if (material[i]!=Cover::Clear) continue;
        const auto roll=int(CoordinateHash(p.x,p.y,salt^0xa7109u)%100);
        const auto type=roll<dark ? Cover::Dark : roll<dark+gravel ? Cover::Gravel : Cover::Beach;
        if (!canPaint(p,i,type)) continue;
        const double extent=std::pow(10.,CoordinateHash(p.x,p.y,salt^0xb106u)*Unit);
        int count=std::max(1,int(std::lround(scale*(.55+.012*shares[int(type)])*9*extent)));
        using Entry=std::pair<double,Point>;
        std::priority_queue<Entry,std::vector<Entry>,std::greater<>> pending;
        pending.emplace(0,p);
        seen[i]=++stamp;
        while (count>0 && !pending.empty()) {
            const auto at=pending.top().second;
            pending.pop();
            material[domain.Index(at)]=type;
            --count;
            for (auto d : Direction) {
                const auto q=at+d;
                if (!domain.Contains(q)) continue;
                const auto j=domain.Index(q);
                if (seen[j]==stamp || !open[j] || material[j]!=Cover::Clear ||
                    cells[j].elevation!=cells[i].elevation || !canPaint(q,j,type)) continue;
                seen[j]=stamp;
                const auto delta=q-p;
                pending.emplace(std::hypot(delta.x,delta.y)+Noise(q,4,salt^order)/36.,q);
            }
        }
    }

    const auto concrete=[&](Point p,int width,int height,bool base) {
        const auto key=CoordinateHash(p.x,p.y,seed^0xc04ce7eu);
        if (key*Unit>=MapGenControls::PavementChance(density)) return;
        const double angle=2*std::numbers::pi*CoordinateHash(p.y,p.x,key)*Unit;
        const double u=std::cos(angle),v=std::sin(angle);
        const double size=(base ? .68 : .56)+.68*CoordinateHash(width,height,key)*Unit;
        const double reach=(base ? 2.6 : 2.33)*size,spread=(base ? 1.82 : 1.15)*size;
        const int margin=int(std::ceil(1.5*reach));
        for (int x=-margin;x<width+margin;++x) for (int y=-margin;y<height+margin;++y) {
            const auto q=p+Point{x,y};
            if (!domain.Contains(q)) continue;
            const auto j=domain.Index(q);
            const auto& c=cells[j];
            if ((!open[j] && !(base && owner[j]>=0)) || !canPaint(q,j,Cover::Pavement) || c.tile || c.overlay!=255 || c.slope ||
                c.elevation!=cells[domain.Index(p)].elevation || walkable[j]<0) continue;
            const int dx=x-std::clamp(x,0,width-1),dy=y-std::clamp(y,0,height-1);
            const double a=(u*dx+v*dy)/reach,b=(u*dy-v*dx)/spread;
            if (a*a+b*b<=1.+Noise(q,3,key^0x7716u)/185.) material[j]=Cover::Pavement;
        }
    };
    for (const auto& b : objects.starts) concrete(b.at,2,2,true);
    for (std::size_t k=0;k<facilities.size();++k) {
        const auto& type=TechTypes[facilities[k].type];
        concrete(objects.structures[k].at,type.width,type.height,false);
    }

    // Ecology and occupancy use plain materials. Transitions depend on
    // the finished neighbours and belong to the single pre-export pass.
    auto log=Trace(stages,"surface-cover.tsv","x\ty\tmaterial\ttile\tlevel");
    Each([&](Point p,std::size_t i) {
        auto& c=cells[i];
        const auto style=material[i];
        if (style==Cover::Clear || !rules.Style(style).Active() || c.tile) return;
        c.tile=rules.Style(style).plain;
        log<<p.x<<'\t'<<p.y<<'\t'<<int(style)<<'\t'<<c.tile<<'\t'<<int(c.elevation)<<'\n';
    });
}

void PlayableMap::FinishSurface()
{
    // Native end caps and junctions are fixed pictures, so they are not
    // indexed as ordinary road curves. Match their pavement as well.
    std::set<int> pavedFixtures;
    for (const auto& image : rules.PathFixtures()) if (std::ranges::any_of(image.ports,[](auto port){
        return port.family==BoundaryFamily::Highway;
    })) pavedFixtures.insert(image.tile);
    auto log=Trace(stages,"lat.tsv","x\ty\tmaterial\tmask\ttile\tlevel");
    Each([&](Point p,std::size_t i) {
        auto& c=cells[i];
        const auto style=rules.MaterialOf(c.tile);
        if (style==Cover::Clear) return;
        if (c.tile!=rules.Style(style).plain || c.slope || c.subTile)
            throw std::runtime_error("non-plain LAT input at ("+std::to_string(p.x)+","+std::to_string(p.y)+")");
        int mask=0;
        for (int d=0;d<4;++d) {
            const auto q=p+Direction[d];
            if (domain.Contains(q)) {
                const auto j=domain.Index(q);
                const auto tile=cells[j].tile;
                if (rules.Style(style).Owns(tile)) continue;
                const auto* piece=rules.DecodeShape(tile);
                if (style==Cover::Beach && ((piece && piece->family==BoundaryFamily::Shore) ||
                    std::ranges::find(rules.WaterBridges(),tile,&WaterBridgeShape::tile)!=rules.WaterBridges().end())) continue;
                if (style==Cover::Pavement && (pavedFixtures.contains(tile) ||
                    (piece && piece->family==BoundaryFamily::Highway))) continue;
            }
            mask|=1<<d;
        }
        c.tile=rules.Style(style).Tile(mask);
        log<<p.x<<'\t'<<p.y<<'\t'<<int(style)<<'\t'<<mask<<'\t'<<c.tile<<'\t'<<int(c.elevation)<<'\n';
    });
    if (paving.wet.empty() || rules.WaterImages(1).empty()) return;
    auto water=Trace(stages,"smooth-water.tsv","x\ty\tlevel\twater\tbase\tside\ttile");
    // Visit in map order. A complete large image has no negative
    // offsets and replaces every cell it claims. A remaining singleton
    // can no longer be part of a later image, even if it keeps the base.
    Each([&](Point p,std::size_t i) {
        const auto base=rules.WaterTile();
        const auto body=paving.wet[i];
        const int z=cells[i].elevation;
        const auto open=[&](Point q) {
            if (!domain.Contains(q)) return false;
            const auto j=domain.Index(q);
            const auto& c=cells[j];
            return c.tile==base && !c.subTile && !c.slope && c.elevation==z && paving.wet[j]==body;
        };
        if (!body || !open(p)) return;
        const int side=!rules.WaterImages(2).empty() && open(p+Point{1,0}) &&
            open(p+Point{0,1}) && open(p+Point{1,1}) ? 2 : 1;
        const auto images=rules.WaterImages(side);
        const auto& image=images[CoordinateHash(p.x,p.y,seed^0x57415452u)%images.size()];
        for (const auto& f : image.frames) {
            auto& out=cells[domain.Index(p+f.offset)];
            out.tile=image.tile;
            out.subTile=f.subTile;
        }
        water<<p.x<<'\t'<<p.y<<'\t'<<z<<'\t'<<body<<'\t'<<base<<'\t'<<side<<'\t'<<image.tile<<'\n';
    });
}

namespace
{
std::string Tree(Cover type,bool coast,int distance,int z,std::uint32_t rank)
{
    if (type==Cover::Beach && distance>1) return rank&1 ? "TREE28" : "TREE19";
    const bool shore=type==Cover::Beach || coast;
    const bool wet=shore ? distance<=1 : type==Cover::Dark && distance<=2;
    std::array<int,29> weight{};
    int total=0;
    for (int k=1;k<=27;++k) {
        if (k==9 || (k>=16 && k<=18)) continue;
        const bool water=k==13 || k==14 || (k>=20 && k<=24);
        if ((water && !wet) || (shore && !water)) continue;
        weight[k]=water ? 4 : z>=8 && k>=25 ? 5 : 1;
        total+=weight[k];
    }
    if (!total) return {};
    int id=rank%total;
    for (int k=1;k<=27;++k) if ((id-=weight[k])<0)
        return std::string("TREE")+(k<10 ? "0" : "")+std::to_string(k);
    return {};
}
}

void PlayableMap::ScatterNature(const PlayOptions& options,std::span<const std::uint8_t> slopes)
{
    auto traffic=Walking(slopes);
    beforeNature=traffic.Components();
    std::set<int> approachDependency;
    const auto treeSalt=seed^0x71eeu,rockSalt=seed^0x20c75u;
    auto log=Trace(stages,"nature.tsv","x\ty\tlevel\tmaterial\tkind\tobject");
    const StartTransition transition(owner,treeSalt^0x57a27u);
    const int feather=transition.Reach();
    std::vector<int> base(cells.size(),feather),coast(cells.size(),3);
    std::vector<Point> fringe;
    double grove=0.;
    int area=0;
    // Keep the same per-cell tree density on a small selection and
    // account for existing banks just outside its boundary.
    EachMapCell([&](Point p,std::size_t i) {
        if (owner[i]>=0) { fringe.push_back(p); base[i]=0; }
        const auto* piece=rules.DecodeShape(cells[i].tile);
        if (piece && piece->family==BoundaryFamily::Shore) {
            for (int x=-2;x<=2;++x) for (int y=-2;y<=2;++y) {
                const auto q=p+Point{x,y};
                if (!domain.Contains(q)) continue;
                auto& d=coast[domain.Index(q)];
                d=std::min(d,std::max(std::abs(x),std::abs(y)));
            }
        }
        grove+=1.+Noise(p,10,treeSalt)/256.;
        ++area;
    });
    for (std::size_t k=0;k<fringe.size();++k) {
        const auto p=fringe[k];
        const int distance=base[domain.Index(p)]+1;
        if (distance>=feather) continue;
        for (int d=0;d<8;++d) {
            const auto q=p+GridStep(d);
            if (!domain.Contains(q)) continue;
            auto& next=base[domain.Index(q)];
            if (distance<next) { next=distance; fringe.push_back(q); }
        }
    }
    // A rock overlay can turn an opened cliff back into a hidden cell again.
    for (auto p:paving.backAccess) base[domain.Index(p)]=0;
    // Old medium size slider = 1. Keep this independent of the LAT density.
    const double budget=std::min(.8,12.*options.treeBudget*options.vegetation/(100.*area));
    Each([&](Point p,std::size_t i) {
        auto& c=cells[i];
        const bool graded=!slopes.empty() && slopes[i] && c.tile==rules.TreadTile(slopes[i]);
        const bool shoreline=coast[i]==0 && rules.Surface(c.tile,c.subTile).terrain==14;
        const bool floor=!landformFloor.empty() && landformFloor[i];
        if (!base[i] || ((occupied[i] || space.reserved[i]) && !floor) ||
            (gradedFrames[i] && !graded) || c.overlay!=255 || walkable[i]<0 ||
            fixed.clearLandings[i] || fixed.keyFrames[i] ||
            (!fixed.overhead.empty() && fixed.overhead[i]) || !Visible(p,c.elevation)) return;
        const auto style=rules.MaterialOf(c.tile);
        if (style==Cover::Pavement || (c.tile && style==Cover::Clear && !graded && !shoreline)) return;
        const int weight=shoreline ? 13 : style==Cover::Gravel ? 20 : 10;
        const bool rock=!options.rocks.empty() && !c.slope &&
            int(CoordinateHash(p.x,p.y,rockSalt)%4000)<weight;
        if (!rock) {
            const double multiplier=shoreline || style==Cover::Gravel ? .3 :
                style==Cover::Beach ? (coast[i]<=1 ? .3 : .1) : style==Cover::Dark ? 1.6 : 1.;
            const double clump=(1.+Noise(p,10,treeSalt)/256.)*area/grove;
            const double chance=std::min(.6,budget*clump)*multiplier*transition.Weight(p,base[i]);
            if (CoordinateHash(p.x,p.y,treeSalt^0x5fe3u)*Unit>=chance) return;
        }
        // Each insertion preserves all current contacts and the
        // balance at shared doors, including earlier trees and rocks.
        const auto key=CoordinateHash(p.x,p.y,rock ? rockSalt^0x2ac7u : treeSalt^0x7a9eu);
        const auto stone=rock ? options.rocks[key%options.rocks.size()] : 0;
        const auto item=rock ? std::to_string(stone) : Tree(style,shoreline,coast[i],c.elevation,key);
        if (item.empty() || !KeepsApproaches(traffic,std::array{p},&approachDependency)) return;
        if (!traffic.TryBlock(p)) {
            // The tentative distance was measured without p. Leave the
            // graph intact and invalidate that estimate for the next site.
            approachDependency.clear();
            return;
        }
        if (rock) c.overlay=static_cast<std::uint8_t>(stone);
        else objects.terrain.emplace(p,item);
        Block(p);
        log<<p.x<<'\t'<<p.y<<'\t'<<int(c.elevation)<<'\t'<<int(style)<<'\t'
            <<(rock ? "rock" : "tree")<<'\t'<<item<<'\n';
    });
}
}

namespace NewGenerator
{
void PlayableMap::CheckRegionalAccess(std::span<const std::uint8_t> slopes) const
{
    auto traffic=Walking(slopes);
    if (!paving.transfers.empty()) {
        auto out=Trace(stages,"shelf-transfers.tsv","first-x\tfirst-y\tlast-x\tlast-y\tlevel\tinitial\tlimit\tlive");
        for (const auto& t : paving.transfers) {
            const auto live=t.Length(traffic,{},nullptr,preGradeFloor);
            out<<t.first.x<<'\t'<<t.first.y<<'\t'<<t.last.x<<'\t'<<t.last.y<<'\t'<<t.floor<<'\t'
                <<t.initial<<'\t'<<t.limit<<'\t'<<live<<'\n';
            if (live<0) throw std::runtime_error("lost competitive transfer at ("+
                std::to_string(t.first.x)+","+std::to_string(t.first.y)+")");
        }
    }
    const auto after=traffic.Components();
    std::vector<std::size_t> target(beforeNature.flats.size()+1),count(target.size());
    Each([&](Point p,std::size_t i) {
        const auto first=beforeNature.label[i],last=after.label[i];
        if (!first || !last) return;
        if (target[first] && target[first]!=last)
            throw std::runtime_error("placed objects split wheel component "+std::to_string(first)+
                " at ("+std::to_string(p.x)+","+std::to_string(p.y)+")");
        target[first]=last;
        ++count[first];
    });
    auto out=Trace(stages,"object-access.tsv","before\tvertices\tafter\tsurviving");
    for (std::size_t i=1;i<count.size();++i)
        out<<i<<'\t'<<beforeNature.flats[i-1].second<<'\t'<<target[i]<<'\t'<<count[i]<<'\n';
}
}

namespace NewGenerator
{
std::string_view PlayableMap::SetLighting(const PlayOptions& options)
{
    return PrepareLighting(objects,options,cells,seed,stages);
}

std::string_view PrepareLighting(MapObjects& objects,const PlayOptions& options,std::span<const MapCell> cells,
    std::uint32_t seed,const std::filesystem::path& stages)
{
    objects.houses=options.houses;
    // The standalone interface has one seed. Derive an independent 16-bit
    // world value for the two original, independent lighting distributions.
    const auto roll=CoordinateHash(0,0,seed^0x04cu)&0xffffu;
    const int day=options.day<0 ? int(MapGenLighting::RollTimeOfDay(seed,roll)) : options.day;
    const auto highest=std::ranges::max_element(cells,{},&MapCell::elevation)->elevation;
    const auto light=MapGenLighting::Generate(seed,roll,day,false,highest);
    if (!light) throw std::runtime_error("unsupported lighting height");
    auto& values=objects.lighting;
    const auto real=[](int n) {
        const int scale=MapGenLighting::Scale;
        return std::to_string(n/scale)+"."+std::to_string(scale+n%scale).substr(1);
    };
    values={{"Red",real(light->red)},{"Green",real(light->green)},{"Blue",real(light->blue)},
        {"Level",real(light->level)},{"Ambient",real(light->ambient)},{"Ground",real(MapGenLighting::Ground)},
        {"IonRed","0.850000"},{"IonGreen","0.800000"},{"IonBlue","1.140000"},{"IonLevel","0.032000"},
        {"IonGround","0.000000"},{"IonAmbient","0.500000"},{"DominatorRed","0.850000"},
        {"DominatorGreen","0.200000"},{"DominatorBlue","0.300000"},{"DominatorLevel","0.000000"},
        {"DominatorGround","0.000000"},{"DominatorAmbient","1.500000"},
        {"NukeAmbientChangeRate","1.500000"},{"DominatorAmbientChangeRate","0.009000"}};
    constexpr std::string_view times[]{"morning","afternoon","dusk","night"};
    auto log=Trace(stages,"lighting.tsv","time\tseed\tstream\tred\tgreen\tblue\tambient\tlevel");
    log<<times[day]<<'\t'<<seed<<'\t'<<roll<<'\t'<<values.at("Red")<<'\t'<<values.at("Green")
        <<'\t'<<values.at("Blue")<<'\t'<<values.at("Ambient")<<'\t'<<values.at("Level")<<'\n';
    return times[day];
}
}
