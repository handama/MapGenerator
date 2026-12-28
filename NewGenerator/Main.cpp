#include "MapFile.h"
#include "Selection.h"
#include "Gameplay.h"
#include "MapCurves.h"
#include "JunctionPlan.h"
#include "RegionalPlan.h"
#include "FreeHighways.h"
#include "FreeResources.h"
#include "PlanPreview.h"
#include "TerrainSvg.h"
#include "PassageOrder.h"
#include "ContourSolver.h"
#include "BridgeService.h"
#include "BankLinks.h"
#include "TerrainRules/BoundaryWindows.h"
#include "TerrainRules/ShoreBeach.h"
#include "TerrainRules/OrdinarySurface.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>

namespace fs = std::filesystem;

struct NewGenerator::GenerationOptions {
    int width=200, height=200, density=100, water=0, wave=50, connectivity=0, slopes=50, hills=0;
    std::uint32_t seed=1;
    bool userSeed=false;
    int orePercent=0;
    bool symmetry=false;
    bool guidesOnly=false;
    bool progress=false, randomSize=false, geometryOnly=false, planOnly=false, networkOnly=false, regionsOnly=false;
    fs::path ini, tiles, out, stages, selection, heights, rampMoves, straightRamps, editor, game, basinPlan, design, exportDesign;
    bool playersSpecified=false;
    std::set<std::wstring> provided;
    std::vector<PathDemand> demands;
    PathDensity traffic;
    WaterLayout land=WaterLayout::Inland;
    PlayOptions play;
    std::wstring label;
};

namespace
{
using NewGenerator::GenerationOptions;

std::uint32_t Number(const std::wstring& value)
{
    if (value.empty() || value.find_first_not_of(L"0123456789")!=std::wstring::npos)
        throw std::runtime_error("expected a nonnegative number");
    const auto number=std::stoull(value);
    if (number>std::numeric_limits<std::uint32_t>::max()) throw std::runtime_error("number exceeds 32 bits");
    return static_cast<std::uint32_t>(number);
}

int Bounded(const std::wstring& value, unsigned maximum, const char* error)
{
    const auto result=Number(value);
    if (result>maximum) throw std::runtime_error(error);
    return static_cast<int>(result);
}

void ReadOptions(int argc,wchar_t** argv,GenerationOptions& settings)
{
    // An explicit density drives both cliff openings and ordinary slopes.
    // A separate --hills value remains an order-independent override.
    std::optional<int> relief;
    bool slopesSpecified=false,oreSpecified=false,vegetationSpecified=false,surfaceSpecified=false,accessSpecified=false;
    bool geographySpecified=false;
    // The GUI forwards all settings. Preview options are applied by its
    // renderer after export, and other terrain stages are still independent.
    constexpr std::array<std::wstring_view,3> ignoredFlags{
        L"--emphasize-ore",L"--mark-players",L"--frame-mode"
    };
    constexpr std::array<std::wstring_view,3> ignoredValues{
        L"--theater",
        L"--render-preview",L"--render-size"
    };
    for (int i=1; i<argc; ++i) {
        const std::wstring_view option=argv[i];
        if (option==L"--guides-only") {
            settings.guidesOnly=true;
            continue;
        }
        if (option==L"--regions-only") {
            settings.regionsOnly=true;
            continue;
        }
        if (option==L"--network-only") {
            settings.networkOnly=true;
            continue;
        }
        if (option==L"--plan-only") {
            settings.planOnly=true;
            continue;
        }
        if (option==L"--geometry-only") {
            settings.geometryOnly=true;
            continue;
        }
        if (option==L"--progress") {
            settings.progress=true;
            continue;
        }
        if (option==L"--symmetry") {
            settings.symmetry=true;
            continue;
        }
        if (option==L"--random-size") {
            settings.randomSize=true;
            continue;
        }
        if (std::ranges::find(ignoredFlags,option)!=ignoredFlags.end()) continue;
        if (++i==argc) throw std::runtime_error("missing option value");
        const std::wstring value=argv[i];
        settings.provided.emplace(option);
        settings.playersSpecified|=option==L"--players";
        geographySpecified|=option==L"--width" || option==L"--height" || option==L"--water";
        vegetationSpecified|=option==L"--veg" || option==L"--vegetation";
        surfaceSpecified|=option==L"--surface-density";
        oreSpecified|=option==L"--ore";
        accessSpecified|=option==L"--connectivity";
        if (option==L"--design") settings.design=value;
        else if (option==L"--export-design") settings.exportDesign=value;
        else if (option==L"--ini") settings.ini=value;
        else if (option==L"--basin-plan") settings.basinPlan=value;
        else if (option==L"--tiles") settings.tiles=value;
        else if (option==L"--out") settings.out=value;
        else if (option==L"--label") settings.label=value;
        else if (option==L"--land") {
            using NewGenerator::WaterLayout;
            if (value==L"archipelago") settings.land=WaterLayout::Archipelago;
            else if (value==L"continent") settings.land=WaterLayout::Continent;
            else if (value==L"team-continent") settings.land=WaterLayout::TeamContinent;
            else if (value==L"inland" || value==L"mountain") settings.land=WaterLayout::Inland;
            else throw std::runtime_error("expected inland, archipelago, continent or team-continent");
        }
        else if (option==L"--stages") settings.stages=value;
        else if (option==L"--highway-demand" || option==L"--trail-demand" || option==L"--access-demand") {
            const auto& profile=option==L"--highway-demand" ? NewGenerator::CliffRules::Highway() : NewGenerator::CliffRules::Trail();
            settings.demands.push_back({fs::path(value),profile,option==L"--access-demand"});
        }
        else if (option==L"--heightfield") settings.heights=value;
        else if (option==L"--complete") settings.selection=value;
        else if (option==L"--ramp-moves") settings.rampMoves=value;
        else if (option==L"--straight-ramps") settings.straightRamps=value;
        else if (option==L"--fa2-root") settings.editor=value;
        else if (option==L"--game-root") settings.game=value;
        else if (option==L"--width") settings.width=Bounded(value,499,"width must be below 500");
        else if (option==L"--height") settings.height=Bounded(value,499,"height must be below 500");
        else if (option==L"--highways") settings.traffic.highways=Bounded(value,100,"highways must be in the range 0 to 100");
        else if (option==L"--roads") settings.traffic.trails=Bounded(value,100,"roads must be in the range 0 to 100");
        else if (option==L"--veg" || option==L"--vegetation")
            settings.play.vegetation=Bounded(value,100,"vegetation must be in the range 0 to 100");
        else if (option==L"--surface-density")
            settings.play.surface=Bounded(value,100,"surface density must be in the range 0 to 100");
        else if (option==L"--wetness") settings.play.wetness=Bounded(value,100,"wetness must be in the range 0 to 100");
        else if (option==L"--time") {
            constexpr std::array<std::wstring_view,4> times{L"morning",L"afternoon",L"dusk",L"night"};
            const auto day=std::ranges::find(times,value);
            if (day==times.end()) throw std::runtime_error("expected morning, afternoon, dusk or night");
            settings.play.day=int(day-times.begin());
        }
        else if (option==L"--tech") settings.play.technology=Bounded(value,1,"tech must be 0 or 1")!=0;
        else if (option==L"--ore") {
            constexpr std::array<std::wstring_view,4> names{L"low",L"medium",L"high",L"max"};
            const auto preset=std::ranges::find(names,value);
            settings.play.orePreset=preset==names.end() ? -1 : int(preset-names.begin());
            if (settings.play.orePreset<0) {
                settings.orePercent=Bounded(value,100,"ore must be in the range 0 to 100");
                settings.play.ore=settings.orePercent*55/2;
            }
        }
        else if (option==L"--start-area") settings.play.area=Bounded(value,262144,"start area exceeds maximum map size");
        else if (option==L"--players") settings.play.players=settings.traffic.players=Bounded(value,8,"players must be in the range 0 to 8");
        else if (option==L"--cliffs") settings.density=Bounded(value,100,"cliffs must be in the range 0 to 100");
        else if (option==L"--water") settings.water=Bounded(value,100,"water must be in the range 0 to 100");
        else if (option==L"--terrain-wave") settings.wave=Bounded(value,100,"terrain wave must be in the range 0 to 100");
        else if (option==L"--connectivity") settings.connectivity=Bounded(value,100,"connectivity must be in the range 0 to 100");
        else if (option==L"--slopes") {
            settings.slopes=Bounded(value,100,"slopes must be in the range 0 to 100");
            slopesSpecified=true;
        }
        else if (option==L"--hills") relief=Bounded(value,100,"hills must be in the range 0 to 100");
        else if (option==L"--seed" || option==L"--user-seed") {
            settings.seed=Number(value);
            settings.userSeed=option==L"--user-seed";
        }
        else if (std::ranges::find(ignoredValues,option)==ignoredValues.end()) {
            std::string message="unknown option ";
            for (auto c : option) message+=c<=127 ? static_cast<char>(c) : '?';
            throw std::runtime_error(message);
        }
    }
    if (settings.regionsOnly && settings.design.empty() && !settings.exportDesign.empty())
        throw std::runtime_error("--regions-only stops before generated relief, use --guides-only to export it");
    if (!settings.design.empty()) {
        if (!settings.heights.empty() || !settings.basinPlan.empty() || settings.symmetry ||
            settings.randomSize || geographySpecified || settings.land!=NewGenerator::WaterLayout::Inland)
            throw std::runtime_error("--design supplies its own dimensions, water and relief");
        if (!vegetationSpecified) settings.play.vegetation=50;
        if (!surfaceSpecified) settings.play.surface=45;
        if (!accessSpecified) settings.connectivity=35;
        if (!oreSpecified) settings.orePercent=-1;
    }
    // Do not reshape a supplied terrain fixture implicitly.
    settings.hills=relief.value_or(slopesSpecified && settings.heights.empty() ? settings.slopes : 0);
}

// SVG metadata supplies defaults. Command line arguments always take
// precedence, including explicit zeroes and alternate spellings.
void ApplyGameplayOptions(GenerationOptions& s,const NewGenerator::GameplayLayout& layout)
{
    for (const auto& [key,n]:layout.options) {
        if (s.provided.contains(L"--"+std::wstring(key.begin(),key.end()))) continue;
        if (key=="seed" && !s.provided.contains(L"--user-seed")) { s.seed=n; s.userSeed=true; }
        if (key=="start-area") s.play.area=n;
        if (key=="terrain-wave") s.wave=n;
        if (key=="connectivity") s.connectivity=n;
        if (key=="slopes") {
            s.slopes=n;
            if (!s.provided.contains(L"--hills")) s.hills=n;
        }
        if (key=="ore") { s.orePercent=n; s.play.ore=n*55/2; }
        if (key=="tech") s.play.technology=n!=0;
        if (key=="veg" && !s.provided.contains(L"--vegetation")) s.play.vegetation=n;
        if (key=="wetness") s.play.wetness=n;
        if (key=="surface-density") s.play.surface=n;
        if (key=="highways") s.traffic.highways=n;
        if (key=="roads") s.traffic.trails=n;
    }
    std::set<int> pinned;
    for (const auto& item:layout.starts) {
        if (item.player>s.play.players) throw std::runtime_error("SVG: "+item.id+" exceeds player count");
        pinned.insert(item.player);
    }
    if (!layout.startFill) {
        std::string missing;
        for (int i=1;i<=s.play.players;++i) if (!pinned.contains(i)) missing+=" "+std::to_string(i);
        if (!missing.empty()) throw std::runtime_error("SVG: missing fixed players:"+missing);
    }
}

bool IsFile(const fs::path& path)
{
    std::error_code error;
    return fs::is_regular_file(path,error);
}

void FindAssets(GenerationOptions& settings,const fs::path& exe)
{
    using namespace std::literals;
    constexpr std::array iniNames{
        L"NewGeneratorAssets/temperatmd.ini"sv,L"相关INI/temperatmd.ini"sv,
        L"MapGenerator/相关INI/temperatmd.ini"sv,L"temperatmd.ini"sv
    };
    constexpr std::array tileFolders{
        L"NewGeneratorAssets/tiles"sv,L"MapGenerator-master/Tile资源/温和"sv,
        L"Release/MapGenerator-master/Tile资源/温和"sv,L"Tile资源/温和"sv
    };
    const std::array roots{fs::absolute(exe).parent_path(),fs::current_path(),settings.editor,settings.game};
    for (const auto& root : roots) {
        for (auto at=root; !at.empty();) {
            if (settings.ini.empty())
                for (const auto name : iniNames) {
                    const auto path=at/name;
                    if (IsFile(path)) {
                        settings.ini=path;
                        break;
                    }
                }
            if (settings.tiles.empty())
                for (const auto name : tileFolders) {
                    const auto path=at/name;
                    if (IsFile(path/L"cliff01.tem")) {
                        settings.tiles=path;
                        break;
                    }
                }
            if (!settings.ini.empty() && !settings.tiles.empty()) return;
            const auto parent=at.parent_path();
            if (parent==at) break;
            at=parent;
        }
    }
    throw std::runtime_error("temperate cliff assets not found. Supply --ini and --tiles or use NewGeneratorAssets");
}

std::string Utf8(const fs::path& path)
{
    const auto bytes=path.u8string();
    return {bytes.begin(),bytes.end()};
}

void Help()
{
    std::cout << "NewGeneratorCli --out <map.yrm> [--ini <temperatmd.ini> --tiles <directory>]\n"
              << "  [--width 200 --height 200 | --random-size] [--seed 1 --cliffs 100 --terrain-wave 50]\n"
              << "  [--design <plan.svg|guides.svg|terrain.svg>] [--export-design <terrain.svg>]\n"
              << "  [--complete selection.tsv]  complete selected cells on the supplied map at its original size\n"
              << "  [--highways 0..100]  short interior road below 50, boundary-to-boundary highways from 50\n"
              << "  [--roads 0..100]  plan trails along existing banks, bridges and ramps\n"
              << "  [--regions-only]  stop after drawing water and allocating regions\n"
              << "  [--guides-only]  save the terrain guides as .guides.svg before roads and fixtures\n"
              << "  [--network-only]  stop at the road plan before structure confirmation\n"
              << "  [--plan-only]  stop after confirming the structure and staging fixed subtiles, without writing a map\n"
              << "  [--geometry-only]  report bridge savings and guide style without enforcing them, omit support area targets\n"
              << "  [--land inland|archipelago|continent|team-continent]\n"
              << "  [--water 0 --connectivity 0 --slopes 50]\n"
              << "  [--time morning|afternoon|dusk|night]  otherwise roll independently of terrain\n"
              << "  [--veg 0..100 --surface-density 0..100 --wetness 0..100]\n"
              << "  [--ore 0..100|low|medium|high|max --tech 0|1]\n"
              << "  [--symmetry]  seeded mirror or rotation with equal player sectors, independent of ordinary teams\n"
              << "  [--basin-plan FILE]  replay an inward river plan on a two-side center map\n"
              << "  [--players 0..8 --start-area " << MapGenControls::DefaultStartingArea << "]  equal connected flat starts (minimum 36 cells)\n"
              << "  [--hills 0..100]  override ordinary relief (uses explicit --slopes on generated terrain, otherwise 0)\n"
              << "  [--stages <directory>] [--heightfield <width height, then x y level records>]\n"
              << "  [--highway-demand <file> | --trail-demand <file> | --access-demand <file>] (x y inward level per terminal)\n"
              << "  [--ramp-moves <file with original inlet-x inlet-y dx dy records>]\n"
              << "  [--straight-ramps <file with contour first last outward inlet-x inlet-y lanes [parallel] records>]\n"
              << "  GUI mode: --out <directory> --label <stem> --user-seed <seed> --progress\n"
              << "  Current terrain: temperate cliffs, inland rivers and lakes. Other GUI generation options are accepted as input.\n";
}

}

// Submit the two flanks and the entire outward cap window to the common
// reachability check. Neither the endpoints nor the crossing are fixed.
static std::vector<NewGenerator::WalkWindow> DividerCrossings(const NewGenerator::MapDomain& map,
    const NewGenerator::FreeComposition& art)
{
    using namespace NewGenerator;
    std::vector<WalkWindow> windows;
    if (art.divides.empty()) return windows;
    for (std::size_t k=0;k<art.divides.front().size();++k) {
        const auto head=art.strokes[k].path.back();
        auto& window=windows.emplace_back();
        const double dx=head.x-map.symmetry.center.x,dy=head.y-map.symmetry.center.y;
        const double len=std::hypot(dx,dy),span=head.r+2*MinimumPlateauSection;
        const int reach=int(std::ceil(span*std::sqrt(2.)));
        for (int y=int(head.y)-reach;y<=int(head.y)+reach;++y)
            for (int x=int(head.x)-reach;x<=int(head.x)+reach;++x) {
                if (!map.Contains({x,y})) continue;
                const double u=x-head.x,v=y-head.y;
                const double along=(dx*u+dy*v)/len,across=(dy*u-dx*v)/len;
                if (along<0 || along>span || std::abs(across)>span || u*u+v*v<head.r*head.r) continue;
                auto& cells=across<=-head.r ? window.source : across>=head.r ? window.target : window.interior;
                cells.push_back(map.Index({x,y}));
            }
    }
    return windows;
}

// All sectors of a through terrace must still meet without climbing
// either adjacent cliff. A cycle around the pivot is independent of
// where the solver finally seated the ramps. Do not freeze a route.
// A global component cannot distinguish a bypass from a return through
// the centre. Cross each cap inside its own outward-facing window.
static void CheckDividerBypasses(const NewGenerator::LocalWalkGraph& graph,
    const NewGenerator::FreeComposition& art,const fs::path& stages,const char* snapshot=nullptr)
{
    using namespace NewGenerator;
    if (art.divides.empty()) return;
    const auto& map=graph.Domain();
    std::ofstream report;
    if (!stages.empty()) {
        report.open(stages/(snapshot ? snapshot : "divider-bypasses.tsv"));
        report<<"turn\tx\ty\tradius\topen\n";
    }
    int open=0;
    for (int k=0;k<int(art.divides.front().size());++k) {
        const auto head=art.strokes[k].path.back();
        const double dx=head.x-map.symmetry.center.x,dy=head.y-map.symmetry.center.y;
        const double len=std::hypot(dx,dy),span=head.r+2*MinimumPlateauSection;
        std::vector<int> pending;
        std::vector<char> side(graph.Size());
        for (int i=0;i<int(graph.Size());++i) {
            if (graph.Level(i)==MapDomain::Outside) continue;
            const double x=i%map.Extent()-head.x,y=i/map.Extent()-head.y;
            const double ahead=(x*dx+y*dy)/len,across=(x*dy-y*dx)/len;
            // Exclude the cap itself: a pair of ramps can cross the
            // summit but does not supply a route along the map edge.
            if (ahead<0 || ahead>span || std::abs(across)>span || x*x+y*y<head.r*head.r) continue;
            if (across<=-head.r) pending.push_back(i);
            else side[i]=across>=head.r ? 2 : 1;
        }
        bool connected=false;
        for (std::size_t j=0;j<pending.size() && !connected;++j)
            connected=graph.VisitOpenSteps(pending[j],[&](auto step) {
                auto& state=side[step.peer];
                if (state==2) return true;
                if (state) { state=0; pending.push_back(step.peer); }
                return false;
            });
        open+=connected;
        if (report.is_open()) report<<k<<'\t'<<head.x<<'\t'<<head.y<<'\t'<<head.r<<'\t'<<connected<<'\n';
    }
    if (!snapshot && open && open!=int(art.divides.front().size()))
        throw std::runtime_error("asymmetric outer bypass around divider heads");
}

static void CheckTerraceCircuits(const NewGenerator::LocalWalkGraph& graph,
    std::span<const int> floors,int depth,const fs::path& stages)
{
    using namespace NewGenerator;
    const auto& domain=graph.Domain();
    const int extent=domain.Extent();
    const auto point=[&](int i){return Point{i%extent,i/extent};};
    const int unseen=std::numeric_limits<int>::max();
    std::vector<int> turns(floors.size(),unseen),queue;
    std::vector<int> circuit(depth);
    for (int start=0;start<int(floors.size());++start) {
        const int z=floors[start];
        if (z<4 || z>=4*depth || z%4 || circuit[z/4] || turns[start]!=unseen ||
            graph.Level(start)==MapDomain::Outside) continue;
        queue.clear();
        queue.push_back(start);
        turns[start]=0;
        for (std::size_t j=0;j<queue.size();++j) {
            const int at=queue[j];
            graph.VisitOpenSteps(at,[&](auto step) {
                const int next=step.peer;
                if (floors[next]!=z) return false;
                const int w=turns[at]+WindingStep(point(at),point(next),domain.symmetry.center);
                if (turns[next]==unseen) {
                    turns[next]=w;
                    queue.push_back(next);
                } else if (turns[next]!=w) circuit[z/4]=1;
                return false;
            });
        }
    }
    std::ofstream report;
    if (!stages.empty()) {
        report.open(stages/"terrace-circuits.tsv");
        report<<"level\tclosed\n";
    }
    for (int i=1;i<depth;++i) {
        if (report.is_open()) report<<4*i<<'\t'<<circuit[i]<<'\n';
        if (!circuit[i]) throw std::runtime_error("lost walk around terrace at +"+std::to_string(4*i));
    }
}

void NewGenerator::TerrainGeneration::Generate(GenerationOptions& settings,const fs::path& executable,const char*& stage)
{
    using namespace NewGenerator;
    const auto started=std::chrono::steady_clock::now();
    const auto progress=[&](int percent) {
        if (settings.progress) std::cout << "PROGRESS " << percent << std::endl;
    };
    stage="find-native-assets";
    if (!settings.regionsOnly || settings.design.empty()) FindAssets(settings,executable);
    if (settings.progress || !settings.label.empty()) std::cout << "PARAM land="<<LayoutName(settings.land)<<" theater=temperate\n";
    if (settings.geometryOnly) std::cout<<"CHECKS geometry-only\n";
    progress(5);

    stage="stage-trace";
    const bool snapshots=!settings.stages.empty();
    std::ofstream trace,timings;
    auto lastStage=started;
    if (snapshots) {
        fs::create_directories(settings.stages);
        trace.exceptions(std::ios::failbit|std::ios::badbit);
        trace.open(settings.stages/"pipeline.tsv");
        trace << "stage\tstatus\n";
        timings.exceptions(std::ios::failbit|std::ios::badbit);
        timings.open(settings.stages/"timings.tsv");
        timings << "stage\tmilliseconds\n";
    }
    const auto recordTime=[&](std::string_view name) {
        if (!snapshots) return;
        const auto now=std::chrono::steady_clock::now();
        timings << name << '\t' << std::chrono::duration<double,std::milli>(now-lastStage).count() << std::endl;
        lastStage=now;
    };
    const auto record=[&](std::string_view name,std::string_view status="done") {
        if (snapshots) {
            trace << name << '\t' << status << std::endl;
            recordTime(name);
        }
    };

    record("parameters");
    if (!settings.selection.empty()) {
        if (!settings.design.empty() || !settings.exportDesign.empty() || settings.randomSize || settings.symmetry || settings.play.players || !settings.heights.empty()
            || !settings.demands.empty() || !settings.straightRamps.empty() || !settings.rampMoves.empty()
            || settings.planOnly || settings.guidesOnly || settings.networkOnly || settings.regionsOnly
            || settings.geometryOnly || !settings.basinPlan.empty())
            throw std::runtime_error("--complete requires the original map size and no new-map layout");
        const MapDomain map(settings.width,settings.height);
        stage="read-native-rules";
        settings.play.ReadEnvironment(settings.ini.parent_path());
        // Existing features remain recognisable even at zero new-feature density.
        const auto rules=CliffRules::Load(settings.ini,settings.tiles,true,true,true,{true,true});
        record(stage);
        const SelectionOptions options{settings.selection,settings.stages,
            settings.seed,settings.density,settings.water,settings.slopes,settings.wave,settings.connectivity,
            settings.traffic.Trails(),settings.traffic.Highways(),settings.play};
        const auto next=[&](const char* name) {
            if (stage!=std::string_view("read-native-rules")) record(stage);
            stage=name;
        };
        auto result=CompleteSelection(map,rules,options,next);
        next("export-yrm");
        const auto candidate=YrmCandidate(settings.out);
        const auto time=PrepareLighting(result.objects,settings.play,result.cells,settings.seed,{});
        const ExportSettings metadata{settings.seed,"selection",time,settings.water,settings.density,
            settings.connectivity,settings.slopes,settings.traffic.Trails(),settings.traffic.Highways(),
            settings.orePercent,settings.userSeed,settings.ini};
        SaveYrm(candidate,map,result.cells,metadata,{},result.objects,rules,settings.play);
        next("readback-yrm");
        std::vector<Point> huts;
        MapObjects actual;
        VerifyYrm(candidate,map,result.cells,huts,rules,actual);
        if (!huts.empty() || actual.terrain!=result.objects.terrain || actual.structures!=result.objects.structures)
            throw std::runtime_error("selection objects changed on readback");
        next("publish-yrm");
        fs::rename(candidate,settings.out);
        fs::remove(candidate.parent_path());
        record(stage);
        progress(100);
        std::cout<<"ok completion open="<<result.open<<" joined="<<result.joined
                 <<" fixtures="<<result.fixtures<<" landforms="<<result.landforms<<" paths="<<result.paths<<" restored="<<result.restored
                 <<" changed="<<result.changed<<" objects="<<actual.terrain.size()+actual.structures.size()<<'\n';
        return;
    }
    std::optional<TerrainDesign> design;
    const GameplayLayout* layout=nullptr;
    if (!settings.design.empty()) {
        stage="read-design";
        design=ReadTerrainSvg(settings.design,settings.stages);
        if (!settings.straightRamps.empty() && !design->sketch.ramps.empty())
            throw std::runtime_error("cannot override drawn ramps with --straight-ramps");
        AppendDrawnDemands(design->domain,design->sketch.roads,settings.demands);
        settings.width=design->domain.Width();
        settings.height=design->domain.Height();
        if (!settings.playersSpecified) settings.play.players=settings.traffic.players=design->players;
        if (design->sketch.gameplay) {
            layout=&*design->sketch.gameplay;
            ApplyGameplayOptions(settings,*layout);
        }
        if (settings.orePercent<0) {
            settings.orePercent=settings.play.players ? 40 : 0;
            settings.play.ore=settings.orePercent*55/2;
        }
        if (layout && !layout->oreFill) settings.play.ore=settings.orePercent=0;
        if (layout && !layout->techFill) settings.play.technology=false;
        if (settings.play.players) settings.play.area=std::max(settings.play.area,MapGenControls::MinimumStartingArea);
        recordTime(stage);
        std::cout<<"DESIGN source="<<(design->preview ? "preview" : layout ? "terrain-v2" : "terrain-v1")
                 <<" width="<<settings.width<<" height="<<settings.height<<" players="<<settings.play.players<<'\n';
    }
    const bool generateGuides=!design && settings.heights.empty();
    const bool localSections=generateGuides && settings.demands.empty() && settings.straightRamps.empty();
    const bool compose=settings.symmetry || localSections || settings.land!=WaterLayout::Inland;
    std::vector<RegionGuide> importedRegions;
    MapCurves curves{{design ? std::move(design->domain) : generateGuides ? HeightField(settings.width,settings.height)
        : ReadHeightField(settings.heights,importedRegions)}};
    auto& landscape=curves.terrain;
    auto& [ground,regions,contours,water,wet,relayBanks,originalBanks]=landscape;
    if (settings.symmetry) {
        if (!generateGuides) throw std::runtime_error("--symmetry requires generated guides, not --heightfield");
        ground.symmetry=SelectSymmetry(ground,settings.land,settings.play.players,settings.seed,settings.play.area);
        const auto& group=ground.symmetry;
        if (snapshots) {
            std::ofstream out(settings.stages/"symmetry.tsv");
            out<<"transform\torder\tcenter2x\tcenter2y\tplayers\tseed\n"
               <<group.Name()<<'\t'<<group.order<<'\t'<<group.sum<<'\t'<<group.sum<<'\t'
               <<settings.play.players<<'\t'<<settings.seed<<'\n';
        }
    }
    std::vector<MapCell> mapCells;
    const auto requireUnfilled=[&] {
        if (ground.HasFilledLevels() || !mapCells.empty())
            throw std::logic_error("structure planning requires an unfilled map");
    };
    const auto recordUnfilled=[&](const char* filename) {
        requireUnfilled();
        if (snapshots) SaveMapState(settings.stages/filename,ground,mapCells);
    };
    RegionalPlan drawing;
    drawing.wave=settings.wave;
    settings.play.ReadEnvironment(settings.ini.parent_path());
    stage="water-plan";
    if (!settings.basinPlan.empty()) {
        if (settings.land!=WaterLayout::Inland || !settings.symmetry || settings.play.players<2)
            throw std::runtime_error("--basin-plan requires inland --symmetry and two sides");
        drawing.basin=BasinRecipe::Read(settings.basinPlan);
    }
    if (!generateGuides && settings.land!=WaterLayout::Inland)
        throw std::runtime_error("island layouts require generated region guides");
    if (design) {
        water=std::move(design->water);
        importedRegions=std::move(design->regions);
        water.startArea=settings.play.area;
        water.settlement=PlanSettlements(ground,WaterLayout::Inland,settings.play.players,settings.play.area,
            settings.connectivity,settings.seed);
        drawing.arrangement="svg";
        if (design->starts.size()==water.settlement.slots.size())
            for (std::size_t i=0;i<design->starts.size();++i) water.settlement.slots[i].target=design->starts[i];
        if (layout) for (const auto& item:layout->starts) {
            auto& slot=water.settlement.slots.at(item.player-1);
            slot.target=item.sites.front();
            slot.fixed=true;
        }
    } else if (settings.land==WaterLayout::Inland) {
        auto settlement=PlanSettlements(ground,settings.land,settings.play.players,settings.play.area,
            settings.connectivity,settings.seed);
        water=compose ? PlanWaterGuides(ground,settings.water,settings.density,settings.seed,
            settlement,settings.play.area,drawing,localSections ? settings.traffic.Highways() : 0)
            : PlanWaterGuides(ground,settings.water,settings.density,settings.seed,settlement.slots,settings.play.area);
        water.startArea=settings.play.area;
        water.settlement=std::move(settlement);
    } else {
        WaterPlan::BankSurvey survey;
        if (snapshots) survey=[&](const WaterPlan& plan,std::span<const BankApproach> choices) {
            SaveBankSurvey(settings.stages/"island-survey",plan,choices);
        };
        water=PlanIslandSea(ground,settings.land,settings.water,settings.play.players,settings.play.area,
            settings.connectivity,settings.seed,settings.density,drawing,
            settings.demands.empty() && settings.straightRamps.empty() ? settings.traffic.Highways() : 0,survey);
    }
    water.independentCoasts=water.primary.size()>1 && settings.connectivity<WaterPlan::FullConnectivity;
    if (const auto order=water.BankOrder(ground); order<ground.symmetry.order)
        ground.symmetry.riverOrder=order;
    if (snapshots && !water.regions.empty()) {
        SaveWaterPlan(settings.stages,water);
        SaveContours(settings.stages/"original-shores.txt",water.shores);
    }
    record(stage,water.regions.empty() ? "skipped" : "done");
    if (settings.symmetry && drawing.arrangement.empty()) throw std::runtime_error("no symmetric region plan");
    if (compose) {
        auto& art=drawing.composition;
        // The wet contours may repeat less frequently than the player
        // sectors. Transport the landing pairs by the same action that
        // drew the channels, including radial channels around a lake.
        if (settings.symmetry && (art.drainage==InlandWater::Parallel ||
            (art.drainage==InlandWater::Fan && art.waterOrder<ground.symmetry.order)))
            ground.symmetry.riverOrder=art.waterOrder;
        if (settings.symmetry && !ground.symmetry.Reflection() && water.regions.size()==1) {
            const auto& river=water.regions.front();
            if (river.equalHeadwaters && !river.course.empty()) {
                ground.symmetry.riverOrder=2;
                ground.symmetry.riverAxis=river.course.back()-ground.symmetry.center;
            }
        }
        if (drawing.selection.requested.empty() && art.wet==FreeComposition::Islands) {
            drawing.selection.requested="islands";
            drawing.arrangement="islands";
        }
        if (art.landmark!="parallel") art.roads=FreeHighwayStyle(settings.seed,settings.traffic.Highways());
        art.resources=FreeResourceStyle(settings.seed,settings.play.ore);
        std::cout<<"LAYOUT name="<<drawing.arrangement<<" symmetry="<<ground.symmetry.Name()
            <<" order="<<ground.symmetry.order<<" water="<<settings.water<<" cliffs="<<settings.density
            <<" request="<<drawing.selection.requested<<" planner=free land="<<art.lands[art.land]
            <<" growth="<<art.growths[art.growth]<<" hydro="<<art.operations[art.hydro]
            <<" highways="<<art.roads<<" resources="<<art.resources
            <<" topology="<<WaterName(art.drainage)<<" water-order="<<art.waterOrder<<std::endl;
    }
    if (settings.regionsOnly) {
        if (design && !settings.exportDesign.empty())
            WriteTerrainSvg(settings.exportDesign,ground,importedRegions,water,water.settlement.slots,&design->sketch);
        if (snapshots) {
            drawing.Save(settings.stages);
            drawing.composition.SaveSurveys(settings.stages);
        }
        std::cout<<"RESULT regions seed="<<settings.seed<<" stage="<<stage<<'\n';
        return;
    }

    stage="read-native-rules";
    auto density=settings.traffic;
    if (design || settings.demands.empty() || density.highways || density.trails) density.walking=settings.connectivity;
    auto materials=PathGraph::Materials(settings.demands);
    materials.highway|=density.Highways()>0;
    materials.trail|=density.Trails()>0 || density.walking>0;
    const auto rules=CliffRules::Load(settings.ini,settings.tiles,
        settings.connectivity>0 || settings.hills>0 || !settings.straightRamps.empty() ||
            (design && !design->sketch.ramps.empty()) || materials.highway || materials.trail,
        !water.regions.empty(),settings.density>0 || importedRegions.size()>1 || (materials.highway && !water.regions.empty()),materials);
    recordTime(stage);
    originalBanks=water.shores;
    water.openContacts=(generateGuides || design) && (!water.regions.empty() || materials.highway || materials.trail);
    stage="plan-waterfalls";
    if (design && !design->preview && !water.drops.empty())
        PlanDropIslands(ground,water,importedRegions,settings.seed);
    auto terraces=generateGuides ? PlanWaterfalls(ground,water,rules,settings.density,settings.seed,
        FixedSpace{},drawing.section ? &*drawing.section : nullptr,
        drawing.composition.valley.divided ? &drawing.composition.valley.cuts : nullptr)
        : std::vector<RegionGuide>{};
    const bool descending=!drawing.composition.valley.cuts.empty() && !water.drops.empty();
    if (descending) for (auto& place:drawing.places) if (place.basin)
        place.inside=water.regions.at(place.basin-1).lakeMouths.at(0);
    originalBanks.insert(originalBanks.end(),water.dropIslands.begin(),water.dropIslands.end());
    if (snapshots && !water.dropIslands.empty()) {
        SaveContours(settings.stages/"original-shores.txt",originalBanks);
        SaveContours(settings.stages/"waterfall-islands.txt",water.dropIslands);
    }
    record(stage,water.junctions.empty() && water.drops.empty() ? "skipped" : "done");
    stage="plan-guides";
    if (localSections)
        drawing.composition.PlanRiverCrossings(ground,water,density.Highways());
    if (generateGuides && settings.land==WaterLayout::Inland)
        drawing.PlanNeighbourhoods(ground,water,terraces,settings.density,settings.seed);
    drawing.Insert(terraces,ground.symmetry);
    auto contacts=PlanContacts(ground,water,rules,design ? importedRegions : terraces,settings.density);
    if (design) {
        for (auto& slot:water.settlement.slots) if (slot.preferredLevel>=0)
            slot.preferredLevel+=ground.BaseLevel();
        drawing.composition.resources=FreeResourceStyle(settings.seed,settings.play.ore);
    }
    if (generateGuides || design) drawing.BindSurveyedSeats(water);
    // Imported markers are preferences. A survey on a high shelf does
    // not promise a ramp. Keep the planning clearance and target, but
    // let the final walk graph determine eligible starting components.
    if (design) for (auto& slot:water.settlement.slots) slot.preferredLevel=-1;
    if (water.primary.empty()) {
        ground.trips=drawing.trips;
        for (const auto& seat : drawing.seats) ground.residences.push_back(seat.slot.target);
    }
    if (localSections && settings.land==WaterLayout::Inland)
        drawing.PlanJourneys(ground,water,terraces,settings.density,settings.seed);
    if (snapshots && !settings.symmetry && (generateGuides || design)) {
        std::ofstream file(settings.stages/"plan-domain.tsv");
        file<<"width\theight\tplayers\tseed\n"<<ground.Width()<<'\t'<<ground.Height()<<'\t'
            <<settings.play.players<<'\t'<<settings.seed<<'\n';
    }
    // A surveyed fall has already divided the full bank envelope at
    // its lip. Extending the low apron upstream would bury the drop.
    if (descending) contacts.envelope={};
    if (drawing.composition.upperBanks || drawing.composition.pool.innerArea)
        contacts.envelope=[&] { return drawing.composition.ValleyFloor(ground,water); };
    if (!drawing.foreland.empty()) {
        contacts.clearings.insert(contacts.clearings.end(),drawing.foreland.begin(),drawing.foreland.end());
        contacts.clearings=UnionRegionSpans(std::move(contacts.clearings));
    }
    if (localSections && drawing.composition.wet==FreeComposition::Islands &&
        drawing.composition.shoreContact==1. && drawing.composition.tiers>1 && contacts.coast &&
        contacts.lowApproaches.empty())
        contacts.raisedIsland=PlanIslandBase(ground,water,terraces);
    const bool onShore=!contacts.raisedIsland && !drawing.HasPrimaryRelief() && contacts.coast && !water.shores.empty();
    if (localSections && onShore)
        drawing.PlanSections(ground,water,contacts,terraces,settings.density,settings.seed);
    if (snapshots && !contacts.clearings.empty()) {
        std::ofstream file(settings.stages/"growth-room.tsv");
        file<<"y\tfirst\tpast\n";
        for (const auto& row : contacts.clearings)
            file<<row.y<<'\t'<<row.first<<'\t'<<row.past<<'\n';
    }
    if (compose && (settings.symmetry || !drawing.composition.valley.cuts.empty() || drawing.composition.land==8)) {
        const auto firstFace=ground.symmetry.fronts.size();
        const int upland=drawing.composition.Relief(ground,settings.density,settings.seed,water.area,terraces,contacts);
        if (upland) {
            for (auto& slot:water.settlement.slots) slot.preferredLevel=upland;
            if (drawing.composition.upperBanks) {
                // The district already owns the seats. Bind it to the
                // actual upper face on its side of both bordering arms.
                for (const auto& seat:drawing.seats) {
                    const auto face=std::ranges::find_if(terraces,[&](const auto& region) {
                        return Covers(region.rims,seat.slot.target);
                    });
                    if (face==terraces.end()) throw std::runtime_error("home outside raised river district");
                    auto& side=ground.symmetry.fronts.at(firstFace+std::size_t(face-terraces.begin())-1);
                    auto& district=drawing.places.at(seat.place);
                    if ((side.place>=0 && side.place!=seat.place) || (district.step && district.inside!=side.inside))
                        throw std::runtime_error("river district spans different upper banks");
                    side.place=seat.place;
                    district.inside=side.inside;
                    district.front=side.goal;
                    district.step=upland;
                    district.entrances=side.entrances;
                    district.accessOrder=side.accessOrder;
                }
            }
            // Keep the original coast or district owner. An island
            // target can be on a low landing even when the preferred
            // final residence is on its upper shelf.
            for (auto& seat:drawing.seats) {
                seat.slot.preferredLevel=upland;
                if (water.primary.empty() || std::ranges::any_of(terraces,[&](const auto& r) {
                    return Covers(r.rims,seat.slot.target);
                })) seat.level=upland;
            }
            // A projected high home needs its entire disk, even when
            // a rotated inner rim clips the edge of the surveyed plot.
            // Repair the supporting outline before deriving any contacts.
            for (auto& region:terraces) {
                if (region.parent || region.heightDifference!=upland) continue;
                std::vector<RegionSpan> needed;
                for (const auto& seat:drawing.seats) {
                    if (!Covers(region.rims,seat.slot.target)) continue;
                    for (const auto row:drawing.plots) {
                        const auto at=seat.slot.target;
                        const int dx=std::max({0,row.first-at.x,at.x-row.past+1});
                        if (dx*dx+(row.y-at.y)*(row.y-at.y)>StartPlot::DiskSquared(water.startArea)) continue;
                        needed.push_back(row);
                    }
                }
                if (needed.empty()) continue;
                auto core=OutlineRegionSpans(UnionRegionSpans(std::move(needed)),true);
                if (CombineRegionRims(core,region.rims,RimOperation::Subtract).empty()) continue;
                auto apron=ExpandRegionRims(ground,core,CliffPortApproach);
                auto extra=CombineRegionRims(apron,region.rims,RimOperation::Subtract);
                if (std::ranges::any_of(water.regions,[&](const auto& lake) {
                    return !CombineRegionRims(extra,lake.rims,RimOperation::Intersect).empty();
                })) continue;
                auto joined=CombineRegionRims(region.rims,apron,RimOperation::Join);
                if (joined.size()==region.rims.size()) region.rims=std::move(joined);
            }
            auto& art=drawing.composition;
            if (localSections && (art.upperBanks || !art.valley.cuts.empty()) && settings.density>=50) {
                // A cut and its complement expose the same cliff. The
                // surrounding floor can support more relief even when
                // two valleys end inland and share one upper bank.
                std::vector<std::size_t> banks;
                for (std::size_t i=1;i<terraces.size();++i)
                    if (!terraces[i].parent) banks.push_back(i);
                drawing.PlanBankHomes(ground,water,terraces,settings.density,settings.seed);
                art.tiers=2+int(settings.density>65);
                art.GrowRanges(ground,settings.density,settings.seed,water.area,terraces,contacts,
                    water.SurveyExtent(ground),false,std::move(banks));
            }
        }
        regions=std::move(terraces);
    } else regions=generateGuides ? PlanDryGuides(ground,settings.density,settings.seed,water.area,
        std::move(terraces),contacts,localSections ? &drawing.composition : nullptr)
        : std::move(importedRegions);
    if (snapshots && generateGuides) drawing.composition.SaveSurveys(settings.stages);
    if (localSections && !onShore)
        drawing.PlanSections(ground,water,contacts,regions,settings.density,settings.seed);
    if (snapshots) drawing.Save(settings.stages);
    if (snapshots && !ground.symmetry.fronts.empty()) {
        std::ofstream file(settings.stages/"regional-faces.tsv");
        file<<"face\tnext\tx\ty\tlow\thill\tfront-x\tfront-y\tentrances\tbasin\taccess-order\tterminal-of\tenclosing\tplace\n";
        int id=0;
        for (const auto& face : ground.symmetry.fronts)
            file<<id++<<'\t'<<face.next<<'\t'<<face.inside.x<<'\t'<<face.inside.y<<'\t'<<face.low<<'\t'
                <<face.hill<<'\t'<<face.goal.x<<'\t'<<face.goal.y<<'\t'<<face.entrances<<'\t'<<face.basin<<'\t'<<face.accessOrder<<'\t'<<face.terminalOf<<'\t'<<face.enclosing<<'\t'<<face.place<<'\n';
    }
    if (generateGuides) {
        PlanLakeIslands(ground,water,rules,regions,originalBanks,settings.density,settings.seed);
        if (settings.play.ore || settings.play.technology)
            RegisterLakeObjectives(ground,water,regions,originalBanks);
    }
    if (!settings.exportDesign.empty())
        WriteTerrainSvg(settings.exportDesign,ground,regions,water,water.settlement.slots,design ? &design->sketch : nullptr);
    // Trail-only layouts may bind natural bank contacts immediately.
    // Explicit demands and all highway densities defer that decision.
    // A local highway can create the same shared bank as a through
    // road. Keep the contact graph open until its supports are known.
    if (water.openContacts && (!(materials.highway || materials.trail)
        || (settings.demands.empty() && !density.Highways())))
        BindBankContacts(ground,water,regions,rules,{}, {},originalBanks,settings.stages);
    if (snapshots && (!water.islandSurvey.empty() || !water.islands.empty())) {
        SaveWaterPlan(settings.stages,water);
        SaveContours(settings.stages/"original-shores.txt",originalBanks);
    }
    if (snapshots && !regions.empty()) {
        SaveReliefPlan(settings.stages/"relief-regions.tsv",ground,regions);
        drawing.SaveSections(settings.stages,regions);
        const auto waterFootprint=contacts.waterCoverage();
        const auto area=MeasureRelief(ground,regions,waterFootprint.area);
        const auto dry=area.Dry(waterFootprint);
        std::ofstream stats(settings.stages/"relief-coverage.tsv");
        stats<<"land\tbase\tsecond\tthird\tweighted-tenths\tpercent"
             <<"\tdry-base\tdry-second\tdry-third\tdry-weighted-tenths\tdry-percent\n"
             <<area.land<<'\t'<<area.base<<'\t'<<area.second<<'\t'<<area.third<<'\t'<<area.Score()
             <<'\t'<<10.*area.Score()/std::max(1,area.land)
             <<'\t'<<dry.base<<'\t'<<dry.second<<'\t'<<dry.third<<'\t'<<dry.Score()
             <<'\t'<<10.*dry.Score()/std::max(1,dry.land)<<'\n';
    }
    auto originalRelief=DescribeRegionLevels(regions,ground);
    // An imported file numbers open arcs before enclosed rings.
    if (!generateGuides && !design) std::ranges::stable_partition(originalRelief,[](const Contour& c){return !c.closed;});
    const auto sourceGuides=BindRegionGuides(ground,water,originalRelief,originalBanks);
    if (drawing.composition.streamStride>1 && !water.drops.empty()) {
        auto& action=ground.symmetry;
        action.circuitOrder=action.order/drawing.composition.streamStride;
        for (const auto& [upper,lower]:water.drops)
            for (const auto& edge:water.DropLine(upper,lower))
                action.circuitEnds.emplace(edge.Start(),edge.End());
    }
    if (snapshots && !water.junctions.empty()) {
        SaveContours(settings.stages/"original-relief.txt",originalRelief);
        SaveWaterPlan(settings.stages,water);
        SaveJunctions(settings.stages,ground,water.junctions);
    }
    if (snapshots) {
        SaveContours(settings.stages/"raw-guides.txt",sourceGuides);
        // A drop splits the original guides before highway confirmation
        // creates native junctions. Record its own directed lip as well.
        std::ofstream seams(settings.stages/"raw-junction-seams.tsv");
        seams.exceptions(std::ios::failbit|std::ios::badbit);
        seams<<"x\ty\toutward\tleft-level\tright-level\tleft-owner\tright-owner\n";
        for (const auto& [e,a,b,c,d]:water.BoundarySeams())
            seams<<e.high.x<<'\t'<<e.high.y<<'\t'<<e.outward<<'\t'<<a<<'\t'<<b<<'\t'<<c<<'\t'<<d<<'\n';
        // Binding contacts may reorder two arcs of the same shoreline.
        // Preserve the owners paired with the source cliff endpoints.
        if (water.openContacts && !water.shores.empty()) {
            SaveContours(settings.stages/"raw-shores.txt",water.shores);
            SaveShoreOwners(settings.stages/"raw-shore-owners.tsv",water);
        }
    }
    record(stage);

    contours=sourceGuides;
    RampPlan plan;
    if (!settings.straightRamps.empty()) {
        requireUnfilled();
        plan=ReadStraightRamps(settings.straightRamps,ground,sourceGuides,rules);
        BindRampPorts(sourceGuides,contours,plan.ramps);
        AttachPlannedRamps(ground,contours,plan,water.GuideLocks(ground));
        plan.DeclareRamps(ground);
    }
    PathBridges pathBridges;
    std::vector<PathPassage> pendingPassages;
    std::set<Point> pathClearance;
    const auto protectOpenGround=[&](std::vector<bool>& cells) {
        pathBridges.ProtectSeaGaps(ground,cells);
        if (drawing.plots.empty() && std::ranges::none_of(water.islands,
            [](const LakeIsland& island) { return !island.lot.empty(); })) return;
        cells.resize(std::size_t(ground.Extent())*ground.Extent());
        for (const auto row : drawing.plots)
            for (int x=row.first;x<row.past;++x) if (ground.Contains({x,row.y}))
                cells[ground.Index({x,row.y})]=true;
        for (const auto& island:water.islands)
            for (const auto at:island.lot) cells[ground.Index(at)]=true;
    };
    const auto withClearance=[&](std::vector<bool> cells) {
        protectOpenGround(cells);
        if (!pathClearance.empty() || !pathBridges.spans.empty()) {
            cells.resize(static_cast<std::size_t>(ground.Extent())*ground.Extent());
            for (auto p : pathClearance) cells[ground.Index(p)]=true;
        }
        pathBridges.Protect(ground,cells);
        for (const auto& bridge : pathBridges.spans) if (!bridge.span.elevated)
            for (int i=0; i<=bridge.span.Length(); ++i) for (int lane=-1; lane<=1; ++lane)
                if (const auto p=bridge.span.At(i,lane); ground.Contains(p)) cells[ground.Index(p)]=true;
        return cells;
    };
    // Record original SVG boundary ownership before generated supports
    // append or split contours. New automatic islands retain style checks.
    std::set<Point> drawnBanks,drawnCliffs;
    if (design) {
        for (const auto& c:water.shores) for (auto edge:c.Edges()) drawnBanks.insert(edge.Start());
        for (const auto& c:sourceGuides) for (auto edge:c.Edges()) drawnCliffs.insert(edge.Start());
    }
    const auto finalizeGuides=[&] {
        stage="finalize-guides";
        auto clock=std::chrono::steady_clock::now();
        std::ofstream shapeTimes;
        if (snapshots) {
            shapeTimes.open(settings.stages/"guide-timings.tsv");
            shapeTimes<<"group\tcontour\tmilliseconds\n";
        }
        const auto measure=[&](const char* group,int index=-1) {
            if (!snapshots) return;
            const auto now=std::chrono::steady_clock::now();
            shapeTimes<<group<<'\t'<<index<<'\t'<<std::chrono::duration<double,std::milli>(now-clock).count()<<'\n';
            clock=now;
        };
        auto attachedGuides=plan.ramps.empty() && pathBridges.heads.empty() ? std::vector<Contour>{} : contours;
        // A bank can gain stations before a protected head. Retain the
        // guide that owns the old cut until both endpoints are rebound.
        const auto attachedBanks=pathBridges.heads.empty() ? std::vector<Contour>{} : water.shores;
        auto protectedCells=withClearance(water.GuideLocks(ground));
        protectedCells.resize(static_cast<std::size_t>(ground.Extent())*ground.Extent());
        // Shaping changes one incident face at a time. Leave one
        // additional row for a real native frame beside a home plot.
        // Only the original disk is reserved during actual paving.
        for (const auto row:drawing.plots)
            for (int y=row.y-1;y<=row.y+1;++y) for (int x=row.first-1;x<=row.past;++x)
                if (ground.Contains({x,y})) protectedCells[ground.Index({x,y})]=true;
        ground.ProtectFootprints(FixtureId::Ramp,protectedCells);
        if (!water.shores.empty()) {
            auto locks=protectedCells;
            ProtectWaterEndpoints(ground,water,locks);
            if (FinalizeBankGuides(ground,water,wet,locks))
                BindJunctions(ground,water.junctions,contours,water.shores);
        }
        measure("banks");
        // A relief-only style edit cannot claim the dry face of an
        // already attached shoreline. Preserve both sides of its edge.
        for (const auto& bank : water.shores) for (auto e : bank.Edges())
            for (auto p : {e.high,e.Low()}) if (ground.Contains(p)) protectedCells[ground.Index(p)]=true;
        // A drawn access refers to the original cliff. Keep its two sides
        // together during style edits only. The ramp survey below owns the
        // actual cut, the footprint and both landing checks.
        if (design) for (const auto& request:design->sketch.ramps) {
            const auto p=request.target;
            protectedCells[ground.Index(p)]=true;
            for (auto d:Direction) if (ground.Contains(p+d)) protectedCells[ground.Index(p+d)]=true;
        }
        if (generateGuides) ShapeParallelLedges(ground,contours,protectedCells,settings.seed);
        // Ledge shaping can change station numbers before a fixed
        // opening. Rebind the original cuts before measuring its two arms.
        const bool rebindBeforeRelief=generateGuides && (!attachedGuides.empty() || !attachedBanks.empty());
        if (rebindBeforeRelief) {
            BindRampPorts(attachedGuides,contours,plan.ramps,pathBridges.heads,attachedBanks,water.shores);
            attachedGuides=contours;
        }
        std::vector<std::vector<CurveCut>> reservedCuts(contours.size());
        for (const auto& ramp : plan.ramps) reservedCuts[ramp.contour].push_back({ramp.first,ramp.last});
        for (const auto& piece : pathBridges.heads) {
            const auto& c=piece.arc.connection;
            if (c.contour<contours.size()) reservedCuts[c.contour].push_back(c.cut);
        }
        std::vector<std::pair<std::size_t,GuideMacroFault>> reliefFaults;
        // The upper tier can retreat into its own plateau. Finalize it before
        // measuring the room left on a lower ledge beside a protected bank.
        std::vector<std::size_t> order;
        for (std::size_t id=0; id<contours.size(); ++id) order.push_back(id);
        if (generateGuides) std::stable_sort(order.begin(),order.end(),[&](auto a,auto b) {
            return contours[a].low>contours[b].low;
        });
        measure("ledges");
        for (auto id : order) {
            const auto fault=FinalizeReliefGuide(ground,contours[id],protectedCells,reservedCuts[id],
                settings.seed,contours,water.shores);
            measure("relief",int(id));
            if (fault) reliefFaults.emplace_back(id,*fault);
        }
        if (snapshots) SaveContours(settings.stages/"guides.txt",contours);
        const auto reportGuide=[&](std::string_view kind,std::size_t id,GuideMacroFault fault) {
            const auto message=std::string(kind)+" guide "+std::to_string(id)+" has a near-"
                +(fault.circular ? "arc" : "straight")+" reach of "+std::to_string(fault.length)
                +" cells at ("+std::to_string(fault.at.x)+","+std::to_string(fault.at.y)+")";
            const auto& line=kind=="water" ? water.shores[id] : contours[id];
            const auto& drawn=kind=="water" ? drawnBanks : drawnCliffs;
            const bool authored=design && std::ranges::any_of(line.Edges(),[&](auto e){return drawn.contains(e.Start());});
            if (!authored && !settings.geometryOnly) throw std::runtime_error(message);
            std::cout<<"ADVISORY "<<message<<'\n';
        };
        for (const auto& [id,fault]:reliefFaults) reportGuide("relief",id,fault);
        for (std::size_t id=0; id<water.shores.size(); ++id) {
            const auto& shore=water.shores[id];
            const auto reaches=MeasureMacroReaches(shore);
            if (!reaches.empty()) {
                const auto& reach=reaches.front();
                reportGuide("water",id,{shore.Edges()[reach.first].Start(),reach.length,reach.circular});
            }
        }
        BindRampPorts(attachedGuides,contours,plan.ramps,pathBridges.heads,
            rebindBeforeRelief ? water.shores : attachedBanks,water.shores);
        pathBridges.BindHeadStations(contours,water.shores);
        record(stage);
    };
    // Only boundaries with pending spatial requests need to wait for
    // joint clearance. Both schedules finalize the same guides once.
    const bool joint=(!contours.empty() || !water.shores.empty()) && (materials.highway || materials.trail);
    if (!joint) finalizeGuides();

    stage="region-levels";
    // Keep the original terrain draw. Only the later adjustment of
    // structural supports can depart from area and macro shape targets.
    water.enforceDesignTargets=!settings.geometryOnly;
    water.requireContinuity=!settings.geometryOnly;
    wet=DescribeWaterOwners(ground,water);
    if (snapshots && !wet.empty()) {
        SaveWaterSurface(settings.stages/"planned-water.tsv",ground,wet);
        SaveContours(settings.stages/"planned-shores.txt",water.shores);
        // A reserved waterfall has a section on the original channel.
        // The road survey can move its sockets before confirmation.
        // Keep both endpoints with the same-stage owner table.
        if (!water.drops.empty()) {
            std::ofstream out(settings.stages/"planned-drops.tsv");
            out<<"upper\tlower\tx\ty\tto-x\tto-y\n";
            for (auto [upper,lower]:water.drops) {
                const auto& river=water.regions[upper].course;
                for (auto edge:water.DropLine(upper,lower)) if (!river.empty() && edge.high==river.back()) {
                    const auto p=edge.high,q=edge.Low();
                    out<<upper+1<<'\t'<<lower+1<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<q.x<<'\t'<<q.y<<'\n';
                }
            }
        }
    }
    record(stage);

    if (settings.guidesOnly) {
        requireUnfilled();
        auto preview=settings.out;
        preview.replace_extension(L".guides.svg");
        MakePlanPreview(preview,curves,drawing,plan,pathBridges,{},settings.seed,true,layout);
        // Count the clipped faces themselves. A coastal stroke can be
        // inland after spacing; a river mouth alone is not an open lake.
        int area=0,coastal=0,coastArea=0,coastEdges=0,shore=0,shared=0;
        for (const auto& body:water.regions) {
            const auto rows=MapInterior(ground,body.rims);
            const int size=RegionArea(ground,rows);
            area+=size;
            if (body.kind!=WaterKind::Coast || !water.primary.empty()) continue;
            int open=0;
            for (const auto& rim:body.rims) for (const auto e:rim.Edges())
                open+=ground.Contains(e.Low()) && !ground.Contains(e.high);
            if (!open) continue;
            ++coastal;
            coastArea+=size;
            coastEdges+=open;
        }
        for (const auto& bank:water.shores) {
            shore+=int(bank.Edges().size());
            if (bank.heightStep) shared+=int(bank.Edges().size());
        }
        std::cout<<"HYDRO area="<<area<<" coastal="<<coastal<<" coast-area="<<coastArea
            <<" open-edges="<<coastEdges<<" banks="<<shore<<" shared="<<shared<<'\n';
        std::cout<<"RESULT guides seed="<<settings.seed<<" stage="<<stage<<'\n';
        return;
    }
    stage="road-plan";
    requireUnfilled();
    auto demands=settings.demands;
    const bool automatic=density.Highways() || density.Trails() || density.walking;
    auto& path=curves.paths;
    if (!demands.empty() || automatic || settings.networkOnly) {
        path=PathGraph::Plan(ground,demands,rules.PathFixtures());
        if (density.Highways()) path->PlanHighways(landscape,rules,density.Highways(),settings.seed,settings.stages,
            &plan,drawing.upperRoute,drawing.crossings,drawing.composition.HighwayChords(ground),
            drawing.composition.streamStride);
    }
    std::optional<TerrainPlan> support;
    PathBridges elevated;
    if (!path && water.openContacts) {
        contours=BindBankContacts(ground,water,regions,rules,{}, {},originalBanks,settings.stages);
        wet=DescribeWaterOwners(ground,water);
    }
    if (path) {
        recordUnfilled("road-plan-unfilled.state");
        if (snapshots) path->Save(ground,settings.stages,"requested-");
        if (joint && snapshots) SaveLevelView(settings.stages/"junction-layout.state",ground);
        std::ofstream order;
        if (snapshots) {
            order.open(settings.stages/"road-plan-order.tsv");
            order<<"step\tstatus"<<std::endl;
        }
        const auto phase=[&](const char* name) {
            requireUnfilled();
            if (order.is_open()) order<<name<<"\tdone"<<std::endl;
        };
        std::ofstream fixtures;
        if (snapshots) {
            fixtures.open(settings.stages/"fixed-plan-order.tsv");
            fixtures<<"step\troad-nodes\tpassages\topen-drops\twaterfalls\ttransitions\tbank-locks"<<std::endl;
        }
        const auto recordFixtures=[&](const char* name,const TerrainPlan& layout) {
            requireUnfilled();
            if (!fixtures.is_open()) return;
            const auto& state=layout.water;
            layout.levels.fixtures.Save(settings.stages/(std::string(name)+"-fixtures.tsv"));
            const auto turns=std::ranges::count_if(state.junctions,[&](const auto& j){return MovableContact(j,rules);});
            fixtures<<name<<'\t'<<path->FixedNodes().size()<<'\t'<<pendingPassages.size()<<'\t'<<state.drops.size()
                <<'\t'<<state.junctions.size()-turns<<'\t'<<turns<<'\t'<<state.junctionOwner.size()<<std::endl;
        };
        if (design && !design->sketch.roads.empty() && settings.demands.size()>1)
            path->BindStreetEnds(landscape,rules.PathFixtures(),true);
        path->PlanJunctionSites(ground,rules.PathFixtures(),settings.stages);
        if (joint) {
            path->PlanWaterExits(ground,wet,rules,settings.stages);
            path->DeclareNodes(ground);
        }
        path->PlanIntervals(landscape,rules,settings.stages,settings.seed);
        path->CheckRoadSpace(landscape,rules,settings.stages);
        requireUnfilled();
        if (snapshots && !automatic) {
            path->Save(ground,settings.stages,"network-");
            recordUnfilled("network-unfilled.state");
        }
        if (settings.networkOnly && !automatic) {
            phase("road-network");
            record("road-network");
            std::cout<<"RESULT network seed="<<settings.seed<<" stage=road-network\n";
            return;
        }
        path->DeclareSites(ground);
        recordFixtures("junction-sites",landscape);
        // The four arms of a shared island belong to the bridge survey.
        // The road graph is still intact. No crossing has been cut yet.
        // The allowance for elective relief is measured before any
        // compulsory island can change either dry area or raised area.
        const auto limits=DryPlateauLimits(ground,settings.density,settings.seed,water.area);
        int remaining=limits.Capacity();
        if (joint) for (const auto& region : regions) if (!region.parent)
            remaining-=RegionArea(ground,RegionInterior(region.rims,ground.Extent()));
        BridgeIslands islands;
        if (joint) islands=path->PlanBridgeIslands(landscape,plan,rules,
            settings.stages,settings.seed);
        if (joint) support=path->PlanSupports(landscape,rules,settings.stages,
            limits,std::max(0,remaining),settings.seed);
        auto& active=support ? *support : landscape;
        auto& levels=active.levels;
        if (joint) {
            if (snapshots) levels.fixtures.Save(settings.stages/"supported-fixtures.tsv");
            elevated=path->PlanElevated(active,islands,rules,settings.stages,settings.seed);
            recordUnfilled("elevated-before-links-unfilled.state");
            phase("elevated-spans");
            path->ProjectJunctions(active,islands,elevated,rules,settings.stages);
        }
        const auto linkRoutes=[&](const char* prefix) {
            path->PlanLinks();
            if (!path->HasProposals()) return;
            if (snapshots) path->Save(levels,settings.stages,prefix);
            path->AttachBranches(levels,rules.PathFixtures());
        };
        linkRoutes("initial-");
        recordUnfilled("plan-road-links-unfilled.state");
        if (joint && snapshots && path->HasFixtures()) path->Save(levels,settings.stages,"positioned-");
        if (joint) path->ClearJunctions(active,plan,elevated,rules,settings.stages);
        else {
            levels.fixtures.Erase(FixtureId::Crossing);
            path->DeclareNodes(levels);
        }
        if (snapshots && path->HasFixtures()) path->Save(levels,settings.stages,"seated-");
        phase("road-junctions");
        if (levels.symmetry.Enabled()) plan.RebindStraightSeats(active.relief);
        pendingPassages=path->PlanAccess(active,plan,pathBridges,elevated,rules,settings.stages);
        if (!pendingPassages.empty()) phase("path-passages");
        if (path->HasNewRoutes()) {
            linkRoutes("before-service-");
            path->DeclareNodes(levels);
        }
        recordFixtures("road-structures",active);
        if (joint && active.water.openContacts)
            path->FinishContacts(active,plan,pathBridges,elevated,pendingPassages,rules,settings.stages);
        recordFixtures("water-contacts",active);
        if (snapshots) path->Save(levels,settings.stages,automatic ? "arterial-" : "planned-");
    }
    record(stage,path ? "done" : "unimplemented");
    if (path && joint) {
        stage="path-clearance";
        recordUnfilled("path-clearance-unfilled.state");
        pathClearance=PreparePathClearance(*path,support ? *support : landscape,plan,pathBridges,
            pendingPassages,elevated,rules,settings.stages,!settings.geometryOnly);
        if (support) landscape=std::move(*support);
        record(stage,!pathBridges.heads.empty() || !pathClearance.empty() ? "done" :
            path->Sections().empty() ? "skipped" : "pending");
    }
    if (joint) finalizeGuides();
    if (snapshots) {
        if (!pathBridges.heads.empty()) pathBridges.SaveHeads(settings.stages/"ramp-layout-heads.tsv");
        SaveLevelView(settings.stages/"ramp-layout.state",ground);
        SaveContours(settings.stages/"ramp-layout-contours.txt",contours);
    }
    stage="plan-ramps";
    requireUnfilled();
    PassageOrder::BindApproaches(ground.symmetry,contours,pathBridges);
    water.DeclareContacts(ground,rules);
    plan.DeclareRamps(ground);
    auto rampReserve=withClearance(water.GuideLocks(ground));
    // A retained headwater needs a bank between its tip and any
    // future tread. Include the clearance in the ramp survey.
    if (generateGuides) for (auto p:water.RetainedEndpoints(ground)) {
        rampReserve.resize(std::size_t(ground.Extent())*ground.Extent());
        VisitClearanceVicinity(ground,p,[&](Point q){ rampReserve[ground.Index(q)]=true; },CliffPortApproach);
    }
    FixedSpace bankSeats;
    if (automatic && path && density.walking)
        path->ReserveBankSeats(landscape,pathBridges,pathClearance,rules,rampReserve,bankSeats,settings.stages);
    // The deck permits flat ground below, never a sloping tread or wing.
    for (const auto& bridge : pathBridges.spans) if (bridge.span.elevated) {
        rampReserve.resize(std::size_t(ground.Extent())*ground.Extent());
        for (int row=bridge.span.DeckFirst();row<bridge.span.DeckPast();++row)
            for (int lane=-1;lane<=1;++lane)
                if (auto p=bridge.span.At(row,lane);ground.Contains(p)) rampReserve[ground.Index(p)]=true;
    }
    std::vector<std::span<const Point>> accessParcels;
    if (layout && settings.play.players) {
        for (const auto& s:layout->starts) accessParcels.emplace_back(s.sites);
        for (const auto& o:layout->ore) accessParcels.emplace_back(o.sites);
        for (const auto& t:layout->tech) accessParcels.emplace_back(t.sites);
    }
    if (settings.straightRamps.empty())
        plan=PlanRamps(ground,contours,rules,settings.connectivity,settings.slopes,settings.seed,rampReserve,wet,
            std::move(plan.ramps),density.Trails()>0,&pathBridges,bankSeats,
            design ? std::span<const RampRequest>(design->sketch.ramps) : std::span<const RampRequest>{},accessParcels);
    if (snapshots && !plan.ramps.empty())
        SaveRamps(settings.stages/"planned-ramps.txt",{plan.ramps.begin(),plan.ramps.end()});
    if (!settings.rampMoves.empty()) ReadRampMoves(settings.rampMoves,ground.Extent(),contours,plan.ramps);
    FinalizeRampPlan(ground,contours,rules,plan,rampReserve,settings.wave,settings.seed,wet);
    plan.DeclareRamps(ground);
    // The selection snapshot precedes the tread survey and explicit
    // moves. Record the actual structural contract before trail fitting.
    if (snapshots && !plan.ramps.empty())
        SaveRamps(settings.stages/"declared-ramps.txt",{plan.ramps.begin(),plan.ramps.end()});
    recordUnfilled("plan-ramps-unfilled.state");
    const bool hasRamps=!plan.ramps.empty();
    record(stage,hasRamps ? "done" : "skipped");

    if (water.primary.size()>1) {
        stage="plan-island-links";
        requireUnfilled();
        pathBridges.PlanIslandLinks(ground,water,wet,settings.connectivity,settings.stages);
        recordUnfilled("plan-island-links-unfilled.state");
        record(stage);
    }
    stage="plan-water-bridges";
    requireUnfilled();
    std::ofstream bridgeSurvey;
    if (snapshots && !wet.empty() && settings.connectivity && !rules.WaterBridges().empty()) {
        bridgeSurvey.exceptions(std::ios::failbit|std::ios::badbit);
        bridgeSurvey.open(settings.stages/"water-bridge-sites.tsv");
    }
    auto bridgeLocks=withClearance({});
    ground.ProtectFootprints(FixtureId::Ramp,bridgeLocks);
    auto bridges=PlanWaterBridges(ground,water,wet,rules,plan.ramps,bridgeLocks,
        settings.connectivity,settings.seed,
        bridgeSurvey.is_open() ? &bridgeSurvey : nullptr,&pathBridges);
    if (bridgeSurvey.is_open()) bridgeSurvey.close();
    // Ordinary ramp and bank edits may have changed the indices of
    // previously fixed cuts. Rebind by the original ports and verify
    // every edge of the fixed seam before structural confirmation.
    for (auto& piece : pathBridges.heads) {
        auto& c=piece.arc.connection;
        const auto& rim=c.contour<contours.size() ? contours[c.contour] : water.shores.at(c.contour-contours.size());
        c.cut=LocateFixedCurveCut(rim,c.ports);
        const auto& seam=piece.arc.replacement;
        if (c.cut.last-c.cut.first+1!=int(seam.size()))
            throw std::runtime_error("fixed interval changed length during guide edits");
        for (std::size_t i=0; i<seam.size(); ++i) if (rim.Edges()[(c.cut.first+i)%rim.Edges().size()]!=seam[i])
            throw std::runtime_error("fixed interval changed edge during guide edits");
    }
    pathBridges.BindHeadStations(contours,water.shores);
    // Rejoining or splitting an earlier rim can renumber every
    // later one. Export the actual fixed cuts used by paving.
    recordUnfilled("plan-water-bridges-unfilled.state");
    record(stage,bridges.empty() ? "skipped" : "done");
    if (automatic && path) {
        stage="plan-wood-bridges";
        requireUnfilled();
        const auto prior=pathBridges.spans.size();
        if (density.walking && (!wet.empty() || !contours.empty()))
            path->PlanWoodBridges(landscape,plan,bridges,pathBridges,pathClearance,rules,density.walking,settings.seed,settings.stages);
        if (density.Highways() && !water.primary.empty() && pathBridges.spans.size()>prior)
            path->ServeIslandLinks(landscape,pathBridges,pathClearance,rules);
        if (snapshots && !pathBridges.heads.empty())
            pathBridges.SaveHeads(settings.stages/"planned-heads.tsv");
        recordUnfilled("plan-wood-bridges-unfilled.state");
        record(stage,prior==pathBridges.spans.size() ? "skipped" : "done");
        stage="plan-trails";
        requireUnfilled();
        if (density.Trails())
            path->PlanTrails(landscape,plan,bridges,pathBridges,pathClearance,rules,density.Trails(),settings.wave,settings.seed,settings.stages);
        if (snapshots) {
            path->Save(ground,settings.stages,"planned-");
            if (!pathBridges.spans.empty()) pathBridges.Save(settings.stages/"planned-ground-bridges.tsv");
        }
        recordUnfilled("plan-trails-unfilled.state");
        record(stage,density.Trails() ? "done" : "skipped");
        if (snapshots) {
            path->Save(ground,settings.stages,"network-");
            recordUnfilled("network-unfilled.state");
        }
        if (settings.networkOnly) {
            record("road-network");
            std::cout<<"RESULT network seed="<<settings.seed<<" stage=road-network\n";
            return;
        }
    }
    if (snapshots && (!plan.ramps.empty() || !pathBridges.heads.empty()))
        SaveConnectionPorts(settings.stages/"connection-ports.tsv",plan,pathBridges);
    const bool hasDecks=!pathBridges.spans.empty();
    const bool hasLow=std::ranges::any_of(pathBridges.spans,[](const auto& link) { return !link.span.elevated; });
    record("plan-ground-bridges",hasLow ? "done" : path ? "skipped" : "unimplemented");
    record("plan-elevated-bridges",!pathBridges.heads.empty() ? "done" : path ? "skipped" : "unimplemented");

    OrdinarySurface relief;
    if (settings.hills) {
        stage="plan-hills";
        requireUnfilled();
        relief=OrdinarySurface::DeclareRelief(ground,settings.hills,settings.wave,settings.seed,settings.stages);
        recordUnfilled("plan-hills-unfilled.state");
        record(stage);
    }
    stage="confirm-structure";
    if (snapshots) ground.fixtures.Save(settings.stages/"confirmed-fixtures.tsv");
    if (path) {
        path->Confirm(ground);
        recordUnfilled("confirm-path-unfilled.state");
        if (snapshots) path->Save(ground,settings.stages,"confirmed-");
    }
    if (hasDecks) {
        pathBridges.ConfirmSpans(ground,wet,contours,water.shores);
        if (snapshots && !pathBridges.heads.empty()) pathBridges.SaveHeads(settings.stages/"confirmed-heads.tsv");
        if (snapshots) {
            pathBridges.Save(settings.stages/"confirmed-ground-bridges.tsv");
            SaveRepairEnds(ground,rules,pathBridges,settings.stages/"confirmed-repair-ends.tsv");
        }
    }
    ConfirmRampBindings(ground,contours,plan.ramps,water.GuideLocks(ground));
    BindJunctions(ground,water.junctions,contours,water.shores);
    curves.Connect(plan,pathBridges,bridges);
    const auto confirmedFaces=curves.Arrangement();
    if (snapshots) {
        ground.fixtures.SaveLinks(settings.stages,"confirmed");
        confirmedFaces.Save(settings.stages/"confirmed-boundary-sides.tsv");
        if (!confirmedFaces.Landmarks().empty()) {
            std::ofstream points(settings.stages/"confirmed-face-witnesses.tsv");
            points<<"x\ty\n";
            for (auto p : confirmedFaces.Landmarks()) points<<p.x<<'\t'<<p.y<<'\n';
        }
    }
    if (const auto why=confirmedFaces.CheckSides()) throw std::runtime_error(why.Describe());
    // Confirm walk obligations while the plan still owns the player
    // orbits and the divider geometry. A two-way swap maps its journey
    // to itself. Longer orbits have distinct pairs of approaches.
    const bool preserveApproaches=Connectivity::Main(settings.connectivity) || !ground.residences.empty() ||
        (settings.play.players>1 && ground.symmetry.order>2);
    auto walkWindows=DividerCrossings(ground,drawing.composition);
    if (snapshots) {
        SaveLevelView(settings.stages/"height.state",ground);
        SaveContours(settings.stages/"confirmed-contours.txt",contours);
        SaveRamps(settings.stages/"confirmed-ramps.txt",{plan.ramps.begin(),plan.ramps.end()});
        if (!water.junctions.empty()) SaveJunctions(settings.stages,ground,water.junctions);
        if (!wet.empty()) {
            SaveContours(settings.stages/"confirmed-shore-guides.txt",water.shores);
            SaveShoreOwners(settings.stages/"confirmed-shore-owners.tsv",water);
            SaveWaterSurface(settings.stages/"confirmed-water.tsv",ground,wet);
            if (!bridges.empty()) SaveWaterBridges(settings.stages/"confirmed-water-bridges.tsv",bridges);
        }
        if (!plan.clearance.empty()) {
            std::ofstream clearance(settings.stages/"ramp-clearance.tsv");
            clearance.exceptions(std::ios::failbit|std::ios::badbit);
            clearance << "x\ty\tlevel\n";
            for (auto p : plan.clearance) clearance << p.x << '\t' << p.y << '\t' << ground.Level(p) << '\n';
        }
        if (!plan.seatDiagnostics.empty()) {
            std::ofstream log(settings.stages/"ramp-seat-diagnostics.txt");
            for (const auto& line : plan.seatDiagnostics) log << line << '\n';
        }
        if (!plan.accessTargets.empty()) {
            std::ofstream access(settings.stages/"main-cliff-access.tsv");
            access.exceptions(std::ios::failbit|std::ios::badbit);
            access << "contour\tupper-x\tupper-y\tlower-x\tlower-y\n";
            for (const auto& link : plan.accessTargets)
                access << link.contour << '\t' << link.upper.x << '\t' << link.upper.y << '\t'
                    << link.lower.x << '\t' << link.lower.y << '\n';
        }
    }
    record(stage);
    progress(25);

    // Retain the confirmed geometry even as paving changes the live curves.
    std::function<void(const MapObjects&)> updatePreview;
    if (design || compose || (settings.planOnly && generateGuides)) {
        auto preview=settings.out;
        preview.replace_extension(L".plan.svg");
        updatePreview=MakePlanPreview(preview,curves,drawing,plan,pathBridges,bridges,settings.seed,false,layout);
    }
    stage="stage-key-terrain";
    const bool hasPathFixtures=path && path->HasFixtures();
    auto terrain=StageKeyTerrain(ground,plan.ramps,bridges,water.junctions,hasPathFixtures ? &*path : nullptr,pathBridges.heads,0,pathBridges.piers);
    terrain.walkWindows=std::move(walkWindows);
    for (const auto& link : pathBridges.spans) {
        const auto& span=link.span;
        if (span.elevated || span.exitSide>=0 || span.scenic) continue;
        auto& lanes=terrain.groundDecks[span.AlongX()];
        for (int row=0;row<=span.Length();++row)
            for (int lane=-1;lane<=1;++lane) lanes.push_back(span.At(row,lane));
    }
    protectOpenGround(terrain.boundaryClearance);
    const auto decks=StageGroundBridges(pathBridges,ground,terrain.overhead,terrain.viewCeiling,settings.stages);
    terrain.crossings=ground.fixtures.All().crossings;
    const auto& landmarks=confirmedFaces.Landmarks();
    terrain.faceWitnesses.assign(landmarks.begin(),landmarks.end());
    terrain.frameDivisions=confirmedFaces.FrameDivisions();
    // A ramp is a condensed edge in the walk graph. Its intermediate
    // clear treads must stay open too, not just the two landing cells.
    for (const auto& ramp : plan.ramps) for (const auto at : RampWalk(ramp)) {
        const auto local=at-ramp.origin;
        if (!ground.Contains(at)) continue;
        const auto i=ground.Index(at);
        const auto& c=terrain.cells[i];
        const int level=terrain.keyFrames[i] ? c.elevation : ramp.datum+(local==ramp.shape->upperLanding ? 4 : 0);
        if (terrain.viewCeiling.empty()) terrain.viewCeiling.resize(terrain.cells.size());
        if (!rules.CliffBacks().Converts(terrain.keyFrames[i] ? rules.Surface(c.tile,c.subTile).terrain : 0,c.overlay))
            continue;
        for (auto d : BackProbes) if (ground.Contains(at+d))
            FrameCeiling::Lower(terrain.viewCeiling[ground.Index(at+d)].cliffBack,level+CliffOcclusionRise);
    }
    if (preserveApproaches)
    for (const auto& ramp : plan.ramps) if (RampWalkLength(ground,ramp)) {
        terrain.walkEntrances.push_back(ramp.origin+ramp.shape->upperLanding);
        terrain.walkEntrances.push_back(ramp.origin+ramp.shape->lowerLanding);
    }
    // The broad-floor goals identified by the ramp survey are
    // endpoints, just like the landings. Let either approach move so
    // long as the actual floor still reaches the declared goal.
    std::set<Point> goals;
    for (const auto& access : plan.accessTargets) for (auto p : {access.upper,access.lower})
        if (goals.insert(p).second) terrain.walkEntrances.push_back(p);
    if (Connectivity::Main(settings.connectivity) && !water.regions.empty())
        terrain.walkInteriors=BankNetwork::Survey(ground,water,[&](Point p){
            return ReadBoundaryCell(ground,wet,p);
        }).Interiors(ground);
    for (const auto& bridge : pathBridges.spans) for (int row : {0,bridge.span.Length()}) {
        if (bridge.span.Open(row)) continue;
        const auto landing=bridge.span.Landing(row);
        if (!bridge.span.scenic && (Connectivity::Main(settings.connectivity) ||
            (!water.primary.empty() && Connectivity::Teams(settings.connectivity)))) {
            // Each mouth must still reach its own bank with the deck
            // removed. A bare landing and a route across the span can
            // both survive while the last exit onto land is lost.
            const auto [x,y]=landing.ApronCell(0);
            if (ground.Contains({x,y}) && goals.insert({x,y}).second) terrain.walkEntrances.push_back({x,y});
        }
        if (bridge.Direct(row)) continue;
        const auto& stop=bridge.nearby[row!=0];
        // All lanes need walking ground. Only a direct road requires a
        // clear apron. A walkable native shore is valid for other banks.
        for (int lane=-1; lane<=1; ++lane) {
            const auto [x,y]=landing.ApronCell(lane);
            terrain.walkLandings.push_back({{x,y},landing.z,
                !lane && stop ? std::optional{stop->terminal} : std::nullopt});
        }
    }
    if (snapshots) {
        if (!water.junctions.empty()) SaveMapState(settings.stages/"junction-stamps.state",ground,terrain.cells);
        if (!pathBridges.heads.empty()) SaveMapState(settings.stages/"head-stamps.state",ground,terrain.cells);
        if (hasPathFixtures) SaveMapState(settings.stages/"path-stamps.state",ground,terrain.cells);
        if (hasRamps) SaveMapState(settings.stages/"ramp-stamps.state",ground,terrain.cells);
        if (!bridges.empty()) SaveMapState(settings.stages/"water-bridge-stamps.state",ground,terrain.cells);
    }
    record(stage,hasDecks || hasPathFixtures || hasRamps || !bridges.empty() || !water.junctions.empty() ? "done" : "skipped");

    if (settings.planOnly) {
        std::cout<<"RESULT planned seed="<<settings.seed<<" stage="<<stage<<'\n';
        return;
    }

    stage="solve-contours";
    progress(40);
    // Ordinary paths only borrow the landing reservations while the
    // terrain is being paved. They own no native frames at this point.
    std::vector<std::size_t> reserved;
    const auto shoulders=path && !pathClearance.empty() ? path->OpenShoulders(ground,rules) : std::set<Point>{};
    if (!pathClearance.empty()) terrain.excludesApron.resize(terrain.cells.size());
    for (auto p : pathClearance) {
        const auto i=ground.Index(p);
        terrain.excludesApron[i]=TerrainDraft::ApronConflict::FaceOrCorner;
        if (!terrain.keyFrames[i] && !terrain.clearLandings[i]) {
            terrain.clearLandings[i]=true;
            if (shoulders.contains(p)) terrain.excludesApron[i]=TerrainDraft::ApronConflict::Flexible;
            reserved.push_back(i);
        }
    }
    // A direct bridge landing is exempt from corner setback. The
    // mandatory first layer at exposed shore faces still needs sand.
    for (const auto& bridge : pathBridges.spans) {
        const auto& span=bridge.span;
        for (int row : {-1,span.Length()+1}) for (int lane=-1; lane<=1; ++lane) {
            if (!bridge.Direct(row<0 ? 0 : span.Length())) continue;
            const auto i=ground.Index(span.At(row,lane));
            if (!terrain.excludesApron.empty() && terrain.excludesApron[i]!=TerrainDraft::ApronConflict::None)
                terrain.excludesApron[i]=TerrainDraft::ApronConflict::Face;
        }
    }
    auto native=SolveContours(ground,contours,rules,plan,bridges,terrain,water,wet,settings.wave,settings.seed,
        settings.stages,path ? &*path : nullptr);
    {
        const CurveArrangement connected(ground,native.contours,water.BoundarySeams());
        if (snapshots) connected.Save(settings.stages/"paved-boundary-sides.tsv");
        if (auto why=connected.CheckPaving(confirmedFaces)) throw std::runtime_error(why.Describe());
    }
    record(stage);

    stage="fill-structure-surface";
    std::vector<int> waterLevels;
    for (const auto& body : water.regions) waterLevels.push_back(body.level);
    auto& paving=curves.Accept(CloseAndFillTerrain(ground,ground.BaseLevel(),waterLevels,rules,terrain,
        std::move(native),settings.seed,settings.stages));
    water.CheckDropIslands(ground,paving.wet);
    pathBridges.BindSeaGaps(ground,[&](Point p) {
        const auto i=ground.Index(p);
        return BoundarySurfaceCell{paving.cells[i].elevation,paving.wet.empty() ? 0 : paving.wet[i]};
    },settings.stages);
    RecordNativeMates(ground,CurveId::Boundary,rules,paving.placements);
    if (snapshots) ground.fixtures.SaveLinks(settings.stages,"paved");
    for (const auto& pier : pathBridges.piers) for (const auto& frame : pier.frames) {
        const auto p=pier.origin+frame.offset;
        if (paving.wet.empty() || !paving.wet[ground.Index(p)])
            throw std::runtime_error("bridge pier lost water after boundary fill at ("+
                std::to_string(p.x)+","+std::to_string(p.y)+")");
    }
    record(stage);

    stage="commit-structure";
    progress(75);
    mapCells=std::move(paving.cells);
    const auto applyDecks=[&](const BridgeLayer& layer) {
        for (const auto& [p,frame] : layer) {
            auto& cell=mapCells[ground.Index(p)];
            if (cell.overlay!=255) throw std::runtime_error("occupied bridge overlay");
            cell.overlay=frame.type;
            cell.overlayData=frame.frame;
        }
    };
    applyDecks(decks);
    const auto finishBeach=[&]() {
        FinishBeachWidths(ground,rules,paving,mapCells,settings.seed);
        PlaceBackAccess(ground,rules,mapCells,paving.backAccess,settings.stages);
        if (snapshots && !paving.wet.empty()) SaveBeachWidths(settings.stages/"beach-widths.tsv",paving.beach);
    };
    if (!path || path->Sections().empty()) finishBeach();
    if (snapshots) {
        SaveMapState(settings.stages/"cliffs.state",ground,mapCells);
        SaveContours(settings.stages/"contours.txt",paving.contours);
        if (std::ranges::any_of(paving.contours,[](const Contour& contour) { return contour.Edges().empty(); })) {
            std::ofstream omitted(settings.stages/"omitted-contours.tsv");
            omitted.exceptions(std::ios::failbit|std::ios::badbit);
            omitted << "contour\twater-region\n";
            for (std::size_t id=0; id<paving.contours.size(); ++id) if (paving.contours[id].Edges().empty())
                omitted << id << '\t' << paving.contours[id].waterRegion << '\n';
        }
        SaveRamps(settings.stages/"ramps.txt",paving.ramps);
        if (!paving.bridges.empty()) SaveWaterBridges(settings.stages/"water-bridges.tsv",paving.bridges);
        SaveRampCourses(settings.stages/"ramp-courses.txt",paving.ramps);
        SavePavingOwners(settings.stages/"paving-owners.tsv",ground,rules,paving,water.junctions,pathBridges.heads);
        std::ofstream wave(settings.stages/"paving-wave.tsv");
        wave.exceptions(std::ios::failbit|std::ios::badbit);
        wave << "contour\tstrength\tbent-sections\tcomplex-sections\tmin-multiplier\tmax-multiplier"
            "\tguide-area2\truns-area2\tmacro-area2\tdraft-area2\tfinal-area2\n";
        for (std::size_t id=0; id<paving.wave.size(); ++id) {
            const auto& style=paving.wave[id];
            wave << id << '\t' << style.strength << '\t' << style.bentSections << '\t' << style.complexSections
                << '\t' << style.minimumMultiplier << '\t' << style.maximumMultiplier
                << '\t' << style.guideArea2 << '\t' << style.runsArea2 << '\t' << style.macroArea2
                << '\t' << style.draftArea2 << '\t' << style.finalArea2 << '\n';
        }
        std::ofstream profile(settings.stages/"paving-style.tsv");
        profile.exceptions(std::ios::failbit|std::ios::badbit);
        profile << "contour\twindows\tstraight\tcircular\n";
        for (std::size_t id=0; id<paving.contours.size(); ++id) {
            const auto [windows,line,circle]=MeasureCurveSimplicity(paving.contours[id]);
            profile << id << '\t' << windows << '\t' << line << '\t' << circle << '\n';
        }
    }
    record(stage);

    stage="pave-roads";
    if (path && !path->Sections().empty()) {
        for (auto i : reserved) terrain.clearLandings[i]=false;
        for (const auto& ramp : paving.ramps) if (ramp.shape->passage)
            for (const auto& [offset,level] : ramp.shape->treadClearance)
                terrain.clearLandings[ground.Index(ramp.origin+offset)]=false;
        for (const auto& [p,frame] : decks) if (MapGenBridgeTiles::Low(frame.type)) terrain.clearLandings[ground.Index(p)]=true;
        ReserveShoreContacts(ground,rules,paving,mapCells,terrain);
        path->RecordPaving(PavePaths(ground,rules,terrain,*path,mapCells,settings.seed,settings.stages,0,stage,settings.wave));
        finishBeach();
        record(stage);
    } else if (path) record(stage,"skipped");
    if (path && snapshots) SaveMapState(settings.stages/"roads.state",ground,mapCells);
    // Use the committed native frames, including bridge decks and the
    // walkable side of ordinary boundary tiles. Never read planning levels.
    std::vector<int> walkable(mapCells.size(),MapDomain::Outside);
    for (std::size_t i=0; i<mapCells.size(); ++i) {
        const auto& cell=mapCells[i];
        const auto* shape=path ? rules.DecodeShape(cell.tile) : nullptr;
        const bool pathFrame=(shape && CliffRules::Material(shape->family)) || (hasPathFixtures && rules.DecodeFixture(cell.tile));
        if (((rules.IsFlatGround(cell.tile,cell.subTile) || pathFrame) && !cell.slope)
            || (terrain.supportsShoreApron[i] && terrain.walkableFrames[i]))
            walkable[i]=cell.elevation;
    }
    for (const auto& piece : paving.placements) for (const auto& frame : rules.Shape(piece.shape).frames) {
        const auto at=piece.origin+frame.offset;
        if (IsWalkableBoundaryFrame(frame) && ground.Contains(at))
            walkable[ground.Index(at)]=mapCells[ground.Index(at)].elevation;
    }
    ExcludeCliffBacks(ground,rules,mapCells,walkable);
    if (path && path->HasUnpairedAccess() && !paving.wet.empty()) {
        stage="supplement-bridges";
        const auto before=pathBridges.spans.size(),first=path->Sections().size();
        const auto extra=snapshots ? settings.stages/"supplement" : fs::path{};
        if (snapshots) fs::create_directories(extra);
        path->PlanSupplement(ground,LocalWalkGraph(ground,walkable,paving.ramps),mapCells,paving.wet,
            terrain.clearLandings,paving.contours,pathBridges,rules,extra);
        if (snapshots) {
            pathBridges.Save(extra/"planned-ground-bridges.tsv");
            SaveRepairEnds(ground,rules,pathBridges,extra/"repair-ends.tsv");
            path->Save(ground,extra,"planned-");
        }
        const bool arms=first<path->Sections().size();
        if (before<pathBridges.spans.size()) {
            if (arms) path->DeclareNodes(ground);
            curves.Connect(plan,pathBridges,bridges);
            if (snapshots) {
                ground.fixtures.Save(extra/"confirmed-fixtures.tsv");
                ground.fixtures.SaveLinks(extra,"confirmed");
            }
        }
        if (arms) {
            path->Confirm(ground,mapCells);
            if (snapshots) path->Save(ground,extra,"confirmed-");
        }
        record(stage,before==pathBridges.spans.size() ? "skipped" : "done");

        stage="stage-supplement";
        const auto additions=StageGroundBridges(pathBridges,ground,terrain.overhead,terrain.viewCeiling,extra,before);
        applyDecks(additions);
        if (arms) {
            auto fixed=StageKeyTerrain(ground,{},{},{},&*path,{},first);
            for (std::size_t i=0; i<mapCells.size(); ++i) if (fixed.keyFrames[i]) {
                if (mapCells[i].tile || mapCells[i].slope || mapCells[i].overlay!=255 || terrain.clearLandings[i]
                    || walkable[i]!=fixed.cells[i].elevation) throw std::runtime_error("occupied service fixture");
            }
            if (snapshots) SaveMapState(extra/"path-stamps.state",ground,fixed.cells);
            PlaceFixedTerrain(fixed,mapCells);
        }
        record(stage,additions.empty() ? "skipped" : "done");

        stage="pave-supplement";
        if (arms) {
            for (const auto& [p,frame] : additions) terrain.clearLandings[ground.Index(p)]=true;
            path->RecordPaving(PavePaths(ground,rules,terrain,*path,mapCells,settings.seed,extra,first,stage,settings.wave));
        }
        if (snapshots) SaveMapState(extra/"roads.state",ground,mapCells);
        record(stage,arms ? "done" : "skipped");
    }
    std::vector<RepairHut> huts;
    ServiceSpace space;
    for (auto p : goals) {
        const auto at=ground.Index(p);
        if (walkable[at]!=MapDomain::Outside) space.floorGoals.insert(int(at));
    }
    if (!pathBridges.spans.empty()) {
        stage="place-bridge-huts";
        space.reserved=terrain.clearLandings;
        space.homeCores=drawing.plots;
        for (std::size_t i=0; i<space.reserved.size(); ++i)
            if (terrain.keyFrames[i]) space.reserved[i]=true;
        std::vector<BridgeSpan> spans;
        for (const auto& bridge : pathBridges.spans) {
            spans.push_back(bridge.span);
            for (int row : {0,bridge.span.Length()}) if (!bridge.span.Open(row)) for (int lane=-1; lane<=1; ++lane)
                space.reserved[ground.Index(bridge.span.At(row ? row+1 : -1,lane))]=true;
        }
        BridgeService service(ground,rules,mapCells,spans,space,
            snapshots ? settings.stages/"repair-sites.tsv" : fs::path{});
        huts=service.AllocateRepairHuts(pathBridges,walkable,paving.ramps,settings.stages,settings.seed,paving.transfers);
        std::vector<bool> repairable(spans.size());
        for (const auto& end : service.Ends())
            for (const auto& hut : huts) if (hut.center==end.Center() && hut.level==end.bank.z)
                repairable[end.spanIndex]=true;
        for (std::size_t i=0;i<spans.size();++i) if (spans[i].Repairable() && !repairable[i])
            throw std::runtime_error("no accessible repair hut for internal bridge at ("+
                std::to_string(spans[i].first.x)+","+std::to_string(spans[i].first.y)+")");
        for (const auto& hut : huts) walkable[ground.Index(hut.at)]=MapDomain::Outside;
        record(stage);
    }
    PlayableMap world(ground,rules,terrain,paving,pathBridges,water,space,huts,mapCells,walkable,settings.seed,settings.stages);
    world.layout=layout;
    if (snapshots && !drawing.composition.divides.empty())
        CheckDividerBypasses(world.Walking({}),drawing.composition,settings.stages,"divider-paved.tsv");
    stage="plan-starts";
    auto vacant=world.ChooseStarts(settings.play,settings.connectivity);
    record(stage,settings.play.players ? "done" : "skipped");
    stage="plan-economy";
    world.AllocateEconomy(settings.play,std::move(vacant));
    if (snapshots) SaveMapState(settings.stages/"economy.state",ground,mapCells);
    record(stage,settings.play.ore || settings.play.technology ||
        (layout && (!layout->ore.empty() || !layout->tech.empty())) ? "done" : "skipped");
    stage="decorate-landforms";
    if (generateGuides && settings.density) {
        DecorateLandforms(world,settings.wave);
        if (snapshots) SaveMapState(settings.stages/"landforms.state",ground,mapCells);
        record(stage);
    } else record(stage,"skipped");
    std::vector<int> terraceFloor;
    if (drawing.composition.descentLevels>1) {
        terraceFloor.reserve(mapCells.size());
        for (const auto& c:mapCells) terraceFloor.push_back(c.slope ? MapDomain::Outside : int(c.elevation));
    }
    if (settings.hills) {
        stage="grade-surface";
        if (snapshots && !drawing.composition.divides.empty())
            CheckDividerBypasses(world.Walking({}),drawing.composition,settings.stages,"divider-before-hills.tsv");
        if (snapshots) SaveMapState(settings.stages/"before-hills.state",ground,mapCells);
        if (!paving.transfers.empty() || !terraceFloor.empty()) {
            world.preGradeFloor.reserve(mapCells.size());
            for (const auto& c : mapCells)
                world.preGradeFloor.push_back(c.slope ? MapDomain::Outside : int(c.elevation));
        }
        relief.CommitRelief(ground,rules,terrain,paving,path ? &*path : nullptr,pathBridges,
            space,huts,world.owner,mapCells,walkable,settings.stages);
        if (snapshots) SaveMapState(settings.stages/"hills.state",ground,mapCells);
        record(stage);
    }
    stage="decoration";
    relief.ProtectEdits(ground,world.gradedFrames);
    const auto decoration=world.PlaceDetails();
    if (snapshots) SaveMapState(settings.stages/"decoration.state",ground,mapCells);
    record(stage,decoration ? "done" : "skipped");
    stage="surface-cover";
    world.DressSurface(settings.play);
    if (snapshots) SaveMapState(settings.stages/"cover.state",ground,mapCells);
    record(stage,settings.play.surface ? "done" : "skipped");
    stage="vegetation-rocks";
    world.ScatterNature(settings.play,relief.Slopes());
    if (snapshots) SaveMapState(settings.stages/"nature.state",ground,mapCells);
    record(stage);
    stage="check-ramp-landings";
    CheckRampLandings(ground,mapCells,paving.ramps,rules);
    record(stage,hasRamps ? "done" : "skipped");

    stage="check-water-bridges";
    CheckWaterBridgeRoutes(ground,walkable,paving.ramps,paving.bridges,relief.Slopes());
    record(stage,paving.bridges.empty() ? "skipped" : "done");
    if (!pathBridges.spans.empty()) {
        stage="check-ground-bridges";
        CheckGroundBridges(ground,rules,mapCells,*path,pathBridges,paving.ramps,walkable,
            snapshots ? settings.stages/"ground-travel.tsv" : fs::path{},!settings.geometryOnly,relief.Slopes());
        record(stage);
    }
    stage="bridge-condition";
    world.ApplyBridgeWear(huts,relief.Slopes(),path ? &*path : nullptr);
    if (snapshots) SaveMapState(settings.stages/"bridge-condition.state",ground,mapCells);
    record(stage,pathBridges.spans.empty() ? "skipped" : "done");
    stage="lighting";
    const auto timeOfDay=world.SetLighting(settings.play);
    record(stage);
    stage="finish-surface";
    world.FinishSurface();
    if (snapshots) SaveMapState(settings.stages/"finished.state",ground,mapCells);
    record(stage);
    stage="export-yrm";
    const auto candidate=YrmCandidate(settings.out);
    const ExportSettings metadata{settings.seed,LayoutName(settings.land),timeOfDay,settings.water,settings.density,
        settings.connectivity,settings.slopes,settings.traffic.Trails(),settings.traffic.Highways(),
        settings.orePercent,settings.userSeed,settings.ini};
    SaveYrm(candidate,ground,mapCells,metadata,huts,world.Objects(),rules,settings.play);
    record(stage);
    stage="readback-yrm";
    std::vector<Point> buildings;
    MapObjects scenario;
    const auto decoded=VerifyYrm(candidate,ground,mapCells,buildings,rules,scenario);
    if (scenario.naval!=world.Objects().naval || scenario.lighting!=world.Objects().lighting ||
        scenario.houses!=world.Objects().houses)
        throw std::runtime_error("YRM game mode, lighting or multiplayer houses changed");
    world.CheckBacks(decoded);
    world.CheckStarts(scenario,decoded,relief.Slopes());
    world.AuditEconomy(scenario,decoded,relief.Slopes());
    world.VerifyDetails(decoded);
    if (settings.hills) relief.VerifyRelief(ground,rules,decoded);
    if (path) VerifyPath(ground,rules,decoded,*path,settings.stages,paving.ramps,relief.Slopes());
    if (!buildings.empty() || !huts.empty() || !pathBridges.spans.empty()) {
        std::vector<BridgeDamage> observed;
        const auto spans=ReadBridgeSpans(ground,rules,decoded,&observed);
        world.VerifyWear(observed,relief.Slopes());
        BridgeService actual(ground,rules,decoded,spans,space);
        actual.VerifyRepairHuts(buildings,huts,settings.stages);
    }
    pathBridges.CheckChannels(ground,rules,decoded);
    record(stage);
    stage="report-connectivity";
    const auto accessGraph=world.Walking(relief.Slopes());
    CheckDividerBypasses(accessGraph,drawing.composition,settings.stages);
    if (!terraceFloor.empty())
        CheckTerraceCircuits(accessGraph,terraceFloor,drawing.composition.descentLevels,settings.stages);
    const auto access=ReportConnectivity(accessGraph,plan.accessTargets,settings.stages,relief.Slopes());
    if (const auto& failed=access.firstFailure)
        throw std::runtime_error("required cliff "+std::to_string(failed->contour)+" disconnected between ("+
            std::to_string(failed->upper.x)+","+std::to_string(failed->upper.y)+") and ("+
            std::to_string(failed->lower.x)+","+std::to_string(failed->lower.y)+")");
    record(stage);
    stage="publish-yrm";
    if (updatePreview) updatePreview(scenario);
    fs::rename(candidate,settings.out);
    fs::remove(candidate.parent_path());
    record(stage);
    const auto ms=std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now()-started);
    const bool guiProtocol=settings.progress || !settings.label.empty();
    if (layout && !layout->starts.empty() && !world.Objects().starts.empty()) {
        const auto& starts=world.Objects().starts;
        for (std::size_t i=0;i<starts.size();++i) {
            const auto actual=starts[i].ground.size();
            if (actual<std::size_t(settings.play.area))
                std::cout<<"ADVISORY layout-start-area="<<actual<<" requested="<<settings.play.area<<" player="<<i+1<<'\n';
        }
    }
    for (const auto& receipt:world.mineralReceipts)
        std::cout<<"MINERAL "<<receipt<<'\n';
    if (layout && layout->oreFill && world.excessMineralValue)
        std::cout<<"ADVISORY layout-mineral-excess="<<world.excessMineralValue<<'\n';
    if (layout && layout->techFill && settings.play.technology && world.excessFacilities)
        std::cout<<"ADVISORY layout-tech-excess="<<world.excessFacilities<<'\n';
    if (guiProtocol) std::cout << "OUT " << Utf8(fs::absolute(settings.out)) << '\n';
    progress(100);
    if (guiProtocol) std::cout<<"RESULT ok terrain="<<LayoutName(settings.land)<<" time="<<timeOfDay<<' ';
    else std::cout<<"ok ";
    if (ground.symmetry.Enabled())
        std::cout<<"symmetry="<<ground.symmetry.Name()<<" order="<<ground.symmetry.order<<' ';
    std::cout
              << "seed=" << settings.seed << " width=" << ground.Width() << " height=" << ground.Height()
              << " contours=" << paving.contours.size() << " cliff-pieces=" << paving.placements.size()
              << " ramps=" << plan.ramps.size() << " waters=" << water.regions.size() << " major-components=" << access.majorComponents
              << " access-targets=" << plan.accessTargets.size() << " disconnected=" << access.disconnected
              << " blocked-endpoints=" << access.unavailable << " ms=" << ms.count() << '\n';
}

int wmain(int argc,wchar_t** argv)
{
    if (argc==1 || (argc==2 && std::wstring_view(argv[1])==L"--help")) {
        Help();
        return 0;
    }
    const char* stage="parameters";
    GenerationOptions settings;
    try {
        ReadOptions(argc,argv,settings);
        if (settings.play.players) settings.play.area=std::max(settings.play.area,MapGenControls::MinimumStartingArea);
        const bool conversion=settings.regionsOnly && !settings.design.empty() && !settings.exportDesign.empty();
        if (settings.out.empty() && (!conversion || !settings.label.empty()))
            throw std::runtime_error("--out is required");
        if (!settings.label.empty()) {
            if (settings.label==L"." || settings.label==L".." ||
                settings.label.find_first_of(L"<>:\"/\\|?*")!=std::wstring::npos)
                throw std::runtime_error("--label must be a filename stem");
            settings.out/=settings.label+L".yrm";
        }
        auto preview=settings.regionsOnly ? fs::path{} : settings.out;
        if (!preview.empty()) preview.replace_extension(settings.guidesOnly ? L".guides.svg" : L".plan.svg");
        const auto collides=[](const fs::path& a,const fs::path& b) {
            if (a.empty() || b.empty()) return false;
            return (IsFile(a) && IsFile(b) && fs::equivalent(a,b)) ||
                !_wcsicmp(fs::absolute(a).lexically_normal().c_str(),fs::absolute(b).lexically_normal().c_str());
        };
        if (collides(settings.design,settings.out) || collides(settings.design,preview) ||
            collides(settings.design,settings.exportDesign) || collides(settings.exportDesign,settings.out) ||
            collides(settings.exportDesign,preview))
            throw std::runtime_error("choose distinct design, export, preview and map filenames");
        if (settings.randomSize && settings.play.players) {
            std::tie(settings.width,settings.height)=NewGenerator::SizeForStarts(
                settings.land!=NewGenerator::WaterLayout::Inland,settings.play.players,settings.play.area,
                settings.water,settings.seed);
        } else if (settings.randomSize) {
            std::mt19937 sizeRng(settings.seed^0x73697a65u);
            settings.width=80+static_cast<int>(sizeRng()%121);
            settings.height=80+static_cast<int>(sizeRng()%121);
        }

        NewGenerator::TerrainGeneration::Generate(settings,argv[0],stage);
        return 0;
    } catch (const std::exception& error) {
        auto& output=(settings.progress || !settings.label.empty()) ? std::cout : std::cerr;
        if (&output==&std::cout) output << "RESULT ";
        output << "failed stage=" << stage << " reason=" << error.what() << '\n';
        return 1;
    }
}
