#include "MapFile.h"
#include "JunctionPlan.h"
#include "ContourSolver.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>

namespace fs = std::filesystem;

struct NewGenerator::GenerationOptions {
    int width=200, height=200, density=100, water=0, wave=50, connectivity=0, slopes=50;
    std::uint32_t seed=1;
    bool progress=false, randomSize=false;
    fs::path ini, tiles, out, stages, heights, rampMoves, straightRamps, editor, game;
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
    // The GUI forwards all settings. Preview options are applied by its
    // renderer after export, and other terrain stages are still independent.
    constexpr std::array<std::wstring_view,3> ignoredFlags{
        L"--emphasize-ore",L"--mark-players",L"--frame-mode"
    };
    constexpr std::array<std::wstring_view,14> ignoredValues{
        L"--land",L"--theater",L"--time",L"--veg",L"--ore",
        L"--roads",L"--highways",L"--surface-density",L"--wetness",L"--tech",
        L"--players",L"--start-area",L"--render-preview",L"--render-size"
    };
    for (int i=1; i<argc; ++i) {
        const std::wstring_view option=argv[i];
        if (option==L"--progress") {
            settings.progress=true;
            continue;
        }
        if (option==L"--random-size") {
            settings.randomSize=true;
            continue;
        }
        if (std::ranges::find(ignoredFlags,option)!=ignoredFlags.end()) continue;
        if (++i==argc) throw std::runtime_error("missing option value");
        const std::wstring value=argv[i];
        if (option==L"--ini") settings.ini=value;
        else if (option==L"--tiles") settings.tiles=value;
        else if (option==L"--out") settings.out=value;
        else if (option==L"--label") settings.label=value;
        else if (option==L"--stages") settings.stages=value;
        else if (option==L"--heightfield") settings.heights=value;
        else if (option==L"--ramp-moves") settings.rampMoves=value;
        else if (option==L"--straight-ramps") settings.straightRamps=value;
        else if (option==L"--fa2-root") settings.editor=value;
        else if (option==L"--game-root") settings.game=value;
        else if (option==L"--width") settings.width=Bounded(value,499,"width must be below 500");
        else if (option==L"--height") settings.height=Bounded(value,499,"height must be below 500");
        else if (option==L"--cliffs") settings.density=Bounded(value,100,"cliffs must be in the range 0 to 100");
        else if (option==L"--water") settings.water=Bounded(value,100,"water must be in the range 0 to 100");
        else if (option==L"--terrain-wave") settings.wave=Bounded(value,100,"terrain wave must be in the range 0 to 100");
        else if (option==L"--connectivity") settings.connectivity=Bounded(value,100,"connectivity must be in the range 0 to 100");
        else if (option==L"--slopes") settings.slopes=Bounded(value,100,"slopes must be in the range 0 to 100");
        else if (option==L"--seed" || option==L"--user-seed") settings.seed=Number(value);
        else if (std::ranges::find(ignoredValues,option)==ignoredValues.end())
            throw std::runtime_error("unknown option");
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
              << "  [--water 0 --connectivity 0 --slopes 50]\n"
              << "  [--stages <directory>] [--heightfield <width height, then x y level records>]\n"
              << "  [--ramp-moves <file with original inlet-x inlet-y dx dy records>]\n"
              << "  [--straight-ramps <file with contour first last outward inlet-x inlet-y lanes [parallel] records>]\n"
              << "  GUI mode: --out <directory> --label <stem> --user-seed <seed> --progress\n"
              << "  Current terrain: temperate cliffs, inland rivers and lakes. Other GUI generation options are accepted as input.\n";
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
    FindAssets(settings,executable);
    if (settings.progress || !settings.label.empty()) std::cout << "PARAM land=inland theater=temperate\n";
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
    const bool generateGuides=settings.heights.empty();
    auto ground=generateGuides ? HeightField(settings.width,settings.height)
        : ReadHeightField(settings.heights);
    std::vector<MapCell> mapCells;
    const auto requireUnfilled=[&] {
        if (ground.HasFilledLevels() || !mapCells.empty())
            throw std::logic_error("structure planning requires an unfilled map");
    };
    const auto recordUnfilled=[&](const char* filename) {
        requireUnfilled();
        if (snapshots) SaveMapState(settings.stages/filename,ground,mapCells);
    };
    stage="water-plan";
    auto water=PlanWaterGuides(ground,settings.water,settings.density,settings.seed);
    if (snapshots && !water.regions.empty()) {
        SaveWaterPlan(settings.stages,water);
        SaveContours(settings.stages/"original-shores.txt",water.shores);
    }
    record(stage,water.regions.empty() ? "skipped" : "done");

    stage="read-native-rules";
    const auto rules=CliffRules::Load(settings.ini,settings.tiles,settings.connectivity>0 || !settings.straightRamps.empty(),
        !water.regions.empty(),generateGuides && settings.density>0);
    recordTime(stage);
    auto originalBanks=water.shores;
    stage="plan-waterfalls";
    auto terraces=generateGuides ? PlanWaterfalls(ground,water,rules,settings.density,settings.seed)
        : std::vector<RegionGuide>{};
    record(stage,water.junctions.empty() ? "skipped" : "done");
    stage="plan-guides";
    auto regions=generateGuides ? PlanDryGuides(ground,settings.density,settings.seed,water.reserve,water.area,std::move(terraces),PlanContacts(ground,water,rules))
        : std::vector<RegionGuide>{};
    if (generateGuides) PlanLakeIslands(ground,water,rules,regions,originalBanks,settings.density,settings.seed);
    if (snapshots && !water.islandSurvey.empty()) {
        SaveWaterPlan(settings.stages,water);
        SaveContours(settings.stages/"original-shores.txt",originalBanks);
    }
    if (snapshots && !regions.empty()) SaveReliefPlan(settings.stages/"relief-regions.tsv",ground,regions);
    const auto imported=generateGuides ? std::vector<Contour>{} : TraceContours(ground);
    record(stage);

    stage="finalize-guides";
    auto originalRelief=generateGuides ? DescribeRegionLevels(regions,ground) : imported;
    const auto sourceGuides=water.junctions.empty() && water.sharedEdges.empty() ? std::move(originalRelief) : ReliefArcs(originalRelief,water);
    if (!water.junctions.empty()) {
        BindJunctions(ground,water.junctions,sourceGuides,water.shores);
        CaptureJunctionSources(water.junctions,sourceGuides,water.shores,originalRelief,originalBanks);
        if (snapshots) {
            SaveContours(settings.stages/"original-relief.txt",originalRelief);
            SaveWaterPlan(settings.stages,water);
            SaveJunctions(settings.stages,water.junctions);
        }
    }
    auto contours=sourceGuides;
    RampPlan plan;
    if (!settings.straightRamps.empty()) {
        requireUnfilled();
        plan=ReadStraightRamps(settings.straightRamps,ground,sourceGuides,rules);
        BindRampPorts(sourceGuides,contours,plan.ramps);
        AttachExplicitRamps(ground,contours,plan,water.structureReserve);
    }
    const auto attachedGuides=plan.ramps.empty() ? std::vector<Contour>{} : contours;
    auto protectedCells=water.reserve;
    protectedCells.resize(static_cast<std::size_t>(ground.Extent())*ground.Extent());
    for (std::size_t i=0; i<plan.keepElevation.size(); ++i)
        protectedCells[i]=protectedCells[i] || plan.keepElevation[i];
    if (generateGuides) {
        // Shape lower shelves first so the next tier can follow a close reach.
        const auto highest=std::ranges::max_element(contours,{},&Contour::low);
        if (highest!=contours.end()) for (int low=4; low<=highest->low; low+=4)
            for (auto& contour : contours) if (contour.low==low)
                ContourEditor(ground,contour,protectedCells).ShapeParallelLedge(settings.seed);
    }
    std::vector<std::vector<CurveCut>> reservedCuts(contours.size());
    for (const auto& ramp : plan.ramps) reservedCuts[ramp.contour].push_back({ramp.first,ramp.last});
    std::optional<std::pair<std::size_t,GuideMacroFault>> reliefFault;
    // The upper tier can retreat into its own plateau. Finalize it before
    // measuring the room left on a lower ledge beside a protected bank.
    std::vector<std::size_t> order;
    for (std::size_t id=0; id<contours.size(); ++id) order.push_back(id);
    if (generateGuides) std::stable_sort(order.begin(),order.end(),[&](auto a,auto b) {
        return contours[a].low>contours[b].low;
    });
    for (auto id : order) {
        const auto fault=FinalizeReliefGuide(ground,contours[id],protectedCells,reservedCuts[id],settings.seed);
        if (fault && !reliefFault) reliefFault.emplace(id,*fault);
    }
    if (snapshots) {
        SaveContours(settings.stages/"raw-guides.txt",sourceGuides);
        SaveContours(settings.stages/"guides.txt",contours);
    }
    const auto failGuide=[](std::string_view kind,std::size_t id,GuideMacroFault fault) {
        throw std::runtime_error(std::string(kind)+" guide "+std::to_string(id)+" has a near-"
            +(fault.circular ? "arc" : "straight")+" reach of "+std::to_string(fault.length)
            +" cells at ("+std::to_string(fault.at.x)+","+std::to_string(fault.at.y)+")");
    };
    if (reliefFault) failGuide("relief",reliefFault->first,reliefFault->second);
    for (std::size_t id=0; id<water.shores.size(); ++id) {
        const auto& shore=water.shores[id];
        const auto reaches=MeasureMacroReaches(shore);
        if (!reaches.empty()) {
            const auto& reach=reaches.front();
            failGuide("water",id,{shore.Edges()[reach.first].Start(),reach.length,reach.circular});
        }
    }
    BindRampPorts(attachedGuides,contours,plan.ramps);
    record(stage);

    stage="region-levels";
    auto wet=DescribeWaterOwners(ground,water);
    if (snapshots) {
        SaveLevelView(settings.stages/"ramp-layout.state",ground);
        SaveContours(settings.stages/"ramp-layout-contours.txt",contours);
        if (!wet.empty()) SaveWaterSurface(settings.stages/"planned-water.tsv",ground,wet);
    }
    record(stage);

    record("road-plan","unimplemented");
    stage="plan-ramps";
    requireUnfilled();
    if (settings.straightRamps.empty())
        plan=PlanRamps(ground,contours,rules,settings.connectivity,settings.slopes,settings.seed,water.structureReserve,wet);
    if (snapshots && !plan.ramps.empty())
        SaveRamps(settings.stages/"planned-ramps.txt",{plan.ramps.begin(),plan.ramps.end()});
    if (!settings.rampMoves.empty()) ReadRampMoves(settings.rampMoves,ground.Extent(),contours,plan.ramps);
    FinalizeRampPlan(ground,contours,rules,plan,water.structureReserve,settings.wave,settings.seed);
    recordUnfilled("plan-ramps-unfilled.state");
    const bool hasRamps=!plan.ramps.empty();
    record(stage,hasRamps ? "done" : "skipped");

    stage="plan-water-bridges";
    requireUnfilled();
    std::ofstream bridgeSurvey;
    if (snapshots && !wet.empty() && settings.connectivity && !rules.WaterBridges().empty()) {
        bridgeSurvey.exceptions(std::ios::failbit|std::ios::badbit);
        bridgeSurvey.open(settings.stages/"water-bridge-sites.tsv");
    }
    auto bridges=PlanWaterBridges(ground,water,wet,rules,plan,settings.connectivity,settings.seed,
        bridgeSurvey.is_open() ? &bridgeSurvey : nullptr);
    if (bridgeSurvey.is_open()) bridgeSurvey.close();
    recordUnfilled("plan-water-bridges-unfilled.state");
    record(stage,bridges.empty() ? "skipped" : "done");
    record("plan-ground-bridges","unimplemented");
    record("plan-elevated-bridges","unimplemented");

    stage="confirm-structure";
    ConfirmRampBindings(ground,contours,plan.ramps,water.structureReserve);
    BindJunctions(ground,water.junctions,contours,water.shores);
    if (snapshots) {
        SaveLevelView(settings.stages/"height.state",ground);
        SaveContours(settings.stages/"confirmed-contours.txt",contours);
        SaveRamps(settings.stages/"confirmed-ramps.txt",{plan.ramps.begin(),plan.ramps.end()});
        if (!water.junctions.empty()) SaveJunctions(settings.stages,water.junctions);
        if (!bridges.empty() || !water.junctions.empty()) {
            SaveContours(settings.stages/"confirmed-shore-guides.txt",water.shores);
            SaveWaterSurface(settings.stages/"confirmed-water.tsv",ground,wet);
            if (!bridges.empty()) SaveWaterBridges(settings.stages/"confirmed-water-bridges.tsv",bridges);
        }
        if (!plan.clearance.empty()) {
            std::ofstream clearance(settings.stages/"ramp-clearance.tsv");
            clearance.exceptions(std::ios::failbit|std::ios::badbit);
            clearance << "x\ty\tlevel\n";
            for (const auto& cell : plan.clearance) clearance << cell.at.x << '\t' << cell.at.y << '\t' << cell.level << '\n';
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

    stage="stage-key-terrain";
    const auto terrain=StageKeyTerrain(ground,plan.ramps,bridges,water.junctions);
    if (snapshots) {
        if (!water.junctions.empty()) SaveMapState(settings.stages/"junction-stamps.state",ground,terrain.cells);
        if (hasRamps) SaveMapState(settings.stages/"ramp-stamps.state",ground,terrain.cells);
        if (!bridges.empty()) SaveMapState(settings.stages/"water-bridge-stamps.state",ground,terrain.cells);
    }
    record(stage,hasRamps || !bridges.empty() || !water.junctions.empty() ? "done" : "skipped");

    stage="solve-contours";
    progress(40);
    auto native=SolveContours(ground,contours,rules,plan,bridges,terrain,water,wet,settings.wave,settings.seed,settings.stages);
    record(stage);

    stage="fill-structure-surface";
    std::vector<int> waterLevels;
    for (const auto& body : water.regions) waterLevels.push_back(body.level);
    auto paving=CloseAndFillTerrain(ground,ground.BaseLevel(),waterLevels,rules,terrain,
        std::move(native),settings.seed,settings.stages);
    record(stage);

    stage="commit-structure";
    progress(75);
    mapCells=std::move(paving.cells);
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
        SavePavingOwners(settings.stages/"paving-owners.tsv",ground,rules,paving,water.junctions);
        std::ofstream wave(settings.stages/"paving-wave.tsv");
        wave.exceptions(std::ios::failbit|std::ios::badbit);
        wave << "contour\tstrength\tbent-sections\tcomplex-sections\tmin-multiplier\tmax-multiplier\n";
        for (std::size_t id=0; id<paving.wave.size(); ++id) {
            const auto& style=paving.wave[id];
            wave << id << '\t' << style.strength << '\t' << style.bentSections << '\t' << style.complexSections
                << '\t' << style.minimumMultiplier << '\t' << style.maximumMultiplier << '\n';
        }
        std::ofstream profile(settings.stages/"paving-style.tsv");
        profile.exceptions(std::ios::failbit|std::ios::badbit);
        profile << "contour\twindows\tstraight\tcircular\n";
        for (std::size_t id=0; id<paving.contours.size(); ++id) {
            const auto [windows,line,circle]=MeasureCurveSimplicity(paving.contours[id]);
            profile << id << '\t' << windows << '\t' << line << '\t' << circle << '\n';
        }
        if (!paving.wet.empty()) {
            SaveBeachWidths(settings.stages/"beach-widths.tsv",paving.beach);
        }
    }
    record(stage);

    record("decoration","unimplemented");
    stage="check-ramp-landings";
    CheckRampLandings(ground,mapCells,paving.ramps,rules.BeachTile());
    record(stage,hasRamps ? "done" : "skipped");

    // Use the committed native frames, including bridge decks and the
    // walkable side of ordinary boundary tiles. Never read planning levels.
    std::vector<int> walkable(mapCells.size(),MapDomain::Outside);
    for (std::size_t i=0; i<mapCells.size(); ++i) {
        const auto& cell=mapCells[i];
        if (((!cell.tile || cell.tile==rules.BeachTile()) && !cell.slope)
            || (terrain.supportsShoreApron[i] && terrain.walkableFrames[i]))
            walkable[i]=cell.elevation;
    }
    for (const auto& piece : paving.placements) for (const auto& frame : rules.Shape(piece.shape).frames) {
        const auto at=piece.origin+frame.offset;
        if (IsWalkableBoundaryFrame(frame) && ground.Contains(at))
            walkable[ground.Index(at)]=mapCells[ground.Index(at)].elevation;
    }
    stage="check-water-bridges";
    CheckWaterBridgeRoutes(ground,walkable,paving.ramps,paving.bridges);
    record(stage,paving.bridges.empty() ? "skipped" : "done");
    stage="export-yrm";
    const auto candidate=YrmCandidate(settings.out);
    SaveYrm(candidate,ground,mapCells,settings.seed);
    record(stage);
    stage="readback-yrm";
    VerifyYrm(candidate,ground,mapCells);
    record(stage);
    stage="report-connectivity";
    const auto access=ReportConnectivity(ground,walkable,paving.ramps,plan.accessTargets,settings.stages);
    record(stage);
    stage="publish-yrm";
    fs::rename(candidate,settings.out);
    fs::remove(candidate.parent_path());
    record(stage);
    const auto ms=std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now()-started);
    const bool guiProtocol=settings.progress || !settings.label.empty();
    if (guiProtocol) std::cout << "OUT " << Utf8(fs::absolute(settings.out)) << '\n';
    progress(100);
    std::cout << (guiProtocol ? "RESULT ok terrain=inland " : "ok ")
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
        if (settings.out.empty()) throw std::runtime_error("--out is required");
        if (!settings.label.empty()) {
            if (settings.label==L"." || settings.label==L".." ||
                settings.label.find_first_of(L"<>:\"/\\|?*")!=std::wstring::npos)
                throw std::runtime_error("--label must be a filename stem");
            settings.out/=settings.label+L".yrm";
        }
        if (settings.randomSize) {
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
