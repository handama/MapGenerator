"""Check phase ownership and compiler-enforced access in the curve solver."""

import argparse
from functools import lru_cache
import os
import re
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path


CPP_TEXT = re.compile(r'//[^\n]*|/\*.*?\*/|"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'', re.S)
PORT_INDEX = re.compile(r'(?:\.|->)\s*(?:Entering|Leaving)\s*\(')
NATIVE_CHAIN = re.compile(r'\bNativeBoundaryChain\s*\(')
TYPE_BRANCH = re.compile(r'\bBoundaryFamily\s*::|\bWetShoreFrame\s*\(')
EARLY_SURFACE = re.compile(r'\b(?:ApplyRegionLevels|ApplyWaterRegions|TraceEditedContours)\s*\(')
SURFACE_INPUT = re.compile(r'\b(?:ReadBoundaryCell|WriteBoundaryCell|SurfaceLayer|AdjacentSide|CurveRegionValues|ProjectBoundaryLayers)\b'
                           r'|(?:\.|->)\s*(?:Level\s*\(|EditRegionLevel\s*\(|wet\b)')
PAVING_CALLERS = {
    'PlanIslandSea': ('IslandPlan.cpp', ('Main.cpp', 'Generate')),
    'PlanWaterfalls': ('JunctionPlan.cpp', ('Main.cpp', 'Generate')),
    'PlanContacts': ('JunctionPlan.cpp', ('Main.cpp', 'Generate')),
    'PlanLakeIslands': ('JunctionPlan.cpp', ('Main.cpp', 'Generate')),
    'BindAccess': ('BridgeAccess.cpp', ('PathClearance.cpp', 'SurveyAccess')),
    'SurveyAccess': ('PathClearance.cpp', ('PathClearance.cpp', 'PlanAccess')),
    'PlanSupplement': ('PathClearance.cpp', ('Main.cpp', 'Generate')),
    'PlanHighways': ('RoadLayout.cpp', ('Main.cpp', 'Generate')),
    'ReserveBankSeats': ('TrailLayout.cpp', ('Main.cpp', 'Generate')),
    'PlanWoodBridges': ('TrailLayout.cpp', ('Main.cpp', 'Generate')),
    'ServeIslandLinks': ('BridgeAccess.cpp', ('Main.cpp', 'Generate')),
    'PlanTrails': ('TrailLayout.cpp', ('Main.cpp', 'Generate')),
    'DeclareRelief': ('TerrainRules/OrdinarySurface.cpp', ('Main.cpp', 'Generate')),
    'CommitRelief': ('TerrainRules/OrdinarySurface.cpp', ('Main.cpp', 'Generate')),
    'CheckStarts': ('StartingAreas.cpp', ('Main.cpp', 'Generate')),
    'AuditEconomy': ('Economy.cpp', ('Main.cpp', 'Generate')),
    'VerifyDetails': ('Gameplay.cpp', ('Main.cpp', 'Generate')),
    'VerifyWear': ('TerrainRules/BridgeWear.cpp', ('Main.cpp', 'Generate')),
    'VerifyRelief': ('TerrainRules/OrdinarySurface.cpp', ('Main.cpp', 'Generate')),
    'BindSeaGaps': ('IslandPlan.cpp', ('Main.cpp', 'Generate')),
    'FinishSurface': ('Environment.cpp', ('Main.cpp', 'Generate')),
    'PlanIslandLinks': ('IslandPlan.cpp', ('Main.cpp', 'Generate')),
    'PlanWaterBridges': ('WaterBridgePlan.cpp', ('Main.cpp', 'Generate')),
    'PlanJunctionSites': ('PathEdit.cpp', ('Main.cpp', 'Generate')),
    'PlanWaterExits': ('PathSupport.cpp', ('Main.cpp', 'Generate')),
    'PlanIntervals': ('PathIntervals.cpp', ('Main.cpp', 'Generate')),
    'CheckRoadSpace': ('PathStations.cpp', ('Main.cpp', 'Generate')),
    'DeclareSites': ('PathEdit.cpp', ('Main.cpp', 'Generate')),
    'FinishContacts': ('PathClearance.cpp', ('Main.cpp', 'Generate')),
    'PlanBridgeIslands': ('PathEdit.cpp', ('Main.cpp', 'Generate')),
    'PlanSupports': ('PathSupport.cpp', ('Main.cpp', 'Generate')),
    'PlanElevated': ('PathClearance.cpp', ('Main.cpp', 'Generate')),
    'ProjectJunctions': ('PathEdit.cpp', ('Main.cpp', 'Generate')),
    'ClearJunctions': ('PathClearance.cpp', ('Main.cpp', 'Generate')),
    'PlanAccess': ('PathClearance.cpp', ('Main.cpp', 'Generate')),
    'PlanLinks': ('PathCurve.cpp', ('Main.cpp', 'Generate')),
    'AttachBranches': ('PathEdit.cpp', ('Main.cpp', 'Generate')),
    'PreparePathClearance': ('PathClearance.cpp', ('Main.cpp', 'Generate')),
    'Plan': ('PathCurve.cpp', ('Main.cpp', 'Generate')),
    'Confirm': ('PathEdit.cpp', ('Main.cpp', 'Generate')),
    'ConfirmSpans': ('GroundBridge.cpp', ('Main.cpp', 'Generate')),
    'StageGroundBridges': ('GroundBridge.cpp', ('Main.cpp', 'Generate')),
    'AllocateRepairHuts': ('BridgeService.cpp', ('Main.cpp', 'Generate')),
    'ChooseStarts': ('StartingAreas.cpp', ('Main.cpp', 'Generate')),
    'AllocateEconomy': ('Economy.cpp', ('Main.cpp', 'Generate')),
    'DecorateLandforms': ('Gameplay.cpp', ('Main.cpp', 'Generate')),
    'PlaceDetails': ('Gameplay.cpp', ('Main.cpp', 'Generate')),
    'ApplyBridgeWear': ('TerrainRules/BridgeWear.cpp', ('Main.cpp', 'Generate')),
    'SetLighting': ('Environment.cpp', ('Main.cpp', 'Generate')),
    'SaveYrm': ('MapFile.cpp', ('Main.cpp', 'Generate')),
    'VerifyYrm': ('MapFile.cpp', ('Main.cpp', 'Generate')),
    'VerifyRepairHuts': ('BridgeService.cpp', ('Main.cpp', 'Generate')),
    'DressSurface': ('Environment.cpp', ('Main.cpp', 'Generate')),
    'ScatterNature': ('Environment.cpp', ('Main.cpp', 'Generate')),
    'CheckGroundBridges': ('GroundBridge.cpp', ('Main.cpp', 'Generate')),
    'PavePaths': ('ContourSolver.cpp', ('Main.cpp', 'Generate')),
    'VerifyPath': ('PathReadback.cpp', ('Main.cpp', 'Generate')),
    'PlanRamps': ('RampPlan.cpp', ('Main.cpp', 'Generate')),
    'FinalizeRampPlan': ('RampPlan.cpp', ('Main.cpp', 'Generate')),
    'StageKeyTerrain': ('ContourSolver.cpp', ('Main.cpp', 'Generate')),
    'SolveContours': ('ContourSolver.cpp', ('Main.cpp', 'Generate')),
    'CloseAndFillTerrain': ('ContourSolver.cpp', ('Main.cpp', 'Generate')),
    'ReportConnectivity': ('TerrainRules/WalkConnectivity.cpp', ('Main.cpp', 'Generate')),
    'ReserveNativeContacts': ('ContourSolver.cpp', ('ContourSolver.cpp', 'SolveContours')),
    'DraftPavingBoundaries': ('ContourSolver.cpp', ('ContourSolver.cpp', 'SolveContours')),
    'SolveNativeBoundaries': ('ContourSolver.cpp', ('ContourSolver.cpp', 'SolveContours')),
    'RecordNativeMates': ('ContourSolver.cpp', ('Main.cpp', 'Generate')),
    'CommitJoins': ('CurveConnections.cpp', ('ContourSolver.cpp', 'RecordNativeMates')),
    'FitBoundaryWindows': ('TerrainRules/BoundaryWindows.cpp', ('ContourSolver.cpp', 'SolveContours')),
    'TraceNativeRegionBoundaries': ('TerrainRules/BoundaryWindows.cpp', ('ContourSolver.cpp', 'CloseAndFillTerrain')),
    'FillBoundarySurface': ('TerrainRules/BoundaryWindows.cpp', ('ContourSolver.cpp', 'CloseAndFillTerrain')),
    'FillBoundaryValues': ('TerrainRules/BoundaryWindows.cpp', ('TerrainRules/BoundaryWindows.cpp', 'FillBoundarySurface')),
    'UseFilledLevels': ('HeightField.cpp', ('TerrainRules/BoundaryWindows.cpp',
                                           r'FilledBoundarySurface\s*::\s*FilledBoundarySurface')),
    'PaintFilledRegions': ('ContourSolver.cpp', ('ContourSolver.cpp', 'CloseAndFillTerrain')),
    'PlaceFixedTerrain': ('ContourSolver.cpp', ('ContourSolver.cpp', 'CloseAndFillTerrain')),
    'PaintShoreBeach': ('TerrainRules/ShoreBeach.cpp', ('ContourSolver.cpp', 'CloseAndFillTerrain')),
    'SaveBlockedMacroReach': ('ContourSolver.cpp', ('ContourSolver.cpp', 'SolveContours')),
}
GENERATION_PHASES = {
    'PlanIslandSea': 'water-plan',
    'PlanWaterfalls': 'plan-waterfalls',
    'PlanContacts': 'plan-guides',
    'PlanLakeIslands': 'plan-guides',
    'Plan': 'road-plan',
    'PlanHighways': 'road-plan',
    'PlanJunctionSites': 'road-plan',
    'PlanWaterExits': 'road-plan',
    'PlanIntervals': 'road-plan',
    'CheckRoadSpace': 'road-plan',
    'DeclareSites': 'road-plan',
    'FinishContacts': 'road-plan',
    'PlanBridgeIslands': 'road-plan',
    'PlanSupports': 'road-plan',
    'PlanElevated': 'road-plan',
    'ProjectJunctions': 'road-plan',
    'PlanLinks': 'road-plan',
    'AttachBranches': 'road-plan',
    'ClearJunctions': 'road-plan',
    'PlanAccess': 'road-plan',
    'PreparePathClearance': 'path-clearance',
    'ReserveBankSeats': 'plan-ramps',
    'PlanRamps': 'plan-ramps',
    'FinalizeRampPlan': 'plan-ramps',
    'PlanIslandLinks': 'plan-island-links',
    'PlanWaterBridges': 'plan-water-bridges',
    'PlanWoodBridges': 'plan-wood-bridges',
    'ServeIslandLinks': 'plan-wood-bridges',
    'PlanTrails': 'plan-trails',
    'DeclareRelief': 'plan-hills',
    'Confirm': 'confirm-structure',
    'ConfirmSpans': 'confirm-structure',
    'StageGroundBridges': 'stage-key-terrain',
    'StageKeyTerrain': 'stage-key-terrain',
    'SolveContours': 'solve-contours',
    'CloseAndFillTerrain': 'fill-structure-surface',
    'BindSeaGaps': 'fill-structure-surface',
    'RecordNativeMates': 'fill-structure-surface',
    'PavePaths': 'pave-roads',
    'PlanSupplement': 'supplement-bridges',
    'supplement_stamps': 'stage-supplement',
    'supplement_paving': 'pave-supplement',
    'AllocateRepairHuts': 'place-bridge-huts',
    'ChooseStarts': 'plan-starts',
    'AllocateEconomy': 'plan-economy',
    'DecorateLandforms': 'decorate-landforms',
    'CommitRelief': 'grade-surface',
    'PlaceDetails': 'decoration',
    'DressSurface': 'surface-cover',
    'ScatterNature': 'vegetation-rocks',
    'CheckGroundBridges': 'check-ground-bridges',
    'ApplyBridgeWear': 'bridge-condition',
    'SetLighting': 'lighting',
    'FinishSurface': 'finish-surface',
    'SaveYrm': 'export-yrm',
    'VerifyYrm': 'readback-yrm',
    'CheckStarts': 'readback-yrm',
    'AuditEconomy': 'readback-yrm',
    'VerifyDetails': 'readback-yrm',
    'VerifyWear': 'readback-yrm',
    'VerifyRelief': 'readback-yrm',
    'VerifyPath': 'readback-yrm',
    'VerifyRepairHuts': 'readback-yrm',
    'ReportConnectivity': 'report-connectivity',
}
PAVING_ORDER = ('ReserveNativeContacts', 'SolveNativeBoundaries', 'FitBoundaryWindows', 'FindNativeMacroReach')
FILL_ORDER = ('TraceNativeRegionBoundaries', 'FillBoundarySurface', 'PaintFilledRegions', 'PlaceFixedTerrain',
              'PlaceSolvedBoundaries', 'PaintShoreBeach')

COMPILER_ERRORS = re.compile(r'^(.*): (?:fatal )?error ([CD]\d+): (.*)$', re.M)
FORBIDDEN_EXPRESSIONS = (
    ('replace_rim_from_planner', 'Contour& contour', 'contour.edges_.clear()', 'C2248', 'Contour::edges_'),
    ('paint_fixture_support', 'FixedSpace& object, Point p',
     'object.Seat(p, 4, 1)', 'C2039', 'FixedSpace'),
    ('label_fixture_body', 'FixedSpace& object, Point p',
     'object.waterBody.insert(p)', 'C2039', 'FixedSpace'),
    ('label_fixture_site', 'FixedSpace& object',
     'object.waterSites.clear()', 'C2039', 'FixedSpace'),
    ('bind_abutment_to_water', 'BridgeSpan& deck',
     'deck.channel', 'C2039', 'BridgeSpan'),
    ('bind_pier_to_water', 'FixedTerrainPiece& pier',
     'pier.channel', 'C2039', 'FixedTerrainPiece'),
    ('enter_native_ports', 'const CliffRules& rules, CliffPort port',
     'rules.Entering(port, BoundaryFamily::Cliff)', 'C2248', 'CliffRules::Entering'),
    ('leave_native_ports', 'const CliffRules& rules, CliffPort port',
     'rules.Leaving(port, BoundaryFamily::Cliff)', 'C2248', 'CliffRules::Leaving'),
    ('construct_native_chain', 'std::span<const BoundaryPlacement> pieces',
     'NativeBoundaryChain(pieces)', 'C2248', 'NativeBoundaryChain::NativeBoundaryChain'),
    ('read_planned_level', 'const MapDomain& domain, Point at',
     'domain.Level(at)', 'C2039', 'MapDomain'),
    ('edit_planned_level', 'MapDomain& domain, Point at',
     'domain.EditRegionLevel(at, 4)', 'C2039', 'MapDomain'),
    ('edit_levels_outside_curve', 'HeightField& ground, Point at',
     'ground.EditRegionLevel(at, 4)', 'C2039', 'HeightField'),
    ('install_levels_outside_curve', 'HeightField& ground, CurveRegionValues levels',
     'ground.UseRegionLevels(std::move(levels))', 'C2248', 'HeightField::UseRegionLevels'),
    ('landing_paint', 'FixedSpace& space, Point p',
     'space.landings.emplace(p, 4)', 'C2039', 'FixturePlanes'),
    ('face_paint', 'FixedSpace& space, Point p',
     'space.faces.insert_or_assign(p, 4)', 'C2039', 'FixturePlanes'),
    ('approach_paint', 'FixedSpace& space, Point p',
     'space.approaches.emplace(p, 4)', 'C2039', 'FixturePlanes'),
    ('deck_paint', 'FixedSpace& space, Point p',
     'space.overhead.emplace(p, 4)', 'C2039', 'FixturePlanes'),
    ('request_level_on_a_cell', 'CurveFootprint& object',
     'object.level = 4', 'C2039', 'CurveFootprint'),
    ('request_water_on_a_cell', 'CurveFootprint& object',
     'object.waterOwner = 1', 'C2039', 'CurveFootprint'),
    ('request_level_at_a_socket', 'CurveInsertion& item',
     'item.sides[0].level = 4', 'C2039', 'Side'),
    ('edit_owner_outside_curve', 'CurveRegionValues& owners, std::size_t at',
     'owners.Set(at, 1)', 'C2039', 'CurveRegionValues'),
    ('replace_owner_from_outside_curve', 'CurveRegionValues& owners, const Contour& rim',
     'owners.Exchange(rim, true, {})', 'C2248', 'CurveRegionValues::Exchange'),
    ('install_filled_levels', 'HeightField& ground, std::vector<int> levels',
     'ground.UseFilledLevels(std::move(levels))', 'C2248', 'HeightField::UseFilledLevels'),
    ('construct_filled_surface', 'const MapDomain& domain, std::vector<int> levels',
     'FilledBoundarySurface(domain, std::move(levels))', 'C2248', 'FilledBoundarySurface::FilledBoundarySurface'),
    ('invoke_fill_before_paving', 'const MapDomain& domain',
     'FilledBoundarySurface::FillBoundarySurface(domain, 0, {}, {}, {}, false)', 'C2248',
     'FilledBoundarySurface::FillBoundarySurface'),
    ('invoke_paving_from_planning', 'HeightField& ground, const CliffRules& rules, const RampPlan& plan, '
                                    'const TerrainDraft& fixed, const WaterPlan& water, const CurveRegionValues& wet',
     'TerrainGeneration::SolveContours(ground, {}, rules, plan, {}, fixed, water, wet, 0, 1, {})', 'C2248',
     'TerrainGeneration::SolveContours'),
    ('path_plan_take_candidates', 'const CliffRules& rules, CliffPort port',
     'rules.Entering(port, BoundaryFamily::Highway)', 'C2248', 'CliffRules::Entering'),
    ('path_plan_take_trail_candidates', 'const CliffRules& rules, CliffPort port',
     'rules.Leaving(port, BoundaryFamily::Trail)', 'C2248', 'CliffRules::Leaving'),
    ('path_trial_pave', 'MapDomain& domain, const CliffRules& rules, const TerrainDraft& fixed, '
                        'const PathGraph& path, std::vector<MapCell>& cells',
     'TerrainGeneration::PavePaths(domain,rules,fixed,path,cells,1,{})', 'C2248', 'TerrainGeneration::PavePaths'),
    ('path_plan_edit_routes', 'PathGraph& graph', 'graph.routes_.clear()', 'C2248', 'PathGraph::routes_'),
    ('replace_original_route', 'PathGraph& graph', 'graph.originals_.clear()', 'C2248', 'PathGraph::originals_'),
    ('mutate_shared_use', 'PathGraph& graph','graph.Routes().front().front().reverse=true','C3892','graph'),
    ('partial_share', 'PathGraph& graph, const MapDomain& domain, const PathCurve& a, const PathCurve& b',
     'graph.ShareSection(domain,a,b,{},{})', 'C2248', 'PathGraph::ShareSection'),
    ('partial_passage_edit', 'PathGraph& graph,const PathFixture& fixture',
     'graph.InsertPassage(0,fixture,{},0)', 'C2248', 'PathGraph::InsertPassage'),
    ('partial_junction_edit', 'PathGraph& graph, CurveCut cut', 'graph.Split(0,0,cut,0,{})', 'C2248', 'PathGraph::Split'),
    ('path_plan_edit_sections', 'PathGraph& graph', 'graph.sections_.clear()', 'C2248', 'PathGraph::sections_'),
    ('path_plan_edit_guide', 'PathCurve& path', 'path.guide_.clear()', 'C2248', 'PathCurve::guide_'),
    ('path_diagnostic_write', 'const PathCurve& path, std::span<const MapCell> cells',
     'cells.front().tile=1', 'C3892', 'cells'),
    ('path_diagnostic_alias', 'std::span<const MapCell> cells',
     '[](auto& tile) { tile=1; }(cells.front().tile)', 'C3892', 'tile'),
    ('stage_fixed_before_confirmation', 'const MapDomain& domain',
     'TerrainGeneration::StageKeyTerrain(domain, {}, {})', 'C2248', 'TerrainGeneration::StageKeyTerrain'),
)


def code_only(text):
    return CPP_TEXT.sub(lambda match: ''.join('\n' if char == '\n' else ' ' for char in match[0]), text)


@lru_cache(maxsize=512)
def function_definition(source, name):
    member_init = r'[\w:]+\s*(?:\([^;{}]*?\)|\{[^;{}]*\})'
    signature = re.search(rf'\b{name}\s*\((?:[^;{{}}]|{{\s*}})*?\)\s*(?:const\s*)?'
                          rf'(?::\s*{member_init}\s*(?:,\s*{member_init}\s*)*)?\{{', source)
    if signature is None:
        raise AssertionError(f'Missing shared curve function {name}')
    begin = signature.end() - 1
    depth = 1
    for mark in re.finditer(r'[{}]', source[begin + 1:]):
        depth += 1 if mark[0] == '{' else -1
        if depth == 0:
            return signature.start(), begin, begin + mark.start() + 2
    raise AssertionError(f'Unclosed shared curve function {name}')


def function_body(source, name):
    _, first, past = function_definition(source, rf'TerrainCurve\s*::\s*{name}')
    return first, past


# Every call in the editor branch still has one owning phase. Keep these
# separate from the normal and supplemental calls in a new-map run.
EDITOR_ENTRY = (
    ('export-yrm', ('SaveYrm',)),
    ('readback-yrm', ('VerifyYrm',)),
    ('publish-yrm', ('rename',)),
)
EDITOR_PHASES = (
    ('read-selection', ('ReadSelection',)),
    ('plan-selection-guides', ('PlanSelection',)),
    ('lock-selection-frames', ('StageKeyTerrain',)),
    ('pave-selection-boundaries', ('CompleteBoundaries',)),
    ('pave-selection-paths', ('PavePaths',)),
    ('commit-selection', ('CommitSelectionSeats',)),
    ('grade-selection', ('DeclareRelief', 'CommitRelief', 'VerifyRelief')),
    ('finish-selection', ('FinishSelection',)),
    ('check-selection', ('CheckSelectionResult',)),
)
EDITOR_HELPERS = {
    ('ContourSolver.cpp', 'CompleteBoundaries'):
        ('SolveNativeBoundaries', 'TraceNativeRegionBoundaries', 'FillBoundarySurface',
         'PlaceSolvedBoundaries', 'PaintShoreBeach'),
    ('SelectionFinishing.cpp', 'FinishSelection'):
        ('AllocateEconomy', 'DressSurface', 'ScatterNature', 'FinishSurface'),
}
EDITOR_DEFINITIONS = {
    'CompleteSelection': 'Selection.cpp',
    'ReadSelection': 'Selection.cpp',
    'PlanSelection': 'SelectionPlan.cpp',
    'CompleteBoundaries': 'ContourSolver.cpp',
    'CommitSelectionSeats': 'Selection.cpp',
    'FinishSelection': 'SelectionFinishing.cpp',
    'CheckSelectionResult': 'Selection.cpp',
}


def editor_sites(sources, issues):
    sites = {}
    for module, owner, stages in (('Main.cpp', 'Generate', EDITOR_ENTRY),
                                  ('Selection.cpp', 'CompleteSelection', EDITOR_PHASES)):
        code = sources[module]
        _, start, stop = function_definition(code, owner)
        if module == 'Main.cpp':
            branch = re.search(r'\bif\s*\(\s*!\s*settings\.selection\.empty\(\)\s*\)\s*\{', code[start:stop])
            if not branch:
                issues.append('Main.cpp: missing editor entry')
                continue
            start += branch.end()
            stop = code.index('return;', start, stop)
        marks = list(re.compile(r'\bnext\s*\(\s*\)\s*;').finditer(code, start, stop))
        if len(marks) != len(stages):
            issues.append(f'{module}: incorrect number of editor stage boundaries')
            continue
        if module == 'Main.cpp':
            sites['CompleteSelection'] = module, start, marks[0].start()
        for i, (stage, names) in enumerate(stages):
            begin = marks[i].end()
            end = marks[i + 1].start() if i + 1 < len(marks) else stop
            if tuple(re.findall(r'\b(' + '|'.join(names) + r')\s*\(', code[begin:end])) != names:
                issues.append(f'{module}: incorrect call order in {stage}')
            for name in names:
                sites[name] = module, begin, end
    for (module, owner), names in EDITOR_HELPERS.items():
        code = sources[module]
        _, start, stop = function_definition(code, owner)
        if tuple(re.findall(r'\b(' + '|'.join(names) + r')\s*\(', code[start:stop])) != names:
            issues.append(f'{module}: incorrect call order in {owner}')
        for name in names:
            sites[name] = module, start, stop
    return sites


def paving_phase_violations(sources, main_text):
    phases = {}
    for name, stage in GENERATION_PHASES.items():
        phase = re.search(rf'\bstage\s*=\s*"{stage}"\s*;', main_text)
        next_phase = re.search(r'\bstage\s*=', sources['Main.cpp'][phase.end():]) if phase else None
        if not next_phase:
            yield f'Main.cpp: missing stage boundary for {stage}'
            return
        phases[name] = (phase.end(), phase.end() + next_phase.start())
    ordered = ('PlanHighways','PlanJunctionSites','PlanWaterExits','PlanIntervals',
               'CheckRoadSpace','DeclareSites','PlanBridgeIslands','PlanSupports','PlanElevated','ProjectJunctions','PlanLinks',
               'AttachBranches','ClearJunctions','PlanAccess','FinishContacts')
    begin, end = phases['PlanSupports']
    calls = re.findall(r'\b(' + '|'.join(ordered) + r')\s*\(', main_text[begin:end])
    if tuple(calls) != ordered:
        yield 'Main.cpp: resolve crossing sites, then road structures, then water contacts'
    starts = [first for first, _ in phases.values()]
    readback = re.search(r'\bstage\s*=\s*"readback-yrm"\s*;', main_text)
    publish = re.search(r'\bstage\s*=\s*"publish-yrm"\s*;', main_text)
    if not (readback and publish and readback.end() < phases['ReportConnectivity'][0] < publish.start()):
        yield 'Main.cpp: report regional connectivity after YRM verification and before publication'
    for module in ('ContourSolver.cpp', 'ContourEdit.cpp', 'TerrainRules/BoundaryWindows.cpp'):
        if re.search(r'\b(?:accessTargets|MainCliffAccess|MissingMainCliffAccess)\b', sources[module]):
            yield f'{module}: regional access targets cannot constrain paving'
    if starts != sorted(starts):
        yield 'Main.cpp: plan drops and contacts, lock fixed terrain, pave boundaries, then fill and overlay the terrain'
    issues = []
    editor = editor_sites(sources, issues)
    yield from issues
    for name in (*PAVING_CALLERS, *EDITOR_DEFINITIONS):
        # Each phase has a separate, exact call count. A duplicate in
        # road planning cannot stand in for a missing supplemental call.
        sites = []
        if name in PAVING_CALLERS:
            definition, (caller, function) = PAVING_CALLERS[name]
            _, first, past = function_definition(sources[caller], function)
            if name in phases:
                start, finish = phases[name]
                first, past = max(first, start), min(past, finish)
            sites.append((caller, first, past))
        else:
            definition = EDITOR_DEFINITIONS[name]
            caller = editor.get(name, (definition,))[0]
        declared, _, _ = function_definition(sources[definition], name)
        if name in editor:
            sites.append(editor[name])
        if name == 'RecordNativeMates':
            sites.append(('ContourSolver.cpp',*function_definition(sources['ContourSolver.cpp'],'PavePaths')[1:]))
        if name == 'SurveyAccess':
            sites.append((caller,*function_definition(sources[caller],'PlanSupplement')[1:]))
        secondary = {'Confirm': 'PlanSupplement', 'StageGroundBridges': 'supplement_stamps',
                     'StageKeyTerrain': 'supplement_stamps', 'PlaceFixedTerrain': 'supplement_stamps',
                     'PavePaths': 'supplement_paving'}
        if name in secondary:
            sites.append(('Main.cpp',*phases[secondary[name]]))
        if name in ('StageKeyTerrain', 'SolveContours', 'CloseAndFillTerrain'):
            sites.append(('Gameplay.cpp',*function_definition(sources['Gameplay.cpp'],'DecorateLandforms')[1:]))
        allowed = [0]*len(sites)
        for path, code in sources.items():
            if name not in code:
                continue
            for use in re.finditer(rf'\b{name}\b', code):
                if path == definition and use.start() == declared:
                    continue
                site = next((i for i,(module,a,b) in enumerate(sites) if path==module and a<use.start()<b),None)
                if site is not None:
                    allowed[site] += 1
                    continue
                yield f'{path}:{code.count(chr(10), 0, use.start()) + 1}: {name} outside the paving stage'
        if name == 'FillBoundaryValues':
            if not all(allowed):
                yield f'{caller}: {name} must be called in {function}'
        elif any(count != 1 for count in allowed):
            yield f'{caller}: {name} must have one call in its owning stage'
    local = sources['Gameplay.cpp']
    _, start, stop = function_definition(local, 'DecorateLandforms')
    order = ('LandformSites', 'PlanLandformRims', 'DescribeRegionLevels', 'StageKeyTerrain',
             'SolveContours', 'CheckPaving', 'CloseAndFillTerrain', 'Reserve')
    if tuple(re.findall(r'\b(' + '|'.join(order) + r')\s*\(',local[start:stop])) != order:
        yield 'Gameplay.cpp: only solve and commit a closed isolated plot in the decoration stage'
    core = sources['ContourSolver.cpp']
    for name, owner in (('Pave', 'SolveNativeBoundaries'),
                        ('PrepareCourse', 'DraftPavingBoundaries'),
                        ('TryWindow', 'SolveContours'), ('ReconnectWindow', 'Pave')):
        _, first, past = function_definition(core, owner)
        for use in re.finditer(rf'(?:\.|->)\s*{name}\b', core):
            if not first < use.start() < past:
                yield f'ContourSolver.cpp:{core.count(chr(10), 0, use.start()) + 1}: {name} outside {owner}'
    for name in ('FitsNativeFootprint', 'AvailableGuide'):
        _, first, past = function_definition(core, name)
        if not re.search(r'work\.Blocked\s*\(', core[first:past]):
            yield f'ContourSolver.cpp: {name} bypasses live fixture reservations'
    if re.search(r'\b(?:DescribeCurveApproaches|OtherApproach|ReservedForOther|CurveApproach)\b', core):
        yield 'ContourSolver.cpp: a fixed reservation must not be owned by the nearest curve'
    seat_owners = [function_definition(core, name)[1:] for name in ('SolveNativeBoundaries', 'PavePaths')]
    seats = [m.start() for m in re.finditer(r'(?:\.|->)\s*CollectFixedPortSeats\b', core)]
    if len(seats) != 2 or any(sum(a < call < b for call in seats) != 1 for a,b in seat_owners):
        yield 'ContourSolver.cpp: both paving stages must use the shared fixed seat collection'
    for first,past in seat_owners:
        body = core[first:past]
        if not re.search(r'CollectFixedPortSeats\s*\(work,\w+,(\w+)\);.*?work\.SetApproaches\(\1\);',body,re.S):
            yield 'ContourSolver.cpp: both stages must index all mates of the same seat collection'
    if not re.search(r'fixedPortSeats=seats;\s*approaches=ApproachSupports\(seats,\s*&FixedPortSeats::contour\);'
                     r'\s*approaches\.IndexCells\(seats,',core):
        yield 'ContourSolver.cpp: shared support tables must index the current seats with their curve owner'
    _, first, past = function_definition(core, 'SelectTiles')
    window = core[first:past]
    # The same physical activation builds permanent and free-ring domains.
    # Only permanent fixtures enter the joint preference filter.
    if (not re.search(r'if \(!free\(cells\)\) continue;\s*index\.Enable\(rows,i,a\);', window)
        or not re.search(r'work\.approaches\.Empty\(\).*?if \(open\(seat\)\) enable\(seat,work\.approaches,i,live\);'
                         r'.*?work\.approaches\.Filter\(live\).*?work\.approaches\.Has\(live,', window, re.S)):
        yield 'ContourSolver.cpp: each window must filter the current live approach options'
    if (not re.search(r'approaches\.IndexCells\(seats,', core)
        or not re.search(r'std::vector<ApproachSupports::Occupancy> guards;'
                         r'\s*guards\.emplace_back\(work\.approaches,live\);.*?work\.approaches\.Filter\(live\);', window, re.S)
        or window.count('work.approaches.Filter(live)') != 1
        or not re.search(r'for \(auto& guard : guards\).*?guard\.Push\(\).*?guard\.Pop\(\).*?'
                         r'for \(auto& guard : guards\) guard\.Take\(i\)', window, re.S)
        or 'std::ranges::all_of(guards,&ApproachSupports::Occupancy::Feasible)' not in window
        or not re.search(r'visit\(&prefix\);\s*if \(!matesLeft\(\) \|\| !preservesArcs\(\)\)', window)):
        yield 'ContourSolver.cpp: prefix occupancy must preserve physical mates before joint preference filtering'
    if (not re.search(r'if \(const auto\* closure=edit\.returnTo\).*?enable\(closure->seat,closure->index,0,rows\)'
                      r'.*?guards\.emplace_back\(closure->index,rows\);', window, re.S)
        or 'index.IndexCells(std::span<const FixedPortSeats>(&seat,1),' not in core
        or 'ApproachAt(work,port,end==1,link.straightApproach!=0)' not in core
        or 'ApproachAt(work,gates.front().exit,false,false,gates.back().exit)' not in core
        or 'if (!closing && closure) request.closureSeat=closure->seat;' not in core
        or 'if (request.closureSeat) closure.emplace(ground,*request.closureSeat);' not in core
        or 'if (!request.closing && closure) edit.returnTo=&*closure;' not in core):
        yield 'ContourSolver.cpp: free-ring return must guard every nonclosing prefix with the shared approach rules'
    # Count actual solver calls. Taking an address, calling from a
    # projection callback or invoking a private alternate traversal fails.
    declarations = [m.start() for m in re.finditer(r'\bSelectTiles\s*\(', core)
                    if re.search(r'(?:Selection\s+|TerrainCurve::)$', core[max(0, m.start()-40):m.start()])]
    owners = {name: function_definition(core, name)[1:] for name in
              ('PavePaths', 'TryWindow', 'SolvePavingWindow', r'TerrainCurve\s*::\s*Pave')}
    callers = [owners[r'TerrainCurve\s*::\s*Pave'], function_definition(core, 'ReconnectWindow')[1:]]
    for path, code in sources.items():
        for use in re.finditer(r'\bSolvePavingWindow\b', code):
            if path == 'ContourSolver.cpp' and re.search(
                    r'(?:PavingWindowOutcome\s+|TerrainCurve::)$', code[max(0, use.start()-50):use.start()]):
                continue
            if path != 'ContourSolver.cpp' or not any(a < use.start() < b for a, b in callers):
                yield f'{path}: shared paving window outside paving'
    for path, code in sources.items():
        for use in re.finditer(r'\bSelectTiles\b', code):
            if path != 'ContourSolver.cpp' or (use.start() not in declarations and
                    not any(a < use.start() < b for a, b in owners.values())):
                yield f'{path}: ordinary native selection outside paving'
    start, stop = owners['PavePaths']
    body = core[start:stop]
    if TYPE_BRANCH.search(body):
        yield 'ContourSolver.cpp: terrain-specific decision in PavePaths'
    calls = re.findall(r'\b(SelectTiles|PlaceSolvedBoundaries)\s*\(', body)
    if calls != ['SelectTiles', 'PlaceSolvedBoundaries'] or not re.search(r'\bchain\.Pieces\(\)', body):
        yield 'ContourSolver.cpp: path must write a native chain from SelectTiles'
    for path in ('DistrictLinks.cpp', 'RoadLayout.cpp', 'TrailLayout.cpp', 'PathCurve.cpp', 'PathIntervals.cpp', 'PathStations.cpp', 'PathEdit.cpp', 'PathClearance.cpp', 'PathSupport.cpp', 'ElevatedBridge.cpp', 'GroundBridge.cpp', 'BridgeAccess.cpp', 'IslandHighways.cpp', 'BridgeService.cpp', 'PathSnapshots.cpp', 'PathReadback.cpp'):
        if re.search(r'\b(?:TerrainDraft|BoundaryPlacement|NativeBoundaryChain|TerrainCurve|AssignNativeArt)\b'
                     r'|(?:\.|->)\s*Shape\s*\(|\.\s*tile\s*=(?!=)', sources[path]):
            yield f'{path}: planner or diagnostic has native write or search access'
    name = 'PlaceSolvedBoundaries'
    declared, _, _ = function_definition(core, name)
    owners = [function_definition(core, function)[1:] for function in
              ('SolveContours', 'SaveBlockedMacroReach', 'CloseAndFillTerrain', 'CompleteBoundaries', 'PavePaths')]
    for path, code in sources.items():
        for use in re.finditer(rf'\b{name}\b', code):
            if path != 'ContourSolver.cpp' or (use.start() != declared
                and not any(first < use.start() < past for first, past in owners)):
                yield f'{path}:{code.count(chr(10), 0, use.start()) + 1}: {name} outside the paving stage'


def violations(sources, main_text):
    core_file = 'ContourSolver.cpp'
    core = sources[core_file]
    yield from paving_phase_violations(sources, main_text)
    graph_methods = [function_body(core, name) for name in ('SelectTiles', 'MergeNativePieces', 'NativeSeatFootprints')]
    for path, code in sources.items():
        for use in EARLY_SURFACE.finditer(code):
            yield f'{path}:{code.count(chr(10), 0, use.start()) + 1}: a planning raster was used to paint or trace the boundary'
        for use in PORT_INDEX.finditer(code):
            if path != core_file or not any(first < use.start() < past for first, past in graph_methods):
                yield f'{path}:{code.count(chr(10), 0, use.start()) + 1}: native port traversal outside the curve solver'
        first, past = graph_methods[0]
        for use in NATIVE_CHAIN.finditer(code):
            if path != core_file or not first < use.start() < past:
                yield f'{path}:{code.count(chr(10), 0, use.start()) + 1}: native chain issued outside SelectTiles'
    start, stop = graph_methods[0]
    body = core[start:stop]
    if not re.search(r'\brepeat\s*=\s*style\.Append\(step\.displacement\)', body) or not re.search(
            r'\bchoices\.push_back\([\s\S]*?\*\s*repeat\b', body):
        yield 'ContourSolver.cpp: ContourHistory must participate in native candidate ordering'
    for name in ('SelectTiles', 'TryWindow', 'Pave', 'NativeSeatFootprints'):
        first, past = function_body(core, name)
        for branch in TYPE_BRANCH.finditer(core, first, past):
            yield f'{core_file}:{core.count(chr(10), 0, branch.start()) + 1}: terrain-specific decision in {name}'
    for name in ('SelectTiles', 'NativeSeatFootprints', 'FitsNativeFootprint', 'ProjectArc', 'Pave', 'ReconnectWindow'):
        first, past = function_body(core, name)
        for lookup in SURFACE_INPUT.finditer(core, first, past):
            yield f'{core_file}:{core.count(chr(10), 0, lookup.start()) + 1}: surface lookup in {name}'
    for module, name in ((core_file, 'SolveNativeBoundaries'),
                         *(('TerrainRules/BoundaryWindows.cpp', function) for function in
                           ('TrySpan', 'TraceNativeArc', 'NativeBoundarySupports', 'FixedFrameSupportsEdge',
                            'NativeArcFrames', 'ProjectNativeArc'))):
        code = sources[module]
        _, first, past = function_definition(code, name)
        for lookup in SURFACE_INPUT.finditer(code, first, past):
            yield f'{module}:{code.count(chr(10), 0, lookup.start()) + 1}: surface lookup in {name}'
    for owner, order in (('SolveContours', PAVING_ORDER), ('CloseAndFillTerrain', FILL_ORDER)):
        _, first, past = function_definition(core, owner)
        calls = re.findall(r'\b(' + '|'.join(order) + r')\s*\(', core[first:past])
        if tuple(calls) != order:
            yield f'{core_file}: phases in {owner} must follow {order}'


def check_header(path, code):
    # Public declarations are fine. Inline wrappers must respect the same
    # phase boundaries as compiled modules.
    # Unevaluated requires-expressions assert that catalog search is private.
    code = re.sub(r'\brequires\s*\([^{}]*\)\s*\{[^{}]*\}',
                  lambda m: '\n' * m[0].count('\n'), code)
    for pattern in (PORT_INDEX, EARLY_SURFACE, re.compile(
            r'(?:\.|->|::)\s*(?:' + '|'.join(PAVING_CALLERS) +
            r'|SelectTiles|TryWindow|ReconnectWindow|Pave|PlaceSolvedBoundaries)\s*\(')):
        match = pattern.search(code)
        if match:
            raise AssertionError(f'{path}:{code.count(chr(10), 0, match.start()) + 1}: inline phase bypass {match[0]}')


RETIRED = re.compile(
    r'\b(?:CurveSelection|SolveNativeCurve|CurvePalette|AssignCurveArt|CurveVariation|'
    r'Road(?:Plan|Search|Geometry|Junctions|Trails|Crossings|Support|Wood|Paving|RampDemand|ShoreLocks)|'
    r'PathNetwork|BridgePlan|BridgeGeometry|RepairPlan|PlanNetwork|PlanTrunk|FitArm|FindConnection|'
    r'ClearanceCell|DisplacedCurveFaces|ReadLegacyScenario|CurveClaims|'
    r'FitDrop|AlignVertex|FitContact|FitBankArms|MoveBankContacts|OpenBankVertices|CollectBankCuts|'
    r'keepElevation|reservedBy|ReserveRampPlan|structureReserve|protectedSurface|'
    r'TraceContours|EditRegionLevel|SetRegionLevel|WriteBoundaryCell|'
    r'DeclareDryApproach|DeclareGroundReaches|'
    r'ChooseTrailArt|PavePathLayout|ApproachRows|FitAnchoredRegion|StagePathFootprints)\b')


def check_paving_input(path, source):
    match = re.search(r'\b(?:MapSymmetry|RegionalPlan|ComposeInland|PassageOrder|symmetry)\b', source)
    if match:
        raise AssertionError(f'{path}: native paving depends on a planning choice {match.group()}')


def check_retired(path, source):
    if Path(path).stem in ('ContourSolver', 'ContourEdit', 'BoundaryRules', 'BoundaryWindows',
                           'CliffRules', 'OrdinarySurface', 'ShoreBeach', 'RampGeometry', 'TrailGrade'):
        check_paving_input(path, source)
    # A path strip can reference its own plane. A map sample must
    # never be the datum of a new fixture or a new interval.
    match = (RETIRED.search(str(path)) or RETIRED.search(source)
             or re.search(r'\b(?:landings|faces|approaches|overhead|tops)\s*\.\s*Add\s*\(\s*'
                          r'\w+\s*\.\s*Level\s*\(\s*[^)\s]', source))
    if match:
        raise AssertionError(f'{path}: retired transportation code {match.group()}')
    # Only the walk implementation may update its post-lock contact
    # transaction or a graph imported from a final surface.
    direct = [r'\b(?:water|draft|proposal|plan)\s*(?:\.|->)\s*reserve\b(?!\s*\()',
              r'\b(?:wet|waterOwner|elevation|levels|heights|dry' +
              ('' if path == 'BridgeService.cpp' else '|surface') + r')\s*\[\s*'
              r'(?:\w+\s*(?:\.|->)\s*)?Index\s*\([^\];]*?\)\s*\]\s*=(?!=)']
    if path not in ('WalkConnectivity.cpp', 'WalkConnectivity.h'):
        direct.append(r'\b(?:SetLevel|ApplyPavingContact)\s*\(')
    if path not in ('HeightField.cpp', 'HeightField.h', 'ContourEdit.cpp'):
        direct.append(r'\b(?:UseRegionLevels|regionLevels_|filledLevels_)\b')
    match = re.search('|'.join(direct), source)
    if match:
        raise AssertionError(f'{path}: planning surface write {match.group()}')


def verify_curve_architecture():
    root = Path(__file__).resolve().parents[1]
    project_path = root / 'NewGenerator.vcxproj'
    check_retired(project_path.name, project_path.read_text(encoding='utf-8-sig'))
    for path in root.rglob('*'):
        if 'Tests' not in path.parts and path.suffix in ('.h', '.inl', '.cpp', '.hpp'):
            check_retired(path.name, code_only(path.read_text(encoding='utf-8-sig')))
    for path, code in [('Avoid.h', 'struct ClearanceCell {};'), ('Test.cpp', 'ReadLegacyScenario(input);'),
                       ('Road.cpp', 'space.landings.Add(map.Level(p), {p});'),
                       ('Reload.h', 'DeclareGroundReaches(s, g);'),
                       ('Plan.cpp', 'AlignVertex(draft, mark);'),
                       ('Plan.cpp', 'plan.keepElevation[k] = 4;'),
                       ('Route.cpp', 'graph.SetLevel(at, 0);'),
                       ('Bank.cpp', 'wet[map.Index(at)] = 1;'),
                       ('Water.cpp', 'water.reserve[i] = true;'),
                       ('Unused.cpp', 'SolveNativeCurve();'), ('Private.h', 'FitArm();'),
                       ('ContourSolver.cpp', 'if (map.symmetry.Enabled()) return true;'),
                       ('BoundaryWindows.h', 'Plan(const RegionalPlan& layout);'),
                       ('Project.vcxproj', 'Include="RoadSearch.cpp"'), ('CurveSelection.cpp', '')]:
        try:
            check_retired(path, code)
        except AssertionError:
            continue
        raise AssertionError(f'Retired path escaped detection: {path} {code}')
    project = ET.parse(project_path)
    modules = [item.attrib['Include'].replace('\\', '/') for item in project.findall('.//{*}ClCompile')
               if 'Include' in item.attrib]
    raw = {name: (root / name).read_text(encoding='utf-8-sig') for name in modules}
    sources = {name: code_only(code) for name, code in raw.items()}
    main = raw['Main.cpp']
    start = main.index('stage="stage-key-terrain";')
    end = main.index('stage="plan-starts";', start)
    check_paving_input('Main.cpp', code_only(main[start:end]))
    for header in root.rglob('*.h'):
        if 'Tests' not in header.parts:
            check_header(header, code_only(header.read_text(encoding='utf-8-sig')))
    for bypass in ('catalog.Entering(port, family)', 'TerrainGeneration::SolveContours()',
                   'TerrainGeneration::PavePaths()', 'curve.SelectTiles()'):
        try:
            check_header('Counterexample.h', 'inline void wrapper() { ' + bypass + '; }')
        except AssertionError:
            continue
        raise AssertionError(f'Header bypass escaped detection: {bypass}')
    for module, stages in (('Main.cpp', EDITOR_ENTRY), ('Selection.cpp', EDITOR_PHASES)):
        if re.findall(r'\bnext\s*\(\s*"([\w-]+)"\s*\)\s*;', raw[module]) != [name for name, _ in stages]:
            raise AssertionError(f'{module}: editor stage names or order have changed')
    problems = list(violations(sources, main))
    if problems:
        raise AssertionError('\n'.join(problems))

    # Exercise the rejection paths without editing the workspace.
    for file, bypass in [('SelectionPlan.cpp', 'void Probe() { CompleteBoundaries(); }'),
                         ('SelectionFixtures.cpp', 'void Probe() { SolveNativeBoundaries(); }'),
                         ('SelectionBridges.cpp', 'void Probe() { PavePaths(); }'),
                         ('Selection.cpp', 'void Early() { FinishSelection(); }'),
                         ('RoadLayout.cpp', 'void Probe() { curve.SelectTiles(); }'),
                         ('TrailLayout.cpp', 'void Probe() { curve.SelectTiles(); }'),
                         ('DistrictLinks.cpp', 'void Probe() { curve.SelectTiles(); }'),
                         ('PathCurve.cpp', 'void Preview() { curve.SelectTiles(); }'),
                         ('PathIntervals.cpp', 'void Survey() { curve.SelectTiles(); }'),
                         ('PathStations.cpp', 'void Project() { cells[i].tile=preview; }'),
                         ('PathCurve.cpp', 'void PlanExtra() { auto f=&TerrainGeneration::PavePaths; }'),
                         ('PathCurve.cpp', 'void PlanExtra() { cells[i].tile=tile; }'),
                         ('PathEdit.cpp', 'void Connect() { shadow[i].tile=templateId; }'),
                         ('PathSupport.cpp', 'void Shape() { curve.SelectTiles(); }'),
                         ('PathSupport.cpp', 'void Raise() { draft[i].tile=tile; }'),
                         ('PathClearance.cpp', 'void Avoid() { curve.SelectTiles(); }'),
                         ('PathClearance.cpp', 'void Avoid() { StageGroundBridges(); }'),
                         ('BridgeService.cpp', 'void Try() { curve.SelectTiles(); }'),
                         ('BridgeService.cpp', 'void Surface() { shadow[i].tile=tile; }'),
                         ('PathClearance.cpp', 'void Early() { service.AllocateRepairHuts(); }'),
                         ('BridgeAccess.cpp', 'void Bind() { SurveyAccess(); }'),
                         ('BridgeAccess.cpp', 'void Bind() { PlanSupplement(); }'),
                         ('BridgeAccess.cpp', 'void Bind() { PlaceFixedTerrain(); }'),
                         ('IslandHighways.cpp', 'void Bind() { curve.SelectTiles(); }'),
                         ('PathClearance.cpp', 'void Late() { PavePaths(); }'),
                         ('PathClearance.cpp', 'void Probe() { RecordNativeMates(); }'),
                         ('PathEdit.cpp', 'void Plan() { layout.CommitJoins({}); }'),
                         ('PathClearance.cpp', 'void Avoid() { shadow[i].tile=tile; }'),
                         ('PathSnapshots.cpp', 'void Record() { PreparePathClearance(); }'),
                         ('PathSnapshots.cpp', 'void Dump() { curve.SelectTiles(); }'),
                         ('PathReadback.cpp', 'void Trace() { auto f=&TerrainCurve::SelectTiles; }'),
                         ('PathReadback.cpp', 'void Trace() { PlaceSolvedBoundaries(); }')]:
        injected = sources | {file: sources[file] + '\n' + bypass}
        if not list(violations(injected, main)):
            raise AssertionError(f'Undetected planning or diagnostic bypass: {bypass}')
    for module, a, b in (('Selection.cpp', 'StageKeyTerrain', 'PavePaths'),
                         ('Selection.cpp', 'DeclareRelief', 'CommitRelief'),
                         ('SelectionFinishing.cpp', 'AllocateEconomy', 'DressSurface'),
                         ('Main.cpp', 'SaveYrm', 'VerifyYrm')):
        swapped = sources[module].replace(a+'(', 'swap_call(', 1).replace(b+'(', a+'(', 1).replace('swap_call(', b+'(', 1)
        if not list(paving_phase_violations(sources | {module: swapped}, main)):
            raise AssertionError(f'Editor phase inversion escaped detection: {a} / {b}')
    for call in ('PavePaths', 'StageGroundBridges', 'StageKeyTerrain', 'PlaceFixedTerrain'):
        early = main.replace('stage="supplement-bridges";', 'stage="supplement-bridges"; '+call+'();',1)
        if not list(paving_phase_violations(sources | {'Main.cpp':code_only(early)},early)):
            raise AssertionError(f'Undetected early supplemental call: {call}')
    bypass = sources | {'Regression.cpp': 'void FitOneTerrain() { catalog.Entering(port, family); }'}
    if not list(violations(bypass, main)):
        raise AssertionError('A second native traversal escaped the architecture check')
    core = sources['ContourSolver.cpp']
    for call in ('work.SetApproaches(fixedPortSeats);', 'work.SetApproaches(seats);', 'work.approaches.Filter(live);',
                 'approaches.IndexCells(seats,', 'index.Enable(rows,i,a);', 'enable(seat,work.approaches,i,live);',
                 'guards.emplace_back(work.approaches,live);', 'guard.Push();', 'guard.Pop();', 'guard.Take(i);',
                 'visit(&prefix);', ' || !preservesArcs()', 'guards.emplace_back(closure->index,rows);', 'if (!closing && closure)',
                 'enable(closure->seat,closure->index,0,rows)'):
        if not list(violations(sources | {'ContourSolver.cpp': core.replace(call, '', 1)}, main)):
            raise AssertionError(f'Missing approach support went undetected: {call}')
    first, _ = function_body(core, 'SelectTiles')
    fork = core[:first + 1] + ' if (family == BoundaryFamily::Shore) return {}; ' + core[first + 1:]
    if not list(violations(sources | {'ContourSolver.cpp': fork}, main)):
        raise AssertionError('A terrain-specific solver fork escaped the architecture check')
    look_up_material = core[:first + 1] + ' if (ground.Level(at) == 4 || work.wet[index]) return {}; ' + core[first + 1:]
    if not any('surface lookup' in problem for problem in violations(sources | {'ContourSolver.cpp': look_up_material}, main)):
        raise AssertionError('A planned surface lookup in native selection escaped the architecture check')
    early_fill = 'void PlanRegions() { ApplyWaterRegions(ground, water); }'
    if not list(violations(sources | {'Regression.cpp': early_fill}, main)):
        raise AssertionError('A preliminary raster fill escaped the architecture check')
    switched = main.replace('stage="plan-waterfalls";', 'stage="plan-guides";', 1)
    if not list(paving_phase_violations(sources | {'Main.cpp': code_only(switched)}, switched)):
        raise AssertionError('Waterfall planning was allowed to bypass its stage')
    early_surface = main.replace('stage="plan-hills";', 'stage="plan-hills"; relief.CommitRelief();', 1)
    if not any('CommitRelief outside' in message for message in paving_phase_violations(
            sources | {'Main.cpp': code_only(early_surface)}, early_surface)):
        raise AssertionError('Road planning committed ordinary terrain before paving')
    outside = sources | {'Gameplay.cpp': sources['Gameplay.cpp']+' void PlanDecoration() { ApplyBridgeWear(); }'}
    if not any('ApplyBridgeWear outside' in message for message in paving_phase_violations(outside,main)):
        raise AssertionError('Gameplay changed span condition before bridge verification')
    swapped = main.replace('stage="plan-starts";', 'stage="swap";').replace(
        'stage="plan-economy";', 'stage="plan-starts";').replace('stage="swap";', 'stage="plan-economy";')
    if not list(paving_phase_violations(sources | {'Main.cpp': code_only(swapped)},swapped)):
        raise AssertionError('Economy bypassed start-area planning')
    guarded = sources | {'ContourSolver.cpp': core + ' void SelectRoute() { auto goals=plan.accessTargets; }'}
    if not any('regional access' in error for error in paving_phase_violations(guarded, main)):
        raise AssertionError('Regional access targets leaked back into paving')
    bypass = sources | {'JunctionPlan.cpp': sources['JunctionPlan.cpp'] + ' void PreviewDrop() { SolveContours(); }'}
    if not list(paving_phase_violations(bypass, main)):
        raise AssertionError('A junction planner invoked native selection')
    planning = main.replace('stage="plan-water-bridges";', 'stage="plan-water-bridges"; SolveContours();', 1)
    if not list(paving_phase_violations(sources | {'Main.cpp': code_only(planning)}, planning)):
        raise AssertionError('An early call from the generation entry escaped the phase check')
    early_levels = sources | {'Regression.cpp': 'void PlanStructures() { ground.UseFilledLevels(grid); }'}
    if not list(paving_phase_violations(early_levels, main)):
        raise AssertionError('An early filled elevation grid escaped the phase check')
    early_closure = sources | {
        'Regression.cpp': 'void ConfirmStructure() { FillBoundarySurface(domain, 0, rims, fills, regions, true); }',
    }
    if not any('FillBoundarySurface outside' in problem for problem in paving_phase_violations(early_closure, main)):
        raise AssertionError('An early closed-surface fill escaped the phase check')
    proof = core + '\nvoid VerifyInsertionSeats() { SolveNativeBoundaries(); }\n'
    if not list(paving_phase_violations(sources | {'ContourSolver.cpp': proof}, main)):
        raise AssertionError('A paving helper called outside the paving stage escaped the phase check')
    early_window = core + '\nvoid PlanClearance() { SolvePavingWindow(work, request, seed); }\n'
    if not any('shared paving window outside' in issue for issue in
               paving_phase_violations(sources | {'ContourSolver.cpp': early_window}, main)):
        raise AssertionError('A shared window called from planning escaped the phase check')
    exchange = core + '\nvoid PlanClearance() { curve.ReconnectWindow(work, window, first, past, false, seed); }\n'
    if not list(paving_phase_violations(sources | {'ContourSolver.cpp': exchange}, main)):
        raise AssertionError('A local reconnection outside native paving escaped the phase check')


def compiler_environment(build=None):
    if os.name != 'nt':
        raise RuntimeError('Curve architecture compiler checks require MSVC on Windows.')
    env = os.environ.copy()
    installer = Path(env.get('ProgramFiles(x86)', r'C:\Program Files (x86)'))
    vswhere = installer / 'Microsoft Visual Studio/Installer/vswhere.exe'
    if not vswhere.is_file():
        raise RuntimeError('MSVC not found. Run from a Visual Studio Developer PowerShell.')
    install = subprocess.check_output([
        vswhere, '-latest', '-products', '*', '-requires', 'Microsoft.VisualStudio.Component.VC.Tools.x86.x64',
        '-property', 'installationPath', '-utf8',
    ], encoding='utf-8', timeout=15).strip()
    # Use the Win32 Release toolset selected by the actual project. The
    # newest installed compiler can use a different STL and diagnostics.
    project = Path(__file__).resolve().parents[1] / 'NewGenerator.vcxproj'
    version = subprocess.check_output([
        Path(install) / 'MSBuild/Current/Bin/MSBuild.exe', project, '/nologo',
        '/p:Configuration=Release', '/p:Platform=Win32', '-getProperty:VCToolsVersion',
    ], encoding='utf-8-sig', timeout=30).strip()
    if not re.fullmatch(r'[0-9]+(?:\.[0-9]+)+', version):
        raise RuntimeError(f'Cannot resolve the Win32 Release toolset for {project}: {version}')
    if build is not None:
        state = build / 'NewGenerator.tlog/NewGenerator.lastbuildstate'
        if state.is_file():
            match = re.search(r'VCToolsVersion=([0-9.]+):', state.read_text(encoding='utf-8-sig'))
            if match and match.group(1) != version:
                raise RuntimeError(f'Rebuild {build} with the project toolset MSVC {version} before linking tests.')
    current = shutil.which('cl.exe')
    if not current or not env.get('INCLUDE') or version not in Path(current).parts:
        vcvars = Path(install) / 'VC/Auxiliary/Build/vcvarsall.bat'
        if not vcvars.is_file():
            raise RuntimeError('Visual Studio C++ x86 tools not found. Run from a configured MSVC Developer PowerShell.')
        env['CURVE_ARCHITECTURE_VCVARS'] = str(vcvars)
        option = f' -vcvars_ver={version}'
        setup = subprocess.check_output(
            f'cmd.exe /d /s /u /c "call "%CURVE_ARCHITECTURE_VCVARS%" x86{option} >nul && set PATH && set INCLUDE && set LIB"',
            env=env, encoding='utf-16-le', timeout=30,
        )
        for line in setup.splitlines():
            key, separator, value = line.partition('=')
            if separator and key.upper() in ('PATH', 'INCLUDE', 'LIB'):
                env[key.upper()] = value
    compiler = shutil.which('cl.exe', path=env.get('PATH'))
    if not compiler or not env.get('INCLUDE'):
        raise RuntimeError('Could not prepare the MSVC compiler and standard library include paths.')
    if version not in Path(compiler).parts:
        raise RuntimeError(f'MSVC {version} is required by {project}.')
    env.pop('CL', None)
    env.pop('_CL_', None)
    return compiler, env


def verify_compiler_contracts():
    root = Path(__file__).resolve().parents[1]
    compiler, env = compiler_environment()
    command = [compiler, '/nologo', '/Zs', '/std:c++20', '/permissive-', '/EHsc', '/utf-8',
               '/diagnostics:classic', '/I.']

    def compile_sources(*sources):
        result = subprocess.run([*command, *sources], cwd=root, env=env, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, timeout=60)
        # MSVC can emit UTF-8 diagnostics even under a legacy Python locale.
        # Decoding UTF-8 quotes as a DBCS sequence consumes the first symbol byte.
        try:
            result.stdout = result.stdout.decode('utf-8')
        except UnicodeDecodeError:
            result.stdout = result.stdout.decode('mbcs')
        return result

    positive = compile_sources('Main.cpp', 'Tests/CurveArchitectureContracts.cpp', 'TerrainRules/BoundaryWindows.cpp')
    if positive.returncode:
        raise AssertionError(f'The legal curve solver interfaces failed to compile:\n{positive.stdout}')
    print('PASS MSVC legal curve solver interfaces')

    with tempfile.TemporaryDirectory(prefix='curve-architecture-') as directory:
        for name, parameters, expression, code, symbol in FORBIDDEN_EXPRESSIONS:
            source = Path(directory) / f'{name}.cpp'
            prologue = ('#include "TerrainRules/BoundaryWindows.h"\n#include "PathCurve.h"\n#include "GroundBridge.h"\n'
                        'using namespace NewGenerator;\n'
                        f'void Bypass({parameters})\n{{\n')
            source.write_text(f'{prologue}    (void)({expression});\n}}\n', encoding='ascii')
            expected_location = f'{source.name}({prologue.count(chr(10)) + 1})'
            compiled = compile_sources(source)
            diagnostics = COMPILER_ERRORS.findall(compiled.stdout)
            if (not compiled.returncode or len(diagnostics) != 1
                or Path(diagnostics[0][0]).name != expected_location or diagnostics[0][1] != code
                or symbol not in diagnostics[0][2]):
                raise AssertionError(f'Expected MSVC {code} for {expression} at {expected_location}:\n{compiled.stdout}')
            print(f'PASS MSVC rejected {expression} ({code})')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--compile-only', action='store_true', help='run the MSVC checks independently of the source checks')
    options = parser.parse_args()
    if not options.compile_only:
        verify_curve_architecture()
        print('PASS shared curve architecture and paving stage (including early paving counterexamples)')
    verify_compiler_contracts()
