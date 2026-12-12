"""Check phase ownership and compiler-enforced access in the curve solver."""

import argparse
import locale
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
    'PlanWaterfalls': ('JunctionPlan.cpp', ('Main.cpp', 'Generate')),
    'PlanContacts': ('JunctionPlan.cpp', ('Main.cpp', 'Generate')),
    'PlanLakeIslands': ('JunctionPlan.cpp', ('Main.cpp', 'Generate')),
    'PlanRamps': ('RampPlan.cpp', ('Main.cpp', 'Generate')),
    'FinalizeRampPlan': ('RampPlan.cpp', ('Main.cpp', 'Generate')),
    'StageKeyTerrain': ('ContourSolver.cpp', ('Main.cpp', 'Generate')),
    'SolveContours': ('ContourSolver.cpp', ('Main.cpp', 'Generate')),
    'CloseAndFillTerrain': ('ContourSolver.cpp', ('Main.cpp', 'Generate')),
    'ReportConnectivity': ('TerrainRules/WalkConnectivity.cpp', ('Main.cpp', 'Generate')),
    'DraftPavingBoundaries': ('ContourSolver.cpp', ('ContourSolver.cpp', 'SolveContours')),
    'SolveNativeBoundaries': ('ContourSolver.cpp', ('ContourSolver.cpp', 'SolveContours')),
    'DescribeCurveApproaches': ('ContourSolver.cpp', ('ContourSolver.cpp', 'SolveNativeBoundaries')),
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
    'PlanWaterfalls': 'plan-waterfalls',
    'PlanContacts': 'plan-guides',
    'PlanLakeIslands': 'plan-guides',
    'PlanRamps': 'plan-ramps',
    'FinalizeRampPlan': 'plan-ramps',
    'StageKeyTerrain': 'stage-key-terrain',
    'SolveContours': 'solve-contours',
    'CloseAndFillTerrain': 'fill-structure-surface',
    'ReportConnectivity': 'report-connectivity',
}
PAVING_ORDER = ('SolveNativeBoundaries', 'FitBoundaryWindows', 'FindNativeMacroReach')
FILL_ORDER = ('TraceNativeRegionBoundaries', 'FillBoundarySurface', 'PaintFilledRegions', 'PlaceFixedTerrain',
              'PlaceSolvedBoundaries', 'PaintShoreBeach')

COMPILER_ERRORS = re.compile(r'^(.*): (?:fatal )?error ([CD]\d+): (.*)$', re.M)
FORBIDDEN_EXPRESSIONS = (
    ('replace_rim_from_planner', 'Contour& contour', 'contour.edges_.clear()', 'C2248', 'Contour::edges_'),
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
     'ground.EditRegionLevel(at, 4)', 'C2248', 'HeightField::EditRegionLevel'),
    ('install_levels_outside_curve', 'HeightField& ground, CurveRegionValues levels',
     'ground.UseRegionLevels(std::move(levels))', 'C2248', 'HeightField::UseRegionLevels'),
    ('edit_owner_outside_curve', 'CurveRegionValues& owners, std::size_t at',
     'owners.Set(at, 1)', 'C2248', 'CurveRegionValues::Set'),
    ('install_filled_levels', 'HeightField& ground, std::vector<int> levels',
     'ground.UseFilledLevels(std::move(levels))', 'C2248', 'HeightField::UseFilledLevels'),
    ('construct_filled_surface', 'const MapDomain& domain, std::vector<int> levels',
     'FilledBoundarySurface(domain, std::move(levels))', 'C2248', 'FilledBoundarySurface::FilledBoundarySurface'),
    ('invoke_fill_before_paving', 'const MapDomain& domain',
     'FilledBoundarySurface::FillBoundarySurface(domain, 0, {}, {}, {}, false)', 'C2248',
     'FilledBoundarySurface::FillBoundarySurface'),
    ('invoke_paving_from_planning', 'const HeightField& ground, const CliffRules& rules, const RampPlan& plan, '
                                    'const TerrainDraft& fixed, const WaterPlan& water, const CurveRegionValues& wet',
     'TerrainGeneration::SolveContours(ground, {}, rules, plan, {}, fixed, water, wet, 0, 1, {})', 'C2248',
     'TerrainGeneration::SolveContours'),
    ('stage_fixed_before_confirmation', 'const MapDomain& domain',
     'TerrainGeneration::StageKeyTerrain(domain, {}, {})', 'C2248', 'TerrainGeneration::StageKeyTerrain'),
)


def code_only(text):
    return CPP_TEXT.sub(lambda match: ''.join('\n' if char == '\n' else ' ' for char in match[0]), text)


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


def paving_phase_violations(sources, main_text):
    phases = {}
    for name, stage in GENERATION_PHASES.items():
        phase = re.search(rf'\bstage\s*=\s*"{stage}"\s*;', main_text)
        next_phase = re.search(r'\bstage\s*=', sources['Main.cpp'][phase.end():]) if phase else None
        if not next_phase:
            yield f'Main.cpp: missing stage boundary for {stage}'
            return
        phases[name] = (phase.end(), phase.end() + next_phase.start())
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
    for name, (definition, (caller, function)) in PAVING_CALLERS.items():
        declared, _, _ = function_definition(sources[definition], name)
        _, first, past = function_definition(sources[caller], function)
        if name in phases:
            start, finish = phases[name]
            first, past = max(first, start), min(past, finish)
        allowed = 0
        for path, code in sources.items():
            for use in re.finditer(rf'\b{name}\b', code):
                if path == definition and use.start() == declared:
                    continue
                if path == caller and first < use.start() < past:
                    allowed += 1
                    continue
                yield f'{path}:{code.count(chr(10), 0, use.start()) + 1}: {name} outside the paving stage'
        if name == 'FillBoundaryValues':
            if not allowed:
                yield f'{caller}: {name} must be called in {function}'
        elif allowed != 1:
            yield f'{caller}: {name} must have one call in its owning stage'
    core = sources['ContourSolver.cpp']
    for name, owner in (('Pave', 'SolveNativeBoundaries'), ('CollectFixedPortSeats', 'SolveNativeBoundaries'),
                        ('PrepareCourse', 'DraftPavingBoundaries'),
                        ('TryWindow', 'SolveContours'), ('ReconnectWindow', 'Pave')):
        _, first, past = function_definition(core, owner)
        for use in re.finditer(rf'(?:\.|->)\s*{name}\b', core):
            if not first < use.start() < past:
                yield f'ContourSolver.cpp:{core.count(chr(10), 0, use.start()) + 1}: {name} outside {owner}'
    name = 'PlaceSolvedBoundaries'
    declared, _, _ = function_definition(core, name)
    owners = [function_definition(core, function)[1:] for function in
              ('SolveContours', 'SaveBlockedMacroReach', 'CloseAndFillTerrain')]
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
    r'ChooseTrailArt|PavePathLayout|ApproachRows|FitAnchoredRegion|StagePathFootprints)\b')


def check_retired(path, source):
    match = RETIRED.search(str(path)) or RETIRED.search(source)
    if match:
        raise AssertionError(f'{path}: retired transportation code {match.group()}')


def verify_curve_architecture():
    root = Path(__file__).resolve().parents[1]
    project_path = root / 'NewGenerator.vcxproj'
    check_retired(project_path.name, project_path.read_text(encoding='utf-8-sig'))
    for path in root.rglob('*'):
        if 'Tests' not in path.parts and path.suffix in ('.h', '.inl', '.cpp', '.hpp'):
            check_retired(path.name, code_only(path.read_text(encoding='utf-8-sig')))
    for path, code in [('Unused.cpp', 'SolveNativeCurve();'), ('Private.h', 'FitArm();'),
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
    for header in root.rglob('*.h'):
        if 'Tests' not in header.parts:
            check_header(header, code_only(header.read_text(encoding='utf-8-sig')))
    for bypass in ('catalog.Entering(port, family)', 'TerrainGeneration::SolveContours()'):
        try:
            check_header('Counterexample.h', 'inline void wrapper() { ' + bypass + '; }')
        except AssertionError:
            continue
        raise AssertionError(f'Header bypass escaped detection: {bypass}')
    problems = list(violations(sources, main))
    if problems:
        raise AssertionError('\n'.join(problems))

    # Exercise the rejection paths without editing the workspace.
    bypass = sources | {'Regression.cpp': 'void FitOneTerrain() { catalog.Entering(port, family); }'}
    if not list(violations(bypass, main)):
        raise AssertionError('A second native traversal escaped the architecture check')
    core = sources['ContourSolver.cpp']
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
    exchange = core + '\nvoid PlanClearance() { curve.ReconnectWindow(work, window, first, past, false, seed); }\n'
    if not list(paving_phase_violations(sources | {'ContourSolver.cpp': exchange}, main)):
        raise AssertionError('A local reconnection outside native paving escaped the phase check')


def compiler_environment():
    if os.name != 'nt':
        raise RuntimeError('Curve architecture compiler checks require MSVC on Windows.')
    env = os.environ.copy()
    if not shutil.which('cl.exe') or not env.get('INCLUDE'):
        installer = Path(env.get('ProgramFiles(x86)', r'C:\Program Files (x86)'))
        vswhere = installer / 'Microsoft Visual Studio/Installer/vswhere.exe'
        if not vswhere.is_file():
            raise RuntimeError('MSVC not found. Run from a Visual Studio Developer PowerShell.')
        install = subprocess.check_output([
            vswhere, '-latest', '-products', '*', '-requires', 'Microsoft.VisualStudio.Component.VC.Tools.x86.x64',
            '-property', 'installationPath', '-utf8',
        ], encoding='utf-8', timeout=15).strip()
        vcvars = Path(install) / 'VC/Auxiliary/Build/vcvarsall.bat'
        if not vcvars.is_file():
            raise RuntimeError('Visual Studio C++ x86 tools not found. Run from a configured MSVC Developer PowerShell.')
        env['CURVE_ARCHITECTURE_VCVARS'] = str(vcvars)
        setup = subprocess.check_output(
            'cmd.exe /d /s /u /c "call "%CURVE_ARCHITECTURE_VCVARS%" x86 >nul && set PATH && set INCLUDE && set LIB"',
            env=env, encoding='utf-16-le', timeout=30,
        )
        for line in setup.splitlines():
            key, separator, value = line.partition('=')
            if separator and key.upper() in ('PATH', 'INCLUDE', 'LIB'):
                env[key.upper()] = value
    compiler = shutil.which('cl.exe', path=env.get('PATH'))
    if not compiler or not env.get('INCLUDE'):
        raise RuntimeError('Could not prepare the MSVC compiler and standard library include paths.')
    env.pop('CL', None)
    env.pop('_CL_', None)
    return compiler, env


def verify_compiler_contracts():
    root = Path(__file__).resolve().parents[1]
    compiler, env = compiler_environment()
    command = [compiler, '/nologo', '/Zs', '/std:c++20', '/permissive-', '/EHsc', '/utf-8',
               '/diagnostics:classic', '/I.']

    def compile_sources(*sources):
        return subprocess.run([*command, *sources], cwd=root, env=env, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, encoding=locale.getpreferredencoding(False),
                              errors='replace', timeout=60)

    positive = compile_sources('Main.cpp', 'Tests/CurveArchitectureContracts.cpp', 'TerrainRules/BoundaryWindows.cpp')
    if positive.returncode:
        raise AssertionError(f'The legal curve solver interfaces failed to compile:\n{positive.stdout}')
    print('PASS MSVC legal curve solver interfaces')

    with tempfile.TemporaryDirectory(prefix='curve-architecture-') as directory:
        for name, parameters, expression, code, symbol in FORBIDDEN_EXPRESSIONS:
            source = Path(directory) / f'{name}.cpp'
            prologue = ('#include "TerrainRules/BoundaryWindows.h"\n'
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
