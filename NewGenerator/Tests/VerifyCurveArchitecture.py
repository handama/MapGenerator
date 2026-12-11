"""Check the curve solver boundary in the independent generator build sources."""

import re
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
    'SolveContours': ('ContourSolver.cpp', ('Main.cpp', 'Generate')),
    'DraftPavingBoundaries': ('ContourSolver.cpp', ('ContourSolver.cpp', 'SolveContours')),
    'SolveNativeBoundaries': ('ContourSolver.cpp', ('ContourSolver.cpp', 'SolveContours')),
    'DescribeCurveApproaches': ('ContourSolver.cpp', ('ContourSolver.cpp', 'SolveNativeBoundaries')),
    'FitBoundaryWindows': ('TerrainRules/BoundaryWindows.cpp', ('ContourSolver.cpp', 'SolveContours')),
    'TraceNativeRegionBoundaries': ('TerrainRules/BoundaryWindows.cpp', ('ContourSolver.cpp', 'SolveContours')),
    'FillBoundarySurface': ('TerrainRules/BoundaryWindows.cpp', ('ContourSolver.cpp', 'SolveContours')),
    'UseFilledLevels': ('HeightField.cpp', ('TerrainRules/BoundaryWindows.cpp', 'FillBoundarySurface')),
    'PaintShoreBeach': ('TerrainRules/ShoreBeach.cpp', ('ContourSolver.cpp', 'SolveContours')),
    'SaveBlockedMacroReach': ('ContourSolver.cpp', ('ContourSolver.cpp', 'SolveContours')),
}


def code_only(text):
    return CPP_TEXT.sub(lambda match: ''.join('\n' if char == '\n' else ' ' for char in match[0]), text)


def function_definition(source, name):
    signature = re.search(rf'\b{name}\s*\([^;{{}}]*\)\s*(?:const\s*)?\{{', source)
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
    phase = re.search(r'\bstage\s*=\s*"solve-contours"\s*;', main_text)
    if phase is None:
        yield 'Main.cpp: missing solve-contours stage'
        return
    next_phase = re.search(r'\bstage\s*=', sources['Main.cpp'][phase.end():])
    if next_phase is None:
        yield 'Main.cpp: missing stage after solve-contours'
        return
    phase_end = phase.end() + next_phase.start()
    for name, (definition, (caller, function)) in PAVING_CALLERS.items():
        declared, _, _ = function_definition(sources[definition], name)
        _, first, past = function_definition(sources[caller], function)
        if name == 'SolveContours':
            first, past = max(first, phase.end()), min(past, phase_end)
        allowed = 0
        for path, code in sources.items():
            for use in re.finditer(rf'\b{name}\b', code):
                if path == definition and use.start() == declared:
                    continue
                if path == caller and first < use.start() < past:
                    allowed += 1
                    continue
                yield f'{path}:{code.count(chr(10), 0, use.start()) + 1}: {name} outside the paving stage'
        if allowed != 1:
            yield f'{caller}: {name} must have one call in its owning stage'
    core = sources['ContourSolver.cpp']
    for name, owner in (('Pave', 'SolveNativeBoundaries'), ('CollectFixedPortSeats', 'SolveNativeBoundaries'),
                        ('PrepareCourse', 'DraftPavingBoundaries'),
                        ('TryWindow', 'SolveContours'), ('ReconnectWindow', 'Pave')):
        _, first, past = function_definition(core, owner)
        for use in re.finditer(rf'(?:\.|->)\s*{name}\b', core):
            if not first < use.start() < past:
                yield f'ContourSolver.cpp:{core.count(chr(10), 0, use.start()) + 1}: {name} outside {owner}'
    for name in ('PaintFilledRegions', 'PlaceSolvedBoundaries', 'PlaceFixedTerrain'):
        declared, _, _ = function_definition(core, name)
        owners = [function_definition(core, function)[1:] for function in ('SolveContours', 'SaveBlockedMacroReach')]
        for path, code in sources.items():
            for use in re.finditer(rf'\b{name}\b', code):
                if path != 'ContourSolver.cpp' or (use.start() != declared
                    and not any(first < use.start() < past for first,past in owners)):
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
    for module, name in ((core_file, 'FixedFrameSupportsEdge'), (core_file, 'SolveNativeBoundaries'),
                         ('TerrainRules/BoundaryWindows.cpp', 'TrySpan'), ('TerrainRules/BoundaryWindows.cpp', 'TraceNativeArc'),
                         ('TerrainRules/BoundaryWindows.cpp', 'NativeBoundarySupports')):
        code = sources[module]
        _, first, past = function_definition(code, name)
        for lookup in SURFACE_INPUT.finditer(code, first, past):
            yield f'{module}:{code.count(chr(10), 0, lookup.start()) + 1}: surface lookup in {name}'
    closing = core.find('FillBoundarySurface(surface,actual,')
    geometry = core.find('FitBoundaryWindows(surface,')
    macro = core.find('FindNativeMacroReach(rules,placements)')
    native_faces = core.find('TraceNativeRegionBoundaries(surface,')
    painting = core.find('PaintFilledRegions(surface,')
    fixed = core.find('PlaceFixedTerrain(fixed,completed)')
    if not 0 < geometry < macro < native_faces < closing < painting < fixed:
        yield f'{core_file}: check native macro reaches, fill from actual native faces, then place fixed terrain'


def verify_curve_architecture():
    root = Path(__file__).resolve().parents[1]
    project = ET.parse(root / 'NewGenerator.vcxproj')
    modules = [item.attrib['Include'].replace('\\', '/') for item in project.findall('.//{*}ClCompile')
               if 'Include' in item.attrib]
    raw = {name: (root / name).read_text(encoding='utf-8-sig') for name in modules}
    sources = {name: code_only(code) for name, code in raw.items()}
    main = raw['Main.cpp']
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
    planning = main.replace('stage="plan-water-bridges";', 'stage="plan-water-bridges"; SolveContours();', 1)
    if not list(paving_phase_violations(sources | {'Main.cpp': code_only(planning)}, planning)):
        raise AssertionError('An early call from the generation entry escaped the phase check')
    early_levels = sources | {'Regression.cpp': 'void PlanStructures() { ground.UseFilledLevels(grid); }'}
    if not list(paving_phase_violations(early_levels, main)):
        raise AssertionError('An early filled elevation grid escaped the phase check')
    proof = core + '\nvoid VerifyInsertionSeats() { SolveNativeBoundaries(); }\n'
    if not list(paving_phase_violations(sources | {'ContourSolver.cpp': proof}, main)):
        raise AssertionError('A paving helper called outside the paving stage escaped the phase check')
    exchange = core + '\nvoid PlanClearance() { curve.ReconnectWindow(work, window, first, past, false, seed); }\n'
    if not list(paving_phase_violations(sources | {'ContourSolver.cpp': exchange}, main)):
        raise AssertionError('A local reconnection outside native paving escaped the phase check')


if __name__ == '__main__':
    verify_curve_architecture()
    print('PASS shared curve architecture and paving stage (including early paving counterexamples)')
