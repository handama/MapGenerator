"""Regression checks for the 2026-12-24 batch repairs and review follow-ups.

Default mode checks source contracts that guard against reintroducing the
reviewed defects. Pass --run-cases to replay representative frozen cases
against a built NewGeneratorCli.exe and run the independent audits.
"""
import argparse
import concurrent.futures
import json
import pathlib
import re
import subprocess
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parents[2]
SRC = ROOT / 'NewGenerator'


def function_body(text, signature):
    start = text.index(signature)
    paren = text.index('(', start)
    depth_p = 0
    close_p = paren
    for pos in range(paren, len(text)):
        if text[pos] == '(':
            depth_p += 1
        elif text[pos] == ')':
            depth_p -= 1
            if depth_p == 0:
                close_p = pos
                break
    brace = text.index('{', close_p)
    depth = 0
    for pos in range(brace, len(text)):
        if text[pos] == '{':
            depth += 1
        elif text[pos] == '}':
            depth -= 1
            if depth == 0:
                return text[start:pos + 1]
    raise AssertionError(f'unclosed function {signature}')


def check_contracts():
    solver = (SRC / 'ContourSolver.cpp').read_text(encoding='utf-8')
    regional = (SRC / 'RegionalPlan.cpp').read_text(encoding='utf-8')
    symmetry = (SRC / 'Symmetry.cpp').read_text(encoding='utf-8')
    edit = (SRC / 'ContourEdit.cpp').read_text(encoding='utf-8')
    windows = (SRC / 'TerrainRules/BoundaryWindows.cpp').read_text(encoding='utf-8')

    assert 'ranked.emplace_back(-near' not in solver, 'projection failure ranking must use positive distance'
    assert 'ranked.emplace_back(near,at)' in solver
    select = function_body(solver, 'TerrainCurve::Selection TerrainCurve::SelectTiles(')
    assert 'bool entryCutsOnly=true;' in select, 'history must not disable entryCutsOnly at start'
    # A proved inlet obstruction can release the preceding joint. A
    # joint two-ended barrier must leave an exit move available. Without
    # a proof the historical rule remains local to cuts from this solve.
    assert re.search(r'selection\.cutAtEntry=barrier==Barrier::Entry \|\|\s*'
                     r'\(barrier==Barrier::None && entryCutsOnly && !walkCuts\.empty\(\)\);', select)
    assert 'if (failures(3) && !failures(0))' in select
    assert 'barrier=failures(1) ? Barrier::Entry : Barrier::Pair;' in select
    assert select.index('if (complete())') < select.index('if (fixedPair && !testedBarrier')
    assert 'mandatoryBlocks(departures,firstCells)' in select
    assert 'mandatoryBlocks(arrivals,lastCells)' in select
    assert re.search(r'updatePressure=.*?if \(p\.parent\).*?catalog\.Shape\(p\.step\.shape\)', select, re.S), \
        'updatePressure must skip root prefixes (step.shape is NoBoundaryPiece)'
    prefilled = select.index('knownOutlineCuts')
    heap = select.index('std::make_heap(choices.begin(),choices.end(),worse);', prefilled)
    assert prefilled < heap < select.index('const auto complete=', prefilled), \
        'choices heap must be rebuilt after preloading shared footprints'
    assert 'knownOutlineCuts' in solver and 'outlineCut' in solver
    window_solve = function_body(solver, 'TerrainCurve::PavingWindowOutcome TerrainCurve::SolvePavingWindow(')
    assert 'ranked.emplace_back(near,at)' in window_solve and 'outlineCut.push_back(at)' in window_solve
    attempt = function_body(solver, 'const auto attempt = [&](std::size_t start,std::size_t next,')
    assert 'SolvePavingWindow(work,request,seed)' in attempt, 'main window must use the shared paving entry'
    assert 'request.retained.vertices.contains(guide.back().End())' in attempt
    assert 'request.window.exit=cut.exit;' in attempt and 'cut.guide.begin()' in attempt
    exchange = function_body(solver, 'const auto exchangeWindow=[&](')
    assert 'next==arcs && contour.closed && ports_.empty()' in exchange
    assert 'prefix.window.first==firstPiece' in exchange and 'prefix.window.past<piecesBefore' in exchange
    assert 'attempt(start,next,crossSeam ? &prefix : nullptr)' in exchange
    reconnect = function_body(solver, 'std::optional<ReconnectedArc> TerrainCurve::ReconnectWindow(')
    assert 'SolvePavingWindow(work,request,seed)' in reconnect, 'reconnect window must use the shared paving entry'
    assert 'SelectTiles(work,request.window.entry' in window_solve
    for marker in ('NG_FREEZE_WINDOW', 'NG_REPLAY_WINDOW', 'PavingStateDigest(work)', 'EncodePavingRequest(',
                   'EncodePavingOutcome(', 'DecodePavingRequest('):
        assert marker in window_solve, f'frozen window entry must keep {marker}'
    assert 'stateSame && outcomeSame' in window_solve, 'replay must compare state digest and outcome'

    sections = function_body(regional, 'void RegionalPlan::PlanSections(')
    coast_call = sections.index('contacts.coast(')
    tail = sections[coast_call:]
    rollback = tail.index('rollbackCoast(); continue;')
    valid_check = tail.index('if (!valid || paths.size()')
    assert sections.index('const WaterPlan waterBeforeCoast=water;') < coast_call
    assert rollback < valid_check, 'coast failure continues must roll back water state'
    assert 'rollbackCoast(); continue; }' in tail[valid_check:valid_check + 100]
    assert 'if (!contained) return {};' in function_body(regional, 'static std::vector<Contour> PairedFlank(')
    assert 'adjacent!=1' in regional, 'river mouth fallback bay must be unique'

    assert 'centres[i].radius/3.' in function_body(symmetry, 'std::vector<std::size_t> MapSymmetry::RimPeers(')

    fallback = edit[edit.index('// `first` and `last` are in the current (already de-seamed) frame.'):]
    fallback = fallback[:fallback.index('if (changed) break;')]
    assert 'reach.first' not in fallback and 'windowFirst' not in fallback
    assert 'for (int depth : {4,7,10})' in fallback and ',33)' not in fallback

    assert 'chainBlocks' not in windows and 'pushChain' not in windows, 'legacy chain block cache removed'
    trace = function_body(windows, 'static std::vector<RimEdge> TraceGuide(const std::set<Point>& entries')
    assert 'struct TraceNode { int parent; Point start,end; RimEdge edge; int depth=0; int ckpt=-1; };' in trace
    assert 'std::vector<TraceNode> traceNodes{{ -1,{}, {},{} }};' in trace
    assert ('constexpr std::size_t initialPool=4096;' in trace
            and trace.count('traceNodes.reserve(') == 1
            and 'traceNodes.reserve(initialPool);' in trace), 'trace parent pool must start at 4096 nodes'
    assert ('if (deferredBound && traceNodes.size()>=initialPool)' in trace
            and 'if (!measureContacts()) return disconnected(traceNodes.size());' in trace
            and 'pending.emplace(revised,length,state,node);' in trace), 'reuse the existing frontier for priced contacts'
    assert 'const std::size_t nodeCap=nodeLimit;' in trace and 'nodeLimit=1500000' in trace and 'nodeCapHit=true' in trace
    assert 'if (traceNodes.size()>=nodeCap) { nodeCapHit=true; return; }' in trace, 'node cap belongs at node creation'
    assert 'if (traceNodes.size()>=nodeCap) { nodeCapHit=true; break; }' not in trace, 'queued terminals must still be inspected after the cap'
    assert 'if (capped) *capped=nodeCapHit;' in trace
    assert 'const bool hasArrival=traceNodes[node].parent>=0;' in trace, 'root has no arrival edge'
    assert 'const bool closes=' in trace and 'traceNodes[id].start==state.point' in trace, 'closed loop may return to seed once on its last edge'
    assert 'found->second.cost!=length || found->second.node!=node' in trace, 'stale heap entries must be skipped'
    assert 'if (n.end==next) return true;' in trace and 'n.depth%checkpointStride==0' in trace, 'repeats walks immutable ancestry through checkpoints'
    assert 'repeats(node,to.point)' in trace
    assert '_dupenv_s(&diag,&diagLength,"NG_TRACE_DIAG")' in trace and 'TRACEGUIDE-DIAG' in trace

    connections = (SRC / 'CurveConnections.cpp').read_text(encoding='utf-8')
    assert 'searchCapped ? "native curve search capped before a passage was found"' in connections
    insertions = (SRC / 'Tests/CurveInsertions.cpp').read_text(encoding='utf-8')
    assert 'CheckTraceGuideLoops();' in insertions, 'TraceGuide behavioral tests must run in CurveInsertions'


def run_case(label, args, out_dir, cli, ini, tiles, fa2, game, max_seconds):
    dest = (out_dir / label).resolve()
    dest.mkdir(parents=True, exist_ok=True)
    stages = (dest / 'stages').resolve()
    cmd = [str(cli), '--ini', str(ini), '--tiles', str(tiles), '--out', str(dest / 'map.yrm'),
           '--stages', str(stages), '--fa2-root', str(fa2), '--game-root', str(game)]
    cmd += [] if '--progress' in args else ['--progress']
    cmd += args
    t0 = time.perf_counter()
    with (dest / 'run.log').open('wb') as handle:
        proc = subprocess.run(cmd, cwd=str(cli.parent), stdout=handle, stderr=subprocess.STDOUT,
                              timeout=max_seconds + 60)
    wall = time.perf_counter() - t0
    text = (dest / 'run.log').read_text(encoding='utf-8', errors='replace')
    m = re.search(r'^(?:RESULT )?ok .*$', text, re.M) or re.search(r'^RESULT failed .*$', text, re.M)
    result = m.group(0) if m else 'NO_RESULT'
    ok = proc.returncode == 0 and re.match(r'^(?:RESULT )?ok\b', result) is not None
    audits = {}
    if ok:
        scripts = [
            ('VerifyBoundaryFill', ['NewGenerator/Tests/VerifyBoundaryFill.py', '--ini', str(ini), '--tiles', str(tiles), str(stages)]),
            ('VerifyPavedTopology', ['NewGenerator/Tests/VerifyPavedTopology.py', str(stages)]),
            ('VerifyOrdinarySurface', ['NewGenerator/Tests/VerifyOrdinarySurface.py', '--ini', str(ini), '--tiles', str(tiles), str(stages)]),
        ]
        for name, script_args in scripts:
            p = subprocess.run([sys.executable, '-B', '-X', 'utf8', str(ROOT / script_args[0])] + script_args[1:],
                               cwd=str(ROOT), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=300)
            audits[name] = p.returncode == 0
    passed = ok and all(audits.values()) and wall <= max_seconds
    return {'label': label, 'ok': passed, 'wall': round(wall, 2), 'result': result, 'audits': audits}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-cases', action='store_true')
    parser.add_argument('--run-behavior', action='store_true',
                        help='compile and run CurveInsertions and CurveAvoidance C++ behavioral tests')
    parser.add_argument('--cli', type=pathlib.Path, default=ROOT / 'Release/NewGeneratorCli.exe')
    parser.add_argument('--out', type=pathlib.Path, default=ROOT / 'Release/Batch20261224Fix/regression-cases')
    parser.add_argument('--only', nargs='*', default=[])
    args = parser.parse_args()
    check_contracts()
    print('source contracts OK')
    if args.run_behavior:
        behavior_out = (args.out / 'behavior').resolve()
        p = subprocess.run([sys.executable, '-B', '-X', 'utf8',
                            str(SRC / 'Tests/VerifyCurveAvoidance.py'), '--out', str(behavior_out)],
                           cwd=str(ROOT))
        if p.returncode:
            raise SystemExit(p.returncode)
    if not args.run_cases:
        return

    ini = ROOT / '相关INI/temperatmd.ini'
    tiles = ROOT.parent / 'Release/MapGenerator-master/Tile资源/温和'
    fa2 = ROOT.parent / 'Release'
    game = pathlib.Path(r'E:\YURI\地编\库图佐夫')
    if not game.exists():
        game = fa2
    cases = [
        ('econ-floor-0003', ['--user-seed', '1909076034', '--width', '200', '--height', '200', '--land', 'continent',
         '--theater', 'temperate', '--water', '69', '--cliffs', '100', '--connectivity', '49', '--veg', '44',
         '--ore', '50', '--slopes', '59', '--roads', '97', '--highways', '46', '--surface-density', '75',
         '--wetness', '29', '--terrain-wave', '70', '--tech', '1', '--players', '8', '--start-area', '800', '--symmetry'], 300),
        ('taper-0001', ['--user-seed', '2207351657', '--width', '200', '--height', '200', '--land', 'inland',
         '--theater', 'temperate', '--water', '32', '--cliffs', '100', '--connectivity', '60', '--veg', '16',
         '--ore', '50', '--slopes', '67', '--roads', '48', '--highways', '68', '--surface-density', '57',
         '--wetness', '61', '--terrain-wave', '15', '--tech', '1', '--players', '8', '--start-area', '800', '--symmetry'], 300),
        ('flank-0047', ['--user-seed', '1680354152', '--width', '200', '--height', '200', '--land', 'inland',
         '--theater', 'temperate', '--water', '59', '--cliffs', '100', '--connectivity', '71', '--veg', '77',
         '--ore', '50', '--slopes', '16', '--roads', '18', '--highways', '44', '--surface-density', '19',
         '--wetness', '25', '--terrain-wave', '83', '--tech', '1', '--players', '8', '--start-area', '800', '--symmetry'], 300),
        ('slow-0011', ['--user-seed', '2298561594', '--width', '200', '--height', '200', '--land', 'continent',
         '--theater', 'temperate', '--water', '44', '--cliffs', '100', '--connectivity', '83', '--veg', '59',
         '--ore', '50', '--slopes', '4', '--roads', '23', '--highways', '79', '--surface-density', '11',
         '--wetness', '22', '--terrain-wave', '11', '--tech', '1', '--players', '8', '--start-area', '800', '--symmetry'], 600),
    ]
    if args.only:
        cases = [c for c in cases if c[0] in args.only]
    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as ex:
        results = list(ex.map(lambda c: run_case(c[0], c[1], args.out, args.cli.resolve(), ini, tiles, fa2, game, c[2]), cases))
        memory_cases = []
        if not args.only or 'mem-1717271061' in args.only:
            memory_args = ['--width', '200', '--height', '200', '--land', 'inland', '--theater', 'temperate',
                           '--user-seed', '1717271061', '--symmetry', '--water', '4', '--cliffs', '100',
                           '--connectivity', '6', '--veg', '60', '--ore', '50', '--slopes', '35', '--roads', '48',
                           '--highways', '9', '--surface-density', '96', '--wetness', '44', '--terrain-wave', '68',
                           '--tech', '1', '--players', '8', '--start-area', '800']
            dest = (args.out / 'mem-1717271061').resolve()
            dest.mkdir(parents=True, exist_ok=True)
            cmd = [str(args.cli.resolve()), '--ini', str(ini), '--tiles', str(tiles), '--out', str(dest / 'map.yrm'),
                   '--stages', str(dest / 'stages'), '--fa2-root', str(fa2), '--game-root', str(game),
                   '--progress'] + memory_args
            t0 = time.perf_counter()
            with (dest / 'run.log').open('wb') as handle:
                proc = subprocess.run(cmd, cwd=str(args.cli.resolve().parent), stdout=handle,
                                      stderr=subprocess.STDOUT, timeout=300)
            wall = time.perf_counter() - t0
            text = (dest / 'run.log').read_text(encoding='utf-8', errors='replace')
            m = re.search(r'^(?:RESULT (?:ok|failed)|ok) .*$', text, re.M)
            result = m.group(0) if m else 'NO_RESULT'
            stable = 'bad allocation' not in text.lower() and result != 'NO_RESULT' and wall < 300
            memory_cases.append({'label': 'mem-1717271061', 'ok': stable, 'wall': round(wall, 2), 'result': result})
    results += memory_cases
    (args.out / 'summary.json').write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding='utf-8')
    for r in results:
        print(f"{r['label']} ok={r['ok']} wall={r['wall']}s :: {r['result'][:100]}")
    if not all(r['ok'] for r in results):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
