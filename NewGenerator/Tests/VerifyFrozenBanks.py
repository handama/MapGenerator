"""Replay immutable terrain and existing bridges, without regenerating their scenery.

Only the fixture source is injected into Generate. Its occupied cells are
constraints at planning time. The unchanged substrate is installed at commit.
The real CLI owns all stop stamps, ordinary paving, export and readback.
"""
import argparse
import json
from pathlib import Path

from VerifyBoundaryFill import state
from VerifyDryCliffs import require,run,inside_local_size,local_bounds,check_output,theater_tiles
from VerifyGroundBridges import decode_spans,read_map,position,distance
from VerifyJunctions import native_catalog
from VerifyPathCurves import check_published,instrumented_cli
from VerifyPathEnds import terminal_ports
from VerifyWater import table


FIXTURE = Path(__file__).resolve().parents[2]/'Tests/Fixtures/TrailRhythmBridgeCliff/167676062-regions.state'


def frozen_cli(args):
    source = (Path(__file__).resolve().parents[1]/'Main.cpp').read_text(encoding='utf-8')
    def after(marker,body):
        nonlocal source
        require(source.count(marker)==1,marker)
        source=source.replace(marker,marker+body)
    water='!water.regions.empty(),'
    require(source.count(water)==1,'missing rule selection for imported water')
    source=source.replace(water,'true,')
    after('    PathBridges pathBridges;',r"""
    std::ifstream input(settings.out.parent_path()/"existing.state");
    int w,h,base;
    if (!(input>>w>>h>>base) || w!=ground.Width() || h!=ground.Height()) throw std::logic_error("fixture size");
    std::vector<MapCell> frozen(ground.Extent()*ground.Extent());
    std::vector<int> open(frozen.size(),MapDomain::Outside);
    int x,y,tile,sub,z,slope,lock,mark,type,frame;
    while (input>>x>>y>>tile>>sub>>z>>slope>>lock>>mark>>type>>frame) {
        const auto i=ground.Index({x,y});
        frozen[i]={tile,std::uint8_t(sub),std::uint8_t(z),std::uint8_t(slope),std::uint8_t(type),std::uint8_t(frame)};
        if (rules.IsFlatGround(tile,sub) && !slope) open[i]=z;
        if (const auto* shape=rules.DecodeShape(tile); shape && shape->family==BoundaryFamily::Shore)
            for (const auto& f : shape->frames) if (f.subTile==sub) open[i]=LocalWalkGraph::FrameLevel(f,z-f.elevation);
    }
    const auto inherited=ReadBridgeSpans(ground,rules,frozen);
    PathBridges existing;
    LocalWalkGraph original(ground,open,{});
    for (const auto& span : inherited) {
        existing.spans.push_back({span,span.Passage(),{},0,true});
        for (int row : {0,span.Length()}) {
            try { CheckLanding(span.Landing(row),ground,rules,frozen); }
            catch (const std::runtime_error& error) { std::cout<<"unavailable direct "<<error.what()<<'\n'; }
        }
    }
""")
    after('        recordUnfilled("road-plan-unfilled.state");',r"""
        for (auto& crossing : existing.spans) {
            const auto& span=crossing.span;
            const auto request=std::ranges::find_if(path->AccessRequests(),[&](const auto& goal) {
                const auto line=goal.Guide();
                return std::ranges::find(line,span.first)!=line.end() && std::ranges::find(line,span.last)!=line.end();
            });
            if (request==path->AccessRequests().end()) throw std::runtime_error("missing crossing demand");
            path->BindAccess(request->Id(),crossing,original,rules);
        }
        if (snapshots) existing.Save(settings.stages/"planned-ground-bridges.tsv");
""")
    after('        path->Confirm(ground);',r"""
        if (snapshots) existing.Save(settings.stages/"confirmed-ground-bridges.tsv");
""")
    after('    mapCells=std::move(paving.cells);',r"""
    for (std::size_t i=0; i<frozen.size(); ++i) {
        if (mapCells[i].tile) {
            if (frozen[i].tile || frozen[i].elevation || frozen[i].slope || frozen[i].overlay!=255)
                throw std::runtime_error("fixed stamp overwrote the fixture");
        } else mapCells[i]=frozen[i];
    }
""")
    return instrumented_cli(args.out/'fixture',args.cli,'Main.cpp',source)


def run_frozen(args):
    cli=frozen_cli(args)
    lines=FIXTURE.read_text(encoding='ascii').splitlines()
    cells={r[:2]:r[2:] for r in (tuple(map(int,t.split())) for t in lines[1:])}
    original={p:v[6:] for p,v in cells.items() if v[6]!=-1}
    # Keep the full source for the negative. The positive loses only the
    # overlay of the span whose landing leaves the current playable diamond.
    bounds=(100,(3,5,94,139))
    outside=[]
    for (a,b),deck,first,last in decode_spans(original,True):
        dx,dy=int(a[0]==b[0]),int(a[1]==b[1])
        bad=[(x+k*dx,y+k*dy) for x,y in (first,last) for k in (-1,0,1)
             if not inside_local_size((x+k*dx,y+k*dy),0,0,bounds)]
        if bad: outside.append((bad,deck))
    (bad,omitted),=outside
    require(bad==[(28,82)],'wrong original outside landing')
    for name in ('outside','outside-goal','before','inside'):
        negative = name=='outside'
        d=args.out/name
        d.mkdir(parents=True)
        keep=original if negative else {p:v for p,v in original.items() if p not in omitted}
        source=d/'existing.state'
        if negative:
            source.write_bytes(FIXTURE.read_bytes())
        else:
            source.write_text(lines[0]+'\n'+''.join(' '.join(map(str,(*p,*v[:6],*keep.get(p,(-1,0)))))+'\n'
                              for p,v in cells.items()),encoding='ascii')
        command=[cli,'--ini',args.ini,'--tiles',args.tiles,'--width','100','--height','150',
                 '--seed','167676062','--water','0','--cliffs','0','--roads','0','--highways','0']
        goals=[((45,123,2,0),(93,123,6,0),(0,)),((125,75,4,0),(125,108,0,0),(1,)),
               ((141,74,2,0),(180,74,6,0) if name=='outside-goal' else (165,85,0,0),(0,1))]
        excluded=''.join(f'exclude {x} {y}\n' for (x,y),v in cells.items() if any(v[:4]) or v[6]!=-1)
        for i,(start,finish,served) in enumerate(goals):
            if name=='before': served=()
            demand=d/f'goal{i}.txt'
            demand.write_text(''.join(' '.join(map(str,end))+'\n' for end in (start,finish))
                              +''.join(f'stop {k} destination-{i}-{k}\n' for k in served)+excluded,encoding='ascii')
            command+=['--access-demand',demand]
        result=run(command+['--out',d/'map.yrm','--stages',d])
        (d/'generate.log').write_text(result.stdout,encoding='utf-8')
        print(d.name,result.stdout[:700],flush=True)
        if negative:
            require(result.returncode and 'missing bridge landing at (28,82)' in result.stdout
                    and not (d/'map.yrm').exists(),'lost invalid original bridge')
            continue
        if name=='outside-goal':
            require(result.returncode and 'expected two in-map terminals' in result.stdout and not (d/'map.yrm').exists(),
                    'invalid external target accepted')
            continue
        require(not result.returncode and result.stdout.count('unavailable direct')==5,'wrong original blocked bank count')
        checked=check_output(args,d/'map.yrm',d/'audit.json')
        print('Full historical audit:',checked.stdout[-170:],flush=True)
        if name=='before':
            require(state(d/'roads.state')=={p:v[:4] for p,v in cells.items()},'input changed before service')
            continue
        verify_frozen(args,d,cells,keep)
        repeat=d/'repeated.yrm'
        rerun=run(command+['--out',repeat])
        require(not rerun.returncode and repeat.read_bytes()==(d/'map.yrm').read_bytes(),'snapshots changed YRM')
        print('PASS same YRM without snapshots',flush=True)
        # Keep the full-map gate separate. A positive seam test cannot
        # authorize the original terrain for publication.
        check_published(args,d,command,result)


def verify_frozen(args,d,cells,keep):
    roads,overlays=read_map(d)
    require(overlays==keep,'changed an original deck')
    require(all(roads[p]==v[:4] for p,v in cells.items() if any(v[:4])),'changed frozen frame')
    require((d/'planned-ground-bridges.tsv').read_bytes()==(d/'confirmed-ground-bridges.tsv').read_bytes(),
            'old bridge moved')
    before=json.loads((d.parent/'before'/'audit.json').read_text())
    after=json.loads((d/'audit.json').read_text())
    require(before['issues']==after['issues'] and before['hard_errors']==after['hard_errors'],
            'changed an issue on the historical terrain')
    shore=set(theater_tiles(args.ini,'ShorePieces'))|set(theater_tiles(args.ini,'WaterSet'))
    surface={p:v[:4] for p,v in cells.items() if v[0] in shore}
    require(all(roads[p]==v for p,v in surface.items()),'modified historic shore')
    require(set(roads)==set(cells),'changed map diamond')
    old={p:v[:4] for p,v in cells.items()}
    stamps=table(d/'path-stops.tsv')
    owners=table(d/'path-owners.tsv')
    stops={position(r) for r in stamps}
    paved={position(r) for r in owners}
    require(len(stops|paved)==len(owners)+len(stamps) and {p for p,v in old.items() if v!=roads[p]}==stops|paved,
            'extra surface writes')
    require(all(roads[position(r)][:2]==(int(r['tile']),int(r['subtile'])) for r in stamps+owners),
            'unaccounted native write')
    accepted=[r for r in table(d/'native-selection.tsv') if r['event']=='accept']
    placed=table(d/'native-path.tsv')
    readback=table(d/'readback-path.tsv')
    def keys(rows,name):
        return [(r['section'],r[name],r['origin-x'],r['origin-y']) for r in rows]
    require(keys(accepted,'shape')==keys(placed,'shape') and keys(placed,'tile')==keys(readback,'tile'),
            'ordinary selection and published frames differ')
    require(all(r['stage']=='pave-roads' for r in accepted),'early ordinary selection')
    require(not (d/'path-mouths.tsv').exists() and len({r['network'] for r in table(d/'path-components.tsv')})==2,
            'virtual connection across the gap')
    require(all((d/('confirmed-'+name)).read_bytes()==(d/name).read_bytes()
                for name in ('path-stops.tsv','path-sections.tsv','path-nodes.tsv')),'moved service endpoints')
    bounds=local_bounds(d)
    flat_tiles=set(theater_tiles(args.ini,'ClearToGreenLAT'))|set(theater_tiles(args.ini,'GreenTile'))|{0}
    flat={p for p,v in roads.items() if (v[0] in flat_tiles or p in paved or p in stops)
          and v[2:]==(0,0) and inside_local_size(p,0,0,bounds)}
    native=terminal_ports(args.ini,True)
    catalog=native_catalog(args.ini,args.tiles,('DirtRoadStraight','DirtRoadCurve'))
    nodes={r['node']:position(r) for r in table(d/'path-nodes.tsv')}
    caps={r['node'] for r in table(d/'confirmed-stop-permits.tsv') if r['reason']=='bank-service'}
    require(len(caps)==2,'frozen input did not produce both reachable caps')
    links=table(d/'confirmed-ground-bridges.tsv')
    banks={}
    for (start,finish),deck,first,last in decode_spans(overlays,True):
        link,=[r for r in links if (int(r['first-x']),int(r['first-y']))==start]
        for p,q,col in [(start,first,'first-service'),(finish,last,'last-service')]:
            if link[col]=='nearby': banks[p]=q
    require(len(banks)==len(caps),'missing service assignment')
    for i in sorted(caps):
        x,y=nodes[i]
        tile,sub,_,_=roads[x,y]
        width,frames=catalog(tile)
        ax,ay,facing=native[tile]
        require((sub%width,sub//width)==(ax,ay),'wrong native terminal anchor')
        stamp={position(r) for r in stamps if r['node']==i}
        require(len(stamp)==len(frames),'missing cap frame')
        dx,dy=((0,-1),(1,0),(0,1),(-1,0))[facing//2]
        require(facing%2==0 and (x+dx,y+dy) in paved,'stop does not face the approach')
        end,=[p for p,land in banks.items() if (p[0]+dx,p[1]+dy)==land and (x-p[0])*dy==(y-p[1])*dx]
        gap=min((u-end[0])*dx+(v-end[1])*dy for u,v in stamp)-1
        travel=distance(flat-keep.keys(),{},banks.pop(end),(x,y))
        require(1<=gap<=4 and travel>=0,'inaccessible original bank stop')
        print('PASS cap',i,(x,y),'open rows',gap,'walk',travel,flush=True)
    print('PASS historic service only:',len(surface),'shore/water cells;',len(keep),'deck frames;',
          len(stops),'fixed and',len(paved),'ordinary cells; all historical issues identical',flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ('cli','ini','tiles','checker','out'):
        parser.add_argument('--'+key,type=Path,required=True)
    run_frozen(parser.parse_args())
