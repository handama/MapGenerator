"""Validate continuous trails, rapid branch separation and physical road corners."""
from pathlib import Path
import argparse
import datetime
import json
import re
import subprocess
import xml.etree.ElementTree as ET

from VerifyRoadNetworkDelivery import ROOT,digest,read

QA=ROOT/'MapGenerator/Release/RoadNetworkRefinementQA'


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--preflight',action='store_true');args=parser.parse_args()
    sources=json.loads((QA/'sources.sha256.json').read_text())
    assert all(digest(ROOT/p)==h for p,h in sources.items()),'Sources changed after validation'
    fixtures=json.loads((ROOT/'MapGenerator/Release/TrailsContourOreQA/fixtures-before.json').read_text())
    assert all(digest(ROOT/p)==h for p,h in fixtures.items()),'An existing frozen input changed'
    published=ROOT/'MapGenerator/Tests/Fixtures/RoadNetworkPublished'
    assert all(digest(published/p)==h for p,h in json.loads((published/'sources.json').read_text()).items())
    for name in ('Capture','Focused','Maps','Explore','Build','UnitTests','CheckerBuild','Standalone','Review'):
        assert int(read(QA/f'{name}.exit'))==0,name
    for name in ('Capture','Focused','Maps','Explore'):
        log=read(QA/f'{name}.log');assert 'Terrain tests: 0 failure(s)' in log and 'FAIL:' not in log,name
    capture=read(QA/'Capture.log');focused=read(QA/'Focused.log')
    for seed in (869380406,901317):
        assert f'ROAD-PUBLISHED-REPLAY seed={seed} capture=1 changed=0 hard=0' in capture
        assert re.search(rf'ROAD-PUBLISHED-REPLAY seed={seed} capture=0 changed=[1-9]\d* hard=0',focused)
    assert 'ROAD-JUNCTIONS examples=11 placements=46 intentional-open=35 hard=35' in focused
    assert 'ROAD-SPARSE-REPLAY before=0 negative=1 after=0 level=4' in focused
    assert len(re.findall(r'ROAD-SLOPE type=[0-4] .*hard=0',focused))==5
    assert not re.search(r'\berror (?:C|LNK|MSB)\d+',read(QA/'Build.log'),re.I)
    relief=re.findall(r'ROAD-NETWORK density=(\d+) components=(\d+)/(\d+) junctions=(\d+) longest=(\d+) slopes=(\d+) heights=(\d+)/(\d+) moved=(\d+) hard=(\d+)',focused)
    assert len(relief)==3
    for row in relief:
        d,before,after,junctions,longest,slopes,lo,hi,moved,hard=map(int,row)
        assert before==3 and after==1 and longest<=9 and hard==0
        assert (slopes==moved==0 and lo==hi) if d==0 else slopes>0 and moved>0 and hi>lo
    log=read(QA/'Maps.log')
    maps=re.findall(r'DIRT-ROAD-MAP seed=(\d+) roads=(\d+) road-slopes=(\d+) pillars=(\d+) lat-ms=(\d+) hard=(\d+)',log)
    assert len(maps)==4 and all(int(r[1])>0 and int(r[5])==0 for r in maps)
    networks=re.findall(r'ROAD-FINAL-NETWORK seed=(\d+) junctions=(\d+) components=(\d+) largest=(\d+)/(\d+) longest=(\d+)',log)
    assert len(networks)==4 and any(int(r[1])>0 for r in networks) and all(int(r[5])<=9 for r in networks)
    comparison=re.findall(r'ROAD-STYLE-COMPARE seed=(\d+) components=(\d+)/(\d+) short=(\d+)/(\d+) crowded=(\d+)/(\d+) cells=(\d+)/(\d+)',log)
    assert len(comparison)==4
    totals=[sum(int(r[i]) for r in comparison) for i in range(1,9)]
    assert totals[1]<totals[0] and totals[3]<totals[2] and totals[4]>0 and totals[5]==0 and totals[7]>=totals[6]*.75
    fresh=re.findall(r'QA-SEED index=(\d+) seed=(\d+) size=(\d+)x(\d+) ms=(\d+) hard=(\d+) overlap=(\d+) filler=(\d+) objects-in-water=(\d+)',read(QA/'Explore.log'))
    assert len(fresh)==4 and all(all(int(v)==0 for v in r[5:]) for r in fresh)
    states=json.loads((QA/'standalone-inputs.json').read_text());assert len(states)==9
    assert all(digest(ROOT/p)==h for p,h in states.items())
    reports=list((QA/'Standalone').glob('*.json'));assert len(reports)==9
    assert all(json.loads(read(p))['hard_errors']==0 for p in reports)
    review=json.loads((QA/'Review/sources.json').read_text());assert review['whole_maps']==3 and review['missing_assets']==[]
    assert all(digest(ROOT/r['path'])==r['sha256'] for r in review['sources'])
    assert len(list((QA/'Review').glob('map-*.png')))==3 and (QA/'Review/frozen-slope-fixes.png').exists()
    host=ET.fromstring(read(QA/'host-unit-tests.xml'));assert int(host.attrib['tests'])==31 and int(host.attrib['failures'])==int(host.attrib['errors'])==0
    assert not subprocess.run(['git','-C',str(ROOT/'FA2pp'),'status','--porcelain'],capture_output=True,check=True).stdout.strip()
    stage=ROOT/'Release/RMGTrailNetworkVerified'
    files={name:digest(stage/name).upper() for name in ('FA2sp.dll','FA2sp.pdb','FA2sp.UnitTest.dll','FA2sp.UnitTest.pdb')}
    assert digest(ROOT/'Supplementary/FA2sp.UnitTest.dll').upper()==files['FA2sp.UnitTest.dll']
    installation=None
    if not args.preflight:
        installation=json.loads(read(QA/'installation.json'))
        for item in installation['files']:
            assert digest(ROOT/'Release'/item['file']).upper()==files[item['file']]==item['after']
            assert digest(Path(installation['backup'])/item['file']).upper()==item['before']
    report={'date':datetime.datetime.now().astimezone().isoformat(),'status':'passed','scope':'Focused regressions, exact frozen hill inputs, eight complete maps, Release x86, all host unit tests and independent reloads',
            'performance':'Deferred at user request','source_hashes':sources,'complete_maps':8,'host_tests':31,'standalone_reports':9,'framework_whole_maps':3,'framework_missing_assets':0,
            'old_and_new_road_style':comparison,'style_totals':{'components':totals[:2],'short_components':totals[2:4],'crowded_pairs':totals[4:6],'road_cells':totals[6:8]},
            'road_maps':maps,'road_networks':networks,'fresh_maps':fresh,'relief':relief,'verified_files':files,'installation':installation}
    (QA/('preflight-validation.json' if args.preflight else 'delivery-validation.json')).write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({'status':'passed','complete_maps':8,'host_tests':31,'standalone_reports':9,'rendered_maps':3,'road_style':report['style_totals'],'installed':installation is not None}))


if __name__=='__main__':main()
