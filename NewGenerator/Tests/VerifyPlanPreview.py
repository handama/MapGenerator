"""Check a published .plan.svg against its YRM and optionally the two early previews."""
import argparse
import configparser
from pathlib import Path
import re
import xml.etree.ElementTree as ET


def check_svg(path, actual, guides=False):
    root = ET.parse(path).getroot()
    legend = '编号为实际出生点' if actual else '编号为规划席位'
    assert legend in root.itertext(), path
    keys = {group[i+1].text: element.get('fill') for group in root.findall('{*}g')
            for i, element in enumerate(group) if element.tag.endswith('}rect')}
    expected = {'瀑布': '#73ffff'}
    if not guides:
        expected.update({'坡口': '#fff8e2', '公路桥': '#ff632c', '木桥': '#8b492c', '浅水桥': '#ffe476'})
    assert keys == expected, (path, keys)
    markers = []
    for group in root.findall('{*}g'):
        if group.find('{*}circle') is None:
            continue
        assert int(group.findtext('{*}text')) == len(markers)+1
        transform = re.fullmatch(r'translate\(([^ ]+) ([^)]+)\)', group.get('transform'))
        markers.append(tuple(map(float, transform.groups())))
    return markers


def verify(yrm, early):
    ini = configparser.ConfigParser(interpolation=None)
    ini.read(yrm, encoding='utf-8-sig')
    width = int(ini['Map']['Size'].split(',')[2])
    markers = check_svg(yrm.with_suffix('.plan.svg'), True)
    starts = ini.getint('Basic', 'MaxPlayer')
    assert len(markers) == starts
    for i, (u, v) in enumerate(markers):
        y, x = divmod(ini.getint('Waypoints', str(i)), 1000)
        # Undo the SVG viewport transform at the centre of the waypoint cell.
        dx, dy = (u-20)*width/500-width, (v-64)*width/500+width-1
        assert abs(dx+dy-2*x) < .01 and abs(dy-dx-2*y) < .01, (i+1, x, y, u, v)
    if early:
        for kind in ('plan', 'guides'):
            assert len(check_svg(early.with_suffix(f'.{kind}.svg'), False, kind == 'guides')) == starts
    print(f'PASS {yrm} ({starts} waypoints)')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('yrm', type=Path)
    parser.add_argument('--early', type=Path, help='common stem for --guides-only and --plan-only outputs')
    args = parser.parse_args()
    verify(args.yrm, args.early)
