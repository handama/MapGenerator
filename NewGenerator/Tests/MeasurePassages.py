"""Measure alternative routes on a published map by cutting one opening at a time.

Use the same LocalSize, grade contacts, obstacles, cliff backs and two-level
bridge graph as VerifyWater. A cut removes graph edges, never map cells or
a selected walking path. Requires NumPy and SciPy for repeated shortest paths.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
from VerifyWater import published_walk_graph, native_water_frames, footprint


def table(path):
    if not path.exists():
        return []
    with path.open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f, delimiter='\t'))


def at(row, prefix=''):
    return int(row[prefix+'x']), int(row[prefix+'y'])


class Journeys:
    def __init__(self, sample, native):
        self.directory = d = sample/'stages'
        self.links = {}
        self.flat, steps = published_walk_graph(d, native, artifact=sample/'map.yrm', passages=self.links)
        self.players = [at(r) for r in sorted(table(d/'starting-areas.tsv'), key=lambda q:int(q['player']))]
        self.settlement = dict(zip((at(r) for r in table(d/'regional-seats.tsv')), self.players))
        # Flat slots do not include the steps of fixed or ordinary ramps.
        # Expand through the same neighbor function down to the last tread.
        self.xy = sorted(self.flat)
        self.index = lookup = {p:i for i,p in enumerate(self.xy)}
        edges = []
        for i,p in enumerate(self.xy):
            for q in sorted(steps(p)):
                if q not in lookup:
                    lookup[q] = len(self.xy)
                    self.xy.append(q)
                edges.append((i,lookup[q],abs(p[0]-q[0])+abs(p[1]-q[1])))
        self.src, self.dst, self.cost = np.asarray(edges, dtype=int).T
        self.points = np.array(self.xy)
        self.starts = np.array([lookup[p] for p in self.players])
        # Count distinct land destinations, never the deck being tested.
        # A bridge can shorten the trip to a hill without changing the
        # shortest route between any two player waypoints.
        deck = {at(r) for folder in (d, d/'supplement') for r in table(folder/'bridge-stamps.tsv')}
        self.land = np.array([p in self.flat and p not in deck for p in self.xy])
        shared = {r['field'] for r in table(d/'public-gems.tsv')}
        self.bonus = [lookup[at(r)] for r in table(d/'minerals.tsv')
                      if r['field'] in shared and at(r) in lookup]
        self.projected = []
        self.goals = []
        for r in table(d/'regional-trips.tsv'):
            source = self.settlement.get(at(r,'from-'),at(r,'from-'))
            dest = self.settlement.get(at(r,'to-'),at(r,'to-'))
            if dest not in lookup:
                nearest = self.xy[np.argmin(((self.points - np.array(dest))**2).sum(axis=1))]
                self.projected.append((dest, nearest))
                dest = nearest
            if source in self.players and dest not in self.players:
                self.goals.append((self.players.index(source), lookup[dest], bool(int(r['shortcut']))))
        self.all = np.ones(len(self.src),dtype=bool)

    def distances(self, keep, paths=False):
        graph = csr_matrix((self.cost[keep],(self.src[keep],self.dst[keep])),shape=(len(self.xy),)*2)
        return dijkstra(graph,directed=True,indices=self.starts,return_predecessors=paths)

    def cut(self, links):
        result = self.all.copy()
        for p,q in links:
            if p not in self.index or q not in self.index:
                continue
            x,y = self.index[p], self.index[q]
            result &= ~(((self.src==x)&(self.dst==y))|((self.src==y)&(self.dst==x)))
        return result

    def journey(self, previous, i, j):
        k = self.starts[j]
        path=[k]
        while k!=self.starts[i]:
            k=previous[i,k]
            if k<0:
                return []
            path.append(k)
        return [self.xy[idx] for idx in reversed(path)]

    def point_route(self, first, last):
        """Exact coordinates, including ordinary sloping treads. Never project onto a nearby flat."""
        a, b = self.index.get(first), self.index.get(last)
        result = dict(first=first, last=last, distance=None, path=[])
        if a is None or b is None:
            result['missing'] = [p for p in (first, last) if p not in self.index]
            return result
        graph = csr_matrix((self.cost, (self.src, self.dst)), shape=(len(self.xy),)*2)
        dist, prev = dijkstra(graph, directed=True, indices=a, return_predecessors=True)
        if np.isfinite(dist[b]):
            path = [b]
            while path[-1] != a:
                path.append(prev[path[-1]])
            result.update(distance=int(dist[b]), path=[self.xy[i] for i in reversed(path)])
        return result

    def ramps(self):
        f = self.directory/'ramp-courses.txt'
        if f.exists():
            for row in f.read_text().splitlines()[1:]:
                path = [tuple(map(int,p.split(','))) for p in row.split()[3:]]
                yield path, self.cut(zip(path,path[1:]))

    def bridges(self):
        rows = self.directory/'supplement'/'planned-ground-bridges.tsv'
        if not rows.exists():
            rows = self.directory/'confirmed-ground-bridges.tsv'
        for r in table(rows):
            if r['node'] in self.links:
                yield r, self.cut(self.links[r['node']])

    def meeting(self):
        for r in table(self.directory/'regional-places.tsv'):
            if r['kind']=='meeting':
                return at(r)
        return None

    def avoid(self, p, radius):
        # A ground disk does not destroy a separate elevated crossing.
        inside = ((self.points-np.array(p))**2).sum(axis=1)<=radius*radius
        return ~(inside[self.src] | inside[self.dst])

    def summarize(self, d):
        def steps(n):
            return None if np.isinf(n) else int(n)
        return dict(pairs=[(i+1,j+1,steps(d[i,k])) for j,k in enumerate(self.starts) for i in range(j)],
                    goals=[(i+1,self.xy[k],steps(d[i,k])) for i,k,_ in self.goals],
                    public=[(i+1, 'gems', steps(min(values[self.bonus]))) for i, values in enumerate(d)
                            if self.bonus])

    def effects(self):
        opened = self.distances(self.all)
        base = self.summarize(opened)
        records = []

        def effect(kind, index, at, mask):
            closed = self.distances(mask)
            trial = self.summarize(closed)
            change = {}
            if kind in ('bridge', 'all-bridges'):
                # An unreachable cell is a lost link, not a finite saving.
                affected = []
                for player, (before, after) in enumerate(zip(opened, closed), 1):
                    slower = self.land & np.isfinite(before) & (after > before)
                    lost = np.count_nonzero(slower & ~np.isfinite(after))
                    finite = np.flatnonzero(slower & np.isfinite(after))
                    if not len(finite) and not lost:
                        continue
                    entry = dict(player=player, longer=len(finite), lost=int(lost))
                    if len(finite):
                        k = finite[np.argmax(after[finite]-before[finite])]
                        entry.update(at=self.xy[k], before=int(before[k]), after=int(after[k]))
                    affected.append(entry)
                change['land'] = affected
            for name in ('pairs','goals','public'):
                items = []
                for (a,b,before),(_,_,after) in zip(base[name],trial[name],strict=True):
                    if before is None or after==before:
                        continue
                    assert after is None or after>=before
                    items.append([a,b,before,after])
                change[name] = items
            records.append(dict(kind=kind,number=index,ends=at,**change))
        for i,(path,keep) in enumerate(self.ramps()):
            effect('ramp',i,[path[0],path[-1]],keep)
        roads = self.all.copy()
        for row,keep in self.bridges():
            effect('bridge',int(row['node']),[at(row,'first-'),at(row,'last-')],keep)
            roads &= keep
        if self.links:
            effect('all-bridges',0,[],roads)
        # A separate test for the strategic surface under ordinary hills.
        # The graph remains the published one. A bridge link joins only
        # its two landings. Exclude routes down the four-level cliff.
        floor = self.directory/'before-hills.state'
        heights = {(x,y):z for x,y,_,_,z,s in footprint(floor) if not s} if floor.exists() else self.flat
        z = np.array([heights.get(p,-1) for p in self.xy])
        same = (z[self.src] == z[self.dst]) & (z[self.src]>=0)
        transfers = []
        report = self.directory/'bridge-walk-checks.tsv'
        if report.exists():
            graph = csr_matrix((self.cost[same], (self.src[same], self.dst[same])), shape=(len(z), len(z)))
            for line in report.read_text().splitlines():
                if not line.startswith('shelf-transfer\t'):
                    continue
                x, y, u, v, floor_level, initial, limit = map(int, line.split()[1:])
                a, b = self.index.get((x, y)), self.index.get((u, v))
                live = np.inf
                if a is not None and b is not None and z[a] == z[b] == floor_level:
                    live = dijkstra(graph, directed=True, indices=a)[b]
                transfers.append(dict(first=(x,y),last=(u,v),floor=floor_level,initial=initial,limit=limit,
                                      live=None if np.isinf(live) else int(live)))
        # Older snapshots contain only the original demands. When the
        # readback is present compare every endpoint, limit and final
        # length, independently recomputed from the YRM.
        ledger = self.directory/'shelf-transfers.tsv'
        if ledger.exists():
            measured = [dict(first=at(r,'first-'), last=at(r,'last-'), floor=int(r['level']),
                             initial=int(r['initial']), limit=int(r['limit']), live=int(r['live']))
                        for r in table(ledger)]
            if measured != transfers:
                raise ValueError(f'{self.directory}: recorded {measured}, published {transfers}')
        meet = self.meeting()
        if meet:
            # This is an explicit area-denial experiment, not an
            # assertion that the rest of the terrain is disconnected.
            for radius in (10,20):
                effect('meeting',radius,[meet],self.avoid(meet,radius))
        return dict(players=self.players,transfers=transfers,projected=self.projected,base=base,level=self.summarize(self.distances(same)),
                    level_no_bridges=self.summarize(self.distances(same & roads)),cuts=records)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('samples', type=Path, nargs='+')
    parser.add_argument('--ini', required=True, type=Path)
    parser.add_argument('--tiles', required=True, type=Path)
    parser.add_argument('--report', type=Path, required=True)
    parser.add_argument('--route', type=int, nargs=4, action='append', default=[], metavar=('X', 'Y', 'U', 'V'),
                        help='record an exact published route and fail on a missing or disconnected endpoint')
    parser.add_argument('--check-transfers', action='store_true',
                        help='fail if a named shelf transfer was lost or exceeds its competing approach')
    args = parser.parse_args()
    if len({p.name for p in args.samples}) != len(args.samples):
        parser.error('choose distinct sample directory names so the report never overwrites a result')
    native = native_water_frames(args.ini,args.tiles)[-1](with_paths=True)
    studies = {}
    for sample in args.samples:
        network = Journeys(sample,native)
        stats = network.effects()
        if args.route:
            stats['routes'] = [network.point_route((x,y), (u,v)) for x,y,u,v in args.route]
        studies[sample.name] = stats
        print(sample.name, [s for a,b,s in stats['base']['pairs']],
              [(item['kind'],item['number'],len(item['pairs'])) for item in stats['cuts'] if item['pairs']])
    args.report.write_text(json.dumps(studies,ensure_ascii=False,indent=1)+'\n',encoding='utf-8')
    if args.route:
        for name, stats in studies.items():
            for route in stats['routes']:
                print(name, route['first'], route['last'], route['distance'], route.get('missing', []))
        if any(route['distance'] is None for stats in studies.values() for route in stats['routes']):
            raise SystemExit('missing or disconnected published route')
    if args.check_transfers:
        failed = [(name, t) for name, result in studies.items() for t in result['transfers']
                  if t['live'] is None or t['live'] > t['limit']]
        if failed:
            raise SystemExit(f'lost direct shelf transfers: {failed}')
        print('PASS published shelf transfers', sum(len(s['transfers']) for s in studies.values()))
