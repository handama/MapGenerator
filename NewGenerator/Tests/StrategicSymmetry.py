"""Discrete tests for the action of a player permutation on terrain.

A port is an incidence on an oriented boundary, not a grid coordinate.
Bridges have two incidences, even when they return to the same face.
An access group describes interchangeable structures, not their material.
"""
from collections import Counter, defaultdict
from dataclasses import dataclass
from itertools import combinations


@dataclass(frozen=True)
class Port:
    owner: int
    station: int
    role: tuple
    link: tuple
    point: tuple = ()  # diagnostic only


def port_action(ports, owners, order, reflection, open_rims=(), *, compatible=None, reflected_rims=()):
    """Find one global bijection commuting with pairing and rim traversal.

    Choosing an image for one incidence forces the entire component under
    successor, predecessor and mate. Reject a locally valid rotation if
    another rim uses the opposite end of the same link inconsistently.
    """
    rims, links, classes = defaultdict(list), defaultdict(list), defaultdict(list)
    for i, p in enumerate(ports):
        rims[p.owner].append(i)
        links[p.link].append(i)
        classes[p.owner, p.role].append(i)
    prev, following, mate = {}, {}, {}
    for owner, items in rims.items():
        items.sort(key=lambda i: ports[i].station)
        if len({ports[i].station for i in items}) != len(items):
            raise ValueError(f'ambiguous port order on rim {owner}: {[ports[i].point for i in items]}')
        for j, i in enumerate(items):
            prev[i] = None if not j and owner in open_rims else items[j-1]
            following[i] = (None if j+1 == len(items) and owner in open_rims
                            else items[(j+1) % len(items)])
    sizes = Counter()
    for name, items in links.items():
        if len(items) > 2 or len({ports[i].role for i in items}) != 1:
            raise ValueError(f'inconsistent endpoints on {name}')
        sizes[ports[items[0]].role] += 1
        for i in items:
            mate[i] = None if len(items) == 1 else items[1-items.index(i)]
    # A closure must commute with the very same permutation as the two
    # ends of the bridge. Do not pick new peers for each tested state.
    options = {i: [j for j in classes[owners[p.owner], p.role]
                   if compatible is None or compatible(p.link,ports[j].link)]
               for i,p in enumerate(ports)}
    match, used = {}, set()

    def propagate(i, j):
        added, stack = [], [(i, j)]
        while stack:
            src, dst = stack.pop()
            if src is None or dst is None:
                if src != dst:
                    return False, added
            elif src in match:
                if match[src] != dst:
                    return False, added
            elif dst in used or dst not in options[src]:
                return False, added
            else:
                match[src] = dst
                used.add(dst)
                added.append(src)
                stack.append((mate[src], mate[dst]))
                reverse = reflection or ports[src].owner in reflected_rims
                stack.append((prev[src], following[dst] if reverse else prev[dst]))
                stack.append((following[src], prev[dst] if reverse else following[dst]))
        return True, added

    def cycles():
        # A shared bridge may exchange its two mouths. Conversely two
        # distinct crossings in one orbit cannot each map to themselves.
        for i, port in enumerate(ports):
            j, orbit = i, set()
            for _ in range(order):
                orbit.add(ports[j].link)
                j = match[j]
            if j != i or len(orbit) != sizes[port.role]:
                return False
        return True

    def solve():
        if len(match) == len(ports):
            return cycles()
        i = min((i for i in options if i not in match), key=lambda k: len(options[k]))
        for j in options[i]:
            if j in used:
                continue
            ok, undo = propagate(i, j)
            if ok and solve():
                return True
            for src in undo:
                used.remove(match.pop(src))
        return False

    if not solve():
        # Find the first rim whose cyclic word has no admissible image.
        def fits(owner):
            origin = rims[owner][0]
            for j in options[origin]:
                ok, undo = propagate(origin, j)
                for src in undo:
                    used.remove(match.pop(src))
                if ok:
                    return True
            return False
        bad = next((i for i in rims if not fits(i)), next(iter(rims)))
        def describe(i):
            return [(ports[k].role, ports[k].point) for k in rims[i]]
        raise ValueError(f'port incidence/order mismatch on {bad} -> {owners[bad]}: '
                         f'{describe(bad)} -> {describe(owners[bad])}')
    return match


def access_responses(homes, gates):
    """Player partitions under individual closures of physical passages.

    'homes' are dry connected components, with None for a missing home.
    A gate can have more than two arms, as in a connected ford. Parallel
    gates are distinct choices even if neither is individually critical.
    """
    def connected(skip):
        parent = {}

        def root(i):
            while i in parent:
                i = parent[i]
            return i

        for index, incident in enumerate(gates):
            if index == skip or not incident:
                continue
            a, *others = incident
            for b in others:
                if root(a) != root(b):
                    parent[root(a)] = root(b)
        return frozenset((i,j) for i,j in combinations(range(len(homes)), 2)
                         if None not in (homes[i],homes[j]) and root(homes[i]) == root(homes[j]))

    baseline = connected(None)
    return baseline, Counter(baseline - connected(i) for i in range(len(gates)))


def exchange_pairs(pairs, perm):
    return frozenset(tuple(sorted((perm[a],perm[b]))) for a,b in pairs)
