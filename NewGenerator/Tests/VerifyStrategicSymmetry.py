"""Control cases for incidence, orientation, pairing and passage cuts."""
import unittest

from StrategicSymmetry import Port, access_responses, exchange_pairs, port_action
from VerifyPassageRoles import compare_groups, cut_compatible, travel_times
from VerifySymmetry import bridge_station


class RoleTests(unittest.TestCase):
    # Two opposing cliffs. Three passages in plan order. The locations
    # along the second cliff deliberately have no common displacement.
    @staticmethod
    def opposing(other):
        return [Port(i, s, ('gate', name), (i,name), (i,x))
                for i,items in enumerate(('abc',other))
                for s,(name,x) in enumerate(zip(items, ((1,5,9),(5,87,230))[i]))]

    def test_shape_is_not_a_constraint(self):
        match = port_action(self.opposing('bca'), {0:1,1:0}, 2, False)
        self.assertEqual([match[i] for i in range(3)], [5,3,4])

    def test_orientation(self):
        owners = {0:1,1:0}
        port_action(self.opposing('cba'), owners, 2, True)
        with self.assertRaisesRegex(ValueError,'port incidence/order'):
            port_action(self.opposing('cba'), owners, 2, False)
        with self.assertRaises(ValueError):
            port_action(self.opposing('bca'), owners, 2, False, {0,1})

    def test_missing_alternative(self):
        self.assertEqual(access_responses([0,1],[(0,1)]*2)[0],access_responses([0,1],[(0,1)])[0])
        with self.assertRaises(ValueError):
            port_action(self.opposing('ac'),{0:1,1:0},2,False)

    def test_nearby_perpendicular_heads(self):
        # Nearest-cell projection collapses these two contacts. Follow
        # the deck, counting the landing and only the first outward cut.
        bank = [(2,9,3), (4,17,2), (4,12,2)]
        self.assertEqual(bridge_station(bank, (4,9), (4,21)), 2)
        self.assertEqual(bridge_station(bank, (1,9), (-8,9)), 0)
        with self.assertRaisesRegex(RuntimeError, 'no outward bank crossing'):
            bridge_station(bank, (4,9), (4,0))

    def test_shared_span(self):
        deck = [Port(i, 1, ('bridge',1), ('link',0)) for i in (1,2)]
        self.assertEqual(port_action(deck, {1:2,2:1}, 2, True),{0:1,1:0})

    def test_hub_order(self):
        # Four residential islands, one central hub. Every local count
        # stays the same when the connections are permuted.
        owners = {0:0,1:2,2:3,3:4,4:1}
        def arms(order):
            ports = []
            for s,i in enumerate(order):
                for owner in [0,i]:
                    ports.append(Port(owner,s,('bridge',1),('link',i)))
            return ports
        port_action(arms((1,2,3,4)),owners,4,False)
        with self.assertRaises(ValueError):
            port_action(arms((1,3,2,4)),owners,4,False)

    def test_witness_and_deck_cost(self):
        # Two equal low lanes. Removing either lane alone leaves a shortest
        # path. Closing the whole crossing leaves a longer route above it.
        a,b = (0,0),(4,0)
        edges = [(a,(0,y)) for y in (-1,1,3)] + [((4,y),b) for y in (-1,1,3)]
        lanes = [((0,y),(4,y)) for y in (-1,1)]
        detour = ((0,3),(4,3))
        def graph(p):
            return {v for x,y in edges+lanes+[detour] for u,v in ((x,y),(y,x)) if p==u}
        trips,changes = travel_times([a,b],graph,{'deck':lanes,'other':[detour]})
        self.assertEqual(trips,{(0,1):6})
        self.assertEqual(changes,{'deck':{(0,1):4},'other':{}})
        _,changes = travel_times([a,b],graph,{i:[link] for i,link in enumerate(lanes)})
        self.assertEqual(changes,{0:{},1:{}})

    def test_cuts_require_the_right_teams(self):
        # Two gates look interchangeable if we count only the lost pairs.
        perm = [2,3,0,1]
        groups = {'a':1,'b':1}
        compare_groups({'a':{(0,1):-1},'b':{(2,3):-1}},groups,perm)
        with self.assertRaisesRegex(RuntimeError,'different disconnected pairs'):
            compare_groups({'a':{(0,1):-1},'b':{(0,2):-1}},groups,perm)

    def test_same_cuts_wrong_physical_arms(self):
        # A central island has four mouths in the correct cyclic order.
        # Swapping two effects preserves the entire histogram of cuts.
        owners = {0:0,1:2,2:3,3:4,4:1}
        perm = [1,2,3,0]
        arms = [Port(owner,node,('bridge',1),('bridge',node))
                for node in range(4) for owner in (0,node+1)]
        def cuts(assign):
            changed = {node:{tuple(sorted((p,k))):-1 for k in perm if k!=p}
                       for node,p in enumerate(assign)}
            return compare_groups(changed,{i:1 for i in perm},perm)
        normal = cuts([0,1,2,3])
        mixed = cuts([0,2,1,3])
        port_action(arms,owners,4,False,compatible=cut_compatible([normal],perm))
        with self.assertRaisesRegex(ValueError,'port incidence/order'):
            port_action(arms,owners,4,False,compatible=cut_compatible([normal,mixed],perm))

    def test_cut_and_redundancy(self):
        homes = range(4)
        gates = [(p,4) for p in homes]
        all_pairs, losses = access_responses(homes,gates)
        self.assertEqual(len(all_pairs),6)
        perm = (1,2,3,0)
        self.assertEqual({exchange_pairs(p,perm) for p in losses},set(losses))
        self.assertEqual([len(s) for s in losses],[3]*4)
        # Only the first player gains a backup. No change in baseline reach.
        same, backup = access_responses(homes,gates+[gates[0]])
        self.assertEqual(all_pairs,same)
        self.assertNotEqual({exchange_pairs(p,perm) for p in backup},set(backup))


if __name__ == '__main__':
    unittest.main()
