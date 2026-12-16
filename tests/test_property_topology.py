"""Property-based regressions for channelized logical topology (v1.0.1). No SUMO required.

The networks are one family: a signalized junction T with a near-side
channelized turn B -> C bypassing it, drawn at random lengths, rotations and
speeds, for either traffic side, optionally with explicit U-turns at the
split and merge and with a different speed or permission on an opposite road.
"""
import math
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from sumo_mp.network import LogicalNetworkBuilder

from _property_support import examples, given, requires_hypothesis, st

EDGES = [('a', 'A', 'B'), ('b', 'B', 'T'), ('br', 'T', 'B'), ('ar', 'B', 'A'),
         ('c', 'T', 'C'), ('d', 'C', 'D'), ('dr', 'D', 'C'), ('cr', 'C', 'T'), ('slip', 'B', 'C')]
# Right-hand traffic: the bypass B -> C is a right turn; the controlled turn b -> c too.
CONNECTIONS = [('a', 'b', 's', None), ('br', 'ar', 's', None), ('c', 'd', 's', None), ('dr', 'cr', 's', None),
               ('a', 'slip', 'r', None), ('slip', 'd', 's', None), ('b', 'c', 'r', '0'), ('cr', 'br', 'l', '1')]
MIRROR = {'l': 'r', 'r': 'l', 'L': 'R', 'R': 'L'}


@st.composite
def channelized_nets(draw):
    """Geometry and attributes of one network of the family (traffic side drawn separately)."""
    speed = draw(st.sampled_from([8.33, 11.11, 13.89, 16.67]))
    return dict(
        approach=draw(st.integers(40, 120)), split=draw(st.integers(20, 60)),
        departure=draw(st.integers(20, 60)), exit=draw(st.integers(40, 120)),
        rotation=draw(st.integers(0, 359)), speed=speed,
        uturns=draw(st.sets(st.sampled_from(['split', 'merge']))),
        uturn_dir=draw(st.sampled_from(['t', 'T'])),
        # Opposite-direction roads whose speed and/or permissions differ from the rest.
        changed=draw(st.dictionaries(st.sampled_from(['ar', 'cr']),
                                     st.tuples(st.sampled_from([5.56, 8.33, 13.89, 22.22]),
                                               st.sampled_from(['passenger', 'passenger bus'])),
                                     max_size=2)),
    )


def write_net(path, net, left):
    root = ET.Element('net', lefthand=str(left).lower())
    flip = -1 if left else 1          # mirror image for left-hand traffic
    turn = math.radians(net['rotation'])

    def place(x, y):
        y *= flip
        return (round(x * math.cos(turn) - y * math.sin(turn), 6), round(x * math.sin(turn) + y * math.cos(turn), 6))
    s, e = net['split'], net['departure']
    coords = {'A': place(-s - net['approach'], 0), 'B': place(-s, 0), 'T': place(0, 0),
              'C': place(0, -e), 'D': place(0, -e - net['exit'])}
    for node, (x, y) in coords.items():
        ET.SubElement(root, 'junction', id=node, x=str(x), y=str(y),
                      type='traffic_light' if node == 'T' else 'priority')
    for edge, a, b in EDGES:
        speed, allow = net['changed'].get(edge, (net['speed'], 'passenger'))
        length = math.dist(coords[a], coords[b])
        element = ET.SubElement(root, 'edge', id=edge, **{'from': a, 'to': b})
        ET.SubElement(element, 'lane', id=edge + '_0', index='0', length=f'{length:.3f}', speed=str(speed),
                      allow=allow, shape=f'{coords[a][0]},{coords[a][1]} {coords[b][0]},{coords[b][1]}')
    connections = list(CONNECTIONS)
    if 'split' in net['uturns']:
        connections.append(('a', 'ar', net['uturn_dir'], None))
    if 'merge' in net['uturns']:
        connections.append(('dr', 'd', net['uturn_dir'], None))
    for a, b, direction, index in connections:
        attrs = {'from': a, 'to': b, 'fromLane': '0', 'toLane': '0',
                 'dir': MIRROR.get(direction, direction) if left else direction}
        if index is not None:
            attrs.update(tl='T', linkIndex=index)
        ET.SubElement(root, 'connection', **attrs)
    ET.ElementTree(root).write(path)


def build(net, left):
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / 'net.xml'
        write_net(path, net, left)
        return LogicalNetworkBuilder(path, min_logical_link_length=0).build()


def structure(n):
    """Logical topology independent of traffic side, link naming order and turn sign."""
    return dict(links=sorted(link.edges for link in n.links.values()),
                edge_to_link={e: n.links[link].edges for e, link in n.edge_to_link.items()},
                movements=sorted((n.links[a].edges, n.links[b].edges) for a, b in n.movements),
                bypasses=sorted((tuple(b['approach']), tuple(b['bypass']), tuple(b['departure'])) for b in n.bypasses))


def forward_links(n):
    return n.links[n.edge_to_link['a']].edges, n.links[n.edge_to_link['c']].edges


@requires_hypothesis
class ChannelizedTopologyProperties(unittest.TestCase):
    @examples(60)
    @given(channelized_nets())
    def test_traffic_side_mirror_invariance(self, net):
        """a3ae8f7: the mirror image of a network, built as left-hand traffic, has the same logical topology."""
        right, left = build(net, False), build(net, True)
        self.assertEqual(structure(left), structure(right))

    @examples(60)
    @given(channelized_nets(), st.booleans())
    def test_explicit_uturns_do_not_change_links(self, net, left):
        """a3ae8f7: explicit U-turns at the split/merge keep the bypass and links, and stay movements."""
        plain = build(dict(net, uturns=set()), left)
        with_uturns = build(net, left)
        before, after = structure(plain), structure(with_uturns)
        self.assertEqual(after['links'], before['links'])
        self.assertEqual(after['bypasses'], before['bypasses'])
        # No physical U-turn connection is discarded: each one is a logical movement.
        for a, b in [('a', 'ar')] * ('split' in net['uturns']) + [('dr', 'd')] * ('merge' in net['uturns']):
            self.assertIn((a, b), with_uturns.connections)
            m = with_uturns.route_movement((a, b), 0)
            self.assertIn(m, with_uturns.movements)
            self.assertEqual(m, (with_uturns.edge_to_link[a], with_uturns.edge_to_link[b]))

    @examples(60)
    @given(channelized_nets(), st.booleans())
    def test_opposite_direction_attributes_do_not_change_forward_links(self, net, left):
        """a3ae8f7: a speed/permission change on the opposite road leaves the forward main links unchanged."""
        uniform = build(dict(net, changed={}), left)
        changed = build(net, left)
        self.assertEqual(forward_links(changed), forward_links(uniform))
        self.assertEqual(structure(changed)['bypasses'], structure(uniform)['bypasses'])
        # The opposite road joins across a bypass endpoint only when both sides are compatible.
        for upstream, downstream in (('br', 'ar'), ('dr', 'cr')):
            same = net['changed'].get(upstream, (net['speed'], 'passenger')) == \
                net['changed'].get(downstream, (net['speed'], 'passenger'))
            if not same:
                self.assertNotEqual(changed.edge_to_link[upstream], changed.edge_to_link[downstream])

    @examples(30)
    @given(channelized_nets(), st.booleans())
    def test_every_family_member_has_one_bypass(self, net, left):
        """a3ae8f7: every member of the family is recognized as one channelized bypass."""
        n = build(net, left)
        self.assertEqual(len(n.bypasses), 1)
        self.assertEqual(forward_links(n), (('a', 'b'), ('c', 'd')))


if __name__ == '__main__':
    unittest.main()
