"""Deterministic physical-edge to logical-link mapping from a SUMO net.xml.

No network edits. Side ports retain legal movements at interior joins.
All IDs are stable (the first physical edge ID of each logical chain).
"""

from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
import xml.etree.ElementTree as ET
import math
import json
import gzip
import warnings


@dataclass(frozen=True)
class Edge:
    """Physical road edge with eligible lanes, reference length, speed and geometry."""
    id: str
    source: str
    target: str
    length: float
    speed: float
    signatures: frozenset
    lanes: dict
    shape: tuple
    priority: int = 0
    road_type: str = ""

    @property
    def ff(self):
        return self.length / self.speed


@dataclass(frozen=True)
class LogicalLink:
    """Ordered chain of physical edges with cumulative offsets in metres."""
    id: str
    edges: tuple
    length: float
    free_flow_time: float
    offsets: dict
    source: str
    target: str


def net_from_config(config):
    """Resolve the net-file path relative to the SUMO configuration directory."""
    p = Path(config)
    element = ET.parse(p).getroot().find('./input/net-file')
    if element is None or not element.get('value'):
        raise ValueError(f'{p}: missing input/net-file')
    return (p.parent / element.get('value')).resolve()
# Used only to interpret static lane permissions, never to filter observed vehicles.
# SUMO Abstract Vehicle Class table, plus additional class names found in the XML.
# 'ignoring' bypasses normal permissions; do not make it an implicit permission
# shared by all lanes, which would introduce false legal lane connections.
_PERMISSION_CLASSES = frozenset((
    'private emergency authority army vip passenger hov taxi bus coach delivery truck '
    'trailer motorcycle moped bicycle evehicle tram rail_urban rail rail_electric rail_fast'
    ' ship container cable_car subway aircraft wheelchair scooter drone custom1 custom2'
).split())
_CLASS_ALIASES = {
    'public_emergency': 'emergency',
    'public_authority': 'authority',
    'public_army': 'army',
    'public_transport': 'bus',
    'transport': 'truck',
    'lightrail': 'tram',
    'cityrail': 'rail_urban',
    'rail_slow': 'rail'
}


def canonical_class(name):
    return _CLASS_ALIASES.get(name, name)


def normalize_classes(classes):
    if classes is None:
        return None
    if isinstance(classes, str):
        raise ValueError('vehicle_classes must be None (all) or a nonempty collection of class names')
    classes = tuple(dict.fromkeys(classes))
    if not classes or any((not isinstance(c, str) or not c or c == 'all' for c in classes)):
        raise ValueError('vehicle_classes must be None (all) or a nonempty collection of class names')
    return tuple(dict.fromkeys((canonical_class(c) for c in classes)))


def _permission_universe(root):
    explicit = {
        canonical_class(c)
        for l in root.iter('lane')
        for attr in ('allow', 'disallow')
        for c in l.get(attr, '').split()
    }
    # Persons walking on pure pedestrian lanes are not TraCI vehicle objects.
    return _PERMISSION_CLASSES | explicit - {'all', 'pedestrian', 'ignoring'}


def _allows(lane, classes):
    allow = {canonical_class(c) for c in lane.get('allow', 'all').split()}
    deny = {canonical_class(c) for c in lane.get('disallow', '').split()}
    return frozenset((c for c in classes if ('all' in allow or c in allow) and 'all' not in deny and (c not in deny)))


def _shape(e, junctions):
    text = e.get('shape') or next(iter(e.findall('lane'))).get('shape', '')
    try:
        points = tuple((tuple(map(float, p.split(',')[:2])) for p in text.split()))
        if len(points) > 1:
            return points
    except ValueError:
        pass
    return tuple(((float(junctions[e.get(k)].get('x')), float(junctions[e.get(k)].get('y'))) for k in ('from', 'to')))


def _heading(e, end):
    pts = e.shape
    pairs = list(zip(pts, pts[1:]))
    for a, b in reversed(pairs) if end else pairs:
        if a != b:
            return math.atan2(b[1] - a[1], b[0] - a[0])
    return None


def _turn(a, b):
    x, y = (_heading(a, True), _heading(b, False))
    if x is None or y is None:
        return None
    return math.degrees((y - x + math.pi) % (2 * math.pi) - math.pi)


class LogicalNetwork:
    """Immutable-by-convention compiled topology. Movements preserve side exits/entries."""

    def __init__(self, edges, connections, joins, reasons, bypasses, internal_owner, source, vehicle_classes, *, short_link_extensions=(), short_link_unresolved=(), quality_warnings=(), min_logical_link_length=0.0, short_signal_lane_warning_length=0.0):
        self.short_link_extensions = list(short_link_extensions)
        self.short_link_unresolved = list(short_link_unresolved)
        self.quality_warnings = list(quality_warnings)
        self.min_logical_link_length = min_logical_link_length
        self.short_signal_lane_warning_length = short_signal_lane_warning_length
        self.edges, self.connections, self.joins = (edges, connections, joins)
        self.node_classification, self.bypasses, self.internal_owner = (reasons, bypasses, internal_owner)
        self.source = source
        self.vehicle_classes = normalize_classes(vehicle_classes)
        self.links = {}
        self.edge_to_link = {}
        pred = {b: a for a, b in joins.items()}
        # Cyclic chains have no natural origin. Split one deterministic seam.
        for start in sorted(edges):
            if start in self.edge_to_link or start in pred:
                continue
            self._chain(start)
        for start in sorted(edges):
            if start not in self.edge_to_link:
                self._chain(start)
        self.movements = set()
        self.successors = defaultdict(set)
        for a, b in connections:
            if self.joins.get(a) == b and self.edge_to_link[a] == self.edge_to_link[b]:
                continue
            m = (self.edge_to_link[a], self.edge_to_link[b])
            self.movements.add(m)
            self.successors[m[0]].add(m[1])
        self.side_ports = [
            (a, b, self.edge_to_link[a], self.edge_to_link[b])
            for a, b in sorted(connections)
            if self.edge_to_link[a] != self.edge_to_link[b]
            and (a != self.links[self.edge_to_link[a]].edges[-1] or b != self.links[self.edge_to_link[b]].edges[0])
        ]

    def _chain(self, start):
        ids = []
        offsets = {}
        length = ff = 0.0
        e = start
        while e is not None and e not in self.edge_to_link:
            self.edge_to_link[e] = start
            ids.append(e)
            offsets[e] = length
            length += self.edges[e].length
            ff += self.edges[e].ff
            e = self.joins.get(e)
        # Explicit seam for a cycle: next lap is a new visit even when IDs coincide.
        if e == start:
            self.joins.pop(ids[-1])
            self.node_classification[self.edges[ids[-1]].target] = 'cycle_seam'
        self.links[start] = LogicalLink(
            start,
            tuple(ids),
            length,
            ff,
            offsets,
            self.edges[start].source,
            self.edges[ids[-1]].target
        )

    def route_movement(self, route, index):
        """First actual logical exit on route; side exit may precede the terminal edge."""
        edge = route[index]
        a = self.edge_to_link.get(edge)
        if a is None:
            return None
        for i in range(index, len(route) - 1):
            x, y = route[i:i + 2]
            if self.joins.get(x) == y:
                continue
            return (a, self.edge_to_link.get(y))
        return (a, None)

    def route_onward_movement(self, route, index):
        """Movement on the next logical link, from the vehicle's current route.

        Return None if no next modeled link. A destination on that next link
        is represented by (link, None), not an arbitrary continuing turn.
        """
        for i in range(index, len(route) - 1):
            if self.joins.get(route[i]) == route[i + 1]:
                continue
            if route[i + 1] not in self.edge_to_link:
                return None
            return self.route_movement(route, i + 1)
        return None

    def report(self):
        """Return the topology and diagnostics as a JSON-serializable dictionary."""
        return {
            'source': self.source,
            'vehicle_classes': self.vehicle_classes,
            'edges': len(self.edges),
            'links': len(self.links),
            'movements': len(self.movements),
            'bypasses': self.bypasses,
            'side_ports': self.side_ports,
            'node_classification': self.node_classification,
            'edge_to_link': self.edge_to_link,
            'logical_links': {k: vars(v) for k, v in self.links.items()},
            'logical_movements': sorted(self.movements),
            'internal_connector_count': len(self.internal_owner),
            'min_logical_link_length': self.min_logical_link_length,
            'short_signal_lane_warning_length': self.short_signal_lane_warning_length,
            'short_link_extensions': self.short_link_extensions,
            'short_link_unresolved': self.short_link_unresolved,
            'quality_warnings': self.quality_warnings
        }

    def write_report(self, path):
        """Write the logical network description as JSON."""
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(self.report(), indent=2, ensure_ascii=False), encoding='utf-8')


class LogicalNetworkBuilder:
    """Compile logical roads and movements from a SUMO network without editing it."""

    def __init__(
        self,
        net_file,
        *,
        vehicle_classes=None,
        channelized=True,
        approach_limit=180.0,
        bypass_limit=300.0,
        speed_tolerance=0.01,
        min_logical_link_length=25.0,
        short_signal_lane_warning_length=5.0
    ):
        self.path = Path(net_file)
        self.classes = normalize_classes(vehicle_classes)
        self.channelized = channelized
        self.approach_limit = approach_limit
        self.bypass_limit = bypass_limit
        self.speed_tolerance = speed_tolerance
        self.min_logical_link_length = float(min_logical_link_length)
        self.short_signal_lane_warning_length = float(short_signal_lane_warning_length)
        if not all(math.isfinite(x) and x >= 0 for x in (self.min_logical_link_length, self.short_signal_lane_warning_length)):
            raise ValueError("Short-link and lane warning thresholds must be finite and nonnegative")
        if not all((math.isfinite(x) and x > 0 for x in (approach_limit, bypass_limit, speed_tolerance))):
            raise ValueError('Invalid logical network parameters')

    def build(self):
        """Read the network and construct legal, non-conflicting logical continuations."""
        opener = gzip.open if self.path.suffix == '.gz' else open
        with opener(self.path, 'rb') as f:
            root = ET.parse(f).getroot()
        classes = _permission_universe(root) if self.classes is None else self.classes
        js = {j.get('id'): j for j in root.findall('junction')}
        es = {}
        by_node = defaultdict(list)
        incoming = defaultdict(set)
        outgoing = defaultdict(set)
        tls_nodes = {j for j, x in js.items() if x.get('type', '').startswith('traffic_light')}
        for e in root.findall('edge'):
            if (
                not e.get('from')
                or not e.get('to')
                or e.get('function') not in (None, 'normal')
                or e.get('id').startswith(':')
            ):
                continue
            lanes = {int(l.get('index')): (
                float(l.get('length')),
                float(l.get('speed')),
                _allows(l, classes)
            ) for l in e.findall('lane') if _allows(l, classes)}
            if not lanes:
                continue
            if any((not math.isfinite(L) or not math.isfinite(v) or L <= 0 or (v <= 0) for L, v, _ in lanes.values())):
                raise ValueError(f"Invalid lane dimensions: {e.get('id')}")
            # Reference lane is the longest eligible lane (fastest breaks ties). Progress is scaled per physical lane.
            edge = Edge(
                e.get('id'),
                e.get('from'),
                e.get('to'),
                max(lanes.values(), key=lambda l: (l[0], l[1]))[0],
                max(lanes.values(), key=lambda l: (l[0], l[1]))[1],
                frozenset(((round(v, 5), c) for _, v, c in lanes.values())),
                lanes,
                _shape(e, js),
                int(e.get("priority", "0")),
                e.get("type", "")
            )
            es[edge.id] = edge
            incoming[edge.target].add(edge.id)
            outgoing[edge.source].add(edge.id)
        if not es:
            raise ValueError('No ordinary eligible roads found in network')
        conn = defaultdict(list)
        succ = defaultdict(set)
        pred = defaultdict(set)
        owners = {}
        for c in root.findall('connection'):
            a, b = (c.get('from'), c.get('to'))
            if a not in es or b not in es:
                continue
            if c.get('tl'):
                tls_nodes.add(es[a].target)
            if es[a].target != es[b].source:
                continue
            i, j = (int(c.get('fromLane')), int(c.get('toLane')))
            if i not in es[a].lanes or j not in es[b].lanes or (not es[a].lanes[i][2] & es[b].lanes[j][2]):
                continue
            conn[a, b].append(c)
            succ[a].add(b)
            pred[b].add(a)
            by_node[es[a].target].append((a, b, c))
            if c.get('via'):
                owners[c.get('via')] = (a, b)
        # Additional internal waiting lanes inherit their original road-to-road pair.
        internal = {l.get('id'): (
            e.get('id'),
            int(l.get('index'))
        ) for e in root.findall('edge') if e.get('function') == 'internal' for l in e.findall('lane')}
        outgoing_internal = defaultdict(list)
        for c in root.findall('connection'):
            if c.get('from', '').startswith(':') and c.get('via'):
                outgoing_internal[c.get('from'), int(c.get('fromLane'))].append(c.get('via'))
        stack = list(owners)
        while stack:
            lane = stack.pop()
            for nxt in outgoing_internal.get(internal.get(lane), ()):
                if nxt not in owners:
                    owners[nxt] = owners[lane]
                    stack.append(nxt)

        # All internal lanes at one junction can be attributed using prior physical edge.
        def compatible(a, b):
            # Compare connected lane properties, also catch a new distinct speed/permission class.
            sig_a, sig_b = (es[a].signatures, es[b].signatures)

            def equal(s, t):
                return s[1] == t[1] and abs(s[0] - t[0]) <= self.speed_tolerance
            if (
                any((not any((equal(s, t) for t in sig_b)) for s in sig_a))
                or any((not any((equal(s, t) for s in sig_a)) for t in sig_b))
            ):
                return False
            return all((equal(
                (es[a].lanes[int(c.get('fromLane'))][1], es[a].lanes[int(c.get('fromLane'))][2]),
                (es[b].lanes[int(c.get('toLane'))][1], es[b].lanes[int(c.get('toLane'))][2])
            ) for c in conn[a, b]))

        def straight(a, b):
            return all((c.get('dir') in ('s', '') or c.get('dir') is None for c in conn[a, b]))

        def main(a, b):
            # Unique straight candidate; speed/permission changes are evaluated separately
            # when joining, not when detecting the geometry of a bypass.
            return straight(a, b)
        roundabout_ports = set()
        for ring in root.findall('roundabout'):
            ring_edges = set(ring.get('edges', '').split()) & set(es)
            for n in ring.get('nodes', '').split():
                if n in js and (incoming[n] | outgoing[n]) - ring_edges:
                    roundabout_ports.add(n)

        def hard(n):
            typ = js[n].get('type', '')
            return n in tls_nodes or n in roundabout_ports or typ not in (
                'priority',
                'unregulated',
                'zipper',
                'right_before_left',
                'left_before_right',
                'priority_stop',
                'allway_stop',
                'dead_end',
                ''
            ) or (typ in ('right_before_left', 'left_before_right', 'priority_stop', 'allway_stop'))

        def trace_to_tls(b):
            path = [b]
            dist = es[b].length
            while dist <= self.approach_limit:
                n = es[path[-1]].target
                if n in tls_nodes:
                    return (n, path)
                if hard(n):
                    return None
                cs = succ[path[-1]]
                if len(cs) != 1:
                    return None
                nxt = next(iter(cs))
                if nxt in path or len(pred[nxt]) != 1 or (not compatible(path[-1], nxt)):
                    return None
                path.append(nxt)
                dist += es[nxt].length
            return None

        def trace_from_tls(c):
            path = [c]
            dist = es[c].length
            while dist <= self.approach_limit:
                n = es[path[0]].source
                if n in tls_nodes:
                    return (n, path)
                if hard(n):
                    return None
                ps = pred[path[0]]
                if len(ps) != 1:
                    return None
                prv = next(iter(ps))
                if prv in path or len(succ[prv]) != 1 or (not compatible(prv, path[0])):
                    return None
                path.insert(0, prv)
                dist += es[prv].length
            return None

        # A U-turn is an explicit side movement, never a main-road continuation.
        # Do not discard mixed-direction edge pairs or any physical connections.
        def is_uturn(a, b):
            return all(c.get('dir') in ('t', 'T') for c in conn[a, b])

        def forward_successors(a):
            return {b for b in succ[a] if not is_uturn(a, b)}

        def forward_predecessors(b):
            return {a for a in pred[b] if not is_uturn(a, b)}

        def branch_path(r):
            path = [r]
            dist = es[r].length
            while dist <= self.bypass_limit:
                last = path[-1]
                n = es[last].target
                if hard(n) or len(succ[last]) != 1:
                    return None
                d = next(iter(succ[last]))
                if d in path:
                    return None
                if len(forward_predecessors(d)) > 1:
                    return (path, d)
                if len(incoming[n]) != 1 or len(outgoing[n]) != 1:
                    return None
                path.append(d)
                dist += es[d].length
            return None
        bypasses = []
        side_conn = set()
        branch_edges = set()
        left_hand = root.get('lefthand', 'false').lower() in ('true', '1')
        uturn_ports = set()
        bypass_main = set()
        if self.channelized:
            for a in sorted(es):
                n = es[a].target
                forward = forward_successors(a)
                if hard(n) or len(forward) != 2:
                    continue
                candidates = []
                for b in sorted(forward):
                    if not main(a, b):
                        continue
                    t = trace_to_tls(b)
                    if t is None:
                        continue
                    r = next(iter(forward - {b}))
                    result = branch_path(r)
                    if result is None:
                        continue
                    path, d = result
                    parents = forward_predecessors(d)
                    if len(parents) != 2 or len(pred[r]) != 1:
                        continue
                    c = next(iter(parents - {path[-1]}))
                    if not main(c, d):
                        continue
                    u = trace_from_tls(c)
                    if u is None or u[0] != t[0]:
                        continue
                    angle = _turn(es[t[1][-1]], es[u[1][0]])
                    if angle is None or not -160 <= (-angle if left_hand else angle) <= -20:
                        continue
                    # Bypass may not itself contain a traffic light or an extra entry/exit.
                    if any((len(pred[x]) != 1 or len(succ[x]) != 1 for x in path)):
                        continue
                    if any((x in t[1] or x in u[1] for x in path)):
                        continue
                    candidates.append((a, b, path, c, d, t[0], angle))
                if len(candidates) != 1:
                    continue
                a, b, path, c, d, tls, angle = candidates[0]
                if set(path) & branch_edges:
                    continue
                branch_edges.update(path)
                side_conn.update(((a, path[0]), (path[-1], d)))
                bypass_main.update(((a, b), (c, d)))
                # Ignore explicit U-turns only at a proven bypass split/merge,
                # and only when both roads also participate in straight main
                # continuations. All other junction movements remain boundaries.
                for node in (es[a].target, es[c].target):
                    local = {(x, y) for x, y, _ in by_node[node]} - side_conn
                    through = {(x, y) for x, y in local if straight(x, y)}
                    uturn_ports.update((x, y) for x, y in local
                                       if is_uturn(x, y)
                                       and any(x == i for i, j in through)
                                       and any(y == j for i, j in through))
                bypasses.append({
                    'tls_node': tls,
                    'approach': [a, b],
                    'bypass': path,
                    'departure': [c, d],
                    'split': es[a].target,
                    'merge': es[c].target,
                    'angle': round(angle, 2)
                })
        joins = {}
        reasons = {}
        for n, j in sorted(js.items()):
            if j.get('type') == 'internal':
                continue
            ins, outs = (incoming[n], outgoing[n])
            pairs = {(a, b) for a, b, _ in by_node[n]}
            residual = pairs - side_conn - uturn_ports
            if n in tls_nodes:
                reason = 'signal'
            elif n in roundabout_ports:
                reason = 'roundabout_port'
            elif hard(n):
                reason = 'controlled_or_unknown_boundary'
            elif not ins or not outs:
                reason = 'source_or_sink'
            else:
                rin = {a for a, b in residual}
                rout = {b for a, b in residual}
                split = any((sum((a == x for x, y in residual)) > 1 for a in rin))
                merge = any((sum((b == y for x, y in residual)) > 1 for b in rout))
                # Detect genuine cross traffic using SUMO junction request/foes, ignoring lane-level conflicts in the
                # same pair.
                lane_index = {v: i for i, v in enumerate(j.get('intLanes', '').split())}
                pair_idx = {
                    lane_index[c.get('via')]: (a, b)
                    for a, b, c in by_node[n] if c.get('via') in lane_index and (a, b) in residual
                }
                crossing = False
                for req in j.findall('request'):
                    i = int(req.get('index'))
                    p = pair_idx.get(i)
                    if p is None:
                        continue
                    for k, bit in enumerate(reversed(req.get('foes', ''))):
                        q = pair_idx.get(k)
                        if bit == '1' and q is not None and (q != p) and (p[0] != q[0]) and (p[1] != q[1]):
                            crossing = True
                # Geometrically incident but connection-disconnected roads are separate source/sink ports; they cannot
                # exchange target traffic here.
                covered_in = rin | {a for a, b in pairs & (side_conn | uturn_ports)}
                covered_out = rout | {b for a, b in pairs & (side_conn | uturn_ports)}
                if split or merge:
                    reason = 'split_merge' if split and merge else 'diverge' if split else 'merge'
                elif crossing:
                    reason = 'crossing'
                elif not residual:
                    reason = 'unresolved'
                elif len(residual) > 2:
                    reason = 'unresolved_multiple_directions'
                elif any((not compatible(a, b) for a, b in residual)):
                    # At a certified bypass endpoint the opposite direction
                    # may change speed/permissions independently. Only join a
                    # certified, compatible main pair; keep the other boundary.
                    if (pairs & side_conn and len(residual) == 2
                            and self._opposite(es, sorted(residual))
                            and all(straight(a, b) for a, b in residual)):
                        for a, b in sorted(residual & bypass_main):
                            if compatible(a, b):
                                joins[a] = b
                    reason = 'speed_or_permission_change'
                elif any((any((c.get('dir') in ('t', 'T')
                for c in conn[a, b])) or es[a].source == es[b].target for a, b in residual)):
                    reason = 'turn_or_intersection'
                elif len(residual) == 2 and (not self._opposite(es, sorted(residual))):
                    reason = 'unresolved_multiple_directions'
                else:
                    for a, b in sorted(residual):
                        joins[a] = b
                    reason = (
                        'channelized_side_port' if pairs & side_conn else 'continuous_disconnected_ports'
                        if ins != covered_in or outs != covered_out else 'continuous'
                    )
            reasons[n] = reason
        # Only actual signal-controlled motor-vehicle connections trigger repair.
        # Do not silently aggregate bicycle-only or pedestrian-only side roads.
        motor = frozenset('private emergency authority army vip passenger hov taxi bus coach delivery truck trailer motorcycle moped evehicle custom1 custom2'.split())
        controlled = [(a, b, c) for (a, b), cs in conn.items() for c in cs
                      if c.get('tl') and es[a].lanes[int(c.get('fromLane'))][2] & es[b].lanes[int(c.get('toLane'))][2] & motor]
        extensions, unresolved = [], []
        # Only soft, non-signal boundaries with a clearly identifiable through road.
        # Permission changes remain protected by the connected motor-class coverage check.
        soft = {'split_merge', 'merge', 'diverge', 'turn_or_intersection', 'speed_or_permission_change'}

        def chain(edge):
            previous = {b: a for a, b in joins.items()}
            seen = {edge}
            path = [edge]
            while path[0] in previous:
                x = previous[path[0]]
                if x in seen:
                    return None
                path.insert(0, x); seen.add(x)
            while path[-1] in joins:
                x = joins[path[-1]]
                if x in seen:
                    return None
                path.append(x); seen.add(x)
            return path

        def choose(boundary, direction):
            candidates = []
            for x in sorted(pred[boundary] if direction == 'upstream' else succ[boundary]):
                a, b = (x, boundary) if direction == 'upstream' else (boundary, x)
                if es[a].source == es[b].target or any(c.get('dir') in ('t','T') for c in conn[a,b]):
                    continue
                angle = _turn(es[a], es[b])
                if angle is None or abs(angle) > 45:
                    continue
                # Preserve eligible class coverage across the join; speed can differ.
                # Existing route tracking and per-edge free-flow times handle speed changes.
                ac = set().union(*(v[2] for v in es[a].lanes.values()))
                bc = set().union(*(v[2] for v in es[b].lanes.values()))
                connected = set().union(*(es[a].lanes[int(c.get('fromLane'))][2] & es[b].lanes[int(c.get('toLane'))][2] for c in conn[a,b]))
                if not (ac & motor and bc & motor) or (ac & motor) != (bc & motor) or not (ac & motor) <= connected:
                    continue
                # Do not cross a signal boundary.
                if es[a].target in tls_nodes:
                    continue
                lanes = sum(bool(v[2] & motor) for v in es[x].lanes.values())
                candidates.append((x, es[x].priority, lanes, abs(angle), a, b))
            if not candidates:
                return None, 'no_eligible_main_road'
            candidates.sort(key=lambda t: (-t[1], -t[2], t[3], t[0]))
            best = candidates[0]
            # Equal priority/lane count needs clear geometric separation. Never use ID to break ambiguity.
            if len(candidates) > 1:
                other = candidates[1]
                if best[1:3] == other[1:3] and other[3] - best[3] < 15:
                    return None, 'ambiguous_main_road'
            _, _, _, _, a, b = best
            ca, cb = chain(a), chain(b)
            if a in joins or b in joins.values() or a in branch_edges or b in branch_edges:
                return None, 'main_road_already_joined_or_bypass'
            if ca is None or cb is None or set(ca) & set(cb):
                return None, 'cycle_or_overlapping_chain'
            return best, None

        if self.min_logical_link_length > 0:
            targets = sorted({(a, 'upstream') for a,b,c in controlled} | {(b, 'downstream') for a,b,c in controlled})
            for edge, direction in targets:
                while True:
                    path = chain(edge)
                    if path is None:
                        break
                    length = sum(es[x].length for x in path)
                    if length > self.min_logical_link_length:
                        break
                    boundary = path[0] if direction == 'upstream' else path[-1]
                    node = es[boundary].source if direction == 'upstream' else es[boundary].target
                    # Re-evaluate the chain after every join, including already-aggregated candidates.
                    if hard(node) or reasons.get(node) not in soft:
                        stop = 'protected_boundary:' + reasons.get(node, 'unknown')
                        candidate = None
                    else:
                        candidate, stop = choose(boundary, direction)
                    if candidate is None:
                        unresolved.append(dict(signal_edge=edge, direction=direction, edges=path, length=length, node=node, reason=stop))
                        break
                    x, priority, lanes, angle, a, b = candidate
                    joins[a] = b
                    merged = chain(edge)
                    extensions.append(dict(signal_edge=edge, direction=direction, node=node, joined=[a,b],
                                           previous_length=length, new_length=sum(es[y].length for y in merged),
                                           angle=angle, candidate_priority=priority, candidate_motor_lanes=lanes))
        for b in bypasses:
            b['approach_joined'] = joins.get(b['approach'][0]) == b['approach'][1]
            b['departure_joined'] = joins.get(b['departure'][0]) == b['departure'][1]
        network = LogicalNetwork(es, conn, joins, reasons, bypasses, owners, str(self.path), self.classes,
                                 short_link_extensions=extensions, short_link_unresolved=unresolved,
                                 min_logical_link_length=self.min_logical_link_length,
                                 short_signal_lane_warning_length=self.short_signal_lane_warning_length)
        seen = set()
        for a,b,c in controlled:
            i = int(c.get('fromLane'))
            lane = f'{a}_{i}'
            if lane in seen or es[a].lanes[i][0] >= self.short_signal_lane_warning_length:
                continue
            seen.add(lane)
            link = network.links[network.edge_to_link[a]]
            network.quality_warnings.append(dict(code='short_signal_incoming_lane', lane=lane, tls=c.get('tl'),
                physical_length=es[a].lanes[i][0], logical_link=link.id, logical_length=link.length,
                message='Lane-head observation may underestimate demand on a very short physical lane; inspect and correct the SUMO network.'))
        # Only keep unresolved entries that still fall below the target after all joins.
        remaining = []
        for r in unresolved:
            link = network.links[network.edge_to_link[r['signal_edge']]]
            if link.length <= self.min_logical_link_length:
                remaining.append(dict(r, edges=list(link.edges), length=link.length))
        network.short_link_unresolved = remaining
        return network

    @staticmethod
    def warn_quality(network):
        if network.quality_warnings:
            warnings.warn(f'{len(network.quality_warnings)} extremely short signal-controlled incoming lane(s). '
                          'Lane-head demand can be underestimated; inspect the topology report and repair the physical network. '
                          + ', '.join(f"{r['tls']}:{r['lane']} ({r['physical_length']:.2f} m)" for r in network.quality_warnings),
                          RuntimeWarning, stacklevel=2)

    @staticmethod
    def _opposite(es, pairs):
        (a, b), (c, d) = pairs
        # Opposite directions at one geometric node; do not merge crossing straight roads.
        x, y = (_heading(es[a], True), _heading(es[c], True))
        return (
            x is not None and y is not None and (abs(math.degrees((y - x + math.pi) % (2 * math.pi) - math.pi)) >= 150)
        )
