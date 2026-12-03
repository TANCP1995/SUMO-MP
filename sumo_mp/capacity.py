"""Fixed, phase-dependent average service rates. No queue-order prediction.
Public calibration inputs use veh/h except Python explicit service_rates (veh/s).
"""

from collections import Counter, defaultdict, deque
from math import isfinite
from pathlib import Path
import csv
import gzip
import xml.etree.ElementTree as ET

from .permissions import Resource, restricted_movements
from .network import _allows
DEFAULT_FACTORS = {'G': 1.0, 'g': 0.5, 'g_unopposed': 1.0, 's': 0.25, 's_unopposed': 0.5}


def _number(x, label, lo=0.0, hi=float('inf')):
    if isinstance(x, bool) or not isinstance(x, (int, float)) or (not isfinite(x)) or (not lo <= x <= hi):
        raise ValueError(f'Invalid {label}: {x!r}')
    return float(x)


class ConflictIndex:
    """Use junction request indices, NOT TLS indices. Unknown -> opposed default.
    Internal edge index + lane index identifies a junction connection, including
    split internal links. Crossing lanes are also matched by junction intLanes.
    """

    def __init__(self, path=None):
        self.lookup = defaultdict(set)
        self.requests = {}
        self.links = defaultdict(set)
        self.vias = defaultdict(list)
        self.lane_elements = {}
        if path is None:
            return
        path = Path(path)
        with (gzip.open if path.suffix == '.gz' else open)(path, 'rb') as f:
            root = ET.parse(f).getroot()
        edges = {e.get('id'): e for e in root.findall('edge')}
        junctions = {j.get('id'): j for j in root.findall('junction') if j.get('type') != 'internal'}
        lane_ids = {(e.get('id'), l.get('index')): l.get('id') for e in edges.values() for l in e.findall('lane')}
        self.lane_elements = {l.get('id'): l for e in edges.values() for l in e.findall('lane')}
        # The via lane can impose a narrower permission than either road lane.
        for c in root.findall('connection'):
            if c.get('tl') and c.get('linkIndex') is not None:
                self.vias[
                    c.get('tl'),
                    int(c.get('linkIndex')),
                    lane_ids.get((c.get('from'), c.get('fromLane'))),
                    lane_ids.get((c.get('to'), c.get('toLane')))
                ].append(c.get('via'))
        for jid, j in junctions.items():
            self.requests[jid] = {int(r.get('index')): r.get('response', '') for r in j.findall('request')}
        # Walk all connections, not the class-restricted logical network.
        for c in root.findall('connection'):
            a, b = (c.get('from'), c.get('to'))
            if a not in edges or b not in edges:
                continue
            e = edges[a]
            jid = e.get('to')
            via = c.get('via', '')
            if jid not in junctions:
                # Walkingarea-to-crossing connections may have no ordinary from/to node.
                if edges[b].get('function') != 'crossing':
                    continue
                target = lane_ids.get((b, c.get('toLane')))
                matches = [j for j, node in junctions.items() if target in node.get('intLanes', '').split()]
                if len(matches) != 1:
                    continue
                jid = matches[0]
                via = target
            req = self.requests[jid]
            if not req:
                continue
            prefix = ':' + jid + '_'
            idx = None
            if via and via.startswith(prefix):
                try:
                    base, lane = via[len(prefix):].split('_')
                    idx = int(base) + int(lane)
                except ValueError:
                    pass
            if idx not in req:
                # Crossing indices are often encoded as c0/w0 rather than numeric.
                lanes = junctions[jid].get('intLanes', '').split()
                if via in lanes and len(lanes) == len(req):
                    idx = lanes.index(via)
            if idx not in req:
                continue
            key = (jid, idx)
            tls = c.get('tl')
            link = c.get('linkIndex')
            self.links[key].add((tls, int(link) if tls and link is not None else None))
            if tls and link is not None:
                self.lookup[
                    tls,
                    int(link),
                    lane_ids.get((a, c.get('fromLane'))),
                    lane_ids.get((b, c.get('toLane')))
                ].add(key)

    def allowed_classes(self, tls, index, a, b, classes):
        vias = self.vias.get((tls, index, a, b), ())
        if not vias:
            return classes
        result = set()
        for via in vias:
            result.update(_allows(self.lane_elements[via], classes) if via in self.lane_elements else classes)
        return frozenset(result)

    def status(self, tls, index, a, b, state):
        keys = self.lookup.get((tls, index, a, b), set())
        if len(keys) != 1:
            return 'unknown'
        jid, idx = next(iter(keys))
        bits = self.requests[jid][idx]
        req = self.requests[jid]
        if len(bits) != len(req) or set(bits) - {'0', '1'} or set(req) != set(range(len(bits))):
            return 'unknown'
        unknown = False
        for i, bit in enumerate(reversed(bits)):
            if bit != '1':
                continue
            controls = self.links.get((jid, i), set())
            if not controls:
                unknown = True
                continue
            for owner, link in controls:
                if owner is None or owner != tls:
                    return 'opposed'
                # independent or other TLS: potentially active
                if link is None or not 0 <= link < len(state):
                    unknown = True
                    continue
                if state[link] in 'Ggs':
                    return 'opposed'
                if state[link] != 'r':
                    unknown = True
        return 'unknown' if unknown else 'unopposed'


def _check_override(rates, active, lane_rates):
    """Feasibility of allocating explicit rates to active physical lanes (max flow).
    Calibrated rates may override default shares and factors, not red or physical lane budget.
    """
    if not rates or not set(rates) <= set(active):
        raise ValueError('Service override contains red/unknown movement or is empty')
    for m, v in rates.items():
        _number(v, f'service rate {m}')
        if v <= 0:
            raise ValueError('Explicit rates must be positive; omit zero rates')
    graph = defaultdict(dict)
    source = ('source',)
    sink = ('sink',)
    total = sum(rates.values())

    def edge(a, b, c):
        graph[a][b] = c
        graph[b].setdefault(a, 0.0)
    for m, v in rates.items():
        edge(('m', m), sink, v)
        for lane in active[m]:
            edge(source, ('lane', lane), lane_rates[lane])
            edge(('lane', lane), ('m', m), total)
    flow = 0.0
    while True:
        parent = {source: None}
        q = deque([source])
        while q and sink not in parent:
            a = q.popleft()
            for b, c in graph[a].items():
                if c > 1e-10 and b not in parent:
                    parent[b] = a
                    q.append(b)
        if sink not in parent:
            break
        b = sink
        cap = total
        while parent[b] is not None:
            a = parent[b]
            cap = min(cap, graph[a][b])
            b = a
        b = sink
        while parent[b] is not None:
            a = parent[b]
            graph[a][b] -= cap
            graph[b][a] += cap
            b = a
        flow += cap
    if flow < total - 1e-08:
        raise ValueError('Service override exceeds active physical lane capacity; calibrate lane_saturation_flows too')


class MovementCapacityModel:
    """Average model, one lane budget split across distinct movements in every phase.
    factor_overrides keys: (tls, physical lane, (logical a,b), complete phase state).
    """

    def __init__(
        self,
        saturation_flow=1800.0,
        *,
        capacity_factors=None,
        lane_saturation_flows=None,
        lane_shares=None,
        factor_overrides=None,
        conflicts=None
    ):
        self.saturation = _number(saturation_flow, 'saturation_flow', 1e-12) / 3600
        self.factors = dict(DEFAULT_FACTORS)
        for k, v in (capacity_factors or {}).items():
            if k not in self.factors:
                raise ValueError(f'Unknown or immutable capacity factor: {k}')
            self.factors[k] = _number(v, k, 0, 1)
        self.lane_rates = (
            {k: _number(v, f'lane rate {k}', 1e-12) / 3600 for k, v in (lane_saturation_flows or {}).items()}
        )
        self.shares = {k: dict(v) for k, v in (lane_shares or {}).items()}
        for lane, ms in self.shares.items():
            for m, v in ms.items():
                _number(v, f'share {lane}/{m}', 0, 1)
            if not ms or abs(sum(ms.values()) - 1) > 1e-08:
                raise ValueError(f'{lane}: shares must sum to 1')
        self.overrides = {k: _number(v, f'factor override {k}', 0, 1) for k, v in (factor_overrides or {}).items()}
        self.conflicts = conflicts or ConflictIndex()
        self.rows = []
        self.used_lanes = set()
        self.used_overrides = set()
        self.override_rows = []
        self.resources = {}
        self.permission_rows = []
        self.legal_classes = {}
        self.restricted = {}
        self.movement_lane_counts = {}

    def build(self, tls, links, states, pair, service_rates=None, extra_movements=None, *, permissions=None):
        """links: tuple of TLS groups of (from lane,to lane). pair maps lanes to logical movement.
        Include optional uncontrolled movements sharing the same stop-line lane in budget.
        """
        by_lane = defaultdict(lambda: defaultdict(set))
        for i, group in enumerate(links):
            for a, b in group:
                m = pair(a, b)
                if m is not None:
                    by_lane[a][m].add((i, b))
        for a, ms in (extra_movements or {}).items():
            if a in by_lane:
                for m in ms:
                    by_lane[a].setdefault(m, set())
        # Fixed movement lane count: distinct physical approach lanes with a
        # legal connection receiving green in at least one candidate phase.
        # Shared lanes count once per movement; fixed shares stay in the numerator.
        self.movement_lane_counts[tls] = dict(Counter(
            m for a, ms in by_lane.items() for m, conns in ms.items()
            if any(state[i] in 'Ggs' for state in states for i, _ in conns)
        ))
        shares = {}
        lane_rates = {}
        for a, ms in by_lane.items():
            self.used_lanes.add(a)
            lane_rates[a] = self.lane_rates.get(a, self.saturation)
            shares[a] = self.shares.get(a, {m: 1 / len(ms) for m in ms})
            if set(shares[a]) != set(ms):
                raise ValueError(f'{a}: lane_shares must cover exactly legal movements {sorted(ms)}')
        legal = defaultdict(set)
        if permissions is not None:
            for a, ms in by_lane.items():
                for m, conns in ms.items():
                    for i, b in conns:
                        legal[m].update(permissions(i, a, b))
        self.legal_classes[tls] = dict(legal)
        missing = set()
        result = {}
        for state in states:
            if len(state) != len(links):
                raise ValueError(f'{tls}: phase length mismatch')
            rates = defaultdict(float)
            active = defaultdict(set)
            resources = []
            for a, ms in sorted(by_lane.items()):
                for m, conns in sorted(ms.items()):
                    # Several connections to same logical movement share one allocation.
                    # Use mean across DISTINCT signal indices (not destination lane count).
                    groups = defaultdict(list)
                    for i, b in sorted(conns):
                        color = state[i]
                        status = 'not_applicable'
                        if color in 'gs':
                            status = self.conflicts.status(tls, i, a, b, state)
                        factor = self.factors.get(
                            color,
                            0.0
                        ) if status != 'unopposed' else self.factors[color + '_unopposed']
                        groups[i].append((color, status, factor))
                    factors = [sum((x[2] for x in values)) / len(values) for values in groups.values()]
                    factor = sum(factors) / len(factors) if factors else 0.0
                    key = (tls, a, m, state)
                    green = any((state[i] in 'Ggs' for i in groups))
                    if key in self.overrides:
                        if not green and self.overrides[key] > 0:
                            raise ValueError(f'Positive factor for red/uncontrolled movement {key}')
                        factor = self.overrides[key]
                        self.used_overrides.add(key)
                    if green:
                        active[m].add(a)
                    rate = lane_rates[a] * shares[a][m] * factor
                    if rate > 0:
                        rates[m] += rate
                    if permissions is not None:
                        # Recompute factors over connections legal for each class.
                        # Keep the original fixed physical lane/movement share.
                        class_groups = defaultdict(lambda: defaultdict(list))
                        for i, b in sorted(conns):
                            color = state[i]
                            status = self.conflicts.status(tls, i, a, b, state) if color in 'gs' else 'not_applicable'
                            f = self.factors.get(
                                color,
                                0.0
                            ) if status != 'unopposed' else self.factors[color + '_unopposed']
                            for cls in permissions(i, a, b):
                                class_groups[cls][i].append(f)
                        class_rates = {}
                        for cls, cg in class_groups.items():
                            cf = sum((sum(fs) / len(fs) for fs in cg.values())) / len(cg)
                            if key in self.overrides and any((state[i] in 'Ggs' for i in cg)):
                                cf = self.overrides[key]
                            cr = lane_rates[a] * shares[a][m] * cf
                            if cr > 0:
                                class_rates[cls] = cr
                        if class_rates:
                            resources.append(Resource(a, m, class_rates))
                            if any((abs(cr - rate) > 1e-12 for cr in class_rates.values())):
                                missing.add(m)
                        elif rate > 0:
                            missing.add(m)
                    self.rows.append(dict(
                        tls=tls,
                        phase_state=state,
                        lane=a,
                        from_link=m[0],
                        to_link=m[1],
                        signal_states='|'.join((f'{i}:{state[i]}' for i in groups)),
                        connection_details='|'.join(
                            f'{i}:{b}:'
                            f"{self.conflicts.status(tls, i, a, b, state) if state[i] in 'gs' else 'not_applicable'}"
                            for i, b in sorted(conns)
                        ),
                        conflicts='|'.join(sorted({x[1] for v in groups.values() for x in v})),
                        saturation_veh_h=lane_rates[a] * 3600,
                        share=shares[a][m],
                        factor=factor,
                        nominal_veh_h=rate * 3600,
                        factor_override=key in self.overrides,
                        explicit_matrix=state in (service_rates or {})
                    ))
            override = (service_rates or {}).get(state)
            if override is not None:
                _check_override(override, active, lane_rates)
                rates = dict(override)
            if permissions is not None:
                self.resources[tls, state] = tuple(resources)
            result[state] = dict(rates)
            for m, v in sorted(rates.items()):
                self.override_rows.append(dict(
                    tls=tls,
                    phase_state=state,
                    from_link=m[0],
                    to_link=m[1],
                    service_veh_h=v * 3600,
                    source='explicit' if override is not None else 'average'
                ))
        if set(service_rates or {}) - set(states):
            raise ValueError(f'{tls}: service_rates contains unknown/non-candidate phase')
        if permissions is not None:
            raw = [self.resources[tls, state] for state in states]
            self.restricted[tls] = missing | restricted_movements(raw) | {
                r.movement for rs in raw for r in rs if set(r.rates) != legal[r.movement]
            }
        if permissions is not None and service_rates:
            # Movement-only overrides cannot describe heterogeneous lane allocation.
            if self.restricted[tls]:
                raise ValueError(
                    f'{tls}: movement-only service_rates override cannot allocate permission-restricted lanes; '
                    'use lane calibration instead'
                )
            for state in service_rates:
                self.resources[tls, state] = tuple(
                    Resource('override:' + str(m), m, {c: v for c in legal[m]})
                    for m, v in result[state].items() if legal[m]
                )
        if permissions is not None:
            for state in states:
                for r in self.resources[tls, state]:
                    for cls, cr in sorted(r.rates.items()):
                        self.permission_rows.append(dict(
                            tls=tls,
                            phase_state=state,
                            lane=r.lane,
                            from_link=r.movement[0],
                            to_link=r.movement[1],
                            vehicle_class=cls,
                            service_veh_h=cr * 3600
                        ))
        return result

    def validate_used(self):
        unused = (set(self.lane_rates) | set(self.shares)) - self.used_lanes
        if unused:
            raise ValueError(f'Unused lane calibration(s): {sorted(unused)}')
        if set(self.overrides) - self.used_overrides:
            raise ValueError('Unused factor_overrides: check TLS, lane, logical movement and phase state')

    def write_report(self, path):
        """Write lane, movement and vehicle-class service rates as CSV files (vehicles/hour)."""
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        for target, rows in (
            (path, self.rows),
            (path.with_name(path.stem + '_movements.csv'), self.override_rows),
            (path.with_name(path.stem + '_permissions.csv'), self.permission_rows)
        ):
            if rows:
                with target.open('w', newline='', encoding='utf-8') as f:
                    w = csv.DictWriter(f, fieldnames=list(rows[0]))
                    w.writeheader()
                    w.writerows(rows)


def load_capacity_config(path):
    """JSON calibration file. List records preserve tuple identifiers losslessly."""
    import json
    with open(path, encoding='utf-8') as f:
        raw = json.load(f)
    allowed = {
        'saturation_flow',
        'capacity_factors',
        'lane_saturation_flows',
        'lane_shares',
        'factor_overrides',
        'service_rates'
    }
    if not isinstance(raw, dict) or set(raw) - allowed:
        raise ValueError('Unknown capacity configuration field')
    out = {k: v for k, v in raw.items() if k in {'saturation_flow', 'capacity_factors', 'lane_saturation_flows'}}

    def add(d, k, v):
        if k in d:
            raise ValueError(f'Duplicate calibration entry {k}')
        d[k] = v

    def movement(r):
        return (r['from_link'], r['to_link'])
    if 'lane_shares' in raw:
        d = {}
        for r in raw['lane_shares']:
            add(d.setdefault(r['lane'], {}), movement(r), r['share'])
        out['lane_shares'] = d
    if 'factor_overrides' in raw:
        d = {}
        for r in raw['factor_overrides']:
            add(d, (r['tls'], r['lane'], movement(r), r['phase_state']), r['factor'])
        out['factor_overrides'] = d
    if 'service_rates' in raw:
        d = {}
        for r in raw['service_rates']:
            add(d.setdefault(r['tls'], {}).setdefault(r['phase_state'], {}), movement(r), r['service_veh_h'] / 3600)
        out['service_rates'] = d
    return out
