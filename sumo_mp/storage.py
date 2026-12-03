"""Movement-aware receiving-space approximation on unique physical lane resources.

Queue tails are observed positions, not penetration-scaled vehicle counts.
Shared lane metres are allocated once via a capacitated bipartite flow.
"""
from collections import Counter, defaultdict, deque
from collections.abc import Mapping
from math import inf, isfinite
from pathlib import Path
import xml.etree.ElementTree as ET
from .network import canonical_class
from .timing import StorageDecision, _ceil_grid, _floor_grid, _validate_grid


class MovementStorage:
    def __init__(self, network, receiving_links, *, jam_density, factor, stop_speed, cv_types=None, turning="route-intent"):
        self.network = network
        self.factor = factor
        self.density = jam_density
        self.stop_speed = stop_speed
        self.cv_types = cv_types
        if turning not in ('route-intent', 'rolling'):
            raise ValueError('storage_turning must be route-intent or rolling')
        self.turning = turning
        self.links = {}
        self.lanes = {}
        self.access = defaultdict(set)
        self.targets = {}
        self.direct_next = defaultdict(set)
        outgoing = defaultdict(list)
        for (a, out), connections in network.connections.items():
            outgoing[a].append((out, connections))
        # Respect static changeLeft/changeRight class permissions on upstream
        # sections where present. Runtime lane-changing remains SUMO's job.
        changes = {}
        if network.source and Path(network.source).is_file():
            for lane in ET.parse(network.source).getroot().iter('lane'):
                for attr in ('changeLeft', 'changeRight'):
                    if attr in lane.attrib:
                        changes[lane.get('id'), attr] = {canonical_class(c) for c in lane.get(attr).split()}
        def lateral(lane, j, i, classes):
            allowed = changes.get((lane, 'changeLeft' if j > i else 'changeRight'))
            return classes if allowed is None or 'all' in allowed else classes & allowed
        # For each physical lane, propagate the legal onward movements/classes
        # backwards through same-link connections. On pre-terminal sections,
        # permit lateral access to adjacent compatible lanes (a geometric
        # approximation; does not promise a successful microscopic lane change).
        for b in sorted(receiving_links):
            link = network.links[b]
            self.links[b] = []
            reachable = defaultdict(set)
            entry_reachable = defaultdict(set)
            targets = {(b, c) for c in network.successors.get(b, ())}
            self.targets[b] = tuple(sorted(targets, key=str))
            for e in reversed(link.edges):
                edge = network.edges[e]
                for i, (length, _, classes) in edge.lanes.items():
                    lane = f'{e}_{i}'
                    self.links[b].append(lane)
                    self.lanes[lane] = (b, length, classes)
                    # Route termination on a link is always a physical occupancy.
                    reachable[lane].update(((b, None), c) for c in classes)
                for out, connections in outgoing[e]:
                    for conn in connections:
                        i, j = int(conn.get('fromLane')), int(conn.get('toLane'))
                        lane, dest = f'{e}_{i}', f'{out}_{j}'
                        classes = edge.lanes[i][2] & network.edges[out].lanes[j][2]
                        if network.joins.get(e) == out:
                            reachable[lane].update((m, c) for m, c in entry_reachable[dest] if c in classes)
                            self.direct_next[lane].add(dest)
                        elif network.edge_to_link[out] != b:
                            reachable[lane].update(((b, network.edge_to_link[out]), c) for c in classes)
                # At entry to any physical segment, lateral access may make a
                # later stop-line lane reachable. But storage in a *terminal*
                # lane remains allocated to its own stop-line movements only.
                for i in edge.lanes:
                    lane = f'{e}_{i}'
                    entry_reachable[lane].update(reachable[lane])
                changed = True
                while changed:
                    changed = False
                    for i, (_, _, classes) in edge.lanes.items():
                        lane = f'{e}_{i}'
                        for j in (i - 1, i + 1):
                            if j not in edge.lanes:
                                continue
                            permitted = lateral(lane, j, i, classes)
                            before = len(entry_reachable[lane])
                            entry_reachable[lane].update((m, c) for m, c in entry_reachable[f'{e}_{j}'] if c in permitted)
                            changed |= len(entry_reachable[lane]) != before
                if e != link.edges[-1]:
                    for i in edge.lanes:
                        lane = f'{e}_{i}'
                        reachable[lane].update(entry_reachable[lane])
            for lane in self.links[b]:
                for key in reachable[lane]:
                    self.access[key].add(lane)
        self.access = {k: frozenset(v) for k, v in self.access.items()}
        self.spaces = {}
        self.sample_lanes = set()
        self.tail_lanes = set()
        self.counts = Counter()
        self.class_counts = defaultdict(Counter)
        self.onward_counts = defaultdict(Counter)
        self.turns = {}
        self.last_diagnostics = {}
        self.trace_enabled = False
        self.last_trace = None
        self.tails = {}

    def snapshot(self, vehicles, turns):
        """One read-only decision snapshot. Tail is furthest-upstream stopped front minus jam spacing."""
        tails = {}
        stopped = []
        moving_lanes = set()
        self.sample_lanes = set()
        self.counts = Counter()
        self.class_counts = defaultdict(Counter)
        self.onward_counts = defaultdict(Counter)
        self.turns = turns
        for v in vehicles:
            if self.cv_types is not None and v.type_id not in self.cv_types:
                continue
            self.counts[v.movement] += 1
            self.class_counts[v.movement][v.vehicle_class] += 1
            if v.onward_movement is not None and v.onward_movement[0] == v.movement[1]:
                self.onward_counts[v.movement, v.vehicle_class][v.onward_movement] += 1
            lane = v.lane_id
            if lane not in self.lanes or v.lane_position is None:
                continue
            if not (isfinite(v.lane_position) and v.lane_position >= 0 and isfinite(v.speed) and v.speed >= 0):
                raise ValueError('Invalid queue-tail observation')
            self.sample_lanes.add(lane)
            if v.speed <= self.stop_speed:
                _, length, _ = self.lanes[lane]
                tail = max(0.0, min(length, v.lane_position) - 1 / self.density)
                tails[lane] = min(tails.get(lane, length), tail)
                stopped.append((lane, v.movement, v.vehicle_class))
            else:
                moving_lanes.add(lane)
        self.direct_tail_lanes = set(tails)
        self.propagated_lanes = set()
        # A stopped sampled vehicle upstream of a uniquely identifiable continuation is
        # evidence of a possible compact queue through that continuation.
        # Fill ONLY this unique same-movement path, not every parallel lane.
        # Do not infer continuity through a lane with moving sample evidence.
        # Full observation uses only its directly measured lane tails.
        if self.cv_types is not None:
            for lane, movement, cls in stopped:
                allowed = self.access.get((movement, cls), frozenset())
                visited = {lane}
                while True:
                    options = (self.direct_next.get(lane, set()) & allowed) - visited
                    if len(options) != 1:
                        break
                    dest = next(iter(options))
                    if dest in moving_lanes:
                        break
                    tails[dest] = 0.0
                    self.propagated_lanes.add(dest)
                    visited.add(dest)
                    lane = dest
        self.tail_lanes = set(tails)
        self.tails = tails
        self.spaces = {lane: max(0.0, self.density * (self.factor * length - (length - tails.get(lane, length))))
                       for lane, (_, length, _) in self.lanes.items()}

    def _row(self, b):
        # Preserve physical movement identities; never use pressure aliases.
        targets = self.targets[b]
        row = {m: float(self.turns.get(m, 0.0)) for m in targets + ((b, None),)}
        if any(not isfinite(x) or x < 0 for x in row.values()):
            raise ValueError('Invalid storage turn ratios')
        total = sum(row.values())
        if total > 0:
            return {m: p / total for m, p in row.items() if p > 0}
        return {m: 1 / len(targets) for m in targets} if targets else {(b, None): 1.0}

    def _source_groups(self, phase, resources, loss, exclude=()):
        # Use physical service rates, not lane-average scoring or person weights.
        legal = defaultdict(set)
        for r in resources:
            legal[r.movement].update(r.rates)
        items = []
        intent_sources = set()
        rolling_sources = set()
        for m, rate in phase.service.items():
            if m in exclude:
                continue
            b = m[1]
            if b not in self.links:
                continue
            stock = self.counts[m] if self.cv_types is None else inf
            if stock <= 0:
                continue
            classes = self.class_counts[m]
            possible = legal.get(m) or set().union(*(self.lanes[l][2] for l in self.links[b]))
            # Class mixture from the physical observation sample; for unknown
            # composition use a robust class-access constraint per target.
            observed = {c: n for c, n in classes.items() if c in possible}
            if observed and resources:
                total = sum(observed.values())
                rate = sum(sum(n * r.rates.get(c, 0.0) for c, n in observed.items()) / total
                           for r in resources if r.movement == m)
            if rate <= 0:
                continue
            row = self._row(b)
            parts = []
            if observed:
                total = sum(observed.values())
                for c, n in observed.items():
                    # Do not assign a vehicle class to illegal onward turns.
                    conditional = self.onward_counts.get((m, c)) if self.turning == 'route-intent' else None
                    if conditional:
                        norm = sum(conditional.values())
                        # A sampled route that has no modeled access must remain
                        # visible as an unmet receiving constraint, not disappear.
                        parts.extend((self.access.get((j, c), frozenset()), n / total * p / norm)
                                     for j, p in conditional.items())
                        intent_sources.add(m)
                    else:
                        rolling_sources.add(m)
                        valid = {j: p for j, p in row.items() if self.access.get((j, c))}
                        norm = sum(valid.values())
                        if not norm:
                            parts.append((frozenset(), n / total))
                        else:
                            parts.extend((self.access[j, c], n / total * p / norm) for j, p in valid.items())
            else:
                rolling_sources.add(m)
                for j, p in row.items():
                    sets = [self.access[j, c] for c in sorted(possible) if self.access.get((j, c))]
                    # Unknown sampled class mix: retain every possible access set.
                    # Robust shared-space feasibility considers the worst class
                    # assignment, not the intersection of unrelated pools.
                    options = tuple(sorted(set(sets), key=lambda a: tuple(sorted(a))))
                    access = options[0] if len(options) == 1 else options if options else frozenset()
                    parts.append((access, p))
            items.append((b, rate, stock, loss[m] if isinstance(loss, Mapping) else loss, parts))
        return items, intent_sources, rolling_sources

    def interval(self, phase, resources, planned, loss, *, step, minimum, interval_grid, exclude=()):
        _validate_grid(step, interval_grid)
        shortest = _ceil_grid(minimum, interval_grid)
        if shortest > planned + 1e-8:
            raise ValueError('Storage execution floor exceeds planned interval')
        items, intent_sources, rolling_sources = self._source_groups(phase, resources, loss, exclude)
        links = {b for b, *_ in items}
        lanes = {l for b in links for l in self.links[b]}
        def deficits(T):
            groups = defaultdict(Counter)
            for b, rate, stock, interruption, parts in items:
                discharge = min(stock, rate * max(0.0, T - interruption))
                for access, share in parts:
                    groups[b][access] += discharge * share
            return {b: robust_allocation_deficit(g, self.spaces) for b, g in groups.items()}
        planned_deficit = deficits(planned)
        constrained = any(v > 1e-8 for v in planned_deficit.values())
        if not constrained:
            executed, limit = planned, inf
        else:
            # Monotone feasibility on the same VT grid, without solving for
            # every candidate interval. Clearance is respected even if infeasible.
            lo, hi = 0, int(round(planned / interval_grid))
            while hi - lo > 1:
                mid = (lo + hi) // 2
                if max(deficits(mid * interval_grid).values(), default=0.0) <= 1e-8:
                    lo = mid
                else:
                    hi = mid
            limit = lo * interval_grid
            executed = max(shortest, limit)
        executed_deficit = deficits(executed) if constrained else planned_deficit
        excess = max(executed_deficit.values(), default=0.0) if constrained else 0.0
        if self.trace_enabled:
            self.last_trace = {'sources': items, 'planned_deficits': planned_deficit, 'executed_deficits': executed_deficit}
        self.last_diagnostics = {
            'storage_tail_lanes': len(lanes & self.tail_lanes),
            'storage_direct_tail_lanes': len(lanes & self.direct_tail_lanes),
            'storage_inferred_tail_lanes': len(lanes & self.propagated_lanes),
            'storage_route_intent_sources': len(intent_sources),
            'storage_rolling_sources': len(rolling_sources),
            'storage_sample_lanes': len(lanes & self.sample_lanes),
            'storage_no_sample_lanes': len(lanes - self.sample_lanes),
            'storage_limiting_link': max(planned_deficit, key=planned_deficit.get) if constrained else '',
        }
        return StorageDecision(executed, limit, constrained, excess > 1e-8, excess)


def allocation_deficit(demands, spaces):
    """Max-flow shortfall (vehicles), counting each shared lane capacity once.

    Fast path for independent exclusive groups; otherwise use a small residual
    graph and augmenting paths. Fractional predicted vehicles are intentional.
    """
    groups = [(a, v) for a, v in demands.items() if v > 1e-10]
    if not groups:
        return 0.0
    total = sum(v for a, v in groups)
    used = set()
    independent = True
    for access, _ in groups:
        if used & access:
            independent = False
        used.update(access)
    if independent:
        return sum(max(0.0, v - sum(spaces.get(l, 0.0) for l in a)) for a, v in groups)
    source, sink = ('source',), ('sink',)
    graph = defaultdict(dict)
    def edge(a, b, capacity):
        graph[a][b] = capacity
        graph[b].setdefault(a, 0.0)
    for i, (access, demand) in enumerate(groups):
        node = ('demand', i)
        edge(source, node, demand)
        for lane in sorted(access):
            edge(node, ('lane', lane), total)
    for lane in sorted(used):
        edge(('lane', lane), sink, spaces.get(lane, 0.0))
    flow = 0.0
    while True:
        prev = {source: None}
        queue = deque([source])
        while queue and sink not in prev:
            a = queue.popleft()
            for b, cap in graph[a].items():
                if cap > 1e-10 and b not in prev:
                    prev[b] = a
                    queue.append(b)
        if sink not in prev:
            break
        value = inf
        b = sink
        while prev[b] is not None:
            a = prev[b]
            value = min(value, graph[a][b])
            b = a
        b = sink
        while prev[b] is not None:
            a = prev[b]
            graph[a][b] -= value
            graph[b][a] += value
            b = a
        flow += value
    return max(0.0, total - flow)


def robust_allocation_deficit(demands, spaces):
    """Worst-case Hall deficit when an unobserved class may use any access set.

    Keys are either a known frozenset of lanes, or a tuple of alternative
    frozensets. A source may belong to any of its alternatives. Checking
    unions of possible access sets captures every binding Hall constraint.
    Fall back to the conservative common-access approximation only for
    pathological topologies with more than 4096 distinct access unions.
    """
    if all(isinstance(a, frozenset) for a in demands):
        return allocation_deficit(demands, spaces)
    groups = [(a if isinstance(a, tuple) else (a,), v) for a, v in demands.items() if v > 1e-10]
    unions = {frozenset()}
    for a in sorted({a for options, _ in groups for a in options}, key=lambda a: tuple(sorted(a))):
        unions.update({u | a for u in unions})
        if len(unions) > 4096:
            conservative = Counter()
            for options, v in groups:
                conservative[frozenset.intersection(*options)] += v
            return allocation_deficit(conservative, spaces)
    return max(0.0, max((sum(v for options, v in groups if any(a <= u for a in options))
                         - sum(spaces.get(l, 0.0) for l in u) for u in unions), default=0.0))
