"""Permission-aware lane resources for MP capacity.

A resource is a phase-specific *lane/movement share*. Rates in veh/s are
class-specific and may differ because eligible connections have different
signal/conflict factors. The fixed share across movements is unchanged.
Classes compete for the same resource time budget. Existing aggregate movement
pressure is retained; its contribution is apportioned by upstream state.
Storage uses a conservative class-subset receiving-space bound, no outflow.
"""

from dataclasses import dataclass
from collections import defaultdict
from math import isfinite, inf
from typing import Mapping
Movement = tuple[str, str]


@dataclass(frozen=True)
class Resource:
    """Phase-specific lane/movement capacity shared by eligible vehicle classes (vehicles/second)."""
    lane: str
    movement: Movement
    rates: Mapping[str, float]

    def __post_init__(self):
        if any((not isfinite(v) or v <= 0 for v in self.rates.values())):
            raise ValueError('Resource rates must be positive finite; omit unavailable classes')


@dataclass(frozen=True)
class ReceivingPool:
    """Non-overlapping receiving lanes with common permissions; capacity and occupancy in vehicles."""
    id: str
    allowed: frozenset[str]
    capacity: float
    occupancy: float

    def available(self, factor: float):
        if not (isfinite(self.capacity) and self.capacity >= 0 and isfinite(self.occupancy) and (self.occupancy >= 0)):
            raise ValueError('Invalid physical storage pool')
        return max(0.0, factor * self.capacity - self.occupancy)


def class_load(phases, demand):
    """Minimum total phase time fraction; demand keys ((a,b), class).

    z[p,r,c] is average flow over the complete horizon, so sum(z/rate)
    over classes using the same resource cannot exceed the phase fraction.
    Resource shares within a physical lane are already included in rates.
    Returns inf for an unserviceable positive demand, not silent pooling.
    """
    from scipy.optimize import linprog
    import numpy as np
    from scipy.sparse import lil_matrix
    phases = tuple((tuple(p) for p in phases))
    if not phases or any((not isfinite(v) or v < 0 for v in demand.values())):
        raise ValueError('Invalid phase set or offered flow')
    active = {k: v for k, v in demand.items() if v > 0}
    if not active:
        return 0.0
    for rs in phases:
        if len({(r.lane, r.movement) for r in rs}) != len(rs):
            raise ValueError('Duplicate physical lane/movement resource')
    # Collapse the single-demand-class-per-movement case exactly. This also
    # handles ordinary homogeneous traffic without an expanded LP.
    by_m = defaultdict(set)
    for m, c in active:
        by_m[m].add(c)
    if all((len(cs) == 1 for cs in by_m.values())):
        keys = list(active)
        ix = {k: i for i, k in enumerate(keys)}
        a = np.zeros((len(keys), len(phases)))
        for p, rs in enumerate(phases):
            for r in rs:
                for c in by_m.get(r.movement, ()):
                    a[ix[r.movement, c], p] += r.rates.get(c, 0.0)
        if any(np.max(a, axis=1) <= 0):
            return inf
        sol = linprog(
            np.ones(len(phases)),
            A_ub=-a,
            b_ub=-np.array([active[k] for k in keys]),
            bounds=(0, None),
            method='highs',
        )
    else:
        keys = list(active)
        ix = {k: i for i, k in enumerate(keys)}
        # alpha columns, then z columns. Only classes with actual positive
        # arrival demand need variables; no variables for unused class lanes.
        resources = []
        z = []
        seen = set()
        for p, rs in enumerate(phases):
            for r in rs:
                group = len(resources)
                eligible = []
                for c, rate in r.rates.items():
                    k = (r.movement, c)
                    if k in active:
                        eligible.append((c, rate))
                        seen.add(k)
                if not eligible:
                    continue
                resources.append((p, r))
                z.extend(((group, r.movement, c, rate) for c, rate in eligible))
        if seen != set(active):
            return inf
        P = len(phases)
        R = len(resources)
        a = lil_matrix((R + len(keys), P + len(z)))
        rhs = np.r_[np.zeros(R), [-active[k] for k in keys]]
        for i, (p, r) in enumerate(resources):
            a[i, p] = -1.0
        for j, (g, m, c, rate) in enumerate(z, P):
            a[g, j] = 1.0 / rate
            a[R + ix[m, c], j] = -1.0
        sol = linprog(np.r_[np.ones(P), np.zeros(len(z))], A_ub=a.tocsr(), b_ub=rhs, bounds=(0, None), method='highs')
    if sol.status == 2:
        return inf
    if not sol.success:
        raise RuntimeError(sol.message)
    return max(0.0, float(sol.fun))


def score_phase(resources, pressure, upstream_by_class, *, discount=1.0):
    """Preserve aggregate MP pressure; use class-state proportions for capacity.

    This scoring rule is an engineering extension, not a stability theorem.
    Eligible class contributions are disjoint. A shared resource is not
    replicated as full capacity for each class. If all classes have identical
    rate, exactly the aggregate MP score is obtained (up to roundoff).
    """
    if not isfinite(discount) or not 0 <= discount <= 1:
        raise ValueError('Invalid discount')
    by_m = defaultdict(dict)
    for (m, c), u in upstream_by_class.items():
        if not isfinite(u) or u < 0:
            raise ValueError('Invalid upstream state')
        if u > 0:
            by_m[m][c] = u
    if any((not isfinite(p) or p < 0 for p in pressure.values())):
        raise ValueError('Invalid pressure')
    total = {m: sum(us.values()) for m, us in by_m.items()}
    score = 0.0
    for r in resources:
        m = r.movement
        p = pressure.get(m, 0.0)
        if p == 0:
            continue
        if total.get(m, 0.0) <= 0:
            raise ValueError('Positive pressure without upstream state')
        effective = sum((u * r.rates.get(c, 0.0) for c, u in by_m[m].items())) / total[m]
        score += p * effective
    return discount * score


def receiving_limit(resources, receiving, possible_classes, *, factor=0.9, loss=0.0):
    """Robust nominal storage time bound for a declared possible inflow class set.

    Pool occupancy is physical occupancy, not pressure weights. For each subset
    of vehicle classes, its usable space is the union of accessible pools; the
    maximum phase discharge into that class subset is the sum of maximum
    eligible class rates per resource. Consider the closure of access unions,
    rather than count shared storage independently for each class. This is
    conservative for all allocations under the model, not a SUMO collision or
    real-world spillback guarantee. No predicted outflow; loss is equivalent
    service loss. Missing possible-class entries fail rather than assume all.
    """
    if not 0 < factor <= 1 or not isfinite(loss) or loss < 0:
        raise ValueError('Invalid storage parameters')
    groups = defaultdict(list)
    for r in resources:
        if r.movement not in possible_classes:
            raise ValueError(f'Missing class supply for {r.movement}')
        rates = {c: v for c, v in r.rates.items() if c in possible_classes[r.movement]}
        if rates:
            groups[r.movement[1]].append(rates)
    best = inf
    witnesses = []
    for b, rs in groups.items():
        if b not in receiving:
            raise ValueError(f'Missing receiving pools for {b}')
        pools = tuple(receiving[b])
        classes = set().union(*(set(r) for r in rs))
        if len({p.id for p in pools}) != len(pools):
            raise ValueError('Duplicate receiving storage pool')
        spaces = [p.available(factor) for p in pools]
        access = {c: frozenset((i for i, p in enumerate(pools) if c in p.allowed)) for c in classes}
        unions = {frozenset()}
        for a in set(access.values()):
            unions.update({u | a for u in unions})
            if len(unions) > 65536:
                raise ValueError('Too many receiving access unions for storage access-set enumeration')
        for union in unions:
            # Include every class whose entire access set is in this union.
            subset = {c for c, a in access.items() if a <= union}
            if not subset:
                continue
            rate = sum((max((r.get(c, 0.0) for c in subset), default=0.0) for r in rs))
            if rate <= 0:
                continue
            space = sum((spaces[i] for i in union))
            limit = loss + space / rate
            best = min(best, limit)
            witnesses.append(dict(
                link=b,
                classes=sorted(subset),
                pools=sorted(pools[i].id for i in union),
                space=space,
                rate=rate,
                limit=limit,
            ))
    return (best, sorted(witnesses, key=lambda r: (r['limit'], r['link'], r['classes'])))


class PermissionLoad:
    """Cache exact class demand vector; retain original LP for unaffected TLS."""

    def __init__(self, resources):
        self.resources = resources
        self.last_key = None
        self.last_value = None
        self.hits = 0
        self.solves = 0

    def __call__(self, demand):
        key = tuple(sorted(((k, v) for k, v in demand.items() if v != 0), key=lambda x: str(x[0])))
        if key == self.last_key:
            self.hits += 1
            return self.last_value
        self.solves += bool(key)
        self.last_value = class_load(self.resources, demand)
        self.last_key = key
        return self.last_value


def restricted_movements(phases):
    # A class eligible for a movement must not inherit capacity of another class.
    classes = defaultdict(set)
    for rs in phases:
        for r in rs:
            classes[r.movement].update(r.rates)
    return {
        r.movement for rs in phases for r in rs
        if set(r.rates) != classes[r.movement] or len(set(r.rates.values())) > 1
    }


def effective_service(resources, upstream, nominal):
    """State-weighted resource shares, without repeating a physical lane budget."""
    total = defaultdict(float)
    parts = defaultdict(dict)
    for (m, c), u in upstream.items():
        if u > 0:
            total[m] += u
            parts[m][c] = u
    result = defaultdict(float)
    for r in resources:
        m = r.movement
        if total[m] > 0:
            result[m] += sum((u * r.rates.get(c, 0.0) for c, u in parts[m].items())) / total[m]
    return {m: result[m] if total[m] > 0 else rate for m, rate in nominal.items()}


def permission_storage_interval(
    resources,
    receiving,
    possible_classes,
    planned,
    loss,
    *,
    factor,
    step,
    minimum,
    interval_grid
):
    from .timing import StorageDecision, _ceil_grid, _floor_grid, _validate_grid
    _validate_grid(step, interval_grid)
    limit, witnesses = receiving_limit(resources, receiving, possible_classes, factor=factor, loss=loss)
    shortest = _ceil_grid(minimum, interval_grid)
    allowed = _floor_grid(min(planned, limit), interval_grid)
    interval = max(shortest, allowed)
    excess = max((max(0.0, w['rate'] * max(0.0, interval - loss) - w['space']) for w in witnesses), default=0.0)
    return StorageDecision(interval, limit, limit < planned - 1e-08, allowed < shortest - 1e-08, excess)
