"""Independent upstream/downstream vehicle weights and phase scoring (veh/s)."""

from dataclasses import dataclass
from math import isfinite
from typing import Mapping, Iterable, Callable
Movement = tuple[str, str | None]
METHODS = ('q', 'q-halt', 'pw', 'cv-mp')
LEGACY_METHODS = ('q-density', 'cv')


def normalize_pressure(method: str, length_weighted: bool | None = None) -> tuple[str, bool]:
    """Resolve the four built-in models and backwards-compatible aliases.

    Length weighting applies only to Q/Halt-Q, using the whole logical-link
    length on each side. PW and CV always retain their own built-in weights.
    None means unspecified, so the legacy alias can set its historical default.
    """
    if length_weighted is not None and not isinstance(length_weighted, bool):
        raise TypeError('length_weighted must be True, False or None')
    if method == 'q-density':
        if length_weighted is False:
            raise ValueError('q-density requires length_weighted=True; use q for unweighted counts')
        return 'q', True
    if method == 'cv':
        method = 'cv-mp'
    if method not in METHODS:
        raise ValueError('pressure must be q, q-halt, pw or cv-mp')
    if method in ('pw', 'cv-mp') and length_weighted:
        raise ValueError('length_weighted is only available for q and q-halt; pw and cv-mp have intrinsic weights')
    return method, bool(length_weighted)


@dataclass(frozen=True)
class Phase:
    """A candidate SUMO signal state with positive movement service rates in vehicles/second."""
    state: str
    service: Mapping[Movement, float]

    def __post_init__(self):
        if not self.state or any((c not in 'rGgs' for c in self.state)) or (not any((c in 'Ggs' for c in self.state))):
            raise ValueError('Phase must be an approved service state (r/G/g/s).')
        if not self.service or any((not isfinite(v) or v <= 0 for v in self.service.values())):
            raise ValueError('Positive finite movement service rates required.')


@dataclass(frozen=True)
class VehicleState:
    """Observation of a vehicle on a logical-link visit.

    elapsed and free_flow_time are in seconds, speed in m/s, progress is a
    fraction of the full logical-link length and link_length is in metres.
    A terminal movement has no outgoing link. Physical occupancy is independent
    of the pressure_eligible flag.
    """
    movement: Movement
    elapsed: float
    speed: float
    progress: float
    type_id: str
    free_flow_time: float
    link_length: float | None = None
    vehicle_id: str | None = None
    vehicle_class: str = 'passenger'
    person_count: int | None = None
    pressure_eligible: bool = True
    lane_id: str | None = None
    lane_position: float | None = None
    onward_movement: Movement | None = None
Weight = Callable[[VehicleState], float]


def movement_states(
    vehicles: Iterable[VehicleState],
    method: str,
    vehicle_types: frozenset[str] | None = None,
    stop_speed: float = 0.1,
    *,
    side='upstream',
    length_weighted: bool | None = None,
    weight: Weight | None = None,
    vehicle_weight: Weight | None = None,
    class_states=None
) -> dict[Movement, float]:
    """Sum the selected per-vehicle weights by movement for one side of the pressure."""
    method, length_weighted = normalize_pressure(method, length_weighted)
    if side not in ('upstream', 'downstream'):
        raise ValueError('Unknown pressure side')
    w: dict[Movement, float] = {}
    for v in vehicles:
        if not v.pressure_eligible:
            continue
        if v.movement[1] is None:
            # sink convention; still included in occupancy
            continue
        if vehicle_types is not None and v.type_id not in vehicle_types:
            continue
        if weight is not None:
            value = float(weight(v))
        elif method in ('q', 'q-halt'):
            value = 1.0 if method == 'q' else float(v.speed <= stop_speed)
            if length_weighted:
                if v.link_length is None or not isfinite(v.link_length) or v.link_length <= 0:
                    raise ValueError('length_weighted requires a positive finite logical link length')
                value /= v.link_length
        elif method == 'pw':
            if not isfinite(v.progress):
                raise ValueError('Invalid vehicle position')
            x = min(1.0, max(0.0, v.progress))
            value = x if side == 'upstream' else 1.0 - x
        else:
            if not isfinite(v.free_flow_time) or v.free_flow_time <= 0:
                raise ValueError('CV-MP requires a positive finite free-flow travel time')
            value = max(0.0, v.elapsed) / v.free_flow_time
        if not isfinite(value) or value < 0:
            raise ValueError('Vehicle weights must be finite and nonnegative')
        multiplier = 1.0 if vehicle_weight is None else float(vehicle_weight(v))
        if not isfinite(multiplier) or multiplier < 0:
            raise ValueError('Vehicle priority multipliers must be finite and nonnegative')
        value *= multiplier
        if not isfinite(value):
            raise ValueError('Weighted state must be finite')
        w[v.movement] = w.get(v.movement, 0.0) + value
        if class_states is not None:
            k = (v.movement, v.vehicle_class)
            class_states[k] = class_states.get(k, 0.0) + value
    return w
VEHICLE_WEIGHT_SCOPES = ('both', 'upstream', 'upstream-mean')


def state_pair(
    vehicles,
    method,
    vehicle_types=None,
    stop_speed=0.1,
    *,
    length_weighted: bool | None = None,
    upstream_weight=None,
    downstream_weight=None,
    vehicle_weight=None,
    vehicle_weight_scope='both',
    upstream_by_class=None
):
    """Aggregate each side; priority multipliers can apply to the upstream side only.

    The state functions, vehicle-type filter, and stop eligibility apply to both sides. Reuse an
    aggregation only if both its state function and priority multiplier agree.
    """
    method, length_weighted = normalize_pressure(method, length_weighted)
    if vehicle_weight_scope == 'upstream-mean':
        raise ValueError('upstream-mean needs a target-specific receiving state; use MPController or upstream_mean_state_pair')
    if vehicle_weight_scope not in VEHICLE_WEIGHT_SCOPES:
        raise ValueError('vehicle_weight_scope must be both or upstream')
    downstream_priority = vehicle_weight if vehicle_weight_scope == 'both' else None
    vehicles = tuple(vehicles)
    u = movement_states(
        vehicles,
        method,
        vehicle_types,
        stop_speed,
        length_weighted=length_weighted,
        weight=upstream_weight,
        vehicle_weight=vehicle_weight,
        class_states=upstream_by_class
    )
    if (
        vehicle_weight is downstream_priority
        and upstream_weight is downstream_weight
        and (upstream_weight is not None or method != 'pw')
    ):
        return (u, u)
    d = movement_states(
        vehicles,
        method,
        vehicle_types,
        stop_speed,
        side='downstream',
        length_weighted=length_weighted,
        weight=downstream_weight,
        vehicle_weight=downstream_priority
    )
    return (u, d)


def downstream_state(turns, d):
    """Compute each receiving-link state from its onward movement weights and turning probabilities."""
    totals, downstream = ({}, {})
    for m, r in turns.items():
        if not isfinite(r) or not 0 <= r <= 1:
            raise ValueError('Invalid turning probability')
        totals[m[0]] = totals.get(m[0], 0.0) + r
        downstream[m[0]] = downstream.get(m[0], 0.0) + r * d.get(m, 0.0)
    if any((v > 1 + 1e-08 for v in totals.values())):
        raise ValueError('Turning probabilities on a link sum to more than one')
    return downstream


def pressures(
    weights: Mapping[Movement, float],
    turns: Mapping[Movement, float],
    movements: Iterable[Movement],
    *,
    downstream_weights=None
) -> dict[Movement, float]:
    """Nonnegative movement pressure. Never propagate pressure recursively."""
    downstream = downstream_state(turns, weights if downstream_weights is None else downstream_weights)
    return {m: max(0.0, weights.get(m, 0.0) - downstream.get(m[1], 0.0)) for m in movements}


def transition_state(old: str, new: str, *, all_red=False) -> str:
    """Keep identical service indications; terminate changed green permissions.

    Never introduce a new green during clearance. G/g priority changes are
    deliberately interrupted, as are changed stop-and-proceed indications.
    An explicit all-red stage is handled separately by the controller.
    """
    if len(old) != len(new):
        raise ValueError('Phase width mismatch')
    return ''.join(a if not all_red and a == b and a in 'Ggs' else 'y' if a in 'Gg' else 'r'
                   for a, b in zip(old, new))


def continuous_movements(old, new, indices, *, all_red=False, departing=False):
    """Candidate movements whose entire target service stays available.

    With partial connection interruption, score conservatively with the full
    movement loss; no claim of uninterrupted service for a changing lane set.
    A missing index map cannot establish continuity.
    """
    if all_red and not departing:
        return frozenset()
    return frozenset(m for m in new.service if m in old.service
                     and new.service[m] <= old.service[m] + 1e-10
                     and (active := {i for i in indices.get(m, ()) if new.state[i] in 'Ggs'})
                     and all(old.state[i] == new.state[i] or (departing and old.state[i] in 'Gg' and new.state[i] in 'Gg') for i in active))


def select_phase(
    phases: tuple[Phase, ...],
    pressure: Mapping[Movement, float],
    current: int,
    tolerance: float = 1e-09,
    *,
    interval=None,
    loss=0.0,
    red_times=None,
    scoring_rates=None,
    urgent_movements=(),
    continuous=None,
    eligible_phases=None,
    signed_pressure=False,
    phase_pressures=None,
) -> tuple[int, tuple[float, ...]]:
    """Service-weighted pressure with movement-specific switching discount.

    `continuous[i]` lists movements with uninterrupted target service for a
    transition from current to i. Without physical metadata retain the
    conservative full discount on switching. `eligible_phases` restricts
    selection, not the returned score vector.
    """
    if not phases or not 0 <= current < len(phases):
        raise ValueError('Invalid phase set/current index')
    if not isfinite(loss) or loss < 0 or (interval is not None and (not isfinite(interval) or interval <= 0)):
        raise ValueError('Invalid selection loss or interval')
    if any(not isfinite(v) for v in pressure.values()):
        raise ValueError('Invalid pressure')
    allowed = tuple(range(len(phases))) if eligible_phases is None else tuple(sorted(set(eligible_phases)))
    if not allowed or any(not 0 <= i < len(phases) for i in allowed):
        raise ValueError('Invalid eligible phase set')
    discount = 1.0 if interval is None else max(0.0, 1.0 - loss / interval)
    continuous = continuous if continuous is not None else (frozenset(),) * len(phases)
    rates = [p.service for p in phases] if scoring_rates is None else scoring_rates
    weights = (pressure,) * len(phases) if phase_pressures is None else phase_pressures
    if phase_pressures is not None and (len(weights) != len(phases) or any(not isfinite(v) for row in weights for v in row.values())):
        raise ValueError("Invalid candidate pressures")
    scores = tuple(sum(rate * (weights[i].get(m, 0.0) if signed_pressure else max(0.0, weights[i].get(m, 0.0)))
                       * (1.0 if i == current or m in continuous[i] else discount)
                       for m, rate in rs.items()) for i, rs in enumerate(rates))

    def best_of(candidates, values):
        best = max(values[i] for i in candidates)
        if current in candidates and best - values[current] <= tolerance:
            return current
        return next(i for i in candidates if best - values[i] <= tolerance)

    if urgent_movements:
        # Among feasible phases, serve the oldest *feasibly serviceable* demand.
        targets = {m for m in urgent_movements if any(rates[i].get(m, 0) > 0 for i in allowed)}
        if targets:
            oldest = max((red_times or {}).get(m, 0.0) for m in targets)
            targets = {m for m in targets if oldest - (red_times or {}).get(m, 0.0) <= tolerance}
            candidates = [i for i in allowed if any(rates[i].get(m, 0.0) > 0 for m in targets)]
            return best_of(candidates, scores), scores
    if red_times is not None and all((abs(weights[i].get(m, 0.0)) if signed_pressure else weights[i].get(m, 0.0)) <= tolerance for i in allowed for m in phases[i].service):
        ms = {m for i in allowed for m in phases[i].service}
        if any(not isfinite(red_times.get(m, 0.0)) or red_times.get(m, 0.0) < 0 for m in ms):
            raise ValueError('Invalid red duration')
        longest = max(red_times.get(m, 0.0) for m in ms)
        targets = {m for m in ms if longest - red_times.get(m, 0.0) <= tolerance}
        best_rates = [max((p.service.get(m, 0.0) for m in targets), default=0.0) for p in phases]
        return best_of(allowed, best_rates), scores
    return best_of(allowed, scores), scores
