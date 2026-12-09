"""Optional person/priority weights; never applied to physical flow or storage."""

from collections.abc import Mapping
from math import isfinite
from types import MappingProxyType
# None means no runtime vehicle-class whitelist.
DEFAULT_VEHICLE_CLASSES = None
DEFAULT_CLASS_WEIGHTS = MappingProxyType({'bus': 15.0, 'tram': 30.0, 'passenger': 1.0})


def _mapping(values, name):
    if values is None:
        return {}
    if not isinstance(values, Mapping):
        raise TypeError(f'{name} must be a mapping')
    result = dict(values)
    if any(not isinstance(k, str) or not k or isinstance(v, bool) or
           not isinstance(v, (int, float)) or not isfinite(v) or v < 0
           for k, v in result.items()):
        raise ValueError(f'{name} requires nonempty string keys and finite nonnegative numbers')
    return result


def _weight(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not isfinite(value) or value < 0:
        raise ValueError(f'{name} must be a finite nonnegative number')
    return float(value)


class PassengerWeights:
    """Use fixed overrides, measured occupancy, or configurable fallback and floor.

    SUMO personNumber defaults to zero. By default zero means unknown; set
    zero_person_count_is_known=True only when actual empty vehicles are modeled.
    Type entries take precedence over class entries within each tier. Fixed
    overrides are exact and bypass the minimum. Otherwise measured occupancy
    (including an explicitly known zero) precedes type/class/unknown fallback,
    and the configured type/class minimum applies to that result.
    Existing class_weights/type_weights are still fallback maps, never fixed.
    A separate custom callback may override all these rules.
    """

    def __init__(self, class_weights=None, type_weights=None, *, zero_person_count_is_known=False,
                 fixed_by_class=None, fixed_by_type=None, minimum_by_class=None,
                 minimum_by_type=None, unknown_weight=1.0):
        self.class_weights = {**DEFAULT_CLASS_WEIGHTS, **dict(class_weights or {})}
        self.type_weights = dict(type_weights or {})
        self.zero_person_count_is_known = bool(zero_person_count_is_known)
        # Preserve the exact existing validation and defaults for legacy maps.
        for mapping in (self.class_weights, self.type_weights):
            if any((not isinstance(k, str) or not k or (not isfinite(v)) or (v < 0) for k, v in mapping.items())):
                raise ValueError('Vehicle weight mappings require nonempty string keys and finite nonnegative values')
        self.fixed_by_class = _mapping(fixed_by_class, 'fixed_by_class')
        self.fixed_by_type = _mapping(fixed_by_type, 'fixed_by_type')
        self.minimum_by_class = _mapping(minimum_by_class, 'minimum_by_class')
        self.minimum_by_type = _mapping(minimum_by_type, 'minimum_by_type')
        self.unknown_weight = _weight(unknown_weight, 'unknown_weight')

    def __call__(self, v):
        if v.type_id in self.fixed_by_type:
            return float(self.fixed_by_type[v.type_id])
        if v.vehicle_class in self.fixed_by_class:
            return float(self.fixed_by_class[v.vehicle_class])
        n = v.person_count
        value = None
        if n is not None:
            if not isfinite(n) or n < 0 or int(n) != n:
                raise ValueError('Invalid onboard person count')
            if n > 0 or self.zero_person_count_is_known:
                value = float(n)
        if value is None:
            value = float(self.type_weights.get(v.type_id, self.class_weights.get(v.vehicle_class, self.unknown_weight)))
        minimum = self.minimum_by_type.get(v.type_id, self.minimum_by_class.get(v.vehicle_class, 0.0))
        return max(value, float(minimum))


def movement_mean_weights(vehicles, vehicle_weight, vehicle_types=None, *, aliases=None):
    """Mean weight of eligible observed vehicles by nonterminal movement.

    Pass the actual upstream pressure view (including any transit beta and
    region projection), not the full physical inventory. No missing movement
    is fabricated: the result contains exactly the movements with at least
    one eligible sampled vehicle. An observed mean of zero remains zero.
    Pool aliases before averaging; this does not change physical observations.
    """
    if not callable(vehicle_weight):
        raise TypeError('vehicle_weight must be callable')
    totals, counts = {}, {}
    for v in vehicles:
        if not v.pressure_eligible or v.movement[1] is None or (vehicle_types is not None and v.type_id not in vehicle_types):
            continue
        value = float(vehicle_weight(v))
        if not isfinite(value) or value < 0:
            raise ValueError('Vehicle priority multipliers must be finite and nonnegative')
        m = v.movement if aliases is None else aliases.get(v.movement, v.movement)
        totals[m] = totals.get(m, 0.0) + value
        if not isfinite(totals[m]):
            raise ValueError('Nonfinite accumulated movement weight')
        counts[m] = counts.get(m, 0) + 1
    return {m: total / counts[m] for m, total in totals.items()}


def upstream_mean_state_pair(upstream, receiving, means, movements):
    """Apply the same upstream sample mean to both states of each movement.

    ``receiving`` is already the *unweighted* turning-conditioned receiving
    state keyed by the target upstream movement, not the onward movement.
    Raw shared states remain unchanged; an empty eligible sample gives zero.
    """
    u, d = {}, {}
    for m in movements:
        mean = _weight(means.get(m, 0.0), 'upstream mean vehicle weight')
        u[m] = mean * upstream.get(m, 0.0)
        d[m] = mean * receiving.get(m, 0.0)
        if not isfinite(u[m]) or not isfinite(d[m]):
            raise ValueError('Mean-weighted states must be finite')
    return u, d
