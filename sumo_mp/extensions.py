"""Public research extension contracts. No live simulator is exposed to providers.

Providers are called at decision epochs; return finite values in documented units.
Static topology, configured priors, and the declared observation sample are the
only built-in inputs. External Python code is trusted, not sandboxed.
"""
from dataclasses import dataclass
from collections.abc import Mapping
from types import MappingProxyType
from math import isfinite
from .core import Movement, VehicleState


def readonly(mapping):
    return MappingProxyType(dict(mapping))


@dataclass(frozen=True)
class ObservationContext:
    time: float
    step: float
    observation: str
    vehicles: tuple[VehicleState, ...]
    movements: frozenset[Movement]
    link_lengths: Mapping
    # Rolling sample rates, not extrapolated. Keys are (movement, class).
    sample_arrivals: Mapping
    sample_class_arrivals: Mapping
    sample_turns: Mapping
    # Optional pressure-only views; None means no actual truncation. Full
    # vehicles/link_lengths above are unchanged for storage and arrival providers.
    upstream_vehicles: tuple[VehicleState, ...] | None = None
    downstream_vehicles: tuple[VehicleState, ...] | None = None
    upstream_link_lengths: Mapping | None = None
    downstream_link_lengths: Mapping | None = None


@dataclass(frozen=True)
class MovementEstimate:
    """Movement-level state; by_class required for custom upstream on restricted TLS."""
    values: Mapping
    by_class: Mapping | None = None


@dataclass(frozen=True)
class PressureContext:
    observation: ObservationContext
    tls: str
    movements: frozenset[Movement]
    upstream: Mapping
    downstream: Mapping
    turns: Mapping
    receiving_state: Mapping
    movement_turns: Mapping | None = None
    movement_receiving_state: Mapping | None = None


@dataclass(frozen=True)
class ServiceContext:
    pressure: PressureContext
    phase: int
    phase_state: str
    nominal: Mapping
    effective: Mapping
    weights: Mapping
    lane_counts: Mapping


@dataclass(frozen=True)
class ArrivalContext:
    observation: ObservationContext
    tls: str
    movements: frozenset[Movement]
    restricted_movements: frozenset[Movement]


@dataclass(frozen=True)
class SignalStatus:
    """Most recently deployed signal state; no guarantee beyond next decision."""
    tls: str
    time: float
    current_phase: int
    pending_phase: int | None
    stage: str
    state: str
    stage_end: float | None
    next_decision: float
    green_since: float | None


@dataclass(frozen=True)
class PhaseContext:
    """User constraints may only remove candidates; they cannot bypass green/safety rules."""
    pressure: PressureContext
    current: int
    candidates: tuple[int,...]
    states: tuple[str,...]
    scores: tuple[float,...]
    planned_interval: float
    green_elapsed: float | None
    red_times: Mapping


def validate_values(values, *, name, allowed=None, signed=False):
    if not isinstance(values, Mapping):
        raise TypeError(f'{name} must return a mapping')
    result = {}
    for key, value in values.items():
        if allowed is not None and key not in allowed:
            raise ValueError(f'{name}: unknown or ineligible key {key!r}')
        try:
            value = float(value)
        except (TypeError, ValueError) as exc:
            raise ValueError(f'{name}: invalid value for {key!r}') from exc
        if not isfinite(value) or (not signed and value < 0):
            raise ValueError(f'{name}: expected finite {"" if signed else "nonnegative "}value for {key!r}')
        result[key] = value
    return result


def validate_movement_estimate(estimate, *, name, allowed, require_classes=False):
    if isinstance(estimate, MovementEstimate):
        values, classes = estimate.values, estimate.by_class
    else:
        values, classes = estimate, None
    values = validate_values(values, name=name, allowed=allowed)
    if classes is None:
        if require_classes:
            raise ValueError(f'{name}: return MovementEstimate(values, by_class) for permission-restricted movements')
        return values, None
    classes = validate_values(classes, name=name+' by_class')
    sums = {}
    for key, value in classes.items():
        if not (isinstance(key, tuple) and len(key)==2 and key[0] in allowed and isinstance(key[1], str)):
            raise ValueError(f'{name}: class keys must be (movement, vehicle_class)')
        sums[key[0]] = sums.get(key[0], 0.) + value
    if any(abs(sums.get(m, 0.)-values.get(m,0.)) > 1e-8*max(1.,values.get(m,0.)) for m in set(sums)|set(values)):
        raise ValueError(f'{name}: class breakdown must sum to movement totals')
    return values, classes
