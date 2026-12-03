"""Local service-region gauge, equivalent switching loss, and finite storage."""

from collections import OrderedDict
from dataclasses import dataclass
from math import ceil, floor, isfinite
from typing import Mapping

from .core import Phase, Movement


def effective_loss(yellow, all_red, override=None):
    """Empirical SUMO default: physical clearance minus 0.5 s net service extension.
    Includes startup and yellow discharge in aggregate; not a safety clearance.
    """
    if not all((isfinite(x) and x >= 0 for x in (yellow, all_red))):
        raise ValueError('Invalid clearance')
    value = max(0.0, yellow + all_red - 0.5) if override is None else override
    if not isfinite(value) or value < 0:
        raise ValueError('Invalid equivalent switching loss')
    return float(value)


def local_load(phases: tuple[Phase, ...], offered: Mapping[Movement, float]) -> float:
    """Return the minimum nominal phase-time fraction required to serve the offered rates in vehicles/second."""
    from scipy.optimize import linprog
    if not phases or any((not isfinite(v) or v < 0 for v in offered.values())):
        raise ValueError('Invalid service region or offered flow')
    movements = sorted((m for m, v in offered.items() if v > 0), key=str)
    if not movements:
        return 0.0
    if any((all((p.service.get(m, 0) <= 0 for p in phases)) for m in movements)):
        return float('inf')
    result = linprog(
        [1.0] * len(phases),
        A_ub=[[-p.service.get(m, 0.0) for p in phases] for m in movements],
        b_ub=[-offered[m] for m in movements],
        bounds=(0, None),
        method='highs',
    )
    if not result.success:
        raise RuntimeError(f'Local load LP failed: {result.message}')
    return max(0.0, float(result.fun))


class PreparedLoad:
    """Fixed service rows; bounded cache of exactly identical arrival vectors.

    The key contains every positive offered rate without rounding. A cache
    hit therefore returns the result of the same LP, not an approximation.
    Each instance belongs to one fixed set of phases at one TLS.
    """

    def __init__(self, phases, cache_size=128):
        self.phases = phases
        if not isinstance(cache_size, int) or cache_size < 1:
            raise ValueError("cache_size must be a positive integer")
        self.cache_size = cache_size
        self.cache = OrderedDict()
        self.rows = {m: [-p.service.get(m, 0.0) for p in phases] for m in {m for p in phases for m in p.service}}
        self.objective = [1.0] * len(phases)
        self.last_key = None
        self.last_value = None
        self.hits = 0
        self.solves = 0

    def __call__(self, offered):
        if not self.phases or any((not isfinite(v) or v < 0 for v in offered.values())):
            raise ValueError('Invalid service region or offered flow')
        key = tuple(sorted(((m, v) for m, v in offered.items() if v > 0), key=lambda x: str(x[0])))
        if key == self.last_key:
            self.hits += 1
            return self.last_value
        if key in self.cache:
            self.hits += 1
            self.cache.move_to_end(key)
            self.last_key, self.last_value = key, self.cache[key]
            return self.last_value
        if not key:
            value = 0.0
        elif any((m not in self.rows for m, v in key)):
            value = float('inf')
        else:
            from scipy.optimize import linprog
            self.solves += 1
            result = linprog(
                self.objective,
                A_ub=[self.rows[m] for m, v in key],
                b_ub=[-v for m, v in key],
                bounds=(0, None),
                method='highs',
            )
            if not result.success:
                raise RuntimeError(f'Local load LP failed: {result.message}')
            value = max(0.0, float(result.fun))
        self.cache[key] = value
        if len(self.cache) > self.cache_size:
            self.cache.popitem(last=False)
        self.last_key, self.last_value = (key, value)
        return value


@dataclass(frozen=True)
class TimingDecision:
    """Planned decision interval, raw and capped load, and nominal stability margin."""
    interval: float
    rho: float | None = None
    slack: float | None = None
    capped: bool = False
    rho_used: float | None = None


def fixed_interval(seconds, step):
    """Round a fixed decision interval upward to the simulation step."""
    if not all((isfinite(x) and x > 0 for x in (seconds, step))):
        raise ValueError('Positive finite interval and step required')
    return TimingDecision(ceil(seconds / step - 1e-10) * step)


def _validate_grid(step, grid):
    if not all((isfinite(x) and x > 0 for x in (step, grid))):
        raise ValueError('Positive finite simulation step and interval grid required')
    if grid < step - 1e-10 or abs(grid / step - round(grid / step)) > 1e-07:
        raise ValueError('Interval grid must be a positive multiple of simulation step')


def _ceil_grid(value, grid):
    return ceil(value / grid - 1e-10) * grid


def _floor_grid(value, grid):
    return floor(value / grid + 1e-10) * grid


def planned_grid_bounds(minimum, maximum, step, grid):
    """Inward-align configured bounds to the interval lattice."""
    _validate_grid(step, grid)
    if not all((isfinite(x) for x in (minimum, maximum))) or not 0 < minimum <= maximum:
        raise ValueError('Invalid VT interval bounds')
    if any((abs(x / step - round(x / step)) > 1e-07 for x in (minimum, maximum))):
        raise ValueError('VT bounds must align with simulation step')
    lower, upper = (_ceil_grid(minimum, grid), _floor_grid(maximum, grid))
    if lower > upper + 1e-08:
        raise ValueError('No interval-grid multiple within the configured VT bounds')
    return (lower, upper)


def variable_interval(rho, loss, kappa, minimum, maximum, step, *, rho_max=0.9, interval_grid=1.0):
    """Compute the grid-aligned VT-MP interval from the estimated local load and switching loss."""
    grid = step if interval_grid is None else interval_grid
    if (
        rho < 0
        or rho != rho
        or (not all((isfinite(x) for x in (loss, kappa, rho_max))))
        or (not (loss >= 0 and 1 < kappa <= 2 and (0 <= rho_max < 1)))
    ):
        raise ValueError('Invalid VT-MP parameters')
    lower, upper = planned_grid_bounds(minimum, maximum, step, grid)
    used = min(rho, rho_max)
    raw = kappa * loss / (1 - used)
    interval = min(upper, max(lower, _ceil_grid(raw, grid)))
    return TimingDecision(interval, rho, (1 - rho) * interval - loss, rho > rho_max or raw > upper, used)


@dataclass(frozen=True)
class StorageDecision:
    """Executed interval and diagnostics for the nominal downstream storage constraint."""
    interval: float
    limit: float
    constrained: bool
    infeasible: bool
    excess: float


def storage_interval(
    phase,
    planned,
    loss,
    capacities,
    occupancy,
    *,
    factor=0.9,
    step=1.0,
    minimum=1.0,
    interval_grid=1.0
):
    """Nominal receiving-space limit, summed across movements entering each link.
    No predicted outflow. Round down on the same grid as the planned interval.
    If incompatible with clearance/min-green, flag the violation and retain
    the shortest grid-aligned legal frame, rather than claiming feasibility.
    """
    if not all((isfinite(x) for x in (
        planned,
        loss,
        factor,
        step,
        minimum
    ))) or not (0 < minimum <= planned and loss >= 0 and (0 < factor <= 1) and (step > 0)):
        raise ValueError('Invalid storage parameters')
    if any((abs(x / step - round(x / step)) > 1e-07 for x in (planned, minimum))):
        raise ValueError('Storage bounds must align with simulation step')
    grid = step if interval_grid is None else interval_grid
    _validate_grid(step, grid)
    if abs(planned / grid - round(planned / grid)) > 1e-07:
        raise ValueError('Planned interval must align with interval grid')
    legal_minimum = _ceil_grid(minimum, grid)
    rates = {}
    for (_, b), rate in phase.service.items():
        if b is not None:
            rates[b] = rates.get(b, 0.0) + rate
    limits = []
    spaces = {}
    for b, rate in rates.items():
        if b not in capacities:
            raise ValueError(f'Missing storage capacity for {b}')
        k = capacities[b]
        n = occupancy.get(b, 0.0)
        if not isfinite(k) or k <= 0 or (not isfinite(n)) or (n < 0):
            raise ValueError(f'Invalid storage data for {b}')
        space = max(0.0, factor * k - n)
        spaces[b] = space
        limits.append(loss + space / rate)
    limit = min(limits, default=float('inf'))
    allowed = min(planned, _floor_grid(min(planned, limit), grid))
    interval = max(legal_minimum, allowed)
    excess = max((max(0.0, rate * max(0.0, interval - loss) - spaces[b]) for b, rate in rates.items()), default=0.0)
    return StorageDecision(interval, limit, limit < planned - 1e-08, allowed < legal_minimum - 1e-08, excess)
