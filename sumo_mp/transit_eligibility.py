"""Opt-in upstream transit eligibility. Legacy stop gate and physical state stay unchanged."""
from dataclasses import dataclass, replace
from math import isfinite
from types import SimpleNamespace
from .transit import TransitStopGate

MODES = ('none', 'fixed', 'decision-horizon')


@dataclass(frozen=True)
class TransitStop:
    lane: str
    stop_id: str
    end_position: float
    platform: bool
    duration: float | None
    until: float | None
    reached: bool = False


@dataclass(frozen=True)
class TransitContext:
    time: float
    vehicle_id: str
    vehicle_class: str
    type_id: str
    movement: tuple
    elapsed_travel_time: float
    free_flow_time: float
    person_count: int | None
    speed: float | None
    lane_id: str | None
    tls_id: str | None
    signal_index: int | None
    distance_to_tls: float | None
    lane_max_speed: float | None
    decision_interval: float
    distance_limit: float | None
    distance_ok: bool
    legacy_beta: bool
    is_at_stop: bool | None
    pending_stops: tuple[TransitStop, ...] | None
    remaining_dwell_time: float | None
    stop_ok: bool
    default_beta: bool


@dataclass(frozen=True)
class TransitDecision:
    context: TransitContext
    beta: bool


def _positive(value, name, *, zero=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not isfinite(value) or value < 0 or (not zero and value == 0):
        raise ValueError(f'{name} must be finite and {"nonnegative" if zero else "positive"}')
    return float(value)


def _number(value):
    try:
        value = float(value)
        return value if isfinite(value) and value >= 0 else None
    except (ValueError, TypeError):
        return None


def _stops(vehicle, vid):
    getter = getattr(vehicle, 'getStops', None)
    if callable(getter):
        try:
            return tuple(TransitStop(s.lane, str(s.stoppingPlaceID), float(s.endPos), bool(s.stopFlags & 8),
                                     _number(s.duration), _number(s.until)) for s in getter(vid))
        except NotImplementedError:
            pass
    getter = getattr(vehicle, 'getNextStops', None)
    if callable(getter):
        return tuple(TransitStop(s[0], str(s[2]), float(s[1]), bool(s[3] & 16), _number(s[4]),
                                 _number(s[5]), bool(s[3] & 1)) for s in getter(vid))
    raise RuntimeError('Transit policy requires a supported vehicle stop API')


class _RemainingGate(TransitStopGate):
    """Use legacy route-ordered matching, removing only the observed active stop."""
    def __init__(self, records, cls):
        super().__init__(True, (cls,))
        self.records = records

    def _stops(self, api, vid):
        return [(s.lane, s.end_position, s.platform, s.reached) for s in self.records]


class TransitPolicy:
    """Upstream transit eligibility policy.

    MPController builds this from its transit_* options and passes its nominal
    decision_interval as lookahead_seconds. Used directly, the lookahead
    defaults to 10 s. distance_mode defaults to fixed when max_distance is
    given and to decision-horizon otherwise.
    """
    def __init__(self, eligibility='after-stop', *, distance_mode=None, max_distance=None,
                 distance_factor=1.0, departure_lead_time=0.0, lookahead_seconds=10.0):
        if eligibility != 'after-stop' and not callable(eligibility):
            raise ValueError('transit_eligibility must be after-stop or a callable returning beta (0/1)')
        if distance_mode is None:
            distance_mode = 'fixed' if max_distance is not None else 'decision-horizon'
        if distance_mode not in MODES:
            raise ValueError('transit_distance_mode must be none, fixed or decision-horizon')
        if distance_mode == 'fixed' and max_distance is None:
            raise ValueError('fixed transit distance requires transit_max_distance')
        if distance_mode != 'fixed' and max_distance is not None:
            raise ValueError('transit_max_distance is only valid with fixed distance mode')
        self.eligibility = eligibility
        self.distance_mode = distance_mode
        self.max_distance = None if max_distance is None else _positive(max_distance, 'transit_max_distance', zero=True)
        self.distance_factor = _positive(distance_factor, 'transit_distance_factor')
        self.departure_lead_time = _positive(departure_lead_time, 'transit_departure_lead_time', zero=True)
        self.lookahead = _positive(lookahead_seconds, 'transit_lookahead_seconds')

    @classmethod
    def optional(cls, eligibility, distance_mode, max_distance, factor, lead, lookahead, nominal_interval):
        # None means "not given" and keeps the original controller path untouched. Any explicit
        # value, including the defaults 1.0 and 0.0, activates the policy.
        if all(x is None for x in (eligibility, distance_mode, max_distance, factor, lead, lookahead)):
            return None
        return cls('after-stop' if eligibility is None else eligibility,
                   distance_mode=distance_mode, max_distance=max_distance,
                   distance_factor=1.0 if factor is None else factor,
                   departure_lead_time=0.0 if lead is None else lead,
                   lookahead_seconds=nominal_interval if lookahead is None else lookahead)

    def _lead(self, api, v, now, network, stops, bits, lane):
        # Only an actually active last relevant platform stop may start priority early.
        if not (bits & 1 and bits & 16) or bits & (4 | 8) or not stops or not stops[0].platform:
            return None, False
        first = stops[0]
        if first.lane != lane or first.duration is None:
            return None, False
        remaining = max(first.duration, 0.0 if first.until is None else first.until - now)
        if remaining > self.departure_lead_time or self.departure_lead_time == 0:
            return remaining, False
        vehicle = api.vehicle
        route = tuple(vehicle.getRoute(v.vehicle_id))
        idx = vehicle.getRouteIndex(v.vehicle_id)
        road = vehicle.getRoadID(v.vehicle_id)
        if not 0 <= idx < len(route) or route[idx] != road:
            return remaining, False
        length = api.lane.getLength(lane)
        if length <= 0:
            raise ValueError('Invalid active stop lane length')
        fraction = min(1., max(0., vehicle.getLanePosition(v.vehicle_id) / length))
        proxy = SimpleNamespace(vehicle=SimpleNamespace(getStopState=lambda vid: 0), lane=api.lane)
        clear = _RemainingGate(stops[1:], v.vehicle_class).eligible(proxy, v.vehicle_id, v.vehicle_class,
                                                                    route, idx, fraction, network)
        return remaining, clear

    def evaluate(self, api, v, now, network, targets, *, stop_aware=True):
        """targets maps controlled TLS IDs to legal connection indices for this movement."""
        vehicle = api.vehicle
        vid = v.vehicle_id
        custom = callable(self.eligibility)
        # Query only observed transit vehicles with a controlled movement.
        tls_getter = getattr(vehicle, 'getNextTLS', None)
        if not callable(tls_getter) and self.distance_mode != 'none':
            raise RuntimeError('Transit distance requires vehicle.getNextTLS')
        tls_rows = tls_getter(vid) if callable(tls_getter) else ()
        next_tls = tls_rows[0] if tls_rows else None
        tls_id = str(next_tls[0]) if next_tls else None
        index = int(next_tls[1]) if next_tls else None
        distance = _number(next_tls[2]) if next_tls else None
        matched = tls_id in targets and index in targets[tls_id]
        lane = vehicle.getLaneID(vid) if self.distance_mode == 'decision-horizon' or custom or self.departure_lead_time > 0 else None
        lane_speed = _number(api.lane.getMaxSpeed(lane)) if lane is not None else None
        if self.distance_mode == 'fixed':
            limit = self.max_distance
        elif self.distance_mode == 'decision-horizon':
            if lane_speed is None or lane_speed <= 0:
                raise ValueError(f'Invalid lane speed for transit distance: {vid}')
            limit = self.distance_factor * lane_speed * self.lookahead
            if not isfinite(limit):
                raise ValueError('Nonfinite transit distance limit')
        else:
            limit = None
        distance_ok = limit is None or (matched and distance is not None and distance <= limit + 1e-8)
        stop_ok = bool(v.pressure_eligible)
        stop_state = getattr(vehicle, 'getStopState', None)
        bits = int(stop_state(vid)) if callable(stop_state) else None
        stops = None
        remaining = None
        if custom or self.departure_lead_time > 0:
            if bits is None:
                raise RuntimeError('Transit context requires vehicle.getStopState')
            stops = _stops(vehicle, vid)
            remaining, early = self._lead(api, v, now, network, stops, bits, lane)
            if stop_aware and early:
                stop_ok = True
        default_beta = stop_ok and distance_ok
        persons = v.person_count
        speed = None
        if custom:
            if persons is None:
                getter = getattr(vehicle, 'getPersonNumber', None)
                persons = getter(vid) if callable(getter) else None
            getter = getattr(vehicle, 'getSpeed', None)
            speed = _number(getter(vid)) if callable(getter) else None
        ctx = TransitContext(now, vid, v.vehicle_class, v.type_id, v.movement, v.elapsed, v.free_flow_time,
                             persons, speed, lane, tls_id, index, distance if matched else None, lane_speed,
                             self.lookahead, limit, distance_ok, bool(v.pressure_eligible), None if bits is None else bool(bits & 1 and bits & 16),
                             stops, remaining, stop_ok, default_beta)
        beta = self.eligibility(ctx) if custom else default_beta
        # Accept binary real scalars only. Do not coerce arrays or complex values.
        # NumPy remains optional; the ordinary Python path needs no NumPy import.
        scalar = isinstance(beta, (bool, int, float))
        if not scalar:
            try:
                import numpy as np
            except ImportError:
                pass
            else:
                scalar = isinstance(beta, np.generic) and beta.dtype.kind in 'biuf'
        if not scalar or beta not in (0, 1):
            raise ValueError(f'transit_eligibility must return 0 or 1 for {vid}')
        return TransitDecision(ctx, bool(beta))

    def snapshot(self, api, vehicles, now, network, signals, classes, types, *, stop_aware=True):
        targets = {}
        for tls, signal in signals.items():
            for m, indices in signal.movement_indices.items():
                targets.setdefault(m, {})[tls] = indices
        result = {}
        for v in vehicles:
            if v.vehicle_class not in classes or (types is not None and v.type_id not in types) or v.movement not in targets:
                continue
            result[v.vehicle_id] = self.evaluate(api, v, now, network, targets[v.movement], stop_aware=stop_aware)
        return result

    @staticmethod
    def project(vehicles, decisions):
        # Only create a copy when beta changes. All other fields, including elapsed, remain exact.
        return tuple(replace(v, pressure_eligible=decisions[v.vehicle_id].beta)
                     if v.vehicle_id in decisions and v.pressure_eligible != decisions[v.vehicle_id].beta else v for v in vehicles)
