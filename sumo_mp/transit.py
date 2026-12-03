"""Pressure eligibility for transit vehicles with pending platform stops.

Only stops on the current contiguous logical-link visit matter. SUMO's stop
list is route ordered and includes active stops; no future trajectories used.
"""

from warnings import warn
from math import isfinite
DEFAULT_TRANSIT_CLASSES = ('bus', 'tram')


class TransitStopGate:
    """Determine whether a transit vehicle has completed platform stops on its current logical-link visit."""

    def __init__(self, enabled=True, classes=DEFAULT_TRANSIT_CLASSES):
        if not isinstance(enabled, bool):
            raise TypeError('transit_stop_aware must be bool')
        if isinstance(classes, str) or not classes or any((not isinstance(c, str) or not c for c in classes)):
            raise ValueError('transit_stop_classes must be a nonempty collection of class names')
        self.enabled = enabled
        self.classes = frozenset(classes)
        self.warned = False

    def _stops(self, api, vid):
        # getStops and legacy getNextStops have DIFFERENT flag encodings.
        vehicle = api.vehicle
        getter = getattr(vehicle, 'getStops', None)
        if callable(getter):
            try:
                return [(s.lane, float(s.endPos), bool(s.stopFlags & 8), False) for s in getter(vid)]
            except NotImplementedError:
                pass
        getter = getattr(vehicle, 'getNextStops', None)
        if callable(getter):
            return [(s[0], float(s[1]), bool(s[3] & 16), bool(s[3] & 1)) for s in getter(vid)]
        if not self.warned:
            warn(
                (
                    'Transit stop awareness requested but vehicle stop APIs are unavailable; treating '
                    'vehicles as pressure-eligible.'
                ),
                RuntimeWarning,
                stacklevel=3
            )
            self.warned = True
        return []

    def eligible(self, api, vid, vclass, route, index, lane_fraction, network=None):
        if not self.enabled or vclass not in self.classes:
            return True
        stops = self._stops(api, vid)
        # Stop-state bits are independent of getStops flags. Active platform
        # stops are excluded even if SUMO reports a position past nominal end.
        state = getattr(api.vehicle, 'getStopState', None)
        bits = state(vid) if callable(state) else 0
        if bits & 1 and bits & 16:
            return False
        if not any((s[2] for s in stops)):
            return True
        if not 0 <= index < len(route):
            raise ValueError('Invalid route index for transit stop matching')
        # Find end of this visit; a later visit to the same edge is NOT here.
        end = index
        if network is not None:
            while end + 1 < len(route) and network.joins.get(route[end]) == route[end + 1]:
                end += 1
        cursor = index
        position = lane_fraction
        for j, (lane, stop_pos, is_platform, reached) in enumerate(stops):
            edge = api.lane.getEdgeID(lane)
            length = api.lane.getLength(lane)
            if not edge or not isfinite(length) or length <= 0 or (not isfinite(stop_pos)):
                raise ValueError(f'Invalid scheduled stop geometry for {vid}: {lane}')
            fraction = stop_pos / length
            reached = reached or (j == 0 and bool(bits & 1) and (edge == route[index]))
            # A stop behind the current position may refer to a later loop.
            # Keep ordered matching for all stops, including non-platform stops.
            while cursor < len(route) and (route[cursor] != edge or (fraction + 1e-06 < position and (not reached))):
                cursor += 1
                position = 0.0
            if cursor >= len(route):
                # Inconsistent remaining stop schedule must not silently activate priority.
                raise ValueError(f'Cannot map scheduled stop on {lane} to remaining route of {vid}')
            if cursor > end:
                return True
            # all later scheduled stops are beyond current visit
            if is_platform:
                return False
            position = max(position, fraction)
        return True
