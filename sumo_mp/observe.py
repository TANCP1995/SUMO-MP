"""Logical-link observations, with physical membership and route-aware movements."""

from collections import Counter, deque
from dataclasses import dataclass, replace
from functools import lru_cache
from types import SimpleNamespace

from .performance import VehicleReader, Profile
from .core import Movement, VehicleState
from .network import canonical_class, normalize_classes
from .transit import TransitStopGate, DEFAULT_TRANSIT_CLASSES


@dataclass(slots=True)
class Visit:
    """A vehicle visit with an entry time and mutable movement-arrival event."""
    movement: Movement
    entered: float
    typ: str
    edge: str
    index: int
    progress: float
    ff: float
    event: list
    class_event: list | None = None
    lane: str | None = None
    upstream_entered: float | None = None
    onward_event: list | None = None
    route: tuple | None = None


class EventWindow:
    """Counters follow mutable arrival events, including reroutes and expiry."""

    def __init__(self):
        self.events = deque()
        self.ids = set()
        self.counts = Counter()

    def append(self, event):
        self.events.append(event)
        self.ids.add(id(event))
        self.counts[event[1]] += 1

    def remove_count(self, m):
        self.counts[m] -= 1
        if not self.counts[m]:
            del self.counts[m]

    def change(self, event, movement):
        if id(event) in self.ids and movement != event[1]:
            self.remove_count(event[1])
            self.counts[movement] += 1

    def expire(self, cutoff):
        while self.events and self.events[0][0] <= cutoff:
            e = self.events.popleft()
            self.ids.remove(id(e))
            self.remove_count(e[1])


class Observer:
    """Track physical vehicle membership, movement arrivals and observed pressure states."""

    def __init__(
        self,
        window: float,
        types: frozenset[str] | None,
        turn_window: float | None = None,
        free_flow_times=None,
        network=None,
        observed_links=None,
        vehicle_classes=None,
        load_types=None,
        read_person_counts=False,
        transit_stop_aware=True,
        transit_stop_classes=DEFAULT_TRANSIT_CLASSES,
        reader_mode='direct',
        profile=None,
        reader_fields=None
    ):
        self.window, self.types = (window, types)
        self.turn_window = turn_window if turn_window is not None else window
        self.previous: dict[str, Visit] = {}
        self.reader_mode = reader_mode
        self.profile = profile or Profile()
        self.reader = None
        self.reader_fields = reader_fields
        self.strict_sample = False
        self.include_lane = False
        self.track_classes = False
        self.storage_lanes = frozenset()
        self.storage_tail_enabled = False
        self.storage_types = None
        self._storage_turn_events = EventWindow()
        self._class_arrivals = EventWindow()
        self._class_cv_arrivals = EventWindow()
        self.seen_classes = set()
        self._arrivals = EventWindow()
        self._cv_arrivals = EventWindow()
        self._turn_events = EventWindow()
        self.track_onward = False
        self.discharge_observation = False
        self._onward_events = EventWindow()
        self.arrivals = self._arrivals.events
        self.cv_arrivals = self._cv_arrivals.events
        self.load_types = load_types
        self.read_person_counts = read_person_counts
        self.transit_gate = TransitStopGate(transit_stop_aware, transit_stop_classes)
        self.link_lengths = {}
        self.lane_metres = Counter()
        self.turn_events = self._turn_events.events
        self.start = None
        self.lengths = {}
        self.free_flow_times = free_flow_times or {}
        self.edge_ff = {}
        self.network = network
        self.regions = None  # optional pressure-only endpoint views
        if network is not None:
            self._route_movement = lru_cache(maxsize=16384)(network.route_movement)
            self._route_onward = lru_cache(maxsize=16384)(network.route_onward_movement)
        self.observed_links = None if observed_links is None else frozenset(observed_links)
        vehicle_classes = normalize_classes(vehicle_classes)
        self.vehicle_classes = None if vehicle_classes is None else frozenset(vehicle_classes)

    def initialize(self, api):
        for lane in api.lane.getIDList():
            edge = api.lane.getEdgeID(lane)
            if not edge or edge.startswith(':'):
                continue
            if self.network is not None:
                if edge not in self.network.edge_to_link:
                    continue
                if lane not in {f'{edge}_{i}' for i in self.network.edges[edge].lanes}:
                    continue
            length, speed = (api.lane.getLength(lane), api.lane.getMaxSpeed(lane))
            if length > 0 and speed > 0:
                self.lengths[lane] = length
                self.link_lengths[edge] = max(self.link_lengths.get(edge, 0.0), length)
                self.lane_metres[edge] += length
                self.edge_ff[edge] = min(self.edge_ff.get(edge, float('inf')), length / speed)

    def _continuing(self, old, edge, route, idx):
        if old is None:
            return False
        if self.network is None:
            return old.edge == edge and old.index == idx
        if old.movement[0] != self.network.edge_to_link.get(edge):
            return False
        if idx == old.index and old.edge == edge:
            return True
        if old.index < idx and old.index >= 0 and (route[old.index] == old.edge):
            return all((self.network.joins.get(route[i]) == route[i + 1] for i in range(old.index, idx)))
        # Rerouting can change the route index even while on the same physical edge.
        # If physically still on the same edge with a new route index, preserve visit
        # unless a repeated-edge loop is explicitly visible above.
        if old.edge == edge:
            return idx <= old.index
        # When SUMO replaces the route, indices may reset. Physical forward order on the
        # same chain is sufficient if no intervening boundary is present in the new route.
        nxt = old.edge
        while nxt in self.network.joins:
            nxt = self.network.joins[nxt]
            if nxt == edge:
                return True
        return False

    def observe(self, api, now, *, build_states=True, need_speed=True, need_position=True):
        """Read the current simulation snapshot and update rolling movement events."""
        if self.start is None:
            self.start = now
        states, current = ([], {})
        teleporting = set(api.simulation.getStartingTeleportIDList()) if hasattr(api, 'simulation') and hasattr(
            api.simulation,
            'getStartingTeleportIDList'
        ) else set()
        if self.reader is None or self.reader.raw is not api.vehicle:
            self.reader = VehicleReader(api.vehicle, self.reader_mode, self.profile, self.reader_fields,
                                        observed_types=self.types if self.strict_sample else None)
        with self.profile.measure('vehicle_snapshot'):
            self.reader.begin(teleporting)
        api = SimpleNamespace(vehicle=self.reader, lane=api.lane)
        self.profile.count('vehicle_steps', len(self.reader.ids))
        # These helpers are shared by all vehicles in this snapshot. Pass vehicle
        # identity explicitly rather than allocating two closures per vehicle.
        def persons(vid, typ):
            if not self.read_person_counts or (self.types is not None and typ not in self.types):
                return None
            getter = getattr(api.vehicle, 'getPersonNumber', None)
            return None if getter is None else getter(vid)

        def eligible(vid, vclass, typ, route, idx, fraction):
            if self.types is not None and typ not in self.types:
                return True
            return self.transit_gate.eligible(api, vid, vclass, route, idx, fraction, self.network)

        has_class = hasattr(api.vehicle, 'getVehicleClass')
        # The class is only consumed by class filters/tracking, regions and state building.
        need_class = build_states or self.vehicle_classes is not None or self.track_classes or bool(self.regions)
        # Between decision epochs, a vehicle still on the same edge with the same route,
        # route index and type keeps its visit: every field would be recomputed unchanged
        # (Visit.progress is not read without observation regions).
        reuse = not build_states and not self.regions and self.network is not None
        for vid in api.vehicle.getIDList():
            if vid in teleporting:
                continue
            edge = api.vehicle.getRoadID(vid)
            old = self.previous.get(vid)
            vclass = (canonical_class(api.vehicle.getVehicleClass(vid)) if need_class else None) if has_class else 'passenger'
            if self.vehicle_classes is not None and vclass not in self.vehicle_classes:
                continue
            if not edge:
                continue
            if self.track_classes:
                self.seen_classes.add(vclass)

            if edge.startswith(':'):
                if old is None:
                    continue
                if self.network is None:
                    current[vid] = old
                    continue
                pair = self.network.internal_owner.get(api.vehicle.getLaneID(vid))
                if (
                    pair is not None
                    and self.network.joins.get(pair[0]) == pair[1]
                    and (self.network.edge_to_link.get(pair[0]) == old.movement[0])
                ):
                    # No duplicate entry and no disappearance on within-link connectors.
                    current[vid] = old
                    region = self.regions.upstream.get(old.movement[0]) if self.regions else None
                    if not build_states and region is None:
                        continue
                    pos = (
                        (self.network.links[old.movement[0]].offsets[pair[0]] + self.network.edges[pair[0]].length)
                        / self.network.links[old.movement[0]].length
                    )
                    if region is not None:
                        entered = (old.upstream_entered if old.upstream_entered is not None else now) if region.contains(pos) else None
                        current[vid] = replace(old, progress=pos, upstream_entered=entered)
                    if not build_states:
                        continue
                    ready = True
                    if (
                        self.transit_gate.enabled
                        and vclass in self.transit_gate.classes
                        and (self.types is None or old.typ in self.types)
                    ):
                        route = api.vehicle.getRoute(vid)
                        idx = api.vehicle.getRouteIndex(vid)
                        # Within-link connector: the next normal edge starts at position zero.
                        if 0 <= idx < len(route) and route[idx] == pair[0]:
                            idx += 1
                        if not 0 <= idx < len(route) or route[idx] != pair[1]:
                            raise ValueError(f'Cannot locate internal connector on route of {vid}')
                        ready = eligible(vid, vclass, old.typ, route, idx, 0.0)
                    storage_sample = (self.storage_tail_enabled and
                                      (self.storage_types is None or old.typ in self.storage_types))
                    onward = old.onward_event[1][1] if old.onward_event is not None else None
                    if storage_sample:
                        route = tuple(api.vehicle.getRoute(vid))
                        idx = api.vehicle.getRouteIndex(vid)
                        if 0 <= idx < len(route) and route[idx] == pair[0]:
                            idx += 1
                        if 0 <= idx < len(route) and route[idx] == pair[1]:
                            onward = self._route_onward(route, idx)
                    states.append(VehicleState(
                        old.movement,
                        now - old.entered,
                        api.vehicle.getSpeed(vid) if need_speed else 0.0,
                        pos,
                        old.typ,
                        old.ff,
                        self.network.links[old.movement[0]].length,
                        vid,
                        vclass,
                        persons(vid, old.typ),
                        ready,
                        onward_movement=onward
                    ))
                # Crossing a real boundary clears the old visit at the connector.
                continue
            if self.network is not None:
                link_id = self.network.edge_to_link.get(edge)
                if link_id is None or (self.observed_links is not None and link_id not in self.observed_links):
                    continue
            route = tuple(api.vehicle.getRoute(vid))
            idx = api.vehicle.getRouteIndex(vid)
            if idx < 0 or idx >= len(route) or route[idx] != edge:
                continue
            if (reuse and old is not None and old.edge == edge and old.index == idx and old.route == route
                    and api.vehicle.getTypeID(vid) == old.typ
                    and (old.class_event is None or old.class_event[1][1] == vclass)
                    and (old.movement[0] not in self.storage_lanes or api.vehicle.getLaneID(vid) == old.lane)):
                current[vid] = old
                continue
            movement = (
                edge,
                route[idx + 1] if idx + 1 < len(route) else None
            ) if self.network is None else self._route_movement(route, idx)
            if movement is None:
                continue
            typ = api.vehicle.getTypeID(vid)
            # Geometry is needed for PW/custom weights or platform matching, not
            # for entry timestamps, route movements or nondecision occupancy.
            platform_match = (
                self.transit_gate.enabled
                and vclass in self.transit_gate.classes
                and (self.types is None or typ in self.types)
            )
            fraction = 0.0
            storage_sample = (self.storage_tail_enabled and build_states and
                              (self.storage_types is None or typ in self.storage_types))
            lane_position = None
            lane = None
            region = self.regions.upstream.get(movement[0]) if self.regions else None
            downstream_region = self.regions.downstream.get(movement[0]) if self.regions else None
            if region is not None or (build_states and (need_position or platform_match or storage_sample or downstream_region is not None or self.discharge_observation)):
                lane = api.vehicle.getLaneID(vid)
                if lane not in self.lengths:
                    self.lengths[lane] = api.lane.getLength(lane)
                length = self.lengths[lane]
                if length <= 0:
                    raise ValueError(f'Invalid lane length: {lane}')
                position = api.vehicle.getLanePosition(vid)
                fraction = min(1.0, max(0.0, position / length))
                if storage_sample or self.include_lane or self.discharge_observation:
                    lane_position = position
            if self.network is None:
                progress = fraction
                ff = self.edge_ff.get(edge, float('nan'))
                link_length = self.link_lengths[edge]
            else:
                link = self.network.links[movement[0]]
                progress = (link.offsets[edge] + fraction * self.network.edges[edge].length) / link.length
                ff = link.free_flow_time
                link_length = link.length
            ff = self.free_flow_times.get(movement, self.free_flow_times.get(movement[0], ff))
            continuing = self._continuing(old, edge, route, idx)
            if continuing:
                entered = old.entered
                event = old.event
                if event[1] != movement:
                    for ledger in (self._arrivals, self._cv_arrivals, self._turn_events, self._storage_turn_events):
                        ledger.change(event, movement)
                    event[1] = movement
            else:
                entered = now
                event = [now, movement]
                self._arrivals.append(event)
                if self.load_types is not None and typ in self.load_types:
                    self._cv_arrivals.append(event)
                if self.types is None or typ in self.types:
                    self._turn_events.append(event)
                if self.storage_tail_enabled and (self.storage_types is None or typ in self.storage_types):
                    self._storage_turn_events.append(event)
            onward_event = None
            onward = None
            if self.track_onward and (self.types is None or typ in self.types):
                if movement[1] is not None:
                    onward = (self._route_onward(route, idx) if self.network is not None else
                              (movement[1], route[idx + 2] if idx + 2 < len(route) else None))
                key = (movement, onward)
                if continuing and old.onward_event is not None:
                    onward_event = old.onward_event
                    self._onward_events.change(onward_event, key)
                    onward_event[1] = key
                else:
                    onward_event = [now, key]
                    self._onward_events.append(onward_event)
            class_event = None
            if self.track_classes:
                if continuing and old.class_event is not None:
                    class_event = old.class_event
                    if class_event[1] != (movement, vclass):
                        for ledger in (self._class_arrivals, self._class_cv_arrivals):
                            ledger.change(class_event, (movement, vclass))
                        class_event[1] = (movement, vclass)
                else:
                    class_event = [now, (movement, vclass)]
                    self._class_arrivals.append(class_event)
                    if self.load_types is not None and typ in self.load_types:
                        self._class_cv_arrivals.append(class_event)
            storage_lane = api.vehicle.getLaneID(vid) if movement[0] in self.storage_lanes else None
            upstream_entered = None
            if region is not None and region.contains(progress):
                upstream_entered = (old.upstream_entered if continuing and old.upstream_entered is not None else now)
            current[vid] = Visit(movement, entered, typ, edge, idx, progress, ff, event, class_event, storage_lane, upstream_entered, onward_event, route)
            if build_states:
                states.append(VehicleState(
                    movement,
                    now - entered,
                    api.vehicle.getSpeed(vid) if need_speed or storage_sample else 0.0,
                    progress,
                    typ,
                    ff,
                    link_length,
                    vid,
                    vclass,
                    persons(vid, typ),
                    eligible(vid, vclass, typ, route, idx, fraction),
                    lane if storage_sample or self.include_lane or self.discharge_observation else None,
                    lane_position,
                    self._route_onward(route, idx) if storage_sample and self.network is not None else onward
                ))
        self.previous = current
        if self.track_classes:
            self._class_arrivals.expire(now - self.window)
            self._class_cv_arrivals.expire(now - self.window)
        for ledger, window in (
            (self._arrivals, self.window),
            (self._cv_arrivals, self.window),
            (self._turn_events, self.turn_window),
            (self._storage_turn_events, self.turn_window)
        ):
            ledger.expire(now - window)
        if self.track_onward:
            self._onward_events.expire(now - self.turn_window)
        return states

    def offered(self, now, step, *, cv=False):
        """Return movement arrival rates in vehicles/second over the observed flow window."""
        exposure = min(self.window, max(step, now - self.start + step))
        counts = (self._cv_arrivals if cv else self._arrivals).counts
        return {m: n / exposure for m, n in counts.items()}

    def offered_by_class(self, now, step, *, cv=False):
        """Return arrival rates in vehicles/second by movement and vehicle class."""
        exposure = min(self.window, max(step, now - self.start + step))
        return {k: n / exposure for k, n in (self._class_cv_arrivals if cv else self._class_arrivals).counts.items()}

    def turns(self, known, observed_states, *, storage=False):
        """Estimate onward turning probabilities from the observed entry-event window."""
        counts = (self._storage_turn_events if storage else self._turn_events).counts
        grouped = {}
        for m in sorted(set(known) | set(counts) | set(observed_states), key=str):
            grouped.setdefault(m[0], []).append(m)
        result = {}
        for ms in grouped.values():
            total = sum((counts[m] for m in ms))
            for m in ms:
                result[m] = counts[m] / total if total else 1 / len(ms)
        return result
