"""Stop-line FIFO service estimates for phase scoring (not a capacity forecast)."""
from collections import defaultdict
from dataclasses import dataclass
from math import isfinite
from .network import canonical_class
from .permissions import effective_service


@dataclass(frozen=True)
class Head:
    vehicle: str
    successor: str | None
    vehicle_class: str
    target_lane: str | None = None


@dataclass(frozen=True)
class Connection:
    movement: tuple
    successor: str
    allowed: frozenset | None
    rate: float
    target: str | None = None
    signal_index: int | None = None


def next_target(reader, vid, options):
    """Use TraCI's next-link lane when it matches a legal immediate target.

    SUMO getNextLinks returns (lane, via, priority, opened, foe, state,
    direction, length). A missing or ambiguous observation is not guessed.
    Called only for observed vehicles and only where multiple targets exist.
    """
    if not options or not callable(getattr(reader,'getNextLinks',None)):
        return None
    try:
        links=reader.getNextLinks(vid)
        target=links[0][0] if links else None
        return target if target in options else None
    except (AttributeError,NotImplementedError):
        return None
    except Exception as exc:
        if type(exc).__name__=='TraCIException': return None
        raise


class LaneHeadService:
    """Known heads replace the lane's nominal allocation; unknown heads do not.

    ``heads[lane] is None`` means *confirmed empty* (all observation only).
    An absent key means unknown, not empty. Subset mode never queries lane vehicle
    lists and reads route/position/speed only for selected type IDs.
    """
    def __init__(self):
        self.phases = {}
        self.edges = {}
        self.lengths = {}
        self.targets = defaultdict(set)

    def compile(self, tls, phases, links, pair, edge_of, capacity, permissions=None, *, lane_length=None):
        lanes = {a for group in links for a,b in group if pair(a,b) is not None}
        self.edges.update({a: edge_of(a) for a in lanes})
        if lane_length is not None:
            self.lengths.update({a: lane_length(a) for a in lanes})
        nominal = defaultdict(lambda: defaultdict(dict))
        for row in capacity.rows:
            if row['tls'] == tls and row['nominal_veh_h'] > 0:
                nominal[row['phase_state']][row['lane']][(row['from_link'],row['to_link'])] = row['nominal_veh_h']/3600.
        compiled = []
        for phase in phases:
            entries = defaultdict(list)
            resources = defaultdict(list)
            for r in capacity.resources.get((tls,phase.state), ()):
                resources[r.lane].append(r)
            for i, group in enumerate(links):
                color = phase.state[i]
                if color not in 'Ggs':
                    continue
                for a,b in group:
                    m = pair(a,b)
                    if m is None or m not in phase.service:
                        continue
                    if a in capacity.shares and capacity.shares[a].get(m,0.) <= 0:
                        continue
                    status = capacity.conflicts.status(tls,i,a,b,phase.state) if color in 'gs' else 'not_applicable'
                    factor = capacity.factors[color+'_unopposed'] if status == 'unopposed' else capacity.factors[color]
                    factor = capacity.overrides.get((tls,a,m,phase.state),factor)
                    rate = capacity.lane_rates.get(a,capacity.saturation)*factor
                    if rate > 0:
                        allowed = None if permissions is None else frozenset(permissions(i,a,b))
                        entries[a].append(Connection(m,edge_of(b),allowed,rate,b,i))
                        self.targets[a,edge_of(b)].add(b)
            compiled.append((dict(entries),dict(nominal[phase.state]),dict(resources)))
        self.phases[tls] = (tuple(compiled), frozenset(lanes))

    def _head(self, vehicle, vid, edge, lane=None, resolve_target=False):
        if vehicle.getRoadID(vid) != edge:
            return None
        route = vehicle.getRoute(vid)
        idx = vehicle.getRouteIndex(vid)
        if not 0 <= idx < len(route) or route[idx] != edge:
            return None
        successor=route[idx+1] if idx+1<len(route) else None
        target=None
        if resolve_target and successor is not None:
            options=self.targets.get((lane,successor),set())
            target=next(iter(options)) if len(options)==1 else next_target(vehicle,vid,options)
        return Head(vid,successor,canonical_class(vehicle.getVehicleClass(vid)),target)

    @staticmethod
    def _nonfatal(exc):
        return type(exc).__name__ == 'TraCIException'

    def read(self, api, tls_ids, *, vehicle_reader=None, mode='all', cv_types=(), distance=3., stop_speed=.1, resolve_target=False):
        lanes = set().union(*(self.phases[tls][1] for tls in tls_ids))
        vehicle = vehicle_reader if vehicle_reader is not None else api.vehicle
        teleporting = set(api.simulation.getStartingTeleportIDList()) if hasattr(api,'simulation') and hasattr(api.simulation,'getStartingTeleportIDList') else set()
        heads = {}
        if mode in ('subset', 'cv'):
            foremost = {}
            uncertain = set()
            # Type classification is the only getter used for unselected vehicles in this module.
            for vid in vehicle.getIDList():
                if vid in teleporting:
                    continue
                try:
                    if vehicle.getTypeID(vid) not in cv_types:
                        continue
                    lane = vehicle.getLaneID(vid)
                    if lane not in lanes:
                        continue
                    pos = vehicle.getLanePosition(vid)
                    if not isfinite(pos) or pos < 0:
                        uncertain.add(lane)
                    elif lane not in foremost or (pos,vid)>foremost[lane]:
                        foremost[lane] = (pos,vid)
                except Exception as exc:
                    if not self._nonfatal(exc): raise
            for lane,(pos,vid) in foremost.items():
                if lane in uncertain:
                    continue
                length = self.lengths.get(lane)
                if length is None or not isfinite(length) or not 0 <= length-pos <= distance:
                    continue
                try:
                    speed = vehicle.getSpeed(vid)
                    if not isfinite(speed) or not 0 <= speed <= stop_speed:
                        continue
                    head = self._head(vehicle,vid,self.edges[lane],lane,resolve_target)
                    # No next edge is not evidence that an observed vehicle blocks a movement.
                    if head is not None and head.successor is not None:
                        heads[lane] = head
                except Exception as exc:
                    if not self._nonfatal(exc): raise
            return heads
        if mode != 'all':
            raise ValueError('head observation must be all or subset')
        for lane in sorted(lanes):
            ids = [v for v in api.lane.getLastStepVehicleIDs(lane) if v not in teleporting]
            if not ids:
                heads[lane] = None
                continue
            try:
                positions = [(vehicle.getLanePosition(v),v) for v in ids]
                if any(not isfinite(pos) for pos,_ in positions):
                    continue
                _,vid = max(positions)
                # Never replace the true head by a follower in a desired class.
                if vehicle.getLaneID(vid) != lane:
                    continue
                head = self._head(vehicle,vid,self.edges[lane],lane,resolve_target)
                if head is not None:
                    heads[lane] = head
            except Exception as exc:
                if not self._nonfatal(exc): raise
        return heads

    def rates(self, tls, heads, baseline, *, class_u=None, restricted=()):
        """Replace only known lanes, preserving the original unknown-lane rates.

        ``baseline`` includes existing class-aware scoring adjustments. The
        corresponding lane contributions are removed before adding head rates.
        The physical lane budget is never multiplied by destination lane count.
        """
        local_heads = heads.keys() & self.phases[tls][1]
        if not local_heads:
            return [dict(base) for base in baseline]
        result = []
        class_u = class_u or {}
        for (entries,nominal,resources),base in zip(self.phases[tls][0],baseline):
            rates = defaultdict(float,base)
            for lane in sorted(local_heads):
                lane_nom = nominal.get(lane,{})
                adjusted = effective_service(resources.get(lane,()),class_u,lane_nom) if restricted else lane_nom
                for m,r in lane_nom.items():
                    rates[m] -= adjusted[m] if m in restricted else r
                head = heads[lane]
                if head is None or head.successor is None:
                    continue
                eligible = [c for c in entries.get(lane,()) if c.successor == head.successor and
                            (c.allowed is None or head.vehicle_class in c.allowed)]
                if eligible:
                    c = max(eligible,key=lambda c:c.rate)
                    rates[c.movement] += c.rate
            result.append({m:max(0.,r) for m,r in rates.items() if r>1e-12})
        return result
