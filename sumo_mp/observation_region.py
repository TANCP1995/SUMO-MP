"""Optional pressure-only regions on an unchanged logical network.

Distances use the same reference-edge coordinates as LogicalNetwork. Physical
membership, route events, storage and signal service are not truncated.
"""
from dataclasses import dataclass, replace
from math import isfinite
from numbers import Real


def observation_lengths(common=None, upstream=None, downstream=None):
    """Resolve scalar defaults and side overrides (metres); None means full link."""
    for value in (common, upstream, downstream):
        if value is not None and (isinstance(value, bool) or not isinstance(value, Real)
                                  or not isfinite(value) or value <= 0):
            raise ValueError('Observation lengths must be positive finite metres or None')
    return (common if upstream is None else upstream,
            common if downstream is None else downstream)


@dataclass(frozen=True)
class ObservationRegion:
    start: float
    end: float
    free_flow_time: float
    full_free_flow_time: float
    full_length: float

    @property
    def length(self):
        return self.end - self.start

    def contains(self, progress):
        x = progress * self.full_length
        return self.start - 1e-8 <= x <= self.end + 1e-8

    def progress(self, progress):
        x = progress * self.full_length
        return min(1.0, max(0.0, (x - self.start) / self.length))

    def calibrated_time(self, full_time):
        # Respect an optional whole-link/movement free-flow calibration while
        # allocating its duration in proportion to the nominal free-flow times.
        return self.free_flow_time * (full_time / self.full_free_flow_time)


class ObservationRegions:
    """Two independent endpoint views; only actually shortened links are stored."""
    def __init__(self, network, upstream=None, downstream=None, *, links=None):
        upstream, downstream = observation_lengths(None, upstream, downstream)
        self.upstream = {}
        self.downstream = {}
        for key in network.links if links is None else sorted(set(links)):
            link = network.links[key]
            for side, limit, result in (('upstream', upstream, self.upstream),
                                        ('downstream', downstream, self.downstream)):
                if limit is None or limit >= link.length:
                    continue
                start = link.length - limit if side == 'upstream' else 0.0
                end = link.length if side == 'upstream' else limit
                if end <= start:
                    raise ValueError(f'Observation length is too small to resolve for link {key}')
                ff = sum(max(0.0, min(end, link.offsets[e] + network.edges[e].length)
                             - max(start, link.offsets[e])) / network.edges[e].speed
                         for e in link.edges)
                if ff <= 0 or not isfinite(ff):
                    raise ValueError(f'Invalid observation free-flow time for link {key}')
                result[key] = ObservationRegion(start, end, ff, link.free_flow_time, link.length)

    @property
    def active(self):
        return bool(self.upstream or self.downstream)

    def lengths(self, network, side):
        regions = getattr(self, side)
        return {key: regions[key].length if key in regions else link.length
                for key, link in network.links.items()}

    def report(self):
        return {side: {key: {'start': r.start, 'end': r.end, 'length': r.length,
                             'free_flow_time': r.free_flow_time, 'full_length': r.full_length}
                       for key, r in getattr(self, side).items()}
                for side in ('upstream', 'downstream')}

    def project(self, vehicles, visits, now, side):
        """Return pressure states; retain all untrimmed states verbatim.

        Entry into an upstream region is observed on each simulation step.
        For a prefix, the full-link visit entry is already the correct entry.
        """
        regions = getattr(self, side)
        if not regions:
            return vehicles
        result = []
        for v in vehicles:
            region = regions.get(v.movement[0])
            if region is None:
                result.append(v)
                continue
            if not region.contains(v.progress):
                continue
            elapsed = v.elapsed
            if side == 'upstream':
                visit = visits.get(v.vehicle_id)
                if visit is None or visit.upstream_entered is None:
                    raise RuntimeError(f'Missing upstream region entry time for {v.vehicle_id}')
                elapsed = max(0.0, now - visit.upstream_entered)
            result.append(replace(v, progress=region.progress(v.progress),
                                  elapsed=elapsed, link_length=region.length,
                                  free_flow_time=region.calibrated_time(v.free_flow_time)))
        return tuple(result)
