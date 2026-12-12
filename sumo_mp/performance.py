"""Opt-in wall-clock diagnostics and fresh per-step vehicle subscriptions."""

from collections import Counter, defaultdict
from contextlib import contextmanager, nullcontext
from pathlib import Path
from time import perf_counter
import json
import warnings
# Stable TraCI protocol variable identifiers (SUMO Vehicle Value Retrieval).
# Use full route rather than route ID: in-place rerouting may keep the ID.
VARIABLES = {
    'getRoadID': 80,
    'getVehicleClass': 73,
    'getRoute': 84,
    'getRouteIndex': 105,
    'getTypeID': 79,
    'getLaneID': 81,
    'getLanePosition': 86,
    'getSpeed': 64
}


class Profile:
    """Collect optional wall-clock timings and operation counts without changing control decisions."""

    def __init__(self, path=None):
        self.path = path
        self.seconds = defaultdict(float)
        self.calls = Counter()
        self.counts = Counter()

    @contextmanager
    def _measure(self, name):
        t = perf_counter()
        try:
            yield
        finally:
            self.seconds[name] += perf_counter() - t
            self.calls[name] += 1

    def measure(self, name):
        return self._measure(name) if self.path else nullcontext()

    def count(self, name, n=1):
        if self.path:
            self.counts[name] += n

    def write(self, **meta):
        if not self.path:
            return
        p = Path(self.path)
        p.parent.mkdir(parents=True, exist_ok=True)
        seconds = dict(self.seconds)
        if 'observation' in seconds:
            seconds['observation_after_snapshot'] = max(
                0.0,
                seconds['observation'] - seconds.get('vehicle_snapshot', 0.0)
            )
        p.write_text(
            json.dumps(
                {
                    **meta,
                    'seconds': seconds,
                    'calls': dict(self.calls),
                    'counts': dict(self.counts),
                    'note': (
                        'Wall-clock timings; nested sections are not additive. Subscription decode time is '
                        'included in simulation_step.'
                    )
                },
                indent=2
            ) + '\n',
            encoding='utf-8'
        )


class VehicleReader:
    """One snapshot per observation; no reuse of prior-step values.

    The ordered ID list is still authoritative. A missing subscription result
    falls back to the original getter. Never infer vClass or type from route ID.
    Caller owns the connection and must not mutate subscribed variables between
    simulationStep and observation, including vehicle type changes. Subset
    subscriptions request only the type label for unobserved vehicles. On a
    demotion, discard the previous tier's final batch before state processing.
    Direct mode is safe for external API owners.
    """

    def __init__(self, vehicle, mode, profile, fields=None, observed_types=None):
        self.raw = vehicle
        self.observed_types = observed_types
        self.type_snapshot = {}
        self.profile = profile
        self.subscribed = set()
        self.type_only = set()
        self.results = {}
        self.ids = ()
        self.variables = {k: v for k, v in VARIABLES.items() if hasattr(vehicle, k)}
        self.subscription_vars = tuple((v for k, v in self.variables.items() if fields is None or k in fields))
        self.mode = mode if mode == 'direct' or all((callable(getattr(vehicle, k, None)) for k in (
            'subscribe',
            'getAllSubscriptionResults',
            'getSubscriptionResults'
        ))) else 'direct'
        if observed_types is not None and self.mode == 'subscription':
            # Downgrading must remove any old traffic-state variables, even on
            # backends that merge repeated subscription requests.
            if not callable(getattr(vehicle, 'unsubscribe', None)):
                self.mode = 'direct'
            elif VARIABLES['getTypeID'] not in self.subscription_vars:
                self.subscription_vars += (VARIABLES['getTypeID'],)
        # Bind once, not for each vehicle field.
        for name, var in self.variables.items():
            setattr(self, name, self._getter(name, var))

    def _getter(self, name, var):
        raw = getattr(self.raw, name)
        # Bind the type-specific branch once; other getters never consult the
        # type snapshot. Missing/None subscription values still use live getters.
        is_type = name == 'getTypeID'
        if not self.profile.path:
            if self.mode == 'direct' and not (is_type and self.observed_types is not None):
                return raw
            if is_type:
                def fast(vid):
                    if vid in self.type_snapshot:
                        return self.type_snapshot[vid]
                    data = self.results.get(vid)
                    value = None if data is None else data.get(var)
                    return raw(vid) if value is None else value
            else:
                def fast(vid):
                    data = self.results.get(vid)
                    value = None if data is None else data.get(var)
                    return raw(vid) if value is None else value
            return fast

        def get(vid):
            if is_type and vid in self.type_snapshot:
                return self.type_snapshot[vid]
            data = self.results.get(vid)
            value = None if data is None else data.get(var)
            if value is not None:
                self.profile.count('subscription_values_used')
                return value
            self.profile.count('vehicle_getter_calls')
            return raw(vid)
        return get

    def __getattr__(self, name):
        raw = getattr(self.raw, name)
        if name in (
            'getPersonNumber',
            'getStops',
            'getNextStops',
            'getStopState'
        ) and self.profile.path and callable(raw):

            def call(*args, **kwargs):
                self.profile.count('aux_vehicle_getter_calls')
                return raw(*args, **kwargs)
            return call
        return raw

    def getIDList(self):
        return self.ids

    def _read_types(self, ids, data):
        """Use current-step labels; query live only when a label is unavailable."""
        type_var = VARIABLES['getTypeID']
        raw_type = self.raw.getTypeID
        profile = self.profile
        labels = {}
        subscription_hits = 0
        with profile.measure('type_classification'):
            for vid in ids:
                values = data.get(vid)
                typ = values.get(type_var) if values is not None else None
                if typ is None:
                    if profile.path:
                        profile.count('type_getter_calls')
                        with profile.measure('type_getter'):
                            typ = raw_type(vid)
                    else:
                        typ = raw_type(vid)
                else:
                    subscription_hits += 1
                labels[vid] = typ
        profile.count('type_subscription_values_used', subscription_hits)
        profile.count('type_discovery_vehicles', len(ids))
        self.type_snapshot = labels
        self.ids = tuple(vid for vid in ids if labels[vid] in self.observed_types)

    def _begin_subset(self, teleporting):
        teleporting = set(teleporting)
        ids = tuple(vid for vid in self.ids if vid not in teleporting)
        if self.mode != 'subscription':
            self._read_types(ids, {})
            return
        active = set(ids)
        type_vars = (VARIABLES['getTypeID'],)
        try:
            # Remove live subscriptions on starting teleports; departed IDs
            # are automatically removed by SUMO. Never reuse their old values.
            for vid in (self.subscribed | self.type_only) & teleporting:
                self.raw.unsubscribe(vid)
            self.subscribed.intersection_update(active)
            self.type_only.intersection_update(active)
            batch = self.raw.getAllSubscriptionResults() or {}
            self.profile.count('subscription_batches')
            # Trust only current results from subscriptions owned by this reader.
            data = {vid: batch[vid] for vid in self.subscribed | self.type_only if vid in batch}
            self._read_types(ids, data)
            selected = set(self.ids)
            for vid in ids:
                full = vid in selected
                tier = self.subscribed if full else self.type_only
                other = self.type_only if full else self.subscribed
                if vid in other:
                    self.raw.unsubscribe(vid)
                    other.remove(vid)
                    self.profile.count('subscription_tier_changes')
                if vid not in tier or vid not in data:
                    # Register ownership before sending so fallback can also
                    # clean up a subscription that failed after server creation.
                    tier.add(vid)
                    self.raw.subscribe(vid, self.subscription_vars if full else type_vars)
                    self.profile.count('subscriptions_created' if full else 'type_only_subscriptions_created')
                    if full:
                        current = self.raw.getSubscriptionResults(vid)
                        if current is not None:
                            self.results[vid] = current
                elif full:
                    self.results[vid] = data[vid]
        except (NotImplementedError, AttributeError) as exc:
            self._fallback(exc)
            self._read_types(ids, {})
        except Exception as exc:
            if type(exc).__name__ != 'TraCIException':
                raise
            self._fallback(exc)
            self._read_types(ids, {})

    def begin(self, teleporting=()):
        self.ids = tuple(self.raw.getIDList())
        self.type_snapshot = {}
        self.results = {}
        self.profile.count('vehicle_id_lists')
        if self.observed_types is not None:
            self._begin_subset(teleporting)
            return
        if self.mode != 'subscription':
            return
        active = set(self.ids) - set(teleporting)
        self.subscribed.intersection_update(active)
        # Read fresh subscription results once, not one call per variable.
        data = self.raw.getAllSubscriptionResults() or {}
        self.profile.count('subscription_batches')
        self.results = {v: data[v] for v in self.subscribed if v in data}
        # New vehicles and returned teleports may have no subscription yet.
        for vid in self.ids:
            if vid not in active or vid in self.results:
                continue
            try:
                self.raw.subscribe(vid, self.subscription_vars)
                self.profile.count('subscriptions_created')
                self.subscribed.add(vid)
                current = self.raw.getSubscriptionResults(vid)
                if current is not None:
                    self.results[vid] = current
            except (NotImplementedError, AttributeError) as exc:
                self._fallback(exc)
                break
            except Exception as exc:
                # TraCI's protocol-error class is nonfatal. A closed connection
                # or other unexpected exception must propagate.
                if type(exc).__name__ != 'TraCIException':
                    raise
                self._fallback(exc)
                break

    def _fallback(self, exc):
        self.profile.count('subscription_fallbacks')
        self.mode = 'direct'
        self.results = {}
        # Remove subscriptions owned by this reader when the API supports it.
        unsubscribe = getattr(self.raw, 'unsubscribe', None)
        if unsubscribe:
            for vid in self.subscribed | self.type_only:
                try:
                    unsubscribe(vid)
                except Exception as err:
                    if type(err).__name__ != 'TraCIException' and (not isinstance(err, NotImplementedError)):
                        raise
        self.subscribed.clear()
        self.type_only.clear()
        warnings.warn(f'Vehicle subscription unavailable; using direct getters: {exc}', RuntimeWarning, stacklevel=3)
