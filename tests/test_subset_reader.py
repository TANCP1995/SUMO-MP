"""Tiered subscriptions preserve per-step sample membership and field access."""
import unittest
from sumo_mp.performance import Profile, VehicleReader, VARIABLES

TYPE, SPEED = VARIABLES['getTypeID'], VARIABLES['getSpeed']


class TraCIException(Exception):
    pass


class VehicleAPI:
    """Model current-step results and additive resubscription (worst case)."""
    def __init__(self):
        self.types = {'n': 'NV', 'c': 'CV'}
        self.speeds = {'n': 3., 'c': 5.}
        self.subs = {}
        self.results = {}
        self.type_calls = []
        self.speed_calls = []
        self.requests = []
        self.fail = None
        self.batches = 0

    def getIDList(self):
        return tuple(self.types)

    def getTypeID(self, vid):
        self.type_calls.append(vid)
        return self.types[vid]

    def getSpeed(self, vid):
        assert self.types[vid] == 'CV', 'non-sample speed queried'
        self.speed_calls.append(vid)
        return self.speeds[vid]

    def subscribe(self, vid, variables):
        self.requests.append((vid, tuple(variables)))
        assert self.types[vid] == 'CV' or set(variables) == {TYPE}
        self.subs.setdefault(vid, set()).update(variables)
        self.results[vid] = self.values(vid)
        if self.fail == vid:
            raise TraCIException('injected subscription failure')

    def unsubscribe(self, vid):
        self.subs.pop(vid, None)
        # TraCI may retain the decoded result until the following step.

    def values(self, vid):
        return {v: self.types[vid] if v == TYPE else self.speeds[vid]
                for v in self.subs[vid]}

    def getAllSubscriptionResults(self):
        self.batches += 1
        return self.results

    def getSubscriptionResults(self, vid):
        return self.results.get(vid)

    def step(self):
        self.subs = {v: s for v, s in self.subs.items() if v in self.types}
        self.results = {v: self.values(v) for v in self.subs}


class SubsetReaderTests(unittest.TestCase):
    def reader(self, raw, profile=None, **kw):
        return VehicleReader(raw, 'subscription', profile or Profile(),
                             fields={'getSpeed'}, observed_types={'CV'}, **kw)

    def check_sample(self, reader, raw, teleporting=()):
        self.assertEqual(reader.getIDList(), tuple(v for v in raw.types
                         if raw.types[v] == 'CV' and v not in teleporting))
        for vid in reader.getIDList():
            self.assertEqual(reader.getTypeID(vid), raw.types[vid])
            self.assertEqual(reader.getSpeed(vid), raw.speeds[vid])
        self.assertTrue(set(reader.results) <= set(reader.getIDList()))
        self.assertEqual(reader.subscribed, set(reader.getIDList()) if reader.mode == 'subscription' else set())

    def test_fixed_types_no_repeated_getters(self):
        for profile in (Profile(), Profile('unused.json')):
            raw = VehicleAPI(); reader = self.reader(raw, profile)
            reader.begin(); self.check_sample(reader, raw)
            for i in range(20):
                raw.speeds['c'] = float(i); raw.step(); reader.begin()
                self.check_sample(reader, raw)
            self.assertEqual(raw.type_calls, ['n', 'c'])
            self.assertEqual(raw.speed_calls, [])
            self.assertEqual(raw.subs, {'n': {TYPE}, 'c': {TYPE, SPEED}})
            self.assertEqual(raw.batches, 21)
            self.assertEqual(len(raw.requests), 2)
            if profile.path:
                self.assertEqual(profile.counts['type_getter_calls'], 2)
                self.assertEqual(profile.counts['type_subscription_values_used'], 40)
                self.assertEqual(profile.counts['type_only_subscriptions_created'], 1)
                self.assertEqual(profile.counts['subscriptions_created'], 1)
                self.assertIn('type_getter', profile.seconds)

    def test_dynamic_promotion_demotion_current_step(self):
        raw = VehicleAPI(); reader = self.reader(raw)
        reader.begin(); raw.types.update(n='CV', c='NV'); raw.step()
        reader.begin(); self.check_sample(reader, raw)
        self.assertEqual(raw.subs, {'n': {TYPE, SPEED}, 'c': {TYPE}})
        self.assertEqual(raw.type_calls, ['n', 'c'])
        raw.step(); reader.begin(); self.check_sample(reader, raw)
        self.assertEqual(len(raw.requests), 4)
        self.assertNotIn('c', reader.results)
        raw.types.update(n='NV', c='CV'); raw.step(); reader.begin()
        self.check_sample(reader, raw)
        self.assertEqual(raw.subs, {'n': {TYPE}, 'c': {TYPE, SPEED}})

    def test_missing_type_and_missing_subscription(self):
        raw = VehicleAPI(); reader = self.reader(raw); reader.begin()
        raw.step(); raw.results['n'].pop(TYPE); raw.results['c'][TYPE] = None
        reader.begin(); self.check_sample(reader, raw)
        self.assertEqual(raw.type_calls, ['n', 'c', 'n', 'c'])
        raw.step(); del raw.results['c']; reader.begin()
        self.check_sample(reader, raw)
        self.assertEqual(raw.type_calls[-1], 'c')
        self.assertEqual(raw.requests[-1], ('c', (SPEED, TYPE)))

    def test_departures_arrivals_and_teleports(self):
        raw = VehicleAPI(); reader = self.reader(raw); reader.begin()
        del raw.types['n']; raw.types['new'] = 'NV'; raw.speeds['new'] = 1.
        raw.step(); reader.begin(('c',)); self.check_sample(reader, raw, ('c',))
        self.assertEqual(raw.subs, {'new': {TYPE}})
        self.assertEqual(set(reader.type_snapshot), {'new'})
        raw.types['c'] = 'NV'; raw.step(); reader.begin(); self.check_sample(reader, raw)
        self.assertEqual(raw.subs, {'new': {TYPE}, 'c': {TYPE}})
        self.assertEqual(raw.type_calls, ['n', 'c', 'new', 'c'])
        raw.types.clear(); raw.step(); reader.begin()
        self.assertEqual(reader.type_only | reader.subscribed, set())
        self.assertEqual(reader.type_snapshot, {})

    def test_subscription_failure_cleans_both_tiers(self):
        raw = VehicleAPI(); reader = self.reader(raw)
        reader.begin(); raw.types['new'] = 'CV'; raw.speeds['new'] = 8.; raw.step()
        raw.fail = 'new'
        with self.assertWarns(RuntimeWarning):
            reader.begin()
        self.assertEqual(reader.mode, 'direct')
        self.assertEqual(raw.subs, {})
        self.assertEqual(reader.subscribed | reader.type_only, set())
        self.check_sample(reader, raw)
        raw.types['n'] = 'CV'; reader.begin(); self.check_sample(reader, raw)

    def test_direct_is_live_and_does_not_subscribe(self):
        raw = VehicleAPI(); profile = Profile('unused.json')
        reader = VehicleReader(raw, 'direct', profile, observed_types={'CV'})
        reader.begin(); self.check_sample(reader, raw)
        raw.types.update(n='CV', c='NV')  # no simulationStep
        reader.begin(); self.check_sample(reader, raw)
        self.assertEqual(raw.type_calls, ['n', 'c', 'n', 'c'])
        self.assertEqual(raw.requests, [])
        self.assertEqual(profile.counts['type_getter_calls'], 4)

    def test_no_unsubscribe_support_uses_direct(self):
        raw = VehicleAPI(); raw.unsubscribe = None; reader = self.reader(raw)
        self.assertEqual(reader.mode, 'direct')
        reader.begin(); self.check_sample(reader, raw)
        self.assertEqual(raw.requests, [])

    def test_no_reuse_of_unowned_subscription_labels(self):
        raw = VehicleAPI(); raw.results = {'n': {TYPE: 'CV'}, 'c': {TYPE: 'NV'}}
        reader = self.reader(raw); reader.begin(); self.check_sample(reader, raw)
        self.assertEqual(raw.type_calls, ['n', 'c'])


if __name__ == '__main__':
    unittest.main()
