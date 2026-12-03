"""Exact load reuse and per-step reader behavior (no SUMO executable required)."""
import unittest
from types import SimpleNamespace
from sumo_mp.core import Phase
from sumo_mp.performance import Profile, VehicleReader
from sumo_mp.timing import PreparedLoad, local_load


class LoadCacheTests(unittest.TestCase):
    def test_exact_key_and_eviction(self):
        a, b = ('a', 'b'), ('c', 'd')
        phases = (Phase('Gr', {a: 0.5}), Phase('rG', {b: 0.5}))
        load = PreparedLoad(phases, cache_size=2)
        vectors = [{a: 0.1, b: 0.2}, {b: 0.3}, {b: 0.2, a: 0.1},
                   {a: 0.10000000001, b: 0.2}, {b: 0.3}, {}, {('x', 'y'): 0.1}]
        for vector in vectors:
            self.assertEqual(load(vector), local_load(phases, vector))
            self.assertLessEqual(len(load.cache), 2)
        self.assertEqual(load.solves, 4)
        self.assertEqual(load.hits, 1)


class ReaderTests(unittest.TestCase):
    def test_fresh_results_and_fallback(self):
        # Fake subscription API: zero is a valid returned speed, None/missing
        # values must use a live getter, and the next step replaces all data.
        for profile in (Profile(), Profile('unused.json')):
            live = {'v': 7.0}
            data = {'v': {64: 0.0, 79: 'CV'}}
            calls = []
            raw = SimpleNamespace(getIDList=lambda: list(live), getTypeID=lambda v: 'CV',
                getSpeed=lambda v: calls.append(v) or live[v], subscribe=lambda *x: None,
                getAllSubscriptionResults=lambda: data, getSubscriptionResults=lambda v: data.get(v))
            r = VehicleReader(raw, 'subscription', profile)
            r.begin(); self.assertEqual(r.getSpeed('v'), 0.0); self.assertEqual(calls, [])
            data['v'] = {64: None}; r.begin(); self.assertEqual(r.getSpeed('v'), 7.0)
            data['v'] = {64: 5.0}; r.begin(); self.assertEqual(r.getSpeed('v'), 5.0)
            live.clear(); r.begin(); self.assertEqual(r.getIDList(), ())

    def test_subset_type_snapshot(self):
        types = {'a': 'CV', 'b': 'other'}
        for profile in (Profile(), Profile('unused.json')):
            raw = SimpleNamespace(getIDList=lambda: list(types), getTypeID=lambda v: types[v])
            r = VehicleReader(raw, 'direct', profile, observed_types={'CV'})
            r.begin(); self.assertEqual(r.getIDList(), ('a',)); self.assertEqual(r.getTypeID('a'), 'CV')
            types.update(a='other', b='CV'); r.begin(); self.assertEqual(r.getIDList(), ('b',))
            types.update(a='CV', b='other')
