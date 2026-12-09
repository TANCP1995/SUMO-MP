"""Regression tests for transit eligibility issues reported in #5. No SUMO required."""
import contextlib
import io
import sys
import unittest
import warnings
from types import SimpleNamespace
from unittest.mock import patch

from sumo_mp import MPController, TransitPolicy, cli
from sumo_mp.core import VehicleState

try:
    import numpy as np
except ImportError:  # numpy comes with the vt extra
    np = None


class Vehicle:
    """Minimal TraCI vehicle domain: a bus 100 m before link index 2 of TLS."""
    def getNextTLS(self, vid): return [('TLS', 2, 100.0, 'r')]
    def getLaneID(self, vid): return 'a_0'
    def getStopState(self, vid): return 0
    def getStops(self, vid): return []
    def getSpeed(self, vid): return 5.0
    def getPersonNumber(self, vid): return 20


API = SimpleNamespace(vehicle=Vehicle(), lane=SimpleNamespace(getMaxSpeed=lambda lane: 13.9))
BUS = VehicleState(('a', 'b'), 60.0, 0.0, 0.3, 'bus', 10.0, 100.0, 'bus0', 'bus', 20, True)


def beta(callback):
    return TransitPolicy(callback).evaluate(API, BUS, 100.0, SimpleNamespace(joins={}), {'TLS': {2}}).beta


class CallbackResultTests(unittest.TestCase):
    @unittest.skipIf(np is None, 'numpy is not installed')
    def test_numpy_results_are_accepted(self):
        limits = np.array([120.0])
        cases = [(np.True_, True), (np.False_, False), (np.int64(1), True), (np.int64(0), False),
                 (np.float64(1.0), True), (np.float64(0.0), False)]
        for value, expected in cases:
            self.assertIs(beta(lambda ctx, v=value: v), expected, repr(value))
        self.assertIs(beta(lambda ctx: ctx.default_beta and ctx.distance_to_tls <= limits[0]), True)

    def test_python_results(self):
        for value, expected in [(True, True), (False, False), (1, True), (0, False), (1.0, True), (0.0, False)]:
            self.assertIs(beta(lambda ctx, v=value: v), expected)

    def test_invalid_results_are_rejected(self):
        invalid = [0.5, 2, -1, '1', None, float('nan'), [1]]
        if np is not None:
            invalid += [np.array([1, 0]), np.float64(0.5)]
        for value in invalid:
            with self.assertRaises(ValueError, msg=repr(value)):
                beta(lambda ctx, v=value: v)


class ActivationTests(unittest.TestCase):
    def policy(self, **kwargs):
        return MPController('scenario.sumocfg', vehicle_weighting='passengers',
                            vehicle_weight_scope='upstream', **kwargs).transit_policy

    def test_no_transit_option_keeps_the_legacy_path(self):
        self.assertIsNone(self.policy())
        self.assertIsNone(self.policy(transit_distance_factor=None, transit_departure_lead_time=None))

    def test_explicit_default_values_activate_the_policy(self):
        for kwargs in ({'transit_distance_factor': 1.0}, {'transit_distance_factor': 0.99},
                       {'transit_departure_lead_time': 0.0}, {'transit_departure_lead_time': 5.0}):
            policy = self.policy(**kwargs)
            self.assertIsNotNone(policy, kwargs)
            self.assertEqual(policy.distance_mode, 'decision-horizon')
        self.assertEqual(self.policy(transit_distance_factor=1.0).distance_factor, 1.0)
        self.assertEqual(self.policy(transit_departure_lead_time=0.0).departure_lead_time, 0.0)

    def cli_kwargs(self, *options):
        with patch.object(sys, 'argv', ['sumo-mp', 'input.sumocfg', '--quiet', *options]), \
                patch.object(cli, 'preflight', side_effect=lambda **kw: kw['binary']), \
                patch.object(cli, 'MPController') as mock, contextlib.redirect_stdout(io.StringIO()):
            cli.main()
        return mock.call_args.kwargs

    def test_cli_passes_unset_options_as_none(self):
        kwargs = self.cli_kwargs()
        self.assertIsNone(kwargs['transit_distance_factor'])
        self.assertIsNone(kwargs['transit_departure_lead_time'])
        kwargs = self.cli_kwargs('--transit-distance-factor', '1.0', '--transit-departure-lead-time', '0')
        self.assertEqual((kwargs['transit_distance_factor'], kwargs['transit_departure_lead_time']), (1.0, 0.0))


class PolicyClassTests(unittest.TestCase):
    def test_max_distance_alone_implies_fixed(self):
        policy = TransitPolicy(max_distance=150)
        self.assertEqual((policy.distance_mode, policy.max_distance), ('fixed', 150.0))
        self.assertEqual(TransitPolicy().distance_mode, 'decision-horizon')

    def test_explicit_mode_conflicts_still_raise(self):
        for kwargs in ({'distance_mode': 'none', 'max_distance': 1}, {'distance_mode': 'decision-horizon', 'max_distance': 1},
                       {'distance_mode': 'fixed'}):
            with self.assertRaises(ValueError):
                TransitPolicy(**kwargs)


class IgnoredOptionTests(unittest.TestCase):
    def build(self, **kwargs):
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter('always')
            MPController('scenario.sumocfg', **kwargs)
        return [str(w.message) for w in caught if issubclass(w.category, UserWarning)]

    def test_warns_for_options_without_effect(self):
        self.assertTrue(any('transit_distance_factor' in m for m in
                            self.build(transit_max_distance=100, transit_distance_factor=2.0)))
        self.assertTrue(any('transit_lookahead_seconds' in m for m in
                            self.build(transit_distance_mode='none', transit_lookahead_seconds=20)))
        self.assertTrue(any('transit_departure_lead_time' in m for m in
                            self.build(transit_departure_lead_time=10, transit_stop_aware=False)))

    def test_no_warning_for_effective_options(self):
        self.assertEqual(self.build(), [])
        self.assertEqual(self.build(transit_eligibility='after-stop', transit_distance_factor=2.0,
                                    transit_lookahead_seconds=20, transit_departure_lead_time=10), [])
        self.assertEqual(self.build(transit_max_distance=100), [])


if __name__ == '__main__':
    unittest.main()
