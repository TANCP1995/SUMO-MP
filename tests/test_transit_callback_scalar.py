"""Independent regression tests for the binary transit callback contract."""
import builtins
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from sumo_mp import TransitPolicy
from sumo_mp.core import VehicleState


class TransitCallbackScalarTests(unittest.TestCase):
    def evaluate(self, value):
        vehicle = SimpleNamespace(
            getNextTLS=lambda vid: [('J', 0, 50.0, 'r')],
            getLaneID=lambda vid: 'a_0',
            getStopState=lambda vid: 0,
            getStops=lambda vid: [],
            getSpeed=lambda vid: 5.0,
        )
        api = SimpleNamespace(vehicle=vehicle,
                              lane=SimpleNamespace(getMaxSpeed=lambda lane: 10.0))
        bus = VehicleState(('a', 'b'), 20.0, 5.0, 0.5, 'bus', 10.0,
                           100.0, 'bus0', 'bus', 20, True)
        policy = TransitPolicy(lambda ctx: value)
        return policy.evaluate(api, bus, 100.0, SimpleNamespace(joins={}),
                               {'J': {0}}).beta

    def assert_rejected(self, values):
        for value in values:
            with self.subTest(value=repr(value)):
                with self.assertRaisesRegex(ValueError, 'must return 0 or 1'):
                    self.evaluate(value)

    def test_python_binary_scalars(self):
        for value in (True, False, 0, 1, 0.0, 1.0, -0.0):
            with self.subTest(value=repr(value)):
                self.assertIs(self.evaluate(value), bool(value))

    def test_invalid_python_values(self):
        self.assert_rejected((1+0j, 0j, 2, -1, 0.5, float('nan'),
                              float('inf'), '1', b'1', None, [1], (1,)))

    def test_without_numpy(self):
        original_import = builtins.__import__

        def no_numpy(name, *args, **kwargs):
            if name == 'numpy' or name.startswith('numpy.'):
                raise ImportError('NumPy deliberately unavailable')
            return original_import(name, *args, **kwargs)

        with patch('builtins.__import__', side_effect=no_numpy):
            self.assertIs(self.evaluate(True), True)
            self.assertIs(self.evaluate(0), False)
            self.assert_rejected((1+0j, [1], None))

    def test_numpy_binary_scalars_and_invalid_values(self):
        try:
            import numpy as np
        except ImportError:
            self.skipTest('NumPy is optional')
        for dtype in (np.bool_, np.int8, np.int64, np.uint32, np.uint64,
                      np.float16, np.float32, np.float64, np.longdouble):
            for bit in (0, 1):
                with self.subTest(dtype=str(dtype), bit=bit):
                    self.assertIs(self.evaluate(dtype(bit)), bool(bit))
        self.assert_rejected((np.array([1]), np.array(1), np.array([[0]]),
                              np.array([1, 0]), np.complex64(1),
                              np.complex128(1), np.timedelta64(1, 's'),
                              np.float32(0.5), np.float64('nan'), np.int64(2)))
