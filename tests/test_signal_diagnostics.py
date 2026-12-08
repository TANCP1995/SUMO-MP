"""Signal diagnostics are reproducible across Python processes. No SUMO required."""
from types import SimpleNamespace as NS
import unittest

from sumo_mp import MPController
from sumo_mp.performance import Profile


class SignalDiagnosticsTests(unittest.TestCase):
    def test_served_movements_are_sorted(self):
        # served is a set; its iteration order depends on PYTHONHASHSEED.
        rows = []
        fake = NS(profile=Profile(None),
                  api=NS(trafficlight=NS(setRedYellowGreenState=lambda tls, state: None)),
                  sink=NS(enabled=lambda group: True, emit=lambda group, row, time, tls: rows.append(row)))
        signal = NS(deployed_state='', movements=(), red_since={})
        served = {('b', 'x'), ('a', 'y'), ('c', 'z'), ('a', 'b')}
        MPController._apply(fake, 'T', signal, 'GGGG', 0.0, served)
        self.assertEqual(rows[0]['served'], (('a', 'b'), ('a', 'y'), ('b', 'x'), ('c', 'z')))


if __name__ == '__main__':
    unittest.main()
