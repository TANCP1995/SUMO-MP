"""Run the z3 models and exhaustive checks in validation/invariants/.

Each script exits 0 only if every check gives its expected result (PROVED,
or COUNTEREXAMPLE for the documented counterexamples).
"""
import os
import subprocess
import sys
import unittest

try:
    import z3  # noqa: F401
except ImportError:  # pragma: no cover
    z3 = None

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'validation', 'invariants'))


@unittest.skipIf(z3 is None, 'z3-solver is not installed')
class Z3InvariantScripts(unittest.TestCase):
    def run_script(self, name):
        result = subprocess.run([sys.executable, os.path.join(ROOT, name)], cwd=ROOT,
                                capture_output=True, text=True, timeout=600)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_timing(self):
        self.run_script('timing_z3.py')

    def test_green_window(self):
        self.run_script('green_window_z3.py')

    def test_selection(self):
        self.run_script('selection_z3.py')

    def test_service(self):
        self.run_script('service_z3.py')

    def test_clearance_exhaustive(self):
        self.run_script('clearance_exhaustive.py')


if __name__ == '__main__':
    unittest.main()
