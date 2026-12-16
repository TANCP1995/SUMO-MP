"""libtraci backend: SUMO's C++ TraCI client (separate SUMO process, traci API). No SUMO required."""
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from sumo_mp import MPController
from sumo_mp.preflight import UsageError, require_module, resolve_binary
from sumo_mp.simulation import import_backend, simulation_command


class LibtraciBackendTests(unittest.TestCase):
    def test_controller_accepts_libtraci(self):
        self.assertEqual(MPController('scenario.sumocfg', backend='libtraci').backend, 'libtraci')
        with self.assertRaises(ValueError):
            MPController('scenario.sumocfg', backend='libtracy')

    def test_gui_is_allowed_with_a_separate_sumo_process(self):
        binary, args = simulation_command('sumo', gui=True, backend='libtraci')
        self.assertEqual(Path(binary).name, 'sumo-gui')
        self.assertIn('--start', args)
        with self.assertRaises(ValueError):
            simulation_command('sumo', gui=True, backend='libsumo')

    def test_libtraci_still_needs_the_sumo_executable(self):
        with self.assertRaises(UsageError):
            resolve_binary('sumo', backend='libtraci', which=lambda name: None, environ={})
        self.assertEqual(resolve_binary('/no/such/sumo', backend='libsumo', environ={}), '/no/such/sumo')

    def fake_sumo_home(self, root):
        package = Path(root) / 'tools' / 'libtraci'
        package.mkdir(parents=True)
        (package / '__init__.py').write_text('MARKER = "from SUMO_HOME"\n')
        return root

    def test_import_from_sumo_home_tools(self):
        module = object()
        calls = []

        def fake_import(name):
            calls.append(name)
            if len(calls) == 1:
                raise ModuleNotFoundError("No module named 'libtraci'", name='libtraci')
            return module
        with mock.patch.object(sys, 'path', list(sys.path)), \
                mock.patch('sumo_mp.simulation.importlib.import_module', side_effect=fake_import):
            self.assertIs(import_backend('libtraci', environ={'SUMO_HOME': '/opt/sumo'}), module)
            self.assertIn(str(Path('/opt/sumo') / 'tools'), sys.path)
        self.assertEqual(calls, ['libtraci', 'libtraci'])

    def test_missing_libtraci_is_reported_with_a_hint(self):
        with mock.patch('importlib.util.find_spec', return_value=None):
            with tempfile.TemporaryDirectory() as home:
                require_module('libtraci', environ={'SUMO_HOME': self.fake_sumo_home(home)})
            with self.assertRaises(UsageError) as ctx:
                require_module('libtraci', environ={})
        self.assertIn('SUMO_HOME', ctx.exception.hint)

    def test_other_missing_modules_are_not_searched_in_sumo_home(self):
        with tempfile.TemporaryDirectory() as home, self.assertRaises(ModuleNotFoundError):
            import_backend('no_such_backend_module', environ={'SUMO_HOME': home})


if __name__ == '__main__':
    unittest.main()
