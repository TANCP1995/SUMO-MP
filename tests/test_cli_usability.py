"""Command-line checks, error messages and run summary; no SUMO required."""
import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from sumo_mp import cli
from sumo_mp.controller import tls_selection_error
from sumo_mp.preflight import (UsageError, check_display, explain, format_summary, preflight, require_module,
                               resolve_binary, split_sumo_args)


class FatalTraCIError(Exception):
    """Stand-in with the TraCI exception's class name."""


class FakeController:
    instances = []

    def __init__(self, sumocfg=None, **kwargs):
        self.sumocfg, self.kwargs, self.run_kwargs = sumocfg, kwargs, None
        FakeController.instances.append(self)

    def run(self, **kwargs):
        self.run_kwargs = kwargs
        return []

    def summary(self):
        return {'traffic_lights': 2, 'decisions': 10, 'phase_changes': 4, 'start_time': 0.0, 'end_time': 99.0}


def run_cli(argv):
    out, err = io.StringIO(), io.StringIO()
    code = 0
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        try:
            cli.main(argv)
        except SystemExit as exc:
            code = exc.code
    return code, out.getvalue(), err.getvalue()


class SplitArgsTests(unittest.TestCase):
    def test_split(self):
        self.assertEqual(split_sumo_args(['a.sumocfg', '--pressure', 'q']), (['a.sumocfg', '--pressure', 'q'], []))
        self.assertEqual(split_sumo_args(['a.sumocfg', '--', '--tripinfo-output', 't.xml', '--', 'x']),
                         (['a.sumocfg'], ['--tripinfo-output', 't.xml', '--', 'x']))


class BinaryTests(unittest.TestCase):
    def test_name_on_path_is_kept(self):
        self.assertEqual(resolve_binary('sumo', which=lambda name: '/usr/bin/' + name, environ={}), 'sumo')

    def test_missing_path(self):
        with self.assertRaises(UsageError) as ctx:
            resolve_binary('/no/such/dir/sumo', environ={})
        self.assertIn('--binary', ctx.exception.hint)

    def test_missing_everywhere(self):
        with self.assertRaises(UsageError) as ctx:
            resolve_binary('sumo', which=lambda name: None, environ={})
        self.assertIn('not found on PATH', str(ctx.exception))
        self.assertIn('SUMO_HOME', ctx.exception.hint)
        self.assertNotIn('sumo-mp[sumo]', ctx.exception.hint)

    def test_sumo_home_fallback_and_gui_mapping(self):
        with tempfile.TemporaryDirectory() as home:
            (Path(home) / 'bin').mkdir()
            for name in ('sumo', 'sumo-gui'):
                (Path(home) / 'bin' / name).write_text('')
            env = {'SUMO_HOME': home}
            expected = str(Path(home) / 'bin' / 'sumo')
            self.assertEqual(resolve_binary('sumo', which=lambda name: None, environ=env), expected)
            self.assertEqual(resolve_binary('sumo', gui=True, which=lambda name: None, environ=env),
                             str(Path(home) / 'bin' / 'sumo-gui'))

    def test_sumo_home_exe_fallback(self):
        with tempfile.TemporaryDirectory() as home:
            bin_dir = Path(home) / 'bin'
            bin_dir.mkdir()
            for name in ('sumo.exe', 'sumo-gui.exe'):
                (bin_dir / name).write_text('')
            for binary, gui, name in [('sumo', False, 'sumo.exe'), ('sumo.exe', False, 'sumo.exe'), ('sumo.exe', True, 'sumo-gui.exe')]:
                self.assertEqual(resolve_binary(binary, gui=gui, which=lambda name: None, environ={'SUMO_HOME': home}), str(bin_dir / name))

    def test_sumo_home_without_binary(self):
        with tempfile.TemporaryDirectory() as home:
            with self.assertRaises(UsageError) as ctx:
                resolve_binary('sumo', which=lambda name: None, environ={'SUMO_HOME': home})
            self.assertIn('SUMO_HOME', str(ctx.exception))

    def test_libsumo_needs_no_binary(self):
        self.assertEqual(resolve_binary('/no/such/sumo', backend='libsumo', environ={}), '/no/such/sumo')


class EnvironmentTests(unittest.TestCase):
    def test_display(self):
        with self.assertRaises(UsageError):
            check_display(True, environ={}, platform='linux')
        check_display(True, environ={'DISPLAY': ':0'}, platform='linux')
        check_display(True, environ={}, platform='win32')
        check_display(False, environ={}, platform='linux')

    def test_missing_files(self):
        with self.assertRaises(UsageError) as ctx:
            preflight(sumocfg='no/such/scenario.sumocfg')
        self.assertIn('SUMO configuration not found', str(ctx.exception))
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(UsageError) as ctx:
                preflight(sumocfg=tmp)
        self.assertIn('is not a file', str(ctx.exception))

    def test_missing_module_hint(self):
        with mock.patch('importlib.util.find_spec', return_value=None):
            with self.assertRaises(UsageError) as ctx:
                require_module('scipy')
        self.assertIn('sumo-mp[vt]', ctx.exception.hint)


class ExplainTests(unittest.TestCase):
    def test_classification(self):
        self.assertEqual(explain(UsageError('x', 'y')), ('x', 'y', 2))
        self.assertEqual(explain(ValueError('bad option'))[2], 2)
        self.assertEqual(explain(FatalTraCIError('closed'))[2], 1)
        self.assertEqual(explain(ModuleNotFoundError("No module named 'traci'", name='traci'))[1][:11], 'pip install')
        self.assertIsNone(explain(TypeError('bug')))
        self.assertIsNone(explain(ModuleNotFoundError('x', name='unrelated')))

    def test_summary(self):
        lines = format_summary({'traffic_lights': 3, 'decisions': 7, 'phase_changes': 2,
                                'start_time': 0.0, 'end_time': 120.0}, 1.25)
        self.assertEqual(len(lines), 1)
        self.assertIn('3 traffic lights, 7 decisions, 2 phase changes', lines[0])
        lines = format_summary({'traffic_lights': 3, 'decisions': 0, 'phase_changes': 0,
                                'start_time': 0.0, 'end_time': 0.0}, 0.1)
        self.assertEqual(len(lines), 2)

    def test_tls_selection_error(self):
        self.assertIn('no traffic lights', tls_selection_error((), None))
        message = tls_selection_error(('A', 'B'), ['B', 'X'])
        self.assertIn('unknown X', message)
        self.assertIn('available (2): A, B', message)
        self.assertTrue(message.startswith('No valid traffic light IDs selected'))


class MainTests(unittest.TestCase):
    def setUp(self):
        FakeController.instances = []
        self.tmp = tempfile.TemporaryDirectory()
        self.cfg = Path(self.tmp.name) / 'scenario.sumocfg'
        self.cfg.write_text('<configuration/>')
        patches = [mock.patch.object(cli, 'MPController', FakeController),
                   mock.patch.object(cli, 'preflight', side_effect=lambda **kw: kw['binary'])]
        for p in patches:
            p.start()
            self.addCleanup(p.stop)

    def tearDown(self):
        self.tmp.cleanup()

    def test_missing_configuration(self):
        with mock.patch.object(cli, 'preflight', side_effect=UsageError('SUMO configuration not found: x')):
            code, out, err = run_cli(['x.sumocfg'])
        self.assertEqual(code, 2)
        self.assertIn('sumo-mp: error: SUMO configuration not found', err)
        self.assertNotIn('Traceback', err)

    def test_sumo_args_and_summary(self):
        code, out, err = run_cli([str(self.cfg), '--pressure', 'q', '--', '--tripinfo-output', 't.xml'])
        self.assertEqual(code, 0)
        run = FakeController.instances[-1].run_kwargs
        self.assertEqual(list(run['sumo_args']), ['--tripinfo-output', 't.xml'])
        self.assertIn('SUMO-MP: 2 traffic lights, 10 decisions, 4 phase changes', out)

    def test_quiet(self):
        code, out, err = run_cli([str(self.cfg), '--quiet'])
        self.assertEqual((code, out), (0, ''))

    def test_runtime_error_is_one_line(self):
        with mock.patch.object(FakeController, 'run', side_effect=ValueError('J0: start at an approved green phase')):
            code, out, err = run_cli([str(self.cfg)])
        self.assertEqual(code, 2)
        self.assertIn('error: J0: start at an approved green phase', err)
        with mock.patch.object(FakeController, 'run', side_effect=ValueError('boom')):
            with self.assertRaises(ValueError):
                run_cli([str(self.cfg), '--traceback'])

    def test_unexpected_errors_propagate(self):
        with mock.patch.object(FakeController, 'run', side_effect=TypeError('bug')):
            with self.assertRaises(TypeError):
                run_cli([str(self.cfg)])

    def test_interrupt(self):
        with mock.patch.object(FakeController, 'run', side_effect=KeyboardInterrupt):
            code, out, err = run_cli([str(self.cfg)])
        self.assertEqual(code, 130)

    def test_config_with_sumo_args(self):
        exp = Path(self.tmp.name) / 'exp.json'
        exp.write_text(json.dumps({'controller': {'sumocfg': 'scenario.sumocfg'},
                                   'run': {'sumo_args': ['--a', '1']}}))
        code, out, err = run_cli(['--config', str(exp), '--quiet', '--', '--b', '2'])
        self.assertEqual(code, 0, err)
        self.assertEqual(FakeController.instances[-1].run_kwargs['sumo_args'], ['--a', '1', '--b', '2'])
        code, out, err = run_cli(['--config', str(exp), '--pressure', 'q'])
        self.assertEqual(code, 2)
        self.assertIn('--config must be used alone', err)


if __name__ == '__main__':
    unittest.main()
