"""Property-based regressions for SUMO executable resolution and setup hints (51b06c1). No SUMO required."""
from pathlib import Path
import re
import tempfile
import unittest
from unittest.mock import patch

import sumo_mp
from sumo_mp import preflight
from sumo_mp.preflight import UsageError, resolve_binary
from sumo_mp.simulation import simulation_command

from _property_support import examples, given, requires_hypothesis, st

EXECUTABLES = ['sumo', 'sumo.exe', 'sumo-gui', 'sumo-gui.exe']
PYPROJECT = Path(sumo_mp.__file__).resolve().parents[1] / 'pyproject.toml'


def declared_extras():
    text = PYPROJECT.read_text(encoding='utf-8')
    section = re.search(r'^\[project\.optional-dependencies\]\n(.*?)(?=^\[|\Z)', text, re.M | re.S).group(1)
    return set(re.findall(r'^([A-Za-z0-9_.-]+)\s*=', section, re.M))


def named_extras(hint):
    return {extra.strip() for group in re.findall(r'sumo-mp\[([^\]]*)\]', hint or '') for extra in group.split(',')}


@requires_hypothesis
class ResolveBinaryProperties(unittest.TestCase):
    @examples(120)
    @given(st.sampled_from(EXECUTABLES), st.booleans(), st.sets(st.sampled_from(EXECUTABLES)))
    def test_sumo_home_fallback_runs_an_existing_executable(self, binary, gui, installed):
        """51b06c1: when SUMO is not on PATH, the executable finally started from a resolved
        $SUMO_HOME/bin binary exists; resolution fails only if the needed executable is missing."""
        with tempfile.TemporaryDirectory() as home:
            bin_dir = Path(home) / 'bin'
            bin_dir.mkdir()
            for name in installed:
                (bin_dir / name).write_text('')
            needed, _ = simulation_command(binary, gui=gui)
            available = any((bin_dir / name).is_file() for name in (needed, needed + '.exe'))
            try:
                resolved = resolve_binary(binary, gui=gui, which=lambda name: None, environ={'SUMO_HOME': home})
            except UsageError:
                self.assertFalse(available, f'{needed} is installed but was not found')
                return
            # The controller later passes the resolved binary through simulation_command again.
            started, _ = simulation_command(resolved, gui=gui)
            self.assertTrue(Path(started).is_file(), f'{binary!r} gui={gui} resolved to {resolved}, starts {started}')
            self.assertEqual(Path(started).parent, bin_dir)


@requires_hypothesis
@unittest.skipUnless(PYPROJECT.is_file(), 'pyproject.toml is not available (installed package)')
class SetupHintProperties(unittest.TestCase):
    @examples(60)
    @given(st.one_of(
        st.tuples(st.just('module'), st.sampled_from(sorted(preflight.EXTRAS) + ['numpy'])),
        st.tuples(st.just('binary'), st.tuples(st.sampled_from(EXECUTABLES), st.booleans(), st.booleans()))))
    def test_install_hints_name_only_declared_extras(self, failure):
        """51b06c1: every pip install hint of a setup error names only extras that pyproject.toml declares."""
        kind, detail = failure
        hints = []
        if kind == 'module':
            explained = preflight.explain(ModuleNotFoundError(f"No module named '{detail}'", name=detail))
            hints.append(explained and explained[1])
            with patch('importlib.util.find_spec', return_value=None):
                try:
                    preflight.require_module(detail)
                except UsageError as exc:
                    hints.append(exc.hint)
        else:
            binary, gui, with_home = detail
            with tempfile.TemporaryDirectory() as home:
                environ = {'SUMO_HOME': home} if with_home else {}
                with self.assertRaises(UsageError) as caught:
                    resolve_binary(binary, gui=gui, which=lambda name: None, environ=environ)
            hints.append(caught.exception.hint)
        declared = declared_extras()
        for hint in hints:
            self.assertLessEqual(named_extras(hint), declared, hint)


if __name__ == '__main__':
    unittest.main()
