"""docs/en/api.md is generated from the code and documents every MPController parameter."""
import importlib.util
import inspect
import unittest
from pathlib import Path

from sumo_mp import MPController

ROOT = Path(__file__).resolve().parents[1]


def load_generator():
    spec = importlib.util.spec_from_file_location('api_reference', ROOT / 'docs' / 'api_reference.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class ApiReferenceTests(unittest.TestCase):
    def test_generated_file_is_current(self):
        generator = load_generator()
        current = (ROOT / 'docs' / 'en' / 'api.md').read_text(encoding='utf-8')
        self.assertEqual(generator.render(), current,
                         'docs/en/api.md is out of date; run: python docs/api_reference.py')

    def test_every_parameter_is_documented(self):
        text = (ROOT / 'docs' / 'en' / 'api.md').read_text(encoding='utf-8')
        names = [n for n in inspect.signature(MPController.__init__).parameters if n not in ('self', 'sumocfg')]
        self.assertEqual([n for n in names if f'| `{n}` |' not in text], [])


if __name__ == '__main__':
    unittest.main()
