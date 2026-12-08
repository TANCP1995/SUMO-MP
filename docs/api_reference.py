"""Generate docs/en/api.md from the code.

Run from the repository root after changing MPController, the command line or
the extension contracts:

    python docs/api_reference.py

Parameter names and defaults come from MPController.__init__, CLI options and
their help text from sumo_mp.cli.build_parser(), and extension fields from the
dataclasses in sumo_mp.extensions. Parameters without a CLI option need an
entry in PYTHON_ONLY; tests/test_api_reference.py fails when the generated file
is out of date or a parameter is undocumented.
"""
import argparse
import ast
import dataclasses
import inspect
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / 'docs' / 'en' / 'api.md'
sys.path.insert(0, str(ROOT))

import sumo_mp  # noqa: E402
from sumo_mp import cli, extensions  # noqa: E402
from sumo_mp.weights import DEFAULT_VEHICLE_CLASSES  # noqa: E402

CAPACITY = 'Calibration inputs'
PROVIDERS = 'Extension providers'
OTHER = 'Other Python inputs'

# Descriptions for parameters without a direct CLI option: (section, CLI or JSON route, description).
PYTHON_ONLY = {
    'saturation_flow': (CAPACITY, '`--saturation-flow`, `--capacity-config`',
                        'Nominal saturation flow per lane (veh/h).'),
    'capacity_factors': (CAPACITY, '`--capacity-config`',
                         'Service factors by signal state (`G`, `g`, `g_unopposed`, `s`, `s_unopposed`); '
                         'defaults are `sumo_mp.DEFAULT_FACTORS`.'),
    'lane_saturation_flows': (CAPACITY, '`--capacity-config`', 'Saturation flow per physical lane ID (veh/h).'),
    'lane_shares': (CAPACITY, '`--capacity-config`',
                    "Share of a lane's service budget per movement: `{lane: {(from_link, to_link): share}}`."),
    'factor_overrides': (CAPACITY, '`--capacity-config`',
                         'Service factors in [0, 1] keyed by `(tls, lane, (from_link, to_link), phase_state)`.'),
    'service_rates': (CAPACITY, '`--capacity-config` (`service_veh_h`)',
                      'Explicit phase service rates `{tls: {phase_state: {(from_link, to_link): veh/s}}}`; '
                      'see the [service model](service-model.md).'),
    'turn_ratios': (OTHER, 'JSON `turn_ratios` records',
                    'Fixed turning ratios `{(from_link, to_link): ratio}` instead of observed turning; '
                    'legacy link/historical turning only.'),
    'free_flow_times': (OTHER, '',
                        'Free-flow travel times (s) for CV-MP keyed by movement `(from_link, to_link)` or by '
                        'upstream link; by default derived from link length and speed limit.'),
    'storage_capacities': (OTHER, '',
                           'Receiving storage (vehicles) per logical link, overriding jam density times lane length.'),
    'vehicle_weight': (PROVIDERS, '',
                       'Per-vehicle multiplier `f(VehicleState) -> float`; overrides `vehicle_weighting`.'),
    'upstream_weight': (PROVIDERS, '',
                        'Per-vehicle upstream weight `f(VehicleState) -> float` replacing the weight of the selected '
                        'pressure; not together with `upstream_estimator`.'),
    'downstream_weight': (PROVIDERS, '',
                          'Per-vehicle downstream weight `f(VehicleState) -> float`; not together with '
                          '`downstream_estimator`.'),
    'upstream_estimator': (PROVIDERS, '',
                           '`f(ObservationContext) -> MovementEstimate` replacing the upstream movement states.'),
    'downstream_estimator': (PROVIDERS, '',
                             '`f(ObservationContext) -> MovementEstimate` replacing the downstream states.'),
    'turning_estimator': (PROVIDERS, '',
                          '`f(ObservationContext) -> {movement: probability}` replacing observed turning.'),
    'pressure_model': (PROVIDERS, '',
                       '`f(PressureContext) -> {movement: weight}` replacing `max(0, upstream - downstream)`; '
                       'signed values are allowed.'),
    'service_estimator': (PROVIDERS, '',
                          '`f(ServiceContext) -> {movement: rate}` replacing the scoring rates of a candidate phase; '
                          'physical capacities, clearance and VT load are unchanged.'),
    'service_modifiers': (PROVIDERS, '',
                          'Sequence of `f(ServiceContext) -> {movement: rate}` applied in order after '
                          '`service_estimator`.'),
    'arrival_estimator': (PROVIDERS, '',
                          '`f(ArrivalContext) -> arrival rates` for the VT-MP load; required for subset-only VT '
                          'without subset load estimation.'),
    'phase_filters': (PROVIDERS, '',
                      'Sequence of `f(PhaseContext) -> allowed phase indices`; filters can only remove '
                      'candidates and cannot bypass green or clearance rules.'),
}

# CLI destinations for keyword values that are local variables in sumo_mp.cli.
LOCAL_OPTIONS = {
    'pressure': ['pressure'],
    'length_weighted': ['length_weighted'],
    'binary': ['binary'],
    'diagnostic_options': ['diagnostics_dir', 'diagnostic', 'diagnostic_tls', 'diagnostic_start',
                           'diagnostic_end', 'diagnostic_every', 'diagnostic_uncompressed'],
}
# Python meaning differs from the CLI help text.
DESCRIPTIONS = {
    'cv_penetration': 'Legacy alias of `sample_penetration`.',
    'storage_cv_penetration': 'Legacy alias of `storage_sample_penetration`.',
    'retain_records': 'Keep decision records in memory (`records`, returned by `run()`); the CLI keeps them only '
                      'with `--log`.',
    'diagnostic_options': 'A `DiagnosticOptions` object selecting streamed diagnostic groups, TLS and time range; '
                          'the CLI builds it from these options.',
}
METHODS = ('run', 'initialize', 'update', 'close', 'summary', 'signal_status')
FUNCTIONS = ('load_experiment_config', 'load_capacity_config', 'net_from_config')
CLASSES = ('LogicalNetworkBuilder', 'DiagnosticOptions', 'GreenLimits', 'PassengerWeights')
CONTEXTS = ('ObservationContext', 'MovementEstimate', 'PressureContext', 'ServiceContext',
            'ArrivalContext', 'PhaseContext', 'SignalStatus')


def _cli_keywords():
    """Map MPController keyword -> (CLI destinations, inverted) from the call in sumo_mp.cli."""
    tree = ast.parse(Path(cli.__file__).read_text(encoding='utf-8'))
    calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and getattr(n.func, 'id', None) == 'MPController'
             and len(n.keywords) > 10]
    if len(calls) != 1:
        raise RuntimeError('Expected one MPController call with keyword arguments in sumo_mp/cli.py')
    out = {}
    for kw in calls[0].keywords:
        if kw.arg is None:
            continue
        dests = [n.attr for n in ast.walk(kw.value) if isinstance(n, ast.Attribute)
                 and isinstance(n.value, ast.Name) and n.value.id == 'args']
        if isinstance(kw.value, ast.Name):
            dests = LOCAL_OPTIONS.get(kw.value.id, [])
        inverted = isinstance(kw.value, ast.UnaryOp) or (isinstance(kw.value, ast.IfExp)
                                                          and isinstance(kw.value.body, ast.Constant))
        out[kw.arg] = (dests, inverted)
    return out


def _default(value):
    if value is inspect.Parameter.empty:
        return 'required'
    if value == DEFAULT_VEHICLE_CLASSES and isinstance(value, tuple):
        return '`DEFAULT_VEHICLE_CLASSES`'
    return f'`{value!r}`'


def _cell(text):
    return ' '.join(str(text).split()).replace('|', '\\|')


def _doc(obj):
    return inspect.getdoc(obj) or ''


def _portable(text):
    """Remove module paths that differ between Python versions (pathlib._local in 3.13)."""
    return text.replace('pathlib._local.', 'pathlib.')


def _type(annotation):
    text = annotation if isinstance(annotation, str) else inspect.formatannotation(annotation)
    for prefix in ('sumo_mp.core.', 'sumo_mp.extensions.', 'collections.abc.', 'typing.'):
        text = text.replace(prefix, '')
    return _portable(text)


def _signature(target):
    text = str(inspect.signature(target)).replace('(self, ', '(').replace('(self)', '()').replace(' -> None', '')
    return _portable(text)


def render():
    parser = cli.build_parser()
    actions = {a.dest: a for a in parser._actions}
    group_of = {a.dest: g.title for g in parser._action_groups for a in g._group_actions}
    keywords = _cli_keywords()
    params = [p for name, p in inspect.signature(sumo_mp.MPController.__init__).parameters.items()
              if name not in ('self', 'sumocfg')]
    sections, missing = {}, []
    for p in params:
        if p.name in keywords and keywords[p.name][0]:
            dests, inverted = keywords[p.name]
            action = actions[dests[0]]
            option = ', '.join(f'`{a.option_strings[0]}`' for a in (actions[d] for d in dests) if a.option_strings)
            if inverted:
                option += ' (sets `False`)'
            text = DESCRIPTIONS.get(p.name) or (action.help if action.help not in (None, argparse.SUPPRESS) else '')
            if not text:
                missing.append(p.name)
            sections.setdefault(group_of[dests[0]], []).append((p.name, _default(p.default), option, text))
        elif p.name in PYTHON_ONLY:
            section, route, text = PYTHON_ONLY[p.name]
            sections.setdefault(section, []).append((p.name, _default(p.default), route or 'Python only', text))
        else:
            missing.append(p.name)
    if missing:
        raise RuntimeError('Undocumented MPController parameters (add a CLI option or a PYTHON_ONLY entry): '
                           + ', '.join(missing))

    out = ['# Python API reference', '',
           '<!-- Generated by docs/api_reference.py; edit that script and run `python docs/api_reference.py`. -->',
           '',
           'SUMO-MP is used from Python through `MPController`. `run()` starts and manages SUMO; '
           '`initialize()`, `update()` and `close()` integrate the controller into a TraCI or libsumo '
           'connection that your own code owns. See the [user guide](README.md) for the methods and '
           '[examples](../../examples/README.md) for complete scripts.', '',
           '```python', 'from sumo_mp import MPController', '',
           "controller = MPController('scenario.sumocfg', pressure='cv-mp', timescale='variable')",
           "controller.run(sumo_args=['--tripinfo-output', 'trips.xml'])",
           'print(controller.summary())', '```', '',
           '```python', 'import traci', 'from sumo_mp import MPController', '',
           "controller = MPController('scenario.sumocfg', pressure='cv-mp', reader_mode='subscription')",
           "traci.start(['sumo', '-c', 'scenario.sumocfg'])",
           'controller.initialize(traci)',
           'while traci.simulation.getMinExpectedNumber() > 0:',
           '    controller.update()          # before every simulationStep()',
           '    traci.simulationStep()',
           'controller.close()', 'traci.close()', '```', '',
           'Invalid options raise `ValueError` (or `TypeError` for non-callable providers) when the '
           'controller is created or initialized. The `sumo-mp` command reports these errors in one line; '
           'see [Run summary and errors](README.md#run-summary-and-errors).', '',
           '## MPController methods', '']
    for name in METHODS:
        method = getattr(sumo_mp.MPController, name)
        out += [f'### `{name}{inspect.signature(method)}`'.replace('(self, ', '(').replace('(self)', '()'), '',
                _doc(method), '']
    out += ['### Attributes', '',
            '| Attribute | Meaning |', '|---|---|',
            '| `records` | Decision records (list of dicts) when `retain_records` is true or `log_path` is set |',
            '| `decision_count` | Number of control decisions so far |',
            '| `phase_change_count` | Number of decisions that changed the green phase |', '',
            '## Constructor parameters', '',
            '`MPController(sumocfg=None, **options)`. `sumocfg` is the SUMO configuration; it is required for '
            '`run()` and used to find the network otherwise. All other parameters are keyword arguments. '
            'The same names are used in the `controller` object of a `sumo-mp --config` JSON file.', '']
    order = [g.title for g in parser._action_groups if g.title in sections] + [CAPACITY, OTHER, PROVIDERS]
    intro = {
        CAPACITY: 'Nominal service capacity calibration; `--capacity-config` reads them from JSON records.',
        OTHER: 'Fixed inputs that replace observed or derived values.',
        PROVIDERS: 'Python callables for research extensions, called at decision epochs with read-only '
                   'contexts (see below). They are trusted code, not sandboxed.',
    }
    for title in order:
        if title not in sections:
            continue
        out += [f'### {title}', '']
        if title in intro:
            out += [intro[title], '']
        out += ['| Parameter | Default | CLI | Description |', '|---|---|---|---|']
        out += [f'| `{n}` | {d} | {o} | {_cell(t)} |' for n, d, o, t in sections[title]]
        out.append('')
    out += ['## Extension contexts', '', _doc(extensions), '']
    for name in CONTEXTS:
        cls = getattr(extensions, name)
        out += [f'### `{name}`', '']
        doc = _doc(cls)
        if doc and not doc.startswith(name + '('):
            out += [doc, '']
        out += ['| Field | Type |', '|---|---|']
        out += [f'| `{f.name}` | `{_cell(_type(f.type))}` |' for f in dataclasses.fields(cls)]
        out.append('')
    out += ['## Other public functions and classes', '']
    for name in FUNCTIONS + CLASSES:
        obj = getattr(sumo_mp, name)
        target = obj.__init__ if inspect.isclass(obj) else obj
        doc = _doc(obj) if not _doc(obj).startswith(name + '(') else ''
        out += [f'### `{name}{_signature(target)}`', '']
        if doc:
            out += [doc, '']
    return '\n'.join(line.rstrip() for line in out).rstrip() + '\n'


if __name__ == '__main__':
    OUTPUT.write_text(render(), encoding='utf-8')
    print(f'wrote {OUTPUT.relative_to(ROOT)}')
