"""Portable JSON experiment files. Configuration never imports executable plugins."""
from pathlib import Path
import json
from .capacity import load_capacity_config
from .diagnostics import DiagnosticOptions


def load_experiment_config(path):
    """Return (controller_kwargs, run_kwargs); paths are relative to the JSON file.

    Use Python providers for executable extensions. This data-only loader does
    not import names or execute code from a configuration file.
    """
    path=Path(path).resolve()
    root=json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(root,dict) or set(root)-{'controller','run','capacity_config','diagnostics'}:
        raise ValueError('Experiment JSON accepts controller, run, capacity_config, diagnostics')
    kw=root.get('controller',{}); run=root.get('run',{})
    if not isinstance(kw,dict) or not isinstance(run,dict) or set(run)-{'end_time','sumo_args','gui','gui_delay','control_start','control_end'}:
        raise ValueError('Invalid controller/run configuration')
    kw=dict(kw); run=dict(run)
    def resolve(x): return str((path.parent / x).resolve())
    for key in ('sumocfg','net_file','log_path','topology_report','capacity_report','profile_path'):
        if kw.get(key) is not None: kw[key]=resolve(kw[key])
    if not kw.get('sumocfg'): raise ValueError('controller.sumocfg is required')
    if kw.get('binary') and ('/' in kw['binary'] or '\\' in kw['binary']): kw['binary']=resolve(kw['binary'])
    if root.get('capacity_config'):
        capacity=load_capacity_config(resolve(root['capacity_config']))
        overlap=set(kw)&set(capacity)
        if overlap: raise ValueError('Capacity calibration fields duplicated: '+str(sorted(overlap)))
        kw.update(capacity)
    # JSON list records for tuple-keyed input mappings.
    for name,value_key in (('turn_ratios','ratio'),('sample_penetration','fraction'),('cv_penetration','fraction')):
        if isinstance(kw.get(name),list):
            values={}
            for row in kw[name]:
                k=(row['from_link'],row['to_link'])
                if k in values: raise ValueError(f'{name}: duplicate movement {k}')
                values[k]=row[value_key]
            kw[name]=values
    if 'diagnostic_options' in kw:
        raise ValueError('Use the top-level diagnostics object in JSON')
    if root.get('diagnostics') is not None:
        options=dict(root['diagnostics']);options['directory']=resolve(options['directory'])
        kw['diagnostic_options']=DiagnosticOptions(**options)
    return kw,run
