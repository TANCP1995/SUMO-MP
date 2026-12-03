"""Opt-in streamed diagnostics, independent of control logic."""
from pathlib import Path
from dataclasses import dataclass, fields, is_dataclass
from collections.abc import Mapping
from math import isfinite
import json
import gzip

GROUPS = ('manifest','topology','capacity','profile','decisions','states','turns','pressure','services','phase_scores','heads','load','storage','signals','vehicles','constraints','control_window')


def json_value(x):
    if is_dataclass(x):
        return {f.name:json_value(getattr(x,f.name)) for f in fields(x)}
    if isinstance(x, Mapping):
        if all(isinstance(k,str) for k in x):
            return {k:json_value(v) for k,v in x.items()}
        return [{'key':json_value(k),'value':json_value(v)} for k,v in x.items()]
    if isinstance(x,(set,frozenset)):
        return [json_value(v) for v in sorted(x,key=str)]
    if isinstance(x,(tuple,list)):
        return [json_value(v) for v in x]
    if isinstance(x,float) and not isfinite(x):
        return 'inf' if x>0 else '-inf' if x<0 else 'nan'
    if isinstance(x,Path):
        return str(x)
    if callable(x):
        return {'callable':getattr(x,'__module__','')+'.'+getattr(x,'__qualname__',type(x).__qualname__)}
    if x is None or isinstance(x,(str,int,float,bool)):
        return x
    # Compiled topology or third-party configuration objects are descriptors,
    # not pickled code. Preserve source when available.
    return {'object':type(x).__module__+'.'+type(x).__qualname__,
            **({'source':str(x.source)} if getattr(x,'source',None) else {})}


@dataclass(frozen=True)
class DiagnosticOptions:
    directory: str | Path
    groups: tuple[str,...] | str = ('decisions',)
    tls_ids: tuple[str,...] | None = None
    start: float | None = None
    end: float | None = None
    every: float = 0.
    compress: bool = True
    flush_every: int = 100

    def __post_init__(self):
        if self.groups == 'all':
            object.__setattr__(self,'groups',GROUPS)
        elif isinstance(self.groups,str):
            object.__setattr__(self,'groups',(self.groups,))
        else:
            object.__setattr__(self,'groups',tuple(self.groups))
        if set(self.groups)-set(GROUPS):
            raise ValueError('Unknown diagnostic group: '+str(set(self.groups)-set(GROUPS)))
        if not isfinite(self.every) or self.every<0 or self.flush_every<1:
            raise ValueError('Invalid diagnostic sampling/flush interval')
        if any(x is not None and not isfinite(x) for x in (self.start,self.end)):
            raise ValueError('Diagnostic time bounds must be finite')
        if self.start is not None and self.end is not None and self.start>self.end:
            raise ValueError('Invalid diagnostic time range')


class DiagnosticSink:
    def __init__(self, options=None):
        if options is not None and not isinstance(options,DiagnosticOptions):
            raise TypeError('diagnostic_options must be DiagnosticOptions or None')
        self.options=options
        self.groups=frozenset(options.groups) if options else frozenset()
        self.files={}; self.last={}; self.counts={}
        self.closed=False

    def preflight(self):
        if not self.groups: return
        root=Path(self.options.directory)
        suffix='.jsonl'+('.gz' if self.options.compress else '')
        for group in self.groups:
            path=root/('profile.json' if group=='profile' else group+suffix)
            if path.exists(): raise FileExistsError(f'Existing diagnostic output: {path}')

    def enabled(self, group):
        return group in self.groups and not self.closed

    def accepts(self,group,time=None,tls=None):
        if not self.enabled(group): return False
        o=self.options
        if tls is not None and o.tls_ids is not None and tls not in o.tls_ids: return False
        if time is not None and ((o.start is not None and time<o.start) or (o.end is not None and time>o.end)): return False
        # Signal events must not be sampled: an omitted transition is misleading.
        if time is not None and group not in ('signals','control_window') and o.every and time-self.last.get((group,tls),float('-inf'))<o.every-1e-8: return False
        return True

    def emit(self,group,values,*,time=None,tls=None):
        if not self.accepts(group,time,tls): return
        if time is not None: self.last[group,tls]=time
        if group not in self.files:
            root=Path(self.options.directory); root.mkdir(parents=True,exist_ok=True)
            path=root/(group+'.jsonl'+('.gz' if self.options.compress else ''))
            # Never silently overwrite existing experiment traces.
            self.files[group]=(gzip.open(path,'xt',encoding='utf-8') if self.options.compress else path.open('x',encoding='utf-8'))
        f=self.files[group]
        f.write(json.dumps(json_value({'time':time,'tls':tls,**values}),allow_nan=False,separators=(',',':'))+'\n')
        self.counts[group]=self.counts.get(group,0)+1
        if self.counts[group]%self.options.flush_every==0: f.flush()

    def close(self):
        self.closed=True
        for f in self.files.values(): f.close()
        self.files.clear()
