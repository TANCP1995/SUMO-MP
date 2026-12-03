"""Lane-connection service feedback and shared receiving-space estimates.

All rates are veh/s, storage is vehicles. Feedback uses observed green steps,
never red time. Subset mode receives only the filtered VehicleReader snapshot.
No capacity estimate here is used in the VT load LP.
"""
from collections import defaultdict, Counter, deque
from math import isfinite, inf
from .permissions import effective_service
from .network import canonical_class
from .head_service import next_target
from .timing import StorageDecision, _ceil_grid, _floor_grid


def resolve_service_model(pressure, model):
    if model not in ('auto', 'nominal', 'head-adjusted', 'effective'):
        raise ValueError('service_model must be auto, nominal, head-adjusted or effective')
    return ('effective' if pressure in ('pw', 'cv-mp') else 'nominal') if model == 'auto' else model


class LaneReceivingSpace:
    """Direct target lanes, using the last stopped observed vehicle only.

    No stopped sample is not proof of an empty lane: use an optimistic default
    (full usable length). No penetration scaling or inferred onward-lane access.
    """
    def __init__(self, lengths, density, factor, stop_speed):
        self.lengths = dict(lengths)
        self.density, self.factor, self.stop_speed = density, factor, stop_speed
        self.spaces, self.tails, self.sample_lanes = {}, {}, set()
        self.snapshot(())

    def snapshot(self, vehicles, types=None):
        tails, sampled = {}, set()
        for v in vehicles:
            if types is not None and v.type_id not in types:
                continue
            lane = v.lane_id
            if lane not in self.lengths or v.lane_position is None:
                continue
            if not (isfinite(v.lane_position) and v.lane_position >= 0 and isfinite(v.speed) and v.speed >= 0):
                continue
            sampled.add(lane)
            if v.speed <= self.stop_speed:
                tail = max(0., min(self.lengths[lane], v.lane_position) - 1/self.density)
                tails[lane] = min(tails.get(lane, inf), tail)
        self.tails, self.sample_lanes = tails, sampled
        self.spaces = {l: max(0., self.density*(self.factor*L - (L-tails.get(l,L))))
                       for l,L in self.lengths.items()}


class DischargeFeedback:
    """Causal, per-connection feedback at local decision times.

    Full observation: one green window, with waiting demand at both ends.
    Subset: two consecutive valid green windows, >=2 stopped sampled vehicles
    at both ends; known penetration permits continuous correction, unknown
    penetration permits only the legacy zero-passage correction. A new valid
    estimate starts at age zero and is fully forgotten two decisions later.
    """
    def __init__(self, *, subset=False, penetration=None, recovery=2, min_green=3., min_waiting=2, vehicle_classes=None):
        self.subset, self.penetration = subset, penetration
        self.recovery, self.min_green, self.min_waiting = recovery, min_green, min_waiting
        self.vehicle_classes=vehicle_classes
        self.nominal=defaultdict(dict)
        self.uncertain=defaultdict(set)
        self.target_edges={}
        self.source_edges={}
        self._active_cache={}
        self.indices = defaultdict(lambda: defaultdict(set))
        self.via = defaultdict(set)
        self.incoming = defaultdict(set)
        self.pair_movement = {}
        self.previous = {}
        self.time = None
        self.green = defaultdict(Counter)
        self.passed = defaultdict(Counter)
        self.start_wait = {}
        self.history = defaultdict(lambda: deque(maxlen=2))
        self.feedback = {}
        self.audit = {}
        self.owner = {}

    def compile(self, tls, raw_groups, compiled):
        # Only legal, positively calibrated lane connections are included.
        valid = {(lane,c.target): c.movement for entries,_,_ in compiled
                 for lane,cs in entries.items() for c in cs}
        for entries,_,_ in compiled:
            for lane,cs in entries.items():
                for c in cs:
                    key=(lane,c.target)
                    self.nominal[tls][key]=max(self.nominal[tls].get(key,0.),c.rate)
                    self.target_edges[key]=c.successor
                    self.source_edges[lane]=lane.rsplit('_',1)[0]
        for i,group in enumerate(raw_groups):
            for a,b,*extra in group:
                key=(a,b)
                if key not in valid: continue
                if key in self.owner and self.owner[key] != tls:
                    raise ValueError('Connection controlled by multiple selected TLS')
                self.owner[key]=tls
                self.indices[tls][key].add(i)
                self.incoming[a].add(key)
                self.pair_movement[key]=valid[key]
                if extra and extra[0]: self.via[extra[0]].add(key)

    def step(self, now, reader, signals, teleporting=()):
        """Called after observing current step, BEFORE changing signal states."""
        teleporting=set(teleporting)
        dt=0. if self.time is None else now-self.time
        if dt < -1e-8: raise ValueError('Feedback time cannot move backwards')
        if self.time is not None and dt <= 1e-9: return
        self.time=now
        active={}
        for tls,ks in self.indices.items():
            state=signals[tls].deployed_state
            if (tls,state) not in self._active_cache:
                self._active_cache[tls,state]={key for key,inds in ks.items() if any(
                    i<len(state) and state[i] in 'Ggs' for i in inds)}
            active[tls]=self._active_cache[tls,state]
        for vid in teleporting:
            old=self.previous.get(vid)
            for key in self.incoming.get(old,()):
                tls=self.owner[key]
                if key in active[tls]: self.uncertain[tls].add(key)
        if dt:
            for tls,ks in active.items():
                for key in ks: self.green[tls][key]+=dt
        current={}
        for vid in reader.getIDList():
            if vid in teleporting: continue
            # VehicleReader has already classified/filtered non-CVs in subset mode.
            if self.vehicle_classes is not None and canonical_class(reader.getVehicleClass(vid)) not in self.vehicle_classes:
                continue
            lane=reader.getLaneID(vid)
            old=self.previous.get(vid)
            if old in self.incoming and old!=lane and dt:
                candidates=self.incoming[old]
                # Count the crossing at the first internal via lane; if there is
                # no visible internal step, count an exact direct lane transition.
                match=(candidates & self.via.get(lane,set())) or ({(old,lane)} & candidates)
                if len(match)==1:
                    key=next(iter(match)); tls=self.owner[key]
                    if key in active[tls]: self.passed[tls][key]+=1
                else:
                    # No fabricated target assignment. Invalidate ambiguous
                    # green samples rather than interpreting missed counts as zero.
                    edge=reader.getRoadID(vid)
                    if match or edge.startswith(':') or edge!=self.source_edges[old]:
                        possible=match or {k for k in candidates if edge==self.target_edges[k]} or candidates
                        for key in possible:
                            tls=self.owner[key]
                            if key in active[tls]: self.uncertain[tls].add(key)
            if lane in self.incoming: current[vid]=lane
        self.previous=current

    def waiting(self, vehicles, stop_speed, reader=None):
        wait=Counter()
        for v in vehicles:
            if v.speed>stop_speed or v.lane_id not in self.incoming: continue
            keys=[key for key in self.incoming[v.lane_id] if self.pair_movement[key]==v.movement]
            # Never guess which of multiple physical target lanes a probe wants.
            if len(keys)>1 and reader is not None and v.vehicle_id is not None:
                target=next_target(reader,v.vehicle_id,{key[1] for key in keys})
                keys=[key for key in keys if key[1]==target]
            if len(keys)==1: wait[keys[0]]+=1
        return wait

    def finish(self, tls, waiting, nominal=None):
        """Update feedback using the completed local interval, then reset counts."""
        green=self.green.pop(tls, Counter()); passed=self.passed.pop(tls,Counter())
        uncertain=self.uncertain.pop(tls,set())
        nominal=self.nominal[tls] if nominal is None else nominal
        start=self.start_wait.get(tls, {})
        audit={}
        for key in self.indices[tls]:
            g,n=green[key],passed[key]; c=nominal.get(key,0.)
            threshold=self.min_waiting if self.subset else 1
            valid=key not in uncertain and g>=self.min_green-1e-8 and start.get(key,0)>=threshold and waiting.get(key,0)>=threshold
            old=self.feedback.get(key)
            if old is not None:
                rate,age=old
                self.feedback[key]=(rate,min(self.recovery,age+1))
            p=self.penetration.get(self.pair_movement[key]) if isinstance(self.penetration,dict) else self.penetration
            new=None
            if self.subset:
                hist=self.history[key]
                if valid: hist.append((n,g))
                else: hist.clear()
                if len(hist)==2:
                    total_n=sum(x[0] for x in hist); total_g=sum(x[1] for x in hist)
                    if p is not None and p>0:
                        # At low penetration a zero sample is weak evidence:
                        # use two eligible windows and >=2 queued probes in both.
                        new=min(c,total_n/(p*total_g))
                    elif total_n==0: new=0.
                    if new is not None: hist.clear()
            elif valid:
                new=min(c,n/g)
            if new is not None: self.feedback[key]=(new,0)
            rate,age=self.feedback.get(key,(c,self.recovery))
            # Remove exhausted feedback so memory stays bounded by topology.
            if age>=self.recovery: self.feedback.pop(key,None)
            audit[key]={'green_s':g,'passed_sample':n,'waiting_start':start.get(key,0),
                        'waiting_end':waiting.get(key,0),'valid':valid,'ambiguous_crossing':key in uncertain,'new_rate':new,
                        'feedback_rate':rate,'recovered_rate':self.rate(key,c),'age':age,'penetration':p}
        self.start_wait[tls]={key:waiting.get(key,0) for key in self.indices[tls]}
        self.audit[tls]=audit

    def rate(self,key,nominal):
        if key not in self.feedback: return nominal
        rate,age=self.feedback[key]
        return min(nominal, rate+min(1.,age/self.recovery)*max(0.,nominal-rate))


def lane_allocations(compiled, heads, class_u=None, restricted=(), *, conservative=False):
    """List (incoming lane, connection, rate), without double counting a lane.

    Unknown heads use calibrated movement shares. For multiple indistinguishable
    targets, split a movement's rate equally for scoring; VT conservatively
    checks each possible target at the entire movement rate. Known heads use a
    unique destination where possible, otherwise the same explicit approximation.
    """
    entries, nominal, resources=compiled
    result=[]
    for lane in sorted(entries):
        cs=entries[lane]; ln=nominal.get(lane,{})
        if not ln: continue
        adjusted=effective_service(resources.get(lane,()),class_u or {},ln) if restricted else ln
        if lane in heads:
            h=heads[lane]
            if h is None or h.successor is None: continue
            cs=[c for c in cs if c.successor==h.successor and (h.target_lane is None or c.target==h.target_lane) and (c.allowed is None or h.vehicle_class in c.allowed)]
            if not cs: continue
            # Only one lane budget. All surviving candidates are the same
            # logical movement in a well-formed physical topology.
            best=max(c.rate for c in cs)
            targets={}
            for c in cs:
                if c.target not in targets or c.rate>targets[c.target].rate: targets[c.target]=c
            for c in targets.values(): result.append((lane,c,min(best,c.rate) if conservative else min(best,c.rate)/len(targets)))
        else:
            for m,r in ln.items():
                r=adjusted.get(m,0.) if m in restricted else r
                targets={}
                for c in cs:
                    if c.movement==m and (c.target not in targets or c.rate>targets[c.target].rate): targets[c.target]=c
                for c in targets.values():
                    result.append((lane,c,r if conservative else r/len(targets)))
    return result


def corrected_rates(compiled, baseline, heads, feedback, receiving, green_time, *, class_u=None, restricted=(), use_feedback=True, use_receiving=True):
    """Rebuild each physical lane's score contribution; shared destination cap once."""
    allocations=lane_allocations(compiled,heads,class_u,restricted)
    rates=defaultdict(float,baseline)
    _,nominal,resources=compiled
    for lane,ln in nominal.items():
        adjusted=effective_service(resources.get(lane,()),class_u or {},ln) if restricted else ln
        for m,r in ln.items(): rates[m]-=adjusted.get(m,0.) if m in restricted else r
    rows=[]; total=Counter()
    for lane,c,nom in allocations:
        g=max(0.,green_time(c.movement)); key=(lane,c.target)
        fb=feedback.rate(key,nom) if use_feedback and feedback else nom
        value=min(nom,fb) if g>0 else 0.
        total[c.target]+=value*g
        rows.append((key,c.movement,nom,fb,g,value))
    trace=[]
    for key,m,nom,fb,g,value in rows:
        space=receiving.spaces.get(key[1],inf) if use_receiving and receiving else inf
        scale=min(1.,space/total[key[1]]) if total[key[1]]>0 else 1.
        final=value*scale
        rates[m]+=final
        trace.append(dict(connection=key,movement=m,head_rate=nom,feedback_rate=fb,green_s=g,
                          receiving_space=space,receiving_scale=scale,effective_rate=final))
    return {m:r for m,r in rates.items() if r>1e-12},trace


def connection_storage_interval(compiled, spaces, planned, losses, *, minimum, grid, exclude=(), stock=None):
    """VT storage uses NOMINAL lane rates, not already storage-capped scoring rates.

    The direct target is unique in most networks. For ambiguous destination
    alternatives check every possible destination conservatively, without
    borrowing space from unrelated parallel lanes. Shared target inflows add.
    """
    allocations=[(c.target,c.movement,r) for _,c,r in lane_allocations(compiled,{},conservative=True)
                 if c.movement not in exclude and r>0]
    def deficit(T):
        demand_by_m=Counter()
        for k,m,r in allocations: demand_by_m[k,m]+=r*max(0.,T-losses.get(m,0.))
        demand=Counter()
        for (k,m),v in demand_by_m.items():
            # Same full-observation stock convention as legacy VT. Bound each
            # target separately so unknown assignment cannot borrow another lane's space.
            demand[k]+=min(v,stock.get(m,0)) if stock is not None else v
        return max((max(0.,v-spaces.get(k,inf)) for k,v in demand.items()),default=0.)
    shortest=_ceil_grid(minimum,grid)
    if shortest>planned+1e-8: raise ValueError('Storage execution floor exceeds planned interval')
    if deficit(planned)<=1e-8: return StorageDecision(planned,inf,False,False,0.)
    lo,hi=0,int(round(planned/grid))
    while hi-lo>1:
        mid=(lo+hi)//2
        if deficit(mid*grid)<=1e-8: lo=mid
        else: hi=mid
    limit=lo*grid; executed=max(shortest,limit); excess=deficit(executed)
    return StorageDecision(executed,limit,True,excess>1e-8,excess)
