"""Deterministic simulator-contract tests. No real SUMO binary is used."""
from pathlib import Path
from types import SimpleNamespace as NS
import json, tempfile, unittest
from sumo_mp import MPController, DiagnosticOptions
from sumo_mp.config import load_experiment_config
from sumo_mp.control_window import validate_window


class NativeAPI:
    def __init__(self, *, origin=100., initial=1, step=1., second=False, logic_type=0):
        self.now=origin; self.origin=origin; self.step=step; self.calls=[]; self.positions={}
        self.ids=['T','U'] if second else ['T']
        self.phases=tuple(NS(state=s,duration=d,minDur=-1.) for s,d in [('Gr',10.),('yr',2.),('rr',1.),('rG',8.),('ry',2.),('rr',1.)])
        self.logic={t:NS(programID='original',type=logic_type,phases=self.phases) for t in self.ids}
        self.index={t:initial if t=='T' else 0 for t in self.ids}
        self.program={t:'original' for t in self.ids}
        self.state={t:self.phases[self.index[t]].state for t in self.ids}
        self.since={t:origin for t in self.ids}
        self.switch={t:origin+self.phases[self.index[t]].duration for t in self.ids}
        self.groups={t:(((t+'a_0',t+'b_0',''),),((t+'c_0',t+'d_0',''),)) for t in self.ids}
        lanes=[t+x+'_0' for t in self.ids for x in 'abcd']
        self.simulation=NS(getDeltaT=lambda:self.step,getTime=lambda:self.now,getStartingTeleportIDList=lambda:[])
        self.lane=NS(getIDList=lambda:lanes,getEdgeID=lambda x:x[:-2],getLength=lambda x:100.,getMaxSpeed=lambda x:10.,
                     getAllowed=lambda x:[],getDisallowed=lambda x:[],getLastStepVehicleIDs=lambda l:[v for v,x in self.positions.items() if x[0]==l])
        self.trafficlight=NS(getIDList=lambda:self.ids,getControlledLinks=lambda t:self.groups[t],getProgram=lambda t:self.program[t],
            getAllProgramLogics=lambda t:[self.logic[t]],getRedYellowGreenState=lambda t:self.state[t],
            getPhase=lambda t:self.index[t],getNextSwitch=lambda t:self.switch[t],getSpentDuration=lambda t:self.now-self.since[t],
            setRedYellowGreenState=self.set_state,setProgram=self.set_program,setPhase=self.set_phase,setPhaseDuration=self.set_duration)
        self.vehicle=NS(getIDList=lambda:list(self.positions),getTypeID=lambda v:'car',getVehicleClass=lambda v:'passenger',
                        getRoadID=lambda v:self.positions[v][0][:-2],getLaneID=lambda v:self.positions[v][0],
                        getLanePosition=lambda v:self.positions[v][1],getSpeed=lambda v:0.,getRoute=lambda v:self.positions[v][2],getRouteIndex=lambda v:self.positions[v][3])
    def set_state(self,t,s):
        self.calls.append((self.now,t,'state',s));self.program[t]='online';self.state[t]=s
    def set_program(self,t,p):
        self.calls.append((self.now,t,'program',p));self.program[t]=p
        # Mimic a native program switching to its stored phase, then explicit setPhase.
        self.state[t]=self.phases[self.index[t]].state
    def set_phase(self,t,i):
        self.calls.append((self.now,t,'phase',i));self.index[t]=i;self.state[t]=self.phases[i].state
        self.since[t]=self.now;self.switch[t]=self.now+self.phases[i].duration
    def set_duration(self,t,d):
        self.calls.append((self.now,t,'duration',d));self.switch[t]=self.now+d
    def advance(self):
        self.now+=self.step
        for t in self.ids:
            if self.program[t]=='original' and self.now+1e-8>=self.switch[t]:
                self.index[t]=(self.index[t]+1)%len(self.phases);self.state[t]=self.phases[self.index[t]].state
                self.since[t]=self.now;self.switch[t]=self.now+self.phases[self.index[t]].duration
    def tick(self,c,until):
        while self.now<=until+1e-8:
            c.update();self.advance()


def alternate(ctx):
    return tuple(i for i in ctx.candidates if i!=ctx.current) or ctx.candidates


def controller(**kw):
    return MPController(topology='edge',pressure='q',transit_stop_aware=False,phase_filters=(alternate,),**kw)


class ControlWindowTests(unittest.TestCase):
    def test_validation(self):
        for start,end in [(-1,None),(0,0),(2,1),(float('nan'),None),(0,float('inf'))]:
            with self.assertRaises(ValueError):validate_window(start,end)
        self.assertEqual(validate_window(900,4500),(900.,4500.))

    def test_legacy_default(self):
        a=NativeAPI(initial=0);c=controller();c.initialize(a)
        self.assertEqual(a.calls,[(100.,'T','state','Gr')]);c.update()
        self.assertEqual(c.records[0]['time'],100.)
        self.assertNotIn('control_window',c.diagnostics)

    def test_nonzero_origin_transition_and_soft_end(self):
        a=NativeAPI();c=controller();c.initialize(a,control_start=1,control_end=12)
        self.assertFalse(a.calls)
        a.tick(c,102.) # yellow then all-red; no writes
        self.assertFalse(a.calls)
        a.tick(c,110.) # native green begins at t=103; hold remaining until 111
        self.assertEqual(a.calls,[(103.,'T','state','rG')]);self.assertFalse(c.records)
        a.tick(c,111.) # first decision, yellow begins
        self.assertEqual(c.records[0]['time'],111.)
        self.assertEqual(a.state['T'],'ry')
        a.tick(c,114.) # requested end=112 during yellow; all-red continues
        self.assertEqual(a.state['T'],'rr')
        a.tick(c,125.) # target green reached; finish MP frame, do not decide again
        self.assertEqual(a.program['T'],'online');self.assertEqual(a.state['T'],'Gr')
        a.tick(c,126.) # due time, same green to native phase index 0
        self.assertEqual(a.program['T'],'original')
        # tick advances one native step after release; that step may start yellow.
        events=c.diagnostics['control_window']['tls']['T']['events']
        self.assertEqual([(e['event'],e['relative_time']) for e in events],[('takeover',3.),('release',26.)])
        self.assertEqual(events[-1]['state'],'Gr')
        self.assertEqual([r['time'] for r in c.records],[111.])
        self.assertEqual([x[2] for x in a.calls if x[0]==126.],['program','phase','duration'])
        self.assertEqual(a.calls[-1][-1],1.)
        self.assertEqual(c.signal_status('T').stage,'native')
        a.tick(c,145.);self.assertEqual(len(c.records),1)
        self.assertFalse(any(t>126 for t,_,_,_ in a.calls))

    def test_end_during_all_red(self):
        a=NativeAPI();c=controller();c.initialize(a,control_start=1,control_end=14)
        a.tick(c,114.)
        self.assertEqual(a.state['T'],'rr')  # target green is applied at update 115
        # At time 114 controller wrote all-red; mock state persists until update 115.
        self.assertIn((114.,'T','state','rr'),a.calls)
        a.tick(c,130.)
        es=c.diagnostics['control_window']['tls']['T']['events']
        self.assertEqual(es[-1]['time'],126.)
        self.assertEqual([r['time'] for r in c.records],[111.])

    def test_supported_native_types(self):
        for kind in (0,3,5):
            a=NativeAPI(logic_type=kind);c=controller();c.initialize(a,control_start=1,control_end=12)
            a.tick(c,130.)
            self.assertEqual(c.diagnostics['control_window']['tls']['T']['status'],'released')

    def test_preserve_remaining_native_green(self):
        a=NativeAPI(initial=0);c=controller();c.initialize(a,control_start=4,control_end=26)
        a.tick(c,109.)
        self.assertEqual(a.calls,[(104.,'T','state','Gr')]);self.assertFalse(c.records)
        a.tick(c,110.);self.assertEqual(c.records[0]['time'],110.)

    def test_window_too_short_no_takeover(self):
        a=NativeAPI(initial=0);c=controller();c.initialize(a,control_start=1,control_end=3)
        a.tick(c,110.)
        self.assertEqual(a.calls,[]);self.assertEqual(c.records,[])
        self.assertEqual(c.diagnostics['control_window']['tls']['T']['status'],'skipped')

    def test_no_end_and_substep_start(self):
        a=NativeAPI(initial=0,step=.5);c=controller();c.initialize(a,control_start=1.2)
        a.tick(c,130.)
        self.assertEqual(a.calls[0][:3],(101.5,'T','state'))
        self.assertTrue(c.records);self.assertEqual(a.program['T'],'online')
        self.assertEqual(c.diagnostics['control_window']['tls']['T']['status'],'active')

    def test_asynchronous_variable_release(self):
        a=NativeAPI(second=True);c=controller(timescale='variable',min_interval=5,max_interval=25)
        c.initialize(a,control_start=1,control_end=12)
        a.tick(c,145.)
        self.assertTrue(c.records);self.assertTrue(all(101<=r['time']<112 for r in c.records))
        events={t:c.diagnostics['control_window']['tls'][t]['events'] for t in a.ids}
        self.assertEqual({t:es[0]['time'] for t,es in events.items()},{'T':103.,'U':101.})
        self.assertTrue(all(es[-1]['event']=='release' and es[-1]['time']>=112 for es in events.values()))
        self.assertTrue(all(p=='original' for p in a.program.values()))

    def test_warmup_observation_keeps_arrivals_and_visit_age(self):
        a=NativeAPI(initial=0);c=controller();c.initialize(a,control_start=4,control_end=26)
        a.positions['v']=('Ta_0',20.,('Ta','Tb'),0)
        a.tick(c,105.)
        self.assertEqual(c.observer.previous['v'].entered,100.)
        self.assertTrue(c.observer.arrivals);self.assertFalse(c.records)
        a.tick(c,110.);self.assertTrue(c.records)
        self.assertEqual(c.observer.previous['v'].entered,100.)

    def test_native_program_change_before_and_during(self):
        a=NativeAPI(initial=0);c=controller();c.initialize(a,control_start=1,control_end=26)
        a.program['T']='other';a.tick(c,102.);self.assertFalse(a.calls)
        a.program['T']='original';a.tick(c,104.);self.assertEqual(a.program['T'],'online')
        a.program['T']='other';a.tick(c,110.)
        self.assertEqual(len(a.calls),1);self.assertFalse(c.records)
        self.assertEqual(c.diagnostics['control_window']['tls']['T']['status'],'interrupted')

    def test_nema_fails_before_writes(self):
        a=NativeAPI(logic_type=4);c=controller()
        with self.assertRaisesRegex(ValueError,'unsupported'):c.initialize(a,control_start=1,control_end=20)
        self.assertFalse(a.calls)

    def test_early_close_reports_incomplete_without_signal_writes(self):
        a=NativeAPI();c=controller();c.initialize(a,control_start=1,control_end=12)
        a.tick(c,112.)
        n=len(a.calls);c.close(completed=False)
        self.assertEqual(len(a.calls),n)
        entry=c.diagnostics['control_window']['tls']['T']
        self.assertEqual(entry['status'],'active')
        self.assertEqual(entry['events'][-1]['event'],'window_incomplete')
        self.assertEqual(entry['first_decision'],111.)

    def test_exact_end_decision_boundary(self):
        a=NativeAPI();c=controller();c.initialize(a,control_start=1,control_end=26)
        a.tick(c,140.)
        self.assertEqual([r['time'] for r in c.records],[111.])
        self.assertEqual(c.diagnostics['control_window']['tls']['T']['release_time'],126.)
        c.close();self.assertEqual(c.signal_status('T').stage,'native')

    def test_diagnostics_and_config(self):
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'experiment.json'
            path.write_text(json.dumps({'controller':{'sumocfg':'x.sumocfg'},'run':{'control_start':1,'control_end':12}}))
            _,r=load_experiment_config(path);self.assertEqual(r,{'control_start':1,'control_end':12})
            a=NativeAPI();c=controller(diagnostic_options=DiagnosticOptions(d,groups=('control_window','signals'),compress=False,every=1000))
            c.initialize(a,**r);a.tick(c,130.);c.close()
            rows=[json.loads(line) for line in (Path(d)/'control_window.jsonl').read_text().splitlines()]
            self.assertEqual([x['event'] for x in rows],['takeover','release'])
            signals=[json.loads(line) for line in (Path(d)/'signals.jsonl').read_text().splitlines()]
            self.assertTrue(all('state' in x for x in signals));self.assertEqual(signals[-1]['event'],'release')

if __name__=='__main__':unittest.main()
