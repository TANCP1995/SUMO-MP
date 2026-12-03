import json, math, tempfile, unittest
from collections import Counter
from pathlib import Path
from types import SimpleNamespace as NS
from sumo_mp import MPController, Phase, DiagnosticOptions
from sumo_mp.head_service import Connection, Head, next_target
from sumo_mp.effective_service import (LaneReceivingSpace, DischargeFeedback, corrected_rates,
                                       connection_storage_interval, resolve_service_model)


def vehicle(lane, pos, speed=0., typ='CV', movement=('a','b')):
    return NS(lane_id=lane,lane_position=pos,speed=speed,type_id=typ,movement=movement)


def compiled():
    m1=('a','b'); m2=('c','b')
    c1=Connection(m1,'b',None,.5,'b_0',0); c2=Connection(m2,'b',None,.5,'b_0',1)
    return ({'a_0':[c1],'c_0':[c2]}, {'a_0':{m1:.5},'c_0':{m2:.5}}, {})


class TestService(unittest.TestCase):
    def test_default_and_override(self):
        for p,expected in [('q','nominal'),('q-halt','nominal'),('pw','effective'),('cv-mp','effective')]:
            c=MPController(pressure=p)
            self.assertEqual(c.service_model,expected)
            self.assertEqual(c.head_observation,'none' if expected=='nominal' else 'all')
        self.assertEqual(MPController(pressure='q',service_model='effective').head_observation,'all')
        self.assertEqual(MPController(pressure='cv-mp',service_model='nominal').head_observation,'none')
        self.assertEqual(MPController(pressure='cv-mp',service_model='head-adjusted').service_model,'head-adjusted')
        self.assertEqual(MPController(pressure='q',timescale='variable').storage_mode,'connection')
        self.assertEqual(MPController(pressure='q',timescale='variable',storage_mode='movement').storage_mode,'movement')

    def test_tail_and_no_sample(self):
        r=LaneReceivingSpace({'b_0':100,'b_1':100},.15,1.,.1)
        r.snapshot([vehicle('b_0',8),vehicle('b_0',30),vehicle('b_0',1,5),vehicle('b_1',2,typ='NV')],{'CV'})
        self.assertAlmostEqual(r.spaces['b_0'],.2)
        self.assertEqual(r.spaces['b_1'],15)
        self.assertNotIn('b_1',r.sample_lanes)

    def test_shared_receiver(self):
        r=LaneReceivingSpace({'b_0':100},.15,1.,.1); r.spaces['b_0']=3
        cp=compiled(); rs,trace=corrected_rates(cp,{('a','b'):.5,('c','b'):.5},{},None,r,lambda m:12)
        self.assertAlmostEqual(sum(rs.values())*12,3)
        self.assertAlmostEqual(rs['a','b'],.125)
        self.assertEqual(len(trace),2)
        r.spaces['b_0']=0
        rs,_=corrected_rates(cp,{('a','b'):.5,('c','b'):.5},{},None,r,lambda m:12)
        self.assertEqual(rs,{})

    def test_head(self):
        cp=compiled(); baseline={('a','b'):.5,('c','b'):.5}
        rs,_=corrected_rates(cp,baseline,{'a_0':Head('x','other','passenger'),'c_0':None},None,None,lambda m:15)
        self.assertEqual(rs,{})
        rs,_=corrected_rates(cp,baseline,{'a_0':Head('x','b','passenger')},None,None,lambda m:15)
        self.assertEqual(rs,baseline)

    def test_multi_target_no_duplicate_lane(self):
        m=('a','b'); cs=[Connection(m,'b',None,.5,'b_0',0),Connection(m,'b',None,.5,'b_1',1)]
        cp=({'a_0':cs},{'a_0':{m:.5}},{}); r=LaneReceivingSpace({'b_0':100,'b_1':100},.15,1.,.1)
        rs,_=corrected_rates(cp,{m:.5},{'a_0':Head('x','b','passenger')},None,r,lambda m:15)
        self.assertAlmostEqual(rs[m],.5)
        r.spaces['b_0']=0
        rs,_=corrected_rates(cp,{m:.5},{'a_0':Head('x','b','passenger')},None,r,lambda m:15)
        self.assertAlmostEqual(rs[m],.25)

    def test_exact_target_overrides_ambiguity(self):
        m=('a','b'); cs=[Connection(m,'b',None,.5,'b_0',0),Connection(m,'b',None,.5,'b_1',1)]
        cp=({'a_0':cs},{'a_0':{m:.5}},{}); r=LaneReceivingSpace({'b_0':100,'b_1':100},.15,1.,.1); r.spaces['b_0']=0
        rd=NS(getNextLinks=lambda v:[('b_0',':J_0_0',True,False,False,'r','s',10.)])
        self.assertEqual(next_target(rd,'x',{'b_0','b_1'}),'b_0')
        self.assertIsNone(next_target(rd,'x',{'b_1'}))
        rs,_=corrected_rates(cp,{m:.5},{'a_0':Head('x','b','passenger','b_0')},None,r,lambda m:15)
        self.assertEqual(rs,{})
        rs,_=corrected_rates(cp,{m:.5},{'a_0':Head('x','b','passenger','b_1')},None,r,lambda m:15)
        self.assertAlmostEqual(rs[m],.5)

    def test_vt_storage_shared_and_stock(self):
        cp=compiled(); r=connection_storage_interval(cp,{'b_0':4},35,{('a','b'):2.5,('c','b'):2.5},minimum=5,grid=5)
        self.assertEqual(r.interval,5); self.assertTrue(r.constrained); self.assertFalse(r.infeasible)
        r=connection_storage_interval(cp,{'b_0':0},35,{},minimum=5,grid=5)
        self.assertTrue(r.infeasible); self.assertEqual(r.interval,5)
        r=connection_storage_interval(cp,{'b_0':0},35,{},minimum=5,grid=5,stock={})
        self.assertFalse(r.infeasible); self.assertEqual(r.interval,35)

    def feedback(self,subset=False,p=None):
        f=DischargeFeedback(subset=subset,penetration=p)
        f.compile('J',[(('a_0','b_0',':J_0_0'),),(('c_0','b_0',':J_1_0'),)], [compiled()])
        return f

    def test_feedback_green_and_recovery(self):
        f=self.feedback(); k=('a_0','b_0'); wait={k:4}; f.finish('J',wait)
        f.green['J'][k]=12; f.passed['J'][k]=1; f.finish('J',wait)
        self.assertAlmostEqual(f.rate(k,.5),1/12)
        f.finish('J',wait); self.assertAlmostEqual(f.rate(k,.5),(1/12+.5)/2)
        f.finish('J',wait); self.assertEqual(f.rate(k,.5),.5)
        # No green or insufficient residual demand must not generate a low rate.
        f.green['J'][k]=12; f.finish('J',{}); self.assertEqual(f.rate(k,.5),.5)

    def test_partial_two_intervals(self):
        f=self.feedback(True,.3); k=('a_0','b_0'); wait={k:2}; f.finish('J',wait)
        for i in range(2):
            f.green['J'][k]=12; f.finish('J',wait)
            self.assertEqual(f.rate(k,.5),.5 if i==0 else 0.)
        f.finish('J',wait); self.assertEqual(f.rate(k,.5),.25)
        f.finish('J',wait); self.assertEqual(f.rate(k,.5),.5)
        f=self.feedback(True,None); f.finish('J',wait)
        for _ in range(2):
            f.green['J'][k]=12; f.passed['J'][k]=1; f.finish('J',wait)
        self.assertEqual(f.rate(k,.5),.5)

    def test_crossing_count_and_red(self):
        f=self.feedback(); k=('a_0','b_0'); state=NS(deployed_state='Gr'); sig={'J':state}
        class R:
            lanes={'x':'a_0','y':'c_0'}
            def getIDList(self): return tuple(self.lanes)
            def getLaneID(self,v): return self.lanes[v]
            def getRoadID(self,v): return self.lanes[v].rsplit('_',1)[0]
        reader=R(); f.step(0,reader,sig)
        reader.lanes={'x':':J_0_0','y':':J_1_0'}; f.step(1,reader,sig)
        self.assertEqual(f.passed['J'][k],1); self.assertEqual(f.passed['J']['c_0','b_0'],0)
        reader.lanes={'x':'b_0','y':'b_0'}; f.step(2,reader,sig)
        self.assertEqual(f.passed['J'][k],1); self.assertEqual(f.green['J'][k],2)
        state.deployed_state='rr'; f.step(3,reader,sig); self.assertEqual(f.green['J'][k],2)


class FakeAPI:
    """Minimal deterministic TraCI-shaped fixture; not a SUMO simulator."""
    def __init__(self, subset=False):
        self.now=0.; self.state='Gr'; self.positions={
            'a':('a_0',95,0.,'CV',('a','b')), 'c':('c_0',95,0.,'CV',('c','d')),
            'b':('b_0',1,0.,'CV',('b',)), 'nv':('b_0',2,0.,'NV',('b',))}
        self.subset=subset
        self.simulation=NS(getDeltaT=lambda:1.,getTime=lambda:self.now,getStartingTeleportIDList=lambda:[])
        self.lane=NS(getIDList=lambda: ['a_0','b_0','c_0','d_0'],getEdgeID=lambda x:x.rsplit('_',1)[0],
                     getLength=lambda x:100.,getMaxSpeed=lambda x:10.,getAllowed=lambda x:[],getDisallowed=lambda x:[],
                     getLastStepVehicleIDs=self.lane_vehicles)
        self.trafficlight=NS(getIDList=lambda:['J'],getControlledLinks=lambda x:((('a_0','b_0',':J_0_0'),),(('c_0','d_0',':J_1_0'),)),
                             getProgram=lambda x:'0',getAllProgramLogics=lambda x:[NS(programID='0',phases=[NS(state='Gr'),NS(state='rG')])],
                             getRedYellowGreenState=lambda x:self.state,setRedYellowGreenState=self.set_state)
        self.vehicle=NS(getIDList=lambda:list(self.positions),getTypeID=lambda v:self.positions[v][3],
                        getVehicleClass=lambda v:self.get(v,'class'),getLaneID=lambda v:self.get(v,0),
                        getRoadID=lambda v:self.get(v,0).rsplit('_',1)[0],getLanePosition=lambda v:self.get(v,1),
                        getSpeed=lambda v:self.get(v,2),getRoute=lambda v:self.get(v,4),getRouteIndex=lambda v:self.get(v,'index'))
    def set_state(self,tls,state): self.state=state
    def lane_vehicles(self,l):
        if self.subset: raise AssertionError('subset must not read all-lane IDs')
        return [v for v,x in self.positions.items() if x[0]==l]
    def get(self,v,k):
        if self.subset and self.positions[v][3]=='NV': raise AssertionError('non-CV trajectory accessed')
        if k=='class': return 'passenger'
        if k=='index': return 0
        return self.positions[v][k]


class TestController(unittest.TestCase):
    def run_fixture(self,pressure,model='auto',subset=False,vt=False):
        api=FakeAPI(subset)
        with tempfile.TemporaryDirectory() as d:
            kw=dict(pressure=pressure,service_model=model,topology='edge',decision_interval=15.,
                    yellow_time=3.,all_red_time=0.,timescale='variable' if vt else 'fixed',
                    min_interval=5.,max_interval=40.,interval_grid=5.,storage_factor=1.,
                    transit_stop_aware=False,diagnostic_options=DiagnosticOptions(d,groups=('services','storage','decisions'),compress=False))
            if subset: kw.update(observation='subset',vehicle_types=('CV',),sample_penetration=.5)
            mp=MPController(**kw); mp.initialize(api)
            for i in range(31):
                api.now=float(i); mp.update()
            mp.close(); rows=[json.loads(l) for l in (Path(d)/'services.jsonl').read_text().splitlines()]
            self.assertTrue(rows)
            return rows,mp.records

    def test_effective_full_controller(self):
        rows,recs=self.run_fixture('cv-mp')
        self.assertEqual(rows[0]['service_model'],'effective')
        self.assertEqual(rows[0]['scoring'][0],{})
        self.assertTrue(rows[0]['scoring'][1])
        self.assertEqual(recs[0]['phase'],1)
        # The static fake vehicle never crosses; after the first green the
        # feedback correctly suppresses even phase 1, so a cyclic escape is valid.
        self.assertTrue(recs[0]['lane_head_fallback'])

    def test_nominal_full_controller(self):
        rows,_=self.run_fixture('q')
        self.assertEqual(rows[0]['service_model'],'nominal')
        self.assertEqual(rows[0]['nominal'],rows[0]['scoring'])

    def test_subset_controller_no_hidden_reads(self):
        rows,_=self.run_fixture('cv-mp',subset=True)
        self.assertEqual(rows[0]['scoring'][0],{})

    def test_vt_controller(self):
        rows,recs=self.run_fixture('q',vt=True)
        self.assertEqual(rows[0]['service_model'],'nominal')
        self.assertEqual(recs[0]['storage_mode'],'connection')
        self.assertTrue(all(r['interval']>=5 for r in recs))

if __name__=='__main__': unittest.main()
