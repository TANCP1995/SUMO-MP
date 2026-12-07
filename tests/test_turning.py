"""Turning-mode regression tests. No real SUMO executable is required."""
from collections import Counter, defaultdict
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import gzip
import json
import unittest
from unittest.mock import patch

from sumo_mp import MPController, Phase, DiagnosticOptions
from sumo_mp.config import load_experiment_config
from sumo_mp.core import VehicleState, select_phase
from sumo_mp.observe import Observer
from sumo_mp.turning import (conditional_rows, instantaneous_links, instantaneous_pairs,
                             movement_receiving, discharge_rows)
from sumo_mp.timing import StorageDecision
from test_control_window import NativeAPI
from test_observation_regions import chain_network, ObserverFixture

A = ('a','b'); D = ('d','b'); L = ('b','c'); R = ('b','e'); EXIT = ('b',None)
PRIOR = {A:{L:.3,R:.5,EXIT:.2}, D:{L:.5,R:.5}}


def probe(vid, movement=A, target=L, lane='a_0', distance=2., speed=0., typ='CV', cls='passenger', ready=True):
    return VehicleState(movement,10.,speed,0.,typ,10.,100.,vid,cls,None,ready,lane,100.-distance,target)


def screen(vehicles, alloc, subset=True, **kwargs):
    by_lane = defaultdict(list)
    for v in vehicles:
        by_lane[v.lane_id].append(v)
    return discharge_rows(by_lane,PRIOR,alloc,{lane:100. for lane,m in alloc},.15,.1,subset,**kwargs)


def read_trace(folder, group):
    with gzip.open(Path(folder)/(group+'.jsonl.gz'),'rt',encoding='utf-8') as f:
        return [json.loads(line) for line in f]


def movement_dict(records):
    return {tuple(r['key']): r['value'] for r in records}


def rows_dict(records):
    return {tuple(r['key']):movement_dict(r['value']) for r in records}


def network_fixture():
    api=NativeAPI(origin=0,initial=0,second=True)
    api.groups={'T':((('a_0','b_0',''),('a_1','b_1','')), (('d_0','b_0',''),)),
                'U':((('b_0','c_0',''),), (('b_1','e_0',''),))}
    lanes=['a_0','a_1','d_0','b_0','b_1','c_0','e_0']
    api.lane.getIDList=lambda:lanes
    api.positions={}
    for i in range(6):
        api.positions['A'+str(i)]=('a_'+str(i%2),98.-6*(i//2),('a','b','c'),0)
    for i in range(3):
        api.positions['D'+str(i)]=('d_0',98.-6*i,('d','b','e'),0)
    for i in range(8):
        api.positions['B'+str(i)]=('b_0',98.-6*i,('b','c'),0)
    return api


class TurningRowsTests(unittest.TestCase):
    def test_api_combinations_and_json(self):
        for model,mode in [('link','historical'),('link','instantaneous'),('movement','historical'),
                           ('movement','instantaneous'),('movement','discharge')]:
            c=MPController(turning_model=model,turning_mode=mode)
            self.assertEqual((c.turning_model,c.turning_mode),(model,mode))
        self.assertEqual((MPController().turning_model,MPController().turning_mode),('link','historical'))
        for kw in [dict(turning_mode='discharge'),dict(turning_model='bad'),dict(turning_mode='bad'),
                   dict(turning_mode='instantaneous',turn_ratios={A:1.}),
                   dict(turning_model='movement',turning_estimator=lambda c:{}),
                   dict(turning_model='movement',turning_mode='discharge',right_turn_mode='approach_aggregate')]:
            with self.subTest(kw=kw),self.assertRaises(ValueError):
                MPController(**kw)
        with TemporaryDirectory() as tmp:
            p=Path(tmp)/'config.json';p.write_text(json.dumps({'controller':{'sumocfg':'x.sumocfg','turning_model':'movement','turning_mode':'instantaneous'}}))
            kw,_=load_experiment_config(p);c=MPController(**kw)
            self.assertEqual((c.turning_model,c.turning_mode),('movement','instantaneous'))

    def test_distinct_source_movements_and_sink(self):
        rows=conditional_rows({A,D},{L:.5,R:.5},Counter({(A,L):2,(A,EXIT):1,(D,R):5}))
        self.assertEqual(rows[A],{L:2/3,EXIT:1/3});self.assertEqual(rows[D],{R:1.})
        rec=movement_receiving(rows,{L:30.,R:2.},{A:10.,D:10.},{})
        self.assertEqual(rec,{A:20.,D:2.})
        # A known destination is not silently assigned to an observed turn.
        self.assertEqual(conditional_rows({A},{L:1.},Counter({(A,EXIT):1}))[A],{EXIT:1.})

    def test_fallback_chain(self):
        rows=conditional_rows({A,D},{L:.6,R:.4},Counter({(A,L):2,(D,None):1}))
        self.assertEqual(rows[A],{L:1.});self.assertEqual(rows[D],{L:.6,R:.4})
        self.assertEqual(conditional_rows({A},{},Counter())[A],{EXIT:1.})
        inst=conditional_rows({A,D},{L:.6,R:.4},Counter({(A,L):2}),Counter({(A,R):1}))
        self.assertEqual(inst[A],{R:1.});self.assertEqual(inst[D],{L:.6,R:.4})

    def test_link_instantaneous_counts_not_pressure_weights(self):
        vs=[probe('x',L,None),probe('y',L,None),probe('z',R,None)]
        self.assertEqual(instantaneous_links(vs,{L:.5,R:.5,('z','q'):1.}),{L:2/3,R:1/3,('z','q'):1.})
        self.assertEqual(instantaneous_pairs([probe('x'),probe('y',target=EXIT),probe('z',target=None)]),Counter({(A,L):1,(A,EXIT):1}))

    def test_pooled_physical_rows(self):
        rows={A:{L:1.},D:{R:1.}}
        self.assertEqual(movement_receiving(rows,{L:30.,R:10.},{A:3.,D:1.},{D:A}),{A:25.})

    def test_phase_specific_pressure_and_zero_pressure_fallback(self):
        phases=(Phase('Gr',{A:.5}),Phase('rG',{D:.5}))
        choice,scores=select_phase(phases,{A:20.,D:10.},0,phase_pressures=[{A:1.},{D:9.}],interval=15,loss=3.5)
        self.assertEqual(choice,1);self.assertAlmostEqual(scores[1],.5*9*(1-3.5/15))
        self.assertEqual(select_phase(phases,{A:20.,D:10.},0)[0],0)


class EventTests(unittest.TestCase):
    def test_event_short_visit_reroute_expiry_and_sink(self):
        # Edge mode: no decision states need be built to retain one entry event.
        api=network_fixture();api.positions={}
        o=Observer(300,None,turn_window=5);o.track_onward=True;o.initialize(api)
        api.positions['v']=('a_0',5.,('a','b','c'),0);o.observe(api,1,build_states=False)
        api.positions['v']=('a_0',15.,('a','b','e'),0);o.observe(api,2,build_states=False)
        self.assertEqual(o._onward_events.counts,Counter({(A,R):1}))
        api.positions['v']=('b_1',5.,('a','b','e'),1);o.observe(api,3,build_states=False)
        self.assertEqual(o._onward_events.counts,Counter({(A,R):1,(R,('e',None)):1}))
        api.positions['v']=('b_1',15.,('a','b','e'),1);o.observe(api,6)
        self.assertNotIn((A,R),o._onward_events.counts)
        self.assertEqual(o._onward_events.counts,Counter({(R,('e',None)):1}))
        api.positions.clear();o.observe(api,8,build_states=False)
        self.assertFalse(o._onward_events.counts)

    def test_logical_link_internal_continuity(self):
        n=chain_network();f=ObserverFixture(n);o=Observer(300,None,network=n);o.track_onward=True;o.initialize(f.api)
        f.set('a_0',90,0);o.observe(f.api,0,build_states=False)
        f.set(':B_0_0',0,0);states=o.observe(f.api,1)
        self.assertEqual(states[0].onward_movement,('c','d'))
        f.set('b_0',10,1);states=o.observe(f.api,2)
        self.assertEqual(o._onward_events.counts,Counter({(('a','c'),('c','d')):1}))
        self.assertEqual(states[0].onward_movement,('c','d'))

    def test_no_default_joint_history(self):
        a=network_fixture();o=Observer(300,None);o.initialize(a);o.observe(a,0)
        self.assertFalse(o._onward_events.counts)


class DischargeTests(unittest.TestCase):
    def test_partial_position_and_history_fill(self):
        # rank 1,4,11. Only two within ten vehicle places, not first ten CVs.
        vs=[probe('x',distance=1.),probe('y',distance=20.,target=R),probe('z',distance=70.)]
        rows,trace=screen(vs,{('a_0',A):(10.,20.)})
        self.assertEqual(trace[A]['known'],2.);self.assertEqual(trace[A]['unknown'],8.)
        self.assertAlmostEqual(rows[A][L],.34);self.assertAlmostEqual(rows[A][R],.5);self.assertAlmostEqual(rows[A][EXIT],.16)
        self.assertEqual([x['vehicle'] for x in trace[A]['probes']],['x','y'])

    def test_two_lanes_not_twice_the_distance(self):
        vs=[probe('x',lane='a_0',distance=1.),probe('y',lane='a_1',distance=20.),
            probe('far0',lane='a_0',distance=70.),probe('far1',lane='a_1',distance=70.)]
        rows,trace=screen(vs,{('a_0',A):(10.,20.),('a_1',A):(10.,20.)})
        self.assertEqual(trace[A]['potential'],20.);self.assertEqual(trace[A]['known'],2.)
        self.assertEqual({x['vehicle'] for x in trace[A]['probes']},{'x','y'})

    def test_full_observation_no_fabricated_residual(self):
        rows,trace=screen([probe('v',target=R)],{('a_0',A):(10.,20.)},False)
        self.assertEqual(rows[A],{R:1.});self.assertEqual(trace[A]['estimated_total'],1.)
        self.assertEqual(trace[A]['unknown'],0.)
        rows,trace=screen([],{('a_0',A):(10.,20.)},False)
        self.assertEqual(rows[A],PRIOR[A]);self.assertEqual(trace[A]['estimated_total'],0.)

    def test_unknown_intent_and_no_probe(self):
        rows,trace=screen([probe('v',target=None)],{('a_0',A):(4.,8.)},False)
        self.assertEqual(rows[A],PRIOR[A]);self.assertEqual(trace[A]['known'],0.)
        rows,trace=screen([],{('a_0',A):(4.,8.)})
        self.assertEqual(rows[A],PRIOR[A]);self.assertEqual(trace[A]['unknown'],4.)

    def test_fractional_service(self):
        rows,trace=screen([probe('v',target=R)],{('a_0',A):(.5,1.)})
        self.assertEqual(trace[A]['known'],.5);self.assertEqual(rows[A],{R:1.})

    def test_shared_lane_budget_and_fifo(self):
        # Both movements share one lane. A stopped unserved movement blocks probes behind.
        vs=[probe('a',movement=D,distance=1.),probe('b',distance=8.)]
        rows,tr=screen(vs,{('a_0',A):(5.,10.)})
        self.assertEqual(tr[A]['known'],0.)
        rows,tr=screen(vs,{('a_0',A):(2.5,10.),('a_0',D):(2.5,10.)})
        self.assertLessEqual(sum(t['known'] for t in tr.values()),5.)
        self.assertEqual(tr[A]['known'],1.);self.assertEqual(tr[D]['known'],1.)

    def test_moving_probe_reach_and_clearance(self):
        vs=[probe('near',distance=20.,speed=5.),probe('far',distance=80.,speed=5.)]
        rows,tr=screen(vs,{('a_0',A):(3.,6.)},True,horizon=10.)
        self.assertEqual([p['vehicle'] for p in tr[A]['probes']],['near'])
        # Moving vehicle may approach during clearance (8 s travel, 6 s green).
        rows,tr=screen([probe('approach',distance=40.,speed=5.)],{('a_0',A):(3.,6.)},True,horizon=10.)
        self.assertEqual(tr[A]['known'],1.)

    def test_permission_and_dwell(self):
        rows,tr=screen([probe('bus',cls='bus')],{('a_0',A):(3.,6.)},True,allowed_classes={('a_0',A):{'passenger'}})
        self.assertEqual(tr[A]['known'],0.)
        rows,tr=screen([probe('dwell',ready=False)],{('a_0',A):(3.,6.)})
        self.assertEqual(tr[A]['known'],0.)


class ControllerTests(unittest.TestCase):
    def test_all_modes_full_controller(self):
        for model,mode in [('link','historical'),('link','instantaneous'),('movement','historical'),
                           ('movement','instantaneous'),('movement','discharge')]:
            with self.subTest(model=model,mode=mode),TemporaryDirectory() as tmp:
                a=network_fixture();c=MPController(topology='edge',pressure='q',transit_stop_aware=False,
                    turning_model=model,turning_mode=mode,diagnostic_options=DiagnosticOptions(tmp,groups=('turns','states','pressure','phase_scores'),flush_every=1))
                c.initialize(a);c.update();c.sink.close()
                t=next(r for r in read_trace(tmp,'turns') if r['tls']=='T')
                p=next(r for r in read_trace(tmp,'pressure') if r['tls']=='T')
                if model=='movement':
                    self.assertEqual(rows_dict(t['movement_ratios'])[A],{L:1.})
                    self.assertEqual(rows_dict(t['movement_ratios'])[D],{R:1.})
                    self.assertEqual(c.records[0]['phase'],1)
                    self.assertEqual(movement_dict(p['pressure'])[D],3.)
                if mode=='discharge':
                    self.assertEqual(len(t['phase_movement_ratios']),2)
                    mass0=movement_dict(t['discharge'][0]['mass']);mass1=movement_dict(t['discharge'][1]['mass'])
                    self.assertEqual(mass0[A]['potential'],15.) # 2 lanes * .5 * 15
                    self.assertEqual(mass1[D]['potential'],5.5) # 1 lane * .5 * (15-4)
                    self.assertEqual(mass0[A]['known'],6.);self.assertEqual(mass1[D]['known'],3.)
                    self.assertEqual(len(p['candidate_pressures']),2)

    def test_subset_no_hidden_reads(self):
        # Other vehicles may be type-classified, but their routes/positions must not be read.
        for mode in ('historical','instantaneous','discharge'):
            with self.subTest(mode=mode):
                a=network_fixture();a.vehicle.getTypeID=lambda v:'NV' if v=='A5' else 'CV'
                for name in ('getRoadID','getLaneID','getLanePosition','getRoute','getRouteIndex','getSpeed','getVehicleClass'):
                    old=getattr(a.vehicle,name)
                    def guarded(v,old=old):
                        if v=='A5': raise AssertionError('hidden NV information read')
                        return old(v)
                    setattr(a.vehicle,name,guarded)
                a.lane.getLastStepVehicleIDs=lambda l:(_ for _ in ()).throw(AssertionError('hidden lane list read'))
                c=MPController(topology='edge',pressure='cv-mp',transit_stop_aware=False,
                    observation='subset',vehicle_types=['CV'],turning_model='movement',turning_mode=mode)
                c.initialize(a);c.update()
                self.assertNotIn('A5',c.observer.previous)
                self.assertEqual(c.observer._onward_events.counts[A,L],5)

    def test_vt_storage_shortens_candidate_screen(self):
        with TemporaryDirectory() as tmp:
            a=network_fixture();c=MPController(topology='edge',pressure='q',timescale='variable',
                storage_mode='link',storage_correction=True,turning_model='movement',turning_mode='discharge',
                transit_stop_aware=False, min_interval=5,max_interval=30,
                diagnostic_options=DiagnosticOptions(tmp,groups=('turns',),flush_every=1))
            c.initialize(a)
            with patch('sumo_mp.controller.storage_interval',return_value=StorageDecision(5.,5.,True,False,0.)):
                c.update()
            c.sink.close()
            rows=read_trace(tmp,'turns');t=next(r for r in rows if r['tls']=='T')
            self.assertEqual([r['interval'] for r in t['discharge']],[5.,5.])
            self.assertEqual(movement_dict(t['discharge'][0]['mass'])[A]['potential'],5.)
            self.assertEqual(movement_dict(t['discharge'][1]['mass'])[D]['potential'],.5)

    def test_lane_average_does_not_change_physical_mass(self):
        out=[]
        for sw in ('total','lane-average'):
            a=network_fixture();c=MPController(topology='edge',pressure='q',transit_stop_aware=False,
                turning_model='movement',turning_mode='discharge',service_weighting=sw)
            c.initialize(a);sig=c.signals['T'];alloc,_=c._discharge_allocations('T',sig,0,15,c._clearance(sig),sig.phases[0].service,None,None,None)
            out.append(alloc)
        self.assertEqual(out[0],out[1]);self.assertEqual(sum(x[0] for x in out[0].values()),15.)


if __name__=='__main__':
    unittest.main()
