"""Pressure-only observation length regression tests, no SUMO binary required."""
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import json
import unittest
import xml.etree.ElementTree as ET

from sumo_mp import MPController, VehicleState, movement_states
from sumo_mp.config import load_experiment_config
from sumo_mp.network import Edge, LogicalNetwork, LogicalNetworkBuilder
from sumo_mp.observation_region import ObservationRegions, observation_lengths
from sumo_mp.observe import Observer
from test_control_window import NativeAPI


def chain_network():
    edges = {}
    for key, a, b, length, speed in [('a','A','B',100.,10.), ('b','B','C',200.,20.), ('c','C','D',60.,10.), ('d','D','E',100.,10.)]:
        edges[key] = Edge(key,a,b,length,speed,frozenset(),{0:(length,speed,frozenset({'passenger'}))},())
    return LogicalNetwork(edges,{('a','b'):[],('b','c'):[],('c','d'):[]},
                          {'a':'b'},{},[],{':B_0_0':('a','b')},None,None)


class ObserverFixture:
    def __init__(self, network):
        self.positions = {}
        self.teleports = []
        self.api = NS(simulation=NS(getStartingTeleportIDList=lambda:self.teleports),
            lane=NS(getIDList=lambda:[e+'_0' for e in network.edges], getEdgeID=lambda l:l[:-2],
                    getLength=lambda l:network.edges[l[:-2]].length, getMaxSpeed=lambda l:network.edges[l[:-2]].speed),
            vehicle=NS(getIDList=lambda:list(self.positions), getRoadID=lambda v:self.positions[v][0][:-2],
                       getLaneID=lambda v:self.positions[v][0], getLanePosition=lambda v:self.positions[v][1],
                       getRoute=lambda v:self.positions[v][2], getRouteIndex=lambda v:self.positions[v][3],
                       getVehicleClass=lambda v:'passenger',getTypeID=lambda v:'car',getSpeed=lambda v:0.))

    def set(self, lane, pos, index, route=('a','b','c','d'), vid='v'):
        self.positions[vid] = (lane,pos,route,index)


class RegionTests(unittest.TestCase):
    def test_parameters_and_json(self):
        self.assertEqual(observation_lengths(100,None,50),(100,50))
        self.assertEqual(observation_lengths(None,100,None),(100,None))
        for bad in (0,-1,float('inf'),float('nan'),True,'100'):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                MPController(observation_length=bad)
        with self.assertRaises(ValueError):
            MPController(topology='edge',observation_length=100)
        with TemporaryDirectory() as tmp:
            p=Path(tmp)/'experiment.json'
            p.write_text(json.dumps({'controller':{'sumocfg':'x.sumocfg','observation_length':100,'upstream_observation_length':150}}))
            kw,_=load_experiment_config(p); c=MPController(**kw)
            self.assertEqual((c.upstream_observation_length,c.downstream_observation_length),(150,100))

    def test_piecewise_geometry_and_calibration(self):
        n=chain_network(); r=ObservationRegions(n,250,150)
        self.assertEqual(n.links['a'].length,300)
        self.assertEqual(n.links['a'].free_flow_time,20)
        u,d=r.upstream['a'],r.downstream['a']
        self.assertEqual((u.start,u.end,u.length,u.free_flow_time),(50,300,250,15))
        self.assertEqual((d.start,d.end,d.length,d.free_flow_time),(0,150,150,12.5))
        self.assertEqual(u.calibrated_time(40),30)
        self.assertAlmostEqual(u.progress(.5),.4)
        self.assertAlmostEqual(d.progress(.25),.5)
        self.assertNotIn('c',r.upstream)
        self.assertFalse(ObservationRegions(n,1000,1000).active)
        self.assertFalse(ObservationRegions(n).active)

    def test_independent_sides_and_weights(self):
        n=chain_network(); r=ObservationRegions(n,100,100)
        v0=VehicleState(('a','c'),10,0,50/300,'car',20,300,'prefix')
        v1=replace(v0,progress=150/300,vehicle_id='middle')
        v2=replace(v0,progress=250/300,vehicle_id='suffix')
        full=(v0,v1,v2)
        u=r.project(full,{'suffix':NS(upstream_entered=7)},10,'upstream')
        d=r.project(full,{},10,'downstream')
        self.assertEqual([v.vehicle_id for v in u],['suffix'])
        self.assertEqual([v.vehicle_id for v in d],['prefix'])
        self.assertEqual((u[0].link_length,u[0].elapsed,u[0].free_flow_time),(100,3,5))
        self.assertEqual((d[0].link_length,d[0].elapsed,d[0].free_flow_time),(100,10,10))
        for method, expected_u, expected_d in [('q',1,1),('q-halt',1,1),('pw',.5,.5),('cv-mp',.6,1)]:
            with self.subTest(method=method):
                self.assertAlmostEqual(movement_states(u,method)[('a','c')],expected_u)
                self.assertAlmostEqual(movement_states(d,method,side='downstream')[('a','c')],expected_d)
        self.assertAlmostEqual(movement_states(u,'q',length_weighted=True)[('a','c')],.01)
        self.assertEqual(full[2].elapsed,10)
        self.assertEqual(full[2].link_length,300)

    def test_overlap_boundary_and_full_passthrough(self):
        n=chain_network(); r=ObservationRegions(n,200,200)
        v=VehicleState(('a','c'),8,0,150/300,'car',20,300,'v')
        self.assertEqual(len(r.project((v,),{'v':NS(upstream_entered=5)},8,'upstream')),1)
        self.assertEqual(len(r.project((v,),{},8,'downstream')),1)
        v=replace(v,progress=100/300)
        self.assertEqual(r.project((v,),{'v':NS(upstream_entered=8)},8,'upstream')[0].progress,0)
        r=ObservationRegions(n,1000,1000)
        states=(v,)
        self.assertIs(r.project(states,{},8,'upstream'),states)

    def test_observer_tracks_entry_at_nondecision_step(self):
        n=chain_network(); f=ObserverFixture(n)
        o=Observer(300,None,network=n,transit_stop_aware=False)
        o.regions=ObservationRegions(n,150,80);o.initialize(f.api)
        f.set('a_0',80,0);o.observe(f.api,0,build_states=False)
        f.set('b_0',20,1);o.observe(f.api,1,build_states=False)
        f.set('b_0',70,1);o.observe(f.api,2,build_states=False)
        f.set('b_0',100,1);states=o.observe(f.api,5)
        self.assertEqual(o.previous['v'].entered,0)
        self.assertEqual(o.previous['v'].upstream_entered,2)
        self.assertEqual(o.regions.project(states,o.previous,5,'upstream')[0].elapsed,3)
        self.assertEqual(states[0].elapsed,5)
        self.assertEqual(len(o.arrivals),1)
        self.assertEqual(o.offered(5,1),{('a','c'):1/6})

    def test_connector_entry_and_reentry(self):
        n=chain_network(); f=ObserverFixture(n)
        o=Observer(300,None,network=n,transit_stop_aware=False)
        o.regions=ObservationRegions(n,200,80);o.initialize(f.api)
        f.set('a_0',95,0);o.observe(f.api,0,build_states=False)
        f.set(':B_0_0',1,0);o.observe(f.api,1,build_states=False)
        self.assertEqual(o.previous['v'].upstream_entered,1)
        states=o.observe(f.api,2);self.assertEqual(o.regions.project(states,o.previous,2,'upstream')[0].elapsed,1)
        f.set('b_0',20,1);states=o.observe(f.api,3)
        self.assertEqual(o.regions.project(states,o.previous,3,'upstream')[0].elapsed,2)
        f.teleports=['v'];o.observe(f.api,4,build_states=False)
        f.teleports=[];states=o.observe(f.api,5)
        self.assertEqual(o.regions.project(states,o.previous,5,'upstream')[0].elapsed,0)

    def test_late_entry_and_region_exit(self):
        n=chain_network();f=ObserverFixture(n)
        o=Observer(300,None,network=n,transit_stop_aware=False)
        o.regions=ObservationRegions(n,100,100);o.initialize(f.api)
        f.set('b_0',120,0,route=('b','c','d'));s=o.observe(f.api,10)
        self.assertEqual(o.regions.project(s,o.previous,10,'upstream')[0].elapsed,0)
        f.set('c_0',20,1,route=('b','c','d'));s=o.observe(f.api,11)
        self.assertEqual(o.previous['v'].entered,11)
        self.assertEqual(o.regions.project(s,o.previous,11,'upstream')[0].elapsed,0)


def make_controller_net(path):
    root=ET.Element('net')
    coords={'A':(-100,0),'T':(0,0),'B':(100,0),'C':(0,-100),'D':(0,100),'E':(200,0),'F':(0,200)}
    for key,(x,y) in coords.items():
        ET.SubElement(root,'junction',id=key,x=str(x),y=str(y),type='traffic_light' if key=='T' else 'priority_stop' if key in ('B','D') else 'priority')
    for key,a,b in [('Ta','A','T'),('Tb','T','B'),('Tc','C','T'),('Td','T','D'),('Te','B','E'),('Tf','D','F')]:
        edge=ET.SubElement(root,'edge',id=key,**{'from':a,'to':b})
        ET.SubElement(edge,'lane',id=key+'_0',index='0',length='100',speed='10',allow='passenger',shape=' '.join(','.join(map(str,coords[k])) for k in (a,b)))
    for a,b,i in [('Ta','Tb',0),('Tc','Td',1),('Tb','Te',None),('Td','Tf',None)]:
        d={'from':a,'to':b,'fromLane':'0','toLane':'0','dir':'s'}
        if i is not None:d.update(tl='T',linkIndex=str(i))
        ET.SubElement(root,'connection',**d)
    ET.ElementTree(root).write(path)


class ControllerRegionTests(unittest.TestCase):
    def run_case(self,method='q',timescale='fixed',capture=True,**kw):
        with TemporaryDirectory() as tmp:
            path=Path(tmp)/'n.xml';make_controller_net(path)
            a=NativeAPI(origin=0,initial=0)
            a.lane.getIDList=lambda:[x+'_0' for x in ('Ta','Tb','Tc','Td','Te','Tf')]
            contexts=[]
            def pressure(ctx):
                contexts.append(ctx)
                return {m:max(0,ctx.upstream.get(m,0)-ctx.receiving_state.get(m[1],0)) for m in ctx.movements}
            c=MPController(net_file=str(path),pressure=method,timescale=timescale,pressure_model=pressure if capture else None,
                           service_model='nominal',storage_correction=False,transit_stop_aware=False,**kw)
            c.initialize(a)
            for t in range(31):
                a.positions={'near':('Ta_0',90.,('Ta','Tb','Te'),0), 'far':('Ta_0',10.,('Ta','Tb','Te'),0),
                             'receiving':('Tb_0',30.,('Tb','Te'),0), 'receiving_far':('Tb_0',90.,('Tb','Te'),0)}
                c.update();a.advance()
            return c,a,contexts

    def test_controller_default_and_oversize_equal(self):
        for m in ('q','q-halt','pw','cv-mp'):
            for timescale in ('fixed','variable'):
                with self.subTest(m=m,timescale=timescale):
                    x,a,p=self.run_case(m,timescale);y,b,q=self.run_case(m,timescale,observation_length=1000)
                    self.assertEqual(x.records,y.records)
                    self.assertEqual(a.calls,b.calls)
                    self.assertEqual(p,q)
                    self.assertIsNone(y.observer.regions)

    def test_builtin_no_extensions_default_and_oversize_equal(self):
        for method in ('q','q-halt','pw','cv-mp'):
            for timescale in ('fixed','variable'):
                with self.subTest(method=method,timescale=timescale):
                    x,a,_=self.run_case(method,timescale,capture=False)
                    y,b,_=self.run_case(method,timescale,capture=False,observation_length=1000)
                    self.assertEqual(x.records,y.records)
                    self.assertEqual(a.calls,b.calls)
                    self.assertEqual(x._need_position,y._need_position)
                    z,_,_=self.run_case(method,timescale,capture=False,observation_length=50)
                    self.assertTrue(z.records)
                    self.assertTrue(z._need_position)

    def test_controller_clips_only_pressure(self):
        x,a,p=self.run_case();y,b,q=self.run_case(upstream_observation_length=20,downstream_observation_length=50)
        self.assertEqual(p[0].upstream[('Ta','Tb')],2)
        self.assertEqual(q[0].upstream[('Ta','Tb')],1)
        self.assertEqual(p[0].downstream[('Tb','Te')],2)
        self.assertEqual(q[0].downstream[('Tb','Te')],1)
        self.assertEqual(p[0].turns,q[0].turns)
        self.assertEqual(x.observer.offered(30,1),y.observer.offered(30,1))
        self.assertEqual(len(q[0].observation.vehicles),4)
        self.assertEqual(q[0].observation.upstream_link_lengths['Ta'],20)
        self.assertEqual(q[0].observation.downstream_link_lengths['Tb'],50)
        self.assertEqual(q[0].observation.link_lengths['Ta'],100)

    def test_vt_load_unchanged(self):
        x,a,p=self.run_case('cv-mp','variable');y,b,q=self.run_case('cv-mp','variable',observation_length=50)
        self.assertEqual([(r['time'],r['rho'],r['planned_interval']) for r in x.records],
                         [(r['time'],r['rho'],r['planned_interval']) for r in y.records])


if __name__=='__main__': unittest.main()
