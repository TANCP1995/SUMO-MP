import unittest
from dataclasses import replace
from types import SimpleNamespace
from sumo_mp.core import VehicleState, movement_states
from sumo_mp.transit_eligibility import TransitPolicy


M = ('a', 'b')
TARGET = {'TLS': {2}}


class FakeVehicle:
    def __init__(self):
        self.tls = [('TLS', 2, 100., 'r')]
        self.bits = 0
        self.stops = []
        self.calls = 0
    def getNextTLS(self, vid): self.calls += 1; return self.tls
    def getLaneID(self, vid): return 'a_0'
    def getStopState(self, vid): return self.bits
    def getStops(self, vid): return self.stops
    def getRoute(self, vid): return ('a', 'b')
    def getRouteIndex(self, vid): return 0
    def getRoadID(self, vid): return 'a'
    def getLanePosition(self, vid): return 30.
    def getSpeed(self, vid): return 0.
    def getPersonNumber(self, vid): return 25


class FakeLane:
    def getMaxSpeed(self, lane): return 10.
    def getLength(self, lane): return 100.
    def getEdgeID(self, lane): return lane.rsplit('_', 1)[0]


def stop(lane='a_0', pos=30., duration=1., until=-1.):
    return SimpleNamespace(lane=lane, endPos=pos, stopFlags=8, stoppingPlaceID='stop', duration=duration, until=until)


class TransitPolicyTest(unittest.TestCase):
    def setUp(self):
        self.vehicle = FakeVehicle()
        self.api = SimpleNamespace(vehicle=self.vehicle, lane=FakeLane())
        self.v = VehicleState(M, 60., 0., .3, 'bus', 10., 100., 'bus0', 'bus', 20, True)
        self.network = SimpleNamespace(joins={})

    def evaluate(self, policy=None, v=None):
        return (policy or TransitPolicy()).evaluate(self.api, self.v if v is None else v, 100., self.network, TARGET)

    def test_opt_in_and_default(self):
        self.assertIsNone(TransitPolicy.optional(None,None,None,None,None,None,10.))
        # Explicit default values are explicit options and activate the policy (#5).
        self.assertIsNotNone(TransitPolicy.optional(None,None,None,1.,None,None,10.))
        self.assertIsNotNone(TransitPolicy.optional(None,None,None,None,0.,None,10.))
        p = TransitPolicy.optional('after-stop',None,None,1.,0.,None,15.)
        self.assertEqual(p.distance_mode,'decision-horizon')
        self.assertEqual(p.lookahead,15.)
        self.assertTrue(self.evaluate(p).beta)

    def test_dynamic_boundary(self):
        p = TransitPolicy(lookahead_seconds=10.)
        self.assertTrue(self.evaluate(p).beta)
        self.vehicle.tls = [('TLS',2,100.001,'r')]
        d = self.evaluate(p)
        self.assertFalse(d.beta)
        self.assertEqual(d.context.distance_limit,100.)

    def test_fixed_and_disabled(self):
        self.vehicle.tls = [('TLS',2,151.,'r')]
        self.assertFalse(self.evaluate(TransitPolicy(distance_mode='fixed',max_distance=150.)).beta)
        self.assertTrue(self.evaluate(TransitPolicy(distance_mode='none')).beta)
        p=TransitPolicy.optional(None,None,150.,None,None,None,10.)
        self.assertEqual(p.distance_mode,'fixed')

    def test_unknown_or_wrong_tls_index(self):
        for rows in ([], [('OTHER',2,1.,'r')], [('TLS',3,1.,'r')], [('TLS',2,-1.,'r')]):
            self.vehicle.tls=rows
            self.assertFalse(self.evaluate().beta)

    def test_legacy_stop_gate_and_clock(self):
        v = replace(self.v,pressure_eligible=False)
        d = self.evaluate(v=v)
        self.assertFalse(d.beta)
        self.assertEqual(d.context.elapsed_travel_time,60.)
        self.assertEqual(d.context.free_flow_time,10.)

    def test_custom_beta(self):
        self.vehicle.tls=[('TLS',2,1000.,'r')]
        v=replace(self.v,pressure_eligible=False)
        d=self.evaluate(TransitPolicy(lambda c: int(c.elapsed_travel_time>=60 and c.person_count==20)),v)
        self.assertTrue(d.beta)
        self.assertFalse(d.context.default_beta)
        with self.assertRaises(ValueError): self.evaluate(TransitPolicy(lambda c: .5))

    def test_early_last_stop_only(self):
        self.vehicle.bits=17
        self.vehicle.stops=[stop()]
        v=replace(self.v,pressure_eligible=False)
        p=TransitPolicy(departure_lead_time=1.)
        self.assertTrue(self.evaluate(p,v).beta)
        self.vehicle.stops=[stop(), stop(pos=80.)]
        self.assertFalse(self.evaluate(p,v).beta)
        self.vehicle.stops=[stop(), stop(lane='b_0',pos=20.)]
        self.assertTrue(self.evaluate(p,v).beta)
        self.vehicle.stops=[stop(duration=1.,until=105.)]
        self.assertFalse(self.evaluate(p,v).beta)
        self.vehicle.bits=21
        self.vehicle.stops=[stop()]
        self.assertFalse(self.evaluate(p,v).beta)

    def test_projection_side_and_unobserved(self):
        car=replace(self.v,vehicle_id='car',vehicle_class='passenger',type_id='cv')
        hidden=replace(self.v,vehicle_id='hidden',type_id='hidden')
        outgoing=replace(self.v,vehicle_id='out',movement=('b','c'))
        vehicles=(self.v,car,hidden,outgoing)
        self.vehicle.tls=[('TLS',2,101.,'r')]
        p=TransitPolicy()
        decisions=p.snapshot(self.api,vehicles,100.,self.network,{'TLS':SimpleNamespace(movement_indices={M:{2}})},('bus','tram'),{'bus','cv'})
        self.assertEqual(set(decisions),{'bus0'})
        self.assertEqual(self.vehicle.calls,1)
        projected=p.project(vehicles,decisions)
        self.assertFalse(projected[0].pressure_eligible)
        self.assertTrue(vehicles[0].pressure_eligible)
        self.assertEqual(projected[0].elapsed,vehicles[0].elapsed)
        self.assertIs(projected[1],car)
        self.assertIs(projected[2],hidden)
        self.assertIs(projected[3],outgoing)
        self.assertEqual(movement_states(projected,'cv-mp',frozenset({'bus','cv'}))[M],6.)
        self.assertEqual(movement_states(vehicles,'cv-mp',frozenset({'bus','cv'}),side='downstream')[M],12.)

    def test_invalid_configuration(self):
        for kwargs in ({'distance_mode':'fixed'}, {'distance_mode':'none','max_distance':1}, {'distance_factor':0}, {'lookahead_seconds':0}, {'departure_lead_time':-1}):
            with self.assertRaises(ValueError): TransitPolicy(**kwargs)


if __name__=='__main__': unittest.main()
