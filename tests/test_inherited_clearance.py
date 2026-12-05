"""Native clearance extraction, switch history and controller execution tests."""
from types import SimpleNamespace as NS
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from sumo_mp import MPController
from sumo_mp.clearance import Clearance, SwitchHistory, inherit_clearances, clearance_floor
from sumo_mp.config import load_experiment_config
from test_control_window import NativeAPI, controller


def native(phases, kind=0):
    p = tuple(NS(state=x[0], duration=x[1], next=x[2] if len(x)>2 else (), minDur=-1.) for x in phases)
    return NS(type=kind, phases=p)


def extract(phases, approved=('Gr','rG'), step=1., kind=0):
    logic = native(phases, kind)
    return inherit_clearances('T', logic, tuple(p.state for p in logic.phases), approved, step)


def api(phases, **kwargs):
    a = NativeAPI(origin=0, initial=0, **kwargs)
    logic = native(phases)
    a.phases = logic.phases
    for t in a.ids:
        a.logic[t].phases = a.phases
        a.switch[t] = a.phases[0].duration
        a.state[t] = a.phases[0].state
    return a


ASYM = [('Gr',10),('yr',3),('rr',2),('rG',8),('rY',4)]
SAME = [('Gr',10),('yr',3),('rr',1),('rG',8),('ry',3),('rr',1)]


class ExtractionTests(unittest.TestCase):
    def test_asymmetric_and_uppercase(self):
        self.assertEqual(extract(ASYM), (Clearance(3,2),Clearance(4,0)))
        self.assertEqual([x.loss() for x in extract(ASYM)],[4.5,3.5])

    def test_multistage_and_common_green(self):
        p=[('GGr',10),('Gyr',2),('yrr',1),('rrr',1),('rrr',2),('GrG',10),('Gry',4)]
        self.assertEqual(extract(p,('GGr','GrG')), (Clearance(3,3),Clearance(4,0)))

    def test_next_paths(self):
        # Explicit nonsequential next; two branches have equal clearance.
        p=[('Gr',10,(1,3)),('yr',3,(2,)),('rG',10,(4,)),('yr',3,(2,)),('ry',4,(0,))]
        self.assertEqual(extract(p),(Clearance(3,0),Clearance(4,0)))
        p[3]=('yr',5,(2,))
        with self.assertRaisesRegex(ValueError,'ambiguous'):
            extract(p)

    def test_duplicate_departure(self):
        p=[('Gr',10),('yr',3),('rG',10),('ry',4),('Gr',10),('yr',3),('rG',10),('ry',4)]
        self.assertEqual(extract(p),(Clearance(3,0),Clearance(4,0)))
        p[5]=('yr',6)
        with self.assertRaisesRegex(ValueError,'ambiguous'):
            extract(p)

    def test_invalid_sequences(self):
        for p, message in [([('Gr',10),('rG',10),('ry',3)],'no native yellow'),
                           ([('Gr',10),('yr',2.5),('rG',10),('ry',3)],'multiple of SUMO step'),
                           ([('Gr',10),('yr',3,(1,)),('rG',10),('ry',3)],'cycles'),
                           ([('Gr',10),('yr',3,(9,)),('rG',10),('ry',3)],'invalid next'),
                           ([('Gr',10),('ur',3),('rG',10),('ry',3)],'unsupported clearance'),
                           ([('Gr',10),('rr',1),('yr',3),('rG',10),('ry',3)],'unsupported clearance')]:
            with self.subTest(p=p), self.assertRaisesRegex(ValueError,message):extract(p)
        with self.assertRaisesRegex(ValueError,'unsupported native program type'):
            extract(ASYM,kind=1)
        self.assertEqual(extract([('Gr',10)],('Gr',)),(Clearance(0,0),))
        self.assertEqual(extract([('Gr',10),('yr',2.5),('rG',10),('ry',3)],step=.5)[0].yellow,2.5)

    def test_history_weighted_by_actual_switches_and_expiry(self):
        h=SwitchHistory(); losses=(4.5,3.5)
        self.assertEqual(h.average(0,300,losses),(4.,0))
        h.complete(5,0);h.complete(20,1);h.complete(40,0)
        self.assertAlmostEqual(h.average(40,300,losses)[0],12.5/3)
        self.assertEqual(h.average(305,300,losses),(4.,2))
        self.assertEqual(h.average(340,300,losses),(4.,0))
        self.assertEqual(clearance_floor(5,Clearance(6,0),1,2),8)

    def test_json_and_parameter(self):
        with self.assertRaisesRegex(ValueError,'clearance_mode'):
            MPController(clearance_mode='auto')
        with TemporaryDirectory() as tmp:
            p=Path(tmp)/'experiment.json'
            p.write_text(json.dumps({'controller':{'sumocfg':'x.sumocfg','clearance_mode':'inherit'}}))
            kw,_=load_experiment_config(p);self.assertEqual(MPController(**kw).clearance_mode,'inherit')


class ExecutionTests(unittest.TestCase):
    def test_exact_departure_durations(self):
        a=api(ASYM);c=controller(clearance_mode='inherit',decision_interval=15)
        c.initialize(a);a.tick(c,20)
        self.assertEqual(a.calls,[(0,'T','state','Gr'),(0,'T','state','yr'),(3,'T','state','rr'),
                                  (5,'T','state','rG'),(15,'T','state','ry'),(19,'T','state','Gr')])
        self.assertEqual([(r['clearance_yellow'],r['clearance_all_red'],r['departing_phase_loss']) for r in c.records],[(3,2,4.5),(4,0,3.5)])
        self.assertEqual(list(c.signals['T'].switch_history.events),[(5,0),(19,1)])
        self.assertEqual([x['all_red'] for x in c.diagnostics['inherited_clearances']['T']['phases']],[2,0])

    def test_equal_durations_fixed_compatible(self):
        for timescale in ('fixed','variable'):
            with self.subTest(timescale=timescale):
                x,y=api(SAME),api(SAME)
                a=controller(timescale=timescale,storage_correction=False)
                b=controller(timescale=timescale,storage_correction=False,clearance_mode='inherit')
                a.initialize(x);b.initialize(y);x.tick(a,60);y.tick(b,60)
                self.assertEqual(x.calls,y.calls)
                self.assertEqual(a.records,[{k:r[k] for k in a.records[0]} for r in b.records])

    def test_vt_actual_average_and_physical_floor(self):
        a=api(ASYM);c=controller(clearance_mode='inherit',timescale='variable',storage_correction=False)
        c.initialize(a);a.tick(c,15)
        r=c.records
        self.assertEqual([x['time'] for x in r[:3]],[0,7,15])
        self.assertEqual([x['switching_loss'] for x in r[:3]],[4.,4.5,4.])
        self.assertEqual([x['selection_loss'] for x in r[:3]],[4.5,3.5,4.5])
        self.assertEqual([x['switch_history_count'] for x in r[:3]],[0,1,2])
        self.assertEqual([x['vt_clearance_minimum'] for x in r[:3]],[6,5,6])
        b=api([('Gr',10),('yr',6),('rr',2),('rG',10),('ry',3)])
        d=controller(clearance_mode='inherit',timescale='variable',storage_correction=False,switching_loss=0.,interval_grid=2.)
        d.initialize(b);b.tick(d,0)
        self.assertEqual(d.records[0]['planned_interval'],10.)
        self.assertEqual(d.records[0]['clearance_yellow'],6.)
        self.assertEqual(d.records[0]['clearance_all_red'],2.)

    def test_no_switch_no_history_and_no_clearance(self):
        a=api(ASYM);c=MPController(topology='edge',pressure='q',transit_stop_aware=False,
            clearance_mode='inherit',phase_filters=(lambda ctx:(ctx.current,),))
        c.initialize(a);a.tick(c,30)
        self.assertEqual(a.calls,[(0,'T','state','Gr')])
        self.assertEqual(len(c.records),3)
        self.assertTrue(all(r['clearance_yellow']==r['clearance_all_red']==r['switch_history_count']==0 for r in c.records))
        self.assertFalse(c.signals['T'].switch_history.events)

    def test_override_does_not_change_physical_clearance(self):
        a=api(ASYM);c=controller(clearance_mode='inherit',switching_loss={'T':2.},selection_loss=1.)
        c.initialize(a);a.tick(c,5)
        r=c.records[0];self.assertEqual((r['switching_loss'],r['selection_loss'],r['clearance_yellow'],r['clearance_all_red']),(2.,1.,3.,2.))
        self.assertEqual(a.calls[-1],(5,'T','state','rG'))

    def test_reject_infeasible_bounds_before_signal_write(self):
        for options,msg in [({'decision_interval':5},'fixed interval too short'),
                            ({'timescale':'variable','max_interval':5},'VT maximum interval too short')]:
            a=api(ASYM);c=controller(clearance_mode='inherit',**options)
            with self.assertRaisesRegex(ValueError,msg):c.initialize(a)
            self.assertFalse(a.calls)

    def test_soft_window_excludes_native_switches(self):
        a=api(ASYM);c=controller(clearance_mode='inherit')
        c.initialize(a,control_start=1,control_end=20);a.tick(c,40)
        self.assertEqual(c.diagnostics['control_window']['tls']['T']['status'],'released')
        self.assertTrue(c.records)
        self.assertEqual(c.records[0]['switch_history_count'],0)
        self.assertEqual(len(c.signals['T'].switch_history.events),len([r for r in c.records if r['old_phase']!=r['phase']]))

    def test_per_tls_independence(self):
        a=api(ASYM,second=True)
        a.logic['U'].phases=native(SAME).phases
        c=controller(clearance_mode='inherit');c.initialize(a);a.tick(c,5)
        self.assertIn((4,'U','state','rG'),a.calls)
        self.assertIn((5,'T','state','rG'),a.calls)
        self.assertEqual(c.signals['T'].phase_losses,(4.5,3.5))
        self.assertEqual(c.signals['U'].phase_losses,(3.5,3.5))

    def test_strict_green_respects_departure_clearance(self):
        a=api(ASYM);c=controller(clearance_mode='inherit',max_green_time=5, constraint_policy='strict-green')
        c.initialize(a);a.tick(c,20)
        for r in c.records:
            if r['old_phase']!=r['phase']:
                self.assertEqual(r['interval'],r['clearance_yellow']+r['clearance_all_red']+5)
        self.assertIn((10,'T','state','rG'),a.calls)

    def test_vt_storage_uses_departure_loss_not_average(self):
        a=api(ASYM);c=controller(clearance_mode='inherit',timescale='variable',storage_mode='link',storage_correction=True)
        from sumo_mp.timing import storage_interval
        c.initialize(a)
        with patch('sumo_mp.controller.storage_interval', wraps=storage_interval) as spy:
            a.tick(c,0)
        self.assertEqual(sorted(call.args[2] for call in spy.call_args_list), [0.,4.5])
        self.assertEqual(c.records[0]['switching_loss'],4.)
        a.tick(c,30)
        self.assertTrue(c.records)
        for r in c.records:
            if r['phase']!=r['old_phase']:
                self.assertGreaterEqual(r['interval'],r['clearance_yellow']+r['clearance_all_red']+1)


if __name__=='__main__':unittest.main()
