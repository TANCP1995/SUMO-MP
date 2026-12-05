"""Independent tests of overlap-preserving clearances, with and without inheritance."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from sumo_mp import MPController, Phase
from sumo_mp.clearance import Clearance, departing_states, direct_transition, SwitchHistory, inherit_clearances
from sumo_mp.core import continuous_movements
from sumo_mp.config import load_experiment_config
from test_inherited_clearance import api, native
from test_control_window import alternate


def fixture(phases, **kwargs):
    a=api(phases,**kwargs)
    width=len(phases[0][0])
    # One physical connection per signal index, avoiding unused-state normalization.
    a.groups={'T':tuple(((f'a{i}_0',f'b{i}_0',''),) for i in range(width))}
    a.lane.getIDList=lambda:[f'{x}{i}_0' for i in range(width) for x in ('a','b')]
    return a


def controller(**kw):
    return MPController(topology='edge',pressure='q',transit_stop_aware=False,
                        phase_filters=(alternate,),**kw)


# A closes; B G->g; C g->G; D opens; E unchanged stop-and-proceed.
OVERLAP=[('GGgrs',10),('yGgrs',3),('rrrrr',2),('rgGGs',10),('rgGys',4),('rrrrr',1)]


class TransitionTests(unittest.TestCase):
    def test_all_indications(self):
        self.assertEqual(departing_states('GGgrs','rgGGs'),('yGgrs','rGgrs'))
        self.assertEqual(departing_states('GGr','rGG'),('yGr','rGr'))
        self.assertEqual(departing_states('gGsr','GgrG'),('gGrr','gGrr'))
        self.assertTrue(direct_transition('Ggr','gGr'))
        self.assertTrue(direct_transition('Ggr','gGG'))
        self.assertFalse(direct_transition('Ggs','gGr'))
        self.assertFalse(direct_transition('Gr','rG'))
        self.assertFalse(direct_transition('Ggr','Ggr'))

    def test_permissions_continuity_and_rate_change(self):
        m,n,p,q=('a','x'),('b','x'),('c','x'),('d','x')
        a=Phase('GGgr',{m:1.,n:1.,p:.5});b=Phase('rgGG',{n:.5,p:1.,q:1.})
        indices={m:{0},n:{1},p:{2},q:{3}}
        # B remains green with enough previous service, C keeps permission but
        # does not gain its higher target-phase service rate until the switch.
        self.assertEqual(continuous_movements(a,b,indices,all_red=True,departing=True),{n})
        self.assertEqual(continuous_movements(a,b,indices,all_red=True),set())

    def test_json_and_default(self):
        self.assertEqual(MPController().clearance_scope,'departing')
        with self.assertRaisesRegex(ValueError,'clearance_scope'):
            MPController(clearance_scope='auto')
        with TemporaryDirectory() as tmp:
            path=Path(tmp)/'config.json';path.write_text(json.dumps({'controller':{'sumocfg':'a.sumocfg','clearance_scope':'intersection','clearance_mode':'inherit'}}))
            args,_=load_experiment_config(path)
            self.assertEqual(MPController(**args).clearance_scope,'intersection')

    def test_inherit_direct_native_program(self):
        l=native([('Gg',10),('gG',10)])
        states=tuple(p.state for p in l.phases)
        self.assertEqual(inherit_clearances('T',l,states,states,1.,scope='departing'),(Clearance(0,0),Clearance(0,0)))
        with self.assertRaisesRegex(ValueError,'no native yellow'):
            inherit_clearances('T',l,states,states,1.,scope='intersection')
        # A missing native yellow must not silently authorize other arbitrary switches.
        l=native([('Gg',10),('gG',10),('rr',1),('Gr',10),('yr',3)])
        states=tuple(p.state for p in l.phases)
        with self.assertRaises(ValueError):
            inherit_clearances('T',l,states,('Gg','gG','Gr'),1.,scope='departing')

    def test_history_includes_zero_loss_direct(self):
        h=SwitchHistory();h.complete(5,0);h.complete(10,None)
        self.assertEqual(h.average(10,300,(4.,2.)),(2.,2))
        self.assertEqual(h.average(305,300,(4.,2.)),(0.,1))
        self.assertEqual(h.average(310,300,(4.,2.)),(3.,0))


class ExecutionTests(unittest.TestCase):
    def test_default_fixed_overlap(self):
        a=fixture(OVERLAP);c=controller();c.initialize(a);a.tick(c,19)
        self.assertEqual(a.calls,[(0,'T','state','GGgrs'),(0,'T','state','yGgrs'),(3,'T','state','rGgrs'),(4,'T','state','rgGGs'),
                                 (15,'T','state','rgGys'),(18,'T','state','rgGrs'),(19,'T','state','GGgrs')])
        self.assertEqual(c.records[0]['clearance_yellow'],3.)
        self.assertEqual(c.records[0]['clearance_all_red'],1.)
        self.assertFalse(c.records[0]['direct_transition'])
        self.assertTrue(all(c.signals['T'].red_since[m] is None for m in [('a1','b1'),('a2','b2'),('a4','b4')]))

    def test_inherited_overlap_and_red_clock(self):
        a=fixture(OVERLAP);c=controller(clearance_mode='inherit');c.initialize(a)
        a.tick(c,3)
        self.assertEqual(a.state['T'],'rGgrs')
        self.assertIsNone(c.signals['T'].red_since['a1','b1']);self.assertIsNone(c.signals['T'].red_since['a2','b2'])
        a.tick(c,20)
        self.assertEqual(a.calls,[(0,'T','state','GGgrs'),(0,'T','state','yGgrs'),(3,'T','state','rGgrs'),(5,'T','state','rgGGs'),
                                 (15,'T','state','rgGys'),(19,'T','state','rgGrs'),(20,'T','state','GGgrs')])
        self.assertEqual(list(c.signals['T'].switch_history.events),[(5,0),(20,1)])

    def test_legacy_intersection_modes(self):
        for mode,end,expected in [('fixed',4,[(0,'T','state','GGgrs'),(0,'T','state','yyyrr'),(3,'T','state','rrrrr'),(4,'T','state','rgGGs')]),
                                 ('inherit',5,[(0,'T','state','GGgrs'),(0,'T','state','yyyrr'),(3,'T','state','rrrrr'),(5,'T','state','rgGGs')])]:
            a=fixture(OVERLAP);c=controller(clearance_scope='intersection',clearance_mode=mode);c.initialize(a);a.tick(c,end)
            self.assertEqual(a.calls,expected)
            self.assertNotIn('clearance_scope',c.records[0]) # legacy CSV/trace schema

    def test_zero_red_retains_priority(self):
        a=fixture(OVERLAP);c=controller(all_red_time=0);c.initialize(a);a.tick(c,3)
        self.assertEqual(a.calls,[(0,'T','state','GGgrs'),(0,'T','state','yGgrs'),(3,'T','state','rgGGs')])

    def test_priority_only_direct_fixed(self):
        a=fixture([('Gg',10),('gG',10)]);c=controller();c.initialize(a);a.tick(c,15)
        self.assertEqual(a.calls,[(0,'T','state','Gg'),(0,'T','state','gG'),(15,'T','state','Gg')])
        self.assertTrue(all(r['direct_transition'] and r['actual_switching_loss']==r['clearance_yellow']==r['clearance_all_red']==0 for r in c.records))
        self.assertEqual(c.signal_status('T').stage,'green')

    def test_direct_short_frame(self):
        a=fixture([('Gg',10),('gG',10)]);c=controller(decision_interval=1)
        c.initialize(a);a.tick(c,2)
        self.assertEqual([x['interval'] for x in c.records],[1.,1.,1.])
        a=fixture(OVERLAP)
        with self.assertRaisesRegex(ValueError,'Decision interval'):
            controller(decision_interval=1).initialize(a)
        self.assertEqual(a.calls,[])

    def test_priority_only_direct_inherited_vt(self):
        a=fixture([('Gg',10),('gG',10)]);c=controller(clearance_mode='inherit',timescale='variable',storage_mode='link',storage_correction=False)
        c.initialize(a);a.tick(c,10)
        self.assertEqual(a.calls,[(0,'T','state','Gg'),(0,'T','state','gG'),(5,'T','state','Gg'),(10,'T','state','gG')])
        self.assertEqual([r['switching_loss'] for r in c.records],[0.,0.,0.])
        self.assertEqual([r['switch_history_count'] for r in c.records],[0,1,2])
        self.assertEqual(list(c.signals['T'].switch_history.events),[(0,None),(5,None),(10,None)])

    def test_storage_uses_full_retained_discharge(self):
        a=fixture(OVERLAP);c=controller(clearance_mode='inherit',timescale='variable',storage_mode='link',storage_correction=True)
        # Inspect physical retention on the compiled signal before any switch.
        c.initialize(a);s=c.signals['T']
        self.assertEqual(s.retained[0,1],{('a1','b1'),('a2','b2'),('a4','b4')})
        self.assertNotIn(('a3','b3'),s.retained[0,1])
        # No penalty for a continuously served movement when target service is no greater.
        self.assertIn(('a1','b1'),s.continuity[0,1])
        from sumo_mp.timing import storage_interval
        with patch('sumo_mp.controller.storage_interval',wraps=storage_interval) as spy:
            a.tick(c,0)
        self.assertTrue(spy.call_args_list)
        # Every candidate with retained service uses the conservative minimum
        # aggregate loss zero, even when it also opens a new movement.
        self.assertTrue(all(call.args[2]==0. for call in spy.call_args_list))

    def test_hold_never_clearance(self):
        a=fixture(OVERLAP);c=MPController(topology='edge',pressure='q',phase_filters=(lambda ctx:(ctx.current,),))
        c.initialize(a);a.tick(c,30)
        self.assertEqual(a.calls,[(0,'T','state','GGgrs')])
        self.assertTrue(all(r['actual_switching_loss']==0 and not r['direct_transition'] for r in c.records))

if __name__=='__main__':unittest.main()
