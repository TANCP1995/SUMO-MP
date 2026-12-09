"""Unit checks for opt-in occupancy and mean weights."""
import unittest
from dataclasses import replace
from sumo_mp.core import VehicleState, state_pair
from sumo_mp.weights import PassengerWeights, movement_mean_weights


def v(cls='passenger', typ='car', n=None, movement=('a','b'), beta=True):
    return VehicleState(movement, 12., 3., .2, typ, 6., 100., 'id', cls, n, beta)


class PassengerWeightTests(unittest.TestCase):
    def test_legacy_defaults_and_precedence(self):
        for c,t,f in [('bus','b',15.),('tram','t',30.),('passenger','car',1.),('truck','x',1.)]:
            for n in (None,0,1,7,40):
                self.assertEqual(PassengerWeights()(v(c,t,n)), float(n) if n else f)
                self.assertEqual(PassengerWeights(zero_person_count_is_known=True)(v(c,t,n)), f if n is None else float(n))
        w=PassengerWeights({'bus':20},{'b':25})
        self.assertEqual(w(v('bus','b',None)),25)
        self.assertEqual(w(v('bus','b',4)),4)

    def test_fixed_class_and_type(self):
        w=PassengerWeights(fixed_by_class={'passenger':2,'bus':20},fixed_by_type={'vip':0,'special':4},minimum_by_class={'bus':50})
        self.assertEqual(w(v(n=99)),2)
        self.assertEqual(w(v('bus','special',77)),4)
        self.assertEqual(w(v('bus','b',77)),20)
        self.assertEqual(w(v('bus','vip',77)),0)

    def test_minimum_and_fallback(self):
        w=PassengerWeights({'bus':10,'tram':10},{'express':8},minimum_by_class={'bus':20,'tram':20},minimum_by_type={'express':12})
        for n in (None,0,5,20,45):
            self.assertEqual(w(v('bus','b',n)),max(20,n or 0))
        self.assertEqual(w(v('bus','express',3)),12)
        self.assertEqual(w(v('bus','express',None)),12)
        self.assertEqual(w(v('truck','other',None)),1)
        self.assertEqual(PassengerWeights(unknown_weight=3.5)(v('truck','other',None)),3.5)

    def test_zero_and_unknown(self):
        w=PassengerWeights(zero_person_count_is_known=True,unknown_weight=7,minimum_by_class={'bus':2})
        self.assertEqual(w(v('truck','other',0)),0)
        self.assertEqual(w(v('truck','other',None)),7)
        self.assertEqual(w(v('bus','b',0)),2)
        self.assertEqual(w(v('bus','b',None)),15)

    def test_invalid_configuration(self):
        for kw in [{'fixed_by_class':{'':1}},{'fixed_by_type':{'b':-1}},{'minimum_by_class':{'bus':float('nan')}},{'minimum_by_type':{'b':float('inf')}},{'unknown_weight':-1},{'unknown_weight':True},{'fixed_by_class':{'bus':'20'}},{'minimum_by_type':['x']}]:
            with self.subTest(kw=kw),self.assertRaises((ValueError,TypeError)):PassengerWeights(**kw)
        for n in (-1,1.5,float('nan'),float('inf')):
            with self.subTest(n=n),self.assertRaises(ValueError):PassengerWeights()(v(n=n))

    def test_mean_respects_sample_beta_and_terminal(self):
        vs=[v(n=2),v('bus','b',20),v('tram','t',40,beta=False),v('truck','x',100),v(n=3,movement=('a','c')),v(n=88,movement=('sink',None))]
        w=PassengerWeights()
        self.assertEqual(movement_mean_weights(vs,w,{'car','b','t'}),{('a','b'):11.,('a','c'):3.})
        self.assertEqual(movement_mean_weights([v(beta=False)],w),{})
        self.assertEqual(movement_mean_weights([v(n=0)],PassengerWeights(zero_person_count_is_known=True)),{('a','b'):0.})

    def test_mean_validates_custom_provider(self):
        for x in (float('nan'),float('inf'),-1):
            with self.assertRaises(ValueError):movement_mean_weights([v()],lambda _:x)
        with self.assertRaises(TypeError):movement_mean_weights([],None)
        self.assertEqual(movement_mean_weights((x for x in [v(n=2),v(n=6)]),lambda x:x.person_count),{('a','b'):4.})

    def test_upstream_only_weights_and_beta(self):
        vs=[v(n=7),v('bus','b',30),v('tram','t',10,beta=False)]
        w=PassengerWeights(fixed_by_class={'passenger':2},minimum_by_class={'bus':20})
        u,d=state_pair(vs,'cv-mp',vehicle_weight=w,vehicle_weight_scope='upstream')
        self.assertEqual(u,{('a','b'):64.})
        self.assertEqual(d,{('a','b'):4.})
        projected=[replace(vs[0],pressure_eligible=False),*vs[1:]]
        self.assertEqual(movement_mean_weights(projected,w),{('a','b'):30.})
        self.assertTrue(vs[0].pressure_eligible)

    def test_paper_benchmark_equivalence(self):
        # External benchmark uses fixed passenger=2, min(bus/tram)=20, unknown=1,
        # and treats observed zero as actual zero.
        w=PassengerWeights({'bus':1,'tram':1},zero_person_count_is_known=True,
            fixed_by_class={'passenger':2},minimum_by_class={'bus':20,'tram':20})
        for c in ('passenger','bus','tram','truck'):
            for n in (None,0,1,5,20,35):
                expected=2 if c=='passenger' else max(20 if c in ('bus','tram') else 0,1 if n is None else n)
                self.assertEqual(w(v(c,c,n)),expected)


class MeanScopeTests(unittest.TestCase):
    def test_two_upstreams_share_one_downstream(self):
        from sumo_mp.weights import upstream_mean_state_pair
        from sumo_mp.core import downstream_state
        a,h,b = ('a','b'), ('h','b'), ('b','c')
        vs = [v(n=2,movement=a)]*5 + [v(n=20,movement=h)]*5 + [v(n=100,movement=b)]*4
        raw_u, raw_d = state_pair(vs,'q')
        means=movement_mean_weights(vs,PassengerWeights())
        receiving=downstream_state({b:1.},raw_d)
        u,d=upstream_mean_state_pair(raw_u,{m:receiving[m[1]] for m in (a,h)},means,(a,h))
        self.assertEqual(u,{a:10.,h:100.})
        self.assertEqual(d,{a:8.,h:80.})
        self.assertEqual({m:u[m]-d[m] for m in u},{a:2.,h:20.})
        self.assertEqual(raw_u,{a:5.,h:5.,b:4.})
        self.assertEqual(raw_d,raw_u)

    def test_weight_before_difference_matches_direct_vehicle_formula(self):
        from sumo_mp.weights import upstream_mean_state_pair
        a,b,c=('a','b'),('b','c'),('b','d')
        vs=[v(n=2,movement=a),v('bus','bus',20,movement=a),v(n=30,movement=b),v(n=4,movement=c)]
        # PW demonstrates that averaging occupancy and multiplying by each
        # individual state is not the same as individual passenger weighting.
        vs=[replace(x,progress=p) for x,p in zip(vs,[.1,.9,.3,.8])]
        u,d=state_pair(vs,'pw')
        means=movement_mean_weights(vs,PassengerWeights())
        for r in (.0,.2,.6,1.):
            up,down=upstream_mean_state_pair(u,{a:r*d[b]+(1-r)*d[c]},means,(a,))
            direct_u=sum(11*x.progress for x in vs[:2])
            direct_d=r*11*(1-vs[2].progress)+(1-r)*11*(1-vs[3].progress)
            self.assertAlmostEqual(up[a],direct_u)
            self.assertAlmostEqual(down[a],direct_d)
        self.assertNotAlmostEqual(up[a],sum(x.person_count*x.progress for x in vs[:2]))

    def test_empty_zero_and_negative_difference(self):
        from sumo_mp.weights import upstream_mean_state_pair
        a,b,c=('a','b'),('b','c'),('c','d')
        u,d=upstream_mean_state_pair({a:5.,b:1.,c:2.},{a:8.,b:3.,c:7.},{a:3.,b:0.},(a,b,c))
        self.assertEqual(u,{a:15.,b:0.,c:0.})
        self.assertEqual(d,{a:24.,b:0.,c:0.})
        self.assertEqual(max(0.,u[a]-d[a]),0.)
        self.assertEqual(u[a]-d[a],-9.)

    def test_alias_pool_counts_not_means(self):
        a,b=('a','b'),('a','c')
        vs=[v(n=2,movement=a),v(n=4,movement=a),v(n=30,movement=b),v(n=100,movement=b,beta=False)]
        self.assertEqual(movement_mean_weights(vs,PassengerWeights(),aliases={b:a}),{a:12.})

    def test_discharge_candidate_receiving_varies_mean_does_not(self):
        from sumo_mp.weights import upstream_mean_state_pair
        from sumo_mp.turning import movement_receiving
        a,b,c=('a','b'),('b','c'),('b','d')
        u={a:5.};d={b:2.,c:4.};means={a:3.}
        # Candidate receiving values are evaluated independently with the
        # exact same upstream mean; never reuse weighted candidate states.
        for rows,expected in [({a:{b:1.}},9.),({a:{c:1.}},3.)]:
            recv=movement_receiving(rows,d,u,{})
            up,down=upstream_mean_state_pair(u,recv,means,(a,))
            self.assertAlmostEqual(up[a]-down[a],expected)
        self.assertEqual(u,{a:5.});self.assertEqual(d,{b:2.,c:4.})

    def test_invalid_mean(self):
        from sumo_mp.weights import upstream_mean_state_pair
        a=('a','b')
        for x in (-1.,float('nan'),float('inf')):
            with self.assertRaises(ValueError):upstream_mean_state_pair({a:1.},{a:1.},{a:x},(a,))
        with self.assertRaises(ValueError):upstream_mean_state_pair({a:1e308},{a:1.},{a:1e308},(a,))

    def test_controller_constructor_modes_and_custom_vehicle_weight(self):
        from sumo_mp import MPController
        for scope in ('both','upstream','upstream-mean'):
            c=MPController(vehicle_weighting='passengers',vehicle_weight_scope=scope,
                           vehicle_fixed_class_weights={'passenger':2},vehicle_minimum_class_weights={'bus':20})
            self.assertEqual(c.vehicle_weight_scope,scope)
            self.assertEqual(c.vehicle_weight(v(n=99)),2.)
            self.assertEqual(c.vehicle_weight(v('bus','b',3)),20.)
        custom=lambda _:4.
        c=MPController(vehicle_weight=custom,vehicle_weight_scope='upstream-mean',upstream_weight=lambda _:2.)
        self.assertIs(c.vehicle_weight,custom)
        self.assertEqual(MPController().vehicle_weight_scope,'both')
        self.assertIsNone(MPController().vehicle_weight)
        for extra in ({},{'vehicle_weighting':'passengers','pressure_model':lambda _:{}},
                      {'vehicle_weighting':'passengers','upstream_estimator':lambda _:{}},
                      {'vehicle_weighting':'passengers','downstream_estimator':lambda _:{}}):
            with self.assertRaises(ValueError):MPController(vehicle_weight_scope='upstream-mean',**extra)
        with self.assertRaises(ValueError):MPController(vehicle_fixed_class_weights={'passenger':2})
        with self.assertRaises(ValueError):MPController(vehicle_weight=custom,vehicle_weighting='passengers',vehicle_fixed_class_weights={'passenger':2})

    def test_shared_state_pair_explicitly_rejects_target_dependent_mode(self):
        # Raw public two-dict API cannot express downstream state per target.
        with self.assertRaisesRegex(ValueError,'target-specific'):
            state_pair([v()], 'q', vehicle_weight=PassengerWeights(), vehicle_weight_scope='upstream-mean')

    def test_cli_wires_scope_and_new_options(self):
        import sys
        from unittest.mock import patch
        from sumo_mp import cli
        # The run summary is disabled and the pre-flight checks are skipped: no SUMO or scenario file exists here.
        with patch.object(sys,'argv',['sumo-mp','input.sumocfg','--vehicle-weighting','passengers',
                '--vehicle-weight-scope','upstream-mean','--vehicle-fixed-class-weights','{"passenger":2}','--quiet']), \
                patch.object(cli,'preflight',side_effect=lambda **kw: kw['binary']), patch.object(cli,'MPController') as mock:
            cli.main()
            self.assertEqual(mock.call_args.kwargs['vehicle_weight_scope'],'upstream-mean')
            self.assertEqual(mock.call_args.kwargs['vehicle_fixed_class_weights'],{'passenger':2})
            mock.return_value.run.assert_called_once()


if __name__=='__main__': unittest.main()
