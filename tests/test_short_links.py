"""Synthetic short-link tests: no external files or running SUMO needed."""
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET
from sumo_mp.network import LogicalNetworkBuilder


def make_net(path, *, middle_length=5, terminal_length=10, a_len=70,
             boundary='priority', ambiguous=False, extra_signal=False, speed=13.89):
    root=ET.Element('net')
    coords={'A':(-100,0),'B':(-15,0),'C':(-10,0),'T':(0,0),'D':(80,0),
            'S':(-15,40),'R':(-10,40),'Q':(-100,1)}
    for node,(x,y) in coords.items():
        ET.SubElement(root,'junction',id=node,x=str(x),y=str(y),
                      type='traffic_light' if node=='T' or (node=='B' and extra_signal) else boundary if node=='B' else 'priority')
    def edge(id,a,b,length,priority=7,spd=13.89,allow='passenger bus'):
        e=ET.SubElement(root,'edge',id=id,**{'from':a,'to':b},priority=str(priority))
        ET.SubElement(e,'lane',id=id+'_0',index='0',length=str(length),speed=str(spd),allow=allow,
            shape=' '.join(','.join(map(str,coords[n])) for n in (a,b)))
    edge('a','A','B',a_len,spd=speed);edge('b','B','C',middle_length);edge('c','C','T',terminal_length)
    edge('d','T','D',80);edge('s','S','B',30,priority=2);edge('r','C','R',30,priority=2)
    def connect(a,b,dir='s',tls=None):
        attr={'from':a,'to':b,'fromLane':'0','toLane':'0','dir':dir}
        if tls: attr.update(tl=tls,linkIndex='0')
        ET.SubElement(root,'connection',**attr)
    connect('a','b',tls='B' if extra_signal else None);connect('s','b','r');connect('b','c');connect('b','r','l');connect('c','d',tls='T')
    if ambiguous:
        edge('q','Q','B',70);connect('q','b')
    ET.ElementTree(root).write(path)

class ShortLinkTests(unittest.TestCase):
    def build(self, opts=None, **kw):
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'n.xml';make_net(path,**kw)
            return LogicalNetworkBuilder(path,**(opts or {})).build()
    def test_multiple_steps_side_ports_routes(self):
        n=self.build()
        self.assertEqual(n.links['a'].edges,('a','b','c'))
        self.assertEqual(n.links['a'].length,85)
        self.assertEqual(len(n.short_link_extensions),2)
        self.assertEqual(n.route_movement(('a','b','r'),0),('a','r'))
        self.assertEqual(n.route_movement(('s','b','c','d'),0),('s','a'))
        self.assertEqual(n.route_movement(('s','b','c','d'),1),('a','d'))
        self.assertIn(('s','b','s','a'),n.side_ports)
        self.assertIn(('b','r','a','r'),n.side_ports)
    def test_disable(self):
        n=self.build({'min_logical_link_length':0})
        self.assertEqual(n.links['c'].length,10)
        self.assertEqual(n.short_link_extensions,[])
    def test_exact_threshold(self):
        n=self.build(middle_length=15,terminal_length=10)
        self.assertEqual(n.links['a'].length,95)
    def test_stop_at_signal(self):
        n=self.build(extra_signal=True)
        self.assertEqual(n.links['b'].edges,('b','c'))
        self.assertEqual(n.links['b'].length,15)
        self.assertTrue(any(x['reason']=='protected_boundary:signal' for x in n.short_link_unresolved))
    def test_ambiguity(self):
        n=self.build(ambiguous=True)
        self.assertEqual(n.links['b'].edges,('b','c'))
        self.assertTrue(any(x['reason']=='ambiguous_main_road' for x in n.short_link_unresolved))
    def test_warning_not_network_edit(self):
        n=self.build(terminal_length=.92)
        self.assertEqual(len(n.quality_warnings),1)
        self.assertEqual(n.quality_warnings[0]['lane'],'c_0')
        self.assertEqual(n.quality_warnings[0]['physical_length'],.92)
        self.assertAlmostEqual(n.quality_warnings[0]['logical_length'],75.92)
        self.assertEqual(self.build({'short_signal_lane_warning_length':0},terminal_length=.92).quality_warnings,[])
    def test_free_flow_speed_change(self):
        n=self.build(speed=8.33)
        self.assertAlmostEqual(n.links['a'].free_flow_time,70/8.33+15/13.89)
    def test_negative_threshold(self):
        with self.assertRaises(ValueError): self.build({'min_logical_link_length':-1})

if __name__=='__main__': unittest.main()
