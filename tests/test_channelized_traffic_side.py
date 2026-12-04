"""Mirrored, U-turn and boundary regressions for channelized topology."""
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from sumo_mp.network import LogicalNetworkBuilder


def make_net(path, *, left=False, uturn=True, reverse_speed_change=False,
             extra_branch=False, roundabout=False, split_signal=False,
             wrong_side=False, mixed_uturn=False):
    root = ET.Element('net', lefthand=str(left).lower())
    sign = 1 if left != wrong_side else -1
    coords = {'A':(-100,0), 'B':(-40,0), 'T':(0,0),
              'C':(0,40*sign), 'D':(0,100*sign), 'X':(-40,-60*sign)}
    for node,(x,y) in coords.items():
        ET.SubElement(root,'junction',id=node,x=str(x),y=str(y),
                      type='traffic_light' if node=='T' or (node=='B' and split_signal) else 'priority')
    def edge(e,a,b,speed=13.89):
        el=ET.SubElement(root,'edge',id=e,**{'from':a,'to':b})
        ET.SubElement(el,'lane',id=e+'_0',index='0',length='60',speed=str(speed),allow='passenger',
                      shape=' '.join(','.join(map(str,coords[n])) for n in (a,b)))
    for e,a,b in [('a','A','B'),('b','B','T'),('br','T','B'),('ar','B','A'),
                  ('c','T','C'),('d','C','D'),('dr','D','C'),('cr','C','T'),('slip','B','C')]:
        edge(e,a,b,8.33 if e=='ar' and reverse_speed_change else 13.89)
    def connect(a,b,d='s',tls=None):
        attrs={'from':a,'to':b,'fromLane':'0','toLane':'0','dir':d}
        if tls: attrs.update(tl=tls,linkIndex='0')
        ET.SubElement(root,'connection',**attrs)
    connect('a','b');connect('br','ar');connect('c','d');connect('dr','cr')
    connect('a','slip','l' if sign==1 else 'r');connect('slip','d')
    connect('b','c','l' if sign==1 else 'r',tls='T')
    connect('cr','br','r' if sign==1 else 'l',tls='T')
    if uturn:
        connect('a','ar','T');connect('dr','d','t')
        if mixed_uturn: connect('a','ar','l')
    if extra_branch:
        edge('x','B','X');connect('a','x','r' if left else 'l')
    if roundabout: ET.SubElement(root,'roundabout',nodes='B',edges='b')
    ET.ElementTree(root).write(path)


class ChannelizedTrafficSideTests(unittest.TestCase):
    def build(self, opts=None, **kw):
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'n.xml';make_net(path,**kw)
            return LogicalNetworkBuilder(path,min_logical_link_length=0,**(opts or {})).build()
    def test_mirrored_without_uturn(self):
        for left in (False, True):
            with self.subTest(left=left):
                n=self.build(left=left,uturn=False)
                self.assertEqual(len(n.bypasses),1)
                self.assertEqual(n.links['a'].edges,('a','b'))
                self.assertEqual(n.links['c'].edges,('c','d'))
    def test_mirrored_with_uturn_at_split_and_merge(self):
        for left in (False, True):
            with self.subTest(left=left):
                n=self.build(left=left)
                self.assertEqual(len(n.bypasses),1)
                self.assertEqual(n.links['a'].edges,('a','b'))
                self.assertEqual(n.links['c'].edges,('c','d'))
                self.assertIn(('a','ar'),n.connections)
                self.assertIn(('dr','d'),n.connections)
                self.assertEqual(n.route_movement(('a','ar'),0),('a','br'))
                self.assertEqual(n.route_movement(('dr','d'),0),('dr','c'))
                self.assertEqual(n.route_movement(('a','slip','d'),0),('a','slip'))
                self.assertEqual(n.route_movement(('a','b','c'),0),('a','c'))
                self.assertIn(('a','br'),n.movements)
                self.assertIn(('dr','c'),n.movements)
    def test_reverse_direction_speed_change(self):
        for left in (False, True):
            n=self.build(left=left,reverse_speed_change=True)
            self.assertEqual(n.links['a'].edges,('a','b'))
            self.assertNotEqual(n.edge_to_link['br'],n.edge_to_link['ar'])
    def test_real_branches_and_hard_boundaries(self):
        for left in (False,True):
            for opts in ({'extra_branch':True},{'roundabout':True},{'split_signal':True},
                         {'wrong_side':True},{'mixed_uturn':True}):
                with self.subTest(left=left,opts=opts):
                    n=self.build(left=left,**opts)
                    self.assertEqual(n.bypasses,[])
                    self.assertNotEqual(n.edge_to_link['a'],n.edge_to_link['b'])
    def test_disable_channelized(self):
        for left in (False,True):
            n=self.build({'channelized':False},left=left)
            self.assertEqual(n.bypasses,[])
            self.assertNotEqual(n.edge_to_link['a'],n.edge_to_link['b'])

if __name__=='__main__': unittest.main()
