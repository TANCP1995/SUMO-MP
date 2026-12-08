"""Generate small signalized SUMO test scenarios without external data.

Three scenario types are built from scratch with SUMO's netconvert and
netgenerate, so no third-party network or demand files are needed:

- ``single``: one four-leg intersection with left-turn bays and protected
  left-turn phases on the major road.
- ``corridor``: five signals at unequal spacing on a major arterial with
  left-turn bays; side streets have shared lanes and permissive left turns.
- ``grid``: a 3 x 3 grid with dedicated turn lanes and protected left phases.

Demand is a deterministic set of origin-destination flows between the network
fringe. The major direction carries more traffic and the demand follows an
off-peak/peak/off-peak profile, so fixed-time splits are not ideal and
variable decision intervals have something to adapt to. Three named demand
levels (low, medium, high) scale the base demand; see DEMAND_LEVELS.

    python scenarios.py corridor --demand high --output corridor_results
    sumo-mp corridor_results/corridor.sumocfg --pressure cv-mp

The scenarios are for trying SUMO-MP options and checking that a setup works;
they are not calibrated to any real site.
"""
import argparse
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import sumolib

PROFILE = (0.7, 1.2, 0.8)  # demand multipliers for three equal periods


def _netconvert(folder, name, nodes, edges):
    nod, edg = folder / f'{name}.nod.xml', folder / f'{name}.edg.xml'
    for path, tag, items in ((nod, 'nodes', nodes), (edg, 'edges', edges)):
        root = ET.Element(tag)
        for attrs in items:
            ET.SubElement(root, tag[:-1], {k: str(v) for k, v in attrs.items()})
        ET.indent(root)
        ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)
    net = folder / f'{name}.net.xml'
    subprocess.run([sumolib.checkBinary('netconvert'), '--node-files', str(nod), '--edge-files', str(edg),
                    '--no-turnarounds', 'true', '--tls.default-type', 'static', '--no-warnings', 'true',
                    '--output-file', str(net)], check=True, stdout=subprocess.DEVNULL)
    return net


def _approach(nodes, edges, a, b, xa, xb, *, lanes, bay_lanes, bay, speed):
    """Road a -> b along the x axis; widen to bay_lanes over the last bay metres."""
    if not bay:
        edges.append(dict(id=f'{a}_{b}', **{'from': a}, to=b, numLanes=lanes, speed=speed))
        return
    split = f'{a}_{b}_bay'
    nodes.append(dict(id=split, x=xb - bay if xb > xa else xb + bay, y=0, type='priority'))
    edges.append(dict(id=f'{a}_{b}', **{'from': a}, to=split, numLanes=lanes, speed=speed))
    edges.append(dict(id=f'{a}_{b}.bay', **{'from': split}, to=b, numLanes=bay_lanes, speed=speed))


def build_corridor_network(folder, name='corridor', positions=(0, 300, 500, 900, 1150), side=250, ends=300):
    """Arterial along x with one signal per position; 'single' is the one-signal case."""
    signals = [f'J{i}' for i in range(len(positions))]
    x = dict(zip(signals, positions), W=-ends, E=positions[-1] + ends)
    nodes = [dict(id='W', x=x['W'], y=0), dict(id='E', x=x['E'], y=0)]
    edges = []
    for j in signals:
        nodes.append(dict(id=j, x=x[j], y=0, type='traffic_light'))
        for o, y in (('N', side), ('S', -side)):
            nodes.append(dict(id=f'{j}{o}', x=x[j], y=y))
            edges.append(dict(id=f'{j}{o}_{j}', **{'from': f'{j}{o}'}, to=j, numLanes=2, speed=11.11))
            edges.append(dict(id=f'{j}_{j}{o}', **{'from': j}, to=f'{j}{o}', numLanes=2, speed=11.11))
    chain = ['W', *signals, 'E']
    for a, b in zip(chain, chain[1:]):
        for u, v in ((a, b), (b, a)):
            _approach(nodes, edges, u, v, x[u], x[v], lanes=2, bay_lanes=3,
                      bay=70 if v in signals else 0, speed=13.89)
    return _netconvert(folder, name, nodes, edges)


def build_grid_network(folder, name='grid', size=3, length=250):
    net = folder / f'{name}.net.xml'
    subprocess.run([
        sumolib.checkBinary('netgenerate'), '--grid', '--grid.number', str(size),
        '--grid.length', str(length), '--grid.attach-length', str(length),
        '--default.lanenumber', '2', '--turn-lanes', '1', '--turn-lanes.length', '60',
        '--default-junction-type', 'traffic_light', '--tls.default-type', 'static',
        '--no-turnarounds', 'true', '--no-warnings', 'true', '--output-file', str(net),
    ], check=True, stdout=subprocess.DEVNULL)
    return net


def _major(node_id):
    """Fringe nodes on the major (west-east) road in all three generators."""
    return node_id in ('W', 'E') or node_id.rstrip('0123456789') in ('left', 'right')


def write_flows(folder, name, net_path, duration, rates, scale=1.0):
    """Write OD flows between fringe edges.

    rates maps (origin is major, destination is major) to veh/h per OD pair.
    Pairs entering and leaving at the same fringe node, and grid pairs on the
    same side, are skipped.
    """
    net = sumolib.net.readNet(str(net_path))
    edges = sorted(net.getEdges(), key=lambda e: e.getID())
    origins = [e for e in edges if e.getFromNode().getType() == 'dead_end']
    destinations = [e for e in edges if e.getToNode().getType() == 'dead_end']
    root = ET.Element('routes')
    ET.SubElement(root, 'vType', id='car')
    period = duration / len(PROFILE)
    for o in origins:
        for d in destinations:
            a, b = o.getFromNode().getID(), d.getToNode().getID()
            side_a, side_b = a.rstrip('0123456789'), b.rstrip('0123456789')
            if a == b or (side_a == side_b and side_a in ('left', 'right', 'top', 'bottom')):
                continue
            rate = rates[_major(a), _major(b)] * scale
            for k, factor in enumerate(PROFILE):
                ET.SubElement(root, 'flow', {
                    'id': f'{o.getID()}__{d.getID()}__{k}', 'type': 'car',
                    'begin': f'{k * period:g}', 'end': f'{(k + 1) * period:g}',
                    'vehsPerHour': f'{rate * factor:g}', 'departLane': 'best', 'departSpeed': 'max',
                    'from': o.getID(), 'to': d.getID()})
    root[1:] = sorted(root[1:], key=lambda f: float(f.get('begin')))  # flows sorted by begin time
    ET.indent(root)
    path = folder / f'{name}.rou.xml'
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)
    return path


def write_config(folder, name, net, routes, end):
    path = folder / f'{name}.sumocfg'
    path.write_text(
        '<configuration>\n'
        f'  <input><net-file value="{net.name}"/><route-files value="{routes.name}"/></input>\n'
        f'  <time><begin value="0"/><end value="{end:g}"/></time>\n'
        '  <report><no-step-log value="true"/><no-warnings value="true"/>'
        '<duration-log.statistics value="true"/></report>\n'
        '</configuration>\n', encoding='utf-8')
    return path


# veh/h per OD pair: (origin major, destination major) -> rate
SCENARIOS = {
    'single': (lambda f: build_corridor_network(f, 'single', positions=(0,)),
               {(True, True): 500, (True, False): 120, (False, True): 120, (False, False): 150}),
    'corridor': (build_corridor_network,
                 {(True, True): 600, (True, False): 30, (False, True): 30, (False, False): 10}),
    'grid': (build_grid_network,
             {(True, True): 120, (True, False): 40, (False, True): 40, (False, False): 40}),
}


# Demand multipliers per scenario, chosen from a demand sweep with seed 1.
# low: fixed-time control is undersaturated.
# medium: fixed-time delay starts to rise.
# high: close to fixed-time capacity; its delay grows quickly and some SUMO-MP
# configurations lose stability (teleports), so the methods separate clearly.
DEMAND_LEVELS = {
    'single': {'low': 0.5, 'medium': 1.0, 'high': 1.6},
    'corridor': {'low': 0.5, 'medium': 1.0, 'high': 1.4},
    'grid': {'low': 0.5, 'medium': 1.0, 'high': 1.2},
}


def build(name, folder, *, duration=3600, scale=1.0):
    """Generate scenario files in folder and return the .sumocfg path.

    scale multiplies the base demand; DEMAND_LEVELS[name][level] gives the
    named levels.
    """
    folder = Path(folder).resolve()
    folder.mkdir(parents=True, exist_ok=True)
    make_network, rates = SCENARIOS[name]
    net = make_network(folder)
    routes = write_flows(folder, name, net, duration, rates, scale)
    return write_config(folder, name, net, routes, 2 * duration)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('scenario', choices=sorted(SCENARIOS))
    parser.add_argument('--output', default='scenario_results', help='Output directory.')
    parser.add_argument('--duration', type=float, default=3600, help='Demand duration in seconds.')
    demand = parser.add_mutually_exclusive_group()
    demand.add_argument('--demand', choices=('low', 'medium', 'high'), default='medium', help='Named demand level.')
    demand.add_argument('--scale', type=float, help='Demand multiplier; overrides --demand.')
    args = parser.parse_args()
    scale = args.scale if args.scale is not None else DEMAND_LEVELS[args.scenario][args.demand]
    print(build(args.scenario, args.output, duration=args.duration, scale=scale))


if __name__ == '__main__':
    main()
