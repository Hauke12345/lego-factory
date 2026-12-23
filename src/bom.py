"""Hierarchical bill of materials of the two robots the line makes (builder, tug), down to single LEGO parts.
The tree is written by hand (grouping = what can be made and carried as one piece); the part counts are checked against the
robot models (worker2 / periph / mods), so the BOM cannot drift from the design unnoticed.
A cable and its plug belong to the motor / sensor they hang on (one purchased part), so they are not counted separately.
usage: python3 bom.py [OUT.csv]      (works without the LDraw library)"""
import sys, os, types, csv, collections
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

NAMES = {'32009': 'Double-bent beam 1x11.5', '99008': 'Axle 4L, round middle', '3708': 'Axle 12L', '32062': 'Axle 2L', '32064b': 'Technic brick 1x2, cross hole',
 '26910': 'Move Hub (88006)', '26913': 'Boost motor with cable (88008)', '26912': 'Color/distance sensor with cable (88007)',
 '41239': 'Beam 13L', '40490': 'Beam 9L', '32524': 'Beam 7L', '32278': 'Beam 15L', '32140': 'Bent beam 2x4', '2780': 'Friction pin',
 '6558': 'Long friction pin 3L', '3749': 'Axle pin (no friction)', '3705': 'Axle 4L', '3706': 'Axle 6L', '44294': 'Axle 7L',
 '3648b': 'Gear 24T (sprocket)', '3873': 'Tread link', '3702': 'Technic brick 1x8', '3700': 'Technic brick 1x2', '6536': 'Cross block 1x2',
 '3460': 'Plate 1x8', '3034': 'Plate 2x8', '3035': 'Plate 4x8', '3020': 'Plate 2x4', '3001': 'Brick 2x4', '3004': 'Brick 1x2', '3008': 'Brick 1x8'}
LINE, PRE, OPEN = 'On the line today', 'Arrives ready-made; no station yet', 'Comes from outside'
KIT = 'Kit press (cable and pins arrive fitted)'

def M(name, holds, where, *kids): return dict(name=name, holds=holds, where=where, kids=list(kids))
def p(q, part, how=''): return (q, part, how)
SP = lambda: M('Shoulder brick', 'Yes', PRE, p(1, '3702', 'Base part'), p(3, '2780', 'Pressed sideways into the brick; free ends go into the hub'))
SB = lambda: M('Shoulder base', 'Yes', PRE, (1, SP()), p(1, '3460', 'Studs, on the brick'), p(1, '3034', 'Studs, on the 1x8 plate'))
CB = lambda: M('Cable clamp', 'Yes', PRE, p(2, '3004', 'Two feet, one at each end'), p(1, '3020', 'Studs, across both feet'))
FRAME = lambda: M('Track frame', 'Yes: the brace stops the foot beam from turning', LINE, p(1, '41239', 'Upright beam'),
                  p(1, '40490', 'Foot beam'), p(2, '2780', 'One to the hub, one between the beams'),
                  (1, M('Brace', 'Yes', PRE, p(1, '32140', 'L-beam outside the foot beam'), p(2, '2780', 'Into the foot beam'), p(1, '6558', 'Through to the upright beam'))))
DRIVE = lambda: M('Drive set', 'No, needs a carrier', LINE, p(3, '3648b', 'Set on the chain-station table'),
                  p(34, '3873', 'Snapped on one by one'))
TRACK = lambda: M('Track unit', 'Yes; the chain keeps the idler sprockets in line', LINE, (1, FRAME()), p(1, '3706', 'Through the frame, into the hub output'),
                  p(2, '3705', 'Through the foot beam, turn freely'), (1, DRIVE()))
MOTORKIT = lambda: M('Motor kit', 'Yes', KIT, (1, M('Motor base', 'Yes', KIT, (1, SP()), p(1, '3460', 'Studs, on the brick'), p(1, '3035', 'Studs, on the 1x8 plate'))),
                     p(1, '26913', 'Studs, on the base; output outwards'), p(1, '3035', 'Cable tray, studs on the motor'),
                     (2, CB()))
SENSORKIT = lambda: M('Sensor kit', 'Yes', KIT, (1, SB()), p(1, '3001', 'Spacer, studs on the shoulder base'), p(1, '26912', 'Studs, on the spacer'),
                      p(1, '3035', 'Cable tray, studs on the sensor'), (2, CB()))
EYE = lambda: M('Floor-sensor module', 'Yes', PRE,
                (1, M('Sensor bracket', 'Yes: 2L axle in two cross holes', PRE, p(1, '32140', 'Base part'), p(1, '2780', 'Free end goes into the track frame; the frame brace\'s long pin takes the second hole'),
                      p(1, '32062', 'Cross holes in beam and brick'), p(1, '32064b', 'On the axle'), p(1, '3020', 'Studs, on the brick'))),
                p(1, '26912', 'Studs, on the bracket plate'),
                (1, M('Cable post', 'Yes', PRE, p(1, '3008', 'Base part'), p(3, '3460', 'Studs, stacked on the brick'))),
                p(2, '3020', 'Studs, on the post; close over the cable'))
ARM = lambda: (p(1, '32009', 'Base part, cross holes at both ends'), p(1, '99008', '4L axle with round middle: into the motor, through the beam'),
               p(1, '3708', 'Cross axle to the robot\'s centre line'))
HOOK = lambda: M('Hook tool', 'Yes', PRE, *ARM(), p(1, '6536', 'On the cross axle'), p(1, '6558', 'Hook peg, in the cross block'))
GRIPT = lambda: M('Gripper tool', 'Yes', PRE, *ARM(), p(1, '32064b', 'On the cross axle'), p(1, '3020', 'Studs, under the brick; clutches onto bricks'))
ROBOTS = {'Builder': M('Builder robot', '', '', p(1, '26910', 'Core; batteries and program go in first'), (2, TRACK()), (1, MOTORKIT()), (1, SENSORKIT()), (1, GRIPT())),
          'Tug': M('Tug robot', '', '', p(1, '26910', 'Core; batteries and program go in first'), (2, TRACK()), (1, MOTORKIT()), (1, EYE()), (1, HOOK()))}

def flat(robot):
    """rows: level, kind, name, part, qty per parent, total per robot, parent row index, how / holds, where"""
    rows = []
    def walk(node, lev, q, tot, par):
        me = len(rows); rows.append(dict(level=lev, kind='Module' if lev else 'Robot', name=node['name'], part='', qty=q, total=tot, parent=par,
                                         note=node['holds'], where=node['where']))
        for k in node['kids']:
            if len(k) == 3:
                rows.append(dict(level=lev + 1, kind='Part', name=NAMES[k[1]], part=k[1], qty=k[0], total=tot*k[0], parent=me, note=k[2], where=''))
            else: walk(k[1], lev + 1, k[0], tot*k[0], me)
        rows[me]['last'] = len(rows) - 1
    walk(ROBOTS[robot], 0, 1, 1, None); return rows

def model_counts(robot):
    """part counts from the 3D models."""
    if not os.path.exists('/home/claude/ldraw/lib/complete/ldraw/LDConfig.ldr') and 'ldr' not in sys.modules:
        L = types.ModuleType('ldr'); L.part = lambda n: dict(tris=np.zeros((1, 3, 3)), snaps=[], title=n, cols=np.zeros(1)); sys.modules['ldr'] = L
    import asm2, periph, worker2, lowmods, shoulder
    P = asm2.P; P.clear(); I = np.eye(4)
    worker2.build(M0=I, tag='r', body='r', P=P, modules={'core', 'trackL', 'trackR'})
    periph.kit('A', 'motor', periph.M0REF_INV, 'r')
    if robot == 'Builder': periph.kit('B', 'sensor', periph.M0REF_INV, 'r')
    else: lowmods.eye_on_unit(I, 'r')
    shoulder.tool(I, 0.0, 'grip' if robot == 'Builder' else 'hook', body='r')
    return collections.Counter(q['part'] for q in P if not q['part'].startswith('~') and q['part'] != '23816a')

def check():
    for r in ROBOTS:
        c = collections.Counter()
        for x in flat(r):
            if x['kind'] == 'Part': c[x['part']] += x['total']
        m = model_counts(r); assert c == m, (r, 'BOM - model', c - m, 'model - BOM', m - c)
        print(f'{r}: {sum(c.values())} parts, {len(c)} different; BOM = 3D model')

if __name__ == '__main__':
    check()
    if len(sys.argv) > 1:
        with open(sys.argv[1], 'w', newline='') as f:
            w = csv.writer(f); w.writerow(['robot', 'level', 'kind', 'item', 'part', 'qty', 'total_per_robot', 'joint_or_stability', 'made'])
            for r in ROBOTS:
                for x in flat(r): w.writerow([r, x['level'], x['kind'], x['name'], x['part'], x['qty'], x['total'], x['note'], x['where']])
