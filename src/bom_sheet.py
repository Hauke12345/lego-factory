"""Writes the BOM workbook (tree, modules, parts, build order, joint problems) from bom.py. usage: python3 bom_sheet.py OUT.xlsx"""
import sys, bom
from openpyxl import Workbook
from openpyxl.styles import Font, PatternFill, Alignment
CODE = {'Track unit': 'TU', 'Track frame': 'FR', 'Drive set': 'DS', 'Shoulder brick': 'SP', 'Shoulder base': 'SB', 'Cable clamp': 'CC', 'Motor kit': 'MK',
        'Sensor kit': 'SK', 'Floor-sensor module': 'FS', 'Sensor bracket': 'BR', 'Cable post': 'CP', 'Brace': 'BC', 'Motor base': 'MB', 'Hook tool': 'HT', 'Gripper tool': 'GT'}
FILL = {0: 'BFD3EA', 1: 'DCE8F5', 2: 'EDF3FA', 3: 'F6F9FC'}
wb = Workbook(); fill = lambda h: PatternFill('solid', fgColor=h)
def sheet(name, head, widths, first=False):
    ws = wb.active if first else wb.create_sheet(); ws.title = name; ws.append(head)
    for i, w in enumerate(widths):
        ws.column_dimensions[chr(65 + i)].width = w; c = ws.cell(1, i + 1); c.fill = fill('E3E3E3'); c.font = Font(bold=True); c.alignment = Alignment(wrap_text=True, vertical='top')
    ws.freeze_panes = 'A2'; return ws
def wrap(ws):
    for r in ws.iter_rows(min_row=2):
        for c in r: c.alignment = Alignment(wrap_text=True, vertical='top')
# ---- tree
ws = sheet('BOM', ['Item', 'Qty', 'Total per robot', 'Parts inside', 'Type', 'Code or part no.', 'How it joins / holds together', 'Made today', 'Robot'],
           [38, 7, 10, 9, 10, 12, 50, 34, 10], True)
r0 = 2; seen = {}
for rb in bom.ROBOTS:
    F = bom.flat(rb)
    for i, x in enumerate(F):
        r = r0 + i; mod = x['kind'] != 'Part'; code = x['part'] or CODE.get(x['name'], '')
        ws.append(['\u2003'*x['level'] + x['name'], x['qty'], x['qty'] if x['parent'] is None else f'=B{r}*C{r0 + x["parent"]}',
                   f'=SUMIFS(C{r}:C{r0 + x["last"]},E{r}:E{r0 + x["last"]},"Part")' if mod else None, x['kind'], code, x['note'] or None, x['where'] or None, rb])
        ws.cell(r, 6).number_format = '@'
        for c in ws[r]:
            c.alignment = Alignment(wrap_text=c.column in (7, 8), vertical='top', horizontal='right' if c.column in (2, 3, 4) else 'left')
            if mod: c.fill = fill(FILL[x['level']]); c.font = Font(bold=x['level'] < 2)
        if x['level'] >= 2: ws.row_dimensions[r].outlineLevel = x['level'] - 1
        if mod and x['level']: seen.setdefault(x['name'], (x, r))
    r0 += len(F)
ws.sheet_properties.outlinePr.summaryBelow = False
N = r0 - 1; R = lambda c: f'BOM!${c}$2:${c}${N}'
# ---- modules
wm = sheet('Modules', ['Module', 'Code', 'Parts each', 'Per builder', 'Per tug', 'Holds together when carried?', 'Made today'], [24, 8, 8, 9, 8, 44, 36])
for n, (x, r) in sorted(seen.items(), key=lambda k: list(CODE).index(k[0])):
    wm.append([n, CODE[n], f'=BOM!D{r}/BOM!C{r}'] + [f'=SUMIFS({R("C")},{R("F")},$B{wm.max_row + 1},{R("I")},"{rb}")' for rb in bom.ROBOTS] + [x['note'], x['where']])
wrap(wm)
# ---- parts
wp = sheet('Parts', ['Part', 'Part no.', 'Per builder', 'Per tug', 'One of each'], [36, 11, 11, 9, 11])
tot = {}
for rb in bom.ROBOTS:
    for x in bom.flat(rb):
        if x['kind'] == 'Part': tot[x['part']] = tot.get(x['part'], 0) + x['total']
for k in sorted(tot, key=lambda k: (-tot[k], k)):
    r = wp.max_row + 1
    wp.append([bom.NAMES[k], k] + [f'=SUMIFS({R("C")},{R("F")},$B{r},{R("I")},"{rb}")' for rb in bom.ROBOTS] + [f'=C{r}+D{r}']); wp.cell(r, 2).number_format = '@'
r = wp.max_row + 1; wp.append(['Total', None] + [f'=SUM({c}2:{c}{r - 1})' for c in 'CDE'])
for c in wp[r]: c.font = Font(bold=True)
# ---- build order
STEPS = [('FR', 'Press one friction pin into the top of the 13L beam and one into the foot', 'Straight in', 'Friction pins'),
 ('BC', 'Press two friction pins and one long pin into the 2x4 L-beam, and that onto the foot beam', 'Straight in', 'Friction pins'),
 ('FR', 'Push the braced 9L foot beam onto the upright beam', 'Straight in', 'Friction pins'),
 ('DS', 'Set three sprockets on the table and snap on 33 links while they turn', 'Straight in, per link', 'Snap'),
 ('DS', 'Bend the free end open, push in link 34, press the end shut', 'Straight in, then a swing', 'Snap'),
 ('TU', 'Push the 6L drive axle and both 4L idler axles through the frame', 'Straight in', 'Loose fit'),
 ('TU', 'Push the whole drive set onto the three axles at once', 'Straight in', 'Axle fit'),
 ('SP', 'Press three friction pins into the 1x8 Technic brick', 'Straight in', 'Friction pins'),
 ('SB', 'Press on the 1x8 plate, then the 2x8 plate (sensor kit)', 'Straight down', 'Studs'),
 ('CC', 'Stand two 1x2 bricks in a fixture and press the 2x4 plate across', 'Straight down', 'Studs'),
 ('MB', 'Press the 1x8 plate, then the 4x8 plate onto the shoulder brick (motor kit)', 'Straight down', 'Studs'),
 ('MK', 'Press the Boost motor onto the motor base', 'Straight down', 'Studs'),
 ('MK', 'Press the 4x8 cable tray onto the motor', 'Straight down', 'Studs'),
 ('MK', 'Lay the cable on the tray in one fold; put the plug in its holder', 'Cable handling', 'None until clamped'),
 ('MK', 'Press two cable clamps over the cable', 'Straight down', 'Studs'),
 ('SK', 'Press the 2x4 brick, then the sensor, then the tray onto the shoulder base', 'Straight down', 'Studs'),
 ('SK', 'Lay the cable, then press on two cable clamps', 'Cable handling, then down', 'Studs'),
 ('BR', 'Press a friction pin and the 2L axle into the bent beam', 'Straight in', 'Friction pin, axle fit'),
 ('BR', 'Push the 1x2 brick with cross hole onto the axle, then press on the 2x4 plate', 'In, then down', 'Axle fit, studs'),
 ('CP', 'Stack three 1x8 plates on the 1x8 brick', 'Straight down', 'Studs'),
 ('FS', 'Press the sensor and the cable post onto the bracket', 'Straight down', 'Studs'),
 ('FS', 'Fold the cable beside the post; close it with two 2x4 plates', 'Cable handling, then down', 'Studs'),
 ('HT', 'Push motor axle and 12L cross axle into the double-bent beam; add cross block and peg', 'Straight in', 'Axle fit, friction pin'),
 ('GT', 'Push motor axle and 12L cross axle into the double-bent beam; add cross-hole brick and 2x4 plate', 'In, then down', 'Axle fit, studs'),
 ('Builder', 'Load the hub with batteries and its program, lay it on the pallet', 'Placed', 'None'),
 ('Builder', 'Push motor kit and sensor kit onto the shoulders; plugs go in with them', 'Sideways', 'Friction pins, plugs'),
 ('Builder', 'Push on both track units', 'Sideways', 'Friction pin, axle fit'),
 ('Builder', 'Stand the robot up and drive it to the tool station', 'Swing', 'None'),
 ('Builder', 'Push the gripper tool into the shoulder motor', 'Sideways', 'Axle fit'),
 ('Tug', 'Load the hub with batteries and its program, lay it on the pallet', 'Placed', 'None'),
 ('Tug', 'Push the motor kit onto the left shoulder; its plug goes in with it', 'Sideways', 'Friction pins, plug'),
 ('Tug', 'Pin the floor-sensor module to the right track unit', 'Sideways', 'Friction pins'),
 ('Tug', 'Push on both track units; the sensor plug goes in with the right one', 'Sideways', 'Friction pin, axle fit, plug'),
 ('Tug', 'Stand the robot up and drive it to the tool station', 'Swing', 'None'),
 ('Tug', 'Push the hook tool into the shoulder motor', 'Sideways', 'Axle fit')]
ON = {'FR', 'TU', 'DS', 'MB', 'SB', 'Builder', 'Tug'}
def station(m, act):
    if 'batteries' in act or 'Pin the floor' in act: return 'To design'
    return 'On the line today' if m in ON or 'the Boost motor' in act or 'then the sensor' in act else 'To design'
wo = sheet('Build order', ['Step', 'Makes', 'What happens', 'Motion', 'Joint', 'Station'], [7, 10, 56, 24, 24, 24])
for i, (m, act, mot, j) in enumerate(STEPS): wo.append([i + 1, m, act, mot, j, station(m, act)])
wrap(wo)
# ---- problems
PR = [('SP, BC, BR', 'Friction pins have to be pressed into bricks and beams first', 'These small parts still arrive with their pins in place', 'One pin press for all of them'),
 ('HT, GT', 'The two tools arrive ready-made', 'The line only pushes them onto the robot', 'A small axle press'),
 ('FS', 'The floor-sensor module arrives ready-made', 'Five of its joints are studs, so the kit press could make most of it', 'Give it its own nests on the kit press'),
 ('MK, SK, FS', 'Three modules have a loose 25 cm cable', 'Laying a soft cable is the hardest step for a machine', 'Design one cable station and use the same fold everywhere'),
 ('All', 'Joints are checked for geometry and rigidity, not for strength', 'Friction joints may slip under load', 'Physics test of the loaded arm and of the presses')]
wx = sheet('To fix', ['Where', 'What I found', 'What it causes', 'Suggested fix'], [16, 46, 44, 46])
for x in PR: wx.append(x)
wrap(wx)
if __name__ == '__main__': wb.save(sys.argv[1])
