"""Writes the BOM workbook (tree, modules, parts, build order, joint problems) from bom.py. usage: python3 bom_sheet.py OUT.xlsx"""
import sys, bom
from openpyxl import Workbook
from openpyxl.styles import Font, PatternFill, Alignment
CODE = {'Track unit': 'TU', 'Track frame': 'FR', 'Drive set': 'DS', 'Shoulder brick': 'SP', 'Shoulder base': 'SB', 'Motor base': 'MB', 'Cable clamp': 'CC',
        'Motor kit': 'MK', 'Sensor kit': 'SK', 'Hook tool': 'HT', 'Gripper tool': 'GT', 'Placer arm': 'PA', 'Lifter arm': 'LA'}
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
wm = sheet('Modules', ['Module', 'Code', 'Parts each'] + [f'Per {r.lower()}' for r in bom.ROBOTS] + ['Holds together when carried?', 'Made today'], [24, 8, 8] + [9]*len(bom.ROBOTS) + [44, 36])
for n, (x, r) in sorted(seen.items(), key=lambda k: list(CODE).index(k[0])):
    wm.append([n, CODE[n], f'=BOM!D{r}/BOM!C{r}'] + [f'=SUMIFS({R("C")},{R("F")},$B{wm.max_row + 1},{R("I")},"{rb}")' for rb in bom.ROBOTS] + [x['note'], x['where']])
wrap(wm)
# ---- parts
NR = len(bom.ROBOTS); LAST = chr(66 + NR)
wp = sheet('Parts', ['Part', 'Part no.'] + [f'Per {r.lower()}' for r in bom.ROBOTS] + ['One of each'], [36, 11] + [9]*NR + [11])
tot = {}
for rb in bom.ROBOTS:
    for x in bom.flat(rb):
        if x['kind'] == 'Part': tot[x['part']] = tot.get(x['part'], 0) + x['total']
for k in sorted(tot, key=lambda k: (-tot[k], k)):
    r = wp.max_row + 1
    wp.append([bom.NAMES[k], k] + [f'=SUMIFS({R("C")},{R("F")},$B{r},{R("I")},"{rb}")' for rb in bom.ROBOTS] + [f'=SUM(C{r}:{LAST}{r})']); wp.cell(r, 2).number_format = '@'
r = wp.max_row + 1; wp.append(['Total', None] + [f'=SUM({c}2:{c}{r - 1})' for c in [chr(67 + k) for k in range(NR + 1)]])
for c in wp[r]: c.font = Font(bold=True)
# ---- build order
STEPS = [('FR', 'Hub pin into the holder of the build wagon', 'Straight in', 'Friction pin', 'Unit line, station 1'),
 ('FR', '13L upright beam onto the pin, 5L drive axle through it', 'Straight in', 'Friction pin, loose axle', 'Unit line, station 2'),
 ('FR', 'Two long pins into the upright beam', 'Straight in', 'Friction pins', 'Unit line, station 3'),
 ('FR', 'T-beam onto the two long pins', 'Straight in', 'Friction pins', 'Unit line, station 4'),
 ('FR', 'Two pins into the T-beam', 'Straight in', 'Friction pins', 'Unit line, station 5'),
 ('FR', '9L foot beam onto the two pins', 'Straight in', 'Friction pins', 'Unit line, station 6'),
 ('TU', 'Two 3L idler axles through the foot beam', 'Straight in', 'Loose fit', 'Unit line, station 7'),
 ('DS', 'Three sprockets on the table, 33 links snapped on while they turn', 'Straight in, per link', 'Snap', 'Chain station'),
 ('DS', 'Bend the free end open, push in link 34, press the end shut', 'Straight in, then a swing', 'Snap', 'Chain station'),
 ('TU', 'The whole drive set onto the three axles at once', 'Straight in', 'Axle fit', 'Unit line, station 8'),
 ('SP', 'Three friction pins into the 1x8 Technic brick', 'Straight in', 'Friction pins', 'Pin press'),
 ('CC', 'Pick up a 2x4 plate, press it onto two 1x2 bricks', 'Straight down', 'Studs', 'Kit press'),
 ('MK, SK', 'Press two clamps over the cable that lies folded on the cable tray', 'Straight down', 'Studs', 'Kit press'),
 ('MK, SK', 'Press the tray onto the motor or sensor', 'Straight down', 'Studs', 'Kit press'),
 ('MB, SB', 'Take along the plates (and the 2x4 spacer brick of the sensor kit) and the 1x8 brick, one after the other', 'Straight down', 'Studs', 'Kit press'),
 ('HT, GT', 'Double-bent beam onto the rods of the tool wagon', 'Straight in', 'Held on rods', 'Tool press'),
 ('HT, GT', '4L axle and 12L cross axle through the beam', 'Straight in', 'Axle fit', 'Tool press'),
 ('HT, GT', 'Hook beam or two gripper bricks onto the cross axle', 'Straight in', 'Axle fit', 'Tool press'),
 ('PA, LA', 'Two links onto the rods of the arm wagon, then their pins, crank, upright beam and motor axle', 'Straight in, 6 pushes', 'Friction pins, axle fit', 'Arm press'),
 ('PA, LA', 'Base beam, L-beam and their pins; last the clutch brick or the second fork beam', 'Straight in, 5 or 6 pushes', 'Friction pins', 'Arm press'),
 ('Robot', 'Hub with batteries and program arrives on its pallet', 'Placed', 'None', 'Comes from outside'),
 ('Robot', 'Motor kit and sensor kit onto the shoulders; the plugs go in with them', 'Sideways', 'Friction pins, plugs', 'Main line'),
 ('Robot', 'Both track units onto the hub', 'Sideways', 'Friction pin, axle fit', 'Main line'),
 ('Robot', 'Stand up and drive to the tool station', 'Swing', 'None', 'Main line'),
 ('Robot', 'Tool into the shoulder motor', 'Sideways', 'Axle fit', 'Tool station')]
wo = sheet('Build order', ['Step', 'Makes', 'What happens', 'Motion', 'Joint', 'Station'], [7, 10, 56, 24, 24, 24])
for i, x in enumerate(STEPS): wo.append([i + 1, *x])
wrap(wo)
# ---- open points
PR = [('All trains', 'Single parts lie in their nests when the trains arrive', 'Loading the trains is outside this factory', 'Loader robots (placer) later'),
 ('MK, SK', 'The cable comes folded and is laid loose on its tray', 'Folding a soft cable is not solved', 'Test it with a cable simulation first'),
 ('All', 'Joints are checked for geometry and rigidity, not for strength', 'Friction joints may slip under load', 'Physics test of the loaded arm and of the presses'),
 ('Placer, lifter', 'Their counterweight brick is not fitted by the line', 'Without it the lifter tips forward easily', 'Fit it at the tool station from behind')]
wx = sheet('Open points', ['Where', 'What is open', 'What it means', 'Next step'], [16, 46, 44, 46])
for x in PR: wx.append(x)
wrap(wx)
if __name__ == '__main__': wb.save(sys.argv[1])
