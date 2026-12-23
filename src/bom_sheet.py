"""Writes the BOM workbook (tree, modules, parts, build order, joint problems) from bom.py. usage: python3 bom_sheet.py OUT.xlsx"""
import sys, bom
from openpyxl import Workbook
from openpyxl.styles import Font, PatternFill, Alignment
CODE = {'Track unit': 'TU', 'Track frame': 'FR', 'Drive set': 'DS', 'Shoulder brick': 'SP', 'Shoulder base': 'SB', 'Cable clamp': 'CC', 'Motor kit': 'MK',
        'Sensor kit': 'SK', 'Floor-sensor module': 'FS', 'Sensor bracket': 'BR', 'Cable post': 'CP', 'Hook module': 'HM', 'Side link': 'SL', 'Hook arm': 'HA'}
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
 ('FR', 'Push the 9L foot beam onto the lower pin and set it square', 'Straight in', 'Friction pin'),
 ('DS', 'Set three sprockets on the table and snap on 33 links while they turn', 'Straight in, per link', 'Snap'),
 ('DS', 'Tilt in link 34, hook it, swing it flat', 'Tilted path', 'Snap'),
 ('TU', 'Push the 6L drive axle and both 4L idler axles through the frame', 'Straight in', 'Loose fit'),
 ('TU', 'Push the whole drive set onto the three axles at once', 'Straight in', 'Axle fit'),
 ('SP', 'Press three friction pins into the 1x8 Technic brick', 'Straight in', 'Friction pins'),
 ('SB', 'Press on the 1x8 plate, then the 2x8 plate', 'Straight down', 'Studs'),
 ('CC', 'Stand two 1x2 bricks in a fixture and press the 2x4 plate across', 'Straight down', 'Studs'),
 ('MK', 'Press the Boost motor onto the shoulder base', 'Straight down', 'Studs'),
 ('MK', 'Press the 4x8 cable tray onto the motor', 'Straight down', 'Studs'),
 ('MK', 'Lay the cable on the tray in one fold; put the plug in its holder', 'Cable handling', 'None until clamped'),
 ('MK', 'Press two cable clamps over the cable', 'Straight down', 'Studs'),
 ('SK', 'Press the 2x4 brick, then the sensor, then the tray onto the shoulder base', 'Straight down', 'Studs'),
 ('SK', 'Lay the cable, then press on two cable clamps', 'Cable handling, then down', 'Studs'),
 ('BR', 'Press two friction pins and the axle pin into the bent beam', 'Straight in', 'Friction pins, axle fit'),
 ('BR', 'Push the 1x2 Technic brick onto the axle pin, then press on the 2x4 plate', 'In, then down', 'Pin, studs'),
 ('CP', 'Stack three 1x8 plates on the 1x8 brick', 'Straight down', 'Studs'),
 ('FS', 'Press the sensor and the cable post onto the bracket', 'Straight down', 'Studs'),
 ('FS', 'Fold the cable beside the post; close it with two 2x4 plates', 'Cable handling, then down', 'Studs'),
 ('SL', 'Press a friction pin into each end of the 7L beam', 'Straight in', 'Friction pins'),
 ('HA', 'Push the 7L axle through the cross block and the end of the 15L beam', 'Straight in', 'Axle fit, loose fit'),
 ('HA', 'Press the hook peg into the cross block; push the 4L motor axle through the beam', 'Two directions', 'Friction pin, loose fit'),
 ('HM', 'Push two side links into the shoulder brick, then the motor onto the links', 'Straight in', 'Friction pins'),
 ('HM', 'Push the hook arm into the motor output', 'Straight in', 'Axle fit'),
 ('HM', 'Lead the cable to the front; put the plug in its holder', 'Cable handling', 'None until plugged'),
 ('Builder', 'Load the hub with batteries and its program, lay it on the pallet', 'Placed', 'None'),
 ('Builder', 'Push motor kit and sensor kit onto the shoulders; plugs go in with them', 'Sideways', 'Friction pins, plugs'),
 ('Builder', 'Push on both track units', 'Sideways', 'Friction pin, axle fit'),
 ('Builder', 'Stand the robot up', 'Swing', 'None'),
 ('Tug', 'Load the hub with batteries and its program, lay it on the pallet', 'Placed', 'None'),
 ('Tug', 'Pin the floor-sensor module to the right track unit', 'Sideways', 'Friction pins'),
 ('Tug', 'Push on both track units; the sensor plug goes in with the right one', 'Sideways', 'Friction pin, axle fit, plug'),
 ('Tug', 'Stand the robot up and drive it to the shoulder station', 'Swing', 'None'),
 ('Tug', 'Push on the hook module with its plug', 'Sideways', 'Friction pins, plug')]
ON = {'FR', 'TU', 'Builder', 'Tug'}
def station(m, act):
    if 'batteries' in act or 'Pin the floor' in act or m not in ON | {'DS'}: return 'To design'
    return 'To design (motion found)' if 'link 34' in act else 'On the line today'
wo = sheet('Build order', ['Step', 'Makes', 'What happens', 'Motion', 'Joint', 'Station'], [7, 10, 56, 24, 24, 24])
for i, (m, act, mot, j) in enumerate(STEPS): wo.append([i + 1, m, act, mot, j, station(m, act)])
wrap(wo)
# ---- problems
PR = [('Builder', 'Has no tool: nothing is attached to the output of its motor kit', 'It cannot pick up or place anything', 'Design a gripper module for the motor kit'),
 ('HA', 'The motor axle and the cross axle sit in round holes of the 15L beam', 'The motor turns but the hook does not lift; the cross axle can also slide out', 'Use levers with axle holes at both ends'),
 ('BR', 'The sensor hangs on one frictionless axle pin', 'The sensor can tip forward', 'Use friction axle pin 43093 and add a second fixing point'),
 ('HM', 'Two parallel links with one pin at each end hold the motor', 'The motor and hook can sag; only pin friction resists', 'Add a diagonal, or a bent beam with two pins in the brick'),
 ('FR', 'The foot beam sits on one pin in each track', 'The body can rock forward and back over its tracks; the chain does not stop it', 'Spread the joint over two pins'),
 ('TU', 'Nothing stops the idler axles from sliding out', 'Front and rear sprockets can walk off', 'Use a longer axle with a half bush on each side of the beam'),
 ('MK, SK, FS, HM', 'Four modules have a loose 25 cm cable', 'Laying a soft cable is the hardest step for a machine', 'Design one cable station and use the same fold everywhere')]
wx = sheet('To fix', ['Where', 'What I found', 'What it causes', 'Suggested fix'], [16, 46, 44, 46])
for x in PR: wx.append(x)
wrap(wx)
if __name__ == '__main__': wb.save(sys.argv[1])
