"""Track-unit line: builds the robot's track units (beams, pins, axles, sprockets, chain) on open build wagons and hands each
finished unit over to the waiting track wagon (asm2 carrier) by sliding it from the build wagon's stub guides onto the
track wagon's guides.

Canonical frame (as asm2, lane A side): x along the lanes, -y up, z across. A unit "at sx" sits where it would be on a core
at px = sx + 40 (robot frame -> canonical: asm2.core_M0(sx + 40)); on the track wagon (out position) it sits 56 further +z.
Build wagon: lane centre z = ZB (inner side, -z). Supply wagons: lane centre z = 260 (outer side, like the track wagon).
Every part reaches the unit by a sideways push along z; parts are brought by supply trains.
Side B is the mirror image (z -> -z), as in asm2.
"""
import numpy as np
import asm2, worker2, lcheck, dock
from asm2 import T, R, col3, add, P, Y0, LBG, DBG, BLK, WHT, RED, YEL, BLU, ORG

ZB = -80.0                       # build-wagon lane centre (canonical z)
TRH = 56.0                       # handover stroke (build stubs -> track guides)
TRS = 56.0                       # supply stroke
BEAMX = col3((0, 1, 0), (0, 0, 1), (1, 0, 0))          # liftarm along x, holes along z
BEAMY = col3((-1, 0, 0), (0, 0, 1), (0, 1, 0))         # liftarm along y (vertical), holes along z
ROTZ = R('y', 90)                                      # axle (or pin) along z
lcheck.RESTING.update({'bwag': 'rolls on the rails', 'swag': 'rolls on the rails', 'unit': 'hangs on the build stubs',
                       'hplung': 'slides in the build-wagon walls', 'splung': 'slides in the supply-wagon walls',
                       'part': 'held by the supply tooling'})

STAGES = ['pin', 'vbeam', 'tpin', 'tee', 'hpin', 'hbeam', 'axles', 'driveset']
_GROUPS = {'pin': ('_pin',), 'vbeam': ('_vbeam', '_drv_ax'), 'tpin': ('_tpin',), 'tee': ('_tee',), 'hpin': ('_hpin',), 'hbeam': ('_hbeam',),
           'axles': ('_id_ax',), 'driveset': ('_spr_', '_link')}
def unit_parts(Mu, stages, tag='u', body='unit', chain=None):
    """the unit's parts for the given stages, robot frame mapped by Mu. chain: list of link matrices (robot frame) if threading."""
    Q = []; worker2.build(M0=Mu, tag=tag, body=body, P=Q, modules={'trackL'})
    out = []
    for q in Q:
        n = q['name'][len(tag) + 4:] if False else q['name'].split('tkL', 1)[1]
        st = next((s for s, keys in _GROUPS.items() if any(n.startswith(k) for k in keys)), None)
        if st is None or st not in stages: continue
        out.append(q)
    return out

def unit_M(sx, dz=0.0): return T(0, 0, dz) @ asm2.core_M0(sx + 40)

# ---------------------------------------------------------------- column helper (stud-grid heights from the deck top -92)
def column(name, x, z, holes, top=None, body='bwag', base=-92.0, w1='3004', tb='3700', pl='3023', col=DBG):
    """1x2 column (hole centred between its studs) at (x, z) from y=base up; Technic 1x1 bricks with their hole at each height in holes (hole = top + 10)."""
    y = base; k = 0
    for h in sorted(holes, reverse=True):
        t = h - 10.0; gap = y - (t + 24)                    # space below the Technic brick
        assert gap >= -1e-6 and abs(gap % 8) < 1e-6, (name, h, gap)
        nb = int(gap // 24)
        while gap >= 24 and (gap - 24) % 8 == 0 and gap - 24 >= 0 and nb > 0:
            add(f'{name}_b{k}', w1, col, T(x, y - 24, z), body); y -= 24; gap -= 24; k += 1; nb -= 1
        while gap > 0: add(f'{name}_p{k}', pl, col, T(x, y - 8, z), body); y -= 8; gap -= 8; k += 1
        add(f'{name}_t{k}', tb, YEL, T(x, y - 24, z), body); y -= 24; k += 1
    if top is not None:
        while y - 24 >= top - 1e-6: add(f'{name}_b{k}', w1, col, T(x, y - 24, z), body); y -= 24; k += 1
        while y - 8 >= top - 1e-6: add(f'{name}_p{k}', pl, col, T(x, y - 8, z), body); y -= 8; k += 1
    return y

# ---------------------------------------------------------------- build wagon
def build_wagon(sx, eh=0.0, body='bwag', pb='hplung'):
    """eh: handover plunger travel (0 = back, TRH = unit pushed onto the track wagon's guides)."""
    a = lambda n, p, c, M, b=body: add(f'bw_{n}', p, c, M, b)
    for z in (-80, 40): a(f'deck{z}', '3027', LBG, T(sx, -92, z))
    for x in (-140, 140): a(f'tie{x}', '3832', DBG, T(sx + x, -100, -40) @ R('y', 90))      # 2x10 across both deck plates
    for zw in (-130, -90):
        for x in (-140, 140):
            y = -100.0
            for k in range(4): a(f'col{zw}_{x}_{k}', '3004', DBG if k % 2 else ORG, T(sx + x, y - 24*(k + 1), zw));
            y -= 96
            if x == -140: a(f'colt{zw}_{x}', '3700', YEL, T(sx + x, y - 24, zw))         # hole at -210 (hbeam stop rod)
            else: a(f'colt{zw}_{x}', '3004', DBG, T(sx + x, y - 24, zw))
            y -= 24
            for k in range(2): a(f'colp{zw}_{x}_{k}', '3023', DBG, T(sx + x, y - 8*(k + 1), zw))
        a(f'bar{zw}', '3703', ORG, T(sx, -260, zw))                                       # holes at y Y0, x sx-140 .. sx+140
        for k in range(2): a(f'barp{zw}_{k}', '3023', DBG, T(sx - 140, -268 - 8*k, zw))
        a(f'bart{zw}', '3700', YEL, T(sx - 140, -300, zw))                                # hole at -290 (hbeam stop rod)
    for i, dx in enumerate((0, 80)):                                                       # stub guides, tips at z 82
        a(f'stub{i}', '3708', LBG, T(sx + dx, Y0, -38) @ ROTZ)
        for z in (-115, -105): a(f'sb{i}_{z}', '32123a', YEL, T(sx + dx, Y0, z))
        for z in (-60, -20, 20): a(f'st{i}_{z}', '75535', LBG, T(sx + dx, Y0, z) @ ROTZ)            # tubes: the push goes from the holder straight into the bar
    a('holder', '32017', DBG, T(sx + 40, Y0, 55) @ BEAMX)                                  # thin 5L: the hub pin's inner half slides in it (hole sx+60), its end does not click in
    for i, dx in enumerate((0, 80)): a(f'sbh{i}', '32123a', YEL, T(sx + dx, Y0, 45))
    # handover plungers: pads on the vbeam's inner face (sx-40, sx-140), axle tip on the hub pin's inner end (sx+60)
    f = lambda n, p, c, M: a(n, p, c, M, pb)
    for dx in (-40, -140):
        f(f'hp{dx}', '50451', BLK, T(sx + dx, Y0, -100 + eh) @ ROTZ)                     # -260 .. 60
        f(f'hpad{dx}', '32123a', RED, T(sx + dx, Y0, 55 + eh))
    f('hp60', '50451', BLK, T(sx + 60, Y0, -120 + eh) @ ROTZ)                              # -280 .. 40
    f('hyoke', '32278', RED, T(sx - 40, Y0, -226 + eh) @ BEAMX)                            # 15L: holes sx-180 .. sx+100
    for dx in (-40, -140, 60):
        for z in (-211, -241): f(f'hyb{dx}_{z}', '32123a', YEL, T(sx + dx, Y0, z + eh))

    dock.spacer_block(sx, body)
    dock.ret_band(sx, eh, 'bw', (-40, Y0), -52, -260, -1, body, pb, zf=-130.0, id='85545'); dock.stop_bush(sx, eh, 'bw', (-40, Y0), -75, pb)

TR_LONG = {'pin': 108.0, 'vbeam': 108.0, 'tpin': 90.0, 'tee': 90.0, 'hpin': 70.0, 'hbeam': 70.0}       # these tools stand 60 .. 82 deep: pulled back far enough for the finished chain to pass
def trs(stage): return TR_LONG.get(stage, TRS)
# ---------------------------------------------------------------- supply wagons (lane centre z 260, push towards -z)
def supply_base(sx, name, body='swag'):
    add(f'{name}_deck', '3027', LBG, T(sx, -92, 260), body)

WALLB = '3703'                                      # Technic 1x16 all the way down: a robot can only carry bricks with holes (site_wagon.py)
def wall_holes(sx, name, pts, body='swag', zs=(250, 310)):
    """two walls (z 250, 310) of 1x16 bricks centred at sx-20; Technic 1x16 layers (holes sx-160 .. sx+120) at the plunger heights."""
    hs = sorted({y for _, y in pts}, reverse=True); xc = sx - 20
    for z in zs:
        y = -92.0; k = 0
        for h in hs:
            t = h - 10.0; gap = y - (t + 24)
            assert gap >= -1e-6 and abs(gap % 8) < 1e-6, (name, h, gap)
            while gap >= 24 and (gap - 24) % 8 == 0:
                add(f'{name}_w{z}_{k}', WALLB, DBG if k % 2 else LBG, T(xc, y - 24, z), body); y -= 24; gap -= 24; k += 1
            while gap > 0:
                for dx in (-80, 80): add(f'{name}_w{z}_{k}_{dx}', '3460', DBG, T(xc + dx, y - 8, z), body)
                y -= 8; gap -= 8; k += 1
            add(f'{name}_w{z}_{k}', '3703', YEL, T(xc, y - 24, z), body); y -= 24; k += 1

# friction pins go on first, their beam after them: a thin beam holds the pins by 10 of the 20 that stick out and pushes on their collars, so they stay
def supply_pin(sx, e, body='swag', pb='splung'):
    """hub pin into the build wagon's holder"""
    n = 'sp0'; supply_base(sx, n, body); wall_holes(sx, n, [(-20, Y0), (100, Y0), (40, Y0)], body)
    f = lambda nn, p, c, M: add(f'{n}_{nn}', p, c, M, pb)
    f('hold', '32065', RED, T(sx + 40, Y0, 65 + e) @ BEAMX)                                # thin 7L: cross holes at both ends on the rod tips, the build stubs pass its round holes
    for dx in (-20, 100):
        f(f'pl{dx}', '50451', BLK, T(sx + dx, Y0, 220 + e) @ ROTZ)                         # 60 .. 380
        for z in (75, 345, 375): f(f'pb{dx}_{z}', '32123a', YEL, T(sx + dx, Y0, z + e))
    f('yoke', '32524', RED, T(sx + 40, Y0, 360 + e) @ BEAMX)
    f('push', '4519', BLK, T(sx + 40, Y0, 370 + e) @ ROTZ)                                 # 340 .. 400: contact for the pusher
    f('pu1', '32123a', YEL, T(sx + 40, Y0, 345 + e)); f('pu2', '3713', YEL, T(sx + 40, Y0, 380 + e)); f('pu3', '32123a', YEL, T(sx + 40, Y0, 395 + e))
    dock.spacer(sx, n, body); dock.ret_band(sx, e, n, (-20, Y0), 95, -260, 1, body, pb, zf=310, id='85546'); dock.stop_bush(sx, e, n, (100, Y0), 235 - trs('pin'), pb)
def supply_tpin(sx, e, body='swag', pb='splung'):
    """the T-beam's two long pins into the upright beam"""
    n = 'sp2'; supply_base(sx, n, body); wall_holes(sx, n, [(-160, Y0), (-40, Y0)], body)
    f = lambda nn, p, c, M: add(f'{n}_{nn}', p, c, M, pb)
    f('hold', '32065', RED, T(sx - 100, Y0, 85 + e) @ BEAMX)                               # holes sx-160 .. sx-40, pins at sx-140, sx-120
    for dx in (-160, -40):
        f(f'pl{dx}', '50451', BLK, T(sx + dx, Y0, 240 + e) @ ROTZ)                         # 80 .. 400
        for z in (95, 355, 385): f(f'pb{dx}_{z}', '32123a', YEL, T(sx + dx, Y0, z + e))
    f('yoke', '32524', RED, T(sx - 100, Y0, 370 + e) @ BEAMX)
    f('push', '4519', BLK, T(sx - 100, Y0, 370 + e) @ ROTZ); f('puf', '32123a', YEL, T(sx - 100, Y0, 370 - 15 + e)); f('pur', '3713', YEL, T(sx - 100, Y0, 370 + 20 + e))          # contact for the pusher
    dock.spacer(sx, n, body); dock.ret_band(sx, e, n, (-40, Y0), 110, -260, -1, body, pb, zf=310, id='85546'); dock.stop_bush(sx, e, n, (-160, Y0), 235 - trs('tpin'), pb)
def supply_hpin(sx, e, body='swag', pb='splung'):
    """the foot beam's two pins into the T-beam (one above the other): the thin beam is carried by a thick one on two short axles"""
    n = 'sp4'; supply_base(sx, n, body); wall_holes(sx, n, [(-160, -290), (-160, -330)], body)
    f = lambda nn, p, c, M: add(f'{n}_{nn}', p, c, M, pb)
    f('hold', '32065', RED, T(sx - 160, Y0, 105 + e) @ BEAMY); f('carr', '40490', DBG, T(sx - 160, Y0, 130 + e) @ BEAMY)
    for y in (-190, -310):
        f(f'ca{y}', '4519', BLK, T(sx - 160, y, 130 + e) @ ROTZ)                           # 100 .. 160
        for z in (115, 145): f(f'cb{y}_{z}', '32123a', YEL, T(sx - 160, y, z + e))
    for y in (-290, -330):
        f(f'pl{y}', '50451', BLK, T(sx - 160, y, 270 + e) @ ROTZ)                          # 110 .. 430
        for z in ((115, 375, 405) if y == -330 else (115, 145, 375, 405)): f(f'pb{y}_{z}', '32123a', YEL, T(sx - 160, y, z + e))
    f('yoke', '32316', RED, T(sx - 160, -290, 390 + e) @ BEAMY)                          # 5L: its lower end is in the pusher's face band

    f('push', '4519', BLK, T(sx - 160, Y0, 390 + e) @ ROTZ); f('puf', '32123a', YEL, T(sx - 160, Y0, 390 - 15 + e)); f('pur', '3713', YEL, T(sx - 160, Y0, 390 + 20 + e))          # contact for the pusher
    dock.spacer(sx, n, body); dock.ret_band(sx, e, n, (-160, -330), 150, -340, 1, body, pb, zf=310, id='85545'); dock.stop_bush(sx, e, n, (-160, -290), 235 - trs('hpin'), pb)
def supply_vbeam(sx, e, body='swag', pb='splung'):
    """upright beam with the hub pin, and the drive axle: its outer end sits 20 deep in a round hole, a coaxial rod end to end behind it
    (the axle has to go on first: once the T-beam and the foot beam stand out, the unit could not drive past it any more)."""
    n = 'sp1'; supply_base(sx, n, body); wall_holes(sx, n, [(40, Y0), (-60, Y0), (-100, Y0)], body, zs=(290, 310))
    f = lambda nn, p, c, M: add(f'{n}_{nn}', p, c, M, pb)
    for dx in (40, -60):
        f(f'pl{dx}', '50451', BLK, T(sx + dx, Y0, 222 + e) @ ROTZ)                         # tip 62
        f(f'pad{dx}', '32123a', RED, T(sx + dx, Y0, 85 + e))
        for z in (355, 385): f(f'yb{dx}_{z}', '32123a', YEL, T(sx + dx, Y0, z + e))
    f('sleeve', '32523', DBG, T(sx - 80, Y0, 133 + e) @ BEAMX)                             # 3L: holes sx-100 (axle), sx-80, sx-60 (plunger)
    for z in (118, 148): f(f'slb{z}', '32123a', YEL, T(sx - 60, Y0, z + e))
    f('pc', '3708', BLK, T(sx - 100, Y0, 263 + e) @ ROTZ); f('pcb', '32123a', YEL, T(sx - 100, Y0, 148 + e))       # 143 .. 383
    f('yb-100', '32123a', YEL, T(sx - 100, Y0, 355 + e))                                    # pushed by the yoke, taken back by the sleeve
    f('yoke', '40490', RED, T(sx - 40, Y0, 370 + e) @ BEAMX)                               # 9L: sx-120 .. sx+40

    f('push', '4519', BLK, T(sx - 20, Y0, 370 + e) @ ROTZ); f('puf', '32123a', YEL, T(sx - 20, Y0, 370 - 15 + e)); f('pur', '3713', YEL, T(sx - 20, Y0, 370 + 20 + e))          # contact for the pusher
    dock.spacer(sx, n, body, zw=280); dock.ret_band(sx, e, n, (40, Y0), 100, -260, -1, body, pb, zf=310, id='85546'); dock.stop_bush(sx, e, n, (40, Y0), 275 - trs('vbeam'), pb)
def supply_tee(sx, e, body='swag', pb='splung'):
    """T-beam with its two pins: a second T on two rods is the tool; two short axles through its crossbar enter the free holes of the part."""
    n = 'sp3'; supply_base(sx, n, body)
    wall_holes(sx, n, [(-160, Y0), (-120, Y0), (-40, Y0)], body)
    f = lambda nn, p, c, M: add(f'{n}_{nn}', p, c, M, pb)
    f('tool', '60484', RED, T(sx - 120, Y0, 130 + e) @ TOOLT)                              # holes x sx-160 (crossbar) .. sx-120, z 120 .. 140
    for x in (-160, -120):
        f(f'pl{x}', '50451', BLK, T(sx + x, Y0, (260 if x < -130 else 280) + e) @ ROTZ)     # tips 100 / 120 (behind the pin's tail)
        f(f'pb{x}', '32123a', YEL, T(sx + x, Y0, 145 + e))
        for z in (355, 385): f(f'yb{x}_{z}', '32123a', YEL, T(sx + x, Y0, z + e))
    for y in (-230, -270):
        f(f'tip{y}', '4519', BLK, T(sx - 160, y, 115 + e) @ ROTZ)                          # 85 .. 145: 15 deep in the part
        f(f'tb{y}', '32123a', YEL, T(sx - 160, y, 145 + e))
    for y in (-230, Y0, -270): f(f'tpad{y}', '3713', RED, T(sx - 160, y, 110 + e))         # full bushes: push the part's crossbar
    f('pl-40', '50451', BLK, T(sx - 40, Y0, 240 + e) @ ROTZ)                               # 80 .. 400: guides the yoke's free end, carries the band's pin
    for z in (355, 385): f(f'yb-40_{z}', '32123a', YEL, T(sx - 40, Y0, z + e))
    f('yoke', '32524', RED, T(sx - 100, Y0, 370 + e) @ BEAMX)                             # 7L: sx-160 .. sx-40, pushed at sx-80
    f('push', '4519', BLK, T(sx - 80, Y0, 370 + e) @ ROTZ); f('puf', '32123a', YEL, T(sx - 80, Y0, 370 - 15 + e)); f('pur', '3713', YEL, T(sx - 80, Y0, 370 + 20 + e))          # contact for the pusher
    dock.spacer(sx, n, body); dock.ret_band(sx, e, n, (-40, Y0), 105, -260, 1, body, pb, zf=310, id='85546'); dock.stop_bush(sx, e, n, (-40, Y0), 235 - trs('tee'), pb)
TOOLT = np.array([[0, 0, -1, 0], [1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1.0]])            # 60484 with the stem along +x, crossbar upright at x -40

def supply_hbeam(sx, e, body='swag', pb='splung'):
    n = 'sp5'; supply_base(sx, n, body)
    wall_holes(sx, n, [(-160, -290), (-160, -330)], body)
    f = lambda nn, p, c, M: add(f'{n}_{nn}', p, c, M, pb)
    for y in (-290, -330):
        f(f'pl{y}', '50451', BLK, T(sx - 160, y, 262 + e) @ ROTZ)                          # tip 102
        f(f'pad{y}', '32123a', RED, T(sx - 160, y, 125 + e))
        for z in (375, 405): f(f'yb{y}_{z}', '32123a', YEL, T(sx - 160, y, z + e))
    f('yoke', '32316', RED, T(sx - 160, -290, 390 + e) @ BEAMY)                           # 5L: -330 .. -250 (lower end in the pusher face band)

    f('push', '4519', BLK, T(sx - 160, Y0, 390 + e) @ ROTZ); f('puf', '32123a', YEL, T(sx - 160, Y0, 390 - 15 + e)); f('pur', '3713', YEL, T(sx - 160, Y0, 390 + 20 + e))          # contact for the pusher
    dock.spacer(sx, n, body); dock.ret_band(sx, e, n, (-160, -330), 145, -340, 1, body, pb, zf=310, id='85545'); dock.stop_bush(sx, e, n, (-160, -290), 235 - trs('hbeam'), pb)
def supply_axles(sx, e, body='swag', pb='splung'):
    """each idler axle's outer end sits in a round-hole sleeve (9L beam), end to end with a coaxial plunger tip in the same hole; two tie
    plungers clamp the sleeve (bushes both sides), so it goes out and comes back with the yoke. Round holes: the axles stay put."""
    n = 'sp6'; supply_base(sx, n, body)
    coax = [(-160, -330), (-160, -170)]; ties = [(-160, -290), (-160, -210)]
    wall_holes(sx, n, coax + ties, body)
    f = lambda nn, p, c, M: add(f'{n}_{nn}', p, c, M, pb)
    for x, y in coax:
        f(f'pc{x}_{y}', '3708', BLK, T(sx + x, y, 267 + e) @ ROTZ)                         # 147 .. 387 (tip inside the sleeve hole)
        if y == -170: f(f'pcb{x}_{y}', '32123a', YEL, T(sx + x, y, 162 + e))               # (the band's block sits there on the other one)
    for x, y in ties:
        f(f'pt{x}_{y}', '3708', BLK, T(sx + x, y, 241 + e) @ ROTZ)                         # 121 .. 361 (clears the neighbour pusher's rail)
        for z in (132, 162): f(f'ptb{x}_{y}_{z}', '32123a', YEL, T(sx + x, y, z + e))
    f('sleeveI', '40490', DBG, T(sx - 160, -250, 147 + e) @ BEAMY)                         # 9L vertical: holes -330 .. -170
    f('yokeI', '40490', RED, T(sx - 160, -250, 340 + e) @ BEAMY)
    f('yokeD', '32316', RED, T(sx - 120, Y0, 360 + e) @ BEAMX)                             # 5L behind: sx-160 .. sx-80
    f('ypin', '2780', BLK, T(sx - 160, Y0, 350 + e) @ ROTZ)
    for x, y in coax + ties:
        for z in (325, 355): f(f'yb{x}_{y}_{z}', '32123a', YEL, T(sx + x, y, z + e))
    f('push', '3705', BLK, T(sx - 140, Y0, 380 + e) @ ROTZ)                                # contact for the pusher: 340 .. 420
    for z in (345, 375, 415): f(f'ybD_{z}', '32123a', YEL, T(sx - 140, Y0, z + e))
    f('ybD_f', '3713', YEL, T(sx - 140, Y0, 395 + e))

    dock.spacer(sx, n, body); dock.ret_band(sx, e, n, (-160, -330), 167, -340, 1, body, pb, zf=310, id='85545'); dock.stop_bush(sx, e, n, (-160, -290), 235 - trs('axles'), pb)
def supply_sprockets(sx, e, body='swag', pb='splung', name='sp7'):
    """drive set: the three sprockets with the closed chain already round them (prefab from the chain station), sitting on
    fixed coaxial guides (tips 15 .. 19 LDU off the axle ends: the 20 wide sprockets bridge the gap). Round-hole 2L pads inside the chain loop, pinned to a frame
    behind it, push the set off the guides onto the axles; one plunger moves the frame (bushes both sides)."""
    n = name; supply_base(sx, n, body)
    G = [(-160, -330), (-160, -170), (-100, Y0)]
    wall_holes(sx, n, G + [(-140, Y0)], body, zs=(290, 310))
    for x, y in G:
        add(f'{n}_g{x}_{y}', '3737', LBG, T(sx + x, y, 262) @ ROTZ, body)                    # 10L: tip 162 .. 362
        for z in (275, 325): add(f'{n}_gb{x}_{y}_{z}', '32123a', YEL, T(sx + x, y, z), body)
    f = lambda nn, p, c, M: add(f'{n}_{nn}', p, c, M, pb)
    f('padU', '43857', DBG, T(sx - 160, -320, 156 + e) @ BEAMY)                            # holes -330 (guide), -310 (pin)
    f('padL', '43857', DBG, T(sx - 160, -180, 156 + e) @ BEAMY)                            # holes -190 (pin), -170 (guide)
    f('padD', '43857', DBG, T(sx - 110, Y0, 156 + e) @ BEAMX)                              # holes sx-120 (pin), sx-100 (guide)
    f('frV', '40490', RED, T(sx - 160, -250, 176 + e) @ BEAMY)                             # 9L: -330 .. -170
    f('frH', '32316', RED, T(sx - 120, Y0, 196 + e) @ BEAMX)                               # 5L: sx-160 .. sx-80
    for y in (-310, -190): f(f'pp{y}', '2780', BLK, T(sx - 160, y, 166 + e) @ ROTZ)
    f('ppVH', '2780', BLK, T(sx - 160, Y0, 186 + e) @ ROTZ)
    f('ppD', '6558', BLK, T(sx - 120, Y0, 176 + e) @ ROTZ)
    f('pl', '23948', BLK, T(sx - 140, Y0, 286 + e) @ ROTZ)                                 # 11L: 176 .. 396
    for z in (181, 211, 365): f(f'plb{z}', '32123a', YEL, T(sx - 140, Y0, z + e))
    f('plj', '59443', LBG, T(sx - 140, Y0, 400 + e))                                       # contact for the pusher: 380 .. 420
    dock.spacer(sx, n, body, zw=280); dock.ret_beam(sx, e, n, body, pb)

SUPPLY = {'pin': supply_pin, 'tpin': supply_tpin, 'hpin': supply_hpin, 'vbeam': supply_vbeam, 'tee': supply_tee, 'hbeam': supply_hbeam, 'axles': supply_axles, 'driveset': supply_sprockets}
def station_state(sx, stage, e, unit_body='unit'):
    """build wagon at sx with all stages before `stage` done, the stage's parts e out on the supply wagon."""
    k = STAGES.index(stage)
    for q in unit_parts(unit_M(sx), STAGES[:k], body=unit_body): P.append(q)
    for q in unit_parts(unit_M(sx, e), [stage], tag='p', body='part' if e > 0 else unit_body):
        if e > 0:
            q['body'] = 'part_' + ('dset' if stage == 'driveset' else q['name']); lcheck.RESTING[q['body']] = 'held by the supply tooling'
        P.append(q)
    build_wagon(sx)
    SUPPLY[stage](sx, e)

def handover_state(sx, eh, unit_body='unit'):
    """finished unit slid eh along +z from the build stubs towards the track wagon (asm2 carrier, plungers out)."""
    for q in unit_parts(unit_M(sx, eh), STAGES, body=unit_body): P.append(q)
    build_wagon(sx, eh)
    asm2.carrier('A', sx, asm2.TR)

def station_test(sx, stage, e, theta, XM, ZM, rc=60):
    station_state(sx, stage, e)
    asm2.pusher('A', theta, XM=XM, ZM=ZM, tag='T', rc=rc)
