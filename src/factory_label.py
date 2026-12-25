"""Labels and flow arrows on the top view: python3 factory_label.py TOP.png OUT.png"""
import sys, numpy as np, cairocffi as C
sys.path.insert(0, '/home/claude/scripts')
import factory as F
F.network(); src = C.ImageSurface.create_from_png(sys.argv[1]); W, H0 = src.get_width(), src.get_height(); TOPM, BOT = 150, 330
S = C.ImageSurface(C.FORMAT_RGB24, W, H0 + TOPM + BOT); c = C.Context(S); k = H0/(F.ZN - F.ZS)
c.set_source_rgb(.10, .12, .15); c.paint(); c.set_source_surface(src, 0, TOPM); c.paint()
X = lambda x, z: ((F.XEAST - x)*k, (F.ZN - z)*k + TOPM)
FULL, EMPTY, ROB, WAG = (.10, .55, 1.0), (.62, .80, 1.0), (.20, .85, .35), (1.0, .62, .10)
def way(pts, col, w=9, a=.85, dash=None):
    c.set_source_rgba(*col, a); c.set_line_width(w); c.set_line_join(C.LINE_JOIN_ROUND); c.set_dash(dash or [])
    c.move_to(*X(*pts[0])); [c.line_to(*X(*p)) for p in pts[1:]]; c.stroke(); c.set_dash([])
def head(p, q, col, s=21):
    a, b = np.array(X(*p)), np.array(X(*q)); d = (b - a)/np.linalg.norm(b - a); n = np.array([-d[1], d[0]]); c.set_source_rgb(*col); c.move_to(*(a + d*s)); c.line_to(*(a - d*s*.7 + n*s*.8)); c.line_to(*(a - d*s*.7 - n*s*.8)); c.close_path(); c.fill()
def lane(n, col, rev, at=(), dash=None):
    q = F.LINES[n]; pts = [q.at(s)[0] for s in np.arange(0, q.L + 1, 60)]; way(pts, col, dash=dash)
    for u in at:
        i = int(u*(len(pts) - 2)); p, r = pts[i], pts[i + 1]; head(*((r, p) if rev else (p, r)), col)
for n in ('SAi', 'SBi', 'NAi', 'NBi', 'Ei', 'Gi', 'Wi'): lane(n, FULL, True, (.12, .75) if n[0] in 'EG' else (.75,) if n[0] == 'S' else (.4,))
for n in ('SAo', 'SBo', 'NAo', 'NBo', 'Eo', 'Go', 'Wo'): lane(n, EMPTY, False, (.12, .75) if n[0] in 'EG' else (.6,))
for n in ('PA', 'PB', 'LA', 'LB', 'TA', 'TB', 'si'): lane(n, FULL, True, (.5,) if n != 'si' else (.3, .85))
way([(F.XC, -300), (F.XC, -8890), (-9650, -8890)], ROB, 13, .75, [26, 14]); head((F.XC, -5300), (F.XC, -5400), ROB, 30); head((-9600, -8890), (-9700, -8890), ROB, 30)
way([(F.X0 - 300, F.ZW), (-2300, F.ZW)], WAG, 11, .8, [26, 14]); way([(-3500, F.ZW + 320), (-4560, F.ZW + 320), (-5500, F.ZW), (-8600, F.ZW)], WAG, 11, .8, [26, 14]); head((-1300, F.ZW), (-1400, F.ZW), WAG, 26); head((-7300, F.ZW), (-7400, F.ZW), WAG, 26); lane('Vw', WAG, False, (.45,), [26, 14]); head((-6340, -8000), (-6340, -7900), WAG, 28)
for z, w in F.INLET():
    p = X(F.XEAST, z); c.set_source_rgb(*FULL); c.move_to(p[0] + 72, p[1]); c.line_to(p[0] + 26, p[1] - 27); c.line_to(p[0] + 26, p[1] - 11); c.line_to(p[0], p[1] - 11); c.line_to(p[0], p[1] + 11); c.line_to(p[0] + 26, p[1] + 11); c.line_to(p[0] + 26, p[1] + 27); c.close_path(); c.fill()
def text(x, y, lines, size=44, col=(1, 1, 1), box=True, anchor=.5, angle=0, bold=True):
    c.save(); c.translate(x, y); c.rotate(angle); lines = [lines] if isinstance(lines, str) else lines; M = []
    for i, t in enumerate(lines): c.select_font_face('Poppins', C.FONT_SLANT_NORMAL, C.FONT_WEIGHT_BOLD if (i == 0 and bold) else C.FONT_WEIGHT_NORMAL); c.set_font_size(size if i == 0 else size*.78); M.append(c.text_extents(t)[4])
    w = max(M); h = size*1.2 + size*.98*(len(lines) - 1); x0 = -w*anchor
    if box: c.set_source_rgba(.07, .09, .12, .86); c.rectangle(x0 - 16, -h/2 - 8, w + 32, h + 16); c.fill()
    for i, t in enumerate(lines):
        c.select_font_face('Poppins', C.FONT_SLANT_NORMAL, C.FONT_WEIGHT_BOLD if (i == 0 and bold) else C.FONT_WEIGHT_NORMAL); c.set_font_size(size if i == 0 else size*.78); c.set_source_rgb(*(col if i == 0 else (.90, .92, .95))); c.move_to(x0, -h/2 + size*.98 + size*.98*i); c.show_text(t)
    c.restore()
def lab(x, z, lines, **kw): text(*X(x, z), lines, **kw)
YL = (1, .85, .35)
lab(8000, 8300, ['Loading yard', 'halls = not built yet'], col=YL); lab(8000, -8000, ['Loading yard'], col=YL)
lab(-4900, 5600, ['Track units, side A', '8 stations + chain station']); lab(-700 + 2300, -7800, ['Track units, side B'])
lab(3400, 2250, ['Kit press', 'motor + sensor'], anchor=1); lab(3400, -2250, ['Kit press', 'motor + sensor'], anchor=1)
lab(2500, 3050, ['Robot assembly line'], size=36) if False else lab(5200, 480, ['Robot assembly line'], size=40); lab(-6000, 1700, ['Tool and arm press'], size=40)
lab(-4700, -5700, ['Finished robots'], col=ROB, size=40)
lab(4500, F.ZW + 1050, ['Wagon bench'], size=40); lab(4000, F.ZW - 1130, ['Wheel station'], size=40); lab(-8500, F.ZW - 1750, ['Brick press'], size=40)
lab(-3600, -12800, ['New wagons'], col=WAG, size=40); lab(-4900, -9600, ['Bridge'], size=40)
lab(-9300, -12300, ['Building site'], col=(.65, 1, .6)); lab(-8700, -11200, ['Bricklayer'], size=40)
lab(-5200, 9700, ['Free space', 'for more stations'], col=(.8, .84, .9))
text(30, 62, 'LEGO factory: one world, one entrance', 58, box=False, anchor=0); text(30, 118, f'Top view, {(F.XEAST - F.XWEST)*.0004:.1f} x {(F.ZN - F.ZS)*.0004:.1f} m. Parts enter only on the left; nothing leaves.', 38, box=False, anchor=0, bold=False)
y0 = TOPM + H0
for i, (col, t, d) in enumerate(((FULL, 'Full trains to the stations', None), (EMPTY, 'Empty trains back to the yard', None), (ROB, 'Finished robots', [26, 14]), (WAG, 'New wagons', [26, 14]))):
    x, y = 40 + (i % 2)*W*.5, y0 + 62 + 72*(i//2); c.set_source_rgb(*col); c.set_line_width(14); c.set_dash(d or []); c.move_to(x, y); c.line_to(x + 110, y); c.stroke(); c.set_dash([]); text(x + 135, y, t, 40, box=False, anchor=0, bold=False)
text(40, y0 + 212, 'Orange track = points. Only two sets need a motor: at the tool press and at the brick press.', 36, box=False, anchor=0, bold=False)
text(40, y0 + 274, 'Dark halls stand for what is still missing: loading, and couplers for the wagons.', 36, box=False, anchor=0, bold=False)
S.write_to_png(sys.argv[2]); print(W, S.get_height())
