"""plan labels, the followed way, captions, sky: python3 one_take_post.py OUT.mp4 FRAMEDIR [step] (step 4: draft from every 4th frame)"""
import sys, os, subprocess, glob, numpy as np, cv2, cairocffi as C
sys.path.insert(0, '/home/claude/scripts')
import one_take as O, factory as F
OUT, DIR = sys.argv[1:3]; STEP = int(sys.argv[3]) if len(sys.argv) > 3 else 1; W, H = 1280, 720; FN = 'Poppins'
col = lambda h: tuple(int(h[i:i + 2], 16)/255 for i in (0, 2, 4))
AREA = {'yard': 'E2CF8C', 'units': '8FB4EE', 'kits': '9CC4AC', 'line': 'FFFFFF', 'arms': 'D99A96', 'wagons': 'DDB6EE', 'press': 'FFEC6C', 'site': '7FE07A'}
LAB = [('yard', 8900, 9300, 'Loading yard'), ('units', -2050, 6900, 'Track units'), ('units', -2050, -6700, 'Track units'), ('kits', 5000, 3000, 'Motor and sensor kits'), ('line', 900, -1700, 'Robot line'), ('arms', -5900, 1700, 'Arm press'), ('wagons', -1000, -15300, 'Wagon works'), ('press', -10900, -15000, 'Brick press'), ('site', -11300, -10300, 'Building site'), ('site', -5000, -9400, 'Bridge')]
WAY = [(-1500, 1700), (-1700, 1900), (-1700, 5300), (-1500, 5300), (-1500, 1700), (-1450, 1060), (-1220, 500), (-650, 260), (0, 60), (0, 0), (-2760, 0), (-2760, -8890), (-9300, -8890)]
CAPS = [(5.2, 10.2, 'We follow one track unit', 'from its first part until its robot drives off'), (11.2, 21.5, 'The track unit grows', 'Every station along the supply train presses on its part'), (22.5, 29.8, 'Wheels and chain', 'The chain of 34 links was closed next door, at the chain station'), (30.5, 39.0, 'Handover', 'The finished unit changes to the wagon of the robot line'),
        (42.6, 49.2, 'Meanwhile: the robot body', 'It gets a motor on one shoulder and a sensor on the other'), (50.0, 57.0, 'Our track unit goes on', 'Both sides are pressed on at the same time'), (57.8, 62.0, 'Upright', 'The robot is tipped onto its own tracks'), (62.8, 67.8, 'The arm', 'Built next door, pressed on as the last part'), (69.2, 79.0, 'Off the line', 'In the background the robot before it crosses the bridge')]
smooth = lambda x: float(np.clip(x, 0, 1)**2*(3 - 2*np.clip(x, 0, 1)))
def show(tau, a, b, f=.5): return smooth((tau - a)/f)*smooth((b - tau)/f)
def text(c, x, y, t, size, col=(1, 1, 1), a=1.0, bold=True, anchor=0.0):
    c.select_font_face(FN, C.FONT_SLANT_NORMAL, C.FONT_WEIGHT_BOLD if bold else C.FONT_WEIGHT_NORMAL); c.set_font_size(size); w = c.text_extents(t)[4]; c.set_source_rgba(*col, a); c.move_to(x - w*anchor, y); c.show_text(t); return w
def box(c, x, y, w, h, a, r=7):
    c.new_path(); [c.arc(x + (w - r if i in (0, 1) else r), y + (h - r if i in (1, 2) else r), r, *q) for i, q in enumerate(((-np.pi/2, 0), (0, np.pi/2), (np.pi/2, np.pi), (np.pi, 1.5*np.pi)))]; c.close_path(); c.set_source_rgba(.06, .08, .11, a); c.fill()
def dense(pts, d=80.0):
    q = [np.array(pts[0], float)]
    for a, b in zip(pts[:-1], pts[1:]): a, b = np.array(a, float), np.array(b, float); n = max(1, int(np.linalg.norm(b - a)/d)); q += [a + (b - a)*(i + 1)/n for i in range(n)]
    return np.array(q)
F.network(); WD = dense(WAY); BLUE = (.13, .60, 1.0)
def overlay(f):
    """RGBA premultiplied layer of frame f, or None"""
    tau = f/O.FPS; S = C.ImageSurface(C.FORMAT_ARGB32, W, H); c = C.Context(S); used = False; a = smooth((5.6 - tau)/.9)*smooth(tau/.4 + .25); P = lambda X: O.project(np.array([[x, 0.0, z] for x, z in X]), f, (W, H))
    g = smooth((tau - 1.8)/.4)*smooth((9.2 - tau)/1.2)                                                       # the way of the unit, drawn as it will go
    if g > 0:
        n = int(len(WD)*np.clip((tau - 1.8)/2.6, 0, 1)); q = P(WD[:max(n, 2)]); used = True
        for w, k in ((11, (.03, .07, .15, .55*g)), (5.5, (1.0, .25, .45, g))):
            c.set_source_rgba(*k); c.set_line_width(w*min(1.6, max(1.0, 2.9e4/np.linalg.norm(O.cam(f)[1])*.8))); c.set_line_join(C.LINE_JOIN_ROUND); pen = False
            for x, y, z in q:
                if z < 200: pen = False; continue
                (c.line_to if pen else c.move_to)(x, y); pen = True
            c.stroke()
        if n < len(WD) and n > 2: x, y, _ = q[-1]; c.set_source_rgba(1, 1, 1, g); c.arc(x, y, 7, 0, 7); c.fill()
    if a > 0:
        used = True
        for i, z in enumerate(q[0] for q in F.INLET()):
            x, y, _ = P([(F.XEAST, z)])[0]; y += 2 + 3*np.sin(2*np.pi*(tau*1.2)); c.set_source_rgba(*BLUE, a); c.move_to(x - 9, y - 16); c.line_to(x + 9, y - 16); c.line_to(x, y); c.close_path(); c.fill()
        for k, x, z, t in LAB:
            u, v, _ = P([(x, z)])[0]; c.select_font_face(FN, C.FONT_SLANT_NORMAL, C.FONT_WEIGHT_BOLD); c.set_font_size(22); w = c.text_extents(t)[4]; box(c, u - w/2 - 9, v - 17, w + 18, 34, .88*a); text(c, u, v + 7.5, t, 22, col(AREA[k]), a, anchor=.5)
        text(c, 24, 70, 'LEGO', 46, a=a); text(c, 24, 118, 'factory', 46, a=a); text(c, 24, 160, '8.8 x 12.9 m', 21, (.12, .20, .30), a, False)
        for i, t in enumerate(('Robots build', 'the factory,', 'the factory', 'builds robots.')): text(c, 24, 215 + 29*i, t, 22, (.12, .20, .30), a, False)
        c.set_source_rgba(*BLUE, a); c.move_to(24, 372); c.line_to(42, 372); c.line_to(33, 388); c.close_path(); c.fill(); text(c, 54, 388, 'parts come in', 20, (.12, .20, .30), a, False)
        b = a*smooth((tau - 1.8)/.4); c.set_source_rgba(1.0, .25, .45, b); c.set_line_width(6); c.move_to(22, 415); c.line_to(44, 415); c.stroke(); text(c, 54, 422, 'our track unit', 20, (.12, .20, .30), b, False)
    for t0, t1, h, s in CAPS:
        b = show(tau, t0, t1)
        if b > 0:
            used = True; c.select_font_face(FN, C.FONT_SLANT_NORMAL, C.FONT_WEIGHT_NORMAL); c.set_font_size(22); w = c.text_extents(s)[4]; c.select_font_face(FN, C.FONT_SLANT_NORMAL, C.FONT_WEIGHT_BOLD); c.set_font_size(32); w = max(w, c.text_extents(h)[4]); box(c, 28, H - 116, w + 40, 88, .80*b, 10); text(c, 48, H - 76, h, 32, (1, .82, .30), b); text(c, 48, H - 44, s, 22, (1, 1, 1), b, False)
    if not used: return None
    return np.frombuffer(S.get_data(), np.uint8).reshape(H, S.get_stride()//4, 4)[:, :W].copy()
sky = np.repeat(np.array([[[205, 178, 150]]])*(1 - np.linspace(0, 1, H)[:, None, None]) + np.array([[[238, 230, 222]]])*np.linspace(0, 1, H)[:, None, None], W, 1).astype(np.uint8)
def main():
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}', '-r', str(O.FPS), '-i', '-', '-c:v', 'libx264', '-crf', '29', '-preset', 'medium', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', OUT], stdin=subprocess.PIPE); last = None; miss = 0
    for f in range(O.NF):
        p = f'{DIR}/f_{f:04d}.png'
        if (f % STEP == 0 or last is None) and os.path.exists(p):
            I = cv2.imread(p, cv2.IMREAD_UNCHANGED); a = cv2.merge([I[..., 3]]*3); last = cv2.add(cv2.multiply(I[..., :3], a, scale=1/255), cv2.multiply(sky, cv2.bitwise_not(a), scale=1/255)); last = cv2.LUT(last, LUT)
        else: miss += 1
        J = last.copy(); o = overlay(f - f % STEP if STEP > 1 else f)
        if o is not None: J = cv2.add(o[..., :3], cv2.multiply(J, cv2.merge([255 - o[..., 3]]*3), scale=1/255))
        e = min(1.0, (f + 1)/8, (O.NF - f)/16); J = J if e >= 1 else cv2.convertScaleAbs(J, alpha=e); ff.stdin.write(cv2.cvtColor(J, cv2.COLOR_BGR2RGB).tobytes())
    ff.stdin.close(); ff.wait(); print(OUT, O.NF, 'frames,', miss, 'repeated')
LUT = np.clip(255*(np.arange(256)/255.0)**.86, 0, 255).astype(np.uint8)              # a little brighter
if __name__ == '__main__': main()
