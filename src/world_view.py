"""Pictures and films of the running factory in Blender Workbench.
python3 world_view.py SHOT OUTDIR f0 f1 step      frames of a shot (SHOTS); python3 world_view.py top OUT.png t [height]"""
import sys, os, time, numpy as np, bpy, mathutils
sys.path.insert(0, '/home/claude/scripts')
import ldr, lblend, factory as F
def _slab():
    v = [np.array([a, b, c], float) for a in (-320, 320) for b in (0, 8) for c in (-320, 320)]; t = []
    for a, b, c, d in ((0, 1, 5, 4), (0, 4, 6, 2), (1, 3, 7, 5), (0, 2, 3, 1), (4, 5, 7, 6)): t += [[v[a], v[b], v[c]], [v[a], v[c], v[d]]]
    return dict(tris=np.array(t), cols=np.full(len(t), 16), snaps=[], title='baseplate without studs (far away)')
_p = ldr.part; _S = _slab(); ldr.part = lambda n: _S if n == '~SLAB' else _p(n)
L = ldr.LDU; b3 = lambda x, y, z: mathutils.Vector((x*L, -z*L, -y*L)); RES = (1280, 720)
ease = lambda u: 0.5 - 0.5*np.cos(np.pi*np.clip(u, 0, 1))
from world_shots import SHOTS
_R = {}
def radius(pt):
    if pt not in _R: v = ldr.part(pt)['tris'].reshape(-1, 3); _R[pt] = float(np.linalg.norm(v, axis=1).max()) if len(v) else 60.0
    return _R[pt]
def seen_by(parts, views, lens, px=2.2):
    """mask: which parts are inside the picture of one of the views (pos, tgt) and larger than px pixels"""
    X = np.array([p['M'][:3, 3] for p in parts]); r = np.array([radius(p['part']) for p in parts]); ok = np.zeros(len(X), bool); f = lens/36.0*RES[0]
    for pos, tgt in views:
        d = np.array(tgt, float) - pos; d /= np.linalg.norm(d); a = np.cross(d, [0, -1.0, 0]); a /= np.linalg.norm(a); u = np.cross(a, d); V = X - pos; z = V @ d; zz = np.maximum(z, 1.0)
        ok |= (z > -r) & (np.abs(V @ a) < zz*RES[0]/2/f + 1.5*r + 20) & (np.abs(V @ u) < zz*RES[1]/2/f + 1.5*r + 20) & (2*r*f/zz > px)
    return ok
class Stage:
    def __init__(s, W, near=None, views=None, lens=26):
        """near: (x, z, radius): only there baseplates get studs"""
        s.W = W; s.near = near; bpy.ops.wm.read_factory_settings(use_empty=True); s.sc = bpy.context.scene; s.ob = {}; s.stat = W.static(); s.live = {}; s.views = views; s.lens = lens
        if views:
            st = [p for p in s.stat if p['part'] == '3811' or not p['name'].startswith(('pad_', 'jp_')) or min(np.linalg.norm(p['M'][:3, 3] - v[0]) for v in views) < 3200]; m = seen_by([dict(p, part='~SLAB' if p['part'] == '3811' else p['part']) for p in st], views, lens, 1.0); s.stat = [p for p, k in zip(st, m) if k]
        by = {}
        for p in s.stat: pt = '~SLAB' if p['part'] == '3811' and not (near and np.hypot(p['M'][0, 3] - near[0], p['M'][2, 3] - near[1]) < near[2]) else p['part']; by.setdefault((pt, p['col']), []).append(p)
        for i, ((pt, col), l) in enumerate(by.items()):
            for j, p in enumerate(l): o = bpy.data.objects.new(f'st{i}_{j}', s.mesh(pt, col)); o.matrix_world = lblend.M_bl(p['M']); s.sc.collection.objects.link(o)
        s.halls()
        s.cam = bpy.data.objects.new('cam', bpy.data.cameras.new('cam')); s.sc.collection.objects.link(s.cam); s.sc.camera = s.cam; s.cam.data.clip_start = .01; s.cam.data.clip_end = 100
    def halls(s):
        for i, (a, b, c, d, h) in enumerate(s.W.HALLS):
            C = [b3(x, y, z) for x in (a, b) for y in (-h, 0) for z in (c, d)]; me = bpy.data.meshes.new('hall'); me.from_pydata(C, [], [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]); me.materials.append(lblend.material(272)); s.sc.collection.objects.link(bpy.data.objects.new(f'hall{i}', me))
    def mesh(s, pt, col):
        me = lblend.mesh(pt, col)
        if not me.get('sm') and pt != '~SLAB':
            for q in me.polygons: q.use_smooth = max(abs(c) for c in q.normal) < .9995
            me.set_sharp_from_angle(angle=np.radians(32)); me['sm'] = 1
        return me
    def show(s, t, view=None, px=2.2, basis=None):
        seen = {}; L_ = s.W.build(t, False)
        if basis is not None: L_ = [p for p, k in zip(L_, visible(np.array([p['M'][:3, 3] for p in L_]), np.array([radius(p['part']) for p in L_]), view[0], *basis, s.lens, px)) if k]; view = None
        if view: L_ = [p for p, k in zip(L_, seen_by(L_, [view], s.lens)) if k]
        for p in L_:
            k = (p['part'], p['col']); i = seen.get(k, 0); seen[k] = i + 1; l = s.live.setdefault(k, [])                      # objects are only carriers of a mesh: hand them out anew in every frame
            if i == len(l): o = bpy.data.objects.new(f'L{len(s.live)}_{i}', s.mesh(*k)); s.sc.collection.objects.link(o); l.append([o, False])
            l[i][0].matrix_world = lblend.M_bl(p['M'])
            if l[i][1]: l[i][0].hide_render = False
            l[i][1] = False
        for k, l in s.live.items():
            for q in l[seen.get(k, 0):]:
                if not q[1]: q[0].hide_render = True; q[1] = True
    def look(s, pos, tgt, lens): s.cam.data.type = 'PERSP'; a, b = b3(*pos), b3(*tgt); s.cam.location = a; s.cam.rotation_euler = (b - a).to_track_quat('-Z', 'Y').to_euler(); s.cam.data.lens = lens
    def render(s, out, res=RES, aa='FXAA'):
        lblend.workbench(s.sc, res); s.sc.render.film_transparent = True; s.sc.render.image_settings.color_mode = 'RGBA'; d = s.sc.display; d.shading.show_shadows = False; d.render_aa = aa; d.shading.background_type = 'VIEWPORT'; d.shading.background_color = (.70, .77, .85); s.sc.render.filepath = out; bpy.ops.render.render(write_still=True)
def half(f):
    """picture at half size (4 samples a pixel: much cheaper than Workbench's own 8), straight alpha"""
    import cv2
    I = cv2.imread(f, -1).astype(np.float32); a = I[..., 3:]/255; I[..., :3] *= a; J = cv2.resize(I, (I.shape[1]//2, I.shape[0]//2), interpolation=cv2.INTER_AREA); J[..., :3] /= np.maximum(J[..., 3:]/255, 1e-3); return np.clip(J + .5, 0, 255).astype(np.uint8)
class Take(Stage):
    """the film in one take (one_take.py): the camera goes everywhere, so everything static is culled frame by frame too"""
    def __init__(s, W, frames):
        import one_take as O
        s.O = O; s.W = W; s.lens = O.LENS; bpy.ops.wm.read_factory_settings(use_empty=True); s.sc = bpy.context.scene; s.live = {}; C = np.array([O.cam(f)[1] for f in frames]); st = W.static()
        from scipy.spatial import cKDTree
        near = lambda p, r: np.linalg.norm(C - p['M'][:3, 3], axis=1).min() < r
        s.stat = []; s.so = []
        for p in st:
            if p['name'].startswith(('pad_', 'jp_')) and not near(p, 3000): continue
            for pt, lod in ((('~SLAB', 1), ('3811', 2)) if p['part'] == '3811' and near(p, STUDS) else (('~SLAB', 0),) if p['part'] == '3811' else ((p['part'], 0),)):
                o = bpy.data.objects.new('st', s.mesh(pt, p['col'])); o.matrix_world = lblend.M_bl(p['M']); s.sc.collection.objects.link(o); s.stat.append(dict(part=pt, M=p['M'], lod=lod)); s.so.append(o)
        s.lod = np.array([p['lod'] for p in s.stat]); s.sX = np.array([p['M'][:3, 3] for p in s.stat]); s.sr = np.array([radius(p['part']) for p in s.stat]); s.hid = np.zeros(len(s.so), bool); s.halls()
        s.cam = bpy.data.objects.new('cam', bpy.data.cameras.new('cam')); s.sc.collection.objects.link(s.cam); s.sc.camera = s.cam; s.cam.data.lens = O.LENS; s.cam.data.clip_start = .02; s.cam.data.clip_end = 100
    def opening(s, frames, out, res=RES):
        """the camera stands still: background once, then only what moves, drawn over it"""
        import cv2
        t, pos, r, u, b = s.O.cam(0); f_ = s.W.build; still = lambda p: p['body'].endswith('frame') or p['body'] == 'plat'; s.W.build = lambda t, q: [p for p in f_(t, q) if still(p)]; s.frame(0, '/tmp/open_bg.png', res); bg = cv2.imread('/tmp/open_bg.png', -1)
        s.W.build = lambda t, q: [p for p in f_(t, q) if not still(p)]
        for o in s.sc.objects:
            if o.name.startswith(('st', 'hall')): o.hide_render = True
        s.hid[:] = True
        for f in frames:
            a = time.time(); s.show(s.O.cam(f)[0], (pos, pos - b), 1.0, (r, u, b)); s.render('/tmp/open_fg.png', (2*res[0], 2*res[1]), 'OFF'); I = half('/tmp/open_fg.png'); m = cv2.merge([I[..., 3]]*3); J = bg.copy()
            J[..., :3] = cv2.add(cv2.multiply(I[..., :3], m, scale=1/255), cv2.multiply(bg[..., :3], cv2.bitwise_not(m), scale=1/255)); cv2.imwrite(f'{out}/f_{f:04d}.png', J); print('frame', f, round(time.time() - a, 2), flush=True)
        s.W.build = f_
        for o in s.sc.objects:
            if o.name.startswith('hall'): o.hide_render = False
    def frame(s, f, out, res=RES):
        t, pos, r, u, b = s.O.cam(f); far = pos[1] < -9000; view = (pos, pos - b); s.show(t, view, (1.0 if f == 0 else 1.5) if far else 2.0, (r, u, b)); m = visible(s.sX, s.sr, pos, r, u, b, s.lens, .8); d = np.linalg.norm(s.sX - pos, axis=1); m &= ~((s.lod == 1) & (d < STUDS)) & ~((s.lod == 2) & (d >= STUDS))
        for i in np.nonzero(s.hid == m)[0]: s.so[i].hide_render = not m[i]
        s.hid = ~m; c = lambda v: np.array([v[0], -v[2], -v[1]]); K = np.eye(4); K[:3, 0], K[:3, 1], K[:3, 2], K[:3, 3] = c(r), c(u), c(b), c(pos)*L; s.cam.matrix_world = mathutils.Matrix(K); s.render(out, (2*res[0], 2*res[1]) if far and f else res, '8' if f == 0 else 'OFF' if far else 'FXAA')
        if far and f: import cv2; cv2.imwrite(out, half(out))
STUDS = 3000.0
def visible(X, r, pos, a, u, b, lens, px):
    V = X - pos; z = -(V @ b); zz = np.maximum(z, 1.0); f = lens/36.0*RES[0]; return (z > -r) & (np.abs(V @ a) < zz*RES[0]/2/f + 1.5*r + 20) & (np.abs(V @ u) < zz*RES[1]/2/f + 1.5*r + 20) & (2*r*f/zz > px)
def main():
    import world as W
    W.scenes(); W.setup()
    if sys.argv[1] == 'top':
        S = Stage(W); S.show(float(sys.argv[3])); w, h = F.XEAST - F.XWEST, F.ZN - F.ZS; H = int(sys.argv[4]) if len(sys.argv) > 4 else 2400; S.cam.data.type = 'ORTHO'; S.cam.data.ortho_scale = max(w, h)*L
        S.cam.location = b3((F.XEAST + F.XWEST)/2, -9000, (F.ZN + F.ZS)/2); S.cam.rotation_euler = (0, 0, np.pi); S.render(sys.argv[2], (int(H*w/h), H), '8'); return
    if sys.argv[1] == 'take':                                                                    # take OUTDIR f0 f1 step | take OUTDIR f,f,f
        out = sys.argv[2]; os.makedirs(out, exist_ok=True); import one_take as O; fr = [int(x) for x in sys.argv[3].split(',')] if ',' in sys.argv[3] else list(range(int(sys.argv[3]), min(int(sys.argv[4]), O.NF), int(sys.argv[5]))); S = Take(W, fr)
        still = [f for f in fr if f < O.STILL and not (len(sys.argv) > 6 and os.path.exists(f'{out}/f_{f:04d}.png'))]
        if still: S.opening(still, out); fr = [f for f in fr if f >= O.STILL]
        for f in fr:
            if os.path.exists(f'{out}/f_{f:04d}.png') and len(sys.argv) > 6: continue
            a = time.time(); S.frame(f, f'{out}/f_{f:04d}.png'); print('frame', f, round(time.time() - a, 2), flush=True)
        return
    q = SHOTS[sys.argv[1]]; out = sys.argv[2]; os.makedirs(out, exist_ok=True); f0, f1, st = (int(x) for x in sys.argv[3:6]); N = q['n']; mx = lambda k, g: np.array(q[k][0], float)*(1 - g) + np.array(q[k][1], float)*g; S = Stage(W, q.get('near'), [(mx('pos', g), mx('tgt', g)) for g in np.linspace(0, 1, 9)], q['lens']); tt = time.time()
    for f in range(f0, min(f1, N), st):
        u = f/(N - 1); g = ease(u) if q.get('ease', True) else u; mix = lambda k: np.array(q[k][0], float)*(1 - g) + np.array(q[k][1], float)*g
        a = time.time(); S.show(q['t'][0] + (q['t'][1] - q['t'][0])*u, (mix('pos'), mix('tgt'))); b_ = time.time(); S.look(mix('pos'), mix('tgt'), q['lens']); S.render(f'{out}/f_{f:04d}.png'); print('frame', f, round(b_ - a, 2), round(time.time() - b_, 2), flush=True)
    print(sys.argv[1], f0, f1, round(time.time() - tt), 's', sum(len(l) for l in S.live.values()), 'moving objects')
if __name__ == '__main__': main()
