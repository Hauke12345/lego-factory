"""Station film: writes one .blend per shot (rigid objects with per-frame matrices) for WarpKernel, or renders Workbench stills.
usage: python3 filmS.py SHOT OUT.blend            -> scene for warpkernel/render.py --blend
       python3 filmS.py SHOT OUT.png F0 F1 ...    -> quick Workbench stills of these frames"""
import sys, os, numpy as np
sys.path.insert(0, '/home/claude/scripts')
import bpy, mathutils, ldr, line3, lblend, kitst
FPS = 24; RES = (1280, 720)
def lerp(a, b, g): return np.array(a, float)*(1 - g) + np.array(b, float)*g
def ease(x): return 0.5 - 0.5*np.cos(np.pi*np.clip(x, 0, 1))
def K(x, y, z): return (2980.0 - z, y, x + kitst.C0)          # kit press, side A: canonical -> plan
def C(x, y, z): return (-1710.0 + z, y, 5292.0 - x)           # chain station, side A
# shot: (t0, t1, seconds on screen, camera from, camera to, target from, target to, lens, cull radius)
RXs = -3201.5
SHOTS = {
 'lay':      (31.2, 57.0, 11.0, (760, -330, -400), (700, -320, -330), (30, -125, 30), (30, -125, 30), 34, 1500),
 'layall':   (0.0, 405.0, 9.0, (1180, -470, -600), (1140, -470, -480), (0, -200, 0), (0, -200, 0), 35, 2200),
 'chas':     (36.0, 131.5, 14.0, (700, -560, -720), (640, -520, -640), (20, -150, -30), (50, -150, -40), 34, 1700),
 'gates':    (13.5, 34.5, 12.0, (-3300, -1250, 5700), (-3100, -1050, 6100), (-1500, -150, 7000), (-1500, -150, 7000), 26, 3300),
 'robout':   (38.0, 55.0, 10.0, (-1350, -1150, 300), (-1500, -1050, -100), (-2850, -200, -150), (-2750, -200, -500), 28, 2700),
 'pallet':   (31.0, 57.5, 11.0, (1500, -1200, 1500), (1700, -1100, 1400), (1300, -200, 0), (1800, -200, 0), 26, 2300),
 'worksw':   (0.0, 25.0, 11.0, (900, -950, 1500), (1000, -900, 1450), (500, -150, 0), (700, -150, 0), 26, 2600),
 'works':    (0.0, 135.0, 14.0, (-3500, -1700, 2200), (-900, -1500, 2300), (-2100, -100, 0), (-500, -100, 0), 26, 9000),
 'pressc':   (30.0, 58.0, 11.0, (-1300, -1050, -150), (-1250, -1000, -200), (-450, -250, -1200), (-500, -250, -1200), 26, 3000),
 'line':     (0.0, 55.0, 14.0, (2600, -2600, 3300), (-3600, -2300, 3300), (900, -100, 0), (-2300, -100, 0), 24, 5200),
 'ramp':     (0.0, 6.0, 6.0, (3250, -330, 760), (3420, -260, 640), (2050, -90, 0), (2450, -60, 0), 36, 5000),
 'wheels':   (0.0, 14.3, 12.0, (640, -640, 760), (560, -640, 640), (20, -120, 40), (30, -125, 20), 34, 1700),
 'dock':     (31.9, 33.5, 7.0, (-2330, -470, 3230), (-2290, -440, 3160), (-1850, -125, 2960), (-1850, -125, 2960), 40, 1300),
 'band':     (32.4, 34.6, 6.5, (-1330, -640, 2270), (-1370, -620, 2260), (-1590, -190, 2600), (-1590, -190, 2600), 38, 1200),
 'push':     (40.6, 45.0, 7.0, (-420, -640, 3500), (-470, -600, 3570), (-1080, -200, 3740), (-1120, -200, 3760), 36, 1200),
 'stop':     (4.0, 9.6, 6.0, (-4080, -1080, 760), (-4180, -1040, 860), (-4860, -500, 300), (-4870, -500, 300), 36, 1500),
 'tpress':   (1.6, 13.6, 13.0, (-4500, -1050, -720), (-4560, -980, -560), (-4900, -470, 120), (-4900, -520, 130), 40, 1400),
 'armp':     (2.0, 31.0, 16.0, (-4260, -1000, -640), (-4420, -930, -560), (-5000, -430, 180), (-5030, -430, 190), 38, 1700),
 'toolp':    (32.6, 41.0, 8.0, (RXs - 1250, -1040, 420), (RXs - 1200, -900, -40), (RXs - 130, -360, 90), (RXs - 170, -340, 60), 38, 1500),
 'toolb':    (35.0, 41.0, 6.5, (RXs - 700, -960, 1040), (RXs - 860, -860, 800), (RXs - 30, -400, 90), (RXs - 80, -380, 60), 40, 1300),
 'toolt':    (35.0, 41.0, 6.5, (RXs - 1000, -760, 420), (RXs - 900, -640, -420), (RXs - 40, -400, 90), (RXs - 60, -360, 60), 40, 1300),
 'lifter':   (0.0, 9.19, 7.5, (-1350, -680, -1000), (-1450, -620, -1050), (-130, -225, -260), (-130, -230, -470), 38, 1900),
 'pinp':     (30.0, 34.6, 5.5, (2480, -640, 2650), (2520, -560, 2770), (2930, -140, 3110), (2930, -140, 3100), 40, 1300),
 'unit':     (32.2, 54.6, 15.0, (-2360, -640, 2230), (-2360, -600, 4720), (-1660, -240, 2600), (-1650, -240, 5130), 37, 1700),
 'over':     (0.0, 41.0, 6.5, (5600, -2300, 5600), (-6600, -1900, 5200), (900, -100, 900), (-2300, -100, 700), 30, 99999),
 'wagon':    (0.0, 43.5, 26.0, (-1300, -640, -640), (-1180, -640, -660), (-170, -230, -1170), (-170, -240, -1180), 34, 2300),
 'family':   (0.0, 7.0, 7.0, (-900, -640, -1900), (800, -560, -1950), (-20, -230, 0), (30, -230, 0), 31, 2300),
 'press':    (54.6, 66.8, 7.0, K(700, -760, 760), K(620, -640, 700), K(130, -230, 90), K(130, -270, 100), 40, 1500),
 'transfer': (34.3, 38.4, 5.5, K(560, -620, 700), K(520, -640, 800), K(110, -270, 70), K(60, -270, 130), 40, 1500),
 'closing':  (7.55, 10.0, 6.0, C(-20, -540, -100), C(-60, -520, -170), C(-225, -170, -115), C(-225, -170, -115), 46, 1500),
 'handover': (11.7, 16.7, 5.0, C(-660, -640, 260), C(-600, -740, 280), C(-150, -240, 20), C(-150, -210, 60), 42, 1500),
}
# stand-in for the train bogie wheel (38340), which this LDraw edition lacks: tread, flange and pin turned from their known sizes
_op = ldr.part
def lathe(prof, n=32):
    th = np.linspace(0, 2*np.pi, n + 1); tris = []
    for (r0, z0), (r1, z1) in zip(prof[:-1], prof[1:]):
        for a, b in zip(th[:-1], th[1:]):
            q = [np.array([r*np.cos(t), r*np.sin(t), z]) for r, z, t in ((r0, z0, a), (r1, z1, a), (r1, z1, b), (r0, z0, b))]
            tris += [[q[0], q[1], q[2]], [q[0], q[2], q[3]]]
    return np.array(tris)
_WH = lathe([(0, -8), (17, -8), (17, -5), (21, -5), (21, 4), (25, 5), (25, 8), (6, 8), (6, 27), (0, 27.5)])
def part(n):
    if n == '38340': return dict(tris=_WH, cols=np.full(len(_WH), 16), snaps=[], title='stand-in')
    return _op(n)
ldr.part = part
def frames(shot): return max(2, int(round(SHOTS[shot][2]*FPS)))
def tnow(shot, f):
    t0, t1, *_ = SHOTS[shot]; return t0 + (t1 - t0)*f/(frames(shot) - 1)
def rename(shot, n):
    if n.startswith('Akq_h_k_'):
        m = n[8:]
        if shot == 'transfer': return 'KIT_' + m
        s = 'brick' if m == 'brick' or m.startswith('pin') else m if m in ('plate', 'plate2', 'riser') else 'device'
        return f'Akq_{s}_k_{m}'
    if shot == 'transfer' and n.startswith('kitA_'): return 'KIT_' + n[5:]
    if n.startswith('ut_') : return n
    return n
T34 = (7.62, 8.37)                                 # link 34 is next in the queue / is in
CFG = {'stop': 'tug', 'over': 'placer', 'armp': 'placer', 'toolp': 'placer', 'toolt': 'tug', 'tpress': 'tug'}
def family(t):
    """the four robots side by side on baseplates, trying their arms"""
    import asm2, variants
    P = asm2.P; P.clear(); w = lambda a, b: ease((t - a)/(b - a))
    for x in (-960, -320, 320, 960):
        for z in (-320, 320): asm2.add(f'bp{x}_{z}', '3811', 71, asm2.T(x, 0, z))
    A = {'builder': (0.0, 90.0), 'tug': (0.0, 100.0), 'placer': (45.0, 130.0), 'lifter': (50.0, 130.0)}
    for k, (kind, x) in enumerate(zip(('builder', 'tug', 'placer', 'lifter'), (690, 260, -170, -640))):
        a0, a1 = A[kind]; g = w(.3 + .5*k, 2.0 + .5*k) - w(3.6 + .4*k, 5.2 + .4*k)
        variants.robot(kind, asm2.T(x, variants.ground(0.0), 40), a0 + (a1 - a0)*g, 0.0, tag=kind)
    return P
SCENE = {'works': lambda t: __import__('works').build(t % __import__('works').cycle_time()), 'worksw': lambda t: __import__('works').build(t % __import__('works').cycle_time()), 'pressc': lambda t: __import__('site_wagon').build(t % __import__('site_wagon').DUR), 'ramp': lambda t: __import__('wheelst').row(t), 'chas': lambda t: __import__('layer_wagon').build(t), 'wheels': lambda t: __import__('wheelst').build(t), 'lay': lambda t: __import__('layer').build(t), 'layall': lambda t: __import__('layer').build(t), 'wagon': lambda t: __import__('site_wagon').build(min(t, 43.55)), 'family': lambda t: family(t), 'lifter': lambda t: __import__('variants').build('lifter', min(t, 9.19))}
import gate
def _never(x, z): return False
def _hid(mod): return lambda x, z: __import__(mod).hidden(x, z)
HIDE = {k: _never for k in ('ramp', 'chas', 'wheels', 'lay', 'layall', 'wagon', 'family')}; HIDE.update(works=_hid('works'), worksw=_hid('works'), pressc=_hid('site_wagon'))
def halls(sc, names):
    for g in sorted({n[2:].split('_')[0] for n in names if n.startswith('gt') and n[2:].split('_')[0] in gate.GATES}):
        lo, hi = gate.hall(g); C = [bl((x, y, z)) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
        me = bpy.data.meshes.new('hall' + g); me.from_pydata(C, [], [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]); me.materials.append(lblend.material(0)); sc.collection.objects.link(bpy.data.objects.new('hall' + g, me))
def parts(shot, f):
    if shot == 'dock': import tline; tline.OFF0 = -10.0                                  # the build wagon stops 4 mm off
    ctr = lerp(SHOTS[shot][5], SHOTS[shot][6], .5) if shot == 'unit' else np.array(SHOTS[shot][5]); R = SHOTS[shot][8] + (1300 if shot == 'unit' else 0); out = {}
    hid = HIDE.get(shot, gate.hidden); PP = (SCENE[shot](tnow(shot, f)) if shot in SCENE else line3.build(line3.cycle((tnow(shot, f)/line3.TOT) % 1.0, CFG.get(shot, 'builder'))))
    gone = {p['body'] for p in PP if p['part'] == '26910' and hid(p['M'][0, 3], p['M'][2, 3])}
    for p in PP:
        d = p['M'][:3, 3] - ctr
        if not p['name'].startswith('gt') and (hid(p['M'][0, 3], p['M'][2, 3]) or (p['part'].startswith('~') and p['body'] in gone)): continue                    # inside the parts store
        if np.hypot(d[0], d[2]) >= R: continue
        if shot == 'dock' and p['name'].startswith('Agw_'): continue                            # cutaway: without the guide wall in front
        n, col = rename(shot, p['name']), p['col']
        if shot == 'closing' and T34[0] <= tnow(shot, f) and n == ('Acs_q00x' if tnow(shot, f) < T34[1] else 'Acs_link33'): n, col = 'L34', 25     # the closing link, coloured to follow it
        out[n] = (p['part'], col, p['M'].copy())
    return out
def bl(p): return mathutils.Vector((p[0]*ldr.LDU, -p[2]*ldr.LDU, -p[1]*ldr.LDU))
def cam_at(cam, shot, f):
    s = SHOTS[shot]; g = ease(f/(frames(shot) - 1)); pos, tgt = bl(lerp(s[3], s[4], g)), bl(lerp(s[5], s[6], g))
    cam.location = pos; cam.rotation_euler = (tgt - pos).to_track_quat('-Z', 'Y').to_euler(); cam.data.lens = s[7]
def band_object(n, col, dims):
    """a rubber band as one mesh with a shape key between its shortest and longest form"""
    import dock
    La, Lb = min(d[0] for d in dims), max(d[0] for d in dims) + .1; C = ldr.C_BL.T*ldr.LDU
    A, B = (dock.band_mesh(L, *dims[0][1:])[0].reshape(-1, 3) @ C for L in (La, Lb))
    F = [(8*i + k, 8*i + (k + 1) % 8, 8*((i + 1) % 22) + (k + 1) % 8, 8*((i + 1) % 22) + k) for i in range(22) for k in range(8)]
    me = bpy.data.meshes.new(n); me.from_pydata(A.tolist(), [], F); me.materials.append(lblend.material(col)); me.update()
    for q in me.polygons: q.use_smooth = True
    ob = bpy.data.objects.new(n, me); bpy.context.scene.collection.objects.link(ob); ob.shape_key_add(name='short'); k = ob.shape_key_add(name='long')
    for i, v in enumerate(B): k.data[i].co = v
    ob['La'], ob['Lb'] = La, Lb
    return ob
def bdim(pt): return [float(x) for x in pt[7:].split('-')] + [pt[:5]]
def band_set(ob, pt, f=None):
    k = ob.data.shape_keys.key_blocks['long']; k.value = (bdim(pt)[0] - ob['La'])/(ob['Lb'] - ob['La'])
    if f: k.keyframe_insert('value', frame=f)
def scene(shot, fl):
    bpy.ops.wm.read_factory_settings(use_empty=True); sc = bpy.context.scene; objs = {}
    FR = {}; last = {}
    for f in fl:                                       # parts that stand still share one matrix over all frames (memory)
        FR[f] = parts(shot, f)
        for n, (pt, col, M) in FR[f].items():
            m = last.get(n)
            if m is not None and np.array_equal(m, M): FR[f][n] = (pt, col, m)
            else: last[n] = M
    for f in fl:
        for n, (pt, col, M) in FR[f].items():
            if n not in objs and '-l' in pt: objs[n] = band_object(n, col, [bdim(FR[g][n][0]) for g in fl if n in FR[g]])
            if n not in objs:
                me = lblend.mesh(pt, col)
                if not me.get('sm'):
                    for q in me.polygons: q.use_smooth = max(abs(c) for c in q.normal) < .9995       # flat faces stay flat: long thin triangles shade badly when smoothed
                    me.set_sharp_from_angle(angle=np.radians(32)); me['sm'] = 1
                ob = bpy.data.objects.new(n, me); sc.collection.objects.link(ob); objs[n] = ob
    halls(sc, objs)
    cam = bpy.data.objects.new('cam', bpy.data.cameras.new('cam')); sc.collection.objects.link(cam); sc.camera = cam
    cam.data.clip_start = 0.005; cam.data.clip_end = 50
    sc.render.resolution_x, sc.render.resolution_y = RES; sc.render.fps = FPS
    return sc, cam, objs, FR
HID = mathutils.Matrix.Translation((0, 0, -30.0))
def main():
    shot, out = sys.argv[1], sys.argv[2]
    if out.endswith('.png'):
        fl = [int(x) for x in sys.argv[3:]]; sc, cam, objs, FR = scene(shot, fl); lblend.workbench(sc, RES)
        sc.display.shading.show_shadows = False                                            # shadows cost 12 s a frame without a GPU
        sc.display.render_aa = 'FXAA'; sc.display.shading.background_type = 'VIEWPORT'; sc.display.shading.background_color = (.8, .82, .86)
        for f in fl:
            for n, ob in objs.items():
                p = FR[f].get(n); ob.hide_render = p is None
                if p: ob.matrix_world = lblend.M_bl(p[2])
                if p and '-l' in p[0]: band_set(ob, p[0])
            cam_at(cam, shot, f); sc.render.filepath = out.replace('.png', f'_{f:03d}.png'); bpy.ops.render.render(write_still=True)
        return
    N = frames(shot); fl = list(range(N)); sc, cam, objs, FR = scene(shot, fl)
    for ob in objs.values(): ob.rotation_mode = 'QUATERNION'
    for n, ob in objs.items():
        Ms = [lblend.M_bl(FR[f][n][2]) if n in FR[f] else HID for f in fl]
        A = np.array([np.array(m) for m in Ms]); ob.matrix_world = Ms[0]
        if 'La' in ob:
            for f in fl:
                if n in FR[f]: band_set(ob, FR[f][n][0], f + 1)
        if np.abs(A - A[0]).max() < 1e-7: continue
        last = None
        for f, m in enumerate(Ms):
            if last is not None and f + 1 < N and np.abs(A[f] - A[f - 1]).max() < 1e-7 and np.abs(A[f + 1] - A[f]).max() < 1e-7: continue
            q = m.to_quaternion()
            if last is not None and q.dot(last) < 0: q.negate()
            last = q; ob.location = m.to_translation(); ob.rotation_quaternion = q
            ob.keyframe_insert('location', frame=f + 1); ob.keyframe_insert('rotation_quaternion', frame=f + 1)
    for f in fl:
        cam_at(cam, shot, f)
        if f: 
            e = cam.rotation_euler.copy(); cam.rotation_euler = e.to_matrix().to_euler('XYZ', pe)
        pe = cam.rotation_euler.copy()
        cam.keyframe_insert('location', frame=f + 1); cam.keyframe_insert('rotation_euler', frame=f + 1)
    for act in bpy.data.actions:
        for lay in act.layers:
            for st in lay.strips:
                for bag in st.channelbags:
                    for fc in bag.fcurves:
                        for k in fc.keyframe_points: k.interpolation = 'LINEAR'
    look(sc, shot); sc.frame_start, sc.frame_end = 1, N
    bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(out)); print(shot, N, 'frames', len(objs), 'objects', out)
def look(sc, shot):
    """studio: soft sky, one big key light, a table top under the baseplates."""
    ctr = bl(SHOTS[shot][5]); ctr.z = 0
    m = bpy.data.materials.new('table'); m.use_nodes = True; b = m.node_tree.nodes['Principled BSDF']
    b.inputs['Base Color'].default_value = (.30, .31, .33, 1); b.inputs['Roughness'].default_value = .8
    me = bpy.data.meshes.new('table'); s = 12
    me.from_pydata([(-s, -s, 0), (s, -s, 0), (s, s, 0), (-s, s, 0)], [], [(0, 1, 2, 3)]); me.materials.append(m)
    ob = bpy.data.objects.new('table', me); ob.location = (ctr.x, ctr.y, -4*ldr.LDU*2 - .001); sc.collection.objects.link(ob)
    w = bpy.data.worlds.new('w'); sc.world = w; w.use_nodes = True; bg = w.node_tree.nodes.get('Background') or w.node_tree.nodes.new('ShaderNodeBackground')
    bg.inputs['Color'].default_value = (.72, .80, .92, 1); bg.inputs['Strength'].default_value = .4
    cam = bl(SHOTS[shot][3]); d = cam - ctr; side = mathutils.Vector((-d.y, d.x, 0)).normalized()
    if shot == 'over':                                                    # the whole factory: sun instead of studio lamps (they would stand in the scene)
        l = bpy.data.lights.new('sun', 'SUN'); l.energy = 2.6; l.angle = .12; l.color = (1, .95, .88); o = bpy.data.objects.new('sun', l); o.rotation_euler = (.75, .25, .6); sc.collection.objects.link(o)
    for nm, off, size, en, col in () if shot == 'over' else (('key', d*0.5 + side*.55 + mathutils.Vector((0, 0, .9)), .6, 5.5, (1, .95, .88)), ('rim', -d*.9 - side*.5 + mathutils.Vector((0, 0, .9)), .5, 2.5, (.85, .92, 1))):
        l = bpy.data.lights.new(nm, 'AREA'); l.size = size; l.energy = en; l.color = col
        o = bpy.data.objects.new(nm, l); o.location = ctr + off; o.rotation_euler = (ctr + mathutils.Vector((0, 0, .08)) - o.location).to_track_quat('-Z', 'Y').to_euler(); sc.collection.objects.link(o)
    for mt in bpy.data.materials:
        if mt.name.startswith('ld_'):
            b = mt.node_tree.nodes.get('Principled BSDF')
            if b: b.inputs['Roughness'].default_value = .28; b.inputs['IOR'].default_value = 1.5
    sc.render.engine = 'CYCLES'; c = sc.cycles; c.device = 'CPU'; c.samples = 24; c.use_denoising = True; c.max_bounces = 5; c.diffuse_bounces = 3; c.glossy_bounces = 2
    sc.view_settings.view_transform = 'AgX'; sc.view_settings.exposure = 0.0
if __name__ == '__main__': main()
