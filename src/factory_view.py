"""Pictures of the whole factory: python3 factory_view.py top OUT.png [height px] | persp OUT.png"""
import sys, time, numpy as np, bpy, mathutils
sys.path.insert(0, '/home/claude/scripts')
import ldr, lblend, factory as F
def slab():
    x = [(-320, 320), (0, 8), (-320, 320)]; v = [np.array([a, b, c], float) for a in x[0] for b in x[1] for c in x[2]]; q = [(0, 1, 5, 4), (0, 4, 6, 2), (1, 3, 7, 5), (0, 2, 3, 1), (4, 5, 7, 6)]; t = []
    for a, b, c, d in q: t += [[v[a], v[b], v[c]], [v[a], v[c], v[d]]]
    return dict(tris=np.array(t), cols=np.full(len(t), 16), snaps=[], title='baseplate without studs (seen from far away)')
_p = ldr.part; _S = slab()
def part(n): return _S if n == '~SLAB' else _p(n)
ldr.part = part
def main():
    mode, out = sys.argv[1], sys.argv[2]; t = time.time(); P = F.build(supports=mode != 'top'); print(len(P), 'parts', round(time.time() - t), 's')
    bpy.ops.wm.read_factory_settings(use_empty=True); sc = bpy.context.scene
    for i, p in enumerate(P):
        pt = '~SLAB' if p['part'] == '3811' else p['part']; me = lblend.mesh(pt, p['col']); ob = bpy.data.objects.new(f'o{i}', me); ob.matrix_world = lblend.M_bl(p['M']); sc.collection.objects.link(ob)
    print('objects', round(time.time() - t)); L = ldr.LDU; cam = bpy.data.objects.new('cam', bpy.data.cameras.new('cam')); sc.collection.objects.link(cam); sc.camera = cam; cam.data.clip_end = 100
    b = lambda x, y, z: mathutils.Vector((x*L, -z*L, -y*L))
    if mode == 'top':                                                                         # west is left on the plan's x axis; the picture is turned so that parts come in on the left
        w, h = F.XEAST - F.XWEST, F.ZN - F.ZS; H = int(sys.argv[3]) if len(sys.argv) > 3 else 2400; res = (int(H*w/h), H); cam.data.type = 'ORTHO'; cam.data.ortho_scale = max(w, h)*L
        cam.location = b((F.XEAST + F.XWEST)/2, -8000, (F.ZN + F.ZS)/2); cam.rotation_euler = (0, 0, np.pi)
    else:
        res = (1600, 1000); pos, tgt = b(*[float(x) for x in sys.argv[3:6]]), b(*[float(x) for x in sys.argv[6:9]]); cam.location = pos; cam.rotation_euler = (tgt - pos).to_track_quat('-Z', 'Y').to_euler(); cam.data.lens = float(sys.argv[9])
    lblend.workbench(sc, res); sc.display.shading.show_shadows = False; sc.display.render_aa = '8' if mode == 'top' else 'FXAA'; sc.display.shading.background_type = 'VIEWPORT'; sc.display.shading.background_color = (.8, .82, .86)
    sc.render.filepath = out; bpy.ops.render.render(write_still=True); print('done', round(time.time() - t), 's')
main()
