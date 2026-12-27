# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""KC-10A Extender, FIRST STAGE of the build chain: five part families + material + connectors + 17 collision shells.
blender -b -P build_kc10.py -- --out DIR [--force]          (no input file; Blender 4.5 and 5.x)
Writes DIR/kc10a.blend and DIR/kc10a_travis.png (plain gray placeholder; the paint stage replaces it).
SAVED STATE: frame 200 = every value at +1 = gear DOWN; frame 100 = gear up. No hose, no lenses, no UV layer on the visible parts.
--force: save even when check_scene fails. Exit 3 on an error (nothing saved). Chain: NOTES.md."""
import sys, os, math, traceback
HERE = os.path.dirname(os.path.abspath(__file__)); sys.dont_write_bytecode = True
sys.path[:0] = [os.path.join(HERE, d) for d in ('parts', 'tools', 'stages')]+[HERE]
import bpy, bmesh
from mathutils import Vector
import rlib as R, layout as L, lights_kc10 as LT
import part_fuselage, part_wing, part_tail, part_engines, part_gear
TEXTURE_IMAGE = 'kc10a_travis'                                       # the paint stage writes this picture
GEAR_SHELLS = ('FRONT_GEAR_BOX', 'LEFT_GEAR_BOX', 'RIGHT_GEAR_BOX'); WARN = []
DROP_SHELLS = ('CENTER_GEAR_BOX',)                                   # part_gear builds it; the entry has no damage cell for it
ENGINE_CONNECTORS = (('Engine_1', L.ENGINES[0]), ('Engine_2', L.ENGINES[1]), ('Engine_3', L.TAIL_ENGINE))      # left, right, tail = order of the nozzles in the entry, not the aircraft's numbers


def warn(t): WARN.append(t); print('WARNING', t)
def die(t): print('BUILD ERROR', t); sys.stdout.flush(); os._exit(3)     # an exception leaves blender -b with exit code 0
def tris(o): o.data.calc_loop_triangles(); return len(o.data.loop_triangles)


def mark(obj, kind):                                                # with the exporter add-on, or without it as plain properties
    if hasattr(obj, 'EDMProps'): obj.EDMProps.SPECIAL_TYPE = kind
    else: obj['EDMProps'] = {'SPECIAL_TYPE': {'COLLISION_SHELL': 4, 'CONNECTOR': 5}[kind]}


def material(out):
    """Principled + Image Texture (image TEXTURE_IMAGE) into Base Color + UV Map node `UVMap`"""
    n = TEXTURE_IMAGE; img = bpy.data.images.new(n, 64, 64, alpha=False); img.colorspace_settings.name = 'sRGB'
    img.pixels.foreach_set([*(c/255 for c in L.COLORS['body']['v']), 1.0]*(64*64)); img.file_format = 'PNG'; img.filepath_raw = os.path.join(out, n+'.png'); img.save()
    m = R.material(L.MATERIAL, (.216, .247, .271), .5); t = m.node_tree; p = next(q for q in t.nodes if q.type == 'BSDF_PRINCIPLED')
    i = t.nodes.new('ShaderNodeTexImage'); i.image = img; i.location = (-420, 260)
    u = t.nodes.new('ShaderNodeUVMap'); u.uv_map = 'UVMap'; u.location = (-650, 260)
    t.links.new(u.outputs['UV'], i.inputs['Vector']); t.links.new(i.outputs['Color'], p.inputs['Base Color']); return m


def connector(name, pos, rot=(0, 0, 0)):
    o = bpy.data.objects.new(name, None); bpy.context.scene.collection.objects.link(o); o.location = pos; o.rotation_mode = 'XYZ'; o.rotation_euler = rot; o.empty_display_size = .2; mark(o, 'CONNECTOR')
    print(f'connector {name:16} model {tuple(round(c, 3) for c in pos)}  DCS {tuple(round(c, 3) for c in L.dcs(*pos))}')


# ------------------------------------------------------------------ collision shells
def shell(name, rings, mat):
    """low closed hull through equal rings of points"""
    b = R.new(); R.loft(b, [[Vector(p) for p in r] for r in rings], cap0='flat', cap1='flat'); bmesh.ops.triangulate(b, faces=list(b.faces)); R.fix_outward(b)
    if any(len(e.link_faces) != 2 for e in b.edges) or b.calc_volume(signed=True) <= 0: die(f'collision shell {name} is not a closed outward solid')
    b.loops.layers.uv.verify(); me = bpy.data.meshes.new(name); b.to_mesh(me); b.free(); me.uv_layers[0].name = 'UVMap'
    o = bpy.data.objects.new(name, me); bpy.context.scene.collection.objects.link(o); me.materials.append(mat)
    if o.name != name or me.name != name: die(f'{name} exists already')
    o.display_type = 'WIRE'; o.hide_render = True; mark(o, 'COLLISION_SHELL')


def shells(mat):
    """low hulls about 3 % inside the skin; the three gear boxes come from part_gear"""
    X = L.X; k = .97
    def full(x):                                                    # six-sided tube
        t, b = L.body_z(x); w = L.body_half_width(x); z = (t+b)/2
        return [(X(x), y*w*k, z+h*(t-b)/2*k) for y, h in ((-.5, -.88), (.5, -.88), (1, .06), (.5, .88), (-.5, .88), (-1, .06))]
    def half(x, s):                                                 # upper (s 1) or lower (s -1) half
        t, b = L.body_z(x); e = t if s > 0 else b; w = L.body_half_width(x)
        return [(X(x), y*w*k, h*e*k) for y, h in ((-1, 0), (1, 0), (.86, .5), (.46, .88), (-.46, .88), (-.86, .5))]
    x0, x1 = 7.5, 37.5
    shell('COCKPIT', [full(x) for x in (.3, 2.6, x0)], mat)
    shell('FUSELAGE_TOP', [half(x, 1) for x in (x0, 12.0, x1)], mat); shell('FUSELAGE_BOTTOM', [half(x, -1) for x in (x0, 12.0, x1)], mat)
    shell('TAIL_BOTTOM', [full(x) for x in (x1, 44.0, 51.0)], mat)
    def rib(y):
        a, b = part_wing.chord_at(y); xs = (a-.03*(a-b), a-.35*(a-b), a-.90*(a-b)); z = lambda x, u: part_wing.wing_surface_z(x, y, upper=u)
        return [(x, y, z(x, False)) for x in xs]+[(x, y, z(x, True)) for x in xs[::-1]]
    m = lambda r: [(x, -y, z) for x, y, z in r]; E, T = L.ENGINE, L.TAIL_ENGINE; toe = math.tan(math.radians(E['toe_in_deg']))
    hexa = lambda x, y, z, r: [(X(x), y+r*math.cos(math.tau*(i+.5)/6), z+r*math.sin(math.tau*(i+.5)/6)) for i in range(6)]
    nac = lambda s, r, dz: hexa(E['lip_x']+s, E['y']+s*toe, E['axis_z']+dz, r)
    def st(y):
        a, b = part_tail.stab_edges(y); h = part_tail._tab(part_tail.STAB_ROWS, y, 2)*.8; p = lambda u, t: tuple(part_tail.stab_point(y, a+u*(b-a), u, t)); return [p(.04, -h*.4), p(.04, h*.4), p(.40, h), p(.90, h*.3), p(.90, -h*.3), p(.40, -h)]
    for s, g in (('L', lambda r: r), ('R', m)):
        shell(f'WING_{s}_IN', [g(rib(y)) for y in (3.0, 6.0, 9.48, 14.5)], mat); shell(f'WING_{s}_OUT', [g(rib(y)) for y in (14.5, 20.0, 24.8)], mat)
        shell(f'ENGINE_{s}_VNUTR', [g(nac(d, r, z)) for d, r, z in ((.15, 1.15, .02), (2.4, 1.32, 0), (4.0, 1.20, .03), (6.2, .55, .02))], mat)
        shell(f'STABILIZER_{s}_IN', [g(st(y)) for y in (1.0, 5.4, 10.4)], mat)
    shell('ENGINE_L_VNESHN', [hexa(x, 0, z, r) for x, z, r in ((41.9, 4.75, 1.24), (46.0, 4.72, 1.36), (51.0, 4.52, 1.26), (54.3, 4.33, .56))], mat)      # the TAIL engine
    fr = part_tail.FIN_ROWS; h = lambda z: part_tail._tab(fr, z, 2)*.9
    fin = lambda z: [(X(part_tail._tab(fr, z)+.12), y, z) for y in (-.3*h(z), .3*h(z))]+[(X(.6*part_tail._tab(fr, z)+.4*part_tail.fin_te(z)), h(z), z), (X(part_tail.fin_te(z)-.12), .03, z), (X(part_tail.fin_te(z)-.12), -.03, z), (X(.6*part_tail._tab(fr, z)+.4*part_tail.fin_te(z)), -h(z), z)]
    shell('FIN_L_BOTTOM', [fin(6.7), fin(12.2)], mat)
    for n in GEAR_SHELLS:
        o = bpy.data.objects[n]
        if not o.data.materials: o.data.materials.append(mat)       # part_gear leaves them without a material slot
        if not o.data.uv_layers: o.data.uv_layers.new(name='UVMap')


def drop_shells():
    """the family's fourth gear box goes: one mesh object, nothing hangs on it"""
    for n in DROP_SHELLS:
        o = bpy.data.objects.get(n)
        if o is None: warn(f'{n}: not built any more, take it out of DROP_SHELLS'); continue
        if o.children or o.animation_data: die(f'{n} carries children or keys: not a plain cell')
        me = o.data; bpy.data.objects.remove(o); bpy.data.meshes.remove(me); print('dropped', n, '(no cell in the entry)')


def table():
    fam = {}
    for o in bpy.data.objects:
        if R.is_visual(o) and o.name not in L.COLLISION_SHELLS: f = o.name.split('_')[1]; fam.setdefault(f if f in L.BUDGET else 'OTHER', []).append(tris(o))
    print(f'\n{"family":12}{"objects":>8}{"triangles":>11}{"budget":>9}')
    for f in [*L.BUDGET, *(['OTHER'] if 'OTHER' in fam else [])]:
        t = fam.get(f, []); b = L.BUDGET.get(f, 0); print(f'{f:12}{len(t):8}{sum(t):11}{b:9}  {"" if sum(t) <= b else "OVER BUDGET"}')
        if sum(t) > b: warn(f'{f}: {sum(t)} triangles, budget {b}')
    print(f'{"total":12}{sum(map(len, fam.values())):8}{sum(map(sum, fam.values())):11}{sum(L.BUDGET.values()):9}')
    sh = {n: tris(bpy.data.objects[n]) for n in L.COLLISION_SHELLS if n in bpy.data.objects}; miss = set(L.COLLISION_SHELLS)-set(sh)
    if miss: die(f'collision shells missing: {sorted(miss)}')
    print('collision shells', len(sh), sh, 'together', sum(sh.values()))
    if sum(sh.values()) >= 600: die('collision shells: 600 triangles or more')


def main():
    A = sys.argv[sys.argv.index('--')+1:]; out = os.path.abspath(A[A.index('--out')+1]); os.makedirs(out, exist_ok=True)
    R.clear_scene(); sc = bpy.context.scene; sc.frame_start, sc.frame_end = 0, 200; sc.frame_set(200)
    mat = material(out); ctx = dict(body_cutters=part_gear.body_cutters(), wing_cutters=part_gear.wing_cutters())       # wells and leg bays are cut by the gear family
    for m in (part_fuselage, part_wing, part_tail, part_engines, part_gear): print('----', m.__name__); m.build(mat, ctx)
    drop_shells()
    if not part_fuselage.check_guide(): die('hose guide blocked (part_fuselage.check_guide)')
    sc.frame_set(200); bpy.context.view_layer.update()
    for n, (p, r) in LT.connectors(LT.points()).items(): connector(n, p, r)
    for n, e in ENGINE_CONNECTORS: connector(n, e['exit'])
    shells(mat)
    for o in bpy.data.objects:
        if o.type == 'MESH' and [m.name for m in o.data.materials if m] != [L.MATERIAL]: die(f'{o.name}: materials {[m and m.name for m in o.data.materials]}, want {L.MATERIAL} alone')
        if any(abs(o.matrix_parent_inverse[i][j]-(i == j)) > 1e-6 for i in range(4) for j in range(4)): die(f'{o.name}: parent-inverse is not the identity, the exporter ignores it')
        if o.matrix_world.determinant() < 0: die(f'{o.name}: negative scale')
    table()
    try: R.check_scene()
    except R.RlibError as e:
        if '--force' not in A: die(str(e))
        warn('SAVED WITH ERRORS (--force): '+str(e))
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(out, 'kc10a.blend'), relative_remap=True)
    print(f'\nBUILD {"with "+str(len(WARN))+" WARNING(S):" if WARN else "clean"}', *WARN, sep='\n  '); sys.stdout.flush()


if __name__ == '__main__':
    try: main()
    except Exception as e: traceback.print_exc(); die(repr(e))
