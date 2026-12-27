# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""BOOM TYPE of the KC-10A: cuts the stowed boom of the finished hose type into moving parts, rigs it, adds the telescoping tube and ten lit director lamps, makes the hose static. Numbers: layout.BOOM_RIG.
blender -b IN.blend --python-exit-code 1 -P stages/add_boom.py -- --out OUT.blend [--tex DIR] [--variant side_real] [--set key=value ...]
IN = kc10a_final.blend of the hose type, complete (hose, lights, fake lights, fans). So both types share every step before this one, all pictures and all UVs. --tex = folder with the pictures
(kc10a_boom*.png from paint_boom_texture.py too); default: beside IN.
--variant side_real   side swing 25 deg per unit instead of 12.5.   --set   any number of BOOM_RIG by path: --set telescope.travel=6 side.axis_tilt_deg=0
What it used is written into the scene (kc10_boom_rig): check_boom.py measures against that.

Node tree (each node ONE animation on ONE value about / along ONE axis; all values 0 = the stowed pose of the hose type):
  kc10_boom_lower      42, about Y through the pivot              kc10_boom_pitch   43, same axis, + = up
    kc10_boom_axis     static: the boom's own axes, tilted back by side.axis_tilt_deg
      kc10_boom_side   44, + = to the right wing                 AIR_REFUELING_BOOM_JOINT
        kc10_boom_along   static: X along the telescope toward the pivot          shell, mouth lining
          kc10_boom_hinge   static, on the elevator's hinge line
            kc10_boom_elevlow   42: turns back by the whole swing, so the elevator stays level        kc10_boom_elevtrim   43: turns back too, plus elevator_cmd_deg          elevator with its two pods
              kc10_boom_rudaxisL / R   static, Z along the fin          kc10_boom_rudL / R   44: fin turns back into the airflow, plus rudder_cmd_deg
          kc10_boom_slide   42: inner tube with its nozzle, AIR_REFUELING_BOOM at the nozzle's end
  kc10_fuselage_boomhousing and kc10_fuselage_boomyoke (new, hidden while stowed): fixed
  kc10_boomlamp_L1_on .. R5_on     lit plates over the painted lenses, drawn on 73 (left) / 74 (right) only in their band. Dark = the paint of the hose type
The real KC-10 boom has no ruddervators, so value 71 is keyed nowhere."""
import sys, os, json, math, copy, re, bpy, bmesh
from math import radians, degrees, cos, sin, pi
sys.dont_write_bytecode = True; HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [HERE, os.path.dirname(HERE)]
import numpy as np, layout as L, hose_geom as G, paint_boom_texture as TX
from mathutils import Vector as V, Matrix
from mathutils.bvhtree import BVHTree
A = sys.argv[sys.argv.index('--')+1:]; opt = lambda k, d=None: A[A.index(k)+1] if k in A else d
OUT = os.path.abspath(opt('--out')); TEX = os.path.abspath(opt('--tex', os.path.dirname(bpy.data.filepath))); B = copy.deepcopy(L.BOOM_RIG)
def die(t): print('BOOM ERROR', t); sys.stdout.flush(); os._exit(3)
if v := opt('--variant'):
    if v != 'side_real': die(f'--variant {v}')
    B['side'] = dict(B['side_real'])
for i, a in enumerate(A):
    if a != '--set': continue
    for q in A[i+1:]:
        if q.startswith('--'): break
        k, v = q.split('=', 1); d = B; *p, last = k.split('.')
        for s in p: d = d.get(s) if isinstance(d, dict) else None
        if not isinstance(d, dict) or not isinstance(d.get(last), (int, float)): die(f'--set {k}: no such number in BOOM_RIG')
        d[last] = float(v)
T, LO, TA = B['telescope'], B['lower'], B['tail']
if not hasattr(bpy.types.Object, 'VISIBLE'): bpy.types.Object.VISIBLE = bpy.props.BoolProperty(default=True)      # machine without ED's add-on
sc = bpy.context.scene; sc.frame_start, sc.frame_end = 0, 200; D = bpy.data.objects
if 'kc10_boom_lower' in D: die('this blend already has the boom rig')
SRC = ('kc10_fuselage_boom', 'kc10_fuselage_boom_dark', 'kc10_fuselage_boom_tail')
if miss := [n for n in (*SRC, 'kc10_fuselage_antennas_dark', G.CONNECTOR) if n not in D]: die(f'missing: {miss}')
sc.frame_set(100); bpy.context.view_layer.update()                                          # frame 100 = every value 0
for im in bpy.data.images:                                                                  # a blend from another machine names its own folders
    f = os.path.join(TEX, im.filepath.replace('\\', '/').rsplit('/', 1)[-1]) if im.source == 'FILE' and im.filepath else ''
    if f and os.path.isfile(f): im.filepath = f
    elif f and im.users: die(f'picture {f} is not there')


def fcurves(ad):
    if hasattr(ad.action, 'fcurves'): return list(ad.action.fcurves)
    from bpy_extras import anim_utils
    cb = anim_utils.action_get_channelbag_for_slot(ad.action, ad.action_slot); return list(cb.fcurves) if cb else []
def arg_of(o): m = re.match(r'(\d+)_', o.animation_data.action.name) if o.animation_data and o.animation_data.action else None; return int(m[1]) if m else None
def tris(o): o.data.calc_loop_triangles(); return len(o.data.loop_triangles)


# ================================================================== 1. hose: what is drawn while it is stowed becomes static, every node on a hose value goes
def stow_static():
    def drawn(o):
        while o:
            for c in (fcurves(o.animation_data) if o.animation_data and o.animation_data.action else ()):
                if c.data_path == 'VISIBLE' and c.evaluate(100) < .5: return False
            o = o.parent
        return True
    S = [o for o in D if o.name.startswith(G.PRE) or o.name == G.CONNECTOR]; keep = [(o, o.matrix_world.copy()) for o in S if o.type == 'MESH' and drawn(o)]
    for o in D:
        if arg_of(o) in G.KEYED and o not in S: die(f'{o.name} is keyed on hose value {arg_of(o)} but is no hose part')
    for o, M in keep:
        o.animation_data_clear(); o.parent = None; o.matrix_parent_inverse.identity(); o.data = o.data.copy(); o.data.transform(M); o.matrix_basis = Matrix(); o.data.update()
        if 'VISIBLE' in o: del o['VISIBLE']
        if M.determinant() <= 0: die(f'{o.name}: mirrored')
    k = {o for o, _ in keep}; gone = [o for o in S if o not in k]; n = len(gone)
    for o in gone: D.remove(o, do_unlink=True)
    return sorted((o.name, tris(o)) for o in k), n
kept, gone = stow_static(); print(f'HOSE static: kept {kept}, {gone} hose objects removed')


# ================================================================== 2. the stowed boom of the hose type, taken as its solids (they are separate solids already: no vertex moves, no face is cut)
def pieces(me):
    """vertex sets of the connected solids"""
    r = list(range(len(me.vertices)))
    def f(a):
        while r[a] != a: r[a] = r[r[a]]; a = r[a]
        return a
    for e in me.edges: r[f(e.vertices[0])] = f(e.vertices[1])
    d = {}
    for i in range(len(r)): d.setdefault(f(i), set()).add(i)
    return list(d.values())
def world_pts(o): return np.array([o.matrix_world @ v.co for v in o.data.vertices])
WAS = {n: world_pts(D[n]) for n in SRC}; NT = {n: tris(D[n]) for n in SRC}
def cut(name, rule):
    """rule(lo, hi) -> name of the part a solid belongs to (x aft of the nose, y, z). The object `name` is replaced"""
    o = D[name]; P = WAS[name]; got = {}
    for s in pieces(o.data): q = P[sorted(s)]; q = np.c_[L.NOSE_X-q[:, 0], q[:, 1:]]; got.setdefault(rule(q.min(0), q.max(0)), set()).update(s)
    o.name = name+'_whole'; o.data.name = name+'_whole'
    for n, s in got.items():
        c = o.copy(); c.data = o.data.copy(); c.name = c.data.name = n; sc.collection.objects.link(c); b = bmesh.new(); b.from_mesh(c.data); b.verts.ensure_lookup_table()
        bmesh.ops.delete(b, geom=[v for v in b.verts if v.index not in s], context='VERTS'); b.to_mesh(c.data); b.free()
    D.remove(o, do_unlink=True); return set(got)
F_ = 'kc10_fuselage_'
a = cut(SRC[0], lambda lo, hi: F_+'boomhousing' if hi[0] < 44 else F_+'boomnozzle' if lo[0] > 54 else F_+'boom')
b = cut(SRC[2], lambda lo, hi: F_+'boomfin'+('L' if lo[1] > 0 else 'R') if hi[2]-lo[2] > 1 else F_+'boomelevator')
if a | b != {F_+n for n in ('boomhousing', 'boomnozzle', 'boom', 'boomfinL', 'boomfinR', 'boomelevator')}: die(f'the boom has other solids than expected: {sorted(a | b)}')
PARTS = sorted(a | b)+[SRC[1]]
if sum(tris(D[n]) for n in PARTS) != sum(NT.values()): die('triangles lost while cutting')


# ================================================================== 3. inner tube: starts behind the floor of the mouth (which leans: .37 to .51 m from the nozzle's end where the tube passes), so nothing of it shows while stowed; its neck stands inside the original nozzle
P0 = V(B['pivot']); up0 = B['stowed_up_deg']; ry, rz = (lambda a: Matrix.Rotation(radians(a), 4, 'Y')), (lambda a: Matrix.Rotation(radians(a), 4, 'Z'))
F = Matrix.Translation(P0) @ ry(up0); Fi = F.inverted()                                     # boom axes: X along the telescope toward the pivot, Z up from it
q = np.array([Fi @ V(p) for p in world_pts(D[F_+'boomnozzle'])]); X_ = q[:, 0].min(); e = q[q[:, 0] < X_+.004]; END = V((X_, 0, float((e[:, 2].min()+e[:, 2].max())/2)))      # nozzle's end in boom axes
UP = .030                                                                                   # the tube's middle over the nozzle's (the real one carries its fittings on top): keeps it off the shell's floor
PROF = [(.30, .070, 0), (.505, .070, 0), (.510, .088, 0), (.56, .112, 0), (.60, .121, 0), (.80, .121, 0), (.81, .127, 0), (.885, .127, 0), (.895, .112, 0), (.95, .112, 0), (.96, .118, 0), (1.195, .118, 0), (1.20, .126, 0), (1.355, .126, 0),
        (1.36, .122, 1)]+[(s, .122, 1) for s in (2.30, 3.05, 4.40, 5.35, 5.90)]+[(B['tube_length'], .122, 1)]      # s forward of the nozzle's end, radius, 1 = flat-sided
def tube():
    n = 24; b = bmesh.new(); ul = b.loops.layers.uv.new('UVMap'); rg = []
    def r(R, k, sq): a = 2*pi*k/n; return R if not sq else R*min(1, cos(pi/8)*1.035/cos((a+pi/8) % (pi/4)-pi/8))      # eight flats with slightly rounded corners
    for i, (s, R, sq) in enumerate(PROF):
        up = UP*min(1, max(0, (s-.505)/.055)); rg.append([b.verts.new((END.x+s, r(R, k, sq)*sin(2*pi*k/n), END.z+up+r(R, k, sq)*cos(2*pi*k/n))) for k in range(n)])
    uv = lambda s, k: (s/TX.LEN, 1-(k/n)*TX.TURN/TX.H)
    def face(vs, uvs):
        f = b.faces.new(vs); f.smooth = True
        for l, u in zip(f.loops, uvs): l[ul].uv = u
    for i in range(len(rg)-1):
        s, t = PROF[i][0], PROF[i+1][0]
        for k in range(n): j = (k+1) % n; face((rg[i][k], rg[i+1][k], rg[i+1][j], rg[i][j]), (uv(s, k), uv(t, k), uv(t, k+1), uv(s, k+1)))
    for ring, s, turn in ((rg[0], PROF[0][0], False), (rg[-1], PROF[-1][0], True)):
        c = b.verts.new((ring[0].co.x, 0, sum(v.co.z for v in ring)/n))
        for k in range(n): j = (k+1) % n; face((ring[k], ring[j], c)[::-1 if turn else 1], (uv(s, k), uv(s, k+1), uv(s, k+.5))[::-1 if turn else 1])
    # fairing on top of the end pieces (cable cover), closed, sunk into the tube
    z = END.z+UP; S = ((.80, .9), (.85, 1), (1.45, 1), (1.52, .75)); R2 = []
    for s, k in S: R2.append([b.verts.new((END.x+s, y*k, z+h)) for y, h in ((-.055, .06), (-.055, .06+.075*k), (-.035, .06+.098*k), (.035, .06+.098*k), (.055, .06+.075*k), (.055, .06))])
    c = (1.25/TX.LEN, 1-.02)
    for a_, b_ in zip(R2, R2[1:]):
        for k in range(6): j = (k+1) % 6; face((a_[k], b_[k], b_[j], a_[j]), [c]*4)
    face(R2[0][::-1], [c]*6); face(R2[-1], [c]*6)
    bmesh.ops.recalc_face_normals(b, faces=b.faces); b.normal_update()
    if b.calc_volume(signed=True) < 0: bmesh.ops.reverse_faces(b, faces=b.faces); b.normal_update()
    for ed in b.edges: ed.smooth = ed.calc_face_angle(0) < radians(32)
    me = bpy.data.meshes.new(F_+'boomtube'); b.transform(F); b.to_mesh(me); b.free(); o = D.new(F_+'boomtube', me); sc.collection.objects.link(o); return o
def picture(name, srgb):
    f = os.path.join(TEX, name+'.png')
    if not os.path.isfile(f): die(f'picture {f} is not there: stages/paint_boom_texture.py')
    i = bpy.data.images.load(f); i.name = name; i.colorspace_settings.name = 'sRGB' if srgb else 'Non-Color'; return i
def material(name, like):
    m = bpy.data.materials[like].copy(); m.name = name; return m
IM = {k: picture('kc10a_boom'+k, not k) for k in ('', '_nm', '_roughmet')}
MT, MG = material('Airframe_boom', 'Airframe'), material('BoomGlow', 'LightGlow')
def swap_images(m, d):
    for n in [n for n in m.node_tree.nodes if n.type == 'TEX_IMAGE' and n.image]:
        k = next(k for k in ('_roughmet', '_nm', '') if n.image.name.split('.')[0].endswith(k)); n.image = d[k]
swap_images(MT, IM); swap_images(MG, IM); o = tube(); o.data.materials.append(MT); PARTS.append(o.name)
def yoke():
    """what the lowered boom hangs on: a short fixed block from the housing back to the pivot, everywhere 25 mm inside the stowed shell. GUESS: no photo shows the joint; without it the housing stands empty once the shell's front end swings up into the belly"""
    w = D[F_+'boom']; T_ = BVHTree.FromPolygons([w.matrix_world @ v.co for v in w.data.vertices], [p.vertices[:] for p in w.data.polygons]); n = 20; b = bmesh.new(); ul = b.loops.layers.uv.new('UVMap'); rg = []; xs = (43.56, 43.66, 43.85, 44.10, 44.35, 44.48, 44.58, 44.64); k_ = (.80, .93, 1, 1, 1, .92, .72, .40)
    for x, k in zip(xs, k_):
        lo, hi = (T_.ray_cast(V((L.X(x), .02, z)), V((0, 0, d)))[0].z for z, d in ((-5, 1), (-1, -1))); zc = (lo+hi)/2; hw = T_.ray_cast(V((L.X(x), 2, zc)), V((0, -1, 0)))[0].y; rg.append([b.verts.new((L.X(x), (hw-.025)*k*sin(2*pi*i/n), zc+((hi-lo)/2-.025)*k*cos(2*pi*i/n))) for i in range(n)])
    for p, q in zip(rg, rg[1:]):
        for i in range(n): j = (i+1) % n; b.faces.new((p[i], p[j], q[j], q[i]))
    b.faces.new(rg[0]); b.faces.new(rg[-1]); bmesh.ops.recalc_face_normals(b, faces=b.faces)
    if b.calc_volume(signed=True) < 0: bmesh.ops.reverse_faces(b, faces=b.faces)
    for f in b.faces:
        f.smooth = True
        for l in f.loops: l[ul].uv = TX.SW['gray']
    for ed in b.edges: ed.smooth = ed.calc_face_angle(0) < radians(38)
    me = bpy.data.meshes.new(F_+'boomyoke'); b.to_mesh(me); b.free(); me.materials.append(MT); q = D.new(F_+'boomyoke', me); sc.collection.objects.link(q); return q
yoke()


# ================================================================== 4. rig
def places(names):
    sc.frame_set(100); bpy.context.view_layer.update(); return {n: world_pts(D[n]) for n in names}
BEFORE = places(PARTS)
def action(ob, arg, kind):
    for c in fcurves(ob.animation_data):
        for k in c.keyframe_points: k.interpolation = kind
    ob.animation_data.action.name = f'{arg}_{ob.name}'
def anim(ob, arg, path, axis, keys):
    """one channel: keys [(value, radians or meters)]"""
    ob.animation_data_create(); ob.rotation_mode = 'XYZ'
    for a, v in keys:
        q = [0.0, 0.0, 0.0]; q[axis] = v; setattr(ob, path, q); ob.keyframe_insert(data_path=path, frame=100+100*a)
    action(ob, arg, 'LINEAR'); rot = path == 'rotation_euler'
PW = {}
def empty(name, parent=None, M=Matrix(), size=.3):
    e = D.new(name, None); sc.collection.objects.link(e); e.rotation_mode = 'XYZ'
    if parent: e.parent = parent; e.matrix_parent_inverse.identity()
    e.matrix_basis = M; e.empty_display_size = size; PW[name] = (PW[parent.name] if parent else Matrix()) @ M; return e
def hang(o, parent):
    """under the node, geometry in the node's own axes, own transform = identity"""
    if o.parent or o.animation_data and o.animation_data.action: die(f'{o.name}: has a parent or keys already')
    o.data.transform(PW[parent.name].inverted() @ o.matrix_world); o.parent = parent; o.matrix_parent_inverse.identity(); o.matrix_basis = Matrix(); o.data.update()
def conn(name, parent, p):
    """connector axes: x from the nozzle to the pivot, y down, z left"""
    c = empty(name, parent, Matrix.Translation(p) @ Matrix.Rotation(pi, 4, 'X'), .4)
    try: c.EDMProps.SPECIAL_TYPE = 'CONNECTOR'
    except Exception: c['EDMProps'] = {'SPECIAL_TYPE': 5}
swing = up0+LO['down_deg']; tilt = B['side']['axis_tilt_deg']; pr, sr = B['pitch']['deg_per_unit'], B['side']['deg_per_unit']
n1 = empty('kc10_boom_lower', None, Matrix.Translation(P0)); n2 = empty('kc10_boom_pitch', n1); n3 = empty('kc10_boom_axis', n2, ry(up0-tilt)); n4 = empty('kc10_boom_side', n3)
n5 = empty('kc10_boom_along', n4, ry(tilt)); n6 = empty('kc10_boom_slide', n5)
turn = lambda ob, arg, axis, deg: anim(ob, arg, 'rotation_euler', axis, [(-1, -radians(deg)), (0, 0), (1, radians(deg))])
def lowering(ob, deg): anim(ob, LO['value'], 'rotation_euler', 1, [(LO['v0'], 0), (LO['v1'], radians(deg)), (1, radians(deg))])
lowering(n1, -swing); turn(n2, B['pitch']['value'], 1, pr); turn(n4, B['side']['value'], 2, sr)
anim(n6, T['value'], 'location', 0, [(0, 0), (T['v0'], 0), (T['v1'], -T['travel'])]+([(1, -T['travel'])] if T['v1'] < 1 else []))
n7 = empty('kc10_boom_hinge', n5, Fi @ Matrix.Translation((L.X(TA['hinge_x']), 0, TA['hinge_z']))); n8 = empty('kc10_boom_elevlow', n7); n9 = empty('kc10_boom_elevtrim', n8)      # its axes = the aircraft's
lowering(n8, swing); turn(n9, B['pitch']['value'], 1, -(pr+TA['elevator_cmd_deg']))
for s, k in ((1, 'L'), (-1, 'R')):
    p = BEFORE[F_+'boomfin'+k]; lo, hi = (p[p[:, 2] < p[:, 2].min()+.02].mean(0), p[p[:, 2] > p[:, 2].max()-.02].mean(0)); z = V((0, hi[1]-lo[1], hi[2]-lo[2])).normalized(); x = V((1, 0, 0)); c = V(p.mean(0)); c.x = L.X(TA['hinge_x'])      # Z along the span, square to the flight direction
    M = Matrix((x, z.cross(x), z)).transposed().to_4x4(); M.translation = c; h = empty('kc10_boom_rudaxis'+k, n9, PW[n9.name].inverted() @ M); m = empty('kc10_boom_rud'+k, h); turn(m, B['side']['value'], 2, -(sr+TA['rudder_cmd_deg'])); hang(D[F_+'boomfin'+k], m)
hang(D[F_+'boomelevator'], n9)
for k, n in (('boom', n5), ('boom_dark', n5), ('boomnozzle', n6), ('boomtube', n6)): hang(D[F_+k], n)
conn(B['connectors']['nozzle'], n6, END); conn(B['connectors']['joint'], n4, (0, 0, 0))
print(f'TUBE {B["tube_length"]:.2f} m long, nozzle {-END.x:.3f} m along the axis from the pivot and {END.z:+.3f} m over it; travel {T["travel"]} m on 42 = {T["v0"]} .. {T["v1"]} ({T["travel"]/(T["v1"]-T["v0"]):.1f} m per unit); {B["tube_length"]-T["travel"]:.2f} m stay behind the nozzle\'s stowed place')


# ================================================================== 5. pilot director lights: lit plates over the painted lenses
DR = L.LIGHTS['pilot_director']; a0, a1 = DR['x']; ln = a1-a0; yc = abs(DR['y'][0]); bands = B['director']['bands']; COL = ('red', 'amber', 'green', 'amber', 'red'); count = 0      # colors: our choice
so = D['kc10_fuselage_antennas_dark']; ST = BVHTree.FromPolygons([so.matrix_world @ v.co for v in so.data.vertices], [p.vertices[:] for p in so.data.polygons])
def on_strip(x, y):
    p, n, _, _ = ST.ray_cast(V((x, y, -6)), V((0, 0, 1)))
    if p is None or p.z > -2.5 or p.z < -3.2: die(f'no director strip at {x:.2f}, {y:.2f}')
    return p, n
def plate(name, x0, s, shape):
    """shape = [(u aft, half width)] along the strip; a closed flat body: lit face 5 mm proud of the strip, back 6 mm inside it"""
    b = bmesh.new(); ul = b.loops.layers.uv.new('UVMap'); top, bot = [], []
    for u, w in shape:
        r = [on_strip(x0-u, s*yc+w*v) for v in (-1, 0, 1)]; top.append([b.verts.new(p+n*.005) for p, n in r]); bot.append([b.verts.new(p-n*.006) for p, n in r])
    def f(*v): b.faces.new(v).smooth = True
    for i in range(len(shape)-1):
        for j in (0, 1): f(top[i][j], top[i][j+1], top[i+1][j+1], top[i+1][j]); f(bot[i][j], bot[i+1][j], bot[i+1][j+1], bot[i][j+1])
        for j in (0, 2): f(top[i][j], top[i+1][j], bot[i+1][j], bot[i][j])
    for i in (0, -1):
        for j in (0, 1): f(top[i][j], top[i][j+1], bot[i][j+1], bot[i][j])
    bmesh.ops.recalc_face_normals(b, faces=b.faces)
    if b.calc_volume(signed=True) < 0: bmesh.ops.reverse_faces(b, faces=b.faces)
    for ed in b.edges: ed.smooth = ed.calc_face_angle(0) < radians(38)
    me = bpy.data.meshes.new(name); b.to_mesh(me); b.free(); me.materials.append(MG); o = D.new(name, me); sc.collection.objects.link(o); return o
def visible(o, arg, a, b):
    f = [round(100+100*x) for x in (a, b)]; o.animation_data_create()
    for t_, on in [(0, False), (f[0]-1, False), (f[0], True)]+([(f[1]-1, True), (f[1], False), (200, False)] if f[1] <= 200 else [(200, True)]): o.VISIBLE = on; o.keyframe_insert(data_path='VISIBLE', frame=t_)
    action(o, arg, 'CONSTANT')
for q_, s, arg in (('L', 1, B['director']['left']), ('R', -1, B['director']['right'])):
    for i, t in enumerate(B['director']['at'][q_]):
        x0 = L.X(a0+t*ln); H = [k/6 for k in range(7)]
        if q_ == 'R': shape = [(-.13+.26*k, .115) for k in H]                                # over the small painted bar, as wide as the strip's black field allows
        elif i == 2: shape = [(-.252+.504*k, .09) for k in H]                                # the green box
        else: shape = [(-.199+.398*k, max(.012, .12*(1-k if i < 2 else k))) for k in H]      # triangles, points toward the middle
        o = plate(f'kc10_boomlamp_{q_}{i+1}_on', x0, s, shape); u, v = TX.SW[COL[i]]
        for l in o.data.uv_layers[0].data: l.uv = (u, v)
        b_ = i if q_ == 'L' else 4-i; visible(o, arg, bands[b_], bands[b_+1]); count += tris(o)     # 73 lights the FRONT lamp first, 74 the REAR lamp first

sc['kc10_boom_rig'] = json.dumps(B)
AFTER = places(PARTS); w = max(float(np.abs(AFTER[n]-BEFORE[n]).max()) for n in PARTS)
from mathutils.kdtree import KDTree
P = np.concatenate([AFTER[n] for n in PARTS if n != F_+'boomtube']); Q = np.concatenate(list(WAS.values())); kd = KDTree(len(P)); [kd.insert(p, i) for i, p in enumerate(P)]; kd.balance(); r = max(kd.find(p)[2] for p in Q)
print(f'STOWED all values 0: every one of the {len(Q)} input boom vertices is there ({len(P)} now), largest distance {r*1000:.4f} mm; largest move by the rig {w*1000:.4f} mm')
if w > 1e-4 or r > 1e-4 or len(P) != len(Q): die('the stowed pose differs from the input pose')
bpy.data.orphans_purge(do_local_ids=True, do_linked_ids=True, do_recursive=True)
print(f'LAMPS 10 lit plates ({count} triangles)'); os.makedirs(os.path.dirname(OUT), exist_ok=True)
sc.frame_set(100); bpy.ops.wm.save_as_mainfile(filepath=OUT, relative_remap=False); print('BOOM ADDED', OUT)
