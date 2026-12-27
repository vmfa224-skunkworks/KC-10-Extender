# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""The ONE trailing hose of the KC-10A (centerline station, starboard of the boom pivot): hose, sleeve, coupling, basket, connector Drogue1, reel, swing, baked waves.
blender -b IN.blend -P stages/add_hose.py -- --out OUT.blend [--bake FILE] [--drogue-png kc10_drogue.png] [--no-wave]
Numbers: layout.py through hose_geom.py. Works on any blend; Blender 4.5 and 5.x. How it is built: NOTES.md. No signal lamps: none in any photo.
--no-wave leaves out the extra hose shapes on values 950 to 952, which the mod does not use.

Node tree (every node has ONE animation on ONE argument about / along ONE axis; names kc10_hose_*):
  swingv, swingh                       swing at the exit, 10 deg per unit
    line                               static, local -X = straight line exit -> hub
      reel, lift                       hub along / across that line (reel value)
        level                          static, back to aircraft axes
          Drogue1                      connector
          tilt                         coupling and hose direction (reel value)
            coupling  basket (folds)  hubdisc (stowed only)  sleeve
            j1r ..                     joints from the sleeve into the tunnel: r = reel curve, slinky, droop, whip; two hose pieces p<n>a, p<n>b each
    throatreel, throatdroop, throat, throatv2, throath2, throat2 .. 4      fixed hose from .45 m behind the exit through the end wall; the sliding hose ends round it"""
import sys, os, math, json, bpy, bmesh
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import hose_geom as G
from mathutils import Vector as V
args = sys.argv[sys.argv.index('--') + 1:]; opt = lambda k, d=None: args[args.index(k) + 1] if k in args else d
OUT = os.path.abspath(opt('--out')); os.makedirs(os.path.dirname(OUT), exist_ok=True); BAKEF = opt('--bake', os.path.join(HERE, 'hose_bake_kc10.json')); lay = G.layout; h = G.HOSE; PRE = G.PRE; REEL, (UD, LR) = G.REEL, G.SWING
SWING = math.radians(10); UNIT = math.radians(30); ROLL = math.radians(-90)      # connector roll: the axes DCS expects of a Drogue1 connector

if not hasattr(bpy.types.Object, 'VISIBLE'): bpy.types.Object.VISIBLE = bpy.props.BoolProperty(default=True)     # machine without ED's add-on
sc = bpy.context.scene; sc.frame_start, sc.frame_end = 0, 200
old = [o.name for o in bpy.data.objects if o.name.startswith(PRE) or o.name.startswith('Drogue')]
if old: raise SystemExit('this blend already has a hose: ' + old[0])
mat = bpy.data.materials.get('Drogue') or bpy.data.materials.new('Drogue'); mat.use_nodes = True      # atlas of stages/paint_drogue_texture.py
nt = mat.node_tree; bsdf = next(n for n in nt.nodes if n.type == 'BSDF_PRINCIPLED'); tex = nt.nodes.new('ShaderNodeTexImage')
if opt('--drogue-png'): im = bpy.data.images.load(os.path.abspath(opt('--drogue-png'))); im.name = 'kc10_drogue'; tex.image = im
nt.links.new(tex.outputs['Color'], bsdf.inputs['Base Color']); bsdf.inputs['Roughness'].default_value = 0.6

def fcurves(ad):
    if hasattr(ad.action, 'fcurves'): return list(ad.action.fcurves)
    from bpy_extras import anim_utils
    cb = anim_utils.action_get_channelbag_for_slot(ad.action, ad.action_slot); return list(cb.fcurves) if cb else []
def action(ob, arg, kind):
    for c in fcurves(ob.animation_data):
        for k in c.keyframe_points: k.interpolation = kind
    ob.animation_data.action.name = f'{arg}_{ob.name}'
def anim(ob, arg, path, axis, keys):
    """one channel: keys [(argument, radians or meters)]"""
    ob.animation_data_create(); ob.rotation_mode = 'XYZ'
    for a, v in keys: q = [0.0, 0.0, 0.0]; q[axis] = v; setattr(ob, path, q); ob.keyframe_insert(data_path=path, frame=100 + 100 * a)
    action(ob, arg, 'LINEAR'); rot = path == 'rotation_euler'
def vis(ob, keys):
    """on the reel value; keys [(frame, drawn)]"""
    ob.animation_data_create()
    for f, v in keys: ob.VISIBLE = v; ob.keyframe_insert(data_path='VISIBLE', frame=f)
    action(ob, REEL, 'CONSTANT')
def link(ob, parent):
    sc.collection.objects.link(ob)
    if parent: ob.parent = parent; ob.matrix_parent_inverse.identity()
    return ob
def empty(name, parent=None, loc=(0, 0, 0), size=0.08): e = link(bpy.data.objects.new(name, None), parent); e.location = loc; e.empty_display_size = size; return e
class Mesh:
    def __init__(s): s.b = bmesh.new(); s.uv = s.b.loops.layers.uv.new('UVMap')
    def v(s, x, y, z): return s.b.verts.new((x, y, z))
    def f(s, vs, uvs):
        f = s.b.faces.new(vs); f.smooth = True
        for lp, q in zip(f.loops, uvs): lp[s.uv].uv = q
    def revolve(s, prof, seg, u0, uw, vs, cap0=None, cap1=None, closed=False):
        """prof [(x, r)] from front to back, outside first; faces look away from the axis on the way back"""
        R = [[s.v(x, r * math.cos(math.tau * k / seg), r * math.sin(math.tau * k / seg)) for k in range(seg)] for x, r in prof]; n = len(R)
        for a in range(n if closed else n - 1):
            b = (a + 1) % n; va = vs[a]; vb = vs[b] if b else 2 * vs[-1] - vs[-2]
            for k in range(seg): j = (k + 1) % seg; ua, ub = u0 + uw * k / seg, u0 + uw * (k + 1) / seg; s.f((R[a][j], R[a][k], R[b][k], R[b][j]), ((ub, va), (ua, va), (ua, vb), (ub, vb)))
        if cap0: s.f(R[0], [cap0] * seg)
        if cap1: s.f(R[-1][::-1], [cap1] * seg)
    def make(s, name, parent, sharp=35):
        me = bpy.data.meshes.new(name); s.b.normal_update()
        for e in s.b.edges:
            if len(e.link_faces) == 2 and e.calc_face_angle(0) > math.radians(sharp): e.smooth = False
        s.b.to_mesh(me); s.b.free(); me.materials.append(mat); return link(bpy.data.objects.new(name, me), parent)

# ---- reel curves, waves, throat
T = h.reel_table(); J = None if '--no-wave' in args else json.load(open(BAKEF)); BAKE = J['tables'] if J else []; FA = round(100 + 100 * G.A1)      # from frame FA on the throat is drawn
if J:
    assert (J['segments'], J['segment_m'], J['rigid_m'], J['rooted'], J['unit_deg']) == (h.NJ, G.SL, round(h.RIG, 3), 'basket', 30), 'bake file is for another hose'
    assert all(len(t['joints']) == h.NJ and t['keys'][0] == 0 and all(c[0] == 0 for c in t['joints']) for t in BAKE), 'every table must be zero at key 0'
warg = lambda t: G.WAVE[G.WAVES.index(t['name'])]; DR = next((t for t in BAKE if t['name'] == 'droop'), None); DROOP_T = []; r1 = h.rest(1.0)[0]
for i in range(len(DR['keys']) if DR else 0):          # turn of the drooped hose about the exit, over the .4 m behind it: its drawn end is pulled out to there
    ph, f = [], 0.0
    for j in range(h.NJ + 1): f += UNIT * DR['joints'][j - 1][i] if j else 0.0; ph.append(r1[j] + f)
    p = h.chain(ph, 1.0); DROOP_T.append(math.atan2(G.at(p, 0) - G.at(p, -.4), .4))
DROOP_T = [d - DROOP_T[0] for d in DROOP_T]
def drawn_from(s_aft, hide):
    """first frame (reel value) at which the hose piece starting s_aft m from the hub is less than `hide` inside the exit"""
    t = s_aft - hide; arc = T['arc']; a = 0 if t < arc[0][1] else next((b[0] + (c[0] - b[0]) * (t - b[1]) / (c[1] - b[1]) for b, c in zip(arc, arc[1:]) if c[1] > t >= b[1]), 2); return max(101, math.floor(100 + 100 * a))
def piece_keys(s_aft):
    lo, hi = drawn_from(s_aft, h.HIDE_LOW), max(FA, drawn_from(s_aft, h.HIDE)); k = [(0, False)]
    if lo < FA: k += [(lo - 1, False), (lo, True)] + ([(FA - 1, True), (FA, False)] if hi > FA else [])
    if (hi > FA or lo >= FA) and hi <= 200: k += [(hi - 1, False), (hi, True)] if hi - 1 > k[-1][0] else [(hi, True)]
    return k + ([(200, k[-1][1])] if k[-1][0] < 200 else [])

def basket_mesh(m):
    """38 thin bright ribs in a straight cone, two wire rings, a cloth band with a tab in every cell and a slightly wavy cord round the rim (basket_face_f18e, basket_close_f18_2008). Own object: it folds"""
    RB, N = G.RB, G.RIBS; ur = lambda t, k: t + (0 if k is None else k); path = [(.012, .112), (-.23, .213), (-.488, .322)]; rad = lambda x: G.at([(-a, b) for a, b in path], -x)
    P = lambda x, r, t: m.v(x, r * math.cos(t), r * math.sin(t)); at = lambda k: math.tau * (k + .5) / N
    for k in range(N):                                                                        # ribs: three-sided rods, 10 mm wide outside, 9 deep
        t = at(k); rg = [[P(x, r + .003, t - .005 / r), P(x, r + .003, t + .005 / r), P(x + .002, r - .006, t)] for x, r in path]
        for i in range(2):
            for j in range(3): n = (j + 1) % 3; p, q = .28 + .09 * i, .28 + .09 * (i + 1); u = (.81, .87, .93)[j]; m.f((rg[i][n], rg[i][j], rg[i + 1][j], rg[i + 1][n]), ((u + .05, p), (u, p), (u, q), (u + .05, q)))
        m.f(rg[0], [(.87, .29)] * 3); m.f(rg[2][::-1], [(.87, .45)] * 3)
    for x in (-.17, -.29):                                                                    # wire rings
        r = rad(x) + .001; rg = [[P(x + a, r + b, at(k)) for a, b in ((-.0025, .002), (.0025, .002), (0, -.003))] for k in range(N)]
        for k in range(N):
            for j in range(3): n = (j + 1) % 3; m.f((rg[k][j], rg[k][n], rg[(k + 1) % N][n], rg[(k + 1) % N][j]), [(.87, .40)] * 4)
    x0, x1 = -.345, -.425; m.revolve([(x0, rad(x0) + .006), (x1, rad(x1) + .007), (x1, rad(x1) - .001), (x0, rad(x0) - .002)], N, .77, .21, [.005, .065, .070, .130], closed=True)      # cloth band: outside v .005-.065, inside .070-.130
    for k in range(N):                                                                        # cloth tabs from the band to the cord: sky shows between them
        a, b = at(k) + .32 * math.tau / N, at(k) + .68 * math.tau / N; c, d = at(k) + .12 * math.tau / N, at(k) + .88 * math.tau / N; xa, xb = -.420, -.490
        A = [P(xa, rad(xa) + .005, c), P(xa, rad(xa) + .005, d), P(xb, .324, b), P(xb, .324, a)]; B = [P(xa, rad(xa), c), P(xa, rad(xa), d), P(xb, .318, b), P(xb, .318, a)]; uv = lambda v: [(.775, v), (.795, v), (.790, v + .04), (.780, v + .04)]
        m.f(A, uv(.14)); m.f(B[::-1], uv(.14)[::-1])
        for i in range(4): j = (i + 1) % 4; m.f((A[j], A[i], B[i], B[j]), [(.785, .15)] * 4)
    q = .0075; m.revolve([(-.485, RB - q), (-.4925, RB), (-.50, RB - q), (-.4925, RB - 2 * q)], N, .77, .21, [.185, .195, .205, .215], closed=True)      # cord
    bmesh.ops.recalc_face_normals(m.b, faces=m.b.faces)
    for v in m.b.verts:                                                                       # the rim is not a perfect circle: up to 4 % in, 12 mm forward
        x, y, z = v.co; k = G.sm((-x - .28) / .15); t = math.atan2(z, y); w = 1 - k * .02 * (1 - (.6 * math.sin(5 * t + .6) + .4 * math.sin(3 * t))); v.co = (x + k * .006 * (1 + math.sin(4 * t + 1)), y * w, z * w)

made = []; ex = V(h.EXIT); nm = lambda part: PRE + part
# ---- swing, reel
p1 = empty(nm('swingv'), None, ex, .3); p2 = empty(nm('swingh'), p1)
for o, a, ax in ((p1, UD, 1), (p2, LR, 2)): anim(o, a, 'rotation_euler', ax, [(-1, -SWING), (0, 0), (1, SWING)])
ln = empty(nm('line'), p2); ln.rotation_euler = (0, -h.LINE, 0)                      # local +X = up the line, toward the tunnel
rl = empty(nm('reel'), ln); anim(rl, REEL, 'location', 0, [(a, -v) for a, v in T['along']])
lf = empty(nm('lift'), rl); anim(lf, REEL, 'location', 2, T['across'])
lv = empty(nm('level'), lf); lv.rotation_euler = (0, h.LINE, 0)
d = empty(G.CONNECTOR, lv, (0, 0, 0), .2); d.rotation_euler = (ROLL, 0, 0)
try: d.EDMProps.SPECIAL_TYPE = 'CONNECTOR'
except Exception: d['EDMProps'] = {'SPECIAL_TYPE': 5}
tl = empty(nm('tilt'), lv); anim(tl, REEL, 'rotation_euler', 1, [(a, -v) for a, v in T['tilt']])
# ---- coupling. Not drawn while the hub is in the tunnel: the folded ribs are narrower there than the white dome, and the photo of the stowed basket shows only dark in the middle
FH = round(100 + 100 * G.A0)
m = Mesh(); m.revolve([(x, r) for x, r, _ in G.COUPLING], 20, .27, .21, [v for *_, v in G.COUPLING], (.62, .02), (.62, .02)); cp = m.make(nm('coupling'), tl); made.append(cp); vis(cp, [(0, False), (FH - 1, False), (FH, True), (200, True)])
m = Mesh(); basket_mesh(m); bk = m.make(nm('basket'), tl, 30); made.append(bk); bk.animation_data_create()
for a, l, s in h.FOLDS: bk.scale = (l, s, s); bk.keyframe_insert(data_path='scale', frame=100 + 100 * a)
action(bk, REEL, 'LINEAR')
m = Mesh(); m.revolve([(.016, h.FOLD * .113), (.010, h.FOLD * .113)], 10, .60, .02, [.02, .03], (.62, .02), (.62, .02)); hc = m.make(nm('hubdisc'), tl); made.append(hc); vis(hc, [(0, True), (FH - 1, True), (FH, False), (200, False)])      # black middle of the stowed basket
m = Mesh(); r = G.SLEEVE_R; m.revolve([(h.RIG + .004, G.HR - .001), (h.RIG - .002, r - .001), (h.RIG - .012, r), (G.DOME, r)], 14, .52, .21, [.86, .85, .83, .30], (.62, .02), (.62, .02)); made.append(m.make(nm('sleeve'), tl))
# ---- hose: joints from the sleeve into the tunnel
par = tl; vt = lambda s: 1 - s / G.VLEN
for j in range(h.NJ):
    n = empty(nm(f'j{j + 1}r'), par, (h.RIG if j == 0 else G.SL, 0, 0)); par = n
    if any(abs(v) > 1e-9 for _, v in T['joints'][j]): anim(n, REEL, 'rotation_euler', 1, [(a, -v) for a, v in T['joints'][j]])
    for t in BAKE:
        c = t['joints'][j]
        if any(c): n = empty(nm(f"j{j + 1}{t['name']}"), par, size=.04); par = n; anim(n, warg(t), 'rotation_euler', 1, [(k, -UNIT * v) for k, v in zip(t['keys'], c)])
    for i in range(G.NPIECE):
        a, b = G.SL * i / G.NPIECE, G.SL * (i + 1) / G.NPIECE; s = h.RIG + j * G.SL
        pr = [(b, G.HR), (a, G.HR)] + ([] if i else [(-G.HR * math.sin(q), G.HR * math.cos(q)) for q in map(math.radians, (10, 21))])     # round start: closes the wedge of a bent joint
        m = Mesh(); m.revolve(pr, 12, *G.HOSE_U, [vt(s + x) for x, _ in pr]); o = m.make(nm(f'p{j + 1}{"ab"[i]}'), par); made.append(o); vis(o, piece_keys(s + a))
# ---- throat: the hose from the exit through the end wall. It swings with the rest and does not slide; in pieces whose joints bend back against the swing, else the stiff inner end would leave through the wall
tp = empty(nm('throatreel'), p2); anim(tp, REEL, 'rotation_euler', 1, [(a, -v) for a, v in h.throat_tilt()])       # tangent to the sliding hose at every reel value
if DR: tp = empty(nm('throatdroop'), tp); anim(tp, warg(DR), 'rotation_euler', 1, [(k, -v) for k, v in zip(DR['keys'], DROOP_T)])
C2 = h.throat(); cut = [0] + [min(range(len(C2)), key=lambda i: abs(C2[i][0] - x)) for x in h.THROAT_JOINTS] + [len(C2) - 1]; o0 = (0.0, 0.0)
tan = lambda i: math.atan2(C2[min(len(C2) - 1, i + 1)][1] - C2[max(0, i - 1)][1], C2[min(len(C2) - 1, i + 1)][0] - C2[max(0, i - 1)][0])
for n_, (ia, ib) in enumerate(zip(cut, cut[1:])):
    if n_:
        c0 = C2[ia]; tp = empty(nm(f'throatv{n_ + 1}'), tp, (c0[0] - o0[0], 0, c0[1] - o0[1]), .04); o0 = c0; b = h.THROAT_BACK[n_ - 1]; anim(tp, UD, 'rotation_euler', 1, [(-1, b * SWING), (0, 0), (1, -b * SWING)])
        tp = empty(nm(f'throath{n_ + 1}'), tp, size=.04); anim(tp, LR, 'rotation_euler', 2, [(-1, b * SWING), (0, 0), (1, -b * SWING)])
    m = Mesh(); R_ = []; rg = [(C2[i][0] - o0[0], C2[i][1] - o0[1], tan(i), h.THROAT_R, i) for i in range(ia, ib + 1)]
    if n_: x, z, f, r, i = rg[0]; k = math.radians(15); rg.insert(0, (x - r * math.sin(k) * math.cos(f), z - r * math.sin(k) * math.sin(f), f, r * math.cos(k), i))
    for x, z, f, r, _ in rg: R_.append([m.v(x - r * math.sin(k) * math.sin(f), r * math.cos(k), z + r * math.sin(k) * math.cos(f)) for k in (k * math.tau / 12 for k in range(12))])
    for i in range(len(R_) - 1):
        va, vb = (.02 + .06 * rg[k][4] / len(C2) for k in (i, i + 1))                       # plain black part of the hose block
        for k in range(12): j = (k + 1) % 12; ua, ub = (G.HOSE_U[0] + G.HOSE_U[1] * q / 12 for q in (k, k + 1)); m.f((R_[i][k], R_[i][j], R_[i + 1][j], R_[i + 1][k]), ((ua, va), (ub, va), (ub, vb), (ua, vb)))
    if not n_: m.f(R_[0][::-1], [(.03, .05)] * 12)                                     # caps at the two far ends only
    if ib == len(C2) - 1: m.f(R_[-1], [(.03, .05)] * 12)
    bmesh.ops.recalc_face_normals(m.b, faces=m.b.faces); th = m.make(nm('throat' + (str(n_ + 1) if n_ else '')), tp); made.append(th); vis(th, [(0, False), (FA - 1, False), (FA, True), (200, True)])

count = {}
for o in made:
    k = o.name[len(PRE):]; k = 'throat' if k.startswith('throat') else 'hose' if k[0] == 'p' and k[1].isdigit() else k; o.data.calc_loop_triangles(); count[k] = count.get(k, 0) + len(o.data.loop_triangles)
print(f'HOSE {G.CONNECTOR} reel {REEL} swing {UD}/{LR} waves {G.WAVE} at', tuple(round(v, 3) for v in lay.basket_point()), f'| lamp value {G.LAMP}: nothing keyed (no lamps found on the aircraft)')
print('TRIANGLES', count, 'total', sum(count.values()), 'of', lay.HOSE_BUDGET); sc['kc10_hose'] = 1
sc.frame_set(200); bpy.ops.wm.save_as_mainfile(filepath=OUT, relative_remap=True); print('HOSE ADDED', OUT)
