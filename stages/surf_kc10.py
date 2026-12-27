# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""Shared tools of the surface stages (uv_kc10, paint_kc10, detail_kc10). Numpy + Blender only, Blender 4.5 and 5.x, CPU.
Everything works from object names, face attributes, world positions, islands and seams, never from
vertex or face numbers. Every UV triangle is rasterized once (Raster); colors are computed per texel from the world position, so markings and
lines do not care about islands or about which set they fall on.
Paint pose: frame 100 (gear values 0: doors closed). Wing nacelles are painted in their own frame (engine_st)."""
import sys, os, json, math, time
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
for _p in (HERE, ROOT, ROOT+'/tools', ROOT+'/parts'):
    if _p not in sys.path: sys.path.insert(0, _p)
import numpy as np
import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree
import layout as L

# ---- texture sets: material -> image stem, base color size, size of normal map and RoughMet, object name prefixes
SETS = {
    'Airframe':      dict(img='kc10a_travis',      maps='kc10a',      size=4096, msize=2048, pre=('kc10_fuselage', 'kc10_tail')),
    'Airframe_wing': dict(img='kc10a_travis_wing', maps='kc10a_wing', size=4096, msize=2048, pre=('kc10_wing',)),
    'Airframe_eng':  dict(img='kc10a_travis_eng',  maps='kc10a_eng',  size=4096, msize=2048, pre=('kc10_engines', 'kc10_gear')),
}
PAD = {4096: 8, 2048: 6}                                           # texels between islands at the full size
SKIN, WELL, DARK, METAL, LIGHT, WHITE, STEEL, GLASS, DUCT, TIRE, HOT, RED, PALE = range(13)
T0 = time.time()


def say(*a): print('SURF %6.1f s ' % (time.time()-T0), *a, flush=True)
def die(t): print('SURF ERROR', t); sys.stdout.flush(); os._exit(3)     # an exception leaves blender -b with exit code 0
def args(): return sys.argv[sys.argv.index('--')+1:]
def opt(k, d=None): A = args(); return A[A.index(k)+1] if k in A else d
def scale(): return float(opt('--scale', 1))                       # 0.5 = half-size textures for quick looks; the same value in all three stages


def set_of(name):
    for k, s in SETS.items():
        if name.startswith(s['pre']): return k
    die(f'{name}: belongs to no texture set (surf_kc10.SETS)')


def visual():
    """painted meshes in name order: kc10_* with one of our materials. Collision shells, hoses, lights have other names or materials."""
    ok = set(SETS); v = [o for o in bpy.data.objects if o.type == 'MESH' and o.name.startswith('kc10_') and o.data.polygons and any(s.material and s.material.name in ok for s in o.material_slots)]
    if not v: die('no mesh with material '+L.MATERIAL)
    for o in v: set_of(o.name)
    return sorted(v, key=lambda o: o.name)


def frame(f): bpy.context.scene.frame_set(f); bpy.context.view_layer.update()


def materials(parts):
    """one material per set (copies of `Airframe`), given to the objects by name"""
    m0 = bpy.data.materials.get(L.MATERIAL) or die('no material '+L.MATERIAL)
    for k in SETS:
        if k not in bpy.data.materials: m = m0.copy(); m.name = k
        base_node(k)
    for p in parts:
        me = p.o.data; m = bpy.data.materials[set_of(p.name)]
        if len(me.materials) != 1: me.materials.clear(); me.materials.append(m); me.polygons.foreach_set('material_index', np.zeros(len(me.polygons), np.int32))
        else: me.materials[0] = m


def base_node(k):
    """the image node that feeds Base Color; made when the material has none, as the first image node of the tree"""
    nt = bpy.data.materials[k].node_tree; pb = next(n for n in nt.nodes if n.type == 'BSDF_PRINCIPLED'); lk = pb.inputs['Base Color'].links
    if lk and lk[0].from_node.type == 'TEX_IMAGE': return lk[0].from_node
    n = next((n for n in nt.nodes if n.type == 'TEX_IMAGE' and n.name not in ('NM', 'ROUGHMET')), None) or nt.nodes.new('ShaderNodeTexImage'); n.name = n.label = 'BASE'; n.location = (-900, 300)
    uv = next((q for q in nt.nodes if q.type == 'UVMAP'), None) or nt.nodes.new('ShaderNodeUVMap'); uv.uv_map = 'UVMap'; uv.location = (-1200, 0)
    nt.links.new(uv.outputs['UV'], n.inputs['Vector']); nt.links.new(n.outputs['Color'], pb.inputs['Base Color']); return n


class Part:
    """one object as arrays in world space (at the current frame)"""
    def __init__(s, o):
        s.o, s.name, me = o, o.name, o.data; M = np.array(o.matrix_world); n = len(me.vertices); c = np.empty(n*3); me.vertices.foreach_get('co', c)
        s.V = c.reshape(-1, 3)@M[:3, :3].T+M[:3, 3]; me.calc_loop_triangles(); k = len(me.loop_triangles)
        a = np.empty(k*3, np.int32); me.loop_triangles.foreach_get('vertices', a); s.tv = a.reshape(-1, 3)
        a = np.empty(k*3, np.int32); me.loop_triangles.foreach_get('loops', a); s.tl = a.reshape(-1, 3)
        s.tf = np.empty(k, np.int32); me.loop_triangles.foreach_get('polygon_index', s.tf); s.nf = len(me.polygons)
        a = np.empty(len(me.loops)*3, np.float32); me.corner_normals.foreach_get('vector', a); s.N = a.reshape(-1, 3)@np.linalg.inv(M[:3, :3])
        p = s.V[s.tv]; cr = np.cross(p[:, 1]-p[:, 0], p[:, 2]-p[:, 0]); s.ta = np.linalg.norm(cr, axis=1)/2; s.tn = cr/np.maximum(s.ta*2, 1e-15)[:, None]
        w = np.bincount(s.tf, s.ta, s.nf); s.fa = w; q = np.maximum(w, 1e-15)[:, None]
        s.fn = np.stack([np.bincount(s.tf, s.tn[:, i]*s.ta, s.nf) for i in range(3)], 1)/q; s.fc = np.stack([np.bincount(s.tf, p[:, :, i].mean(1)*s.ta, s.nf) for i in range(3)], 1)/q
        s.fn /= np.maximum(np.linalg.norm(s.fn, axis=1), 1e-9)[:, None]
        s.xr = L.NOSE_X-s.fc[:, 0]                                 # station of each face, meters aft of the nose

    def uv(s):
        u = s.o.data.uv_layers.get('UVMap') or die(s.name+': no UVMap, run uv_kc10.py first'); a = np.empty(len(s.o.data.loops)*2, np.float32); u.data.foreach_get('uv', a); return a.reshape(-1, 2).astype(np.float64)

    def set_uv(s, a): s.o.data.uv_layers['UVMap'].data.foreach_set('uv', a.astype(np.float32).ravel()); s.o.data.update()
    def bvh(s): return BVHTree.FromPolygons([Vector(v) for v in s.V], [tuple(int(i) for i in t) for t in s.tv])

    def edges(s):
        """[(edge, face a, face b)] of edges between two faces"""
        me = s.o.data; ef = {}
        for f in me.polygons:
            for e in f.loop_indices: ef.setdefault(me.loops[e].edge_index, []).append(f.index)
        return ef

    def comps(s, cut):
        """face -> component; edges for which cut[edge] is set separate faces"""
        ef = s.edges(); up = list(range(s.nf))
        def find(i):
            while up[i] != i: up[i] = up[up[i]]; i = up[i]
            return i
        for e, fs in ef.items():
            if not cut[e]:
                for g in fs[1:]: up[find(fs[0])] = find(g)
        _, out = np.unique([find(i) for i in range(s.nf)], return_inverse=True); return out

    def seams(s): a = np.zeros(len(s.o.data.edges), bool); s.o.data.edges.foreach_get('use_seam', a); return a
    def shells(s): return s.comps(np.zeros(len(s.o.data.edges), bool))

    def singular(s, uv):
        """per triangle: (largest, smallest) UV scale, UV units per meter, and d(world)/dU, d(world)/dV"""
        p = s.V[s.tv]; q = uv[s.tl]; e1, e2 = p[:, 1]-p[:, 0], p[:, 2]-p[:, 0]; f1, f2 = q[:, 1]-q[:, 0], q[:, 2]-q[:, 0]
        det = f1[:, 0]*f2[:, 1]-f1[:, 1]*f2[:, 0]; d = np.where(np.abs(det) < 1e-18, 1e-18, det)[:, None]
        Pu = (e1*f2[:, 1:2]-e2*f1[:, 1:2])/d; Pv = (e2*f1[:, 0:1]-e1*f2[:, 0:1])/d
        a, b, c = (Pu*Pu).sum(1), (Pu*Pv).sum(1), (Pv*Pv).sum(1); r = np.sqrt(((a-c)/2)**2+b*b); hi, lo = np.sqrt((a+c)/2+r), np.sqrt(np.maximum((a+c)/2-r, 1e-30))
        return 1/lo, 1/hi, Pu, Pv, det


def attr(o, name):
    a = o.data.attributes.get(name)
    if not a or a.domain != 'FACE': return np.zeros(len(o.data.polygons), bool)
    v = np.zeros(len(o.data.polygons), np.int32); a.data.foreach_get('value', v); return v > 0


_skin = None
def hull():
    """BVH of the uncut fuselage skin (part_fuselage.skin): tells door outsides and well walls from the skin"""
    global _skin
    if _skin is None:
        import part_fuselage as F, rlib as R
        b = F.skin(); _skin = R.bvh(b); b.free()
    return _skin


def depth(P):
    """meters inside the uncut skin (negative = outside), per point"""
    t = hull(); d = np.empty(len(P))
    for i, c in enumerate(P): q, n, _, _ = t.find_nearest(Vector(c)); d[i] = -(Vector(c)-q).dot(n)
    return d


def is_door(n): return n.startswith(('kc10_gear_doorN', 'kc10_gear_doorC', 'kc10_gear_doorM'))      # lie in the body skin when closed (the tongue of doorM in the wing underside)
def is_wingdoor(n): return n.startswith(('kc10_gear_doorF', 'kc10_gear_legdoor'))                      # lie in the wing underside when closed


def wing_gap(P):
    """meters above the clean wing underside, per point (either side)"""
    import part_wing as W
    out = np.full(len(P), 9.)
    for i, c in enumerate(P):
        if abs(c[1]) > 2.7: out[i] = c[2]-W.wing_surface_z(float(c[0]), float(c[1]))
    return out


GAP = .075
def in_gap(c, p, t, w, kind):
    """per texel: well wall or door rim less than GAP below the skin (the insides of the door leaves lie as shallow: they are left out by their direction)"""
    return np.zeros(len(t), bool) if c['gap'] is None else (kind == WELL) & c['rim'][p.tf[t]] & ((c['gap'][p.tv[t]]*w).sum(1) < GAP)


def gaps(P):
    """(meters above the wing underside, meters below the wing top), per point"""
    import part_wing as W
    return wing_gap(P), np.array([W.wing_surface_z(float(c[0]), float(c[1]), True)-c[2] for c in P])


def rear_edge(ay): import part_wing as W; return np.array([W.edges(float(v))[1] for v in ay])


def tail_depth(n, P):
    """meters inside the uncut skin of fin or tailplane (slot walls > 0)"""
    global _tail
    if _tail is None:
        import part_tail as T, rlib as R, bmesh
        _tail = {}
        for k, f in (('fin', T.fin), ('stab', T.stab)):
            q = f(); _tail[k] = R.bvh(q[3])
            for b in (q[0], *q[1], q[3]): b.free()
    k = 'fin' if 'fin' in n or 'rudder' in n else 'stab'; out = np.empty(len(P))
    for i, c in enumerate(P): c = Vector((c[0], c[1] if k == 'fin' else abs(c[1]), c[2])); q, m, _, _ = _tail[k].find_nearest(c); out[i] = -(c-q).dot(m)
    return out
_tail = None


def classify(parts):
    """name -> dict(kind per face, outer = faces of gear doors that ARE the skin when closed, gap). Call it at frame 100 (doors closed)."""
    out = {}
    for p in parts:
        n = p.name; k = np.zeros(p.nf, int); rim = np.ones(p.nf, bool); x, y, z = p.fc.T; ay = np.abs(y); xr = p.xr; outer = np.zeros(p.nf, bool); gap = None
        if n == 'kc10_fuselage_body':
            def deep(m, d, kind): i = np.nonzero(m)[0]; k[i[depth(p.fc[i]) > d]] = kind
            deep((z < -.4) & ((xr > 5.4) & (xr < 9.2) & (ay < .75) | (xr > 28.6) & (xr < 32.4)), .02, WELL)
            deep((z > .3) & (z < 1.5) & (xr > .9) & (xr < 3.4), .006, DARK)                                          # window grooves
            deep((xr > 42.6) & (xr < 46.5) & (y < -.45) & (z < -.8), .02, DARK)                                      # hose tunnel
            deep((xr > 41.2) & (xr < 43.2) & (ay < .8) & (z < -1.5), .02, DARK)                                      # recess behind the operator's window
            deep((xr > 48.1) & (xr < 50.3) & (y < 0) & (z > -.9) & (z < .4), .008, HOT)                              # trough of the power unit exhaust
        elif 'glass' in n: k[:] = GLASS
        elif n == 'kc10_fuselage_hose_collar':                     # bare metal tube; the floor of the shallow recess round it is painted
            k[:] = STEEL; q = mouth_r(p.fc)
            if q is not None: k[q[0] > q[1]+.006] = SKIN
        elif n == 'kc10_fuselage_exhaust_lip': k[:] = METAL
        elif n == 'kc10_fuselage_boom':                            # the nozzle inside the open mouth, the mouth's walls
            sh = p.shells(); big = np.argmax(np.bincount(sh, p.fa)); ax = np.interp(xr, [r[0] for r in _boom()], [(r[2]+r[3])/2 for r in _boom()]); k[(sh == big) & (xr > 54.6) & (p.fn[:, 1]*y+p.fn[:, 2]*(z-ax) < 0)] = DARK; k[(sh == big) & (p.fn[:, 0] < -.7) & (xr > 55.2)] = DARK
            for q in np.unique(sh):
                if q != big and xr[sh == q].min() > 54: k[sh == q] = STEEL
        elif n == 'kc10_fuselage_fittings':
            sh = p.shells()
            for q in np.unique(sh):
                m = sh == q; c = p.V[p.tv][np.isin(p.tf, np.nonzero(m)[0])].reshape(-1, 3); cx = L.NOSE_X-(c[:, 0].min()+c[:, 0].max())/2
                if c[:, 2].mean() > 2 and any(a < cx < b for a, b in ((11.7, 12.9), (13.9, 14.4), (17.2, 18.), (26., 27.2))): k[m] = WHITE      # tall blade, two lamps, disc, flat box
                elif c[:, 2].mean() < 0 and 21.3 < cx < 22.3: k[m] = WHITE                                            # discs ahead of the keel stripe
        elif n == 'kc10_fuselage_antennas_dark':
            sh = p.shells(); k[:] = DARK
            for q in np.unique(sh):
                m = sh == q; cx, cz = xr[m].mean(), z[m].mean(); k[m] = RED if cz > 2.5 else GLASS if 5.9 < cx < 6.4 else METAL if cx < 5 else DARK
        elif '_tire' in n:                                         # tires and hubs share the object: a hub is a small shell
            sh = p.shells(); k[:] = TIRE
            for q, c, a, r, h in shell_wheels(p):
                if r < .75*max(w[3] for w in shell_wheels(p)): k[sh == q] = LIGHT
        elif n == 'kc10_tail_engine_dark': k[:] = DARK; k[(xr < 43.70) & (np.hypot(y, z-L.TAIL_ENGINE['axis_z']) > 1.0)] = DUCT
        elif '_fan_dark' in n: s, u, v = engine_st(n, p.fc); k[:] = DARK; k[(s > 5.55) & (np.hypot(u, v) < .32)] = HOT; k[(s < 2.2)] = STEEL
        elif '_dark' in n: k[:] = DARK
        elif is_door(n):
            d = depth(p.fc); t = hull(); f = np.array([t.find_nearest(Vector(c))[1].dot(Vector(m)) for c, m in zip(p.fc, p.fn)]); outer = (np.abs(d) < .006) & (f > .9)
            if 'doorM' in n: outer |= (np.abs(wing_gap(p.fc)) < .012) & (p.fn[:, 2] < -.7)
            k[:] = WELL; k[outer] = SKIN; rim = np.abs(f) < .6
            if 'doorM' in n: rim &= np.abs(p.fn[:, 2]) < .8
        elif is_wingdoor(n): rim = np.abs(p.fn[:, 2]) < .7; outer = (np.abs(wing_gap(p.fc)) < .014) & (p.fn[:, 2] < -.7); k[:] = WELL; k[outer] = SKIN
        elif n.startswith('kc10_wing_panel'):
            import part_wing as W
            lo, up = gaps(p.fc); deep = (lo > .02) & (up > .012); bay = (ay < 5.8) & (xr > 30.0) & (xr < 31.35); fx = np.array([W.front_x(W._surf_at(v), v, 1) for v in ay]); k[deep & bay] = WELL
            k[deep & ~bay & (ay < 22.9) & (ay > 2.8) & (xr > fx-.6)] = DARK; k[(np.abs(p.fn[:, 1]) > .8) & (ay > 2.8) & (ay < 24) & (xr > fx-.1)] = DARK      # slot walls behind the fixed wing
        elif n.startswith(('kc10_wing_flap', 'kc10_wing_aileron')):
            lo, up = gaps(p.fc); k[(lo > .006) & (up > .006) & ~((p.fn[:, 2] < -.8) & (lo < .03)) & (xr < rear_edge(ay)-.05)] = DARK; k[np.abs(p.fn[:, 1]) > .8] = DARK
        elif n in ('kc10_tail_fin', 'kc10_tail_rudderlower', 'kc10_tail_rudderupper'):
            import part_tail as T
            h = np.array([T.rudder_x(v) for v in z]); d = tail_depth(n, p.fc); k[(d > .006) & (np.abs(xr-h) < .45) & (z > 6.66)] = DARK
            if 'rudder' in n: k[(np.abs(p.fn[:, 2]) > .8) & (z < 9.4)] = DARK
        elif n.startswith(('kc10_tail_stab', 'kc10_tail_elevator')):
            import part_tail as T
            h = np.array([T.elevator_x(v) for v in ay]); d = tail_depth(n, p.fc); k[(d > .006) & (np.abs(xr-h) < .5) & (ay > .7)] = DARK
            if 'elevator' in n: k[(np.abs(p.fn[:, 1]) > .8) & (ay < 5.6)] = DARK
        elif n == 'kc10_tail_cowl':
            zc = np.interp(xr, [q[0] for q in _T().COWL_WIDE], [q[1] for q in _T().COWL_WIDE]); inn = p.fn[:, 1]*y+p.fn[:, 2]*(z-zc) < 0; k[inn & (xr > 47)] = DARK; k[inn & (xr < 47)] = DUCT; k[inn & (xr < 42.19)] = METAL
        elif n == 'kc10_tail_core':
            T = _T(); r = np.hypot(y, z-T.core_z(xr)); inn = p.fn[:, 1]*y+p.fn[:, 2]*(z-T.core_z(xr)) < -.02*r; plug = (r < .42) & (xr > 53.6); k[inn & ~plug] = DARK; k[~inn & (xr > 54.115)] = METAL; k[~inn & (xr < T.CORE_BLACK)] = DARK; k[plug] = HOT; k[plug & (xr > 55.2) & (r < .07)] = DARK
        elif n.startswith('kc10_gear'): k[:] = LIGHT
        elif '_cowl' in n: s, u, v = engine_st(n, p.fc); inn = p.fn[:, 1]*u+p.fn[:, 2]*v < 0; body = np.hypot(u, v) < 1.50; k[inn & body & (s < 2.0)] = DUCT; k[inn & body & (s < .30)] = METAL; k[inn & body & (s > 3.0) & (np.hypot(u, v) < 1.24)] = DARK
        elif '_core' in n: s, u, v = engine_st(n, p.fc); inn = p.fn[:, 1]*u+p.fn[:, 2]*v < -.02; k[s > 5.865] = METAL; k[inn & (s > 3.3)] = DARK
        if n == 'kc10_fuselage_body' or is_door(n):               # door rims and the first GAP meters of the well walls: dark, else every closed door gets a pale outline
            v = np.unique(p.tv[(k == WELL)[p.tf]]); gap = np.full(len(p.V), 9.); gap[v] = depth(p.V[v])
            if 'doorM' in n: gap[v] = np.minimum(np.abs(gap[v]), np.abs(wing_gap(p.V[v])))
        elif n.startswith('kc10_wing_panel') or is_wingdoor(n): v = np.unique(p.tv[(k == WELL)[p.tf]]); gap = np.full(len(p.V), 9.); gap[v] = np.abs(wing_gap(p.V[v]))
        out[n] = dict(kind=k, outer=outer, gap=gap, rim=rim)
    return out


def mouth_r(P):
    """(distance of points from the hose axis, outer radius of the tube); None = a model without the recess"""
    import part_fuselage as F
    if not hasattr(F, 'MOUTH'): return None
    q = P-np.array(F.EXIT); a = np.array(F.AX); return np.linalg.norm(q-(q@a)[:, None]*a, axis=1), F.MOUTH['outer']


def _T(): import part_tail as T; return T
def _boom(): import part_fuselage as F; return F.BOOM_ST


def shell_wheels(p):
    """[(shell, center, axle direction, radius, half width)] of a tire object: tires and hubs; the axle = the thin direction of the biggest tire"""
    if hasattr(p, '_sw'): return p._sw
    sh = p.shells(); out = []; vs = {q: p.V[np.unique(p.tv[np.isin(p.tf, np.nonzero(sh == q)[0])])] for q in np.unique(sh)}
    big = max(vs, key=lambda q: np.linalg.norm(np.ptp(vs[q], 0))); _, E = np.linalg.eigh(np.cov(vs[big].T)); a = E[:, 0]
    for q, v in vs.items():
        m = sh == q; w = p.fa[m]; c = (p.fc[m]*w[:, None]).sum(0)/w.sum(); h = (v-c)@a; out.append((q, c, a, np.linalg.norm((v-c)-h[:, None]*a, axis=1).max(), np.abs(h).max()))
    p._sw = out; return out


def engine_st(n, P):
    """(s aft of the lip, u to the LEFT, v up from the toed axis) of points of engine object n"""
    import part_engines as E
    sd = 1 if n.split('_')[2] == '1' else -1; s = E.EX-P[:, 0]; return s, P[:, 1]-sd*(E.EY+s*E.TOE), P[:, 2]-E.EZ


# ------------------------------------------------------------------ texels
class Raster:
    """covered texels of one set's atlas: pix (flat index), tri (global triangle), bary; twice = texels hit by two triangles' interiors"""
    def __init__(s, parts, S):
        s.S = S; s.parts = parts; s.off = np.cumsum([0]+[len(p.tv) for p in parts]); own = np.full(S*S, -1, np.int32); s.twice = s.clash = 0; s.bad = {}; s.pairs = {}; bw = np.zeros((S*S, 2), np.float32); base = 0
        for p in parts:
            T = p.uv()[p.tl]*S-.5; lo = np.maximum(np.ceil(T.min(1)-1e-6).astype(int), 0); hi = np.minimum(np.floor(T.max(1)+1e-6).astype(int), S-1)
            A = T[:, 0]; e1, e2 = T[:, 1]-A, T[:, 2]-A; D = e1[:, 0]*e2[:, 1]-e1[:, 1]*e2[:, 0]
            for t in np.nonzero((hi >= lo).all(1) & (np.abs(D) > 1e-12))[0]:
                x = np.arange(lo[t, 0], hi[t, 0]+1); y = np.arange(lo[t, 1], hi[t, 1]+1)[:, None]; dx, dy = x-A[t, 0], y-A[t, 1]
                b = (dx*e2[t, 1]-dy*e2[t, 0])/D[t]; c = (dy*e1[t, 0]-dx*e1[t, 1])/D[t]; m = (b >= -1e-7) & (c >= -1e-7) & (b+c <= 1+1e-7)
                if not m.any(): continue
                i = (y*S+x)[m]; bb, cc = b[m], c[m]; old = own[i] >= 0
                if old.any():
                    q = old & (bb > .02) & (cc > .02) & (bb+cc < .98); s.twice += int(q.sum()); s.bad.setdefault(p.name, set()).add(int(p.tf[t])) if q.sum() > 3 else 0; s.clash += s.differ(own[i[q]], bw[i[q]], p, t, bb[q], cc[q]) if q.any() else 0
                    for k in own[i[q]]: k = (parts[np.searchsorted(s.off, k, 'right')-1].name, p.name); s.pairs[k] = s.pairs.get(k, 0)+1
                own[i] = base+t; bw[i, 0] = bb; bw[i, 1] = cc
            base += len(p.tv)
        s.own = own; s.pix = np.nonzero(own >= 0)[0]; s.tri = own[s.pix]; s.b = bw[s.pix]; s.part = np.searchsorted(s.off, s.tri, 'right')-1

    def differ(s, g, b0, p, t, bb, cc):
        """overlapping texels that lie more than 3 cm apart on the aircraft: only these would show (folded coplanar triangles get the same color twice)"""
        P = np.column_stack((1-bb-cc, bb, cc))@p.V[p.tv[t]]; k = np.searchsorted(s.off, g, 'right')-1; Q = np.array([(1-b-c)*s.parts[a].V[v[0]]+b*s.parts[a].V[v[1]]+c*s.parts[a].V[v[2]] for a, (b, c), v in ((a, bc, s.parts[a].tv[h-s.off[a]]) for a, bc, h in zip(k, b0, g))])
        return int((np.linalg.norm(P-Q, axis=1) > .03).sum())

    def slices(s):
        """(part, selection of covered texels, local triangle, weights of the three corners)"""
        for k, p in enumerate(s.parts):
            m = np.nonzero(s.part == k)[0]
            if len(m): b = s.b[m]; yield p, m, s.tri[m]-s.off[k], np.column_stack((1-b[:, 0]-b[:, 1], b))

    def pos(s, p, t, w): return np.einsum('ij,ijk->ik', w, p.V[p.tv[t]])
    def nrm(s, p, t, w): n = np.einsum('ij,ijk->ik', w, p.N[p.tl[t]]); return n/np.maximum(np.linalg.norm(n, axis=1), 1e-9)[:, None]


def grow(own, S, steps):
    """nearest covered texel for the empty ones, `steps` texels far (4-neighbors): returns the source index image"""
    src = np.where(own >= 0, np.arange(S*S), -1).reshape(S, S)
    for k in range(steps):
        new = src.copy()
        for ax, d in ((0, 1), (0, -1), (1, 1), (1, -1)):
            r = np.roll(src, d, ax); e = [slice(None)]*2; e[ax] = 0 if d == 1 else -1; r[tuple(e)] = -1; new = np.where((new < 0) & (r >= 0), r, new)
        src = new
    return src.ravel()


def save_png(path, name, rgb, S, noncolor=False):
    """rgb: S*S x 3, 0..1 as stored in the file. Replaces the image datablock `name` in place."""
    old = bpy.data.images.get(name); im = bpy.data.images.new('_new', S, S, alpha=False)
    if old: old.user_remap(im); bpy.data.images.remove(old)
    im.name = name; im.colorspace_settings.name = 'Non-Color' if noncolor else 'sRGB'
    a = np.ones((S*S, 4), np.float32); a[:, :3] = np.clip(rgb, 0, 1); im.pixels.foreach_set(a.ravel()); im.update()
    im.filepath_raw = path; im.file_format = 'PNG'; im.save(); return im


def load_png(path):
    im = bpy.data.images.load(path, check_existing=False); w, h = im.size; a = np.empty(w*h*4, np.float32); im.pixels.foreach_get(a); bpy.data.images.remove(im); return a.reshape(h, w, 4)


def save_blend(out):
    frame(200); bpy.ops.wm.save_as_mainfile(filepath=os.path.join(os.path.abspath(out), 'kc10_painted.blend'), relative_remap=True)
