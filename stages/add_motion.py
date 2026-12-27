# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""Motion stage: makes round parts turn (engine fans, pod propellers). It holds no aircraft name and no number of an aircraft; all of that comes from the SPEC. More: NOTES.md.
  blender -b IN.blend --python-exit-code 1 -P stages/add_motion.py -- --spec stages/motion_<type>.py --out OUT.blend [--report FILE.json]
Runs AFTER hose, lights and fake lights, before the checks, finish and the lower levels. Works on painted and unpainted blends (UVs, normals, materials are carried over untouched), Blender 4.5 and 5.x.
--spec = a .py file with a function spec(), or a .json with the same content: a list of rotors, each a dict
  name      the new object, e.g. <pre>_engines_1_rotor. The nodes are <name>_frame (fixed, on the axis), <name>_spin (turns on `arg`), <name>_run (turns on `arg2`, only when given)
  source    the object the rotor is taken from
  mode      'split' = take the loose pieces inside `window` out of `source`, the rest stays;  'whole' = the object is the rotor already (a pod propeller): it is hung on the nodes and takes the new name
  hub, axis point on the axis and FORWARD direction (world, value 0 of everything): from the numbers the part was built with, never by eye. The stage proves them (`blades`)
  window    split only: (aft, fore, radius): meters along the axis from the hub. A piece goes when ALL its corners are inside; a piece half inside stops the stage
  pieces, tris   split only: what must come out. Another number stops the stage
  blades    number of equal blades: turned by one blade spacing, the blades must fall on each other within 1 mm (proves hub and axis)
  sense     +1 = clockwise seen from behind (right-hand turn about `axis`), -1 = the other way. Tested: the leading edge must lead
  turns, arg     whole turns while `arg` runs 0..1;  turns2, arg2 = the second, inner node (optional)
  casing    objects the blades must clear in a full turn; `gap` = least distance in m
  bury      optional: the blade tips end INSIDE the wall of casing[0] already at rest, up to this depth (m), as built. In a round duct that looks right at any angle; tested: never deeper, never near the outer skin
  rim       optional (station, outer radius, sides) of a round disc of the rotor that ends INSIDE the casing wall on purpose
  keys_per_turn  default 12 (30 degrees). Never under 4: ED's exporter writes quaternions, a step over 180 degrees turns the short way round
Any fault: exit 3, nothing saved."""
import sys, os, math, json, importlib.util
sys.dont_write_bytecode = True
import bpy, bmesh
import numpy as np
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree
from mathutils.kdtree import KDTree


def die(t): print('MOTION ERROR', t); sys.stdout.flush(); os._exit(3)      # a plain exception leaves blender -b with exit code 0


def fcurves(ad):
    if hasattr(ad.action, 'fcurves'): return list(ad.action.fcurves)
    from bpy_extras import anim_utils
    cb = anim_utils.action_get_channelbag_for_slot(ad.action, ad.action_slot); return list(cb.fcurves) if cb else []


def load(path):
    if path.endswith('.json'): return json.load(open(path))
    s = importlib.util.spec_from_file_location('_motion_spec', os.path.abspath(path)); m = importlib.util.module_from_spec(s); s.loader.exec_module(m); return m.spec()


def corners(o):
    """world place, world normal and UV of every face corner, in face order: must be the same before and after"""
    me = o.data; n = len(me.loops); vi = np.empty(n, int); me.loops.foreach_get('vertex_index', vi); v = np.empty(len(me.vertices)*3); me.vertices.foreach_get('co', v); N = np.empty(n*3); me.corner_normals.foreach_get('vector', N)
    M = np.array(o.matrix_world); P = v.reshape(-1, 3)[vi] @ M[:3, :3].T+M[:3, 3]; N = N.reshape(-1, 3) @ np.linalg.inv(M[:3, :3]); N /= np.maximum(np.linalg.norm(N, axis=1), 1e-20)[:, None]
    U = np.empty(n*2) if me.uv_layers else np.zeros(n*2)
    if me.uv_layers: me.uv_layers[0].data.foreach_get('uv', U)
    return P, N, U.reshape(-1, 2)


def pieces(bm):
    """loose pieces: lists of faces"""
    left = set(bm.faces); out = []
    for f0 in bm.faces:
        if f0 not in left: continue
        left.discard(f0); s = [f0]; isl = [f0]
        while s:
            for e in s.pop().edges:
                for f in e.link_faces:
                    if f in left: left.discard(f); s.append(f); isl.append(f)
        out.append(isl)
    return out


def ntris(o): return sum(len(p.vertices)-2 for p in o.data.polygons)


def frame_of(r):
    """world matrix of the fixed frame: origin = hub, local X = forward along the axis, local Z as near up as it gets"""
    x = Vector(r['axis']).normalized(); y = Vector((0, 0, 1)).cross(x)
    if y.length < 1e-3: die(f'{r["name"]}: axis is vertical')
    y.normalize(); z = x.cross(y); M = Matrix((x, y, z)).transposed().to_4x4(); M.translation = Vector(r['hub']); return M


def cut(src, r, F):
    """(mesh of the rotor, mesh of the rest), both still in the source's own space"""
    aft, fore, rad = r['window']; I = F.inverted() @ src.matrix_world; bm = bmesh.new(); bm.from_mesh(src.data); take = []; half = []
    for isl in pieces(bm):
        q = [I @ v.co for v in {v for f in isl for v in f.verts}]; ins = [aft <= p.x <= fore and math.hypot(p.y, p.z) <= rad for p in q]
        if all(ins): take.append(isl)
        elif any(ins): half.append((len(isl), [round(min(p.x for p in q), 3), round(max(p.x for p in q), 3)], round(max(math.hypot(p.y, p.z) for p in q), 3)))
    if half: die(f'{r["name"]}: {len(half)} pieces of {src.name} lie half inside the window: (faces, x from hub, radius) {half[:4]}')
    t = sum(len(f.verts)-2 for i in take for f in i)
    if (len(take), t) != (r['pieces'], r['tris']): die(f'{r["name"]}: {len(take)} pieces with {t} triangles taken from {src.name}, want {r["pieces"]} with {r["tris"]}')
    idx = {f.index for i in take for f in i}; bm.free(); out = []
    for keep in (True, False):
        me = src.data.copy(); b = bmesh.new(); b.from_mesh(me); b.faces.ensure_lookup_table(); bmesh.ops.delete(b, geom=[f for f in b.faces if (f.index in idx) != keep], context='FACES'); b.to_mesh(me); b.free(); out.append(me)
    return out


def prove(o, r, F):
    """hub, axis and sense against the blades themselves. All in the frame: x forward"""
    me = o.data; bm = bmesh.new(); bm.from_mesh(me); I = F.inverted() @ o.matrix_world; B = []; hubs = []
    for isl in pieces(bm):
        q = np.array([(I @ v.co)[:] for v in {v for f in isl for v in f.verts}]); a = np.unwrap(np.arctan2(q[:, 2], q[:, 1])); c = q.mean(0)
        (B if math.hypot(c[1], c[2]) > .25*np.hypot(q[:, 1], q[:, 2]).max() else hubs).append(q)
    bm.free(); n = r['blades']
    if len(B) != n: die(f'{r["name"]}: {len(B)} blades found, want {n}')
    P = np.concatenate(B); K = KDTree(len(P)); [K.insert(p, i) for i, p in enumerate(P)]; K.balance(); a = math.tau/n; R = np.array(Matrix.Rotation(a, 3, 'X')); w = max(K.find(p)[2] for p in P @ R.T)
    if w > r.get('axis_tol', 1e-3): die(f'{r["name"]}: turned by one blade spacing the blades miss each other by {w*1000:.1f} mm: hub or axis is wrong')
    h = max((math.hypot(*(q[:, 1:].min(0)+q[:, 1:].max(0))/2) for q in hubs), default=0.)
    lead = []
    for q in B:
        tip = q[np.hypot(q[:, 1], q[:, 2]) > .6*np.hypot(q[:, 1], q[:, 2]).max()]; f, b = tip[tip[:, 0].argmax()], tip[tip[:, 0].argmin()]; m = (f+b)/2; lead.append(float(np.cross((1, 0, 0), m)@(f-b)))      # > 0: the front edge stands ahead in the right-hand sense
    if min(lead)*max(lead) <= 0 or lead[0]*r['sense'] <= 0: die(f'{r["name"]}: sense {r["sense"]}, but the leading edges stand on the {"+" if lead[0] > 0 else "-"} side')
    return w, h, float(np.hypot(P[:, 1], P[:, 2]).max())


def ray_all(t, o, d):
    out = []; s = 0.
    while len(out) < 6:
        h = t.ray_cast(o+d*s, d)
        if h[0] is None: break
        s += h[3]; out.append(s); s += 1e-4
    return out


def world_tree(o):
    M = o.matrix_world; return BVHTree.FromPolygons([M @ v.co for v in o.data.vertices], [tuple(p.vertices) for p in o.data.polygons])


def sweep(o, r, F, others):
    """full turn: blades against everything fixed that stands near. -> least distance (m). The disc of `rim` is tested on its own: its edge must stay inside the wall of the casing all round"""
    names = [n for n in r.get('casing', [])]+others; O = [bpy.data.objects[n] for n in names]; T = [world_tree(q) for q in O]; bm = bmesh.new(); bm.from_mesh(o.data); I = F.inverted() @ o.matrix_world; V = []; FC = []; b0 = 0
    for isl in pieces(bm):
        vs = list({v for f in isl for v in f.verts}); q = [I @ v.co for v in vs]; c = sum(q, Vector())/len(q)
        if math.hypot(c.y, c.z) <= .25*max(math.hypot(p.y, p.z) for p in q): continue      # hub, spinner, disc: round
        k = {v: b0+i for i, v in enumerate(vs)}; V += q; FC += [tuple(k[v] for v in f.verts) for f in isl]; b0 += len(vs)
    bm.free(); best = (9., ''); N = r.get('sweep', 144); deep = ''
    if r.get('bury'):
        xs = [p.x for p in V]; tip = max(math.hypot(p.y, p.z) for p in V); dmax, omin = 0., 9.
        for j in range(9):
            c = F @ Vector((min(xs)+(max(xs)-min(xs))*j/8, 0, 0)); tj = max((math.hypot(p.y, p.z) for p in V if abs(p.x-(min(xs)+(max(xs)-min(xs))*j/8)) < .3*(max(xs)-min(xs))), default=tip)
            for i in range(72):
                d = (F.to_3x3() @ Vector((0, math.cos(math.tau*(i+.31)/72), math.sin(math.tau*(i+.31)/72)))).normalized(); w = [h for h in ray_all(T[0], c+d*.5*tip, d) if h > .3*tip]
                if len(w) < 2: die(f'{r["name"]}: bury: no wall round the blades at x {c.x:.3f}, direction {i*5} degrees: {[round(h+.5*tip, 3) for h in w]}, tips {tip:.3f}, blades x {min(xs):.3f} .. {max(xs):.3f} from the hub')
                dmax, omin = max(dmax, tj-w[0]-.5*tip), min(omin, w[1]+.5*tip)
        if dmax > r['bury'] or tip > omin-.01: die(f'{r["name"]}: blade tips {dmax*1000:.0f} mm deep in the wall (allowed {r["bury"]*1000:.0f}), outer skin at {omin:.3f}, tips at {tip:.3f}')
        deep = f'; tips end up to {dmax*1000:.0f} mm inside the wall of {names[0]} all round, outer skin at {omin:.3f}'; names, T = names[1:], T[1:]
    for s in range(N):
        W = F @ Matrix.Rotation(math.tau*s/N, 4, 'X'); Q = [W @ p for p in V]; me = BVHTree.FromPolygons(Q, FC)
        for n, t in zip(names, T):
            hit = t.overlap(me)
            if hit: die(f'{r["name"]}: at {360*s/N:.1f} degrees the blades cut {n} ({len(hit)} pairs of faces)')
            d = min((x[3] for p in Q for x in (t.find_nearest(p, best[0]+1e-6),) if x[0] is not None), default=9.)
            if d < best[0]: best = (d, n)
    if best[0] < r.get('gap', .002): die(f'{r["name"]}: blades come within {best[0]*1000:.1f} mm of {best[1]}')
    rim = deep
    if r.get('rim'):
        x, rad, sides = r['rim']; t = world_tree(bpy.data.objects[r['casing'][0]]); lo, hi = 0., 9.; c = F @ Vector((x, 0, 0)); flat = rad*math.cos(math.pi/sides)
        for i in range(360):                                         # .31: a ray that runs exactly along an edge of the wall misses it
            d = (F.to_3x3() @ Vector((0, math.cos(math.radians(i+.31)), math.sin(math.radians(i+.31))))).normalized(); a = t.ray_cast(c, d); b = t.ray_cast(a[0]+d*1e-4, d) if a[0] else a
            if a[0] is None or b[0] is None: die(f'{r["name"]}: rim: no wall at {i} degrees')
            lo, hi = max(lo, a[3]), min(hi, b[3]+a[3]+1e-4)
        if not lo < flat < rad < hi: die(f'{r["name"]}: disc edge {flat:.4f} .. {rad:.4f} leaves the wall {lo:.4f} .. {hi:.4f} of {r["casing"][0]} when it turns')
        rim += f'; disc edge {flat:.3f} to {rad:.3f} stays in the wall {lo:.3f} to {hi:.3f}'
    return best, rim


def empty(name, parent, B, size=.2):
    if name in bpy.data.objects: die(f'{name} exists already')
    o = bpy.data.objects.new(name, None); bpy.context.scene.collection.objects.link(o); o.empty_display_size = size; o.parent = parent; o.rotation_mode = 'XYZ'; o.matrix_basis = B; return o


def key(o, arg, turns, sense, per):
    """linear keys, same pace all the way: value 0..1 = frame 100..200. Whole turns: the pose at 1 is the pose at 0"""
    if turns != int(turns) or turns < 1: die(f'{o.name}: {turns} turns: only whole turns close the loop')
    if per < 4: die(f'{o.name}: {per} keys per turn: at least 4')
    n = int(turns)*per; name = f'{arg}_{o.name}'; act = bpy.data.actions.new(name)
    if act.name != name: die(f'action {name} exists already')
    o.animation_data_create(); o.animation_data.action = act; rest = o.rotation_euler.copy()
    for i in range(n+1): o.rotation_euler = (sense*math.radians(360*i/per), rest.y, rest.z); o.keyframe_insert(data_path='rotation_euler', frame=100+100*i/n)
    for c in fcurves(o.animation_data):
        for k in c.keyframe_points: k.interpolation = 'LINEAR'
    return n+1


def add(r):
    src = bpy.data.objects.get(r['source'])
    if src is None: die(f'{r["name"]}: no object {r["source"]}')
    if src.animation_data and src.animation_data.action: die(f'{src.name} is keyed already')
    if r['name'] in bpy.data.objects: die(f'{r["name"]} exists already: the stage has run on this blend')
    F = frame_of(r); P0, N0, U0 = corners(src); parent = src.parent; t0 = ntris(src)
    if r['mode'] == 'split':
        rot, rest = cut(src, r, F); nm = src.data.name; old = src.data; o = src.copy(); o.data = rot; bpy.context.scene.collection.objects.link(o); src.data = rest; old.name = nm+'_all'; rest.name = nm
        if src.data.name != nm: die(f'mesh name {nm} lost')
        bpy.data.meshes.remove(old); bpy.context.view_layer.update(); A = [corners(q) for q in (o, src)]
        if ntris(o)+ntris(src) != t0: die(f'{src.name}: triangles lost in the cut')
    elif r['mode'] == 'whole': o = src; A = [corners(o)]
    else: die(f'{r["name"]}: mode {r["mode"]}')
    o.name = r['name']; o.data.name = r['name']
    if (o.name, o.data.name) != (r['name'],)*2: die(f'name {r["name"]} taken')
    w, h, tip = prove(o, r, F); near = [q.name for q in bpy.data.objects if q.type == 'MESH' and q.data.polygons and q is not o and q.name not in r.get('casing', []) and (q is src or q.name in r.get('clear', []))]; best, rim = sweep(o, r, F, near)
    # nodes: fixed frame > turning node > (second turning node) > mesh. Each turning node has nothing but its one rotation: the exporter handles that best
    up = (parent.matrix_world.inverted() if parent else Matrix()) @ F; fr = empty(r['name']+'_frame', parent, up); sp = empty(r['name']+'_spin', fr, Matrix()); last = sp; todo = [(sp, r['arg'], r['turns'])]
    if r.get('arg2') is not None: last = empty(r['name']+'_run', sp, Matrix()); todo.append((last, r['arg2'], r.get('turns2', 1)))
    M = F.inverted() @ o.matrix_world; o.data.transform(M); o.data.update(); o.parent = last; o.matrix_parent_inverse = Matrix(); o.rotation_mode = 'XYZ'; o.matrix_basis = Matrix(); bpy.context.view_layer.update()
    # nothing moved, nothing shaded or painted differently: the corners of both parts together are those of the source
    B = [corners(q) for q in ((o, src) if o is not src else (o,))]; S = [np.concatenate([x[i] for x in B]) for i in range(3)]
    if len(S[0]) != len(P0): die(f'{r["name"]}: corners lost')
    kd = KDTree(len(P0)); [kd.insert(p, i) for i, p in enumerate(P0)]; kd.balance(); wp = wn = wu = 0.
    for p, n, u in zip(*S):
        c = kd.find_range(p, 2e-5)
        if not c: die(f'{r["name"]}: a corner moved')
        e = min(((float(np.linalg.norm(N0[i]-n)), float(np.abs(U0[i]-u).max()), d) for _, i, d in c), key=lambda e: e[0]+e[1]); wn, wu, wp = max(wn, e[0]), max(wu, e[1]), max(wp, e[2])
    if wn > .02 or wu > 1e-6: die(f'{r["name"]}: normals off by {math.degrees(wn):.2f} degrees, UVs by {wu:.1e}')
    per = r.get('keys_per_turn', 12); keys = [(q.name, a, key(q, a, t, r['sense'], per)) for q, a, t in todo]
    print(f'MOTION {r["name"]}: {ntris(o)} triangles from {r["source"]}'+(f', {ntris(src)} stay fixed' if o is not src else '')+f'; {r["blades"]} blades on the axis within {w*1000:.2f} mm, hub off by {h*1000:.2f} mm, tip radius {tip:.3f}; full turn: {best[0]*1000:.1f} mm to {best[1]}{rim}')
    print(f'MOTION {r["name"]}: '+', '.join(f'{a} = {t} turns, {k} keys' for (_, a, k), (_, _, t) in zip(keys, todo))+f'; corners within {wp*1000:.3f} mm, normals within {math.degrees(wn):.2f} degrees')
    return dict(name=r['name'], rotor_tris=ntris(o), fixed_tris=ntris(src) if o is not src else 0, axis_mm=round(w*1000, 3), clear_mm=round(best[0]*1000, 1), clear_to=best[1], keys=keys)


def main():
    A = sys.argv[sys.argv.index('--')+1:]; opt = lambda k, d=None: A[A.index(k)+1] if k in A else d; out = os.path.abspath(opt('--out')); os.makedirs(os.path.dirname(out), exist_ok=True); S = load(opt('--spec')); sc = bpy.context.scene
    sc.frame_set(100); bpy.context.view_layer.update()                 # value 0 of everything
    R = [add(dict(r)) for r in S]; sc.frame_set(200); bpy.context.view_layer.update()      # saved as every other stage saves
    if opt('--report'): json.dump(R, open(opt('--report'), 'w'), indent=1)
    print(f'MOTION done: {len(R)} rotors on values {sorted({a for r in R for _, a, _ in r["keys"]})}, {sum(k for r in R for _, _, k in r["keys"])} keys'); bpy.ops.wm.save_as_mainfile(filepath=out, relative_remap=True)


if __name__ == '__main__':
    try: main()
    except Exception as e: import traceback; traceback.print_exc(); die(repr(e))
    sys.stdout.flush()
