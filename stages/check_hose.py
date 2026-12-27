# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""Off-line proof of the KC-10A hose; exit code 1 when a check fails. Sections run in N processes (--jobs N, default 4; always 1 where the system cannot fork, as on Windows).
  blender -b --python-exit-code 1 F.blend -P stages/check_hose.py -- [--bake FILE] [--jobs N]
Everything is measured on the file (posed at argument values the way DCS does); expected values come from layout.py / hose_geom.py. The airframe is whatever else is in the blend."""
import sys, os, math, json, re, io, contextlib, traceback
import multiprocessing as mp
from bisect import bisect_right
sys.dont_write_bytecode = True; HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import bpy, numpy as np
import hose_geom as G
from mathutils import Euler, Vector
from mathutils.bvhtree import BVHTree
lay, h, PRE = G.layout, G.HOSE, G.PRE; argv = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else []; opt = lambda k, d=None: argv[argv.index(k) + 1] if k in argv else d
JB = json.load(open(opt('--bake', os.path.join(HERE, 'hose_bake_kc10.json')))); BAKE = JB['tables']; R, (UD, LR), (W1, W2, W3) = G.REEL, G.SWING, G.WAVE; CON = G.CONNECTOR
ours = lambda n: n.startswith(PRE) or n.startswith('Drogue')

# ==================================================================== the file: node tree, keys, meshes, airframe
O = {o.name: o for o in bpy.data.objects if ours(o.name)}; order, anim, args, base, loc, mesh, tri = [], {}, {}, {}, {}, {}, {}; par = {n: o.parent.name if o.parent else None for n, o in O.items()}
def fc(ad):
    if hasattr(ad.action, 'fcurves'): return list(ad.action.fcurves)
    from bpy_extras import anim_utils
    cb = anim_utils.action_get_channelbag_for_slot(ad.action, ad.action_slot); return list(cb.fcurves) if cb else []
def add(n):
    if n in order: return
    if par[n]: add(par[n])
    order.append(n)
for n in O: add(n)
for n in order:
    o = O[n]; loc[n] = np.array(o.location); M_ = np.array(Euler(o.rotation_euler).to_matrix()); ad = o.animation_data
    if ad and ad.action:
        a = int(ad.action.name.split('_')[0]); args.setdefault(a, []).append(n); ch = {'location': [], 'rotation_euler': [], 'scale': [], 'VISIBLE': []}
        for c in fc(ad): k = [(q.co[0] / 100 - 1, q.co[1]) for q in c.keyframe_points]; ch[c.data_path].append((c.array_index, [x for x, _ in k], [y for _, y in k]))
        ch['rotation_euler'] = [c for c in ch['rotation_euler'] if any(c[2])]; anim[n] = (a, ch); assert len(ch['rotation_euler']) < 2, n
        if ch['rotation_euler']: M_ = np.eye(3)
    base[n] = M_
    if o.type == 'MESH': mesh[n] = np.array([v.co for v in o.data.vertices]); o.data.calc_loop_triangles(); tri[n] = np.array([t.vertices for t in o.data.loop_triangles])
def iv(x, xs, ys): i = bisect_right(xs, x); return ys[0] if i == 0 else ys[-1] if i == len(xs) else ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1])
def world(A):
    W, vis = {}, {}
    for n in order:
        l, Q, on = loc[n], base[n], True
        if n in anim:
            a, ch = anim[n]; v = A.get(a, 0.0)
            for _, xs, ys in ch['VISIBLE']: on = ys[max(0, bisect_right(xs, v + 1e-6) - 1)] > .5
            if ch['location']:
                l = l.copy()
                for i, xs, ys in ch['location']: l[i] = iv(v, xs, ys)
            for i, xs, ys in ch['rotation_euler']: q = iv(v, xs, ys); c, t = math.cos(q), math.sin(q); Q = np.array([[1, 0, 0], [0, c, -t], [0, t, c]] if i == 0 else [[c, 0, t], [0, 1, 0], [-t, 0, c]] if i == 1 else [[c, -t, 0], [t, c, 0], [0, 0, 1]])
            if ch['scale']: Q = Q * np.array([iv(v, xs, ys) for _, xs, ys in sorted(ch['scale'])])
        p = par[n]
        if p: P = W[p]; l = P[:3, :3] @ l + P[:3, 3]; Q = P[:3, :3] @ Q; on = on and vis[p]
        M = np.empty((3, 4)); M[:, :3] = Q; M[:, 3] = l; W[n], vis[n] = M, on
    return W, vis
def group(name, c):
    """which obstacle a triangle of the airframe belongs to; c = its middle in model coordinates"""
    x = lay.NOSE_X - c.x
    if 'boom' in name and 'station' not in name: return 'boom H-tail' if x > 52.2 and abs(c.y) > .3 else 'boom'
    if abs(c.y) < 1.6 and x > 50.6 and 2.6 < c.z < 5.9: return 'tail engine exhaust'
    if name.startswith('kc10_tail'): return 'tailplane' if c.z < 2.9 else 'tail engine and fin'
    return 'body'
co, tr, owner, parts = [], [], [], {}
for o in bpy.data.objects:
    if o.type != 'MESH' or ours(o.name) or o.name.startswith(('kc10_gear', 'kc10_wing', 'kc10_engines')) or o.name in lay.COLLISION_SHELLS or o.name.endswith('_collision') or not o.data.polygons: continue
    o.data.calc_loop_triangles(); b = len(co); m = o.matrix_world; co += [m @ v.co for v in o.data.vertices]
    for t in o.data.loop_triangles: f = [b + i for i in t.vertices]; tr.append(f); owner.append(o.name); parts.setdefault(group(o.name, (co[f[0]] + co[f[1]] + co[f[2]]) / 3), []).append(f)
AIR = BVHTree.FromPolygons(co, tr) if tr else None; TREES = {k: BVHTree.FromPolygons(co, v) for k, v in parts.items()}

# ==================================================================== measuring
EX, AXIS = np.array(h.EXIT), np.array(h.AX); bad = []; HOSEY = r'(p\d+[ab]|throat\d?|sleeve)$'
def ok(c, t): print(('ok    ' if c else 'FAIL  ') + t); bad.append(t) if not c else None
def pieces(W, vis, all_=False): return [(W[n][:, 3] + i * d, W[n][:, 3] + (i + 1) * d) for j in range(1, h.NJ + 1) for i, c in enumerate('ab') for n in [f'{PRE}p{j}{c}'] if all_ or vis[n] for d in [W[n][:, 0] * G.SL / 2]]
def cyl(P): r = P - EX; d = -(r @ AXIS); return d, np.linalg.norm(r + np.outer(d, AXIS), axis=1)
def verts(W, vis, what=None): return {n: v @ W[n][:, :3].T + W[n][:, 3] for n, v in mesh.items() if vis[n] and (what is None or re.match(what, n[len(PRE):]))}
def tline(W):
    out = []
    for n in sorted((n for n in mesh if re.match(r'throat\d?$', n[len(PRE):])), key=lambda n: (len(n), n)): out.append((mesh[n] @ W[n][:, :3].T + W[n][:, 3]).reshape(-1, 12, 3).mean(1)[1 if out else 0:])
    return np.concatenate([out[0]] + [c[1:] for c in out[1:]])
front = lambda W, vis: max(cyl(v)[0].max() for v in verts(W, vis, HOSEY).values())
def join(W, vis):
    """how the drawn sliding hose meets the throat over its last .3 m: (mm between center lines, deg at the drawn end)"""
    if not vis[PRE + 'throat']: return None
    c = tline(W); p, q = pieces(W, vis)[-1]; o = 0
    for t in (0, .5, 1):
        r = p + t * (q - p); b = min(((float(np.linalg.norm(r - (a + k * (e - a)))), i) for i, (a, e) in enumerate(zip(c, c[1:])) for k in [np.clip((r - a) @ (e - a) / ((e - a) @ (e - a)), 0, 1)])); o = max(o, b[0] * 1000)
    d = c[b[1] + 1] - c[b[1]]; return o, math.degrees(math.acos(min(1, d @ (q - p) / np.linalg.norm(d) / np.linalg.norm(q - p))))
def at_exit(ps, W=None, vis=None):
    """largest miss (sideways, up) of the hose's center line where it passes the exit plane; 9 = no drawn hose there"""
    if vis and vis[PRE + 'throat']: c = tline(W); ps = list(ps) + list(zip(c, c[1:]))
    for p, q in ps:
        if p[0] <= EX[0] <= q[0]: r = p + (EX[0] - p[0]) / (q[0] - p[0]) * (q - p) - EX; return max(abs(r[1]), abs(r[2]))
    return 9
def joint_max(W): d = np.array([W[PRE + 'sleeve'][:, 0]] + [W[f'{PRE}p{j}a'][:, 0] for j in range(1, h.NJ + 1)]); a = np.degrees(2 * np.arcsin(np.clip(np.linalg.norm(np.diff(d, axis=0), axis=1) / 2, 0, 1))); return float(a.max()), int(a.argmax()) + 1
hub = lambda W: W[CON][:, 3]

def s1(_):
    B = np.array(lay.basket_point())
    for a, want in ((0, EX - AXIS * h.STOW), (.5, EX + (B - EX) * .5), (1, B)): W, _v = world({R: a}); e = np.linalg.norm(hub(W) - want) * 1000; ok(e < 1, f'{CON} at {R} = {a}: {np.round(hub(W), 3)}  off by {e:.3f} mm')
    W, vis = world({R: 1}); v = verts(W, vis, 'basket$')[PRE + 'basket']; rim = lay.basket_rim_point(); q = v[v[:, 0] < v[:, 0].min() + .05]; c = (q.max(0) + q.min(0)) / 2
    ok(abs(v[:, 0].min() - rim[0]) < .03 and abs(c[2] - rim[2]) < .03, f'rim: rear edge x {v[:, 0].min():.3f} (layout {rim[0]}), middle z {c[2]:.3f} ({rim[2]}); width {np.ptp(q[:, 1]):.3f} x {np.ptp(q[:, 2]):.3f} m (.66 +-.06)')
    p = G.misfit(); ok(all(abs(e) < .30 for _, e in p), f'free trail against the photo, (m aft, m higher than measured): {p}')
def s2(_):
    for arg in G.SWING:
        u = {(v, r): hub(world({R: r, arg: v})[0]) - EX for v in (-1, -.5, 0, .5, 1) for r in (1, .7)}; ax = 1 if arg == UD else 2; f = lambda g: np.delete(g, ax); e = 0
        for (v, r), d in u.items(): p, q = f(u[0, r]), f(d); e = max(e, abs(abs(math.degrees(math.atan2(p[0] * q[1] - p[1] * q[0], p @ q))) - 10 * abs(v)))
        d = u[1, 1] - u[0, 1]; good = d[2] > 1 if arg == UD else d[1] < -1
        ok(e < 1e-3 and good, f'{arg}: 10 deg per unit within {e:.1e} deg; +1 moves the basket {"up" if d[2] > 1 else "to the RIGHT wing" if d[1] < -1 else "the WRONG way"} {np.linalg.norm(d):.2f} m')
def s3(i):
    t = BAKE[i]; arg = G.WAVE[G.WAVES.index(t['name'])]; W0, _v = world({R: 1}); tip = lambda W: np.r_[hub(W), pieces(W, None, True)[0][0]]; e = x = mv = 0; jo = []; f = 9; jm = (0, 0)
    ks = t['keys'] if len(t['keys']) > 20 else sorted(set(t['keys']) | {(a + b) / 2 for a, b in zip(t['keys'], t['keys'][1:])})
    for k in ks:
        W, vis = world({R: 1, arg: k}); p = pieces(W, vis); e = max(e, np.abs(tip(W) - tip(W0)).max()); x = max(x, at_exit(p, W, vis)); jo.append(join(W, vis)); f = min(f, front(W, vis)); jm = max(jm, joint_max(W)); mv = max(mv, np.linalg.norm(np.array(p)[:, 0] - np.array(pieces(W0, vis))[:, 0], axis=1).max())
    ok(e < .005, f'{arg} {t["name"]}: {len(ks)} values, tip moves {e * 1000:.4f} mm; largest move of the hose {mv:.2f} m'); o, g = (max(v[i] for v in jo) for i in (0, 1))
    ok(x < .10 and f > h.WALL and o < 12 and g < 4, f'      passes the exit within {x * 1000:.1f} mm; runs on to {f:.2f} m inside (end wall {h.WALL:.2f}); sliding hose and throat at most {o:.1f} mm, {g:.1f} deg apart (limits 12, 4)'); ok(jm[0] < G.LIMIT, f'      largest joint {jm[0]:.2f} deg (joint {jm[1]}), limit {G.LIMIT}')
def s4(_):
    J = X = 0; F = 9
    for a in np.arange(.70, 1.0001, .05):
        for k in ({}, {W2: 1}, *({W1: i / 16, W2: d} for i in range(1, 16) for d in (0, .3)), *({W3: i / 8, W2: d} for i in range(1, 8) for d in (0, .3))): W, vis = world({R: a, **k}); J = max(J, joint_max(W)[0]); X = max(X, at_exit(pieces(W, vis), W, vis)); F = min(F, front(W, vis))
    ok(J < G.LIMIT and X < .12 and F > h.WALL, f'largest joint {J:.2f} deg, exit miss {X * 1000:.0f} mm, hose front never less than {F:.2f} m inside (end wall {h.WALL:.2f})')
def s5(_):
    X = J = 0; gm, Rm, gap = 9, 0, 0
    for a in np.r_[np.arange(.0325, .2, .0025), np.arange(.2, 1.0001, .02)]:
        W, vis = world({R: a}); g = W[PRE + 'sleeve']; ps = [(g[:, 3], g[:, 3] + g[:, 0] * h.RIG)] + pieces(W, vis); X = max(X, at_exit(ps, W, vis)); J = max(J, joint_max(W)[0]); d, rr = cyl(np.concatenate(list(verts(W, vis, HOSEY).values()))); i = (d > 0) & (d < h.TUN_D); gm = min(gm, d.max()); Rm = max(Rm, rr[i].max())
        gap = max([gap] + [np.linalg.norm(q[0] - p[1]) for p, q in zip(ps, ps[1:])])
    ok(X < .02 and J < G.LIMIT and gap < .002, f'passes the exit within {X * 1000:.1f} mm, largest joint {J:.2f} deg, no missing hose piece from the sleeve on (largest gap {gap * 1000:.2f} mm)'); ok(gm > h.WALL and Rm < h.TUN_R, f'hose front always behind the end wall ({gm:.2f} m, wall {h.WALL:.2f}); radius in the tunnel {Rm:.3f} m of {h.TUN_R}')
    for lo, hi, mo, mg in ((.15, .19, 30, 8), (.19, 1, 5, 3)):
        Q = [(a, join(*world({R: a}))) for a in np.linspace(lo, hi, 41)]; Q = [(a, *v) for a, v in Q if v]; o, g = max(Q, key=lambda v: v[1]), max(Q, key=lambda v: v[2]); ok(o[1] < mo and g[2] < mg, f'sliding hose and throat, reel {lo} to {hi}: at most {o[1]:.1f} mm (at {o[0]:.3f}) and {g[2]:.1f} deg (at {g[0]:.3f}) apart (limits {mo}, {mg})')
def s6(_):
    W, vis = world({}); V = verts(W, vis); d, rr = cyl(np.concatenate(list(V.values()))); ok(d.min() > 0 and d.max() < h.TUN_D and rr.max() < h.TUN_R, f'drawn {sorted(n[len(PRE):] for n in V)}; depth {d.min():.3f} .. {d.max():.3f} m of {h.TUN_D}, radius {rr.max():.3f} of {h.TUN_R}')
    d = cyl(V[PRE + 'basket'])[0].min(); w = lay.CDS['stow_inside']; ok(abs(d - w) < .01, f'rim {d:.3f} m inside the exit (layout {w})'); mx = 0
    for a in np.arange(0, .0501, .0025): W, vis = world({R: a}); d, rr = cyl(np.concatenate(list(verts(W, vis).values()))); i = (d > 0) & (d < h.TUN_D); mx = max(mx, rr[i].max())
    ok(mx < h.TUN_R, f'on the way out (0 .. 0.05) largest radius in the tunnel {mx:.3f} m')
def s7(_):
    inv = []
    for n, v in mesh.items():
        t = v[tri[n]]; nn = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]); c = t.mean(1); s = (nn[:, 1:] * c[:, 1:]).sum(1).min() if re.match(r'p\d', n[len(PRE):]) else (nn * (c - v.mean(0))).sum()
        if s <= 0: inv.append(n)
    ok(not inv, f'{len(mesh)} meshes, inside out: {inv or "none"}'); op = [n for n in ('basket', 'coupling', 'sleeve', 'hubdisc') if any(k != 2 for k in edge_count(O[PRE + n].data))]; ok(not op, f'closed solids: basket, coupling, sleeve, hub disc; open: {op or "none"} (hose links are open tubes whose ends lie inside their neighbors)')
def edge_count(me): c = {}; [c.__setitem__(e, c.get(e, 0) + 1) for p in me.polygons for e in p.edge_keys]; return c.values()
def s8(_):
    want = set(G.KEYED); [print(f'      {a}: {len(args[a])} nodes, e.g. {sorted(args[a])[0]}') for a in sorted(args)]; ok(set(args) == want, f'keyed values are exactly {sorted(want)}; lamp value {G.LAMP} moves and lights nothing')
    f = {o.name: a for o in bpy.data.objects if not ours(o.name) and o.animation_data and o.animation_data.action for a in [o.animation_data.action.name.split('_')[0]] if a.isdigit() and int(a) in want | {G.LAMP}}; ok(not f, f'hose values on other objects: {f or "none"}')
    c = [n for n in O if n.startswith('Drogue')]; ok(c == [CON], f'connectors {c}')
    n = sum(map(len, tri.values())); ok(n <= lay.HOSE_BUDGET, f'triangles {n} of {lay.HOSE_BUDGET}')

# ==================================================================== clearances
STEP = {'': [(0, 0)], 'half': [(u, v) for u in (-.5, 0, .5) for v in (-.5, 0, .5)], 'full': [(u, v) for u in (-1, 0, 1) for v in (-1, -.5, 0, .5, 1)]}
WAVES = [{}, {W2: 1}, *({W1: k} for k in (.05, .1, .15, .2, .3, .4, .5, .65)), *({W3: k} for k in (.15, .3, .45, .6, .75)), {W1: .15, W2: 1}]
def poses(job):
    r = lambda a, w: [{R: float(x), **k} for x in a for k in w]; sw = lambda P, g: [{**p, UD: u, LR: v} for p in P for u, v in STEP[g]]
    return dict(out=r(np.arange(0, .2, .005), [{}]), rest=r(np.arange(.2, 1.001, .04), [{}]), waves=r((.7, .85, 1), WAVES[1:]), half=sw(r((.05, .08, .12, .2, .4, .7, 1), [{}]) + r((.75, 1), WAVES[1:]), 'half'), early=sw(r((.05, .08, .12, .16), [{}]), 'full'), full=sw(r((.2, .3, .5, .75, 1), [{}]) + r((1,), WAVES[1::3]), 'full'))[job]
TXT = dict(out='reel 0 to 0.2, no swing', rest='reel 0.2 to 1, no swing', waves='every wave pose, reel 0.7 / 0.85 / 1', half='swings to half, reel 0.05 to 1, waves', full='swings to FULL (10 deg both ways at once), reel 0.2 to 1, waves', early='swings to FULL while the basket is still coming out, reel 0.05 to 0.16 (information only)')
def s9(job):
    """triangle against triangle: does anything drawn cut the airframe? A cut of the hose through the dark tunnel's wall deeper than HIDDEN is not counted"""
    cut = {}; P = poses(job); P = P if len(P) < 90 else P[::max(1, len(P) // 70)] + [p for p in P if abs(p.get(LR, 0)) + abs(p.get(UD, 0)) >= 2 and len(p) == 3]
    for p in P:
        W, vis = world(p); c2, t2, own = [], [], []
        for n, v in verts(W, vis).items(): b = len(c2); c2 += v.tolist(); t2 += (tri[n] + b).tolist(); own += [n[len(PRE):]] * len(tri[n])
        d = cyl(np.array(c2))[0]
        for i, j in BVHTree.FromPolygons(c2, t2).overlap(AIR):
            q = d[t2[i]]
            if re.match(HOSEY, own[i]) and q.max() > h.HIDDEN: continue
            k = (re.sub(r'p\d+[ab]', 'hose', own[i]), owner[j]); e = cut.setdefault(k, [9, -9, {}]); e[0] = min(e[0], q.min()); e[1] = max(e[1], q.max()); e[2][str(p)] = 1
    t = f'{TXT[job]}, {len(P)} poses: ' + ('touches nothing' if not cut else 'CUTS ' + '; '.join(f'{a} into {b}, {e[0]:.2f} .. {e[1]:.2f} m inside, {len(e[2])} poses, e.g. {list(e[2])[0]}' for (a, b), e in cut.items()))
    ok(not cut, t) if job != 'early' or not cut else print('info  ' + t)
GAS = lambda P: np.linalg.norm(P[:, 1:] - (0, lay.TAIL_ENGINE['exit'][2]), axis=1) - .47 - math.tan(math.radians(12)) * np.maximum(0, lay.TAIL_ENGINE['exit'][0] - P[:, 0])      # m to a 12 deg jet cone behind the tail engine
def s10(job):
    """least distance of the hose (center line less its radius) and of the coupling and basket (vertices) to each obstacle, from .3 m behind the exit on"""
    near = {k: (99,) for k in TREES}; gas = (99,); P = poses(job); lim = {'boom': .10, 'boom H-tail': .5, 'tail engine exhaust': 1.0, 'tailplane': .5, 'tail engine and fin': 1.0, 'body': .0}
    for p in P:
        W, vis = world(p); ps = pieces(W, vis); pt = [(a + (b - a) * t, G.HR) for a, b in ps for t in (0, .5)] + [(q, 0.0) for v in verts(W, vis, '(basket|coupling)$').values() for q in v[::9]]; pt = [(q, r) for q, r in pt if q[0] < EX[0] - .3]
        for k, T in TREES.items():
            for q, r in pt:
                f = T.find_nearest(q, near[k][0] + r)
                if f[0] is not None and f[3] - r < near[k][0]: near[k] = (f[3] - r, EX[0] - q[0], p)
        if pt: Q = np.array([q for q, _ in pt]); g = GAS(Q) - G.HR; i = int(g.argmin()); gas = min(gas, (float(g[i]), float(EX[0] - Q[i, 0]), p), key=lambda e: e[0])
    print('      ' + TXT[job] + f', {len(P)} poses')
    for k, e in {**near, 'tail engine jet (12 deg cone)': gas}.items():
        if job == 'early': print(f'info  {k}: {e[0]:.2f} m, {e[1]:.1f} m aft of the exit, at {e[2]}') if len(e) > 1 and e[0] < .5 else None
        elif len(e) > 1: ok(e[0] > lim.get(k, 1.0), f'{k}: {e[0]:.2f} m, {e[1]:.1f} m aft of the exit, at {({a: round(b, 3) for a, b in e[2].items()})}')
CONTACT = lay.HOSE['contact']
def pose_for(aft, down):
    """reel and vertical swing that put the RIM at (aft, down) of the exit; None outside +-1"""
    q = [aft - G.BASKET_L, down]
    for _ in range(6):                  # the basket points along the hose, not level: the hub is BASKET_L from the rim along it
        a = math.hypot(*q) / h.L; u = (h.LINE - math.atan2(q[1], q[0])) / math.radians(10); t = h.rest(min(1, a))[0][0] - math.radians(10) * u; q = [aft - G.BASKET_L * math.cos(t), down - G.BASKET_L * math.sin(t)]
    return a, u
def s11(_):
    for n, aft, down in CONTACT:
        a, u = pose_for(aft, down); W, vis = world({R: a, UD: u}); M = W[PRE + 'basket']; rim = EX - (M[:, 3] - M[:, 0] / np.linalg.norm(M[:, 0]) * G.BASKET_L); e = math.hypot(rim[0] - aft, rim[2] - down); ok(e < .01 and abs(u) <= 1 and 0 < a <= 1, f'{n:19s} rim {aft:5.2f} aft {down:.2f} down: reel {a:.3f}, {UD} = {u:+.2f} (off by {e * 1000:.0f} mm)')

T_ = [('1. connector and rim against layout.py', s1, '-'), ('2. swing: 10 degrees per unit; + = up / to the RIGHT wing', s2, '-'), ('3. waves (reel 1): basket and hose tip pinned; hose leaves through the exit', s3, range(3)), ('4. reel 0.70 to 1, waves combined', s4, '-'), ('5. reeling', s5, '-'),
      ('6. stowed: everything drawn is inside the clear cylinder of the tunnel', s6, '-'), ('7. faces and closed solids', s7, '-'), ('8. values keyed, connector, key file, triangles', s8, '-'), ('11. the nine contact photos: reel and swing that put the rim there', s11, '-')]
if AIR: T_[8:8] = [('9. does anything touch the airframe in this file', s9, ('out', 'rest', 'waves', 'half', 'full', 'early')), ('10. least distances', s10, ('out', 'rest', 'waves', 'half', 'full', 'early'))]
def run(k):
    i, a = k; bad.clear(); b = io.StringIO()
    with contextlib.redirect_stdout(b):
        try: T_[i][1](a)
        except Exception: ok(False, 'CRASH ' + traceback.format_exc())
    return b.getvalue(), list(bad)
jobs = [(i, a) for i, (_, _, A) in enumerate(T_) for a in A]; N = int(opt('--jobs', 4)) if 'fork' in mp.get_all_start_methods() else 1; h.model()
if N > 1:
    with mp.get_context('fork').Pool(N) as pool: res = pool.map(run, jobs, 1)
else: res = [run(k) for k in jobs]
fails = [t for _, b in res for t in b]; last = None
for (i, _), (t, _) in zip(jobs, res):
    if i != last: print('== ' + T_[i][0]); last = i
    print(t, end='')
print('' if AIR else 'NO AIRFRAME in this file: sections 9 and 10 left out'); print('RESULT', 'FAIL ' + str(len(fails)) if fails else 'PASS'); sys.stdout.flush()
if fails: raise SystemExit(1)
