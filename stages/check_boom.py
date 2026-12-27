# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""Proof of the boom type. Exit code 1 when a check fails.
  blender -b --python-exit-code 1 F.blend -P stages/check_boom.py [-- --rig FILE.json]
Works on the posed parts, told apart by the moving node they hang on. Expected numbers: layout.BOOM_RIG; a trial built with --variant / --set carries its own numbers in the blend.
DCS axes in all printed places: ahead, up, right. The clearance check poses the boom over its whole envelope against everything of the aircraft that stands still: body, tail engine, tailplane, hose
collar and basket, the boom's own housing (inside = winding number)."""
import sys, os, re, json, math, copy
sys.dont_write_bytecode = True; HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE); sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); import numpy as np, layout as L, motion_kc10 as MO
argv = sys.argv[1:]; RIGF = argv[argv.index('--rig')+1] if '--rig' in argv else None
strip = lambda n: re.sub(r'^(ar|al|as|v)_', '', n or ''); C = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1.]])      # Blender -> DCS axes
bad = []
def ok(c, t): print(('ok    ' if c else 'FAIL  ')+t, flush=True); bad.append(t) if not c else None


class Blend:
    def __init__(s):
        import bpy
        from mathutils import Euler
        s.bpy, s.E = bpy, Euler; O = list(bpy.data.objects); s.par = {o.name: o.parent.name if o.parent else None for o in O}; s.base = {o.name: (np.array(o.matrix_basis), list(o.location), list(o.rotation_euler), list(o.scale)) for o in O}
        def fc(ad):
            if hasattr(ad.action, 'fcurves'): return list(ad.action.fcurves)
            from bpy_extras import anim_utils
            cb = anim_utils.action_get_channelbag_for_slot(ad.action, ad.action_slot); return list(cb.fcurves) if cb else []
        s.anim = {o.name: (int(o.animation_data.action.name.split('_')[0]), [(c.data_path, c.array_index, [(k.co[0]/100-1, k.co[1]) for k in c.keyframe_points]) for c in fc(o.animation_data)]) for o in O if o.animation_data and o.animation_data.action}
        s.args = {}
        for n, (a, _) in s.anim.items(): s.args.setdefault(a, set()).add(n)
        s.order = []
        def add(n):
            if s.par[n] and s.par[n] not in s.order: add(s.par[n])
            if n not in s.order: s.order.append(n)
        for o in O: add(o.name)
        kind = lambda o: (lambda p: p.SPECIAL_TYPE if hasattr(p, 'SPECIAL_TYPE') else {4: 'COLLISION_SHELL', 5: 'CONNECTOR', 6: 'FAKE_LIGHT'}.get(p.get('SPECIAL_TYPE') if hasattr(p, 'get') else None))(getattr(o, 'EDMProps', None) or o.get('EDMProps') or {})
        s.conn = {o.name: o.name for o in O if kind(o) == 'CONNECTOR'}; s.names = set(s.par); s.mesh = []; s.rig = bpy.context.scene.get('kc10_boom_rig')
        for o in O:
            if o.type != 'MESH' or kind(o) in ('COLLISION_SHELL', 'FAKE_LIGHT') or o.name in L.COLLISION_SHELLS or not o.data.polygons: continue
            v = np.empty(len(o.data.vertices)*3); o.data.vertices.foreach_get('co', v); o.data.calc_loop_triangles(); s.mesh.append((o.name, v.reshape(-1, 3), np.array([t.vertices for t in o.data.loop_triangles]), o.data.materials[0].name))
    def chain(s, n):
        while n is not None: yield n; n = s.par[n]
    def world(s, args):
        W, vis = {}, {}
        for n in s.order:
            M, l, r, k = s.base[n]; on = True
            if n in s.anim:
                a, cs = s.anim[n]; v = args.get(a, 0.0); l, r, k = list(l), list(r), list(k)
                for p, i, ks in cs:
                    if p == 'VISIBLE': on = [y for x, y in ks if x <= v+1e-6][-1] > .5; continue
                    dict(location=l, rotation_euler=r, scale=k)[p][i] = np.interp(v, [q[0] for q in ks], [q[1] for q in ks])
                M = np.eye(4); M[:3, :3] = np.array(s.E(r).to_matrix())*np.array(k); M[:3, 3] = l
            p = s.par[n]; W[n], vis[n] = (W[p] @ M, on and vis[p]) if p else (M, on)
        return {n: C @ m for n, m in W.items()}, vis


M = Blend(); B = json.load(open(RIGF)) if RIGF else json.loads(M.rig) if M.rig else copy.deepcopy(L.BOOM_RIG)
T, LO = B['telescope'], B['lower']; TA = B['tail']; A42, A43, A44 = LO['value'], B['pitch']['value'], B['side']['value']; LUA = np.array(B['refuel_point_dcs'], float); PIV = np.array([B['pivot'][0], B['pivot'][2], -B['pivot'][1]])
diff = [k for k in ('lower', 'telescope', 'pitch', 'side', 'tail') if any(B[k].get(q) != v for q, v in L.BOOM_RIG[k].items())]; print('RIG', 'as layout.py' if not diff else f'TRIAL, differs from layout.py in {diff}', '| telescope', T)
NOZ, JNT = B['connectors']['nozzle'], B['connectors']['joint']

print('== 1. connectors, values, nothing left of the hoses')
ok(NOZ in M.conn and JNT in M.conn, f'connectors {NOZ}, {JNT}'); ok(not any(n.startswith('Drogue') for n in M.conn), f'no Drogue connector; {len(M.conn)} connectors: {sorted(M.conn)}')
left = sorted(n for n in M.names if n and re.search(r'kc10_hose_(?!(basket|hubdisc|sleeve)$)|^Drogue1$', n)); ok(not left, f'no moving hose part left {left[:4]}')
want = MO.ARGS | {0, 3, 5, 208, 209, A42, A43, A44, B['director']['left'], B['director']['right']}; ok(set(M.args) == want, f'keyed values {sorted(M.args)}, want {sorted(want)}')
if NOZ not in M.conn: print('RESULT FAIL: no boom in this file'); sys.stdout.flush(); sys.exit(1)

def tip(**k):
    W, _ = M.world({int(a[1:]): v for a, v in k.items()}); return W[M.conn[NOZ]][:3, 3], W[M.conn[JNT]][:3, 3]
def polar(p): d = p-PIV; n = np.linalg.norm(d); return n, math.degrees(math.asin(-d[1]/n)), math.degrees(math.atan2(d[2], -d[0]))
t0, j0 = tip(); L0, d0, _ = polar(t0); off = d0+B['stowed_up_deg']      # the nozzle may sit a little beside the shell axis
print('== 2. nozzle (ahead, up, right), length and degrees below level seen from the pivot'); ok(np.linalg.norm(j0-PIV) < .002, f'{JNT} on the pivot {np.round(PIV, 3)}, off by {np.linalg.norm(j0-PIV)*1000:.2f} mm')
a0, h0 = L0*math.cos(math.radians(off)), -L0*math.sin(math.radians(off))                      # along / above the shell axis
def expect(v42, v43=0.0):
    e = np.interp(v42, [T['v0'], T['v1']], [0, T['travel']]); d = math.radians(np.interp(v42, [LO['v0'], LO['v1']], [-B['stowed_up_deg'], LO['down_deg']])-B['pitch']['deg_per_unit']*v43); a = a0+e; return PIV+np.array([-a*math.cos(d)-h0*math.sin(d), -a*math.sin(d)+h0*math.cos(d), 0])
for v in sorted({0, .35, .7, .741, .8, T['v1'], 1.0}):
    p, j = tip(_42=v) if A42 == 42 else tip(**{f'_{A42}': v}); n, d, z = polar(p); e = np.linalg.norm(p-expect(v)); ok(e < .002 and abs(z) < .02 and np.linalg.norm(j-j0) < 1e-4, f'42 = {v:<6} {np.round(p, 3)}  {n:7.3f} m  {d:7.2f} deg   off the law by {e*1000:.2f} mm')
# the receptacle meets the nozzle at 42 = 0.9, 43 = 0; this place lies (-2.130, -1.988) from the refueling point of the Lua entry
IDEAL = tip(_42=.9)[0]; want = IDEAL-np.array([-2.130, -1.988, 0]); e = np.linalg.norm(want-LUA); n, d, _ = polar(IDEAL); ok(e < .05, f'contact place = nozzle at 42 = 0.9, 43 = 0: {np.round(IDEAL, 3)}, {n:.2f} m, {d:.2f} deg down; the Lua point {LUA} should be {np.round(want, 2)} (off by {e:.2f} m)')
print(f'info  tube {np.interp(.9, [T["v0"], T["v1"]], [0, T["travel"]]):.2f} m out there'); LUA = IDEAL; vA, pA = .9, 0.0
x = np.array([vA, pA])
for _ in range(30): f = lambda x: (tip(_42=x[0], _43=x[1])[0]-LUA)[:2]; J = np.stack([(f(x+d)-f(x-d))/2e-4 for d in np.eye(2)*1e-4], 1); x = np.clip(x-np.linalg.lstsq(J, f(x), rcond=None)[0], [LO['v1'], -1], [1, 1])
ok(np.linalg.norm(f(x)) < .001, f'solving back finds 42 = {x[0]:.4f}, 43 = {x[1]:+.4f}')

print('== 3. degrees per unit')
for v in (-1, -.5, .5, 1):
    g = polar(tip(_42=.85, _43=v)[0])[1]-polar(tip(_42=.85)[0])[1]; ok(abs(g+B['pitch']['deg_per_unit']*v) < .01, f'43 = {v:+.1f}: nozzle {abs(g):.3f} deg {"UP" if g < 0 else "down"}')
for v in (-1, -.5, .5, 1):
    a, b = M.world({A42: .85}), M.world({A42: .85, A44: v}); R = b[0][M.conn[NOZ]][:3, :3] @ a[0][M.conn[NOZ]][:3, :3].T; g = math.degrees(math.acos(min(1, (np.trace(R)-1)/2))); z = polar(tip(_42=.85, _44=v)[0])
    ok(abs(g-B['side']['deg_per_unit']*abs(v)) < .01 and z[2]*v > 0, f'44 = {v:+.1f}: turned {g:.3f} deg, nozzle {abs(z[2]):.2f} deg to the {"RIGHT" if z[2] > 0 else "left"} seen from above, {z[1]:.2f} deg down')

part = {}
for i, (n, v, t, mt) in enumerate(M.mesh):
    c = list(M.chain(n)); lamp = [q for q in c if re.match(r'kc10_boomlamp_[LR][1-5]_on', q or '')]
    k = lamp[0] if lamp else next((k for k, m in (('finL', 'kc10_boom_rudL'), ('finR', 'kc10_boom_rudR'), ('elev', 'kc10_boom_elevtrim'), ('tube', 'kc10_boom_slide'), ('shell', 'kc10_boom_lower')) if m in c), None)
    if k is None: k = 'static' if not any(q in M.args.get(a, ()) for a in (0, 3, 5) for q in c) else 'gear'
    part.setdefault(k, []).append(i)
def verts(k, W): return np.concatenate([M.mesh[i][1] @ W[M.mesh[i][0]][:3, :3].T+W[M.mesh[i][0]][:3, 3] for i in part[k]])
def faces(k):
    o, r = 0, []
    for i in part[k]: r.append(M.mesh[i][2]+o); o += len(M.mesh[i][1])
    return np.concatenate(r)

print('== 4. H tail: level with the airflow, fins back into it')
def turned(k, p0, p1):
    n = M.mesh[part[k][0]][0]; R = M.world(p1)[0][n][:3, :3] @ M.world(p0)[0][n][:3, :3].T; return R, math.degrees(math.acos(max(-1, min(1, (np.trace(R)-1)/2))))
# all-moving surface: leading edge up (trailing edge down) lifts the boom. Angles below .06 are float32 noise of the arc cosine
for v in (.2, .35, .7, 1): _, g = turned('elev', {}, {A42: v}); ok(g < .08, f'elevator at 42 = {v}: {g:.3f} deg off its stowed attitude (level)')
for v in (-1, .5, 1): R, g = turned('elev', {A42: .7}, {A42: .7, A43: v}); up = R[1, 0]*v > 0; ok(abs(g-TA['elevator_cmd_deg']*abs(v)) < .08 and up, f'elevator at 43 = {v:+.1f}: {g:.2f} deg off level, trailing edge {"UP" if R[1, 0] < 0 else "down"} (boom goes {"up" if v > 0 else "down"})')
for k in ('finL', 'finR'):
    for v in (-1, 1): R, g = turned(k, {A42: .7}, {A42: .7, A44: v}); q = R @ np.array([-1., 0, 0]); ok(g < B['side']['deg_per_unit'], f'{k} at 44 = {v:+d}: turned {g:.2f} deg in all while the boom swings {B["side"]["deg_per_unit"]:g}; trailing edge points {math.degrees(math.asin(q[2])):+.1f} deg to the right')

print('== 5. director lights: which lamp is drawn (1 = front .. 5 = rear)')
bands = B['director']['bands']; X = {}
for s, a in (('L', B['director']['left']), ('R', B['director']['right'])):
    r = []
    for v in (0, .1, .3, .5, .7, .9, 1.0):
        _, vis = M.world({a: v}); lit = [i for i in range(1, 6) if f'kc10_boomlamp_{s}{i}_on' in part and vis[M.mesh[part[f'kc10_boomlamp_{s}{i}_on'][0]][0]]]; k = next((i for i in range(5) if bands[i] <= v < bands[i+1]), None); exp = [] if k is None else [k+1 if s == 'L' else 5-k]; r.append((v, lit, lit == exp))
    ok(all(q[2] for q in r), f'{a} ({"left" if s == "L" else "right"} strip): '+'  '.join(f'{v:g} -> {l[0] if l else "-"}' for v, l, _ in r))
    W, _ = M.world({}); X[s] = [verts(f'kc10_boomlamp_{s}{i}_on', W).mean(0) for i in range(1, 6)]
ok(all((np.diff([p[0] for p in X[s]]) < 0).all() for s in 'LR') and X['L'][0][2] < 0 < X['R'][0][2], f'lamp 1 is the front one, x {X["L"][0][0]:.2f} .. {X["L"][4][0]:.2f}; left strip on the left side')

print('== 6. hose: basket stowed and static')
W, vis = M.world({}); S = verts('static', W); bk = L.CDS['exit']; e = np.array([bk[0], bk[2], -bk[1]]); r = np.linalg.norm(S-e, axis=1); n = int((r < 1.0).sum()); HOSE_AT = e; ok(n > 1500, f'{n} static vertices within 1 m of the hose exit {np.round(e, 2)}: the stowed basket is there')

print('== 7. boom against the airframe'); F = faces('static'); tri = S[F]; tri = tri[(tri[:, :, 0].min(1) < -9) & (np.abs(tri[:, :, 2]).min(1) < 10.5)]; body = tri
def solid(P, tr):
    """winding number of closed surfaces around the points (0 outside, 1 inside)"""
    w = np.zeros(len(P))
    for i in range(0, len(P), 200):
        a, b, c = (tr[None, :, k]-P[i:i+200, None] for k in range(3)); la, lb, lc = (np.linalg.norm(x, axis=2) for x in (a, b, c))
        w[i:i+200] = np.arctan2((a*np.cross(b, c)).sum(2), la*lb*lc+(a*b).sum(2)*lc+(b*c).sum(2)*la+(c*a).sum(2)*lb).sum(1)/math.tau
    return w
def dist(P, tr):
    """distance of points to the nearest triangle; clear = the point stands in front of that triangle's face (surely outside)"""
    a, ab, ac = tr[:, 0], tr[:, 1]-tr[:, 0], tr[:, 2]-tr[:, 0]; n = np.cross(ab, ac); nn = (n*n).sum(1); g = nn > 1e-16; a, ab, ac, n, nn = a[g], ab[g], ac[g], n[g], nn[g]; out = np.empty(len(P)); clear = np.zeros(len(P), bool)
    def seg(p, o, e): t = np.clip((p*e[None]).sum(2)/np.maximum((e*e).sum(1), 1e-16), 0, 1); return ((p-t[..., None]*e[None])**2).sum(2)
    for i in range(0, len(P), 200):
        p = P[i:i+200, None]-a[None]; v = (np.cross(p, ac[None])*n[None]).sum(2)/nn; w = (np.cross(ab[None], p)*n[None]).sum(2)/nn; h = (p*n[None]).sum(2)**2/nn; h = np.where((v >= 0) & (w >= 0) & (v+w <= 1), h, 9e9); face = np.argmin(h, 1); hm = h.min(1)
        q = p-ab[None]; e = (np.minimum(np.minimum(h, seg(p, None, ab)), np.minimum(seg(p, None, ac), seg(q, None, ac-ab))).min(1)); out[i:i+200] = np.sqrt(e); clear[i:i+200] = (hm <= e+1e-12) & ((p[np.arange(len(p)), face]*n[face]).sum(1) > 0)
    return out, clear
def cloud(k, step):
    """points on the surface, no wider apart than `step`, in node axes at all values 0"""
    v, f = verts(k, W), faces(k); out = [v]; Q = v[f]
    for t in Q:
        m = int(max(np.linalg.norm(t[1]-t[0]), np.linalg.norm(t[2]-t[0]), np.linalg.norm(t[2]-t[1]))/step)+1
        if m > 1: g = [(i/m, j/m) for i in range(m+1) for j in range(m+1-i)]; out.append(np.array([t[0]+(t[1]-t[0])*i+(t[2]-t[0])*j for i, j in g]))
    p = np.concatenate(out); return p[np.unique(np.round(p/(step*.5)).astype(int), axis=0, return_index=True)[1]]
fwd = -(W[M.conn[NOZ]][:3, 0]); ROOTZ = 1.2; KEYS = ('shell', 'elev', 'finL', 'finR', 'tube'); P0 = {k: cloud(k, .08 if k[:3] == 'fin' else .12) for k in KEYS}; P0['shell'] = P0['shell'][(P0['shell']-PIV) @ fwd > ROOTZ]
print(f'      {sum(map(len, P0.values()))} points on the boom, {len(tri)} airframe triangles; the root (up to {ROOTZ} m behind the pivot) turns in its housing and is left out')
P0 = {k: p[np.argsort((p-PIV) @ fwd)] for k, p in P0.items()}; TMAX, TMIN, REACH = tri.max(1), tri.min(1), 2.5
node = {k: M.mesh[part[k][0]][0] for k in P0}; inv = {k: np.linalg.inv(W[node[k]]) for k in P0}; NOTUBE = KEYS[:4]
def near(pose, keys=NOTUBE):
    """smallest clearance per part, negative = inside"""
    V, _ = M.world(pose); r = {}
    for k in keys:
        Q = V[node[k]] @ inv[k]; p = P0[k] @ Q[:3, :3].T+Q[:3, 3]; s = np.full(len(p), 9.0); sure = np.ones(len(p), bool)
        for i in range(0, len(p), 80):                                                    # the points are sorted along the boom: each bunch meets only the triangles around it
            q = p[i:i+80]; t = tri[((TMAX > q.min(0)-REACH) & (TMIN < q.max(0)+REACH)).all(1)]
            if len(t): d, sure[i:i+80] = dist(q, t); s[i:i+80] = np.where(d < REACH, d, 9.0)
        c = np.where((s < .45) & ~sure)[0]
        if len(c): s[c[solid(p[c], body) > .5]] *= -1
        i = int(np.argmin(s)); r[k] = (float(s[i]), p[i])
    return r
say = lambda q: 'over 2.5' if q > 8 else format(q, '+.3f'); base = near({}); print('      stowed (m, minus = inside):', '  '.join(f'{k} {say(v[0])} at x {v[1][0]:.2f} y {v[1][1]:.2f} z {v[1][2]:.2f}' for k, v in base.items()))
worst = {}; print('      lowering with 43 = 44 = 0:'); print('        42    down  '+''.join(f'{k:>10}' for k in NOTUBE))
for v in (0, .02, .04, .06, .08, .1, .13, .16, .2, .25, .3, .4, .5, .6, .7):
    r = near({A42: v}); print(f'       {v:5.2f} {np.interp(v, [LO["v0"], LO["v1"]], [-B["stowed_up_deg"], LO["down_deg"]]):7.1f}  '+''.join(f'{say(r[k][0]):>10}' for k in NOTUBE))
    for k in r: worst[k] = min(worst.get(k, (99, 0, 0)), (r[k][0]-base[k][0], v, r[k][0]))
ok(all(q[0] > -.005 for q in worst.values()), 'lowering straight down never brings a part nearer to the airframe than the stowed place: worst change '+', '.join(f'{k} {q[0]*1000:+.0f} mm at 42 = {q[1]}' for k, q in worst.items()))
lo_, n = {}, 0
def take(pose, keys):
    global n
    n += 1
    for k, q in near(pose, keys).items():
        if q[0] < lo_.get(k, (99,))[0]: lo_[k] = (q[0], tuple(pose.get(a, 0) for a in (A42, A43, A44)))
for p in (-1, -.5, 0, .5, 1):
    for s in (-1, -.5, 0, .5, 1):
        take({A42: LO['v1'], A43: p, A44: s}, NOTUBE)                                     # above this value 42 moves only the tube
        for v in (LO['v1'], (LO['v1']+1)/2, 1.0): take({A42: v, A43: p, A44: s}, ('tube',))
ok(all(q[0] > .3 for q in lo_.values()), f'whole working envelope ({n} poses, 42 = {LO["v1"]} .. 1, 43 / 44 = -1 .. 1): smallest clearance '+', '.join(f'{k} {say(q[0])} m at 42/43/44 = {q[1]}' for k, q in lo_.items()))
w = min((min(q[0] for q in near({A42: v, A43: p, A44: s}).values()), v, p, s) for v in (0, .1, .2, .3, .4, .5, .6) for p in (-1, 0, 1) for s in (-1, 0, 1) if (p, s) != (0, 0)); print(f'info  trim given before the boom is down (43 / 44 full, 42 = 0 .. 0.6): worst {w[0]:+.2f} m at 42 = {w[1]}, 43 = {w[2]}, 44 = {w[3]}'+('  <- the boom would go into the tail; the game must not do that (log it)' if w[0] < 0 else ''))
ax = np.array([L.CDS['axis'][0], L.CDS['axis'][2], -L.CDS['axis'][1]]); d_ = -((S-HOSE_AT) @ ax); hp = S[(d_ > -.12) & (d_ < L.CDS['tunnel_depth']) & (np.linalg.norm(S-HOSE_AT+np.outer(d_, ax), axis=1) < .38)]; m = (9, None)      # hose station: collar, tunnel and basket = everything within .38 m of the hose's axis
for v in (0, .1, .2, .35, .5, .7):
    for p in (-1, 0, 1):
        for s in (-1, 0, 1):
            V, _ = M.world({A42: v, A43: p, A44: s}); q = verts('shell', V); q = q[np.linalg.norm(q-HOSE_AT, axis=1) < 2.5]; d = min([float(np.linalg.norm(q[i:i+50, None]-hp[None], axis=2).min()) for i in range(0, len(q), 50)]+[9]); m = min(m, (d, (v, p, s)))
ok(m[0] > .10 and len(hp) > 1500, f'hose station (collar, tunnel, basket: {len(hp)} points) against the boom shell, root included: nearest {m[0]:.2f} m at 42/43/44 = {m[1]}')

print('== 8. ground, tube inside the shell')
def ground(p): return np.array([y-L.ground_z(L.NOSE_X-x) for x, y, _ in p])
g = {k: ground(verts(k, W)) for k in KEYS}; k = min(g, key=lambda k: g[k].min()); i = int(g[k].argmin()); ok(g[k].min() > .5, f'parked, boom stowed: lowest point {g[k].min():.2f} m over the ground ({k}, x {verts(k, W)[i][0]:.2f})')
V, _ = M.world({A42: 0.0}); ang = next((v for v in np.arange(0, .7, .01) if min(ground(verts(k, M.world({A42: v})[0])).min() for k in ('shell', 'elev', 'tube')) < 0), None); print(f'info  lowered while parked it would touch the ground at 42 = {ang} (the game does not lower it on the ground; the hose type has the same limit)')
sh = verts('shell', W)[faces('shell')]; TB = cloud('tube', .05); MOUTH = L0-.508      # deepest point of the mouth's leaning floor; beyond it the tube is free
q = TB[(TB-PIV) @ fwd > MOUTH]; r = q-t0; r = np.linalg.norm(r-np.outer(r @ fwd, fwd), axis=1).max(); ok(r < .115, f'stowed: ahead of the mouth\'s floor stands only the nozzle, widest {r*1000:.0f} mm from its axis (limit 115); the tube\'s neck inside it has 70')
for v in (0, .5, .741, .8, .9, 1.0):
    V, _ = M.world({A42: v}); Q = W[node['shell']] @ np.linalg.inv(V[node['shell']]) @ V[node['tube']] @ inv['tube']; p = TB @ Q[:3, :3].T+Q[:3, 3]; s = (p-PIV) @ fwd; q = p[s < MOUTH]; w = solid(q, sh); n = int((w < .5).sum())
    ok(len(q) > 20 and n == 0, f'42 = {v}: {n} of {len(q)} points of the hidden part poke through the shell; {MOUTH-s.min():.2f} m of tube are inside it')
print('RESULT', 'FAIL '+str(len(bad)) if bad else 'PASS'); sys.stdout.flush()
if bad: raise SystemExit(1)
