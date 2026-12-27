# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""Contract check of the whole KC-10: size, connectors, collision shells, wheels, keyed values, triangles, against layout.py and entry.lua.
  blender -b --python-exit-code 1 F.blend -P stages/check_assembly.py
What is not in the file yet is found out from the file: no hose / no lenses = their checks are skipped, loudly. Exit code 1 when a check fails.
The hose in detail: check_hose.py."""
import sys, os, re
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE); sys.path[:0] = [ROOT, HERE]
import numpy as np, layout as L, hose_geom as G, motion_kc10 as MO
LUA = re.sub(r'--[^\n]*', '', open(os.path.join(ROOT, 'mod', 'V224_KC10', 'entry.lua')).read())      # comments out
TAB = LUA[LUA.index('local MODEL'):LUA.index('local L = MODEL.lights')]; NUM = r'-?\d+\.?\d*'
def lua(n): return [float(v) for v in re.findall(NUM, re.search(r'\b%s\s*=\s*(\{[^{}]*\}|[-\d.]+)' % n, TAB).group(1))]
def block(n): i = TAB.index(n+' = {'); j = i+len(n)+3; return next(TAB[j:k+1] for k in range(j, len(TAB)) if TAB[j:k+1].count('{') == TAB[j:k+1].count('}'))
rows = lambda n: [[float(v) for v in re.findall(NUM, r)] for r in re.findall(r'\{([^{}]+)\}', block(n))]
ENTRY_LIGHTS = dict((c, int(a)) for c, a in re.findall(r'\{"(\w+)",\s*(\d+)\}', block('lights'))); ENTRY_CELLS = sorted(re.findall(r'\{"(\w+)"', block('cells')))
NET = {int(v) for v in re.findall(r'\d+', re.search(r'net_animation = \{([^}]*)\}', LUA).group(1))}
GEAR_SHELLS = {'FRONT_GEAR_BOX', 'LEFT_GEAR_BOX', 'RIGHT_GEAR_BOX'}; LAMP_ARGS = {208, 209}; ENGINES = ['Engine_1', 'Engine_2', 'Engine_3']; CENTER = ('tireC', 'legC', 'strutC', 'linkC')
strip = lambda n: re.sub(r'^(ar|al|as|v)_', '', n or '')
HOSE = re.compile(r'hose|lights|_fl_|^Drogue')
bad = []
def ok(c, t): print(('ok    ' if c else 'FAIL  ')+t, flush=True); bad.append(t) if not c else None


class Blend:
    """everything in DCS axes"""
    def __init__(s):
        import bpy
        sys.path.insert(0, os.path.join(ROOT, 'tools')); import frame, rlib
        s.b = bpy; s.vis = rlib.is_visual; act = [(o, o.animation_data.action.name) for o in bpy.data.objects if o.animation_data and o.animation_data.action]
        s.args = {}
        for o, n in act: s.args.setdefault(int(n.split('_')[0]) if n.split('_')[0].isdigit() else n, set()).add(o.name)
        kind = lambda o: (lambda p: p.SPECIAL_TYPE if hasattr(p, 'SPECIAL_TYPE') else {4: 'COLLISION_SHELL', 5: 'CONNECTOR'}.get(p.get('SPECIAL_TYPE') if hasattr(p, 'get') else None))(getattr(o, 'EDMProps', None) or o.get('EDMProps') or {})
        s.conn = [o.name for o in bpy.data.objects if kind(o) == 'CONNECTOR']; s.shell = [o.name for o in bpy.data.objects if kind(o) == 'COLLISION_SHELL']
        s.p = frame.Poser(); s.names = {o.name for o in bpy.data.objects}
    def pose(s, a):
        s.p.pose(a); s.b.context.view_layer.update(); D = s.b.data.objects; q = lambda v: np.stack([v[:, 0], v[:, 2], -v[:, 1]], 1)
        def pts(o): v = np.empty(len(o.data.vertices)*3); o.data.vertices.foreach_get('co', v); M = np.array(o.matrix_world); return q(v.reshape(-1, 3) @ M[:3, :3].T+M[:3, 3])
        c = {n: q(np.array([D[n].matrix_world.translation]))[0] for n in s.conn}
        return {o.name: pts(o) for o in D if o.type == 'MESH' and s.vis(o) and o.name not in s.shell}, c, {n: pts(D[n]) for n in s.shell}
    def dist(s, p):
        """distance from a DCS point to the airframe's surface as posed"""
        from mathutils import Vector
        q = Vector((p[0], -p[2], p[1])); best = 9.
        for o in s.b.data.objects:
            if o.type == 'MESH' and len(o.data.polygons) and s.vis(o) and o.name not in s.shell and not HOSE.search(o.name):
                I = o.matrix_world.inverted(); hit, c, _, _ = o.closest_point_on_mesh(I @ q, distance=2.)
                if hit: best = min(best, (o.matrix_world @ c-q).length)
        return best
    def tris(s):
        r = {}
        for o in s.b.data.objects:
            if o.type == 'MESH' and len(o.data.polygons): o.data.calc_loop_triangles(); r[o.name] = len(o.data.loop_triangles)
        return r


M = Blend(); hose = any(n.startswith(G.PRE) for n in M.names); lights = any(n.startswith('kc10_lights') for n in M.names); motion = any(re.search(r'_rotor(_spin|_run)?$', n) for n in M.names); boom = 'kc10_boom_lower' in M.names; hose = hose and not boom
if boom: print('NOTE: BOOM type (hose static): the boom in detail = check_boom.py')
elif not hose: print('NOTE: no hose in this file: refueling point, hose value and Drogue1 checks SKIPPED')
if not motion: print('NOTE: no turning fans in this file (add_motion.py did not run): their values not expected')
if not lights: print('NOTE: no lenses in this file: 208 / 209 not expected')
V, C, S = M.pose({0: 1, 3: 1, 5: 1} if boom else {0: 1, 3: 1, 5: 1, G.REEL: 1}); near = lambda p, q: float(np.abs(np.array(p)-np.array(q)).max())
print('== 1. size (gear value 1; hose and lenses left out)')
air = {n: v for n, v in V.items() if not HOSE.search(n)}; A = np.concatenate(list(air.values())); lo, hi = A.min(0), A.max(0); eng = A[(A[:, 1] > 3) & (np.abs(A[:, 2]) < 1)]
ok(abs(hi[0]-L.NOSE_X) < .03, f'nose x {hi[0]:.3f} (layout {L.NOSE_X})')
ok(abs(hi[0]-eng[:, 0].min()-L.LENGTH) < .06 and lua('length')[0] == L.LENGTH, f'length to the tail engine plug {hi[0]-eng[:, 0].min():.3f} m, layout and entry {L.LENGTH}')
ok(abs(hi[0]-lo[0]-L.LENGTH_WITH_BOOM) < .15, f'length with the stowed boom {hi[0]-lo[0]:.2f} m, layout {L.LENGTH_WITH_BOOM}')
ok(abs(hi[2]-lo[2]-2*L.HALF_SPAN) < .03 and abs(lua('wing_span')[0]-2*L.HALF_SPAN) < .03, f'span {hi[2]-lo[2]:.3f} m, layout {2*L.HALF_SPAN:.2f}, entry {lua("wing_span")[0]}')
h = hi[1]-L.ground_z(L.NOSE_X-A[A[:, 1].argmax()][0]); ok(abs(hi[1]-L.FIN_TOP) < .03 and abs(h-L.HEIGHT) < .1 and lua('height')[0] == L.HEIGHT, f'fin tip y {hi[1]:.3f} (drawing {L.FIN_TOP}), {h:.2f} m over the ground line, layout and entry {L.HEIGHT}')
t = lua('wing_tip_pos'); ok(abs(t[2]-hi[2]) < .1 and np.linalg.norm(A-t, axis=1).min() < .4, f'wing tip in the entry {t}: {np.linalg.norm(A-t, axis=1).min():.2f} m from the nearest vertex of the right tip')
print('== 2. wheels of all four legs on the ground line at gear value 1')
g = L.GEAR
for t, key, gz, x, z in (('nose', 'tireN', L.GROUND_Z_NOSE, g['nose_x'], 0), ('left wing leg', 'tireL', L.GROUND_Z_MAIN, g['main_x'], -g['main_y']), ('right wing leg', 'tireR', L.GROUND_Z_MAIN, g['main_x'], g['main_y']), ('center leg', 'tireC', L.GROUND_Z_MAIN, g['center_x'], 0)):
    q = [v for n, v in V.items() if key in n]
    if not q: ok(False, f'{t}: no mesh named *{key}*'); continue
    q = np.concatenate(q); c = (q.min(0)+q.max(0))/2; ok(abs(q[:, 1].min()-gz) < .005 and abs(c[0]-L.X(x)) < .03 and abs(c[2]-z) < .03, f'{t}: wheel bottom {q[:, 1].min():.3f} (ground line {gz}), center x {c[0]:.3f} z {c[2]:.3f}')
m = L.lua_model(); e = max(abs(lua(k)[0]-m[k]) for k in ('nose_depth', 'main_depth', 'nose_x', 'main_x', 'main_z', 'center_x', 'nose_wheel_d', 'main_wheel_d')); ok(e < .002, f'gear points and wheel sizes in the entry = layout within {e*1000:.1f} mm')
ok(lua('nose_stroke')[1] == g['nose_compression'] and lua('main_stroke')[1] == g['main_compression'] and all(lua(k)[0] > lua(k)[1] for k in ('nose_stroke', 'main_stroke')), f'parked compression nose {lua("nose_stroke")[1]}, main {lua("main_stroke")[1]} = layout, each less than its full travel')
for k in ('wing_tip_pos', 'wing_root_fire', 'wing_mid_fire', 'belly_fire'): e = near(lua(k), m[k]); ok(e < .002, f'{k} = layout') if e >= .002 else None
ok(max(near(a, b) for a, b in zip(rows('crew'), m['crew'])) < .002 and len(rows('crew')) == 4, 'crew = layout'); ok(near(rows('engine_fire')[0], m['engine_fire'][0]) < .002, 'wing engine fire point = layout')
print('== 3. connectors')
want = sorted(ENTRY_LIGHTS)+ENGINES+([G.CONNECTOR] if hose else sorted(L.BOOM_RIG['connectors'].values()) if boom else []); ok(sorted(C) == sorted(want) and len(M.conn) == len(want), f'{len(M.conn)} connectors, want {len(want)}: missing {sorted(set(want)-set(C)) or "none"}, extra {sorted(set(C)-set(want)) or "none"}')
side = dict(BANO_1=-1, BANO_2=1, MAIN_SPOT_PTR=-1, RESERV_SPOT_PTR=1)
for n in sorted(ENTRY_LIGHTS):
    if n in C: d = M.dist(C[n]); e = 1.2 if d is None else .20; d = np.linalg.norm(A-C[n], axis=1).min() if d is None else d; s = side.get(n, 0); ok(np.sign(round(C[n][2], 3)) == s and .01 < d < e, f'{n:16} value {ENTRY_LIGHTS[n]}  {np.round(C[n], 3)}  {("LEFT", "middle", "RIGHT")[s+1]}; {d*1000:.0f} mm off the skin')
for a, b in (('BANO_1', 'BANO_2'), ('MAIN_SPOT_PTR', 'RESERV_SPOT_PTR')):
    if a in C and b in C: ok(near(C[a]*[1, 1, -1], C[b]) < .001, f'{a} / {b} mirror each other')
NOZ = rows('nozzles')
if set(ENGINES) <= set(C) and len(NOZ) == 3:
    e = max(near(C[k], NOZ[i]) for i, k in enumerate(ENGINES)); ok(e < .002, f'Engine_1 / 2 / 3 = nozzles in the entry (left, right, tail) within {e*1000:.1f} mm'); r = lua('nozzle_d')[0]/2
    for k, p in zip(ENGINES, NOZ):                                    # the point must be the middle of a real ring of that size
        q = A[(np.abs(A[:, 0]-p[0]) < .03)]; d = np.hypot(q[:, 1]-p[1], q[:, 2]-p[2]); ring = d[(d < r+.10) & (d > r-.10)]; ok(len(ring) >= 24 and ring.max()-ring.min() < .06, f'{k}: {len(ring)} nozzle vertices round the point, radius {ring.min() if len(ring) else 0:.3f} .. {ring.max() if len(ring) else 0:.3f} (entry {r})')
else: ok(False, 'three engine connectors and three nozzles')
if hose:
    p, q, c = lua('drogue_point'), L.dcs(*L.basket_point()), C[G.CONNECTOR]
    ok(near(c, p) < .002 and near(c, q) < .002 and c[2] > 0, f'Lua drogue point {p} = {G.CONNECTOR} at reel {G.REEL} = 1 {np.round(c, 3)} = layout, STARBOARD')
    _, C0, _ = M.pose({}); e = L.dcs(*L.CDS['exit']); ok(0 < C0[G.CONNECTOR][0]-e[0] < 1.5 and abs(C0[G.CONNECTOR][2]-e[2]) < .01, f'reel 0: hub {C0[G.CONNECTOR][0]-e[0]:.2f} m inside the exit')
    ok(NET == {G.LAMP, *G.WAVE} and re.search(r'refueling_points_count = 1\b', LUA) is not None, f'net_animation {sorted(NET)} = waves plus {G.LAMP} (drives nothing: no lamps on this aircraft), one refueling point')
print('== 4. collision shells')
ok(sorted(M.shell) == sorted(L.COLLISION_SHELLS) == ENTRY_CELLS, f'{len(M.shell)} shells = layout ({len(L.COLLISION_SHELLS)}) = damage cells in the entry ({len(ENTRY_CELLS)}); missing {sorted(set(ENTRY_CELLS)-set(M.shell)) or "none"}, extra {sorted(set(M.shell)-set(ENTRY_CELLS)) or "none"}')
for n, v in S.items():
    s = 0 if n == 'ENGINE_L_VNESHN' or 'FIN' in n else -1 if re.search(r'_L_(IN|OUT|VN)|^LEFT', n) else 1 if re.search(r'_R_|^RIGHT', n) else 0; z = v[:, 2].mean()
    ok(np.sign(round(z, 1)) == s and (v.min(0) > lo-.05).all() and (v.max(0) < hi+.05).all(), f'{n:18} x {v[:, 0].min():7.2f} .. {v[:, 0].max():6.2f}  y {v[:, 1].min():6.2f} .. {v[:, 1].max():6.2f}  z {v[:, 2].min():7.2f} .. {v[:, 2].max():6.2f}')
V0, _, S0 = M.pose({}); mv = {n for n in S if np.abs(S[n]-S0[n]).max() > .01}; ok(mv == GEAR_SHELLS, f'shells that move with the gear values: {sorted(mv)}')
print('== 5. keyed values'); want = {0, 3, 5} | (G.KEYED if hose else L.BOOM_VALUES if boom else set()) | (LAMP_ARGS if lights else set()) | (MO.ARGS if motion else set())
ok(set(M.args) == want, f'{sorted(M.args, key=str)}; missing {sorted(want-set(M.args)) or "none"}, extra {sorted(set(M.args)-want, key=str) or "none"}')
for a in (0, 3, 5): n = M.args.get(a, ()); q = [k for k in n if not k.startswith('kc10_gear')]; ok(bool(n) and not q, f'value {a}: {len(n)} gear nodes{", NOT gear: "+str(q) if q else ""}')
def moved(a): v = M.pose({a: 1})[0]; return {n for n in v if n in V0 and 'gear' in n and (v[n].shape != V0[n].shape or np.abs(v[n]-V0[n]).max() > .01)}
m5, m3 = moved(5), moved(3); c5 = {n for n in m5 if any(k in n for k in CENTER)}; ok(len(c5) >= 4 and not any(k in n for n in m3 for k in CENTER), f'center leg moves on value 5 ({len(c5)} parts) and not on 3')
ok(all(n.replace('_gear_', '').count('R') == 0 or not re.search(r'(tire|leg|strut|bogie)R', n) for n in m5) and any('tireL' in n for n in m5) and any('tireR' in n for n in m3), 'value 5 moves the left leg, value 3 the right')
up = np.concatenate([v for n, v in V0.items() if 'kc10_gear' in n]); ok(up[:, 1].min() > -3.35, f'gear up: lowest gear point y {up[:, 1].min():.2f}, nothing hangs out')
print('== 6. triangles'); T = M.tris(); fam = {}
for n, t in T.items():
    if n.split('#')[0] in L.COLLISION_SHELLS: continue
    f = (n.split('_')+['', ''])[1]; fam[f] = fam.get(f, 0)+t
for f, t in fam.items(): b = L.HOSE_BUDGET if f == 'hose' else L.BUDGET.get(f)+(1100 if boom and f == 'fuselage' else 0) if f in L.BUDGET else None; print(f'      {f:10}{t:8}  {f"budget {b}" if b else ""}'); ok(t <= b, f'{f} inside its budget') if b and t > b else None
base = sum(fam.get(f, 0) for f in L.BUDGET); ok(base <= sum(L.BUDGET.values()), f'airframe {base} of {sum(L.BUDGET.values())}'); n = sum(T[c] for c in M.shell); ok(n < 600, f'collision shells {n} (limit 600)')
print(f'      whole file without shells {sum(fam.values())}')
print('RESULT', f'FAIL {len(bad)}' if bad else 'PASS'); sys.stdout.flush()
if bad: raise SystemExit(1)
