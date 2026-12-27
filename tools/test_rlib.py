# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""Self test of rlib: blender -b --python-exit-code 1 -P test_rlib.py    (about 30 s; prints ALL PASS)"""
import sys, os, math, random
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bpy, bmesh, rlib as R
from mathutils import Vector, Matrix
R.clear_scene(); k = [0]; res = []
def obj(b, pivot=None, **kw): k[0] += 1; return R.make_object(f'kc10_test_{k[0]}', b, None, pivot=pivot, **kw)
def ok(name, f):
    try: f(); res.append((name, None))
    except Exception as e: res.append((name, f'{type(e).__name__}: {e}'))
def must_fail(name, b, word):
    try: R.check_object(obj(b)); res.append((name, 'NOT DETECTED'))
    except R.RlibError as e: res.append((name, None if word in str(e) else f'wrong message: {e}'))
def cube(): b = R.new(); R.box(b, (1, 2, 3), (1, 1, 1)); return b
def cyl(): b = R.new(); R.loft(b, [[Vector((x, p.x, p.y)) for p in R.circle(1, 24)] for x in (0, 1, 2, 3)], cap0='round', cap1='flat'); return b

# checker must catch broken meshes
b = cyl(); bmesh.ops.reverse_faces(b, faces=list(b.faces)); must_fail('inside out', b, 'inside out')
b = cyl(); b.faces.ensure_lookup_table(); bmesh.ops.delete(b, geom=[b.faces[5]], context='FACES'); must_fail('hole', b, 'open edges')
b = cyl(); b.faces.ensure_lookup_table(); bmesh.ops.reverse_faces(b, faces=[b.faces[5]]); must_fail('one flipped face', b, 'flipped')
b = cyl(); b.verts.new((9, 9, 9)); must_fail('loose vert', b, 'loose')
b = cyl(); b.faces.ensure_lookup_table(); r = bmesh.ops.inset_region(b, faces=[b.faces[5]], thickness=0); must_fail('zero-area / doubled', b, 'zero-area')
b = R.new(); R.loft(b, [[Vector((x, p.x*s, p.y)) for p in R.circle(1, 24)] for x, s in ((0, 1), (1, 1), (2, 1), (1.2, .5), (.8, .4))]); 
b2 = cyl(); [setattr(v, 'co', Vector((v.co.x, v.co.y*(-1 if v.co.x > 1.5 else 1), v.co.z))) for v in b2.verts]; must_fail('bow-tie loft', b2, 'inside out'); b.free()
b = cube(); bmesh.ops.delete(b, geom=list(b.faces)[:1], context='FACES')
ok('open shell flagged', lambda: R.check_object(obj(b), open_ok=True))
b = cube(); bmesh.ops.delete(b, geom=list(b.faces)[:1], context='FACES'); bmesh.ops.reverse_faces(b, faces=list(b.faces))
def f():
    try: R.check_object(obj(b), open_ok=True)
    except R.RlibError: return
    raise Exception('inward open shell NOT DETECTED')
ok('open shell inward', f)

# control-surface cuts over many wings
random.seed(3)
for t in range(120):
    def f():
        sw = random.uniform(-1.5, .2); c1 = random.uniform(.5, 1.6); dz = random.uniform(-.3, .5); tw = random.uniform(-3, 3)
        foil = random.choice([R.supercritical(random.uniform(.09, .15), .015, n=random.choice((14, 20, 28))), R.naca4('2412', n=16), R.naca4('0010', n=20)])
        w = R.new(); le = lambda y: Vector((sw*y/6, y, dz*y/6)); ch = lambda y: 1.8+(c1-1.8)*y/6
        n = random.choice((1, 6, 13, 24)); tw *= n > 1; R.loft(w, [R.place_airfoil(foil, le(y), ch(y), tw*y/6) for y in R.spread(0, 6, n)], sharp=(0, -1), cap1=random.choice(('flat', 'tip')))
        y0 = random.uniform(.2, 2.5); y1 = y0+random.uniform(.5, 3); q = random.uniform(.6, .82)
        p = lambda y: le(y)+Vector((-q*ch(y), 0, 0)); V0 = w.calc_volume()
        s, h = R.cut_control(w, y0, y1, p(y0), p(y1), nose=random.choice((0, .5, 1)))
        a, c = R.check_object(obj(w)), R.check_object(obj(s, h.matrix()))
        assert -.004*V0 < V0-a['volume']-c['volume'] < .06*V0, (n, V0, a['volume'], c['volume'])
    ok(f'cut_control {t}', f)

# canted V-tail with cuts square to the fin, both sides
def f():
    c = math.radians(42); S = Vector((0, math.cos(c), math.sin(c))); up = (0, -math.sin(c), math.cos(c)); foil = R.naca4('0009', 18)
    w = R.new(); le = lambda s: Vector((-5-.6*s, .4, .2))+S*s; o = Vector((0, .4, .2)).dot(S)
    R.loft(w, [R.place_airfoil(foil, le(s), 1.8-.25*s, up=up) for s in R.spread(0, 2.4, 10)], sharp=(0, -1), cap1='tip')
    p = lambda s: le(s)+Vector((-.68*(1.8-.25*s), 0, 0)); s, h = R.cut_control(w, o+.3, o+2.1, p(.3), p(2.1), normal=S)
    assert abs(h.axis.dot(S)) > .8; m = R.mirrored(s); [R.check_object(obj(x)) for x in (w, s, m)]
ok('V-tail ruddervator + mirror', f)

# doors on a chined body, random outlines, one leaf and two, also across the chine
for t in range(40):
    def f():
        b = R.new(); n = random.uniform(1, 1.6)
        R.loft(b, [[Vector((x, y, z)) for y, z in R.hull_section(1-.05*x*x, (.6, 2.2, n), (.5, 4, n), 64)] for x in R.spread(2, -2, random.choice((8, 30)))], sharp=(16, 48))
        s = b.copy(); a = random.uniform(-1.2, 0); q = random.uniform(-.55, 0); L = random.uniform(.4, 1.2); W = random.uniform(.2, .5); d = (0, 0, -1); k = random.uniform(0, .1)
        o = [(a, q, 0), (a+L, q+k, 0), (a+L, q+W+k, 0), (a, q+W, 0)]; m0, m1 = (a, q+W/2, 0), (a+L, q+W/2+k, 0)
        R.cut_well(b, o, d, .3); R.check_object(obj(b))
        for leaf in ([o[0], o[1], m1, m0], [m0, m1, o[2], o[3]]):
            D, h = R.cut_door(s, leaf, d, .02, .004, hinge_edge=0); assert R.check_object(obj(D, h.matrix()))['volume'] > .015*.004*.5
    ok(f'well + doors {t}', f)

# double-lobe section of an airliner (made-up numbers)
def f():
    for blend in (0.0, .3):
        p = R.double_lobe(1.83, .5, 1.55, -.75, blend, 96); n = len(p); z = (.5**2-.75**2-1.83**2+1.55**2)/(2*1.25)
        assert n == 96 and abs(p[0].x) < 1e-9 and abs(p[48].x) < 1e-9 and abs(p[48].y-2.33) < 1e-6 and abs(p[0].y+2.3) < 1e-6
        assert abs(p[24].y-z) < 1e-6 and all(abs(p[i].x+p[n-i].x) < 1e-9 and abs(p[i].y-p[n-i].y) < 1e-9 for i in range(1, 48))
        for q in p[:49]:
            if q.y > z+blend: assert abs(math.hypot(q.x, q.y-.5)-1.83) < 2e-3, ('upper', tuple(q))
            elif q.y < z-blend: assert abs(math.hypot(q.x, q.y+.75)-1.55) < 2e-3, ('lower', tuple(q))
        raw = math.sqrt(1.83**2-(z-.5)**2)
        assert abs(p[24].x-raw) < 1e-4 if not blend else .01 < p[24].x-raw < .2, (blend, p[24].x, raw)
        if blend: assert max((p[i]-p[i-1]).angle(p[i+1]-p[i]) for i in range(1, 48)) < math.radians(12), 'blended waist has a corner'
ok('double lobe: circles, crease, blend', f)
def f():
    T = R.table([(0, .0, -.3, .0, -.3, 0), (1.5, 1.1, .1, .9, -.6, .15), (5, 1.83, .5, 1.55, -.75, .3), (10, 1.83, .5, 1.55, -.75, .3)], 'pchip', nose=0)
    X = [20-x for x in [.015, .06, .14, .27]+R.spread(.45, 10, 30, 'start')]
    b = R.new(); R.loft(b, [R.lobe_ring(x, *T(20-x), count=72) for x in X], cap0='point', cap_depth=.015); r = R.check_object(obj(b, free=False)); assert not r['warn'], r['warn']
    assert abs(max(v.co.z for v in b.verts)-2.33) < 1e-4 and abs(max(v.co.y for v in b.verts)-1.83) < 2e-3
    b = R.new(); R.loft(b, [R.lobe_ring(x, 1.83, .5, 1.55, -.75, 0, 64) for x in (0, 3, 6)], sharp=(16, 48)); r = R.check_object(obj(b)); assert not r['warn'] and r['sharp'] >= 4
ok('double lobe: nose loft + crisp crease loft', f)
for a in ((1.8, .5, 1.0, .2), (1.0, .5, 1.8, -.2), (1.5, 0, 1.5, 0), (.02, 0, .02, -.01)):       # one circle inside the other, equal, tiny
    def f():
        b = R.new(); R.loft(b, [R.lobe_ring(x, *a, blend=.3) for x in (0, 1, 2)]); r = R.check_object(obj(b)); assert not r['warn'], r['warn']
    ok(f'double lobe: degenerate {a}', f)
def f():
    for n in ('xx_wing_L', 'kc10_engine_L', 'kc10_wing', 'kc10_pylon_L', 'yy_wing_L', 'kc10_boom_x'): assert not R.NAME_RE.match(n), n
    for n in ('kc10_engines_cowlL1', 'kc10_engines_pylonL', 'kc10_hose_basketR', 'kc10_wing_flap_inL'): assert R.NAME_RE.match(n), n
ok('object name rule', f)

# the rest
def f():
    b = cyl(); t = R.bvh(b); r = [Vector((1.5+.3*p.x, .3*p.y, 3)) for p in R.circle(1, 20)]; q = R.new()
    R.loft(q, [r, R.project_ring(r, t, (0, 0, -1), -.02)]); R.check_object(obj(q)); assert all(abs(v.co.z) < 3.01 for v in q.verts) if q.is_valid else 1
ok('project_ring', f)
def f():
    b = R.new(); c = lambda x, r: [Vector((x, p.x*r, p.y*r)) for p in R.circle(1, 20)]
    A = R.loft(b, [c(0, 1), c(1, 1)], cap1='open'); B = R.loft(b, [c(2, .7), c(3, .7)], cap0='open'); R.bridge(b, A.end1, B.end0); R.fix_outward(b); R.check_object(obj(b))
ok('open lofts + bridge', f)
def f():
    b = R.new(); R.tire(b, (0, 0, 0), .3, .2, .15); R.hub(b, (0, 0, 0), .15, .2); R.tube(b, [(1, 0, 0), (1, 0, 1), (1, 1, 1)], .03, bend=.1)
    R.revolve(b, [(0, 0), (.1, .2), (1, .3), (1.2, .25), (1.2, .2), (.9, .2)], origin=(3, 0, 0)); R.check_object(obj(b))
ok('tire hub tube revolve', f)
def f():
    f = R.table([(0, 1.), (1, 2.), (2, 2.), (5, 0.)], 'pchip'); assert max(f(i/20)[0] for i in range(101)) <= 2+1e-9
    for kd in ('linear', 'catmull', 'pchip', 'cubic'): g = R.table([(0, 1.), (1, 3.), (2, 2.)], kd); assert abs(g(1)[0]-3) < 1e-9
    r = R.hull_section(1, (.6, 2, 1), (.4, 4, 1), 48); assert abs(r[12].x-1) < 1e-6 and abs(r[12].y) < 1e-6 and abs(r[0].x)+abs(r[24].x) < 1e-6
ok('splines, section indices', f)
# what ED's exporter reads (mesh_builder.py: loops.foreach_get('normal')) = our corner normals incl. sharp edges and custom normals
def f():
    b = cyl(); s = b.copy(); o = obj(b); R.normals_from(o, s); m = o.data; n = [0.0]*(3*len(m.loops)); m.loops.foreach_get('normal', n)
    assert m.has_custom_normals and all((Vector(n[3*i:3*i+3])-c.vector).length < 1e-4 for i, c in enumerate(m.corner_normals))
    v = {}
    for l, c in zip(m.loops, m.corner_normals): v.setdefault(l.vertex_index, []).append(c.vector.copy())
    assert any((x-l[0]).length > .5 for l in v.values() for x in l), 'sharp rim lost'
ok('exporter normals', f)
# ---------------------------------------------------------------- airliner helpers, at real size and real distance from the origin
def ext(b, k, f): return f(v.co[k] for v in b.verts)
WL = dict(tip=(-12.6, 29.9, 3.4), chord=.9, tc=.08, blend=.9)
def wing_rows(j=lambda a: 0): return [(2, 6.8, -4.2, -1.4, 4+j(1), .15), (9.4, 2.4, -5.0, -.75, 1.5+j(1), .12), (28.7, -9.5+j(.5), -12.0+j(.2), 1.0+j(.5), -2+j(1), .10)]
def f():
    P = R.Planform(wing_rows(), winglet=WL); b = R.new(); P.build(b); r = R.check_object(obj(b, free=False))
    assert abs(ext(b, 1, max)-29.9) < .025 and abs(ext(b, 2, max)-3.4) < .02, (ext(b, 1, max), ext(b, 2, max)); assert not r['warn'], r['warn']
    for y, a, c in ((2, 6.8, -4.2), (9.4, 2.4, -5.0)):                        # table stations are hit exactly
        x = [v.co.x for v in b.verts if abs(v.co.y-y) < 1e-5]; assert abs(max(x)-a) < .02 and abs(min(x)-c) < .02, (y, max(x), min(x))
    u, l = P.skin(9.4, .4); assert .11 < (u-l).length/7.4 < .13, (u-l).length; m = P.chord(9.4, .4); assert l.z < m.z < u.z
    te = P.ring(20); assert abs((te[0]-te[-1]).length-.010) < 5e-4
    n = [f.normal.z*(1 if f.calc_center_median().z > P.chord(min(f.calc_center_median().y, 27), .5).z else -1) for f in b.faces if 3 < f.calc_center_median().y < 27 and len(f.verts) == 4]
    m = R.mirrored(b); assert m.calc_volume(signed=True) > 0; R.check_object(obj(m))
ok('planform: kink, winglet, exact stations, mirror', f)
def f():
    b = R.new(); R.Planform(wing_rows()).build(b); assert abs(ext(b, 1, max)-28.7) < .003, ext(b, 1, max); b = R.new(); R.Planform(wing_rows(), tip='flat').build(b); assert abs(ext(b, 1, max)-28.7) < 1e-5; R.check_object(obj(b))
ok('planform: exact span', f)
for t in range(40):
    def f():
        P = R.Planform(wing_rows(lambda a: random.uniform(-a, a)), winglet=(WL if t % 4 == 1 else dict(WL, base=(-9.95, 2.05))) if t % 2 else None, camber=random.uniform(0, .02), n=random.choice((20, 28)), brk=(.75,))
        w = R.new(); c = [(3.2+random.random(), 9.2), (9.6, 18+random.uniform(0, 3)), (22, 26.5)]; P.build(w, n=random.choice((30, 44)), keep=[y for q in c for y in q]); skin = w.copy(); V0 = w.calc_volume(); V = 0
        for y0, y1 in c:
            k = random.uniform(.68, .78); s, h = (R.cut_flap if t % 4 else R.cut_control)(w, y0, y1, P.chord(y0, k), P.chord(y1, k), gap=.02, side_gap=.01); o = obj(s, h.matrix(), sharp_deg=40); V += R.check_object(o)['volume']; R.normals_from(o, skin)
        a = P.chord(11, .55), P.chord(16, .55), P.chord(16, .66), P.chord(11, .66); s, h = R.cut_spoiler(w, a, thick=.03, gap=.008, depth=.05); R.check_object(obj(s, h.matrix()))
        o = obj(w, sharp_deg=40); v = R.check_object(o)['volume']; assert R.normals_from(o, skin) > 1000; assert -.002*V0 < V0-V-v < .06*V0, (V0, V, v)
    ok(f'airliner wing + 3 surfaces + spoiler {t}', f)
def f():                                                    # fin (axis z) with a rudder cut square to z, and a stabilizer
    P = R.Planform([(2.4, -19, -27.5, 0, 0, .11), (11.5, -26.5, -29.5, 0, 0, .10)], axis='z', camber=0, te=.012); b = R.new(); P.build(b, 16, keep=(3.4, 11)); sk = b.copy()
    assert abs(ext(b, 1, max)+ext(b, 1, min)) < 1e-4 and abs(ext(b, 0, max)+19) < .1
    s, h = R.cut_flap(b, 3.4, 11, P.chord(3.4, .7), P.chord(11, .7), normal=(0, 0, 1), gap=.015); assert abs(h.axis.z) > .9; [R.check_object(obj(x)) for x in (b, s)]
ok('fin + rudder', f)
AA = [[1.52, 0], [1.4, .593], [1.2, .935], [.9, 1.227], [.6, 1.399], [.3, 1.494], [0, 1.524], [-.3, 1.492], [-.6, 1.458], [-.9, 1.372], [-1.1, 1.259], [-1.2, 1.18], [-1.619, .3], [-1.619, 0]]
BB = [[1.54, 0], [1.4, .642], [1.2, .965], [.9, 1.249], [.6, 1.418], [.3, 1.511], [0, 1.54], [-.3, 1.51], [-.6, 1.445], [-.9, 1.372], [-1.1, 1.286], [-1.2, 1.225], [-1.6, .6], [-1.724, 0]]
def f():                                                    # a drawn section must come back out of the cowl
    b = R.new(); R.nacelle(b, (0, 0, 0), 1.16, (.6, 1.13), (1.6, 1.235), dict(top=[(1.37, 1.52), (3, 1.52), (7.32, .945)], bottom=[(1.37, 1.619), (3, 1.63), (7.32, .945)], width=[(1.37, 1.524), (3, 1.54), (7.32, .945)]), (5.9, 1.0), sections=[(1.37, AA)], seg=96, n_out=60)
    t = R.bvh(b)
    for z, w in AA[1:-2]:
        h = t.ray_cast(Vector((-1.37, 5, z)), Vector((0, -1, 0)))[0]; assert h and abs(h.y-w) < .02, (z, w, h)
ok('nacelle hits the drawn section', f)
def f():
    b = R.new(); sq = [(-1, -1), (1, -1), (1, 1), (-1, 1)]; L = R.loft_sections(b, [(28, AA), (26, BB), (24, AA)], half=True, origin=(0, 9, -3)); R.check_object(obj(b, free=False)); assert abs(L.rings[0][0].co.y-9) < 1e-5 and abs(L.rings[0][32].co.y-9) < 1e-5 and abs(L.rings[0][32].co.z+1.48) < 1e-5
    b = R.new(); R.loft_sections(b, [(0, sq), (3, [(p.x*1.5, p.y*1.2) for p in R.circle(1, 40)]), (6, sq[::-1])]); R.check_object(obj(b))
ok('loft_sections', f)
for t in range(30):
    def f():
        q = random.uniform(.9, 1.1); z = lambda a: [(x, r*q) for x, r in a]; round_ = [(.5, 1.36), (1.4, 1.47), (2.3, 1.51), (3.6, 1.48), (5.6, 1.27), (7.32, .945)]
        N = dict(r_lip=1.16*q, throat=(.6, 1.13*q), fan=(1.6, 1.235*q), nozzle=(5.9, 1.0*q), te=.012, outer=z(round_) if t % 3 == 0 else dict(top=z(round_), bottom=z([(.4, 1.47), (1.4, 1.63), (2.3, 1.635), (3.6, 1.56), (5.6, 1.27), (7.32, .945)]), width=z([(1.37, 1.525), (3.07, 1.54), (5.6, 1.245), (7.32, .945)])))
        if t % 3 == 1: N['sections'] = [(1.37, AA), (3.07, BB), (5.6, [(1, 0), (.7071, .7071), (0, 1), (-.7071, .7071), (-1, 0)])]
        o = (12.5, 9.37, -3.1); b = R.new(); F = R.nacelle(b, o, scarf=random.uniform(-3, 6), seg=random.choice((48, 64, 72)), **N); r = R.check_object(obj(b, free=False)); assert r['shells'] == 1 and not r['warn'], r['warn']
        c = Vector(o); b.normal_update()
        for g in b.faces:                                   # lip points forward, outside away from the axis, duct toward it
            m = g.calc_center_median(); rad = Vector((0, m.y-c.y, m.z-c.z)); d = c.x-m.x
            if 1.9 < d < 4.5: assert g.normal.dot(rad) > 0 if rad.length > 1.3*q else g.normal.dot(rad) < 0, (tuple(m), tuple(g.normal))
        if t % 3: assert abs(ext(b, 2, min)-c.z+1.635*q) < .02 and abs(ext(b, 2, max)-c.z-1.51*q) < .02, (ext(b, 2, min)-c.z, ext(b, 2, max)-c.z)
        assert abs(ext(b, 0, min)-c.x+7.32) < 1e-4 and -.25 < ext(b, 0, max)-c.x < .25
        f1 = R.new(); R.fan(f1, o, 1.6, 1.235*q); R.exhaust_plug(f1, o, 5.9, 1.0*q, .45, 1.4); r = R.check_object(obj(f1)); assert r['shells'] == 28, r['shells']
    ok(f'nacelle + fan + plug {t}', f)
def f():
    try: R.nacelle(R.new(), (0, 0, 0), 1.36, (.55, 1.22), (1.5, 1.25), [(1.5, 1.5), (6, 1.0)], (4.0, 1.4))
    except R.RlibError as e: assert 'breaks through' in str(e); return
    raise Exception('duct outside the cowl NOT DETECTED')
ok('nacelle wall check', f)
for t in range(30):
    def f():
        b = R.new(); L = random.uniform(3, 14); c = random.choice(((0, 0), (1.2, 1.8), (L*.5, L*.5), (.8, 0))); w = random.uniform(.15, 2.5)
        R.fairing(b, (-3, 12, -.6), (-3-L, 12.4, -.6-L*.05), [(0, w*.6, .1, .3), (L*.4, w, random.choice((.2, -.1)), .7), (L, w*.3, .05, .2, 2, 4)], close=c, count=random.choice((24, 32, 48)))
        r = R.check_object(obj(b, free=False)); assert not r['warn'], r['warn']; a = Vector((-L, .4, -L*.05)).normalized()
        q = [(v.co-Vector((-3, 12, -.6))).dot(a) for v in b.verts]; assert abs(min(q)) < .1
    ok(f'fairing {t}', f)
def f():                                                    # blunt nose from a table that starts at zero
    T = R.table([(29.4, 0, 0, 0), (28.9, .75, .55, -.70), (27.4, 1.55, 1.25, -1.4), (24.4, 2.5, 2.4, -2.2), (21.4, 2.82, 2.82, -2.82)], 'pchip', nose=29.4)
    b = R.new(); R.loft(b, [R.xring(x, *T(x)) for x in [29.38, 29.3, 29.15]+R.spread(28.9, 18, 20)], cap0='point', cap_depth=.02); R.check_object(obj(b, free=False))
    assert T(29.39)[0] > .08 and abs(T(24.4)[0]-2.5) < 1e-6; t = R.bvh(b); d = R.depth_inside([(20, 0, 0), (20, 2.7, 0), (20, 3.0, 0), (35, 0, 0)], t)
    assert abs(d[0]-2) < 1e-4 and .1 < d[1] < .13 and -.2 < d[2] < -.17 and d[3] < 0, d
ok('blunt nose table, xring, depth_inside', f)
def f():
    for bad in ([(0, -5, 5, 0, 0, .1), (9, -6, 1, 0, 0, .1)], [(0, 5, -5, 0, 0, 12), (9, 1, -1, 0, 0, 12)]):
        try: R.Planform(bad)
        except R.RlibError: continue
        raise Exception('bad planform NOT DETECTED')
ok('planform input checks', f)
for off in ((26, -27, 8), (-28, 25, -4)):                   # wells and doors far from the origin
    def f():
        b = R.new(); R.loft(b, [[Vector((x, y, z)) for y, z in R.hull_section(2.82, (2.82, 2, 2), (2.82, 2, 2), 72)] for x in R.spread(4, -4, 24)]); R.transform(b, R.Matrix.Translation(off)); s = b.copy()
        q = Vector(off); o = [q+Vector(p) for p in ((2, -.5, 0), (2, .5, 0), (-1.5, .5, 0), (-1.5, -.5, 0))]; m0, m1 = (o[0]+o[1])/2, (o[2]+o[3])/2; d = (0, 0, -1)
        R.cut_well(b, o, d, 1.6); R.check_object(obj(b))
        for i, leaf in enumerate(([m0, o[1], o[2], m1], [o[0], m0, m1, o[3]])): D, h = R.cut_door(s, leaf, d, .04, .006, hinge_edge=1 if i == 0 else 3); R.check_object(obj(D, h.matrix()))
    ok(f'well + doors at {off}', f)
bad = [r for r in res if r[1]]
for n, e in bad: print('FAIL', n, e)
print('Blender', bpy.app.version_string, len(res), 'tests', 'ALL PASS' if not bad else f'{len(bad)} FAILED')
if bad: raise SystemExit(1)
