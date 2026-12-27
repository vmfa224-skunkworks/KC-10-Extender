# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""KC-10A, family `fuselage`: round DC-10 body with the wing-body fairing, flight-deck glazing, boom operator's tub with its window and recess,
hose tunnel with collar (starboard), stowed boom with its H tail, power unit exhaust, antennas, lamps, director light slots.
blender -b -P parts/part_fuselage.py -- --out DIR [--with wing,gear] [--selftest] [--preview] [--force]  -> DIR/fuselage.blend + check_scene
API: skin() -> bmesh (closed outer body with the wing-body fairing, nothing cut); build(mat, ctx) with ctx['body_cutters'] = [f(bm)];
section(x) -> (half width, z top, z bottom, z widest), body only; body_y(x, z) -> skin half width, fairing included. All x here = meters aft of the nose tip.
How: one loft. A skin point is polar about the middle of its station: angle a from the keel (0) to the crown (pi), radius = ellipse + depth of the
fairing * how far the fairing has grown there. Index 0 keel, HALF crown."""
import sys, os, math
_H = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [_H, os.path.join(os.path.dirname(_H), 'tools'), os.path.dirname(_H)]
from math import pi, sin, cos, sqrt, atan2, radians, degrees
import numpy as np
import bpy, bmesh
from mathutils import Vector
import rlib as R
import layout as L

X, NX = L.X, L.NOSE_X
ANG = [radians(a) for a in (0, 8.5, 15.5, 21.4, 26.5, 32.5, 38, 42.5, 46.5, 50.5, 55, 61, 68, 75, 81, 85.5, 90)]+[pi/2+pi/2*i/11 for i in range(1, 12)]      # columns: close together round the fairing's corner
HALF = len(ANG)-1; N = 2*HALF; SHARP_DEG = 34; END = L.TAIL_CONE_END_X
_ss = lambda x, a, b: (lambda u: u*u*(3-2*u))(min(max((x-a)/(b-a), 0.), 1.))
_tab = lambda rows, kind='pchip': R.spline([r[0] for r in rows], [r[1] for r in rows], kind)

# ---- numbers that are not in layout.py
RADOME_BREAK = 1.0                                                   # slope break of the crown line under the windshield
TAIL_HW = [(51.5, .46), (51.8, .34), (51.93, .19)]                   # blunt, rounded tail end instead of .08 at 51.9
M_TOP = [(0, 2), (.7, 1.85), (1.05, 1.5), (1.65, 1.48), (2.3, 1.57), (3.15, 1.68), (4.2, 1.86), (5.6, 2), (46, 2), (50, 2.5), (51.5, 2.8), (60, 2.8)]      # upper section exponent, solved from the CAD window corners
FAIR_FRONT = [(-2.80, 23.6), (-2.62, 21.7), *[(z, x) for x, z in L.BELLY_FAIRING['front_edge'] if x < 21.9 and z < .02], (.02, 21.88)]      # (z on the body circle, x): front outline
FAIR_REAR = [(-2.80, 34.4)]+[(z, x) for x, z in L.BELLY_FAIRING['rear_edge']][::-1]+[(-.55, 34.0), (-.50, 30.0), (-.47, 25.3), (-.43, 24.39), (-.25, 23.77), (-.08, 23.09), (.02, 21.92)]
FAIR_GROW = (4.2, 5.2)                                               # length over which it swells behind the front edge / ahead of the rear edge [photos, by eye]
RECESS = dict(x=(41.35, 43.10), half_width=(.73, .55), top=-1.72)    # open recess behind the operator's window
TUB = [(38.60, .05, -2.975), (38.95, .20, -3.005), (39.4, .35, -3.035), (39.9, .47, -3.05), (40.5, .58, -3.05), (41.1, .645, -3.035), (41.42, .66, -3.0), (41.52, .64, -2.955)]      # x, half width at the skin, z bottom
TUB_TOP, TUB_TAPER = -2.02, .68                                      # buried upper edge; half width at the bottom / at the skin: the sides slope
WINDOW = dict(half_top=.52, half_bottom=.39, z=(-2.85, -2.10))       # the operator's wide window in the tub's rear face
SIDE_WINDOW = dict(x=(40.0, 40.62), t=(.18, .86)); SIDE_LAMP = (39.55, .5, .055)      # t = share of the sloping side, bottom to skin
# hose mouth [rear_below_boom_riat2010, hose_rear_right_f18_1997, ramp_rear_right_2012]: a bare-metal tube with a rounded end stands in a shallow rectangular recess. The real ring is about .50 .. .55 across; ours is wider because the swinging hose needs the .335 bore
MOUTH = dict(bore=.3365, outer=.364, hole=.370, lip=(.22, .98), proud=.025, recess_x=(43.50, 44.62), recess_y=(-1.50, -.90), depth=.065, tuck=.10)
APU = dict(x=(48.32, 50.10), z_front=(-.70, .08), z_rear=(-.27, .22), depth=.30)      # exhaust trough, starboard: two camera fits agree within .2 (layout says 47.0 .. 48.9, +-.4)
# stowed boom: x, half width, top, bottom (bottom line = layout.BOOM['bottom'])
BOOM_ST = [(43.50, .27, -1.90, -2.17), (43.62, .345, -1.82, -2.27), (43.85, .375, -1.76, -2.325), (44.25, .38, -1.72, -2.345), (44.62, .36, -1.68, -2.28), (44.95, .285, -1.68, -2.175), (45.4, .222, -1.64, -2.05),
           (46.7, .212, -1.23, -1.665), (48.0, .212, -.86, -1.28), (49.2, .217, -.50, -.965), (50.2, .225, -.20, -.70), (51.2, .24, .13, -.39), (52.0, .255, .42, -.14), (52.7, .262, .68, -.045), (53.5, .252, .92, .05),
           (54.4, .222, 1.02, .30), (55.0, .207, 1.055, .49), (55.42, .20, 1.08, .615)]
BOOM_RAKE = .09                                                      # the mouth's upper lip is farther aft
FIN = [(.33, 52.80, 53.17, .03), (.40, 52.64, 53.25, .06), (.62, 52.42, 53.31, .085), (.80, 52.34, 53.30, .10), (1.05, 52.36, 53.14, .085), (1.50, 52.44, 52.87, .055), (1.56, 52.49, 52.83, .03)]      # z, x front, x rear, thickness


class Fair:
    """Penalized least squares (third difference) on a uniform grid of g(x); breaks = x where the slope may jump; pins = held exactly."""
    def __init__(s, pts, lam, g=lambda x: x, n=300, breaks=(), pins=()):
        s.g = g; a, b = g(pts[0][0]), g(pts[-1][0]); s.a, s.h, s.n = a, (b-a)/n, n; A = np.zeros((n+1, n+1)); y = np.zeros(n+1)
        for k, (x, v) in enumerate(pts):
            t = (g(x)-a)/s.h; i = min(int(t), n-1); r = np.zeros(n+1); r[i] = 1-t+i; r[i+1] = t-i
            w = 1e5 if k in (0, len(pts)-1) or x in pins else 1.; A += w*np.outer(r, r); y += w*v*r
        D = np.diff(np.eye(n+1), 3, axis=0)/s.h**3; W = np.ones(len(D))
        for q in breaks: i = int((g(q)-a)/s.h); W[max(i-3, 0):i+2] = 1e-4
        s.v = np.linalg.solve(A+lam*s.h*(D.T*W)@D, y)

    def __call__(s, x): return float(np.interp((s.g(x)-s.a)/s.h, np.arange(s.n+1), s.v))


_C, _SEC = {}, {}
FLAT = dict(z_top=L.FUSE_R, z_bot=-L.FUSE_R, half_width=L.FUSE_R)
_tail = lambda x: x if x < 50 else 50+2*sqrt(1.99)*(sqrt(1.99)-sqrt(max(END-x, 0)))      # C1; spreads the last 2 m so that the end is round


def curves():
    if not _C:
        for k, v in FLAT.items():
            q = [(p['x'], p[k]) for p in L.NOSE_PROFILE]+[(x, v) for x in (10.5, 11, 12, 13, 14)]
            _C['n', k] = Fair(q, 4e-7, sqrt, 320, breaks=(RADOME_BREAK,) if k == 'z_top' else (), pins=(12, 13))
            q = [(p['x'], p[k]) for p in L.AFT_PROFILE if p['x'] < 51.2 or k != 'half_width']
            if k == 'half_width': q += TAIL_HW
            q = [(x, v) for x in (30, 31, 32)]+[(x, max(z, -L.FUSE_R)) for x, z in q]+[(END, 0. if k == 'half_width' else 1.17)]
            _C['t', k] = Fair(q, 5e-4, _tail, 340, pins=(31, 32))
    return _C


MT = _tab(M_TOP)


def section(x):
    """(half width, z_top, z_bot, z_wide) without the wing-body fairing"""
    if 13 <= x <= 31: return L.FUSE_R, L.FUSE_R, -L.FUSE_R, 0.
    if x not in _SEC: c = curves(); e = 'n' if x < 13 else 't'; t, b, w = (c[e, k](x) for k in ('z_top', 'z_bot', 'half_width')); _SEC[x] = w, t, b, (t+b)/2
    return _SEC[x]


def _rb(x, a, sec=None):
    """polar radius of the plain body at angle a from the keel"""
    w, t, b, zw = sec or section(x); s, c = abs(sin(a)), cos(a)
    if c > 0: return 1/sqrt((s/w)**2+(c/(zw-b))**2)
    m = MT(x); return 1/((s/w)**m+(-c/(t-zw))**m)**(1/m)


_A = lambda z: atan2(sqrt(max(L.FUSE_R**2-z*z, 0)), -z)              # height on the constant section -> angle from the keel
XF = _tab(sorted((_A(z), x) for z, x in FAIR_FRONT)); XR = _tab(sorted((_A(z), x) for z, x in FAIR_REAR)); A_LOW, A_TOP = _A(-2.80), _A(.02)
_RF = _tab(sorted([(atan2(y, -z), sqrt(y*y+z*z)-L.FUSE_R) for y, z in L.BELLY_FAIRING['section'][1:-1]]+[(A_LOW, 0.), (A_TOP, 0.)]))       # depth of the fairing outside the circle


_FRONT = _tab([(0, 21.6), (radians(14), 21.7)]+[(a, min(x, 21.9)) for a, x in sorted((_A(z), x) for z, x in FAIR_FRONT) if A_LOW < a < A_TOP]+[(A_TOP+.10, 21.7), (2.1, 21.0), (pi, 20.8)])      # front edge, eased at both ends
_XF = {}


def front(a):
    """x of the fairing's front edge at angle a, averaged over +-9 deg: no corner where the drawn edge turns"""
    k = round(a, 5)
    if k not in _XF: _XF[k] = sum(w*_FRONT(min(max(a+radians(d), 0), pi)) for d, w in ((-9, .1), (-6, .15), (-3, .16), (0, .18), (3, .16), (6, .15), (9, .1)))
    return _XF[k]


def radius(x, a, sec=None):
    """polar radius of the skin, fairing included"""
    a = abs(a); a = 2*pi-a if a > pi else a; r = _rb(x, a, sec)
    if not (A_LOW < a < A_TOP and 19.5 < x < 39.9): return r
    f, e = front(a), XR(a); u, v = x-f, e-x
    if u <= 0 or v <= 0: return r
    h = (e-f)/2; k = lambda s, l, m: sin(pi/2*min(s/min(l, h), 1))**m; return r+max(_RF(a), 0)*_ss(e-f, .5, 8.)*k(u, FAIR_GROW[0], 2.)*k(v, FAIR_GROW[1], 1.35)      # front: no slope at the edge, a soft swell as on the photos


def pt(x, a):
    """skin point in the model frame; a > pi = right side"""
    s = section(x); r = radius(x, a, s); return Vector((X(x), r*sin(a), s[3]-r*cos(a)))


def body_y(x, z):
    """skin half width at height z, fairing included"""
    w, t, b, zw = s = section(x)
    if not b < z < t: return 0.
    lo, hi = 0., pi
    for _ in range(44):
        m = (lo+hi)/2; lo, hi = (m, hi) if zw-radius(x, m, s)*cos(m) < z else (lo, m)
    return radius(x, lo, s)*sin(lo)


def on_skin(x, y=None, z=None, up=-1):
    """skin point and outward normal at (x, y) seen from below / above, or at (x, z) on the left side"""
    w, t, b, zw = section(x)
    if z is None:
        lo, hi = (0., pi/2) if up < 0 else (pi, pi/2)
        for _ in range(40): m = (lo+hi)/2; lo, hi = (m, hi) if radius(x, m)*sin(m) < abs(y) else (lo, m)
        a = lo if y >= 0 else -lo
    else: a = atan2(body_y(x, z), zw-z)
    n = (pt(x-.05, a)-pt(x+.05, a)).cross(pt(x, a+.02)-pt(x, a-.02)).normalized(); r = Vector((0, sin(a), -cos(a))); return pt(x, a), n if n.dot(r) > 0 else -n


STATIONS = [.012, .05, .12, .23, .38, .57, .79, 1.0, 1.18, 1.38, 1.6, 1.85, 2.15, 2.5, 2.9, 3.4, 4.0, 4.7, 5.6, 6.8, 8.3, 10.2, 12.5,
            16.0, 18.6, 20.0, 20.5, 21.0, 21.5, 22.1, 22.7, 23.3, 24.0, 24.8, 26.0, 28.5, 31.0, 33.0, 34.2, 35.2, 36.0, 36.6, 37.0, 37.5, 38.3, 39.3, 40.4, 41.5, 42.6, 43.7, 44.8, 45.9, 47.0, 48.1, 49.1, 50.0,
            50.7, 51.2, 51.55, 51.78, 51.92, 51.975]


_EDGE = _tab([(0, 37.), (radians(16), 37.), (A_LOW, 37.05)]+[(a, x) for a, x in sorted((_A(z), x) for z, x in FAIR_REAR) if radians(30.5) < a < radians(72)]+[(radians(78), 37.), (pi/2, 37.), (pi, 37.)])


def warp(x, a):
    """stations are skewed so that the ring x = 20 runs along the fairing's front edge and x = 37 along its rear edge: clean curves instead of steps"""
    if 16 < x < 26: e = front(min(a, 2*pi-a)); return 16+(x-16)*(e-16)/4 if x < 20 else e+(x-20)*(26-e)/6
    if not 33 < x < 41.5: return x
    e = _EDGE(min(a, 2*pi-a)); return 33+(x-33)*(e-33)/4 if x < 37 else e+(x-37)*(41.5-e)/4.5


def ring(x): return [(lambda a: pt(warp(x, a), a))(ANG[i] if i <= HALF else 2*pi-ANG[N-i]) for i in range(N)]


def skin():
    """closed outer body: for wells, doors, root checks and shading"""
    b = R.new(); rg = [ring(x) for x in STATIONS]
    for r in rg: r[0].y = r[HALF].y = 0
    R.loft(b, rg, cap0='point', cap_depth=.012, cap1='point')
    def off(p, q):                                                   # how far the middle of a diagonal lies off the true surface
        m = (p.co+q.co)/2; x = NX-m.x; c = section(x); return abs(sqrt(m.y**2+(m.z-c[3])**2)-radius(x, atan2(m.y, c[3]-m.z), c))
    for f in list(b.faces):                                          # bent quads: rlib.cut_well can skip them; the better diagonal keeps the fairing's edge smooth
        if len(f.verts) == 4 and X(51.95) < f.calc_center_median().x < X(1.1):
            v = list(f.verts); k = 0 if off(v[0], v[2]) < off(v[1], v[3])-1e-5 else 1; bmesh.utils.face_split(f, v[k], v[k+2])
    for f in b.faces: f.smooth = True
    b.normal_update(); return b


_BLOCK = ((27.0, 35.8, -1.2), (4.6, 9.6, -1.5))                      # x0, x1, z below: gear doors copy the normals of skin(), so the body keeps them there too


def shade(o):
    """exact surface normals on the body: averaged facet normals show as dents where columns slide over the fairing"""
    me = o.data; out = [n.vector.copy() for n in me.corner_normals]; memo = {}; worst = 0
    for p in me.polygons:
        for li in p.loop_indices:
            vi = me.loops[li].vertex_index
            if vi not in memo:
                c = me.vertices[vi].co; x = NX-c.x; memo[vi] = None
                if 3.4 < x < 51.0:
                    s = section(x); a = atan2(c.y, s[3]-c.z) % (2*pi)
                    if abs(sqrt(c.y**2+(c.z-s[3])**2)-radius(x, a, s)) < .012:
                        w = _ss(x, 3.4, 4.6)*(1-_ss(x, 50.2, 51.0)); q = min(a, 2*pi-a)
                        if 23 < x < 35 and abs(q-A_LOW) < radians(1.5): w = 0.        # the crease between lobe and keel
                        for u, v, z in _BLOCK: w *= 1-_ss(x, u-.6, u)*(1-_ss(x, v, v+.6))*(1-_ss(c.z, z, z+.35))
                        d = .06; n = (pt(x-d, a)-pt(x+d, a)).cross(pt(x, a+.02)-pt(x, a-.02)).normalized(); r = Vector((0, sin(a), -cos(a))); memo[vi] = (n if n.dot(r) > 0 else -n, w)
            if memo[vi] and memo[vi][1] > 0 and memo[vi][0].dot(p.normal) > .88: n, w = memo[vi]; worst = max(worst, n.angle(out[li])*w); out[li] = out[li].lerp(n, w).normalized()
    me.normals_split_custom_set(out); me.update(); print('SHADE body: largest change %.1f deg' % degrees(worst))


# ------------------------------------------------------------------ flight-deck windows: corners (x, y, z) from the CAD side, top and front views
PANES = dict(front=[(1.08, .065, .70), (1.63, .86, .80), (1.90, .70, 1.20), (1.52, .065, 1.21)],
             side1=[(1.73, .97, .81), (2.13, 1.40, .555), (2.29, 1.45, .57), (2.46, 1.12, 1.24), (1.99, .79, 1.21)],
             side2=[(2.44, 1.50, .55), (3.14, 1.80, .525), (3.14, 1.45, 1.25), (2.62, 1.20, 1.25)])
GROOVE, SET_BACK, FRAME_GAP = .036, .013, .014


def pane_outline(tree, pts):
    P = [Vector((X(x), y, z)) for x, y, z in pts]; n = sum(((P[i]-P[0]).cross(P[(i+1) % len(P)]-P[0]) for i in range(len(P))), Vector()).normalized(); n = -n if n.y < 0 else n
    out = [tree.ray_cast(p+n*.5, -n)[0] for p in P]; c = sum(out, Vector())/len(out); u = Vector((0, 0, 1)); u = (u-n*u.dot(n)).normalized(); w = u.cross(n); q = [Vector(((p-c).dot(w), (p-c).dot(u))) for p in out]
    if sum(q[i-1].x*q[i].y-q[i].x*q[i-1].y for i in range(len(q))) < 0: q.reverse()
    return [c+w*p.x+u*p.y for p in R.rounded_poly(q, .032, 1)], n


def cut_windows(b, src, mat):
    """six recesses in the skin, one dark pane solid in each, an open groove around it"""
    tree = R.bvh(src); g = R.new(); old = R._snap.__defaults__; R._snap.__defaults__ = (1e-5,)      # rlib's 1 mm snap can push a corner off its neighbor plane
    try:
        for name, pts in PANES.items():
            o, n = pane_outline(tree, pts); m = Vector((n.x, -n.y, n.z)); area = abs(sum((o[i]-o[0]).cross(o[(i+1) % len(o)]-o[0]).dot(n)/2 for i in range(len(o)))); per = sum((o[i-1]-o[i]).length for i in range(len(o)))
            for out, d in ((o, n), ([Vector((p.x, -p.y, p.z)) for p in o][::-1], m)):
                k = sum(abs(f.normal.dot(d))*f.calc_area() for f in R.cut_well(b, out, d, GROOVE, floor='offset'))
                if k < .985*area: raise R.RlibError('window %s: recess %.3f of %.3f m2 (a skin face was skipped)' % (name, k, area))
            p, _ = R.cut_door(src, o, n, .014, FRAME_GAP); k = sum(f.calc_area()*f.normal.dot(n) for f in p.faces if f.normal.dot(n) > .3)
            if k < .985*(area-FRAME_GAP*per): raise R.RlibError('window %s: pane %.3f m2' % (name, k))
            for v in p.verts: v.co -= n*SET_BACK
            R.join(g, R.mirrored(p)); R.join(g, p)
    finally: R._snap.__defaults__ = old
    return R.make_object('kc10_fuselage_glass_dark', g, mat, sharp_deg=30)


# ------------------------------------------------------------------ boom operator's station: recess, tub, wide window
Z = Vector((0, 0, 1)); Y = Vector((0, 1, 0))


def recess_outline(inset=0.):
    (x0, x1), (w0, w1) = RECESS['x'], RECESS['half_width']; i = inset
    return [Vector((X(x), y, 0)) for x, y in ((x0+i, -w0+i), (x0+i, w0-i), (x1-i, w1-i), (x1-i, -w1+i))]


def cut_recess(b):
    f = R.cut_well(b, recess_outline(), (0, 0, -1), .3)
    for v in {v for q in f for v in q.verts}: v.co.z = RECESS['top']
    b.normal_update()


def lining(rim, back, t=.010):
    """dark cup: rim, back = matching point loops (outer face); wall t thick, open at the rim"""
    c, d = sum(rim, Vector())/len(rim), sum(back, Vector())/len(back); ax = (d-c).normalized(); k = R.new()
    ins = lambda p, m, e: p+(m-p-ax*(m-p).dot(ax)).normalized()*t+ax*e
    R.loft(k, [back, rim, [ins(p, c, 0) for p in rim], [ins(p, d, -t) for p in back]]); return k


def operator(mat):
    b = R.new(); rg = []; row = _tab([(x, i) for i, (x, _, _) in enumerate(TUB)], 'linear'); C = {}
    for x, w, zb in TUB:
        r = min(.08, w*.4); zk = max(on_skin(x, w)[0].z+.03, zb+.02); lean = lambda z: .10*(z-zb)/(TUB_TOP-zb) if x > 41.2 else 0; C[x] = (w*TUB_TAPER, zb, w, zk)
        q = R.rounded_poly([(-w*TUB_TAPER, zb), (w*TUB_TAPER, zb), (w, zk), (w, TUB_TOP), (-w, TUB_TOP), (-w, zk)], [r, r, 0, 0, 0, 0], 4); rg.append([Vector((X(x-lean(p.y)), p.x, p.y)) for p in q])
    R.loft(b, rg, sharp_rings=(-1,)); bmesh.ops.triangulate(b, faces=[f for f in b.faces if len(f.verts) == 4 and abs(f.normal.x) < .9]); b.normal_update(); D = Vector((-1, 0, 0)); g = R.new(); (z0, z1), a, e = WINDOW['z'], WINDOW['half_bottom'], WINDOW['half_top']
    def side(x, t):                                                  # point on the sloping side, t = 0 bottom .. 1 skin
        i = min(int(row(x)), len(TUB)-2); u = row(x)-i; A, B = C[TUB[i][0]], C[TUB[i+1][0]]; y0, zb, y1, zk = [p+(q-p)*u for p, q in zip(A, B)]; return Vector((X(x), y0+(y1-y0)*t, zb+(zk-zb)*t))
    o = [Vector((0, p.x, p.y)) for p in R.rounded_poly([(-a, z0), (a, z0), (e, -2.62), (e, z1), (-e, z1), (-e, -2.62)], .05, 2)]; src = b.copy(); src.normal_update()
    R.cut_well(b, o, D, .05, floor='offset'); p, _ = R.cut_door(src, o, D, .016, .010)
    for v in p.verts: v.co.x += .026
    R.join(g, p); (x0, x1), (t0, t1) = SIDE_WINDOW['x'], SIDE_WINDOW['t']; tree = R.bvh(src); c4 = [side(x0, t0), side(x1, t0), side(x1, t1), side(x0, t1)]; d = (c4[1]-c4[0]).cross(c4[3]-c4[0]).normalized(); d = d if d.y > 0 else -d
    for s in (1, -1):                                                # one square window a side, a round lamp ahead of it
        m = lambda v: Vector((v.x, s*v.y, v.z)); o = [m(v) for v in c4]; n = m(d); R.cut_well(b, o, n, .025, floor='offset'); p, _ = R.cut_door(src, o, n, .010, .008)
        for v in p.verts: v.co -= n*.012
        R.join(g, p); x, t, r = SIDE_LAMP; h = tree.ray_cast(m(side(x, t))+n, -n); R.revolve(g, [(-.03, 0), (-.03, r), (.012, r*.85), (.018, 0)], 12, h[0], h[1])
    src.free(); out = [R.make_object('kc10_fuselage_operator', b, mat, sharp_deg=35), R.make_object('kc10_fuselage_operator_glass_dark', g, mat, sharp_deg=35)]
    q = recess_outline(.012); rim = []
    for i, p in enumerate(q):
        for t in (0, .25, .5, .75): c = p.lerp(q[(i+1) % 4], t); rim.append(Vector((c.x, c.y, on_skin(NX-c.x, c.y)[0].z+.022)))
    back = [Vector((p.x, p.y, RECESS['top']-.012)) for p in rim]; out.append(R.make_object('kc10_fuselage_recess_dark', lining(rim, back), mat, sharp_deg=50)); return out


# ------------------------------------------------------------------ hose tunnel, starboard: round opening, collar, dark lining. layout.CDS
EXIT = Vector(L.CDS['exit']); AX = Vector(L.CDS['axis']).normalized(); DEPTH = L.CDS['depth']


K = 40; UP = AX.cross(Y).normalized(); UP = UP if UP.z > 0 else -UP
_dir = lambda i, k=K: Y*cos(2*pi*i/k)+UP*sin(2*pi*i/k)               # unit vector across the axis


def _flat(p): q = p-EXIT; return q.dot(Y), q.dot(UP)


def _hull(P):
    P = sorted(set(P)); h = []
    for Q in (P, P[::-1]):
        n = len(h)
        for q in Q:
            while len(h) >= n+2 and (h[-1][0]-h[-2][0])*(q[1]-h[-2][1])-(h[-1][1]-h[-2][1])*(q[0]-h[-2][0]) <= 1e-7: h.pop()
            h.append(q)
        h.pop()
    return h


def _bay():
    """outline of the opening in the skin seen along the hose axis: the tube's circle and the shallow rectangular recess it stands in"""
    (x0, x1), (y0, y1) = MOUTH['recess_x'], MOUTH['recess_y']; c = R.rounded_poly([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], .07, 3); r = MOUTH['hole']
    return _hull([(r*cos(2*pi*i/K), r*sin(2*pi*i/K)) for i in range(K)]+[_flat((lambda q: Vector((q.x, -q.y, q.z)))(on_skin(p.x, -p.y)[0])) for p in c])


def cut_tunnel(b):
    f = R.cut_well(b, [EXIT+Y*a+UP*c for a, c in _bay()], AX, .3)
    for v in {v for q in f for v in q.verts}: v.co += AX*(-DEPTH-.06-(v.co-EXIT).dot(AX))
    b.normal_update()


def tunnel(mat):
    """one smooth bore: radius .335 from the exit aft to a rounded metal lip (square-cut look from behind, most proud at its lower edge), a funnel down to the .26 throat inside"""
    r = L.CDS['clear_radius']; ri, ro = MOUTH['bore'], MOUTH['outer']; d = DEPTH; src = skin(); t = R.bvh(src); dk, b = R.new(), R.new()
    def exit_s(v, inset=0.):                                         # where a line along the axis leaves the skin (moved in by inset)
        h = t.ray_cast(EXIT+v-AX*1.2, AX); q = (h[0]-EXIT).dot(AX); return q-inset/max(h[1].dot(AX), .2)
    (sb, st), rim = MOUTH['lip'], []
    for i in range(K):
        v = _dir(i); u = v.dot(UP); a = sb+(st-sb)*(1+u)/2; e = exit_s(v*ro)-.02+(MOUTH['proud']+.02)*(1-_ss(u, 0, .7)); m = .04; rim.append((a+e+sqrt((a-e)**2+m*m))/2)      # one slanted cut; its upper lip is tucked at the skin: the coupling swings past there
    n = K; line = lambda rad, f: [EXIT+_dir(i)*rad+AX*f(i) for i in range(n)]; m = (ri+ro)/2; w = (ro-ri)/2
    q = [line(ro, lambda i: min(exit_s(_dir(i)*ro)-.42, -.05)), line(ro, lambda i: rim[i]-.018), line(m+w*.72, lambda i: rim[i]-.004), line(m, lambda i: rim[i]), line(m-w*.72, lambda i: rim[i]-.004), line(ri, lambda i: rim[i]-.018),
         line(ri, lambda i: .0), line(ri-.022, lambda i: -.012), line(r+.018, lambda i: -.024), line(r+.006, lambda i: -.034), line(r+.005, lambda i: -.05), line(r+.020, lambda i: -.05)]
    R.loft(b, q+q[:1], cap0='open', cap1='open')                     # metal: tube, rounded lip, bore and the ring face inside
    R.loft(dk, [line(r+.018, lambda i: -d-.03), line(r+.018, lambda i: -.048), line(r+.004, lambda i: -.048), line(r+.004, lambda i: -d-.01)])      # dark: only the throat, so that the hole reads as small as the real one
    # floor of the recess: the skin moved in, from the tube to under the edge of the opening
    H = _bay(); A, B = [], []
    def reach(v):                                                    # distance to the outline along v
        x, y = v.dot(Y), v.dot(UP); best = 0
        for (ax, ay), (bx, by) in zip(H, H[1:]+H[:1]):
            ex, ey = bx-ax, by-ay; q = x*ey-y*ex
            if abs(q) > 1e-9:
                g = (ax*ey-ay*ex)/q; h = (ax*y-ay*x)/q
                if g > 0 and -1e-6 <= h <= 1+1e-6: best = max(best, g)
        return best
    for i in range(K):
        v = _dir(i); q = reach(v); rad = max(q+MOUTH['tuck']*_ss(q, ro+.005, ro+.05), ro+.002)
        for lst, k in ((A, ro-.008), (B, rad)): lst.append(EXIT+v*k+AX*exit_s(v*k, MOUTH['depth']))
    f = R.new(); R.loft(f, [A, B, [p-AX*.02 for p in B], [p-AX*.02 for p in A], A], cap0='open', cap1='open')
    src.free(); R.join(b, f); bmesh.ops.remove_doubles(b, verts=list(b.verts), dist=1e-6)
    return [R.make_object('kc10_fuselage_hose_collar', b, mat, sharp_deg=40), R.make_object('kc10_fuselage_hose_tunnel_dark', dk, mat, sharp_deg=60)]


# ------------------------------------------------------------------ power unit exhaust: a trough on the right side, deep and dark in front, running out to the skin at the rear
def _apu():
    (x0, x1), (a, c), (e, g) = APU['x'], APU['z_front'], APU['z_rear']; P = []
    for x, z in ((x0, a), (x1, e), (x1, g), (x0, c)): p, n = on_skin(x, z=z); P.append(Vector((p.x, -p.y, p.z)))
    n = (P[1]-P[0]).cross(P[3]-P[0]).normalized(); return P, n if n.y < 0 else -n


def cut_apu(b):
    P, n = _apu(); f = R.cut_well(b, P, n, .01, floor='offset'); x0, x1 = APU['x']
    for v in {v for q in f for v in q.verts}: u = (NX-v.co.x-x0)/(x1-x0); v.co -= n*(APU['depth']*(1-_ss(u, 0., 1.0))+.006)
    b.normal_update()


def apu(mat):
    P, n = _apu(); x0, x1 = APU['x']; b, k = R.new(), R.new(); f = lambda t: (P[0]+n*0).lerp(P[3], t); ax = Vector((-1, 0, 0)); ax = (ax-n*ax.dot(n)).normalized()
    sk = lambda t: (lambda q: Vector((q.x, -q.y, q.z)))(on_skin(x0, z=APU['z_front'][0]+(APU['z_front'][1]-APU['z_front'][0])*t)[0]); T = [i/8 for i in range(9)]
    prof = lambda t: [sk(t)-ax*.16-n*.03, sk(t)+ax*.02+n*(.030+.035*sin(pi*t)), sk(t)+ax*.05+n*(.026+.035*sin(pi*t)), sk(t)+ax*.05-n*.05]       # lip over the front edge
    R.loft(b, [prof(t) for t in T]); out = [R.make_object('kc10_fuselage_exhaust_lip', b, mat, sharp_deg=40)]
    R.loft(k, [[sk(t)+ax*.012-n*.012, sk(t)+ax*.05-n*.02, sk(t)+ax*.26-n*(APU['depth']*(1-_ss(.15, 0, 1))-.012), sk(t)+ax*.012-n*(APU['depth']-.012)] for t in [.03+.94*t for t in T]])      # dark throat
    return out+[R.make_object('kc10_fuselage_exhaust_dark', k, mat, sharp_deg=50)]


# ------------------------------------------------------------------ stowed boom
def boom(mat):
    b = R.new(); g = R.table(BOOM_ST, 'pchip'); n = 20; end = BOOM_ST[-1][0]; rg = []
    for x in [r[0] for r in BOOM_ST]:
        w, t, z = g(x); m = 2.15+3.2*_ss(x, 49.5, 53.0); rk = BOOM_RAKE*_ss(x, 54.3, end)
        rg.append([Vector((X(x+rk*(p.y-z)/(t-z)), p.x, p.y)) for p in R.hull_section(w, ((t-z)/2, m, 2.2), ((t-z)/2, m, 2.2), n, (t+z)/2, curv=.3)])
    c = sum(rg[-1], Vector())/n; inner = lambda k, d: [c+(p-c)*k+Vector((d, 0, -d*.24)) for p in rg[-1]]; k = len(rg)
    R.loft(b, rg+[inner(.88, 0), inner(.82, .50)], sharp_rings=(k-1, k), cap0='round', cap_depth=.06, cap1='flat')
    a = Vector((-1, 0, .27)).normalized(); e = c+Vector((.12, 0, -.05)); R.revolve(b, [(-.36, 0), (-.36, .085), (-.10, .085), (-.06, .11), (0, .11), (.03, .075), (.05, .075), (.06, .05), (.06, 0)], 14, e, a)      # nozzle inside the mouth
    q = R.new(); x0, x1 = 43.34, 43.80; zc = -1.96; rr = lambda x: .43 if x > 43.5 else .40     # curved cuff ahead of the pivot
    arc = [radians(v) for v in range(-105, 106, 15)]; P = lambda x, r, v: Vector((X(x), r*sin(v), zc-r*cos(v)))
    R.loft(q, [[P(x0, .385, v), P(x0+.10, .425, v), P(x1, .435, v), P(x1, .415, v), P(x0+.10, .405, v)] for v in arc]); R.join(b, q)
    out = [R.make_object('kc10_fuselage_boom', b, mat, sharp_deg=38)]; d = R.new()
    R.loft(d, [inner(.80, .488), inner(.86, .012), inner(.80, .012), inner(.74, .45)]); out.append(R.make_object('kc10_fuselage_boom_dark', d, mat, sharp_deg=50))
    # H tail: two elevator halves rising outboard, two fins leaning in at the top, a pod at each joint
    H = L.BOOM['h_tail']; h = R.new(); f = [(0, 0), (.05, .5), (.18, .9), (.38, 1), (.70, .6), (1, .09)]; F = f+[(u, -v) for u, v in f[:0:-1]]
    def foil(P0, P1, nrm, t): return [P0.lerp(P1, u)+nrm*(v*t/2) for u, v in F]                    # P0 leading, P1 trailing edge
    (e0, e1), zr, zt, ye = H['elevator_x'], H['elevator_z_root'], H['elevator_z_tip'], H['elevator_y']; sl = (zt-zr)/(ye-.27); rg = []
    for y in (-ye-.06, -.62, -.12, .12, .62, ye+.06): z = zr+sl*(abs(y)-.27); rg.append(foil(Vector((X(e0+.05*min(abs(y)/.6, 1)), y, z)), Vector((X(e1), y, z)), Vector((0, 0, 1)), .10))
    R.loft(h, rg); (z0, z1), yt, yb = H['fin_z'], H['fin_y_top'], H['fin_y_bottom']; yz = lambda z: yb+.05+(yt-yb)*(z-z0)/(z1-z0); ln = sqrt((yb-yt)**2+(z1-z0)**2)
    for s in (1, -1):
        nr = Vector((0, s*(z1-z0)/ln, (yb-yt)/ln)); R.loft(h, [foil(Vector((X(a), s*yz(z), z)), Vector((X(c), s*yz(z), z)), nr, t) for z, a, c, t in FIN])
        p0 = Vector((X(52.18), s*(yz(zt)+.05), zt+.02)); R.revolve(h, [(0, 0), (.02, .06), (.09, .105), (.24, .125), (.48, .12), (.80, .075), (1.08, .02), (1.10, 0)], 12, p0, Vector((-1, 0, 0)))
    return out+[R.make_object('kc10_fuselage_boom_tail', h, mat, sharp_deg=40)]


# ------------------------------------------------------------------ antennas, lamps, slots, probes
def blade(b, p, n, h, chord, tip, rake, t=.028):
    """swept antenna blade on the skin at p, along n; rake = how far the tip lies aft"""
    f = [(0, 0), (.15, .8), (.45, 1), (1, .1)]; f = f+[(u, -v) for u, v in f[:0:-1]]; w = Vector((1, 0, 0)).cross(n).normalized()
    rg = lambda z, xo, c, k: [p+n*z+Vector((-(xo+u*c-chord/2), 0, 0))+w*(v*t*k/2) for u, v in f]
    R.loft(b, [rg(-.06, 0, chord, 1), rg(h*.95, rake*.95, tip, .8), rg(h, rake+tip*.06, tip*.86, .4)], sharp=(0,))


def dome(b, p, n, rx, ry, h, seg=12, m=2.0, top=.5):
    """low oval dome (m > 2: box with round corners): rx along the body, ry across"""
    n = n.normalized(); u = Vector((1, 0, 0)); u = (u-n*u.dot(n)).normalized(); v = n.cross(u); sg = lambda q: math.copysign(abs(q)**(2/m), q)
    R.loft(b, [[p+n*z+u*(rx*k*sg(cos(2*pi*(i+.5)/seg)))+v*(ry*k*sg(sin(2*pi*(i+.5)/seg))) for i in range(seg)] for z, k in ((-.06, 1), (.35*h, 1), (.8*h, .5+top*.7 if top < .6 else .96), (h, top))])


CROWN = {c['what']: c['x'] for c in L.CROWN_ITEMS}
# x, height, chord, tip chord, rake, thickness: measured on side_left_f22_boom and travis_left_2015b (+-.03), count as on 87-0119. The disc on a post and the flat box are on 2015 and 2024 aircraft only: left out
CROWN_BLADES = [(9.3, .07, .11, .08, .02, .03), (10.8, .07, .11, .08, .02, .03), (12.2, .45, .40, .17, .24, .035), (22.3, .13, .24, .14, .07, .03), (28.5, .20, .10, .05, .09, .025)]
BELLY = dict(blades=[(10.1, .33, .30, .20, .10), (11.3, .33, .30, .20, .10)], drains=[(48.9, .36)])


def fittings(mat):
    p, w = R.new(), R.new(); at = lambda s: next(x for k, x in CROWN.items() if s in k); up = lambda x, y=0.: on_skin(x, y, up=1)
    dome(p, *up(at('plate')), .17, .17, .015, 8, 3, .9); dome(p, *up(at('blister')), .28, .15, .075, 14)
    for x, h, ch, tp, rk, t in CROWN_BLADES: blade(p, *up(x), h, ch, tp, rk, t)
    for y in (.2, -.2): dome(p, *up(at('lamps'), y), .045, .045, .03, 6)
    R.revolve(w, [(-.03, 0), (-.03, .085), (.05, .08), (.095, .05), (.11, 0)], 12, up(at('beacon'))[0], Z)
    for x, h, ch, tp, rk in BELLY['blades']: blade(p, *on_skin(x, 0), h, ch, tp, rk)
    for x in L.LIGHTS['stripe_lamps']['x']: R.revolve(p, [(-.03, 0), (-.03, .13), (.012, .125), (.02, 0)], 16, on_skin(x, 0)[0], -Z)
    for x, y in BELLY['drains']:
        for s in (1, -1): c, n = on_skin(x, s*y); blade(p, c, n, .14, .62, .30, .12, .03)
    q = L.LIGHTS['pilot_director']; a, e = q['x']; hw = q['width']/2
    for y0 in q['y']:                                                # director light slots: a dark strip 8 mm proud, ends drawn in
        rg = []
        for x, g, d in [(a, .45, .002), (a+.10, 1, .008)]+[(a+(e-a)*t, 1, .008) for t in (.25, .5, .75)]+[(e-.10, 1, .008), (e, .45, .002)]:
            r = []
            for v, o in ((-1, -.05), (1, -.05), (1, d*.4), (.9, d), (0, d), (-.9, d), (-1, d*.4)): c, n = on_skin(x, y0+v*hw*g); r.append(c+n*o)
            rg.append(r)
        R.loft(w, rg)
    one = R.new()                                                    # air data probes
    for x, z, arm, ln in ((3.0, -.60, .11, .20), (4.35, .62, .09, .14)):
        c, n = on_skin(x, z=z); R.tube(one, [c-n*.03, c+n*arm, c+n*(arm+.015)+Vector((ln, 0, 0))], [.022, .018, .010], 5)
    c, n = on_skin(L.LIGHTS['nose_side_lamp']['x'], z=L.LIGHTS['nose_side_lamp']['z']); R.revolve(one, [(-.03, 0), (-.03, .10), (.010, .095), (.016, 0)], 14, c, n)
    R.join(w, R.mirrored(one)); R.join(w, one)
    return [R.make_object('kc10_fuselage_fittings', p, mat, sharp_deg=40), R.make_object('kc10_fuselage_antennas_dark', w, mat, sharp_deg=40)]


def build(mat, ctx=None):
    ctx = ctx or {}; src = skin(); b = src.copy(); b.normal_update(); glass = cut_windows(b, src, mat); cut_tunnel(b); cut_apu(b); cut_recess(b)
    for c in ctx.get('body_cutters', ()): c(b)
    o = R.make_object('kc10_fuselage_body', b, mat, sharp_deg=SHARP_DEG); R.normals_from(o, src); shade(o); src.free()
    return [o, glass]+operator(mat)+tunnel(mat)+apu(mat)+boom(mat)+fittings(mat)


# ------------------------------------------------------------------ checks + main
def check_guide(prefix='kc10_fuselage'):
    """nothing of this family inside the clear cylinder for the hose"""
    r, d = L.CDS['clear_radius'], DEPTH; bad = []; worst = 9; u = AX.cross(Y).normalized(); trees = []
    for o in bpy.data.objects:
        if o.type == 'MESH' and o.name.startswith(prefix): b = bmesh.new(); b.from_mesh(o.data); b.transform(o.matrix_world); trees.append((o.name, R.bvh(b))); b.free()
    for n, t in trees:
        for i in range(48):
            v = Y*cos(2*pi*i/48)+u*sin(2*pi*i/48)
            for j in range(39):
                h = t.ray_cast(EXIT-AX*(.002+(d-.004)*j/38), v, 5)
                if h[0] is not None: worst = min(worst, h[3])
                if h[0] is not None and h[3] < r: bad.append((n, round(h[3], 3), round(d*j/38, 2)))
        for i in range(24):                                          # a straight look along the axis, and on along the first 12 m of trailed hose
            for q in (0, .12, .24): h = t.ray_cast(EXIT-AX*d+(u*cos(i)+Y*sin(i))*q, AX, d+(12 if q < .2 else 0)); bad += [(n, 'along', q)] if h[0] is not None else []
    bore = 9
    for n, t in trees:                                               # the .335 bore from the exit aft until it has left the belly
        for i in range(96):
            v = Y*cos(2*pi*i/96)+u*sin(2*pi*i/96)
            for j in range(56):
                h = t.ray_cast(EXIT+AX*(.004+.025*j), v, 5)
                if h[0] is not None: bore = min(bore, h[3])
    if bore < .3349: bad.append(('bore', round(bore, 4)))
    print('HOSE BORE exit to 1.38 m aft: tightest %.4f (needs .335)' % bore)
    print('HOSE GUIDE radius %.2f x %.2f: tightest %.3f, %s' % (r, d, worst, 'free' if not bad else 'BLOCKED %s' % bad[:6])); return not bad


def test_cutter(bm):
    for s in (1, -1): R.cut_well(bm, [L.P(x, s*y, 0) for x, y in ((29.4, .3), (32.0, .3), (32.0, 2.7), (29.4, 2.7))][::s], (0, 0, -1), 1.0)
    R.cut_well(bm, [L.P(x, y, 0) for x, y in ((5.4, -.6), (9.0, -.6), (9.0, .6), (5.4, .6))], (0, 0, -1), 1.2)


def main():
    A = sys.argv[sys.argv.index('--')+1:]; opt = lambda k, d=None: A[A.index(k)+1] if k in A else d
    out = os.path.abspath(opt('--out')); os.makedirs(out, exist_ok=True); R.clear_scene(); mat = R.material('Airframe'); ctx = {}
    fam = [f for f in opt('--with', '').split(',') if f]; mods = [__import__('part_'+f) for f in fam]
    if '--selftest' in A: ctx['body_cutters'] = [test_cutter]
    for m in mods:
        for k in ('body_cutters', 'wing_cutters'):
            if hasattr(m, k): ctx[k] = [*ctx.get(k, ()), *getattr(m, k)()]
        if hasattr(m, 'cut_wells') and not hasattr(m, 'body_cutters'): ctx['body_cutters'] = [*ctx.get('body_cutters', ()), m.cut_wells]
    dev = max(max(abs(section(p['x'])[1]-p['z_top']), abs(section(p['x'])[2]-max(p['z_bot'], -L.FUSE_R)), abs(section(p['x'])[0]-p['half_width']) if p['x'] < 51.4 else 0) for p in L.NOSE_PROFILE+L.AFT_PROFILE); print('SECTION largest distance from the reference table %.0f mm' % (dev*1000))
    build(mat, ctx); ok = check_guide()
    for m in mods: m.build(mat, ctx)
    if '--preview' in A:
        dk = R.material('preview_dark', (.012, .012, .014), .5); mat.node_tree.nodes['Principled BSDF'].inputs['Base Color'].default_value = (.27, .28, .28, 1)
        for o in bpy.data.objects:
            if o.name.endswith('_dark'): o.data.materials.clear(); o.data.materials.append(dk)
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(out, ('selftest' if '--selftest' in A else 'fuselage' if not fam else 'with_others')+'.blend'))
    R.check_scene(budget=L.BUDGET['fuselage'] if not fam else None, raises='--force' not in A)
    if not ok and '--force' not in A: raise SystemExit('hose guide blocked')


if __name__ == '__main__': main()
