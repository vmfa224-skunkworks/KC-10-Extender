# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""KC-10A, family `tail`: engine 2 (egg-shaped cowl on a thin blade, dark intake and fan annulus, core cowl, hollow nozzle, plug), the fin with the
shelf over the core cowl in ONE skin, upper and lower rudder, tailplane with inner and outer elevators.
blender -b -P parts/part_tail.py -- --out DIR [--with fuselage,wing] [--trim 0] [--stand-in]   -> DIR/tail.blend + check_scene + bury table
Fin and tailplane are lofted ring by ring with a hollow slot wall, so that the hinge slot runs through the tip as on the aircraft.
Tables: x aft of the nose, y left, z up (reference frame); X() turns x into the model's."""
import sys, os, importlib
_H = os.path.dirname(os.path.abspath(__file__)); _ROOT = os.path.dirname(_H)
for _p in (_H, os.path.join(_ROOT, 'tools'), _ROOT):
    if _p not in sys.path: sys.path.insert(0, _p)
import bpy
from math import sin, cos, tan, radians, pi, tau
from mathutils import Vector
import rlib as R, layout as L

X, F, T, E = L.X, L.FIN, L.TAILPLANE, L.TAIL_ENGINE
# ---- numbers that are not in layout.py
TE = .014                                   # blunt trailing edge, m
GAP, SIDE = .010, .005                      # hinge slot at the skin; half gap between neighboring surfaces
NOSE, ARC = .8, 4                           # rudder / elevator nose: depth in local half thicknesses, segments
SECTION = [(0, 0), (.013, .34), (.047, .55), (.095, .71), (.173, .85), (.32, .98), (.40, 1), (.56, .91), (.70, .71), (.85, .40), (1, 0)]      # half thickness over chord [CAD plan view of the fin foot]
U_FIX = [0, .005, .022, .06, .13, .26, .45, .72, 1]             # chord points, leading edge -> hinge
U_MOV = [0, .5, 1]                                              # hinge -> trailing edge
# fin: (z, x of the leading edge, greatest half thickness). [CAD side view, front view; tip corner tighter than the CAD's: photos]
FIN_ROWS = [(6.64, 45.710, .282), (6.86, 45.924, .277), (9.22, 48.219, .216), (12.067, 50.990, .139), (12.28, 51.215, .133), (12.36, 51.32, .130), (12.42, 51.47, .110), (12.455, 51.68, .078), (12.475, 51.98, .022)]
FIN_FOOT = [(5.90, 44.66), (6.06, 44.79), (6.11, 45.11), (6.18, 45.24), (6.29, 45.37), (6.64, 45.71)]      # (z, x): fillet at the foot; first row buried in the cowl
FOOT_HALF = .290
CHAMFER = (49.83, 6.64, 6.86)               # the rudder's lower front corner is cut off: x of the corner, z from .. to [photo tail_79-1951_c]
SHELF_X = [50.58, 51.3, 52.1, 52.75, 53.24, 53.74, 54.33, 54.88]
SHELF_LOW = [(44.5, 5.90), (46.0, 5.86), (50.0, 5.72), (50.5, 5.66), (50.58, 5.40), (52.26, 5.31), (53.4, 5.09), (54.0, 4.98), (54.40, 4.88), (54.48, 4.87), (54.9, 4.87)]      # lower edge: in the cowl wall, down ahead of the duct bulkhead (51.04), then 5 cm in the core cowl, free behind 54.45
LE_NOSES = [(11.46, 11.74), (11.84, 12.12)]                     # two small antenna noses on the leading edge: z of the foot, z of the flat top [photo 87-1023_side, +-.1]
# tailplane [CAD side view: root 1.1 deg nose up against the tip; front view]
STAB_ROWS = [(.60, None, .350), (1.40, None, .333), (3.4, None, .290), (5.44, None, .246), (8.0, None, .191), (10.53, 50.795, .137), (10.66, 50.93, .134), (10.74, 51.05, .126), (10.80, 51.18, .102), (10.83, 51.27, .072), (10.853, 51.47, .020)]
STAB_LE_Z, STAB_TE_Z = (.78, 2.24, .1777), (.478, 1.36, .1930)  # z = a + (y - b) * slope
STAB_TRIM = [-3.0, 48.0]                     # deg (- = nose down), about this x
ELEV_IN, ELEV_SPLIT = .85, 5.44
# engine 2
SEG, CSEG = 64, 48
LIP = [(41.72, 1.175, -1.255, 1.135), (41.735, 1.215, -1.315, 1.185)]     # the foremost line and the first roll: x, top, bottom, half width about z 4.82
COWL = [(41.80, 6.045, 3.440, 1.250), (41.92, 6.075, 3.400, 1.310), (42.2, 6.100, 3.330, 1.367)]+[tuple(p) for p in E['profile'][2:]]+[(51.7, 5.725, 3.150, 1.290), (52.25, 5.650, 3.210, 1.210)]      # x, top, bottom, half width
COWL_XS = [41.80, 41.92, 42.2, 42.8, 44.0, 47.0, 49.0, 50.0, 50.6, 51.2, 51.7, 52.25]
COWL_WIDE = [(41.8, 4.80), (44, 4.74), (47, 4.71), (50, 4.60), (51.2, 4.50), (52.25, 4.43)]          # z of the widest point
COWL_M = [(41.8, 2.0, 2.0), (43.0, 2.1, 2.3), (50.0, 2.1, 2.3), (52.25, 2.0, 2.0)]                   # section exponents above and below it [CAD front view]
INTAKE = [(41.735, 1.105), (41.80, 1.083), (42.00, 1.070), (42.40, 1.068), (44.05, 1.068)]           # duct in the cowl: x, radius about z 4.82
LINER_X, FACE_X, LINER_R = 42.18, 43.75, 1.060                  # bare lip ends / dark disc / dark liner radius
EXIT_IN = .014                              # thickness of the fan nozzle lip
CORE = [(51.10, .985), (52.26, .960), (52.81, .900), (53.40, .808), (53.97, .690), (54.12, .655), (54.14, .650), (54.33, .592), (54.50, .540)]     # x, radius [CAD, 2 cm fuller; the nozzle ends .4 ahead of the CAD's: photos]
CORE_BLACK = 52.34                          # ahead of this the core is black (inside the fan nozzle) [photos]
NOZZLE_IN = [(54.50, .526), (54.20, .535), (53.75, .545)]
PLUG = [(53.80, .400), (54.15, .375), (54.50, .322), (54.85, .240), (55.15, .148), (55.29, .100), (55.38, .085)]    # x, radius; open vent pipe at the tip [photos]
PYL_NOSE, PYL_REAR = .32, [(1.85, 51.10), (2.025, 50.90), (2.05, 50.78), (2.10, 50.67), (2.18, 50.57), (2.32, 50.46), (2.50, 50.36), (2.75, 50.30), (3.4, 50.28)]     # length of the round nose; rear edge (z, x), runs out along the crown [photo boom_tail_open_travis]
PYL_HALF = [(0, 1), (.20, 1), (.35, .97), (.50, .88), (.62, .77), (.74, .61), (.87, .36), (1, .06)]     # half width along the blade behind the nose, fraction of layout's .29: smooth, a break here shows as a kink on the crown
PYL_FILLET = .09                               # radius of the fillet on the crown, half of it at the rear edge


def _lerp(a, b, t): return a+(b-a)*t


def _tab(rows, x, k=1):
    if x <= rows[0][0]: return rows[0][k]
    for p, q in zip(rows, rows[1:]):
        if x <= q[0]: return _lerp(p[k], q[k], (x-p[0])/(q[0]-p[0]))
    return rows[-1][k]


_sec = R.table([(u**.5, t) for u, t in SECTION], 'pchip')
def section(u, h):
    """half thickness at chord fraction u of a section whose greatest half thickness is h"""
    u = min(max(u, 0), 1); return max(h*_sec(u**.5)[0], min(TE/2, h) if u > .4 else 0)


def body():
    """closed body bmesh for the bury test: part_fuselage.skin(), else rings from layout. Caller frees it."""
    if os.path.exists(os.path.join(_H, 'part_fuselage.py')):
        try: return importlib.import_module('part_fuselage').skin(), 'part_fuselage.skin()'
        except Exception as e: print('TAIL: part_fuselage.skin() not usable:', repr(e))
    b = R.new(); xs = [36+15.6*i/40 for i in range(41)]+[51.75, 51.88, 51.95]
    R.loft(b, [R.xring(X(x), L.body_half_width(x), *L.body_z(x), L.body_z_wide(x)) for x in xs]); return b, 'layout stand-in'


# ------------------------------------------------------------------ slotted surfaces
def surface(rows, pos, hinge, spans):
    """rows = [(s, x_le, x_te, half)]; pos(s, x, u, t) -> Vector (t = offset to the + side); hinge(s) -> x of the control's front edge;
    spans = [(s0, s1), ...] of the controls. Returns (rings of the fixed part, [control bmesh], uncut skin bmesh)"""
    fx, sk = [], []

    def half(r, xs):
        s, a, c, h = r; return [((x-a)/(c-a), x, section((x-a)/(c-a), h)) for x in xs]
    ring = lambda s, pts: [pos(s, x, u, t) for u, x, t in pts]
    neg = lambda pts: [(u, x, -t) for u, x, t in reversed(pts)]

    def row(s):
        for p, q in zip(rows, rows[1:]):
            if p[0] <= s <= q[0]: k = (s-p[0])/(q[0]-p[0]); return (s,)+tuple(_lerp(p[i], q[i], k) for i in (1, 2, 3))
    for r in rows:
        s, a, c, h = r; H = hinge(s); f = half(r, [_lerp(a, H-GAP, u) for u in U_FIX]); t = f[-1][2]; us = lambda x: (x-a)/(c-a)
        arc = [(us(x), x, y) for x, y in ((H-GAP-NOSE*t*sin(pi*i/ARC), t*cos(pi*i/ARC)) for i in range(1, ARC))]
        fx.append(ring(s, f+arc+neg(f[1:]))); m = half(r, [_lerp(H, c, u) for u in U_MOV]); sk.append(ring(s, f+m+neg(m)+neg(f[1:])))
    out = []; k = len(U_MOV)
    for s0, s1 in spans:
        b = R.new(); rs = []
        for s in [s0]+[r[0] for r in rows if s0+.05 < r[0] < s1-.004]+[s1]:
            r = row(s); a, c = r[1:3]; H = hinge(s); m = half(r, [_lerp(H, c, u) for u in U_MOV]); t = m[0][2]
            rs.append(ring(s, m+neg(m)+[((x-a)/(c-a), x, y) for x, y in ((H-NOSE*t*sin(pi*i/ARC), -t*cos(pi*i/ARC)) for i in range(1, ARC))]))
        R.loft(b, rs, sharp=(0, k-1, k, 2*k-1), seam=(0, k-1, 2*k-1)); R.fix_outward(b); out.append(b)
    S = R.new(); n = len(U_FIX); R.loft(S, sk, sharp=(n+k-1, n+k)); R.fix_outward(S); return fx, out, S


# ------------------------------------------------------------------ fin
def fin_te(z): return L._ft(z)
def rudder_x(z):
    """front edge of the rudder, with the cut corner"""
    (xa, za), (xb, zb) = F['rudder_hinge']; x = _lerp(xa, xb, (z-za)/(zb-za)); c, z0, z1 = CHAMFER
    return x if z >= z1 else _lerp(c, _lerp(xa, xb, (z1-za)/(zb-za)), (z-z0)/(z1-z0))


shelf_top = lambda x: 6.64 if x < 49.9 else _tab([(49.9, 6.64)]+[p for p in E['shelf'] if p[1] > 6.3 and p[0] > 50], x)


def fin():
    """(fixed fin with the shelf, lower rudder, upper rudder, Hinge, uncut skin)"""
    rows = [(z, a, fin_te(z), h) for z, a, h in FIN_ROWS]; pos = lambda z, x, u, t: Vector((X(x), t, z)); split = F['rudder_split_z']; top = FIN_ROWS[-1][0]
    fx, mv, skin = surface(rows, pos, rudder_x, [(6.68, split-SIDE), (split+SIDE, top)]); n = len(U_FIX)
    b = R.new(); up = R.loft(b, fx, sharp=(n-1, n-1+ARC), seam=(0, n-1, n-1+ARC), cap0='open'); lo = []; H = CHAMFER[0]-GAP; hw = E['shelf_half_width']
    za, zb = FIN_FOOT[0][0], 6.64                   # below z 6.64: full chord, out over the core cowl; front points end on the slot corner
    for z, a in FIN_FOOT:
        t = (z-za)/(zb-za); h = _lerp(FOOT_HALF, FIN_ROWS[0][2], t); P = []
        for u in U_FIX: x = _lerp(a, H, u); q = z if u == 0 else _lerp(_tab(SHELF_LOW, x), 6.64, t); P.append((x, section((x-a)/(fin_te(6.64)-a), h), q))
        c = P[-1][1]; P += [(x, _tab([(H, c)]+[tuple(q) for q in hw], x), _lerp(_tab(SHELF_LOW, x), shelf_top(x), t)) for x in SHELF_X]
        lo.append([Vector((X(x), y, q)) for x, y, q in P]+[Vector((X(x), -y, q)) for x, y, q in reversed(P[1:])])
    m = len(U_FIX)+len(SHELF_X); dn = R.loft(b, lo, sharp=(m-1, m), seam=(0, m-1), cap0='open', cap1='open'); D = dn.end0
    for i in range(m-1): b.faces.new([D[0], D[1], D[-1]] if i == 0 else (D[i], D[i+1], D[-i-1], D[-i]))      # underside in flat strips left to right: as one bent polygon it folded over (back faces in the fan duct)
    A, B = dn.end1, up.end0; k = len(A)             # A: the shelf's top edge; B: the foot of the slotted fin. Same points up to the slot corner
    for i in range(n-1, m-1): b.faces.new((A[i], A[i+1], A[k-i-1], A[k-i]))
    b.faces.new(B[n-1:n+ARC])
    R.bmesh.ops.remove_doubles(b, verts=list(A)+list(B), dist=2e-4); R.fix_outward(b); b.normal_update()
    for e in b.edges:
        if len(e.link_faces) == 2 and all(abs(v.co.z-shelf_top(L.NOSE_X-v.co.x)) < .002 for v in e.verts) and e.calc_face_angle(0) > .6: e.smooth = False; e.seam = True
    for z0, z1 in LE_NOSES:                         # flat top, upright front edge that meets the leading edge at its foot
        x0 = _tab([(q, x) for q, x, _ in FIN_ROWS], z0); x1 = _tab([(q, x) for q, x, _ in FIN_ROWS], z1)+.30; w = .05
        o = [(x0+.03, z0-.06), (x0, z0+.04), (x0, z1-.03), (x0+.03, z1), (x1, z1), (x1, z0-.06)]
        R.loft(b, [[Vector((X(x+(.05 if s and x < x0+.1 else 0)), y, z)) for x, z in o] for y, s in ((-w, 1), (-w*.4, 0), (w*.4, 0), (w, 1))], seam=(0, 3))
    p = lambda z: Vector((X(rudder_x(z)), 0, z)); return b, mv, (R.Hinge(p(6.86), p(split)), R.Hinge(p(split), p(top))), skin


# ------------------------------------------------------------------ tailplane
def stab_edges(y):
    """(leading, trailing edge) x aft of the nose"""
    r = L.TAILPLANE_PLANFORM; f = lambda k: _lerp(r[0][k], r[2][k], (y-r[0]['y'])/(r[2]['y']-r[0]['y'])); return f('x_le'), _lerp(50.98, 54.13, (y-1.36)/(10.85-1.36))


def elevator_x(y): (ya, xa), (yb, xb) = T['elevator_hinge']; return _lerp(xa, xb, (y-ya)/(yb-ya))


def stab_point(y, x, u, t):
    """point of the left tailplane: chord fraction u, t above the chord plane, with the trim"""
    e = lambda r: r[0]+(y-r[1])*r[2]; z = _lerp(e(STAB_LE_Z), e(STAB_TE_Z), u)+t; a = radians(STAB_TRIM[0]); x0 = STAB_TRIM[1]
    dx, dz = x-x0, z-.924                           # turned about one axis across the aircraft at z .924
    return Vector((X(x0+dx*cos(a)+dz*sin(a)), y, .924+dz*cos(a)-dx*sin(a)))


def stab():
    """left half: (tailplane, [inner, outer elevator], [Hinges], uncut skin)"""
    rows = [(y, stab_edges(y)[0] if a is None else a, stab_edges(y)[1], h) for y, a, h in STAB_ROWS]; tip = STAB_ROWS[-1][0]
    fx, mv, skin = surface(rows, stab_point, elevator_x, [(ELEV_IN, ELEV_SPLIT-SIDE), (ELEV_SPLIT+SIDE, tip)]); n = len(U_FIX)
    b = R.new(); R.loft(b, fx, sharp=(n-1, n-1+ARC), seam=(0, n-1, n-1+ARC)); R.fix_outward(b)
    p = lambda y: stab_point(y, elevator_x(y), (elevator_x(y)-stab_edges(y)[0])/(stab_edges(y)[1]-stab_edges(y)[0]), 0)
    return b, mv, [R.Hinge(p(ELEV_IN), p(ELEV_SPLIT)), R.Hinge(p(ELEV_SPLIT), p(tip))], skin


# ------------------------------------------------------------------ engine 2
_c, _w, _m = R.table(COWL, 'pchip'), R.table(COWL_WIDE, 'pchip'), R.table(COWL_M, 'pchip')
ZI = E['axis_z']                                                # intake axis
core_z = lambda x: 4.43+(x-52.0)*(4.31-4.43)/2.88               # exhaust axis, 2.4 deg down


def oval(x, top, bot, w, zc, mt=2.0, mb=2.0, n=SEG):
    """ring, index 0 = bottom, n/4 = left"""
    out = []
    for i in range(n):
        s, c = sin(tau*i/n), -cos(tau*i/n); m = mt if c > 0 else mb; f = lambda q: abs(q)**(2/m)*(1 if q > 0 else -1)
        out.append(Vector((X(x), w*f(s), zc+(top-zc if c > 0 else zc-bot)*f(c))))
    return out


def cowl_ring(x, d=0.0): t, b, w = _c(x); mt, mb = _m(x); return oval(x, t-d, b+d, w-d, _w(x)[0], mt, mb)


def torus(b, rings, sharp=()):
    """closed ring solid from a closed list of rings; sharp = indices of crisp rings"""
    V = [[b.verts.new(p) for p in r] for r in rings]; n = len(rings[0]); m = len(V)
    for k in range(m):
        A, B = V[k], V[(k+1) % m]
        for i in range(n): b.faces.new((A[i], A[(i+1) % n], B[(i+1) % n], B[i]))
        b.edges.get((A[0], B[0])).seam = True
    for k in sharp:
        for i in range(n): e = b.edges.get((V[k][i], V[k][(i+1) % n])); e.smooth = False; e.seam = True


def cowl(b):
    out = [oval(x, ZI+t, ZI+d, w, ZI) for x, t, d, w in LIP]+[cowl_ring(x) for x in COWL_XS]; n = len(out)
    rear = [cowl_ring(52.25, EXIT_IN), cowl_ring(51.6, .060), cowl_ring(50.6, .13)]
    duct = [oval(x, ZI+r, ZI-r, r, ZI) for x, r in INTAKE[::-1]]; torus(b, out+rear+duct, (n-1, n, n+2, n+3))
    pts = [(51.15, .09), (51.80, .09), (51.92, .05)]; pts += [(x, -w) for x, w in pts[::-1]]             # lower splitter in the fan annulus
    R.loft(b, [[Vector((X(x), y, z(x))) for x, y in pts] for z in (lambda x: core_z(x)-.90, lambda x: _c(x)[1]+.035)], sharp=(0, 2, 3, 5)); R.fix_outward(b)


def blade(b, tree):
    """the thin pylon between crown and cowl; its foot follows the real skin (tree) with a small fillet. Returns the points of one ring"""
    w = E['pylon']['half_width']; x0 = E['pylon']['x'][0]; rings = []; r = PYL_FILLET; US = [u for u, _ in PYL_HALF[1:]]; top = lambda x: _c(x)[1]+.13

    def skin(x, y):
        h = tree.ray_cast(Vector((X(x), y, 3.0)), Vector((0, 0, -1)))[0]; return h.z if h else L.body_z_top(x)
    rows = [(-.12, 1.2, 0), (-.022, 1.12, 0)]+[(r*(1-cos(a)), 1-sin(a), 0) for a in (pi/6, pi/3)]+[(r, 0, f) for f in (0, .07, .16, .30, .55, 1)]     # height over the skin, share of the fillet, way up to the cowl
    for h, o, f in rows:
        z = lambda x, y: _lerp(skin(x, y)+h, top(min(x, 50.6)), f); lo, hi = 50.2, 51.1
        for _ in range(30):                         # where this height meets the rear edge
            m = (lo+hi)/2; lo, hi = (m, hi) if _tab(PYL_REAR, z(m, 0)) > m else (lo, m)
        P = [(x0+PYL_NOSE*(1-cos(a))-r*o*cos(a), (w+r*o)*sin(a)) for a in [pi/2*k/4 for k in range(5)]]
        P += [(_lerp(x0+PYL_NOSE, lo, u), w*_tab(PYL_HALF, u)+r*o*(1-.5*u*u)) for u in US]
        rings.append([Vector((X(x), y, z(x, y))) for x, y in P]+[Vector((X(x), -y, z(x, y))) for x, y in P[:0:-1]])
    m = len(P); R.loft(b, rings, sharp=(m-1, m), seam=(0, m-1)); R.fix_outward(b); return 2*m-1


def core(b):
    ax = Vector((-1, 0, (4.31-4.43)/2.88)).normalized(); o = Vector((X(52), 0, 4.43)); s = lambda rows: [(x-52, r) for x, r in rows]
    R.revolve(b, s(CORE+NOZZLE_IN+[(51.10, .60)]), CSEG, o, ax, closed=True, sharp_deg=40)
    e, r = PLUG[-1]; R.revolve(b, s([(53.70, 0), (53.70, .40)]+PLUG+[(e, r-.02), (e-.14, r-.025), (e-.14, 0)]), 24, o, ax, sharp_deg=40)


def dark(b):
    """everything black: intake liner, disc with spinner and blades; walls and vanes of the fan annulus; inside of the nozzle"""
    a = Vector((-1, 0, 0)); o = Vector((X(0), 0, ZI)); f, r = FACE_X, LINER_R; h = E['inlet_d']*.17
    R.revolve(b, [(f-.42, 0), (f-.38, h*.35), (f-.22, h*.75), (f, h), (f, r+.004), (f-.8, r+.002), (LINER_X, r), (LINER_X+.015, r+.045), (f+.10, r+.045), (f+.10, 0)], 40, o, a, sharp_deg=40)
    for j in range(28):
        g = tau*j/28; e = Vector((0, sin(g), cos(g))); t = Vector((0, cos(g), -sin(g)))
        R.loft(b, [[o+a*(f+p)+e*q+t*(c+k) for p, k in ((-.16, 0), (-.02, .11*s), (.02, .085*s))] for q, c, s in ((h*.9, -.02, .7), (r+.02, -.10, 1.9))], sharp=(0, 1), seam=())
    wall = lambda x, d: cowl_ring(x, d); cz = lambda x, r: oval(x, core_z(x)+r, core_z(x)-r, r, core_z(x))
    torus(b, [wall(52.19, .025), wall(51.6, .070), wall(51.12, .115), cz(51.12, .993), cz(52.26, .967), cz(CORE_BLACK, .9575), cz(CORE_BLACK, .930), cz(51.04, .93), wall(51.04, .080), wall(51.6, .045), wall(52.17, .010)], (0, 2, 3, 5, 6, 7, 8, 10))
    ax = Vector((-1, 0, (4.31-4.43)/2.88)).normalized(); oc = Vector((X(52), 0, 4.43))
    R.revolve(b, [(x-52, r) for x, r in ((54.47, .519), (54.20, .527), (53.78, .537), (53.78, .20), (53.72, .20), (53.72, .560), (54.20, .542), (54.46, .532))], CSEG, oc, ax, closed=True, sharp_deg=40)
    R.fix_outward(b)


# ------------------------------------------------------------------ assembly
def build(mat, ctx=None):
    obs = []; tb = []; bod, src = body(); tree = R.bvh(bod); print('TAIL body:', src)

    def add(name, b, skin=None, hinge=None, deg=40):
        o = R.make_object('kc10_tail_'+name, b, mat, pivot=hinge.matrix() if hinge else None, sharp_deg=deg); obs.append(o)
        if skin: R.normals_from(o, skin)
    b = R.new(); cowl(b); add('cowl', b); b = R.new(); n = blade(b, tree); z = [v.co.copy() for v in b.verts]; tb.append(('blade foot', z[:n]))
    add('pylon', b); b = R.new(); core(b); add('core', b, deg=35); b = R.new(); dark(b); add('engine_dark', b, deg=35)
    f, (lo, up), (h0, h1), skin = fin(); add('fin', f, skin); add('rudderlower', lo, skin, h0); add('rudderupper', up, skin, h1); skin.free()
    w, (e0, e1), (h0, h1), skin = stab(); tb.append(('tailplane root ring', [v.co.copy() for v in w.verts if v.co.y < STAB_ROWS[0][0]+.01])); m = [R.mirrored(q) for q in (w, e0, e1, skin)]
    fl = lambda h: R.Hinge(*[Vector((p.x, -p.y, p.z)) for p in (h.p1, h.p0)])
    for s, (a, i, o, k), H, J in (('L', (w, e0, e1, skin), h0, h1), ('R', m, fl(h0), fl(h1))):
        add('stab'+s, a, k); add('elevatorinner'+s, i, k, H); add('elevatorouter'+s, o, k, J); k.free()
    for n, p in tb: print(f'TAIL bury {n:22} min {min(R.depth_inside(p, tree)):+.3f} m')
    bod.free(); return obs


def main():
    A = sys.argv[sys.argv.index('--')+1:]; out = os.path.abspath(A[A.index('--out')+1]); os.makedirs(out, exist_ok=True); R.clear_scene(); G = R.material(L.MATERIAL)
    for f in (A[A.index('--with')+1].split(',') if '--with' in A else []):
        if os.path.exists(os.path.join(_H, f'part_{f}.py')): importlib.import_module('part_'+f).build(G, {})
        else: print('no module part_'+f)
    if '--stand-in' in A: R.make_object('kc10_test_body', body()[0], G, sharp_deg=60)         # plain body from layout.py, for pictures only
    if '--trim' in A: STAB_TRIM[0] = float(A[A.index('--trim')+1])         # 0 = as drawn, for ortho_check
    build(G); R.check_scene(prefix='kc10_tail_', budget=L.BUDGET['tail'])
    if '--dark' in A:                               # pictures only: black where the paint will be black
        D = R.material('test_dark', (.03, .03, .03))
        for o in bpy.data.objects:
            if '_dark' in o.name: o.data.materials.clear(); o.data.materials.append(D)
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(out, 'tail.blend'))


if __name__ == '__main__': main()
