# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""KC-10A, family `wing`: both wings in the FLIGHT shape, flaps and ailerons as closed solids in real slots, three flap hinge fairings a side.
blender -b -P parts/part_wing.py -- --out DIR [--with fuselage,engines]   -> DIR/wing.blend + check_scene

Other families: `import part_wing as W; W.wing_surface_z(X, y, upper=False)`, `W.chord_at(y)` (model frame, flight shape, either side; plain Python, no Blender needed)."""
import os
import sys
_H = os.path.dirname(os.path.abspath(__file__))
for _p in (_H, os.path.dirname(_H), os.path.join(os.path.dirname(_H), 'tools')):
    if _p not in sys.path: sys.path.insert(0, _p)
from math import sin, cos, pi, sqrt, degrees, atan2
import layout as L
try:                                         # the numbers work in plain Python too
    import bmesh
    from mathutils import Vector
    import rlib as R
except ImportError: bmesh = Vector = R = None
X = L.X

# ---------------------------------------------------------------- numbers not in layout.py (x = meters aft of the nose, z as DRAWN by Boeing)
# SECTIONS: solved at each rib so that the section touches the upper and lower edge of the CAD FRONT view and ends on the trailing edge of the CAD SIDE view.
# (y, z of the leading edge, z of the trailing edge, thickness / chord). Root and tip checked against the root and tip outlines in the side view.
SECTION = [(3.01, -1.118, -2.342, .1390), (4.0, -1.036, -2.090, .1267), (4.75, -.996, -1.898, .1198), (6.0, -.940, -1.579, .1084), (7.34, -.872, -1.277, .0945), (8.0, -.848, -1.138, .0898), (8.5, -.826, -1.058, .0880),
           (9.48, -.790, -.990, .0890), (12.0, -.728, -.844, .0950), (15.0, -.619, -.652, .0937), (18.0, -.506, -.461, .0917), (20.0, -.432, -.337, .0912), (22.74, -.340, -.174, .0895), (24.0, -.303, -.100, .0880), (25.21, -.275, -.033, .0860)]
CAMBER = [(3.01, 0.), (9.48, .6), (25.21, 1.)]       # share of the camber measured on the drawn tip section; the drawn root section is symmetric
TE_T = .014                                  # blunt trailing edge


def _table(rows):
    f = [L._pchip([r[0] for r in rows], [r[k] for r in rows]) for k in range(1, len(rows[0]))]
    return lambda y: [g(y) for g in f]


def _solve4(A, b):
    A = [r[:]+[v] for r, v in zip(A, b)]
    for i in range(4):
        p = max(range(i, 4), key=lambda r: abs(A[r][i])); A[i], A[p] = A[p], A[i]
        for r in range(4):
            if r != i: f = A[r][i]/A[i][i]; A[r] = [u-f*v for u, v in zip(A[r], A[i])]
    return [A[i][4]/A[i][i] for i in range(4)]


def _half(t, te):
    """half thickness, in chords, of rlib's section (thickest at 40 %) as f(s)"""
    c = .40; a0 = 1.55*t
    a = _solve4([[c, c**2, c**3, c**4], [1, 2*c, 3*c**2, 4*c**3], [1, 1, 1, 1], [1, 2, 3, 4]], [t/2-a0*sqrt(c), -a0/(2*sqrt(c)), te/2-a0, -t*.62-a0/2])
    return lambda s: a0*sqrt(s)+a[0]*s+a[1]*s*s+a[2]*s**3+a[3]*s**4


_mean = lambda s, k: k*s*(1-s)*(.0304+.0872*(1-s)**2+.0654*s*s)      # mean line of the drawn tip section, in chords
_sec, _cam = _table(SECTION), _table(CAMBER)
(_ay, _ax, _), (_by, _bx, _) = [(w['y'], w['x_le'], 0) for w in (L.WING_PLANFORM[1], L.WING_PLANFORM[-2])]
_TE = [(w['y'], w['x_te']) for w in L.WING_PLANFORM if w['y'] in (3.01, 9.48, L.HALF_SPAN)]


def edges(y):
    """(x_le, x_te) aft of the nose at span station y (either side); the straight edges run on past the tip"""
    y = abs(y); (a, u), (b, v), (c, w) = _TE
    return _ax+(_bx-_ax)*(y-_ay)/(_by-_ay), u+(v-u)*(y-a)/(b-a) if y < b else v+(w-v)*(y-b)/(c-b)


_cache = {}


def _at(y):
    k = round(y, 6)
    if k not in _cache:
        if len(_cache) > 20000: _cache.clear()
        a, b = edges(y); za, ze, t = _sec(y); _cache[k] = (a, b, za, ze, _half(t, TE_T/(b-a)), _cam(y)[0])
    return _cache[k]


def drawn_z(x, y, side):
    """z of the skin as DRAWN at x aft of the nose, y > 0; side +1 upper, -1 lower; held at the edges"""
    a, b, za, ze, h, k = _at(y); s = min(max((x-a)/(b-a), 0.), 1.); return za+(ze-za)*s+(b-a)*(_mean(s, k)+side*h(s))


def skin_z(x, y, side):
    """the same in the FLIGHT shape"""
    return drawn_z(x, y, side)+L.flex_z(min(y, L.HALF_SPAN))


def wing_surface_z(x, y, upper=False):
    """Height of the wing skin at model X = x (+ forward), span y (either side), flight shape, model frame. Lower skin by default.
    Held at the edges outside the chord, at the tip and, inside the body, at the section of y 3.01."""
    return skin_z(L.NOSE_X-x, min(abs(y), L.HALF_SPAN), 1 if upper else -1)


def chord_at(y):
    """(X of the leading edge, X of the trailing edge) in the model frame"""
    a, b = edges(y); return X(a), X(b)


# ---------------------------------------------------------------- movable surfaces: front lines and side cuts in plan
# front line (y0, x0, y1, x1) on the UPPER skin [drawing] and how much farther forward it runs on the LOWER skin [three fitted photos, +-.1]
FRONT = dict(flapIn=(3.094, 31.57, 7.343, 32.18, .20), aileronIn=(7.343, 32.33, 9.425, 32.63, 0.), flapOut=(10.087, 33.34, 17.665, 37.33, .47), aileronOut=(18.26, 37.35, 22.741, 39.79, 0.))
ROOT_Y = 2.40                                # flat root end, buried in body and fairing
# side cuts: (x, y) lines on the upper and on the lower skin; ends run on straight. The outer flap's inner end is cut square to the trailing edge and
# leaves a fixed triangle beside the inner aileron; its outer end has a clipped corner on the lower skin only [photo], the outer aileron's on both
_c = lambda y: [(30., y), (45., y)]
CUT = dict(root=(_c(ROOT_Y),)*2, j1=(_c(7.343),)*2, ail_in=(_c(9.425),)*2, flap_in=([(33.34, 10.087), (34.49, 9.483)],)*2, flap_out=(_c(17.665), [(30., 17.93), (37.0, 17.93), (37.6, 17.70), (38.3, 17.665), (45., 17.665)]),
           ailo_in=([(30., 18.26), (37.35, 18.26), (37.65, 18.095), (45., 18.095)],)*2, ailo_out=(_c(22.741),)*2)
SURF = [('flapIn', 'root', 'j1', 7), ('aileronIn', 'j1', 'ail_in', 6), ('flapOut', 'flap_in', 'flap_out', 11), ('aileronOut', 'ailo_in', 'ailo_out', 7)]
GAP, SIDE = .020, .008                       # slot along the front line; joint at a side cut
G = (.13, .30, .50, .74, 1.)                 # points from the front line to the trailing edge
NW = 8                                       # steps of the nose curve
END_Y = 25.0                                 # start of the rounded tip
TIP_CORNER = [(38.925, 25.015), (38.94, 25.022), (39.0, 25.086), (39.08, 25.14), (39.16, 25.18), (39.25, 25.205), (39.34, 25.214), (42., 25.214)]      # plan outline [drawing]
# hinge fairings: thin upright plates [N110KC and 85-0027 fitted, +-.12]. Outline (x aft, depth under the skin): upper rear end, lower rear corner, keel, hollow front edge, nose. They END AHEAD of the trailing edge
FAIR = [dict(y=6.28, half=.13, line=[(33.15, 0), (32.43, 1.09), (31.95, 1.14), (31.50, 1.11), (31.08, .62), (30.72, .22), (30.45, 0)]),
        dict(y=12.12, half=.15, line=[(35.05, 0), (34.68, 1.10), (34.30, 1.15), (33.72, 1.06), (33.25, .62), (32.80, .30), (32.20, .12), (31.55, 0)]),
        dict(y=15.98, half=.14, line=[(36.95, 0), (36.72, .95), (36.42, .98), (35.85, .88), (35.45, .52), (35.05, .27), (34.60, .11), (34.05, 0)])]
STATIONS = [ROOT_Y, 3.01, 3.55, 4.1, 4.75, 5.4, 6.05, 6.7, (7.333, 'flapIn'), (7.353, 'aileronIn'), 7.7, 8.05, 8.35, 8.65, 9.0, 'ail_in', 'flap_in', 10.6, 11.2, 11.8, 12.6, 13.4, 14.2, 15.0, 15.8, 16.6, 17.2, 'flap_out',
            'ailo_in', 18.9, 19.6, 20.4, 21.2, 22.0, 'ailo_out', 23.3, 23.9, 24.5, END_Y]
_n = 24
FRAC = [0., .0007, .0028, .0066, .0125, .0210, .0330, .0500, .0740]+[(1-cos(pi*(.11+.89*i/_n)))/2 for i in range(4, _n)]+[1.]
FRAC = FRAC[:9]+[f for f in FRAC[9:] if f > .10]; N = len(FRAC)-1


def _line(pts, x):
    """y of a side cut at x (straight on past the ends)"""
    k = next((i for i in range(len(pts)-2) if x <= pts[i+1][0]), len(pts)-2); (a, u), (b, v) = pts[k], pts[k+1]; return u+(v-u)*(x-a)/(b-a)


def front_x(nm, y, low):
    y0, x0, y1, x1, d = FRONT[nm]; return x0+(x1-x0)*(y-y0)/(y1-y0)-(d if low else 0)


def _corner(nm, cut, low):
    """(x, y) where the front line meets a side cut"""
    y = CUT[cut][low][0][1]
    for _ in range(60): y = .5*y+.5*_line(CUT[cut][low], front_x(nm, y, low))
    return front_x(nm, y, low), y


def _rear(cut, low, x0):
    """plan points from the front corner to the trailing edge along a side cut, at the fractions G"""
    x1 = 34.
    for _ in range(60): x1 = .5*x1+.5*edges(_line(CUT[cut][low], x1))[1]
    return [(x0+(x1-x0)*g, _line(CUT[cut][low], x0+(x1-x0)*g)) for g in G]


P = lambda x, y, side: Vector((X(x), y, skin_z(x, y, side)))


def nose(U, D, d=0., k=0.):
    """curve from the upper to the lower front corner (plan points), bulging forward, NW steps; moved forward by d = the slot wall.
    k = dy/dx of the side cut there: the nose stays in the plane of the cut.
    A flap (lower line ahead of the upper one) gets a slanted nose under the spoilers, an aileron a round one."""
    u, l = P(U[0]-d, U[1]-k*d, 1), P(D[0]-d, D[1]-k*d, -1); h = u.z-l.z; w = U[0]-D[0]; f = lambda q, e, z: Vector((q.x+e, q.y-k*e, q.z+z)); a = w < .05
    B = (u, f(u, .60*h if a else .45*w+.25*h, -.03*h), f(l, .60*h if a else .42*h, .03*h if a else .20*h), l)
    return [B[0]*(1-t)**3+B[1]*(3*t*(1-t)**2)+B[2]*(3*t*t*(1-t))+B[3]*t**3 for t in (i/NW for i in range(NW+1))]


def _surf_at(y): return 'flapIn' if y < 7.343 else 'aileronIn' if y < 9.43 else 'flapOut' if y < 17.94 else 'aileronOut'


K_IN = (CUT['flap_in'][0][1][1]-CUT['flap_in'][0][0][1])/(CUT['flap_in'][0][1][0]-CUT['flap_in'][0][0][0])


def front_ring(nm, U, D, k=0.):
    """fixed wing ahead of the slot: points upper slot edge -> leading edge -> lower slot edge, then the slot wall back up"""
    W = nose(U, D, GAP, k); ym = (U[1]+D[1])/2; a, _ = edges(ym); r = []
    for (xe, ye), sd, fr in (((U[0], U[1]-k*GAP), 1, FRAC[::-1]), ((D[0], D[1]-k*GAP), -1, FRAC[1:])):
        for s in fr: y = ym+(ye-ym)*s; q = edges(y)[0]; r.append(P(q+(xe-GAP-q)*s, y, sd))
    return r, W[-2:0:-1]


def stations():
    """[(front points, wall points, kind, side cut)] from the root to END_Y"""
    out = []
    for s in STATIONS:
        if isinstance(s, str): nm = next(n for n, a, b, _ in SURF if s in (a, b)); U, D = _corner(nm, s, 0), _corner(nm, s, 1); cut = s
        else: y, nm = s if isinstance(s, tuple) else (s, _surf_at(s)); U, D = [(front_x(nm, y, k), y) for k in (0, 1)]; cut = None
        out.append((*front_ring(nm, U, D, K_IN if cut == 'flap_in' else 0.), U, D, cut))
    return out


FULL = [('ail_in', 'flap_in'), ('flap_out', 'ailo_in'), ('ailo_out', None)]      # here the fixed wing runs through to the trailing edge


class Mesh:
    """small grid builder: rows of vertices, quads between rows, seams on named columns"""
    def __init__(s): s.b = R.new()
    def row(s, pts): return [s.b.verts.new(p) for p in pts]

    def face(s, vs):
        q = [v for i, v in enumerate(vs) if v is not vs[i-1]]
        return s.b.faces.new(q) if len(q) > 2 else None

    def strip(s, a, b, closed=False):
        n = len(a)
        for i in range(n if closed else n-1): j = (i+1) % n; s.face([a[i], a[j], b[j], b[i]])

    def mark(s, vs, sharp=True):
        for p, q in zip(vs, vs[1:]):
            e = s.b.edges.get((p, q))
            if e: e.seam = True; e.smooth = not sharp

    def done(s): s.b.normal_update(); R.fix_outward(s.b); return s.b


def _tip(m, full):
    """rounded square tip on the last full ring (points upper TE .. LE .. lower TE)"""
    n = len(full); h = n//2; y0 = END_Y; a, b = edges(y0); prev = full; pts = [v.co.copy() for v in full]; yt = _table(TIP_CORNER)
    for ph in (25, 50, 72, 86):
        ph *= pi/180; row = []
        for i, p in enumerate(pts):
            q = pts[n-1-i]; x = L.NOSE_X-p.x; s = (x-a)/(b-a); y = y0+(yt(x)[0]-y0)*sin(ph); x2 = a+(edges(y)[1]-a)*s; mid = (p.z+q.z)/2; row.append(Vector((X(x2), y, mid+(p.z-mid)*cos(ph)+L.flex_z(y)-L.flex_z(y0))))
        r = m.row(row); m.strip(prev, r, True); prev = r
    for i in range(h): m.face([prev[i], prev[i+1], prev[n-2-i], prev[n-1-i]])      # thin end face; at the leading edge a triangle
    m.mark(full+full[:1], sharp=False)


def shell(cut=True):
    """fixed part of the left wing, one closed solid, slots open to the rear; cut=False: the whole skin without slots (shading source)"""
    m = Mesh(); S = stations(); rows = []; rear = []
    if not cut:
        fr = [f*.74 for f in FRAC]+[.81, .88, .94, 1.]
        ys = [ROOT_Y, 3.01, 3.55, 4.1, 4.75, 5.4, 6.05, 6.7, 7.343, 7.7, 8.05, 8.35, 8.65, 9., 9.425, 9.483, 9.8, 10.2, 10.6, 11.2, 11.8, 12.6, 13.4, 14.2, 15., 15.8, 16.6, 17.2, 17.8, 18.26, 18.9, 19.6, 20.4, 21.2, 22., 22.741, 23.3, 23.9, 24.5, END_Y]
        full = [m.row([P(edges(y)[0]+(edges(y)[1]-edges(y)[0])*s, y, 1) for s in fr[::-1]]+[P(edges(y)[0]+(edges(y)[1]-edges(y)[0])*s, y, -1) for s in fr[1:]]) for y in ys]
        for a, b in zip(full, full[1:]): m.strip(a, b, True)
        for k in (0, -1): m.mark([r[k] for r in full])
        m.face(full[0]); _tip(m, full[-1]); return m.done()
    for F, W, U, D, c in S:
        f = m.row(F); w = m.row(W); rows.append((f, w, c))
        # rear chains where the wing runs through to the trailing edge
        if c in ('ail_in', 'flap_in', 'flap_out', 'ailo_in', 'ailo_out'): u, l = _rear(c, 0, U[0]), _rear(c, 1, D[0])
        elif U[1] > 22.75: u = l = [(U[0]+(edges(U[1])[1]-U[0])*g, U[1]) for g in G]
        else: rear.append(None); continue
        rear.append((m.row([P(*p, 1) for p in u]), m.row([P(*p, -1) for p in l])))
    names = [c for _, _, c in rows]
    solid = []
    for i in range(len(rows)-1):
        a, b = names[i], names[i+1]; ff = (a, b) in FULL[:2] or i >= names.index('ailo_out'); solid.append(ff); (fa, wa, _), (fb, wb, _) = rows[i], rows[i+1]; m.strip(fa, fb)
        if ff:
            (ua, la), (ub, lb) = rear[i], rear[i+1]; m.strip([fa[0]]+ua+la[::-1]+[fa[-1]], [fb[0]]+ub+lb[::-1]+[fb[-1]])
        else: m.strip([fa[-1]]+wa+[fa[0]], [fb[-1]]+wb+[fb[0]])
    for i, (f, w, c) in enumerate(rows):                 # side walls where a slot ends
        if 0 < i < len(rows)-1 and solid[i-1] != solid[i]:
            u, l = rear[i]; cu, cl = [f[0]]+u, [f[-1]]+l
            for k in range(len(u)): m.face([cu[k], cu[k+1], cl[k+1], cl[k]])
            m.face([f[-1]]+w+[f[0]])
            m.mark(cu+cl[::-1]); m.mark([f[-1]]+w+[f[0]])
    m.face(rows[0][0]+rows[0][1]); m.mark(rows[0][0]+rows[0][1]+rows[0][0][:1])
    f = rows[-1][0]; u, l = rear[-1]
    dead = [v for i, (f_, w_, _) in enumerate(rows) if (i and solid[min(i, len(solid)-1)] and solid[i-1]) for v in w_]
    for k in (0, N, 2*N):
        for i in range(len(rows)-1): m.mark([rows[i][0][k], rows[i+1][0][k]], sharp=k != N and not solid[i])
    for i in range(len(rows)-1):
        if solid[i]: m.mark([rear[i][0][-1], rear[i+1][0][-1]]); m.mark([rear[i][1][-1], rear[i+1][1][-1]])
    _tip(m, u[::-1]+f+l); bmesh.ops.delete(m.b, geom=dead, context='VERTS'); return m.done()


def surface(i):
    """(name, bmesh, Hinge) of movable surface i of the left wing: a closed solid with a gap of GAP at the nose and SIDE at each end"""
    nm, c0, c1, k = SURF[i]; ends = []
    for c, sg in ((c0, 1), (c1, -1)):
        o = []
        for low in (0, 1):
            x, y = _corner(nm, c, low); (xa, ya), (xb, yb) = [(x, y)]+_rear(c, low, x)[-1:]; w = SIDE*sg*sqrt(1+((yb-ya)/(xb-xa))**2 if c == 'flap_in' else 1); w = 0 if c == 'root' else w
            o.append([(px, py+w) for px, py in [(x, y)]+_rear(c, low, x)])
        ends.append(o)
    m = Mesh(); rows = []
    for j in range(k+1):
        t = j/k; u, l = [[(p[0]+(q[0]-p[0])*t, p[1]+(q[1]-p[1])*t) for p, q in zip(ends[0][s], ends[1][s])] for s in (0, 1)]
        for c in (u, l): c[-1] = (edges(c[-1][1])[1], c[-1][1])
        rows.append(m.row([P(*p, 1) for p in u[:0:-1]]+nose(u[0], l[0], 0., K_IN*(1-t) if c0 == 'flap_in' else 0.)+[P(*p, -1) for p in l[1:]]))
    for a, b in zip(rows, rows[1:]): m.strip(a, b, True)
    n = len(G)
    for r in (rows[0], rows[-1]):
        for q in range(n): m.face([r[q], r[q+1], r[-2-q], r[-1-q]])
        m.face(r[n:n+NW+1]); m.mark(r+r[:1])
    for q in (0, -1): m.mark([r[q] for r in rows])
    m.mark([r[n+NW//2] for r in rows], sharp=False)
    c = [(r[n].co+r[n+NW].co)/2 for r in (rows[0], rows[-1])]; return nm, m.done(), R.Hinge(*c)


def web():
    """dark plate in the joint between inner flap and inner aileron (nothing fixed stands there), just under both skins"""
    b = R.new(); y = 7.343; x0 = front_x('aileronIn', y, 0)-.05; x1 = edges(y)[1]-.10; xs = [x0+(x1-x0)*k/4 for k in range(5)]; e = lambda x: min(.006, .3*(skin_z(x, y, 1)-skin_z(x, y, -1)))
    r = [Vector((X(x), y, skin_z(x, y, 1)-e(x))) for x in xs]+[Vector((X(x), y, skin_z(x, y, -1)+e(x))) for x in xs[::-1]]; d = Vector((0, SIDE+.004, 0)); R.loft(b, [[p-d for p in r], [p+d for p in r]], cap0='flat', cap1='flat'); return b


def fairing(b, F):
    """upright plate: rings lean with the rear edge; widest in the middle, sides converge to a rounded keel, thin front and rear edges"""
    y, T = F['y'], F['line']; xt, xn = T[0][0], T[-1][0]; rk = T[1:]; ln = [0.]
    for (a, u), (c, v) in zip(rk, rk[1:]): ln.append(ln[-1]+sqrt((a-c)**2+(u-v)**2))
    f = L._pchip([q/ln[-1] for q in ln], [p[0] for p in rk]); g = L._pchip([q/ln[-1] for q in ln], [p[1] for p in rk]); G_ = []; n = 18
    zs = lambda x, q=0.: skin_z(x, y+q, -1)
    for i in range(n+1):
        t = i/n; xk = f(t); dp = max(g(t), .012); xo = xt+(xn+.02-xt)*t; w = max(F['half']*(sin(pi*min(max(t*.93+.05, 0), 1)))**.62, .012); w = .018 if i == 0 else w; w = .008 if i == n else w
        wk = max(w*(.42+.58*max(0, 1-dp/.6)), .008); r = min(wk, .45*dp); bury = min(.05, .4*(skin_z(xo, y, 1)-zs(xo))); ring = []
        for s in (1, -1):
            half = [(s*w, -bury), (s*w, 0.), (s*(w+(wk-w)*.45), .45*(dp-r)), (s*wk, dp-r), (s*wk*.75, dp-.35*r), (s*wk*.38, dp-.07*r)]
            ring.append(half)
        pts = ring[0]+[(0., dp)]+ring[1][::-1]; G_.append([Vector((X(xo+(xk-xo)*min(max(d/dp, 0), 1)), y+a, zs(xo+(xk-xo)*min(max(d/dp, 0), 1), a)-d)) for a, d in pts])
    R.loft(b, G_, cap0='flat', cap1='flat', seam=(6,), sharp=(0, 12))


def fairings():
    b = R.new()
    for F in FAIR: fairing(b, F)
    return b


def build(mat, ctx=None):
    """ctx['wing_cutters'] = [f(bmesh of the LEFT fixed wing)]: wells another family wants in the underside (mirrored to the right)"""
    w = shell(); skin = shell(False); out = []
    for f in (ctx or {}).get('wing_cutters', ()): f(w)
    parts = [('panel', w, None)]+[surface(i) for i in range(4)]+[('fairings', fairings(), None), ('web', web(), None)]; flip = lambda v: Vector((v.x, -v.y, v.z))
    for side in 'LR':
        sk = skin if side == 'L' else R.mirrored(skin)
        for nm, b, h in parts:
            q = R.mirrored(b) if side == 'R' else None; m = None if h is None else h.matrix() if side == 'L' else R.Hinge(flip(h.p0), flip(h.p1)).matrix()
            o = R.make_object(f'kc10_wing_{nm}{side}'+('_dark' if nm == 'web' else ''), q or b, mat, pivot=m, sharp_deg=40, free=side == 'R')
            if q and b.is_valid: b.free()
            if nm not in ('fairings', 'web'): R.normals_from(o, sk)
            out.append(o)
    skin.free(); sk.free(); return out


def main():
    import bpy
    A = sys.argv[sys.argv.index('--')+1:]; out = A[A.index('--out')+1]; os.makedirs(out, exist_ok=True)
    R.clear_scene(); mat = R.material(L.MATERIAL); obs = build(mat); n = 0
    for o in obs: t = sum(len(p.vertices)-2 for p in o.data.polygons); n += t; print(f'{o.name:28s} {t:6d}')
    print('WING TRIANGLES', n, 'budget', L.BUDGET['wing'])
    for f in (A[A.index('--with')+1].split(',') if '--with' in A else ()):
        try: __import__('part_'+f).build(mat, {})
        except Exception as e: print('CONTEXT', f, 'not built:', repr(e)[:200])
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(out, 'wing.blend')); R.check_scene(prefix='kc10_wing', budget=L.BUDGET['wing'])


if __name__ == '__main__': main()
