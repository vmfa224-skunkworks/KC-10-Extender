# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""rlib: script-only modeling helpers for the KC-10A Extender (Blender 4.5 and 5.x; bpy, bmesh, mathutils, math only).

Axes: +X forward, +Y left, +Z up, meters. Every builder adds one CLOSED shell with outward normals to a bmesh you own
(`bm = rlib.new()`), several shells may share a bmesh. No modifiers, no booleans, no unwrap. See RLIB.md.
"""
import bpy, bmesh, math, re
from math import sin, cos, tan, pi, tau, hypot, atan2, radians, degrees, sqrt
from mathutils import Vector, Matrix
from mathutils.bvhtree import BVHTree
from mathutils.geometry import normal as _poly_normal, tessellate_polygon

# Tolerances for an airliner-sized aircraft (40-60 m): a float32 coordinate at 30 m is only good to 2e-6 m, and a few operations add up.
EPS = 3e-5          # "on the plane" tolerance for cuts, m (cut results are recognized within 20 EPS = 0.6 mm)
SNAP = 1e-3         # verts this close to a cut plane move onto it; must stay > 20 EPS
RAY = 1e-4          # step off a surface before the next ray, m
FAMILIES = ('fuselage', 'wing', 'tail', 'engines', 'gear', 'hose')    # tail = fin, stabilizer, TAIL ENGINE with duct and banjo fairing; engines = the two wing nacelles + pylons; the stowed boom goes in fuselage
NAME_RE = re.compile(r'^kc10_(%s|test)(_[A-Za-z0-9]+)+$' % '|'.join(FAMILIES))     # test = throwaway objects of the self tests


class RlibError(Exception):
    pass


def new():
    return bmesh.new()


# ---------------------------------------------------------------- 1. interpolation
def _tangents(t, v, kind):
    n = len(t); d = [(v[i+1]-v[i])/(t[i+1]-t[i]) for i in range(n-1)]
    if n == 2 or kind == 'linear': return None if kind == 'linear' else [d[0], d[0]]
    h = [t[i+1]-t[i] for i in range(n-1)]
    if kind == 'cubic':                                     # C2 spline, not-a-knot-ish natural ends (Thomas algorithm)
        a, b, c, r = [0.0]*n, [0.0]*n, [0.0]*n, [0.0]*n
        b[0], c[0], r[0] = 2.0, 1.0, 3*d[0]; a[-1], b[-1], r[-1] = 1.0, 2.0, 3*d[-1]
        for i in range(1, n-1):
            a[i], b[i], c[i] = h[i], 2*(h[i-1]+h[i]), h[i-1]; r[i] = 3*(h[i]*d[i-1]+h[i-1]*d[i])
        for i in range(1, n):
            w = a[i]/b[i-1]; b[i] -= w*c[i-1]; r[i] -= w*r[i-1]
        m = [0.0]*n; m[-1] = r[-1]/b[-1]
        for i in range(n-2, -1, -1): m[i] = (r[i]-c[i]*m[i+1])/b[i]
        return m
    m = [0.0]*n
    for i in range(1, n-1):
        if kind == 'catmull': m[i] = (h[i]*d[i-1]+h[i-1]*d[i])/(h[i-1]+h[i])       # nonuniform Catmull-Rom
        elif kind == 'pchip':                                                    # monotone: never overshoots
            if d[i-1]*d[i] > 0:
                w1, w2 = 2*h[i]+h[i-1], h[i]+2*h[i-1]; m[i] = (w1+w2)/(w1/d[i-1]+w2/d[i])
        else: raise RlibError(f'unknown interpolation {kind!r}')
    m[0], m[-1] = (3*d[0]-m[1])/2, (3*d[-1]-m[-2])/2
    if kind == 'pchip':
        for e, k in ((0, 0), (-1, -1)):
            if m[e]*d[k] <= 0: m[e] = 0.0
            elif abs(m[e]) > 3*abs(d[k]): m[e] = 3*d[k]
    return m


def spline(ts, vs, kind='catmull', breaks=()):
    """Return f(t) through (ts, vs). kind: linear | catmull | pchip (no overshoot) | cubic (C2, best highlights, may
    overshoot). breaks = t values (must be in ts) where the slope may jump. Clamped outside the range."""
    ts, vs = list(ts), list(vs)
    if ts[0] > ts[-1]: ts.reverse(); vs.reverse()
    if any(b <= a for a, b in zip(ts, ts[1:])): raise RlibError(f'spline: stations not strictly monotonic: {ts}')
    cut = [0]+[i for i in range(1, len(ts)-1) if any(abs(ts[i]-b) < 1e-9 for b in breaks)]+[len(ts)-1]
    segs = [(a, b, _tangents(ts[a:b+1], vs[a:b+1], kind)) for a, b in zip(cut, cut[1:])]

    def f(t):
        t = min(max(t, ts[0]), ts[-1])
        for a, b, m in segs:
            if t <= ts[b]: break
        i = a
        while i < b-1 and t > ts[i+1]: i += 1
        h = ts[i+1]-ts[i]; u = (t-ts[i])/h
        if m is None: return vs[i]*(1-u)+vs[i+1]*u
        m0, m1 = m[i-a], m[i-a+1]
        return ((2*u**3-3*u*u+1)*vs[i]+(u**3-2*u*u+u)*h*m0+(3*u*u-2*u**3)*vs[i+1]+(u**3-u*u)*h*m1)
    return f


def table(rows, kind='catmull', breaks=(), nose=None):
    """rows = [(x, a, b, c...), ...] control stations -> f(x) = [a, b, c...] interpolated. Lofting PARAMETERS (width,
    height, exponents) this way is cleaner than interpolating rings: 8 rows give any number of exact sections.
    nose = x of a blunt end (nose tip, one end of the rows): interpolates over sqrt(|x - nose|), so widths and heights that
    start at 0 there come out ROUND like a radome; plain interpolation makes a cone. Rows may include x = nose itself."""
    if nose is not None:
        g = lambda x: sqrt(abs(x-nose)); f = table([(g(r[0]), *r[1:]) for r in rows], kind, [g(b) for b in breaks]); return lambda x: f(g(x))
    fs = [spline([r[0] for r in rows], [r[k] for r in rows], kind, breaks) for k in range(1, len(rows[0]))]
    return lambda x: [f(x) for f in fs]


def spread(a, b, n, ends='even', keep=()):
    """n+1 values from a to b. ends: even | both | start | end (cosine clustering toward that end). `keep` values are
    snapped in (the nearest sample moves there), so breaks, doors and hinge ribs land on a ring."""
    s = {'even': lambda u: u, 'both': lambda u: (1-cos(pi*u))/2, 'start': lambda u: 1-cos(pi*u/2),
         'end': lambda u: sin(pi*u/2)}[ends]
    out = [a+(b-a)*s(i/n) for i in range(n+1)]; used = {0, n}
    for k in keep:
        if any(abs(out[i]-k) < 1e-9 for i in used): continue
        i = min((i for i in range(n+1) if i not in used), key=lambda i: abs(out[i]-k)); out[i] = k; used.add(i)
    return sorted(out, reverse=a > b)


# ---------------------------------------------------------------- 2. sections (2D point lists, counterclockwise)
def resample(pts, n, closed=False, keep=(), curv=0.0):
    """Resample a 2D/3D polyline to n points by arc length. keep = indices of input points that must survive (corners);
    points are shared out between them by length. curv > 0 pulls points into bends (0.3 is good for flat-bottomed
    sections: weight = length + curv * turn angle * total length / 2pi). Open: ends always survive."""
    P = [Vector(p) for p in pts]; N = len(P)
    if closed:
        keep = sorted(set(keep) or {0}); P = P[keep[0]:]+P[:keep[0]]+[P[keep[0]]]
        ks = [k-keep[0] for k in keep]+[N]; total = n
    else: ks = sorted(set(keep) | {0, N-1}); total = n-1
    L = sum((b-a).length for a, b in zip(P, P[1:])); W = [0.0]
    for i in range(1, len(P)):
        e = P[i]-P[i-1]; w = e.length
        if curv:
            for j in (i-1, i):
                if 0 < j < len(P)-1 and j not in ks:
                    a, b = P[j]-P[j-1], P[j+1]-P[j]
                    if a.length > 1e-12 and b.length > 1e-12: w += .5*curv*a.angle(b)*L/tau
        W.append(W[-1]+w)
    spans = [W[b]-W[a] for a, b in zip(ks, ks[1:])]
    if total < len(spans): raise RlibError(f'resample: {n} points cannot keep {len(ks)} corners')
    cnt = [max(1, round(total*s/sum(spans))) for s in spans]
    while sum(cnt) != total:                                   # largest-error correction
        d = 1 if sum(cnt) < total else -1
        i = max((i for i in range(len(cnt)) if cnt[i]+d >= 1), key=lambda i: d*(total*spans[i]/sum(spans)-cnt[i]))
        cnt[i] += d
    out = []
    for (a, b), c in zip(zip(ks, ks[1:]), cnt):
        i = a
        for k in range(c):
            w = W[a]+(W[b]-W[a])*k/c
            while i < b-1 and W[i+1] < w: i += 1
            u = (w-W[i])/max(W[i+1]-W[i], 1e-15); out.append(P[i].lerp(P[i+1], u))
    return out if closed else out+[P[-1]]


def hull_section(w, top, bot, count=48, zc=0.0, curv=0.25):
    """Fuselage section, half width w, chine at height zc. top / bot = (h, m, n): |y/w|^m + |z/h|^n = 1 above / below the
    chine. n = 2 rounds the side into the chine (vertical there: no chine), n = 1 gives a CRISP chine with slope
    h*m/w, n between is softer; m = 2 round crown, m = 4..6 flat deck or flat belly.
    Point order (count divisible by 4): 0 belly center, count/4 LEFT chine (+Y), count/2 top center, 3*count/4 right chine.
    Same index = same feature at every station, so seam=[0], sharp=[count//4, 3*count//4]."""
    if count % 4: raise RlibError('hull_section: count must be divisible by 4')
    q = count//4

    def quarter(h, m, n):                                       # from chine (w, 0) to crown (0, h)
        raw = []
        for i in range(241):
            a = pi/2*i/240; raw.append((w*sin(pi/2-a)**(2/m), h*sin(a)**(2/n)))
        return [(p.x, p.y) for p in resample([(x, y) for x, y in raw], q+1, curv=curv)]
    T, B = quarter(*top), quarter(*bot)
    r = [(y, zc-z) for y, z in reversed(B)]+[(y, zc+z) for y, z in T[1:]]      # belly center -> left chine -> top
    return [Vector(p) for p in r+[(-y, z) for y, z in r[-2:0:-1]]]


def superellipse(ry, rz, n=2.5, count=32, n_bot=None, zc=0.0):
    """Rounded section (no chine). n = 2 ellipse, 4..8 rounded rectangle. Same point order as hull_section."""
    b = n_bot or n
    return hull_section(ry, (rz, n, n), (rz, b, b), count, zc)


def rounded_poly(pts, r, seg=4):
    """Polygon (counterclockwise) with filleted corners; r = one radius or one per corner (0 = keep sharp).
    Every corner with r > 0 gives seg+1 points, so equal inputs loft together."""
    P = [Vector(p) for p in pts]; n = len(P); rr = r if hasattr(r, '__len__') else [r]*n; out = []
    for i in range(n):
        a, b, c = P[i-1], P[i], P[(i+1) % n]
        if rr[i] <= 0: out.append(b); continue
        u, v = (a-b).normalized(), (c-b).normalized(); half = u.angle(v)/2
        d = min(rr[i]/tan(half), .499*(a-b).length, .499*(c-b).length); R = d*tan(half)
        o = b+(u+v).normalized()*(R/sin(half)); s, e = b+u*d-o, b+v*d-o; ang = s.angle(e)
        for k in range(seg+1):
            t = k/seg; out.append(o+(s*sin((1-t)*ang)+e*sin(t*ang))/sin(ang) if ang > 1e-6 else b)
    return out


def rect(w, h, r=0.0, seg=3, c=(0, 0)):
    x, y = c
    return rounded_poly([(x-w/2, y-h/2), (x+w/2, y-h/2), (x+w/2, y+h/2), (x-w/2, y+h/2)], r, seg)


def circle(r, n=16, ry=None):
    return [Vector((r*cos(tau*i/n), (ry or r)*sin(tau*i/n))) for i in range(n)]


# airfoils: list of (f, z): f = chord fraction 0 at LE, 1 at TE; z in chords. Order: upper TE -> LE -> lower TE.
def _fractions(n, brk):
    """n+1 chord fractions 0..1, cosine-spaced at the nose and tighter at the TE, with every value in brk exactly hit."""
    f = [.5*(1-cos(pi*(i/n)))*.55+.45*(i/n)**1.5 for i in range(n+1)]; used = {0, n}
    for b in brk:
        i = min((i for i in range(1, n) if i not in used), key=lambda i: abs(f[i]-b)); f[i] = b; used.add(i)
    return sorted(f)


def _airfoil(thick, camber, n, te, brk):
    f = _fractions(n, brk); up, lo = [], []
    for x in f:
        t = max(thick(x), te/2 if x == 1 else 0); c = camber(x); d = (camber(min(x+1e-4, 1))-camber(max(x-1e-4, 0)))/(
            min(x+1e-4, 1)-max(x-1e-4, 0)); a = 0 if x in brk or x == 1 else math.atan(d)   # breaks keep their exact fraction
        up.append((x-t*sin(a), c+t*cos(a))); lo.append((x+t*sin(a), c-t*cos(a)))
    return [Vector(p) for p in up[::-1]+lo[1:]]


def naca4(code='2412', n=20, te=0.003, brk=()):
    """NACA 4-digit, 2n+1 points, closed with a flat trailing edge of thickness te (chords; ~3-5 mm in real size)."""
    m, p, t = int(code[0])/100, int(code[1])/10, int(code[2:])/100

    def th(x):
        y = 5*t*(.2969*sqrt(x)-.1260*x-.3516*x*x+.2843*x**3-.1036*x**4); return y+x*te/2

    def cb(x):
        if m == 0: return 0.0
        return m/p**2*(2*p*x-x*x) if x < p else m/(1-p)**2*(1-2*p+2*p*x-x*x)
    return _airfoil(th, cb, n, te, brk)


def supercritical(t=0.13, camber=0.018, n=20, te=0.004, xt=0.40, le=1.0, brk=()):
    """Supercritical-looking section: blunt nose (le scales the radius), max thickness t at xt, flat top, aft-loaded
    camber (cusp under the trailing edge), closed flat trailing edge of thickness te."""
    a0 = 1.55*t*sqrt(le)                                       # half thickness = a0 sqrt x + a1 x + a2 x2 + a3 x3 + a4 x4
    M = Matrix([[xt, xt**2, xt**3, xt**4], [1, 2*xt, 3*xt**2, 4*xt**3], [1, 1, 1, 1], [1, 2, 3, 4]])
    a = M.inverted() @ Vector((t/2-a0*sqrt(xt), -a0/(2*sqrt(xt)), te/2-a0, -t*.62-a0/2))
    th = lambda x: a0*sqrt(x)+a[0]*x+a[1]*x*x+a[2]*x**3+a[3]*x**4
    cb = lambda x: camber*(x**3*(1-x)/.10547-.35*sin(pi*x)*(1-x))
    return _airfoil(th, cb, n, te, brk)


def place_airfoil(foil, le, chord, twist=0.0, tscale=1.0, up=(0, 0, 1)):
    """Airfoil -> 3D ring. le = leading-edge point, chord runs aft (-X), twist deg + = nose up about the leading edge.
    up = thickness direction: (0,0,1) wing; for a V-tail canted c deg on the left side use (0, -sin c, cos c)."""
    a = radians(twist); le, up = Vector(le), Vector(up).normalized(); aft = Vector((-1, 0, 0))
    d = aft*cos(a)-up*sin(a); u = up*cos(a)+aft*sin(a)
    return [le+d*(f*chord)+u*(z*chord*tscale) for f, z in foil]


def double_lobe(r_up, z_up, r_lo, z_lo, blend=0.25, count=64, curv=0.25):
    """Double-lobe fuselage section, [(y, z)] (a body higher than it is wide): the union of an upper circle (radius r_up, center height z_up) and a lower one
    (r_lo, z_lo), which meet in a CREASE at floor level. blend = half height (m) of the band about the crease that is faired
    into one smooth waist, tangent to both circles (the outside skin); 0 = the crisp crease. Where one circle swallows the
    other (nose, tail cone) there is no crease and the section is the plain union.
    Point order as hull_section (count divisible by 4): 0 belly center, count/4 LEFT crease, count/2 crown, 3*count/4 right
    crease. With blend=0 mark sharp=[count//4, 3*count//4]."""
    if count % 4: raise RlibError('double_lobe: count must be divisible by 4')
    if min(r_up, r_lo) <= 0 or z_up < z_lo: raise RlibError(f'double_lobe: need radii > 0 and z_up >= z_lo ({r_up}, {z_up}, {r_lo}, {z_lo})')
    lo, hi = min(z_up-r_up, z_lo-r_lo), max(z_up+r_up, z_lo+r_lo); H = hi-lo; d = z_up-z_lo
    half = lambda r, c, z: sqrt(max(r*r-(z-c)**2, 0.0))
    crease = abs(r_up-r_lo)+1e-9 < d < r_up+r_lo-1e-9
    if d > r_up+r_lo-1e-9: raise RlibError(f'double_lobe: the lobes do not meet (centers {d:.3f} m apart, radii {r_up}, {r_lo})')
    x = (z_up*z_up-z_lo*z_lo-r_up*r_up+r_lo*r_lo)/(2*d) if crease else (z_up+z_lo)/2       # height where the circles cross
    b = max(min(blend, .9*(x-(z_lo-r_lo)), .9*(z_up+r_up-x)), 0.0) if crease else 0.0
    if b > 1e-6:                                                # cubic over the band: value and slope of each circle at its end
        a, c = x-b, x+b; ya, yc = half(r_lo, z_lo, a), half(r_up, z_up, c); ma, mc = -(a-z_lo)/ya*2*b, -(c-z_up)/yc*2*b

    def width(z):
        if b > 1e-6 and a < z < c:
            u = (z-a)/(2*b)
            return (2*u**3-3*u*u+1)*ya+(u**3-2*u*u+u)*ma+(3*u*u-2*u**3)*yc+(u**3-u*u)*mc
        return max(half(r_up, z_up, z), half(r_lo, z_lo, z))
    split = min(max(x, lo+.15*H), hi-.15*H); q = count//4
    zs = sorted([lo+H*(1-cos(pi*i/720))/2 for i in range(721)])
    def side(part): return [Vector((0.0 if z in (lo, hi) else width(z), z)) for z in part]
    low = side([lo]+[z for z in zs[1:-1] if z < split-1e-7]+[split]); up = side([split]+[z for z in zs[1:-1] if z > split+1e-7]+[hi])
    r = resample(low, q+1, curv=curv)+resample(up, q+1, curv=curv)[1:]
    return r+[Vector((-p.x, p.y)) for p in r[-2:0:-1]]


# ---------------------------------------------------------------- 3. lofts
class Loft:
    """rings = list of BMVert rings, end0 / end1 = boundary vert loops of open ends (None when capped), faces = all faces."""
    def __init__(s): s.rings, s.faces, s.end0, s.end1 = [], [], None, None


def _face(bm, vs, out):
    u = []
    for v in vs:
        if v not in u: u.append(v)
    if len(u) >= 3:
        f = bm.faces.new(u); f.smooth = True; out.append(f)


def _flag(bm, a, b, sharp=False, seam=False):
    e = bm.edges.get((a, b)) if a is not b else None
    if e:
        if sharp: e.smooth = False
        if seam: e.seam = True


def _outward(bm, faces, closed):
    """Turn the whole shell outward: by signed volume when closed; open shells: away from the axis through ring centers."""
    if closed: v = _volume(faces)
    else:
        c = sum((f.calc_center_median() for f in faces), Vector())/len(faces)
        v = sum(f.normal.dot(f.calc_center_median()-c)*f.calc_area() for f in faces)
    if v < 0: bmesh.ops.reverse_faces(bm, faces=faces)


def _volume(faces):
    o = faces[0].verts[0].co; v = 0.0
    for f in faces:
        p = [x.co-o for x in f.verts]
        for i in range(1, len(p)-1): v += p[0].dot(p[i].cross(p[i+1]))
    return v/6


def rings_between(stations, n, kind='catmull', keep=(), breaks=(), ends='even', at=None):
    """stations = [(t, ring3d), ...] with equal point counts -> n+1 rings splined point by point (`at` = explicit t list).
    All control t values in `breaks` get a ring. t = any monotonic station value (usually x or y)."""
    ts = [t for t, _ in stations]; m = {len(r) for _, r in stations}
    if len(m) != 1: raise RlibError(f'rings_between: point counts differ {sorted(m)}')
    m = m.pop(); f = [[spline(ts, [r[i][k] for _, r in stations], kind, breaks) for k in range(3)] for i in range(m)]
    at = at or spread(ts[0], ts[-1], n, ends, tuple(keep)+tuple(breaks))
    return [[Vector((g[0](t), g[1](t), g[2](t))) for g in f] for t in at]


def loft(bm, rings, sharp=(), seam=(0,), sharp_rings=(), seam_rings=(), cap0='flat', cap1='flat', cap_depth=None,
         cap_seg=4, closed=True):
    """Quad skin through 3D rings (equal counts). sharp / seam = point indices whose lengthwise edges are marked;
    *_rings = ring indices whose crosswise edges are marked (-1 = last).
    caps: flat (n-gon, sharp rim) | round (elliptic dome, cap_depth m deep) | tip (wingtip: airfoil rolls over its own
    camber line; airfoil rings only) | point (fan to the center) | open (boundary loop returned in end0 / end1).
    closed=False: the section itself is an open strip (then the result is an open shell: flag it in check_object)."""
    L = Loft(); n = len(rings[0]); nr = len(rings)
    if any(len(r) != n for r in rings): raise RlibError(f'loft: ring sizes differ {[len(r) for r in rings]}')
    L.rings = [[bm.verts.new(p) for p in r] for r in rings]; F = L.faces
    for A, B in zip(L.rings, L.rings[1:]):
        for i in range(n if closed else n-1):
            j = (i+1) % n; _face(bm, (A[i], A[j], B[j], B[i]), F)
        for i in sharp: _flag(bm, A[i % n], B[i % n], sharp=True)
        for i in seam: _flag(bm, A[i % n], B[i % n], seam=True)
    for which, sh in ((sharp_rings, 1), (seam_rings, 0)):
        for k in which:
            R = L.rings[k]
            for i in range(n if closed else n-1): _flag(bm, R[i], R[(i+1) % n], bool(sh), not sh)
    is_closed = closed
    for end, kind in ((0, cap0), (1, cap1)):
        R = L.rings[-1 if end else 0]; Q = L.rings[-2 if end else 1]
        if kind == 'open' or not closed:
            is_closed = False
            if end: L.end1 = R
            else: L.end0 = R
            continue
        c = sum((v.co for v in R), Vector())/n; q = sum((v.co for v in Q), Vector())/n
        nrm = _poly_normal([v.co for v in R]); nrm = nrm if nrm.dot(c-q) > 0 else -nrm
        order = (lambda s: s) if end else (lambda s: s[::-1])
        if kind == 'flat': _face(bm, order(R), F)
        elif kind == 'point':
            p = bm.verts.new(c+nrm*(cap_depth or 0))
            for i in range(n): _face(bm, order((R[i], R[(i+1) % n], p)), F)
        elif kind in ('round', 'tip'):
            prev = R; ks = [k/cap_seg*pi/2 for k in range(1, cap_seg+1)]; ref = [v.co.copy() for v in R]
            if kind == 'tip' and n % 2 == 0: raise RlibError('tip cap needs an odd airfoil ring (LE = middle point)')
            for a in ks:
                last = a == ks[-1]
                if kind == 'round':
                    d = cap_depth if cap_depth is not None else max((p-c).length for p in ref)*.3
                    row = [bm.verts.new(c+nrm*d)]*n if last else [bm.verts.new(c+(p-c)*cos(a)+nrm*d*sin(a)) for p in ref]
                else:
                    row = []
                    for i, p in enumerate(ref):
                        o = ref[n-1-i]; mid = (p+o)/2; h = (p-o).length/2
                        if last and i > n//2: row.append(row[n-1-i]); continue
                        if i == n//2: row.append(R[i]); continue
                        d = h*(cap_depth or 1.0); row.append(bm.verts.new(mid+(p-mid)*cos(a)+nrm*d*sin(a)))
                for i in range(n):
                    j = (i+1) % n; _face(bm, order((prev[i], prev[j], row[j], row[i])), F)
                if kind == 'tip': _flag(bm, prev[0], row[0], sharp=True); _flag(bm, prev[-1], row[-1], sharp=True)
                prev = row
        else: raise RlibError(f'loft: unknown cap {kind!r}')
        for i in range(n): _flag(bm, R[i], R[(i+1) % n], sharp=kind in ('flat',), seam=True)
    bm.normal_update(); _outward(bm, F, is_closed); bm.normal_update()
    return L


def _frames(path, up):
    P = [Vector(p) for p in path]; T = []
    for i in range(len(P)):
        a = (P[i]-P[i-1]).normalized() if i else None; b = (P[i+1]-P[i]).normalized() if i < len(P)-1 else None
        T.append(((a or b)+(b or a)).normalized())
    u = Vector(up) if up else (Vector((0, 0, 1)) if abs(T[0].z) < .9 else Vector((1, 0, 0)))
    out = []; u = (u-T[0]*u.dot(T[0])).normalized()
    for i, t in enumerate(T):
        if i: u = T[i-1].rotation_difference(t) @ u; u = (u-t*u.dot(t)).normalized()
        out.append((P[i], u.cross(t), u, t))
    return out


def sweep(bm, path, section, up=None, scale=None, sharp=(), seam=(0,), **kw):
    """Sweep a 2D section (a, b) along a 3D path: b axis = `up` (parallel-transported), a axis = up x tangent.
    scale = one (sa, sb) or number per path point. For pylons, struts, hook, ducts. Other arguments as loft()."""
    fr = _frames(path, up); R = []; P = [f[0] for f in fr]
    for i, (p, s, u, t) in enumerate(fr):
        k = scale[i] if scale else 1.0; ka, kb = k if hasattr(k, '__len__') else (k, k)
        R.append([p+s*(a*ka)+u*(b*kb) for a, b in section])
    return loft(bm, R, sharp=sharp, seam=seam, **kw)


def fillet_path(pts, r, seg=5):
    """Round the inner corners of a 3D polyline with bend radius r (for brake lines, braces, cables)."""
    P = [Vector(p) for p in pts]; out = [P[0]]
    for a, b, c in zip(P, P[1:], P[2:]):
        u, v = (a-b).normalized(), (c-b).normalized(); half = u.angle(v)/2
        if r <= 0 or half > pi/2-.02: out.append(b); continue
        d = min(r/tan(half), .45*(a-b).length, .45*(c-b).length); R = d*tan(half)
        o = b+(u+v).normalized()*(R/sin(half)); s, e = b+u*d-o, b+v*d-o; g = s.angle(e)
        out += [o+(s*sin((1-k/seg)*g)+e*sin(k/seg*g))/sin(g) for k in range(seg+1)]
    return out+[P[-1]]


def tube(bm, pts, r, sides=10, bend=0.0, bend_seg=5, **kw):
    """Round tube along a polyline, r = radius or list per point (list only with bend=0)."""
    if hasattr(r, '__len__') and bend: raise RlibError('tube: radius list needs bend=0')
    path = fillet_path(pts, bend, bend_seg) if bend else pts
    return sweep(bm, path, circle(1.0, sides), scale=r if hasattr(r, '__len__') else [r]*len(path), **kw)


def revolve(bm, profile, seg=32, origin=(0, 0, 0), axis=(1, 0, 0), closed=False, sharp_deg=30.0, seam_deg=60.0, warp=None):
    """Body of revolution. profile = [(s, r), ...], s along axis from origin; r = 0 only at the ends (makes a pole); an open
    profile that ends at r > 0 is closed with a flat disc. closed=True: the profile is a loop (tire, ring, lip).
    Profile corners sharper than sharp_deg become sharp edges, sharper than seam_deg also seams, plus one meridian seam.
    warp = f(point, k) -> point for every vertex, k = its profile index: non-circular or scarfed bodies (poles stay closed)."""
    ax = Vector(axis).normalized(); o = Vector(origin); u = ax.orthogonal().normalized()
    if abs(ax.z) < .9: u = (Vector((0, 0, -1))+ax*ax.z).normalized()        # meridian seam at the bottom
    w = ax.cross(u); P = [Vector(p) for p in profile]; F = []; rows = []; m = len(P)
    for s, r in P:
        if r <= 1e-9: rows.append([bm.verts.new(o+ax*s)]*seg)
        else: rows.append([bm.verts.new(o+ax*s+(u*cos(tau*i/seg)+w*sin(tau*i/seg))*r) for i in range(seg)])
    for k in range(m if closed else m-1):
        A, B = rows[k], rows[(k+1) % m]
        for i in range(seg): _face(bm, (A[i], A[(i+1) % seg], B[(i+1) % seg], B[i]), F)
        _flag(bm, A[0], B[0], seam=True)
    for k in range(m):
        R = rows[k]
        if R[0] is R[1]: continue
        end = not closed and k in (0, m-1)
        if end: _face(bm, R[::-1] if k == 0 else R, F); ang = 180
        else:
            a, b = P[k]-P[k-1], P[(k+1) % m]-P[k]; ang = degrees(a.angle(b)) if a.length and b.length else 0
        for i in range(seg): _flag(bm, R[i], R[(i+1) % seg], ang > sharp_deg, ang > seam_deg)
    if warp:
        for i, R in enumerate(rows):
            for v in set(R): v.co = warp(v.co.copy(), i)
    bmesh.ops.recalc_face_normals(bm, faces=F); bm.normal_update(); _outward(bm, F, True); bm.normal_update()
    return F


def tire(bm, center, radius, width, rim, axis=(0, 1, 0), grooves=3, groove_w=0.012, groove_d=0.008, seg=40, shoulder=0.22):
    """Aircraft tire: round sidewalls, slightly crowned tread with circumferential grooves, open bore of radius `rim`."""
    h = width/2; H = radius-rim; sh = shoulder*H; tw = h*.74; P = []
    P += [(-h*.70, rim), (-h*.86, rim+.10*H), (-h*.98, rim+.32*H), (-h, rim+.50*H), (-h*.97, rim+.68*H), (-h*.88, rim+.86*H)]
    crown = lambda s: radius-sh*.25*(s/tw)**2
    P.append((-tw, crown(tw)))
    for g in range(grooves):
        c = tw*(2*(g+1)/(grooves+1)-1); e = groove_w/2
        P += [(c-e, crown(c)), (c-e*.6, crown(c)-groove_d), (c+e*.6, crown(c)-groove_d), (c+e, crown(c))]
    P.append((tw, crown(tw))); P += [(-s, r) for s, r in P[5::-1]]
    return revolve(bm, P, seg, center, axis, closed=True, sharp_deg=40, seam_deg=200)


def hub(bm, center, rim, width, axis=(0, 1, 0), dish=0.35, seg=32, bore=0.25):
    """Simple closed wheel: rim flange, dished web, raised axle boss, same on both sides. Slightly larger than the tire
    bore on purpose, so that the parts interpenetrate instead of touching."""
    h = width/2; r = rim*1.01; d = h*dish
    half = [(h*.55, 0), (h*.55, r*bore*.8), (h*.50, r*bore), (h-d-h*.25, r*bore*1.05), (h-d-h*.25, r*.62), (h*.66, r*.86),
            (h*.78, r*.90), (h*.78, r*1.06), (h*.70, r*1.08), (h*.64, r)]
    return revolve(bm, half+[(-s, q) for s, q in half[::-1]], seg, center, axis)


def box(bm, center, size, r=0.0, seg=2):
    """Box (x, y, z sizes); r rounds the four edges parallel to X."""
    c = Vector(center); x, y, z = size
    ring = lambda s: [c+Vector((s*x/2, a, b)) for a, b in rect(y, z, r, seg)]
    return loft(bm, [ring(-1), ring(1)], sharp=() if r else range(4))


def bridge(bm, A, B, sharp=False):
    """Quads between two open vert loops of equal count (nearest start, best direction): joins open lofts. Call
    fix_outward(bm) afterwards when everything is closed."""
    n = len(A)
    if n != len(B): raise RlibError(f'bridge: {n} != {len(B)}')
    best = min(((sum((A[i].co-B[(s+d*i) % n].co).length for i in range(n)), s, d) for s in range(n) for d in (1, -1)))
    _, s, d = best; F = []; C = [B[(s+d*i) % n] for i in range(n)]
    for i in range(n): _face(bm, (A[i], A[(i+1) % n], C[(i+1) % n], C[i]), F)
    if sharp:
        for R in (A, C):
            for i in range(n): _flag(bm, R[i], R[(i+1) % n], True, True)
    return F


def fix_outward(bm):
    """Make winding consistent and outward for every connected closed shell."""
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces)); bm.normal_update()
    for s in shells(bm):
        if all(e.is_manifold for f in s for e in f.edges) and _volume(s) < 0: bmesh.ops.reverse_faces(bm, faces=s)
    bm.normal_update()


def join(bm, other, free=True):
    """Append another bmesh as extra shells (parts may interpenetrate: that is fine and cheaper than a boolean)."""
    me = bpy.data.meshes.new('_join'); other.to_mesh(me); bm.from_mesh(me); bpy.data.meshes.remove(me)
    if free: other.free()
    bm.normal_update()
    return bm


def mirrored(bm):
    """New bmesh mirrored to the other side (y -> -y), normals still outward."""
    b = bm.copy(); bmesh.ops.scale(b, vec=(1, -1, 1), verts=list(b.verts)); bmesh.ops.reverse_faces(b, faces=list(b.faces))
    b.normal_update(); return b


def transform(bm, matrix):
    bmesh.ops.transform(bm, matrix=matrix, verts=list(bm.verts)); bm.normal_update(); return bm


def bvh(bm):
    bm.verts.ensure_lookup_table(); return BVHTree.FromBMesh(bm)


def project_ring(ring, tree, direction, offset=0.0):
    """Drop ring points along `direction` onto a surface (tree = bvh(body)); offset + = stop short, - = sink in. For root
    fairings and pylon feet: loft [wing ring, project_ring(scaled ring, tree, d, -0.02)] so the foot follows the body."""
    d = Vector(direction).normalized(); out = []
    for p in ring:
        p = Vector(p); h = tree.ray_cast(p-d*.001, d)[0]
        if h is None: raise RlibError(f'project_ring: no surface from {tuple(round(c, 3) for c in p)} along {tuple(d)}')
        out.append(h-d*offset)
    return out


def depth_inside(points, tree):
    """How deep each point lies inside a CLOSED surface (tree = bvh(body)), m; negative = outside. Bury test for wing
    roots, pylons and fairings: min(depth_inside([v.co for v in root_ring], tree)) should be >= 0.05."""
    out = []; d = Vector((.0131, .0237, 1)).normalized()
    for p in points:
        p = Vector(p); q = p.copy(); k = 0
        while k < 200:
            h = tree.ray_cast(q, d)[0]
            if h is None: break
            k += 1; q = h+d*RAY
        out.append(tree.find_nearest(p)[3]*(1 if k % 2 else -1))
    return out


# ---------------------------------------------------------------- 3b. airliner parts: wings, fairings, nacelles
_ease = lambda u: (lambda t: t*t*(3-2*t))(min(max(u, 0.0), 1.0))


def xring(x, half_w, z_top, z_bot, z_wide=None, count=64, m_top=2.0, m_bot=2.0, y=0.0):
    """Fuselage ring at station x: widest at z_wide (default mid height), m = 2 ellipse, 3..5 flatter crown / belly.
    Index 0 belly, count/4 LEFT side, count/2 crown."""
    zc = (z_top+z_bot)/2 if z_wide is None else z_wide
    return [Vector((x, y+a, b)) for a, b in hull_section(half_w, (z_top-zc, m_top, 2), (zc-z_bot, m_bot, 2), count, zc)]


def lobe_ring(x, r_up, z_up, r_lo, z_lo, blend=0.25, count=64, curv=0.25, y=0.0):
    """Double-lobe fuselage ring at station x (see double_lobe), used like xring: loft(bm, [lobe_ring(X(a), *T(a)) ...]) with
    T = table([(a, r_up, z_up, r_lo, z_lo[, blend]), ...], 'pchip'). Index 0 belly, count/4 LEFT crease, count/2 crown."""
    return [Vector((x, y+p.x, p.y)) for p in double_lobe(r_up, z_up, r_lo, z_lo, blend, count, curv)]


class Planform:
    """Wing, stabilizer, fin or pylon from a table, LEFT side, outboard rows last:
        rows = [(y, x_le, x_te, z, twist_deg, thickness_ratio), ...]     model axes: x_le > x_te
    Edges run straight between rows (a row = a possible kink), z / twist / thickness run smoothly. x_le and x_te are hit
    exactly, twist or not. z = height of the chord line at chord fraction z_at. twist + = nose up. te = trailing-edge
    thickness in METERS. camber = 0 for tails. brk = chord fractions that must have a point row (hinge lines).
    axis='z': vertical surface, rows = [(z, x_le, x_te, y, toe_deg, thickness_ratio)], + toe = leading edge toward +y.
    winglet = dict(tip=(x_le, y, z), chord=, tc=, blend=0.8): the last row is the CORNER where the wing line meets the
    winglet line; both edges are rounded over `blend` m on either side of it; tip = leading edge of the winglet tip.
    base=(x_le, chord) when the winglet is narrower than the wing tip at the corner (a narrower winglet than the tip rib).
    tip='round': the skin rolls over at the end (a half ellipse, TIP x half thickness deep) and its outermost point lies ON
    the last row (or the winglet tip), so spans are exact; the LE and TE corners end that much earlier; 'flat' = square end (buried ends, a pylon foot)."""
    TIP = 0.5

    def __init__(s, rows, te=0.010, camber=0.015, n=28, brk=(), winglet=None, axis='y', z_at=0.25, xt=0.40, nose=1.0, tip='round'):
        rows = sorted(tuple(map(float, r)) for r in rows)
        for r in rows:
            if len(r) != 6: raise RlibError('Planform: a row is (y, x_le, x_te, z, twist_deg, thickness_ratio)')
            if r[1] <= r[2]: raise RlibError(f'Planform: x_le {r[1]} is not ahead of x_te {r[2]} (+X is forward)')
            if not 0 < r[5] < .4: raise RlibError(f'Planform: thickness_ratio {r[5]} (a fraction of the chord)')
        if axis not in 'yz' or (winglet and axis != 'y'): raise RlibError("Planform: axis 'y' or 'z'; a winglet needs 'y'")
        s.rows, s.te, s.camber, s.n, s.brk, s.wl, s.axis, s.z_at, s.xt, s.nose = rows, te, camber, n, tuple(brk), winglet, axis, z_at, xt, nose
        s._x = table([r[:3] for r in rows], 'linear'); s._p = table([(r[0], *r[3:]) for r in rows], 'pchip')
        s.y0, s.y1 = rows[0][0], rows[-1][0]; s._foils = {}; s.tip = tip; e = rows[-1]
        if tip not in ('round', 'flat'): raise RlibError("Planform: tip 'round' or 'flat'")
        s.y_end = s.y1-(s.TIP*e[5]*(e[1]-e[2])/2 if tip == 'round' else 0)       # room for the rolled tip
        if winglet:
            s.y_end = s.y1-winglet.get('blend', .8)
            if s.y_end <= rows[-2][0]: raise RlibError('Planform: winglet blend is longer than the last wing panel')

    def at(s, y): """[x_le, x_te, z, twist, thickness_ratio] at span station y"""; return s._x(y)+s._p(y)

    def _pt(s, x, y, z): return Vector((x, y, z)) if s.axis == 'y' else Vector((x, z, y))

    def _edges(s, y):
        a, b, z, tw, tc = s.at(y); k = (a-b)*math.tan(radians(tw)); return s._pt(a, y, z+k*s.z_at), s._pt(b, y, z-k*(1-s.z_at)), tc

    def _ring(s, le, te, span, tc):
        d = te-le; c = d.length; d = d/c; u = Vector(span).cross(d).normalized(); key = (round(tc, 5), round(c, 4))
        if key not in s._foils: s._foils[key] = supercritical(tc, s.camber, s.n, s.te/c, s.xt, s.nose, s.brk)
        return [le+d*(f*c)+u*(z*c) for f, z in s._foils[key]]

    def ring(s, y):
        """Airfoil ring at station y: 2n+1 points, upper TE -> LE (index n) -> lower TE (axis 'z': -y side first)."""
        le, te, tc = s._edges(y); return s._ring(le, te, (0, 1, 0) if s.axis == 'y' else (0, 0, 1), tc)

    def chord(s, y, f): """Point on the chord line, f = 0 LE .. 1 TE (hinge points for cut_control)."""; a, b, _ = s._edges(y); return a.lerp(b, f)

    def skin(s, y, f):
        """(upper, lower) skin points at chord fraction f: where a pylon, fairing or pod meets the wing."""
        R = s.ring(y); a, b, _ = s._edges(y); d = (b-a)/(b-a).length_squared; n = s.n; out = []
        for ch in (R[:n+1][::-1], R[n:]):
            q = [(p-a).dot(d) for p in ch]; i = next((i for i in range(n) if q[i] <= f <= q[i+1] and q[i+1] > q[i]), n-1 if f > .5 else 0)
            out.append(ch[i].lerp(ch[i+1], min(max((f-q[i])/(q[i+1]-q[i]), 0), 1)))
        return tuple(out)

    def winglet_rings(s, n_blend=10, n_wing=6):
        w = s.wl; t = Vector(w['tip']); A = s._edges(s.y_end); C = s._edges(s.y1); k = w.get('tc', .08)
        L = hypot(t.y-C[0].y, t.z-C[0].z)
        if s.tip == 'round': t = t.lerp(C[0], s.TIP*k*w['chord']/2/L)                   # room for the rolled tip
        T = (t, t+Vector((-w['chord'], 0, 0)), k); L = hypot(t.y-C[0].y, t.z-C[0].z); q = w.get('blend', .8)/L
        if q >= .9: raise RlibError(f'Planform: winglet blend {q*L:.2f} m does not fit a {L:.2f} m winglet')
        mix = lambda P, Q, u: tuple(a.lerp(b, u) if hasattr(a, 'lerp') else a+(b-a)*u for a, b in zip(P, Q))
        D = C                                               # corner as the winglet sees it
        if 'base' in w: x, c = w['base']; D = (Vector((x, C[0].y, C[0].z)), Vector((x-c, C[1].y, C[1].z)), C[2])
        B = mix(D, T, q); C1, C2 = mix(A, C, 2/3), mix(B, D, 2/3); ang = lambda a, b: atan2(b.z-a.z, b.y-a.y); p0, p1 = ang(A[0], C[0]), ang(C[0], T[0]); out = []
        for i in range(1, n_blend+1):                       # cubic curve: tangent to the wing and to the winglet
            u = i/n_blend; M = mix(C1, C2, u); P, Q = mix(mix(A, C1, u), M, u), mix(M, mix(C2, B, u), u); a = (ang(P[0], Q[0])-p0)*p1/(p1-p0); E = mix(P, Q, u)
            out.append(s._ring(E[0], E[1], (0, cos(a), sin(a)), E[2]))
        for i in range(1, n_wing+1):
            E = mix(B, T, i/n_wing); out.append(s._ring(E[0], E[1], (0, cos(p1), sin(p1)), E[2]))
        return out

    def stations(s, n=40, keep=(), ends='even'):
        k = sorted({round(y, 6) for y in list(keep)+[r[0] for r in s.rows] if s.y0 < y < s.y_end})
        if len(k) > n-1: raise RlibError(f'Planform: {len(k)} kept stations need n > {len(k)+1}')
        return spread(s.y0, s.y_end, n, ends, k)

    def build(s, bm, n=40, keep=(), cap0='flat', ends='even', **kw):
        """Add the closed solid to bm. Every table row gets a ring; put the side cuts of flaps in `keep`."""
        R = [s.ring(y) for y in s.stations(n, keep, ends)]+(s.winglet_rings() if s.wl else [])
        return loft(bm, R, sharp=(0, -1), seam=(0, s.n), cap0=cap0, cap1='tip' if s.tip == 'round' else 'flat', **{'cap_seg': 5, **({'cap_depth': s.TIP} if s.tip == 'round' else {}), **kw})


def fairing(bm, p0, p1, rows, close=(0.0, 0.0), count=32, n=24, up=(0, 0, 1), kind='pchip', close_seg=7, **kw):
    """Long shallow body along the straight line p0 -> p1: flap track fairing, belly fairing, pylon, canoe, pod body.
    rows = [(s, half_width, above, below[, m_top, m_bot]), ...]: s = meters from p0, above / below = heights over / under
    the line along `up` (above may be negative: the body then hangs under the line). m = 2 ellipse, 4..6 flat.
    close = lengths over which each end is rounded to a point as an ellipse (0 = flat cap, for ends that are buried)."""
    p0, p1 = Vector(p0), Vector(p1); t = (p1-p0).normalized(); U = Vector(up); U = (U-t*U.dot(t)).normalized(); A = t.cross(U)
    rows = [tuple(r)+(2.0, 2.0)[len(r)-4:] for r in rows]; f = table(rows, kind); a, b = rows[0][0], rows[-1][0]; c0, c1 = close
    if c0+c1 > b-a+1e-9: raise RlibError('fairing: the rounded ends are longer than the body')
    ang = [pi/2*k/close_seg for k in range(1, close_seg)]
    st = [(a+c0*(1-cos(g)), sin(g)) for g in ang] if c0 else []
    if b-c1-a-c0 > 1e-6: st += [(x, 1.0) for x in spread(a+c0, b-c1, n, keep=[r[0] for r in rows if a+c0 < r[0] < b-c1])]
    else: st.append((a+c0, 1.0))
    st += [(b-c1*(1-cos(g)), sin(g)) for g in ang[::-1]] if c1 else []; R = []
    for x, k in st:
        w, hi, lo, mt, mb = f(x); h = (hi+lo)/2
        if w <= 0 or h <= 0: raise RlibError(f'fairing: no width or height at s = {x:.2f} (use close= for pointed ends)')
        R.append([p0+t*x+A*y+U*z for y, z in hull_section(w*k, (h*k, mt, 2), (h*k, mb, 2), count, (hi-lo)/2)])
    dz = lambda i, j: (R[i][0]-R[j][0]).length
    L = loft(bm, R, cap0='open' if c0 else 'flat', cap1='open' if c1 else 'flat', **kw)
    for on, x, ring in ((c0, a, L.end0), (c1, b, L.end1)):  # poles exactly at the ends
        if not on: continue
        _, hi, lo, *_ = f(x); v = bm.verts.new(p0+t*x+U*((hi-lo)/2)); F = []
        for i in range(count): _face(bm, (ring[i], ring[(i+1) % count], v), F)
        L.faces += F
    bmesh.ops.recalc_face_normals(bm, faces=L.faces); bm.normal_update(); _outward(bm, L.faces, True); bm.normal_update()
    return L


def _quarter(a, b, n):
    """Quarter ellipse (0, b) at the tip -> (a, 0): n+1 pairs (axial, radial height left), points shared between length and turn."""
    out = []
    for i in range(n+1):
        t = pi/2*i/n; p = .5*t+.5*(atan2(b*sin(t), a*cos(t))); out.append((a*(1-cos(p)), b*sin(p)))
    return out


def half_section(pts, m=48):
    """Drawn half section [(z, half_width), ...] from top (half_width 0) to bottom (half_width 0) -> smooth dense half outline
    [(half_width, z)] through every point. This is the format of dims.json engine.section_AA / section_BB."""
    P = [Vector((w, z)) for z, w in pts]
    if P[0].y < P[-1].y: P.reverse()
    if abs(P[0].x) > 1e-6 or abs(P[-1].x) > 1e-6: raise RlibError('half_section: first and last half_width must be 0 (on the centerline)')
    t = [0.0]
    for a, b in zip(P, P[1:]): t.append(t[-1]+(b-a).length)
    f, g = spline(t, [p.x for p in P], 'pchip'), spline(t, [p.y for p in P], 'pchip'); out = []
    for a, b in zip(t, t[1:]):
        k = max(2, round(m*(b-a)/t[-1])); out += [Vector((f(a+(b-a)*i/k), g(a+(b-a)*i/k))) for i in range(k)]
    return out+[P[-1]]


def section_ring(pts, count=64, half=False, curv=0.0):
    """Any closed section -> `count` points by arc length, index 0 = lowest point on the centerline side, count/2 = top (exactly
    for half=True). half=True: pts = drawn half section [(z, half_width)] as in dims.json, mirrored; else [(y, z), ...] once around."""
    if half:
        if count % 2: raise RlibError('section_ring: count must be even')
        h = resample(half_section(pts)[::-1], count//2+1, curv=curv); return h+[Vector((-p.x, p.y)) for p in h[-2:0:-1]]
    P = [Vector(p) for p in pts]; P = P[:-1] if (P[0]-P[-1]).length < 1e-9 else P
    if sum(a.x*b.y-b.x*a.y for a, b in zip(P, P[1:]+P[:1])) < 0: P.reverse()
    return resample(P, count, True, [min(range(len(P)), key=lambda i: (round(P[i].y, 4), abs(P[i].x)))], curv)


def loft_sections(bm, sections, n=24, count=64, half=False, origin=(0, 0, 0), kind='pchip', cap0='flat', cap1='flat', keep=(), **kw):
    """Body through arbitrary closed sections: [(x, pts), ...] (see section_ring), x along +X, points about `origin`."""
    o = Vector(origin); st = [(x, [o+Vector((x, p.x, p.y)) for p in section_ring(q, count, half)]) for x, q in sections]
    return loft(bm, rings_between(st, n, kind, keep=[x for x, _ in sections[1:-1]]+list(keep)), cap0=cap0, cap1=cap1, **kw)


def _polar(half, w, up, dn, angles):
    """half outline -> normalized radius at each angle (0 = bottom, pi = top) after scaling to width 1, height 1 up and down"""
    P = [Vector((p.x/w, p.y/(up if p.y > 0 else dn))) for p in half][::-1]; a = [atan2(p.x, -p.y) for p in P]; out = []
    if any(q <= p for p, q in zip(a, a[1:])): raise RlibError('nacelle: a section is not star-shaped about the axis')
    for g in angles:
        i = next((i for i in range(len(a)-1) if g <= a[i+1]), len(a)-2); d = Vector((sin(g), -cos(g))); e = P[i+1]-P[i]
        out.append((P[i].x*e.y-P[i].y*e.x)/(d.x*e.y-d.y*e.x))
    return out


def nacelle(bm, origin, r_lip, throat, fan, outer, nozzle, te=0.012, scarf=0.0, sections=(), seg=64, lip_seg=9, n_out=22):
    """Long-duct nacelle as ONE closed hollow solid (a ring): outer cowl, rounded lip, intake duct, nozzle duct.
    origin = engine axis at the TOP lip; every station is meters AFT of the top lip, as drawn (body axis -X; pitch / toe:
    transform() afterwards). r_lip = radius of the foremost lip line; throat, fan, nozzle = (x, r) of the narrowest intake
    point, of the duct at the fan and of the inner end of the exhaust duct. te = nozzle lip thickness.
    outer = [(x, r), ...] for a round cowl up to the exit, or dict(top=[(x, z)], bottom=[(x, depth)], width=[(x, half_width)])
    for a real one: the drawn side profile and half widths about the axis (depth positive), all ending at the exit; the lip
    itself (r_lip) is added. sections = [(x, [(z, half_width), ...]), ...] drawn half sections (dims.json section_AA at 1.37,
    section_BB at 3.07): their SHAPE is used, the size comes from outer; at the lip and at the exit the cowl is an ellipse (a
    circle when the sizes say so); add a round section where it is round again before the exit.
    scarf deg: + = the lip plane leans, top lip ahead of the bottom one. The ducts stay round.
    The ring is open through the middle: put fan() and exhaust_plug() (dark objects) into it."""
    o = Vector(origin); (st, rt), (sf, rf), (sn, rn) = throat, fan, nozzle; k = tan(radians(scarf)); sw = sf
    D = outer if isinstance(outer, dict) else dict(top=outer, bottom=outer, width=outer); L = D['top'][-1][0]
    if any(abs(D[q][-1][0]-L) > 1e-6 for q in D): raise RlibError('nacelle: top, bottom and width must end at the same exit station')
    if not (rt < r_lip and 0 < st < sf < sn < L): raise RlibError('nacelle: need throat r < lip r and 0 < throat x < fan x < nozzle x < exit x')
    if 2*r_lip*k > sw*.6: raise RlibError('nacelle: scarf too large for this intake length')
    push = lambda s, z: k*(r_lip-min(max(z, -r_lip), r_lip))*(1-_ease(s/sw))       # how far the leaning lip moves a point aft

    def unlean(x, z):                                       # drawn station -> station counted from the lip at that height
        a, b = 0.0, x
        for _ in range(40):
            m = (a+b)/2
            if m+push(m, z) < x: a = m
            else: b = m
        return b
    F = {}
    for q, sg in (('top', 1), ('width', 0), ('bottom', -1)):
        R = [(unlean(x, sg*r_lip), v) for x, v in D[q] if x-push(0, sg*r_lip) > 1e-3]
        if any(v <= r_lip-1e-6 for (x, v) in R if x < sf): raise RlibError(f'nacelle: {q} profile is inside the lip radius {r_lip}')
        F[q] = table([(0.0, r_lip)]+R, 'pchip', nose=0.0)
    A = [tau*i/seg for i in range(seg)]; half = [a if a <= pi else tau-a for a in A]; shp = [(0.0, [1.0]*seg)]
    for x, pts in sorted(sections):
        h = half_section(pts, 200); shp.append((x, _polar(h, max(p.x for p in h), h[0].y, -h[-1].y, half)))
    shp += [(L, [1.0]*seg)]; G = [spline([x for x, _ in shp], [q[i] for _, q in shp], 'pchip') for i in range(seg)]

    def cowl(s):
        w, up, dn = F['width'](s)[0], F['top'](s)[0], F['bottom'](s)[0]
        return [Vector((w*sin(a)*g(s), (dn if cos(a) > 0 else up)*-cos(a)*g(s))) for a, g in zip(A, G)]
    disc = lambda q: [Vector((q*sin(a), -q*cos(a))) for a in A]
    out = [(s, cowl(s)) for s in [L*.30*(j/lip_seg)**2 for j in range(1, lip_seg)]+spread(L*.30, L, n_out-lip_seg)]
    inn = [(a, r_lip-b) for a, b in _quarter(st, r_lip-rt, lip_seg)]+[(st+(sf-st)*j/6, rt+(rf-rt)*_ease(j/6)) for j in range(1, 7)]
    rx = min(p.length for p in out[-1][1])-te; noz = [(sn+(L-sn)*j/5, rn+(rx-rn)*_ease(j/5)) for j in range(6)]
    thin = spline([0.0]+[s for s, _ in out], [r_lip]+[min(p.length for p in q) for _, q in out], 'linear')
    for x, q in inn[1:]+noz[:-1]:
        if thin(x)-q < (te*.8 if x > st else 1e-4): raise RlibError(f'nacelle: duct (r {q:.3f}) breaks through the cowl (r {thin(x):.3f}) at x = {x:.2f}')
    rows = [(s, disc(q)) for s, q in inn[::-1]]+out+[(s, disc(q)) for s, q in noz[::-1]]; V = []; Fc = []
    for s, q in rows: V.append([bm.verts.new(o+Vector((-s-push(s, p.y), p.x, p.y))) for p in q])
    for a, b in zip(V, V[1:]+V[:1]):
        for i in range(seg): _face(bm, (a[i], a[(i+1) % seg], b[(i+1) % seg], b[i]), Fc)
        _flag(bm, a[0], b[0], seam=True)
    e = len(inn)+len(out)
    for j in (0, e-1, e, len(rows)-1):                      # crisp: both edges of the nozzle lip, hidden duct ends
        for i in range(seg): _flag(bm, V[j][i], V[j][(i+1) % seg], True, True)
    bmesh.ops.recalc_face_normals(bm, faces=Fc); bm.normal_update(); _outward(bm, Fc, True); bm.normal_update()
    return Fc


def fan(bm, origin, s, r, blades=26, hub=0.30, spinner=0.55, seg=48, thick=0.10):
    """Fan face for nacelle(): backing disc with spinner (one shell) and twisted blades (one shell each), all dark.
    s, r = station and duct radius at the fan (same as nacelle's fan=). Disc rim is buried 20 mm in the duct wall."""
    o = Vector(origin); rh = hub*r; P = [(s-spinner*cos(a), rh*sin(a)**1.15) for a in (pi/2*k/7 for k in range(8))]; P[0] = (s-spinner, 0)
    revolve(bm, P+[(s+.02, rh), (s+.02, r+.02), (s+.02+thick, r+.02), (s+.02+thick, 0)], seg, o, (-1, 0, 0), sharp_deg=35)
    for b in range(blades):
        g = tau*b/blades; e = Vector((0, sin(g), cos(g))); w = Vector((0, cos(g), -sin(g))); R = []
        for q in (0, .33, .67, 1):
            rr = rh*.94+(r*.992-rh*.94)*q; a = radians(28+34*q); c = tau*r/blades*(.62+.55*q); h = .035-.022*q
            d = Vector((-1, 0, 0))*cos(a)+w*sin(a); m = d.cross(e); half = c/2*cos(a); mid = o+Vector((-(s-half*.9-.01), 0, 0))+e*rr
            R.append([mid+d*(x*c/2)+m*(y*h) for x, y in ((-1, 0), (-.4, .5), (.4, .5), (1, 0), (.4, -.5), (-.4, -.5))])
        loft(bm, R, sharp=(0, 3))


def exhaust_plug(bm, origin, s, r, r_plug, length, seg=48, thick=0.10):
    """Dark bulkhead with the hot-section cone, closing nacelle()'s exhaust duct at its inner end (nozzle=(s, r))."""
    P = [(s-thick, 0), (s-thick, r+.02), (s, r+.02), (s, r_plug)]+[(s+length*k/8, r_plug*cos(pi/2*k/8)**.8 if k < 8 else 0) for k in range(1, 9)]
    return revolve(bm, P, seg, Vector(origin), (-1, 0, 0), sharp_deg=35)


# ---------------------------------------------------------------- 4. cutting (planes = [(point, outward normal)], convex region)
class Hinge:
    """Hinge line: p0, p1 (world), axis (unit p0 -> p1), mid; .matrix() = pivot frame with local Y on the hinge line."""
    def __init__(s, p0, p1): s.p0, s.p1 = Vector(p0), Vector(p1); s.axis = (s.p1-s.p0).normalized(); s.mid = (s.p0+s.p1)/2

    def matrix(s, x=(1, 0, 0)):
        y = s.axis; X = Vector(x); X = (X-y*X.dot(y)).normalized()
        return Matrix.Translation(s.p0) @ Matrix((X, y, X.cross(y))).transposed().to_4x4()

    def __repr__(s): return f'Hinge({tuple(round(c, 4) for c in s.p0)} -> {tuple(round(c, 4) for c in s.p1)})'


def _clip_area(poly, planes):
    p = [v.co.copy() for v in poly.verts]
    for o, n in planes:
        q = []
        for a, b in zip(p, p[1:]+p[:1]):
            da, db = (a-o).dot(n), (b-o).dot(n)
            if da <= 0: q.append(a)
            if da*db < 0: q.append(a.lerp(b, da/(da-db)))
        p = q
        if len(p) < 3: return 0.0
    return sum(((p[i]-p[0]).cross(p[i+1]-p[0]) for i in range(1, len(p)-1)), Vector()).length/2


def _snap(verts, o, n, tol=SNAP):
    """Verts closer than 1 mm to a cut plane move onto it: no slivers, no ambiguous edges."""
    for v in verts:
        d = (v.co-o).dot(n)
        if d and abs(d) < tol: v.co -= n*d


def _imprint(bm, planes, accept):
    """Cut the outline of a convex region into the skin (only faces it touches); return the faces inside."""
    for o, n in planes:
        bm.normal_update()
        fs = [f for f in bm.faces if accept(f) and _clip_area(f, planes) > 1e-9]
        _snap({v for f in fs for v in f.verts}, o, n)
        geom = list({e for f in fs for e in f.edges})+list({v for f in fs for v in f.verts})+fs
        bmesh.ops.bisect_plane(bm, geom=geom, dist=EPS, plane_co=o, plane_no=n)
    bm.normal_update()
    ins = lambda f: all((v.co-o).dot(n) < 20*EPS for v in f.verts for o, n in planes)
    got = [f for f in bm.faces if accept(f) and ins(f) and _clip_area(f, planes) > 1e-10]
    if not got: raise RlibError('cut: the outline does not touch the surface')
    for f in list(bm.faces): f.smooth = True
    return got


def _loops(edges):
    """Ordered vert loops / chains from an edge set."""
    adj = {}
    for e in edges:
        a, b = e.verts; adj.setdefault(a, []).append(b); adj.setdefault(b, []).append(a)
    bad = [v for v, l in adj.items() if len(l) > 2]
    if bad: raise RlibError(f'cut: outline touches itself at {tuple(round(c, 3) for c in bad[0].co)}')
    left = set(adj); out = []
    while left:
        s = next((v for v in left if len(adj[v]) == 1), None) or next(iter(left)); ch = [s]; left.discard(s)
        while True:
            nx = next((v for v in adj[ch[-1]] if v in left), None)
            if nx is None: break
            ch.append(nx); left.discard(nx)
        out.append(ch)
    return out


def _round_front(s, front, h0, S, thick, nose, nose_seg, crisp=False):
    """Replace the flat front face of a flap (or the flat front wall of a slot) with a half ellipse bulging to +X.
    Returns (Hinge at mid thickness, greatest half thickness)."""
    X = Vector((-1, 0, 0))
    fv = {v for f in front for v in f.verts}
    span = lambda v: v.co.dot(S); zz = lambda v: (v.co-h0).dot(thick)

    def halves(vs):                                             # split into upper / lower chains ordered along the span
        lo, hi = min(map(span, vs)), max(map(span, vs)); mids = []
        for q in (lo, hi):
            e = [v for v in vs if abs(span(v)-q) < 1e-3]; mids.append((q, (min(map(zz, e))+max(map(zz, e)))/2))
        (a, za), (b, zb) = mids; mid = lambda v: za+(zb-za)*(span(v)-a)/(b-a)
        return [sorted((v for v in vs if (zz(v) > mid(v)) == up), key=span) for up in (True, False)]
    U, D = halves(fv); at = lambda ch, q: _on_chain(ch, q, span)
    p = [(at(U, q)+at(D, q))/2 for q in (span(U[0]), span(U[-1]))]; hinge = Hinge(*p)
    tmax = max((at(U, span(v))-at(D, span(v))).length/2 for v in U)
    if nose > 0:                                                # replace the flat front with a rounded nose
        bmesh.ops.delete(s, geom=front, context='FACES_ONLY')
        rows = []
        for q in (span(v) for v in U):
            a, b = at(U, q), at(D, q); m = (a+b)/2; h = (a-b)/2; r = h.length*nose
            rows.append([m+h*cos(pi*k/(2*nose_seg))-X*(r*sin(pi*k/(2*nose_seg))) for k in range(1, 2*nose_seg)])
        G = [[u]+[s.verts.new(c) for c in row] for u, row in zip(U, rows)]; F = []
        for A, B in zip(G, G[1:]):
            for k in range(len(A)-1): _face(s, (A[k], A[k+1], B[k+1], B[k]), F)
        last = [g[-1] for g in G]; i = j = 0                    # stitch last nose row to the lower chain (counts may differ)
        while i < len(last)-1 or j < len(D)-1:
            if j == len(D)-1 or (i < len(last)-1 and span(last[i+1]) <= span(D[j+1])+1e-6):
                if i < len(last)-1 and j < len(D)-1 and abs(span(last[i+1])-span(D[j+1])) < 1e-3:
                    _face(s, (last[i], D[j], D[j+1], last[i+1]), F); i += 1; j += 1
                else: _face(s, (last[i], D[j], last[i+1]), F); i += 1
            else: _face(s, (last[i], D[j], D[j+1]), F); j += 1
        for g, d in ((G[0], D[0]), (G[-1], D[-1])):             # side walls: merge the nose half disc into the side face
            f0 = _face_n(s, g+[d]); e = s.edges.get((g[0], d)); other = [f for f in e.link_faces if f is not f0]
            for a, b in zip(g, g[1:]+[d]): _flag(s, a, b, True, True)
            if other: e.smooth = True; bmesh.utils.face_join([f0, other[0]])
        for ch in (U, D):                                       # flap: the skin runs smoothly into the nose; slot: crisp edge
            for a, b in zip(ch, ch[1:]): _flag(s, a, b, True, True) if crisp else _flag_clear(s, a, b)
        fix_outward(s)
    return hinge, tmax


def cut_control(bm, y0, y1, hinge0, hinge1, gap=0.008, side_gap=0.006, nose=0.8, nose_seg=4, normal=None):
    """Cut a trailing-edge surface (flap, aileron, ruddervator) out of a CLOSED wing bmesh. Returns (surface bmesh, Hinge).
    y0 < y1 = side cuts (planes at constant y; pass normal=(span direction) for side cuts square to a canted tail: then
    y0 / y1 are distances along it). hinge0 / hinge1 = (x, y, z) points of the cut line at y0 / y1: the cut is the plane
    through that line and the thickness direction. The wing keeps one closed solid with a real slot; the surface is its
    own closed solid with a rounded nose (nose = nose radius / local half thickness; 0 = flat) and `gap` to the slot."""
    S = Vector(normal or (0, 1, 0)).normalized(); h0, h1 = Vector(hinge0), Vector(hinge1); X = Vector((-1, 0, 0))
    line = (h1-h0).normalized(); thick = X.cross(S).normalized(); aftn = thick.cross(line).normalized()
    if aftn.dot(X) < 0: aftn = -aftn
    inside = lambda grow, shift: [(S*(y0-grow), -S), (S*(y1+grow), S), (h0+X*shift, -aftn)]
    # movable part: exact piece of the solid, planes first, then caps
    s = bm.copy()
    for o, n in inside(-side_gap, 0):
        _snap(s.verts, o, n); bm2 = list(s.verts)+list(s.edges)+list(s.faces)
        r = bmesh.ops.bisect_plane(s, geom=bm2, dist=EPS, plane_co=o, plane_no=n, clear_outer=True)
        ed = [e for e in s.edges if e.is_boundary]
        for ch in _loops(ed): F = []; _face(s, ch, F)
        for e in ed: e.smooth = False; e.seam = True
    s.normal_update(); fix_outward(s)
    if len(s.faces) < 5: raise RlibError('cut_control: nothing left in the cut region')
    front = [f for f in s.faces if f.normal.dot(aftn) < -.99 and all(abs((v.co-h0).dot(aftn)) < 20*EPS for v in f.verts)]
    if not front: raise RlibError('cut_control: hinge line does not pass through the wing')
    hinge, tmax = _round_front(s, front, h0, S, thick, nose, nose_seg)
    # slot in the wing
    pl = inside(0, -(tmax*nose+gap)); accept = lambda f: True
    got = _imprint(bm, pl, accept); keep = {v for f in got for v in f.verts}
    bmesh.ops.delete(bm, geom=got, context='FACES'); rim = [e for e in bm.edges if e.is_boundary]
    tris = []
    ends = {}
    for k, (o, n) in enumerate(pl):
        on = [e for e in rim if all(abs((v.co-o).dot(n)) < 20*EPS for v in e.verts)]
        if not on: raise RlibError(f'cut_control: side plane {k} misses the wing (check y0 / y1 / hinge points)')
        tris.append(_loops(on))
    for chs in tris:
        if len(chs) == 1: ring = chs[0]
        elif len(chs) == 2:
            a, b = chs; ring = a+(b if (a[-1].co-b[0].co).length < (a[-1].co-b[-1].co).length else b[::-1])
        else: raise RlibError('cut_control: cut outline is broken up; add a wing ring near the side cuts')
        F = []; _face(bm, ring, F)
        for a, b in zip(ring, ring[1:]+ring[:1]): _flag(bm, a, b, True, True)
    if any(e.is_boundary for e in bm.edges): raise RlibError('cut_control: slot did not close')
    fix_outward(bm)
    return s, hinge


def cut_flap(bm, y0, y1, hinge0, hinge1, gap=0.015, side_gap=0.010, nose=0.8, nose_seg=5, normal=None):
    """cut_control with a slot that FOLLOWS the round nose (concave front wall): only `gap` shows at the skin. Use this for
    everything a camera sees; cut_control's flat wall leaves an opening of nose radius + gap (0.2 m on an airliner flap).
    Same arguments and result as cut_control."""
    S = Vector(normal or (0, 1, 0)).normalized(); c = bm.copy(); X = Vector((1, 0, 0)); h0, h1 = Vector(hinge0), Vector(hinge1)
    try: r = cut_control(c, y0, y1, h0, h1, 0, side_gap, nose, nose_seg, normal)
    finally: c.free()
    d = X*gap; t = (h1-h0)/((h1-h0).dot(S)); h0, h1 = h0+d-t*side_gap, h1+d+t*side_gap
    b, _ = cut_control(bm, y0-side_gap, y1+side_gap, h0, h1, 0, 0, 0, normal=normal); b.free()
    line = (h1-h0).normalized(); thick = (-X).cross(S).normalized(); aft = thick.cross(line).normalized(); aft = aft if aft.x < 0 else -aft; bm.normal_update()
    fr = [f for f in bm.faces if abs(f.normal.dot(aft)) > .99 and all(abs((v.co-h0).dot(aft)) < 20*EPS and y0-side_gap-2*SNAP < v.co.dot(S) < y1+side_gap+2*SNAP for v in f.verts)]
    if len(fr) != 1: raise RlibError(f'cut_flap: {len(fr)} front walls in the slot')
    _round_front(bm, fr, h0, S, thick, nose, nose_seg, True)
    if any(len(e.link_faces) != 2 for e in bm.edges): raise RlibError('cut_flap: slot did not close')
    return r


def _face_n(bm, vs):
    f = bm.faces.new(vs); f.smooth = True; return f


def _flag_clear(bm, a, b):
    e = bm.edges.get((a, b))
    if e: e.smooth = True; e.seam = False


def _on_chain(ch, q, span):
    if q <= span(ch[0]): return ch[0].co.copy()
    for a, b in zip(ch, ch[1:]):
        if q <= span(b): return a.co.lerp(b.co, (q-span(a))/max(span(b)-span(a), 1e-12))
    return ch[-1].co.copy()


def _prism(outline, direction, inset=0.0):
    """Convex outline (3D points; the coordinate along `direction` is ignored) -> side planes, moved inward by inset."""
    d = Vector(direction).normalized(); P = [Vector(p) for p in outline]; P = [p-d*p.dot(d) for p in P]
    c = sum(P, Vector())/len(P); out = []
    for a, b in zip(P, P[1:]+P[:1]):
        n = (b-a).cross(d).normalized(); n = n if n.dot(a-c) > 0 else -n; out.append((a-n*inset, n))
    if any((p-o).dot(n) > 1e-6 for p in P for o, n in _planes0(P, d, c)): raise RlibError('cut outline must be convex')
    return out


def _planes0(P, d, c):
    for a, b in zip(P, P[1:]+P[:1]):
        n = (b-a).cross(d).normalized(); yield a, (n if n.dot(a-c) > 0 else -n)


def _rim(faces):
    s = set(faces); return [e for f in faces for e in f.edges if sum(g in s for g in e.link_faces) == 1]


def _facing(bm, d):
    """accept() for _imprint: skin that faces d AND is the outermost there (not the inside of a slot under the outline)."""
    t = bvh(bm); bm.normal_update()
    return lambda f: f.normal.dot(d) > .05 and t.ray_cast(f.calc_center_median()+d*.002, d)[0] is None


def cut_well(bm, outline, direction, depth, taper=0.0, floor='flat'):
    """Closed pocket in a closed shell: gear well, spoiler or panel recess. outline = convex polygon seen along `direction`
    (outward: (0,0,-1) for a belly, (0,0,1) for a wing's top); only skin facing `direction` is cut.
    floor 'flat': plane `depth` inside the highest rim point; 'offset': the removed skin moved in by depth (shallow
    pockets: spoilers, panels). taper = floor shrink (0..1). Returns the floor faces (give them a dark material index)."""
    d = Vector(direction).normalized(); got = _imprint(bm, _prism(outline, d), _facing(bm, d))
    lp = _loops(_rim(got)); F = []
    if len(lp) != 1: raise RlibError('cut_well: outline leaves the surface or touches another opening')
    R = lp[0]
    if floor == 'offset':
        vs = {v for f in got for v in f.verts}; nv = {v: bm.verts.new(v.co-d*depth) for v in vs}
        for f in got: _face(bm, [nv[v] for v in f.verts], F)
    else:
        top = min(v.co.dot(d) for v in R)-depth
        nv = {v: bm.verts.new(v.co+d*(top-v.co.dot(d))) for v in R}; _face(bm, [nv[v] for v in R], F)
    if taper:
        c = sum((v.co for v in nv.values()), Vector())/len(nv)
        for v in nv.values(): w = v.co-c; w -= d*w.dot(d); v.co -= w*taper
    fl = list(F); bmesh.ops.delete(bm, geom=got, context='FACES')
    for i in range(len(R)):
        a, b = R[i], R[(i+1) % len(R)]; _face(bm, (a, b, nv[b], nv[a]), F); _flag(bm, a, b, True, True); _flag(bm, nv[a], nv[b], True, True)
    P = [Vector(p) for p in outline]                            # vertical corner edges are sharp too
    for v in R:
        if any(((v.co-p)-d*(v.co-p).dot(d)).length < 1e-3 for p in P): _flag(bm, v, nv[v], True, True)
    bm.normal_update(); bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces)); fix_outward(bm)
    return fl


def cut_door(src, outline, direction, thick=0.02, gap=0.004, hinge_edge=None, bevel=0.0):
    """Door / panel that fits cut_well(outline): exact copy of the skin inside the outline shrunk by gap, given real
    thickness (outer skin + inner skin + edges). src = a copy of the shell made BEFORE cut_well (`skin = bm.copy()`).
    For two leaves over one well call it twice with half outlines. hinge_edge = i: outline edge i -> i+1 is the hinge.
    bevel > 0: inner skin shrinks by that much. Returns (door bmesh, Hinge or None)."""
    d = Vector(direction).normalized(); s = src.copy(); pl = _prism(outline, d, gap)
    got = _imprint(s, pl, _facing(s, d)); g = set(got)
    bmesh.ops.delete(s, geom=[f for f in s.faces if f not in g], context='FACES'); s.normal_update()
    skin = list(s.faces); lp = _loops([e for e in s.edges if e.is_boundary])
    if len(lp) != 1: raise RlibError('cut_door: outline leaves the surface')
    R = lp[0]; F = []; nv = {}; rim = set(R)
    for v in list(s.verts):
        n = v.normal.copy()
        if v in rim:                                            # stay inside the outline: move straight in, sheared
            n = d*(1/max(d.dot(n), .4))
        q = v.co-n*thick
        if bevel and v in rim:
            for o, pn in pl:
                if abs((v.co-o).dot(pn)) < 20*EPS: q -= pn*bevel
        nv[v] = q
    nv = {v: s.verts.new(q) for v, q in nv.items()}
    sh = [(e.verts[0], e.verts[1]) for e in s.edges if not e.smooth]
    for f in skin: _face(s, [nv[v] for v in reversed(f.verts)], F)
    for a, b in sh: _flag(s, nv[a], nv[b], True)
    for i in range(len(R)):
        a, b = R[i], R[(i+1) % len(R)]; _face(s, (a, b, nv[b], nv[a]), F)
        _flag(s, a, b, True, True); _flag(s, nv[a], nv[b], True, True)
    for v in R:
        if sum(abs((v.co-o).dot(n)) < 20*EPS for o, n in pl) >= 2: _flag(s, v, nv[v], True, True)
    fix_outward(s); h = None
    if hinge_edge is not None:
        t = bvh(src); a, b = Vector(outline[hinge_edge]), Vector(outline[(hinge_edge+1) % len(outline)]); pts = []
        c = sum((Vector(p) for p in outline), Vector())/len(outline)
        for p in (a, b):
            p = p.lerp(c, .002); base = p-d*p.dot(d)
            hit = t.ray_cast(base+d*100, -d)[0]
            if hit is None: raise RlibError('cut_door: hinge edge is off the surface')
            pts.append(hit)
        h = Hinge(*pts)
    return s, h


def cut_spoiler(bm, outline, thick=0.012, gap=0.004, depth=0.03, direction=(0, 0, 1), hinge_edge=0):
    """Upper-surface spoiler: shallow pocket in the wing + separate solid panel. Returns (panel bmesh, Hinge)."""
    skin = bm.copy(); cut_well(bm, outline, direction, depth, floor='offset')
    r = cut_door(skin, outline, direction, thick, gap, hinge_edge); skin.free(); return r


# ---------------------------------------------------------------- 5. shading, objects
def sharp_by_angle(bm, deg=35.0):
    """Mark edges sharper than deg (adds to explicit marks, never removes). This replaces auto smooth / Smooth by Angle."""
    bm.normal_update()
    for e in bm.edges:
        if len(e.link_faces) == 2 and e.calc_face_angle(0) > radians(deg): e.smooth = False


def material(name, color=(.55, .57, .59), rough=.6, metal=0.0):
    m = bpy.data.materials.get(name)
    if m: return m
    m = bpy.data.materials.new(name); m.use_nodes = True; m.use_backface_culling = True; m.diffuse_color = (*color, 1)
    s = next(n for n in m.node_tree.nodes if n.type == 'BSDF_PRINCIPLED')
    s.inputs['Base Color'].default_value = (*color, 1); s.inputs['Roughness'].default_value = rough
    s.inputs['Metallic'].default_value = metal; return m


def make_object(name, bm, mat=None, parent=None, pivot=None, sharp_deg=None, free=True):
    """bmesh -> linked object, all faces smooth, sharp edges as marked (+ sharp_by_angle when sharp_deg is given).
    pivot = Vector or Matrix (Hinge.matrix()): the object's origin / frame; the mesh stays where it was in the world.
    parent: kept in place (world transform unchanged). mat = material or list (face.material_index)."""
    if not NAME_RE.match(name): raise RlibError(f'object name {name!r} breaks the rule kc10_<family>_<part>, family one of {FAMILIES}')
    if name in bpy.data.objects: raise RlibError(f'object {name!r} exists already')
    if sharp_deg: sharp_by_angle(bm, sharp_deg)
    for f in bm.faces: f.smooth = True
    M = Matrix() if pivot is None else pivot.copy() if isinstance(pivot, Matrix) else Matrix.Translation(pivot)
    me = bpy.data.meshes.new(name); bm.to_mesh(me); me.transform(M.inverted()); me.update()
    if free: bm.free()
    for m in (mat if isinstance(mat, (list, tuple)) else [mat] if mat else []): me.materials.append(m)
    o = bpy.data.objects.new(name, me); bpy.context.scene.collection.objects.link(o)
    if parent:
        bpy.context.view_layer.update(); o.parent = parent; M = parent.matrix_world.inverted() @ M
    o.matrix_basis = M; bpy.context.view_layer.update()
    return o


def normals_from(obj, src, max_dist=0.010, max_deg=25.0):
    """Give obj the smooth normals of the uncut skin `src` (bmesh kept from before the cuts) wherever obj still lies on it:
    no shading step around closed doors, spoilers and slots. Call after make_object. Custom split normals: exported."""
    me = bpy.data.meshes.new('_src'); src.to_mesh(me); me.calc_loop_triangles(); T = [tuple(t.vertices) for t in me.loop_triangles]
    V = [v.co.copy() for v in me.vertices]; N = [n.vector.copy() for n in me.corner_normals]; Lp = [tuple(t.loops) for t in me.loop_triangles]
    tree = BVHTree.FromPolygons(V, T); m = obj.data; W = obj.matrix_world; R = W.to_3x3(); Ri = R.inverted()
    out = [n.vector.copy() for n in m.corner_normals]; lim = cos(radians(max_deg)); hit = 0
    from mathutils.interpolate import poly_3d_calc
    for p in m.polygons:
        pn = (R @ p.normal).normalized(); c = W @ p.center
        for li in p.loop_indices:
            q = W @ m.vertices[m.loops[li].vertex_index].co; L = (c-q).length; q = q.lerp(c, min(.5, max(.001, 1e-4/max(L, 1e-9))))
            loc, _, i, dist = tree.find_nearest(q, max_dist)
            if loc is None: continue
            w = poly_3d_calc([V[k] for k in T[i]], loc); n = sum((N[l]*k for l, k in zip(Lp[i], w)), Vector())
            if n.length < .1: continue
            n.normalize()
            if n.dot(pn) > lim: out[li] = (Ri @ n).normalized(); hit += 1
    m.normals_split_custom_set(out); m.update(); bpy.data.meshes.remove(me); return hit


# ---------------------------------------------------------------- 6. checks
def shells(bm):
    left = set(bm.faces); out = []
    while left:
        st = [left.pop()]; s = []
        while st:
            f = st.pop(); s.append(f)
            for e in f.edges:
                for g in e.link_faces:
                    if g in left: left.discard(g); st.append(g)
        out.append(s)
    return out


def _inside_out(faces, samples=1500):
    """Share (by count) of sampled faces whose outside is really inside: parity of ray hits against their own shell."""
    vs = {}; T = []
    for f in faces:                                             # real triangulation: quads of a loft are not flat
        P = [v.co for v in f.verts]; ix = [vs.setdefault(v, len(vs)) for v in f.verts]
        if len(P) == 4: T += [(ix[0], ix[1], ix[2]), (ix[0], ix[2], ix[3])]
        elif len(P) == 3: T.append(tuple(ix))
        else: T += [tuple(ix[i] for i in t) for t in tessellate_polygon([P])]
    V = [v.co.copy() for v in vs]; tree = BVHTree.FromPolygons(V, T); step = max(1, len(T)//samples); bad = n = 0; where = None
    jit = Vector((.0131, .0237, .0173)), Vector((-.0311, .0107, -.0233)); fn = {}
    for f in faces:
        for v in f.verts: fn[vs[v]] = fn.get(vs[v], Vector())+f.normal
    for t in T[::step]:
        a, b, c = (V[i] for i in t); m = (b-a).cross(c-a)
        if m.length < 2e-7: continue
        m.normalize()
        if len(T) and m.dot(fn[t[0]]+fn[t[1]]+fn[t[2]]) < 0: m = -m      # tessellate_polygon does not keep the winding
        n += 1
        for j in jit:                                       # a second direction confirms: one ray can graze an edge
            p = (a+b+c)/3+m*RAY; d = (m+j).normalized(); k = 0
            while k < 200:
                h = tree.ray_cast(p, d)[0]
                if h is None: break
                k += 1; p = h+d*RAY
            if not k % 2: break
        if k % 2: bad += 1; where = where or (a+b+c)/3
    return (bad/n if n else 0.0), where


def check_object(obj, open_ok=False, outward=None, doubles=5e-5, raises=True):
    """Raise RlibError with every problem found: loose parts, edges not shared by exactly 2 faces, inconsistent winding,
    zero-area faces, doubles, shells with volume <= 0 (inside out), locally inverted skin (ray test), leftover modifiers or
    scale. open_ok=True for deliberate open shells: boundary edges are allowed and `outward` (a point the shell must face
    AWAY from, world; default the object's centroid) is tested instead. Returns a dict of numbers."""
    me = obj.data; bm = bmesh.new(); bm.from_mesh(me); bm.transform(obj.matrix_world)
    if obj.matrix_world.determinant() < 0: bmesh.ops.reverse_faces(bm, faces=list(bm.faces))
    bm.normal_update(); E = []; at = lambda v: '(%.3f, %.3f, %.3f)' % tuple(v)
    mid = lambda e: at((e.verts[0].co+e.verts[1].co)/2)
    if not bm.faces: E.append('no faces')
    if obj.modifiers: E.append(f'has modifiers {[m.name for m in obj.modifiers]} (exporter would evaluate them: apply)')
    if any(abs(s-1) > 1e-5 for s in obj.matrix_world.to_scale()): E.append('scale is not 1')
    if any(c != c or abs(c) > 1e4 for v in bm.verts for c in v.co): E.append('NaN / huge coordinates')
    l = [v for v in bm.verts if not v.link_faces]
    if l: E.append(f'{len(l)} loose verts')
    b = [e for e in bm.edges if len(e.link_faces) < 2]; x = [e for e in bm.edges if len(e.link_faces) > 2]
    if b and not open_ok: E.append(f'{len(b)} open edges (hole), first at {mid(b[0])}')
    if x: E.append(f'{len(x)} edges with 3+ faces, first at {mid(x[0])}')
    w = [e for e in bm.edges if len(e.link_faces) == 2 and not e.is_contiguous]
    if w: E.append(f'{len(w)} edges with flipped neighbours, first at {mid(w[0])}')
    z = [f for f in bm.faces if f.calc_area() < 1e-9]
    if z: E.append(f'{len(z)} zero-area faces, first at {at(z[0].calc_center_median())}')
    warn = []; S = shells(bm) if not x else []
    for s in S:                                                 # doubles inside one shell only: separate shells may touch
        vs = list({v for f in s for v in f.verts}); r = bmesh.ops.find_doubles(bm, verts=vs, dist=doubles)['targetmap']
        if r: E.append(f'{len(r)} doubled verts, first at {at(next(iter(r)).co)}')
    for s in S:
        c = at(sum((f.calc_center_median() for f in s), Vector())/len(s))
        if any(len(e.link_faces) < 2 for f in s for e in f.edges):
            if not open_ok: continue
            o = Vector(outward) if outward is not None else sum((f.calc_center_median() for f in s), Vector())/len(s)
            k = sum(f.calc_area()*(1 if f.normal.dot(f.calc_center_median()-o) > 0 else -1) for f in s)
            if k <= 0: E.append(f'open shell near {c} faces inward')
        else:
            v = _volume(s)
            if v <= 1e-12: E.append(f'shell near {c} is inside out or flat (signed volume {v:.2e})')
            elif not w:
                q, p = _inside_out(s)
                if q > .05: E.append(f'{q:.0%} of the shell near {c} is locally inside out / self-crossing, first at {at(p)}')
                elif q > 0: warn.append(f'{q:.1%} self-crossing near {at(p)}')
    me.calc_loop_triangles(); tris = len(me.loop_triangles)
    r = dict(name=obj.name, tris=tris, verts=len(me.vertices), shells=len(S), open=len(b), warn=warn,
             sharp=sum(not e.smooth for e in bm.edges), volume=sum(_volume(s) for s in S) if not b else None, errors=E)
    bm.free()
    if E and raises: raise RlibError(f'check_object {obj.name}: '+'; '.join(E))
    return r


SHELL_NAMES = {'COCKPIT', 'FUSELAGE_TOP', 'FUSELAGE_BOTTOM', 'TAIL_BOTTOM', 'WING_L_IN', 'WING_R_IN', 'WING_L_OUT', 'WING_R_OUT', 'ENGINE_L_VNUTR', 'ENGINE_R_VNUTR',
               'FIN_L_BOTTOM', 'STABILIZER_L_IN', 'STABILIZER_R_IN', 'CREW_1', 'ENGINE', 'WING_L', 'WING_R', 'FRONT_GEAR_BOX', 'LEFT_GEAR_BOX', 'RIGHT_GEAR_BOX', 'HOOK', 'WHEEL_F', 'WHEEL_L', 'WHEEL_R', 'LAUNCH_BAR'}


def is_visual(o):
    if o.type != 'MESH' or o.name in SHELL_NAMES or o.name.endswith('_collision') or not len(o.data.polygons): return False
    return True


def check_scene(open_ok=(), prefix='kc10_', raises=True, budget=None):
    """check_object over every visual mesh (not collision shells, not light points). open_ok = names (or {name: point})
    of deliberate open shells. Prints the table, then raises once with all failures."""
    rows = [check_object(o, o.name in open_ok, open_ok.get(o.name) if isinstance(open_ok, dict) else None, raises=False)
            for o in sorted(bpy.data.objects, key=lambda o: o.name) if is_visual(o) and o.name.startswith(prefix)]
    print(f'{"object":34} {"tris":>7} {"verts":>7} {"shells":>6} {"sharp":>6} {"volume m3":>10}  state')
    for r in rows:
        v = '-' if r['volume'] is None else f'{r["volume"]:.4f}'
        st = 'FAIL '+'; '.join(r['errors']) if r['errors'] else 'ok'+(' (open)' if r['open'] else '')+(' warn '+'; '.join(r['warn']) if r['warn'] else '')
        print(f'{r["name"]:34} {r["tris"]:7} {r["verts"]:7} {r["shells"]:6} {r["sharp"]:6} {v:>10}  {st}')
    skipped = [o.name for o in bpy.data.objects if is_visual(o) and not o.name.startswith(prefix)]
    if skipped: print(f'NOT CHECKED (name does not start with {prefix}): {skipped}')
    if not rows: raise RlibError(f'check_scene: no visual mesh named {prefix}*')
    t = sum(r['tris'] for r in rows); bad = [r for r in rows if r['errors']]
    print(f'TOTAL {len(rows)} objects, {t} triangles, {len(bad)} failing')
    if budget and t > budget: bad.append(dict(name='scene', errors=[f'{t} triangles > budget {budget}']))
    if bad and raises: raise RlibError('check_scene: '+' | '.join(f'{r["name"]}: '+'; '.join(r['errors']) for r in bad))
    return rows


def clear_scene():
    for o in list(bpy.data.objects): bpy.data.objects.remove(o, do_unlink=True)
    for c in (bpy.data.meshes, bpy.data.materials, bpy.data.images, bpy.data.actions, bpy.data.cameras, bpy.data.lights):
        for d in list(c): c.remove(d)
