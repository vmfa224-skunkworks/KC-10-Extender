# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""KC-10A, family `gear`: nose leg (folds FORWARD), two wing legs with four-wheel bogies (fold straight INBOARD), the CENTER leg with twin
wheels (folds FORWARD), braces, doors, wells, animation (values 0 / 3 / 5; the center leg rides on 5), four gear cells.
blender -b -P parts/part_gear.py -- --out DIR [--with fuselage,wing] [--standin] [--check] [--force]   -> DIR/gear.blend + check_scene
API: body_cutters() -> [cut_wells] for ctx['body_cutters'] of part_fuselage; wing_cutters() -> [cut_leg_bay] for ctx['wing_cutters'] of part_wing;
build(mat, ctx). ALL THREE are needed: without the cutters the doors lie on uncut skins.
Modeled gear DOWN at the static ground pose, big doors CLOSED, the short doors around the nose leg and the center leg open, as the real aircraft
parks. Every moving part hangs on an empty that turns about (or slides along) its own local Y; skew hinge lines get a static parent `*_frame`.
Keys: frame 100 + 100 * value, value(-1) = value(0). Values 0 nose, 3 right, 5 left AND center."""
import sys, os, math
_H = os.path.dirname(os.path.abspath(__file__))
for _p in (_H, os.path.dirname(_H), os.path.join(os.path.dirname(_H), 'tools')):
    if _p not in sys.path: sys.path.insert(0, _p)
import bpy, bmesh
from mathutils import Vector, Matrix
import rlib as R
import layout as L

V = Vector; DN = V((0, 0, -1)); UPZ = V((0, 0, 1)); YY = V((0, 1, 0)); XX = V((1, 0, 0)); X = L.X; G = L.GEAR
# ------------------------------------------------------------------ numbers not in layout.py (x = meters aft of the nose)
NTR, NTW = G['nose_tire'][0]/2, G['nose_tire'][1]; MTR, MTW = G['main_tire'][0]/2, G['main_tire'][1]
NA = V((X(G['nose_x']), 0, G['nose_axle_z'])); NH = V((X(8.88), 0, -2.45)); N_EXT = .40                         # nose axle (ground), hinge, extension in the air [photo]
N_STOW_Z = -2.02                                                                                             # axle height when stowed
MB = V((X(G['main_x']), G['main_y'], G['main_axle_z'])); MH = V((X(G['main_x']), G['main_y'], -1.72)); M_EXT = .50      # bogie pivot (ground), hinge inside the wing, extension [photo]
M_AX, M_UP = V((1, 0, 0)), 87.5                                                                              # fold straight inboard, 2.5 deg short of level (keeps the leg inside the wing root)
CA = V((X(G['center_x']), 0, G['center_axle_z'])); CH = V((X(31.81), 0, -2.55)); C_EXT = .27                   # center axle, hinge: the leg leans, foot forward [photo], extension [photo]
C_STOW_Z = -2.17
NWELL = dict(x0=5.60, xm=7.75, x1=9.06, y=.70, ya=.58, ceil=-.98)                                            # long front pair (half width y), short pair with the number (ya) [photo +-.1]
CWELL = dict(x0=28.74, xm=31.12, x1=32.30, y=.84, ceil=-1.38)                                                 # long front pair, short aft pair with the orange stripe [photo +-.1]
MWELL = dict(y0=.97, ceil=-.76, base=[(29.03, .97), (29.03, 2.87), (31.55, 2.87), (32.25, 2.60), (32.25, .97)],      # belly door (x, y) [photo +-.1] ...
             tab=[(30.14, 2.87), (30.14, 3.10), (31.16, 3.10), (31.16, 2.87)], notch=[(30.14, -2.9), (30.14, -1.45), (31.16, -1.70), (31.16, -2.9)])      # ... its tongue under the leg; (x, z) = way through the body side
BAY = dict(S=[(30.14, 3.07), (31.16, 3.07), (31.17, 3.30), (30.14, 3.30)],                                     # outer end of the tongue: on the wing's lower skin, moves with the belly door
           P=[(30.14, 3.30), (31.17, 3.30), (31.27, 5.10), (30.14, 5.10)], F=[(30.14, 5.10), (31.27, 5.10), (31.27, 5.62), (30.14, 5.62)])      # plate on the leg, small door at the hinge
WING_ROOT_Y = 2.74                                                                                           # the wing's buried root is cut back to here: the wheels need the room (they reach y 2.66)
BAY_ROOT = [(30.14, WING_ROOT_Y-.2), (31.16, WING_ROOT_Y-.2), (31.16, 3.07), (30.14, 3.07)]
DOOR_T, GAP, HINGE_DROP = .028, .004, .004
A_MAIN, A_FLAP, A_NOSE, A_NUM, A_CTR, A_AFT = 82, 150, 88, 101, 87, 42                                       # opening angles
OPEN, SHUT, MOVE0, MOVE1 = 14, 86, 14, 82                                    # value * 100: doors open by / start closing at; leg starts / ends
EXT0, EXT1 = 82, 98                                                          # the leg is extended below EXT0, at its static length at EXT1


def rot(axis, deg): return Matrix.Rotation(math.radians(deg), 4, axis)
def mir(v): return V((v[0], -v[1], v[2]))
def mir_axis(a): return V((-a[0], a[1], -a[2]))       # same angle, mirrored motion


def fold(H, A, ext, z):
    """leg in the plane y 0: (length, unit vector down the leg, unit vector ahead of it, fold angle) that puts the extended axle at height z, forward"""
    d = (A-H).normalized(); n = (A-H).length; return n, d, V((-d.z, 0, d.x)), math.degrees(math.asin((z-H.z)/(n+ext))+math.acos(d.x))


N_LEN, _nd, _nf, N_UP = fold(NH, NA, N_EXT, N_STOW_Z); C_LEN, _cd, _cf, C_UP = fold(CH, CA, C_EXT, C_STOW_Z)
_md = V((0, 0, -1)); _mf = XX; M_LEN = MH.z-MB.z
STOW2DOWN = Matrix.Translation(MH) @ Matrix.Rotation(math.radians(M_UP), 4, M_AX) @ Matrix.Translation(-MH)


# ------------------------------------------------------------------ skins: the real modules, or stand-ins from layout.py until they exist
def standin_body():
    """plain body plus the wing-to-body fairing: only for building this family alone"""
    b = R.new(); n = 128; rg = []; S = L.BELLY_FAIRING['section']; xs = [.4, .7, 1, 1.5, 2, 2.5, 3, 4, 5, 6, 7, 8, 9, 10, 12, 14, 16, 18, 19.6, 20.5, 21.5, 22.7, 24, 25.5, 27, 28.5, 30, 31.5, 33, 34.5, 36, 37, 38, 39, 40, 42, 44, 46, 48, 50, 51.5]
    def out(a):                                    # radius of the fairing at angle a from straight down; 0 above it
        s, c = abs(math.sin(a)), math.cos(a); best = 0
        for (y0, z0), (y1, z1) in zip(S, S[1:]):
            d = (y1-y0)*c+(z1-z0)*s
            if abs(d) > 1e-9:
                t = -(y0*c+z0*s)/d
                if -1e-6 <= t <= 1+1e-6: best = max(best, (y0+(y1-y0)*t)*s-(z0+(z1-z0)*t)*c)
        return best
    for x in xs:
        g = [V(p) for p in R.xring(X(x), L.body_half_width(x), *L.body_z(x), L.body_z_wide(x), count=n)]; k = max(0, min(1, (x-19.6)/4.4, (40-x)/4))
        for p in g:
            r = math.hypot(p.y, p.z); q = out(math.atan2(p.y, -p.z)) if k else 0
            if q > r: q = r+(q-r)*k; p.y, p.z = p.y*q/r, p.z*q/r
        rg.append(g)
    R.loft(b, rg); return b


def _planform(): return R.Planform([(r['y'], X(r['x_le']), X(r['x_te']), r['z_qc']+L.flex_z(r['y']), r['twist_deg'], r['t_over_c']) for r in L.WING_PLANFORM], te=.015)


def _module(name, *need):
    if '--standin' in sys.argv: return None
    try: m = __import__(name)
    except ImportError as e:
        if name not in str(e): raise
        return None
    return m if all(hasattr(m, k) for k in need) else None


def body_skin():
    m = _module('part_fuselage', 'skin')
    if m: return m.skin()
    print('GEAR: no part_fuselage.skin(): STAND-IN body'); return standin_body()


def wing_skin():
    """uncut LEFT wing shell, its buried root cut back"""
    m = _module('part_wing', 'shell'); b = m.shell() if m else None
    if not b: print('GEAR: no part_wing.shell(): STAND-IN wing'); b = R.new(); _planform().build(b, n=40)
    trim_root(b); return b


def wing_z(x, y, upper=False):
    m = _module('part_wing', 'wing_surface_z')
    if m: return m.wing_surface_z(x, y, upper)
    P = wing_z.p = getattr(wing_z, 'p', None) or _planform(); a, b = L.wing_x(y); s = P.skin(y, (L.NOSE_X-x-a)/(b-a)); return (s[0] if upper else s[1]).z


# ------------------------------------------------------------------ wells
_belly = lambda f: f.normal.z < -.05 and f.calc_center_median().z < -1.2
_under = lambda f: f.normal.z < -.05


def _facets(bm, planes, accept):
    """Split skin faces under an outline into triangles BEFORE cutting: skin and door stay pieces of the same flat triangles.
    A flat needle left by an earlier cut is merged into its neighbor (it would give the well a rim that touches itself)."""
    bm.normal_update(); f = [f for f in bm.faces if len(f.verts) > 3 and accept(f) and R._clip_area(f, planes) > 1e-9]
    if not f: return
    for q in bmesh.ops.triangulate(bm, faces=f, quad_method='FIXED', ngon_method='BEAUTY')['faces']:
        if q.is_valid and q.calc_area() < 1e-6:
            o = [g for g in max(q.edges, key=lambda e: e.calc_length()).link_faces if g is not q]
            if o: bmesh.utils.face_join([q, o[0]])
    bm.normal_update()


def _pocket(bm, cuts, ceil, bends=()):
    """closed pocket: cuts = [(planes, accept), ...] whose union is one opening; ceil(v.co) -> ceiling z; bends = [(co, no)] planes where the ceiling breaks"""
    for pl, ac in cuts: _facets(bm, pl, ac)
    n = bm.faces.layers.int.get('well') or bm.faces.layers.int.new('well')
    for f in bm.faces: f[n] = 0
    for pl, ac in cuts:
        for f in R._imprint(bm, pl, ac): f[n] = 1
        n = bm.faces.layers.int.get('well')
    got = [f for f in bm.faces if f[n]]
    for co, no in bends:
        g = list({e for f in got for e in f.edges})+list({v for f in got for v in f.verts})+got
        bmesh.ops.bisect_plane(bm, geom=g, dist=1e-6, plane_co=co, plane_no=no); got = [f for f in bm.faces if f[n]]
    lp = R._loops(R._rim(got))
    if len(lp) != 1: raise R.RlibError('gear well: %d rims' % len(lp))
    # ceiling vertices only at the corners of the opening and at the bends: walls are plain n-gons, no needle triangles
    rim = lp[0]; m = len(rim); B = bends[0] if bends else None; s = lambda v: (v.co-V(B[0])).dot(V(B[1])) if B else 0.
    def nxt(i, st):                                    # next rim vertex that is not straight above or below
        j = i+st
        while (rim[j % m].co-rim[i].co).xy.length < 1e-5 and j % m != i: j += st
        return rim[j % m].co
    top_of = lambda i: all(rim[i].co.z >= rim[j % m].co.z for j in (i-1, i+1) if (rim[j % m].co-rim[i].co).xy.length < 1e-5)      # of a vertical stretch only the upper end
    crn = [i for i in range(m) if top_of(i) and (rim[i].co-nxt(i, -1)).xy.angle((nxt(i, 1)-rim[i].co).xy) > .3]
    keep = sorted(set(crn) | ({i for i in range(m) if abs(s(rim[i])) < 1e-4} if B else set())); top = []; F = []
    for i in keep:
        q = ceil(rim[i].co); w = next((v for v in top if (v.co-q).length < .004), None); top.append(w or bm.verts.new(q))
    bmesh.ops.delete(bm, geom=got, context='FACES')
    for sg in ((1, -1) if B else (0,)): R._face(bm, [t for i, t in zip(keep, top) if s(rim[i])*sg > -1e-4], F)
    for k in range(len(keep)):
        i, e = keep[k], keep[(k+1) % len(keep)]; a, b = top[k], top[(k+1) % len(keep)]; ch = [rim[(i+n) % m] for n in range((e-i) % m+1)]; R._face(bm, ch+[b, a], F); R._flag(bm, a, b, True, True)
        for p, q in zip(ch, ch[1:]): R._flag(bm, p, q, True, True)
        if i in crn: R._flag(bm, rim[i], a, True, True)
    bm.normal_update(); bmesh.ops.triangulate(bm, faces=[f for f in F if f.is_valid and len(f.verts) > 4], quad_method='BEAUTY', ngon_method='BEAUTY')
    n = bm.faces.layers.int.get('well'); bm.faces.layers.int.remove(n)
    R.fix_outward(bm)


def poly(o, s=1): return [V((X(x), s*y, 0)) for x, y in o]
def rect(x0, x1, a, b): return [V((X(x0), a, 0)), V((X(x0), b, 0)), V((X(x1), b, 0)), V((X(x1), a, 0))]


def cut_wells(bm):
    n, m, c = NWELL, MWELL, CWELL; t = R.bvh(bm)
    def side_y(q):                                     # body half width at this station and height
        h = t.ray_cast(V((q.x, 9*(1 if q.y > 0 else -1), q.z)), V((0, -1 if q.y > 0 else 1, 0)))[0]; return abs(h.y) if h else 9
    _pocket(bm, [(R._prism(rect(n['x0'], n['xm'], -n['y'], n['y']), DN), _belly), (R._prism(rect(n['xm'], n['x1'], -n['ya'], n['ya']), DN), _belly)], lambda q: V((q.x, q.y, n['ceil'])))
    _pocket(bm, [(R._prism(rect(c['x0'], c['x1'], -c['y'], c['y']), DN), _belly)], lambda q: V((q.x, q.y, c['ceil'])))
    for s in (1, -1):
        side = [V((X(x), 0, z)) for x, z in m['notch']]; ac = lambda f, s=s: _belly(f) and f.calc_center_median().y*s > .2
        sd = lambda f, s=s: f.normal.y*s > .3 and f.calc_center_median().y*s > 2.9 and -2.7 < f.calc_center_median().z < -1.0
        def top(q): z = max(m['ceil'], q.z+.01); return V((q.x, math.copysign(min(abs(q.y), side_y(V((q.x, q.y, z)))-.06), q.y), z))
        _pocket(bm, [(R._prism(poly(m['base'], s), DN), ac), (R._prism(poly([(30.14, 2.6), (30.14, 3.3), (31.16, 3.3), (31.16, 2.6)], s), DN), ac), (R._prism(side, V((0, s, 0))), sd)], top)


def trim_root(bm, y=WING_ROOT_Y):
    """cut the buried root of either wing half back to y, closed with a flat face"""
    for s in (1, -1):
        v = [q.co.y*s for q in bm.verts]
        if max(v) < 5 or min(v) > y-.01 or min(v) < -5: continue
        bmesh.ops.bisect_plane(bm, geom=list(bm.verts)+list(bm.edges)+list(bm.faces), dist=1e-6, plane_co=(0, s*y, 0), plane_no=(0, s, 0), clear_inner=True); e = [q for q in bm.edges if q.is_boundary]
        f = bmesh.ops.contextual_create(bm, geom=e)['faces']
        for q in e: q.smooth = False; q.seam = True
        if len(f) != 1: raise R.RlibError('wing root: no closing face')
    R.fix_outward(bm)


def cut_leg_bay(bm):
    """bay for the leg in the underside of the wing (either half), its ceiling 30 mm under the upper skin; the buried root end is opened too"""
    trim_root(bm); ys = [v.co.y for v in bm.verts]
    for s in (1, -1):
        if max(s*y for y in ys) < 5: continue
        low = lambda f, s=s: f.normal.z < -.05 and (lambda c: c.y*s > 0 and c.z < wing_z(c.x, abs(c.y))+.05)(f.calc_center_median())      # not the roof of the flap slot
        end = lambda f, s=s: f.normal.y*s < -.9 and f.calc_center_median().y*s < WING_ROOT_Y+.05
        side = [V((X(x), 0, z)) for x, z in ((30.14, -3), (30.14, wing_z(X(30.14), WING_ROOT_Y, True)-.05), (31.16, wing_z(X(31.16), WING_ROOT_Y, True)-.05), (31.16, -3))]
        _pocket(bm, [(R._prism(poly(o, s), DN), low) for o in [*BAY.values(), BAY_ROOT]]+[(R._prism(side, V((0, -s, 0))), end)],
                lambda c: V((c.x, math.copysign(max(abs(c.y), WING_ROOT_Y+.04), c.y), wing_z(c.x, abs(c.y), True)-(.060 if abs(c.y) < 3.2 else .045))))      # lower at the root: the upper skin has a kink at y 3.01 and the ceiling is one flat facet


def body_cutters(): return [cut_wells]
def wing_cutters(): return [cut_leg_bay]


# ------------------------------------------------------------------ small shapes (all closed)
def bar(b, p, q, w, t, up, w1=None, t1=None):
    """tapered flat link p -> q: w across, t along `up`"""
    R.sweep(b, [V(p), V(q)], R.rounded_poly([(-.5, -.5), (.5, -.5), (.5, .5), (-.5, .5)], .16, 1), up=up, scale=[(w, t), (w1 or w, t1 or t)])


def pin(b, c, ax, h, r, seg=6):
    R.revolve(b, [(-h, 0), (-h, r), (h, r), (h, 0)], seg, c, V(ax).normalized())


def turned(b, o, d, prof, seg=16): R.revolve(b, [(prof[0][0], 0)]+prof+[(prof[-1][0], 0)], seg, o, V(d).normalized())


def tire(b, c, r, w, rim, seg):
    """five points per side: bead, two on the sidewall, shoulder, edge of the flat tread; the tread is exactly on the radius"""
    h = w/2; H = r-rim; s = [(-h*.70, rim), (-h*.98, rim+.34*H), (-h*.98, rim+.66*H), (-h*.86, rim+.90*H), (-h*.60, r)]
    R.revolve(b, s+[(-a, q) for a, q in s[::-1]], seg, c, YY, closed=True, sharp_deg=60, seam_deg=200)


def wheel_hub(b, c, rim, w, out, seg=16, cap=.07):
    """wheel: bright flange, flat dish, hub with a cap; out = +-1 outboard face"""
    h = w/2; p = [(-h*.55, 0), (-h*.72, rim*1.03), (h*.72, rim*1.03), (h*.78, rim*.93), (h*.46, rim*.80), (h*.40, rim*.46), (h*.62, cap*1.15), (h*.72, cap*.8), (h*.72, 0)]
    R.revolve(b, p, seg, c, YY*out, sharp_deg=28)


def grow(b, f):
    """run f(tmp) on a new bmesh and join it"""
    t = R.new(); f(t); R.join(b, t)


# ------------------------------------------------------------------ linkages
class Brace:
    """Folding stay: B0 = lug on the leg (gear down), A = body anchor; pins parallel to the hinge axis. Straight when down, folded flat when up."""
    def __init__(s, H, axis, up, B0, A, side, flat=.998, long_low=True):
        a = V(axis).normalized(); A = V(A); A += a*((V(B0)-A).dot(a)); s.H, s.a, s.up, s.B0, s.A = V(H), a, up, V(B0), A
        D = (s.B(1)-A).length*1.0004; d = (s.B(0)-A).length*flat; k = 1 if long_low else -1; s.l1, s.l2 = (D-k*d)/2, (D+k*d)/2; s.side = side
        s.K0 = s.K(1); s.keys = []; pa = pb = 0
        for i in range(20, -1, -1):
            t = i/20; al = s._ang(s.K0-A, s.K(t)-A, pa); be = s._ang(s.K0-s.B0, s.K(t)-s.B(t), pb); pa, pb = al, be; s.keys.append((t, al, be-s.th(t)))
        s.keys.reverse()

    def th(s, t): return s.up*(1-t)
    def B(s, t): return s.H+rot(s.a, s.th(t)) @ (s.B0-s.H)

    def K(s, t):
        B = s.B(t); v = B-s.A; d = v.length; e = v/d; x = (s.l1**2-s.l2**2+d*d)/(2*d); return s.A+e*x+s.a.cross(e)*(s.side*math.sqrt(max(s.l1**2-x*x, 0)))

    def _ang(s, u, v, near):
        g = math.degrees(math.atan2(s.a.dot(u.cross(v)), u.dot(v))); return g+360*round((near-g)/360)


def brace_links(br, w, t):
    """(upper, lower) link bmeshes, gear down"""
    A, K, B, a = br.A, br.K0, br.B0, br.a; n = (K-A).cross(a).normalized(); u, l = R.new(), R.new()
    bar(u, A, K, w, t, n, w*.86, t*1.1); pin(u, A, a, w*.70, t*.72); pin(u, K, a, w*.62, t*.70)
    m = K.lerp(B, .5); bar(l, K, m, w*.62, t*.8, n, w*.5, t*.95); bar(l, m-(m-K)*.02, B, w*.5, t*.95, n, w*.62, t*.8); pin(l, B, a, w*.60, t*.66); return u, l


class Scissor:
    """Torque links U - K - l0 of equal length; U fixed, l0 slides along `up`. ang(s) = turn (deg) of the upper / lower link about n against slide 0"""
    def __init__(s, U, l0, up, side, l):
        s.U, s.L0, s.up, s.l = V(U), V(l0), V(up).normalized(), l; s.n = s.up.cross(V(side)).normalized(); s.side = V(side); s.K0 = s.K(0)

    def K(s, t):
        v = s.L0+s.up*t-s.U; d = v.length
        if d >= 2*s.l: raise R.RlibError(f'torque links too short: {d:.3f} m apart, links 2 x {s.l}')
        h = v.cross(s.n).normalized(); h = h if h.dot(s.side) > 0 else -h; return s.U+v/2+h*math.sqrt(s.l**2-d*d/4)

    def ang(s, t):
        g = lambda u, v: math.degrees(math.atan2(s.n.dot(u.cross(v)), u.dot(v))); k = s.K(t); return g(s.K0-s.U, k-s.U), g(s.K0-s.L0, k-s.L0-s.up*t)

    def link(s, b, low, w, t):
        """fork-shaped link, tapered to the knee"""
        p, q = (s.L0 if low else s.U), s.K0; d = (q-p).normalized(); f = d.cross(s.n)
        for k in (1, -1): bar(b, p+s.n*k*w*.38, q+s.n*k*w*.13, w*.20, t, f, w*.20, t*.75)
        bar(b, p.lerp(q, .42)-s.n*w*.34, p.lerp(q, .42)+s.n*w*.34, t*.7, t*.6, f); pin(b, p, s.n, w*.56, t*.62); pin(b, q, s.n, w*(.25 if low else .30), t*.52)


# ------------------------------------------------------------------ nose leg (world, gear down, static ground pose)
def NP(s, f=0, y=0): return NH+_nd*s+_nf*f+YY*y         # s down the leg from the hinge, f forward
N_LINK = Scissor(NP(1.56, -.12), NP(N_LEN-.16, -.10), -_nd, -_nf, .52)
N_BRACE = Brace(NH, YY, -N_UP, NP(1.32, .16), V((X(7.22), 0, -1.95)), 1)


def nose_leg():
    """(leg, strut, tires); strut slides. Seen on 87-0119_a, front_spangdahlem, tail_79-1951_a: wide casting, two big landing lights high up, one brace in front,
    two long steering cylinders pointing forward over a thick collar, bright piston, tow bar in front of the axle, torque links behind"""
    b, st, t = R.new(), R.new(), R.new(); l = N_LEN; tw = G['nose_wheel_spacing']/2; d, f = _nd, _nf
    turned(b, NP(0), d, [(-.10, .085), (.30, .10), (.95, .125), (1.42, .125), (1.44, .165), (1.64, .165), (1.66, .125), (1.70, .115)], 16)
    R.revolve(b, [(-.46, 0), (-.46, .060), (.46, .060), (.46, 0)], 12, NH, YY)                 # hinge barrel
    for s in (1, -1):
        bar(b, NP(0, 0, s*.36), NP(1.02, 0, s*.07), .12, .13, f, .09, .10)                    # arms of the casting
        turned(b, NP(.70, .12, s*.205), f, [(-.14, .05), (-.06, .088), (.07, .100), (.095, .100), (.085, .088), (.098, .04)], 12); bar(b, NP(.70, .04, s*.04), NP(.70, .04, s*.21), .08, .07, d)      # landing light
        turned(b, NP(1.57, -.10, s*.195), f, [(0, .070), (.40, .070), (.41, .082), (.46, .082), (.47, .036), (.72, .036), (.73, .050), (.79, .050)], 8)          # steering cylinder
        bar(b, NP(1.55, 0, s*.10), NP(1.55, 0, s*.24), .16, .13, d)
        R.tube(b, [NP(.50, -.12, s*.10), NP(1.05, -.155, s*.10), NP(1.45, -.19, s*.09)], .013, 4)
    bar(b, NP(1.30, .02), N_BRACE.B0, .15, .13, d); pin(b, N_BRACE.B0, YY, .075, .058, 8)
    bar(b, NP(1.56, -.04), N_LINK.U, .15, .10, d)
    turned(st, NP(l-1.16), d, [(0, .100), (.92, .100), (.94, .112), (1.24, .118), (1.28, .07)], 14)      # piston, axle block
    R.revolve(st, [(-tw-.14, 0), (-tw-.14, .05), (tw+.14, .05), (tw+.14, 0)], 10, NA, YY)
    pin(st, NP(l-.03, .15), YY, .115, .028, 8)                                                  # tow bar
    for s in (1, -1): bar(st, NP(l-.03, .04, s*.085), NP(l-.03, .16, s*.085), .035, .07, d)
    bar(st, NP(l-.16, -.04), N_LINK.L0, .15, .08, d)
    for s in (1, -1): c = NA+YY*(s*tw); tire(t, c, NTR, NTW, .215, 20); wheel_hub(st, c, .215, NTW, s, 12, .06)
    return b, st, t


# ------------------------------------------------------------------ left wing leg (world, gear down, static ground pose)
AX = G['main_axle_spacing']/2; TW = G['main_wheel_spacing']/2
def MP(s, f=0, o=0): return MH+_md*s+_mf*f+YY*o         # s down the leg from the hinge, f forward, o outboard
M_BRACE = Brace(MH, M_AX, -M_UP, MP(1.20, .30, -.205), V((X(30.27), 2.90, -1.75)), -1, flat=.998, long_low=False)      # line and elbow from front_spangdahlem [photo +-.1]
M_LINK = Scissor(MP(2.28, -.20), MP(M_LEN-.14, -.18), -_md, -_mf, .53)


def brakes(b, c, s, tw, n=8): turned(b, c, YY*s, [(tw-.42, .13), (tw-.40, .23), (tw-.24, .23), (tw-.10, .20)], n)


def main_leg():
    """(leg, strut, bogie, tires); strut slides"""
    b, st, bo, t = (R.new() for _ in range(4)); l = M_LEN; d, f = _md, _mf
    turned(b, MP(0), d, [(-.10, .08), (.05, .11), (.45, .165), (1.86, .172), (1.89, .186), (2.10, .188), (2.36, .182), (2.40, .160)], 18)
    R.revolve(b, [(-.56, 0), (-.56, .078), (.36, .078), (.36, 0)], 10, MH, M_AX)           # hinge barrel, fore and aft
    bar(b, MP(-.06, -.46), MP(1.42, -.12), .11, .11, YY, .14, .14)                              # fixed drag strut behind the leg
    bar(b, MP(1.20, .04, -.04), M_BRACE.B0, .20, .13, d); pin(b, M_BRACE.B0, M_AX, .085, .075, 8)      # side brace lug
    bar(b, MP(2.28, -.08), M_LINK.U, .20, .13, d)
    turned(b, MP(.60, -.20, -.10), d, [(0, .06), (.42, .06), (.43, .035), (.86, .035), (.87, .055), (.96, .055)], 8)      # actuator with the bright rod (main_gear_strut.jpg)
    for y, q in ((.12, .15), (.05, .19), (-.03, .19)): R.tube(b, [MP(.45, q-.02, y), MP(1.70, q+.02, y), MP(2.05, q+.05, y*1.1), MP(2.36, q+.05, y*1.1)], .016, 4)       # brake lines down the front
    # sliding part
    turned(st, MP(l-1.02), d, [(0, .146), (.78, .146), (.80, .165), (.93, .170), (1.02, .12)], 16)
    for s in (1, -1): bar(st, MP(l-.20, 0, s*.09), MP(l+.06, 0, s*.140), .08, .32, YY.cross(d), .055, .25)
    pin(st, MP(l), YY, .18, .085, 12); bar(st, MP(l-.14, -.06), M_LINK.L0, .20, .10, d)
    for s in (1, -1): R.tube(st, [MP(l-.50, .19, s*.05), MP(l-.42, .33, s*.06), MP(l-.24, .38, s*.07), MP(l-.10, .30, s*.08)], .018, 4)      # hose loop ahead of the piston (takeoff_left_2024a)
    # bogie beam, axles, wheels, brakes
    B = MB; R.sweep(bo, [B+XX*x for x in (AX+.12, AX-.14, .20, -.20, -AX+.14, -AX-.12)], R.rounded_poly([(-.5, -.5), (.5, -.5), (.5, .5), (-.5, .5)], .22, 1), up=UPZ,
                         scale=[(.18, .18), (.21, .24), (.22, .28), (.22, .28), (.21, .24), (.18, .18)])
    for x in (AX, -AX):
        c = B+XX*x; R.revolve(bo, [(-TW-.02, 0), (-TW-.02, .08), (TW+.02, .08), (TW+.02, 0)], 8, c, YY)
        for s in (1, -1):
            w = c+YY*(s*TW); tire(t, w, MTR, MTW, .305, 22); wheel_hub(bo, w, .305, MTW, s, 12, .085); brakes(bo, c, s, TW)
            bar(bo, c+V((-.03 if x > 0 else .03, s*.24, -.18)), B+V((.09 if x > 0 else -.09, s*.17, -.21)), .05, .05, UPZ)      # brake rod
    return b, st, bo, t


# ------------------------------------------------------------------ center leg (world, gear down, static ground pose)
def CP(s, f=0, y=0): return CH+_cd*s+_cf*f+YY*y
C_LINK = Scissor(CP(1.30, -.13), CP(C_LEN-.17, -.12), -_cd, -_cf, .46)


def center_leg():
    """(leg with its V of side braces, strut, tires). The braces end on the hinge line, so leg and braces turn as one (87-0119_a, front_heavy_gear)"""
    b, st, t = R.new(), R.new(), R.new(); l = C_LEN; d, f = _cd, _cf; tw = G['center_wheel_spacing']/2
    turned(b, CP(0), d, [(-.10, .09), (.10, .118), (1.02, .118), (1.04, .135), (1.20, .135), (1.22, .118), (1.36, .125), (1.42, .118), (1.44, .095)], 14)
    R.revolve(b, [(-.815, 0), (-.815, .070), (.815, .070), (.815, 0)], 10, CH, YY)
    for s in (1, -1):
        bar(b, CP(0, 0, s*.755), CP(1.12, 0, s*.06), .17, .14, f, .14, .13)
        bar(b, CP(.46, 0, s*.06), CP(.40, 0, s*.50), .05, .05, f)                              # tie from the leg to the brace
        R.tube(b, [CP(.30, .13, s*.05), CP(1.10, .15, s*.06), CP(1.40, .15, s*.06)], .014, 4)
    bar(b, CP(1.30, -.05), C_LINK.U, .15, .10, d)
    turned(st, CP(l-1.04), d, [(0, .092), (.78, .092), (.80, .120), (1.12, .130), (1.16, .09)], 14)
    R.revolve(st, [(-tw-.02, 0), (-tw-.02, .08), (tw+.02, .08), (tw+.02, 0)], 10, CA, YY); bar(st, CP(l-.17, -.04), C_LINK.L0, .15, .09, d)
    for s in (1, -1): c = CA+YY*(s*tw); tire(t, c, MTR, MTW, .305, 22); wheel_hub(st, c, .305, MTW, s, 12, .085); turned(st, CA, YY*s, [(.13, .13), (.15, .23), (tw-.10, .22)], 8)
    return b, st, t


# ------------------------------------------------------------------ rig
PENDING = []


def frame(o, axis):
    y = V(axis).normalized(); x = V((1, 0, 0)); x = (x-y*x.dot(y)); x = x if x.length > .1 else V((0, 0, 1))-y*y.z; x.normalize()
    M = Matrix((x, y, x.cross(y))).transposed().to_4x4(); M.translation = o; return M


def _empty(name, parent, basis):
    if name in bpy.data.objects: raise R.RlibError(f'{name} exists already')
    o = bpy.data.objects.new(name, None); bpy.context.scene.collection.objects.link(o); o.empty_display_size = .3; o.rotation_mode = 'XYZ'
    o.parent = parent; o.matrix_basis = basis; return o


def _fcurves(ad):
    if hasattr(ad.action, 'fcurves'): return list(ad.action.fcurves)
    from bpy_extras import anim_utils
    cb = anim_utils.action_get_channelbag_for_slot(ad.action, ad.action_slot); return list(cb.fcurves) if cb else []


def pivot(tag, arg, act, M, keys, parent=None, ch='rot'):
    """animated empty kc10_<tag> turning about (ch 'loc': sliding along) its local Y; M = world frame in the modeled pose; keys = [(frame, deg or m)]"""
    bpy.context.view_layer.update(); B = parent.matrix_world.inverted() @ M if parent else M.copy(); nm = 'kc10_'+tag
    if max(abs(B[i][j]-(i == j)) for i in range(3) for j in range(3)) > 1e-7: parent = _empty(nm+'_frame', parent, B); B = Matrix()
    if ch == 'loc' and B.translation.length > 1e-9: parent = _empty(nm+'_frame', parent, B); B = Matrix()
    o = _empty(nm, parent, Matrix.Translation(B.translation)); PENDING.append((o, arg, act, keys, ch)); bpy.context.view_layer.update(); return o


def key_all():
    """Keys go in only when every mesh hangs on its pivot: an update with keys present would pose the pivots at the scene's frame."""
    while PENDING:
        o, arg, act, keys, ch = PENDING.pop(0); o.animation_data_create(); base = o.location.copy()
        for f, a in keys:
            if ch == 'rot': o.rotation_euler = (0, math.radians(a), 0); o.keyframe_insert(data_path='rotation_euler', frame=f)
            else: o.location = (base.x, base.y+a, base.z); o.keyframe_insert(data_path='location', frame=f)
        n = f'{arg}_{act}'; o.animation_data.action.name = n
        if o.animation_data.action.name != n: raise R.RlibError(f'action name {n} taken')
        for c in _fcurves(o.animation_data):
            for k in c.keyframe_points: k.interpolation = 'LINEAR'
    bpy.context.scene.frame_set(200)


def _obj(name, b, mat, piv, deg=40): return R.make_object('kc10_gear_'+name, b, mat, parent=piv, pivot=piv.matrix_world.copy() if piv else None, sharp_deg=deg)


def cell(name, piv, lo, hi):
    """collision box, world corners lo / hi, vertices in the pivot's space"""
    I = piv.matrix_world.inverted(); b = R.new(); vs = [b.verts.new(I @ V((x, y, z))) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
    for f in ((0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)): b.faces.new([vs[i] for i in f])
    bmesh.ops.triangulate(b, faces=list(b.faces)); R.fix_outward(b); me = bpy.data.meshes.new(name); b.to_mesh(me); b.free()
    o = bpy.data.objects.new(name, me); bpy.context.scene.collection.objects.link(o); o.parent = piv; o.display_type = 'WIRE'; o.hide_render = True
    if hasattr(o, 'EDMProps'): o.EDMProps.SPECIAL_TYPE = 'COLLISION_SHELL'
    else: o['EDMProps'] = {'SPECIAL_TYPE': 4}
    if o.name != name or me.name != name: raise R.RlibError(f'{name} exists already')
    return o


# ------------------------------------------------------------------ doors
def door(skin, O, hinge, deg, d=DN, ribs=(), bevel=.004):
    """(bmesh, frame matrix, signed opening angle): solid door cut from the uncut skin along d, stiffeners inside. O = outline points; hinge = (p, q) end points
    in plan (x, y), pulled into the outline. ribs = [(p, q, width, height, n)] in plan"""
    O = [V(p) for p in O]; src = skin.copy(); pl = R._prism(O, d); _facets(src, pl, lambda f: f.normal.dot(d) > .05); b, _ = R.cut_door(src, O, d, DOOR_T, GAP, bevel=bevel); src.free(); t = R.bvh(skin)
    iv = {v for v in b.verts if t.find_nearest(v.co)[3] > .008}      # the inner skin does not need all the outer face's cuts
    bmesh.ops.dissolve_limit(b, angle_limit=math.radians(3.0), use_dissolve_boundaries=False, verts=list(iv), edges=[e for e in b.edges if e.verts[0] in iv and e.verts[1] in iv], delimit={'SHARP'}); b.normal_update()
    c = sum(O, V())/len(O); hit = lambda p: t.ray_cast(V((p[0], p[1], -9)), UPZ)[:2]; inn = lambda p, up: (lambda h: h[0]-h[1]*up)(hit(p))
    for p, q, w, h, n in ribs:
        p, q = V((*p, 0)), V((*q, 0)); pts = [inn(p.lerp(q, i/n), DOOR_T+h*.32) for i in range(n+1)]; nr = -hit(p.lerp(q, .5))[1]
        R.sweep(b, pts, [(-.5, -.65), (.5, -.65), (.36, .55), (-.36, .55)], up=nr, scale=[(w, h)]*(n+1))
    h = [V((*p, 0)) for p in hinge]; hc = (h[0]+h[1])/2; iv = V((c.x, c.y, 0))-hc; ax = (h[1]-h[0]).normalized(); iv = (iv-ax*iv.dot(ax)).normalized(); N = 24
    P = [hit(h[0].lerp(h[1], .002+.996*k/N)+iv*(GAP+.002))[0] for k in range(N+1)]; a = (P[-1]-P[0]).normalized()
    n = hit(hc+iv*.02)[1]; n = (n-a*n.dot(a)).normalized(); sag = max((p-P[0]).dot(n) for p in P)
    M = frame(P[0]+n*(max(sag, 0)+HINGE_DROP), a); g = M.inverted() @ hit(c)[0]; sg = min((1, -1), key=lambda s: (M @ (rot('Y', s*20) @ g)).z); return b, M, sg*deg


def keys(*a): return [(0, a[0][1])]+[(100+f, v) for f, v in a]
def door_keys(a): return keys((0, 0), (OPEN, a), (SHUT+(100-SHUT)*0, a), (100, 0))
def leg_keys(a): return keys((0, a), (MOVE0, a), (MOVE1, 0), (100, 0))
def ext_keys(f): return keys((0, f(1)), (EXT0, f(1)), *[(EXT0+(EXT1-EXT0)*k/6, f(1-k/6)) for k in range(1, 7)], (100, f(0)))


# ------------------------------------------------------------------ build
def build(mat, ctx=None):
    out = []; add = lambda *a, **k: out.append(_obj(*a, **k)) or out[-1]; skin, wing = body_skin(), wing_skin()
    fr = lambda ks, j: keys((0, ks[0][j]), *[(MOVE0+(MOVE1-MOVE0)*k[0], k[j]) for k in ks], (100, ks[-1][j]))
    stay = lambda a: keys((0, 0), (OPEN, a), (100, a))                # doors that stay open with the gear down
    def braces(tag, arg, br, piv, w, t, mirror=False):
        u, l = brace_links(br, w, t); a, A, B = br.a, br.A, br.B0
        if mirror: um, lm = R.mirrored(u), R.mirrored(l); u.free(); l.free(); u, l, a, A, B = um, lm, mir_axis(a), mir(A), mir(B)
        add(f'brace{tag}_up', u, mat, pivot(f'gearbraceA_{tag}', arg, f'gear_braceA{tag}', frame(A, a), fr(br.keys, 1)))
        add(f'brace{tag}_low', l, mat, pivot(f'gearbraceB_{tag}', arg, f'gear_braceB{tag}', frame(B, a), fr(br.keys, 2), piv))
    def links(tag, arg, sc, K, ext, p, q, m, ax):
        for j, (o, par, nm) in enumerate(((sc.U, p, 'up'), (sc.L0, q, 'low'))):
            add(f'link{tag}_{nm}', K[j], mat, pivot(f'gearlink{"AB"[j]}_{tag}', arg, f'gear_link{"AB"[j]}{tag}', frame(m(o), ax(sc.n)), ext_keys(lambda u: sc.ang(-ext*u)[j]), par))
    def swing_leg(tag, arg, H, A, up, d, ext, parts, sc, w, t):       # nose and center: fold forward in the plane y 0
        p = pivot('gearpivot_'+tag, arg, 'gear_'+tag, Matrix.Translation(H), leg_keys(-up)); b, st, ti = parts; add('leg'+tag, b, mat, p)
        q = pivot('gearstrut_'+tag, arg, 'gear_strut'+tag, frame(A, -d), ext_keys(lambda u: -ext*u), p, 'loc'); add('strut'+tag, st, mat, q); add(f'tire{tag}_dark', ti, mat, q, 60)
        K = [R.new(), R.new()]; sc.link(K[0], 0, w, t); sc.link(K[1], 1, w, t); links(tag, arg, sc, K, ext, p, q, V, V); return p
    pN = swing_leg('N', 0, NH, NA, N_UP, _nd, N_EXT, nose_leg(), N_LINK, .17, .045); braces('N', 0, N_BRACE, pN, .13, .11)
    cell('FRONT_GEAR_BOX', pN, (NA.x-.46, -.50, L.GROUND_Z_NOSE+.10), (NA.x+.46, .50, NH.z-.55))
    pC = swing_leg('C', 5, CH, CA, C_UP, _cd, C_EXT, center_leg(), C_LINK, .17, .050)
    cell('CENTER_GEAR_BOX', pC, (CA.x-.60, -.72, L.GROUND_Z_MAIN+.10), (CA.x+.60, .72, CH.z-.50))
    # wing legs
    for s, arg in (('L', 5), ('R', 3)):
        lft = s == 'L'; sg = 1 if lft else -1; m = V if lft else mir; ax = (lambda a: V(a)) if lft else mir_axis; P = list(main_leg()); K = [R.new(), R.new()]; M_LINK.link(K[0], 0, .20, .065); M_LINK.link(K[1], 1, .20, .065); P += K
        # the plate on the leg: cut from the wing's lower skin where the leg stows, turned down with the leg
        rb = [((X(30.20), y), (X(31.10+.050*(y-3.3)), y), .05, .035, 1) for y in (3.36, 4.2, 5.04)]+[((X(30.19), 3.36), (X(30.19), 5.04), .05, .035, 2), ((X(31.12), 3.36), (X(31.205), 5.04), .05, .035, 2)]
        pl, _, _ = door(wing, poly(BAY['P']), ((X(30.14), 5.10), (X(31.27), 5.10)), 0, ribs=rb, bevel=.002); zi = lambda p: wing_z(p.x, p.y)+DOOR_T+.004
        for q in (.45, 1.10, 1.80):                        # brackets from the leg to the plate, built stowed
            for x in (.16, -.16): c = STOW2DOWN.inverted() @ MP(q, x*.6); e = V((c.x+x*.7, c.y, 0)); e.z = zi(e); bar(pl, c+(e-c)*.25, e+UPZ*-.008, .05, .09, XX)
        R.transform(pl, STOW2DOWN); P.append(pl)
        if not lft:
            for i, q in enumerate(P): P[i] = R.mirrored(q); q.free()
        p = pivot(f'gearpivot_{s}', arg, f'gear_{s}', frame(m(MH), ax(M_AX)), leg_keys(-M_UP)); add('leg'+s, P[0], mat, p); add('legdoor'+s, P[6], mat, p)
        q = pivot(f'gearstrut_{s}', arg, f'gear_strut{s}', frame(m(MB), -_md), ext_keys(lambda u: -M_EXT*u), p, 'loc'); add('strut'+s, P[1], mat, q); add('bogie'+s, P[2], mat, q); add(f'tire{s}_dark', P[3], mat, q, 60)
        links(s, arg, M_LINK, P[4:6], M_EXT, p, q, m, ax); braces(s, arg, M_BRACE, p, .13, .12, not lft)
        a, c = sorted((m(MB-YY*.92).y, m(MB+YY*.92).y)); cell({'L': 'LEFT_GEAR_BOX', 'R': 'RIGHT_GEAR_BOX'}[s], p, (MB.x-1.42, a, L.GROUND_Z_MAIN+.10), (MB.x+1.42, c, MH.z-.90))
        # small door over the hinge: stays open, lies back under the wing
        b, M, a = door(wing, poly(BAY['F']), ((X(30.14), 5.62), (X(31.27), 5.62)), A_FLAP)
        if not lft: e = R.mirrored(b); b.free(); b = e; M = frame(mir(M.translation), mir_axis(M.to_3x3().col[1]))
        add('doorF'+s, b, mat, pivot(f'geardoor_F{s}', arg, f'door_F{s}', M, stay(a)))
        # belly door: main panel, tongue under the leg, end of the tongue on the wing
        n = MWELL; yy = lambda v: sg*v; hg = ((X(29.03), yy(n['y0'])), (X(32.25), yy(n['y0'])))
        rb = [((X(x), yy(1.26)), (X(x), yy(y1)), .10, .028, 5) for x, y1 in ((29.10, 2.80), (30.60, 2.80), (32.17, 2.42))]+[((X(29.15), yy(v)), (X(32.12), yy(v)), .08, .028, 1) for v in (1.26, 1.80)]
        b, M, a = door(skin, poly(n['base'], sg), hg, A_MAIN, ribs=rb, bevel=.002); q, _, _ = door(skin, poly(n['tab'], sg), ((X(30.14), yy(2.87)), (X(31.16), yy(2.87))), 0, bevel=.002); R.join(b, q)
        q, _, _ = door(wing, poly(BAY['S']), ((X(30.14), 3.30), (X(31.17), 3.30)), 0, bevel=.002)
        if not lft: e = R.mirrored(q); q.free(); q = e
        R.join(b, q); o = add('doorM'+s, b, mat, pivot('geardoor_M'+s, arg, 'door_M'+s, M, door_keys(a))); R.normals_from(o, skin)
        # nose and center: long front pair (open only while the leg moves), short pair around the leg (stays open)
        for k, n, x0, x1, y0, dg, tr, rx in (('N', NWELL, NWELL['x0'], NWELL['xm'], NWELL['y'], A_NOSE, True, (.03, .35, .67, .97)), ('NA', NWELL, NWELL['xm'], NWELL['x1'], NWELL['ya'], A_NUM, False, (.07, .5, .93)),
                                             ('C', CWELL, CWELL['x0'], CWELL['xm'], CWELL['y'], A_CTR, True, (.03, .35, .67, .97)), ('CA', CWELL, CWELL['xm'], CWELL['x1'], CWELL['y'], A_AFT, False, (.07, .5, .93))):
            x = lambda f: X(x0+(x1-x0)*f); y = lambda f: sg*y0*(1-f); rb = [((x(f), y(.10)), (x(f), y(.92)), .05, .026, 2) for f in rx]
            b, M, a = door(skin, [V((x(0), y(0), 0)), V((x(1), y(0), 0)), V((x(1), y(1), 0)), V((x(0), y(1), 0))], ((x(0), y(0)), (x(1), y(0))), dg, ribs=rb, bevel=.004 if k == 'N' else .008); av = 0 if k[0] == 'N' else 5
            o = add('door'+k+s, b, mat, pivot(f'geardoor_{k}{s}', av, f'door_{k}{s}', M, door_keys(a) if tr else stay(a))); R.normals_from(o, skin)
    skin.free(); wing.free(); key_all(); return out


# ------------------------------------------------------------------ checks
POSER = []


def posed(v):
    if not POSER:
        for o in bpy.data.objects:
            ad = o.animation_data
            if ad and ad.action and o.name.startswith('kc10_gear'): POSER.append((o, [(c.data_path, c.array_index, c) for c in _fcurves(ad)])); ad.action = None
    for o, fc in POSER:
        for path, i, c in fc: getattr(o, path)[i] = c.evaluate(100+100*v)
    bpy.context.view_layer.update()


def world_bm(o): b = R.new(); b.from_mesh(o.data); b.transform(o.matrix_world); b.normal_update(); return b


def tree(o): b = world_bm(o); t = R.bvh(b); b.free(); return t


def check(poses=None):
    """wheel contact, stowed clearance, flush doors, swing collisions; prints, returns the number of failures"""
    bad = 0; sk, wg = body_skin(), wing_skin(); wm = R.mirrored(wg); ts, tw, tm = R.bvh(sk), R.bvh(wg), R.bvh(wm); bo = sk.copy(); cut_wells(bo); tb = R.bvh(bo); wc = wg.copy(); cut_leg_bay(wc); wr = R.mirrored(wc); tl, tr = R.bvh(wc), R.bvh(wr); D = bpy.data.objects
    def say(ok, s): nonlocal bad; bad += not ok; print(('PASS ' if ok else 'FAIL ')+s)
    def crossings(b, t):                               # faces that pass through each other without sharing a corner
        b.faces.ensure_lookup_table(); at = lambda f: {tuple(round(c, 4) for c in v.co) for v in f.verts}
        return [(i, j) for i, j in t.overlap(t) if i < j and not at(b.faces[i]) & at(b.faces[j])]
    for n, a0, t0, a1, t1 in (('body', sk, ts, bo, tb), ('wing', wg, tw, wc, tl)):
        k0, k1 = len(crossings(a0, t0)), crossings(a1, t1); w = [tuple(round(c, 2) for c in a1.faces[i].calc_center_median()) for i, _ in k1[:4]]
        say(len(k1) <= k0, f'{n}: wells cut through no other face ({k0} face crossings before the cut, {len(k1)} after) {w if len(k1) > k0 else ""}')
    for o in [D[n] for n in ('kc10_wing_panelL', 'kc10_wing_panelR', 'kc10_fuselage_body') if n in D]:      # the finished skins of the other families: nothing may cross a wall or ceiling of the wells
        b = world_bm(o); t = R.bvh(b); k = crossings(b, t); w = sorted({tuple(round(c, 1) for c in b.faces[i].calc_center_median()) for i, _ in k})[:6]; b.free(); say(not k, f'{o.name}: {len(k)} face crossings {w}')
    for sd, nm in ((1, 'kc10_wing_panelL'), (-1, 'kc10_wing_panelR')):      # skin left above the leg bay, measured on the finished wing
        if nm not in D: continue
        t = tree(D[nm]); g = []
        for i in range(12):
            for j in range(58):
                x, y = X(30.16+i*.0995), sd*(2.80+j*.0483); a, k = t.ray_cast(V((x, y, -5)), UPZ)[:2]
                if a is None or a.z < wing_z(x, abs(y))+.15: continue       # not under the bay
                b = t.ray_cast(a+UPZ*1e-4, UPZ)[0]; g.append((b.z-a.z if b else -1, round(L.NOSE_X-x, 2), round(abs(y), 2)))
        say(len(g) > 300 and min(g)[0] > .012, f'{nm}: leg bay ceiling to upper skin min {min(g)[0]*1000:.0f} mm at x, y {min(g)[1:]} ({len(g)} points)')
    mesh = [o for o in D if o.type == 'MESH' and o.name.startswith('kc10_gear_')]; sh = lambda o: o.name.replace('kc10_gear_', '')
    isd = lambda n: n.startswith(('door', 'legdoor')); legs = [o for o in mesh if not isd(sh(o))]; doors = [o for o in mesh if isd(sh(o))]
    posed(1)
    for nm, g in (('N', L.GROUND_Z_NOSE), ('L', L.GROUND_Z_MAIN), ('R', L.GROUND_Z_MAIN), ('C', L.GROUND_Z_MAIN)):
        o = D[f'kc10_gear_tire{nm}_dark']; v = [o.matrix_world @ p.co for p in o.data.vertices]; z = min(p.z for p in v); q = [p for p in v if p.z < z+.002]
        say(abs(z-g) < 5e-4, f'tire {nm} bottom Z {z:.4f} (ground {g}), contact x {L.NOSE_X-max(p.x for p in q):.3f} .. {L.NOSE_X-min(p.x for p in q):.3f}, y {min(p.y for p in q):.3f} .. {max(p.y for p in q):.3f}')
    posed(0); DT = [(sh(d), tree(d)) for d in doors]
    def inside(t, p): return sum(1 for u in (V((.13, .21, 1)), V((.17, -.11, -1)), V((1, .13, .08))) if _odd(t, p, u.normalized())) >= 2
    dep = lambda t, p: (1 if inside(t, p) else -1)*t.find_nearest(p)[3]
    for o in legs:
        w = world_bm(o); P = [v.co.copy() for v in w.verts]+[f.calc_center_median() for f in w.faces]; B = R.bvh(w); ov = [n for n, d in DT if d.overlap(B)]; ws = [n for n, t in (('body', tb), ('wing', tl), ('wing', tr)) if t.overlap(B)]; w.free()
        m, wh = min(((max(dep(ts, p), dep(tw if p.y > 0 else tm, p)), tuple(p)) for p in P)); n = sh(o); ov = [q for q in ov if not (q.startswith('legdoor') and n.startswith('leg'))]
        say(m > (.05 if n.startswith(('tire', 'bogie')) else .03 if n.startswith(('legN', 'strutN', 'legC', 'strutC')) else .01) and not ov and not (ws and n.startswith(('tire', 'bogie', 'legN', 'strutN', 'linkN', 'braceN', 'legC', 'strutC', 'linkC'))), f'stowed {n:12} {m*1000:4.0f} mm inside body/wing at x {L.NOSE_X-wh[0]:.2f} y {wh[1]:.2f} z {wh[2]:.2f}; doors {ov or "none"}; well walls {"touched "+str(ws) if ws else "clear"}')
    for o in doors:
        W = o.matrix_world; n = sh(o); c = (tw if n[-1] == 'L' else tm) if n.startswith('legdoor') or n[4] in 'F' else ts; g = [x for x in (c.find_nearest(W @ p.co)[3] for p in o.data.vertices) if x < .0006]
        say(len(g) > 2 and max(g) < 5e-4, f'closed {n}: {len(g)} outer vertices on the skin, max off {max(g or [9])*1000:.2f} mm')
    for o in doors:                                    # nothing of a closed door (stiffeners!) may come out through the skin: sample every face, not only the corners
        b = world_bm(o); tq = [q for f in b.faces for q in [f.calc_center_median()]+[v.co.lerp(f.calc_center_median(), .1) for v in f.verts]]+[e.verts[0].co.lerp(e.verts[1].co, k) for e in b.edges for k in (.25, .5, .75)]; b.free()
        w = max((min(-dep(ts, q), -dep(tw if q.y > 0 else tm, q)), tuple(round(c, 2) for c in q)) for q in tq); say(w[0] < .0015, f'closed {sh(o)}: highest point {w[0]*1000:.1f} mm outside the skin at {w[1]}')
    hits = {}; low = {}
    for i in poses or list(range(0, 15, 4))+list(range(18, 97, 6))+[98, 100]:
        posed(i/100); T = [(sh(o), tree(o)) for o in mesh if sh(o)[-1:] != 'R' and not sh(o).endswith(('R_dark', 'R_up', 'R_low'))]
        low[i] = sorted((min((o.matrix_world @ p.co).z for p in o.data.vertices), sh(o)) for o in mesh)[:1]
        for k, (a, t) in enumerate(T):
            for nm, u in (('BODY', tb), ('WING', tl)):
                r = t.overlap(u)
                if r:
                    q = world_bm(D['kc10_gear_'+a]); q.faces.ensure_lookup_table(); c = [q.faces[j[0]].calc_center_median() for j in r]; q.free(); lo, hi = [[f(p[j] for p in c) for j in range(3)] for f in (min, max)]
                    hits.setdefault((a, nm), []).append((i, 'x %.2f..%.2f y %.2f..%.2f z %.2f..%.2f' % (L.NOSE_X-hi[0], L.NOSE_X-lo[0], lo[1], hi[1], lo[2], hi[2])))
            for b, u in T[k+1:]:
                if (isd(a) or isd(b) or 'tire' in a or 'tire' in b or 'brace' in a or 'brace' in b) and t.overlap(u): hits.setdefault((a, b), []).append((i, ''))
    ok = lambda a, b: {a[:4], b[:4]} in ({'bogi', 'tire'}, {'stru', 'tire'}) or a[:5] == b[:5] == 'brace' or a.startswith('leg') and b.startswith(('legdoor', 'brace')) or b.startswith('leg') and a.startswith(('legdoor', 'brace'))
    for (a, b), v in sorted(hits.items()):
        if not ok(a, b): print(f'NOTE  contact: {a} x {b} at {[q[0] for q in v]} {v[len(v)//2][1]}')
    print('NOTE  lowest point:', {i: (round(v[0][0], 2), v[0][1]) for i, v in low.items()})
    posed(1); [q.free() for q in (sk, wg, wm, bo, wc, wr)]; return bad


def _odd(t, p, u):
    n = 0
    for _ in range(40):
        h = t.ray_cast(p, u)
        if h[0] is None: return n % 2 == 1
        n += 1; p = h[0]+u*1e-5
    return False


def main():
    A = sys.argv[sys.argv.index('--')+1:]; opt = lambda k, d=None: A[A.index(k)+1] if k in A else d
    out = os.path.abspath(opt('--out')); os.makedirs(out, exist_ok=True); R.clear_scene(); mat = R.material(L.MATERIAL); fams = [f for f in opt('--with', '').split(',') if f]
    print('folds: nose %.1f, wing legs %.1f, center %.1f deg; stowed wheels x %.2f, bogie y %.2f z %.2f, center x %.2f' % (N_UP, M_UP, C_UP, L.NOSE_X-(NH.x+math.sqrt((N_LEN+N_EXT)**2-(N_STOW_Z-NH.z)**2)), *(STOW2DOWN.inverted() @ (MB+_md*M_EXT)).yz, L.NOSE_X-(CH.x+math.sqrt((C_LEN+C_EXT)**2-(C_STOW_Z-CH.z)**2))))
    build(mat)
    if '--standin' in A and not fams:                  # context for the renders
        s, w = body_skin(), wing_skin(); cut_wells(s); cut_leg_bay(w); r = R.mirrored(w); R.make_object('kc10_test_body', s, mat, sharp_deg=40); R.make_object('kc10_test_wingL', w, mat, sharp_deg=40); R.make_object('kc10_test_wingR', r, mat, sharp_deg=40)
    for f in fams: __import__('part_'+f).build(mat, {'body_cutters': body_cutters()} if f == 'fuselage' else {'wing_cutters': wing_cutters()} if f == 'wing' else {})
    sc = bpy.context.scene; sc.frame_start, sc.frame_end = 0, 200; sc.frame_set(200); bpy.ops.wm.save_as_mainfile(filepath=os.path.join(out, 'gear.blend'))
    rows = R.check_scene(raises='--force' not in A); t = sum(r['tris'] for r in rows if r['name'].startswith('kc10_gear_')); print('GEAR triangles', t, 'budget', L.BUDGET['gear'])
    p = opt('--poses'); n = check([int(v) for v in p.split(',')] if p else None) if '--check' in A else 0; print('CHECK failures', n)
    if (n or t > L.BUDGET['gear']) and '--force' not in A: raise R.RlibError(f'{n} gear checks failed, {t} triangles')


if __name__ == '__main__': main()
