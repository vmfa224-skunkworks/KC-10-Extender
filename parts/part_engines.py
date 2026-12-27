# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""KC-10A, family engines: the two wing CF6-50C2 nacelles (number 1 left, number 3 right) with pylons and strakes. Engine 2 = family tail.
blender -b -P parts/part_engines.py -- --out DIR [--with wing,fuselage] [--force]   -> DIR/engines.blend + check_scene + own checks

Engine frame: s = meters aft of the lip, u = left, v = up from the axis at lip height (level). The axis is toed in: yc(s).
layout.py gives position, axis and the drawn fan cowl. Everything behind the fan exit (core, nozzle, plug, heat shield, pylon keel) is MEASURED on
photo tail_79-1951_b (fitted camera) and checked on 87-0121_a: the DC-10 drawing's exhaust is .6 m too long."""
import sys, os
_H = os.path.dirname(os.path.abspath(__file__)); _ROOT = os.path.dirname(_H)
for _p in (_H, _ROOT, os.path.join(_ROOT, 'tools')):
    if _p not in sys.path: sys.path.insert(0, _p)
import bpy
from math import sin, cos, tan, pi, tau, radians, hypot
from mathutils import Vector
import rlib as R, layout as L

E = L.ENGINE; EX, EY, EZ = E['lip']; TOE = tan(radians(E['toe_in_deg']))
SEG, CSEG = 56, 48                              # sides of the fan cowl and of the core
S_EXIT = E['fan_cowl_end_x']-E['lip_x']-.05     # 4.25 fan exit rim [photo 4.25, drawing 4.27]
# fan cowl outside: s, top, bottom (about the axis), half width. From s .4 to 3.4 layout's drawn profile; lip rounding and rim by photo
_w = R.table(E['cowl_half_width'], 'pchip')
COWL = [(.012, 1.133, -1.120, 1.090), (.045, 1.172, -1.150, 1.106), (.10, 1.212, -1.183, 1.124), (.21, 1.257, -1.240, 1.156)] \
    + [(s, t, b, _w(s)[0]) for s, t, b in E['side_profile'] if .3 < s < 3.5 and s != 1.9]+[(3.90, 1.300, -1.238, 1.236)]
RIM = (1.226, -1.142, 1.172)                    # rim circle at S_EXIT [photo: r 1.184, center .04 up]
CREST = (1.092, -1.082, 1.060)
INTAKE = [(.012, 1.040), (.055, 1.015), (.16, .992), (.45, .980), (1.00, 1.030), (1.42, 1.090), (1.72, 1.090)]      # duct: s, radius; throat 1.96, real fan 2.19 [published]
# the rim runs on aft as two tongues: a wide one along the pylon foot, a narrow one on the keel [drawing's "stubs", photos]: extra length, radius there
TONGUE_TOP, TONGUE_BOT = (.42, 1.262), (.29, 1.196)
FAN_S, FAN_R, SPIN_R = 1.45, 1.075, E['spinner_d']/2             # fan 1.45 behind the lip [photo 87-0119_a, both engines, +-.1; layout chose 1.35]
BLADES = 38                                     # CF6-50
# core: s, radius, center height [photo]. A little wider than high in front [drawing]
CORE = [(3.24, .930, .03), (3.90, .952, .04), (4.45, .936, .04), (4.90, .853, .035), (5.40, .760, .03), (5.87, .659, .025), (6.15, .592, .02), (6.37, .530, .02)]
S_NOZ, R_NOZ = CORE[-1][:2]
S_RING = 5.87                                   # bare metal nozzle ring starts [photo 5.87 .. 5.96]
PLUG = [(5.62, .300), (6.30, .262), (6.45, .240), (7.13, .086), (7.20, .055)]      # blunt brown cone, tip 7.20 [photo]
_cr = R.table([(s, r) for s, r, c in CORE], 'linear'); _cc = R.table([(s, c) for s, r, c in CORE], 'linear'); _ct = R.table([(s, t) for s, t, b, w in COWL], 'pchip')
yc = lambda s: EY+s*TOE                         # y of the axis (left engine)
wide = lambda s: 1+.045*min(max((5.9-s)/1.5, 0), 1)
ease = lambda t: (lambda t: t*t*(3-2*t))(min(max(t, 0), 1))


def F(side, s, u, v): return Vector((EX-s, side*yc(s)+u, EZ+v))


# ------------------------------------------------------------------ wing skin
_wing = None
def wing_z(x, y, upper=False):
    """wing skin height at model X, Y: the wing family's own function when its module is there, else the bare planform table"""
    global _wing
    if _wing is None:
        try:
            from part_wing import wing_surface_z as f; f(L.X(30), 8.3); _wing = f; print('engines: wing skin from part_wing.wing_surface_z')
        except Exception as e:
            print('engines: NO part_wing.wing_surface_z (%s): stand-in planform' % type(e).__name__)
            P = R.Planform([(p['y'], L.X(p['x_le']), L.X(p['x_te']), p['z_qc']+L.flex_z(p['y']), p['twist_deg'], p['t_over_c']) for p in L.WING_PLANFORM if p['y'] > 2], te=.014)
            def f(x, y, upper=False):
                a, b = P.at(abs(y))[:2]; return P.skin(abs(y), min(max((a-x)/(a-b), 0), 1))[0 if upper else 1].z
            _wing = f
    return _wing(x, y, upper)


# ------------------------------------------------------------------ ring solids
def quad(b, *v):
    v = [x for i, x in enumerate(v) if x is not v[i-1]]
    if len(v) > 2: f = b.faces.new(v); f.smooth = True; return f


def ering(b, side, s, top, bot, w, n, end=False):
    """ring, index 0 = bottom, n/4 = left. end: the fan exit rim with its two tongues (end = how far the tongue counts, 0..1)"""
    out = []
    for i in range(n):
        a = tau*i/n; h, c = (top-bot)/2, (top+bot)/2; ds, u, v = 0, w*sin(a), c-h*cos(a)
        if end:
            d = min(i, n-i)*360/n; q = 180-d; r = hypot(u, v)
            for f, (ln, rr) in ((min(max((23-q)/10, 0), 1), TONGUE_TOP), (1-ease((d-7)/14), TONGUE_BOT)):
                if f > 0: k = 1+(rr-(0 if end > .99 else .012)-r)/r*f; ds += ln*f*min(end, 1); u *= k; v *= k
        out.append(b.verts.new(F(side, s+ds, u, v)))
    return out


def tube_of(b, rows, sharp=(), seam=()):
    """closed solid from a closed list of vertex rings"""
    m, n = len(rows), len(rows[0])
    for i in range(m):
        A, B = rows[i], rows[(i+1) % m]
        for j in range(n): quad(b, A[j], A[(j+1) % n], B[(j+1) % n], B[j])
        b.edges.get((A[0], B[0])).seam = True
    for i in set(sharp) | set(seam):
        for a, c in zip(rows[i], rows[i][1:]+rows[i][:1]):
            e = b.edges.get((a, c)); e.seam = True
            if i in sharp: e.smooth = False


def cowl(b, side):
    rows = [ering(b, side, 0, *CREST, SEG)]+[ering(b, side, s, t, d, w, SEG) for s, t, d, w in COWL]
    rows.append(ering(b, side, S_EXIT, *RIM, SEG, end=1)); n = len(rows)
    rows.append(ering(b, side, S_EXIT, RIM[0]-.012, RIM[1]+.012, RIM[2]-.012, SEG, end=.985))
    rows.append(ering(b, side, 4.02, 1.200, -1.122, 1.156, SEG))
    rows += [ering(b, side, s, r, -r, r, SEG) for s, r in INTAKE[::-1]]
    tube_of(b, rows, sharp=(n-1, n), seam=(3, n+1, len(rows)-1))
    # two strakes, 43 deg from the top, highest at their square rear end [photo tail_79-1951_b, 87-0121_a, top_front_receptacle]
    for sg in (1, -1):
        a = radians(43); e = Vector((0, sg*sin(a), cos(a))); w = Vector((0, cos(a), -sg*sin(a))); rings = []
        for f, s0, s1, th in ((-.07, .10, 1.150, .014), (.080, .27, 1.140, .011), (.165, .53, 1.130, .009), (.230, .92, 1.118, .005)):
            q = []
            for s, t in ((s0, 0), (s0+.12, 1), (s1, 1), (s1, -1), (s0+.12, -1)):
                k = max(s, .1); tp = _ct(k)[0]; bt = R.spline([p[0] for p in COWL], [p[2] for p in COWL], 'pchip')(k); hw = _w(k)[0]; h, c = (tp-bt)/2, (tp+bt)/2
                r = 1/hypot(sin(a)/hw, cos(a)/h); q.append(F(side, s, 0, c)+e*(r+f)+w*(t*th))
            rings.append(q)
        R.loft(b, rings, sharp=range(5))
    # drain mast on the keel [photo]
    R.loft(b, [[F(side, s+k, u, z) for s, u in ((2.12, 0), (2.20, .016), (2.36, .008), (2.36, -.008), (2.20, -.016))] for k, z in ((0, -1.43), (.07, -1.575))], sharp=range(5))


def core(b, side):
    rows = [ering(b, side, s, c+r, c-r, r*wide(s), CSEG) for s, r, c in CORE]; n = len(rows); c = CORE[-1][2]
    rows += [ering(b, side, s, c+r, c-r, r, CSEG) for s, r in ((S_NOZ, R_NOZ-.012), (5.50, .640))]+[ering(b, side, 3.24, .60, -.54, .57, CSEG)]
    tube_of(b, rows, sharp=(0, n-1, n), seam=(2, 5, n+1))


def dark(b, side):
    """painted flat dark: fan with spinner, the inside of the fan exit (U-shaped ring), the inside of the core nozzle with the plug"""
    ax = Vector((-1, side*TOE, 0)).normalized(); s0, r = FAN_S, FAN_R; o = F(side, s0, 0, 0)
    P = [(-.50*cos(a), SPIN_R*sin(a)) for a in (pi/2*k/5 for k in range(6))]; P[0] = (-.50, 0)              # round nose
    R.revolve(b, P+[(.16, SPIN_R), (.16, 1.12), (.50, 1.12), (.50, 0)], 24, o, ax, sharp_deg=40)
    for j in range(BLADES):
        g = tau*j/BLADES; e = Vector((0, sin(g), cos(g))); e = (e-ax*e.dot(ax)).normalized(); t = ax.cross(e); Q = []
        for rr, c, a, th in ((SPIN_R*.95, .19, 28, .016), (r, .24, 60, .006)):
            a = radians(a); d = ax*cos(a)+t*sin(a); m = d.cross(e); mid = o+ax*(c/2*cos(a)+.005)+e*rr
            Q.append([mid-d*(c/2), mid+m*th, mid+d*(c/2), mid-m*th])
        R.loft(b, Q, sharp=(0, 2), seam=())
    # fan exit: outer wall, bulkhead, inner wall on the core; its back runs hidden inside core and cowl
    rows = [ering(b, side, s, c+q, c-q, q*k, SEG) for s, q, c, k in ((4.16, 1.151, .038, .99), (3.30, 1.165, .02, 1), (3.30, .938, .03, 1.045), (3.88, .957, .04, 1.045), (3.10, .80, .03, 1.045), (3.10, 1.205, .02, 1))]
    tube_of(b, rows, sharp=(0, 1, 2, 3), seam=(5,))
    # core nozzle: cup, and the plug standing in it
    o = F(side, 0, 0, _cc(S_NOZ)[0]); R.revolve(b, [(5.40, 0), (5.40, .632), (6.33, .521), (5.62, .592), (5.62, 0)], CSEG, o, ax, sharp_deg=35)
    R.revolve(b, [(5.56, 0), (5.56, PLUG[0][1])]+PLUG[1:]+[(PLUG[-1][0]+.002, 0)], 32, o, ax, sharp_deg=35)


# ------------------------------------------------------------------ pylon: s and heights about the engine axis
PY_HALF = .205                                  # [drawing, top view: .41 between its side lines; photo agrees. layout's .56 is the front view's shadow of a toed pylon]
PY_OFF = .02                                    # the pylon's center plane stands this much outboard of the engine axis [drawing]
PY_TOP = [(1.20, 1.36), (1.42, 1.448), (1.85, 1.507), (2.40, 1.550), (3.80, 1.605), (5.15, 1.662), (5.36, 1.668)]        # rounded top edge, ends under the wing's leading edge [drawing, photo +-.03]
PY_WIDTH = [(1.20, .03), (1.28, .10), (1.42, .160), (1.70, .205), (8.50, .205), (9.40, .165), (10.2, .10), (10.95, .022)]
PY_SEAM = [(5.87, .735), (6.40, .715), (7.45, .735), (8.36, .835)]                                       # upper edge of the bare metal heat shield [photo]
PY_KEEL = [(5.87, .610), (6.34, .562), (6.80, .500), (7.25, .465), (7.80, .610), (8.36, .820), (8.66, .905), (9.83, 1.270), (10.90, 1.680)]     # lower edge [photo +-.04]
CAP = (22, 45, 68)


def pylon(b, side):
    T, W, KE, SM = R.table(PY_TOP, 'pchip'), R.table(PY_WIDTH, 'pchip'), R.table(PY_KEEL, 'pchip'), R.table(PY_SEAM, 'pchip'); rings = []; bad = []; end = 10.60
    yp = lambda s: yc(s)+PY_OFF
    kz = lambda s: KE(min(s, 10.90))[0]+max(0, s-10.90)*.38
    while kz(end)+EZ < wing_z(EX-end, side*yp(end))+.015 and end < 11.6: end += .02
    for s in sorted({1.20, 1.28, 1.42, 1.62, 1.90, 2.40, 3.20, 4.72, 5.15, 5.30, 5.37, 5.56, 5.87, 5.89, 6.34, 6.80, 7.25, 7.80, 8.36, 8.66, 9.40, 10.10, end-.03, end}):
        w = W(min(s, 10.95))[0]; x = EX-s; y = side*yp(s)
        if s < 4.0: bot = _ct(max(s, .2))[0]-.12
        elif s < 5.88: bot = _cc(s)[0]+(_cr(s)[0]**2-w*w)**.5-.086
        else: bot = kz(s)
        if s < 5.38: t = T(s)[0]; cz = t-min(.19, .75*(t-bot))
        else:
            lo = max(wing_z(x, y+k*w) for k in (-1, 0, 1)); hi = min(wing_z(x, y+k*w, True) for k in (-1, 0, 1)); t = lo+min(.09, .5*(hi-lo))-EZ; cz = t-(.16 if s < 5.7 else .03)
            if hi-lo < .09: bad.append(round(s, 2))
        sm = min(SM(s)[0], cz-.03) if 5.88 < s < 8.37 else min(bot+.02, cz-.01); wb = w*(.62 if 6.2 < s < 8 else .8 if 5.88 < s < 8.37 else 1)
        if s > end-.05: t = max(t, bot+.03); cz = t-.01; sm = bot+.005
        half = [(wb, bot), (w, sm), (w, cz)]+[(w*cos(radians(a)), cz+(t-cz)*sin(radians(a))) for a in CAP]; c = side*PY_OFF
        rings.append([F(side, s, c, bot)]+[F(side, s, c+u, v) for u, v in half]+[F(side, s, c, t)]+[F(side, s, c-u, v) for u, v in half[::-1]])
    n = len(rings[0]); R.loft(b, rings, sharp=(1, 2, n-2, n-1), seam=(0, 2, n-2, n//2))
    if bad: raise R.RlibError('pylon top comes out of the wing at s %s' % bad)
    return dict(end_s=round(end, 2), end_x_aft=round(E['lip_x']+end, 2))


# ------------------------------------------------------------------ build
def build(mat, ctx=None):
    out = []
    for e in L.ENGINES:
        n = 'kc10_engines_%d_' % e['number']
        for name, make, sh in (('cowl', cowl, 40), ('core', core, 30), ('fan_dark', dark, 40), ('pylon', pylon, 40)):
            b = R.new(); r = make(b, e['side']); b.normal_update(); R.fix_outward(b); out.append(R.make_object(n+name, b, mat, sharp_deg=sh))
            if r: print(n+name, r)
    return out


def tris(o): return sum(len(p.vertices)-2 for p in o.data.polygons)


if __name__ == '__main__':
    A = sys.argv[sys.argv.index('--')+1:]; out = os.path.abspath(A[A.index('--out')+1]); os.makedirs(out, exist_ok=True); R.clear_scene()
    M = R.material(L.MATERIAL); obs = build(M)
    for o in obs: print(f'{o.name:32s}{tris(o):6d}')
    print('ENGINES TRIANGLES', sum(map(tris, obs)), 'budget', L.BUDGET['engines'])
    R.check_scene(budget=L.BUDGET['engines'], raises='--force' not in A)
    for fam in (A[A.index('--with')+1].split(',') if '--with' in A else []):
        try: __import__('part_'+fam).build(M, {})
        except Exception as x: print('CONTEXT', fam, 'did not build:', type(x).__name__, x)
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(out, 'engines.blend'))
